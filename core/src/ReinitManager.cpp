#include "gtsamlocalizer/ReinitManager.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <tuple>

namespace gtsamlocalizer {
    namespace {
        /** A cap on the stored candidates, so they stay bounded even if the time stops advancing. */
        constexpr size_t MAXIMUM_CANDIDATES = 1000;
        /** A candidate and a frame with capture times this close come from the same image. */
        constexpr double SAME_CAPTURE_TOLERANCE_SECONDS = 1e-6;
        /** The pose is contradicted only by this many rejected frames, so a few bad images while no other tag is seen are not enough. */
        constexpr int MINIMUM_CONTRADICTING_FRAMES = 5;
        /** With the gyro's tilt, how high a candidate may stand above the floor, in standard deviations of the height. */
        constexpr double MAXIMUM_HEIGHT_STANDARD_DEVIATIONS = 3;
        /** About how accurate a candidate is. One that doubted odometry moved by much more than this counts for little. */
        constexpr double CANDIDATE_ACCURACY_METERS = 0.03;

        double calculateAngleDifferenceRadians(double firstRadians, double secondRadians) {
            return std::abs(std::remainder(firstRadians - secondRadians, 2 * 3.14159265358979323846));
        }
    }

    ReinitManager::ReinitManager(const LocalizerConfig &config) : config(config) {
    }

    void ReinitManager::setConfig(const LocalizerConfig &newConfig) {
        config = newConfig;
    }

    void ReinitManager::addCandidates(const std::vector<PoseCandidate> &newCandidates, const std::vector<TagFrame> &frames) {
        for (const PoseCandidate &candidate : newCandidates) {
            StoredCandidate storedCandidate;
            storedCandidate.candidate = candidate;
            for (const TagFrame &frame : frames) {
                if (frame.cameraID == candidate.cameraID && std::abs(frame.captureTimeSeconds - candidate.timeSeconds) <= SAME_CAPTURE_TOLERANCE_SECONDS) {
                    storedCandidate.frame = frame;
                    break;
                }
            }

            // Plausible when the camera has no earlier candidate, or at least one earlier candidate within reach. Comparing with only the
            // newest one would reject every true candidate that follows a flipped one.
            bool hasEarlierCandidate = false, hasReachableEarlierCandidate = false;
            for (const StoredCandidate &earlier : candidates) {
                if (earlier.candidate.cameraID != candidate.cameraID || earlier.candidate.timeSeconds >= candidate.timeSeconds)
                    continue;
                hasEarlierCandidate = true;
                if (isPlausibleMotion(earlier.candidate, candidate, config.maximumSpeedMetersPerSecond, config.reinit.agreementDistanceMeters)) {
                    hasReachableEarlierCandidate = true;
                    break;
                }
            }
            storedCandidate.isPlausible = !hasEarlierCandidate || hasReachableEarlierCandidate;
            candidates.push_back(std::move(storedCandidate));
        }
        if (candidates.size() > MAXIMUM_CANDIDATES)
            candidates.erase(candidates.begin(), candidates.end() - MAXIMUM_CANDIDATES);
    }

    bool ReinitManager::isPlausibleMotion(const PoseCandidate &previous, const PoseCandidate &candidate, double maximumSpeedMetersPerSecond,
                                          double marginMeters) {
        const double distanceMeters = (candidate.fieldToRobot.translation() - previous.fieldToRobot.translation()).head<2>().norm();
        return distanceMeters <= maximumSpeedMetersPerSecond * std::abs(candidate.timeSeconds - previous.timeSeconds) + marginMeters;
    }

    std::optional<ReinitManager::Decision> ReinitManager::evaluate(const LocalizerCore &core, bool isRequested) {
        const double currentTimeSeconds = core.getCurrentTimeSeconds();
        candidates.erase(std::remove_if(candidates.begin(), candidates.end(), [&](const StoredCandidate &storedCandidate) {
            return storedCandidate.candidate.timeSeconds < currentTimeSeconds - config.reinit.candidateWindowSeconds;
        }), candidates.end());

        const bool isRecoveryDue = isRequested || core.getHealth() == Health::LOST;
        if (!config.reinit.isEnabled || (!isRecoveryDue && !isPoseContradicted(core)))
            return std::nullopt;
        if (currentTimeSeconds - lastReinitTimeSeconds < config.reinit.cooldownSeconds)
            return std::nullopt;

        std::vector<PoseCandidate> trustedCandidates;
        std::vector<const StoredCandidate *> trustedStoredCandidates;
        for (const StoredCandidate &storedCandidate : candidates) {
            // A contradicted pose fitted the frames up to the last accepted one. Candidates from before it only repeat that pose, moved by the
            // odometry that has gone wrong since.
            if (!isRecoveryDue && storedCandidate.candidate.timeSeconds <= core.getLastAcceptedFrameTimeSeconds())
                continue;
            if (!isHeadingPlausible(storedCandidate.candidate, core))
                continue;
            StoredCandidate turnedCandidate = storedCandidate;
            turnToGraphHeading(turnedCandidate, core);
            if (!isTrusted(turnedCandidate, core))
                continue;
            trustedCandidates.push_back(turnedCandidate.candidate);
            trustedStoredCandidates.push_back(&storedCandidate);
        }
        if (trustedCandidates.empty())
            return std::nullopt;

        const double referenceTimeSeconds = std::max_element(trustedCandidates.begin(), trustedCandidates.end(), [](const PoseCandidate &first, const PoseCandidate &second) {
            return first.timeSeconds < second.timeSeconds;
        })->timeSeconds;
        // Each candidate is moved to the reference time with odometry. It keeps its own capture time, which tells how long a set spans.
        // The usual reason a pose is wrong is wheels that turned without moving the robot, and they move the candidates wrongly too.
        const bool isOdometryInDoubt = core.isInitialized() && !isRequested;
        std::vector<double> odometryDistanceMeters;
        for (PoseCandidate &candidate : trustedCandidates) {
            const gtsam::Pose3 motion = core.getMotion(candidate.timeSeconds, referenceTimeSeconds);
            candidate.fieldToRobot = candidate.fieldToRobot * motion;
            if (isOdometryInDoubt)
                odometryDistanceMeters.push_back(motion.translation().head<2>().norm());
        }

        const AgreeingSet agreeingSet = findLargestAgreeingSet(trustedCandidates, odometryDistanceMeters, config.reinit);
        const bool doCandidatesAgree = agreeingSet.candidateCount >= config.reinit.minimumAgreeingCandidates ||
                                       (agreeingSet.cameraCount >= 2 && agreeingSet.candidateCount >= 2);
        if (!doCandidatesAgree)
            return std::nullopt;
        // Without a graph pose there is no gyro heading to tell a single tag's two solutions apart, and the flipped one repeats, so one tag's
        // candidates agree with each other even when all of them are flipped. Different tags' flipped solutions are in different places.
        const std::optional<gtsam::Pose3> graphPose = core.getPoseAt(referenceTimeSeconds);
        if (!graphPose.has_value()) {
            std::vector<const StoredCandidate *> agreeingCandidates;
            for (const size_t index : agreeingSet.candidateIndices)
                agreeingCandidates.push_back(trustedStoredCandidates[index]);
            if (!areFromDifferentTags(agreeingCandidates, core))
                return std::nullopt;
        }

        // A reinit corrects the position. The heading comes from the gyro, so the graph's heading is kept, unless the candidates disagree
        // with it over a long enough span that the gyro heading itself must be wrong, for example after a reset with a wrong heading.
        const bool isHeadingContradicted = graphPose.has_value() &&
                                           calculateAngleDifferenceRadians(graphPose->rotation().yaw(), agreeingSet.meanYawRadians) > config.reinit.headingCorrectionMinimumAngleRadians;
        const bool isHeadingCorrected = isHeadingContradicted &&
                                        agreeingSet.latestTimeSeconds - agreeingSet.earliestTimeSeconds >= config.reinit.headingCorrectionMinimumSpanSeconds;
        // Keeping a heading that is probably wrong would take a second reinit to fix, so one that need not happen yet waits for the span.
        if (!isRecoveryDue && isHeadingContradicted && !isHeadingCorrected)
            return std::nullopt;
        const double yawRadians = graphPose.has_value() && !isHeadingCorrected ? graphPose->rotation().yaw() : agreeingSet.meanYawRadians;
        const gtsam::Pose3 newPose(gtsam::Rot3::Yaw(yawRadians), gtsam::Point3(agreeingSet.meanX, agreeingSet.meanY, 0));
        const double distanceMeters = graphPose.has_value() ? (graphPose->translation() - newPose.translation()).head<2>().norm() : 0;
        if (!isRequested && graphPose.has_value() && !isHeadingCorrected && distanceMeters <= config.reinit.agreementDistanceMeters)
            return std::nullopt;

        Decision decision;
        decision.timeSeconds = referenceTimeSeconds;
        decision.fieldToRobot = newPose;
        decision.event.timeSeconds = referenceTimeSeconds;
        decision.event.wasRequested = isRequested;
        decision.event.hadPreviousPose = graphPose.has_value();
        decision.event.previousPose = graphPose.value_or(gtsam::Pose3());
        decision.event.newPose = newPose;
        decision.event.distanceMeters = distanceMeters;
        const std::optional<gtsam::Matrix6> poseCovariance = core.getLatestPoseCovariance();
        if (graphPose.has_value() && poseCovariance.has_value())
            decision.event.distanceStandardDeviations = calculateDistanceStandardDeviations(graphPose.value(), newPose, poseCovariance.value());
        decision.event.agreeingCandidates = agreeingSet.candidateCount;
        decision.event.agreeingCameras = agreeingSet.cameraCount;
        for (const size_t index : agreeingSet.candidateIndices)
            decision.event.candidates.push_back(trustedStoredCandidates[index]->candidate);
        decision.event.isHeadingCorrected = isHeadingCorrected;

        lastReinitTimeSeconds = currentTimeSeconds;
        candidates.clear();
        return decision;
    }

    bool ReinitManager::isPoseContradicted(const LocalizerCore &core) const {
        return core.isInitialized() && core.getSecondsSinceLastAcceptedFrame() >= config.reinit.contradictionSeconds &&
               core.getContradictingFrameCount() >= MINIMUM_CONTRADICTING_FRAMES;
    }

    bool ReinitManager::areFromDifferentTags(const std::vector<const StoredCandidate *> &agreeingCandidates, const LocalizerCore &core) const {
        std::set<int> tagIDs;
        for (const StoredCandidate *storedCandidate : agreeingCandidates) {
            if (storedCandidate->candidate.tagCount >= 2)
                return true;
            if (!storedCandidate->frame.has_value())
                continue;
            const std::optional<int> tagID = findSolvedTagID(*storedCandidate, core);
            if (tagID.has_value())
                tagIDs.insert(tagID.value());
        }
        return tagIDs.size() >= 2;
    }

    ReinitManager::AgreeingSet ReinitManager::findLargestAgreeingSet(const std::vector<PoseCandidate> &candidates,
                                                                    const std::vector<double> &odometryDistanceMeters,
                                                                    const LocalizerConfig::Reinit &config) {
        const auto getOdometryDistanceMeters = [&](size_t index) {
            return odometryDistanceMeters.empty() ? 0.0 : odometryDistanceMeters[index];
        };
        AgreeingSet largestSet;
        // An eligible set beats one that is not; then the set with more candidates, then the one seen by more cameras.
        const auto getRank = [&](const AgreeingSet &agreeingSet) {
            const bool isEligible = agreeingSet.candidateCount >= config.minimumAgreeingCandidates ||
                                    (agreeingSet.cameraCount >= 2 && agreeingSet.candidateCount >= 2);
            return std::make_tuple(isEligible, agreeingSet.candidateCount, agreeingSet.cameraCount);
        };

        for (size_t centerIndex = 0; centerIndex < candidates.size(); centerIndex++) {
            const PoseCandidate &center = candidates[centerIndex];
            AgreeingSet set;
            set.earliestTimeSeconds = center.timeSeconds;
            set.latestTimeSeconds = center.timeSeconds;
            std::set<int> cameras;
            double weightSum = 0, sinSum = 0, cosSum = 0;
            for (size_t otherIndex = 0; otherIndex < candidates.size(); otherIndex++) {
                const PoseCandidate &other = candidates[otherIndex];
                const double distanceMeters = (center.fieldToRobot.translation() - other.fieldToRobot.translation()).head<2>().norm();
                const double angleRadians = calculateAngleDifferenceRadians(center.fieldToRobot.rotation().yaw(), other.fieldToRobot.rotation().yaw());
                const double odometryDifferenceMeters = std::abs(getOdometryDistanceMeters(centerIndex) - getOdometryDistanceMeters(otherIndex));
                if (distanceMeters > config.agreementDistanceMeters + odometryDifferenceMeters || angleRadians > config.agreementAngleRadians)
                    continue;

                set.candidateIndices.push_back(otherIndex);
                set.candidateCount++;
                cameras.insert(other.cameraID);
                set.earliestTimeSeconds = std::min(set.earliestTimeSeconds, other.timeSeconds);
                set.latestTimeSeconds = std::max(set.latestTimeSeconds, other.timeSeconds);
                const double weight = 1 / std::pow(1 + getOdometryDistanceMeters(otherIndex) / CANDIDATE_ACCURACY_METERS, 2);
                weightSum += weight;
                set.meanX += weight * other.fieldToRobot.x();
                set.meanY += weight * other.fieldToRobot.y();
                sinSum += weight * std::sin(other.fieldToRobot.rotation().yaw());
                cosSum += weight * std::cos(other.fieldToRobot.rotation().yaw());
            }

            set.cameraCount = static_cast<int>(cameras.size());
            if (!(getRank(set) > getRank(largestSet)))
                continue;
            set.meanX /= weightSum;
            set.meanY /= weightSum;
            set.meanYawRadians = std::atan2(sinSum, cosSum);
            largestSet = set;
        }

        return largestSet;
    }

    /**
     * A candidate is trusted when it is inside the field, it moved a plausible distance since its camera's previous candidate, its time is
     * covered by odometry, and it comes from several tags, or from one tag with a low ambiguity. When its own frame arrived with it, its
     * camera must also have been close enough to the tags, and the frame's corners must reproject well from the candidate's pose on the floor.
     * A candidate without its frame, such as from a camera that does not report corners, skips those two checks.
     */
    bool ReinitManager::isTrusted(const StoredCandidate &storedCandidate, const LocalizerCore &core) const {
        const PoseCandidate &candidate = storedCandidate.candidate;
        const gtsam::Point3 position = candidate.fieldToRobot.translation();
        if (position.x() < 0 || position.x() > config.fieldLengthMeters || position.y() < 0 || position.y() > config.fieldWidthMeters)
            return false;
        if (!storedCandidate.isPlausible)
            return false;
        if (!core.getOdometryChain().covers(candidate.timeSeconds) || !core.getOdometryChain().covers(core.getLatestTimeSeconds()))
            return false;
        if (storedCandidate.frame.has_value()) {
            const std::optional<double> meanTagDistanceMeters = core.calculateMeanTagDistanceMeters(storedCandidate.frame.value(), candidate.fieldToRobot);
            if (!meanTagDistanceMeters.has_value() || meanTagDistanceMeters.value() > config.reinit.maximumCandidateTagDistanceMeters)
                return false;
            // On a ramp the robot stands above the floor, as high as its candidate says within what the height may vary by.
            const double maximumHeightMeters = config.usesGyroTilt() ? MAXIMUM_HEIGHT_STANDARD_DEVIATIONS * config.gyroTilt.heightStandardDeviationMeters : 0;
            const double heightMeters = std::clamp(candidate.fieldToRobot.z(), -maximumHeightMeters, maximumHeightMeters);
            const gtsam::Pose3 poseOnTheFloor(gtsam::Rot3::Yaw(candidate.fieldToRobot.rotation().yaw()),
                                              gtsam::Point3(candidate.fieldToRobot.x(), candidate.fieldToRobot.y(), heightMeters));
            const std::optional<double> reprojectionErrorPixels = core.calculateReprojectionErrorPixels(
                    storedCandidate.frame.value(), poseOnTheFloor * gtsam::Pose3(core.getTilt(candidate.timeSeconds), gtsam::Point3(0, 0, 0)));
            if (!reprojectionErrorPixels.has_value() || reprojectionErrorPixels.value() > config.reinit.maximumCandidateReprojectionErrorPixels)
                return false;
        }
        return candidate.tagCount >= 2 || (candidate.tagCount == 1 && candidate.ambiguity <= config.reinit.maximumSingleTagAmbiguity);
    }

    bool ReinitManager::isHeadingPlausible(const PoseCandidate &candidate, const LocalizerCore &core) const {
        const std::optional<gtsam::Pose3> graphPose = core.getPoseAt(candidate.timeSeconds);
        return candidate.tagCount >= 2 || !graphPose.has_value() ||
               calculateAngleDifferenceRadians(graphPose->rotation().yaw(), candidate.fieldToRobot.rotation().yaw()) <= config.reinit.singleTagHeadingToleranceRadians;
    }

    std::optional<int> ReinitManager::findSolvedTagID(const StoredCandidate &storedCandidate, const LocalizerCore &core) const {
        std::optional<int> solvedTagID;
        double smallestErrorPixels = std::numeric_limits<double>::infinity();
        for (const TagObservation &tag : storedCandidate.frame->tags) {
            TagFrame frameOfTag = storedCandidate.frame.value();
            frameOfTag.tags = {tag};
            const std::optional<double> errorPixels = core.calculateReprojectionErrorPixels(frameOfTag, storedCandidate.candidate.fieldToRobot);
            if (errorPixels.has_value() && errorPixels.value() < smallestErrorPixels) {
                smallestErrorPixels = errorPixels.value();
                solvedTagID = tag.tagID;
            }
        }
        return solvedTagID;
    }

    void ReinitManager::turnToGraphHeading(StoredCandidate &storedCandidate, const LocalizerCore &core) const {
        PoseCandidate &candidate = storedCandidate.candidate;
        const std::optional<gtsam::Pose3> graphPose = core.getPoseAt(candidate.timeSeconds);
        if (candidate.tagCount != 1 || !storedCandidate.frame.has_value() || !graphPose.has_value())
            return;
        const std::optional<int> tagID = findSolvedTagID(storedCandidate, core);
        if (!tagID.has_value())
            return;

        const gtsam::Point3 fieldToTag = core.getEstimatedQuantities().getTagPose(tagID.value()).translation();
        const gtsam::Rot3 fieldToRobotRotation = gtsam::Rot3::Yaw(graphPose->rotation().yaw()) * core.getTilt(candidate.timeSeconds);
        const gtsam::Point3 robotToTag = candidate.fieldToRobot.transformTo(fieldToTag);
        candidate.fieldToRobot = gtsam::Pose3(gtsam::Rot3::Yaw(graphPose->rotation().yaw()), fieldToTag - fieldToRobotRotation.rotate(robotToTag));
    }

    /**
     * The difference is taken in the graph pose's own frame, like its covariance (GTSAM's tangent order {roll, pitch, yaw, x, y, z}), and only
     * the heading, x and y count, since the robot stays on the floor.
     */
    double ReinitManager::calculateDistanceStandardDeviations(const gtsam::Pose3 &graphPose, const gtsam::Pose3 &newPose, const gtsam::Matrix6 &covariance) {
        const gtsam::Vector6 difference = gtsam::Pose3::Logmap(graphPose.between(newPose));
        const Eigen::Vector3d planarDifference(difference(2), difference(3), difference(4));
        Eigen::Matrix3d planarCovariance;
        const int indices[] = {2, 3, 4};
        for (int row = 0; row < 3; row++)
            for (int column = 0; column < 3; column++)
                planarCovariance(row, column) = covariance(indices[row], indices[column]);
        return std::sqrt(std::max(planarDifference.dot(planarCovariance.ldlt().solve(planarDifference)), 0.0));
    }
}
