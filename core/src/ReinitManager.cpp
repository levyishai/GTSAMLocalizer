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

        double calculateAngleDifferenceRadians(double firstRadians, double secondRadians) {
            return std::abs(std::remainder(firstRadians - secondRadians, 2 * 3.14159265358979323846));
        }
    }

    ReinitManager::ReinitManager(const LocalizerConfig &config) : config(config) {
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
            if (!isTrusted(storedCandidate, core))
                continue;
            trustedCandidates.push_back(storedCandidate.candidate);
            trustedStoredCandidates.push_back(&storedCandidate);
        }
        if (trustedCandidates.empty())
            return std::nullopt;
        const std::vector<PoseCandidate> receivedCandidates = trustedCandidates;

        const double referenceTimeSeconds = std::max_element(trustedCandidates.begin(), trustedCandidates.end(), [](const PoseCandidate &first, const PoseCandidate &second) {
            return first.timeSeconds < second.timeSeconds;
        })->timeSeconds;
        // Each candidate is moved to the reference time with odometry. It keeps its own capture time, which tells how long a set spans.
        for (PoseCandidate &candidate : trustedCandidates)
            candidate.fieldToRobot = candidate.fieldToRobot * core.getMotion(candidate.timeSeconds, referenceTimeSeconds);

        const AgreeingSet agreeingSet = findLargestAgreeingSet(trustedCandidates, config.reinit);
        const bool doCandidatesAgree = agreeingSet.candidateCount >= config.reinit.minimumAgreeingCandidates ||
                                       (agreeingSet.cameraCount >= 2 && agreeingSet.candidateCount >= 2);
        if (!doCandidatesAgree)
            return std::nullopt;
        if (!isRecoveryDue) {
            std::vector<const StoredCandidate *> agreeingCandidates;
            for (const size_t index : agreeingSet.candidateIndices)
                agreeingCandidates.push_back(trustedStoredCandidates[index]);
            if (!areFromDifferentTags(agreeingCandidates))
                return std::nullopt;
        }

        // A reinit corrects the position. The heading comes from the gyro, so the graph's heading is kept, unless the candidates disagree
        // with it over a long enough span that the gyro heading itself must be wrong, for example after a reset with a wrong heading.
        const std::optional<gtsam::Pose3> graphPose = core.getPoseAt(referenceTimeSeconds);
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
            decision.event.candidates.push_back(receivedCandidates[index]);
        decision.event.isHeadingCorrected = isHeadingCorrected;

        lastReinitTimeSeconds = currentTimeSeconds;
        candidates.clear();
        return decision;
    }

    bool ReinitManager::isPoseContradicted(const LocalizerCore &core) const {
        return core.isInitialized() && core.getSecondsSinceLastAcceptedFrame() >= config.reinit.contradictionSeconds &&
               core.getContradictingFrameCount() >= MINIMUM_CONTRADICTING_FRAMES;
    }

    bool ReinitManager::areFromDifferentTags(const std::vector<const StoredCandidate *> &agreeingCandidates) const {
        std::set<int> tagIDs;
        for (const StoredCandidate *storedCandidate : agreeingCandidates) {
            if (storedCandidate->candidate.tagCount >= 2)
                return true;
            if (!storedCandidate->frame.has_value())
                continue;
            for (const TagObservation &tag : storedCandidate->frame->tags)
                if (config.tags.count(tag.tagID) > 0)
                    tagIDs.insert(tag.tagID);
        }
        return tagIDs.size() >= 2;
    }

    ReinitManager::AgreeingSet ReinitManager::findLargestAgreeingSet(const std::vector<PoseCandidate> &candidates, const LocalizerConfig::Reinit &config) {
        AgreeingSet largestSet;
        // An eligible set beats one that is not; then the set with more candidates, then the one seen by more cameras.
        const auto getRank = [&](const AgreeingSet &agreeingSet) {
            const bool isEligible = agreeingSet.candidateCount >= config.minimumAgreeingCandidates ||
                                    (agreeingSet.cameraCount >= 2 && agreeingSet.candidateCount >= 2);
            return std::make_tuple(isEligible, agreeingSet.candidateCount, agreeingSet.cameraCount);
        };

        for (const PoseCandidate &center : candidates) {
            AgreeingSet set;
            set.earliestTimeSeconds = center.timeSeconds;
            set.latestTimeSeconds = center.timeSeconds;
            std::set<int> cameras;
            double sinSum = 0, cosSum = 0;
            for (size_t otherIndex = 0; otherIndex < candidates.size(); otherIndex++) {
                const PoseCandidate &other = candidates[otherIndex];
                const double distanceMeters = (center.fieldToRobot.translation() - other.fieldToRobot.translation()).head<2>().norm();
                const double angleRadians = calculateAngleDifferenceRadians(center.fieldToRobot.rotation().yaw(), other.fieldToRobot.rotation().yaw());
                if (distanceMeters > config.agreementDistanceMeters || angleRadians > config.agreementAngleRadians)
                    continue;

                set.candidateIndices.push_back(otherIndex);
                set.candidateCount++;
                cameras.insert(other.cameraID);
                set.earliestTimeSeconds = std::min(set.earliestTimeSeconds, other.timeSeconds);
                set.latestTimeSeconds = std::max(set.latestTimeSeconds, other.timeSeconds);
                set.meanX += other.fieldToRobot.x();
                set.meanY += other.fieldToRobot.y();
                sinSum += std::sin(other.fieldToRobot.rotation().yaw());
                cosSum += std::cos(other.fieldToRobot.rotation().yaw());
            }

            set.cameraCount = static_cast<int>(cameras.size());
            if (!(getRank(set) > getRank(largestSet)))
                continue;
            set.meanX /= set.candidateCount;
            set.meanY /= set.candidateCount;
            set.meanYawRadians = std::atan2(sinSum, cosSum);
            largestSet = set;
        }

        return largestSet;
    }

    /**
     * A candidate is trusted when it is inside the field, it moved a plausible distance since its camera's previous candidate, its time is
     * covered by odometry, and it comes from several tags, or from one tag with a low ambiguity whose heading fits the graph's (gyro) heading,
     * which rejects the flipped solution. Without a graph pose, a single-tag candidate is never trusted. When its own frame arrived with it,
     * its camera must also have been close enough to the tags, and the frame's corners must reproject well from the candidate's pose on the
     * floor. A candidate without its frame, such as from a camera that does not report corners, skips those two checks.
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
            const double maximumHeightMeters = config.gyroTilt.isEnabled ? MAXIMUM_HEIGHT_STANDARD_DEVIATIONS * config.gyroTilt.heightStandardDeviationMeters : 0;
            const double heightMeters = std::clamp(candidate.fieldToRobot.z(), -maximumHeightMeters, maximumHeightMeters);
            const gtsam::Pose3 poseOnTheFloor(gtsam::Rot3::Yaw(candidate.fieldToRobot.rotation().yaw()),
                                              gtsam::Point3(candidate.fieldToRobot.x(), candidate.fieldToRobot.y(), heightMeters));
            const std::optional<double> reprojectionErrorPixels = core.calculateReprojectionErrorPixels(
                    storedCandidate.frame.value(), poseOnTheFloor * gtsam::Pose3(core.getTilt(candidate.timeSeconds), gtsam::Point3(0, 0, 0)));
            if (!reprojectionErrorPixels.has_value() || reprojectionErrorPixels.value() > config.reinit.maximumCandidateReprojectionErrorPixels)
                return false;
        }
        if (candidate.tagCount >= 2)
            return true;
        if (candidate.tagCount < 1 || candidate.ambiguity > config.reinit.maximumSingleTagAmbiguity)
            return false;

        // Without a graph pose there is no gyro heading to tell a single tag's two solutions apart, and flipped solutions repeat, so they
        // could agree with each other: only multi-tag candidates can start a graph.
        const std::optional<gtsam::Pose3> graphPose = core.getPoseAt(candidate.timeSeconds);
        return graphPose.has_value() &&
               calculateAngleDifferenceRadians(graphPose->rotation().yaw(), candidate.fieldToRobot.rotation().yaw()) <= config.reinit.singleTagHeadingToleranceRadians;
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
