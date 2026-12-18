#include "frcgtsamlocalizer/ReinitManager.h"

#include <algorithm>
#include <cmath>
#include <set>

namespace frcgtsamlocalizer {
    namespace {
        /** A cap on the stored candidates, so they stay bounded even if the time stops advancing. */
        constexpr size_t MAXIMUM_CANDIDATES = 1000;

        double calculateAngleDifferenceRadians(double firstRadians, double secondRadians) {
            return std::abs(std::remainder(firstRadians - secondRadians, 2 * 3.14159265358979323846));
        }
    }

    ReinitManager::ReinitManager(const LocalizerConfig &config) : config(config) {
    }

    void ReinitManager::addCandidates(const std::vector<PoseCandidate> &newCandidates) {
        candidates.insert(candidates.end(), newCandidates.begin(), newCandidates.end());
        if (candidates.size() > MAXIMUM_CANDIDATES)
            candidates.erase(candidates.begin(), candidates.end() - MAXIMUM_CANDIDATES);
    }

    std::optional<ReinitManager::Decision> ReinitManager::evaluate(const LocalizerCore &core, bool isRequested) {
        const double currentTimeSeconds = core.getCurrentTimeSeconds();
        candidates.erase(std::remove_if(candidates.begin(), candidates.end(), [&](const PoseCandidate &candidate) {
            return candidate.timeSeconds < currentTimeSeconds - config.reinit.candidateWindowSeconds;
        }), candidates.end());

        if (!config.reinit.isRewindAndReplayEnabled || (!isRequested && core.getHealth() != Health::LOST))
            return std::nullopt;
        if (currentTimeSeconds - lastReinitTimeSeconds < config.reinit.cooldownSeconds)
            return std::nullopt;

        std::vector<PoseCandidate> trustedCandidates;
        for (const PoseCandidate &candidate : candidates)
            if (isTrusted(candidate, core))
                trustedCandidates.push_back(candidate);
        if (trustedCandidates.empty())
            return std::nullopt;

        const double referenceTimeSeconds = std::max_element(trustedCandidates.begin(), trustedCandidates.end(), [](const PoseCandidate &first, const PoseCandidate &second) {
            return first.timeSeconds < second.timeSeconds;
        })->timeSeconds;
        // Each candidate is moved to the reference time with odometry. It keeps its own capture time, which tells how long a set spans.
        for (PoseCandidate &candidate : trustedCandidates)
            candidate.fieldToRobot = candidate.fieldToRobot * core.getOdometryChain().getMotion(candidate.timeSeconds, referenceTimeSeconds);

        const AgreeingSet agreeingSet = findLargestAgreeingSet(trustedCandidates, config.reinit);
        const bool doCandidatesAgree = agreeingSet.candidateCount >= config.reinit.minimumAgreeingCandidates ||
                                       (agreeingSet.cameraCount >= 2 && agreeingSet.candidateCount >= 2);
        if (!doCandidatesAgree)
            return std::nullopt;

        // A reinit corrects the position. The heading comes from the gyro, so the graph's heading is kept, unless the candidates disagree
        // with it over a long enough span that the gyro heading itself must be wrong, for example after a reset with a wrong heading.
        const std::optional<gtsam::Pose3> graphPose = core.getPoseAt(referenceTimeSeconds);
        const bool isHeadingCorrected = graphPose.has_value() &&
                                        calculateAngleDifferenceRadians(graphPose->rotation().yaw(), agreeingSet.meanYawRadians) > config.reinit.headingCorrectionMinimumAngleRadians &&
                                        agreeingSet.latestTimeSeconds - agreeingSet.earliestTimeSeconds >= config.reinit.headingCorrectionMinimumSpanSeconds;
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
        decision.event.agreeingCandidates = agreeingSet.candidateCount;
        decision.event.agreeingCameras = agreeingSet.cameraCount;
        decision.event.isHeadingCorrected = isHeadingCorrected;

        lastReinitTimeSeconds = currentTimeSeconds;
        candidates.clear();
        return decision;
    }

    ReinitManager::AgreeingSet ReinitManager::findLargestAgreeingSet(const std::vector<PoseCandidate> &candidates, const LocalizerConfig::Reinit &config) {
        AgreeingSet largestSet;

        for (const PoseCandidate &center : candidates) {
            AgreeingSet set;
            set.earliestTimeSeconds = center.timeSeconds;
            set.latestTimeSeconds = center.timeSeconds;
            std::set<int> cameras;
            double sinSum = 0, cosSum = 0;
            for (const PoseCandidate &other : candidates) {
                const double distanceMeters = (center.fieldToRobot.translation() - other.fieldToRobot.translation()).head<2>().norm();
                const double angleRadians = calculateAngleDifferenceRadians(center.fieldToRobot.rotation().yaw(), other.fieldToRobot.rotation().yaw());
                if (distanceMeters > config.agreementDistanceMeters || angleRadians > config.agreementAngleRadians)
                    continue;

                set.candidateCount++;
                cameras.insert(other.cameraID);
                set.earliestTimeSeconds = std::min(set.earliestTimeSeconds, other.timeSeconds);
                set.latestTimeSeconds = std::max(set.latestTimeSeconds, other.timeSeconds);
                set.meanX += other.fieldToRobot.x();
                set.meanY += other.fieldToRobot.y();
                sinSum += std::sin(other.fieldToRobot.rotation().yaw());
                cosSum += std::cos(other.fieldToRobot.rotation().yaw());
            }

            if (set.candidateCount <= largestSet.candidateCount)
                continue;
            set.cameraCount = static_cast<int>(cameras.size());
            set.meanX /= set.candidateCount;
            set.meanY /= set.candidateCount;
            set.meanYawRadians = std::atan2(sinSum, cosSum);
            largestSet = set;
        }

        return largestSet;
    }

    /**
     * A candidate is trusted when it is inside the field, its time is covered by odometry, and it comes from several tags, or from one tag
     * with a low ambiguity whose heading fits the graph's (gyro) heading, which rejects the flipped solution. Without a graph pose, a single-tag
     * candidate is never trusted.
     */
    bool ReinitManager::isTrusted(const PoseCandidate &candidate, const LocalizerCore &core) const {
        const gtsam::Point3 position = candidate.fieldToRobot.translation();
        if (position.x() < 0 || position.x() > config.fieldLengthMeters || position.y() < 0 || position.y() > config.fieldWidthMeters)
            return false;
        if (!core.getOdometryChain().covers(candidate.timeSeconds) || !core.getOdometryChain().covers(core.getLatestTimeSeconds()))
            return false;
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
}
