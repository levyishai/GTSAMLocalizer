#pragma once

#include "gtsamlocalizer/LocalizerConfig.h"
#include "gtsamlocalizer/LocalizerCore.h"
#include "gtsamlocalizer/LocalizerTypes.h"

#include <limits>
#include <optional>
#include <vector>

namespace gtsamlocalizer {
    /**
     * Decides when to rebuild the graph from pose candidates ("rewind and replay"), for when the pose itself is wrong. A single bad frame
     * never gets here: the core's robust loss and frame gate reject it. Softer recoveries, such as widening the gate or pulling the pose
     * gently toward the candidates, are not implemented.
     * <p>
     * A rebuild needs the health to be LOST, frames that keep contradicting the pose, or a reinit request, plus a set of trusted candidates
     * that agree with each other. This is also how the localizer starts when it was never given a pose, from several tags at once or from
     * different tags one at a time.
     * The manager only reads its inputs and the core's state, both of which come from logged inputs, so replay stays deterministic.
     */
    class ReinitManager {
    public:
        struct Decision {
            double timeSeconds = 0;
            gtsam::Pose3 fieldToRobot;
            ReinitEvent event;
        };

        explicit ReinitManager(const LocalizerConfig &config);

        /**
         * Takes over a config that changed during the run, as when the map is frozen. The stored candidates are kept.
         */
        void setConfig(const LocalizerConfig &newConfig);

        /**
         * Stores a batch's candidates. Each is paired with its own frame when the batch has it (the same camera and capture time), so it can
         * be checked against its corners.
         *
         * @param newCandidates the batch's candidates
         * @param frames        the batch's tag frames
         */
        void addCandidates(const std::vector<PoseCandidate> &newCandidates, const std::vector<TagFrame> &frames);

        /**
         * @param core          the graph, for its health, its odometry and its poses
         * @param isRequested   whether a reinit was requested, for example by a driver button
         * @return the pose and time to rebuild from, or nothing
         */
        std::optional<Decision> evaluate(const LocalizerCore &core, bool isRequested);

        /**
         * @return whether a candidate is a plausible distance from an earlier candidate: at most as far as the robot can drive in the time
         * between them, plus the margin. A candidate is plausible when its camera has no earlier stored candidate, or one it can be reached from.
         */
        static bool isPlausibleMotion(const PoseCandidate &previous, const PoseCandidate &candidate, double maximumSpeedMetersPerSecond,
                                      double marginMeters);

    private:
        struct StoredCandidate {
            PoseCandidate candidate;
            std::optional<TagFrame> frame;
            bool isPlausible = true;
        };

        struct AgreeingSet {
            int candidateCount = 0;
            int cameraCount = 0;
            double meanX = 0;
            double meanY = 0;
            double meanYawRadians = 0;
            /** The capture times of the set's earliest and latest candidates. */
            double earliestTimeSeconds = 0;
            double latestTimeSeconds = 0;
            /** The indices of the set's candidates in the list it was found in. */
            std::vector<size_t> candidateIndices;
        };

        /**
         * Finds the largest set of candidates that agree with one another, after moving every candidate to the reference time with odometry.
         *
         * @param candidates             the candidates, moved
         * @param odometryDistanceMeters how far the odometry moved each one, when the odometry is in doubt: two candidates may then differ by
         *                               the difference of theirs too, and the less one was moved, the more it counts in the set's pose.
         *                               Empty when the odometry is trusted
         */
        static AgreeingSet findLargestAgreeingSet(const std::vector<PoseCandidate> &candidates, const std::vector<double> &odometryDistanceMeters,
                                                  const LocalizerConfig::Reinit &config);

        /**
         * @return whether the candidate's heading fits the graph's, which comes from the gyro, so it is not a single tag's flipped solution.
         * True for a candidate of several tags, and when there is no graph pose
         */
        bool isHeadingPlausible(const PoseCandidate &candidate, const LocalizerCore &core) const;

        /**
         * A candidate does not say which tag it was solved from, and its frame may hold several. Its own tag is the one whose corners it
         * explains best.
         *
         * @return the ID of the tag a single-tag candidate with a frame was solved from, or nothing if it explains none of the frame's tags
         */
        std::optional<int> findSolvedTagID(const StoredCandidate &storedCandidate, const LocalizerCore &core) const;

        /**
         * A tag's direction and distance are measured far better than its rotation, which a single tag's candidate takes the robot's heading
         * from. This turns such a candidate around its tag until its heading is the graph's, which comes from the gyro.
         */
        void turnToGraphHeading(StoredCandidate &storedCandidate, const LocalizerCore &core) const;

        bool isTrusted(const StoredCandidate &storedCandidate, const LocalizerCore &core) const;

        /**
         * @return whether the cameras have seen tags for a while, and none where the pose expects them: the pose is wrong, or, far less
         * often, the tags they see were moved
         */
        bool isPoseContradicted(const LocalizerCore &core) const;

        /**
         * @return whether the candidates were solved from at least two different tags, which are not all wrong in the same way
         */
        bool areFromDifferentTags(const std::vector<const StoredCandidate *> &agreeingCandidates, const LocalizerCore &core) const;

        /**
         * @return the distance between the graph's pose and the new pose, in the graph's standard deviations of x, y and heading
         */
        static double calculateDistanceStandardDeviations(const gtsam::Pose3 &graphPose, const gtsam::Pose3 &newPose, const gtsam::Matrix6 &covariance);

        LocalizerConfig config;
        std::vector<StoredCandidate> candidates;
        double lastReinitTimeSeconds = -std::numeric_limits<double>::infinity();
    };
}
