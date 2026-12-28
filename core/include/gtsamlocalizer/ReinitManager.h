/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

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
     * A rebuild needs the health to be LOST or a reinit request, plus a set of trusted candidates that agree with each other. This is also
     * how the localizer starts when it was never given a pose.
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
         */
        static AgreeingSet findLargestAgreeingSet(const std::vector<PoseCandidate> &candidates, const LocalizerConfig::Reinit &config);

        bool isTrusted(const StoredCandidate &storedCandidate, const LocalizerCore &core) const;

        /**
         * @return the distance between the graph's pose and the new pose, in the graph's standard deviations of x, y and heading
         */
        static double calculateDistanceStandardDeviations(const gtsam::Pose3 &graphPose, const gtsam::Pose3 &newPose, const gtsam::Matrix6 &covariance);

        const LocalizerConfig config;
        std::vector<StoredCandidate> candidates;
        double lastReinitTimeSeconds = -std::numeric_limits<double>::infinity();
    };
}
