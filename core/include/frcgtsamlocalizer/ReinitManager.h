#pragma once

#include "frcgtsamlocalizer/LocalizerConfig.h"
#include "frcgtsamlocalizer/LocalizerCore.h"
#include "frcgtsamlocalizer/LocalizerTypes.h"

#include <limits>
#include <optional>
#include <vector>

namespace frcgtsamlocalizer {
    /**
     * Decides when to rebuild the graph from pose candidates: step 4 of the spec's escalation ladder ("rewind and replay").
     * Step 1 (the robust loss and the frame gate) lives in the core. Steps 2, 3 and 5 are not built yet, per the spec, until logs show a need.
     * <p>
     * A rebuild needs the health to be LOST or a reinit request, plus a set of trusted candidates that agree with each other.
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

        void addCandidates(const std::vector<PoseCandidate> &newCandidates);

        /**
         * @param core          the graph, for its health, its odometry and its poses
         * @param isRequested   whether a reinit was requested, for example by a driver button
         * @return the pose and time to rebuild from, or nothing
         */
        std::optional<Decision> evaluate(const LocalizerCore &core, bool isRequested);

    private:
        struct AgreeingSet {
            int candidateCount = 0;
            int cameraCount = 0;
            double meanX = 0;
            double meanY = 0;
            double meanYawRadians = 0;
            /** The capture times of the set's earliest and latest candidates. */
            double earliestTimeSeconds = 0;
            double latestTimeSeconds = 0;
        };

        /**
         * Finds the largest set of candidates that agree with one another, after moving every candidate to the reference time with odometry.
         */
        static AgreeingSet findLargestAgreeingSet(const std::vector<PoseCandidate> &candidates, const LocalizerConfig::Reinit &config);

        bool isTrusted(const PoseCandidate &candidate, const LocalizerCore &core) const;

        const LocalizerConfig config;
        std::vector<PoseCandidate> candidates;
        double lastReinitTimeSeconds = -std::numeric_limits<double>::infinity();
    };
}
