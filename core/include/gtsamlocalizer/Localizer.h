#pragma once

#include "gtsamlocalizer/LocalizerConfig.h"
#include "gtsamlocalizer/LocalizerCore.h"
#include "gtsamlocalizer/LocalizerTypes.h"
#include "gtsamlocalizer/MapState.h"
#include "gtsamlocalizer/ReinitManager.h"

#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer {
    /**
     * The localizer's entry point. It is synchronous and starts no threads: each call to process takes one robot loop cycle's batch, solves
     * it, and returns the result. It is not thread-safe, so call it from one thread at a time.
     * <p>
     * It drops invalid inputs and counts them, keeps a few seconds of batches so it can rebuild its graph from a trusted pose (rewind and
     * replay), and decides when to do that. It reads no clock, file or random number, so the same batches always give the same results.
     * <p>
     * No exception leaves it. An exception inside puts it in FAULT: from then on it only returns FAULT results, until a new one is created.
     */
    class Localizer {
    public:
        /**
         * Creates a localizer. An invalid config puts it straight into FAULT, with the reason as the fault message.
         *
         * @param config the config
         * @param map    a saved map to start from: its values replace the config's, and each quantity the map estimated that is estimated
         *               again starts from what the map learned. A FIXED quantity is a constant at the map's value.
         */
        explicit Localizer(const LocalizerConfig &config, const std::optional<MapState> &map = std::nullopt);

        /**
         * Processes one cycle's batch. Batches must come in cycle order. It never throws: invalid inputs are dropped and counted in the
         * result, and an internal failure gives a FAULT result.
         *
         * @param batch the cycle's inputs, with every time in seconds on the clock the odometry uses
         * @return the result of this batch
         */
        CycleResult process(const CycleBatch &batch);

        /**
         * @return the robot's pose at an earlier time inside the smoother's window, or nothing
         */
        std::optional<gtsam::Pose3> getPoseAt(double timeSeconds) const;

        /**
         * @return the tilt a camera's pose has at an earlier time on top of the robot's pose, by the gyro: a camera is at the robot's pose,
         * times this, times its mount. Level without LocalizerConfig::GyroTilt::isEnabled, or at a time the odometry does not cover
         */
        gtsam::Rot3 getTiltAt(double timeSeconds) const;

        bool isFaulted() const;

        const std::string &getFaultMessage() const;

        /**
         * @return warnings about the config, such as estimated quantities that trade off against each other
         */
        std::vector<std::string> getConfigWarnings() const;

        /**
         * @return the estimation report now, whatever the report interval, or an empty report when faulted
         */
        EstimationReport createEstimationReport() const;

        /**
         * @return every quantity's current value with the joint covariance of the estimated ones, to save with MapFile; after a freeze, the
         * map as it was frozen; empty when faulted. It changes nothing, so calling it does not change what a replay computes.
         */
        MapState exportMap() const;

        /**
         * For offline tools: solves the whole graph in the smoother's window again, as one batch, to convergence, and returns the quantities
         * from that solve, as {@link exportMap} returns them. With a window that holds a whole log, this is the hindsight solve of every
         * estimated quantity. The localizer's own estimates are left as they are, except that what was pending is solved first, so a replay
         * that calls it can differ from one that does not.
         *
         * @param maximumIterations the most solver iterations
         * @param summary           when given, set to how the solve went
         * @return the map, or nothing when nothing is estimated, the graph has not started, the localizer is faulted or the solve fails; when
         * solving what was pending fails, the localizer faults, as a cycle that failed would
         */
        std::optional<MapState> refineMap(int maximumIterations = 20, RefineSummary *summary = nullptr);

    private:
        /**
         * @return an empty string if the config is valid, or the reason it is not
         */
        static std::string findConfigError(const LocalizerConfig &config);

        static std::vector<std::string> findConfigWarnings(const LocalizerConfig &config);

        /**
         * Drops invalid inputs and counts them, limits the standard deviations, bridges short odometry gaps, and drops resets older than the
         * odometry history.
         *
         * @param batch                     the batch as it arrived
         * @param hasOdometryTimeJumped     set to whether the odometry time jumped too far to bridge, in which case the returned batch only
         *                                  has the odometry after the jump
         * @return the batch with valid inputs only
         */
        CycleBatch removeInvalidInputs(const CycleBatch &batch, bool &hasOdometryTimeJumped);

        /**
         * @return a step for an odometry gap: no measured motion, with standard deviations as large as the robot could move in the gap
         */
        OdometryStep createOdometryGapStep(double startTimeSeconds, double endTimeSeconds) const;

        PoseStandardDeviations limitStandardDeviations(const PoseStandardDeviations &standardDeviations) const;

        /**
         * Throws the graph and the buffers away, after a jump of the odometry time. The localizer then has no pose until a reset or a reinit.
         */
        void startOver();

        bool isValid(const OdometryStep &step) const;

        bool isValid(const PoseReset &reset) const;

        bool isValid(const TagFrame &frame) const;

        bool isValid(const PoseCandidate &candidate) const;

        bool isValid(const gtsam::Pose3 &pose) const;

        bool isValid(const PoseStandardDeviations &standardDeviations) const;

        void addToRewindBuffer(const CycleBatch &batch);

        /**
         * Rebuilds the graph from the decision's pose: a new core gets every buffered batch again, through the normal input path,
         * with a reset at the decision's time added to the batch whose odometry reaches that time. Batches before that one give only their
         * odometry, which keeps a reinit cycle cheap.
         */
        void rewindAndReplay(const ReinitManager::Decision &decision);

        /**
         * Fixes every estimated quantity at its current estimate, in a new graph that takes over the robot's odometry and pose.
         */
        void freezeMap();

        void enterFault(const std::string &message);

        /** The config, which freezing the map changes. */
        LocalizerConfig config;
        /** The map as it was when it was frozen, which exportMap returns from then on. */
        std::optional<MapState> frozenMap;
        std::unique_ptr<LocalizerCore> core;
        std::unique_ptr<ReinitManager> reinitManager;
        std::deque<CycleBatch> rewindBuffer;
        InputProblemCounts inputProblemCounts;
        double lastOdometryEndTimeSeconds = 0;
        /** The gyro's roll and pitch of the newest step, which a bridged gap keeps. */
        double lastGyroRollRadians = std::numeric_limits<double>::quiet_NaN();
        double lastGyroPitchRadians = std::numeric_limits<double>::quiet_NaN();
        bool hasOdometry = false;
        /**
         * A reset that cannot be placed yet: it arrived before any odometry, or while a step far away in time waited to show whether the
         * clock changed. It is held until then, so its age can be checked against the right odometry.
         */
        std::optional<PoseReset> resetWaitingForOdometry;
        /** A step far in time from the rest of the odometry. The next step decides whether it is a clock change or a bad sample. */
        std::optional<OdometryStep> timeJumpStep;
        /** How long the steps dropped for overlapping earlier odometry lasted, since the last accepted step. Their motion is unknown. */
        double droppedOverlapSeconds = 0;
        /** Evidence for the next reinit event. */
        int acceptedFramesSinceReinit = 0;
        int rejectedFramesSinceReinit = 0;
        int reinitCount = 0;
        bool isLocalizerFaulted = false;
        std::string faultMessage;
    };
}
