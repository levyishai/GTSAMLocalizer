#pragma once

#include "gtsamlocalizer/EstimatedQuantities.h"
#include "gtsamlocalizer/LocalizerConfig.h"
#include "gtsamlocalizer/LocalizerTypes.h"
#include "gtsamlocalizer/OdometryChain.h"
#include "gtsamlocalizer/OrderedFixedLagSmoother.h"

#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <array>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <vector>

namespace gtsamlocalizer {
    /**
     * The factor graph and its smoother.
     * <p>
     * Robot poses are variables on a fixed time grid. Odometry links each grid pose to the next, and every pose is held on the flat floor.
     * A tag frame is attached to the grid pose just before its capture time, with the odometry between them, so a frame that arrives late
     * corrects the pose at its own time, and the smoother carries that correction to every pose after it.
     * <p>
     * The core assumes its inputs are valid, and it reads no clock, file or random number, so the same batches always give the same results.
     */
    class LocalizerCore {
    public:
        /**
         * Builds a graph's smoother from its lag, in seconds, and its iSAM2 parameters.
         */
        using SmootherFactory = std::function<std::unique_ptr<OrderedFixedLagSmoother>(double, const gtsam::ISAM2Params &)>;

        /**
         * @param config          the config
         * @param carryOver       what an earlier graph learned about the estimated quantities, or nothing to start from the config
         * @param smootherFactory builds the smoother of every graph the core starts, or nothing for the smoother itself. A factory can
         *                        give a smoother that also checks or records its updates.
         */
        explicit LocalizerCore(const LocalizerConfig &config, std::optional<EstimatedQuantities::CarryOver> carryOver = std::nullopt,
                               SmootherFactory smootherFactory = nullptr);

        /**
         * Adds a batch's odometry, resets and tag frames, and runs one smoother update.
         *
         * @param batch        the batch, with valid inputs only
         * @param frameReports the reports of the frames decided in this call are added here
         */
        void process(const CycleBatch &batch, std::vector<FrameReport> &frameReports);

        /**
         * Fills the result's pose, covariance, health and graph size.
         */
        void fillResult(CycleResult &result) const;

        bool isInitialized() const;

        /**
         * @return the robot's pose at an earlier time inside the smoother's window, or nothing if the time is not inside it
         */
        std::optional<gtsam::Pose3> getPoseAt(double timeSeconds) const;

        /**
         * @return the newest time the core knows about: the newest odometry, or zero before any odometry
         */
        double getLatestTimeSeconds() const;

        /**
         * @return the robot clock now: the newest of the newest odometry and the newest batch's cycle time. Unlike the odometry time, it keeps
         * advancing when odometry stops, so health still degrades.
         */
        double getCurrentTimeSeconds() const;

        Health getHealth() const;

        const OdometryChain &getOdometryChain() const;

        /**
         * @return the covariance of the newest pose, as in {@link fillResult}, or nothing before the graph starts
         */
        std::optional<gtsam::Matrix6> getLatestPoseCovariance() const;

        /**
         * Projects a frame's known tags from a robot pose, with the current tag poses and camera, and compares them with the detected corners.
         *
         * @param frame        the frame
         * @param fieldToRobot the robot's pose at the frame's capture time
         * @return the RMS pixel error, or nothing if the camera is unknown, no tag is known, or a corner cannot be projected
         */
        std::optional<double> calculateReprojectionErrorPixels(const TagFrame &frame, const gtsam::Pose3 &fieldToRobot) const;

        /**
         * @return the mean distance from the camera, at the robot pose, to the frame's known tags, or nothing if the camera or every tag is unknown
         */
        std::optional<double> calculateMeanTagDistanceMeters(const TagFrame &frame, const gtsam::Pose3 &fieldToRobot) const;

        /**
         * Solves what is still pending, then returns what this graph learned, for a graph that replaces it.
         */
        EstimatedQuantities::CarryOver createCarryOver();

        /**
         * @return every quantity's current value, with the joint covariance of the estimated ones. It changes nothing, so calling it does not
         * change what a replay computes. Factors added since the last smoother update are not in it yet.
         */
        MapState exportMap() const;

        /**
         * Updates the smoother with what was added since the last update, which with estimated quantities may be up to an update interval.
         */
        void solvePending();

        /**
         * Solves the whole graph in the smoother's window again, as one batch, to convergence, and returns the quantities from that solve with
         * their joint covariance. The smoother itself is left as it is (what is pending is solved first). The live smoother stops short of
         * full convergence by design: it relinearizes a variable only after it moved far. Offline tools use this with a window that holds a
         * whole log, for the hindsight solve.
         *
         * The smoother's marginal factors, from the poses that left its window, are linear and hold no linearization point; the batch solve
         * gives them the smoother's own, at which the smoother reads them, so they keep their error and follow the solve as it moves.
         *
         * @param maximumIterations the most solver iterations
         * @param summary           when given, set to how the solve went
         * @return the map, or nothing when nothing is estimated or the graph has not started
         */
        std::optional<MapState> refineMap(int maximumIterations, RefineSummary *summary = nullptr);

        /**
         * @return the graph's factors for a batch solve: the nonlinear ones as they are, and each linear one without a linearization point
         * given the one in the values, at which it is read
         */
        static gtsam::NonlinearFactorGraph withLinearizationPoints(const gtsam::NonlinearFactorGraph &factors, const gtsam::Values &linearizationPoint);

        /**
         * Takes over the robot's state from a graph this one replaces, as when the map is frozen: the odometry history, the frames waiting for
         * it, a pending reset, and the pose and covariance at the newest grid pose, from which this graph starts.
         */
        void continueFrom(const LocalizerCore &previous);

        /**
         * @return the robot's motion between two times the odometry covers, with the odometry scale applied
         */
        gtsam::Pose3 getMotion(double fromTimeSeconds, double toTimeSeconds) const;

        /**
         * @return the estimation report now, whatever the report interval
         */
        EstimationReport createEstimationReport() const;

        const EstimatedQuantities &getEstimatedQuantities() const;

        /**
         * The gate's chi-square of a frame whose only uncertain inputs are N: the robot pose (6), and its capture time (a seventh) when
         * the camera's timestamps are uncertain.
         *
         * @param GtG                the sum over the frame's pixel values of G^T G, with G the derivative of the pixels by the inputs
         * @param Gtr                the sum of G^T r, with r the residuals
         * @param squaredResidualSum r^T r
         * @param covariance         the inputs' covariance
         * @return r^T S^-1 r with S = G C G^T + sigma^2 I; defined for N = 6 and 7
         */
        template<int N>
        static double calculateWoodburyChiSquare(const Eigen::Matrix<double, N, N> &GtG, const Eigen::Matrix<double, N, 1> &Gtr,
                                                 double squaredResidualSum, const Eigen::Matrix<double, N, N> &covariance,
                                                 double pixelStandardDeviation);

    private:
        void tryInitializeFromPendingReset();

        void initialize(const PoseReset &reset);

        void initialize(double timeSeconds, const gtsam::Pose3 &fieldToRobot, const gtsam::Matrix6 &covariance);

        void addPosesUpToLatestOdometry();

        /**
         * Decides on a frame: rejects it, accepts it and adds its corner factors, or keeps it waiting for odometry to catch up with it.
         *
         * @return the frame's report, or nothing while it waits
         */
        std::optional<FrameReport> handleFrame(const TagFrame &frame);

        /**
         * @return the covariance of a frame's predicted pixels, which the chi-square gate measures the residuals against
         */
        Eigen::MatrixXd calculateInnovationCovariance(int cameraID, double keyTimeSeconds, const std::vector<const TagObservation *> &tags,
                                                      const Eigen::MatrixXd &residualsByPose, const Eigen::MatrixXd &residualsByTag,
                                                      bool hasVariableTag,
                                                      const FactorSlot<gtsam::Pose3> &mountSlot, const Eigen::MatrixXd &residualsByMount,
                                                      const FactorSlot<CameraModel::Intrinsics> &intrinsicsSlot,
                                                      const Eigen::MatrixXd &residualsByIntrinsics, const FactorSlot<double> &timeOffsetSlot,
                                                      const Eigen::MatrixXd &residualsByTime) const;

        /**
         * @return the covariance of the pose at a key's time that the gate measures a frame against
         */
        gtsam::Matrix6 getGatePoseCovariance(double keyTimeSeconds) const;

        /**
         * @return the pose covariance at a time, from the cached one and the odometry since
         */
        gtsam::Matrix6 getPoseCovarianceAt(double timeSeconds) const;

        /** Recalculates the lens model's valid radius of each camera whose intrinsics are estimated, which move with the estimate. */
        void updateCameraMaximumNormalizedRadii();

        void recordTagObservations(const std::vector<const TagObservation *> &tags, const double *tagSquaredErrors,
                                   const gtsam::Pose3 &fieldToCamera, double timeSeconds);

        void updateSmoother();

        bool isSmootherUpdateDue() const;

        /**
         * @return the odometry motion with its translation scaled by the current odometry scale
         */
        gtsam::Pose3 scaleMotion(const gtsam::Pose3 &motion) const;

        gtsam::Pose3 getPoseKeyEstimate(int64_t keyIndex) const;

        bool isPoseKeyInWindow(int64_t keyIndex) const;

        double getKeyTimeSeconds(int64_t keyIndex) const;

        int64_t getFirstKeyIndex(double resetTimeSeconds) const;

        int64_t getKeyIndexAtOrBefore(double timeSeconds) const;

        double getSecondsSinceLastAcceptedFrame() const;

        const LocalizerConfig config;
        const double keyPeriodSeconds;
        const SmootherFactory smootherFactory;
        EstimatedQuantities quantities;
        std::optional<EstimationReport> estimationReport;
        double lastEstimationReportTimeSeconds = -std::numeric_limits<double>::infinity();
        std::map<int, std::array<Eigen::Vector3d, 4>> tagCornersInTagFrame;
        std::map<int, double> cameraMaximumNormalizedRadii;
        gtsam::SharedNoiseModel planarNoise;

        OdometryChain odometryChain;
        double latestCycleTimeSeconds = 0;
        std::unique_ptr<OrderedFixedLagSmoother> smoother;
        gtsam::NonlinearFactorGraph newFactors;
        gtsam::Values newValues;
        gtsam::FixedLagSmoother::KeyTimestampMap newTimestamps;
        bool hasUpdatedSmoother = false;
        double lastSmootherUpdateKeyTimeSeconds = 0;

        std::optional<PoseReset> pendingReset;
        std::vector<TagFrame> framesWaitingForOdometry;

        bool isCoreInitialized = false;
        int64_t firstKeyIndex = 0;
        int64_t lastKeyIndex = 0;
        gtsam::Pose3 lastKeyEstimate;
        gtsam::Matrix6 initialCovariance = gtsam::Matrix6::Identity();
        bool hasKeyCovariance = false;
        bool isKeyCovarianceStale = false;
        gtsam::Matrix6 keyCovariance = gtsam::Matrix6::Zero();
        double keyCovarianceTimeSeconds = 0;
        double lastAcceptedFrameTimeSeconds = 0;
    };
}
