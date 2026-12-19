#pragma once

#include "frcgtsamlocalizer/LocalizerConfig.h"
#include "frcgtsamlocalizer/LocalizerTypes.h"
#include "frcgtsamlocalizer/OdometryChain.h"

#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <vector>

namespace frcgtsamlocalizer {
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
        explicit LocalizerCore(const LocalizerConfig &config);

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

    private:
        void tryInitializeFromPendingReset();

        void initialize(const PoseReset &reset);

        void addPosesUpToLatestOdometry();

        /**
         * Decides on a frame: rejects it, accepts it and adds its corner factors, or keeps it waiting for odometry to catch up with it.
         *
         * @return the frame's report, or nothing while it waits
         */
        std::optional<FrameReport> handleFrame(const TagFrame &frame);

        void updateSmoother();

        gtsam::Pose3 getPoseKeyEstimate(int64_t keyIndex) const;

        bool isPoseKeyInWindow(int64_t keyIndex) const;

        double getKeyTimeSeconds(int64_t keyIndex) const;

        int64_t getFirstKeyIndex(double resetTimeSeconds) const;

        int64_t getKeyIndexAtOrBefore(double timeSeconds) const;

        double getSecondsSinceLastAcceptedFrame() const;

        const LocalizerConfig config;
        const double keyPeriodSeconds;
        std::map<int, std::array<Eigen::Vector3d, 4>> tagCornersInTagFrame;
        std::map<int, double> cameraMaximumNormalizedRadii;

        OdometryChain odometryChain;
        double latestCycleTimeSeconds = 0;
        std::unique_ptr<gtsam::IncrementalFixedLagSmoother> smoother;
        gtsam::NonlinearFactorGraph newFactors;
        gtsam::Values newValues;
        gtsam::FixedLagSmoother::KeyTimestampMap newTimestamps;

        std::optional<PoseReset> pendingReset;
        std::vector<TagFrame> framesWaitingForOdometry;

        bool isCoreInitialized = false;
        int64_t firstKeyIndex = 0;
        int64_t lastKeyIndex = 0;
        gtsam::Pose3 lastKeyEstimate;
        gtsam::Matrix6 initialCovariance = gtsam::Matrix6::Identity();
        bool hasKeyCovariance = false;
        gtsam::Matrix6 keyCovariance = gtsam::Matrix6::Zero();
        double keyCovarianceTimeSeconds = 0;
        double lastAcceptedFrameTimeSeconds = 0;
    };
}
