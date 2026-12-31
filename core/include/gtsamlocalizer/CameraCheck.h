#pragma once

#include "gtsamlocalizer/CameraModel.h"
#include "gtsamlocalizer/LocalizerConfig.h"
#include "gtsamlocalizer/LocalizerTypes.h"
#include <Eigen/Core>
#include <array>
#include <deque>
#include <limits>
#include <map>
#include <vector>

namespace gtsamlocalizer {
    /**
     * Notices a camera that was turned on its mount, by a hit for example, from its angle alone.
     * <p>
     * The gyro and the flat floor say how the robot is turned, whatever its position is. So when one camera's tags suddenly say that it looks
     * another way, the camera turned: a push or a slip moves the robot, but does not turn a camera against the gyro. Every camera is compared
     * with what it showed before, so a mount that was always a little off does not count, and every tag's own small error is learned beside
     * it. The last frames of a camera are kept out of what is learned until they are older, so a turn is not learned as normal at once.
     * <p>
     * It is made to be cheap: a frame every tenth of a second per camera, and small matrices only. How the errors of the cameras and of the
     * tags go together is not kept, which makes it miss some small turns.
     * <p>
     * It cannot see a camera that moved without turning. And a robot that does not stand flat, on a bump or on a game piece, looks like a
     * turned camera while only one camera sees tags; with more, all of them turn the same way, which does not count.
     */
    class CameraCheck {
    public:
        explicit CameraCheck(const LocalizerConfig &config);

        /** Its cameras point into its own config. */
        CameraCheck(const CameraCheck &) = delete;

        CameraCheck &operator=(const CameraCheck &) = delete;

        /**
         * Takes one cycle's inputs and the localizer's pose after them. It changes nothing in the localizer.
         *
         * @param batch  the cycle's inputs, without the invalid ones
         * @param result the cycle's result, whose position the frames are compared from
         */
        void process(const CycleBatch &batch, const CycleResult &result);

        /**
         * Forgets the robot's heading, after a jump of the odometry time.
         */
        void startOver();

        /**
         * @return the cameras that are turned from where they were, by their newest frames
         */
        std::vector<TurnedCamera> getTurnedCameras() const;

    private:
        static constexpr int MAXIMUM_TAGS_PER_FRAME = 6;
        static constexpr int MAXIMUM_TAGS_PER_CAMERA = 24;
        using Matrix36 = Eigen::Matrix<double, 3, 6>;
        /** Allocated aligned by hand, since a container's elements are not always in C++17's aligned allocation on every platform. */
        using Matrix6Unaligned = Eigen::Matrix<double, 6, 6, Eigen::DontAlign>;
        using Vector6Unaligned = Eigen::Matrix<double, 6, 1, Eigen::DontAlign>;
        using Matrix36Unaligned = Eigen::Matrix<double, 3, 6, Eigen::DontAlign>;

        /** One frame's measurement of how much its camera is turned from its configured mount, in the camera's own axes. */
        struct AngleMeasurement {
            double timeSeconds = 0;
            Eigen::Vector3d angle = Eigen::Vector3d::Zero();
            Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
            /** How well the corners fit after the turn is taken out, in the camera's pixel noise. */
            double misfit = 0;
            int tagCount = 0;
            std::array<int, MAXIMUM_TAGS_PER_FRAME> tagIDs{};
            /** How an error of each tag's layout pose would show in the angle. */
            std::array<Matrix36Unaligned, MAXIMUM_TAGS_PER_FRAME> tagJacobians;
        };

        /** The error of a tag's layout pose, in the tag's own frame: its rotation, then its translation. */
        struct TagError {
            Vector6Unaligned error = Vector6Unaligned::Zero();
            Matrix6Unaligned covariance = Matrix6Unaligned::Zero();
        };

        struct Camera {
            const CameraConfig *config = nullptr;
            CameraModel model;
            double nextFrameTimeSeconds = 0;
            /** The newest measurements, which are not learned from yet. */
            std::deque<AngleMeasurement> measurements;
            /** The angle the camera had before them, with its covariance. */
            Eigen::Vector3d usualAngle = Eigen::Vector3d::Zero();
            Eigen::Matrix3d usualCovariance = Eigen::Matrix3d::Zero();
            double usualTimeSeconds = 0;
            double usualMisfit = 1;
            /** How far the newest measurements are from the usual angle, in the robot's axes. */
            Eigen::Vector3d turn = Eigen::Vector3d::Zero();
            bool isTurned = false;
            /** How many judgements in a row said that it is turned, before it is reported. */
            int turnedJudgementCount = 0;
            /** Whether the measurements fit the usual angle too badly to learn from. */
            bool isInDoubt = false;

            explicit Camera(const CameraConfig &config);
        };

        void start(double timeSeconds, const gtsam::Pose3 &fieldToRobot);

        void addOdometry(const OdometryStep &step);

        void addFrame(const TagFrame &frame);

        /**
         * Solves one frame for the camera's turn, with the robot's position left open.
         *
         * @return whether the frame gave a measurement
         */
        bool measure(const Camera &camera, const TagFrame &frame, AngleMeasurement &measurement) const;

        void learn(Camera &camera, const AngleMeasurement &measurement);

        /**
         * Compares the camera's newest measurements with its usual angle, and decides whether it is turned.
         */
        void judge(Camera &camera) const;

        /**
         * @return the angle a measurement should have, from the camera's usual angle and what is known about its tags
         */
        Eigen::Vector3d calculateUsualAngle(const Camera &camera, const AngleMeasurement &measurement) const;

        /**
         * @return the robot's pose at a time, by the odometry alone
         */
        gtsam::Pose3 getOdometryPose(double timeSeconds) const;

        const LocalizerConfig config;
        std::map<int, Camera> cameras;
        std::map<int, TagError> tagErrors;
        /** The poses of the last moments by odometry: the heading is the gyro's since the start, and the position drifts. */
        std::deque<std::pair<double, gtsam::Pose3>> odometryPoses;
        /** From the odometry's position to the localizer's. */
        gtsam::Point3 positionOffset = gtsam::Point3(0, 0, 0);
        /** The newest reset's time, which the localizer may reach only cycles later. */
        double newestResetTimeSeconds = -std::numeric_limits<double>::infinity();
    };
}
