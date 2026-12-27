#pragma once

#include "gtsamlocalizer/CameraModel.h"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <optional>

namespace gtsamlocalizer {
    /**
     * A quantity the reprojection factor uses: either a variable in the graph, or a known constant.
     * The factor's math is the same for both, so switching a quantity from FIXED to ESTIMATE needs no new factor code.
     */
    template<typename T>
    struct FactorSlot {
        std::optional<gtsam::Key> key;
        T constantValue{};

        static FactorSlot constant(const T &value) {
            return FactorSlot{std::nullopt, value};
        }

        static FactorSlot variable(gtsam::Key key) {
            return FactorSlot{key, T{}};
        }

        bool isVariable() const {
            return key.has_value();
        }
    };

    /**
     * The reprojection error of one detected tag corner: the predicted pixel of the corner minus the pixel the camera reported.
     * <p>
     * The prediction goes: corner in the tag frame -> field (through the tag pose) -> robot at the pose key's time (through the robot pose)
     * -> robot at the capture time (through the odometry between the key and the capture, and the camera's time offset)
     * -> camera (through the mount) -> optical frame -> distorted pixel (through the intrinsics).
     * All derivatives are analytic, chained from GTSAM's geometry derivatives and {@link CameraModel}'s.
     */
    class ReprojectionFactor : public gtsam::NoiseModelFactor {
    public:
        struct Measurement {
            Eigen::Vector2d pixel = Eigen::Vector2d::Zero();
            Eigen::Vector3d cornerInTagFrame = Eigen::Vector3d::Zero();
            /** The robot's motion from the pose key's time to the frame's capture time, from odometry. */
            gtsam::Pose3 keyToCapture;
            /** The robot's velocity at the capture time, in its own frame, in GTSAM's tangent order {angular, linear}, per second. */
            gtsam::Vector6 captureVelocity = gtsam::Vector6::Zero();
            /** The camera's view limit, from {@link CameraModel::calculateMaximumNormalizedRadius}. */
            double maximumNormalizedRadius = CameraModel::MAXIMUM_NORMALIZED_RADIUS;
        };

        struct Jacobians {
            Eigen::Matrix<double, 2, 6> robotPose;
            Eigen::Matrix<double, 2, 6> tagPose;
            Eigen::Matrix<double, 2, 6> robotToCamera;
            CameraModel::IntrinsicsJacobian intrinsics;
            Eigen::Matrix<double, 2, 1> timeOffset;
        };

        enum JacobianMask : uint8_t {
            JACOBIAN_NONE = 0,
            JACOBIAN_ROBOT_POSE = 1 << 0,
            JACOBIAN_TAG_POSE = 1 << 1,
            JACOBIAN_MOUNT = 1 << 2,
            JACOBIAN_INTRINSICS = 1 << 3,
            JACOBIAN_TIME_OFFSET = 1 << 4,
            JACOBIAN_ALL = JACOBIAN_ROBOT_POSE | JACOBIAN_TAG_POSE | JACOBIAN_MOUNT | JACOBIAN_INTRINSICS | JACOBIAN_TIME_OFFSET
        };

        /**
         * Predicts the pixel of the measurement's corner.
         *
         * @param fieldToKeyRobot   the robot's pose at the pose key's time
         * @param measurement       the corner and the odometry between the key and the capture
         * @param fieldToTag        the tag's pose
         * @param robotToCamera     the camera's pose relative to the robot, in the WPILib camera frame
         * @param intrinsics        the camera's intrinsics
         * @param timeOffsetSeconds how much later than the reported capture time the frame was really captured
         * @param jacobians         if not null, set to the derivatives of the pixel selected by jacobianMask
         * @param jacobianMask      bitmask of {@link JacobianMask} selecting which Jacobians to compute
         * @return the predicted pixel, or nothing if the corner is behind the camera or outside the view the lens model describes
         */
        static std::optional<Eigen::Vector2d> predictPixel(const gtsam::Pose3 &fieldToKeyRobot, const Measurement &measurement,
                                                           const gtsam::Pose3 &fieldToTag, const gtsam::Pose3 &robotToCamera,
                                                           const CameraModel::Intrinsics &intrinsics, double timeOffsetSeconds,
                                                           Jacobians *jacobians = nullptr,
                                                           uint8_t jacobianMask = JACOBIAN_ALL);

        /**
         * @param pixelByOpticalPoint the derivative of a pixel by its point in the optical frame
         * @return the derivative of the pixel by the same point in the camera frame: J R, with the rotation from the camera frame to the
         * optical frame R = [0 -1 0; 0 0 -1; 1 0 0]
         */
        static Eigen::Matrix<double, 2, 3> multiplyByCameraToOpticalRotation(const CameraModel::PointJacobian &pixelByOpticalPoint) {
            Eigen::Matrix<double, 2, 3> product;
            product.col(0) = pixelByOpticalPoint.col(2);
            product.col(1) = -pixelByOpticalPoint.col(0);
            product.col(2) = -pixelByOpticalPoint.col(1);
            return product;
        }

        /**
         * @return J [p]x, with the cross product matrix [p]x = [0 -pz py; pz 0 -px; -py px 0], which is how a rotation's derivative
         * comes out of the derivative J by the point p it turns
         */
        static Eigen::Matrix<double, 2, 3> multiplyBySkew(const Eigen::Matrix<double, 2, 3> &J, const Eigen::Vector3d &p) {
            Eigen::Matrix<double, 2, 3> product;
            product.col(0) = J.col(1) * p.z() - J.col(2) * p.y();
            product.col(1) = J.col(2) * p.x() - J.col(0) * p.z();
            product.col(2) = J.col(0) * p.y() - J.col(1) * p.x();
            return product;
        }

        /**
         * @param pixelByCameraPoint the derivative of a pixel by its point in the camera frame
         * @param cameraPoint        the point, in the camera frame
         * @param cameraVelocity     the camera's velocity in its own frame, in GTSAM's tangent order {angular, linear}, per second
         * @return the pixel's derivative by the capture time: how fast the point moves across the image as the camera moves
         */
        static Eigen::Vector2d calculatePixelVelocity(const Eigen::Matrix<double, 2, 3> &pixelByCameraPoint, const Eigen::Vector3d &cameraPoint,
                                                      const gtsam::Vector6 &cameraVelocity) {
            return pixelByCameraPoint * (cameraPoint.cross(cameraVelocity.head<3>()) - cameraVelocity.tail<3>());
        }

        ReprojectionFactor(gtsam::Key robotPoseKey, const Measurement &measurement,
                           const FactorSlot<gtsam::Pose3> &tagPose, const FactorSlot<gtsam::Pose3> &robotToCamera,
                           const FactorSlot<CameraModel::Intrinsics> &intrinsics, const FactorSlot<double> &timeOffsetSeconds,
                           const gtsam::SharedNoiseModel &noiseModel);

        gtsam::Vector unwhitenedError(const gtsam::Values &values, gtsam::OptionalMatrixVecType jacobians = nullptr) const override;

        gtsam::NonlinearFactor::shared_ptr clone() const override;

    private:
        static gtsam::KeyVector createKeys(gtsam::Key robotPoseKey, const FactorSlot<gtsam::Pose3> &tagPose,
                                           const FactorSlot<gtsam::Pose3> &robotToCamera,
                                           const FactorSlot<CameraModel::Intrinsics> &intrinsics,
                                           const FactorSlot<double> &timeOffsetSeconds);

        static Jacobians createZeroJacobians();

        template<typename T>
        static T getSlotValue(const FactorSlot<T> &slot, const gtsam::Values &values);

        /**
         * Writes the Jacobians of the factor's keys in the keys' order: the robot pose, then each variable slot.
         */
        void writeJacobians(const Jacobians &allJacobians, std::vector<gtsam::Matrix> &jacobians) const;

        Measurement measurement;
        FactorSlot<gtsam::Pose3> tagPose;
        FactorSlot<gtsam::Pose3> robotToCamera;
        FactorSlot<CameraModel::Intrinsics> intrinsics;
        FactorSlot<double> timeOffsetSeconds;
    };
}
