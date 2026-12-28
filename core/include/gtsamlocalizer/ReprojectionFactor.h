/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "gtsamlocalizer/CameraModel.h"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <optional>

namespace gtsamlocalizer {
    /**
     * A quantity the reprojection factor uses: either a variable in the graph, or a known constant.
     * The factor's math is the same for both, so switching a quantity from FIXED to ESTIMATED needs no new factor code.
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
     * <p>
     * This is the reference factor, one corner at a time: the solver's graph holds {@link BatchedReprojectionFactor}s, which the tests
     * compare with this one, and the localizer uses {@link #predictPixel} for the reprojection error of a pose. Its derivatives are
     * chained from GTSAM's, apart from the closed forms below that the batched factor and the frame gate share.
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

        /** Which of {@link Jacobians} a call of {@link #predictPixel} calculates: a sum of these values. */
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
         * @param pixelByPoint the derivative of a pixel by a point, in the frame the point is seen from
         * @param point        the point in that frame
         * @return the derivative of the pixel by the pose of that frame, [J [p]x, -J]: by the robot's pose with the point in the robot's
         * frame, and by the mount with the point in the camera's frame
         */
        static Eigen::Matrix<double, 2, 6> calculatePixelByObserverPose(const Eigen::Matrix<double, 2, 3> &pixelByPoint,
                                                                        const Eigen::Vector3d &point) {
            Eigen::Matrix<double, 2, 6> pixelByPose;
            pixelByPose.leftCols<3>() = multiplyBySkew(pixelByPoint, point);
            pixelByPose.rightCols<3>() = -pixelByPoint;
            return pixelByPose;
        }

        /**
         * @param pixelByPoint the derivative of a pixel by a point, in the frame the point is fixed in
         * @param point        the point in that frame
         * @return the derivative of the pixel by the pose of that frame, [-J [p]x, J]: by the tag's pose with the corner in the tag's
         * frame
         */
        static Eigen::Matrix<double, 2, 6> calculatePixelByObjectPose(const Eigen::Matrix<double, 2, 3> &pixelByPoint,
                                                                      const Eigen::Vector3d &point) {
            Eigen::Matrix<double, 2, 6> pixelByPose;
            pixelByPose.leftCols<3>() = -multiplyBySkew(pixelByPoint, point);
            pixelByPose.rightCols<3>() = pixelByPoint;
            return pixelByPose;
        }

        /**
         * @param pixelByCornerInCamera the derivative of a pixel by its corner in the camera's frame
         * @param cornerInCamera        the corner in the camera's frame
         * @param cameraAngularVelocity the camera's angular velocity in its own frame, per second
         * @param cameraLinearVelocity  the camera's linear velocity in its own frame, per second
         * @return the derivative of the pixel by the camera's time offset: a later capture sees the corner where the camera's motion
         * takes it, J (p x w - v)
         */
        static Eigen::Vector2d calculatePixelByTimeOffset(const Eigen::Matrix<double, 2, 3> &pixelByCornerInCamera,
                                                          const Eigen::Vector3d &cornerInCamera,
                                                          const Eigen::Vector3d &cameraAngularVelocity,
                                                          const Eigen::Vector3d &cameraLinearVelocity) {
            return pixelByCornerInCamera * (cornerInCamera.cross(cameraAngularVelocity) - cameraLinearVelocity);
        }

        /**
         * @param fx the camera's horizontal focal length, in pixels
         * @return the residual of a corner that is out of view: constant and far larger than any residual in view, so with no derivative
         * the corner cannot pull the solution
         */
        static Eigen::Vector2d createOutOfViewResidual(double fx) {
            return Eigen::Vector2d::Constant(2 * fx);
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
