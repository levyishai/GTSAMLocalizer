#include "gtsamlocalizer/ReprojectionFactor.h"

#include <gtsam/nonlinear/Values.h>

namespace gtsamlocalizer {
    std::optional<Eigen::Vector2d> ReprojectionFactor::predictPixel(const gtsam::Pose3 &fieldToKeyRobot, const Measurement &measurement,
                                                                    const gtsam::Pose3 &fieldToTag, const gtsam::Pose3 &robotToCamera,
                                                                    const CameraModel::Intrinsics &intrinsics, double timeOffsetSeconds,
                                                                    Jacobians *jacobians, uint8_t jacobianMask) {
        const uint8_t mask = jacobians != nullptr ? jacobianMask : JACOBIAN_NONE;
        const bool shouldCalculateRobotPose = (mask & JACOBIAN_ROBOT_POSE) != 0;
        const bool shouldCalculateTagPose = (mask & JACOBIAN_TAG_POSE) != 0;
        const bool shouldCalculateMount = (mask & JACOBIAN_MOUNT) != 0;
        const bool shouldCalculateIntrinsics = (mask & JACOBIAN_INTRINSICS) != 0;
        const bool shouldCalculateTimeOffset = (mask & JACOBIAN_TIME_OFFSET) != 0;
        const bool shouldCalculatePointJacobian = shouldCalculateRobotPose || shouldCalculateTagPose || shouldCalculateMount ||
                                                  shouldCalculateTimeOffset;
        const bool shouldCalculateCapturePointChain = shouldCalculateRobotPose || shouldCalculateTagPose || shouldCalculateTimeOffset;
        const bool shouldCalculateKeyRobotPointChain = shouldCalculateRobotPose || shouldCalculateTagPose;

        gtsam::Matrix36 cornerInFieldByTagPose, cornerInKeyRobotByRobotPose, cornerInCaptureRobotByCorrection, cornerInCameraByMount;
        gtsam::Matrix3 cornerInKeyRobotByCornerInField, cornerInCaptureRobotByCornerInKeyRobot, cornerInCameraByCornerInCaptureRobot;

        const gtsam::Point3 cornerInField = fieldToTag.transformFrom(
                measurement.cornerInTagFrame, shouldCalculateTagPose ? &cornerInFieldByTagPose : nullptr);
        const gtsam::Point3 cornerInKeyRobot = fieldToKeyRobot.transformTo(
                cornerInField,
                shouldCalculateRobotPose ? &cornerInKeyRobotByRobotPose : nullptr,
                shouldCalculateTagPose ? &cornerInKeyRobotByCornerInField : nullptr);
        const gtsam::Pose3 keyToCorrectedCapture = (timeOffsetSeconds == 0.0)
                ? measurement.keyToCapture
                : (measurement.keyToCapture * gtsam::Pose3::Expmap(measurement.captureVelocity * timeOffsetSeconds));
        const gtsam::Point3 cornerInCaptureRobot = keyToCorrectedCapture.transformTo(
                cornerInKeyRobot,
                shouldCalculateTimeOffset ? &cornerInCaptureRobotByCorrection : nullptr,
                shouldCalculateKeyRobotPointChain ? &cornerInCaptureRobotByCornerInKeyRobot : nullptr);
        const gtsam::Point3 cornerInCamera = robotToCamera.transformTo(
                cornerInCaptureRobot,
                shouldCalculateMount ? &cornerInCameraByMount : nullptr,
                shouldCalculateCapturePointChain ? &cornerInCameraByCornerInCaptureRobot : nullptr);
        const Eigen::Vector3d cornerInOpticalFrame = CameraModel::toOpticalFrame(cornerInCamera);
        if (!CameraModel::canProject(cornerInOpticalFrame, measurement.maximumNormalizedRadius))
            return std::nullopt;

        CameraModel::PointJacobian pixelByOpticalPoint;
        const Eigen::Vector2d pixel = CameraModel(intrinsics).project(
                cornerInOpticalFrame,
                shouldCalculatePointJacobian ? &pixelByOpticalPoint : nullptr,
                shouldCalculateIntrinsics ? &jacobians->intrinsics : nullptr);
        if (!shouldCalculatePointJacobian)
            return pixel;

        // cameraToOptical = [0 -1 0; 0 0 -1; 1 0 0], so J * R = [J.col(2), -J.col(0), -J.col(1)].
        Eigen::Matrix<double, 2, 3> pixelByCornerInCamera;
        pixelByCornerInCamera.col(0) = pixelByOpticalPoint.col(2);
        pixelByCornerInCamera.col(1) = -pixelByOpticalPoint.col(0);
        pixelByCornerInCamera.col(2) = -pixelByOpticalPoint.col(1);

        if (shouldCalculateMount)
            jacobians->robotToCamera.noalias() = pixelByCornerInCamera * cornerInCameraByMount;
        if (shouldCalculateCapturePointChain) {
            const Eigen::Matrix<double, 2, 3> pixelByCornerInCaptureRobot = pixelByCornerInCamera * cornerInCameraByCornerInCaptureRobot;
            if (shouldCalculateTimeOffset)
                jacobians->timeOffset.noalias() = (pixelByCornerInCaptureRobot * cornerInCaptureRobotByCorrection) * measurement.captureVelocity;
            if (shouldCalculateKeyRobotPointChain) {
                const Eigen::Matrix<double, 2, 3> pixelByCornerInKeyRobot = pixelByCornerInCaptureRobot * cornerInCaptureRobotByCornerInKeyRobot;
                if (shouldCalculateRobotPose)
                    jacobians->robotPose.noalias() = pixelByCornerInKeyRobot * cornerInKeyRobotByRobotPose;
                if (shouldCalculateTagPose)
                    jacobians->tagPose.noalias() = (pixelByCornerInKeyRobot * cornerInKeyRobotByCornerInField) * cornerInFieldByTagPose;
            }
        }
        return pixel;
    }

    ReprojectionFactor::ReprojectionFactor(gtsam::Key robotPoseKey, const Measurement &measurement,
                                           const FactorSlot<gtsam::Pose3> &tagPose, const FactorSlot<gtsam::Pose3> &robotToCamera,
                                           const FactorSlot<CameraModel::Intrinsics> &intrinsics, const FactorSlot<double> &timeOffsetSeconds,
                                           const gtsam::SharedNoiseModel &noiseModel)
            : gtsam::NoiseModelFactor(noiseModel, createKeys(robotPoseKey, tagPose, robotToCamera, intrinsics, timeOffsetSeconds)),
              measurement(measurement),
              tagPose(tagPose),
              robotToCamera(robotToCamera),
              intrinsics(intrinsics),
              timeOffsetSeconds(timeOffsetSeconds) {
    }

    /**
     * The factor's keys are the robot pose first, and then every variable slot in a fixed order: tag pose, mount, intrinsics, time offset.
     * The Jacobians are written in the same order.
     */
    gtsam::Vector ReprojectionFactor::unwhitenedError(const gtsam::Values &values, gtsam::OptionalMatrixVecType jacobians) const {
        const gtsam::Pose3 fieldToKeyRobot = values.at<gtsam::Pose3>(keys()[0]);
        const CameraModel::Intrinsics intrinsicsVal = getSlotValue(intrinsics, values);
        const double fx = intrinsicsVal[0];
        Jacobians allJacobians;

        uint8_t mask = JACOBIAN_NONE;
        if (jacobians != nullptr) {
            mask = JACOBIAN_ROBOT_POSE;
            if (tagPose.isVariable()) mask |= JACOBIAN_TAG_POSE;
            if (robotToCamera.isVariable()) mask |= JACOBIAN_MOUNT;
            if (intrinsics.isVariable()) mask |= JACOBIAN_INTRINSICS;
            if (timeOffsetSeconds.isVariable()) mask |= JACOBIAN_TIME_OFFSET;
        }

        const std::optional<Eigen::Vector2d> predictedPixel = predictPixel(
                fieldToKeyRobot, measurement, getSlotValue(tagPose, values), getSlotValue(robotToCamera, values),
                intrinsicsVal, getSlotValue(timeOffsetSeconds, values),
                jacobians != nullptr ? &allJacobians : nullptr, mask);

        if (!predictedPixel.has_value()) {
            // Out of view: a constant large error with no gradient, so the corner cannot pull the solution.
            if (jacobians != nullptr)
                writeJacobians(createZeroJacobians(), *jacobians);
            return createOutOfViewResidual(fx);
        }

        if (jacobians != nullptr)
            writeJacobians(allJacobians, *jacobians);
        return predictedPixel.value() - measurement.pixel;
    }

    ReprojectionFactor::Jacobians ReprojectionFactor::createZeroJacobians() {
        Jacobians jacobians;
        jacobians.robotPose.setZero();
        jacobians.tagPose.setZero();
        jacobians.robotToCamera.setZero();
        jacobians.intrinsics.setZero();
        jacobians.timeOffset.setZero();
        return jacobians;
    }

    void ReprojectionFactor::writeJacobians(const Jacobians &allJacobians, std::vector<gtsam::Matrix> &jacobians) const {
        size_t keyIndex = 0;
        jacobians[keyIndex++] = allJacobians.robotPose;
        if (tagPose.isVariable())
            jacobians[keyIndex++] = allJacobians.tagPose;
        if (robotToCamera.isVariable())
            jacobians[keyIndex++] = allJacobians.robotToCamera;
        if (intrinsics.isVariable())
            jacobians[keyIndex++] = allJacobians.intrinsics;
        if (timeOffsetSeconds.isVariable())
            jacobians[keyIndex] = allJacobians.timeOffset;
    }

    gtsam::NonlinearFactor::shared_ptr ReprojectionFactor::clone() const {
        return std::make_shared<ReprojectionFactor>(*this);
    }

    gtsam::KeyVector ReprojectionFactor::createKeys(gtsam::Key robotPoseKey, const FactorSlot<gtsam::Pose3> &tagPose,
                                                    const FactorSlot<gtsam::Pose3> &robotToCamera,
                                                    const FactorSlot<CameraModel::Intrinsics> &intrinsics,
                                                    const FactorSlot<double> &timeOffsetSeconds) {
        gtsam::KeyVector keys = {robotPoseKey};
        if (tagPose.isVariable())
            keys.push_back(tagPose.key.value());
        if (robotToCamera.isVariable())
            keys.push_back(robotToCamera.key.value());
        if (intrinsics.isVariable())
            keys.push_back(intrinsics.key.value());
        if (timeOffsetSeconds.isVariable())
            keys.push_back(timeOffsetSeconds.key.value());
        return keys;
    }

    template<typename T>
    T ReprojectionFactor::getSlotValue(const FactorSlot<T> &slot, const gtsam::Values &values) {
        return slot.isVariable() ? values.at<T>(slot.key.value()) : slot.constantValue;
    }
}
