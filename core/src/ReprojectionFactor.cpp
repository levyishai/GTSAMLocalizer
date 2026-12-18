#include "frcgtsamlocalizer/ReprojectionFactor.h"

#include <gtsam/nonlinear/Values.h>

namespace frcgtsamlocalizer {
    std::optional<Eigen::Vector2d> ReprojectionFactor::predictPixel(const gtsam::Pose3 &fieldToKeyRobot, const Measurement &measurement,
                                                                    const gtsam::Pose3 &fieldToTag, const gtsam::Pose3 &robotToCamera,
                                                                    const CameraModel::Intrinsics &intrinsics, double timeOffsetSeconds,
                                                                    Jacobians *jacobians) {
        const bool shouldCalculateJacobians = jacobians != nullptr;
        gtsam::Matrix36 cornerInFieldByTagPose, cornerInKeyRobotByRobotPose, cornerInCaptureRobotByCorrection, cornerInCameraByMount;
        gtsam::Matrix3 cornerInKeyRobotByCornerInField, cornerInCaptureRobotByCornerInKeyRobot, cornerInCameraByCornerInCaptureRobot;

        const gtsam::Point3 cornerInField = fieldToTag.transformFrom(
                measurement.cornerInTagFrame, shouldCalculateJacobians ? &cornerInFieldByTagPose : nullptr);
        const gtsam::Point3 cornerInKeyRobot = fieldToKeyRobot.transformTo(
                cornerInField,
                shouldCalculateJacobians ? &cornerInKeyRobotByRobotPose : nullptr,
                shouldCalculateJacobians ? &cornerInKeyRobotByCornerInField : nullptr);
        const gtsam::Pose3 keyToCorrectedCapture = measurement.keyToCapture * gtsam::Pose3::Expmap(measurement.captureVelocity * timeOffsetSeconds);
        const gtsam::Point3 cornerInCaptureRobot = keyToCorrectedCapture.transformTo(
                cornerInKeyRobot,
                shouldCalculateJacobians ? &cornerInCaptureRobotByCorrection : nullptr,
                shouldCalculateJacobians ? &cornerInCaptureRobotByCornerInKeyRobot : nullptr);
        const gtsam::Point3 cornerInCamera = robotToCamera.transformTo(
                cornerInCaptureRobot,
                shouldCalculateJacobians ? &cornerInCameraByMount : nullptr,
                shouldCalculateJacobians ? &cornerInCameraByCornerInCaptureRobot : nullptr);
        const Eigen::Vector3d cornerInOpticalFrame = CameraModel::toOpticalFrame(cornerInCamera);
        if (!CameraModel::canProject(cornerInOpticalFrame, measurement.maximumNormalizedRadius))
            return std::nullopt;

        CameraModel::PointJacobian pixelByOpticalPoint;
        const Eigen::Vector2d pixel = CameraModel(intrinsics).project(
                cornerInOpticalFrame,
                shouldCalculateJacobians ? &pixelByOpticalPoint : nullptr,
                shouldCalculateJacobians ? &jacobians->intrinsics : nullptr);
        if (!shouldCalculateJacobians)
            return pixel;

        const Eigen::Matrix<double, 2, 3> pixelByCornerInCamera = pixelByOpticalPoint * CameraModel::getCameraToOpticalRotation();
        const Eigen::Matrix<double, 2, 3> pixelByCornerInCaptureRobot = pixelByCornerInCamera * cornerInCameraByCornerInCaptureRobot;
        const Eigen::Matrix<double, 2, 3> pixelByCornerInKeyRobot = pixelByCornerInCaptureRobot * cornerInCaptureRobotByCornerInKeyRobot;

        jacobians->robotPose = pixelByCornerInKeyRobot * cornerInKeyRobotByRobotPose;
        jacobians->tagPose = pixelByCornerInKeyRobot * cornerInKeyRobotByCornerInField * cornerInFieldByTagPose;
        jacobians->robotToCamera = pixelByCornerInCamera * cornerInCameraByMount;
        // A time offset change of e moves the capture pose by Expmap(velocity * e) on its right, so its derivative is the velocity.
        jacobians->timeOffset = pixelByCornerInCaptureRobot * cornerInCaptureRobotByCorrection * measurement.captureVelocity;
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
        const double fx = getSlotValue(intrinsics, values)[0];
        Jacobians allJacobians;

        const std::optional<Eigen::Vector2d> predictedPixel = predictPixel(
                fieldToKeyRobot, measurement, getSlotValue(tagPose, values), getSlotValue(robotToCamera, values),
                getSlotValue(intrinsics, values), getSlotValue(timeOffsetSeconds, values),
                jacobians != nullptr ? &allJacobians : nullptr);

        if (!predictedPixel.has_value()) {
            // Out of view: a constant large error with no gradient, so the corner cannot pull the solution.
            if (jacobians != nullptr)
                writeJacobians(createZeroJacobians(), *jacobians);
            return gtsam::Vector2::Constant(2 * fx);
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
