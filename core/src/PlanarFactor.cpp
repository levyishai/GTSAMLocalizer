#include "gtsamlocalizer/PlanarFactor.h"

#include <gtsam/linear/NoiseModel.h>

namespace gtsamlocalizer {
    PlanarFactor::PlanarFactor(gtsam::Key robotPoseKey, double heightStandardDeviationMeters, double tiltStandardDeviationRadians)
            : gtsam::NoiseModelFactorN<gtsam::Pose3>(
            gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(heightStandardDeviationMeters, tiltStandardDeviationRadians, tiltStandardDeviationRadians)),
            robotPoseKey) {
    }

    PlanarFactor::PlanarFactor(gtsam::Key robotPoseKey, const gtsam::SharedNoiseModel &noiseModel)
            : gtsam::NoiseModelFactorN<gtsam::Pose3>(noiseModel, robotPoseKey) {
    }

    gtsam::Vector PlanarFactor::evaluateError(const gtsam::Pose3 &fieldToRobot, gtsam::OptionalMatrixType jacobian) const {
        gtsam::Matrix36 translationByPose, rotationByPose;
        gtsam::Matrix13 rollByRotation, pitchByRotation;
        const bool shouldCalculateJacobian = jacobian != nullptr;

        const gtsam::Point3 translation = fieldToRobot.translation(shouldCalculateJacobian ? &translationByPose : nullptr);
        const gtsam::Rot3 rotation = fieldToRobot.rotation(shouldCalculateJacobian ? &rotationByPose : nullptr);
        const double roll = rotation.roll(shouldCalculateJacobian ? &rollByRotation : nullptr);
        const double pitch = rotation.pitch(shouldCalculateJacobian ? &pitchByRotation : nullptr);

        if (shouldCalculateJacobian) {
            gtsam::Matrix36 errorByPose;
            errorByPose << translationByPose.row(2),
                    rollByRotation * rotationByPose,
                    pitchByRotation * rotationByPose;
            *jacobian = errorByPose;
        }

        return gtsam::Vector3(translation.z(), roll, pitch);
    }

    gtsam::NonlinearFactor::shared_ptr PlanarFactor::clone() const {
        return std::make_shared<PlanarFactor>(*this);
    }
}
