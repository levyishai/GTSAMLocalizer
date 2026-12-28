/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/FieldPlanarPriorFactor.h"

#include <gtsam/linear/NoiseModel.h>

#include <cmath>

namespace gtsamlocalizer {
    FieldPlanarPriorFactor::FieldPlanarPriorFactor(gtsam::Key poseKey, const gtsam::Pose3 &heldPose, double positionStandardDeviationMeters,
                                                   double yawStandardDeviationRadians)
            : gtsam::NoiseModelFactorN<gtsam::Pose3>(
            gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(positionStandardDeviationMeters, positionStandardDeviationMeters, yawStandardDeviationRadians)),
            poseKey),
              heldX(heldPose.x()),
              heldY(heldPose.y()),
              heldYawRadians(heldPose.rotation().yaw()) {
    }

    gtsam::Vector FieldPlanarPriorFactor::evaluateError(const gtsam::Pose3 &pose, gtsam::OptionalMatrixType jacobian) const {
        gtsam::Matrix36 translationByPose, rotationByPose;
        gtsam::Matrix13 yawByRotation;
        const bool shouldCalculateJacobian = jacobian != nullptr;

        const gtsam::Point3 translation = pose.translation(shouldCalculateJacobian ? &translationByPose : nullptr);
        const gtsam::Rot3 rotation = pose.rotation(shouldCalculateJacobian ? &rotationByPose : nullptr);
        const double yawRadians = rotation.yaw(shouldCalculateJacobian ? &yawByRotation : nullptr);

        if (shouldCalculateJacobian) {
            gtsam::Matrix36 errorByPose;
            errorByPose << translationByPose.row(0),
                    translationByPose.row(1),
                    yawByRotation * rotationByPose;
            *jacobian = errorByPose;
        }

        return gtsam::Vector3(translation.x() - heldX, translation.y() - heldY, std::remainder(yawRadians - heldYawRadians, 2 * 3.14159265358979323846));
    }

    gtsam::NonlinearFactor::shared_ptr FieldPlanarPriorFactor::clone() const {
        return std::make_shared<FieldPlanarPriorFactor>(*this);
    }
}
