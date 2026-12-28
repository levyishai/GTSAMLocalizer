/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/ScaledOdometryFactor.h"

namespace gtsamlocalizer {
    ScaledOdometryFactor::ScaledOdometryFactor(gtsam::Key fromPoseKey, gtsam::Key toPoseKey, gtsam::Key scaleKey, const gtsam::Pose3 &measuredMotion,
                                               const gtsam::SharedNoiseModel &noiseModel)
            : gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Pose3, double>(noiseModel, fromPoseKey, toPoseKey, scaleKey),
              measuredMotion(measuredMotion) {
    }

    gtsam::Vector ScaledOdometryFactor::evaluateError(const gtsam::Pose3 &fieldToFromRobot, const gtsam::Pose3 &fieldToToRobot, const double &scale,
                                                      gtsam::OptionalMatrixType fromJacobian, gtsam::OptionalMatrixType toJacobian,
                                                      gtsam::OptionalMatrixType scaleJacobian) const {
        gtsam::Matrix6 predictedByFrom, predictedByTo, errorByScaled, errorByPredicted;
        const gtsam::Pose3 predictedMotion = fieldToFromRobot.between(fieldToToRobot, fromJacobian ? &predictedByFrom : nullptr,
                                                                      toJacobian ? &predictedByTo : nullptr);
        const gtsam::Pose3 scaledMotion(measuredMotion.rotation(), scale * measuredMotion.translation());
        const bool needsErrorJacobians = fromJacobian || toJacobian || scaleJacobian;
        const gtsam::Vector6 error = scaledMotion.localCoordinates(predictedMotion, needsErrorJacobians ? &errorByScaled : nullptr,
                                                                    needsErrorJacobians ? &errorByPredicted : nullptr);

        if (fromJacobian)
            *fromJacobian = errorByPredicted * predictedByFrom;
        if (toJacobian)
            *toJacobian = errorByPredicted * predictedByTo;
        if (scaleJacobian) {
            // A scale change of e moves the scaled motion's translation by e * t in the field, which is R^T * e * t in its own frame, so
            // its tangent is {0, 0, 0, R^T t}.
            gtsam::Vector6 scaledByScale;
            scaledByScale << gtsam::Vector3::Zero(), measuredMotion.rotation().unrotate(measuredMotion.translation());
            *scaleJacobian = errorByScaled * scaledByScale;
        }
        return error;
    }

    gtsam::NonlinearFactor::shared_ptr ScaledOdometryFactor::clone() const {
        return std::make_shared<ScaledOdometryFactor>(*this);
    }
}
