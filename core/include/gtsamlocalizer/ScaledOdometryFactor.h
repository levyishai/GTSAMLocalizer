/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

namespace gtsamlocalizer {
    /**
     * Odometry between two robot poses, with an unknown scale on its translation, such as from a wheel radius that is slightly off.
     * The measured motion becomes Pose3(R, scale * t), and the error is the same as GTSAM's BetweenFactor's with that motion.
     * <p>
     * Scaling every odometry step's translation scales the translation of their composition by the same factor (the composed translation is
     * a sum of rotated step translations), so one scale variable is exact for the motion between any two poses.
     */
    class ScaledOdometryFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3, gtsam::Pose3, double> {
    public:
        ScaledOdometryFactor(gtsam::Key fromPoseKey, gtsam::Key toPoseKey, gtsam::Key scaleKey, const gtsam::Pose3 &measuredMotion,
                             const gtsam::SharedNoiseModel &noiseModel);

        gtsam::Vector evaluateError(const gtsam::Pose3 &fieldToFromRobot, const gtsam::Pose3 &fieldToToRobot, const double &scale,
                                    gtsam::OptionalMatrixType fromJacobian, gtsam::OptionalMatrixType toJacobian,
                                    gtsam::OptionalMatrixType scaleJacobian) const override;

        gtsam::NonlinearFactor::shared_ptr clone() const override;

    private:
        gtsam::Pose3 measuredMotion;
    };
}
