/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

namespace gtsamlocalizer {
    /**
     * Holds a robot pose on the flat floor: its error is the pose's height, roll and pitch, which should all be zero.
     * The robot drives on a flat floor, so this removes motion the cameras and odometry cannot see well.
     */
    class PlanarFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3> {
    public:
        PlanarFactor(gtsam::Key robotPoseKey, double heightStandardDeviationMeters, double tiltStandardDeviationRadians);

        PlanarFactor(gtsam::Key robotPoseKey, const gtsam::SharedNoiseModel &noiseModel);

        gtsam::Vector evaluateError(const gtsam::Pose3 &fieldToRobot, gtsam::OptionalMatrixType jacobian) const override;

        gtsam::GaussianFactor::shared_ptr linearize(const gtsam::Values &values) const override;

        gtsam::NonlinearFactor::shared_ptr clone() const override;
    };
}
