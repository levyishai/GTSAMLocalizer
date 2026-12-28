/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

namespace gtsamlocalizer {
    /**
     * Holds a pose's x, y and yaw in the field frame, and nothing else: its error is the difference of those three from the held values.
     * It holds the reference tag with ReferenceTagHold::PLANAR_POSE, whose height, roll and pitch are learned.
     */
    class FieldPlanarPriorFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3> {
    public:
        FieldPlanarPriorFactor(gtsam::Key poseKey, const gtsam::Pose3 &heldPose, double positionStandardDeviationMeters,
                               double yawStandardDeviationRadians);

        /**
         * @return {x, y, yaw} minus the held values, with the yaw difference wrapped to [-pi, pi]
         */
        gtsam::Vector evaluateError(const gtsam::Pose3 &pose, gtsam::OptionalMatrixType jacobian) const override;

        gtsam::NonlinearFactor::shared_ptr clone() const override;

    private:
        double heldX;
        double heldY;
        double heldYawRadians;
    };
}
