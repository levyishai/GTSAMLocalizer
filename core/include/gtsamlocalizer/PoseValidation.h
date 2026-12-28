/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include <gtsam/geometry/Pose3.h>

#include <limits>

namespace gtsamlocalizer {
    /** How far a rotation matrix may be from orthonormal, per element of R^T R - I. */
    constexpr double ROTATION_MATRIX_TOLERANCE = 1e-6;

    /**
     * @return whether the rotation is a real rotation: finite, orthonormal, and not a reflection
     */
    inline bool isRotationValid(const gtsam::Rot3 &rotation) {
        const gtsam::Matrix3 matrix = rotation.matrix();
        if (!matrix.allFinite())
            return false;
        const double orthonormalityError = (matrix.transpose() * matrix - gtsam::Matrix3::Identity()).cwiseAbs().maxCoeff();
        return orthonormalityError <= ROTATION_MATRIX_TOLERANCE && matrix.determinant() > 0;
    }

    /**
     * @param pose                    the pose to check
     * @param maximumCoordinateMeters the largest absolute value any coordinate of the translation may have; infinity for no limit
     * @return whether the pose is finite, its rotation is a real rotation, and its translation is inside the limit
     */
    inline bool isPoseValid(const gtsam::Pose3 &pose, double maximumCoordinateMeters = std::numeric_limits<double>::infinity()) {
        if (!pose.translation().allFinite() || !isRotationValid(pose.rotation()))
            return false;
        return pose.translation().cwiseAbs().maxCoeff() <= maximumCoordinateMeters;
    }
}
