/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/PlanarFactor.h"

#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/Values.h>

#include <cmath>

namespace gtsamlocalizer {
    namespace {
        /**
         * Below this squared cosine of the pitch, the roll and the pitch cannot be told apart (gimbal lock), and the closed form's
         * divisions by the cosine lose their accuracy.
         */
        constexpr double MINIMUM_SQUARED_PITCH_COSINE = 1e-12;

        inline gtsam::Vector3 evaluateClosedForm(const gtsam::Pose3 &fieldToRobot, Eigen::Matrix<double, 3, 6> *jacobian) {
            const gtsam::Matrix3 R = fieldToRobot.rotation().matrix();
            const double r20 = R(2, 0);
            const double r21 = R(2, 1);
            const double r22 = R(2, 2);
            const double c2 = r21 * r21 + r22 * r22;

            if (c2 > MINIMUM_SQUARED_PITCH_COSINE) {
                const double c = std::sqrt(c2);
                const double roll = std::atan2(r21, r22);
                const double pitch = std::atan2(-r20, c);
                if (jacobian != nullptr) {
                    const double invC2 = 1.0 / c2;
                    const double invC = 1.0 / c;
                    Eigen::Matrix<double, 3, 6> &J = *jacobian;
                    J(0, 0) = 0.0;
                    J(0, 1) = 0.0;
                    J(0, 2) = 0.0;
                    J(0, 3) = r20;
                    J(0, 4) = r21;
                    J(0, 5) = r22;

                    J(1, 0) = 1.0;
                    J(1, 1) = -r20 * r21 * invC2;
                    J(1, 2) = -r20 * r22 * invC2;
                    J(1, 3) = 0.0;
                    J(1, 4) = 0.0;
                    J(1, 5) = 0.0;

                    J(2, 0) = 0.0;
                    J(2, 1) = r22 * invC;
                    J(2, 2) = -r21 * invC;
                    J(2, 3) = 0.0;
                    J(2, 4) = 0.0;
                    J(2, 5) = 0.0;
                }
                return gtsam::Vector3(fieldToRobot.translation().z(), roll, pitch);
            }

            // Near gimbal lock (|pitch| ~ pi/2): fall back to GTSAM's exact Rot3::xyz().
            gtsam::Matrix3 xyzH;
            const gtsam::Vector3 xyz = fieldToRobot.rotation().xyz(jacobian != nullptr ? &xyzH : nullptr);
            if (jacobian != nullptr) {
                Eigen::Matrix<double, 3, 6> &J = *jacobian;
                J.setZero();
                J(0, 3) = r20;
                J(0, 4) = r21;
                J(0, 5) = r22;
                J.block<2, 3>(1, 0) = xyzH.topRows<2>();
            }
            return gtsam::Vector3(fieldToRobot.translation().z(), xyz(0), xyz(1));
        }
    }

    PlanarFactor::PlanarFactor(gtsam::Key robotPoseKey, double heightStandardDeviationMeters, double tiltStandardDeviationRadians)
            : gtsam::NoiseModelFactorN<gtsam::Pose3>(
            gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(heightStandardDeviationMeters, tiltStandardDeviationRadians, tiltStandardDeviationRadians)),
            robotPoseKey) {
    }

    PlanarFactor::PlanarFactor(gtsam::Key robotPoseKey, const gtsam::SharedNoiseModel &noiseModel)
            : gtsam::NoiseModelFactorN<gtsam::Pose3>(noiseModel, robotPoseKey) {
    }

    gtsam::Vector PlanarFactor::evaluateError(const gtsam::Pose3 &fieldToRobot, gtsam::OptionalMatrixType jacobian) const {
        Eigen::Matrix<double, 3, 6> errorByPose;
        const gtsam::Vector3 error = evaluateClosedForm(fieldToRobot, jacobian != nullptr ? &errorByPose : nullptr);
        if (jacobian != nullptr)
            *jacobian = errorByPose;
        return error;
    }

    gtsam::GaussianFactor::shared_ptr PlanarFactor::linearize(const gtsam::Values &values) const {
        const gtsam::Pose3 fieldToRobot = values.at<gtsam::Pose3>(key());
        Eigen::Matrix<double, 3, 6> A;
        const gtsam::Vector3 err = evaluateClosedForm(fieldToRobot, &A);
        const auto diag = std::dynamic_pointer_cast<gtsam::noiseModel::Diagonal>(noiseModel_);
        if (diag != nullptr && !diag->isConstrained()) {
            const gtsam::Vector &invSigmas = diag->invsigmas();
            Eigen::Matrix<double, 3, 1> b;
            for (int r = 0; r < 3; r++) {
                const double w = invSigmas(r);
                A.row(r) *= w;
                b(r) = -err(r) * w;
            }
            return std::make_shared<gtsam::JacobianFactor>(key(), A, b);
        }
        return gtsam::NoiseModelFactorN<gtsam::Pose3>::linearize(values);
    }

    gtsam::NonlinearFactor::shared_ptr PlanarFactor::clone() const {
        return std::make_shared<PlanarFactor>(*this);
    }
}
