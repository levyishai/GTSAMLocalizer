/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "gtsamlocalizer/CameraModel.h"
#include "gtsamlocalizer/ReprojectionFactor.h"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <vector>

namespace gtsamlocalizer {
    /**
     * Batches multiple tag-corner reprojection observations that share the exact same variable keys into one NonlinearFactor with
     * exact per-corner 2D Huber robust loss and IRLS linearization.
     * <p>
     * - When no tag of the frame is estimated, all known tags of the frame share the exact same keys
     *   (poseKey, [mountKey], [intrinsicsKey], [timeOffsetKey]), so one factor covers the entire frame with corner positions
     *   pre-transformed into the field frame.
     * - When a tag is estimated, one factor covers all 4 corners of that tag's observation
     *   (poseKey, tagKey, [mountKey], [intrinsicsKey], [timeOffsetKey]).
     * <p>
     * When the linearized whitened Jacobian has more rows than total variable columns, linearize() applies an exact
     * deterministic Householder QR compression to [A | b] so GTSAM's smoother operates on a compact square factor.
     * <p>
     * A frame's capture time can be uncertain by Noise::captureTimeStandardDeviationSeconds. Every corner of the frame shares that one
     * timing error, so it is a nuisance variable of the frame, which the factor eliminates in closed form: its pixel errors are whitened
     * by (I + sigma_t^2 u u^T)^(-1/2), where u holds the whitened pixels' derivatives by the capture time. A camera moving fast thus
     * trusts its frames less along the direction a timing error moves the corners, and as much as before across it.
     */
    class BatchedReprojectionFactor : public gtsam::NonlinearFactor {
    public:
        struct Corner {
            Eigen::Vector3d point; ///< Corner in tag frame if tagPose is variable, or pre-transformed in field frame if tagPose is constant.
            Eigen::Vector2d pixel;
        };

        /** How the detected corners are uncertain. */
        struct Noise {
            /** The noise of each detected corner coordinate, in pixels. */
            double pixelStandardDeviation;
            /** The Huber loss's threshold, in standard deviations of a corner's pixel error. */
            double huberThreshold;
            /** How far the frame's real capture time may be from the one it reports; zero for a timestamp known exactly. */
            double captureTimeStandardDeviationSeconds;
        };

        BatchedReprojectionFactor(gtsam::Key robotPoseKey,
                                  const gtsam::Pose3 &keyToCapture,
                                  const gtsam::Vector6 &captureVelocity,
                                  double maximumNormalizedRadius,
                                  const Noise &noise,
                                  const FactorSlot<gtsam::Pose3> &tagPose,
                                  const FactorSlot<gtsam::Pose3> &robotToCamera,
                                  const FactorSlot<CameraModel::Intrinsics> &intrinsics,
                                  const FactorSlot<double> &timeOffsetSeconds,
                                  std::vector<Corner> corners);

        double error(const gtsam::Values &values) const override;

        gtsam::GaussianFactor::shared_ptr linearize(const gtsam::Values &values) const override;

        size_t dim() const override;

        gtsam::NonlinearFactor::shared_ptr clone() const override;

    private:
        static gtsam::KeyVector createKeys(gtsam::Key robotPoseKey,
                                           const FactorSlot<gtsam::Pose3> &tagPose,
                                           const FactorSlot<gtsam::Pose3> &robotToCamera,
                                           const FactorSlot<CameraModel::Intrinsics> &intrinsics,
                                           const FactorSlot<double> &timeOffsetSeconds);

        /**
         * @return how much eliminating the capture time's error lowers the frame's error: (u^T r)^2 / (2 (u^T u + sigma_t^-2)), with r the
         * whitened, Huber-weighted pixel errors and u their derivatives by the capture time. For Gaussian corners that is exactly the
         * drop to the least error over the timing error, to first order in it. With corners past the Huber threshold it is the same
         * expression with their weights held at the current residuals, as linearize() holds them: an approximation of that drop
         */
        double calculateCaptureTimeErrorReduction(const gtsam::Values &values) const;

        /**
         * @return the robot's motion from the pose key's time to the capture time corrected by the camera's time offset
         */
        gtsam::Pose3 calculateKeyToCorrectedCapture(double timeOffsetSeconds) const;

        gtsam::Pose3 keyToCapture;
        gtsam::Pose3 precomputedKeyToCamera;
        gtsam::Matrix3 precomputedKeyToCamRot;
        gtsam::Matrix3 precomputedKeyToCamRotT;
        Eigen::Vector3d precomputedKeyToCamTrans;
        gtsam::Vector6 captureVelocity;
        double maximumNormalizedRadius;
        double inversePixelStandardDeviation;
        double huberThreshold;
        double captureTimeVariance;
        bool hasPrecomputedKeyToCamera = false;
        FactorSlot<gtsam::Pose3> tagPose;
        FactorSlot<gtsam::Pose3> robotToCamera;
        FactorSlot<CameraModel::Intrinsics> intrinsics;
        FactorSlot<double> timeOffsetSeconds;
        std::vector<Corner> corners;
    };
}
