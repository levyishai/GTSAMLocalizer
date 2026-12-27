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
     */
    class BatchedReprojectionFactor : public gtsam::NonlinearFactor {
    public:
        struct Corner {
            Eigen::Vector3d point; ///< Corner in tag frame if tagPose is variable, or pre-transformed in field frame if tagPose is constant.
            Eigen::Vector2d pixel;
        };

        BatchedReprojectionFactor(gtsam::Key robotPoseKey,
                                  const gtsam::Pose3 &keyToCapture,
                                  const gtsam::Vector6 &captureVelocity,
                                  double maximumNormalizedRadius,
                                  double pixelStandardDeviation,
                                  double huberThreshold,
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
        bool hasPrecomputedKeyToCamera = false;
        FactorSlot<gtsam::Pose3> tagPose;
        FactorSlot<gtsam::Pose3> robotToCamera;
        FactorSlot<CameraModel::Intrinsics> intrinsics;
        FactorSlot<double> timeOffsetSeconds;
        std::vector<Corner> corners;
    };
}
