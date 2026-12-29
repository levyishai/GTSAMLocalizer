#pragma once

#include "gtsamlocalizer/CameraModel.h"
#include "gtsamlocalizer/ReprojectionFactor.h"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <vector>

namespace gtsamlocalizer {
    /**
     * Batches multiple tag-corner reprojection observations into one NonlinearFactor with exact per-corner 2D Huber robust loss and
     * IRLS linearization.
     * <p>
     * - When no tag of the frame is estimated, all known tags of the frame share the exact same keys
     *   (poseKey, [mountKey], [intrinsicsKey], [timeOffsetKey]), so one factor covers the entire frame with corner positions
     *   pre-transformed into the field frame.
     * - When tags are estimated and capture timestamps are exact, one factor covers the 4 corners of each estimated tag
     *   (poseKey, tagKey, [mountKey], [intrinsicsKey], [timeOffsetKey]).
     * - When capture timestamps are uncertain and tags are estimated, all tags of the frame (estimated and fixed) can share one factor
     *   with multiple variable tag keys so every corner of the frame shares the same shutter-time error.
     * <p>
     * When the linearized whitened Jacobian has more rows than total variable columns, linearize() applies an exact
     * deterministic Householder QR compression to [A | b] so GTSAM's smoother operates on a compact square factor.
     * <p>
     * A frame's capture time can be uncertain by Noise::captureTimeStandardDeviationSeconds. Every corner of the frame shares that one
     * timing error epsilon, so it is a nuisance variable of the frame. The factor minimizes the strictly convex 1D profile objective
     * E(x) = min_epsilon [ sum_i rho_k(||r_i(x) + u_i(x) * epsilon||_2) + epsilon^2 / (2 * sigma_t^2) ] over epsilon, evaluates Huber
     * weights at the post-timing residuals r_i + u_i * epsilon_hat, and eliminates epsilon in linearize() by whitening the weighted rows
     * with (I + sigma_t^2 u_w u_w^T)^(-1/2). A camera moving fast thus trusts its frames less along the direction a timing error moves
     * the corners, and keeps full precision and Huber robustness across it.
     */
    class BatchedReprojectionFactor : public gtsam::NonlinearFactor {
    public:
        struct Corner {
            Eigen::Vector3d point; ///< Corner in its tag's frame if tagSlotIndex >= 0, or pre-transformed in the field frame if tagSlotIndex < 0.
            Eigen::Vector2d pixel;
            int tagSlotIndex = -1; ///< Index into variableTagPoseKeys, or -1 for a corner already in the field frame.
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

        /**
         * Builds a factor that can cover multiple variable tags (and fixed tags with corner.tagSlotIndex < 0) in one frame, sharing a
         * single capture-time error across all corners.
         */
        BatchedReprojectionFactor(gtsam::Key robotPoseKey,
                                  const gtsam::Pose3 &keyToCapture,
                                  const gtsam::Vector6 &captureVelocity,
                                  double maximumNormalizedRadius,
                                  const Noise &noise,
                                  std::vector<gtsam::Key> variableTagPoseKeys,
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
                                           const std::vector<gtsam::Key> &variableTagPoseKeys,
                                           const FactorSlot<gtsam::Pose3> &robotToCamera,
                                           const FactorSlot<CameraModel::Intrinsics> &intrinsics,
                                           const FactorSlot<double> &timeOffsetSeconds);

        static std::vector<gtsam::Key> createSingleTagKeys(const FactorSlot<gtsam::Pose3> &tagPose);

        static std::vector<Corner> assignSingleTagSlot(std::vector<Corner> corners, bool isTagVariable);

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
        double captureTimeStandardDeviation;
        double captureTimeVariance;
        bool hasPrecomputedKeyToCamera = false;
        bool hasFixedTagCorners = false;
        std::vector<gtsam::Key> variableTagPoseKeys;
        FactorSlot<gtsam::Pose3> robotToCamera;
        FactorSlot<CameraModel::Intrinsics> intrinsics;
        FactorSlot<double> timeOffsetSeconds;
        std::vector<Corner> corners;
    };
}
