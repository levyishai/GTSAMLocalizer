#pragma once

#include "gtsamlocalizer/CameraModel.h"
#include "gtsamlocalizer/ReprojectionFactor.h"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <vector>

namespace gtsamlocalizer {
    /**
     * Batches the tag-corner reprojection observations of a frame into one NonlinearFactor with exact per-corner 2D Huber robust loss
     * and IRLS linearization.
     * <p>
     * - When no tag of the frame is estimated, all known tags of the frame share the exact same keys
     *   (poseKey, [mountKey], [intrinsicsKey], [timeOffsetKey]), so one factor covers the entire frame with corner positions
     *   pre-transformed into the field frame.
     * - When a tag is estimated and the capture time is exact, one factor covers all 4 corners of that tag's observation
     *   (poseKey, tagKey, [mountKey], [intrinsicsKey], [timeOffsetKey]).
     * - When tags are estimated and the capture time is uncertain, one factor covers the entire frame again, with a key for each
     *   estimated tag (poseKey, tagKeys..., [mountKey], [intrinsicsKey], [timeOffsetKey]): the frame's one timing error can only be
     *   eliminated from all of its corners together.
     * <p>
     * When the linearized whitened Jacobian has more rows than total variable columns, linearize() applies an exact
     * deterministic Householder QR compression to [A | b] so GTSAM's smoother operates on a compact square factor.
     * <p>
     * A frame's capture time can be uncertain by Noise::captureTimeStandardDeviationSeconds. Every corner of the frame shares that one
     * timing error, epsilon, so it is a nuisance variable of the frame, which the factor eliminates. Its error is the least over epsilon
     * of sum_i huber(|r_i + u_i epsilon|) + epsilon^2 / (2 sigma_t^2), where r_i is a corner's whitened residual and u_i its derivative
     * by the capture time. linearize() takes each corner's Huber weight at its residual with that epsilon taken out, and whitens the
     * weighted rows by (I + sigma_t^2 u u^T)^(-1/2). A camera moving fast thus trusts its frames less along the direction a timing error
     * moves the corners, and as much as before across it; and a frame that is only late is not taken for a frame of outliers.
     * <p>
     * A whole tag can also be shifted in the picture, by Noise::tagShiftStandardDeviationPixels along each axis: a tag a little off its
     * place, a camera pointed a little off or a leaning robot move its four corners alike. The corners' noise is then sigma^2 I along an
     * axis plus the shift's variance between every two corners of the tag, and whitening by it takes most of the tag's mean residual out
     * of its corners. The tag's size and shape in the picture keep what they say; where it is says less. The Huber loss is that of the
     * whitened corners, and the capture time is eliminated from them.
     */
    class BatchedReprojectionFactor : public gtsam::NonlinearFactor {
    public:
        struct Corner {
            Eigen::Vector3d point; ///< Corner in its tag's frame if its tag is estimated, or pre-transformed in the field frame if not.
            Eigen::Vector2d pixel;
            int tagSlotIndex = -1; ///< Which of the factor's estimated tags the corner is on, or -1 for a corner in the field frame.
        };

        /** How the detected corners are uncertain. */
        struct Noise {
            /** The noise of each detected corner coordinate, in pixels, independent of the others. */
            double pixelStandardDeviation;
            /** The Huber loss's threshold, in standard deviations of a corner's pixel error. */
            double huberThreshold;
            /** How far the frame's real capture time may be from the one it reports; zero for a timestamp known exactly. */
            double captureTimeStandardDeviationSeconds;
            /** How far a whole tag may be shifted in the picture, all four corners alike, in pixels along each axis; zero for none. */
            double tagShiftStandardDeviationPixels = 0;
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
         * With a tag shift, the corners come tag by tag, four each.
         * <p>
         * A factor of a whole frame with several estimated tags, for a frame whose capture time is uncertain. Each corner says through
         * its tagSlotIndex which of the tag keys it is on, or that it is on a fixed tag and already in the field frame.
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

        /**
         * @param toCamera gives a corner's point in the camera's frame, by the corner's index
         * @return the error of a frame whose corners share an error, its capture time's or their tags' shifts, at the camera the caller has
         * already placed
         */
        template<typename ToCamera>
        double calculateErrorWithSharedNoise(const CameraModel &cameraModel, double fx, const gtsam::Pose3 &robotToCameraValue,
                                                  const ToCamera &toCamera) const;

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
        /** The tag shift's variance, in units of the corners' own. */
        double relativeTagShiftVariance;
        bool hasPrecomputedKeyToCamera = false;
        bool hasFixedTagCorners = false;
        std::vector<gtsam::Key> variableTagPoseKeys;
        FactorSlot<gtsam::Pose3> robotToCamera;
        FactorSlot<CameraModel::Intrinsics> intrinsics;
        FactorSlot<double> timeOffsetSeconds;
        std::vector<Corner> corners;
    };
}
