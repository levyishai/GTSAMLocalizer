#include "gtsamlocalizer/BatchedReprojectionFactor.h"

#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/nonlinear/Values.h>

#include <Eigen/QR>

#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

// linearize() calls Eigen::internal::householder_qr_inplace_unblocked, which Eigen may change without notice, so it is tied to the one
// version it was read against.
static_assert(EIGEN_WORLD_VERSION == 3 && EIGEN_MAJOR_VERSION == 4 && EIGEN_MINOR_VERSION == 0,
              "BatchedReprojectionFactor uses Eigen::internal::householder_qr_inplace_unblocked as Eigen 3.4.0 has it. For another Eigen, "
              "check again that it still takes (matrix, coefficients, temporary of at least the matrix's columns), that it goes through "
              "the columns in order with no pivoting, and that its reflector k changes only rows k and below, so the first rows of "
              "[A | b] end as [R | Q^T b]. Then change this version.");

namespace gtsamlocalizer {
    namespace {
        inline Eigen::Matrix<double, 2, 3> multiplyByCameraToOpticalRotation(const CameraModel::PointJacobian &pixelByOptical) {
            // cameraToOptical = [0 -1 0; 0 0 -1; 1 0 0], so J * R = [J.col(2), -J.col(0), -J.col(1)].
            Eigen::Matrix<double, 2, 3> out;
            out.col(0) = pixelByOptical.col(2);
            out.col(1) = -pixelByOptical.col(0);
            out.col(2) = -pixelByOptical.col(1);
            return out;
        }

        inline double huberLoss(double d, double k) {
            return d <= k ? 0.5 * d * d : k * (d - 0.5 * k);
        }

        inline double huberSqrtWeight(double d, double k) {
            return d <= k ? 1.0 : std::sqrt(k / d);
        }

        template<typename T>
        inline T getSlotValue(const FactorSlot<T> &slot, const gtsam::Values &values) {
            return slot.isVariable() ? values.at<T>(slot.key.value()) : slot.constantValue;
        }
    }

    BatchedReprojectionFactor::BatchedReprojectionFactor(gtsam::Key robotPoseKey,
                                                         const gtsam::Pose3 &keyToCapture,
                                                         const gtsam::Vector6 &captureVelocity,
                                                         double maximumNormalizedRadius,
                                                         double pixelStandardDeviation,
                                                         double huberThreshold,
                                                         const FactorSlot<gtsam::Pose3> &tagPose,
                                                         const FactorSlot<gtsam::Pose3> &robotToCamera,
                                                         const FactorSlot<CameraModel::Intrinsics> &intrinsics,
                                                         const FactorSlot<double> &timeOffsetSeconds,
                                                         std::vector<Corner> corners)
            : gtsam::NonlinearFactor(createKeys(robotPoseKey, tagPose, robotToCamera, intrinsics, timeOffsetSeconds)),
              keyToCapture(keyToCapture),
              captureVelocity(captureVelocity),
              maximumNormalizedRadius(maximumNormalizedRadius),
              inversePixelStandardDeviation(1.0 / pixelStandardDeviation),
              huberThreshold(huberThreshold),
              tagPose(tagPose),
              robotToCamera(robotToCamera),
              intrinsics(intrinsics),
              timeOffsetSeconds(timeOffsetSeconds),
              corners(std::move(corners)) {
        if (!(huberThreshold > 0))
            throw std::invalid_argument("BatchedReprojectionFactor: the Huber threshold must be positive");
        if (!this->robotToCamera.isVariable() && !this->timeOffsetSeconds.isVariable()) {
            const double dt = this->timeOffsetSeconds.constantValue;
            const gtsam::Pose3 keyToCorrectedCapture = (dt == 0.0)
                                                       ? this->keyToCapture
                                                       : (this->keyToCapture * gtsam::Pose3::Expmap(this->captureVelocity * dt));
            precomputedKeyToCamera = keyToCorrectedCapture * this->robotToCamera.constantValue;
            hasPrecomputedKeyToCamera = true;
        }
    }

    gtsam::KeyVector BatchedReprojectionFactor::createKeys(gtsam::Key robotPoseKey,
                                                           const FactorSlot<gtsam::Pose3> &tagPose,
                                                           const FactorSlot<gtsam::Pose3> &robotToCamera,
                                                           const FactorSlot<CameraModel::Intrinsics> &intrinsics,
                                                           const FactorSlot<double> &timeOffsetSeconds) {
        gtsam::KeyVector keys;
        keys.reserve(5);
        keys.push_back(robotPoseKey);
        if (tagPose.isVariable())
            keys.push_back(tagPose.key.value());
        if (robotToCamera.isVariable())
            keys.push_back(robotToCamera.key.value());
        if (intrinsics.isVariable())
            keys.push_back(intrinsics.key.value());
        if (timeOffsetSeconds.isVariable())
            keys.push_back(timeOffsetSeconds.key.value());
        return keys;
    }

    /**
     * The rows the corners give, two each. linearize() may return fewer: it compresses them to as many rows as the keys have columns,
     * which holds the same information.
     */
    size_t BatchedReprojectionFactor::dim() const {
        return corners.size() * 2;
    }

    gtsam::NonlinearFactor::shared_ptr BatchedReprojectionFactor::clone() const {
        return std::make_shared<BatchedReprojectionFactor>(*this);
    }

    double BatchedReprojectionFactor::error(const gtsam::Values &values) const {
        const gtsam::Pose3 fieldToKeyRobot = values.at<gtsam::Pose3>(keys()[0]);
        const bool isTagVar = tagPose.isVariable();
        const gtsam::Pose3 fieldToTag = isTagVar ? values.at<gtsam::Pose3>(tagPose.key.value()) : gtsam::Pose3();
        const CameraModel::Intrinsics intrinsicsVal = getSlotValue(intrinsics, values);
        const double fx = intrinsicsVal[0];
        const CameraModel cameraModel(intrinsicsVal);

        gtsam::Pose3 keyToCam;
        if (hasPrecomputedKeyToCamera) {
            keyToCam = precomputedKeyToCamera;
        } else {
            const gtsam::Pose3 mountVal = getSlotValue(robotToCamera, values);
            const double dt = getSlotValue(timeOffsetSeconds, values);
            const gtsam::Pose3 keyToCorrected = (dt == 0.0) ? keyToCapture : (keyToCapture * gtsam::Pose3::Expmap(captureVelocity * dt));
            keyToCam = keyToCorrected * mountVal;
        }
        const gtsam::Pose3 fieldToCamera = fieldToKeyRobot * keyToCam;

        double totalLoss = 0.0;
        for (const Corner &corner : corners) {
            const gtsam::Point3 cornerInField = isTagVar ? fieldToTag.transformFrom(corner.point) : corner.point;
            const gtsam::Point3 cornerInCamera = fieldToCamera.transformTo(cornerInField);
            const Eigen::Vector3d optical(-cornerInCamera.y(), -cornerInCamera.z(), cornerInCamera.x());

            Eigen::Vector2d residual;
            if (!CameraModel::canProject(optical, maximumNormalizedRadius)) {
                residual = Eigen::Vector2d::Constant(2.0 * fx);
            } else {
                residual = cameraModel.project(optical) - corner.pixel;
            }
            const double d = residual.norm() * inversePixelStandardDeviation;
            totalLoss += huberLoss(d, huberThreshold);
        }
        return totalLoss;
    }

    gtsam::GaussianFactor::shared_ptr BatchedReprojectionFactor::linearize(const gtsam::Values &values) const {
        const gtsam::Pose3 fieldToKeyRobot = values.at<gtsam::Pose3>(keys()[0]);
        const bool isTagVar = tagPose.isVariable();
        const bool isMountVar = robotToCamera.isVariable();
        const bool isIntrVar = intrinsics.isVariable();
        const bool isTimeVar = timeOffsetSeconds.isVariable();

        const gtsam::Pose3 fieldToTag = isTagVar ? values.at<gtsam::Pose3>(tagPose.key.value()) : gtsam::Pose3();
        const CameraModel::Intrinsics intrinsicsVal = getSlotValue(intrinsics, values);
        const double fx = intrinsicsVal[0];
        const CameraModel cameraModel(intrinsicsVal);

        // Precompute key offsets and total column dimension.
        const Eigen::Index totalRows = static_cast<Eigen::Index>(corners.size() * 2);
        std::array<Eigen::Index, 5> colOffsets{};
        std::array<Eigen::Index, 5> colDims{};
        size_t numKeys = 0;
        Eigen::Index totalCols = 0;
        auto addCol = [&](Eigen::Index d) -> Eigen::Index {
            const Eigen::Index off = totalCols;
            colOffsets[numKeys] = off;
            colDims[numKeys] = d;
            numKeys++;
            totalCols += d;
            return off;
        };
        const Eigen::Index poseCol = addCol(6);
        const Eigen::Index tagCol = isTagVar ? addCol(6) : -1;
        const Eigen::Index mountCol = isMountVar ? addCol(6) : -1;
        const Eigen::Index intrCol = isIntrVar ? addCol(CameraModel::INTRINSICS_DIMENSION) : -1;
        const Eigen::Index timeCol = isTimeVar ? addCol(1) : -1;

        // Augmented whitened matrix [A | b] (last column is RHS b = -w * residual).
        Eigen::MatrixXd Ab = Eigen::MatrixXd::Zero(totalRows, totalCols + 1);

        gtsam::Pose3 keyToCorrectedCapture;
        gtsam::Pose3 mountVal;
        gtsam::Matrix3 keyToCamRotT;
        if (hasPrecomputedKeyToCamera) {
            keyToCamRotT = precomputedKeyToCamera.rotation().matrix().transpose();
        } else {
            mountVal = getSlotValue(robotToCamera, values);
            const double dt = getSlotValue(timeOffsetSeconds, values);
            keyToCorrectedCapture = (dt == 0.0) ? keyToCapture : (keyToCapture * gtsam::Pose3::Expmap(captureVelocity * dt));
        }

        for (size_t c = 0; c < corners.size(); c++) {
            const Corner &corner = corners[c];
            const Eigen::Index row = static_cast<Eigen::Index>(c * 2);

            gtsam::Matrix36 cornerInFieldByTagPose;
            const gtsam::Point3 cornerInField = isTagVar
                    ? fieldToTag.transformFrom(corner.point, &cornerInFieldByTagPose)
                    : corner.point;

            gtsam::Matrix36 cornerInKeyRobotByRobotPose;
            gtsam::Matrix3 cornerInKeyRobotByCornerInField;
            const gtsam::Point3 cornerInKeyRobot = fieldToKeyRobot.transformTo(
                    cornerInField, &cornerInKeyRobotByRobotPose, isTagVar ? &cornerInKeyRobotByCornerInField : nullptr);

            gtsam::Point3 cornerInCamera;
            gtsam::Matrix36 cornerInCaptureByCorrection, cornerInCameraByMount;
            gtsam::Matrix3 cornerInCaptureByKeyRobot, cornerInCameraByCaptureRobot;

            if (hasPrecomputedKeyToCamera) {
                cornerInCamera = precomputedKeyToCamera.transformTo(cornerInKeyRobot);
            } else {
                const gtsam::Point3 cornerInCaptureRobot = keyToCorrectedCapture.transformTo(
                        cornerInKeyRobot,
                        isTimeVar ? &cornerInCaptureByCorrection : nullptr,
                        &cornerInCaptureByKeyRobot);
                cornerInCamera = mountVal.transformTo(
                        cornerInCaptureRobot,
                        isMountVar ? &cornerInCameraByMount : nullptr,
                        &cornerInCameraByCaptureRobot);
            }

            const Eigen::Vector3d optical(-cornerInCamera.y(), -cornerInCamera.z(), cornerInCamera.x());
            if (!CameraModel::canProject(optical, maximumNormalizedRadius)) {
                const Eigen::Vector2d residual = Eigen::Vector2d::Constant(2.0 * fx);
                const double d = residual.norm() * inversePixelStandardDeviation;
                const double scale = huberSqrtWeight(d, huberThreshold) * inversePixelStandardDeviation;
                // Jacobians remain zero, matching ReprojectionFactor out-of-view semantics.
                Ab.block<2, 1>(row, totalCols) = -scale * residual;
                continue;
            }

            CameraModel::PointJacobian pixelByOptical;
            CameraModel::IntrinsicsJacobian pixelByIntrinsics;
            const Eigen::Vector2d predictedPixel = cameraModel.project(
                    optical, &pixelByOptical, isIntrVar ? &pixelByIntrinsics : nullptr);

            const Eigen::Vector2d residual = predictedPixel - corner.pixel;
            const double d = residual.norm() * inversePixelStandardDeviation;
            const double scale = huberSqrtWeight(d, huberThreshold) * inversePixelStandardDeviation;

            Ab.block<2, 1>(row, totalCols) = -scale * residual;

            const Eigen::Matrix<double, 2, 3> pixelByCornerInCamera = scale * multiplyByCameraToOpticalRotation(pixelByOptical);
            if (hasPrecomputedKeyToCamera) {
                // d(cornerInCamera)/d(cornerInKeyRobot) = R_keyToCam^T.
                const Eigen::Matrix<double, 2, 3> pixelByCornerInKeyRobot = pixelByCornerInCamera * keyToCamRotT;
                Ab.block<2, 6>(row, poseCol).noalias() = pixelByCornerInKeyRobot * cornerInKeyRobotByRobotPose;
                if (isTagVar)
                    Ab.block<2, 6>(row, tagCol).noalias() = (pixelByCornerInKeyRobot * cornerInKeyRobotByCornerInField) * cornerInFieldByTagPose;
            } else {
                const Eigen::Matrix<double, 2, 3> pixelByCornerInCaptureRobot = pixelByCornerInCamera * cornerInCameraByCaptureRobot;
                const Eigen::Matrix<double, 2, 3> pixelByCornerInKeyRobot = pixelByCornerInCaptureRobot * cornerInCaptureByKeyRobot;
                Ab.block<2, 6>(row, poseCol).noalias() = pixelByCornerInKeyRobot * cornerInKeyRobotByRobotPose;
                if (isTagVar)
                    Ab.block<2, 6>(row, tagCol).noalias() = (pixelByCornerInKeyRobot * cornerInKeyRobotByCornerInField) * cornerInFieldByTagPose;
                if (isMountVar)
                    Ab.block<2, 6>(row, mountCol).noalias() = pixelByCornerInCamera * cornerInCameraByMount;
                if (isTimeVar)
                    Ab.block<2, 1>(row, timeCol).noalias() = (pixelByCornerInCaptureRobot * cornerInCaptureByCorrection) * captureVelocity;
            }
            if (isIntrVar)
                Ab.block<2, CameraModel::INTRINSICS_DIMENSION>(row, intrCol) = scale * pixelByIntrinsics;
        }

        // Exact deterministic QR pre-compression when overdetermined (totalRows > totalCols).
        // Running unblocked Householder QR on [A | b] transforms rows 0..totalCols-1 into [R | Q1^T b];
        // the final reflector (k = totalCols) only touches rows >= totalCols and leaves rows 0..totalCols-1 intact.
        Eigen::Index outRows = totalRows;
        if (totalRows > totalCols) {
            Eigen::VectorXd hCoeffs(totalCols + 1);
            Eigen::VectorXd temp(totalCols + 1);
            Eigen::internal::householder_qr_inplace_unblocked(Ab, hCoeffs, temp.data());
            Ab.topLeftCorner(totalCols, totalCols).triangularView<Eigen::StrictlyLower>().setZero();
            outRows = totalCols;
        }

        // Construct JacobianFactor with pre-whitened unit noise model.
        std::vector<std::pair<gtsam::Key, gtsam::Matrix>> terms;
        terms.reserve(numKeys);
        for (size_t i = 0; i < numKeys; i++)
            terms.emplace_back(keys()[i], Ab.block(0, colOffsets[i], outRows, colDims[i]));
        return std::make_shared<gtsam::JacobianFactor>(terms, Ab.block(0, totalCols, outRows, 1));
    }
}
