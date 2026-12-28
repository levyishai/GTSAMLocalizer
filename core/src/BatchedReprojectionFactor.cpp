/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/BatchedReprojectionFactor.h"

#include <gtsam/base/VerticalBlockMatrix.h>
#include <gtsam/linear/JacobianFactor.h>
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

        struct LinearizeContext {
            const std::vector<BatchedReprojectionFactor::Corner> *corners;
            const CameraModel *cameraModel;
            gtsam::Matrix3 keyToCamRot;
            gtsam::Matrix3 keyToCamRotT;
            Eigen::Vector3d keyToCamTrans;
            gtsam::Matrix3 pointRot;
            Eigen::Vector3d pointTrans;
            /** The camera's velocity in its own frame, when the time offset is a variable or the capture time is uncertain. */
            gtsam::Vector6 cameraVelocity;
            /** Where to write each row's derivative by the capture time, for its uncertainty; null when it is known exactly. */
            double *timeDerivatives;
            double fx;
            double maxRadius;
            double invPixelSigma;
            double huberK;
            Eigen::Index totalCols;
            Eigen::Index poseCol;
            Eigen::Index tagCol;
            Eigen::Index mountCol;
            Eigen::Index intrCol;
            Eigen::Index timeCol;
            bool isTagVar;
            bool isMountVar;
            bool isIntrVar;
            bool isTimeVar;
        };

        template<typename MatrixType>
        inline void writeCornerRow(MatrixType &Ab, const LinearizeContext &ctx, size_t idx,
                                   const Eigen::Vector3d &pCam, const Eigen::Vector2d &predPixel,
                                   const CameraModel::PointJacobian &pixelByOptical,
                                   const CameraModel::IntrinsicsJacobian *pixelByIntrinsics) {
            const Eigen::Index row = static_cast<Eigen::Index>(idx * 2);
            const auto &corner = (*ctx.corners)[idx];
            const Eigen::Vector2d residual = predPixel - corner.pixel;
            const double d = residual.norm() * ctx.invPixelSigma;
            const double scale = huberSqrtWeight(d, ctx.huberK) * ctx.invPixelSigma;

            Ab(row, ctx.totalCols) = -scale * residual.x();
            Ab(row + 1, ctx.totalCols) = -scale * residual.y();

            const Eigen::Matrix<double, 2, 3> pixelByCam = scale * ReprojectionFactor::multiplyByCameraToOpticalRotation(pixelByOptical);
            const Eigen::Matrix<double, 2, 3> pixelByKey = pixelByCam * ctx.keyToCamRotT;
            const Eigen::Vector3d pKey = ctx.keyToCamRot * pCam + ctx.keyToCamTrans;
            Ab.template block<2, 6>(row, ctx.poseCol) = ReprojectionFactor::calculatePixelByObserverPose(pixelByKey, pKey);

            if (ctx.isTagVar) {
                const Eigen::Matrix<double, 2, 3> pixelByTag = pixelByCam * ctx.pointRot;
                Ab.template block<2, 6>(row, ctx.tagCol) = ReprojectionFactor::calculatePixelByObjectPose(pixelByTag, corner.point);
            }
            if (ctx.isMountVar)
                Ab.template block<2, 6>(row, ctx.mountCol) = ReprojectionFactor::calculatePixelByObserverPose(pixelByCam, pCam);
            if (ctx.isIntrVar) {
                Ab.template block<2, CameraModel::INTRINSICS_DIMENSION>(row, ctx.intrCol) = scale * (*pixelByIntrinsics);
            }
            if (ctx.isTimeVar || ctx.timeDerivatives != nullptr) {
                const Eigen::Vector2d pixelByTime = ReprojectionFactor::calculatePixelByTimeOffset(
                        pixelByCam, pCam, ctx.cameraVelocity.head<3>(), ctx.cameraVelocity.tail<3>());
                if (ctx.isTimeVar) {
                    Ab(row, ctx.timeCol) = pixelByTime.x();
                    Ab(row + 1, ctx.timeCol) = pixelByTime.y();
                }
                if (ctx.timeDerivatives != nullptr) {
                    ctx.timeDerivatives[row] = pixelByTime.x();
                    ctx.timeDerivatives[row + 1] = pixelByTime.y();
                }
            }
        }

        template<typename MatrixType>
        inline void writeOutOfViewRow(MatrixType &Ab, const LinearizeContext &ctx, size_t idx) {
            const Eigen::Index row = static_cast<Eigen::Index>(idx * 2);
            const Eigen::Vector2d residual = ReprojectionFactor::createOutOfViewResidual(ctx.fx);
            const double d = residual.norm() * ctx.invPixelSigma;
            const double scale = huberSqrtWeight(d, ctx.huberK) * ctx.invPixelSigma;
            Ab(row, ctx.totalCols) = -scale * residual.x();
            Ab(row + 1, ctx.totalCols) = -scale * residual.y();
        }

        template<typename MatrixType>
        void fillAugmentedMatrix(MatrixType &Ab, const LinearizeContext &ctx) {
            const auto &corners = *ctx.corners;
            const size_t n = corners.size();
            size_t c = 0;
            for (; c + 1 < n; c += 2) {
                const Eigen::Vector3d pCam0 = ctx.pointRot * corners[c].point + ctx.pointTrans;
                const Eigen::Vector3d pCam1 = ctx.pointRot * corners[c + 1].point + ctx.pointTrans;
                const Eigen::Vector3d opt0(-pCam0.y(), -pCam0.z(), pCam0.x());
                const Eigen::Vector3d opt1(-pCam1.y(), -pCam1.z(), pCam1.x());
                const bool ok0 = CameraModel::canProject(opt0, ctx.maxRadius);
                const bool ok1 = CameraModel::canProject(opt1, ctx.maxRadius);

                if (ok0 && ok1) {
                    Eigen::Vector2d pix0, pix1;
                    CameraModel::PointJacobian jPt0, jPt1;
                    CameraModel::IntrinsicsJacobian jIntr0, jIntr1;
                    ctx.cameraModel->project2(opt0, opt1, pix0, pix1, &jPt0, &jPt1,
                                              ctx.isIntrVar ? &jIntr0 : nullptr,
                                              ctx.isIntrVar ? &jIntr1 : nullptr);
                    writeCornerRow(Ab, ctx, c, pCam0, pix0, jPt0, ctx.isIntrVar ? &jIntr0 : nullptr);
                    writeCornerRow(Ab, ctx, c + 1, pCam1, pix1, jPt1, ctx.isIntrVar ? &jIntr1 : nullptr);
                } else {
                    if (ok0) {
                        CameraModel::PointJacobian jPt;
                        CameraModel::IntrinsicsJacobian jIntr;
                        const Eigen::Vector2d pix = ctx.cameraModel->project(opt0, &jPt, ctx.isIntrVar ? &jIntr : nullptr);
                        writeCornerRow(Ab, ctx, c, pCam0, pix, jPt, ctx.isIntrVar ? &jIntr : nullptr);
                    } else {
                        writeOutOfViewRow(Ab, ctx, c);
                    }
                    if (ok1) {
                        CameraModel::PointJacobian jPt;
                        CameraModel::IntrinsicsJacobian jIntr;
                        const Eigen::Vector2d pix = ctx.cameraModel->project(opt1, &jPt, ctx.isIntrVar ? &jIntr : nullptr);
                        writeCornerRow(Ab, ctx, c + 1, pCam1, pix, jPt, ctx.isIntrVar ? &jIntr : nullptr);
                    } else {
                        writeOutOfViewRow(Ab, ctx, c + 1);
                    }
                }
            }
            if (c < n) {
                const Eigen::Vector3d pCam = ctx.pointRot * corners[c].point + ctx.pointTrans;
                const Eigen::Vector3d opt(-pCam.y(), -pCam.z(), pCam.x());
                if (CameraModel::canProject(opt, ctx.maxRadius)) {
                    CameraModel::PointJacobian jPt;
                    CameraModel::IntrinsicsJacobian jIntr;
                    const Eigen::Vector2d pix = ctx.cameraModel->project(opt, &jPt, ctx.isIntrVar ? &jIntr : nullptr);
                    writeCornerRow(Ab, ctx, c, pCam, pix, jPt, ctx.isIntrVar ? &jIntr : nullptr);
                } else {
                    writeOutOfViewRow(Ab, ctx, c);
                }
            }
        }

        /**
         * The compressed [A | b] of a frame of up to this many rows and columns is built in a matrix of a fixed largest size, without
         * memory from the heap: 16 corners, two rows each, and the 25 columns of a pose, a mount, the intrinsics and a time offset, with
         * one more for b.
         */
        constexpr Eigen::Index MAXIMUM_FIXED_SIZE_ROWS = 32;
        constexpr Eigen::Index MAXIMUM_FIXED_SIZE_COLUMNS = 26;

        /** The columns of the widest [A | b]: the robot pose, a tag, the mount, the intrinsics, the time offset, and b. */
        constexpr Eigen::Index MAXIMUM_AUGMENTED_COLUMNS = 3 * 6 + CameraModel::INTRINSICS_DIMENSION + 1 + 1;

        /**
         * Eliminates the frame's capture-time error from [A | b]: whitens the rows by W = (I + sigma_t^2 u u^T)^(-1/2) =
         * I - c u u^T / (u^T u), with c = 1 - 1 / sqrt(1 + sigma_t^2 u^T u) and u the rows' derivatives by the capture time. Then
         * |W (A x - b)|^2 = (A x - b)^T (I + sigma_t^2 u u^T)^(-1) (A x - b), the error with the timing error's own Gaussian
         * eliminated, and the rank-one W costs O(rows * columns).
         */
        template<typename MatrixType>
        void eliminateCaptureTimeError(MatrixType &Ab, const double *timeDerivatives, double captureTimeVariance) {
            const Eigen::Map<const Eigen::VectorXd> u(timeDerivatives, Ab.rows());
            const double uSquaredNorm = u.squaredNorm();
            if (!(uSquaredNorm > 0))
                return;
            const double c = 1.0 - 1.0 / std::sqrt(1.0 + captureTimeVariance * uSquaredNorm);
            Eigen::Matrix<double, 1, Eigen::Dynamic, Eigen::RowMajor, 1, MAXIMUM_AUGMENTED_COLUMNS> projection(Ab.cols());
            projection.noalias() = (c / uSquaredNorm) * (u.transpose() * Ab);
            Ab.noalias() -= u * projection;
        }

        // The column sizes are given as a std::array as long as the number of keys, as GTSAM's own JacobianFactor constructors
        // give theirs: they then need no container on the heap, and the loop that fills the block offsets has a length known
        // when compiling.
        gtsam::VerticalBlockMatrix makeVerticalBlockMatrix(const std::array<size_t, 5> &colDims, size_t numKeys,
                                                           Eigen::Index rows) {
            switch (numKeys) {
                case 1:
                    return gtsam::VerticalBlockMatrix(std::array<size_t, 1>{colDims[0]}, rows, true);
                case 2:
                    return gtsam::VerticalBlockMatrix(std::array<size_t, 2>{colDims[0], colDims[1]}, rows, true);
                case 3:
                    return gtsam::VerticalBlockMatrix(std::array<size_t, 3>{colDims[0], colDims[1], colDims[2]}, rows, true);
                case 4:
                    return gtsam::VerticalBlockMatrix(std::array<size_t, 4>{colDims[0], colDims[1], colDims[2], colDims[3]}, rows, true);
                default:
                    return gtsam::VerticalBlockMatrix(colDims, rows, true);
            }
        }
    }

    BatchedReprojectionFactor::BatchedReprojectionFactor(gtsam::Key robotPoseKey,
                                                         const gtsam::Pose3 &keyToCapture,
                                                         const gtsam::Vector6 &captureVelocity,
                                                         double maximumNormalizedRadius,
                                                         const Noise &noise,
                                                         const FactorSlot<gtsam::Pose3> &tagPose,
                                                         const FactorSlot<gtsam::Pose3> &robotToCamera,
                                                         const FactorSlot<CameraModel::Intrinsics> &intrinsics,
                                                         const FactorSlot<double> &timeOffsetSeconds,
                                                         std::vector<Corner> corners)
            : gtsam::NonlinearFactor(createKeys(robotPoseKey, tagPose, robotToCamera, intrinsics, timeOffsetSeconds)),
              keyToCapture(keyToCapture),
              precomputedKeyToCamRot(gtsam::Matrix3::Identity()),
              precomputedKeyToCamRotT(gtsam::Matrix3::Identity()),
              precomputedKeyToCamTrans(Eigen::Vector3d::Zero()),
              captureVelocity(captureVelocity),
              maximumNormalizedRadius(maximumNormalizedRadius),
              inversePixelStandardDeviation(1.0 / noise.pixelStandardDeviation),
              huberThreshold(noise.huberThreshold),
              captureTimeVariance(noise.captureTimeStandardDeviationSeconds * noise.captureTimeStandardDeviationSeconds),
              tagPose(tagPose),
              robotToCamera(robotToCamera),
              intrinsics(intrinsics),
              timeOffsetSeconds(timeOffsetSeconds),
              corners(std::move(corners)) {
        if (!(huberThreshold > 0))
            throw std::invalid_argument("BatchedReprojectionFactor: the Huber threshold must be positive");
        if (!(captureTimeVariance >= 0) || !std::isfinite(captureTimeVariance))
            throw std::invalid_argument("BatchedReprojectionFactor: the capture time standard deviation must be finite and not negative");
        if (!(noise.pixelStandardDeviation > 0))
            throw std::invalid_argument("BatchedReprojectionFactor: the pixel standard deviation must be positive");
        if (!this->robotToCamera.isVariable() && !this->timeOffsetSeconds.isVariable()) {
            precomputedKeyToCamera = calculateKeyToCorrectedCapture(this->timeOffsetSeconds.constantValue) * this->robotToCamera.constantValue;
            precomputedKeyToCamRot = precomputedKeyToCamera.rotation().matrix();
            precomputedKeyToCamRotT = precomputedKeyToCamRot.transpose();
            precomputedKeyToCamTrans = precomputedKeyToCamera.translation();
            hasPrecomputedKeyToCamera = true;
        }
    }

    gtsam::Pose3 BatchedReprojectionFactor::calculateKeyToCorrectedCapture(double timeOffsetSeconds) const {
        return timeOffsetSeconds == 0.0 ? keyToCapture : keyToCapture * gtsam::Pose3::Expmap(captureVelocity * timeOffsetSeconds);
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
        const CameraModel::Intrinsics intrinsicsVal = getSlotValue(intrinsics, values);
        const double fx = intrinsicsVal[0];
        const CameraModel cameraModel(intrinsicsVal);

        gtsam::Pose3 fieldToCamera;
        if (hasPrecomputedKeyToCamera) {
            fieldToCamera = fieldToKeyRobot * precomputedKeyToCamera;
        } else {
            const gtsam::Pose3 mountVal = getSlotValue(robotToCamera, values);
            fieldToCamera = fieldToKeyRobot * (calculateKeyToCorrectedCapture(getSlotValue(timeOffsetSeconds, values)) * mountVal);
        }

        gtsam::Matrix3 pointRot;
        Eigen::Vector3d pointTrans;
        if (isTagVar) {
            const gtsam::Pose3 camToTag = fieldToCamera.between(values.at<gtsam::Pose3>(tagPose.key.value()));
            pointRot = camToTag.rotation().matrix();
            pointTrans = camToTag.translation();
        } else {
            pointRot = fieldToCamera.rotation().matrix().transpose();
            pointTrans = -(pointRot * fieldToCamera.translation());
        }

        double totalLoss = 0.0;
        const size_t n = corners.size();
        size_t c = 0;
        for (; c + 1 < n; c += 2) {
            const Eigen::Vector3d pCam0 = pointRot * corners[c].point + pointTrans;
            const Eigen::Vector3d pCam1 = pointRot * corners[c + 1].point + pointTrans;
            const Eigen::Vector3d opt0(-pCam0.y(), -pCam0.z(), pCam0.x());
            const Eigen::Vector3d opt1(-pCam1.y(), -pCam1.z(), pCam1.x());
            const bool ok0 = CameraModel::canProject(opt0, maximumNormalizedRadius);
            const bool ok1 = CameraModel::canProject(opt1, maximumNormalizedRadius);
            if (ok0 && ok1) {
                Eigen::Vector2d pix0, pix1;
                cameraModel.project2(opt0, opt1, pix0, pix1);
                const double d0 = (pix0 - corners[c].pixel).norm() * inversePixelStandardDeviation;
                const double d1 = (pix1 - corners[c + 1].pixel).norm() * inversePixelStandardDeviation;
                totalLoss += huberLoss(d0, huberThreshold) + huberLoss(d1, huberThreshold);
            } else {
                const Eigen::Vector2d res0 = ok0 ? Eigen::Vector2d(cameraModel.project(opt0) - corners[c].pixel)
                                                 : ReprojectionFactor::createOutOfViewResidual(fx);
                const Eigen::Vector2d res1 = ok1 ? Eigen::Vector2d(cameraModel.project(opt1) - corners[c + 1].pixel)
                                                 : ReprojectionFactor::createOutOfViewResidual(fx);
                totalLoss += huberLoss(res0.norm() * inversePixelStandardDeviation, huberThreshold)
                           + huberLoss(res1.norm() * inversePixelStandardDeviation, huberThreshold);
            }
        }
        if (c < n) {
            const Eigen::Vector3d pCam = pointRot * corners[c].point + pointTrans;
            const Eigen::Vector3d opt(-pCam.y(), -pCam.z(), pCam.x());
            const Eigen::Vector2d res = CameraModel::canProject(opt, maximumNormalizedRadius)
                                        ? Eigen::Vector2d(cameraModel.project(opt) - corners[c].pixel)
                                        : ReprojectionFactor::createOutOfViewResidual(fx);
            totalLoss += huberLoss(res.norm() * inversePixelStandardDeviation, huberThreshold);
        }
        if (captureTimeVariance > 0)
            totalLoss -= calculateCaptureTimeErrorReduction(values);
        return totalLoss;
    }

    double BatchedReprojectionFactor::calculateCaptureTimeErrorReduction(const gtsam::Values &values) const {
        const gtsam::Pose3 fieldToKeyRobot = values.at<gtsam::Pose3>(keys()[0]);
        const CameraModel cameraModel(getSlotValue(intrinsics, values));
        const gtsam::Pose3 mountVal = getSlotValue(robotToCamera, values);
        const gtsam::Pose3 fieldToCamera = fieldToKeyRobot * (calculateKeyToCorrectedCapture(getSlotValue(timeOffsetSeconds, values)) * mountVal);
        const gtsam::Pose3 cameraToPoints = tagPose.isVariable() ? fieldToCamera.between(values.at<gtsam::Pose3>(tagPose.key.value()))
                                                                 : fieldToCamera.inverse();
        const gtsam::Vector6 cameraVelocity = mountVal.inverse().AdjointMap() * captureVelocity;

        double uDotR = 0.0;
        double uSquaredNorm = 0.0;
        for (const Corner &corner : corners) {
            const Eigen::Vector3d pCam = cameraToPoints.transformFrom(corner.point);
            const Eigen::Vector3d opt(-pCam.y(), -pCam.z(), pCam.x());
            if (!CameraModel::canProject(opt, maximumNormalizedRadius))
                continue;
            CameraModel::PointJacobian pixelByOptical;
            const Eigen::Vector2d residual = cameraModel.project(opt, &pixelByOptical) - corner.pixel;
            const double scale = huberSqrtWeight(residual.norm() * inversePixelStandardDeviation, huberThreshold) * inversePixelStandardDeviation;
            const Eigen::Vector2d u = scale * ReprojectionFactor::calculatePixelByTimeOffset(
                    ReprojectionFactor::multiplyByCameraToOpticalRotation(pixelByOptical), pCam, cameraVelocity.head<3>(), cameraVelocity.tail<3>());
            uDotR += u.dot(scale * residual);
            uSquaredNorm += u.squaredNorm();
        }
        return 0.5 * uDotR * uDotR / (uSquaredNorm + 1.0 / captureTimeVariance);
    }

    gtsam::GaussianFactor::shared_ptr BatchedReprojectionFactor::linearize(const gtsam::Values &values) const {
        const gtsam::Pose3 fieldToKeyRobot = values.at<gtsam::Pose3>(keys()[0]);
        const CameraModel::Intrinsics intrinsicsVal = getSlotValue(intrinsics, values);
        const CameraModel cameraModel(intrinsicsVal);

        LinearizeContext ctx;
        ctx.corners = &corners;
        ctx.cameraModel = &cameraModel;
        ctx.fx = intrinsicsVal[0];
        ctx.maxRadius = maximumNormalizedRadius;
        ctx.invPixelSigma = inversePixelStandardDeviation;
        ctx.huberK = huberThreshold;
        ctx.isTagVar = tagPose.isVariable();
        ctx.isMountVar = robotToCamera.isVariable();
        ctx.isIntrVar = intrinsics.isVariable();
        ctx.isTimeVar = timeOffsetSeconds.isVariable();
        ctx.cameraVelocity = gtsam::Vector6::Zero();
        ctx.timeDerivatives = nullptr;

        const Eigen::Index totalRows = static_cast<Eigen::Index>(corners.size() * 2);
        // The derivatives start at zero, which a corner out of view keeps. Without capture-time noise they are neither set nor read.
        std::array<double, MAXIMUM_FIXED_SIZE_ROWS> stackTimeDerivatives;
        Eigen::VectorXd heapTimeDerivatives;
        if (captureTimeVariance > 0) {
            if (totalRows <= MAXIMUM_FIXED_SIZE_ROWS) {
                stackTimeDerivatives.fill(0.0);
                ctx.timeDerivatives = stackTimeDerivatives.data();
            } else {
                heapTimeDerivatives = Eigen::VectorXd::Zero(totalRows);
                ctx.timeDerivatives = heapTimeDerivatives.data();
            }
        }
        if (ctx.isTimeVar || ctx.timeDerivatives != nullptr)
            ctx.cameraVelocity = getSlotValue(robotToCamera, values).inverse().AdjointMap() * captureVelocity;
        std::array<size_t, 5> colDims{};
        size_t numKeys = 0;
        Eigen::Index totalCols = 0;
        auto addCol = [&](Eigen::Index d) -> Eigen::Index {
            const Eigen::Index off = totalCols;
            colDims[numKeys++] = static_cast<size_t>(d);
            totalCols += d;
            return off;
        };
        ctx.poseCol = addCol(6);
        ctx.tagCol = ctx.isTagVar ? addCol(6) : -1;
        ctx.mountCol = ctx.isMountVar ? addCol(6) : -1;
        ctx.intrCol = ctx.isIntrVar ? addCol(CameraModel::INTRINSICS_DIMENSION) : -1;
        ctx.timeCol = ctx.isTimeVar ? addCol(1) : -1;
        ctx.totalCols = totalCols;

        gtsam::Pose3 fieldToCamera;
        if (hasPrecomputedKeyToCamera) {
            ctx.keyToCamRot = precomputedKeyToCamRot;
            ctx.keyToCamRotT = precomputedKeyToCamRotT;
            ctx.keyToCamTrans = precomputedKeyToCamTrans;
            fieldToCamera = fieldToKeyRobot * precomputedKeyToCamera;
        } else {
            const gtsam::Pose3 mountVal = getSlotValue(robotToCamera, values);
            const gtsam::Pose3 keyToCam = calculateKeyToCorrectedCapture(getSlotValue(timeOffsetSeconds, values)) * mountVal;
            ctx.keyToCamRot = keyToCam.rotation().matrix();
            ctx.keyToCamRotT = ctx.keyToCamRot.transpose();
            ctx.keyToCamTrans = keyToCam.translation();
            fieldToCamera = fieldToKeyRobot * keyToCam;
        }

        if (ctx.isTagVar) {
            const gtsam::Pose3 camToTag = fieldToCamera.between(values.at<gtsam::Pose3>(tagPose.key.value()));
            ctx.pointRot = camToTag.rotation().matrix();
            ctx.pointTrans = camToTag.translation();
        } else {
            ctx.pointRot = fieldToCamera.rotation().matrix().transpose();
            ctx.pointTrans = -(ctx.pointRot * fieldToCamera.translation());
        }

        const bool willCompress = totalRows > totalCols;

        // Not more rows than columns: nothing to compress, so the rows are written straight into the factor's matrix.
        if (!willCompress) {
            gtsam::VerticalBlockMatrix vbm = makeVerticalBlockMatrix(colDims, numKeys, totalRows);
            vbm.matrix().setZero();
            fillAugmentedMatrix(vbm.matrix(), ctx);
            if (ctx.timeDerivatives != nullptr)
                eliminateCaptureTimeError(vbm.matrix(), ctx.timeDerivatives, captureTimeVariance);
            return std::make_shared<gtsam::JacobianFactor>(keys(), std::move(vbm), gtsam::SharedDiagonal());
        }

        // More rows than columns, within the fixed largest size: [A | b] and the Householder QR's workspace need no heap memory.
        if (totalRows <= MAXIMUM_FIXED_SIZE_ROWS && totalCols + 1 <= MAXIMUM_FIXED_SIZE_COLUMNS) {
            using StackAb = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::ColMajor, MAXIMUM_FIXED_SIZE_ROWS, MAXIMUM_FIXED_SIZE_COLUMNS>;
            using StackVec = Eigen::Matrix<double, Eigen::Dynamic, 1, Eigen::ColMajor, MAXIMUM_FIXED_SIZE_COLUMNS, 1>;
            StackAb Ab = StackAb::Zero(totalRows, totalCols + 1);
            fillAugmentedMatrix(Ab, ctx);
            if (ctx.timeDerivatives != nullptr)
                eliminateCaptureTimeError(Ab, ctx.timeDerivatives, captureTimeVariance);

            StackVec hCoeffs(totalCols + 1);
            double temp[MAXIMUM_FIXED_SIZE_COLUMNS];
            Eigen::internal::householder_qr_inplace_unblocked(Ab, hCoeffs, temp);
            Ab.topLeftCorner(totalCols, totalCols).template triangularView<Eigen::StrictlyLower>().setZero();

            gtsam::VerticalBlockMatrix vbm = makeVerticalBlockMatrix(colDims, numKeys, totalCols);
            vbm.matrix() = Ab.topRows(totalCols);
            return std::make_shared<gtsam::JacobianFactor>(keys(), std::move(vbm), gtsam::SharedDiagonal());
        }

        // A frame larger than the fixed size: the same compression in a matrix from the heap.
        Eigen::MatrixXd Ab = Eigen::MatrixXd::Zero(totalRows, totalCols + 1);
        fillAugmentedMatrix(Ab, ctx);
        if (ctx.timeDerivatives != nullptr)
            eliminateCaptureTimeError(Ab, ctx.timeDerivatives, captureTimeVariance);
        Eigen::VectorXd hCoeffs(totalCols + 1);
        Eigen::VectorXd temp(totalCols + 1);
        Eigen::internal::householder_qr_inplace_unblocked(Ab, hCoeffs, temp.data());
        Ab.topLeftCorner(totalCols, totalCols).triangularView<Eigen::StrictlyLower>().setZero();

        gtsam::VerticalBlockMatrix vbm = makeVerticalBlockMatrix(colDims, numKeys, totalCols);
        vbm.matrix() = Ab.topRows(totalCols);
        return std::make_shared<gtsam::JacobianFactor>(keys(), std::move(vbm), gtsam::SharedDiagonal());
    }
}
