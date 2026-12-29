#include "gtsamlocalizer/BatchedReprojectionFactor.h"

#include <gtsam/base/VerticalBlockMatrix.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <Eigen/QR>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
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

        /**
         * The compressed [A | b] of a frame of up to this many rows and columns is built in a matrix of a fixed largest size, without
         * memory from the heap: 16 corners, two rows each, and the 25 columns of a pose, a mount, the intrinsics and a time offset, with
         * one more for b.
         */
        constexpr size_t MAXIMUM_FIXED_SIZE_CORNERS = 16;
        constexpr Eigen::Index MAXIMUM_FIXED_SIZE_ROWS = static_cast<Eigen::Index>(MAXIMUM_FIXED_SIZE_CORNERS * 2);
        constexpr Eigen::Index MAXIMUM_FIXED_SIZE_COLUMNS = 26;
        constexpr size_t MAXIMUM_FIXED_SIZE_VARIABLE_TAGS = 8;

        /** The columns of a standard single-tag [A | b]: pose, tag, mount, intrinsics, time offset, and b. */
        constexpr Eigen::Index MAXIMUM_STACK_PROJECTION_COLUMNS = 3 * 6 + CameraModel::INTRINSICS_DIMENSION + 1 + 1;

        constexpr int MAXIMUM_VARPRO_ITERATIONS = 32;

        struct PointTransform {
            gtsam::Matrix3 rot;
            Eigen::Vector3d trans;
        };

        struct CaptureTimeSolution {
            double epsilon;
            double inViewLoss;
        };

        /**
         * Minimizes the strictly convex 1D profile objective
         * L(eps) = sum_i rho_k(||r_i + u_i * eps||_2) + eps^2 / (2 * sigma_t^2)
         * over eps in R. Out-of-view corners are passed as r_i = 0, u_i = 0 so they contribute zero.
         * <p>
         * Fast path: if every corner is inside the Huber quadratic region at the closed-form Gaussian minimizer eps0, eps0 is already
         * exact with zero iterations. Otherwise, deterministic guarded 1D Newton with exact MM/IRLS fallback converges in 3-8 iterations.
         */
        CaptureTimeSolution solveCaptureTimeError(size_t cornerCount,
                                                  const Eigen::Vector2d *residuals,
                                                  const Eigen::Vector2d *velocities,
                                                  double uDotR,
                                                  double uSquaredNorm,
                                                  double huberThreshold,
                                                  double captureTimeStd,
                                                  double captureTimeVariance) {
            const double kSq = huberThreshold * huberThreshold;

            struct State {
                double loss = 0.0;
                double weightedUDotE = 0.0;
                double newtonCurvature = 0.0;
                double mmUDotR = 0.0;
                double mmUSq = 0.0;
                bool hasNonFinite = false;
            };

            const auto evaluateState = [&](double eps) -> State {
                State state;
                for (size_t i = 0; i < cornerCount; i++) {
                    const Eigen::Vector2d &r = residuals[i];
                    const Eigen::Vector2d &u = velocities[i];
                    const Eigen::Vector2d e = r + u * eps;
                    const double dSq = e.squaredNorm();
                    if (dSq <= kSq) {
                        state.loss += 0.5 * dSq;
                        const double uSqI = u.squaredNorm();
                        if (uSqI > 0.0) {
                            state.weightedUDotE += u.dot(e);
                            state.newtonCurvature += uSqI;
                            state.mmUDotR += u.dot(r);
                            state.mmUSq += uSqI;
                        }
                    } else if (dSq > kSq) {
                        const double d = std::sqrt(dSq);
                        state.loss += huberThreshold * (d - 0.5 * huberThreshold);
                        const double uSqI = u.squaredNorm();
                        if (uSqI > 0.0) {
                            const double w = huberThreshold / d;
                            const double crossOverD = (u.x() * e.y() - u.y() * e.x()) / d;
                            state.weightedUDotE += w * u.dot(e);
                            state.newtonCurvature += w * crossOverD * crossOverD;
                            state.mmUDotR += w * u.dot(r);
                            state.mmUSq += w * uSqI;
                        }
                    } else {
                        state.loss += dSq;
                        state.hasNonFinite = true;
                        return state;
                    }
                }
                const double scaledEps = eps / captureTimeStd;
                state.loss += 0.5 * scaledEps * scaledEps;
                if (!std::isfinite(state.loss))
                    state.hasNonFinite = true;
                return state;
            };

            if (!(uSquaredNorm > 0.0) || !std::isfinite(uDotR))
                return {0.0, evaluateState(0.0).loss};

            double eps0 = 0.0;
            const double scaledUSq = captureTimeVariance * uSquaredNorm;
            const double scaledUDotR = captureTimeVariance * uDotR;
            if (std::isfinite(scaledUSq) && std::isfinite(scaledUDotR)) {
                eps0 = -scaledUDotR / (1.0 + scaledUSq);
            } else if (std::isfinite(uSquaredNorm) && std::isfinite(uDotR)) {
                eps0 = -uDotR / uSquaredNorm;
            }

            if (std::isfinite(eps0)) {
                bool allQuadratic = true;
                double quadLoss = 0.0;
                for (size_t i = 0; i < cornerCount; i++) {
                    const Eigen::Vector2d e = residuals[i] + velocities[i] * eps0;
                    const double dSq = e.squaredNorm();
                    if (!(dSq <= kSq)) {
                        allQuadratic = false;
                        break;
                    }
                    quadLoss += 0.5 * dSq;
                }
                if (allQuadratic) {
                    const double scaledEps = eps0 / captureTimeStd;
                    return {eps0, quadLoss + 0.5 * scaledEps * scaledEps};
                }
            }

            double eps = 0.0;
            State current = evaluateState(0.0);
            if (std::isfinite(eps0)) {
                const State atEps0 = evaluateState(eps0);
                if (atEps0.loss < current.loss) {
                    eps = eps0;
                    current = atEps0;
                }
            }
            if (current.hasNonFinite)
                return {eps, current.loss};

            for (int iter = 0; iter < MAXIMUM_VARPRO_ITERATIONS; iter++) {
                const double scaledGrad = eps + captureTimeVariance * current.weightedUDotE;
                const double scaledHess = 1.0 + captureTimeVariance * current.newtonCurvature;
                double newtonStep = 0.0;
                if (std::isfinite(scaledGrad) && std::isfinite(scaledHess)) {
                    newtonStep = -scaledGrad / scaledHess;
                } else if (std::isfinite(current.weightedUDotE) && std::isfinite(current.newtonCurvature) && current.newtonCurvature > 0.0) {
                    newtonStep = -current.weightedUDotE / current.newtonCurvature;
                } else {
                    break;
                }

                const bool isConverged = (std::abs(newtonStep) <= 1e-12 * captureTimeStd && newtonStep * newtonStep * current.mmUSq <= 1e-24) ||
                                         std::abs(newtonStep) <= 1e-14 * std::abs(eps);
                const double newtonEps = eps + newtonStep;
                if (std::isfinite(newtonEps)) {
                    const State newtonState = evaluateState(newtonEps);
                    if (newtonState.loss < current.loss) {
                        eps = newtonEps;
                        current = newtonState;
                        if (isConverged)
                            break;
                        continue;
                    }
                }
                if (isConverged)
                    break;

                // Newton overshot (e.g. flat linear Huber tail): fall back to the exact MM/IRLS minimizer, which strictly decreases L.
                double mmEps = eps;
                const double scaledMmUSq = captureTimeVariance * current.mmUSq;
                if (std::isfinite(scaledGrad) && std::isfinite(scaledMmUSq)) {
                    mmEps = eps - scaledGrad / (1.0 + scaledMmUSq);
                } else if (std::isfinite(current.mmUDotR) && std::isfinite(current.mmUSq) && current.mmUSq > 0.0) {
                    mmEps = -current.mmUDotR / current.mmUSq;
                } else {
                    break;
                }
                if (!std::isfinite(mmEps))
                    break;
                const State mmState = evaluateState(mmEps);
                if (mmState.loss < current.loss) {
                    eps = mmEps;
                    current = mmState;
                } else {
                    break;
                }
            }
            return {eps, current.loss};
        }

        struct LinearizeContext {
            const std::vector<BatchedReprojectionFactor::Corner> *corners;
            const CameraModel *cameraModel;
            gtsam::Matrix3 keyToCamRot;
            gtsam::Matrix3 keyToCamRotT;
            Eigen::Vector3d keyToCamTrans;
            gtsam::Matrix3 pointRot;
            Eigen::Vector3d pointTrans;
            PointTransform fieldTransform;
            const PointTransform *tagTransforms;
            /** The camera's velocity in its own frame, when the time offset is a variable or the capture time is uncertain. */
            gtsam::Vector6 cameraVelocity;
            /** Where to write each row's derivative by the capture time, for its uncertainty; null when it is known exactly. */
            double *timeDerivatives;
            /** 1 for in-view corners, 0 for out-of-view; non-null only when timeDerivatives != nullptr. */
            uint8_t *inViewFlags;
            double fx;
            double maxRadius;
            double invPixelSigma;
            double huberK;
            Eigen::Index totalCols;
            Eigen::Index poseCol;
            Eigen::Index firstTagCol;
            Eigen::Index mountCol;
            Eigen::Index intrCol;
            Eigen::Index timeCol;
            bool usesMultipleTagTransforms;
            bool isSingleTagVar;
            bool isMountVar;
            bool isIntrVar;
            bool isTimeVar;
        };

        inline Eigen::Vector3d transformCornerToCamera(const LinearizeContext &ctx, const BatchedReprojectionFactor::Corner &corner) {
            if (!ctx.usesMultipleTagTransforms)
                return ctx.pointRot * corner.point + ctx.pointTrans;
            const PointTransform &tf = corner.tagSlotIndex < 0 ? ctx.fieldTransform : ctx.tagTransforms[corner.tagSlotIndex];
            return tf.rot * corner.point + tf.trans;
        }

        template<typename MatrixType>
        inline void writeCornerRow(MatrixType &Ab, const LinearizeContext &ctx, size_t idx,
                                   const Eigen::Vector3d &pCam, const Eigen::Vector2d &predPixel,
                                   const CameraModel::PointJacobian &pixelByOptical,
                                   const CameraModel::IntrinsicsJacobian *pixelByIntrinsics) {
            const Eigen::Index row = static_cast<Eigen::Index>(idx * 2);
            const auto &corner = (*ctx.corners)[idx];
            const Eigen::Vector2d residual = predPixel - corner.pixel;
            double scale;
            if (ctx.timeDerivatives == nullptr) {
                const double d = residual.norm() * ctx.invPixelSigma;
                scale = huberSqrtWeight(d, ctx.huberK) * ctx.invPixelSigma;
            } else {
                // With capture-time noise, Huber weights are evaluated at the post-timing residuals after solving epsilon_hat.
                scale = ctx.invPixelSigma;
                ctx.inViewFlags[idx] = 1;
            }

            Ab(row, ctx.totalCols) = -scale * residual.x();
            Ab(row + 1, ctx.totalCols) = -scale * residual.y();

            const Eigen::Matrix<double, 2, 3> pixelByCam = scale * ReprojectionFactor::multiplyByCameraToOpticalRotation(pixelByOptical);
            const Eigen::Matrix<double, 2, 3> pixelByKey = pixelByCam * ctx.keyToCamRotT;
            const Eigen::Vector3d pKey = ctx.keyToCamRot * pCam + ctx.keyToCamTrans;
            Ab.template block<2, 6>(row, ctx.poseCol) = ReprojectionFactor::calculatePixelByObserverPose(pixelByKey, pKey);

            if (ctx.isSingleTagVar) {
                const Eigen::Matrix<double, 2, 3> pixelByTag = pixelByCam * ctx.pointRot;
                Ab.template block<2, 6>(row, ctx.firstTagCol) = ReprojectionFactor::calculatePixelByObjectPose(pixelByTag, corner.point);
            } else if (ctx.usesMultipleTagTransforms && corner.tagSlotIndex >= 0) {
                const Eigen::Matrix<double, 2, 3> pixelByTag = pixelByCam * ctx.tagTransforms[corner.tagSlotIndex].rot;
                const Eigen::Index tagCol = ctx.firstTagCol + static_cast<Eigen::Index>(corner.tagSlotIndex) * 6;
                Ab.template block<2, 6>(row, tagCol) = ReprojectionFactor::calculatePixelByObjectPose(pixelByTag, corner.point);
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
                const Eigen::Vector3d pCam0 = transformCornerToCamera(ctx, corners[c]);
                const Eigen::Vector3d pCam1 = transformCornerToCamera(ctx, corners[c + 1]);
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
                const Eigen::Vector3d pCam = transformCornerToCamera(ctx, corners[c]);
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

        template<typename MatrixType, typename VecType>
        void applyRankOneWhitening(MatrixType &Ab, const VecType &u, double alpha) {
            if (Ab.cols() <= MAXIMUM_STACK_PROJECTION_COLUMNS) {
                Eigen::Matrix<double, 1, Eigen::Dynamic, Eigen::RowMajor, 1, MAXIMUM_STACK_PROJECTION_COLUMNS> projection(Ab.cols());
                projection.noalias() = alpha * (u.transpose() * Ab);
                Ab.noalias() -= u * projection;
            } else {
                Eigen::RowVectorXd projection(Ab.cols());
                projection.noalias() = alpha * (u.transpose() * Ab);
                Ab.noalias() -= u * projection;
            }
        }

        /**
         * Eliminates the frame's capture-time error from [A | b]: whitens the rows by W = (I + sigma_t^2 u u^T)^(-1/2) =
         * I - alpha u u^T, with alpha = sigma_t^2 / (root * (1 + root)) and root = sqrt(1 + sigma_t^2 u^T u), which avoids both
         * catastrophic cancellation for small sigma_t^2 u^T u and division by u^T u. If sigma_t^2 u^T u overflows, falls back to
         * normalizing u by stableNorm() so W stays finite and exact.
         */
        template<typename MatrixType>
        void eliminateCaptureTimeError(MatrixType &Ab, const double *timeDerivatives, double captureTimeStd, double captureTimeVariance) {
            const Eigen::Map<const Eigen::VectorXd> u(timeDerivatives, Ab.rows());
            const double uSquaredNorm = u.squaredNorm();
            if (!(uSquaredNorm > 0.0))
                return;
            const double varianceTimesNorm = captureTimeVariance * uSquaredNorm;
            const double root = std::sqrt(1.0 + varianceTimesNorm);
            const double denom = root * (1.0 + root);
            if (std::isfinite(denom)) {
                applyRankOneWhitening(Ab, u, captureTimeVariance / denom);
                return;
            }
            const double uNorm = u.stableNorm();
            if (!(uNorm > 0.0) || !std::isfinite(uNorm))
                return;
            const Eigen::VectorXd uHat = u / uNorm;
            const double sigmaU = captureTimeStd * uNorm;
            double c = 1.0;
            if (std::isfinite(sigmaU)) {
                const double r = std::hypot(1.0, sigmaU);
                c = (sigmaU / r) * (sigmaU / (1.0 + r));
            }
            applyRankOneWhitening(Ab, uHat, c);
        }

        /**
         * Solves epsilon_hat for the 1D Huber profile objective, applies the post-timing Huber weights sqrt(w_i) to every in-view row of
         * [A | b] and timeDerivatives, and eliminates the capture-time error via exact rank-1 whitening.
         */
        template<typename MatrixType>
        void applyPostTimingHuberAndEliminateCaptureTimeError(MatrixType &Ab, double *timeDerivatives, const uint8_t *inViewFlags,
                                                              size_t cornerCount, Eigen::Index totalCols, double huberThreshold,
                                                              double captureTimeStd, double captureTimeVariance) {
            if (cornerCount == 0)
                return;
            std::array<Eigen::Vector2d, MAXIMUM_FIXED_SIZE_CORNERS> stackResiduals;
            std::array<Eigen::Vector2d, MAXIMUM_FIXED_SIZE_CORNERS> stackVelocities;
            std::vector<Eigen::Vector2d> heapResiduals;
            std::vector<Eigen::Vector2d> heapVelocities;
            Eigen::Vector2d *residuals = stackResiduals.data();
            Eigen::Vector2d *velocities = stackVelocities.data();
            if (cornerCount > MAXIMUM_FIXED_SIZE_CORNERS) {
                heapResiduals.resize(cornerCount);
                heapVelocities.resize(cornerCount);
                residuals = heapResiduals.data();
                velocities = heapVelocities.data();
            } else {
                stackResiduals.fill(Eigen::Vector2d::Zero());
                stackVelocities.fill(Eigen::Vector2d::Zero());
            }

            double uDotR = 0.0;
            double uSquaredNorm = 0.0;
            for (size_t i = 0; i < cornerCount; i++) {
                if (inViewFlags[i] != 0) {
                    const Eigen::Index row = static_cast<Eigen::Index>(i * 2);
                    const Eigen::Vector2d r(-Ab(row, totalCols), -Ab(row + 1, totalCols));
                    const Eigen::Vector2d u(timeDerivatives[row], timeDerivatives[row + 1]);
                    residuals[i] = r;
                    velocities[i] = u;
                    uDotR += u.dot(r);
                    uSquaredNorm += u.squaredNorm();
                } else {
                    residuals[i] = Eigen::Vector2d::Zero();
                    velocities[i] = Eigen::Vector2d::Zero();
                }
            }

            const double epsHat = solveCaptureTimeError(
                    cornerCount, residuals, velocities, uDotR, uSquaredNorm, huberThreshold, captureTimeStd, captureTimeVariance).epsilon;

            for (size_t i = 0; i < cornerCount; i++) {
                if (inViewFlags[i] == 0)
                    continue;
                const double d = (residuals[i] + velocities[i] * epsHat).norm();
                if (d > huberThreshold) {
                    const double sqrtW = std::sqrt(huberThreshold / d);
                    const Eigen::Index row = static_cast<Eigen::Index>(i * 2);
                    Ab.row(row) *= sqrtW;
                    Ab.row(row + 1) *= sqrtW;
                    timeDerivatives[row] *= sqrtW;
                    timeDerivatives[row + 1] *= sqrtW;
                }
            }

            eliminateCaptureTimeError(Ab, timeDerivatives, captureTimeStd, captureTimeVariance);
        }

        // The column sizes are given as a std::array as long as the number of keys, as GTSAM's own JacobianFactor constructors
        // give theirs: they then need no container on the heap, and the loop that fills the block offsets has a length known
        // when compiling. For multi-tag factors with more than 5 keys, falls back to a vector.
        gtsam::VerticalBlockMatrix makeVerticalBlockMatrix(const std::array<size_t, 5> &stackColDims,
                                                           const std::vector<size_t> &heapColDims,
                                                           size_t numKeys, Eigen::Index rows) {
            switch (numKeys) {
                case 1:
                    return gtsam::VerticalBlockMatrix(std::array<size_t, 1>{stackColDims[0]}, rows, true);
                case 2:
                    return gtsam::VerticalBlockMatrix(std::array<size_t, 2>{stackColDims[0], stackColDims[1]}, rows, true);
                case 3:
                    return gtsam::VerticalBlockMatrix(std::array<size_t, 3>{stackColDims[0], stackColDims[1], stackColDims[2]}, rows, true);
                case 4:
                    return gtsam::VerticalBlockMatrix(std::array<size_t, 4>{stackColDims[0], stackColDims[1], stackColDims[2], stackColDims[3]}, rows, true);
                case 5:
                    return gtsam::VerticalBlockMatrix(stackColDims, rows, true);
                default:
                    return gtsam::VerticalBlockMatrix(heapColDims, rows, true);
            }
        }
    }

    std::vector<gtsam::Key> BatchedReprojectionFactor::createSingleTagKeys(const FactorSlot<gtsam::Pose3> &tagPose) {
        if (tagPose.isVariable())
            return {tagPose.key.value()};
        return {};
    }

    std::vector<BatchedReprojectionFactor::Corner> BatchedReprojectionFactor::assignSingleTagSlot(std::vector<Corner> corners,
                                                                                                  bool isTagVariable) {
        const int slotIndex = isTagVariable ? 0 : -1;
        for (Corner &corner : corners)
            corner.tagSlotIndex = slotIndex;
        return corners;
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
            : BatchedReprojectionFactor(robotPoseKey, keyToCapture, captureVelocity, maximumNormalizedRadius, noise,
                                        createSingleTagKeys(tagPose), robotToCamera, intrinsics, timeOffsetSeconds,
                                        assignSingleTagSlot(std::move(corners), tagPose.isVariable())) {}

    BatchedReprojectionFactor::BatchedReprojectionFactor(gtsam::Key robotPoseKey,
                                                         const gtsam::Pose3 &keyToCapture,
                                                         const gtsam::Vector6 &captureVelocity,
                                                         double maximumNormalizedRadius,
                                                         const Noise &noise,
                                                         std::vector<gtsam::Key> variableTagPoseKeys,
                                                         const FactorSlot<gtsam::Pose3> &robotToCamera,
                                                         const FactorSlot<CameraModel::Intrinsics> &intrinsics,
                                                         const FactorSlot<double> &timeOffsetSeconds,
                                                         std::vector<Corner> corners)
            : gtsam::NonlinearFactor(createKeys(robotPoseKey, variableTagPoseKeys, robotToCamera, intrinsics, timeOffsetSeconds)),
              keyToCapture(keyToCapture),
              precomputedKeyToCamRot(gtsam::Matrix3::Identity()),
              precomputedKeyToCamRotT(gtsam::Matrix3::Identity()),
              precomputedKeyToCamTrans(Eigen::Vector3d::Zero()),
              captureVelocity(captureVelocity),
              maximumNormalizedRadius(maximumNormalizedRadius),
              inversePixelStandardDeviation(1.0 / noise.pixelStandardDeviation),
              huberThreshold(noise.huberThreshold),
              captureTimeStandardDeviation(noise.captureTimeStandardDeviationSeconds),
              captureTimeVariance(noise.captureTimeStandardDeviationSeconds * noise.captureTimeStandardDeviationSeconds),
              variableTagPoseKeys(std::move(variableTagPoseKeys)),
              robotToCamera(robotToCamera),
              intrinsics(intrinsics),
              timeOffsetSeconds(timeOffsetSeconds),
              corners(std::move(corners)) {
        if (!(huberThreshold > 0))
            throw std::invalid_argument("BatchedReprojectionFactor: the Huber threshold must be positive");
        if (!(captureTimeStandardDeviation >= 0) || !std::isfinite(captureTimeStandardDeviation) || !std::isfinite(captureTimeVariance))
            throw std::invalid_argument("BatchedReprojectionFactor: the capture time standard deviation must be finite and not negative");
        if (!(noise.pixelStandardDeviation > 0) || !std::isfinite(noise.pixelStandardDeviation))
            throw std::invalid_argument("BatchedReprojectionFactor: the pixel standard deviation must be finite and positive");
        for (size_t i = 0; i < this->variableTagPoseKeys.size(); i++) {
            for (size_t j = i + 1; j < this->variableTagPoseKeys.size(); j++) {
                if (this->variableTagPoseKeys[i] == this->variableTagPoseKeys[j])
                    throw std::invalid_argument("BatchedReprojectionFactor: duplicate variable tag pose keys");
            }
        }
        const int tagKeyCount = static_cast<int>(this->variableTagPoseKeys.size());
        for (const Corner &corner : this->corners) {
            if (corner.tagSlotIndex < -1 || corner.tagSlotIndex >= tagKeyCount)
                throw std::invalid_argument("BatchedReprojectionFactor: corner tagSlotIndex out of range");
            if (corner.tagSlotIndex < 0)
                hasFixedTagCorners = true;
        }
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
                                                           const std::vector<gtsam::Key> &variableTagPoseKeys,
                                                           const FactorSlot<gtsam::Pose3> &robotToCamera,
                                                           const FactorSlot<CameraModel::Intrinsics> &intrinsics,
                                                           const FactorSlot<double> &timeOffsetSeconds) {
        gtsam::KeyVector keys;
        keys.reserve(4 + variableTagPoseKeys.size());
        keys.push_back(robotPoseKey);
        for (const gtsam::Key tagKey : variableTagPoseKeys)
            keys.push_back(tagKey);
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

        const bool usesMultipleTagTransforms =
                variableTagPoseKeys.size() > 1 || (!variableTagPoseKeys.empty() && hasFixedTagCorners);
        gtsam::Matrix3 pointRot;
        Eigen::Vector3d pointTrans;
        PointTransform fieldTransform;
        std::array<PointTransform, MAXIMUM_FIXED_SIZE_VARIABLE_TAGS> stackTagTransforms;
        std::vector<PointTransform> heapTagTransforms;
        PointTransform *tagTransforms = stackTagTransforms.data();
        if (!usesMultipleTagTransforms) {
            if (!variableTagPoseKeys.empty()) {
                const gtsam::Pose3 camToTag = fieldToCamera.between(values.at<gtsam::Pose3>(variableTagPoseKeys[0]));
                pointRot = camToTag.rotation().matrix();
                pointTrans = camToTag.translation();
            } else {
                pointRot = fieldToCamera.rotation().matrix().transpose();
                pointTrans = -(pointRot * fieldToCamera.translation());
            }
        } else {
            if (hasFixedTagCorners) {
                fieldTransform.rot = fieldToCamera.rotation().matrix().transpose();
                fieldTransform.trans = -(fieldTransform.rot * fieldToCamera.translation());
            }
            if (variableTagPoseKeys.size() > MAXIMUM_FIXED_SIZE_VARIABLE_TAGS) {
                heapTagTransforms.resize(variableTagPoseKeys.size());
                tagTransforms = heapTagTransforms.data();
            }
            for (size_t t = 0; t < variableTagPoseKeys.size(); t++) {
                const gtsam::Pose3 camToTag = fieldToCamera.between(values.at<gtsam::Pose3>(variableTagPoseKeys[t]));
                tagTransforms[t].rot = camToTag.rotation().matrix();
                tagTransforms[t].trans = camToTag.translation();
            }
        }

        const auto toCamera = [&](const Corner &corner) -> Eigen::Vector3d {
            if (!usesMultipleTagTransforms)
                return pointRot * corner.point + pointTrans;
            const PointTransform &tf = corner.tagSlotIndex < 0 ? fieldTransform : tagTransforms[corner.tagSlotIndex];
            return tf.rot * corner.point + tf.trans;
        };

        const size_t n = corners.size();
        if (captureTimeVariance == 0.0) {
            double totalLoss = 0.0;
            size_t c = 0;
            for (; c + 1 < n; c += 2) {
                const Eigen::Vector3d pCam0 = toCamera(corners[c]);
                const Eigen::Vector3d pCam1 = toCamera(corners[c + 1]);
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
                const Eigen::Vector3d pCam = toCamera(corners[c]);
                const Eigen::Vector3d opt(-pCam.y(), -pCam.z(), pCam.x());
                const Eigen::Vector2d res = CameraModel::canProject(opt, maximumNormalizedRadius)
                                            ? Eigen::Vector2d(cameraModel.project(opt) - corners[c].pixel)
                                            : ReprojectionFactor::createOutOfViewResidual(fx);
                totalLoss += huberLoss(res.norm() * inversePixelStandardDeviation, huberThreshold);
            }
            return totalLoss;
        }

        // Single-pass exact 1D Variable Projection (VarPro) error when captureTimeVariance > 0.
        const gtsam::Vector6 cameraVelocity = getSlotValue(robotToCamera, values).inverse().AdjointMap() * captureVelocity;
        const Eigen::Vector3d camOmega = cameraVelocity.head<3>();
        const Eigen::Vector3d camVel = cameraVelocity.tail<3>();

        if (n == 0)
            return 0.0;
        std::array<Eigen::Vector2d, MAXIMUM_FIXED_SIZE_CORNERS> stackResiduals;
        std::array<Eigen::Vector2d, MAXIMUM_FIXED_SIZE_CORNERS> stackVelocities;
        std::vector<Eigen::Vector2d> heapResiduals;
        std::vector<Eigen::Vector2d> heapVelocities;
        Eigen::Vector2d *whitenedResiduals = stackResiduals.data();
        Eigen::Vector2d *whitenedVelocities = stackVelocities.data();
        if (n > MAXIMUM_FIXED_SIZE_CORNERS) {
            heapResiduals.resize(n);
            heapVelocities.resize(n);
            whitenedResiduals = heapResiduals.data();
            whitenedVelocities = heapVelocities.data();
        } else {
            stackResiduals.fill(Eigen::Vector2d::Zero());
            stackVelocities.fill(Eigen::Vector2d::Zero());
        }

        double uDotR = 0.0;
        double uSquaredNorm = 0.0;
        double outOfViewLoss = 0.0;

        const auto recordInView = [&](size_t idx, const Eigen::Vector3d &pCam, const Eigen::Vector2d &predPixel,
                                      const CameraModel::PointJacobian &jPt) {
            const Eigen::Vector2d r = (predPixel - corners[idx].pixel) * inversePixelStandardDeviation;
            const Eigen::Matrix<double, 2, 3> pixelByCam =
                    inversePixelStandardDeviation * ReprojectionFactor::multiplyByCameraToOpticalRotation(jPt);
            const Eigen::Vector2d u = ReprojectionFactor::calculatePixelByTimeOffset(pixelByCam, pCam, camOmega, camVel);
            whitenedResiduals[idx] = r;
            whitenedVelocities[idx] = u;
            uDotR += u.dot(r);
            uSquaredNorm += u.squaredNorm();
        };

        const auto recordOutOfView = [&](size_t idx) {
            const double d = ReprojectionFactor::createOutOfViewResidual(fx).norm() * inversePixelStandardDeviation;
            outOfViewLoss += huberLoss(d, huberThreshold);
            whitenedResiduals[idx] = Eigen::Vector2d::Zero();
            whitenedVelocities[idx] = Eigen::Vector2d::Zero();
        };

        size_t c = 0;
        for (; c + 1 < n; c += 2) {
            const Eigen::Vector3d pCam0 = toCamera(corners[c]);
            const Eigen::Vector3d pCam1 = toCamera(corners[c + 1]);
            const Eigen::Vector3d opt0(-pCam0.y(), -pCam0.z(), pCam0.x());
            const Eigen::Vector3d opt1(-pCam1.y(), -pCam1.z(), pCam1.x());
            const bool ok0 = CameraModel::canProject(opt0, maximumNormalizedRadius);
            const bool ok1 = CameraModel::canProject(opt1, maximumNormalizedRadius);
            if (ok0 && ok1) {
                Eigen::Vector2d pix0, pix1;
                CameraModel::PointJacobian jPt0, jPt1;
                cameraModel.project2(opt0, opt1, pix0, pix1, &jPt0, &jPt1);
                recordInView(c, pCam0, pix0, jPt0);
                recordInView(c + 1, pCam1, pix1, jPt1);
            } else {
                if (ok0) {
                    CameraModel::PointJacobian jPt;
                    const Eigen::Vector2d pix = cameraModel.project(opt0, &jPt);
                    recordInView(c, pCam0, pix, jPt);
                } else {
                    recordOutOfView(c);
                }
                if (ok1) {
                    CameraModel::PointJacobian jPt;
                    const Eigen::Vector2d pix = cameraModel.project(opt1, &jPt);
                    recordInView(c + 1, pCam1, pix, jPt);
                } else {
                    recordOutOfView(c + 1);
                }
            }
        }
        if (c < n) {
            const Eigen::Vector3d pCam = toCamera(corners[c]);
            const Eigen::Vector3d opt(-pCam.y(), -pCam.z(), pCam.x());
            if (CameraModel::canProject(opt, maximumNormalizedRadius)) {
                CameraModel::PointJacobian jPt;
                const Eigen::Vector2d pix = cameraModel.project(opt, &jPt);
                recordInView(c, pCam, pix, jPt);
            } else {
                recordOutOfView(c);
            }
        }

        const CaptureTimeSolution solution = solveCaptureTimeError(
                n, whitenedResiduals, whitenedVelocities, uDotR, uSquaredNorm, huberThreshold,
                captureTimeStandardDeviation, captureTimeVariance);
        return outOfViewLoss + solution.inViewLoss;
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
        ctx.usesMultipleTagTransforms =
                variableTagPoseKeys.size() > 1 || (!variableTagPoseKeys.empty() && hasFixedTagCorners);
        ctx.isSingleTagVar = !ctx.usesMultipleTagTransforms && !variableTagPoseKeys.empty();
        ctx.isMountVar = robotToCamera.isVariable();
        ctx.isIntrVar = intrinsics.isVariable();
        ctx.isTimeVar = timeOffsetSeconds.isVariable();
        ctx.cameraVelocity = gtsam::Vector6::Zero();
        ctx.timeDerivatives = nullptr;
        ctx.inViewFlags = nullptr;
        ctx.tagTransforms = nullptr;

        const size_t cornerCount = corners.size();
        const Eigen::Index totalRows = static_cast<Eigen::Index>(cornerCount * 2);
        // The derivatives start at zero, which a corner out of view keeps. Without capture-time noise they are neither set nor read.
        std::array<double, MAXIMUM_FIXED_SIZE_ROWS> stackTimeDerivatives;
        Eigen::VectorXd heapTimeDerivatives;
        std::array<uint8_t, MAXIMUM_FIXED_SIZE_CORNERS> stackInViewFlags;
        std::vector<uint8_t> heapInViewFlags;
        if (captureTimeVariance > 0.0) {
            if (totalRows <= MAXIMUM_FIXED_SIZE_ROWS) {
                stackTimeDerivatives.fill(0.0);
                ctx.timeDerivatives = stackTimeDerivatives.data();
                stackInViewFlags.fill(0);
                ctx.inViewFlags = stackInViewFlags.data();
            } else {
                heapTimeDerivatives = Eigen::VectorXd::Zero(totalRows);
                ctx.timeDerivatives = heapTimeDerivatives.data();
                heapInViewFlags.assign(cornerCount, 0);
                ctx.inViewFlags = heapInViewFlags.data();
            }
        }
        if (ctx.isTimeVar || ctx.timeDerivatives != nullptr)
            ctx.cameraVelocity = getSlotValue(robotToCamera, values).inverse().AdjointMap() * captureVelocity;

        std::array<size_t, 5> stackColDims{};
        std::vector<size_t> heapColDims;
        const size_t expectedKeys = keys().size();
        if (expectedKeys > 5)
            heapColDims.reserve(expectedKeys);
        size_t numKeys = 0;
        Eigen::Index totalCols = 0;
        auto addCol = [&](Eigen::Index d) -> Eigen::Index {
            const Eigen::Index off = totalCols;
            if (expectedKeys <= 5)
                stackColDims[numKeys] = static_cast<size_t>(d);
            else
                heapColDims.push_back(static_cast<size_t>(d));
            numKeys++;
            totalCols += d;
            return off;
        };
        ctx.poseCol = addCol(6);
        ctx.firstTagCol = variableTagPoseKeys.empty() ? -1 : totalCols;
        for (size_t t = 0; t < variableTagPoseKeys.size(); t++)
            addCol(6);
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

        std::array<PointTransform, MAXIMUM_FIXED_SIZE_VARIABLE_TAGS> stackTagTransforms;
        std::vector<PointTransform> heapTagTransforms;
        if (!ctx.usesMultipleTagTransforms) {
            if (ctx.isSingleTagVar) {
                const gtsam::Pose3 camToTag = fieldToCamera.between(values.at<gtsam::Pose3>(variableTagPoseKeys[0]));
                ctx.pointRot = camToTag.rotation().matrix();
                ctx.pointTrans = camToTag.translation();
            } else {
                ctx.pointRot = fieldToCamera.rotation().matrix().transpose();
                ctx.pointTrans = -(ctx.pointRot * fieldToCamera.translation());
            }
        } else {
            if (hasFixedTagCorners) {
                ctx.fieldTransform.rot = fieldToCamera.rotation().matrix().transpose();
                ctx.fieldTransform.trans = -(ctx.fieldTransform.rot * fieldToCamera.translation());
            }
            PointTransform *tagTransforms = stackTagTransforms.data();
            if (variableTagPoseKeys.size() > MAXIMUM_FIXED_SIZE_VARIABLE_TAGS) {
                heapTagTransforms.resize(variableTagPoseKeys.size());
                tagTransforms = heapTagTransforms.data();
            }
            for (size_t t = 0; t < variableTagPoseKeys.size(); t++) {
                const gtsam::Pose3 camToTag = fieldToCamera.between(values.at<gtsam::Pose3>(variableTagPoseKeys[t]));
                tagTransforms[t].rot = camToTag.rotation().matrix();
                tagTransforms[t].trans = camToTag.translation();
            }
            ctx.tagTransforms = tagTransforms;
        }

        const bool willCompress = totalRows > totalCols;

        // Not more rows than columns: nothing to compress, so the rows are written straight into the factor's matrix.
        if (!willCompress) {
            gtsam::VerticalBlockMatrix vbm = makeVerticalBlockMatrix(stackColDims, heapColDims, numKeys, totalRows);
            vbm.matrix().setZero();
            fillAugmentedMatrix(vbm.matrix(), ctx);
            if (ctx.timeDerivatives != nullptr)
                applyPostTimingHuberAndEliminateCaptureTimeError(
                        vbm.matrix(), ctx.timeDerivatives, ctx.inViewFlags, cornerCount, totalCols, huberThreshold,
                        captureTimeStandardDeviation, captureTimeVariance);
            return std::make_shared<gtsam::JacobianFactor>(keys(), std::move(vbm), gtsam::SharedDiagonal());
        }

        // More rows than columns, within the fixed largest size: [A | b] and the Householder QR's workspace need no heap memory.
        if (totalRows <= MAXIMUM_FIXED_SIZE_ROWS && totalCols + 1 <= MAXIMUM_FIXED_SIZE_COLUMNS) {
            using StackAb = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::ColMajor, MAXIMUM_FIXED_SIZE_ROWS, MAXIMUM_FIXED_SIZE_COLUMNS>;
            using StackVec = Eigen::Matrix<double, Eigen::Dynamic, 1, Eigen::ColMajor, MAXIMUM_FIXED_SIZE_COLUMNS, 1>;
            StackAb Ab = StackAb::Zero(totalRows, totalCols + 1);
            fillAugmentedMatrix(Ab, ctx);
            if (ctx.timeDerivatives != nullptr)
                applyPostTimingHuberAndEliminateCaptureTimeError(
                        Ab, ctx.timeDerivatives, ctx.inViewFlags, cornerCount, totalCols, huberThreshold,
                        captureTimeStandardDeviation, captureTimeVariance);

            StackVec hCoeffs(totalCols + 1);
            double temp[MAXIMUM_FIXED_SIZE_COLUMNS];
            Eigen::internal::householder_qr_inplace_unblocked(Ab, hCoeffs, temp);
            Ab.topLeftCorner(totalCols, totalCols).template triangularView<Eigen::StrictlyLower>().setZero();

            gtsam::VerticalBlockMatrix vbm = makeVerticalBlockMatrix(stackColDims, heapColDims, numKeys, totalCols);
            vbm.matrix() = Ab.topRows(totalCols);
            return std::make_shared<gtsam::JacobianFactor>(keys(), std::move(vbm), gtsam::SharedDiagonal());
        }

        // A frame larger than the fixed size: the same compression in a matrix from the heap.
        Eigen::MatrixXd Ab = Eigen::MatrixXd::Zero(totalRows, totalCols + 1);
        fillAugmentedMatrix(Ab, ctx);
        if (ctx.timeDerivatives != nullptr)
            applyPostTimingHuberAndEliminateCaptureTimeError(
                    Ab, ctx.timeDerivatives, ctx.inViewFlags, cornerCount, totalCols, huberThreshold,
                    captureTimeStandardDeviation, captureTimeVariance);
        Eigen::VectorXd hCoeffs(totalCols + 1);
        Eigen::VectorXd temp(totalCols + 1);
        Eigen::internal::householder_qr_inplace_unblocked(Ab, hCoeffs, temp.data());
        Ab.topLeftCorner(totalCols, totalCols).triangularView<Eigen::StrictlyLower>().setZero();

        gtsam::VerticalBlockMatrix vbm = makeVerticalBlockMatrix(stackColDims, heapColDims, numKeys, totalCols);
        vbm.matrix() = Ab.topRows(totalCols);
        return std::make_shared<gtsam::JacobianFactor>(keys(), std::move(vbm), gtsam::SharedDiagonal());
    }
}
