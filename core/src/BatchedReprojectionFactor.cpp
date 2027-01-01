#include "gtsamlocalizer/BatchedReprojectionFactor.h"

#include <gtsam/base/VerticalBlockMatrix.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <Eigen/QR>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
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

        /** The most steps the search for a frame's timing error takes: see solveCaptureTimeError for what it returns at the limit. */
        constexpr int MAXIMUM_CAPTURE_TIME_ITERATIONS = 100;
        /** The first steps of that search, in which a Newton step between the bounds is taken as it is, however slowly it shrinks. */
        constexpr int NEWTON_ONLY_CAPTURE_TIME_ITERATIONS = 8;

        constexpr size_t CORNERS_PER_TAG = 4;

        /**
         * The part of a tag's mean that whitening its corners takes from each of them, along one axis: with the shift's variance b^2 in units
         * of the corners' own and n corners in view, (I + b^2 1 1^T)^(-1/2) = I - (1 - 1 / sqrt(1 + n b^2)) 1 1^T / n.
         */
        inline double calculateTagMeanCut(size_t cornersInView, double relativeTagShiftVariance) {
            return 1.0 - 1.0 / std::sqrt(1.0 + static_cast<double>(cornersInView) * relativeTagShiftVariance);
        }

        /**
         * Calls the consumer with each tag's first corner and its corners in view, by the flags of the corners in view.
         */
        template<typename Consumer>
        void forEachTagInView(size_t cornerCount, const uint8_t *inViewFlags, const Consumer &consumer) {
            for (size_t first = 0; first < cornerCount; first += CORNERS_PER_TAG) {
                size_t cornersInView = 0;
                for (size_t i = first; i < first + CORNERS_PER_TAG; i++)
                    cornersInView += inViewFlags[i] != 0 ? 1 : 0;
                if (cornersInView > 0)
                    consumer(first, cornersInView);
            }
        }

        /** How a corner's point gets into the camera's frame, from its tag's frame or from the field's. */
        struct PointTransform {
            gtsam::Matrix3 rotation;
            Eigen::Vector3d translation;
        };

        /** The timing error that fits a frame's corners best, and the corners' loss with it, its own prior included. */
        struct CaptureTimeSolution {
            double timingErrorSeconds;
            double loss;
        };

        /**
         * The frame's timing error: the one that minimizes the corners' loss with its prior,
         * L(epsilon) = sum_i huber(|r_i + u_i epsilon|) + epsilon^2 / (2 sigma_t^2),
         * where r_i is a corner's whitened residual and u_i its derivative by the capture time. A corner out of view is given as
         * r_i = u_i = 0 and adds nothing. The prior makes L strictly convex, so it has one minimum.
         * <p>
         * With every corner within the Huber threshold at the least-squares minimizer, that minimizer is exact and nothing iterates:
         * the usual frame. Otherwise the minimum is where L's derivative, which only rises, crosses zero, and it is searched by Newton
         * steps between two bounds: a timing error where L falls and one where it rises, which every step moves closer. Beyond its
         * threshold the Huber loss is straight, so Newton's curvature can be far too small or too large for the way to the minimum;
         * a step that would leave the bounds is replaced by the middle of the bounds, and after the first few steps, which are all a
         * usual frame needs, so is one that is not at most half the step before it.
         * The search so always closes in on the minimum, and ends when a step moves no corner by a noticeable part of its noise.
         * <p>
         * At its iteration limit, which halving the bounds that many times puts beyond any precision a double has, the search returns
         * the timing error of the lowest loss it visited. error() and linearize() use the same result, so they agree there too.
         */
        CaptureTimeSolution solveCaptureTimeError(size_t cornerCount,
                                                  const Eigen::Vector2d *residuals,
                                                  const Eigen::Vector2d *timeDerivatives,
                                                  double timeDerivativeDotResidual,
                                                  double squaredTimeDerivativeNorm,
                                                  double huberThreshold,
                                                  double captureTimeStandardDeviation,
                                                  double captureTimeVariance) {
            const double squaredHuberThreshold = huberThreshold * huberThreshold;

            /** L at one timing error, with what a Newton step needs there. */
            struct ProfilePoint {
                double loss = 0.0;
                /** The corners' part of L's derivative: sum_i w_i u_i . (r_i + u_i epsilon), with w_i the Huber weight. */
                double cornersGradient = 0.0;
                /** The corners' part of L's second derivative. */
                double cornersCurvature = 0.0;
                /** sum_i w_i |u_i|^2: how far the corners move, in their noise, for a change of the timing error. */
                double weightedSquaredTimeDerivativeNorm = 0.0;
                bool isFinite = true;
            };

            const auto evaluateAt = [&](double timingError) -> ProfilePoint {
                ProfilePoint point;
                for (size_t i = 0; i < cornerCount; i++) {
                    const Eigen::Vector2d &residual = residuals[i];
                    const Eigen::Vector2d &timeDerivative = timeDerivatives[i];
                    const Eigen::Vector2d shiftedResidual = residual + timeDerivative * timingError;
                    const double squaredDistance = shiftedResidual.squaredNorm();
                    if (squaredDistance <= squaredHuberThreshold) {
                        point.loss += 0.5 * squaredDistance;
                        const double squaredTimeDerivative = timeDerivative.squaredNorm();
                        if (squaredTimeDerivative > 0.0) {
                            point.cornersGradient += timeDerivative.dot(shiftedResidual);
                            point.cornersCurvature += squaredTimeDerivative;
                            point.weightedSquaredTimeDerivativeNorm += squaredTimeDerivative;
                        }
                    } else if (squaredDistance > squaredHuberThreshold) {
                        const double distance = std::sqrt(squaredDistance);
                        point.loss += huberThreshold * (distance - 0.5 * huberThreshold);
                        const double squaredTimeDerivative = timeDerivative.squaredNorm();
                        if (squaredTimeDerivative > 0.0) {
                            const double weight = huberThreshold / distance;
                            // Beyond the threshold the loss grows with the distance alone, so it curves only across the residual.
                            const double timeDerivativeAcrossResidual =
                                    (timeDerivative.x() * shiftedResidual.y() - timeDerivative.y() * shiftedResidual.x()) / distance;
                            point.cornersGradient += weight * timeDerivative.dot(shiftedResidual);
                            point.cornersCurvature += weight * timeDerivativeAcrossResidual * timeDerivativeAcrossResidual;
                            point.weightedSquaredTimeDerivativeNorm += weight * squaredTimeDerivative;
                        }
                    } else {
                        // Neither comparison holds for a NaN, which the loss then carries on to the caller.
                        point.loss += squaredDistance;
                        point.isFinite = false;
                        return point;
                    }
                }
                const double timingErrorInStandardDeviations = timingError / captureTimeStandardDeviation;
                point.loss += 0.5 * timingErrorInStandardDeviations * timingErrorInStandardDeviations;
                if (!std::isfinite(point.loss))
                    point.isFinite = false;
                return point;
            };

            if (!(squaredTimeDerivativeNorm > 0.0) || !std::isfinite(timeDerivativeDotResidual))
                return {0.0, evaluateAt(0.0).loss};

            // The minimizer with every corner's loss a square. The products with the variance are tried first, and the form without
            // them when they overflow, which is the limit of a timing noise without bound.
            double leastSquaresTimingError = 0.0;
            const double varianceTimesSquaredNorm = captureTimeVariance * squaredTimeDerivativeNorm;
            const double varianceTimesDotProduct = captureTimeVariance * timeDerivativeDotResidual;
            if (std::isfinite(varianceTimesSquaredNorm) && std::isfinite(varianceTimesDotProduct)) {
                leastSquaresTimingError = -varianceTimesDotProduct / (1.0 + varianceTimesSquaredNorm);
            } else if (std::isfinite(squaredTimeDerivativeNorm) && std::isfinite(timeDerivativeDotResidual)) {
                leastSquaresTimingError = -timeDerivativeDotResidual / squaredTimeDerivativeNorm;
            }

            if (std::isfinite(leastSquaresTimingError)) {
                bool isEveryCornerWithinThreshold = true;
                double squaresLoss = 0.0;
                for (size_t i = 0; i < cornerCount; i++) {
                    const double squaredDistance = (residuals[i] + timeDerivatives[i] * leastSquaresTimingError).squaredNorm();
                    if (!(squaredDistance <= squaredHuberThreshold)) {
                        isEveryCornerWithinThreshold = false;
                        break;
                    }
                    squaresLoss += 0.5 * squaredDistance;
                }
                if (isEveryCornerWithinThreshold) {
                    const double timingErrorInStandardDeviations = leastSquaresTimingError / captureTimeStandardDeviation;
                    return {leastSquaresTimingError, squaresLoss + 0.5 * timingErrorInStandardDeviations * timingErrorInStandardDeviations};
                }
            }

            // The search starts from the better of no timing error and the least-squares one.
            double timingError = 0.0;
            ProfilePoint current = evaluateAt(0.0);
            if (std::isfinite(leastSquaresTimingError)) {
                const ProfilePoint atLeastSquares = evaluateAt(leastSquaresTimingError);
                if (atLeastSquares.loss < current.loss) {
                    timingError = leastSquaresTimingError;
                    current = atLeastSquares;
                }
            }
            if (!current.isFinite)
                return {timingError, current.loss};

            // The minimum is between the bounds: L falls at the lower one and rises at the upper one.
            double lowerBound = -std::numeric_limits<double>::infinity();
            double upperBound = std::numeric_limits<double>::infinity();
            double bestTimingError = timingError;
            double bestLoss = current.loss;
            double previousStep = std::numeric_limits<double>::infinity();
            for (int iteration = 0; iteration < MAXIMUM_CAPTURE_TIME_ITERATIONS; iteration++) {
                // L's derivatives times the variance, which stay finite where the derivatives themselves would not. Where these
                // overflow instead, the prior no longer counts and the corners' own derivatives are used.
                const double varianceTimesGradient = timingError + captureTimeVariance * current.cornersGradient;
                const double varianceTimesCurvature = 1.0 + captureTimeVariance * current.cornersCurvature;
                const bool hasPrior = std::isfinite(varianceTimesGradient) && std::isfinite(varianceTimesCurvature);
                const double slope = hasPrior ? varianceTimesGradient : current.cornersGradient;
                const double curvature = hasPrior ? varianceTimesCurvature : current.cornersCurvature;
                if (!std::isfinite(slope) || slope == 0.0 || !std::isfinite(curvature) || !(curvature > 0.0))
                    break;

                // The corners' part of the derivative only rises with the timing error, so past -sigma_t^2 times its value here
                // the whole derivative has changed its sign: the first bound on the other side.
                const double farBound = -captureTimeVariance * current.cornersGradient;
                if (slope < 0.0) {
                    lowerBound = timingError;
                    if (!std::isfinite(upperBound) && std::isfinite(farBound))
                        upperBound = farBound;
                } else {
                    upperBound = timingError;
                    if (!std::isfinite(lowerBound) && std::isfinite(farBound))
                        lowerBound = farBound;
                }

                double step = -slope / curvature;
                double nextTimingError = timingError + step;
                const bool isBetweenBounds = nextTimingError > lowerBound && nextTimingError < upperBound;
                const bool isSlow = iteration >= NEWTON_ONLY_CAPTURE_TIME_ITERATIONS && std::abs(step) > 0.5 * std::abs(previousStep);
                if (!isBetweenBounds || isSlow) {
                    if (std::isfinite(lowerBound) && std::isfinite(upperBound))
                        nextTimingError = lowerBound + 0.5 * (upperBound - lowerBound);
                    else if (!isBetweenBounds)
                        break;
                    step = nextTimingError - timingError;
                }
                if (nextTimingError == timingError)
                    break;

                // Converged: the step is far below the timing noise and moves no corner by a noticeable part of a pixel's noise, or
                // it is at the limit of the timing error's own precision.
                const bool isConverged = (std::abs(step) <= 1e-12 * captureTimeStandardDeviation &&
                                          step * step * current.weightedSquaredTimeDerivativeNorm <= 1e-24) ||
                                         std::abs(step) <= 1e-14 * std::abs(timingError);
                timingError = nextTimingError;
                previousStep = step;
                current = evaluateAt(timingError);
                if (!current.isFinite)
                    break;
                if (current.loss < bestLoss) {
                    bestTimingError = timingError;
                    bestLoss = current.loss;
                }
                if (isConverged)
                    break;
            }
            return {bestTimingError, bestLoss};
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
            /** 1 for in-view corners, 0 for out-of-view; non-null only when the corners share an error (the capture time or a tag's shift). */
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
            const PointTransform &transform = corner.tagSlotIndex < 0 ? ctx.fieldTransform : ctx.tagTransforms[corner.tagSlotIndex];
            return transform.rotation * corner.point + transform.translation;
        }

        /**
         * Projects every corner, two at a time where both are in view (the camera model projects a pair faster than two alone), and
         * hands each one on: a corner in view with its point in the camera's frame, its predicted pixel and the pixel's derivative by
         * the point in the optical frame; a corner out of view with its index alone.
         */
        template<typename ToCamera, typename InViewHandler, typename OutOfViewHandler>
        void projectCorners(size_t cornerCount, const CameraModel &cameraModel, double maximumNormalizedRadius, const ToCamera &toCamera,
                            const InViewHandler &handleInView, const OutOfViewHandler &handleOutOfView) {
            const auto projectAlone = [&](size_t index, const Eigen::Vector3d &pCam, const Eigen::Vector3d &opt, bool isInView) {
                if (!isInView) {
                    handleOutOfView(index);
                    return;
                }
                CameraModel::PointJacobian jPt;
                const Eigen::Vector2d pix = cameraModel.project(opt, &jPt);
                handleInView(index, pCam, pix, jPt);
            };
            size_t c = 0;
            for (; c + 1 < cornerCount; c += 2) {
                const Eigen::Vector3d pCam0 = toCamera(c);
                const Eigen::Vector3d pCam1 = toCamera(c + 1);
                const Eigen::Vector3d opt0(-pCam0.y(), -pCam0.z(), pCam0.x());
                const Eigen::Vector3d opt1(-pCam1.y(), -pCam1.z(), pCam1.x());
                const bool ok0 = CameraModel::canProject(opt0, maximumNormalizedRadius);
                const bool ok1 = CameraModel::canProject(opt1, maximumNormalizedRadius);
                if (ok0 && ok1) {
                    Eigen::Vector2d pix0, pix1;
                    CameraModel::PointJacobian jPt0, jPt1;
                    cameraModel.project2(opt0, opt1, pix0, pix1, &jPt0, &jPt1);
                    handleInView(c, pCam0, pix0, jPt0);
                    handleInView(c + 1, pCam1, pix1, jPt1);
                } else {
                    projectAlone(c, pCam0, opt0, ok0);
                    projectAlone(c + 1, pCam1, opt1, ok1);
                }
            }
            if (c < cornerCount) {
                const Eigen::Vector3d pCam = toCamera(c);
                const Eigen::Vector3d opt(-pCam.y(), -pCam.z(), pCam.x());
                projectAlone(c, pCam, opt, CameraModel::canProject(opt, maximumNormalizedRadius));
            }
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
            if (ctx.inViewFlags == nullptr) {
                const double d = residual.norm() * ctx.invPixelSigma;
                scale = huberSqrtWeight(d, ctx.huberK) * ctx.invPixelSigma;
            } else {
                // With an error the corners share, the Huber weights are those of the residuals with that error taken out, so they are
                // applied once it is known, and the row is only scaled here.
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
                const Eigen::Matrix<double, 2, 3> pixelByTag = pixelByCam * ctx.tagTransforms[corner.tagSlotIndex].rotation;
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
         * Whitens each tag's rows, and their derivatives by the capture time when there are any, by the noise its corners share.
         */
        template<typename MatrixType>
        void whitenTagShifts(MatrixType &Ab, double *timeDerivatives, const uint8_t *inViewFlags, size_t cornerCount,
                             double relativeTagShiftVariance) {
            std::array<double, 64> stackMean;
            std::vector<double> heapMean;
            if (Ab.cols() > static_cast<Eigen::Index>(stackMean.size()))
                heapMean.resize(static_cast<size_t>(Ab.cols()));
            Eigen::Map<Eigen::RowVectorXd> mean(heapMean.empty() ? stackMean.data() : heapMean.data(), Ab.cols());
            forEachTagInView(cornerCount, inViewFlags, [&](size_t first, size_t cornersInView) {
                const double factor = calculateTagMeanCut(cornersInView, relativeTagShiftVariance) / static_cast<double>(cornersInView);
                for (Eigen::Index axis = 0; axis < 2; axis++) {
                    mean.setZero();
                    double timeMean = 0.0;
                    for (size_t i = first; i < first + CORNERS_PER_TAG; i++) {
                        const Eigen::Index row = static_cast<Eigen::Index>(i * 2) + axis;
                        if (inViewFlags[i] == 0)
                            continue;
                        mean += Ab.row(row);
                        if (timeDerivatives != nullptr)
                            timeMean += timeDerivatives[row];
                    }
                    mean *= factor;
                    timeMean *= factor;
                    for (size_t i = first; i < first + CORNERS_PER_TAG; i++) {
                        const Eigen::Index row = static_cast<Eigen::Index>(i * 2) + axis;
                        if (inViewFlags[i] == 0)
                            continue;
                        Ab.row(row) -= mean;
                        if (timeDerivatives != nullptr)
                            timeDerivatives[row] -= timeMean;
                    }
                }
            });
        }

        /**
         * Scales each row in view by the square root of its corner's Huber weight at its whitened residual.
         */
        template<typename MatrixType>
        void applyHuberWeights(MatrixType &Ab, const uint8_t *inViewFlags, size_t cornerCount, Eigen::Index totalCols, double huberThreshold) {
            for (size_t i = 0; i < cornerCount; i++) {
                const Eigen::Index row = static_cast<Eigen::Index>(i * 2);
                const double distance = std::hypot(Ab(row, totalCols), Ab(row + 1, totalCols));
                if (inViewFlags[i] == 0 || !(distance > huberThreshold))
                    continue;
                const double weightSquareRoot = std::sqrt(huberThreshold / distance);
                Ab.row(row) *= weightSquareRoot;
                Ab.row(row + 1) *= weightSquareRoot;
            }
        }

        /**
         * Eliminates the frame's timing error from [A | b], given the rows' derivatives by the capture time, u: whitens the rows by
         * W = (I + sigma_t^2 u u^T)^(-1/2) = I - alpha u u^T, with alpha = sigma_t^2 / (root * (1 + root)) and
         * root = sqrt(1 + sigma_t^2 u^T u). This form neither subtracts two nearly equal numbers when sigma_t^2 u^T u is small nor
         * divides by u^T u. Where sigma_t^2 u^T u overflows, u is first scaled to unit length with a norm that cannot overflow, which
         * gives the same W.
         */
        template<typename MatrixType>
        void eliminateCaptureTimeError(MatrixType &Ab, const double *timeDerivatives, double captureTimeStandardDeviation,
                                       double captureTimeVariance) {
            const Eigen::Map<const Eigen::VectorXd> u(timeDerivatives, Ab.rows());
            const double uSquaredNorm = u.squaredNorm();
            if (!(uSquaredNorm > 0.0))
                return;
            const double root = std::sqrt(1.0 + captureTimeVariance * uSquaredNorm);
            const double rootTimesOnePlusRoot = root * (1.0 + root);
            if (std::isfinite(rootTimesOnePlusRoot)) {
                applyRankOneWhitening(Ab, u, captureTimeVariance / rootTimesOnePlusRoot);
                return;
            }
            const double uNorm = u.stableNorm();
            if (!(uNorm > 0.0) || !std::isfinite(uNorm))
                return;
            const Eigen::VectorXd unitU = u / uNorm;
            // alpha u^T u, from sigma_t |u| alone; it is 1, the row's whole part along u, when that product overflows too.
            const double standardDeviationTimesNorm = captureTimeStandardDeviation * uNorm;
            double alphaTimesSquaredNorm = 1.0;
            if (std::isfinite(standardDeviationTimesNorm)) {
                const double stableRoot = std::hypot(1.0, standardDeviationTimesNorm);
                alphaTimesSquaredNorm = (standardDeviationTimesNorm / stableRoot) * (standardDeviationTimesNorm / (1.0 + stableRoot));
            }
            applyRankOneWhitening(Ab, unitU, alphaTimesSquaredNorm);
        }

        /**
         * Finishes the rows of a frame with timing noise: solves the frame's timing error from the whitened rows, scales each row in
         * view (and its derivative by the capture time) by the square root of its corner's Huber weight at the residual with that
         * error taken out, and eliminates the timing error. Weights taken before would treat a frame that is only late, with every
         * corner shifted the same way, as a frame of outliers, and discount also what it says across the shift.
         */
        template<typename MatrixType>
        void applyHuberWeightsAndEliminateCaptureTimeError(MatrixType &Ab, double *timeDerivatives, const uint8_t *inViewFlags,
                                                           size_t cornerCount, Eigen::Index totalCols, double huberThreshold,
                                                           double captureTimeStandardDeviation, double captureTimeVariance) {
            if (cornerCount == 0)
                return;
            std::array<Eigen::Vector2d, MAXIMUM_FIXED_SIZE_CORNERS> stackResiduals;
            std::array<Eigen::Vector2d, MAXIMUM_FIXED_SIZE_CORNERS> stackTimeDerivatives;
            std::vector<Eigen::Vector2d> heapResiduals;
            std::vector<Eigen::Vector2d> heapTimeDerivatives;
            Eigen::Vector2d *residuals = stackResiduals.data();
            Eigen::Vector2d *cornerTimeDerivatives = stackTimeDerivatives.data();
            if (cornerCount > MAXIMUM_FIXED_SIZE_CORNERS) {
                heapResiduals.resize(cornerCount);
                heapTimeDerivatives.resize(cornerCount);
                residuals = heapResiduals.data();
                cornerTimeDerivatives = heapTimeDerivatives.data();
            }

            double timeDerivativeDotResidual = 0.0;
            double squaredTimeDerivativeNorm = 0.0;
            for (size_t i = 0; i < cornerCount; i++) {
                if (inViewFlags[i] != 0) {
                    const Eigen::Index row = static_cast<Eigen::Index>(i * 2);
                    const Eigen::Vector2d residual(-Ab(row, totalCols), -Ab(row + 1, totalCols));
                    const Eigen::Vector2d timeDerivative(timeDerivatives[row], timeDerivatives[row + 1]);
                    residuals[i] = residual;
                    cornerTimeDerivatives[i] = timeDerivative;
                    timeDerivativeDotResidual += timeDerivative.dot(residual);
                    squaredTimeDerivativeNorm += timeDerivative.squaredNorm();
                } else {
                    residuals[i] = Eigen::Vector2d::Zero();
                    cornerTimeDerivatives[i] = Eigen::Vector2d::Zero();
                }
            }

            const double timingError = solveCaptureTimeError(
                    cornerCount, residuals, cornerTimeDerivatives, timeDerivativeDotResidual, squaredTimeDerivativeNorm, huberThreshold,
                    captureTimeStandardDeviation, captureTimeVariance).timingErrorSeconds;

            for (size_t i = 0; i < cornerCount; i++) {
                if (inViewFlags[i] == 0)
                    continue;
                const double distance = (residuals[i] + cornerTimeDerivatives[i] * timingError).norm();
                if (distance > huberThreshold) {
                    const double weightSquareRoot = std::sqrt(huberThreshold / distance);
                    const Eigen::Index row = static_cast<Eigen::Index>(i * 2);
                    Ab.row(row) *= weightSquareRoot;
                    Ab.row(row + 1) *= weightSquareRoot;
                    timeDerivatives[row] *= weightSquareRoot;
                    timeDerivatives[row + 1] *= weightSquareRoot;
                }
            }

            eliminateCaptureTimeError(Ab, timeDerivatives, captureTimeStandardDeviation, captureTimeVariance);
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
              relativeTagShiftVariance(std::pow(noise.tagShiftStandardDeviationPixels / noise.pixelStandardDeviation, 2)),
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
        if (!(noise.tagShiftStandardDeviationPixels >= 0) || !std::isfinite(relativeTagShiftVariance))
            throw std::invalid_argument("BatchedReprojectionFactor: the tag shift standard deviation must be finite and not negative");
        if (relativeTagShiftVariance > 0 && this->corners.size() % CORNERS_PER_TAG != 0)
            throw std::invalid_argument("BatchedReprojectionFactor: with a tag shift, every tag must give its four corners");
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
                fieldTransform.rotation = fieldToCamera.rotation().matrix().transpose();
                fieldTransform.translation = -(fieldTransform.rotation * fieldToCamera.translation());
            }
            if (variableTagPoseKeys.size() > MAXIMUM_FIXED_SIZE_VARIABLE_TAGS) {
                heapTagTransforms.resize(variableTagPoseKeys.size());
                tagTransforms = heapTagTransforms.data();
            }
            for (size_t tagSlot = 0; tagSlot < variableTagPoseKeys.size(); tagSlot++) {
                const gtsam::Pose3 camToTag = fieldToCamera.between(values.at<gtsam::Pose3>(variableTagPoseKeys[tagSlot]));
                tagTransforms[tagSlot].rotation = camToTag.rotation().matrix();
                tagTransforms[tagSlot].translation = camToTag.translation();
            }
        }

        const auto toCamera = [&](size_t cornerIndex) -> Eigen::Vector3d {
            const Corner &corner = corners[cornerIndex];
            if (!usesMultipleTagTransforms)
                return pointRot * corner.point + pointTrans;
            const PointTransform &transform = corner.tagSlotIndex < 0 ? fieldTransform : tagTransforms[corner.tagSlotIndex];
            return transform.rotation * corner.point + transform.translation;
        };

        const size_t n = corners.size();
        if (captureTimeVariance > 0.0 || relativeTagShiftVariance > 0.0)
            return calculateErrorWithSharedNoise(cameraModel, fx, getSlotValue(robotToCamera, values), toCamera);

        double totalLoss = 0.0;
        size_t c = 0;
        for (; c + 1 < n; c += 2) {
            const Eigen::Vector3d pCam0 = toCamera(c);
            const Eigen::Vector3d pCam1 = toCamera(c + 1);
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
            const Eigen::Vector3d pCam = toCamera(c);
            const Eigen::Vector3d opt(-pCam.y(), -pCam.z(), pCam.x());
            const Eigen::Vector2d res = CameraModel::canProject(opt, maximumNormalizedRadius)
                                        ? Eigen::Vector2d(cameraModel.project(opt) - corners[c].pixel)
                                        : ReprojectionFactor::createOutOfViewResidual(fx);
            totalLoss += huberLoss(res.norm() * inversePixelStandardDeviation, huberThreshold);
        }
        return totalLoss;
    }

    /**
     * The frame's error with an error its corners share: the corners' Huber loss, whitened by their tags' shifts, and with timing noise the
     * least of it over the frame's timing error with that error's prior, which is what linearize() eliminates. Each corner in view gives
     * its residual and that residual's derivative by the capture time; a corner out of view keeps its fixed loss, which neither changes.
     */
    template<typename ToCamera>
    double BatchedReprojectionFactor::calculateErrorWithSharedNoise(const CameraModel &cameraModel, double fx,
                                                                         const gtsam::Pose3 &robotToCameraValue,
                                                                         const ToCamera &toCamera) const {
        const size_t cornerCount = corners.size();
        if (cornerCount == 0)
            return 0.0;
        const gtsam::Vector6 cameraVelocity = robotToCameraValue.inverse().AdjointMap() * captureVelocity;
        const Eigen::Vector3d cameraAngularVelocity = cameraVelocity.head<3>();
        const Eigen::Vector3d cameraLinearVelocity = cameraVelocity.tail<3>();

        std::array<Eigen::Vector2d, MAXIMUM_FIXED_SIZE_CORNERS> stackResiduals;
        std::array<Eigen::Vector2d, MAXIMUM_FIXED_SIZE_CORNERS> stackTimeDerivatives;
        std::vector<Eigen::Vector2d> heapResiduals;
        std::vector<Eigen::Vector2d> heapTimeDerivatives;
        std::array<uint8_t, MAXIMUM_FIXED_SIZE_CORNERS> stackInViewFlags;
        std::vector<uint8_t> heapInViewFlags;
        Eigen::Vector2d *residuals = stackResiduals.data();
        Eigen::Vector2d *timeDerivatives = stackTimeDerivatives.data();
        uint8_t *inViewFlags = stackInViewFlags.data();
        if (cornerCount > MAXIMUM_FIXED_SIZE_CORNERS) {
            heapResiduals.resize(cornerCount);
            heapTimeDerivatives.resize(cornerCount);
            heapInViewFlags.resize(cornerCount);
            residuals = heapResiduals.data();
            timeDerivatives = heapTimeDerivatives.data();
            inViewFlags = heapInViewFlags.data();
        }

        double outOfViewLoss = 0.0;
        projectCorners(
                cornerCount, cameraModel, maximumNormalizedRadius, toCamera,
                [&](size_t index, const Eigen::Vector3d &pCam, const Eigen::Vector2d &predictedPixel,
                    const CameraModel::PointJacobian &pixelByOptical) {
                    const Eigen::Vector2d residual = (predictedPixel - corners[index].pixel) * inversePixelStandardDeviation;
                    const Eigen::Matrix<double, 2, 3> pixelByCam =
                            inversePixelStandardDeviation * ReprojectionFactor::multiplyByCameraToOpticalRotation(pixelByOptical);
                    const Eigen::Vector2d timeDerivative = ReprojectionFactor::calculatePixelByTimeOffset(
                            pixelByCam, pCam, cameraAngularVelocity, cameraLinearVelocity);
                    residuals[index] = residual;
                    timeDerivatives[index] = timeDerivative;
                    inViewFlags[index] = 1;
                },
                [&](size_t index) {
                    const double distance = ReprojectionFactor::createOutOfViewResidual(fx).norm() * inversePixelStandardDeviation;
                    outOfViewLoss += huberLoss(distance, huberThreshold);
                    residuals[index] = Eigen::Vector2d::Zero();
                    timeDerivatives[index] = Eigen::Vector2d::Zero();
                    inViewFlags[index] = 0;
                });

        if (relativeTagShiftVariance > 0.0) {
            forEachTagInView(cornerCount, inViewFlags, [&](size_t first, size_t cornersInView) {
                const double factor = calculateTagMeanCut(cornersInView, relativeTagShiftVariance) / static_cast<double>(cornersInView);
                Eigen::Vector2d residualCut = Eigen::Vector2d::Zero();
                Eigen::Vector2d timeDerivativeCut = Eigen::Vector2d::Zero();
                // A corner out of view has zeros here, so it adds nothing to the sums.
                for (size_t i = first; i < first + CORNERS_PER_TAG; i++) {
                    residualCut += factor * residuals[i];
                    timeDerivativeCut += factor * timeDerivatives[i];
                }
                for (size_t i = first; i < first + CORNERS_PER_TAG; i++) {
                    if (inViewFlags[i] == 0)
                        continue;
                    residuals[i] -= residualCut;
                    timeDerivatives[i] -= timeDerivativeCut;
                }
            });
        }
        if (!(captureTimeVariance > 0.0)) {
            double loss = outOfViewLoss;
            for (size_t i = 0; i < cornerCount; i++)
                loss += huberLoss(residuals[i].norm(), huberThreshold);
            return loss;
        }

        double timeDerivativeDotResidual = 0.0;
        double squaredTimeDerivativeNorm = 0.0;
        for (size_t i = 0; i < cornerCount; i++) {
            timeDerivativeDotResidual += timeDerivatives[i].dot(residuals[i]);
            squaredTimeDerivativeNorm += timeDerivatives[i].squaredNorm();
        }
        return outOfViewLoss + solveCaptureTimeError(cornerCount, residuals, timeDerivatives, timeDerivativeDotResidual,
                                                     squaredTimeDerivativeNorm, huberThreshold, captureTimeStandardDeviation,
                                                     captureTimeVariance).loss;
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
            } else {
                heapTimeDerivatives = Eigen::VectorXd::Zero(totalRows);
                ctx.timeDerivatives = heapTimeDerivatives.data();
            }
        }
        if (captureTimeVariance > 0.0 || relativeTagShiftVariance > 0.0) {
            if (totalRows <= MAXIMUM_FIXED_SIZE_ROWS) {
                stackInViewFlags.fill(0);
                ctx.inViewFlags = stackInViewFlags.data();
            } else {
                heapInViewFlags.assign(cornerCount, 0);
                ctx.inViewFlags = heapInViewFlags.data();
            }
        }
        // Finishes the rows of corners that share an error: whitens them by their tags' shifts, weighs them, and eliminates the timing error.
        const auto finishSharedNoise = [&](auto &Ab) {
            if (ctx.inViewFlags == nullptr)
                return;
            if (relativeTagShiftVariance > 0.0)
                whitenTagShifts(Ab, ctx.timeDerivatives, ctx.inViewFlags, cornerCount, relativeTagShiftVariance);
            if (ctx.timeDerivatives != nullptr)
                applyHuberWeightsAndEliminateCaptureTimeError(Ab, ctx.timeDerivatives, ctx.inViewFlags, cornerCount, ctx.totalCols, huberThreshold,
                                                              captureTimeStandardDeviation, captureTimeVariance);
            else
                applyHuberWeights(Ab, ctx.inViewFlags, cornerCount, ctx.totalCols, huberThreshold);
        };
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
        for (size_t tagSlot = 0; tagSlot < variableTagPoseKeys.size(); tagSlot++)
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
                ctx.fieldTransform.rotation = fieldToCamera.rotation().matrix().transpose();
                ctx.fieldTransform.translation = -(ctx.fieldTransform.rotation * fieldToCamera.translation());
            }
            PointTransform *tagTransforms = stackTagTransforms.data();
            if (variableTagPoseKeys.size() > MAXIMUM_FIXED_SIZE_VARIABLE_TAGS) {
                heapTagTransforms.resize(variableTagPoseKeys.size());
                tagTransforms = heapTagTransforms.data();
            }
            for (size_t tagSlot = 0; tagSlot < variableTagPoseKeys.size(); tagSlot++) {
                const gtsam::Pose3 camToTag = fieldToCamera.between(values.at<gtsam::Pose3>(variableTagPoseKeys[tagSlot]));
                tagTransforms[tagSlot].rotation = camToTag.rotation().matrix();
                tagTransforms[tagSlot].translation = camToTag.translation();
            }
            ctx.tagTransforms = tagTransforms;
        }

        // A frame of several estimated tags has eight rows and six columns for each of them, so compressing it would cost a QR of the
        // whole frame to drop a few rows: it is compressed only where that at least halves its rows, as with many fixed tags beside.
        const bool willCompress = totalRows > totalCols && (variableTagPoseKeys.size() <= 1 || totalRows >= 2 * totalCols);

        // Nothing worth compressing: the rows are written straight into the factor's matrix.
        if (!willCompress) {
            gtsam::VerticalBlockMatrix vbm = makeVerticalBlockMatrix(stackColDims, heapColDims, numKeys, totalRows);
            vbm.matrix().setZero();
            fillAugmentedMatrix(vbm.matrix(), ctx);
            auto &matrix = vbm.matrix();
            finishSharedNoise(matrix);
            return std::make_shared<gtsam::JacobianFactor>(keys(), std::move(vbm), gtsam::SharedDiagonal());
        }

        // More rows than columns, within the fixed largest size: [A | b] and the Householder QR's workspace need no heap memory.
        if (totalRows <= MAXIMUM_FIXED_SIZE_ROWS && totalCols + 1 <= MAXIMUM_FIXED_SIZE_COLUMNS) {
            using StackAb = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::ColMajor, MAXIMUM_FIXED_SIZE_ROWS, MAXIMUM_FIXED_SIZE_COLUMNS>;
            using StackVec = Eigen::Matrix<double, Eigen::Dynamic, 1, Eigen::ColMajor, MAXIMUM_FIXED_SIZE_COLUMNS, 1>;
            StackAb Ab = StackAb::Zero(totalRows, totalCols + 1);
            fillAugmentedMatrix(Ab, ctx);
            finishSharedNoise(Ab);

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
        finishSharedNoise(Ab);
        Eigen::VectorXd hCoeffs(totalCols + 1);
        Eigen::VectorXd temp(totalCols + 1);
        Eigen::internal::householder_qr_inplace_unblocked(Ab, hCoeffs, temp.data());
        Ab.topLeftCorner(totalCols, totalCols).triangularView<Eigen::StrictlyLower>().setZero();

        gtsam::VerticalBlockMatrix vbm = makeVerticalBlockMatrix(stackColDims, heapColDims, numKeys, totalCols);
        vbm.matrix() = Ab.topRows(totalCols);
        return std::make_shared<gtsam::JacobianFactor>(keys(), std::move(vbm), gtsam::SharedDiagonal());
    }
}
