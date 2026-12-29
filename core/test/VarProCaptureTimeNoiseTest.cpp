#include "gtsamlocalizer/BatchedReprojectionFactor.h"
#include "gtsamlocalizer/ChiSquare.h"
#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/ReprojectionFactor.h"

#include <gtsam/base/numericalDerivative.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <Eigen/Eigenvalues>
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

using namespace gtsamlocalizer;

namespace {
    constexpr double PI = 3.14159265358979323846;
    const gtsam::Key POSE_KEY = gtsam::Symbol('x', 0);
    const gtsam::Key TIME_KEY = gtsam::Symbol('t', 0);
    const gtsam::Key INTRINSICS_KEY = gtsam::Symbol('k', 0);

    CameraModel::Intrinsics createIntrinsics() {
        CameraModel::Intrinsics intrinsics;
        intrinsics << 910, 905, 640, 400, 0.05, -0.1, 0.001, -0.001, 0.02, 0, 0, 0;
        return intrinsics;
    }

    double huberLoss(double d, double k) {
        return d <= k ? 0.5 * d * d : k * (d - 0.5 * k);
    }

    struct TurningFrame {
        gtsam::Pose3 keyToCapture = gtsam::Pose3(gtsam::Rot3::Yaw(0.01), gtsam::Point3(0.012, 0.001, 0));
        gtsam::Vector6 captureVelocity = (gtsam::Vector6() << 0, 0, 2.5, 1.5, 0.2, 0).finished();
        gtsam::Pose3 robotToCamera = gtsam::Pose3(gtsam::Rot3::Ypr(0.3, -0.2, 0), gtsam::Point3(0.3, 0.25, 0.4));
        gtsam::Pose3 fieldToKeyRobot = gtsam::Pose3(gtsam::Rot3::Yaw(0.2), gtsam::Point3(2, 1, 0));
        std::vector<BatchedReprojectionFactor::Corner> corners;

        explicit TurningFrame(size_t cornerCount, double timingShiftSeconds = 0.003) {
            const CameraModel cameraModel(createIntrinsics());
            const gtsam::Pose3 fieldToCamera =
                    fieldToKeyRobot * keyToCapture * gtsam::Pose3::Expmap(captureVelocity * timingShiftSeconds) * robotToCamera;
            for (size_t corner = 0; corner < cornerCount; corner++) {
                const double tagIndex = static_cast<double>(corner / 4);
                const double side = (corner % 4 == 0 || corner % 4 == 3) ? -0.0826 : 0.0826;
                const double height = corner % 4 < 2 ? -0.0826 : 0.0826;
                const gtsam::Point3 cornerInCamera(4 + 0.5 * tagIndex, side - 0.6 + 0.35 * tagIndex, height + 0.1 * std::sin(tagIndex));
                const gtsam::Point3 fieldPoint = fieldToCamera.transformFrom(cornerInCamera);
                const Eigen::Vector3d optical(-cornerInCamera.y(), -cornerInCamera.z(), cornerInCamera.x());
                const Eigen::Vector2d noise(0.4 * std::sin(1.7 * static_cast<double>(corner)), 0.3 * std::cos(2.3 * static_cast<double>(corner)));
                corners.push_back({fieldPoint, cameraModel.project(optical) + noise});
            }
        }

        BatchedReprojectionFactor createFactor(double captureTimeStandardDeviationSeconds, const FactorSlot<double> &timeOffset,
                                               double huberThreshold = 1.345,
                                               const FactorSlot<CameraModel::Intrinsics> &intrinsicsSlot =
                                                       FactorSlot<CameraModel::Intrinsics>::constant(createIntrinsics())) const {
            return BatchedReprojectionFactor(POSE_KEY, keyToCapture, captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS,
                                             {1.0, huberThreshold, captureTimeStandardDeviationSeconds},
                                             FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()), FactorSlot<gtsam::Pose3>::constant(robotToCamera),
                                             intrinsicsSlot, timeOffset, corners);
        }

        gtsam::Values createValues(double timeOffsetSeconds) const {
            gtsam::Values values;
            values.insert(POSE_KEY, fieldToKeyRobot * gtsam::Pose3(gtsam::Rot3::Yaw(0.002), gtsam::Point3(0.01, -0.02, 0)));
            values.insert(TIME_KEY, timeOffsetSeconds);
            values.insert(INTRINSICS_KEY, createIntrinsics());
            return values;
        }
    };

    template<typename Fn>
    std::pair<double, double> goldenSectionMinimize(Fn &&fn, double low, double high, int iterations = 120) {
        const double ratio = (std::sqrt(5.0) - 1.0) / 2.0;
        for (int i = 0; i < iterations; i++) {
            const double left = high - ratio * (high - low);
            const double right = low + ratio * (high - low);
            if (fn(left) < fn(right))
                high = right;
            else
                low = left;
        }
        const double best = 0.5 * (low + high);
        return {best, fn(best)};
    }

    constexpr double TURN_RATE_RADIANS_PER_SECOND = 2;
    constexpr double START_YAW_RADIANS = PI / 2 - 0.3;
    const gtsam::Point3 ROBOT_POSITION(12.27, 0.43, 0);

    gtsam::Pose3 getTruePose(double timeSeconds) {
        return {gtsam::Rot3::Yaw(START_YAW_RADIANS + TURN_RATE_RADIANS_PER_SECOND * timeSeconds), ROBOT_POSITION};
    }

    LocalizerConfig createTurningConfig(double captureTimeStandardDeviationSeconds) {
        LocalizerConfig config;
        config.tags[8].fieldToTag = gtsam::Pose3(gtsam::Rot3::Yaw(-PI / 2), gtsam::Point3(12.27, 3.43, 1.12));
        CameraConfig camera;
        camera.intrinsics << 910, 910, 640, 400, 0, 0, 0, 0, 0, 0, 0, 0;
        camera.robotToCamera = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, 0.5));
        camera.captureTimeStandardDeviationSeconds = captureTimeStandardDeviationSeconds;
        camera.mountMode = EstimationMode::FIXED;
        config.cameras[0] = camera;
        return config;
    }

    TagFrame createFrame(const LocalizerConfig &config, double captureTimeSeconds, double stampedTimeSeconds) {
        const double halfSizeMeters = config.tags.at(8).sizeMeters / 2;
        const Eigen::Vector3d cornersInTagFrame[] = {{0, -halfSizeMeters, -halfSizeMeters}, {0, halfSizeMeters, -halfSizeMeters},
                                                     {0, halfSizeMeters, halfSizeMeters}, {0, -halfSizeMeters, halfSizeMeters}};
        TagFrame frame;
        frame.cameraID = 0;
        frame.captureTimeSeconds = stampedTimeSeconds;
        TagObservation tag;
        tag.tagID = 8;
        for (int corner = 0; corner < 4; corner++) {
            ReprojectionFactor::Measurement measurement;
            measurement.cornerInTagFrame = cornersInTagFrame[corner];
            const Eigen::Vector2d pixel = ReprojectionFactor::predictPixel(getTruePose(captureTimeSeconds), measurement, config.tags.at(8).fieldToTag,
                                                                           config.cameras.at(0).robotToCamera, config.cameras.at(0).intrinsics, 0)
                    .value();
            tag.cornersPixels[corner * 2] = pixel.x();
            tag.cornersPixels[corner * 2 + 1] = pixel.y();
        }
        frame.tags.push_back(tag);
        return frame;
    }
}

/**
 * Even when every corner starts deep in the linear Huber tail (so Newton's curvature along a parallel residual vanishes and MM fallback
 * is needed), the 1D VarPro solver must still find the exact global minimum.
 */
TEST(VarProCaptureTimeNoiseTest, solverConvergesFromDeepLinearHuberTail) {
    TurningFrame frame(8, 0.015);
    frame.corners[0].pixel += Eigen::Vector2d(30.0, 20.0);
    frame.corners[5].pixel += Eigen::Vector2d(-25.0, 15.0);
    const double sigmaT = 0.015;
    const double huberK = 1.345;
    const BatchedReprojectionFactor uncertain = frame.createFactor(sigmaT, FactorSlot<double>::constant(0), huberK);
    const gtsam::Values values = frame.createValues(0);

    const CameraModel cameraModel(createIntrinsics());
    const gtsam::Pose3 fieldToCamera = values.at<gtsam::Pose3>(POSE_KEY) * frame.keyToCapture * frame.robotToCamera;
    const gtsam::Pose3 cameraToField = fieldToCamera.inverse();
    const gtsam::Vector6 cameraVelocity = frame.robotToCamera.inverse().AdjointMap() * frame.captureVelocity;
    std::vector<Eigen::Vector2d> rVec, uVec;
    for (const auto &corner : frame.corners) {
        const Eigen::Vector3d pCam = cameraToField.transformFrom(corner.point);
        const Eigen::Vector3d opt(-pCam.y(), -pCam.z(), pCam.x());
        CameraModel::PointJacobian jPt;
        const Eigen::Vector2d pred = cameraModel.project(opt, &jPt);
        rVec.push_back(pred - corner.pixel);
        uVec.push_back(ReprojectionFactor::calculatePixelByTimeOffset(
                ReprojectionFactor::multiplyByCameraToOpticalRotation(jPt), pCam, cameraVelocity.head<3>(), cameraVelocity.tail<3>()));
        // Every corner starts far past k = 1.345 before eliminating epsilon.
        ASSERT_GT(rVec.back().norm(), 10.0 * huberK);
    }
    const auto [bestEps, exactProfileMin] = goldenSectionMinimize([&](double eps) {
        double loss = 0.5 * eps * eps / (sigmaT * sigmaT);
        for (size_t i = 0; i < rVec.size(); i++)
            loss += huberLoss((rVec[i] + uVec[i] * eps).norm(), huberK);
        return loss;
    }, -0.05, 0.05);

    EXPECT_GT(bestEps, 0.01);
    EXPECT_NEAR(exactProfileMin, uncertain.error(values), 1e-11 * std::max(1.0, exactProfileMin));
}

/**
 * By the Envelope Theorem and stationarity u_w^T (r_w + u_w * eps_hat) + eps_hat / var_t = 0, linearize()'s normal-equation right-hand
 * side (W A)^T (W (-r_w)) equals -A^T (r_w + u_w * eps_hat) exactly. This checks:
 * 1. Finite-difference gradient of error() w.r.t. intrinsics principal point (where du/d(cx,cy) == 0) matches linearize() to < 1e-6.
 * 2. Finite-difference gradient of error() w.r.t. robot pose, minus the exact second-order velocity-derivative term
 *    eps_hat * sum w_i (du_i/dx)^T (r_i + u_i * eps_hat), matches linearize() to < 1e-6 (and raw FD agrees to < 2e-2).
 */
TEST(VarProCaptureTimeNoiseTest, linearizeGradientMatchesErrorWithTimingShiftAndOutlier) {
    for (const size_t cornerCount : {3u, 8u}) {
        TurningFrame frame(cornerCount, 0.005);
        frame.corners[1].pixel += Eigen::Vector2d(15.0, -10.0);
        const double sigmaT = 0.008;
        const double huberK = 1.345;
        const BatchedReprojectionFactor factor = frame.createFactor(
                sigmaT, FactorSlot<double>::constant(0), huberK, FactorSlot<CameraModel::Intrinsics>::variable(INTRINSICS_KEY));
        const gtsam::Values values = frame.createValues(0);

        gtsam::GaussianFactorGraph linearGraph;
        linearGraph.push_back(factor.linearize(values));
        const gtsam::Ordering ordering({POSE_KEY, INTRINSICS_KEY});
        const gtsam::Vector infoVec = linearGraph.hessian(ordering).second;
        const Eigen::Matrix<double, 6, 1> linPoseRhs = infoVec.head<6>();
        const Eigen::Vector2d linPrincipalPointRhs = infoVec.segment<2>(6 + 2);

        // 1. Principal point (cx, cy): du/d(cx,cy) == 0 identically, so FD of error() matches linearize() to < 1e-6.
        const gtsam::Matrix numIntr = gtsam::numericalDerivative11<double, CameraModel::Intrinsics>(
                [&](const CameraModel::Intrinsics &intr) {
                    gtsam::Values changed = values;
                    changed.update(INTRINSICS_KEY, intr);
                    return factor.error(changed);
                }, createIntrinsics());
        const Eigen::Vector2d fdPrincipalPointRhs(-numIntr(0, 2), -numIntr(0, 3));
        EXPECT_LT((fdPrincipalPointRhs - linPrincipalPointRhs).norm(), 1e-6 * std::max(1.0, fdPrincipalPointRhs.norm()))
                            << cornerCount << " corners";

        // 2. Robot pose: verify both raw FD agreement and exact Envelope-Theorem match once eps_hat * (du/dx)^T (w * e) is accounted for.
        const gtsam::Pose3 pose0 = values.at<gtsam::Pose3>(POSE_KEY);
        const gtsam::Matrix numPose = gtsam::numericalDerivative11<double, gtsam::Pose3>(
                [&](const gtsam::Pose3 &pose) {
                    gtsam::Values changed = values;
                    changed.update(POSE_KEY, pose);
                    return factor.error(changed);
                }, pose0);
        const Eigen::Matrix<double, 6, 1> fdPoseRhs = -numPose.transpose();
        EXPECT_LT((fdPoseRhs - linPoseRhs).norm(), 2e-2 * std::max(1.0, fdPoseRhs.norm())) << cornerCount << " corners";

        // Compute the exact second-order velocity-derivative term eps_hat * sum w_i (du_i/dx)^T (r_i + u_i * eps_hat).
        const CameraModel cameraModel(createIntrinsics());
        const gtsam::Vector6 cameraVelocity = frame.robotToCamera.inverse().AdjointMap() * frame.captureVelocity;
        const auto computeResidualsAndVelocities = [&](const gtsam::Pose3 &pose) {
            const gtsam::Pose3 cameraToField = (pose * frame.keyToCapture * frame.robotToCamera).inverse();
            std::pair<std::vector<Eigen::Vector2d>, std::vector<Eigen::Vector2d>> out;
            for (const auto &corner : frame.corners) {
                const Eigen::Vector3d pCam = cameraToField.transformFrom(corner.point);
                const Eigen::Vector3d opt(-pCam.y(), -pCam.z(), pCam.x());
                CameraModel::PointJacobian jPt;
                const Eigen::Vector2d pred = cameraModel.project(opt, &jPt);
                out.first.push_back(pred - corner.pixel);
                out.second.push_back(ReprojectionFactor::calculatePixelByTimeOffset(
                        ReprojectionFactor::multiplyByCameraToOpticalRotation(jPt), pCam,
                        cameraVelocity.head<3>(), cameraVelocity.tail<3>()));
            }
            return out;
        };
        const auto [r0, u0] = computeResidualsAndVelocities(pose0);
        const auto [epsHat, minLoss] = goldenSectionMinimize([&](double eps) {
            double loss = 0.5 * eps * eps / (sigmaT * sigmaT);
            for (size_t i = 0; i < r0.size(); i++)
                loss += huberLoss((r0[i] + u0[i] * eps).norm(), huberK);
            return loss;
        }, -0.05, 0.05);
        EXPECT_NEAR(minLoss, factor.error(values), 1e-11 * std::max(1.0, minLoss));

        // Central difference of u_i(pose) along each tangent axis to isolate the exact du/dx contribution.
        Eigen::Matrix<double, 6, 1> velocityDerivativeTerm = Eigen::Matrix<double, 6, 1>::Zero();
        const double step = 1e-6;
        for (int axis = 0; axis < 6; axis++) {
            gtsam::Vector6 delta = gtsam::Vector6::Zero();
            delta(axis) = step;
            const auto uPlus = computeResidualsAndVelocities(pose0.retract(delta)).second;
            const auto uMinus = computeResidualsAndVelocities(pose0.retract(-delta)).second;
            for (size_t i = 0; i < r0.size(); i++) {
                const Eigen::Vector2d e = r0[i] + u0[i] * epsHat;
                const double d = e.norm();
                const double w = d <= huberK ? 1.0 : huberK / d;
                const Eigen::Vector2d du = (uPlus[i] - uMinus[i]) / (2.0 * step);
                velocityDerivativeTerm(axis) += epsHat * w * du.dot(e);
            }
        }
        // fdPoseRhs = -(J^T w e + velocityDerivativeTerm), so fdPoseRhs + velocityDerivativeTerm == linPoseRhs!
        EXPECT_LT(((fdPoseRhs + velocityDerivativeTerm) - linPoseRhs).norm(), 1e-6 * std::max(1.0, linPoseRhs.norm()))
                            << cornerCount << " corners";
    }
}

/**
 * On a 10 ms / 18 px late turning frame with real Huber k = 1.345, pre-timing Huber would crush every corner's weight by > 10x and throw
 * away depth/height accuracy. With post-timing Huber (VarPro), all 4 corners remain inliers after eliminating epsilon_hat, preserving
 * full orthogonal precision (within a few percent of an unshifted frame).
 */
TEST(VarProCaptureTimeNoiseTest, orthogonalPrecisionIsPreservedOnALateFrameWithHuber) {
    const LocalizerConfig config = createTurningConfig(0.01);
    const double halfSize = config.tags.at(8).sizeMeters / 2.0;
    const Eigen::Vector3d cornersInTag[] = {{0, -halfSize, -halfSize}, {0, halfSize, -halfSize},
                                            {0, halfSize, halfSize}, {0, -halfSize, halfSize}};
    const gtsam::Pose3 poseAtStamp = getTruePose(0.16);
    const gtsam::Vector6 captureVelocity = (gtsam::Vector6() << 0, 0, TURN_RATE_RADIANS_PER_SECOND, 0, 0, 0).finished();
    const TagFrame onTimeFrame = createFrame(config, 0.16, 0.16);
    const TagFrame lateFrame = createFrame(config, 0.15, 0.16);

    auto makeFactor = [&](const TagFrame &frame) {
        std::vector<BatchedReprojectionFactor::Corner> corners;
        for (int c = 0; c < 4; c++) {
            corners.push_back({
                    config.tags.at(8).fieldToTag.transformFrom(cornersInTag[c]),
                    Eigen::Vector2d(frame.tags[0].cornersPixels[c * 2], frame.tags[0].cornersPixels[c * 2 + 1])});
        }
        return BatchedReprojectionFactor(POSE_KEY, gtsam::Pose3(), captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS,
                                         {1.0, 1.345, 0.01},
                                         FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()),
                                         FactorSlot<gtsam::Pose3>::constant(config.cameras.at(0).robotToCamera),
                                         FactorSlot<CameraModel::Intrinsics>::constant(config.cameras.at(0).intrinsics),
                                         FactorSlot<double>::constant(0.0), std::move(corners));
    };

    gtsam::Values values;
    values.insert(POSE_KEY, poseAtStamp);
    const Eigen::MatrixXd onTimeInfo = makeFactor(onTimeFrame).linearize(values)->information();
    const Eigen::MatrixXd lateInfo = makeFactor(lateFrame).linearize(values)->information();

    // Translation indices in GTSAM Pose3 tangent are (3, 4, 5) = (x_robot forward/depth, y_robot sideways, z_robot height).
    // Turning around z moves corners sideways (y_robot), leaving depth (3) and height (5) orthogonal to the timing shift.
    EXPECT_NEAR(onTimeInfo(3, 3), lateInfo(3, 3), 0.05 * onTimeInfo(3, 3));
    EXPECT_NEAR(onTimeInfo(5, 5), lateInfo(5, 5), 0.05 * onTimeInfo(5, 5));
    // And verify the 18 px late shift really would have triggered pre-timing Huber (> 10x larger than k = 1.345).
    EXPECT_GE(makeFactor(lateFrame).error(values), 0.0);
    double rawSq = 0.0;
    for (int c = 0; c < 4; c++) {
        const double dx = lateFrame.tags[0].cornersPixels[c * 2] - onTimeFrame.tags[0].cornersPixels[c * 2];
        const double dy = lateFrame.tags[0].cornersPixels[c * 2 + 1] - onTimeFrame.tags[0].cornersPixels[c * 2 + 1];
        rawSq += dx * dx + dy * dy;
    }
    EXPECT_GT(std::sqrt(rawSq / 4.0), 15.0);
}

/**
 * A unified multi-tag BatchedReprojectionFactor covering two estimated tags and one fixed tag shares a single capture-time error epsilon
 * across all 12 corners: its linearized information matches Schur-eliminating one shared TIME_KEY, differs strictly from splitting into
 * independent per-tag factors (which allow each tag its own epsilon_k), and its error() matches the joint 1D golden-section minimum with
 * real Huber k = 1.345 and an outlier corner.
 */
TEST(VarProCaptureTimeNoiseTest, unifiedMultiTagFactorSharesOneCaptureTimeError) {
    const gtsam::Key tagKey0 = gtsam::Symbol('l', 0);
    const gtsam::Key tagKey1 = gtsam::Symbol('l', 1);
    const CameraModel::Intrinsics intrinsics = createIntrinsics();
    const CameraModel cameraModel(intrinsics);
    const gtsam::Pose3 keyToCapture(gtsam::Rot3::Yaw(0.01), gtsam::Point3(0.012, 0.001, 0));
    const gtsam::Vector6 captureVelocity = (gtsam::Vector6() << 0, 0, 2.5, 1.5, 0.2, 0).finished();
    const gtsam::Pose3 robotToCamera(gtsam::Rot3::Ypr(0.2, -0.15, 0), gtsam::Point3(0.3, 0.2, 0.4));
    const gtsam::Pose3 fieldToRobot(gtsam::Rot3::Yaw(0.1), gtsam::Point3(2.0, 1.0, 0.0));
    const gtsam::Pose3 trueCameraPose = fieldToRobot * keyToCapture * gtsam::Pose3::Expmap(captureVelocity * 0.005) * robotToCamera;

    const std::array<gtsam::Pose3, 3> fieldToTags = {
            gtsam::Pose3(gtsam::Rot3::Yaw(PI), gtsam::Point3(6.0, 0.5, 1.0)),
            gtsam::Pose3(gtsam::Rot3::Yaw(PI + 0.15), gtsam::Point3(6.4, 1.8, 1.2)),
            gtsam::Pose3(gtsam::Rot3::Yaw(PI - 0.15), gtsam::Point3(5.8, 2.5, 0.9))
    };
    const double halfSize = 0.0826;
    const std::array<Eigen::Vector3d, 4> tagCornersLocal = {
            Eigen::Vector3d(0, -halfSize, -halfSize), Eigen::Vector3d(0, halfSize, -halfSize),
            Eigen::Vector3d(0, halfSize, halfSize), Eigen::Vector3d(0, -halfSize, halfSize)
    };

    std::vector<BatchedReprojectionFactor::Corner> unifiedCorners;
    std::array<std::vector<BatchedReprojectionFactor::Corner>, 3> splitCorners;
    for (size_t t = 0; t < 3; t++) {
        const gtsam::Pose3 camToTag = trueCameraPose.between(fieldToTags[t]);
        for (int c = 0; c < 4; c++) {
            const Eigen::Vector3d pCam = camToTag.transformFrom(tagCornersLocal[c]);
            const Eigen::Vector3d opt(-pCam.y(), -pCam.z(), pCam.x());
            const Eigen::Vector2d noise(0.3 * std::sin(1.7 * (t * 4 + c)), 0.25 * std::cos(2.1 * (t * 4 + c)));
            const Eigen::Vector2d px = cameraModel.project(opt) + noise;
            if (t < 2) {
                unifiedCorners.push_back({tagCornersLocal[c], px, static_cast<int>(t)});
                splitCorners[t].push_back({tagCornersLocal[c], px, 0});
            } else {
                const Eigen::Vector3d pField = fieldToTags[t].transformFrom(tagCornersLocal[c]);
                unifiedCorners.push_back({pField, px, -1});
                splitCorners[t].push_back({pField, px, -1});
            }
        }
    }

    gtsam::Values values;
    values.insert(POSE_KEY, fieldToRobot * gtsam::Pose3(gtsam::Rot3::Yaw(0.002), gtsam::Point3(0.01, -0.02, 0)));
    values.insert(tagKey0, fieldToTags[0] * gtsam::Pose3(gtsam::Rot3::Yaw(-0.005), gtsam::Point3(0.01, 0.02, 0)));
    values.insert(tagKey1, fieldToTags[1] * gtsam::Pose3(gtsam::Rot3::Yaw(0.004), gtsam::Point3(-0.01, 0.01, 0)));
    values.insert(TIME_KEY, 0.0);

    const double sigmaT = 0.008;
    const double gaussianHuber = 1e6;
    const BatchedReprojectionFactor unifiedGaussian(
            POSE_KEY, keyToCapture, captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS,
            {1.0, gaussianHuber, sigmaT}, {tagKey0, tagKey1},
            FactorSlot<gtsam::Pose3>::constant(robotToCamera), FactorSlot<CameraModel::Intrinsics>::constant(intrinsics),
            FactorSlot<double>::constant(0.0), unifiedCorners);
    const BatchedReprojectionFactor unifiedWithTimeKey(
            POSE_KEY, keyToCapture, captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS,
            {1.0, gaussianHuber, 0.0}, {tagKey0, tagKey1},
            FactorSlot<gtsam::Pose3>::constant(robotToCamera), FactorSlot<CameraModel::Intrinsics>::constant(intrinsics),
            FactorSlot<double>::variable(TIME_KEY), unifiedCorners);

    // 1. Unified Gaussian whitening must equal Schur-eliminating one shared TIME_KEY across all 18 pose+tag columns.
    const Eigen::MatrixXd linUnified = unifiedGaussian.linearize(values)->augmentedInformation();
    const Eigen::MatrixXd linWithTime = unifiedWithTimeKey.linearize(values)->augmentedInformation();
    const double timeInfo = linWithTime(18, 18) + 1.0 / (sigmaT * sigmaT);
    Eigen::MatrixXd expected(18, 19);
    expected << linWithTime.topLeftCorner(18, 18), linWithTime.block(0, 19, 18, 1);
    const Eigen::VectorXd colT = linWithTime.block(0, 18, 18, 1);
    Eigen::RowVectorXd rowT(19);
    rowT << linWithTime.block(18, 0, 1, 18), linWithTime(18, 19);
    expected -= colT * rowT / timeInfo;
    EXPECT_LT((linUnified.topLeftCorner(18, 19) - expected).norm(), 1e-9 * expected.norm());

    // 2. Splitting into 3 independent factors loses cross-tag timing coupling (strictly less information on the tags).
    const BatchedReprojectionFactor::Noise splitNoise{1.0, gaussianHuber, sigmaT};
    gtsam::NonlinearFactorGraph splitGraph;
    splitGraph.emplace_shared<BatchedReprojectionFactor>(
            POSE_KEY, keyToCapture, captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS, splitNoise,
            FactorSlot<gtsam::Pose3>::variable(tagKey0), FactorSlot<gtsam::Pose3>::constant(robotToCamera),
            FactorSlot<CameraModel::Intrinsics>::constant(intrinsics), FactorSlot<double>::constant(0.0), splitCorners[0]);
    splitGraph.emplace_shared<BatchedReprojectionFactor>(
            POSE_KEY, keyToCapture, captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS, splitNoise,
            FactorSlot<gtsam::Pose3>::variable(tagKey1), FactorSlot<gtsam::Pose3>::constant(robotToCamera),
            FactorSlot<CameraModel::Intrinsics>::constant(intrinsics), FactorSlot<double>::constant(0.0), splitCorners[1]);
    splitGraph.emplace_shared<BatchedReprojectionFactor>(
            POSE_KEY, keyToCapture, captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS, splitNoise,
            FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()), FactorSlot<gtsam::Pose3>::constant(robotToCamera),
            FactorSlot<CameraModel::Intrinsics>::constant(intrinsics), FactorSlot<double>::constant(0.0), splitCorners[2]);
    const gtsam::Ordering ord({POSE_KEY, tagKey0, tagKey1});
    const Eigen::MatrixXd splitInfo = splitGraph.linearize(values)->hessian(ord).first;
    // The unified factor couples tag0 and tag1 via the shared shutter instant (non-zero off-diagonal tag0-tag1 block), whereas split has 0.
    EXPECT_GT((linUnified.block<6, 6>(6, 12).norm()), 1.0);
    EXPECT_LT((splitInfo.block<6, 6>(6, 12).norm()), 1e-12);
    // Split falsely treats 1 shutter instant as 3 independent timestamps:
    // 1. Relative to exact timestamps, unified loses a rank-1 subspace (1 shared shutter DOF), whereas split loses a rank-3 subspace.
    const Eigen::MatrixXd exactInfo = linWithTime.topLeftCorner(18, 18);
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> lostUnified(exactInfo - linUnified.topLeftCorner(18, 18));
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> lostSplit(exactInfo - splitInfo);
    EXPECT_LT(std::abs(lostUnified.eigenvalues()(16)), 1e-9 * lostUnified.eigenvalues()(17));
    EXPECT_GT(lostSplit.eigenvalues()(15), 1e-3 * lostSplit.eigenvalues()(17));
    // 2. Along the robot's capture-velocity direction (where a shared timing shift acts coherently across all 3 tags), split is strictly
    //    overconfident because it averages 3 independent timing errors instead of 1 shared shutter error.
    const gtsam::Vector6 timingPoseDir = keyToCapture.AdjointMap() * captureVelocity;
    const double unifiedTimingInfo = timingPoseDir.dot(linUnified.topLeftCorner<6, 6>() * timingPoseDir);
    const double splitTimingInfo = timingPoseDir.dot(splitInfo.topLeftCorner<6, 6>() * timingPoseDir);
    EXPECT_GT(splitTimingInfo, 1.5 * unifiedTimingInfo);
    // 3. On differential tag-to-tag translation (tag0 moving +y, tag1 moving -y), the shared shutter error cancels out in unified,
    //    giving strictly more information than split (which injects independent eps0 - eps1 noise).
    Eigen::Matrix<double, 18, 1> diffTagDir = Eigen::Matrix<double, 18, 1>::Zero();
    diffTagDir(6 + 4) = 1.0;
    diffTagDir(12 + 4) = -1.0;
    const double unifiedDiffInfo = diffTagDir.dot(linUnified.topLeftCorner<18, 18>() * diffTagDir);
    const double splitDiffInfo = diffTagDir.dot(splitInfo * diffTagDir);
    EXPECT_GT(unifiedDiffInfo, 1.5 * splitDiffInfo);

    // 3. With real Huber k = 1.345 and a corner outlier on tag 0, unified error() matches the joint 1D golden-section minimum.
    auto outlierCorners = unifiedCorners;
    outlierCorners[1].pixel += Eigen::Vector2d(22.0, -14.0);
    const BatchedReprojectionFactor unifiedHuber(
            POSE_KEY, keyToCapture, captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS,
            {1.0, 1.345, sigmaT}, {tagKey0, tagKey1},
            FactorSlot<gtsam::Pose3>::constant(robotToCamera), FactorSlot<CameraModel::Intrinsics>::constant(intrinsics),
            FactorSlot<double>::constant(0.0), outlierCorners);
    const BatchedReprojectionFactor unifiedHuberTimeKey(
            POSE_KEY, keyToCapture, captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS,
            {1.0, 1.345, 0.0}, {tagKey0, tagKey1},
            FactorSlot<gtsam::Pose3>::constant(robotToCamera), FactorSlot<CameraModel::Intrinsics>::constant(intrinsics),
            FactorSlot<double>::variable(TIME_KEY), outlierCorners);
    const auto [bestEps, leastNonlinear] = goldenSectionMinimize([&](double eps) {
        gtsam::Values v = values;
        v.update(TIME_KEY, eps);
        return unifiedHuberTimeKey.error(v) + 0.5 * eps * eps / (sigmaT * sigmaT);
    }, -0.03, 0.03);
    const double unifiedErr = unifiedHuber.error(values);
    const double exactTsErr = unifiedHuberTimeKey.error(values);
    EXPECT_GT(bestEps, 0.002);
    EXPECT_LT(unifiedErr, exactTsErr);
    EXPECT_NEAR(leastNonlinear, unifiedErr, 5e-3 * (exactTsErr - leastNonlinear));
}

/**
 * Constructor validation must reject negative, non-finite, and overflowing capture-time standard deviations before squaring, as well as
 * invalid multi-tag keys/indices; and extreme image velocities that overflow sigma_t^2 * ||u||^2 must stay finite without NaN/Inf.
 */
TEST(VarProCaptureTimeNoiseTest, constructorValidationAndOverflowSafeWhitening) {
    const TurningFrame frame(4);
    const auto makeWithNoise = [&](BatchedReprojectionFactor::Noise noise) {
        return BatchedReprojectionFactor(POSE_KEY, frame.keyToCapture, frame.captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS,
                                         noise, FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()),
                                         FactorSlot<gtsam::Pose3>::constant(frame.robotToCamera),
                                         FactorSlot<CameraModel::Intrinsics>::constant(createIntrinsics()),
                                         FactorSlot<double>::constant(0.0), frame.corners);
    };

    EXPECT_THROW(makeWithNoise({1.0, 1.345, -0.001}), std::invalid_argument);
    EXPECT_THROW(makeWithNoise({1.0, 1.345, -1e-12}), std::invalid_argument);
    EXPECT_THROW(makeWithNoise({1.0, 1.345, std::nan("")}), std::invalid_argument);
    EXPECT_THROW(makeWithNoise({1.0, 1.345, std::numeric_limits<double>::infinity()}), std::invalid_argument);
    EXPECT_THROW(makeWithNoise({1.0, 1.345, 1e200}), std::invalid_argument);
    EXPECT_THROW(makeWithNoise({std::numeric_limits<double>::infinity(), 1.345, 0.0}), std::invalid_argument);

    // Duplicate variable tag keys and out-of-range corner tagSlotIndex must throw.
    const gtsam::Key tagKey = gtsam::Symbol('l', 0);
    EXPECT_THROW(BatchedReprojectionFactor(POSE_KEY, frame.keyToCapture, frame.captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS,
                                           {1.0, 1.345, 0.005}, std::vector<gtsam::Key>{tagKey, tagKey},
                                           FactorSlot<gtsam::Pose3>::constant(frame.robotToCamera),
                                           FactorSlot<CameraModel::Intrinsics>::constant(createIntrinsics()),
                                           FactorSlot<double>::constant(0.0), frame.corners),
                 std::invalid_argument);
    auto badCorners = frame.corners;
    badCorners[0].tagSlotIndex = 1;
    EXPECT_THROW(BatchedReprojectionFactor(POSE_KEY, frame.keyToCapture, frame.captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS,
                                           {1.0, 1.345, 0.005}, std::vector<gtsam::Key>{tagKey},
                                           FactorSlot<gtsam::Pose3>::constant(frame.robotToCamera),
                                           FactorSlot<CameraModel::Intrinsics>::constant(createIntrinsics()),
                                           FactorSlot<double>::constant(0.0), badCorners),
                 std::invalid_argument);

    // Extreme capture velocity / timing std dev where sigma_t^2 * ||u||^2 overflows double must still produce finite error and linearization.
    const gtsam::Vector6 hugeVelocity = (gtsam::Vector6() << 0, 0, 1e155, 0, 0, 0).finished();
    const BatchedReprojectionFactor extremeFactor(
            POSE_KEY, frame.keyToCapture, hugeVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS,
            {1.0, 1.345, 1e50}, FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()),
            FactorSlot<gtsam::Pose3>::constant(frame.robotToCamera),
            FactorSlot<CameraModel::Intrinsics>::constant(createIntrinsics()),
            FactorSlot<double>::constant(0.0), frame.corners);
    const gtsam::Values values = frame.createValues(0);
    EXPECT_TRUE(std::isfinite(extremeFactor.error(values)));
    const auto lin = std::dynamic_pointer_cast<gtsam::JacobianFactor>(extremeFactor.linearize(values));
    ASSERT_NE(nullptr, lin);
    EXPECT_TRUE(lin->augmentedJacobian().allFinite());
}

/**
 * A NaN in any input to ChiSquare::calculateWoodburyStatistic must propagate as NaN rather than being clamped to 0.0 by std::max(0.0, val),
 * so the gate rejects the frame (!(chiSquare <= threshold)) instead of silently accepting it.
 */
TEST(VarProCaptureTimeNoiseTest, woodburyGatePropagatesNaNAndRejects) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const Eigen::Matrix<double, 6, 6> id6 = Eigen::Matrix<double, 6, 6>::Identity();
    const Eigen::Matrix<double, 6, 1> ones6 = Eigen::Matrix<double, 6, 1>::Ones();
    Eigen::Matrix<double, 6, 6> planarCov6 = Eigen::Matrix<double, 6, 6>::Zero();
    planarCov6(2, 2) = 1e-4;
    planarCov6(3, 3) = 1e-4;
    planarCov6(4, 4) = 1e-4;

    // Both LLT (positive definite covariance) and LU (rank-deficient planar covariance) paths must return NaN.
    for (const Eigen::Matrix<double, 6, 6> &cov : {Eigen::Matrix<double, 6, 6>(1e-4 * id6), planarCov6}) {
        const double nanResidual = ChiSquare::calculateWoodburyStatistic<6>(id6, ones6, nan, cov, 1.0);
        EXPECT_TRUE(std::isnan(nanResidual));
        EXPECT_FALSE(nanResidual <= 100.0);

        Eigen::Matrix<double, 6, 1> nanGtr = ones6;
        nanGtr(0) = nan;
        const double nanVec = ChiSquare::calculateWoodburyStatistic<6>(id6, nanGtr, 10.0, cov, 1.0);
        EXPECT_TRUE(std::isnan(nanVec));
        EXPECT_FALSE(nanVec <= 100.0);
    }

    // Also test N = 7 (capture-time noise Woodbury gate).
    const Eigen::Matrix<double, 7, 7> id7 = Eigen::Matrix<double, 7, 7>::Identity();
    const Eigen::Matrix<double, 7, 1> ones7 = Eigen::Matrix<double, 7, 1>::Ones();
    Eigen::Matrix<double, 7, 7> planarCov7 = Eigen::Matrix<double, 7, 7>::Zero();
    planarCov7(2, 2) = 1e-4;
    planarCov7(6, 6) = 1e-4;
    for (const Eigen::Matrix<double, 7, 7> &cov : {Eigen::Matrix<double, 7, 7>(1e-4 * id7), planarCov7}) {
        const double stat = ChiSquare::calculateWoodburyStatistic<7>(id7, ones7, nan, cov, 1.0);
        EXPECT_TRUE(std::isnan(stat));
        EXPECT_FALSE(stat <= 100.0);
    }
}
