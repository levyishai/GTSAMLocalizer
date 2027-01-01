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
    constexpr double CAPTURE_TIME_STANDARD_DEVIATION_SECONDS = 0.005;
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

    /**
     * A frame seen while the robot turns at 2.5 rad/s and drives at 1.5 m/s: tags 4 to 6 m ahead, their corners rendered 3 ms after the
     * reported capture time, with a fraction of a pixel of noise.
     */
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

    /**
     * @return the information of the pose and the right-hand side, [A^T A, A^T b], of a linearized factor whose keys start with the pose
     */
    Eigen::MatrixXd getPoseInformation(const gtsam::GaussianFactor &factor, bool hasTimeKey,
                                       double captureTimeStd = CAPTURE_TIME_STANDARD_DEVIATION_SECONDS) {
        const Eigen::MatrixXd information = factor.augmentedInformation();
        if (!hasTimeKey)
            return information.topLeftCorner(6, 7);
        // Eliminates the time variable with its prior: the Schur complement of its row and column, after adding sigma_t^-2 to it.
        const double timeInformation = information(6, 6) + 1.0 / (captureTimeStd * captureTimeStd);
        Eigen::MatrixXd poseAndRightSide(6, 7);
        poseAndRightSide << information.topLeftCorner(6, 6), information.block(0, 7, 6, 1);
        Eigen::VectorXd poseByTime = information.block(0, 6, 6, 1);
        Eigen::RowVectorXd timeByPoseAndRightSide(7);
        timeByPoseAndRightSide << information.block(6, 0, 1, 6), information(6, 7);
        return poseAndRightSide - poseByTime * timeByPoseAndRightSide / timeInformation;
    }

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
}

/**
 * The factor's whitening must equal the frame's timing error as a variable of its own, with its prior, eliminated: the information on
 * the pose and its right-hand side are then the same. Three, eight and twenty corners cover the factor's three ways of storing its rows.
 * The Huber threshold is far above every residual here, because the two factors weigh a corner past it differently: the one with the
 * time variable at its residual as it is, the one that eliminates the timing error at its residual with that error taken out.
 */
TEST(CaptureTimeNoiseTest, whiteningEqualsEliminatingTheFramesTimingError) {
    const double gaussianHuberThreshold = 1e6;
    for (const size_t cornerCount : {3, 8, 20}) {
        const TurningFrame frame(cornerCount);
        const gtsam::Values values = frame.createValues(0);
        const auto whitened = frame.createFactor(CAPTURE_TIME_STANDARD_DEVIATION_SECONDS, FactorSlot<double>::constant(0),
                                                 gaussianHuberThreshold).linearize(values);
        const auto withTimeVariable = frame.createFactor(0, FactorSlot<double>::variable(TIME_KEY),
                                                         gaussianHuberThreshold).linearize(values);

        const Eigen::MatrixXd expected = getPoseInformation(*withTimeVariable, true);
        const Eigen::MatrixXd actual = getPoseInformation(*whitened, false);

        EXPECT_LT((actual - expected).norm(), 1e-9 * expected.norm()) << cornerCount << " corners";
    }
}

/**
 * The timing error must cost the frame information along one direction only, the one a timing error moves the corners in. With the
 * rotation known, as the gyro knows the heading, that is the sideways position a fast turn's timing error would otherwise move by tens of
 * centimeters on far tags. The Huber threshold is far above every residual, so the two factors compared weigh the corners alike.
 */
TEST(CaptureTimeNoiseTest, timingNoiseLowersTheFramesInformation) {
    const TurningFrame frame(8);
    const double gaussianHuberThreshold = 1e6;
    const gtsam::Values values = frame.createValues(0);
    const Eigen::MatrixXd exact = frame.createFactor(0, FactorSlot<double>::constant(0), gaussianHuberThreshold)
            .linearize(values)->information();
    const Eigen::MatrixXd uncertain = frame.createFactor(CAPTURE_TIME_STANDARD_DEVIATION_SECONDS, FactorSlot<double>::constant(0),
                                                         gaussianHuberThreshold).linearize(values)->information();

    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> lost(exact - uncertain);
    // With the rotation known, as the gyro knows the heading, the position is what the frame tells: its covariance is the inverse of the
    // position's information.
    const Eigen::Matrix3d exactPosition = exact.bottomRightCorner<3, 3>().inverse();
    const Eigen::Matrix3d uncertainPosition = uncertain.bottomRightCorner<3, 3>().inverse();
    // The largest ratio of the two position variances, over every direction.
    const Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::Matrix3d> varianceRatios(uncertainPosition, exactPosition);

    EXPECT_GT(lost.eigenvalues().minCoeff(), -1e-9 * lost.eigenvalues().maxCoeff());
    EXPECT_LT(std::abs(lost.eigenvalues()(4)), 1e-9 * lost.eigenvalues()(5));
    EXPECT_GT(std::sqrt(varianceRatios.eigenvalues().maxCoeff()), 5);
}

/**
 * error() must be the least over the timing error, with its prior, of the corners' loss: with a Huber threshold far above every
 * residual, and with the real one on a late frame with one corner far off.
 */
TEST(CaptureTimeNoiseTest, errorIsTheLeastErrorOverTheTimingError) {
    for (const double huberThreshold : {1e6, 1.345}) {
        TurningFrame frame(8, 0.005);
        if (huberThreshold < 10.0)
            frame.corners[2].pixel += Eigen::Vector2d(18.0, -11.0);
        const BatchedReprojectionFactor uncertain = frame.createFactor(CAPTURE_TIME_STANDARD_DEVIATION_SECONDS, FactorSlot<double>::constant(0),
                                                                       huberThreshold);
        const BatchedReprojectionFactor withTimeVariable = frame.createFactor(0, FactorSlot<double>::variable(TIME_KEY), huberThreshold);
        const auto nonlinearErrorAt = [&](double timeSeconds) {
            return withTimeVariable.error(frame.createValues(timeSeconds)) +
                   0.5 * timeSeconds * timeSeconds / (CAPTURE_TIME_STANDARD_DEVIATION_SECONDS * CAPTURE_TIME_STANDARD_DEVIATION_SECONDS);
        };
        const auto [bestNonlinearEps, leastNonlinearError] = goldenSectionMinimize(nonlinearErrorAt, -0.03, 0.03);

        // Also check the exact linearized 1D profile objective E(x) = min_eps [sum rho_k(||r_i + u_i eps||) + eps^2 / (2 var_t)] to 1e-11.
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
        }
        const auto profileAt = [&](double eps) {
            double loss = 0.5 * eps * eps / (CAPTURE_TIME_STANDARD_DEVIATION_SECONDS * CAPTURE_TIME_STANDARD_DEVIATION_SECONDS);
            for (size_t i = 0; i < rVec.size(); i++)
                loss += huberLoss((rVec[i] + uVec[i] * eps).norm(), huberThreshold);
            return loss;
        };
        const auto [bestProfileEps, exactProfileMin] = goldenSectionMinimize(profileAt, -0.03, 0.03);

        const double error = uncertain.error(values);
        const double exactTimestampError = withTimeVariable.error(values);

        EXPECT_LT(error, exactTimestampError) << "huber=" << huberThreshold;
        EXPECT_NEAR(exactProfileMin, error, 1e-11 * std::max(1.0, exactProfileMin)) << "huber=" << huberThreshold;
        EXPECT_NEAR(leastNonlinearError, error, 2e-3 * (exactTimestampError - leastNonlinearError)) << "huber=" << huberThreshold;
        EXPECT_GT(bestNonlinearEps, 0.002);
        EXPECT_GT(bestProfileEps, 0.002);
    }
}

namespace {
    constexpr double LOOP_PERIOD_SECONDS = 0.02;
    constexpr int ODOMETRY_STEPS_PER_LOOP = 5;
    constexpr double TURN_RATE_RADIANS_PER_SECOND = 2;
    constexpr double START_YAW_RADIANS = PI / 2 - 0.3;
    const gtsam::Point3 ROBOT_POSITION(12.27, 0.43, 0);

    gtsam::Pose3 getTruePose(double timeSeconds) {
        return {gtsam::Rot3::Yaw(START_YAW_RADIANS + TURN_RATE_RADIANS_PER_SECOND * timeSeconds), ROBOT_POSITION};
    }

    LocalizerConfig createTurningConfig(double captureTimeStandardDeviationSeconds, EstimationMode mountMode) {
        LocalizerConfig config;
        config.tags[8].fieldToTag = gtsam::Pose3(gtsam::Rot3::Yaw(-PI / 2), gtsam::Point3(12.27, 3.43, 1.12));
        CameraConfig camera;
        camera.intrinsics << 910, 910, 640, 400, 0, 0, 0, 0, 0, 0, 0, 0;
        camera.robotToCamera = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 0, 0.5));
        camera.pixelStandardDeviation = 1;
        camera.tagShiftStandardDeviationPixels = 0;
        camera.captureTimeStandardDeviationSeconds = captureTimeStandardDeviationSeconds;
        camera.mountMode = mountMode;
        camera.mountPriorStandardDeviations = {1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6};
        config.cameras[0] = camera;
        // The smoother is updated and the pose's covariance refreshed every loop, so the gate measures a frame against the same pose
        // covariance whether or not the mount is estimated.
        config.covarianceIntervalSeconds = 0;
        config.estimationUpdateIntervalSeconds = 0;
        // The same strict floor whether or not the mount is estimated, too, which turns the gyro's tilt off by itself.
        config.gyroTilt.isEnabled = false;
        return config;
    }

    CycleBatch createTurningBatch(int64_t cycleID) {
        CycleBatch batch;
        batch.cycleID = cycleID;
        const double stepSeconds = LOOP_PERIOD_SECONDS / ODOMETRY_STEPS_PER_LOOP;
        for (int i = 0; i < ODOMETRY_STEPS_PER_LOOP; i++) {
            OdometryStep step;
            step.startTimeSeconds = static_cast<double>(cycleID - 1) * LOOP_PERIOD_SECONDS + i * stepSeconds;
            step.endTimeSeconds = step.startTimeSeconds + stepSeconds;
            step.motion = gtsam::Pose3(gtsam::Rot3::Yaw(TURN_RATE_RADIANS_PER_SECOND * stepSeconds), gtsam::Point3::Zero());
            step.standardDeviations = {1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4};
            batch.odometry.push_back(step);
        }
        return batch;
    }

    /**
     * @return the frame of the config's tags the camera captured at the given time, stamped with another
     */
    TagFrame createFrame(const LocalizerConfig &config, double captureTimeSeconds, double stampedTimeSeconds) {
        TagFrame frame;
        frame.cameraID = 0;
        frame.captureTimeSeconds = stampedTimeSeconds;
        for (const auto &[tagID, tagConfig] : config.tags) {
            const double halfSizeMeters = tagConfig.sizeMeters / 2;
            const Eigen::Vector3d cornersInTagFrame[] = {{0, -halfSizeMeters, -halfSizeMeters}, {0, halfSizeMeters, -halfSizeMeters},
                                                         {0, halfSizeMeters, halfSizeMeters}, {0, -halfSizeMeters, halfSizeMeters}};
            TagObservation tag;
            tag.tagID = tagID;
            for (int corner = 0; corner < 4; corner++) {
                ReprojectionFactor::Measurement measurement;
                measurement.cornerInTagFrame = cornersInTagFrame[corner];
                const Eigen::Vector2d pixel = ReprojectionFactor::predictPixel(getTruePose(captureTimeSeconds), measurement, tagConfig.fieldToTag,
                                                                               config.cameras.at(0).robotToCamera,
                                                                               config.cameras.at(0).intrinsics, 0).value();
                tag.cornersPixels[corner * 2] = pixel.x();
                tag.cornersPixels[corner * 2 + 1] = pixel.y();
            }
            frame.tags.push_back(tag);
        }
        return frame;
    }

    /**
     * @return the result of the loop that gets the frame, after the robot turned at 2 rad/s for nine loops from a known pose
     */
    CycleResult processTurnThenFrame(const LocalizerConfig &config, const TagFrame &frame) {
        Localizer localizer(config);
        CycleBatch firstBatch = createTurningBatch(1);
        PoseReset reset;
        reset.fieldToRobot = getTruePose(0);
        reset.standardDeviations = {1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3};
        firstBatch.resets.push_back(reset);
        localizer.process(firstBatch);
        for (int64_t cycle = 2; cycle < 10; cycle++)
            localizer.process(createTurningBatch(cycle));
        CycleBatch batch = createTurningBatch(10);
        batch.tagFrames.push_back(frame);
        const CycleResult result = localizer.process(batch);
        EXPECT_FALSE(result.isFaulted) << result.faultMessage;
        EXPECT_EQ(1u, result.frameReports.size());
        return result;
    }

    /**
     * @return the gate's report of a frame captured at 0.15 s and stamped 10 ms late, while the robot turns at 2 rad/s, which moves its
     * corners 18 pixels sideways in those 10 ms
     */
    FrameReport gateLateFrame(const LocalizerConfig &config) {
        const CycleResult result = processTurnThenFrame(config, createFrame(config, 0.15, 0.16));
        return result.frameReports.empty() ? FrameReport() : result.frameReports.front();
    }
}

/**
 * A frame stamped 10 ms late on a fast turn is 18 pixels off. With exact timestamps the gate must reject it; with a 10 ms capture time
 * standard deviation, the error is one the timing explains, and the gate must accept it.
 */
TEST(CaptureTimeNoiseTest, gateAcceptsALateFrameOnlyWithItsTimingNoise) {
    const FrameReport exactTimestamps = gateLateFrame(createTurningConfig(0, EstimationMode::FIXED));
    const FrameReport uncertainTimestamps = gateLateFrame(createTurningConfig(0.01, EstimationMode::FIXED));

    EXPECT_EQ(FrameDecision::REJECTED_CHI_SQUARE, exactTimestamps.decision);
    EXPECT_GT(exactTimestamps.rmsPixelError, 10);
    EXPECT_EQ(FrameDecision::ACCEPTED, uncertainTimestamps.decision);
    EXPECT_LT(uncertainTimestamps.chiSquare, uncertainTimestamps.chiSquareThreshold);
}

/**
 * The gate has two forms: the Woodbury identity when only the pose is uncertain, and the frame's full innovation covariance otherwise (here,
 * with the mount estimated). Each must add the capture time's noise as one rank-one term, S = S0 + sigma_t^2 u u^T. Then, by the inversion
 * lemma, chi^2(sigma_t) = chi^2(0) - a^2 / (sigma_t^-2 + b), with a = u^T S0^-1 r and b = u^T S0^-1 u: two timing noises give a and b,
 * which must predict a third.
 */
TEST(CaptureTimeNoiseTest, bothGateFormsAddTheTimingNoiseAsOneRankOneTerm) {
    for (const EstimationMode mountMode : {EstimationMode::FIXED, EstimationMode::ESTIMATED}) {
        const auto chiSquareAt = [&](double captureTimeStandardDeviationSeconds) {
            return gateLateFrame(createTurningConfig(captureTimeStandardDeviationSeconds, mountMode)).chiSquare;
        };
        const double exactTimestamps = chiSquareAt(0);
        const double firstSigma = 0.002, secondSigma = 0.005, thirdSigma = 0.01;
        const double firstDrop = exactTimestamps - chiSquareAt(firstSigma);
        const double secondDrop = exactTimestamps - chiSquareAt(secondSigma);
        const double b = (firstDrop / (firstSigma * firstSigma) - secondDrop / (secondSigma * secondSigma)) / (secondDrop - firstDrop);
        const double aSquared = firstDrop * (1 / (firstSigma * firstSigma) + b);

        const double predicted = exactTimestamps - aSquared / (1 / (thirdSigma * thirdSigma) + b);

        EXPECT_GT(firstDrop, 0);
        EXPECT_GT(secondDrop, firstDrop);
        EXPECT_NEAR(predicted, chiSquareAt(thirdSigma), 1e-6 * exactTimestamps) << static_cast<int>(mountMode);
    }
}

/**
 * Any rank-one term passes the test above, so this one holds the two forms to the same u: with the mount estimated under a prior of
 * 1e-6, which adds under a millionth to S, the full innovation covariance must give the Woodbury form's chi-square, with and without
 * timing noise. The frame is 18 pixels off along u, so another u in either form would change its chi-square many times over.
 */
TEST(CaptureTimeNoiseTest, bothGateFormsGiveTheSameChiSquare) {
    for (const double captureTimeStandardDeviationSeconds : {0.0, 0.005, 0.01}) {
        const double woodbury = gateLateFrame(createTurningConfig(captureTimeStandardDeviationSeconds, EstimationMode::FIXED)).chiSquare;
        const double dense = gateLateFrame(createTurningConfig(captureTimeStandardDeviationSeconds, EstimationMode::ESTIMATED)).chiSquare;

        EXPECT_NEAR(woodbury, dense, 1e-5 * woodbury) << captureTimeStandardDeviationSeconds;
    }
}

TEST(CaptureTimeNoiseTest, negativeOrNonFiniteTimingNoiseIsAConfigFault) {
    for (const double value : {-0.001, std::nan(""), std::numeric_limits<double>::infinity(), 1e200}) {
        Localizer localizer(createTurningConfig(value, EstimationMode::FIXED));
        const CycleResult result = localizer.process(createTurningBatch(1));

        EXPECT_TRUE(result.isFaulted) << value;
        EXPECT_NE(std::string::npos, result.faultMessage.find("capture time")) << value;
    }
}

/**
 * The gate's Woodbury form with the capture time as a seventh column must equal the dense r^T S^-1 r, with
 * S = sigma^2 I + H P H^T + sigma_t^2 u u^T, on a turning frame of two tags: with a positive definite pose covariance, and with a planar
 * one (no variance in roll, pitch and z), which has no Cholesky factor and so takes the form solved by LU.
 */
TEST(CaptureTimeNoiseTest, sevenColumnWoodburyGateEqualsTheDenseOne) {
    const TurningFrame frame(8);
    const CameraModel cameraModel(createIntrinsics());
    const gtsam::Pose3 fieldToRobot = frame.createValues(0).at<gtsam::Pose3>(POSE_KEY);
    const gtsam::Vector6 cameraVelocity = frame.robotToCamera.inverse().AdjointMap() * frame.captureVelocity;
    const gtsam::Pose3 cameraToField = (fieldToRobot * frame.keyToCapture * frame.robotToCamera).inverse();
    Eigen::MatrixXd G(16, 7);
    Eigen::VectorXd residuals(16);
    for (int corner = 0; corner < 8; corner++) {
        ReprojectionFactor::Measurement measurement;
        measurement.cornerInTagFrame = frame.corners[corner].point;
        measurement.keyToCapture = frame.keyToCapture;
        ReprojectionFactor::Jacobians jacobians;
        const Eigen::Vector2d pixel = ReprojectionFactor::predictPixel(fieldToRobot, measurement, gtsam::Pose3(), frame.robotToCamera,
                                                                       createIntrinsics(), 0, &jacobians, ReprojectionFactor::JACOBIAN_ROBOT_POSE)
                .value();
        const gtsam::Point3 cameraPoint = cameraToField.transformFrom(frame.corners[corner].point);
        CameraModel::PointJacobian pixelByOptical;
        cameraModel.project(Eigen::Vector3d(-cameraPoint.y(), -cameraPoint.z(), cameraPoint.x()), &pixelByOptical);
        G.block<2, 6>(corner * 2, 0) = jacobians.robotPose;
        G.block<2, 1>(corner * 2, 6) = ReprojectionFactor::calculatePixelByTimeOffset(
                ReprojectionFactor::multiplyByCameraToOpticalRotation(pixelByOptical), cameraPoint, cameraVelocity.head<3>(), cameraVelocity.tail<3>());
        residuals.segment<2>(corner * 2) = pixel - frame.corners[corner].pixel;
    }
    Eigen::Matrix<double, 7, 7> positiveDefiniteCovariance = Eigen::Matrix<double, 7, 7>::Zero();
    positiveDefiniteCovariance.topLeftCorner<6, 6>() = (Eigen::Matrix<double, 6, 1>() << 1e-4, 2e-4, 3e-4, 4e-4, 9e-4, 1e-6).finished().asDiagonal();
    positiveDefiniteCovariance(0, 5) = positiveDefiniteCovariance(5, 0) = 2e-6;
    positiveDefiniteCovariance(6, 6) = CAPTURE_TIME_STANDARD_DEVIATION_SECONDS * CAPTURE_TIME_STANDARD_DEVIATION_SECONDS;
    Eigen::Matrix<double, 7, 7> planarCovariance = Eigen::Matrix<double, 7, 7>::Zero();
    planarCovariance.diagonal() << 0, 0, 3e-4, 4e-4, 9e-4, 0, positiveDefiniteCovariance(6, 6);
    planarCovariance(2, 3) = planarCovariance(3, 2) = 1e-4;
    const double pixelStandardDeviation = 1.5;
    for (const Eigen::Matrix<double, 7, 7> &covariance : {positiveDefiniteCovariance, planarCovariance}) {
        Eigen::MatrixXd innovationCovariance = G * covariance * G.transpose();
        innovationCovariance.diagonal().array() += pixelStandardDeviation * pixelStandardDeviation;
        const double expected = residuals.dot(innovationCovariance.ldlt().solve(residuals));

        const double chiSquare = ChiSquare::calculateWoodburyStatistic<7>(G.transpose() * G, G.transpose() * residuals, residuals.squaredNorm(),
                                                                          covariance, pixelStandardDeviation);

        EXPECT_NEAR(expected, chiSquare, 1e-9 * expected) << (Eigen::LLT<Eigen::Matrix<double, 7, 7>>(covariance).info() == Eigen::Success);
    }
}

/**
 * With every corner far past the Huber threshold before the timing error is taken out, the loss is nearly straight along the residuals,
 * so Newton's steps are too long and the search needs its bounds. error() must still be the least over the timing error, as a
 * golden-section search finds it.
 */
TEST(CaptureTimeNoiseTest, timingErrorIsFoundWithEveryCornerFarPastTheHuberThreshold) {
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
 * A frame with half its corners 300 px off, as a wrong detection gives: the corners in place hold the timing error near zero and the
 * others pull it far away, across the points where each corner passes its Huber threshold. Newton's steps alone, or the steps of the
 * reweighted least squares, are still a part in a few hundred above the least loss after dozens of steps here; held between bounds
 * that close in, the search must reach the least loss, as a golden-section search finds it.
 */
TEST(CaptureTimeNoiseTest, timingErrorIsFoundWithHalfTheCornersFarOff) {
    TurningFrame frame(4, 0.01);
    frame.corners[1].pixel += Eigen::Vector2d(300.0, 0.0);
    frame.corners[2].pixel += 300.0 * Eigen::Vector2d(std::cos(6.1), std::sin(6.1));
    const double captureTimeStandardDeviationSeconds = 0.01;
    const double huberThreshold = 1.345;
    const gtsam::Values values = frame.createValues(0);

    const CameraModel cameraModel(createIntrinsics());
    const gtsam::Pose3 cameraToField = (values.at<gtsam::Pose3>(POSE_KEY) * frame.keyToCapture * frame.robotToCamera).inverse();
    const gtsam::Vector6 cameraVelocity = frame.robotToCamera.inverse().AdjointMap() * frame.captureVelocity;
    std::vector<Eigen::Vector2d> residuals, timeDerivatives;
    for (const auto &corner : frame.corners) {
        const Eigen::Vector3d pointInCamera = cameraToField.transformFrom(corner.point);
        const Eigen::Vector3d pointInOptical(-pointInCamera.y(), -pointInCamera.z(), pointInCamera.x());
        CameraModel::PointJacobian pixelByOptical;
        residuals.push_back(cameraModel.project(pointInOptical, &pixelByOptical) - corner.pixel);
        timeDerivatives.push_back(ReprojectionFactor::calculatePixelByTimeOffset(
                ReprojectionFactor::multiplyByCameraToOpticalRotation(pixelByOptical), pointInCamera, cameraVelocity.head<3>(),
                cameraVelocity.tail<3>()));
    }
    const double leastLoss = goldenSectionMinimize([&](double timingError) {
        double loss = 0.5 * timingError * timingError / (captureTimeStandardDeviationSeconds * captureTimeStandardDeviationSeconds);
        for (size_t i = 0; i < residuals.size(); i++)
            loss += huberLoss((residuals[i] + timeDerivatives[i] * timingError).norm(), huberThreshold);
        return loss;
    }, -0.5, 0.5, 200).second;

    const double error = frame.createFactor(captureTimeStandardDeviationSeconds, FactorSlot<double>::constant(0), huberThreshold).error(values);
    EXPECT_NEAR(leastLoss, error, 1e-9 * leastLoss);
}

/**
 * linearize() must have the gradient of error(), on a late frame with an outlier corner. At the timing error that minimizes the loss,
 * the loss's derivative by it is zero, so the gradient is that of the corners' loss with the timing error held. By the principal point,
 * which the corners' image velocities do not depend on, the two gradients must be equal. By the pose they must be equal once the change
 * of the image velocities with the pose, which linearize() leaves out, is added, and within 2 % without it.
 */
TEST(CaptureTimeNoiseTest, linearizeHasTheGradientOfErrorOnALateFrameWithAnOutlier) {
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
 * A frame 10 ms late on a turn has every corner about 18 px off along the turn. Huber weights taken at those residuals would discount
 * every corner more than tenfold, also in depth and height, which the lateness does not touch. With the weights taken once the timing
 * error is out, all four corners are within the threshold, and the frame must tell depth and height as an on-time frame does.
 */
TEST(CaptureTimeNoiseTest, lateFrameTellsDepthAndHeightAsAnOnTimeFrameDoes) {
    const LocalizerConfig config = createTurningConfig(0.01, EstimationMode::FIXED);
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
    // The premise: the late frame's corners are more than ten Huber thresholds from where the stamped time puts them.
    double rawSq = 0.0;
    for (int c = 0; c < 4; c++) {
        const double dx = lateFrame.tags[0].cornersPixels[c * 2] - onTimeFrame.tags[0].cornersPixels[c * 2];
        const double dy = lateFrame.tags[0].cornersPixels[c * 2 + 1] - onTimeFrame.tags[0].cornersPixels[c * 2 + 1];
        rawSq += dx * dx + dy * dy;
    }
    EXPECT_GT(std::sqrt(rawSq / 4.0), 15.0);
}

/**
 * One factor over two estimated tags and a fixed one eliminates a single timing error from all twelve corners. Its information must
 * equal that of the same corners with a time variable, eliminated with its prior. It must differ from a factor per tag, which gives
 * each tag a timing error of its own: those count the pose's information along the timing error's direction several times, and lose
 * what the frame says about the tags relative to each other. And its error() must be the least over one timing error, with the real
 * Huber threshold and an outlier corner.
 */
TEST(CaptureTimeNoiseTest, factorOfSeveralEstimatedTagsEliminatesOneTimingError) {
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
 * The factor refuses a timing noise that is negative, not finite or whose square overflows, a tag key given twice and a corner on a
 * tag the factor does not have. A camera velocity and a timing noise whose product overflows must still give a finite error and a
 * finite linearization.
 */
TEST(CaptureTimeNoiseTest, badNoiseAndTagKeysAreRefusedAndHugeVelocitiesStayFinite) {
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
 * A NaN in what the gate's statistic is made of must come out as NaN, in both of its forms and with six and seven columns: the gate
 * rejects a frame whose statistic is not below the threshold, which a NaN is not, and a NaN turned into zero would be accepted.
 */
TEST(CaptureTimeNoiseTest, gateStatisticOfANaNIsNaN) {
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

        Eigen::Matrix<double, 6, 1> nanGtr = ones6;
        nanGtr(0) = nan;
        const double nanVec = ChiSquare::calculateWoodburyStatistic<6>(id6, nanGtr, 10.0, cov, 1.0);
        EXPECT_TRUE(std::isnan(nanVec));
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
    }
}

/**
 * While tags are learned, the tags of a frame with timing noise must go into one factor, because they share the frame's one timing
 * error; with exact timestamps each learned tag has a factor of its own. The same frame of two tags so leaves the graph with one factor
 * fewer when its camera has timing noise.
 */
TEST(CaptureTimeNoiseTest, frameOfLearnedTagsIsOneFactorWithTimingNoise) {
    const auto countFactorsAfterAFrameOfTwoTags = [](double captureTimeStandardDeviationSeconds) {
        LocalizerConfig config = createTurningConfig(captureTimeStandardDeviationSeconds, EstimationMode::FIXED);
        config.tags[9].fieldToTag = gtsam::Pose3(gtsam::Rot3::Yaw(-PI / 2), gtsam::Point3(11.6, 3.43, 1.12));
        config.tagEstimation = TagEstimationConfig::createLearnFull();
        const CycleResult result = processTurnThenFrame(config, createFrame(config, 0.16, 0.16));
        EXPECT_EQ(FrameDecision::ACCEPTED, result.frameReports.front().decision);
        EXPECT_EQ(2u, result.frameReports.front().tagIDs.size());
        return result.factorCount;
    };

    EXPECT_EQ(countFactorsAfterAFrameOfTwoTags(0) - 1, countFactorsAfterAFrameOfTwoTags(0.01));
}

namespace {
    constexpr double TAG_SHIFT_STANDARD_DEVIATION_PIXELS = 6;

    BatchedReprojectionFactor createTagShiftFactor(const TurningFrame &frame, double tagShiftStandardDeviationPixels,
                                                   double captureTimeStandardDeviationSeconds, double huberThreshold) {
        return BatchedReprojectionFactor(POSE_KEY, frame.keyToCapture, frame.captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS,
                                         {1.5, huberThreshold, captureTimeStandardDeviationSeconds, tagShiftStandardDeviationPixels},
                                         FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()),
                                         FactorSlot<gtsam::Pose3>::constant(frame.robotToCamera),
                                         FactorSlot<CameraModel::Intrinsics>::constant(createIntrinsics()), FactorSlot<double>::constant(0),
                                         frame.corners);
    }

    /**
     * @return the frame's residuals in pixels, predicted minus detected, x and y of each corner in turn, with the capture moved by a time
     */
    gtsam::Vector calculateResidualsPixels(const TurningFrame &frame, const gtsam::Pose3 &fieldToKeyRobot, double timingErrorSeconds) {
        const CameraModel cameraModel(createIntrinsics());
        const gtsam::Pose3 fieldToCamera = fieldToKeyRobot * frame.keyToCapture * gtsam::Pose3::Expmap(frame.captureVelocity * timingErrorSeconds) *
                                           frame.robotToCamera;
        gtsam::Vector residuals(static_cast<Eigen::Index>(frame.corners.size() * 2));
        for (size_t corner = 0; corner < frame.corners.size(); corner++) {
            const gtsam::Point3 inCamera = fieldToCamera.transformTo(gtsam::Point3(frame.corners[corner].point));
            residuals.segment<2>(static_cast<Eigen::Index>(corner * 2)) =
                    cameraModel.project(Eigen::Vector3d(-inCamera.y(), -inCamera.z(), inCamera.x())) - frame.corners[corner].pixel;
        }
        return residuals;
    }
}

/**
 * The factor must hold the information of the corners' whole covariance, written out: their own noise, the shift the four corners of a tag
 * share along each axis, and the frame's timing error. One, two and five tags cover the factor's ways of storing its rows.
 */
TEST(TagShiftNoiseTest, informationIsThatOfTheCornersWholeCovariance) {
    for (const double captureTimeStandardDeviationSeconds : {0.0, 0.004}) {
        for (const size_t cornerCount : {4, 8, 20}) {
            const TurningFrame frame(cornerCount);
            const gtsam::Values values = frame.createValues(0);
            const gtsam::Pose3 pose = values.at<gtsam::Pose3>(POSE_KEY);
            const std::function<gtsam::Vector(const gtsam::Pose3 &)> residualsAt = [&](const gtsam::Pose3 &at) {
                return calculateResidualsPixels(frame, at, 0);
            };
            const gtsam::Matrix byPose = gtsam::numericalDerivative11<gtsam::Vector, gtsam::Pose3>(residualsAt, pose, 1e-6);
            const gtsam::Vector byTime = (calculateResidualsPixels(frame, pose, 1e-6) - calculateResidualsPixels(frame, pose, -1e-6)) / 2e-6;
            const Eigen::Index rowCount = byPose.rows();
            Eigen::MatrixXd covariance = 1.5 * 1.5 * Eigen::MatrixXd::Identity(rowCount, rowCount) +
                                         std::pow(captureTimeStandardDeviationSeconds, 2) * byTime * byTime.transpose();
            for (Eigen::Index row = 0; row < rowCount; row++)
                for (Eigen::Index column = 0; column < rowCount; column++)
                    if (row / 8 == column / 8 && row % 2 == column % 2)
                        covariance(row, column) += std::pow(TAG_SHIFT_STANDARD_DEVIATION_PIXELS, 2);
            Eigen::MatrixXd rows(rowCount, 7);
            rows << byPose, -residualsAt(pose);
            const Eigen::MatrixXd expected = rows.transpose() * covariance.inverse() * rows;

            const BatchedReprojectionFactor factor = createTagShiftFactor(frame, TAG_SHIFT_STANDARD_DEVIATION_PIXELS,
                                                                          captureTimeStandardDeviationSeconds, 1e6);
            const Eigen::MatrixXd actual = factor.linearize(values)->augmentedInformation();

            EXPECT_LT((actual - expected).topRows(6).norm(), 1e-5 * expected.topRows(6).norm()) << cornerCount << " corners";
            EXPECT_NEAR(0.5 * expected(6, 6), factor.error(values), 1e-6 * expected(6, 6)) << cornerCount << " corners";
        }
    }
}

/**
 * With corners past the Huber threshold too, the linearized factor must have the gradient of the error, or the smoother would settle
 * beside the least error. With timing noise it is within 2 %, since linearize() leaves out how the image velocities change with the pose.
 */
TEST(TagShiftNoiseTest, linearizeHasTheGradientOfErrorWithAnOutlier) {
    for (const double captureTimeStandardDeviationSeconds : {0.0, 0.004}) {
        for (const size_t cornerCount : {4, 8, 20}) {
            TurningFrame frame(cornerCount);
            frame.corners[1].pixel += Eigen::Vector2d(25, -14);
            const gtsam::Values values = frame.createValues(0);
            const BatchedReprojectionFactor factor = createTagShiftFactor(frame, TAG_SHIFT_STANDARD_DEVIATION_PIXELS,
                                                                          captureTimeStandardDeviationSeconds, 1.345);
            const std::function<double(const gtsam::Pose3 &)> errorAt = [&](const gtsam::Pose3 &at) {
                gtsam::Values moved = values;
                moved.update(POSE_KEY, at);
                return factor.error(moved);
            };
            const gtsam::Vector expected = gtsam::numericalGradient<gtsam::Pose3>(errorAt, values.at<gtsam::Pose3>(POSE_KEY), 1e-6);

            const Eigen::MatrixXd information = factor.linearize(values)->augmentedInformation();

            EXPECT_LT((expected + information.topRightCorner(6, 1)).norm(), (captureTimeStandardDeviationSeconds > 0 ? 2e-2 : 1e-4) * expected.norm())
                                << cornerCount << " corners";
        }
    }
}

/**
 * A whole tag moved by a few pixels says little with a tag shift, while a tag seen larger or smaller still says as much as before.
 */
TEST(TagShiftNoiseTest, theTagsSizeKeepsItsSayAndItsPlaceLosesIt) {
    const auto calculateErrorAfter = [](double tagShiftStandardDeviationPixels, bool isGrown) {
        TurningFrame frame(4, 0);
        gtsam::Values values;
        values.insert(POSE_KEY, frame.fieldToKeyRobot);
        Eigen::Vector2d middle = Eigen::Vector2d::Zero();
        for (const BatchedReprojectionFactor::Corner &corner : frame.corners)
            middle += corner.pixel / 4;
        for (BatchedReprojectionFactor::Corner &corner : frame.corners)
            corner.pixel += isGrown ? Eigen::Vector2d(6 * (corner.pixel - middle).normalized()) : Eigen::Vector2d(6, 0);
        return createTagShiftFactor(frame, tagShiftStandardDeviationPixels, 0, 1e6).error(values);
    };

    EXPECT_LT(calculateErrorAfter(TAG_SHIFT_STANDARD_DEVIATION_PIXELS, false), 0.05 * calculateErrorAfter(0, false));
    EXPECT_GT(calculateErrorAfter(TAG_SHIFT_STANDARD_DEVIATION_PIXELS, true), 0.9 * calculateErrorAfter(0, true));
}

/**
 * The two forms of the gate, from the sums over the corners and from the frame's full covariance, must both add the shift.
 */
TEST(TagShiftNoiseTest, bothGateFormsGiveTheSameChiSquareAndAcceptAShiftedFrame) {
    for (const double captureTimeStandardDeviationSeconds : {0.0, 0.002}) {
        const auto gate = [&](double tagShiftStandardDeviationPixels, EstimationMode mountMode) {
            LocalizerConfig config = createTurningConfig(captureTimeStandardDeviationSeconds, mountMode);
            config.cameras.at(0).tagShiftStandardDeviationPixels = tagShiftStandardDeviationPixels;
            return gateLateFrame(config);
        };
        const FrameReport woodbury = gate(8, EstimationMode::FIXED);
        const FrameReport dense = gate(8, EstimationMode::ESTIMATED);

        EXPECT_NEAR(woodbury.chiSquare, dense.chiSquare, 1e-5 * woodbury.chiSquare);
        EXPECT_EQ(FrameDecision::ACCEPTED, woodbury.decision);
        EXPECT_LT(woodbury.chiSquare, 0.5 * gate(0, EstimationMode::FIXED).chiSquare);
        EXPECT_EQ(gate(0, EstimationMode::FIXED).rmsPixelError, woodbury.rmsPixelError) << "the reported error is the pixels' own";
    }
}

TEST(TagShiftNoiseTest, badTagShiftsAreRefused) {
    const TurningFrame frame(8);
    for (const double tagShiftStandardDeviationPixels : {-1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(createTagShiftFactor(frame, tagShiftStandardDeviationPixels, 0, 1.345), std::invalid_argument);
        LocalizerConfig config = createTurningConfig(0, EstimationMode::FIXED);
        config.cameras.at(0).tagShiftStandardDeviationPixels = tagShiftStandardDeviationPixels;
        const Localizer localizer(config);
        EXPECT_NE(std::string::npos, localizer.getFaultMessage().find("tag shift")) << localizer.getFaultMessage();
    }
    EXPECT_THROW(createTagShiftFactor(TurningFrame(3), 6, 0, 1.345), std::invalid_argument) << "a tag without its four corners";
}
