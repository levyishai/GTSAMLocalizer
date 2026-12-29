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
                                               double huberThreshold = 1.345) const {
            return BatchedReprojectionFactor(POSE_KEY, keyToCapture, captureVelocity, CameraModel::MAXIMUM_NORMALIZED_RADIUS,
                                             {1.0, huberThreshold, captureTimeStandardDeviationSeconds},
                                             FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()), FactorSlot<gtsam::Pose3>::constant(robotToCamera),
                                             FactorSlot<CameraModel::Intrinsics>::constant(createIntrinsics()), timeOffset, corners);
        }

        gtsam::Values createValues(double timeOffsetSeconds) const {
            gtsam::Values values;
            values.insert(POSE_KEY, fieldToKeyRobot * gtsam::Pose3(gtsam::Rot3::Yaw(0.002), gtsam::Point3(0.01, -0.02, 0)));
            values.insert(TIME_KEY, timeOffsetSeconds);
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
 * For Gaussian corners (and for clean inlier corners after post-timing Huber), the factor's whitening must equal the frame's timing error
 * as a variable of its own, with its prior, eliminated: the information on the pose and its right-hand side are then the same. Three,
 * eight and twenty corners cover the factor's three ways of storing its rows.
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
 * centimeters on far tags.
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
 * error() must be the exact 1D profile minimum over the timing error, with its prior: both for Gaussian corners and with real Huber
 * (k = 1.345) when corners are shifted by timing jitter AND one corner is a large outlier.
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
        camera.captureTimeStandardDeviationSeconds = captureTimeStandardDeviationSeconds;
        camera.mountMode = mountMode;
        camera.mountPriorStandardDeviations = {1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6};
        config.cameras[0] = camera;
        // The smoother is updated and the pose's covariance refreshed every loop, so the gate measures a frame against the same pose
        // covariance whether or not the mount is estimated.
        config.covarianceIntervalSeconds = 0;
        config.estimationUpdateIntervalSeconds = 0;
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
     * @return the frame of tag 8 the camera captured at the given time, stamped with another
     */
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

    /**
     * @return the gate's report of a frame captured at 0.15 s and stamped 10 ms late, while the robot turns at 2 rad/s, which moves its
     * corners 18 pixels sideways in those 10 ms
     */
    FrameReport gateLateFrame(const LocalizerConfig &config) {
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
        batch.tagFrames.push_back(createFrame(config, 0.15, 0.16));
        const CycleResult result = localizer.process(batch);
        EXPECT_FALSE(result.isFaulted) << result.faultMessage;
        EXPECT_EQ(1u, result.frameReports.size());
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
