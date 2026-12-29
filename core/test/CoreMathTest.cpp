#include "gtsamlocalizer/ChiSquare.h"
#include "gtsamlocalizer/EstimatedQuantities.h"
#include "gtsamlocalizer/FieldPlanarPriorFactor.h"
#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/LocalizerCore.h"
#include "gtsamlocalizer/OdometryChain.h"
#include "gtsamlocalizer/PlanarFactor.h"
#include "gtsamlocalizer/ReprojectionFactor.h"
#include "gtsamlocalizer/ScaledOdometryFactor.h"

#include <gtsam/base/numericalDerivative.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/nonlinear/LinearContainerFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>

using gtsamlocalizer::CameraModel;
using gtsamlocalizer::ChiSquare;
using gtsamlocalizer::EstimatedQuantities;
using gtsamlocalizer::FieldPlanarPriorFactor;
using gtsamlocalizer::LocalizerConfig;
using gtsamlocalizer::OdometryChain;
using gtsamlocalizer::OdometryStep;
using gtsamlocalizer::PlanarFactor;
using gtsamlocalizer::ReprojectionFactor;
using gtsamlocalizer::ScaledOdometryFactor;
using gtsamlocalizer::TagEstimationConfig;

namespace {
    OdometryStep createStep(double startSeconds, double endSeconds, const gtsam::Pose3 &motion, double standardDeviation) {
        OdometryStep step;
        step.startTimeSeconds = startSeconds;
        step.endTimeSeconds = endSeconds;
        step.motion = motion;
        step.standardDeviations = {standardDeviation, standardDeviation, standardDeviation, standardDeviation, standardDeviation, standardDeviation};
        return step;
    }
}

TEST(ChiSquareTest, quantilesMatchTables) {
    EXPECT_NEAR(1.959964, ChiSquare::calculateStandardNormalQuantile(0.975), 1e-5);
    EXPECT_NEAR(-2.326348, ChiSquare::calculateStandardNormalQuantile(0.01), 1e-5);
    EXPECT_NEAR(3.090232, ChiSquare::calculateStandardNormalQuantile(0.999), 1e-5);
    // Chi-square table values: 26.124 (0.999, 8), 39.252 (0.999, 16), 18.307 (0.95, 10).
    EXPECT_NEAR(26.124, ChiSquare::calculateQuantile(0.999, 8), 26.124 * 0.03);
    EXPECT_NEAR(39.252, ChiSquare::calculateQuantile(0.999, 16), 39.252 * 0.02);
    EXPECT_NEAR(18.307, ChiSquare::calculateQuantile(0.95, 10), 18.307 * 0.01);
}

TEST(OdometryChainTest, motionBetweenTimesComposesAndSplitsSteps) {
    OdometryChain chain;
    const gtsam::Pose3 firstMotion(gtsam::Rot3::Yaw(0.1), gtsam::Point3(0.2, 0, 0));
    const gtsam::Pose3 secondMotion(gtsam::Rot3::Yaw(-0.05), gtsam::Point3(0.1, 0.05, 0));
    ASSERT_TRUE(chain.add(createStep(1.0, 1.1, firstMotion, 0.01)));
    ASSERT_TRUE(chain.add(createStep(1.1, 1.2, secondMotion, 0.01)));

    EXPECT_TRUE(gtsam::assert_equal(firstMotion * secondMotion, chain.getMotion(1.0, 1.2), 1e-12));
    EXPECT_TRUE(gtsam::assert_equal(gtsam::Pose3::Expmap(gtsam::Pose3::Logmap(firstMotion) * 0.5), chain.getMotion(1.0, 1.05), 1e-12));
    EXPECT_TRUE(gtsam::assert_equal((firstMotion * secondMotion).inverse(), chain.getMotion(1.2, 1.0), 1e-12));
    EXPECT_TRUE(gtsam::assert_equal(gtsam::Pose3(), chain.getMotion(1.1, 1.1), 1e-12));
}

TEST(OdometryChainTest, covarianceGrowsWithTimeAndHalvesForHalfAStep) {
    OdometryChain chain;
    ASSERT_TRUE(chain.add(createStep(0.0, 0.1, gtsam::Pose3(), 0.01)));
    ASSERT_TRUE(chain.add(createStep(0.1, 0.2, gtsam::Pose3(), 0.01)));

    EXPECT_NEAR(1e-4, chain.getMotionCovariance(0.0, 0.1)(3, 3), 1e-12);
    EXPECT_NEAR(0.5e-4, chain.getMotionCovariance(0.0, 0.05)(3, 3), 1e-12);
    EXPECT_NEAR(2e-4, chain.getMotionCovariance(0.0, 0.2)(3, 3), 1e-12);
}

/**
 * The velocity is averaged over the window around the time, as far as the odometry covers it, so one step's noise stays out of it; with no
 * window, it is the step's own.
 */
TEST(OdometryChainTest, velocityIsAveragedOverTheWindowItCovers) {
    OdometryChain chain;
    for (int step = 0; step < 10; step++) {
        const double forwardMeters = step == 5 ? 0.04 : 0.02;
        ASSERT_TRUE(chain.add(createStep(0.02 * step, 0.02 * (step + 1), gtsam::Pose3(gtsam::Rot3::Yaw(0.01), gtsam::Point3(forwardMeters, 0, 0)),
                                         0.01)));
    }

    const gtsam::Vector6 averaged = chain.getVelocity(0.11, 0.05);
    EXPECT_NEAR(0.5, averaged(2), 1e-9) << "the yaw rate, from steps that all turn 0.5 rad/s";
    EXPECT_NEAR(1.2, averaged(3), 0.05) << "one fast step among five: (4 x 1 + 2) / 5 m/s";
    EXPECT_NEAR(2.0, chain.getVelocity(0.11, 0)(3), 1e-3) << "no window: the fast step's own";
    const gtsam::Vector6 atTheEnd = chain.getVelocity(0.2, 0.05);
    EXPECT_NEAR(1.0, atTheEnd(3), 0.05) << "cut to what the odometry covers";
}

/**
 * The smoother's marginal factors are linear and hold no linearization point, so a batch solve would see them as zero error and the same
 * system wherever it is; with the smoother's linearization point, they keep their error and follow the solve.
 */
TEST(LocalizerCoreTest, marginalFactorsGetTheLinearizationPointTheyAreReadAt) {
    const gtsam::Key key = gtsam::Symbol('x', 0);
    const gtsam::JacobianFactor jacobian(key, gtsam::Matrix11::Identity(), gtsam::Vector1(1.0), gtsam::noiseModel::Unit::Create(1));
    gtsam::NonlinearFactorGraph smootherFactors;
    smootherFactors.emplace_shared<gtsam::LinearContainerFactor>(jacobian);
    smootherFactors.emplace_shared<gtsam::BetweenFactor<double>>(key, gtsam::Symbol('x', 1), 0.0, gtsam::noiseModel::Unit::Create(1));
    gtsam::Values linearizationPoint;
    linearizationPoint.insert(key, 0.0);
    linearizationPoint.insert(gtsam::Symbol('x', 1), 0.0);
    gtsam::Values atTheMinimum = linearizationPoint;
    atTheMinimum.update(key, 1.0);
    atTheMinimum.update(gtsam::Symbol('x', 1), 1.0);

    EXPECT_DOUBLE_EQ(0, smootherFactors.at(0)->error(linearizationPoint)) << "the premise: without its point, a marginal factor has no error";
    const gtsam::NonlinearFactorGraph graph = gtsamlocalizer::LocalizerCore::withLinearizationPoints(smootherFactors, linearizationPoint);

    ASSERT_EQ(2u, graph.size());
    EXPECT_NEAR(0.5, graph.at(0)->error(linearizationPoint), 1e-12) << "A dx - b at dx = 0";
    EXPECT_NEAR(0, graph.at(0)->error(atTheMinimum), 1e-12) << "A dx - b at dx = 1";
    EXPECT_EQ(smootherFactors.at(1), graph.at(1)) << "a nonlinear factor stays as it is";
}

TEST(OdometryChainTest, stepsMustNotGoBackInTime) {
    OdometryChain chain;
    ASSERT_TRUE(chain.add(createStep(0.0, 0.1, gtsam::Pose3(), 0.01)));

    EXPECT_FALSE(chain.add(createStep(0.05, 0.15, gtsam::Pose3(), 0.01)));
    EXPECT_TRUE(chain.add(createStep(0.3, 0.4, gtsam::Pose3(), 0.01)));
    EXPECT_DOUBLE_EQ(0.4, chain.getLatestTimeSeconds());
    EXPECT_TRUE(chain.covers(0.2));
    EXPECT_THROW(chain.getMotion(0.0, 0.5), std::out_of_range);
}

TEST(PlanarFactorTest, errorIsHeightRollAndPitchWithCorrectJacobian) {
    const PlanarFactor factor(gtsam::Key(1), 0.001, 0.001);
    const gtsam::Pose3 pose(gtsam::Rot3::Ypr(2.0, 0.03, -0.02), gtsam::Point3(3, 4, 0.05));
    gtsam::Matrix jacobian;

    const gtsam::Vector error = factor.evaluateError(pose, &jacobian);
    const gtsam::Matrix numericalJacobian = gtsam::numericalDerivative11<gtsam::Vector3, gtsam::Pose3>([&factor](const gtsam::Pose3 &x) {
        return gtsam::Vector3(factor.evaluateError(x, nullptr));
    }, pose);

    EXPECT_TRUE(gtsam::assert_equal(gtsam::Vector3(0.05, -0.02, 0.03), gtsam::Vector3(error), 1e-9));
    EXPECT_TRUE(gtsam::assert_equal(numericalJacobian, jacobian, 1e-6));

    // Verify custom linearize() produces the exact same whitened Hessian/gradient as numerical linearization.
    gtsam::Values vals;
    vals.insert(gtsam::Key(1), pose);
    const auto linFactor = factor.linearize(vals);
    ASSERT_NE(nullptr, linFactor);
    gtsam::GaussianFactorGraph linGraph;
    linGraph.push_back(linFactor);
    const auto [H, g] = linGraph.hessian(gtsam::Ordering({gtsam::Key(1)}));
    const gtsam::Matrix whitenedJ = jacobian / 0.001;
    const gtsam::Vector whitenedE = error / 0.001;
    EXPECT_TRUE(gtsam::assert_equal(whitenedJ.transpose() * whitenedJ, H, 1e-6));
    EXPECT_TRUE(gtsam::assert_equal(-whitenedJ.transpose() * whitenedE, g, 1e-6));
}

TEST(FieldPlanarPriorFactorTest, errorIsFieldXYAndYawWithCorrectJacobian) {
    const gtsam::Pose3 heldPose(gtsam::Rot3::Ypr(3.1, 0.2, -0.1), gtsam::Point3(1, 2, 0.5));
    const FieldPlanarPriorFactor factor(gtsam::Key(1), heldPose, 1e-4, 1e-4);
    // A yaw just across pi from the held one, so the wrap is tested too.
    const gtsam::Pose3 pose(gtsam::Rot3::Ypr(-3.1, 0.25, 0.05), gtsam::Point3(1.03, 1.98, 0.9));
    gtsam::Matrix jacobian;

    const gtsam::Vector error = factor.evaluateError(pose, &jacobian);
    const gtsam::Matrix numericalJacobian = gtsam::numericalDerivative11<gtsam::Vector3, gtsam::Pose3>([&factor](const gtsam::Pose3 &x) {
        return gtsam::Vector3(factor.evaluateError(x, nullptr));
    }, pose);

    EXPECT_TRUE(gtsam::assert_equal(gtsam::Vector3(0.03, -0.02, 2 * 3.14159265358979323846 - 6.2), gtsam::Vector3(error), 1e-9));
    EXPECT_TRUE(gtsam::assert_equal(numericalJacobian, jacobian, 1e-6));
}

TEST(ScaledOdometryFactorTest, scaleOneIsABetweenFactorAndJacobiansAreCorrect) {
    const gtsam::Pose3 measuredMotion(gtsam::Rot3::Ypr(0.3, 0.01, -0.02), gtsam::Point3(0.5, -0.2, 0.01));
    const ScaledOdometryFactor factor(gtsam::Key(1), gtsam::Key(2), gtsam::Key(3), measuredMotion, gtsam::noiseModel::Unit::Create(6));
    const gtsam::Pose3 from(gtsam::Rot3::Yaw(1.0), gtsam::Point3(2, 3, 0));
    const gtsam::Pose3 to = from * gtsam::Pose3(measuredMotion.rotation(), 1.04 * measuredMotion.translation());
    gtsam::Matrix fromJacobian, toJacobian, scaleJacobian;

    const gtsam::Vector errorAtTrueScale = factor.evaluateError(from, to, 1.04, &fromJacobian, &toJacobian, &scaleJacobian);
    const gtsam::Vector errorAtUnitScale = factor.evaluateError(from, from * measuredMotion, 1.0, nullptr, nullptr, nullptr);
    const auto error = [&factor](const gtsam::Pose3 &x1, const gtsam::Pose3 &x2, const double &scale) {
        return gtsam::Vector6(factor.evaluateError(x1, x2, scale, nullptr, nullptr, nullptr));
    };
    const double scale = 0.97;
    factor.evaluateError(from, to, scale, &fromJacobian, &toJacobian, &scaleJacobian);

    const gtsam::Vector zero = gtsam::Vector::Zero(6);
    EXPECT_TRUE(gtsam::assert_equal(zero, errorAtTrueScale, 1e-9));
    EXPECT_TRUE(gtsam::assert_equal(zero, errorAtUnitScale, 1e-9));
    EXPECT_TRUE(gtsam::assert_equal(gtsam::numericalDerivative31<gtsam::Vector6, gtsam::Pose3, gtsam::Pose3, double>(error, from, to, scale), fromJacobian, 1e-6));
    EXPECT_TRUE(gtsam::assert_equal(gtsam::numericalDerivative32<gtsam::Vector6, gtsam::Pose3, gtsam::Pose3, double>(error, from, to, scale), toJacobian, 1e-6));
    EXPECT_TRUE(gtsam::assert_equal(gtsam::numericalDerivative33<gtsam::Vector6, gtsam::Pose3, gtsam::Pose3, double>(error, from, to, scale), scaleJacobian, 1e-6));
}

/**
 * Two tags seen together are known well relative to each other, even when each one's own position is uncertain (the whole map can still
 * shift). A rebuilt graph must keep that: under the carried-over prior alone, their relative position must stay about as certain as the
 * measurement between them, not become the sum of their own uncertainties.
 */
TEST(EstimatedQuantitiesTest, carryOverKeepsWhatIsKnownAboutTagsRelativeToEachOther) {
    LocalizerConfig config;
    config.tags[1].fieldToTag = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(5, 2, 1));
    config.tags[2].fieldToTag = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(5, 4, 1));
    config.tagEstimation = TagEstimationConfig::createLearnFull();
    EstimatedQuantities quantities(config);
    const gtsam::Key firstTagKey = gtsam::symbol_shorthand::T(1), secondTagKey = gtsam::symbol_shorthand::T(2);

    gtsam::ISAM2Params parameters;
    parameters.factorization = gtsam::ISAM2Params::QR;
    gtsam::ISAM2 smoother(parameters);
    gtsam::NonlinearFactorGraph factors;
    gtsam::Values values;
    gtsam::FixedLagSmoother::KeyTimestampMap timestamps;
    quantities.addTo(factors, values, timestamps, 0.0);
    // A precise measurement of the second tag relative to the first, as many frames seeing both would give.
    factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(firstTagKey, secondTagKey, config.tags[1].fieldToTag.between(config.tags[2].fieldToTag),
                                                               gtsam::noiseModel::Isotropic::Sigma(6, 0.001));
    smoother.update(factors, values);
    quantities.readEstimates(smoother);

    const EstimatedQuantities::CarryOver carryOver = quantities.createCarryOver(&smoother);
    const gtsam::Matrix information = carryOver.prior.factors.linearize(carryOver.prior.values)->hessian(gtsam::Ordering({firstTagKey, secondTagKey})).first;
    const gtsam::Matrix covariance = information.inverse();
    // The tags have no rotation, so tangent index 4 is the field y, along the line between them, which their yaws do not change: the
    // variance of y2 - y1. (Their x difference is uncertain through their yaws, since they are 2 m apart.)
    const auto calculateRelativeStandardDeviation = [](const gtsam::Matrix &jointCovariance) {
        return std::sqrt(jointCovariance(4, 4) + jointCovariance(10, 10) - 2 * jointCovariance(4, 10));
    };
    const double relativeStandardDeviation = calculateRelativeStandardDeviation(covariance);
    const double ownStandardDeviation = std::sqrt(covariance(4, 4));
    const gtsam::Matrix smootherCovariance = smoother.jointMarginalCovariance({firstTagKey, secondTagKey}).fullMatrix();

    EXPECT_LT(relativeStandardDeviation, 0.002);
    EXPECT_GT(ownStandardDeviation, 0.05);
    EXPECT_NEAR(calculateRelativeStandardDeviation(smootherCovariance), relativeStandardDeviation, 1e-6);
}

/**
 * A frame with only the robot pose uncertain is gated from H^T H and H^T r alone, through the Woodbury identity, whatever its number of
 * tags. It must give the chi-square, and so the decision, of r^T S^-1 r with the frame's whole S = H P H^T + sigma^2 I, also with a
 * pose covariance that is not positive definite, which is solved another way.
 */
TEST(LocalizerCoreTest, poseOnlyGateMatchesInnovationCovariance) {
    const gtsam::Pose3 fieldToRobot(gtsam::Rot3::Yaw(0.12), gtsam::Point3(2.0, 1.5, 0.0));
    const gtsam::Pose3 robotToCamera(gtsam::Rot3::Pitch(-0.15), gtsam::Point3(0.25, -0.1, 0.45));
    CameraModel::Intrinsics intrinsics;
    intrinsics << 900, 905, 640, 400, -0.05, 0.02, 0.001, -0.001, 0.005, 0.01, -0.002, 0.0;
    const double halfSize = 0.08255;
    const Eigen::Vector3d cornersInTagFrame[4] = {{0, -halfSize, -halfSize}, {0, halfSize, -halfSize}, {0, halfSize, halfSize}, {0, -halfSize, halfSize}};
    // A pose covariance with correlations between every pair of its coordinates, as the smoother's is.
    gtsam::Matrix6 covarianceRoot;
    covarianceRoot << 0.010, 0.002, -0.001, 0.003, 0.000, 0.001,
            0.000, 0.012, 0.002, -0.002, 0.001, 0.000,
            0.001, 0.000, 0.030, 0.004, -0.003, 0.002,
            0.002, -0.001, 0.000, 0.050, 0.010, 0.000,
            0.000, 0.003, 0.001, 0.000, 0.040, -0.002,
            0.001, 0.000, 0.002, 0.001, 0.000, 0.008;
    const gtsam::Matrix6 fullCovariance = covarianceRoot * covarianceRoot.transpose();
    // Without any uncertainty in the height, the roll and the pitch, as a reset on a flat floor may give: it has no Cholesky factor.
    gtsam::Matrix6 planarCovariance = fullCovariance;
    for (const int index : {0, 1, 5}) {
        planarCovariance.row(index).setZero();
        planarCovariance.col(index).setZero();
    }
    ASSERT_NE(Eigen::Success, Eigen::LLT<gtsam::Matrix6>(planarCovariance).info());
    const double pixelStandardDeviation = 1.2;

    int acceptedCount = 0, rejectedCount = 0;
    for (const gtsam::Matrix6 &poseCovariance : {fullCovariance, planarCovariance}) {
        for (const int tagCount : {1, 2, 5}) {
            const int pixelValueCount = tagCount * 8;
            Eigen::MatrixXd residualsByPose(pixelValueCount, 6);
            Eigen::VectorXd residualPattern(pixelValueCount);
            for (int tag = 0; tag < tagCount; tag++) {
                const gtsam::Pose3 fieldToTag(gtsam::Rot3::Yaw(3.14159265358979323846 + 0.1 * tag), gtsam::Point3(5.0 + 0.3 * tag, 1.8 - 0.4 * tag, 1.1));
                for (int corner = 0; corner < 4; corner++) {
                    ReprojectionFactor::Measurement measurement;
                    measurement.cornerInTagFrame = cornersInTagFrame[corner];
                    ReprojectionFactor::Jacobians jacobians;
                    ASSERT_TRUE(ReprojectionFactor::predictPixel(fieldToRobot, measurement, fieldToTag, robotToCamera, intrinsics, 0, &jacobians,
                                                                 ReprojectionFactor::JACOBIAN_ROBOT_POSE).has_value());
                    const int row = tag * 8 + corner * 2;
                    residualsByPose.block<2, 6>(row, 0) = jacobians.robotPose;
                    residualPattern(row) = std::sin(1.0 + row);
                    residualPattern(row + 1) = std::cos(2.0 + 3 * row);
                }
            }
            const double chiSquareThreshold = ChiSquare::calculateQuantile(0.999, pixelValueCount);
            for (const double pixels : {0.5, 2.0, 3.5, 4.5, 6.0, 40.0}) {
                const Eigen::VectorXd residuals = residualPattern * pixels;
                Eigen::MatrixXd innovationCovariance = residualsByPose * poseCovariance * residualsByPose.transpose();
                innovationCovariance.diagonal().array() += pixelStandardDeviation * pixelStandardDeviation;
                const double expectedChiSquare = residuals.dot(innovationCovariance.ldlt().solve(residuals));

                const double chiSquare = ChiSquare::calculateWoodburyStatistic<6>(
                        residualsByPose.transpose() * residualsByPose, residualsByPose.transpose() * residuals, residuals.squaredNorm(),
                        poseCovariance, pixelStandardDeviation);

                EXPECT_NEAR(expectedChiSquare, chiSquare, 1e-9 * expectedChiSquare) << tagCount << " tags, residuals of " << pixels << " pixels";
                EXPECT_EQ(expectedChiSquare <= chiSquareThreshold, chiSquare <= chiSquareThreshold)
                                    << tagCount << " tags, residuals of " << pixels << " pixels";
                (chiSquare <= chiSquareThreshold ? acceptedCount : rejectedCount)++;
            }
        }
    }
    EXPECT_GT(acceptedCount, 0);
    EXPECT_GT(rejectedCount, 0);
}

TEST(CameraModelProject2Test, matchesScalarProjectAndPreservesNaN) {
    CameraModel::Intrinsics intrinsics;
    intrinsics << 912.5, 908.2, 642.1, 398.7, -0.073, 0.031, 0.0014, -0.0009, 0.012, 0.025, -0.014, 0.004;
    const CameraModel model(intrinsics);

    const std::array<Eigen::Vector3d, 4> points = {
            Eigen::Vector3d(0.42, -0.31, 2.35),
            Eigen::Vector3d(-0.85, 0.54, 1.80),
            Eigen::Vector3d(0.01, 0.02, 4.50),
            Eigen::Vector3d(-1.10, -0.75, 1.40)
    };

    for (size_t i = 0; i < points.size(); i += 2) {
        CameraModel::PointJacobian refPt0, refPt1, simdPt0, simdPt1;
        CameraModel::IntrinsicsJacobian refIntr0, refIntr1, simdIntr0, simdIntr1;
        const Eigen::Vector2d refPix0 = model.project(points[i], &refPt0, &refIntr0);
        const Eigen::Vector2d refPix1 = model.project(points[i + 1], &refPt1, &refIntr1);

        Eigen::Vector2d simdPix0, simdPix1;
        model.project2(points[i], points[i + 1], simdPix0, simdPix1, &simdPt0, &simdPt1, &simdIntr0, &simdIntr1);

        EXPECT_TRUE(gtsam::assert_equal(refPix0, simdPix0, 1e-12));
        EXPECT_TRUE(gtsam::assert_equal(refPix1, simdPix1, 1e-12));
        EXPECT_TRUE(gtsam::assert_equal(refPt0, simdPt0, 1e-12));
        EXPECT_TRUE(gtsam::assert_equal(refPt1, simdPt1, 1e-12));
        EXPECT_TRUE(gtsam::assert_equal(refIntr0, simdIntr0, 1e-12));
        EXPECT_TRUE(gtsam::assert_equal(refIntr1, simdIntr1, 1e-12));
    }

    // Strict IEEE-754 NaN propagation check (never suppressed by -ffast-math).
    Eigen::Vector2d nanPix0, nanPix1;
    const Eigen::Vector3d nanPt(std::numeric_limits<double>::quiet_NaN(), 0.1, 2.0);
    model.project2(nanPt, points[0], nanPix0, nanPix1);
    EXPECT_TRUE(std::isnan(nanPix0.x()));
    EXPECT_TRUE(std::isfinite(nanPix1.x()) && std::isfinite(nanPix1.y()));
}

TEST(ChiSquareTest, woodburyStatisticPropagatesNaNAndClampsTinyNegativeRounding) {
    const Eigen::Matrix<double, 6, 6> pdCov = Eigen::Matrix<double, 6, 6>::Identity() * 0.01;
    Eigen::Matrix<double, 6, 6> planarCov = pdCov;
    planarCov(0, 0) = planarCov(1, 1) = planarCov(5, 5) = 0.0;
    const Eigen::Matrix<double, 6, 6> GtG = Eigen::Matrix<double, 6, 6>::Identity() * 100.0;
    const Eigen::Matrix<double, 6, 1> Gtr = Eigen::Matrix<double, 6, 1>::Ones();
    const double nan = std::numeric_limits<double>::quiet_NaN();

    for (const auto &cov : {pdCov, planarCov}) {
        EXPECT_TRUE(std::isnan(ChiSquare::calculateWoodburyStatistic<6>(GtG, Gtr, nan, cov, 1.0)));
        Eigen::Matrix<double, 6, 1> nanGtr = Gtr;
        nanGtr(2) = nan;
        EXPECT_TRUE(std::isnan(ChiSquare::calculateWoodburyStatistic<6>(GtG, nanGtr, 10.0, cov, 1.0)));
        // Tiny negative rounding from cancellation is clamped to 0.0.
        EXPECT_DOUBLE_EQ(0.0, ChiSquare::calculateWoodburyStatistic<6>(Eigen::Matrix<double, 6, 6>::Zero(),
                                                                       Eigen::Matrix<double, 6, 1>::Zero(), -1e-12, cov, 1.0));
    }
}

/**
 * Joint priors combine quantities whose variances span many orders of magnitude (e.g. a tightly held reference tag or camera time
 * offset at 1e-8 alongside camera focal-length intrinsics at 25.0). Jacobi-equilibrated direct Cholesky must recover Sigma^-1
 * accurately across the full scale range, including when fallback jitter is triggered on a slightly non-PD covariance.
 */
TEST(EstimatedQuantitiesTest, jointPriorPreservesMultiScaleVariancesWithAndWithoutJitter) {
    LocalizerConfig config;
    config.tags[1].fieldToTag = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(5, 2, 1));
    gtsamlocalizer::CameraConfig camera;
    camera.intrinsics << 910, 910, 640, 400, 0, 0, 0, 0, 0, 0, 0, 0;
    camera.intrinsicsMode = gtsamlocalizer::EstimationMode::ESTIMATED;
    camera.timeOffsetMode = gtsamlocalizer::EstimationMode::ESTIMATED;
    config.cameras[0] = camera;

    // 13 variables total: 12 intrinsics (variances up to 25.0) + 1 time offset (variance 1e-8).
    gtsam::Vector variances(13);
    variances << 25.0, 25.0, 16.0, 16.0, 1e-4, 1e-4, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4, 1e-4, 1e-8;
    gtsam::Matrix correlation = gtsam::Matrix::Identity(13, 13);
    correlation(0, 1) = correlation(1, 0) = 0.6;
    correlation(0, 12) = correlation(12, 0) = 0.35;
    correlation(2, 12) = correlation(12, 2) = -0.25;
    const gtsam::Vector stdDevs = variances.cwiseSqrt();
    const gtsam::Matrix wellConditionedCov = stdDevs.asDiagonal() * correlation * stdDevs.asDiagonal();

    const auto buildMap = [&](const gtsam::Matrix &cov) {
        gtsamlocalizer::MapState map;
        map.tags = config.tags;
        map.cameras[0] = {camera.robotToCamera, camera.intrinsics, camera.timeOffsetSeconds};
        map.estimatedQuantities = {{gtsamlocalizer::QuantityKind::CAMERA_INTRINSICS, 0},
                                   {gtsamlocalizer::QuantityKind::CAMERA_TIME_OFFSET, 0}};
        map.priorStandardDeviations = stdDevs;
        map.covariance = cov;
        return map;
    };

    // Case 1: Well-conditioned multi-scale PD covariance -> exact R^T R = Sigma^-1.
    {
        const EstimatedQuantities quantities(config, buildMap(wellConditionedCov));
        const gtsam::Matrix recoveredCov = quantities.createMapState(nullptr, 0.0).covariance;
        const gtsam::Matrix expectedInfo = wellConditionedCov.inverse();
        const EstimatedQuantities::CarryOver carry = quantities.createCarryOver(nullptr);
        const gtsam::Matrix actualInfo = carry.prior.factors.linearize(carry.prior.values)->hessian(gtsam::Ordering(quantities.getKeys())).first;

        EXPECT_NEAR(25.0, recoveredCov(0, 0), 1e-7);
        EXPECT_NEAR(1e-8, recoveredCov(12, 12), 1e-14);
        EXPECT_NEAR(wellConditionedCov(0, 12), recoveredCov(0, 12), 1e-10);
        EXPECT_LT((actualInfo - expectedInfo).norm(), 1e-8 * expectedInfo.norm());
    }

    // Case 2: Slightly non-PD covariance (correlation 1 + 1e-10 between focal lengths) forces fallback jitter.
    // Scale-invariant Jacobi jitter must keep the 1e-8 time-offset variance accurate instead of swamping it with jitter * 25.0.
    {
        gtsam::Matrix nearSingularCorr = correlation;
        nearSingularCorr(0, 1) = nearSingularCorr(1, 0) = 1.0 + 1e-10;
        nearSingularCorr(0, 12) = nearSingularCorr(12, 0) = 0.0;
        const gtsam::Matrix nearSingularCov = stdDevs.asDiagonal() * nearSingularCorr * stdDevs.asDiagonal();
        ASSERT_NE(Eigen::Success, Eigen::LLT<gtsam::Matrix>(nearSingularCov).info());

        const EstimatedQuantities quantities(config, buildMap(nearSingularCov));
        const gtsam::Matrix recoveredCov = quantities.createMapState(nullptr, 0.0).covariance;
        EXPECT_NEAR(1e-8, recoveredCov(12, 12), 1e-12);
        EXPECT_NEAR(25.0, recoveredCov(0, 0), 1e-4);
    }
}

namespace {
    gtsamlocalizer::TagObservation projectTag(const LocalizerConfig &config, const gtsam::Pose3 &fieldToRobot, int tagID,
                                              double corner0DeltaX = 0.0, double corner0DeltaY = 0.0) {
        const double halfSize = config.tags.at(tagID).sizeMeters / 2.0;
        const Eigen::Vector3d corners[4] = {{0, -halfSize, -halfSize}, {0, halfSize, -halfSize},
                                            {0, halfSize, halfSize}, {0, -halfSize, halfSize}};
        gtsamlocalizer::TagObservation obs;
        obs.tagID = tagID;
        for (int c = 0; c < 4; c++) {
            ReprojectionFactor::Measurement m;
            m.cornerInTagFrame = corners[c];
            const Eigen::Vector2d px = ReprojectionFactor::predictPixel(
                    fieldToRobot, m, config.tags.at(tagID).fieldToTag,
                    config.cameras.at(0).robotToCamera, config.cameras.at(0).intrinsics, 0).value();
            obs.cornersPixels[c * 2] = px.x() + (c == 0 ? corner0DeltaX : 0.0);
            obs.cornersPixels[c * 2 + 1] = px.y() + (c == 0 ? corner0DeltaY : 0.0);
        }
        return obs;
    }

    LocalizerConfig createMultiTagIsolationConfig(gtsamlocalizer::EstimationMode mountMode = gtsamlocalizer::EstimationMode::FIXED,
                                                  double captureTimeStdSeconds = 0.0) {
        LocalizerConfig config;
        constexpr double PI = 3.14159265358979323846;
        // Three tags facing the robot (-x direction, yaw = pi) at x = 6 m, spread across y.
        config.tags[1].fieldToTag = gtsam::Pose3(gtsam::Rot3::Yaw(PI), gtsam::Point3(6.0, 2.2, 1.0));
        config.tags[2].fieldToTag = gtsam::Pose3(gtsam::Rot3::Yaw(PI), gtsam::Point3(6.0, 3.0, 1.0));
        config.tags[3].fieldToTag = gtsam::Pose3(gtsam::Rot3::Yaw(PI), gtsam::Point3(6.0, 3.8, 1.0));
        // Tag 9 is behind the robot (at x = 0 m).
        config.tags[9].fieldToTag = gtsam::Pose3(gtsam::Rot3::Yaw(0.0), gtsam::Point3(0.0, 3.0, 1.0));
        gtsamlocalizer::CameraConfig camera;
        camera.robotToCamera = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.2, 0.0, 0.5));
        camera.intrinsics << 910, 910, 640, 400, 0, 0, 0, 0, 0, 0, 0, 0;
        camera.pixelStandardDeviation = 1.0;
        camera.captureTimeStandardDeviationSeconds = captureTimeStdSeconds;
        camera.mountMode = mountMode;
        camera.mountPriorStandardDeviations = {1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4};
        config.cameras[0] = camera;
        return config;
    }

    gtsamlocalizer::FrameReport runSingleFrameTest(const LocalizerConfig &config, const gtsam::Pose3 &resetPose,
                                                   const gtsamlocalizer::PoseStandardDeviations &resetStd,
                                                   const std::vector<gtsamlocalizer::TagObservation> &tags) {
        gtsamlocalizer::Localizer localizer(config);
        gtsamlocalizer::CycleBatch batch1;
        batch1.cycleID = 1;
        batch1.cycleTimeSeconds = 0.02;
        batch1.odometry.push_back(createStep(0.0, 0.02, gtsam::Pose3(), 1e-4));
        gtsamlocalizer::PoseReset reset;
        reset.timeSeconds = 0.0;
        reset.fieldToRobot = resetPose;
        reset.standardDeviations = resetStd;
        batch1.resets.push_back(reset);
        localizer.process(batch1);

        gtsamlocalizer::CycleBatch batch2;
        batch2.cycleID = 2;
        batch2.cycleTimeSeconds = 0.04;
        batch2.odometry.push_back(createStep(0.02, 0.04, gtsam::Pose3(), 1e-4));
        gtsamlocalizer::TagFrame frame;
        frame.cameraID = 0;
        frame.captureTimeSeconds = 0.03;
        frame.tags = tags;
        batch2.tagFrames.push_back(frame);
        const gtsamlocalizer::CycleResult result = localizer.process(batch2);
        EXPECT_FALSE(result.isFaulted) << result.faultMessage;
        EXPECT_EQ(1u, result.frameReports.size());
        return result.frameReports.empty() ? gtsamlocalizer::FrameReport() : result.frameReports.front();
    }
}

TEST(LocalizerCoreTest, perTagOutOfViewIsolationDropsOnlyBehindCameraTag) {
    const LocalizerConfig config = createMultiTagIsolationConfig();
    const gtsam::Pose3 robotPose(gtsam::Rot3(), gtsam::Point3(2.0, 3.0, 0.0));
    const gtsamlocalizer::PoseStandardDeviations tightStd{0.01, 0.01, 0.001, 0.001, 0.001, 0.01};

    const gtsamlocalizer::TagObservation cleanTag1 = projectTag(config, robotPose, 1);
    const gtsamlocalizer::TagObservation behindCameraTag9{9, {600, 380, 680, 380, 680, 300, 600, 300}};

    // Mixed frame: in-view tag 1 + behind-camera tag 9 -> drops tag 9, accepts tag 1.
    const gtsamlocalizer::FrameReport mixed = runSingleFrameTest(config, robotPose, tightStd, {behindCameraTag9, cleanTag1});
    EXPECT_EQ(gtsamlocalizer::FrameDecision::ACCEPTED, mixed.decision);
    EXPECT_EQ(std::vector<int>({1}), mixed.tagIDs);
    EXPECT_LT(mixed.rmsPixelError, 1e-3);

    // Only behind-camera tag 9 -> still REJECTED_OUT_OF_VIEW.
    const gtsamlocalizer::FrameReport onlyOutOfView = runSingleFrameTest(config, robotPose, tightStd, {behindCameraTag9});
    EXPECT_EQ(gtsamlocalizer::FrameDecision::REJECTED_OUT_OF_VIEW, onlyOutOfView.decision);
}

TEST(LocalizerCoreTest, perTagChiSquareIsolationWorksForWoodbury6Woodbury7AndDensePaths) {
    const gtsam::Pose3 robotPose(gtsam::Rot3(), gtsam::Point3(2.0, 3.0, 0.0));
    const gtsamlocalizer::PoseStandardDeviations tightStd{0.01, 0.01, 0.001, 0.001, 0.001, 0.01};

    struct ModeCase {
        const char *name;
        gtsamlocalizer::EstimationMode mountMode;
        double captureTimeStd;
    };
    for (const ModeCase &mc : {ModeCase{"Woodbury6", gtsamlocalizer::EstimationMode::FIXED, 0.0},
                               ModeCase{"Woodbury7", gtsamlocalizer::EstimationMode::FIXED, 0.005},
                               ModeCase{"Dense", gtsamlocalizer::EstimationMode::ESTIMATED, 0.0}}) {
        const LocalizerConfig config = createMultiTagIsolationConfig(mc.mountMode, mc.captureTimeStd);
        const gtsamlocalizer::TagObservation clean1 = projectTag(config, robotPose, 1);
        const gtsamlocalizer::TagObservation clean2 = projectTag(config, robotPose, 2);
        const gtsamlocalizer::TagObservation bad3 = projectTag(config, robotPose, 3, 45.0, -30.0);

        // 3 tags with 1 corrupted -> isolates {1, 2}.
        const gtsamlocalizer::FrameReport threeTags = runSingleFrameTest(config, robotPose, tightStd, {clean1, bad3, clean2});
        EXPECT_EQ(gtsamlocalizer::FrameDecision::ACCEPTED, threeTags.decision) << mc.name;
        EXPECT_EQ(std::vector<int>({1, 2}), threeTags.tagIDs) << mc.name;
        EXPECT_LT(threeTags.rmsPixelError, 1e-3) << mc.name;
        EXPECT_NEAR(ChiSquare::calculateQuantile(config.frameGateProbability, 16), threeTags.chiSquareThreshold, 1e-9) << mc.name;

        // 2 tags with 1 corrupted -> isolates {1}.
        const gtsamlocalizer::FrameReport twoTags = runSingleFrameTest(config, robotPose, tightStd, {clean1, bad3});
        EXPECT_EQ(gtsamlocalizer::FrameDecision::ACCEPTED, twoTags.decision) << mc.name;
        EXPECT_EQ(std::vector<int>({1}), twoTags.tagIDs) << mc.name;
        EXPECT_LT(twoTags.rmsPixelError, 1e-3) << mc.name;
        EXPECT_NEAR(ChiSquare::calculateQuantile(config.frameGateProbability, 8), twoTags.chiSquareThreshold, 1e-9) << mc.name;

        // Both tags corrupted -> REJECTED_CHI_SQUARE.
        const gtsamlocalizer::TagObservation bad1 = projectTag(config, robotPose, 1, 45.0, -30.0);
        const gtsamlocalizer::FrameReport allBad = runSingleFrameTest(config, robotPose, tightStd, {bad1, bad3});
        EXPECT_EQ(gtsamlocalizer::FrameDecision::REJECTED_CHI_SQUARE, allBad.decision) << mc.name;
    }
}

/**
 * When pose uncertainty is large (e.g. right after an uncertain reset) and two tags mutually contradict each other, EACH tag
 * individually fits the uncertain pose. Per-tag isolation must NOT arbitrarily pick one over the other: the ambiguity guard
 * must reject the entire frame on both the Woodbury and dense paths.
 */
TEST(LocalizerCoreTest, ambiguityGuardRejectsMutuallyContradictoryTagsUnderUncertainPose) {
    const gtsam::Pose3 poseA(gtsam::Rot3(), gtsam::Point3(2.0, 2.85, 0.0));
    const gtsam::Pose3 poseB(gtsam::Rot3(), gtsam::Point3(2.0, 3.15, 0.0));
    const gtsam::Pose3 midpointPose(gtsam::Rot3(), gtsam::Point3(2.0, 3.0, 0.0));
    const gtsamlocalizer::PoseStandardDeviations uncertainStd{0.7, 0.7, 0.001, 0.001, 0.001, 0.3};

    for (const auto mountMode : {gtsamlocalizer::EstimationMode::FIXED, gtsamlocalizer::EstimationMode::ESTIMATED}) {
        const LocalizerConfig config = createMultiTagIsolationConfig(mountMode, 0.0);
        // Tag 1 was observed from poseA, tag 3 was observed from poseB (30 cm apart -> mutually contradictory!).
        const gtsamlocalizer::TagObservation tag1FromA = projectTag(config, poseA, 1);
        const gtsamlocalizer::TagObservation tag3FromB = projectTag(config, poseB, 3);

        // Premise: each tag alone passes the gate under the uncertain midpoint pose.
        ASSERT_EQ(gtsamlocalizer::FrameDecision::ACCEPTED,
                  runSingleFrameTest(config, midpointPose, uncertainStd, {tag1FromA}).decision);
        ASSERT_EQ(gtsamlocalizer::FrameDecision::ACCEPTED,
                  runSingleFrameTest(config, midpointPose, uncertainStd, {tag3FromB}).decision);

        // Together: mutually contradictory -> MUST be rejected, never arbitrarily accepting one tag.
        const gtsamlocalizer::FrameReport ambiguous = runSingleFrameTest(config, midpointPose, uncertainStd, {tag1FromA, tag3FromB});
        EXPECT_EQ(gtsamlocalizer::FrameDecision::REJECTED_CHI_SQUARE, ambiguous.decision);
    }
}
