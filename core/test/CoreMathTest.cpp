#include "frcgtsamlocalizer/ChiSquare.h"
#include "frcgtsamlocalizer/EstimatedQuantities.h"
#include "frcgtsamlocalizer/FieldPlanarPriorFactor.h"
#include "frcgtsamlocalizer/OdometryChain.h"
#include "frcgtsamlocalizer/PlanarFactor.h"
#include "frcgtsamlocalizer/ScaledOdometryFactor.h"

#include <gtsam/base/numericalDerivative.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtest/gtest.h>

#include <cmath>

using frcgtsamlocalizer::ChiSquare;
using frcgtsamlocalizer::EstimatedQuantities;
using frcgtsamlocalizer::FieldPlanarPriorFactor;
using frcgtsamlocalizer::LocalizerConfig;
using frcgtsamlocalizer::OdometryChain;
using frcgtsamlocalizer::OdometryStep;
using frcgtsamlocalizer::PlanarFactor;
using frcgtsamlocalizer::ScaledOdometryFactor;
using frcgtsamlocalizer::TagEstimationConfig;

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
    gtsam::IncrementalFixedLagSmoother smoother(2.0, parameters);
    gtsam::NonlinearFactorGraph factors;
    gtsam::Values values;
    gtsam::FixedLagSmoother::KeyTimestampMap timestamps;
    quantities.addTo(factors, values, timestamps, 0.0);
    // A precise measurement of the second tag relative to the first, as many frames seeing both would give.
    factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(firstTagKey, secondTagKey, config.tags[1].fieldToTag.between(config.tags[2].fieldToTag),
                                                               gtsam::noiseModel::Isotropic::Sigma(6, 0.001));
    smoother.update(factors, values, timestamps);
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
    const gtsam::Matrix smootherCovariance = smoother.getISAM2().jointMarginalCovariance({firstTagKey, secondTagKey}).fullMatrix();

    EXPECT_LT(relativeStandardDeviation, 0.002);
    EXPECT_GT(ownStandardDeviation, 0.05);
    EXPECT_NEAR(calculateRelativeStandardDeviation(smootherCovariance), relativeStandardDeviation, 1e-6);
}
