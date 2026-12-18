#include "frcgtsamlocalizer/ChiSquare.h"
#include "frcgtsamlocalizer/OdometryChain.h"
#include "frcgtsamlocalizer/PlanarFactor.h"

#include <gtsam/base/numericalDerivative.h>
#include <gtest/gtest.h>

using frcgtsamlocalizer::ChiSquare;
using frcgtsamlocalizer::OdometryChain;
using frcgtsamlocalizer::OdometryStep;
using frcgtsamlocalizer::PlanarFactor;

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
