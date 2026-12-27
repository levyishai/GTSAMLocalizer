#include "gtsamlocalizer/BatchedReprojectionFactor.h"
#include "gtsamlocalizer/BayesTreeCovariance.h"
#include "gtsamlocalizer/ChiSquare.h"
#include "gtsamlocalizer/EstimatedQuantities.h"
#include "gtsamlocalizer/FieldPlanarPriorFactor.h"
#include "gtsamlocalizer/LocalizerCore.h"
#include "gtsamlocalizer/OdometryChain.h"
#include "gtsamlocalizer/PlanarFactor.h"
#include "gtsamlocalizer/ScaledOdometryFactor.h"

#include <gtsam/base/numericalDerivative.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/nonlinear/LinearContainerFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

using gtsamlocalizer::BatchedReprojectionFactor;
using gtsamlocalizer::CameraModel;
using gtsamlocalizer::ChiSquare;
using gtsamlocalizer::EstimatedQuantities;
using gtsamlocalizer::FactorSlot;
using gtsamlocalizer::FieldPlanarPriorFactor;
using gtsamlocalizer::LocalizerConfig;
using gtsamlocalizer::OdometryChain;
using gtsamlocalizer::OdometryStep;
using gtsamlocalizer::PlanarFactor;
using gtsamlocalizer::ReprojectionFactor;
using gtsamlocalizer::ScaledOdometryFactor;
using gtsamlocalizer::TagEstimationConfig;
namespace BayesTreeCovariance = gtsamlocalizer::BayesTreeCovariance;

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

TEST(BayesTreeCovarianceTest, matchesISAM2MarginalAndJointCovariance) {
    using gtsam::symbol_shorthand::T;
    using gtsam::symbol_shorthand::X;

    gtsam::ISAM2Params params;
    params.factorization = gtsam::ISAM2Params::QR;
    gtsam::ISAM2 isam(params);

    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    const auto priorNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.05, 0.05, 0.1, 0.2, 0.2, 0.05).finished());
    const auto odomNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.005, 0.005, 0.01, 0.02, 0.02, 0.005).finished());
    const auto measNoise = gtsam::noiseModel::Isotropic::Sigma(6, 0.03);

    for (uint64_t i = 0; i < 6; i++) {
        values.insert(X(i), gtsam::Pose3(gtsam::Rot3::Yaw(0.1 * static_cast<double>(i)), gtsam::Point3(static_cast<double>(i), 0.5, 0)));
        if (i == 0)
            graph.addPrior(X(0), values.at<gtsam::Pose3>(X(0)), priorNoise);
        else
            graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(i - 1), X(i), gtsam::Pose3(gtsam::Rot3::Yaw(0.1), gtsam::Point3(1, 0, 0)), odomNoise);
    }
    for (uint64_t t = 1; t <= 3; t++) {
        values.insert(T(t), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2.0 * static_cast<double>(t), 2.0, 1.0)));
        graph.addPrior(T(t), values.at<gtsam::Pose3>(T(t)), priorNoise);
    }
    // Couple poses and tags (T(3) intentionally left unobserved to test disconnected root fast path).
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(1), T(1), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1, 1.5, 1)), measNoise);
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(3), T(1), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(-1, 1.5, 1)), measNoise);
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(3), T(2), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(1, 1.5, 1)), measNoise);
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(5), T(2), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(-1, 1.5, 1)), measNoise);

    isam.update(graph, values);

    for (const gtsam::Key key : {X(0), X(3), X(5), T(1), T(2), T(3)}) {
        const gtsam::Matrix expected = isam.marginalCovariance(key);
        const std::optional<gtsam::Matrix> actual = BayesTreeCovariance::calculateSingleKeyCovariance(isam, key);
        ASSERT_TRUE(actual.has_value());
        EXPECT_TRUE(gtsam::assert_equal(expected, *actual, 1e-10));
    }

    const gtsam::KeyVector queryKeys = {T(1), T(2), T(3), X(5)};
    const gtsam::Matrix expectedJoint = isam.jointMarginalCovariance(queryKeys).fullMatrix();
    const std::optional<gtsam::Matrix> actualJoint = BayesTreeCovariance::calculateJointCovariance(isam, queryKeys);
    ASSERT_TRUE(actualJoint.has_value());
    EXPECT_TRUE(gtsam::assert_equal(expectedJoint, *actualJoint, 1e-10));

    std::map<gtsam::Key, gtsam::Matrix> actualDiags;
    ASSERT_TRUE(BayesTreeCovariance::calculateMarginalCovariances(isam, queryKeys, actualDiags));
    for (const gtsam::Key key : queryKeys) {
        EXPECT_TRUE(gtsam::assert_equal(isam.marginalCovariance(key), actualDiags.at(key), 1e-10));
    }

    // Mixed-dimension keys (6-DOF Pose3 + 12-DOF Intrinsics + 1-DOF scalar) and disconnected subgraph.
    using gtsam::symbol_shorthand::D;
    using gtsam::symbol_shorthand::K;
    gtsam::NonlinearFactorGraph extraGraph;
    gtsam::Values extraValues;
    CameraModel::Intrinsics kVal = CameraModel::Intrinsics::Constant(1.0);
    extraValues.insert(K(0), kVal);
    extraValues.insert(D(0), 0.005);
    extraGraph.addPrior(K(0), kVal, gtsam::noiseModel::Isotropic::Sigma(CameraModel::INTRINSICS_DIMENSION, 0.5));
    extraGraph.addPrior(D(0), 0.005, gtsam::noiseModel::Isotropic::Sigma(1, 0.01));
    isam.update(extraGraph, extraValues);

    const gtsam::KeyVector mixedKeys = {T(1), T(2), T(3), K(0), D(0), X(5)};
    const gtsam::Matrix expectedMixedJoint = isam.jointMarginalCovariance(mixedKeys).fullMatrix();
    const std::optional<gtsam::Matrix> actualMixedJoint = BayesTreeCovariance::calculateJointCovariance(isam, mixedKeys);
    ASSERT_TRUE(actualMixedJoint.has_value());
    EXPECT_TRUE(gtsam::assert_equal(expectedMixedJoint, *actualMixedJoint, 1e-10));

    std::map<gtsam::Key, gtsam::Matrix> actualMixedDiags;
    ASSERT_TRUE(BayesTreeCovariance::calculateMarginalCovariances(isam, mixedKeys, actualMixedDiags));
    for (const gtsam::Key key : mixedKeys) {
        EXPECT_TRUE(gtsam::assert_equal(isam.marginalCovariance(key), actualMixedDiags.at(key), 1e-10));
    }
}

/**
 * A root clique whose only variable is queried, with a child that holds another queried variable and depends on the root's alone: the
 * child passes its part of the solve up to the root, and the root must add it to its own. Elimination never leaves such a root, since
 * it merges that child into it, but removing a variable from a root clique does, as the smoother does with every pose that expires.
 */
TEST(BayesTreeCovarianceTest, addsWhatAChildPassesUpToARootOfOneVariable) {
    using gtsam::symbol_shorthand::T;
    using gtsam::symbol_shorthand::X;

    gtsam::ISAM2Params params;
    params.factorization = gtsam::ISAM2Params::QR;
    gtsam::ISAM2 isam(params);

    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    const auto priorNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.05, 0.05, 0.1, 0.2, 0.2, 0.05).finished());
    const auto measNoise = gtsam::noiseModel::Isotropic::Sigma(6, 0.03);
    values.insert(T(0), gtsam::Pose3(gtsam::Rot3::Yaw(0.3), gtsam::Point3(4, 2, 1)));
    graph.addPrior(T(0), values.at<gtsam::Pose3>(T(0)), priorNoise);
    for (uint64_t i = 0; i < 2; i++) {
        values.insert(X(i), gtsam::Pose3(gtsam::Rot3::Yaw(0.1 * static_cast<double>(i)), gtsam::Point3(static_cast<double>(i), 0.5, 0)));
        graph.addPrior(X(i), values.at<gtsam::Pose3>(X(i)), priorNoise);
        graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(i), T(0), values.at<gtsam::Pose3>(X(i)).between(values.at<gtsam::Pose3>(T(0))),
                                                                 measNoise);
    }
    gtsam::FastMap<gtsam::Key, int> groups;
    groups[X(0)] = 0;
    groups[X(1)] = 0;
    groups[T(0)] = 1;
    isam.update(graph, values, gtsam::FactorIndices{}, groups);

    // The root holds the tag and, before it, the pose that elimination merged into it. Without that pose, the tag is alone.
    ASSERT_EQ(1u, isam.roots().size());
    ASSERT_EQ(2u, isam.roots().front()->conditional()->nrFrontals());
    const gtsam::Key mergedPose = isam.roots().front()->conditional()->front();
    ASSERT_NE(T(0), mergedPose);
    const gtsam::Key childPose = mergedPose == X(0) ? X(1) : X(0);
    isam.marginalizeLeaves(gtsam::FastList<gtsam::Key>{mergedPose});

    const gtsam::ISAM2::sharedClique root = isam.roots().front();
    ASSERT_EQ(1u, root->conditional()->nrFrontals());
    ASSERT_EQ(T(0), root->conditional()->front());
    ASSERT_EQ(1u, root->children.size());
    ASSERT_EQ(childPose, root->children.front()->conditional()->front());
    ASSERT_EQ(1u, root->children.front()->conditional()->nrParents());

    for (const gtsam::KeyVector &queryKeys : {gtsam::KeyVector{T(0), childPose}, gtsam::KeyVector{childPose, T(0)}}) {
        const std::optional<gtsam::Matrix> actualJoint = BayesTreeCovariance::calculateJointCovariance(isam, queryKeys);
        ASSERT_TRUE(actualJoint.has_value());
        EXPECT_TRUE(gtsam::assert_equal(isam.jointMarginalCovariance(queryKeys).fullMatrix(), *actualJoint, 1e-10));

        std::map<gtsam::Key, gtsam::Matrix> actualDiags;
        ASSERT_TRUE(BayesTreeCovariance::calculateMarginalCovariances(isam, queryKeys, actualDiags));
        for (const gtsam::Key key : queryKeys) {
            EXPECT_TRUE(gtsam::assert_equal(isam.marginalCovariance(key), actualDiags.at(key), 1e-10));
            const std::optional<gtsam::Matrix> actualSingle = BayesTreeCovariance::calculateSingleKeyCovariance(isam, key);
            ASSERT_TRUE(actualSingle.has_value());
            EXPECT_TRUE(gtsam::assert_equal(isam.marginalCovariance(key), *actualSingle, 1e-10));
        }
    }
}

TEST(BatchedReprojectionFactorTest, matchesIndividualReprojectionFactors) {
    using gtsam::symbol_shorthand::C;
    using gtsam::symbol_shorthand::T;
    using gtsam::symbol_shorthand::X;

    const gtsam::Pose3 fieldToRobot(gtsam::Rot3::Yaw(0.12), gtsam::Point3(2.0, 1.5, 0.0));
    const gtsam::Pose3 fieldToTag(gtsam::Rot3::Yaw(3.14159265358979323846), gtsam::Point3(5.0, 1.8, 1.1));
    const gtsam::Pose3 robotToCamera(gtsam::Rot3::Pitch(-0.15), gtsam::Point3(0.25, -0.1, 0.45));
    const gtsam::Pose3 keyToCapture(gtsam::Rot3::Yaw(0.01), gtsam::Point3(0.03, -0.01, 0.0));
    const gtsam::Vector6 velocity = (gtsam::Vector6() << 0, 0, 0.3, 1.2, -0.2, 0).finished();
    CameraModel::Intrinsics intrinsics;
    intrinsics << 900, 905, 640, 400, -0.05, 0.02, 0.001, -0.001, 0.005, 0.01, -0.002, 0.0;
    const double maxRadius = CameraModel::calculateMaximumNormalizedRadius(intrinsics);
    const double sigma = 1.2;
    const double huberK = 1.345;
    const double halfSize = 0.08255;
    const std::array<Eigen::Vector3d, 4> cornersTag = {
            Eigen::Vector3d(0, -halfSize, -halfSize),
            Eigen::Vector3d(0, halfSize, -halfSize),
            Eigen::Vector3d(0, halfSize, halfSize),
            Eigen::Vector3d(0, -halfSize, halfSize)
    };

    // Perturb corner 2 by 25 px so Huber robust weighting is exercised on one corner while the others stay quadratic.
    std::array<Eigen::Vector2d, 4> observedPixels;
    for (int c = 0; c < 4; c++) {
        ReprojectionFactor::Measurement m;
        m.cornerInTagFrame = cornersTag[c];
        m.keyToCapture = keyToCapture;
        m.captureVelocity = velocity;
        m.maximumNormalizedRadius = maxRadius;
        const auto pred = ReprojectionFactor::predictPixel(fieldToRobot, m, fieldToTag, robotToCamera, intrinsics, 0.004);
        ASSERT_TRUE(pred.has_value());
        observedPixels[c] = *pred + Eigen::Vector2d(c == 2 ? 25.0 : 0.4, c == 2 ? -12.0 : -0.3);
    }

    const auto cornerNoise = gtsam::noiseModel::Robust::Create(
            gtsam::noiseModel::mEstimator::Huber::Create(huberK),
            gtsam::noiseModel::Isotropic::Sigma(2, sigma));

    // Case 1: Fixed tag/mount/intrinsics/time (overdetermined 8x6 -> QR compressed 6x6).
    {
        gtsam::Values vals;
        vals.insert(X(0), fieldToRobot);
        gtsam::NonlinearFactorGraph refGraph;
        std::vector<BatchedReprojectionFactor::Corner> batchedCorners;
        for (int c = 0; c < 4; c++) {
            ReprojectionFactor::Measurement m;
            m.pixel = observedPixels[c];
            m.cornerInTagFrame = cornersTag[c];
            m.keyToCapture = keyToCapture;
            m.captureVelocity = velocity;
            m.maximumNormalizedRadius = maxRadius;
            refGraph.emplace_shared<ReprojectionFactor>(
                    X(0), m, FactorSlot<gtsam::Pose3>::constant(fieldToTag), FactorSlot<gtsam::Pose3>::constant(robotToCamera),
                    FactorSlot<CameraModel::Intrinsics>::constant(intrinsics), FactorSlot<double>::constant(0.004), cornerNoise);
            batchedCorners.push_back({fieldToTag.transformFrom(cornersTag[c]), observedPixels[c]});
        }
        BatchedReprojectionFactor batched(
                X(0), keyToCapture, velocity, maxRadius, sigma, huberK,
                FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()), FactorSlot<gtsam::Pose3>::constant(robotToCamera),
                FactorSlot<CameraModel::Intrinsics>::constant(intrinsics), FactorSlot<double>::constant(0.004), batchedCorners);

        EXPECT_NEAR(refGraph.error(vals), batched.error(vals), 1e-10);
        const auto [refH, refG] = refGraph.linearize(vals)->hessian(gtsam::Ordering({X(0)}));
        gtsam::GaussianFactorGraph bGraph;
        bGraph.push_back(batched.linearize(vals));
        const auto [batH, batG] = bGraph.hessian(gtsam::Ordering({X(0)}));
        EXPECT_TRUE(gtsam::assert_equal(refH, batH, 1e-8));
        EXPECT_TRUE(gtsam::assert_equal(refG, batG, 1e-8));
    }

    // Case 2: Variable tag + variable mount (8x18 underdetermined).
    {
        gtsam::Values vals;
        vals.insert(X(0), fieldToRobot);
        vals.insert(T(1), fieldToTag);
        vals.insert(C(0), robotToCamera);
        gtsam::NonlinearFactorGraph refGraph;
        std::vector<BatchedReprojectionFactor::Corner> batchedCorners;
        for (int c = 0; c < 4; c++) {
            ReprojectionFactor::Measurement m;
            m.pixel = observedPixels[c];
            m.cornerInTagFrame = cornersTag[c];
            m.keyToCapture = keyToCapture;
            m.captureVelocity = velocity;
            m.maximumNormalizedRadius = maxRadius;
            refGraph.emplace_shared<ReprojectionFactor>(
                    X(0), m, FactorSlot<gtsam::Pose3>::variable(T(1)), FactorSlot<gtsam::Pose3>::variable(C(0)),
                    FactorSlot<CameraModel::Intrinsics>::constant(intrinsics), FactorSlot<double>::constant(0.004), cornerNoise);
            batchedCorners.push_back({cornersTag[c], observedPixels[c]});
        }
        BatchedReprojectionFactor batched(
                X(0), keyToCapture, velocity, maxRadius, sigma, huberK,
                FactorSlot<gtsam::Pose3>::variable(T(1)), FactorSlot<gtsam::Pose3>::variable(C(0)),
                FactorSlot<CameraModel::Intrinsics>::constant(intrinsics), FactorSlot<double>::constant(0.004), batchedCorners);

        EXPECT_NEAR(refGraph.error(vals), batched.error(vals), 1e-10);
        const gtsam::Ordering ord({X(0), T(1), C(0)});
        const auto [refH, refG] = refGraph.linearize(vals)->hessian(ord);
        gtsam::GaussianFactorGraph bGraph;
        bGraph.push_back(batched.linearize(vals));
        const auto [batH, batG] = bGraph.hessian(ord);
        EXPECT_TRUE(gtsam::assert_equal(refH, batH, 1e-8));
        EXPECT_TRUE(gtsam::assert_equal(refG, batG, 1e-8));
    }

    // Case 3: All 5 slots variable (pose, tag, mount, intrinsics, time offset) + out-of-view corner.
    {
        using gtsam::symbol_shorthand::D;
        using gtsam::symbol_shorthand::K;
        gtsam::Values vals;
        vals.insert(X(0), fieldToRobot);
        vals.insert(T(1), fieldToTag);
        vals.insert(C(0), robotToCamera);
        vals.insert(K(0), intrinsics);
        vals.insert(D(0), 0.004);
        gtsam::NonlinearFactorGraph refGraph;
        std::vector<BatchedReprojectionFactor::Corner> batchedCorners;
        for (int c = 0; c < 4; c++) {
            ReprojectionFactor::Measurement m;
            m.pixel = observedPixels[c];
            m.cornerInTagFrame = cornersTag[c];
            m.keyToCapture = keyToCapture;
            m.captureVelocity = velocity;
            m.maximumNormalizedRadius = maxRadius;
            refGraph.emplace_shared<ReprojectionFactor>(
                    X(0), m, FactorSlot<gtsam::Pose3>::variable(T(1)), FactorSlot<gtsam::Pose3>::variable(C(0)),
                    FactorSlot<CameraModel::Intrinsics>::variable(K(0)), FactorSlot<double>::variable(D(0)), cornerNoise);
            batchedCorners.push_back({cornersTag[c], observedPixels[c]});
        }
        BatchedReprojectionFactor batched(
                X(0), keyToCapture, velocity, maxRadius, sigma, huberK,
                FactorSlot<gtsam::Pose3>::variable(T(1)), FactorSlot<gtsam::Pose3>::variable(C(0)),
                FactorSlot<CameraModel::Intrinsics>::variable(K(0)), FactorSlot<double>::variable(D(0)), batchedCorners);

        EXPECT_NEAR(refGraph.error(vals), batched.error(vals), 1e-10);
        const gtsam::Ordering ord({X(0), T(1), C(0), K(0), D(0)});
        const auto [refH, refG] = refGraph.linearize(vals)->hessian(ord);
        gtsam::GaussianFactorGraph bGraph;
        bGraph.push_back(batched.linearize(vals));
        const auto [batH, batG] = bGraph.hessian(ord);
        EXPECT_TRUE(gtsam::assert_equal(refH, batH, 1e-8));
        EXPECT_TRUE(gtsam::assert_equal(refG, batG, 1e-8));
    }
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
