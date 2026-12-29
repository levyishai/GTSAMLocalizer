#include "gtsamlocalizer/BatchedReprojectionFactor.h"
#include "gtsamlocalizer/BayesTreeCovariance.h"
#include "gtsamlocalizer/PlanarFactor.h"
#include "gtsamlocalizer/ReprojectionFactor.h"

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <vector>

using gtsamlocalizer::BatchedReprojectionFactor;
using gtsamlocalizer::CameraModel;
using gtsamlocalizer::FactorSlot;
using gtsamlocalizer::PlanarFactor;
using gtsamlocalizer::ReprojectionFactor;
namespace BayesTreeCovariance = gtsamlocalizer::BayesTreeCovariance;
using gtsam::symbol_shorthand::L;
using gtsam::symbol_shorthand::X;

namespace {
    constexpr double PI = 3.14159265358979323846;

    /**
     * @return GTSAM's joint covariance of the keys, with the blocks in the keys' given order
     */
    gtsam::Matrix calculateJointCovarianceWithGTSAM(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys) {
        const gtsam::JointMarginal jointMarginal = isam.jointMarginalCovariance(keys);
        std::vector<Eigen::Index> offsets;
        Eigen::Index dimension = 0;
        for (const gtsam::Key key : keys) {
            offsets.push_back(dimension);
            dimension += static_cast<Eigen::Index>(isam.getLinearizationPoint().at(key).dim());
        }
        offsets.push_back(dimension);

        gtsam::Matrix covariance(dimension, dimension);
        for (size_t row = 0; row < keys.size(); row++)
            for (size_t column = 0; column < keys.size(); column++)
                covariance.block(offsets[row], offsets[column], offsets[row + 1] - offsets[row], offsets[column + 1] - offsets[column]) =
                        jointMarginal(keys[row], keys[column]);
        return covariance;
    }

    /**
     * Checks all three covariance functions against GTSAM's own, for the keys in the given order. The entries are compared relative to
     * the largest one, since the variances of a pose seen through a camera are far below those of a tag that was never seen.
     */
    void expectSameCovariancesAsGTSAM(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys) {
        const gtsam::Matrix expectedJoint = calculateJointCovarianceWithGTSAM(isam, keys);
        const std::optional<gtsam::Matrix> joint = BayesTreeCovariance::detail::calculateJointCovariance(isam, keys);
        ASSERT_TRUE(joint.has_value());
        EXPECT_TRUE(gtsam::assert_equal(expectedJoint, joint.value(), 1e-9 * expectedJoint.cwiseAbs().maxCoeff()));

        std::map<gtsam::Key, gtsam::Matrix> marginals;
        ASSERT_TRUE(BayesTreeCovariance::detail::calculateMarginalCovariances(isam, keys, marginals));
        ASSERT_EQ(keys.size(), marginals.size());
        for (const gtsam::Key key : keys) {
            const gtsam::Matrix expected = isam.marginalCovariance(key);
            const double tolerance = 1e-9 * expected.cwiseAbs().maxCoeff();
            const std::optional<gtsam::Matrix> single = BayesTreeCovariance::detail::calculateSingleKeyCovariance(isam, key);
            ASSERT_TRUE(single.has_value());
            EXPECT_TRUE(gtsam::assert_equal(expected, single.value(), tolerance));
            EXPECT_TRUE(gtsam::assert_equal(expected, marginals.at(key), tolerance));
        }
    }
}

/**
 * Elimination never leaves a root clique of one key with a child: it merges the first child into it. Marginalizing that child's key
 * out of the root does, and a fixed-lag smoother does that all the time. The root then looks like a key that shares nothing with any
 * other, but the child's key depends on it.
 */
TEST(BayesTreeCovarianceTest, rootOfOneKeyWithChildHoldingAnotherQueriedKey) {
    gtsam::ISAM2Params parameters;
    parameters.factorization = gtsam::ISAM2Params::QR;
    gtsam::ISAM2 isam(parameters);

    const auto priorNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.05, 0.05, 0.1, 0.2, 0.2, 0.05).finished());
    const auto betweenNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.02, 0.03, 0.01, 0.04, 0.03, 0.05).finished());
    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    values.insert(X(0), gtsam::Pose3(gtsam::Rot3::Yaw(0.2), gtsam::Point3(1, 0.5, 0)));
    graph.addPrior(X(0), values.at<gtsam::Pose3>(X(0)), priorNoise);
    for (const uint64_t leaf : {1, 2}) {
        const gtsam::Pose3 centerToLeaf(gtsam::Rot3::Ypr(0.3 * static_cast<double>(leaf), 0.1, -0.2), gtsam::Point3(1, static_cast<double>(leaf), 0.5));
        values.insert(L(leaf), values.at<gtsam::Pose3>(X(0)) * centerToLeaf);
        graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(0), L(leaf), centerToLeaf, betweenNoise);
    }
    // The center is eliminated last, so it is the root, and each leaf is its child.
    gtsam::ISAM2UpdateParams updateParameters;
    gtsam::FastMap<gtsam::Key, int> eliminationGroups;
    eliminationGroups[L(1)] = 0;
    eliminationGroups[L(2)] = 0;
    eliminationGroups[X(0)] = 1;
    updateParameters.constrainedKeys = eliminationGroups;
    isam.update(graph, values, updateParameters);

    ASSERT_EQ(1u, isam.roots().size());
    ASSERT_EQ(2u, isam.roots().front()->conditional()->nrFrontals());
    const gtsam::Key mergedLeaf = isam.roots().front()->conditional()->front();
    ASSERT_NE(X(0), mergedLeaf);
    const gtsam::Key childLeaf = mergedLeaf == L(1) ? L(2) : L(1);
    gtsam::FastList<gtsam::Key> leafKeys;
    leafKeys.push_back(mergedLeaf);
    isam.marginalizeLeaves(leafKeys);

    const auto root = isam.roots().front();
    ASSERT_EQ(1u, root->conditional()->nrFrontals());
    ASSERT_EQ(X(0), root->conditional()->front());
    ASSERT_EQ(1u, root->children.size());
    ASSERT_EQ(childLeaf, root->children.front()->conditional()->front());

    expectSameCovariancesAsGTSAM(isam, {X(0), childLeaf});
    expectSameCovariancesAsGTSAM(isam, {childLeaf, X(0)});
}

/**
 * A tree the direct calculation does not read: the root's pose is held by a constrained noise model. The public functions then return
 * GTSAM's own marginals.
 */
TEST(BayesTreeCovarianceTest, aTreeThatCannotBeReadDirectlyGivesTheMarginalsOfGTSAM) {
    gtsam::ISAM2Params parameters;
    parameters.factorization = gtsam::ISAM2Params::QR;
    gtsam::ISAM2 isam(parameters);

    const auto betweenNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.02, 0.03, 0.01, 0.04, 0.03, 0.05).finished());
    const gtsam::Pose3 center(gtsam::Rot3::Yaw(0.2), gtsam::Point3(1, 0.5, 0));
    const gtsam::Pose3 centerToLeaf(gtsam::Rot3::Ypr(0.3, 0.1, -0.2), gtsam::Point3(1, 1, 0.5));
    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    values.insert(X(0), center);
    values.insert(L(1), center * centerToLeaf);
    graph.addPrior(X(0), center, gtsam::noiseModel::Constrained::All(6));
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(0), L(1), centerToLeaf, betweenNoise);
    isam.update(graph, values);

    const gtsam::KeyVector keys = {L(1)};
    std::map<gtsam::Key, gtsam::Matrix> ignoredCovariances;
    ASSERT_FALSE(BayesTreeCovariance::detail::calculateSingleKeyCovariance(isam, L(1)).has_value());
    ASSERT_FALSE(BayesTreeCovariance::detail::calculateJointCovariance(isam, keys).has_value());
    ASSERT_FALSE(BayesTreeCovariance::detail::calculateMarginalCovariances(isam, keys, ignoredCovariances));

    const gtsam::Matrix expected = isam.marginalCovariance(L(1));
    ASSERT_TRUE(expected.allFinite());
    EXPECT_EQ(expected, BayesTreeCovariance::calculateMarginalCovariance(isam, L(1)));
    EXPECT_EQ(expected, BayesTreeCovariance::calculateJointCovariance(isam, keys));
    const std::map<gtsam::Key, gtsam::Matrix> covariances = BayesTreeCovariance::calculateMarginalCovariances(isam, keys);
    ASSERT_EQ(1u, covariances.size());
    EXPECT_EQ(expected, covariances.at(L(1)));
}

/**
 * A graph like the localizer's, in the smoother it uses: a chain of poses on the floor, each seeing a fixed tag and a tag whose pose is
 * estimated, and a tag that is estimated but never seen. The covariances are checked after every update, so they are read from trees
 * that were updated in part, relinearized, and had their oldest poses marginalized out.
 */
TEST(BayesTreeCovarianceTest, matchesGTSAMInFixedLagSmootherOfLocalizerLikeGraph) {
    constexpr int poseCount = 14;
    constexpr double keyPeriodSeconds = 0.1;
    constexpr double pixelStandardDeviation = 1.0;
    constexpr double huberThreshold = 1.345;
    constexpr double tagHalfSizeMeters = 0.08255;
    const std::array<Eigen::Vector3d, 4> cornersInTagFrame = {
            Eigen::Vector3d(0, -tagHalfSizeMeters, -tagHalfSizeMeters),
            Eigen::Vector3d(0, tagHalfSizeMeters, -tagHalfSizeMeters),
            Eigen::Vector3d(0, tagHalfSizeMeters, tagHalfSizeMeters),
            Eigen::Vector3d(0, -tagHalfSizeMeters, tagHalfSizeMeters)
    };
    const gtsam::Pose3 fieldToFixedTag(gtsam::Rot3::Yaw(PI), gtsam::Point3(5.0, 1.8, 1.1));
    const gtsam::Pose3 fieldToSeenTag(gtsam::Rot3::Yaw(PI + 0.3), gtsam::Point3(5.2, 0.6, 0.9));
    const gtsam::Pose3 fieldToUnseenTag(gtsam::Rot3::Yaw(PI / 2), gtsam::Point3(8.0, 4.0, 1.0));
    const gtsam::Pose3 robotToCamera(gtsam::Rot3::Ypr(0.05, -0.15, 0.02), gtsam::Point3(0.25, -0.1, 0.45));
    CameraModel::Intrinsics intrinsics;
    intrinsics << 900, 905, 640, 400, -0.05, 0.02, 0.001, -0.001, 0.005, 0.01, -0.002, 0.0;
    const double maximumNormalizedRadius = CameraModel::calculateMaximumNormalizedRadius(intrinsics);
    const gtsam::Key seenTagKey = L(1), unseenTagKey = L(2);
    const FactorSlot<gtsam::Pose3> mountSlot = FactorSlot<gtsam::Pose3>::constant(robotToCamera);
    const FactorSlot<CameraModel::Intrinsics> intrinsicsSlot = FactorSlot<CameraModel::Intrinsics>::constant(intrinsics);
    const FactorSlot<double> timeOffsetSlot = FactorSlot<double>::constant(0);

    const auto getTruePose = [](int index) {
        return gtsam::Pose3(gtsam::Rot3::Yaw(0.02 * index), gtsam::Point3(2.0 + 0.06 * index, 1.5 + 0.01 * index, 0));
    };
    ReprojectionFactor::Measurement measurementTemplate;
    measurementTemplate.maximumNormalizedRadius = maximumNormalizedRadius;
    // What the camera reports: the true pixel, off by a fraction of a pixel that differs for every corner of every frame.
    const auto detectCorner = [&](int poseIndex, const gtsam::Pose3 &fieldToTag, int corner) {
        ReprojectionFactor::Measurement measurement = measurementTemplate;
        measurement.cornerInTagFrame = cornersInTagFrame[corner];
        const Eigen::Vector2d offset(0.6 * std::sin(1.7 * poseIndex + corner), 0.6 * std::cos(2.3 * poseIndex - corner));
        return Eigen::Vector2d(ReprojectionFactor::predictPixel(getTruePose(poseIndex), measurement, fieldToTag, robotToCamera, intrinsics, 0).value() + offset);
    };

    gtsam::ISAM2Params parameters;
    parameters.factorization = gtsam::ISAM2Params::QR;
    parameters.findUnusedFactorSlots = true;
    parameters.relinearizeSkip = 1;
    parameters.relinearizeThreshold = 1e-3;
    gtsam::IncrementalFixedLagSmoother smoother(4.5 * keyPeriodSeconds, parameters);

    const auto tagPriorNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.05, 0.05, 0.05, 0.1, 0.1, 0.1).finished());
    const auto posePriorNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.05, 0.05, 0.2, 0.3, 0.3, 0.05).finished());
    const auto odometryNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.005, 0.005, 0.01, 0.02, 0.02, 0.005).finished());
    const gtsam::SharedNoiseModel cornerNoise = gtsam::noiseModel::Robust::Create(
            gtsam::noiseModel::mEstimator::Huber::Create(huberThreshold), gtsam::noiseModel::Isotropic::Sigma(2, pixelStandardDeviation));
    // Every first estimate is off, so the solve moves the variables and the smoother relinearizes them.
    const gtsam::Pose3 firstEstimateError(gtsam::Rot3::Yaw(0.03), gtsam::Point3(0.08, -0.06, 0));

    size_t relinearizedVariableCount = 0;
    for (int index = 0; index < poseCount; index++) {
        const double timeSeconds = index * keyPeriodSeconds;
        gtsam::NonlinearFactorGraph newFactors;
        gtsam::Values newValues;
        gtsam::FixedLagSmoother::KeyTimestampMap newTimestamps;

        if (index == 0) {
            newValues.insert(X(0), getTruePose(0) * firstEstimateError);
            newFactors.addPrior(X(0), newValues.at<gtsam::Pose3>(X(0)), posePriorNoise);
            newValues.insert(seenTagKey, fieldToSeenTag * firstEstimateError);
            newFactors.addPrior(seenTagKey, newValues.at<gtsam::Pose3>(seenTagKey), tagPriorNoise);
            newValues.insert(unseenTagKey, fieldToUnseenTag);
            newFactors.addPrior(unseenTagKey, fieldToUnseenTag, tagPriorNoise);
        } else {
            const gtsam::Pose3 motion = getTruePose(index - 1).between(getTruePose(index));
            newValues.insert(X(index), smoother.calculateEstimate<gtsam::Pose3>(X(index - 1)) * motion * firstEstimateError);
            newFactors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(index - 1), X(index), motion, odometryNoise);
        }
        newFactors.emplace_shared<PlanarFactor>(X(index), 0.01, 0.01);

        std::vector<BatchedReprojectionFactor::Corner> fixedTagCorners, seenTagCorners;
        for (int corner = 0; corner < 4; corner++) {
            fixedTagCorners.push_back({fieldToFixedTag.transformFrom(cornersInTagFrame[corner]), detectCorner(index, fieldToFixedTag, corner)});
            seenTagCorners.push_back({cornersInTagFrame[corner], detectCorner(index, fieldToSeenTag, corner)});
        }
        newFactors.emplace_shared<BatchedReprojectionFactor>(
                X(index), gtsam::Pose3(), gtsam::Vector6::Zero(), maximumNormalizedRadius, BatchedReprojectionFactor::Noise{pixelStandardDeviation, huberThreshold, 0},
                FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()), mountSlot, intrinsicsSlot, timeOffsetSlot, fixedTagCorners);
        // The estimated tag's corners come as one factor on one frame and as a factor per corner on the next, so both kinds are in the tree.
        if (index % 2 == 0) {
            newFactors.emplace_shared<BatchedReprojectionFactor>(
                    X(index), gtsam::Pose3(), gtsam::Vector6::Zero(), maximumNormalizedRadius, BatchedReprojectionFactor::Noise{pixelStandardDeviation, huberThreshold, 0},
                    FactorSlot<gtsam::Pose3>::variable(seenTagKey), mountSlot, intrinsicsSlot, timeOffsetSlot, seenTagCorners);
        } else {
            for (int corner = 0; corner < 4; corner++) {
                ReprojectionFactor::Measurement measurement = measurementTemplate;
                measurement.cornerInTagFrame = cornersInTagFrame[corner];
                measurement.pixel = seenTagCorners[corner].pixel;
                newFactors.emplace_shared<ReprojectionFactor>(X(index), measurement, FactorSlot<gtsam::Pose3>::variable(seenTagKey), mountSlot,
                                                              intrinsicsSlot, timeOffsetSlot, cornerNoise);
            }
        }

        // The tags get the newest time on every update, so the smoother never marginalizes them out.
        newTimestamps[X(index)] = timeSeconds;
        newTimestamps[seenTagKey] = timeSeconds;
        newTimestamps[unseenTagKey] = timeSeconds;
        smoother.update(newFactors, newValues, newTimestamps);
        relinearizedVariableCount += smoother.getISAM2Result().variablesRelinearized;

        gtsam::KeyVector keys = {unseenTagKey, X(index), seenTagKey};
        if (index > 0)
            keys.push_back(X(index - 1));
        SCOPED_TRACE("after pose " + std::to_string(index));
        expectSameCovariancesAsGTSAM(smoother.getISAM2(), keys);
    }

    EXPECT_GT(relinearizedVariableCount, 0u);
    EXPECT_FALSE(smoother.getISAM2().valueExists(X(0)));
    EXPECT_TRUE(smoother.getISAM2().valueExists(X(poseCount - 1)));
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
        const std::optional<gtsam::Matrix> actual = BayesTreeCovariance::detail::calculateSingleKeyCovariance(isam, key);
        ASSERT_TRUE(actual.has_value());
        EXPECT_TRUE(gtsam::assert_equal(expected, *actual, 1e-10));
    }

    const gtsam::KeyVector queryKeys = {T(1), T(2), T(3), X(5)};
    const gtsam::Matrix expectedJoint = isam.jointMarginalCovariance(queryKeys).fullMatrix();
    const std::optional<gtsam::Matrix> actualJoint = BayesTreeCovariance::detail::calculateJointCovariance(isam, queryKeys);
    ASSERT_TRUE(actualJoint.has_value());
    EXPECT_TRUE(gtsam::assert_equal(expectedJoint, *actualJoint, 1e-10));

    std::map<gtsam::Key, gtsam::Matrix> actualDiags;
    ASSERT_TRUE(BayesTreeCovariance::detail::calculateMarginalCovariances(isam, queryKeys, actualDiags));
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
    const std::optional<gtsam::Matrix> actualMixedJoint = BayesTreeCovariance::detail::calculateJointCovariance(isam, mixedKeys);
    ASSERT_TRUE(actualMixedJoint.has_value());
    EXPECT_TRUE(gtsam::assert_equal(expectedMixedJoint, *actualMixedJoint, 1e-10));

    std::map<gtsam::Key, gtsam::Matrix> actualMixedDiags;
    ASSERT_TRUE(BayesTreeCovariance::detail::calculateMarginalCovariances(isam, mixedKeys, actualMixedDiags));
    for (const gtsam::Key key : mixedKeys) {
        EXPECT_TRUE(gtsam::assert_equal(isam.marginalCovariance(key), actualMixedDiags.at(key), 1e-10));
    }
}

/**
 * Many coupled landmarks forced into a single large root clique (like learn-full's 32 estimated tags): exercises the block-triangular
 * root-clique solve across distinct non-zero starting row offsets alongside queries arriving from child cliques.
 */
TEST(BayesTreeCovarianceTest, blockTriangularRootCliqueMatchesGTSAM) {
    using gtsam::symbol_shorthand::T;
    using gtsam::symbol_shorthand::X;

    gtsam::ISAM2Params params;
    params.factorization = gtsam::ISAM2Params::QR;
    gtsam::ISAM2 isam(params);

    const auto priorNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.05, 0.05, 0.1, 0.2, 0.2, 0.05).finished());
    const auto odomNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.01, 0.01, 0.02, 0.03, 0.03, 0.01).finished());
    const auto measNoise = gtsam::noiseModel::Isotropic::Sigma(6, 0.04);

    gtsam::NonlinearFactorGraph graph;
    gtsam::Values values;
    gtsam::FastMap<gtsam::Key, int> groups;

    constexpr uint64_t NUM_POSES = 6;
    constexpr uint64_t NUM_TAGS = 10;
    for (uint64_t i = 0; i < NUM_POSES; i++) {
        values.insert(X(i), gtsam::Pose3(gtsam::Rot3::Yaw(0.1 * static_cast<double>(i)), gtsam::Point3(static_cast<double>(i), 0.2, 0.0)));
        groups[X(i)] = static_cast<int>(i);
        if (i == 0)
            graph.addPrior(X(0), values.at<gtsam::Pose3>(X(0)), priorNoise);
        else
            graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(i - 1), X(i), gtsam::Pose3(gtsam::Rot3::Yaw(0.1), gtsam::Point3(1, 0, 0)), odomNoise);
    }
    for (uint64_t t = 0; t < NUM_TAGS; t++) {
        values.insert(T(t), gtsam::Pose3(gtsam::Rot3::Yaw(0.05 * static_cast<double>(t)), gtsam::Point3(static_cast<double>(t), 2.5, 1.0)));
        groups[T(t)] = static_cast<int>(NUM_POSES);
        graph.addPrior(T(t), values.at<gtsam::Pose3>(T(t)), priorNoise);
        // Couple every tag to multiple poses so all tags fill into one large root clique.
        graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(t % NUM_POSES), T(t), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.5, 2.0, 1.0)), measNoise);
        graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X((t + 1) % NUM_POSES), T(t), gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(-0.5, 2.0, 1.0)), measNoise);
    }

    gtsam::ISAM2UpdateParams updateParams;
    updateParams.constrainedKeys = groups;
    isam.update(graph, values, updateParams);

    ASSERT_EQ(1u, isam.roots().size());
    EXPECT_GE(isam.roots().front()->conditional()->nrFrontals(), NUM_TAGS);

    gtsam::KeyVector queryKeys;
    queryKeys.push_back(X(NUM_POSES - 1));
    for (uint64_t t = 0; t < NUM_TAGS; t++)
        queryKeys.push_back(T(t));
    expectSameCovariancesAsGTSAM(isam, queryKeys);
}
