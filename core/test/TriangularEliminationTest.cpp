#include "gtsamlocalizer/TriangularElimination.h"

#include <gtest/gtest.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianConditional.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>

#include <Eigen/QR>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <random>
#include <set>
#include <vector>

using gtsam::symbol_shorthand::K;
using gtsam::symbol_shorthand::S;
using gtsam::symbol_shorthand::T;
using gtsam::symbol_shorthand::X;
using namespace gtsamlocalizer;

namespace {
    using EliminationResult = gtsam::GaussianFactorGraph::EliminationResult;

    /** A clique's factors, the large triangular one first, and the keys to eliminate. */
    struct Clique {
        gtsam::GaussianFactorGraph factors;
        gtsam::Ordering frontalKeys;

        gtsam::JacobianFactor &getTriangularFactor() {
            return *std::dynamic_pointer_cast<gtsam::JacobianFactor>(factors[0]);
        }
    };

    gtsam::Matrix createRandomMatrix(std::mt19937 &random, Eigen::Index rows, Eigen::Index columns) {
        std::normal_distribution<double> normal;
        gtsam::Matrix matrix(rows, columns);
        for (Eigen::Index i = 0; i < matrix.size(); i++)
            matrix.data()[i] = normal(random);
        return matrix;
    }

    gtsam::SharedDiagonal createRandomNoise(std::mt19937 &random, Eigen::Index rows) {
        switch (random() % 4) {
            case 0:
                return nullptr;
            case 1:
                return gtsam::noiseModel::Unit::Create(static_cast<size_t>(rows));
            case 2:
                return gtsam::noiseModel::Isotropic::Sigma(static_cast<size_t>(rows), 0.05 + 0.001 * static_cast<double>(random() % 1000));
            default: {
                gtsam::Vector sigmas(rows);
                for (Eigen::Index i = 0; i < rows; i++)
                    sigmas(i) = std::pow(10.0, -2.0 + 0.003 * static_cast<double>(random() % 1000));
                return gtsam::noiseModel::Diagonal::Sigmas(sigmas);
            }
        }
    }

    /** Poses and tags have 6 dimensions, a camera's K here 4, and the scale S one. */
    size_t getDimension(gtsam::Key key) {
        switch (gtsam::Symbol(key).chr()) {
            case 'k':
                return 4;
            case 's':
                return 1;
            default:
                return 6;
        }
    }

    std::vector<size_t> getDimensions(const gtsam::KeyVector &keys) {
        std::vector<size_t> dimensions;
        for (const gtsam::Key key : keys)
            dimensions.push_back(getDimension(key));
        return dimensions;
    }

    /** @return the first column of a key, or the number of columns for one that is not among the keys */
    Eigen::Index findColumn(const gtsam::KeyVector &keys, gtsam::Key searchedKey) {
        size_t column = 0;
        for (const gtsam::Key key : keys) {
            if (key == searchedKey)
                break;
            column += getDimension(key);
        }
        return static_cast<Eigen::Index>(column);
    }

    Eigen::Index countColumns(const gtsam::KeyVector &keys) {
        return findColumn(keys, X(1000));
    }

    void addRandomFactor(std::mt19937 &random, const gtsam::KeyVector &keys, Eigen::Index rows, gtsam::GaussianFactorGraph &factors) {
        const gtsam::VerticalBlockMatrix matrix(getDimensions(keys), createRandomMatrix(random, rows, countColumns(keys) + 1), true);
        factors.emplace_shared<gtsam::JacobianFactor>(keys, matrix, createRandomNoise(random, rows));
    }

    /**
     * A clique as the smoother's are while tags, a camera and the odometry's scale are learned: a square upper triangular factor on a
     * pose and the learned quantities, as the clique below passes up, a prior on each of these, the new pose's measurements of some
     * tags, and odometry to the next pose. With isRoot every variable is eliminated, the learned quantities in a shuffled order;
     * otherwise the pose alone.
     */
    Clique createClique(unsigned int seed, bool isRoot) {
        std::mt19937 random(seed);
        const size_t tagCount = 4 + random() % 6;
        gtsam::KeyVector tagKeys;
        for (size_t i = 0; i < tagCount; i++)
            tagKeys.push_back(T(i));
        gtsam::KeyVector learnedKeys = {K(0), S(0)};
        learnedKeys.insert(learnedKeys.end(), tagKeys.begin(), tagKeys.end());
        gtsam::KeyVector triangleKeys = {X(7)};
        triangleKeys.insert(triangleKeys.end(), learnedKeys.begin(), learnedKeys.end());

        Clique clique;
        const Eigen::Index triangleSize = countColumns(triangleKeys);
        const Eigen::HouseholderQR<gtsam::Matrix> factorization(createRandomMatrix(random, triangleSize + 5, triangleSize + 1));
        const gtsam::Matrix triangle = factorization.matrixQR().topRows(triangleSize).triangularView<Eigen::Upper>();
        clique.factors.emplace_shared<gtsam::JacobianFactor>(
                triangleKeys, gtsam::VerticalBlockMatrix(getDimensions(triangleKeys), triangle, true),
                random() % 2 == 0 ? nullptr : gtsam::noiseModel::Unit::Create(static_cast<size_t>(triangleSize)));

        for (const gtsam::Key learnedKey : learnedKeys)
            addRandomFactor(random, {learnedKey}, static_cast<Eigen::Index>(getDimension(learnedKey)), clique.factors);
        for (size_t i = 0; i < 1 + random() % 4; i++)
            addRandomFactor(random, {X(7), tagKeys[random() % tagCount], K(0)}, 1 + static_cast<Eigen::Index>(random() % 8), clique.factors);
        addRandomFactor(random, {X(7)}, 6, clique.factors);
        if (isRoot) {
            std::shuffle(learnedKeys.begin(), learnedKeys.end(), random);
            clique.frontalKeys.push_back(X(7));
            clique.frontalKeys.insert(clique.frontalKeys.end(), learnedKeys.begin(), learnedKeys.end());
        } else {
            addRandomFactor(random, {X(7), X(8), S(0)}, 6, clique.factors);
            addRandomFactor(random, {X(8), tagKeys[random() % tagCount]}, 8, clique.factors);
            if (random() % 2 == 0)
                addRandomFactor(random, {X(8), T(40)}, 8, clique.factors);
            clique.frontalKeys.push_back(X(7));
        }
        return clique;
    }

    /**
     * The largest difference between two information matrices, each entry relative to the two variables' own information. A
     * variable without information, as one a conditional does not depend on, is compared as it is. A value that is not a number
     * counts as an infinite difference.
     */
    double calculateScaledDifference(const gtsam::Matrix &expected, const gtsam::Matrix &actual) {
        double largestDifference = 0;
        for (Eigen::Index row = 0; row < expected.rows(); row++) {
            for (Eigen::Index column = 0; column < expected.cols(); column++) {
                const double scale = std::sqrt(expected(row, row) * expected(column, column));
                const double difference = std::abs(actual(row, column) - expected(row, column)) / (scale > 0 ? scale : 1.0);
                if (std::isnan(difference))
                    return std::numeric_limits<double>::infinity();
                largestDifference = std::max(largestDifference, difference);
            }
        }
        return largestDifference;
    }

    gtsam::Matrix calculateInformation(const gtsam::GaussianFactorGraph &factors) {
        return factors.hessian(gtsam::Ordering(factors.keys())).first;
    }

    /**
     * The conditional and the remaining factor must hold the same information as GTSAM's, each on its own and both against the
     * factors that went in, and solve to the same values.
     */
    void expectSameElimination(const EliminationResult &expected, const EliminationResult &actual, const gtsam::GaussianFactorGraph &factors) {
        const std::set<gtsam::Key> expectedFrontals(expected.first->beginFrontals(), expected.first->endFrontals());
        const std::set<gtsam::Key> actualFrontals(actual.first->beginFrontals(), actual.first->endFrontals());
        ASSERT_EQ(expectedFrontals, actualFrontals);
        ASSERT_EQ(std::set<gtsam::Key>(expected.second->begin(), expected.second->end()),
                  std::set<gtsam::Key>(actual.second->begin(), actual.second->end()));
        ASSERT_EQ(gtsam::KeyVector(actual.first->beginParents(), actual.first->endParents()), actual.second->keys());
        const gtsam::Matrix R = actual.first->R();
        ASSERT_EQ(R.rows(), R.cols());
        ASSERT_TRUE(gtsam::Matrix(R.triangularView<Eigen::StrictlyLower>()).isZero(0.0));

        gtsam::GaussianFactorGraph expectedConditional, actualConditional, expectedRemaining, actualRemaining, expectedBoth, actualBoth;
        expectedConditional.push_back(expected.first);
        actualConditional.push_back(actual.first);
        expectedBoth.push_back(expected.first);
        actualBoth.push_back(actual.first);
        // A root clique leaves a factor on nothing, which a factor graph cannot solve with.
        if (!actual.second->empty()) {
            expectedRemaining.push_back(expected.second);
            actualRemaining.push_back(actual.second);
            expectedBoth.push_back(expected.second);
            actualBoth.push_back(actual.second);
        }
        EXPECT_LT(calculateScaledDifference(calculateInformation(factors), calculateInformation(actualBoth)), 1e-10);
        EXPECT_LT(calculateScaledDifference(calculateInformation(expectedConditional), calculateInformation(actualConditional)), 1e-9);
        if (!actual.second->empty())
            EXPECT_LT(calculateScaledDifference(calculateInformation(expectedRemaining), calculateInformation(actualRemaining)), 1e-9);
        EXPECT_TRUE(gtsam::assert_equal(expectedBoth.optimize(), actualBoth.optimize(), 1e-9));
    }

    void expectShortcutSameAsGtsam(const Clique &clique) {
        const auto shortcutResult = TriangularElimination::detail::eliminateOntoTriangularFactor(clique.factors, clique.frontalKeys);
        ASSERT_TRUE(shortcutResult.has_value());
        expectSameElimination(gtsam::EliminateQR(clique.factors, clique.frontalKeys), shortcutResult.value(), clique.factors);
    }

    bool isSameBits(const gtsam::Matrix &first, const gtsam::Matrix &second) {
        return first.rows() == second.rows() && first.cols() == second.cols()
               && std::memcmp(first.data(), second.data(), sizeof(double) * static_cast<size_t>(first.size())) == 0;
    }

    /** The case is not for the shortcut, and the elimination gives exactly what GTSAM's gives. */
    void expectGtsamsOwnResult(const Clique &clique) {
        EXPECT_FALSE(TriangularElimination::detail::eliminateOntoTriangularFactor(clique.factors, clique.frontalKeys).has_value());
        const EliminationResult expected = gtsam::EliminateQR(clique.factors, clique.frontalKeys);
        const EliminationResult actual = TriangularElimination::eliminate(clique.factors, clique.frontalKeys);
        EXPECT_EQ(expected.first->keys(), actual.first->keys());
        EXPECT_TRUE(isSameBits(expected.first->augmentedJacobian(), actual.first->augmentedJacobian()));
        // A root clique leaves a factor on nothing, which has no matrix to compare.
        EXPECT_EQ(expected.second->empty(), actual.second->empty());
        if (!expected.second->empty() && !actual.second->empty())
            EXPECT_TRUE(isSameBits(expected.second->augmentedJacobian(), actual.second->augmentedJacobian()));
    }
}

TEST(TriangularEliminationTest, matchesGtsamOnRandomCliques) {
    for (unsigned int seed = 0; seed < 150; seed++) {
        SCOPED_TRACE(seed);
        expectShortcutSameAsGtsam(createClique(seed, false));
        expectShortcutSameAsGtsam(createClique(seed, true));
    }
}

/** The whole elimination, with the poses first in what it passes up where the shortcut does not apply. */
TEST(TriangularEliminationTest, matchesGtsamWithoutATriangle) {
    for (unsigned int seed = 0; seed < 50; seed++) {
        SCOPED_TRACE(seed);
        Clique clique = createClique(seed, false);
        clique.getTriangularFactor().matrixObject().matrix()(5, 2) = 0.3;
        EXPECT_FALSE(TriangularElimination::detail::eliminateOntoTriangularFactor(clique.factors, clique.frontalKeys).has_value());
        const EliminationResult actual = TriangularElimination::eliminate(clique.factors, clique.frontalKeys);
        expectSameElimination(gtsam::EliminateQR(clique.factors, clique.frontalKeys), actual, clique.factors);
        EXPECT_EQ(X(8), actual.second->keys().front());
    }
}

TEST(TriangularEliminationTest, keepsThePosesFirstAndInTheOrderAskedFor) {
    Clique clique = createClique(3, true);
    const gtsam::KeyVector triangleKeys = clique.getTriangularFactor().keys();
    const auto result = TriangularElimination::detail::eliminateOntoTriangularFactor(clique.factors, clique.frontalKeys);
    ASSERT_TRUE(result.has_value());
    // The learned quantities were asked for in a shuffled order and come out in the triangle's.
    EXPECT_EQ(triangleKeys, result->first->keys());
    EXPECT_NE(gtsam::KeyVector(clique.frontalKeys), result->first->keys());

    // A pose after a tag: the order asked for is kept, which leaves no triangle to keep.
    std::rotate(clique.frontalKeys.begin(), clique.frontalKeys.begin() + 1, clique.frontalKeys.end());
    const EliminationResult kept = TriangularElimination::eliminate(clique.factors, clique.frontalKeys);
    EXPECT_EQ(gtsam::KeyVector(clique.frontalKeys), kept.first->keys());
    expectSameElimination(gtsam::EliminateQR(clique.factors, clique.frontalKeys), kept, clique.factors);
}

TEST(TriangularEliminationTest, aSmallCliqueIsGtsamsBitForBit) {
    std::mt19937 random(1);
    Clique clique;
    addRandomFactor(random, {X(0)}, 6, clique.factors);
    addRandomFactor(random, {X(0), X(1)}, 6, clique.factors);
    addRandomFactor(random, {X(0), T(0)}, 8, clique.factors);
    addRandomFactor(random, {X(1), T(0)}, 8, clique.factors);
    clique.frontalKeys.push_back(X(0));
    expectGtsamsOwnResult(clique);
}

TEST(TriangularEliminationTest, anEntryBelowTheDiagonalGoesToGtsam) {
    for (const double valueBelowDiagonal : {0.3, 1e-300, std::numeric_limits<double>::denorm_min()}) {
        Clique clique = createClique(1, true);
        clique.getTriangularFactor().matrixObject().matrix()(9, 4) = valueBelowDiagonal;
        expectGtsamsOwnResult(clique);
    }
}

TEST(TriangularEliminationTest, aValueThatIsNotANumberBelowTheDiagonalGoesToGtsam) {
    Clique clique = createClique(1, true);
    clique.getTriangularFactor().matrixObject().matrix()(9, 4) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(TriangularElimination::detail::eliminateOntoTriangularFactor(clique.factors, clique.frontalKeys).has_value());
}

TEST(TriangularEliminationTest, aLargerFactorThatIsNoTriangleGoesToGtsam) {
    // A factor with more rows than the triangle, which is then not the one looked at.
    std::mt19937 random(5);
    Clique withLargerFactor = createClique(2, true);
    addRandomFactor(random, withLargerFactor.getTriangularFactor().keys(), 200, withLargerFactor.factors);
    expectGtsamsOwnResult(withLargerFactor);
}

TEST(TriangularEliminationTest, aTriangleWithFewerRowsThanColumnsGoesToGtsam) {
    // The triangle's last rows are missing.
    Clique withFewerRows = createClique(3, true);
    const gtsam::JacobianFactor triangularFactor = withFewerRows.getTriangularFactor();
    withFewerRows.factors.replace(0, std::make_shared<gtsam::JacobianFactor>(
            triangularFactor.keys(),
            gtsam::VerticalBlockMatrix(getDimensions(triangularFactor.keys()),
                                       gtsam::Matrix(triangularFactor.augmentedJacobian().topRows(triangularFactor.rows() - 6)), true),
            nullptr));
    expectGtsamsOwnResult(withFewerRows);
}

TEST(TriangularEliminationTest, aTriangleWithScaledNoiseGoesToGtsam) {
    Clique withScaledNoise = createClique(4, true);
    const size_t rows = withScaledNoise.getTriangularFactor().rows();
    withScaledNoise.getTriangularFactor().get_model() = gtsam::noiseModel::Isotropic::Sigma(rows, 0.5);
    expectGtsamsOwnResult(withScaledNoise);
}

TEST(TriangularEliminationTest, oddFactorsGoToGtsam) {
    Clique withConstraint = createClique(1, true);
    withConstraint.factors.emplace_shared<gtsam::JacobianFactor>(T(0), gtsam::Matrix::Identity(6, 6), gtsam::Vector::Zero(6),
                                                                 gtsam::noiseModel::Constrained::All(6));
    expectGtsamsOwnResult(withConstraint);

    // A noise of zero is a constraint too when its model does not say so.
    Clique withZeroNoise = createClique(1, true);
    withZeroNoise.factors.emplace_shared<gtsam::JacobianFactor>(T(0), gtsam::Matrix::Identity(6, 6), gtsam::Vector::Zero(6),
                                                                gtsam::noiseModel::Isotropic::Sigma(6, 0.0, false));
    expectGtsamsOwnResult(withZeroNoise);

    // A factor without rows on a variable nothing else has: only GTSAM's elimination gives that variable its columns.
    Clique withVariableOfAnEmptyFactorAlone = createClique(2, true);
    withVariableOfAnEmptyFactorAlone.factors.emplace_shared<gtsam::JacobianFactor>(T(50), gtsam::Matrix::Zero(0, 6), gtsam::Vector::Zero(0));
    EXPECT_FALSE(TriangularElimination::detail::eliminateOntoTriangularFactor(withVariableOfAnEmptyFactorAlone.factors,
                                                                              withVariableOfAnEmptyFactorAlone.frontalKeys).has_value());

    Clique withHessianFactor = createClique(3, true);
    withHessianFactor.factors.emplace_shared<gtsam::HessianFactor>(T(0), gtsam::Matrix::Identity(6, 6), gtsam::Vector::Zero(6), 0.0);
    expectGtsamsOwnResult(withHessianFactor);

    Clique withRepeatedKey = createClique(4, true);
    withRepeatedKey.factors.emplace_shared<gtsam::JacobianFactor>(T(0), gtsam::Matrix::Identity(6, 6), T(0), gtsam::Matrix::Identity(6, 6),
                                                                  gtsam::Vector::Zero(6));
    EXPECT_FALSE(TriangularElimination::detail::eliminateOntoTriangularFactor(withRepeatedKey.factors, withRepeatedKey.frontalKeys).has_value());

    Clique withUnknownFrontalKey = createClique(5, false);
    withUnknownFrontalKey.frontalKeys.push_back(X(99));
    EXPECT_THROW(TriangularElimination::eliminate(withUnknownFrontalKey.factors, withUnknownFrontalKey.frontalKeys), gtsam::InvalidDenseElimination);
}

TEST(TriangularEliminationTest, aTriangleWithoutFullRankMatchesGtsam) {
    Clique clique = createClique(6, false);
    // A tag the triangle says nothing about: its column is zero, and so is its diagonal entry. Its prior holds it.
    gtsam::JacobianFactor &triangularFactor = clique.getTriangularFactor();
    triangularFactor.matrixObject().matrix().middleCols(findColumn(triangularFactor.keys(), T(1)), 6).setZero();
    expectShortcutSameAsGtsam(clique);
}

/** A clique that used all its rows for its own variables passes up a factor without rows, which changes nothing. */
TEST(TriangularEliminationTest, aFactorWithoutRowsIsLeftOut) {
    Clique clique = createClique(9, false);
    clique.factors.emplace_shared<gtsam::JacobianFactor>(X(7), gtsam::Matrix::Zero(0, 6), T(0), gtsam::Matrix::Zero(0, 6), gtsam::Vector::Zero(0));
    expectShortcutSameAsGtsam(clique);
}

TEST(TriangularEliminationTest, minusZeroBelowTheDiagonalIsATriangle) {
    Clique clique = createClique(7, true);
    clique.getTriangularFactor().matrixObject().matrix()(9, 4) = -0.0;
    expectShortcutSameAsGtsam(clique);
}

TEST(TriangularEliminationTest, valuesThatAreNotNumbersStayInTheResult) {
    for (const double value : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        Clique clique = createClique(8, false);
        std::dynamic_pointer_cast<gtsam::JacobianFactor>(clique.factors[2])->matrixObject().matrix()(0, 0) = value;
        const auto result = TriangularElimination::detail::eliminateOntoTriangularFactor(clique.factors, clique.frontalKeys);
        ASSERT_TRUE(result.has_value());
        EXPECT_FALSE(result->first->augmentedJacobian().allFinite() && result->second->augmentedJacobian().allFinite());
    }
}

/**
 * iSAM2 removes variables from a clique by taking the clique's first ones, so the poses must stay first where the elimination puts
 * the tags in the triangle's order. A pose is removed from the root clique after the shortcut eliminated it, next to a stock iSAM2.
 */
TEST(TriangularEliminationTest, aPoseIsMarginalizedFromARootCliqueTheShortcutEliminated) {
    gtsam::ISAM2Params stockParameters;
    stockParameters.factorization = gtsam::ISAM2Params::QR;
    gtsam::ISAM2Params parameters = stockParameters;
    int shortcutCount = 0;
    parameters.eliminationFunction = [&shortcutCount](const gtsam::GaussianFactorGraph &factors, const gtsam::Ordering &frontalKeys) {
        if (TriangularElimination::detail::eliminateOntoTriangularFactor(factors, frontalKeys).has_value())
            shortcutCount++;
        return TriangularElimination::eliminate(factors, frontalKeys);
    };
    gtsam::ISAM2 isam(parameters), stockIsam(stockParameters);

    const auto noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 0.02, 0.03, 0.02, 0.05, 0.04, 0.05).finished());
    constexpr size_t TAG_COUNT = 6;
    const auto createTagPose = [](size_t tag) {
        return gtsam::Pose3(gtsam::Rot3::Yaw(0.3 * static_cast<double>(tag)), gtsam::Point3(static_cast<double>(tag), 2.0, 1.0));
    };
    const auto createRobotPose = [](size_t pose) {
        return gtsam::Pose3(gtsam::Rot3::Yaw(0.1 * static_cast<double>(pose)), gtsam::Point3(0.5 * static_cast<double>(pose), 0.0, 0.0));
    };
    // Each pose sees all tags but one, so its clique stays apart from the root's, and passes its factor up to it. With its prior and
    // its odometry it has as many rows as the factor has columns, so the factor is a square triangle.
    const auto addPose = [&](size_t pose) {
        gtsam::NonlinearFactorGraph factors;
        gtsam::Values values;
        gtsam::FastMap<gtsam::Key, int> groups;
        values.insert(X(pose), createRobotPose(pose));
        factors.addPrior(X(pose), createRobotPose(pose), noise);
        if (pose == 0) {
            for (size_t tag = 0; tag < TAG_COUNT; tag++) {
                values.insert(T(tag), createTagPose(tag));
                factors.addPrior(T(tag), createTagPose(tag), noise);
            }
        } else if (isam.valueExists(X(pose - 1))) {
            factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(pose - 1), X(pose), createRobotPose(pose - 1).between(createRobotPose(pose)),
                                                                       noise);
        }
        const gtsam::Pose3 measurementError = gtsam::Pose3::Expmap(gtsam::Vector6::Constant(0.01));
        for (size_t tag = 0; tag < TAG_COUNT; tag++)
            if (tag != pose % TAG_COUNT)
                factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
                        X(pose), T(tag), createRobotPose(pose).between(createTagPose(tag)) * measurementError, noise);
        // The poses in the order of their keys, each in a group of its own, and the tags last, as the smoother orders them.
        gtsam::KeySet keys(isam.getLinearizationPoint().keys());
        keys.insert(X(pose));
        int poseCount = 0;
        for (const gtsam::Key key : keys)
            if (gtsam::Symbol(key).chr() == 'x')
                groups[key] = poseCount++;
        for (size_t tag = 0; tag < TAG_COUNT; tag++)
            groups[T(tag)] = poseCount;
        for (gtsam::ISAM2 *smoother : {&isam, &stockIsam}) {
            gtsam::ISAM2UpdateParams updateParameters;
            updateParameters.constrainedKeys = groups;
            smoother->update(factors, values, updateParameters);
        }
    };
    const auto expectSameEstimates = [&] {
        EXPECT_TRUE(gtsam::assert_equal(stockIsam.calculateEstimate(), isam.calculateEstimate(), 1e-9));
        for (size_t tag = 0; tag < TAG_COUNT; tag++)
            EXPECT_TRUE(gtsam::assert_equal(stockIsam.marginalCovariance(T(tag)), isam.marginalCovariance(T(tag)), 1e-9));
    };

    addPose(0);
    addPose(1);
    addPose(2);
    EXPECT_GT(shortcutCount, 0);
    ASSERT_EQ(1u, isam.roots().size());
    const auto rootConditional = isam.roots().front()->conditional();
    ASSERT_EQ('x', gtsam::Symbol(rootConditional->front()).chr());
    ASSERT_GT(rootConditional->nrFrontals(), TAG_COUNT);
    expectSameEstimates();

    // Every pose is removed, so the root clique loses its first variables and keeps the tags.
    gtsam::FastList<gtsam::Key> poseKeys;
    for (size_t pose = 0; pose < 3; pose++)
        poseKeys.push_back(X(pose));
    for (gtsam::ISAM2 *smoother : {&isam, &stockIsam})
        smoother->marginalizeLeaves(poseKeys);
    EXPECT_FALSE(isam.valueExists(X(2)));
    expectSameEstimates();

    const int shortcutCountBefore = shortcutCount;
    addPose(3);
    addPose(4);
    addPose(5);
    EXPECT_GT(shortcutCount, shortcutCountBefore);
    expectSameEstimates();
}
