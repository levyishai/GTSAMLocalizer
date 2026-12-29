#include "gtsamlocalizer/OrderedFixedLagSmoother.h"

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtest/gtest.h>

#include <cmath>

using gtsamlocalizer::OrderedFixedLagSmoother;
using gtsam::symbol_shorthand::P;
using gtsam::symbol_shorthand::X;

namespace {
    const gtsam::SharedNoiseModel NOISE = gtsam::noiseModel::Isotropic::Sigma(1, 0.1);

    gtsam::ISAM2Params createParameters() {
        gtsam::ISAM2Params parameters;
        parameters.factorization = gtsam::ISAM2Params::QR;
        return parameters;
    }

    /**
     * @return a chain of scalar variables, each tied to the next, eliminated in the chain's order, so the path from a variable's clique
     * to the root holds every variable after it
     */
    gtsam::ISAM2 createChain(std::uint64_t variableCount) {
        gtsam::ISAM2Params parameters = createParameters();
        parameters.enableRelinearization = false;
        gtsam::ISAM2 isam(parameters);

        gtsam::NonlinearFactorGraph factors;
        gtsam::Values values;
        gtsam::FastMap<gtsam::Key, int> groups;
        factors.addPrior(X(0), 0.0, NOISE);
        for (std::uint64_t i = 0; i < variableCount; i++) {
            values.insert(X(i), static_cast<double>(i));
            groups[X(i)] = static_cast<int>(i);
            if (i > 0)
                factors.emplace_shared<gtsam::BetweenFactor<double>>(X(i - 1), X(i), 1.0, NOISE);
        }
        isam.update(factors, values, gtsam::FactorIndices{}, groups);
        return isam;
    }

    size_t countVariablesOnPathToRoot(const gtsam::ISAM2 &isam, gtsam::Key key) {
        size_t count = 0;
        for (gtsam::ISAM2::sharedClique clique = isam[key]; clique != nullptr; clique = clique->parent())
            count += clique->conditional()->nrFrontals();
        return count;
    }

    void expectSameSolution(const OrderedFixedLagSmoother &smoother, const gtsam::IncrementalFixedLagSmoother &reference) {
        const gtsam::Values estimate = smoother.calculateEstimate(), referenceEstimate = reference.calculateEstimate();
        ASSERT_EQ(referenceEstimate.keys(), estimate.keys());
        for (const gtsam::Key key : estimate.keys())
            EXPECT_NEAR(referenceEstimate.at<double>(key), estimate.at<double>(key), 1e-9) << gtsam::DefaultKeyFormatter(key);
        EXPECT_EQ(reference.getFactors().nrFactors(), smoother.getFactors().nrFactors());
    }
}

/**
 * The smoother orders the graph by whether iSAM2 will re-eliminate all of it, with its own copy of iSAM2's rule. A new factor on one
 * variable of a chain re-eliminates the variables from it to the root, so its place sets their number, on both sides of the rule's
 * limit, with and without a new variable in the same update. A GTSAM whose rule changed fails here.
 */
TEST(OrderedFixedLagSmootherTest, predictsBatchAsISAM2Decides) {
    constexpr std::uint64_t VARIABLE_COUNT = 20;
    for (const bool hasNewVariable : {false, true}) {
        int batchCount = 0, incrementalCount = 0;
        for (std::uint64_t touched = 0; touched < VARIABLE_COUNT; touched++) {
            gtsam::ISAM2 isam = createChain(VARIABLE_COUNT);
            const size_t reEliminatedCount = countVariablesOnPathToRoot(isam, X(touched));
            gtsam::NonlinearFactorGraph factors;
            gtsam::Values values;
            factors.addPrior(X(touched), static_cast<double>(touched), NOISE);
            if (hasNewVariable) {
                values.insert(X(VARIABLE_COUNT), 0.0);
                factors.emplace_shared<gtsam::BetweenFactor<double>>(X(touched), X(VARIABLE_COUNT), 1.0, NOISE);
            }

            const gtsam::ISAM2Result result = isam.update(factors, values);

            const bool isBatchPredicted = OrderedFixedLagSmoother::predictsBatch(reEliminatedCount, VARIABLE_COUNT + values.size());
            EXPECT_EQ(result.batchReorderTriggered, isBatchPredicted)
                                << reEliminatedCount << " of " << VARIABLE_COUNT + values.size() << " variables re-eliminated";
            (result.batchReorderTriggered ? batchCount : incrementalCount)++;
        }
        EXPECT_GT(batchCount, 0);
        EXPECT_GT(incrementalCount, 0);
    }
}

/**
 * A factor that arrives for a pose in the update that expires it puts the pose, which was a leaf, at the root: iSAM2 orders the
 * variables of new factors last. Removing it from there would remove the whole tree with it, so the smoother must first put it back.
 */
TEST(OrderedFixedLagSmootherTest, removesAPoseThatTheUpdateMovedAwayFromTheLeaves) {
    constexpr double LAG_SECONDS = 1.05;
    constexpr std::uint64_t EXPIRING_UPDATE = 11;
    OrderedFixedLagSmoother smoother(LAG_SECONDS, createParameters());
    gtsam::IncrementalFixedLagSmoother reference(LAG_SECONDS, createParameters());

    for (std::uint64_t i = 0; i < 30; i++) {
        gtsam::NonlinearFactorGraph factors;
        gtsam::Values values;
        gtsam::FixedLagSmoother::KeyTimestampMap timestamps;
        values.insert(X(i), static_cast<double>(i) + 0.3 * std::sin(static_cast<double>(i)));
        timestamps[X(i)] = 0.1 * static_cast<double>(i);
        if (i == 0)
            factors.addPrior(X(0), 0.0, NOISE);
        else
            factors.emplace_shared<gtsam::BetweenFactor<double>>(X(i - 1), X(i), 1.0, NOISE);
        if (i == EXPIRING_UPDATE)
            factors.addPrior(X(0), 0.2, NOISE);

        smoother.update(factors, values, timestamps);
        reference.update(factors, values, timestamps);

        EXPECT_EQ(i == EXPIRING_UPDATE, smoother.getUpdateSummary().hasMovedExpiringPosesToLeaves) << "update " << i;
        EXPECT_EQ(0u, smoother.getUpdateSummary().postponedPoseCount);
        EXPECT_EQ(i < EXPIRING_UPDATE ? 1u : 0u, smoother.getTimestamps().count(X(0)));
        EXPECT_EQ(smoother.getTimestamps().size(), smoother.getLinearizationPoint().size());
        expectSameSolution(smoother, reference);
        if (::testing::Test::HasFailure())
            break;
    }
    EXPECT_EQ(11u, smoother.getLinearizationPoint().size());
}

/**
 * Relinearizing a variable re-eliminates its clique and those that depend on it, which no new factor need touch. Here the second
 * pose starts far from its solution, and the first check for relinearization comes in the update that expires the first pose, whose
 * clique depends on the second: the first pose is re-eliminated, with the poses after it, though the new factors are on the newest
 * pose alone. Persistent variables that no pose is tied to keep the re-eliminated share of the graph small, so iSAM2 orders that
 * part alone, and the first pose, tied to many persistent variables, is the last that a fill-reducing order would pick among the
 * poses. It must still come first.
 */
TEST(OrderedFixedLagSmootherTest, keepsAnExpiringPoseAtTheLeavesWhenRelinearizingReEliminatesIt) {
    constexpr double LAG_SECONDS = 1.05;
    constexpr std::uint64_t EXPIRING_UPDATE = 11, TIED_PERSISTENT_COUNT = 6, PERSISTENT_COUNT = 20;
    gtsam::ISAM2Params parameters = createParameters();
    parameters.relinearizeSkip = static_cast<int>(EXPIRING_UPDATE) + 1;
    OrderedFixedLagSmoother smoother(LAG_SECONDS, parameters);
    gtsam::IncrementalFixedLagSmoother reference(LAG_SECONDS, parameters);

    for (std::uint64_t i = 0; i < 30; i++) {
        gtsam::NonlinearFactorGraph factors;
        gtsam::Values values;
        gtsam::FixedLagSmoother::KeyTimestampMap timestamps, referenceTimestamps;
        const double timeSeconds = 0.1 * static_cast<double>(i);
        values.insert(X(i), i == 1 ? 1.5 : static_cast<double>(i));
        timestamps[X(i)] = timeSeconds;
        if (i == 0) {
            factors.addPrior(X(0), 0.0, NOISE);
            for (std::uint64_t j = 0; j < PERSISTENT_COUNT; j++) {
                values.insert(P(j), 5.0 + static_cast<double>(j));
                timestamps[P(j)] = timeSeconds;
                factors.addPrior(P(j), 5.0 + static_cast<double>(j), NOISE);
                if (j < TIED_PERSISTENT_COUNT)
                    factors.emplace_shared<gtsam::BetweenFactor<double>>(X(0), P(j), 5.0 + static_cast<double>(j), NOISE);
            }
        } else {
            factors.emplace_shared<gtsam::BetweenFactor<double>>(X(i - 1), X(i), 1.0, NOISE);
        }
        // GTSAM's smoother keeps a variable only while its timestamp is new.
        referenceTimestamps = timestamps;
        for (std::uint64_t j = 0; j < PERSISTENT_COUNT; j++)
            referenceTimestamps[P(j)] = timeSeconds;

        smoother.update(factors, values, timestamps);
        reference.update(factors, values, referenceTimestamps);

        if (i == EXPIRING_UPDATE) {
            EXPECT_GT(smoother.getISAM2Result().variablesRelinearized, 0u);
            EXPECT_FALSE(smoother.getISAM2Result().batchReorderTriggered);
        }
        EXPECT_FALSE(smoother.getUpdateSummary().hasMovedExpiringPosesToLeaves) << "update " << i;
        EXPECT_EQ(i < EXPIRING_UPDATE ? 1u : 0u, smoother.getTimestamps().count(X(0)));
        EXPECT_EQ(smoother.getTimestamps().size(), smoother.getLinearizationPoint().size());
        EXPECT_EQ(smoother.getLinearizationPoint().size(), smoother.getISAM2().nodes().size());
        expectSameSolution(smoother, reference);
        if (::testing::Test::HasFailure())
            break;
    }
}

/**
 * Poses expire by their newest timestamps, in whatever order those came, and keys that are not poses never do.
 */
TEST(OrderedFixedLagSmootherTest, expiresAPoseByItsNewestTimestamp) {
    OrderedFixedLagSmoother smoother(1.0, createParameters());
    const auto update = [&](std::uint64_t poseIndex, double timeSeconds, gtsam::FixedLagSmoother::KeyTimestampMap timestamps) {
        gtsam::NonlinearFactorGraph factors;
        gtsam::Values values;
        values.insert(X(poseIndex), static_cast<double>(poseIndex));
        timestamps[X(poseIndex)] = timeSeconds;
        if (poseIndex == 0) {
            values.insert(P(0), 5.0);
            timestamps[P(0)] = timeSeconds;
            factors.addPrior(X(0), 0.0, NOISE);
            factors.addPrior(P(0), 5.0, NOISE);
            factors.emplace_shared<gtsam::BetweenFactor<double>>(X(0), P(0), 5.0, NOISE);
        } else {
            factors.emplace_shared<gtsam::BetweenFactor<double>>(X(poseIndex - 1), X(poseIndex), 1.0, NOISE);
        }
        smoother.update(factors, values, timestamps);
    };
    const auto hasKey = [&](gtsam::Key key) {
        return smoother.getTimestamps().count(key) == 1 && smoother.getLinearizationPoint().exists(key);
    };

    update(0, 0.0, {});
    update(1, 0.5, {});
    // The first pose is given a later time than the third's, so the second is now the oldest.
    update(2, 1.8, {{X(0), 2.0}});
    EXPECT_TRUE(hasKey(X(0)));
    EXPECT_FALSE(hasKey(X(1)));
    EXPECT_TRUE(hasKey(X(2)));

    update(3, 2.9, {});
    EXPECT_TRUE(hasKey(X(0)));
    EXPECT_FALSE(hasKey(X(2)));

    update(4, 3.5, {});
    EXPECT_FALSE(hasKey(X(0)));
    EXPECT_TRUE(hasKey(X(3)));
    EXPECT_TRUE(hasKey(X(4)));
    EXPECT_TRUE(hasKey(P(0)));
    EXPECT_EQ(3u, smoother.getLinearizationPoint().size());
}

/**
 * Re-adding a pose key after it was marginalized out (or expired without factors) must expire only by its new timestamp, never by
 * any stale earlier entry.
 */
TEST(OrderedFixedLagSmootherTest, reAddedPoseExpiresOnlyByItsNewTimestamp) {
    OrderedFixedLagSmoother smoother(1.0, createParameters());

    // Add X(0) at t=0.0, X(1) at t=0.5, then advance past X(0)'s lag so X(0) expires and is marginalized.
    {
        gtsam::NonlinearFactorGraph factors;
        gtsam::Values values;
        values.insert(X(0), 0.0);
        factors.addPrior(X(0), 0.0, NOISE);
        smoother.update(factors, values, {{X(0), 0.0}});
    }
    {
        gtsam::NonlinearFactorGraph factors;
        gtsam::Values values;
        values.insert(X(1), 1.0);
        factors.emplace_shared<gtsam::BetweenFactor<double>>(X(0), X(1), 1.0, NOISE);
        smoother.update(factors, values, {{X(1), 0.5}});
    }
    {
        gtsam::NonlinearFactorGraph factors;
        gtsam::Values values;
        values.insert(X(2), 2.0);
        factors.emplace_shared<gtsam::BetweenFactor<double>>(X(1), X(2), 1.0, NOISE);
        smoother.update(factors, values, {{X(2), 1.5}});
    }
    ASSERT_FALSE(smoother.getLinearizationPoint().exists(X(0)));
    ASSERT_EQ(0u, smoother.getTimestamps().count(X(0)));

    // Re-add X(0) at a fresh timestamp t=2.0 (also give X(0) a timestamp update to t=2.4 before cutoff crosses 2.0).
    {
        gtsam::NonlinearFactorGraph factors;
        gtsam::Values values;
        values.insert(X(0), 3.0);
        factors.emplace_shared<gtsam::BetweenFactor<double>>(X(2), X(0), 1.0, NOISE);
        smoother.update(factors, values, {{X(0), 2.0}});
    }
    {
        gtsam::NonlinearFactorGraph factors;
        gtsam::Values values;
        values.insert(X(3), 4.0);
        factors.emplace_shared<gtsam::BetweenFactor<double>>(X(0), X(3), 1.0, NOISE);
        smoother.update(factors, values, {{X(0), 2.4}, {X(3), 2.6}});
    }
    EXPECT_TRUE(smoother.getLinearizationPoint().exists(X(0)));
    EXPECT_DOUBLE_EQ(2.4, smoother.getTimestamps().at(X(0)));

    // Advance to t=3.2 (cutoff=2.2): X(0) at 2.4 must stay, while X(2) at 1.5 expires.
    {
        gtsam::NonlinearFactorGraph factors;
        gtsam::Values values;
        values.insert(X(4), 5.0);
        factors.emplace_shared<gtsam::BetweenFactor<double>>(X(3), X(4), 1.0, NOISE);
        smoother.update(factors, values, {{X(4), 3.2}});
    }
    EXPECT_TRUE(smoother.getLinearizationPoint().exists(X(0)));
    EXPECT_FALSE(smoother.getLinearizationPoint().exists(X(2)));

    // Advance to t=3.6 (cutoff=2.6): now X(0) at 2.4 expires.
    {
        gtsam::NonlinearFactorGraph factors;
        gtsam::Values values;
        values.insert(X(5), 6.0);
        factors.emplace_shared<gtsam::BetweenFactor<double>>(X(4), X(5), 1.0, NOISE);
        smoother.update(factors, values, {{X(5), 3.6}});
    }
    EXPECT_FALSE(smoother.getLinearizationPoint().exists(X(0)));
    EXPECT_TRUE(smoother.getLinearizationPoint().exists(X(3)));
    EXPECT_TRUE(smoother.getLinearizationPoint().exists(X(4)));
    EXPECT_TRUE(smoother.getLinearizationPoint().exists(X(5)));
}
