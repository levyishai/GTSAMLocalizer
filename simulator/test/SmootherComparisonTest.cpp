#include "gtsamlocalizer/LocalizerCore.h"
#include "gtsamlocalizer/simulator/Simulation.h"

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ISAM2Clique.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <functional>
#include <ostream>
#include <set>
#include <string>
#include <vector>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::simulator;

namespace {
    /**
     * How far the smoother's solution and marginal covariances may be from GTSAM's on the same updates. The solution is compared in
     * each variable's tangent space, and a covariance entry as a share of its two variables' standard deviations.
     * <p>
     * The two hold the same factors at the same linearization points and differ in the elimination order alone, so they differ by
     * rounding: at most 3e-13 in the solution and 2e-11 in the covariances, over ten minutes in each mode and every other run here.
     * The limits leave room for other machines and longer runs. An update ordered wrongly or a pose removed wrongly is far above
     * them: it changes what the graph knows, so the solution moves by a share of its own uncertainty, and the variable and factor
     * counts, which are compared exactly, differ first.
     */
    constexpr double MAXIMUM_SOLUTION_DIFFERENCE = 1e-9;
    constexpr double MAXIMUM_COVARIANCE_DIFFERENCE = 1e-9;
    /**
     * How far apart the estimates the localizer reads may be. They are not the full solution: iSAM2 stops solving down the tree
     * where the solution changed by less than 0.001, so which old poses and tags keep a slightly stale value depends on the tree's
     * shape, and such a variable differs by up to a few of those steps (0.0033 measured). The newest pose is next to the root in
     * both trees, so it is always solved, and is held to the solution's limit.
     */
    constexpr double MAXIMUM_ESTIMATE_DIFFERENCE = 0.01;

    struct Comparison {
        size_t updateCount = 0;
        size_t batchUpdateCount = 0;
        size_t movedToLeavesCount = 0;
        size_t marginalizedPoseCount = 0;
        size_t covarianceCheckCount = 0;
        size_t largestVariableCount = 0;
        size_t largestFactorCount = 0;
        int acceptedFrameCount = 0;
        int tooOldFrameCount = 0;
        double maximumSolutionDifference = 0;
        double maximumEstimateDifference = 0;
        double maximumNewestPoseDifference = 0;
        double maximumCovarianceDifference = 0;
    };

    bool isPose(gtsam::Key key) {
        return gtsam::Symbol(key).chr() == OrderedFixedLagSmoother::POSE_SYMBOL;
    }

    /**
     * @return the solution of the whole tree as it is, with nothing skipped, which the smoother's own solution may not be. It changes
     * nothing in the smoother, unlike ISAM2::calculateBestEstimate.
     */
    gtsam::Values solveFully(const gtsam::ISAM2 &isam) {
        gtsam::VectorValues delta = isam.getDelta();
        const gtsam::KeyVector keys = isam.getLinearizationPoint().keys();
        const gtsam::KeySet allKeys(keys.begin(), keys.end());
        for (const gtsam::ISAM2::sharedClique &root : isam.roots())
            gtsam::optimizeWildfireNonRecursive(root, 0.0, allKeys, &delta);
        return isam.getLinearizationPoint().retract(delta);
    }

    /**
     * @return the largest difference between two sets of values of the same keys, in each variable's tangent space: meters, radians,
     * seconds, the odometry scale's own unit, and for intrinsics a share of the entry when that is above one, since the focal lengths
     * and the principal point are hundreds of pixels
     */
    double calculateMaximumDifference(const gtsam::Values &first, const gtsam::Values &second) {
        double maximumDifference = 0;
        for (const gtsam::Key key : first.keys()) {
            gtsam::Vector difference = first.at(key).localCoordinates_(second.at(key));
            if (gtsam::Symbol(key).chr() == 'k')
                difference = difference.cwiseQuotient(first.at<CameraModel::Intrinsics>(key).cwiseAbs().cwiseMax(1.0));
            maximumDifference = std::max(maximumDifference, difference.cwiseAbs().maxCoeff());
        }
        return maximumDifference;
    }

    /**
     * Whether removing the keys from the Bayes tree removes nothing else. It follows what ISAM2::marginalizeLeaves does with each key,
     * on its own, apart from the helper the smoother asks: a clique whose frontal variables all go is removed with its whole subtree,
     * and from a clique that stays, its first frontal variables go, with the subtree of every child that depends on one of them.
     */
    bool removesNothingElse(const gtsam::ISAM2 &isam, const gtsam::KeyVector &keys) {
        const std::set<gtsam::Key> leafKeys(keys.begin(), keys.end());
        const std::function<bool(const gtsam::ISAM2::sharedClique &)> isSubtreeInside = [&](const gtsam::ISAM2::sharedClique &clique) {
            for (const gtsam::Key frontal : clique->conditional()->frontals())
                if (leafKeys.count(frontal) == 0)
                    return false;
            for (const gtsam::ISAM2::sharedClique &child : clique->children)
                if (!isSubtreeInside(child))
                    return false;
            return true;
        };

        for (const gtsam::Key key : leafKeys) {
            if (isam.nodes().find(key) == isam.nodes().end())
                return false;
            gtsam::ISAM2::sharedClique clique = isam[key];
            while (clique->parent() != nullptr && leafKeys.count(clique->parent()->conditional()->front()) > 0)
                clique = clique->parent();

            const auto frontals = clique->conditional()->frontals();
            const bool isWholeCliqueRemoved = std::all_of(frontals.begin(), frontals.end(), [&](gtsam::Key frontal) {
                return leafKeys.count(frontal) > 0;
            });
            if (isWholeCliqueRemoved) {
                if (!isSubtreeInside(clique))
                    return false;
                continue;
            }
            bool hasKeptFrontal = false;
            for (const gtsam::Key frontal : frontals) {
                if (leafKeys.count(frontal) == 0)
                    hasKeptFrontal = true;
                else if (hasKeptFrontal)
                    return false;
            }
            for (const gtsam::ISAM2::sharedClique &child : clique->children) {
                const auto parents = child->conditional()->parents();
                const bool dependsOnRemovedKey = std::any_of(parents.begin(), parents.end(), [&](gtsam::Key parent) {
                    return leafKeys.count(parent) > 0;
                });
                if (dependsOnRemovedKey && !isSubtreeInside(child))
                    return false;
            }
        }
        return true;
    }

    /**
     * The smoother, with GTSAM's fixed-lag smoother beside it. Both get every update, the same factors and values, and after each one
     * their graphs and solutions are compared. The localizer reads only the smoother, so nothing GTSAM's computes changes what either
     * gets next.
     */
    class ComparedSmoother : public OrderedFixedLagSmoother {
    public:
        ComparedSmoother(double smootherLag, const gtsam::ISAM2Params &parameters, Comparison &comparison, size_t updatesPerCovarianceCheck)
                : OrderedFixedLagSmoother(smootherLag, parameters), reference(smootherLag, parameters), comparison(comparison),
                  updatesPerCovarianceCheck(updatesPerCovarianceCheck) {
        }

        void update(const gtsam::NonlinearFactorGraph &newFactors, const gtsam::Values &newTheta, const KeyTimestampMap &timestamps) override {
            OrderedFixedLagSmoother::update(newFactors, newTheta, timestamps);

            // GTSAM's smoother removes every key whose timestamp is old, so the keys that are not poses get the newest time again
            // with every update.
            KeyTimestampMap referenceTimestamps = timestamps;
            for (const auto &[key, timeSeconds] : timestamps) {
                latestTimeSeconds = std::max(latestTimeSeconds, timeSeconds);
                if (!isPose(key))
                    persistentKeys.insert(key);
            }
            for (const gtsam::Key key : persistentKeys)
                referenceTimestamps[key] = latestTimeSeconds;
            reference.update(newFactors, newTheta, referenceTimestamps);

            comparison.updateCount++;
            if (getISAM2Result().batchReorderTriggered)
                comparison.batchUpdateCount++;
            if (getUpdateSummary().hasMovedExpiringPosesToLeaves)
                comparison.movedToLeavesCount++;
            if (!::testing::Test::HasFailure())
                compare();
        }

    protected:
        void marginalize(const gtsam::KeyVector &leafKeys) override {
            EXPECT_TRUE(removesNothingElse(getISAM2(), leafKeys)) << "update " << comparison.updateCount + 1 << " removes poses that are not leaves";
            comparison.marginalizedPoseCount += leafKeys.size();
            OrderedFixedLagSmoother::marginalize(leafKeys);
        }

    private:
        void compare() {
            const gtsam::ISAM2 &isam = getISAM2(), &referenceIsam = reference.getISAM2();
            const std::string where = "update " + std::to_string(comparison.updateCount);

            // A wrong prediction is not an error of the smoother, which then only orders worse, but it means iSAM2's rule changed.
            // Without persistent variables the smoother predicts nothing.
            if (!persistentKeys.empty())
                ASSERT_EQ(getUpdateSummary().isBatchPredicted, getISAM2Result().batchReorderTriggered) << where;
            ASSERT_EQ(0u, getUpdateSummary().postponedPoseCount) << where;

            const gtsam::KeyVector keys = isam.getLinearizationPoint().keys();
            ASSERT_EQ(referenceIsam.getLinearizationPoint().keys(), keys) << where;
            ASSERT_EQ(referenceIsam.getFactorsUnsafe().nrFactors(), isam.getFactorsUnsafe().nrFactors()) << where;
            // The slots of removed factors are used again: nrFactors() leaves empty slots out, so only their number shows a graph that grows.
            comparison.largestFactorCount = std::max(comparison.largestFactorCount, isam.getFactorsUnsafe().nrFactors());
            ASSERT_LE(isam.getFactorsUnsafe().size(), comparison.largestFactorCount + comparison.largestFactorCount / 4 + 20) << where;
            // Every variable has a clique and a timestamp, and nothing else has: a pose left behind by a wrong removal has not.
            ASSERT_EQ(keys.size(), isam.nodes().size()) << where;
            ASSERT_EQ(keys.size(), getTimestamps().size()) << where;
            for (const gtsam::Key key : keys)
                ASSERT_EQ(1u, getTimestamps().count(key)) << where << ", " << gtsam::DefaultKeyFormatter(key);
            comparison.largestVariableCount = std::max(comparison.largestVariableCount, keys.size());

            const gtsam::Values estimate = calculateEstimate(), referenceEstimate = reference.calculateEstimate();
            const gtsam::Key newestPoseKey = *std::max_element(keys.begin(), keys.end(), [](gtsam::Key first, gtsam::Key second) {
                return isPose(first) ? isPose(second) && first < second : isPose(second);
            });
            const double estimateDifference = calculateMaximumDifference(estimate, referenceEstimate);
            const double newestPoseDifference =
                    estimate.at(newestPoseKey).localCoordinates_(referenceEstimate.at(newestPoseKey)).cwiseAbs().maxCoeff();
            const double solutionDifference = calculateMaximumDifference(solveFully(isam), solveFully(referenceIsam));
            comparison.maximumEstimateDifference = std::max(comparison.maximumEstimateDifference, estimateDifference);
            comparison.maximumNewestPoseDifference = std::max(comparison.maximumNewestPoseDifference, newestPoseDifference);
            comparison.maximumSolutionDifference = std::max(comparison.maximumSolutionDifference, solutionDifference);
            ASSERT_LT(estimateDifference, MAXIMUM_ESTIMATE_DIFFERENCE) << where;
            ASSERT_LT(newestPoseDifference, MAXIMUM_SOLUTION_DIFFERENCE) << where;
            ASSERT_LT(solutionDifference, MAXIMUM_SOLUTION_DIFFERENCE) << where;

            if (comparison.updateCount % updatesPerCovarianceCheck != 0)
                return;
            comparison.covarianceCheckCount++;
            for (const gtsam::Key key : keys) {
                const gtsam::Matrix covariance = isam.marginalCovariance(key), referenceCovariance = referenceIsam.marginalCovariance(key);
                const gtsam::Vector standardDeviations = referenceCovariance.diagonal().cwiseSqrt();
                const double covarianceDifference =
                        (covariance - referenceCovariance).cwiseQuotient(standardDeviations * standardDeviations.transpose()).cwiseAbs().maxCoeff();
                comparison.maximumCovarianceDifference = std::max(comparison.maximumCovarianceDifference, covarianceDifference);
                ASSERT_LT(covarianceDifference, MAXIMUM_COVARIANCE_DIFFERENCE) << where << ", " << gtsam::DefaultKeyFormatter(key);
            }
        }

        gtsam::IncrementalFixedLagSmoother reference;
        Comparison &comparison;
        const size_t updatesPerCovarianceCheck;
        std::set<gtsam::Key> persistentKeys;
        double latestTimeSeconds = -INFINITY;
    };

    /**
     * @return the batches of the scenario. They do not depend on the localizer that receives them, so a plain one does.
     */
    std::vector<CycleBatch> createBatches(const ScenarioConfig &scenario) {
        ScenarioConfig recordedScenario = scenario;
        recordedScenario.shouldRecordBatches = true;
        return Simulation::run(recordedScenario, Simulation::createLocalizerConfig(recordedScenario)).batches;
    }

    /**
     * Runs the scenario's batches through a core whose smoother is compared with GTSAM's after every update, and fails the test if
     * the core throws or the two differ.
     */
    Comparison runCompared(const std::string &name, const ScenarioConfig &scenario, const LocalizerConfig &config,
                           size_t updatesPerCovarianceCheck = 20) {
        Comparison comparison;
        LocalizerCore core(config, std::nullopt, [&](double smootherLagSeconds, const gtsam::ISAM2Params &parameters) {
            return std::make_unique<ComparedSmoother>(smootherLagSeconds, parameters, comparison, updatesPerCovarianceCheck);
        });

        for (const CycleBatch &batch : createBatches(scenario)) {
            std::vector<FrameReport> frameReports;
            try {
                core.process(batch, frameReports);
            } catch (const std::exception &exception) {
                ADD_FAILURE() << name << ": the core threw at cycle " << batch.cycleID << ": " << exception.what();
                break;
            }
            for (const FrameReport &report : frameReports) {
                comparison.acceptedFrameCount += report.decision == FrameDecision::ACCEPTED ? 1 : 0;
                comparison.tooOldFrameCount += report.decision == FrameDecision::REJECTED_TOO_OLD ? 1 : 0;
            }
            if (::testing::Test::HasFailure())
                break;
        }

        std::printf("[%s] %zu updates (%zu whole-graph, %zu moved expiring poses to the leaves), %zu poses removed, up to %zu variables; "
                    "%d frames accepted, %d too old; max difference: solution %.3g, estimate %.3g (newest pose %.3g), covariance %.3g (%zu checks)\n",
                    name.c_str(), comparison.updateCount, comparison.batchUpdateCount, comparison.movedToLeavesCount,
                    comparison.marginalizedPoseCount, comparison.largestVariableCount, comparison.acceptedFrameCount, comparison.tooOldFrameCount,
                    comparison.maximumSolutionDifference, comparison.maximumEstimateDifference, comparison.maximumNewestPoseDifference,
                    comparison.maximumCovarianceDifference,
                    comparison.covarianceCheckCount);
        EXPECT_GT(comparison.acceptedFrameCount, 0) << name;
        EXPECT_GT(comparison.marginalizedPoseCount, 0u) << name;
        EXPECT_GT(comparison.covarianceCheckCount, 0u) << name;
        return comparison;
    }

    /** One of the localizer's modes: what it estimates besides the robot's pose. */
    struct Mode {
        std::string name;
        std::function<void(ScenarioConfig &)> setUpScenario;
        std::function<void(LocalizerConfig &)> setUpLocalizer;
    };

    /** Names the mode in a failed test's message. */
    void PrintTo(const Mode &mode, std::ostream *stream) {
        *stream << mode.name;
    }

    std::vector<Mode> createModes() {
        return {
                {"FixedMap", [](ScenarioConfig &) {}, [](LocalizerConfig &) {}},
                {"Tags", [](ScenarioConfig &) {}, [](LocalizerConfig &config) { config.tagEstimation = TagEstimationConfig::createLearn(); }},
                {"Mount", [](ScenarioConfig &) {},
                        [](LocalizerConfig &config) { config.cameras.begin()->second.mountMode = EstimationMode::ESTIMATED; }},
                {"Intrinsics", [](ScenarioConfig &) {},
                        [](LocalizerConfig &config) { config.cameras.begin()->second.intrinsicsMode = EstimationMode::ESTIMATED; }},
                {"TimeOffset", [](ScenarioConfig &scenario) { scenario.cameras.front().clockOffsetSeconds = 0.015; },
                        [](LocalizerConfig &config) { config.cameras.begin()->second.timeOffsetMode = EstimationMode::ESTIMATED; }},
                {"OdometryScale", [](ScenarioConfig &scenario) { scenario.odometryScaleError = 0.03; },
                        [](LocalizerConfig &config) {
                            config.odometryScaleMode = EstimationMode::ESTIMATED;
                            config.odometryScalePriorStandardDeviation = 0.05;
                        }},
        };
    }

    Comparison runMode(const Mode &mode, double durationSeconds, size_t updatesPerCovarianceCheck) {
        ScenarioConfig scenario = Simulation::createDefaultScenario();
        scenario.durationSeconds = durationSeconds;
        mode.setUpScenario(scenario);
        LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
        mode.setUpLocalizer(config);
        return runCompared(mode.name, scenario, config, updatesPerCovarianceCheck);
    }

    /**
     * A reset 0.3 m from the truth, uncertain enough for the first frames to pass the gate, and no frame for the first 2 seconds: the
     * whole window then moves 0.3 m at once, which is past the relinearization threshold of every pose in it, the expiring ones too.
     */
    void setUpWrongResetBeforeTheFirstFrame(ScenarioConfig &scenario) {
        scenario.resets[0].error = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0.3, 0, 0));
        scenario.resets[0].standardDeviations = {0.5, 0.5, 0.001, 0.001, 0.001, 0.1};
        scenario.blackouts = {{0, 2.0}};
    }

    class SmootherComparisonTest : public ::testing::TestWithParam<Mode> {
    };
}

/**
 * Half a minute in each mode, which fills the window fifteen times over.
 */
TEST_P(SmootherComparisonTest, matchesGtsamSmoother) {
    runMode(GetParam(), 30, 20);
}

/**
 * Ten minutes in each mode, on request (--gtest_also_run_disabled_tests --gtest_filter=*TenMinutes*).
 */
TEST_P(SmootherComparisonTest, DISABLED_MatchesGtsamSmootherForTenMinutes) {
    runMode(GetParam(), 600, 100);
}

INSTANTIATE_TEST_SUITE_P(Modes, SmootherComparisonTest, ::testing::ValuesIn(createModes()),
                         [](const ::testing::TestParamInfo<Mode> &info) { return info.param.name; });

/**
 * A slow pose grid makes each pose's clique large next to the window, and on a fresh start no tag has been seen, so the first frames
 * tie many tags to few poses.
 */
TEST(SmootherComparisonTest, matchesWithFewPosesAndManyUnseenTags) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 15;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.poseKeyRateHertz = 20;
    config.tagEstimation = TagEstimationConfig::createLearnFull();
    ASSERT_GE(config.tags.size(), 30u);

    runCompared("few poses, many unseen tags", scenario, config);
}

/**
 * The two together: when the first frame moves the whole window, the poses are all relinearized, and so re-eliminated, while the
 * unseen tags keep them under the share of the graph from which iSAM2 re-eliminates all of it. The update then orders poses that no
 * new factor touches, among them the ones about to expire.
 */
TEST(SmootherComparisonTest, matchesAfterAWrongResetWithFewPosesAndManyUnseenTags) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 15;
    setUpWrongResetBeforeTheFirstFrame(scenario);
    for (const int relinearizeSkip : {1, 10}) {
        LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
        config.poseKeyRateHertz = 20;
        config.relinearizeSkip = relinearizeSkip;
        config.tagEstimation = TagEstimationConfig::createLearnFull();

        runCompared("wrong reset, few poses, many unseen tags, relinearize skip " + std::to_string(relinearizeSkip), scenario, config);
    }
}

TEST(SmootherComparisonTest, matchesAfterAWrongResetWithAFixedMap) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 15;
    setUpWrongResetBeforeTheFirstFrame(scenario);

    runCompared("wrong reset, fixed map", scenario, Simulation::createLocalizerConfig(scenario));
}

TEST(SmootherComparisonTest, matchesAfterAWrongResetWithEstimatedTags) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 15;
    setUpWrongResetBeforeTheFirstFrame(scenario);
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tagEstimation = TagEstimationConfig::createLearnFull();

    runCompared("wrong reset, estimated tags", scenario, config);
}

/**
 * Relinearization is then checked on every update, so every update may re-eliminate variables that no new factor touches.
 */
TEST(SmootherComparisonTest, matchesWhenEveryUpdateRelinearizes) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 15;
    setUpWrongResetBeforeTheFirstFrame(scenario);
    for (const bool hasEstimatedTags : {false, true}) {
        LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
        config.relinearizeSkip = 1;
        if (hasEstimatedTags)
            config.tagEstimation = TagEstimationConfig::createLearnFull();

        runCompared(hasEstimatedTags ? "relinearize every update, estimated tags" : "relinearize every update, fixed map", scenario, config);
    }
}

/**
 * Frames that arrive almost a whole window late attach to the oldest poses the core still accepts, just before they expire. Some
 * arrive too late, which shows that the rest are at the margin.
 */
TEST(SmootherComparisonTest, matchesWithFramesAtTheWindowMargin) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 8;
    for (const bool hasEstimatedTags : {false, true}) {
        LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
        if (hasEstimatedTags)
            config.tagEstimation = TagEstimationConfig::createLearn();
        for (SimulatedCamera::Config &camera : scenario.cameras) {
            camera.meanLatencySeconds = config.smootherLagSeconds - 0.06;
            camera.latencyJitterSeconds = 0.04;
        }

        const Comparison comparison = runCompared(hasEstimatedTags ? "late frames, estimated tags" : "late frames, fixed map", scenario, config);

        EXPECT_GT(comparison.tooOldFrameCount, 0);
    }
}

/**
 * An update interval of many pose periods makes every update add, and expire, that many poses at once.
 */
TEST(SmootherComparisonTest, matchesWhenUpdatesExpireSeveralPosesAtOnce) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 30;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tagEstimation = TagEstimationConfig::createLearn();
    config.estimationUpdateIntervalSeconds = 0.3;
    ASSERT_GT(config.estimationUpdateIntervalSeconds, 10 / config.poseKeyRateHertz);

    runCompared("several poses per update", scenario, config);
}
