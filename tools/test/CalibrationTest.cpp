#include "Benchmark.h"
#include "Calibration.h"
#include "TagsCalibration.h"
#include "Validation.h"

#include <gtest/gtest.h>

#include <cmath>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;

namespace {
    /**
     * @return a run's estimate of a quantity with a prior centered on zero: what the data said (its information and value), added to the
     * prior's information
     */
    Estimate createEstimate(const gtsam::Vector &priorStandardDeviations, const gtsam::Vector &dataInformation, const gtsam::Vector &dataValue) {
        const gtsam::Vector priorInformation = priorStandardDeviations.array().square().inverse().matrix();
        const gtsam::Vector posteriorInformation = priorInformation + dataInformation;
        Estimate estimate;
        estimate.covariance = posteriorInformation.cwiseInverse().asDiagonal();
        estimate.value = dataInformation.cwiseProduct(dataValue).cwiseQuotient(posteriorInformation);
        estimate.priorStandardDeviations = priorStandardDeviations;
        estimate.priorValue = gtsam::Vector::Zero(priorStandardDeviations.size());
        return estimate;
    }
}

/**
 * Every segment's run held the same prior, so their combination must count it once: five segments that each learned almost nothing (a
 * standard deviation 0.95 of the prior's) do not combine into a tightened value, as counting the prior five times would make them.
 */
TEST(CalibrationTest, theSharedPriorIsCountedOnceWhenSegmentsAreCombined) {
    const gtsam::Vector1 prior(0.1);
    const double dataInformation = 1 / (0.095 * 0.095) - 1 / (0.1 * 0.1);
    const std::vector<Estimate> estimates(5, createEstimate(prior, gtsam::Vector1(dataInformation), gtsam::Vector1(0)));

    const Estimate combined = combineEstimates(estimates);

    EXPECT_NEAR(1 / std::sqrt(1 / (0.1 * 0.1) + 5 * dataInformation), std::sqrt(combined.covariance(0, 0)), 1e-9) << "0.0806, not 0.0425";
    EXPECT_FALSE(isTightened(combined.covariance, combined.priorStandardDeviations));
}

/**
 * The combined value is the data's, with the prior once: two folds whose data both say 1, with three times the prior's information each,
 * combine to 6/7 (the prior's 1 and the data's 6), not to their shrunken 3/4. One estimate alone is itself.
 */
TEST(CalibrationTest, theCombinedValueIsTheDatasWithThePriorOnce) {
    const Estimate fold = createEstimate(gtsam::Vector1(1), gtsam::Vector1(3), gtsam::Vector1(1));
    ASSERT_NEAR(0.75, fold.value(0), 1e-12);

    const Estimate combined = combineEstimates({fold, fold});
    const Estimate alone = combineEstimates({fold});

    EXPECT_NEAR(6.0 / 7, combined.value(0), 1e-9);
    EXPECT_NEAR(1.0 / 7, combined.covariance(0, 0), 1e-9);
    EXPECT_NEAR(fold.value(0), alone.value(0), 1e-12);
    EXPECT_NEAR(fold.covariance(0, 0), alone.covariance(0, 0), 1e-12);
}

/**
 * The prior pulls every fold toward the same start, so folds compared by their posteriors look closer than they are; and an axis the data
 * did not tell is the prior in both, which must not count as agreeing. Two folds whose data say +1 and -1 along x, with three times the
 * prior's information, and nothing along y: a chi-square of 6 (the data's) for 1 degree of freedom, not 4.5 for 2.
 */
TEST(CalibrationTest, foldsAreComparedByWhatTheDataAloneSaid) {
    const gtsam::Vector2 prior(1, 1);
    const Estimate first = createEstimate(prior, gtsam::Vector2(3, 0), gtsam::Vector2(1, 0));
    const Estimate second = createEstimate(prior, gtsam::Vector2(3, 0), gtsam::Vector2(-1, 0));

    const Consistency consistency = checkConsistency(std::vector<Estimate>{first, second});

    ASSERT_TRUE(consistency.isChecked);
    EXPECT_NEAR(6, consistency.chiSquare, 1e-9);
    EXPECT_EQ(1, consistency.degreesOfFreedom);
    // Folds whose well-determined directions do not overlap cannot be compared at all.
    const Estimate alongY = createEstimate(prior, gtsam::Vector2(0, 3), gtsam::Vector2(0, 1));
    EXPECT_FALSE(checkConsistency(std::vector<Estimate>{first, alongY}).isChecked);
}

TEST(CalibrationTest, posesAreComparedByWhatTheDataAloneSaidToo) {
    const gtsam::Vector6 prior = gtsam::Vector6::Constant(0.1);
    Estimate estimate;
    estimate.covariance = (gtsam::Vector6::Constant(0.01 * 0.01)).asDiagonal();
    estimate.priorStandardDeviations = prior;
    estimate.value = gtsam::Vector6::Zero();
    estimate.priorPose = gtsam::Pose3();
    const gtsam::Pose3 first(gtsam::Rot3(), gtsam::Point3(0.005, 0, 0)), second(gtsam::Rot3(), gtsam::Point3(-0.005, 0, 0));
    const gtsam::Pose3 far(gtsam::Rot3(), gtsam::Point3(0.08, 0, 0));

    const Consistency agreeing = checkConsistency(std::vector<std::pair<gtsam::Pose3, Estimate>>{{first, estimate}, {second, estimate}});
    const Consistency disagreeing = checkConsistency(std::vector<std::pair<gtsam::Pose3, Estimate>>{{first, estimate}, {far, estimate}});

    EXPECT_TRUE(agreeing.isConsistent) << agreeing.chiSquare;
    EXPECT_EQ(6, agreeing.degreesOfFreedom);
    EXPECT_FALSE(disagreeing.isConsistent) << disagreeing.chiSquare;
}

/**
 * The 99th percentile is the value with 99% of the cycles at or below it: for 150 cycles, the second slowest, not the slowest.
 */
TEST(CalibrationTest, percentilesAreByTheNearestRank) {
    std::vector<double> values;
    for (int i = 1; i <= 150; i++)
        values.push_back(i);
    EXPECT_DOUBLE_EQ(149, findPercentile(values, 0.99));
    values.resize(100);
    EXPECT_DOUBLE_EQ(99, findPercentile(values, 0.99));
    EXPECT_DOUBLE_EQ(50, findPercentile(values, 0.5));
}

/**
 * The average gauge's alignment moves every tag of the map, the held one too, so their geometry relative to each other is kept.
 */
TEST(CalibrationTest, theAverageGaugeMovesTheHeldTagWithTheOthers) {
    TagsCalibrationResult tags;
    const gtsam::Pose3 offset(gtsam::Rot3::Yaw(0.01), gtsam::Point3(0.02, -0.03, 0));
    const std::vector<std::pair<int, gtsam::Point3>> layout = {{1, {0, 0, 0.5}}, {2, {4, 0, 0.5}}, {3, {4, 3, 0.5}}, {4, {0, 3, 0.5}}};
    for (const auto &[tagID, position] : layout) {
        TagCalibration &tag = tags.tags[tagID];
        tag.tagID = tagID;
        tag.start = gtsam::Pose3(gtsam::Rot3(), position);
        tag.value = offset * tag.start;
        tag.isSeen = tagID != 1;
        tag.isTightened = tagID != 1;
        tag.isHeld = tagID == 1;
    }

    alignToLayoutAverage(tags);

    for (const auto &[tagID, tag] : tags.tags) {
        EXPECT_LT(tag.start.between(tag.value).translation().norm(), 1e-9) << "tag " << tagID;
        EXPECT_TRUE(tags.map.tags.at(tagID).fieldToTag.equals(tag.value, 1e-12)) << "tag " << tagID;
    }
}
