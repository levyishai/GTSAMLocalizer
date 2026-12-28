/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/BatchedReprojectionFactor.h"

#include <gtsam/base/numericalDerivative.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

using gtsamlocalizer::BatchedReprojectionFactor;
using gtsamlocalizer::CameraModel;
using gtsamlocalizer::FactorSlot;
using gtsamlocalizer::ReprojectionFactor;

namespace {
    constexpr double PI = 3.14159265358979323846;
    constexpr double TAG_HALF_SIZE_METERS = 0.08255;
    const gtsam::Key POSE_KEY = gtsam::symbol_shorthand::X(0);
    const gtsam::Key MOUNT_KEY = gtsam::symbol_shorthand::C(0);
    const gtsam::Key INTRINSICS_KEY = gtsam::symbol_shorthand::K(0);
    const gtsam::Key TIME_OFFSET_KEY = gtsam::symbol_shorthand::D(0);

    gtsam::Key getTagKey(size_t tagIndex) {
        return gtsam::symbol_shorthand::L(tagIndex);
    }

    const std::array<Eigen::Vector3d, 4> CORNERS_IN_TAG_FRAME = {
            Eigen::Vector3d(0, -TAG_HALF_SIZE_METERS, -TAG_HALF_SIZE_METERS),
            Eigen::Vector3d(0, TAG_HALF_SIZE_METERS, -TAG_HALF_SIZE_METERS),
            Eigen::Vector3d(0, TAG_HALF_SIZE_METERS, TAG_HALF_SIZE_METERS),
            Eigen::Vector3d(0, -TAG_HALF_SIZE_METERS, TAG_HALF_SIZE_METERS)
    };

    /** Which of a frame's quantities are variables of the factors. */
    struct VariableSlots {
        bool tags = false;
        bool mount = false;
        bool intrinsics = false;
        bool timeOffset = false;
    };

    /**
     * One camera frame: the robot looks along +x at tags that face it, and every detected corner is off its prediction by a fraction of a
     * pixel, except one that is off by tens of pixels, so both branches of the Huber loss are used.
     */
    struct Frame {
        gtsam::Pose3 fieldToKeyRobot = gtsam::Pose3(gtsam::Rot3::Ypr(0.12, 0.01, -0.02), gtsam::Point3(2.0, 1.5, 0.02));
        std::vector<gtsam::Pose3> fieldToTags;
        gtsam::Pose3 robotToCamera = gtsam::Pose3(gtsam::Rot3::Ypr(0.05, -0.15, 0.02), gtsam::Point3(0.25, -0.1, 0.45));
        gtsam::Pose3 keyToCapture = gtsam::Pose3(gtsam::Rot3::Yaw(0.01), gtsam::Point3(0.03, -0.01, 0));
        gtsam::Vector6 captureVelocity = (gtsam::Vector6() << 0, 0, 0.3, 1.2, -0.2, 0).finished();
        CameraModel::Intrinsics intrinsics;
        double maximumNormalizedRadius = 0;
        double timeOffsetSeconds = 0.004;
        double pixelStandardDeviation = 1.2;
        double huberThreshold = 1.345;
        /** The detected corners of each tag. Those of a tag the camera cannot see are never compared with a prediction. */
        std::vector<std::array<Eigen::Vector2d, 4>> pixels;

        Frame(size_t tagCount, double timeOffsetSeconds) : timeOffsetSeconds(timeOffsetSeconds) {
            const std::array<gtsam::Pose3, 3> tagPoses = {
                    gtsam::Pose3(gtsam::Rot3::Yaw(PI), gtsam::Point3(5.0, 1.8, 1.1)),
                    gtsam::Pose3(gtsam::Rot3::Yaw(PI + 0.3), gtsam::Point3(5.2, 0.6, 0.9)),
                    gtsam::Pose3(gtsam::Rot3::Yaw(PI - 0.4), gtsam::Point3(4.5, 3.0, 1.3))
            };
            fieldToTags.assign(tagPoses.begin(), tagPoses.begin() + tagCount);
            intrinsics << 900, 905, 640, 400, -0.05, 0.02, 0.001, -0.001, 0.005, 0.01, -0.002, 0.0;
            maximumNormalizedRadius = CameraModel::calculateMaximumNormalizedRadius(intrinsics);
            for (size_t tag = 0; tag < fieldToTags.size(); tag++) {
                pixels.emplace_back();
                for (int corner = 0; corner < 4; corner++) {
                    const bool isOutlier = tag == 0 && corner == 2;
                    const Eigen::Vector2d offset = isOutlier ? Eigen::Vector2d(25.0, -12.0)
                                                             : Eigen::Vector2d(0.3 * (corner + 1) - 0.7, 0.5 - 0.2 * corner * (tag + 1.0));
                    pixels.back()[corner] = predict(tag, corner).value() + offset;
                }
            }
        }

        ReprojectionFactor::Measurement createMeasurement(size_t tag, int corner) const {
            ReprojectionFactor::Measurement measurement;
            if (tag < pixels.size())
                measurement.pixel = pixels[tag][corner];
            measurement.cornerInTagFrame = CORNERS_IN_TAG_FRAME[corner];
            measurement.keyToCapture = keyToCapture;
            measurement.captureVelocity = captureVelocity;
            measurement.maximumNormalizedRadius = maximumNormalizedRadius;
            return measurement;
        }

        std::optional<Eigen::Vector2d> predict(size_t tag, int corner) const {
            return ReprojectionFactor::predictPixel(fieldToKeyRobot, createMeasurement(tag, corner), fieldToTags[tag], robotToCamera,
                                                    intrinsics, timeOffsetSeconds);
        }

        /**
         * Adds a tag the camera cannot see, with detected corners that mean nothing.
         */
        void addTagBehindTheCamera() {
            fieldToTags.emplace_back(gtsam::Rot3::Yaw(0), gtsam::Point3(-1.0, 1.5, 1.0));
            pixels.push_back({Eigen::Vector2d(300, 200), Eigen::Vector2d(340, 200), Eigen::Vector2d(340, 160), Eigen::Vector2d(300, 160)});
        }

        FactorSlot<gtsam::Pose3> getTagSlot(size_t tag, const VariableSlots &slots) const {
            return slots.tags ? FactorSlot<gtsam::Pose3>::variable(getTagKey(tag)) : FactorSlot<gtsam::Pose3>::constant(fieldToTags[tag]);
        }

        FactorSlot<gtsam::Pose3> getMountSlot(const VariableSlots &slots) const {
            return slots.mount ? FactorSlot<gtsam::Pose3>::variable(MOUNT_KEY) : FactorSlot<gtsam::Pose3>::constant(robotToCamera);
        }

        FactorSlot<CameraModel::Intrinsics> getIntrinsicsSlot(const VariableSlots &slots) const {
            return slots.intrinsics ? FactorSlot<CameraModel::Intrinsics>::variable(INTRINSICS_KEY)
                                    : FactorSlot<CameraModel::Intrinsics>::constant(intrinsics);
        }

        FactorSlot<double> getTimeOffsetSlot(const VariableSlots &slots) const {
            return slots.timeOffset ? FactorSlot<double>::variable(TIME_OFFSET_KEY) : FactorSlot<double>::constant(timeOffsetSeconds);
        }

        gtsam::Values createValues(const VariableSlots &slots) const {
            gtsam::Values values;
            values.insert(POSE_KEY, fieldToKeyRobot);
            if (slots.tags)
                for (size_t tag = 0; tag < fieldToTags.size(); tag++)
                    values.insert(getTagKey(tag), fieldToTags[tag]);
            if (slots.mount)
                values.insert(MOUNT_KEY, robotToCamera);
            if (slots.intrinsics)
                values.insert(INTRINSICS_KEY, intrinsics);
            if (slots.timeOffset)
                values.insert(TIME_OFFSET_KEY, timeOffsetSeconds);
            return values;
        }

        /**
         * @return one factor per corner, with the Huber loss as a robust noise model: what the batched factor replaces
         */
        gtsam::NonlinearFactorGraph createCornerFactors(const VariableSlots &slots) const {
            const gtsam::SharedNoiseModel cornerNoise = gtsam::noiseModel::Robust::Create(
                    gtsam::noiseModel::mEstimator::Huber::Create(huberThreshold),
                    gtsam::noiseModel::Isotropic::Sigma(2, pixelStandardDeviation));
            gtsam::NonlinearFactorGraph graph;
            for (size_t tag = 0; tag < fieldToTags.size(); tag++)
                for (int corner = 0; corner < 4; corner++)
                    graph.emplace_shared<ReprojectionFactor>(POSE_KEY, createMeasurement(tag, corner), getTagSlot(tag, slots), getMountSlot(slots),
                                                             getIntrinsicsSlot(slots), getTimeOffsetSlot(slots), cornerNoise);
            return graph;
        }

        /**
         * @return the batched factors as the localizer builds them: one per tag whose pose is a variable, with its corners in the tag
         * frame, or one for all the tags when their poses are constants, with the corners already in the field frame
         */
        gtsam::NonlinearFactorGraph createBatchedFactors(const VariableSlots &slots) const {
            gtsam::NonlinearFactorGraph graph;
            std::vector<BatchedReprojectionFactor::Corner> fieldCorners;
            for (size_t tag = 0; tag < fieldToTags.size(); tag++) {
                std::vector<BatchedReprojectionFactor::Corner> tagCorners;
                for (int corner = 0; corner < 4; corner++) {
                    tagCorners.push_back({CORNERS_IN_TAG_FRAME[corner], pixels[tag][corner]});
                    fieldCorners.push_back({fieldToTags[tag].transformFrom(CORNERS_IN_TAG_FRAME[corner]), pixels[tag][corner]});
                }
                if (slots.tags)
                    graph.emplace_shared<BatchedReprojectionFactor>(
                            POSE_KEY, keyToCapture, captureVelocity, maximumNormalizedRadius, BatchedReprojectionFactor::Noise{pixelStandardDeviation, huberThreshold, 0},
                            getTagSlot(tag, slots), getMountSlot(slots), getIntrinsicsSlot(slots), getTimeOffsetSlot(slots), tagCorners);
            }
            if (!slots.tags)
                graph.emplace_shared<BatchedReprojectionFactor>(
                        POSE_KEY, keyToCapture, captureVelocity, maximumNormalizedRadius, BatchedReprojectionFactor::Noise{pixelStandardDeviation, huberThreshold, 0},
                        FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()), getMountSlot(slots), getIntrinsicsSlot(slots),
                        getTimeOffsetSlot(slots), fieldCorners);
            return graph;
        }
    };

    /**
     * Checks that the batched factors are the per-corner factors' sum: the same error, and the same normal equations (A^T A and A^T b),
     * which is all a solver takes from a linearized factor. The entries of A^T A differ by orders of magnitude between the keys (a pose, a
     * time offset, the intrinsics), so each is compared relative to the largest.
     *
     * @param expectedRows the rows of each linearized batched factor: two per corner, or the keys' columns when that is fewer
     */
    void expectSameAsCornerFactors(const Frame &frame, const VariableSlots &slots, size_t expectedRows) {
        const gtsam::Values values = frame.createValues(slots);
        const gtsam::NonlinearFactorGraph cornerFactors = frame.createCornerFactors(slots);
        const gtsam::NonlinearFactorGraph batchedFactors = frame.createBatchedFactors(slots);
        const gtsam::Ordering ordering(values.keys());

        const double cornerError = cornerFactors.error(values);
        EXPECT_NEAR(cornerError, batchedFactors.error(values), 1e-12 * std::max(1.0, cornerError));

        const gtsam::GaussianFactorGraph::shared_ptr linearBatchedFactors = batchedFactors.linearize(values);
        for (const gtsam::GaussianFactor::shared_ptr &factor : *linearBatchedFactors)
            EXPECT_EQ(expectedRows, std::dynamic_pointer_cast<gtsam::JacobianFactor>(factor)->rows());

        const auto [cornerInformation, cornerInformationVector] = cornerFactors.linearize(values)->hessian(ordering);
        const auto [batchedInformation, batchedInformationVector] = linearBatchedFactors->hessian(ordering);
        EXPECT_TRUE(gtsam::assert_equal(cornerInformation, batchedInformation, 1e-12 * cornerInformation.cwiseAbs().maxCoeff()));
        // A^T b is small where the corners' residuals cancel, so it is compared relative to the size of A times the size of b.
        EXPECT_TRUE(gtsam::assert_equal(cornerInformationVector, batchedInformationVector,
                                        1e-12 * std::sqrt(cornerInformation.diagonal().maxCoeff() * 2 * cornerError)));
    }

    /**
     * @return every corner's residual in standard deviations, from the prediction alone, with no Jacobian and no factor
     */
    gtsam::Vector calculateWhitenedResiduals(const Frame &frame) {
        gtsam::Vector residuals(static_cast<Eigen::Index>(frame.fieldToTags.size()) * 8);
        for (size_t tag = 0; tag < frame.fieldToTags.size(); tag++)
            for (int corner = 0; corner < 4; corner++)
                residuals.segment<2>(static_cast<Eigen::Index>(tag) * 8 + corner * 2) =
                        (frame.predict(tag, corner).value() - frame.pixels[tag][corner]) / frame.pixelStandardDeviation;
        return residuals;
    }
}

TEST(BatchedReprojectionFactorTest, matchesCornerFactorsWithVariableIntrinsicsAndTimeOffset) {
    // One tag: 8 rows for 19 columns, kept as they are. Three tags: 24 rows, compressed to 19.
    expectSameAsCornerFactors(Frame(1, 0.004), VariableSlots{false, false, true, true}, 8);
    expectSameAsCornerFactors(Frame(3, 0.004), VariableSlots{false, false, true, true}, 19);
}

TEST(BatchedReprojectionFactorTest, matchesCornerFactorsWithEverySlotVariable) {
    expectSameAsCornerFactors(Frame(2, 0.004), VariableSlots{true, true, true, true}, 8);
}

TEST(BatchedReprojectionFactorTest, matchesCornerFactorsWithFixedTagsOfOneFrame) {
    expectSameAsCornerFactors(Frame(2, 0.004), VariableSlots{}, 6);
    expectSameAsCornerFactors(Frame(3, 0.004), VariableSlots{}, 6);
}

TEST(BatchedReprojectionFactorTest, matchesCornerFactorsWhenCompressedOverTwoKeys) {
    expectSameAsCornerFactors(Frame(2, 0.004), VariableSlots{false, true, false, false}, 12);
}

/**
 * With a variable mount or time offset, the factor cannot fold the capture and the mount into one transform when it is built.
 */
TEST(BatchedReprojectionFactorTest, matchesCornerFactorsWithFixedTagsAndVariableTimeOffset) {
    expectSameAsCornerFactors(Frame(2, 0.004), VariableSlots{false, false, false, true}, 7);
    expectSameAsCornerFactors(Frame(2, 0.004), VariableSlots{false, true, false, true}, 13);
}

/**
 * A time offset of exactly zero skips the correction by the velocity, both as a constant and as a variable's value.
 */
TEST(BatchedReprojectionFactorTest, matchesCornerFactorsWithZeroTimeOffset) {
    expectSameAsCornerFactors(Frame(2, 0), VariableSlots{}, 6);
    expectSameAsCornerFactors(Frame(2, 0), VariableSlots{false, true, false, false}, 12);
    expectSameAsCornerFactors(Frame(2, 0), VariableSlots{false, false, false, true}, 7);
    expectSameAsCornerFactors(Frame(1, 0), VariableSlots{true, false, false, false}, 8);
}

/**
 * A corner out of view keeps its constant error and has no gradient, among corners in view, in a compressed factor and in one that is not.
 */
TEST(BatchedReprojectionFactorTest, matchesCornerFactorsWithCornersOutOfView) {
    Frame frame(2, 0.004);
    frame.addTagBehindTheCamera();
    ASSERT_FALSE(frame.predict(2, 0).has_value());

    expectSameAsCornerFactors(frame, VariableSlots{}, 6);
    expectSameAsCornerFactors(frame, VariableSlots{false, true, true, true}, 24);
    expectSameAsCornerFactors(frame, VariableSlots{true, false, false, false}, 8);
}

/**
 * Checks the factor's own Jacobians, of every key, against numerical derivatives of the prediction. Every corner is inside the Huber
 * threshold and the factor has fewer rows than columns, so its linearization is the whitened Jacobian itself, row for row.
 */
TEST(BatchedReprojectionFactorTest, jacobiansMatchNumericalDerivatives) {
    Frame frame(1, 0.004);
    frame.pixels[0][2] = frame.predict(0, 2).value() + Eigen::Vector2d(0.6, -0.2);
    const VariableSlots slots{true, true, true, true};
    const gtsam::Values values = frame.createValues(slots);
    const gtsam::GaussianFactor::shared_ptr linearFactor = frame.createBatchedFactors(slots).at(0)->linearize(values);
    const gtsam::JacobianFactor &jacobianFactor = *std::dynamic_pointer_cast<gtsam::JacobianFactor>(linearFactor);

    const gtsam::Matrix numericalRobotPose = gtsam::numericalDerivative11<gtsam::Vector, gtsam::Pose3>([&](const gtsam::Pose3 &pose) {
        Frame changed = frame;
        changed.fieldToKeyRobot = pose;
        return calculateWhitenedResiduals(changed);
    }, frame.fieldToKeyRobot);
    const gtsam::Matrix numericalTagPose = gtsam::numericalDerivative11<gtsam::Vector, gtsam::Pose3>([&](const gtsam::Pose3 &pose) {
        Frame changed = frame;
        changed.fieldToTags[0] = pose;
        return calculateWhitenedResiduals(changed);
    }, frame.fieldToTags[0]);
    const gtsam::Matrix numericalMount = gtsam::numericalDerivative11<gtsam::Vector, gtsam::Pose3>([&](const gtsam::Pose3 &pose) {
        Frame changed = frame;
        changed.robotToCamera = pose;
        return calculateWhitenedResiduals(changed);
    }, frame.robotToCamera);
    const gtsam::Matrix numericalIntrinsics = gtsam::numericalDerivative11<gtsam::Vector, CameraModel::Intrinsics>([&](const CameraModel::Intrinsics &intrinsics) {
        Frame changed = frame;
        changed.intrinsics = intrinsics;
        return calculateWhitenedResiduals(changed);
    }, frame.intrinsics);
    const gtsam::Matrix numericalTimeOffset = gtsam::numericalDerivative11<gtsam::Vector, double>([&](const double &timeOffsetSeconds) {
        Frame changed = frame;
        changed.timeOffsetSeconds = timeOffsetSeconds;
        return calculateWhitenedResiduals(changed);
    }, frame.timeOffsetSeconds);

    ASSERT_EQ(8u, jacobianFactor.rows());
    EXPECT_TRUE(gtsam::assert_equal(numericalRobotPose, gtsam::Matrix(jacobianFactor.getA(jacobianFactor.find(POSE_KEY))), 1e-4));
    EXPECT_TRUE(gtsam::assert_equal(numericalTagPose, gtsam::Matrix(jacobianFactor.getA(jacobianFactor.find(getTagKey(0)))), 1e-4));
    EXPECT_TRUE(gtsam::assert_equal(numericalMount, gtsam::Matrix(jacobianFactor.getA(jacobianFactor.find(MOUNT_KEY))), 1e-4));
    EXPECT_TRUE(gtsam::assert_equal(numericalIntrinsics, gtsam::Matrix(jacobianFactor.getA(jacobianFactor.find(INTRINSICS_KEY))), 1e-4));
    EXPECT_TRUE(gtsam::assert_equal(numericalTimeOffset, gtsam::Matrix(jacobianFactor.getA(jacobianFactor.find(TIME_OFFSET_KEY))), 1e-3));
    EXPECT_TRUE(gtsam::assert_equal(gtsam::Vector(-calculateWhitenedResiduals(frame)), gtsam::Vector(jacobianFactor.getb()), 1e-9));
}

/**
 * The gradient of the factor's error is -A^T b of its linearization, whatever the Huber weights and the compression did to A and b, so
 * this checks both against a numerical derivative of error() itself, with an outlier, a corner out of view, and compressed rows.
 */
TEST(BatchedReprojectionFactorTest, errorGradientMatchesNumericalDerivative) {
    Frame frame(2, 0.004);
    frame.addTagBehindTheCamera();
    const VariableSlots slots{false, true, false, true};
    const gtsam::Values values = frame.createValues(slots);
    const gtsam::NonlinearFactor::shared_ptr factor = frame.createBatchedFactors(slots).at(0);
    const gtsam::Ordering ordering({POSE_KEY, MOUNT_KEY, TIME_OFFSET_KEY});
    gtsam::GaussianFactorGraph linearFactors;
    linearFactors.push_back(factor->linearize(values));
    const gtsam::Vector informationVector = linearFactors.hessian(ordering).second;

    const auto calculateError = [&](gtsam::Key key, const auto &value) {
        gtsam::Values changed = values;
        changed.update(key, value);
        return factor->error(changed);
    };
    const gtsam::Matrix numericalRobotPose = gtsam::numericalDerivative11<double, gtsam::Pose3>([&](const gtsam::Pose3 &pose) {
        return calculateError(POSE_KEY, pose);
    }, frame.fieldToKeyRobot);
    const gtsam::Matrix numericalMount = gtsam::numericalDerivative11<double, gtsam::Pose3>([&](const gtsam::Pose3 &pose) {
        return calculateError(MOUNT_KEY, pose);
    }, frame.robotToCamera);
    const gtsam::Matrix numericalTimeOffset = gtsam::numericalDerivative11<double, double>([&](const double &timeOffsetSeconds) {
        return calculateError(TIME_OFFSET_KEY, timeOffsetSeconds);
    }, frame.timeOffsetSeconds);

    ASSERT_EQ(13, informationVector.size());
    const double tolerance = 1e-6 * informationVector.cwiseAbs().maxCoeff();
    EXPECT_TRUE(gtsam::assert_equal(gtsam::Vector(-numericalRobotPose.transpose()), gtsam::Vector(informationVector.head<6>()), tolerance));
    EXPECT_TRUE(gtsam::assert_equal(gtsam::Vector(-numericalMount.transpose()), gtsam::Vector(informationVector.segment<6>(6)), tolerance));
    EXPECT_TRUE(gtsam::assert_equal(gtsam::Vector(-numericalTimeOffset.transpose()), gtsam::Vector(informationVector.tail<1>()), tolerance));
}

TEST(BatchedReprojectionFactorTest, huberThresholdMustBePositive) {
    const Frame frame(1, 0.004);
    const auto createFactor = [&](double huberThreshold) {
        return BatchedReprojectionFactor(
                POSE_KEY, frame.keyToCapture, frame.captureVelocity, frame.maximumNormalizedRadius, BatchedReprojectionFactor::Noise{frame.pixelStandardDeviation, huberThreshold, 0},
                FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()), FactorSlot<gtsam::Pose3>::constant(frame.robotToCamera),
                FactorSlot<CameraModel::Intrinsics>::constant(frame.intrinsics), FactorSlot<double>::constant(0), {});
    };

    EXPECT_THROW(createFactor(0), std::invalid_argument);
    EXPECT_THROW(createFactor(-1), std::invalid_argument);
    EXPECT_NO_THROW(createFactor(1.345));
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
                X(0), keyToCapture, velocity, maxRadius, BatchedReprojectionFactor::Noise{sigma, huberK, 0},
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
                X(0), keyToCapture, velocity, maxRadius, BatchedReprojectionFactor::Noise{sigma, huberK, 0},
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
                X(0), keyToCapture, velocity, maxRadius, BatchedReprojectionFactor::Noise{sigma, huberK, 0},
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
