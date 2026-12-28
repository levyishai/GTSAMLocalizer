/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/ReprojectionFactor.h"

#include <gtsam/base/numericalDerivative.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/Values.h>
#include <gtest/gtest.h>

#include <optional>
#include <string>

using gtsamlocalizer::CameraModel;
using gtsamlocalizer::FactorSlot;
using gtsamlocalizer::ReprojectionFactor;

namespace {
    constexpr double PI = 3.14159265358979323846;

    struct FactorInputs {
        gtsam::Pose3 fieldToKeyRobot = gtsam::Pose3(gtsam::Rot3::Ypr(1.3, 0.02, -0.01), gtsam::Point3(9.8, 2.2, 0.01));
        gtsam::Pose3 fieldToTag = gtsam::Pose3(gtsam::Rot3::Yaw(-PI / 2), gtsam::Point3(10.4, 4.6, 1.1));
        gtsam::Pose3 robotToCamera = gtsam::Pose3(gtsam::Rot3::Ypr(0.2, -0.3, 0.05), gtsam::Point3(0.3, 0.2, 0.4));
        CameraModel::Intrinsics intrinsics;
        double timeOffsetSeconds = 0.012;
        ReprojectionFactor::Measurement measurement;

        FactorInputs() {
            intrinsics << 910.5, 905.25, 640.3, 400.7, 0.051, -0.103, 0.0011, -0.0007, 0.021, 0.012, -0.004, 0.0013;
            measurement.pixel = Eigen::Vector2d(700, 300);
            measurement.cornerInTagFrame = Eigen::Vector3d(0, 0.08255, -0.08255);
            measurement.keyToCapture = gtsam::Pose3(gtsam::Rot3::Yaw(0.01), gtsam::Point3(0.03, -0.01, 0));
            measurement.captureVelocity << 0, 0, 0.8, 2.1, -0.7, 0;
        }
    };

    Eigen::Vector2d predict(const FactorInputs &inputs) {
        return ReprojectionFactor::predictPixel(inputs.fieldToKeyRobot, inputs.measurement, inputs.fieldToTag, inputs.robotToCamera,
                                                inputs.intrinsics, inputs.timeOffsetSeconds).value();
    }
}

TEST(ReprojectionFactorTest, predictionMatchesPhotonSimDetectionOfTag8) {
    FactorInputs inputs;
    inputs.fieldToTag = gtsam::Pose3(gtsam::Rot3::Quaternion(-0.7071067811865475, 0, 0, 0.7071067811865476), gtsam::Point3(12.2710194, 3.4312352, 1.12395));
    inputs.fieldToKeyRobot = gtsam::Pose3(gtsam::Rot3::Yaw(PI / 2), gtsam::Point3(12.2710194, 1.4312352, 0));
    inputs.robotToCamera = gtsam::Pose3();
    inputs.intrinsics.setZero();
    inputs.intrinsics.head<4>() << 890.4106452843935, 890.2250270552325, 799.5, 599.5;
    inputs.timeOffsetSeconds = 0;
    inputs.measurement.keyToCapture = gtsam::Pose3();
    const double half = 6.5 * 0.0254 / 2;
    const Eigen::Vector3d cornersInTagFrame[4] = {{0, -half, -half}, {0, half, -half}, {0, half, half}, {0, -half, half}};
    const Eigen::Vector2d photonSimCorners[4] = {{762.747076, 135.957484}, {836.252825, 135.962484}, {836.251063, 62.471057}, {762.749485, 62.468722}};

    for (int i = 0; i < 4; i++) {
        inputs.measurement.cornerInTagFrame = cornersInTagFrame[i];
        const Eigen::Vector2d pixel = predict(inputs);

        EXPECT_NEAR(photonSimCorners[i].x(), pixel.x(), 0.02) << "corner " << i;
        EXPECT_NEAR(photonSimCorners[i].y(), pixel.y(), 0.02) << "corner " << i;
    }
}

/**
 * Compares every analytic Jacobian of the prediction with a numerical derivative, including the slots that are constants unless their
 * quantity is estimated, so every estimation switch uses math that is checked.
 */
TEST(ReprojectionFactorTest, jacobiansMatchNumericalDerivatives) {
    const FactorInputs inputs;
    ReprojectionFactor::Jacobians jacobians;
    ASSERT_TRUE(ReprojectionFactor::predictPixel(inputs.fieldToKeyRobot, inputs.measurement, inputs.fieldToTag, inputs.robotToCamera,
                                                 inputs.intrinsics, inputs.timeOffsetSeconds, &jacobians).has_value());

    const gtsam::Matrix numericalRobotPose = gtsam::numericalDerivative11<Eigen::Vector2d, gtsam::Pose3>([&](const gtsam::Pose3 &pose) {
        FactorInputs changed = inputs;
        changed.fieldToKeyRobot = pose;
        return predict(changed);
    }, inputs.fieldToKeyRobot);
    const gtsam::Matrix numericalTagPose = gtsam::numericalDerivative11<Eigen::Vector2d, gtsam::Pose3>([&](const gtsam::Pose3 &pose) {
        FactorInputs changed = inputs;
        changed.fieldToTag = pose;
        return predict(changed);
    }, inputs.fieldToTag);
    const gtsam::Matrix numericalMount = gtsam::numericalDerivative11<Eigen::Vector2d, gtsam::Pose3>([&](const gtsam::Pose3 &pose) {
        FactorInputs changed = inputs;
        changed.robotToCamera = pose;
        return predict(changed);
    }, inputs.robotToCamera);
    const gtsam::Matrix numericalIntrinsics = gtsam::numericalDerivative11<Eigen::Vector2d, CameraModel::Intrinsics>([&](const CameraModel::Intrinsics &intrinsics) {
        FactorInputs changed = inputs;
        changed.intrinsics = intrinsics;
        return predict(changed);
    }, inputs.intrinsics);
    const gtsam::Matrix numericalTimeOffset = gtsam::numericalDerivative11<Eigen::Vector2d, double>([&](const double &timeOffsetSeconds) {
        FactorInputs changed = inputs;
        changed.timeOffsetSeconds = timeOffsetSeconds;
        return predict(changed);
    }, inputs.timeOffsetSeconds);

    EXPECT_TRUE(gtsam::assert_equal(numericalRobotPose, gtsam::Matrix(jacobians.robotPose), 1e-4));
    EXPECT_TRUE(gtsam::assert_equal(numericalTagPose, gtsam::Matrix(jacobians.tagPose), 1e-4));
    EXPECT_TRUE(gtsam::assert_equal(numericalMount, gtsam::Matrix(jacobians.robotToCamera), 1e-4));
    EXPECT_TRUE(gtsam::assert_equal(numericalIntrinsics, gtsam::Matrix(jacobians.intrinsics), 1e-4));
    EXPECT_TRUE(gtsam::assert_equal(numericalTimeOffset, gtsam::Matrix(jacobians.timeOffset), 1e-3));
}

/**
 * Builds the factor with every slot as a variable, and checks GTSAM's linearization against numerical derivatives of the factor's error,
 * which checks that the Jacobians are written in the same order as the keys.
 */
TEST(ReprojectionFactorTest, factorWithAllSlotsVariableLinearizesCorrectly) {
    using gtsam::symbol_shorthand::C;
    using gtsam::symbol_shorthand::K;
    using gtsam::symbol_shorthand::L;
    using gtsam::symbol_shorthand::T;
    using gtsam::symbol_shorthand::X;
    const FactorInputs inputs;
    const ReprojectionFactor factor(
            X(1), inputs.measurement,
            FactorSlot<gtsam::Pose3>::variable(L(8)),
            FactorSlot<gtsam::Pose3>::variable(C(0)),
            FactorSlot<CameraModel::Intrinsics>::variable(K(0)),
            FactorSlot<double>::variable(T(0)),
            gtsam::noiseModel::Isotropic::Sigma(2, 1.0));
    gtsam::Values values;
    values.insert(X(1), inputs.fieldToKeyRobot);
    values.insert(L(8), inputs.fieldToTag);
    values.insert(C(0), inputs.robotToCamera);
    values.insert(K(0), inputs.intrinsics);
    values.insert(T(0), inputs.timeOffsetSeconds);

    ASSERT_EQ(5u, factor.keys().size());
    std::vector<gtsam::Matrix> jacobians(5);
    const gtsam::Vector error = factor.unwhitenedError(values, &jacobians);

    EXPECT_TRUE(gtsam::assert_equal(gtsam::Vector(predict(inputs) - inputs.measurement.pixel), error, 1e-9));
    EXPECT_EQ(6, jacobians[0].cols());
    EXPECT_EQ(6, jacobians[1].cols());
    EXPECT_EQ(6, jacobians[2].cols());
    EXPECT_EQ(12, jacobians[3].cols());
    EXPECT_EQ(1, jacobians[4].cols());
    const gtsam::Matrix numericalTimeOffset = gtsam::numericalDerivative11<gtsam::Vector, double>([&](const double &timeOffsetSeconds) {
        gtsam::Values changed = values;
        changed.update(T(0), timeOffsetSeconds);
        return factor.unwhitenedError(changed);
    }, inputs.timeOffsetSeconds);
    EXPECT_TRUE(gtsam::assert_equal(numericalTimeOffset, jacobians[4], 1e-3));
}

/**
 * Asking for some of the Jacobians skips the work of the others, and must change neither the pixel nor the Jacobians asked for.
 */
TEST(ReprojectionFactorTest, selectedJacobiansEqualThoseOfTheFullPrediction) {
    const FactorInputs inputs;
    ReprojectionFactor::Jacobians allJacobians;
    const Eigen::Vector2d pixel = ReprojectionFactor::predictPixel(inputs.fieldToKeyRobot, inputs.measurement, inputs.fieldToTag, inputs.robotToCamera,
                                                                   inputs.intrinsics, inputs.timeOffsetSeconds, &allJacobians).value();
    EXPECT_EQ(pixel, predict(inputs));

    for (uint8_t mask = ReprojectionFactor::JACOBIAN_NONE; mask <= ReprojectionFactor::JACOBIAN_ALL; mask++) {
        SCOPED_TRACE("mask " + std::to_string(mask));
        ReprojectionFactor::Jacobians jacobians;
        const std::optional<Eigen::Vector2d> maskedPixel = ReprojectionFactor::predictPixel(
                inputs.fieldToKeyRobot, inputs.measurement, inputs.fieldToTag, inputs.robotToCamera, inputs.intrinsics, inputs.timeOffsetSeconds,
                &jacobians, mask);

        ASSERT_TRUE(maskedPixel.has_value());
        EXPECT_EQ(pixel, maskedPixel.value());
        if (mask & ReprojectionFactor::JACOBIAN_ROBOT_POSE)
            EXPECT_EQ(allJacobians.robotPose, jacobians.robotPose);
        if (mask & ReprojectionFactor::JACOBIAN_TAG_POSE)
            EXPECT_EQ(allJacobians.tagPose, jacobians.tagPose);
        if (mask & ReprojectionFactor::JACOBIAN_MOUNT)
            EXPECT_EQ(allJacobians.robotToCamera, jacobians.robotToCamera);
        if (mask & ReprojectionFactor::JACOBIAN_INTRINSICS)
            EXPECT_EQ(allJacobians.intrinsics, jacobians.intrinsics);
        if (mask & ReprojectionFactor::JACOBIAN_TIME_OFFSET)
            EXPECT_EQ(allJacobians.timeOffset, jacobians.timeOffset);
    }
}

/**
 * A time offset of exactly zero takes a shorter path, with the same selection of Jacobians.
 */
TEST(ReprojectionFactorTest, selectedJacobiansEqualThoseOfTheFullPredictionWithZeroTimeOffset) {
    FactorInputs inputs;
    inputs.timeOffsetSeconds = 0;
    ReprojectionFactor::Jacobians allJacobians;
    const Eigen::Vector2d pixel = ReprojectionFactor::predictPixel(inputs.fieldToKeyRobot, inputs.measurement, inputs.fieldToTag, inputs.robotToCamera,
                                                                   inputs.intrinsics, inputs.timeOffsetSeconds, &allJacobians).value();
    const uint8_t gateMask = ReprojectionFactor::JACOBIAN_ROBOT_POSE;
    ReprojectionFactor::Jacobians jacobians;

    const std::optional<Eigen::Vector2d> maskedPixel = ReprojectionFactor::predictPixel(
            inputs.fieldToKeyRobot, inputs.measurement, inputs.fieldToTag, inputs.robotToCamera, inputs.intrinsics, inputs.timeOffsetSeconds,
            &jacobians, gateMask);

    ASSERT_TRUE(maskedPixel.has_value());
    EXPECT_EQ(pixel, maskedPixel.value());
    EXPECT_EQ(allJacobians.robotPose, jacobians.robotPose);
}

TEST(ReprojectionFactorTest, cornerOutOfViewHasNoPixelWhateverJacobiansAreSelected) {
    FactorInputs inputs;
    inputs.fieldToKeyRobot = gtsam::Pose3(gtsam::Rot3::Yaw(PI / 2), gtsam::Point3(10.4, 6.6, 0));
    inputs.robotToCamera = gtsam::Pose3();

    for (uint8_t mask = ReprojectionFactor::JACOBIAN_NONE; mask <= ReprojectionFactor::JACOBIAN_ALL; mask++) {
        ReprojectionFactor::Jacobians jacobians;
        EXPECT_FALSE(ReprojectionFactor::predictPixel(inputs.fieldToKeyRobot, inputs.measurement, inputs.fieldToTag, inputs.robotToCamera,
                                                      inputs.intrinsics, inputs.timeOffsetSeconds, &jacobians, mask).has_value());
    }
}

TEST(ReprojectionFactorTest, cornerBehindTheCameraHasNoGradient) {
    FactorInputs inputs;
    // The tag is 2 meters away in -y, and the robot (and its camera) faces +y, away from it.
    inputs.fieldToKeyRobot = gtsam::Pose3(gtsam::Rot3::Yaw(PI / 2), gtsam::Point3(10.4, 6.6, 0));
    const ReprojectionFactor factor(
            gtsam::symbol_shorthand::X(1), inputs.measurement,
            FactorSlot<gtsam::Pose3>::constant(inputs.fieldToTag),
            FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()),
            FactorSlot<CameraModel::Intrinsics>::constant(inputs.intrinsics),
            FactorSlot<double>::constant(0),
            gtsam::noiseModel::Isotropic::Sigma(2, 1.0));
    gtsam::Values values;
    values.insert(gtsam::symbol_shorthand::X(1), inputs.fieldToKeyRobot);
    std::vector<gtsam::Matrix> jacobians(1);

    factor.unwhitenedError(values, &jacobians);

    EXPECT_EQ(6, jacobians[0].cols());
    EXPECT_TRUE(jacobians[0].isZero());
}
