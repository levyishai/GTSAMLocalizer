/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/simulator/FieldLayout.h"
#include "gtsamlocalizer/simulator/Random.h"
#include "gtsamlocalizer/simulator/SimulatedCamera.h"
#include "gtsamlocalizer/simulator/Simulation.h"
#include "gtsamlocalizer/simulator/Trajectory.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <vector>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::simulator;

namespace {
    constexpr double PI = 3.14159265358979323846;
}

/**
 * The same OpenCV 4.10.0 projectPoints reference values as the core's CameraModel test, so the simulator's own projection is checked
 * against OpenCV independently of the core's. The camera sits at the field's origin looking along +x (optical z), so a point given in the
 * optical frame as (x, y, z) is at field (z, -x, -y).
 */
TEST(SimulatedCameraTest, projectionMatchesOpenCV) {
    SimulatedCamera::Config camera;
    camera.intrinsics << 910.5, 905.25, 812.3, 588.7, 0.051, -0.103, 0.0011, -0.0007, 0.021, 0.012, -0.004, 0.0013;
    const std::array<std::pair<Eigen::Vector3d, Eigen::Vector2d>, 5> opticalPointsAndOpenCVPixels = {{
            {Eigen::Vector3d(0.375, -0.25, 2.0), Eigen::Vector2d(983.189392, 475.459747)},
            {Eigen::Vector3d(-0.75, 0.5, 1.5), Eigen::Vector2d(355.214417, 891.873718)},
            {Eigen::Vector3d(1.25, 0.875, 1.75), Eigen::Vector2d(1450.029297, 1033.630615)},
            {Eigen::Vector3d(-1.125, -0.8125, 1.25), Eigen::Vector2d(45.234138, 39.693695)},
            {Eigen::Vector3d(0.0625, 0.03125, 4.0), Eigen::Vector2d(826.526489, 595.772644)}
    }};

    for (const auto &[opticalPoint, openCVPixel] : opticalPointsAndOpenCVPixels) {
        const gtsam::Point3 fieldPoint(opticalPoint.z(), -opticalPoint.x(), -opticalPoint.y());
        const Eigen::Vector2d pixel = SimulatedCamera::projectPoint(camera, gtsam::Pose3(), fieldPoint).value();

        EXPECT_NEAR(openCVPixel.x(), pixel.x(), 1e-3);
        EXPECT_NEAR(openCVPixel.y(), pixel.y(), 1e-3);
    }
}

TEST(SimulatedCameraTest, detectionMatchesPhotonSimDetectionOfTag8) {
    const FieldLayout layout = FieldLayout::load(Simulation::getDataPath(Simulation::DEFAULT_LAYOUT_FILE_NAME));
    SimulatedCamera::Config camera;
    camera.intrinsics << 890.4106452843935, 890.2250270552325, 799.5, 599.5, 0, 0, 0, 0, 0, 0, 0, 0;
    camera.widthPixels = 1600;
    camera.heightPixels = 1200;
    const gtsam::Pose3 robotPose(gtsam::Rot3::Yaw(PI / 2), gtsam::Point3(12.2710194, 1.4312352, 0));
    const Eigen::Vector2d photonSimCorners[4] = {{762.747076, 135.957484}, {836.252825, 135.962484}, {836.251063, 62.471057}, {762.749485, 62.468722}};

    const auto corners = SimulatedCamera::detectTag(camera, robotPose, layout.tags.at(8));

    ASSERT_TRUE(corners.has_value());
    for (int i = 0; i < 4; i++) {
        EXPECT_NEAR(photonSimCorners[i].x(), corners.value()[i].x(), 0.02);
        EXPECT_NEAR(photonSimCorners[i].y(), corners.value()[i].y(), 0.02);
    }
}

TEST(SimulatedCameraTest, tagsFacingAwayAreNotDetected) {
    const FieldLayout layout = FieldLayout::load(Simulation::getDataPath(Simulation::DEFAULT_LAYOUT_FILE_NAME));
    SimulatedCamera::Config camera;
    camera.intrinsics << 890, 890, 640, 400, 0, 0, 0, 0, 0, 0, 0, 0;
    // Behind tag 8 (which faces -y), looking at its back.
    const gtsam::Pose3 robotPose(gtsam::Rot3::Yaw(-PI / 2), gtsam::Point3(12.2710194, 5.4312352, 1.0));

    EXPECT_FALSE(SimulatedCamera::detectTag(camera, robotPose, layout.tags.at(8)).has_value());
}

/**
 * The rig's angles are WPILib's Rotation3d(roll, pitch, yaw). Camera 2 of the generic rig faces back-left (yaw 150 degrees), is tilted 20
 * degrees up (pitch -20 degrees) and is mounted upside down (roll 180 degrees).
 */
TEST(SimulatedCameraTest, loadsRigInWPILibConventions) {
    const std::vector<SimulatedCamera::Config> cameras = SimulatedCamera::loadRig(Simulation::getDataPath(Simulation::GENERIC_CAMERA_RIG_FILE_NAME));
    const double tiltRadians = 20 * PI / 180, yawRadians = 150 * PI / 180;
    const gtsam::Point3 expectedForward(std::cos(tiltRadians) * std::cos(yawRadians), std::cos(tiltRadians) * std::sin(yawRadians), std::sin(tiltRadians));
    const gtsam::Point3 expectedUp(std::sin(tiltRadians) * std::cos(yawRadians), std::sin(tiltRadians) * std::sin(yawRadians), -std::cos(tiltRadians));

    ASSERT_EQ(4u, cameras.size());
    const SimulatedCamera::Config &camera = cameras[2];
    EXPECT_EQ(2, camera.cameraID);
    EXPECT_TRUE(gtsam::assert_equal(gtsam::Point3(-0.30, 0.25, 0.35), camera.robotToCamera.translation(), 1e-12));
    EXPECT_TRUE(gtsam::assert_equal(expectedForward, camera.robotToCamera.rotation().r1(), 1e-12));
    EXPECT_TRUE(gtsam::assert_equal(expectedUp, camera.robotToCamera.rotation().r3(), 1e-12));
    EXPECT_EQ(1280, camera.widthPixels);
    EXPECT_DOUBLE_EQ(0.05, camera.intrinsics[4]);
    EXPECT_DOUBLE_EQ(0.017, camera.firstCaptureTimeSeconds);
    EXPECT_DOUBLE_EQ(0.5, camera.pixelNoiseStandardDeviation);
}

TEST(FieldLayoutTest, loads2026Layout) {
    const FieldLayout layout = FieldLayout::load(Simulation::getDataPath(Simulation::DEFAULT_LAYOUT_FILE_NAME));

    EXPECT_EQ(32u, layout.tags.size());
    EXPECT_NEAR(16.541, layout.lengthMeters, 1e-9);
    EXPECT_NEAR(8.069, layout.widthMeters, 1e-9);
    EXPECT_NEAR(-PI / 2, layout.tags.at(8).fieldToTag.rotation().yaw(), 1e-9);
}

TEST(TrajectoryTest, odometryCannotSeeAShift) {
    const Trajectory trajectory(Trajectory::Config(), {{5.0, 0.5, -0.3, 0.2}});

    const gtsam::Pose3 trueMotion = trajectory.getTruePose(6.0).between(trajectory.getTruePose(6.5));
    const gtsam::Pose3 smoothMotion = trajectory.getSmoothPose(6.0).between(trajectory.getSmoothPose(6.5));
    const double jumpMeters = (trajectory.getTruePose(5.0).translation() - trajectory.getSmoothPose(5.0).translation()).norm();

    EXPECT_TRUE(gtsam::assert_equal(smoothMotion, trueMotion, 1e-9));
    EXPECT_NEAR(std::hypot(0.5, 0.3), jumpMeters, 1e-9);
}

TEST(RandomTest, sameSeedGivesSameNumbersAndNormalsHaveTheRightSpread) {
    Random first(42), second(42);
    double sumOfSquares = 0;
    const int sampleCount = 200000;
    for (int i = 0; i < sampleCount; i++) {
        const double value = first.normal(2.0);
        ASSERT_EQ(value, second.normal(2.0));
        sumOfSquares += value * value;
    }

    EXPECT_NEAR(2.0, std::sqrt(sumOfSquares / sampleCount), 0.02);
}
