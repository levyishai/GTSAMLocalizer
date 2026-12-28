/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/CameraModel.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <array>
#include <cmath>

using gtsamlocalizer::CameraModel;

namespace {
    constexpr double NUMERICAL_DERIVATIVE_STEP = 1e-6;
    constexpr double PI = 3.14159265358979323846;

    CameraModel::Intrinsics createDistortedIntrinsics() {
        CameraModel::Intrinsics intrinsics;
        intrinsics << 910.5, 905.25, 812.3, 588.7,
                0.051, -0.103, 0.0011, -0.0007, 0.021, 0.012, -0.004, 0.0013;
        return intrinsics;
    }

    /**
     * The 4 corners of a 6.5 inch tag in the tag frame (x out of the tag's face, y left, z up), in PhotonLib's order.
     * PhotonLib's TargetModel puts point 0 at (0, -width / 2, -height / 2), which a camera facing the tag sees at the bottom left,
     * and the detected corners go counter-clockwise from there in the image.
     */
    std::array<Eigen::Vector3d, 4> createTagCornersInTagFrame() {
        const double halfSizeMeters = 6.5 * 0.0254 / 2;
        return {
                Eigen::Vector3d(0, -halfSizeMeters, -halfSizeMeters),
                Eigen::Vector3d(0, halfSizeMeters, -halfSizeMeters),
                Eigen::Vector3d(0, halfSizeMeters, halfSizeMeters),
                Eigen::Vector3d(0, -halfSizeMeters, halfSizeMeters)
        };
    }
}

/**
 * The expected pixels are tag 8's corners as PhotonVision 2026.3.4's simulation (PhotonCameraSim, which projects with OpenCV) reported them,
 * averaged over 4443 frames of a simulation log, so the simulated pixel noise (0.19 px per frame) averages out to about 0.003 px.
 * The robot stood 2 meters in front of tag 8 in the 2026 Rebuilt welded field, facing it, with the camera at the robot's center
 * (an identity robot-to-camera transform), and the simulated camera had no distortion.
 */
TEST(CameraModelTest, projectionMatchesPhotonSimDetectionOfTag8) {
    const Eigen::Isometry3d fieldToTag = Eigen::Translation3d(12.2710194, 3.4312352, 1.12395) *
                                         Eigen::Quaterniond(-0.7071067811865475, 0, 0, 0.7071067811865476);
    const Eigen::Isometry3d fieldToCamera = Eigen::Translation3d(12.2710194, 1.4312352, 0) *
                                            Eigen::AngleAxisd(PI / 2, Eigen::Vector3d::UnitZ());
    const double cameraMatrix[9] = {890.4106452843935, 0, 799.5, 0, 890.2250270552325, 599.5, 0, 0, 1};
    const double distortionCoefficients[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    const CameraModel cameraModel(CameraModel::createIntrinsics(cameraMatrix, distortionCoefficients));
    const std::array<Eigen::Vector2d, 4> photonSimCorners = {
            Eigen::Vector2d(762.747076, 135.957484),
            Eigen::Vector2d(836.252825, 135.962484),
            Eigen::Vector2d(836.251063, 62.471057),
            Eigen::Vector2d(762.749485, 62.468722)
    };
    const std::array<Eigen::Vector3d, 4> cornersInTagFrame = createTagCornersInTagFrame();

    for (int i = 0; i < 4; i++) {
        const Eigen::Vector3d cornerInCameraFrame = fieldToCamera.inverse() * fieldToTag * cornersInTagFrame[i];
        const Eigen::Vector2d pixel = cameraModel.project(CameraModel::toOpticalFrame(cornerInCameraFrame));

        EXPECT_NEAR(photonSimCorners[i].x(), pixel.x(), 0.02) << "corner " << i;
        EXPECT_NEAR(photonSimCorners[i].y(), pixel.y(), 0.02) << "corner " << i;
    }
}

/**
 * The expected pixels come from OpenCV 4.10.0's Calib3d.projectPoints (the copy WPILib 2026 bundles), with a zero rotation and translation,
 * the intrinsics below, and these points. The points are exact in 32 bit floats, because OpenCV's Java binding takes float points,
 * and OpenCV returns float pixels, so the tolerance covers float rounding.
 */
TEST(CameraModelTest, distortedProjectionMatchesOpenCV) {
    const CameraModel cameraModel(createDistortedIntrinsics());
    const std::array<std::pair<Eigen::Vector3d, Eigen::Vector2d>, 5> pointsAndOpenCVPixels = {{
            {Eigen::Vector3d(0.375, -0.25, 2.0), Eigen::Vector2d(983.189392, 475.459747)},
            {Eigen::Vector3d(-0.75, 0.5, 1.5), Eigen::Vector2d(355.214417, 891.873718)},
            {Eigen::Vector3d(1.25, 0.875, 1.75), Eigen::Vector2d(1450.029297, 1033.630615)},
            {Eigen::Vector3d(-1.125, -0.8125, 1.25), Eigen::Vector2d(45.234138, 39.693695)},
            {Eigen::Vector3d(0.0625, 0.03125, 4.0), Eigen::Vector2d(826.526489, 595.772644)}
    }};

    for (const auto &[point, openCVPixel] : pointsAndOpenCVPixels) {
        const Eigen::Vector2d pixel = cameraModel.project(point);

        EXPECT_NEAR(openCVPixel.x(), pixel.x(), 1e-3) << "point " << point.transpose();
        EXPECT_NEAR(openCVPixel.y(), pixel.y(), 1e-3) << "point " << point.transpose();
    }
}

TEST(CameraModelTest, opticalFrameAxesMatchOpenCV) {
    EXPECT_TRUE(CameraModel::toOpticalFrame(Eigen::Vector3d(1, 0, 0)).isApprox(Eigen::Vector3d(0, 0, 1)));
    EXPECT_TRUE(CameraModel::toOpticalFrame(Eigen::Vector3d(0, 1, 0)).isApprox(Eigen::Vector3d(-1, 0, 0)));
    EXPECT_TRUE(CameraModel::toOpticalFrame(Eigen::Vector3d(0, 0, 1)).isApprox(Eigen::Vector3d(0, -1, 0)));
}

TEST(CameraModelTest, zeroDistortionIsAPinholeProjection) {
    CameraModel::Intrinsics intrinsics = CameraModel::Intrinsics::Zero();
    intrinsics.head<4>() << 900, 880, 800, 600;
    const CameraModel cameraModel(intrinsics);
    const Eigen::Vector3d point(0.3, -0.2, 2.5);

    const Eigen::Vector2d pixel = cameraModel.project(point);

    EXPECT_NEAR(900 * 0.3 / 2.5 + 800, pixel.x(), 1e-9);
    EXPECT_NEAR(880 * -0.2 / 2.5 + 600, pixel.y(), 1e-9);
}

TEST(CameraModelTest, jacobianByPointMatchesNumericalDerivative) {
    const CameraModel cameraModel(createDistortedIntrinsics());
    const Eigen::Vector3d point(0.41, -0.27, 1.9);
    CameraModel::PointJacobian analyticJacobian;
    cameraModel.project(point, &analyticJacobian);

    for (int i = 0; i < 3; i++) {
        Eigen::Vector3d step = Eigen::Vector3d::Zero();
        step[i] = NUMERICAL_DERIVATIVE_STEP;
        const Eigen::Vector2d numericalColumn = (cameraModel.project(point + step) - cameraModel.project(point - step)) / (2 * NUMERICAL_DERIVATIVE_STEP);

        EXPECT_NEAR(numericalColumn.x(), analyticJacobian(0, i), 1e-4) << "column " << i;
        EXPECT_NEAR(numericalColumn.y(), analyticJacobian(1, i), 1e-4) << "column " << i;
    }
}

TEST(CameraModelTest, jacobianByIntrinsicsMatchesNumericalDerivative) {
    const CameraModel::Intrinsics intrinsics = createDistortedIntrinsics();
    const Eigen::Vector3d point(0.41, -0.27, 1.9);
    CameraModel::IntrinsicsJacobian analyticJacobian;
    CameraModel(intrinsics).project(point, nullptr, &analyticJacobian);

    for (int i = 0; i < CameraModel::INTRINSICS_DIMENSION; i++) {
        CameraModel::Intrinsics step = CameraModel::Intrinsics::Zero();
        step[i] = NUMERICAL_DERIVATIVE_STEP;
        const Eigen::Vector2d numericalColumn = (CameraModel(intrinsics + step).project(point) - CameraModel(intrinsics - step).project(point)) /
                                                (2 * NUMERICAL_DERIVATIVE_STEP);

        EXPECT_NEAR(numericalColumn.x(), analyticJacobian(0, i), 1e-4) << "column " << i;
        EXPECT_NEAR(numericalColumn.y(), analyticJacobian(1, i), 1e-4) << "column " << i;
    }
}

TEST(CameraModelTest, onlyPointsInFrontAndInsideTheViewLimitCanBeProjected) {
    const double maximumNormalizedRadius = 1.5;

    EXPECT_TRUE(CameraModel::canProject(Eigen::Vector3d(0, 0, 1), maximumNormalizedRadius));
    EXPECT_TRUE(CameraModel::canProject(Eigen::Vector3d(1.4, 0, 1), maximumNormalizedRadius));
    EXPECT_FALSE(CameraModel::canProject(Eigen::Vector3d(1.6, 0, 1), maximumNormalizedRadius));
    EXPECT_FALSE(CameraModel::canProject(Eigen::Vector3d(0, 0, -1), maximumNormalizedRadius));
    EXPECT_FALSE(CameraModel::canProject(Eigen::Vector3d(0, 0, 0), maximumNormalizedRadius));
}

/**
 * With k1 = 0.05, k2 = -0.08 and k3 = 0.01 (the generic simulator rig), the distorted radius r (1 + k1 r^2 + k2 r^4 + k3 r^6) stops growing
 * where its derivative 1 + 3 k1 r^2 + 5 k2 r^4 + 7 k3 r^6 reaches zero, at r = 1.56288 (57 degrees off the axis). Past it the polynomial
 * folds back, and a point 84 degrees off the axis would project about 6e7 pixels away. Without distortion the limit is the 80 degree cap.
 */
TEST(CameraModelTest, viewLimitIsWhereTheDistortionFoldsBack) {
    CameraModel::Intrinsics intrinsics;
    intrinsics << 910, 910, 640, 400, 0.05, -0.08, 0.0005, -0.0003, 0.01, 0, 0, 0;

    EXPECT_NEAR(1.56288, CameraModel::calculateMaximumNormalizedRadius(intrinsics), 2e-3);

    intrinsics.tail<8>().setZero();
    EXPECT_DOUBLE_EQ(std::tan(80 * PI / 180), CameraModel::calculateMaximumNormalizedRadius(intrinsics));
}
