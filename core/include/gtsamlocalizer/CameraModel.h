/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include <Eigen/Core>

namespace gtsamlocalizer {
    /**
     * A pinhole camera with OpenCV's 8 coefficient rational lens distortion model, which is the model PhotonVision calibrates.
     * <p>
     * Points are given in OpenCV's optical frame: x right, y down, z forward, in meters.
     * Pixels have their origin at the top left of the image, with u going right and v going down.
     * The projection includes the distortion, so it maps a point straight to the distorted pixel the camera reports.
     */
    class CameraModel {
    public:
        static constexpr int INTRINSICS_DIMENSION = 12;
        static constexpr double MINIMUM_DEPTH_METERS = 1e-3;
        /**
         * The largest normalized radius (the tangent of the angle from the optical axis) any camera is projected to: 80 degrees.
         * Beyond it the lens model means nothing, even without distortion.
         */
        static constexpr double MAXIMUM_NORMALIZED_RADIUS = 5.671281819617707;

        /**
         * The intrinsics in the order {fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6}.
         * The focal lengths and principal point are in pixels. The distortion coefficients are in OpenCV's order.
         */
        using Intrinsics = Eigen::Matrix<double, INTRINSICS_DIMENSION, 1>;
        using PointJacobian = Eigen::Matrix<double, 2, 3>;
        using IntrinsicsJacobian = Eigen::Matrix<double, 2, INTRINSICS_DIMENSION>;

        /**
         * Creates intrinsics from a camera matrix and distortion coefficients in the layout PhotonVision publishes them.
         *
         * @param cameraMatrix           the 3 by 3 camera matrix, in row-major order
         * @param distortionCoefficients the 8 distortion coefficients, in OpenCV's order
         * @return the intrinsics
         */
        static Intrinsics createIntrinsics(const double cameraMatrix[9], const double distortionCoefficients[8]);

        /**
         * Converts a point from the WPILib camera frame (x forward, y left, z up) to OpenCV's optical frame (x right, y down, z forward).
         * The robot-to-camera transforms in robot code use the WPILib frame, while the projection uses the optical frame.
         *
         * @param pointInCameraFrame the point in the WPILib camera frame
         * @return the same point in the optical frame
         */
        static Eigen::Vector3d toOpticalFrame(const Eigen::Vector3d &pointInCameraFrame);

        /**
         * @return the rotation that converts a point from the WPILib camera frame to the optical frame
         */
        static Eigen::Matrix3d getCameraToOpticalRotation();

        explicit CameraModel(const Intrinsics &intrinsics);

        /**
         * Projects a point in the optical frame to a distorted pixel.
         * The distortion is applied to the normalized point (x / z, y / z), exactly as OpenCV's projectPoints does.
         *
         * @param pointInOpticalFrame   the point, which must be in front of the camera
         * @param jacobianWrtPoint      if not null, set to the derivative of the pixel by the point
         * @param jacobianWrtIntrinsics if not null, set to the derivative of the pixel by the intrinsics
         * @return the pixel {u, v}
         */
        Eigen::Vector2d project(const Eigen::Vector3d &pointInOpticalFrame,
                                PointJacobian *jacobianWrtPoint = nullptr,
                                IntrinsicsJacobian *jacobianWrtIntrinsics = nullptr) const;

        /**
         * Projects two points in the optical frame simultaneously. Uses 128-bit FP64 NEON SIMD on AArch64 and a portable scalar
         * path on other architectures, producing results identical to two calls to {@link project} within IEEE-754 FMA rounding.
         */
        void project2(const Eigen::Vector3d &point0, const Eigen::Vector3d &point1,
                      Eigen::Vector2d &pixel0, Eigen::Vector2d &pixel1,
                      PointJacobian *jacobianWrtPoint0 = nullptr,
                      PointJacobian *jacobianWrtPoint1 = nullptr,
                      IntrinsicsJacobian *jacobianWrtIntrinsics0 = nullptr,
                      IntrinsicsJacobian *jacobianWrtIntrinsics1 = nullptr) const;

        /**
         * Finds how far from the optical axis the lens model can be used. A distortion polynomial fitted to the image only describes the lens
         * inside the image: further out, the distorted radius stops growing and folds back, so a point far outside the view would project
         * into the image, or to an absurd pixel. The limit is where the distorted radius stops growing, and at most
         * {@link MAXIMUM_NORMALIZED_RADIUS}.
         *
         * @param intrinsics the camera's intrinsics
         * @return the largest normalized radius that can be projected
         */
        static double calculateMaximumNormalizedRadius(const Intrinsics &intrinsics);

        /**
         * @param pointInOpticalFrame     the point
         * @param maximumNormalizedRadius the camera's limit, from {@link calculateMaximumNormalizedRadius}
         * @return whether the point is in front of the camera and inside the part of the view the lens model describes
         */
        static bool canProject(const Eigen::Vector3d &pointInOpticalFrame, double maximumNormalizedRadius);

        const Intrinsics &getIntrinsics() const;

    private:
        Intrinsics intrinsics;
    };
}
