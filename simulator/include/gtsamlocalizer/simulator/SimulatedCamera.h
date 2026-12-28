/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "gtsamlocalizer/LocalizerConfig.h"
#include "gtsamlocalizer/LocalizerTypes.h"

#include <gtsam/geometry/Pose3.h>

#include <array>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::simulator {
    /**
     * A simulated AprilTag camera. Its projection is written separately from the core's reprojection factor, so a convention mistake in one
     * cannot hide behind the same mistake in the other, and the tests check it against OpenCV on its own.
     */
    class SimulatedCamera {
    public:
        struct Config {
            int cameraID = 0;
            /** In WPILib's camera frame (x forward, y left, z up), like robot code. */
            gtsam::Pose3 robotToCamera;
            /** {fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6} */
            Eigen::Matrix<double, 12, 1> intrinsics = Eigen::Matrix<double, 12, 1>::Zero();
            int widthPixels = 1280;
            int heightPixels = 800;
            double framesPerSecond = 30;
            double firstCaptureTimeSeconds = 0;
            double meanLatencySeconds = 0.035;
            double latencyJitterSeconds = 0.01;
            /**
             * How much later than its reported capture time the camera really captures each frame, as from a clock offset. The localizer's
             * camera time offset estimates it.
             */
            double clockOffsetSeconds = 0;
            /**
             * The standard deviation of each frame's own timing error: how far, at random, its reported capture time is from the moment
             * it really shows, as with a real camera's exposure and clock. Its own random numbers, so zero leaves every other value as it was.
             */
            double captureTimeStandardDeviationSeconds = 0;
            double pixelNoiseStandardDeviation = 0.5;
            double maximumTagDistanceMeters = 6.0;
            double minimumTagEdgePixels = 12;
            /**
             * The normalized radius (tangent of the angle from the optical axis) beyond which the lens sees nothing. A real lens has a
             * field of view, while its distortion polynomial folds back past the image and would map points outside the view into it.
             */
            double maximumNormalizedRadius = std::numeric_limits<double>::infinity();
        };

        /**
         * Loads cameras from a CSV with one camera per line, in the columns: cameraID, x, y, z (meters), roll, pitch, yaw (degrees, as in
         * WPILib's Rotation3d constructor), widthPixels, heightPixels, fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6, framesPerSecond,
         * firstCaptureTimeSeconds, meanLatencySeconds, latencyJitterSeconds, pixelNoiseStandardDeviation. Lines that start with # are comments.
         * Each camera's field of view ends where its distortion stops growing with the radius, and at 80 degrees from the axis at most.
         */
        static std::vector<Config> loadRig(const std::string &csvPath);

        /**
         * Projects a point in the field to a distorted pixel, as an OpenCV camera at the given pose would see it.
         *
         * @return the pixel, or nothing if the point is behind the camera
         */
        static std::optional<Eigen::Vector2d> projectPoint(const Config &config, const gtsam::Pose3 &fieldToCamera, const gtsam::Point3 &pointInField);

        /**
         * @return the tag's 4 corner pixels, in PhotonVision's order, without noise, or nothing if the camera cannot detect the tag
         */
        static std::optional<std::array<Eigen::Vector2d, 4>> detectTag(const Config &config, const gtsam::Pose3 &fieldToRobot, const TagConfig &tag);

        /**
         * @return the 4 corners of a square tag in its own frame (x out of the face, y left, z up), in PhotonLib's TargetModel order
         */
        static std::array<gtsam::Point3, 4> getCornersInTagFrame(double sizeMeters);
    };
}
