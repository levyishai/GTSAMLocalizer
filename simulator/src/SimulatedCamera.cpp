/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/simulator/SimulatedCamera.h"

#include "Csv.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <stdexcept>

namespace gtsamlocalizer::simulator {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        constexpr double MINIMUM_DEPTH_METERS = 0.05;
        constexpr double IMAGE_EDGE_MARGIN_PIXELS = 2;
        constexpr size_t RIG_COLUMN_COUNT = 26;
        constexpr double MAXIMUM_VIEW_ANGLE_RADIANS = 80 * PI / 180;

        /**
         * Finds where the lens's distorted radius f(r) = r N(r^2) / D(r^2) stops growing, from the sign of its derivative
         * f'(r) = ((N + r N') D - r N D') / D^2, written out here independently of the core's camera model.
         */
        double findFieldOfViewEdge(const Eigen::Matrix<double, 12, 1> &intrinsics) {
            const double k1 = intrinsics[4], k2 = intrinsics[5], k3 = intrinsics[8], k4 = intrinsics[9], k5 = intrinsics[10], k6 = intrinsics[11];
            const double maximumRadius = std::tan(MAXIMUM_VIEW_ANGLE_RADIANS);
            for (double r = 0; r <= maximumRadius; r += 0.002) {
                const double r2 = r * r;
                const double numerator = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
                const double denominator = 1 + k4 * r2 + k5 * r2 * r2 + k6 * r2 * r2 * r2;
                const double numeratorDerivative = 2 * r * (k1 + 2 * k2 * r2 + 3 * k3 * r2 * r2);
                const double denominatorDerivative = 2 * r * (k4 + 2 * k5 * r2 + 3 * k6 * r2 * r2);
                if (denominator <= 0 || (numerator + r * numeratorDerivative) * denominator - r * numerator * denominatorDerivative <= 0)
                    return r;
            }
            return maximumRadius;
        }
    }

    std::vector<SimulatedCamera::Config> SimulatedCamera::loadRig(const std::string &csvPath) {
        std::ifstream file(csvPath);
        if (!file)
            throw std::runtime_error("Cannot open the camera rig " + csvPath);

        std::vector<Config> cameras;
        std::string line;
        while (std::getline(file, line)) {
            if (line.empty() || line[0] == '#')
                continue;

            const std::vector<double> values = parseNumbers(line, ',');
            if (values.size() != RIG_COLUMN_COUNT)
                throw std::runtime_error("Bad camera rig line: " + line);
            Config camera;
            camera.cameraID = static_cast<int>(values[0]);
            camera.robotToCamera = gtsam::Pose3(gtsam::Rot3::Ypr(values[6] * PI / 180, values[5] * PI / 180, values[4] * PI / 180),
                                                gtsam::Point3(values[1], values[2], values[3]));
            camera.widthPixels = static_cast<int>(values[7]);
            camera.heightPixels = static_cast<int>(values[8]);
            for (int i = 0; i < 12; i++)
                camera.intrinsics[i] = values[9 + i];
            camera.framesPerSecond = values[21];
            camera.firstCaptureTimeSeconds = values[22];
            camera.meanLatencySeconds = values[23];
            camera.latencyJitterSeconds = values[24];
            camera.pixelNoiseStandardDeviation = values[25];
            camera.maximumNormalizedRadius = findFieldOfViewEdge(camera.intrinsics);
            cameras.push_back(camera);
        }

        return cameras;
    }

    /**
     * WPILib's camera frame has x forward, y left and z up. OpenCV's optical frame has x right, y down and z forward,
     * so optical = (-y, -z, x). Then OpenCV's rational distortion is applied to the normalized point and the camera matrix maps it to pixels.
     */
    std::optional<Eigen::Vector2d> SimulatedCamera::projectPoint(const Config &config, const gtsam::Pose3 &fieldToCamera, const gtsam::Point3 &pointInField) {
        const gtsam::Point3 pointInCamera = fieldToCamera.transformTo(pointInField);
        const double opticalX = -pointInCamera.y();
        const double opticalY = -pointInCamera.z();
        const double opticalZ = pointInCamera.x();
        if (opticalZ < MINIMUM_DEPTH_METERS)
            return std::nullopt;

        const auto &k = config.intrinsics;
        const double x = opticalX / opticalZ;
        const double y = opticalY / opticalZ;
        const double rSquared = x * x + y * y;
        if (rSquared > config.maximumNormalizedRadius * config.maximumNormalizedRadius)
            return std::nullopt;
        const double numerator = 1 + rSquared * (k[4] + rSquared * (k[5] + rSquared * k[8]));
        const double denominator = 1 + rSquared * (k[9] + rSquared * (k[10] + rSquared * k[11]));
        const double radialScale = numerator / denominator;
        const double distortedX = x * radialScale + 2 * k[6] * x * y + k[7] * (rSquared + 2 * x * x);
        const double distortedY = y * radialScale + k[6] * (rSquared + 2 * y * y) + 2 * k[7] * x * y;
        return Eigen::Vector2d(k[0] * distortedX + k[2], k[1] * distortedY + k[3]);
    }

    std::optional<std::array<Eigen::Vector2d, 4>> SimulatedCamera::detectTag(const Config &config, const gtsam::Pose3 &fieldToRobot, const TagConfig &tag) {
        const gtsam::Pose3 fieldToCamera = fieldToRobot * config.robotToCamera;
        const gtsam::Point3 tagToCamera = fieldToCamera.translation() - tag.fieldToTag.translation();
        const gtsam::Point3 tagFaceDirection = tag.fieldToTag.rotation().r1();
        if (tagFaceDirection.dot(tagToCamera) <= 0 || tagToCamera.norm() > config.maximumTagDistanceMeters)
            return std::nullopt;

        std::array<Eigen::Vector2d, 4> corners;
        const std::array<gtsam::Point3, 4> cornersInTagFrame = getCornersInTagFrame(tag.sizeMeters);
        for (int i = 0; i < 4; i++) {
            const std::optional<Eigen::Vector2d> pixel = projectPoint(config, fieldToCamera, tag.fieldToTag.transformFrom(cornersInTagFrame[i]));
            if (!pixel.has_value())
                return std::nullopt;
            if (pixel->x() < IMAGE_EDGE_MARGIN_PIXELS || pixel->x() > config.widthPixels - IMAGE_EDGE_MARGIN_PIXELS ||
                pixel->y() < IMAGE_EDGE_MARGIN_PIXELS || pixel->y() > config.heightPixels - IMAGE_EDGE_MARGIN_PIXELS)
                return std::nullopt;
            corners[i] = pixel.value();
        }

        double shortestEdgePixels = (corners[0] - corners[3]).norm();
        for (int i = 0; i < 3; i++)
            shortestEdgePixels = std::min(shortestEdgePixels, (corners[i] - corners[i + 1]).norm());
        if (shortestEdgePixels < config.minimumTagEdgePixels)
            return std::nullopt;

        return corners;
    }

    std::array<gtsam::Point3, 4> SimulatedCamera::getCornersInTagFrame(double sizeMeters) {
        const double half = sizeMeters / 2;
        return {gtsam::Point3(0, -half, -half), gtsam::Point3(0, half, -half), gtsam::Point3(0, half, half), gtsam::Point3(0, -half, half)};
    }
}
