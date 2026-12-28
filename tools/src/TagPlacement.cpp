/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "TagPlacement.h"

#include "gtsamlocalizer/ReprojectionFactor.h"

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>

#include <algorithm>
#include <cmath>

namespace gtsamlocalizer::tools {
    namespace {
        /** A sighting's pose fits when its corners reproject within this RMS, in pixels. */
        constexpr double MAXIMUM_FIT_ERROR_PIXELS = 3;
        /** The angles, in radians, the start orientation is also turned by about the tag's vertical and horizontal axes, to reach both of a
         * small tag's possible orientations. */
        constexpr double FLIP_START_RADIANS = 0.6;
        /** How poses are compared: meters plus this many meters per radian of rotation, capped, so a few wrong sightings cannot win. */
        constexpr double METERS_PER_RADIAN = 0.2;
        constexpr double MAXIMUM_PAIR_DISTANCE = 0.5;
        constexpr size_t MAXIMUM_SIGHTINGS = 200;

        /**
         * @return the tag's pose facing the camera, at the distance its size in the image gives, along the ray through its corners' center
         */
        gtsam::Pose3 createStartPose(const TagSighting &sighting, const CameraConfig &camera, double sizeMeters) {
            const CameraModel::Intrinsics &intrinsics = camera.intrinsics;
            double centerX = 0, centerY = 0, longestEdgePixels = 0;
            for (int corner = 0; corner < 4; corner++) {
                centerX += sighting.tag.cornersPixels[corner * 2] / 4;
                centerY += sighting.tag.cornersPixels[corner * 2 + 1] / 4;
                const int next = (corner + 1) % 4;
                longestEdgePixels = std::max(longestEdgePixels, std::hypot(sighting.tag.cornersPixels[next * 2] - sighting.tag.cornersPixels[corner * 2],
                                                                           sighting.tag.cornersPixels[next * 2 + 1] -
                                                                           sighting.tag.cornersPixels[corner * 2 + 1]));
            }
            // The optical frame is (-y, -z, x) of WPILib's camera frame, so a pixel's ray in the camera frame is (1, -x, -y) of its normalized
            // optical coordinates.
            const gtsam::Point3 rayInCamera = gtsam::Point3(1, -(centerX - intrinsics(2)) / intrinsics(0), -(centerY - intrinsics(3)) / intrinsics(1)).normalized();
            const double distanceMeters = intrinsics(0) * sizeMeters / std::max(longestEdgePixels, 1.0);
            const gtsam::Pose3 fieldToCamera = sighting.fieldToRobot * sighting.robotToCamera;
            const gtsam::Point3 tagPosition = fieldToCamera.transformFrom(gtsam::Point3(rayInCamera * distanceMeters));

            const gtsam::Point3 faceNormal = (fieldToCamera.translation() - tagPosition).normalized();
            gtsam::Point3 up(0, 0, 1);
            if (std::abs(faceNormal.dot(up)) > 0.95)
                up = gtsam::Point3(1, 0, 0);
            const gtsam::Point3 zAxis = (up - faceNormal * faceNormal.dot(up)).normalized();
            const gtsam::Point3 yAxis = zAxis.cross(faceNormal);
            gtsam::Matrix3 rotation;
            rotation.col(0) = faceNormal;
            rotation.col(1) = yAxis;
            rotation.col(2) = zAxis;
            return gtsam::Pose3(gtsam::Rot3(rotation), tagPosition);
        }

        /**
         * @return the tag's pose that best fits the sighting's corners from the start, with its RMS error in pixels
         */
        std::pair<gtsam::Pose3, double> fitTagPose(const TagSighting &sighting, const CameraConfig &camera, double sizeMeters,
                                                   const gtsam::Pose3 &start) {
            const gtsam::Key robotKey = gtsam::Symbol('x', 0), tagKey = gtsam::Symbol('t', 0);
            gtsam::NonlinearFactorGraph graph;
            graph.addPrior(robotKey, sighting.fieldToRobot, gtsam::noiseModel::Isotropic::Sigma(6, 1e-6));
            const std::array<Eigen::Vector3d, 4> corners = getTagCornersInTagFrame(sizeMeters);
            const gtsam::SharedNoiseModel pixelNoise = gtsam::noiseModel::Isotropic::Sigma(2, 1.0);
            ReprojectionFactor::Measurement measurement;
            measurement.maximumNormalizedRadius = CameraModel::calculateMaximumNormalizedRadius(camera.intrinsics);
            for (int corner = 0; corner < 4; corner++) {
                measurement.cornerInTagFrame = corners[corner];
                measurement.pixel = Eigen::Vector2d(sighting.tag.cornersPixels[corner * 2], sighting.tag.cornersPixels[corner * 2 + 1]);
                graph.emplace_shared<ReprojectionFactor>(robotKey, measurement, FactorSlot<gtsam::Pose3>::variable(tagKey),
                                                         FactorSlot<gtsam::Pose3>::constant(sighting.robotToCamera),
                                                         FactorSlot<CameraModel::Intrinsics>::constant(camera.intrinsics),
                                                         FactorSlot<double>::constant(0), pixelNoise);
            }
            gtsam::Values values;
            values.insert(robotKey, sighting.fieldToRobot);
            values.insert(tagKey, start);
            gtsam::LevenbergMarquardtParams parameters;
            parameters.maxIterations = 50;
            const gtsam::Values solution = gtsam::LevenbergMarquardtOptimizer(graph, values, parameters).optimize();
            // The error is half the sum of squared pixel errors (the robot's prior adds nothing at its value), over 8 pixel values.
            return {solution.at<gtsam::Pose3>(tagKey), std::sqrt(2 * graph.error(solution) / 8)};
        }

        double calculatePoseDistance(const gtsam::Pose3 &first, const gtsam::Pose3 &second) {
            return (first.translation() - second.translation()).norm() +
                   METERS_PER_RADIAN * gtsam::Rot3::Logmap(first.rotation().between(second.rotation())).norm();
        }
    }

    std::optional<gtsam::Pose3> placeTagFromSighting(const TagSighting &sighting, const CameraConfig &camera, double sizeMeters) {
        const gtsam::Pose3 start = createStartPose(sighting, camera, sizeMeters);
        std::optional<std::pair<gtsam::Pose3, double>> best;
        for (const gtsam::Rot3 &turn : {gtsam::Rot3(), gtsam::Rot3::Yaw(FLIP_START_RADIANS), gtsam::Rot3::Yaw(-FLIP_START_RADIANS),
                                        gtsam::Rot3::Pitch(FLIP_START_RADIANS), gtsam::Rot3::Pitch(-FLIP_START_RADIANS)}) {
            try {
                const std::pair<gtsam::Pose3, double> fit = fitTagPose(sighting, camera, sizeMeters, gtsam::Pose3(start.rotation() * turn,
                                                                                                                  start.translation()));
                if (!best.has_value() || fit.second < best->second)
                    best = fit;
            } catch (const std::exception &) {
                // A start the solver cannot leave (a corner out of view everywhere near it) is skipped.
            }
        }
        if (!best.has_value() || !(best->second <= MAXIMUM_FIT_ERROR_PIXELS))
            return std::nullopt;
        return best->first;
    }

    std::optional<gtsam::Pose3> placeTag(const std::vector<TagSighting> &sightings, const LocalizerConfig &config, double sizeMeters,
                                         int minimumCount, double *agreeingFraction) {
        std::vector<gtsam::Pose3> poses;
        // A tag is placed well from a couple of hundred sightings, spread over the log, which keeps the many small solves fast.
        const size_t stride = std::max<size_t>(1, sightings.size() / MAXIMUM_SIGHTINGS);
        for (size_t index = 0; index < sightings.size(); index += stride) {
            const TagSighting &sighting = sightings[index];
            const auto camera = config.cameras.find(sighting.cameraID);
            if (camera == config.cameras.end())
                continue;
            const std::optional<gtsam::Pose3> pose = placeTagFromSighting(sighting, camera->second, sizeMeters);
            if (pose.has_value())
                poses.push_back(pose.value());
        }
        if (static_cast<int>(poses.size()) < minimumCount)
            return std::nullopt;

        size_t bestIndex = 0;
        double bestScore = INFINITY;
        for (size_t i = 0; i < poses.size(); i++) {
            double score = 0;
            for (const gtsam::Pose3 &other : poses)
                score += std::min(calculatePoseDistance(poses[i], other), MAXIMUM_PAIR_DISTANCE);
            if (score < bestScore) {
                bestScore = score;
                bestIndex = i;
            }
        }
        if (agreeingFraction != nullptr) {
            constexpr double AGREEING_ANGLE_RADIANS = 20 * 3.14159265358979323846 / 180;
            const double agreeingCount = static_cast<double>(std::count_if(poses.begin(), poses.end(), [&](const gtsam::Pose3 &pose) {
                return gtsam::Rot3::Logmap(poses[bestIndex].rotation().between(pose.rotation())).norm() <= AGREEING_ANGLE_RADIANS;
            }));
            *agreeingFraction = agreeingCount / static_cast<double>(poses.size());
        }
        return poses[bestIndex];
    }
}
