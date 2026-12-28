/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "AllCalibration.h"
#include "ToolScenarios.h"

#include <gtest/gtest.h>

#include <cmath>
#include <iostream>
#include <sstream>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

namespace {
    constexpr int TRUSTED_TAG_ID = 19;
}

/**
 * Everything from field logs: a field whose tags are a few centimeters and degrees off the layout, every mount a centimeter or two and a
 * degree or two off, one camera 8 ms late, and wheels 2% off, with a drive all over the field and a spin in its middle. The trusted tag
 * sits where the layout says in x, y and yaw (they define the field), but 3 cm higher and tilted by a degree or so, as measured and given
 * to the tool. The staged run with its refinement gets the scale to 0.1%, the mounts to 2 mm and 0.1 degrees, the late camera's time
 * offset to 1 ms (many tags in view at once), and the tags to 5 mm RMS; and the map has the trusted tag at the pose it was held at, not
 * the layout's.
 */
TEST(AllCalibrationTest, everythingIsCalibratedFromFieldLogs) {
    const LocalizerConfig officialConfig = simulator::Simulation::createLocalizerConfig(simulator::Simulation::createDefaultScenario());
    simulator::ScenarioConfig driveScenario = createFieldScenario(90);
    const gtsam::Pose3 &layoutTrustedTag = officialConfig.tags.at(TRUSTED_TAG_ID).fieldToTag;
    const gtsam::Pose3 trueTrustedTag(gtsam::Rot3::Ypr(layoutTrustedTag.rotation().yaw(), layoutTrustedTag.rotation().pitch() + 1.5 * DEGREES,
                                                       layoutTrustedTag.rotation().roll() - 1 * DEGREES),
                                      layoutTrustedTag.translation() + gtsam::Point3(0, 0, 0.03));
    driveScenario.trueLayout.tags.at(TRUSTED_TAG_ID).fieldToTag = trueTrustedTag;
    simulator::ScenarioConfig spinScenario = driveScenario;
    spinScenario.durationSeconds = 60;
    spinScenario.trajectory.amplitudeXMeters = 0;
    spinScenario.trajectory.amplitudeYMeters = 0;
    spinScenario.trajectory.headingAmplitudeRadians = 18;
    spinScenario.trajectory.headingFrequencyRadiansPerSecond = 0.1;
    spinScenario.trajectory.spinRadiansPerSecond = 0;
    std::vector<LogSegment> segments;
    std::vector<LocalizerConfig> configs;
    for (simulator::ScenarioConfig *scenario : {&spinScenario, &driveScenario}) {
        scenario->odometryScaleError = 0.02;
        scenario->cameras[0].clockOffsetSeconds = 0.008;
        LocalizerConfig config = officialConfig;
        config.tagEstimation.referenceTagID = TRUSTED_TAG_ID;
        for (auto &[cameraID, camera] : config.cameras)
            camera.robotToCamera = camera.robotToCamera * gtsam::Pose3(gtsam::Rot3::Ypr((cameraID % 2 == 0 ? 1.5 : -1.5) * DEGREES, -DEGREES, 0),
                                                                       gtsam::Point3(0.015, -0.01, 0.01));
        segments.push_back(createSegment(simulator::Simulation::run(*scenario, config), config, segments.empty() ? "spin" : "drive"));
        configs.push_back(config);
    }
    TagsOptions tagsOptions;
    tagsOptions.gauge = TagGauge::REFERENCE_TAG;
    tagsOptions.referenceTagID = TRUSTED_TAG_ID;
    tagsOptions.referenceTagHold = ReferenceTagHold::FULL_POSE;
    CamerasOptions camerasOptions;
    camerasOptions.trustedTagID = TRUSTED_TAG_ID;
    camerasOptions.tagHeightMeters = trueTrustedTag.z();
    camerasOptions.tagRollRadians = trueTrustedTag.rotation().roll();
    camerasOptions.tagPitchRadians = trueTrustedTag.rotation().pitch();
    std::ostringstream log;
    std::string errorMessage;

    const std::optional<AllCalibrationResult> result = calibrateAll(segments, configs, camerasOptions, tagsOptions, CalibrationSettings(), log,
                                                                    errorMessage);

    ASSERT_TRUE(result.has_value()) << errorMessage << "\n" << log.str();
    std::cout << formatCamerasReport(result->refinedCameras);
    ASSERT_TRUE(result->odometry.has_value()) << result->odometryErrorMessage;
    EXPECT_LT(std::abs(result->odometry->odometryScale * 1.02 - 1), 0.001);
    for (const simulator::SimulatedCamera::Config &trueCamera : driveScenario.cameras) {
        const CameraCalibration &camera = result->refinedCameras.cameras.at(trueCamera.cameraID);
        const gtsam::Pose3 error = trueCamera.robotToCamera.between(camera.mount);
        std::printf("[all] camera %d: mount %.2f mm, %.3f deg; time offset %.2f ms (true %.1f ms)\n", trueCamera.cameraID,
                    error.translation().norm() * 1000, gtsam::Rot3::Logmap(error.rotation()).norm() / DEGREES, camera.timeOffsetSeconds * 1000,
                    trueCamera.clockOffsetSeconds * 1000);
        EXPECT_LT(error.translation().norm(), 0.002);
        EXPECT_LT(gtsam::Rot3::Logmap(error.rotation()).norm(), 0.1 * DEGREES);
        EXPECT_LT(std::abs(camera.timeOffsetSeconds - trueCamera.clockOffsetSeconds), 0.001);
    }
    double squaredErrorSum = 0;
    int tightenedCount = 0;
    for (const auto &[tagID, tag] : result->refinedTags.tags) {
        if (!tag.isTightened)
            continue;
        squaredErrorSum += (tag.value.translation() - driveScenario.trueLayout.tags.at(tagID).fieldToTag.translation()).squaredNorm();
        tightenedCount++;
    }
    const double tagRmsMeters = std::sqrt(squaredErrorSum / tightenedCount);
    std::printf("[all] %d tags, %.2f mm RMS from the real ones\n", tightenedCount, tagRmsMeters * 1000);
    EXPECT_GE(tightenedCount, 10);
    EXPECT_LT(tagRmsMeters, 0.005);
    // The trusted tag was held, not estimated: it is reported so, and the map has it where it was held, with the others around it.
    const TagCalibration &trustedTag = result->refinedTags.tags.at(TRUSTED_TAG_ID);
    EXPECT_TRUE(trustedTag.isHeld);
    EXPECT_TRUE(trustedTag.value.equals(trueTrustedTag, 1e-9)) << trustedTag.value;
    EXPECT_TRUE(result->refinedTags.map.tags.at(TRUSTED_TAG_ID).fieldToTag.equals(trueTrustedTag, 1e-9));
    // Two logs: each solved alone and held out in turn.
    ASSERT_TRUE(result->validation.has_value());
    std::printf("[all] %s\n", result->validation->confirmation.c_str());
    EXPECT_TRUE(result->validation->isConfirmed) << result->validation->confirmation;
}

