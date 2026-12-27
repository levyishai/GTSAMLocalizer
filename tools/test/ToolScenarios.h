#pragma once

#include "LogSegment.h"

#include "gtsamlocalizer/BatchFile.h"
#include "gtsamlocalizer/WireFormat.h"
#include "gtsamlocalizer/simulator/Random.h"
#include "gtsamlocalizer/simulator/Simulation.h"

#include <filesystem>
#include <fstream>
#include <string>

namespace gtsamlocalizer::tools::test {
    constexpr double PI = 3.14159265358979323846;
    constexpr double DEGREES = PI / 180;
    /** The trusted tag of the home scenarios, on a wall, upright, facing the field. */
    constexpr int HOME_TRUSTED_TAG_ID = 8;

    /**
     * A robot calibrating at home: one trusted tag on a wall, two more tags stuck up anywhere, and the robot driving slowly in front of
     * them while it swings its heading far both ways, slowly drifting around, so each camera sees the trusted tag from many distances and
     * angles while turning in place both ways. A camera that saw the tag while turning one way only would see its time offset as a constant
     * yaw of its mount.
     */
    inline simulator::ScenarioConfig createHomeScenario(double durationSeconds) {
        simulator::ScenarioConfig scenario = simulator::Simulation::createDefaultScenario();
        scenario.durationSeconds = durationSeconds;
        scenario.shouldRecordBatches = true;
        simulator::FieldLayout layout;
        layout.lengthMeters = scenario.trueLayout.lengthMeters;
        layout.widthMeters = scenario.trueLayout.widthMeters;
        layout.tags[HOME_TRUSTED_TAG_ID].fieldToTag = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(0, 4.0, 0.55));
        layout.tags[3].fieldToTag = gtsam::Pose3(gtsam::Rot3::Yaw(0.15), gtsam::Point3(0.05, 2.6, 0.9));
        layout.tags[5].fieldToTag = gtsam::Pose3(gtsam::Rot3::Yaw(-PI / 2), gtsam::Point3(2.0, 6.5, 0.45));
        scenario.trueLayout = layout;
        scenario.trajectory.centerXMeters = 2.0;
        scenario.trajectory.centerYMeters = 4.0;
        scenario.trajectory.amplitudeXMeters = 0.6;
        scenario.trajectory.amplitudeYMeters = 1.0;
        scenario.trajectory.frequencyXRadiansPerSecond = 0.3;
        scenario.trajectory.frequencyYRadiansPerSecond = 0.4;
        scenario.trajectory.headingAmplitudeRadians = 2.5;
        scenario.trajectory.headingFrequencyRadiansPerSecond = 0.5;
        scenario.trajectory.spinRadiansPerSecond = 0.1;
        return scenario;
    }

    /**
     * The robot spinning in place, swinging about three turns each way and back, in front of the home tags.
     */
    inline simulator::ScenarioConfig createSpinScenario(double durationSeconds) {
        simulator::ScenarioConfig scenario = createHomeScenario(durationSeconds);
        scenario.trajectory.amplitudeXMeters = 0;
        scenario.trajectory.amplitudeYMeters = 0;
        scenario.trajectory.headingAmplitudeRadians = 18;
        scenario.trajectory.headingFrequencyRadiansPerSecond = 0.1;
        scenario.trajectory.spinRadiansPerSecond = 0;
        return scenario;
    }

    /**
     * A robot driving all over the field, with every tag of the real field a few centimeters and degrees away from the official layout (as
     * on a field whose tags were mounted by hand), each by its own fixed amount.
     */
    inline simulator::ScenarioConfig createFieldScenario(double durationSeconds) {
        simulator::ScenarioConfig scenario = simulator::Simulation::createDefaultScenario();
        scenario.durationSeconds = durationSeconds;
        scenario.shouldRecordBatches = true;
        simulator::Random random(77);
        for (auto &[tagID, tag] : scenario.trueLayout.tags) {
            // One draw per statement, last argument first, so every compiler draws the same field (see the simulator's
            // createNoisyOdometryStep).
            const double z = random.uniform(-0.02, 0.02);
            const double y = random.uniform(-0.04, 0.04);
            const double x = random.uniform(-0.04, 0.04);
            const double roll = random.uniform(-1, 1) * DEGREES;
            const double pitch = random.uniform(-1, 1) * DEGREES;
            const double yaw = random.uniform(-2, 2) * DEGREES;
            tag.fieldToTag = tag.fieldToTag * gtsam::Pose3(gtsam::Rot3::Ypr(yaw, pitch, roll), gtsam::Point3(x, y, z));
        }
        return scenario;
    }

    /**
     * @return the config the robot code would have: the official layout, which has the trusted tag where it is at home (its x, y and
     * yaw define the home origin, and its height, roll and pitch were measured) and the other tags somewhere else entirely
     */
    inline LocalizerConfig createHomeRobotConfig(const simulator::ScenarioConfig &scenario) {
        LocalizerConfig config = simulator::Simulation::createLocalizerConfig(scenario);
        config.tags = simulator::Simulation::createLocalizerConfig(simulator::Simulation::createDefaultScenario()).tags;
        config.tags[HOME_TRUSTED_TAG_ID] = scenario.trueLayout.tags.at(HOME_TRUSTED_TAG_ID);
        config.tagEstimation.referenceTagID = HOME_TRUSTED_TAG_ID;
        return config;
    }

    /**
     * @return the run's batches as a batch file's segment, with the config the robot code had
     */
    inline LogSegment createSegment(const simulator::SimulationResult &run, const LocalizerConfig &robotConfig, const std::string &name) {
        LogSegment segment;
        segment.name = name;
        segment.libraryVersion = "test";
        segment.config = robotConfig;
        segment.batches = run.batches;
        return segment;
    }

    /**
     * Writes a segment as a batch file in the test output folder, as the robot code's batch writer would, so the executable can be run
     * on it.
     *
     * @return the file's path
     */
    inline std::string writeBatchFile(const LogSegment &segment, const std::string &fileName) {
        std::filesystem::create_directories(GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY);
        const std::string path = std::string(GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY) + "/" + fileName;
        std::vector<uint8_t> bytes = BatchFile::encodeHeader("test");
        const auto append = [&](const std::vector<uint8_t> &message) {
            const std::vector<uint8_t> entry = BatchFile::encodeEntry(message);
            bytes.insert(bytes.end(), entry.begin(), entry.end());
        };
        append(WireFormat::encodeConfig(segment.config));
        append(WireFormat::encodeMap(segment.mapText));
        for (const CycleBatch &batch : segment.batches)
            append(WireFormat::encodeBatch(batch));
        std::ofstream file(path, std::ios::binary);
        file.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        return path;
    }
}
