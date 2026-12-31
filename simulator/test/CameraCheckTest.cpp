#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/simulator/Simulation.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <functional>
#include <map>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::simulator;

namespace {
    constexpr double RADIANS_PER_DEGREE = 3.14159265358979323846 / 180;
    constexpr double CHANGE_TIME_SECONDS = 15;

    /** What the check said over a drive. */
    struct Reports {
        /** When each camera was first reported. */
        std::map<int, double> firstTimesSeconds;
        std::map<int, double> largestTurnsRadians;
        std::vector<TurnedCamera> last;
        std::vector<CycleResult> results;
    };

    ScenarioConfig createScenario(std::uint64_t seed) {
        ScenarioConfig scenario = Simulation::createDefaultScenario();
        scenario.seed = seed;
        scenario.durationSeconds = 30;
        scenario.shouldRecordBatches = true;
        return scenario;
    }

    /**
     * Drives one scenario whose frames come, from the change time on, from a changed one: the same drive with a camera or a tag that moved.
     */
    Reports drive(const ScenarioConfig &scenario, const std::function<void(ScenarioConfig &)> &change = [](ScenarioConfig &) {},
                  const std::function<void(LocalizerConfig &)> &changeConfig = [](LocalizerConfig &) {},
                  const std::function<void(CycleBatch &, double, const CycleResult &)> &changeBatch = [](CycleBatch &, double, const CycleResult &) {}) {
        LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
        changeConfig(config);
        ScenarioConfig changedScenario = scenario;
        change(changedScenario);
        const SimulationResult before = Simulation::run(scenario, config), after = Simulation::run(changedScenario, config);
        Localizer localizer(config);
        Reports reports;
        for (size_t i = 0; i < before.batches.size(); i++) {
            const double timeSeconds = before.records[i].timeSeconds;
            CycleBatch batch = before.batches[i];
            if (timeSeconds >= CHANGE_TIME_SECONDS)
                batch.tagFrames = after.batches[i].tagFrames;
            changeBatch(batch, timeSeconds, reports.results.empty() ? CycleResult() : reports.results.back());
            const CycleResult result = localizer.process(batch);
            for (const TurnedCamera &camera : result.turnedCameras) {
                reports.firstTimesSeconds.emplace(camera.cameraID, timeSeconds);
                reports.largestTurnsRadians[camera.cameraID] = std::max(reports.largestTurnsRadians[camera.cameraID], camera.turnRadians);
            }
            reports.last = result.turnedCameras;
            reports.results.push_back(result);
        }
        return reports;
    }

    void turnFirstCamera(ScenarioConfig &scenario, const gtsam::Rot3 &turn) {
        scenario.cameras.front().robotToCamera = scenario.cameras.front().robotToCamera * gtsam::Pose3(turn, gtsam::Point3(0, 0, 0));
    }
}

/**
 * A camera hit while driving is the only one reported, within seconds, with about the right turn, whichever way it turned.
 */
TEST(CameraCheckTest, aCameraThatIsHitIsReported) {
    const std::map<const char *, gtsam::Rot3> turns = {{"yaw", gtsam::Rot3::Yaw(10 * RADIANS_PER_DEGREE)},
                                                       {"pitch", gtsam::Rot3::Pitch(-10 * RADIANS_PER_DEGREE)},
                                                       {"roll", gtsam::Rot3::Roll(10 * RADIANS_PER_DEGREE)}};
    for (const auto &[name, turn] : turns) {
        for (const size_t cameraCount : {1, 4}) {
            ScenarioConfig scenario = createScenario(3);
            scenario.cameras.resize(cameraCount);
            const int cameraID = scenario.cameras.front().cameraID;
            const Reports reports = drive(scenario, [&, turn = turn](ScenarioConfig &changed) { turnFirstCamera(changed, turn); });

            ASSERT_EQ(1u, reports.firstTimesSeconds.size()) << name << ", " << cameraCount << " cameras";
            ASSERT_EQ(1u, reports.firstTimesSeconds.count(cameraID)) << name;
            const double delaySeconds = reports.firstTimesSeconds.at(cameraID) - CHANGE_TIME_SECONDS;
            const double turnDegrees = reports.largestTurnsRadians.at(cameraID) / RADIANS_PER_DEGREE;
            std::printf("[camera check] %s 10 deg, %zu cameras: reported after %.2f s, as at most %.1f deg\n", name, cameraCount, delaySeconds, turnDegrees);
            EXPECT_GT(delaySeconds, 0) << name;
            EXPECT_LT(delaySeconds, 5) << name;
            EXPECT_NEAR(10, turnDegrees, 3) << name;
            ASSERT_EQ(1u, reports.last.size()) << "it stays reported: " << name << ", " << cameraCount << " cameras";
        }
    }
}

/**
 * Nothing is reported for a camera that is fine: on an undisturbed drive, when the robot is pushed, when a tag is moved, and with cameras
 * whose mounts and tags are a little off from the start.
 */
TEST(CameraCheckTest, whatIsNotATurnedCameraIsNotReported) {
    for (const std::uint64_t seed : {1, 2, 3, 4}) {
        for (const size_t cameraCount : {1, 4}) {
            ScenarioConfig scenario = createScenario(seed);
            scenario.cameras.resize(cameraCount);
            EXPECT_TRUE(drive(scenario).firstTimesSeconds.empty()) << "undisturbed, seed " << seed;

            ScenarioConfig pushed = scenario;
            for (const double timeSeconds : {10.0, 16.0, 22.0})
                pushed.shifts.push_back({timeSeconds, 0.4, -0.2, 0});
            EXPECT_TRUE(drive(pushed).firstTimesSeconds.empty()) << "pushed, seed " << seed;

            const auto moveTags = [](ScenarioConfig &changed) {
                for (const int tagID : {8, 10, 19, 26})
                    changed.trueLayout.tags.at(tagID).fieldToTag = changed.trueLayout.tags.at(tagID).fieldToTag * gtsam::Pose3(gtsam::Rot3::Yaw(2 * RADIANS_PER_DEGREE), gtsam::Point3(0.07, 0.07, 0));
            };
            EXPECT_TRUE(drive(scenario, moveTags).firstTimesSeconds.empty()) << "moved tags, seed " << seed;

            const auto shiftMounts = [](LocalizerConfig &config) {
                for (auto &[cameraID, camera] : config.cameras)
                    camera.robotToCamera = camera.robotToCamera * gtsam::Pose3(gtsam::Rot3::Ypr(0.01, -0.01, 0.01), gtsam::Point3(0.01, 0, 0.01));
            };
            EXPECT_TRUE(drive(scenario, [](ScenarioConfig &) {}, shiftMounts).firstTimesSeconds.empty()) << "mounts off from the start, seed " << seed;
        }
    }
}

/**
 * A reset moves the heading the cameras are compared with: a start 10 degrees off that is corrected later, and a reset stamped a moment
 * ahead of the odometry, are no turned cameras. One that is hit after the reset is still found.
 */
TEST(CameraCheckTest, resetsAreNotTurnedCameras) {
    for (const size_t cameraCount : {1, 4}) {
        ScenarioConfig scenario = createScenario(2);
        scenario.cameras.resize(cameraCount);
        scenario.resets.front().error = gtsam::Pose3(gtsam::Rot3::Yaw(10 * RADIANS_PER_DEGREE), gtsam::Point3(0, 0, 0));
        scenario.resets.front().standardDeviations.yaw = 0.3;
        const auto resetAgain = [](CycleBatch &batch, double timeSeconds, const CycleResult &latest) {
            if (std::abs(timeSeconds - 8) > 1e-6 || !latest.hasPose)
                return;
            PoseReset reset;
            reset.timeSeconds = batch.odometry.back().endTimeSeconds + 0.005;
            reset.fieldToRobot = latest.fieldToRobot;
            reset.standardDeviations = {0.05, 0.05, 0.01, 0.01, 0.01, 0.05};
            batch.resets.push_back(reset);
        };
        EXPECT_TRUE(drive(scenario, [](ScenarioConfig &) {}, [](LocalizerConfig &) {}, resetAgain).firstTimesSeconds.empty()) << cameraCount;

        const Reports hit = drive(scenario, [](ScenarioConfig &changed) { turnFirstCamera(changed, gtsam::Rot3::Pitch(8 * RADIANS_PER_DEGREE)); },
                                  [](LocalizerConfig &) {}, resetAgain);
        ASSERT_EQ(1u, hit.firstTimesSeconds.size()) << cameraCount;
        EXPECT_EQ(scenario.cameras.front().cameraID, hit.firstTimesSeconds.begin()->first);
        EXPECT_GT(hit.firstTimesSeconds.begin()->second, CHANGE_TIME_SECONDS);
    }
}

/**
 * A robot that is tilted as a whole, on a bump say, turns all its cameras the same way, which is not reported while more than one sees tags.
 */
TEST(CameraCheckTest, aTiltedRobotIsNotATurnedCamera) {
    const auto tiltRobot = [](ScenarioConfig &changed) {
        for (SimulatedCamera::Config &camera : changed.cameras)
            camera.robotToCamera = gtsam::Pose3(gtsam::Rot3::Roll(5 * RADIANS_PER_DEGREE), gtsam::Point3(0, 0, 0)) * camera.robotToCamera;
    };
    int reportedCycles = 0, cycles = 0;
    for (const CycleResult &result : drive(createScenario(1), tiltRobot).results) {
        cycles++;
        reportedCycles += result.turnedCameras.empty() ? 0 : 1;
    }
    std::printf("[camera check] robot tilted by 5 deg, 4 cameras: a camera reported in %d of %d cycles\n", reportedCycles, cycles);
    EXPECT_LT(reportedCycles, cycles / 10);
}

/**
 * The check changes nothing in the localizer: every pose is the same without it, and it can be turned off.
 */
TEST(CameraCheckTest, theCheckChangesNothingElse) {
    const auto hit = [](ScenarioConfig &changed) { turnFirstCamera(changed, gtsam::Rot3::Yaw(10 * RADIANS_PER_DEGREE)); };
    const Reports with = drive(createScenario(3), hit);
    const Reports without = drive(createScenario(3), hit, [](LocalizerConfig &config) { config.isCameraCheckEnabled = false; });

    EXPECT_FALSE(with.firstTimesSeconds.empty());
    EXPECT_TRUE(without.firstTimesSeconds.empty());
    ASSERT_EQ(with.results.size(), without.results.size());
    for (size_t i = 0; i < with.results.size(); i++)
        ASSERT_TRUE(with.results[i].fieldToRobot.equals(without.results[i].fieldToRobot, 0)) << i;
}
