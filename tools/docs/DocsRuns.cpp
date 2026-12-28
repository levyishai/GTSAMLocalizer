/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

// Runs the simulated scenarios the documentation shows. It is not shipped.
//
// gtsamlocalizer_docs_runs <recovery|robustness|uncertainty|calibration|mount-learning> <output folder>
//     writes what an animation draws as CSV files, which docs/media/scripts/ renders (see its README)
// gtsamlocalizer_docs_runs benchmark <output folder>
//     writes the batch files docs/results/performance.md benchmarks with gtsamcalibrator

#include "CamerasCalibration.h"
#include "SegmentRun.h"
#include "ToolScenarios.h"

#include "gtsamlocalizer/BatchFile.h"
#include "gtsamlocalizer/Version.h"
#include "gtsamlocalizer/WireFormat.h"
#include "gtsamlocalizer/simulator/Simulation.h"
#include "gtsamlocalizer/simulator/Trajectory.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;
using namespace gtsamlocalizer::tools::test;

namespace {
    std::ofstream openCsv(const std::filesystem::path &path, const std::string &header) {
        std::ofstream file(path);
        file.precision(9);
        file << header << "\n";
        return file;
    }

    double getYaw(const gtsam::Pose3 &pose) {
        return pose.rotation().yaw();
    }

    /** The columns of a pose as writePose writes it: its position, then its rotation as a quaternion. */
    std::string getPoseColumns(const std::string &name) {
        std::string columns;
        for (const char *part : {"x", "y", "z", "qw", "qx", "qy", "qz"})
            columns += (columns.empty() ? "" : ",") + name + "_" + part;
        return columns;
    }

    void writePose(std::ofstream &file, const gtsam::Pose3 &pose) {
        const gtsam::Quaternion quaternion = pose.rotation().toQuaternion();
        file << pose.x() << "," << pose.y() << "," << pose.z() << "," << quaternion.w() << "," << quaternion.x() << "," << quaternion.y() << ","
             << quaternion.z();
    }

    /**
     * Writes the field's tags; each cycle's truth and estimate, the health, and the field-frame position covariance; each pose candidate;
     * each frame's decision; the reinitializations; and how many frames the simulator corrupted.
     */
    void writeRun(const simulator::ScenarioConfig &scenario, const simulator::SimulationResult &result, const std::filesystem::path &folder) {
        std::ofstream tags = openCsv(folder / "tags.csv", "id,x,y,z,yaw");
        for (const auto &[tagID, tag] : scenario.trueLayout.tags)
            tags << tagID << "," << tag.fieldToTag.x() << "," << tag.fieldToTag.y() << "," << tag.fieldToTag.z() << "," << getYaw(tag.fieldToTag)
                 << "\n";
        std::ofstream summary = openCsv(folder / "summary.csv", "field_length_m,field_width_m,flipped_frames,outlier_frames");
        summary << scenario.trueLayout.lengthMeters << "," << scenario.trueLayout.widthMeters << "," << result.framesWithFlippedCorners << ","
                << result.framesWithOutlierCorner << "\n";
        std::ofstream cycles = openCsv(folder / "cycles.csv", "time,true_x,true_y,true_yaw,has_pose,x,y,yaw,health,xx,xy,yy");
        for (size_t i = 0; i < std::min(result.records.size(), result.cycleResults.size()); i++) {
            const simulator::CycleRecord &record = result.records[i];
            const CycleResult &cycle = result.cycleResults[i];
            double xx = NAN, xy = NAN, yy = NAN;
            if (cycle.hasCovariance) {
                const gtsam::Matrix3 rotation = cycle.fieldToRobot.rotation().matrix();
                const gtsam::Matrix3 field = rotation * cycle.covariance.block<3, 3>(3, 3) * rotation.transpose();
                xx = field(0, 0);
                xy = field(0, 1);
                yy = field(1, 1);
            }
            cycles << record.timeSeconds << "," << record.truePose.x() << "," << record.truePose.y() << "," << getYaw(record.truePose) << ","
                   << (record.hasPose ? 1 : 0) << "," << record.estimatedPose.x() << "," << record.estimatedPose.y() << ","
                   << getYaw(record.estimatedPose) << "," << static_cast<int>(record.health) << "," << xx << "," << xy << "," << yy << "\n";
        }
        std::ofstream candidates = openCsv(folder / "candidates.csv", "time,x,y,tag_count");
        for (const CycleBatch &batch : result.batches)
            for (const PoseCandidate &candidate : batch.poseCandidates)
                candidates << candidate.timeSeconds << "," << candidate.fieldToRobot.x() << "," << candidate.fieldToRobot.y() << ","
                           << candidate.tagCount << "\n";
        std::ofstream frames = openCsv(folder / "frames.csv", "time,camera,decision");
        for (const CycleResult &cycle : result.cycleResults)
            for (const FrameReport &report : cycle.frameReports)
                frames << report.captureTimeSeconds << "," << report.cameraID << "," << static_cast<int>(report.decision) << "\n";
        std::ofstream reinits = openCsv(folder / "reinits.csv", "time");
        for (const ReinitEvent &event : result.reinitEvents)
            reinits << event.timeSeconds << "\n";
    }

    void runAndWrite(simulator::ScenarioConfig scenario, const std::filesystem::path &folder) {
        scenario.shouldRecordBatches = true;
        writeRun(scenario, simulator::Simulation::run(scenario, simulator::Simulation::createLocalizerConfig(scenario)), folder);
    }

    /**
     * A robot placed anywhere with no reset finds itself, then a collision moves it 0.58 m: the frames disagree with the pose, so they are
     * rejected, until the localizer is LOST and recovers from the pose candidates.
     */
    void exportRecovery(const std::filesystem::path &folder) {
        simulator::ScenarioConfig scenario = simulator::Simulation::createDefaultScenario();
        scenario.durationSeconds = 20;
        scenario.resets.clear();
        scenario.shifts = {{6.0, 0.5, 0.3, 0}};
        runAndWrite(scenario, folder);
    }

    /** One frame in ten is a mirrored detection (each tag's left and right corners swapped), and one in three has a corner 40 px off. */
    void exportRobustness(const std::filesystem::path &folder) {
        simulator::ScenarioConfig scenario = simulator::Simulation::createDefaultScenario();
        scenario.durationSeconds = 30;
        scenario.flippedFrameProbability = 0.1;
        scenario.outlierCornerProbability = 0.3;
        runAndWrite(scenario, folder);
    }

    /** No camera delivers frames from 5 to 13 s: the pose rides on odometry, and its uncertainty grows until frames return. */
    void exportUncertainty(const std::filesystem::path &folder) {
        simulator::ScenarioConfig scenario = simulator::Simulation::createDefaultScenario();
        scenario.durationSeconds = 18;
        scenario.blackouts = {{5.0, 13.0}};
        runAndWrite(scenario, folder);
    }

    /**
     * A home log with camera 0's configured mount 2.2 cm and 1.9 degrees off the true one: calibrates the cameras, then evaluates the log with
     * the configured mounts and with the calibrated ones, and writes camera 0's detected corners and each evaluation's errors. For
     * AdvantageScope, it also writes the robot's true path, the tags, and each tag camera 0 sees placed on the field through each mount.
     */
    void exportCalibration(const std::filesystem::path &folder) {
        const simulator::ScenarioConfig scenario = createHomeScenario(60);
        LocalizerConfig robotConfig = createHomeRobotConfig(scenario);
        const gtsam::Pose3 mountError(gtsam::Rot3::Ypr(1.5 * DEGREES, -1.0 * DEGREES, 0.7 * DEGREES), gtsam::Point3(0.015, -0.012, 0.01));
        robotConfig.cameras.at(0).robotToCamera = robotConfig.cameras.at(0).robotToCamera * mountError;
        const simulator::SimulationResult simulation = simulator::Simulation::run(scenario, robotConfig);
        const LogSegment segment = createSegment(simulation, robotConfig, "home");

        std::ostringstream log;
        std::string errorMessage;
        const std::optional<CamerasCalibrationResult> calibration = calibrateCameras({segment}, {robotConfig}, CamerasOptions(),
                                                                                     CalibrationSettings(), log, errorMessage);
        if (!calibration.has_value())
            throw std::runtime_error(errorMessage);
        const gtsam::Pose3 calibratedMount = calibration->cameras.at(0).mount;
        const gtsam::Pose3 trueMount = scenario.cameras.at(0).robotToCamera;
        std::ofstream summary = openCsv(folder / "summary.csv", "mount,translation_error_m,rotation_error_rad");
        for (const auto &[name, mount] : {std::pair("configured", robotConfig.cameras.at(0).robotToCamera), std::pair("calibrated", calibratedMount)}) {
            const gtsam::Pose3 error = trueMount.between(mount);
            summary << name << "," << error.translation().norm() << "," << gtsam::Rot3::Logmap(error.rotation()).norm() << "\n";
        }

        std::ofstream camera = openCsv(folder / "camera.csv", "width_px,height_px");
        camera << scenario.cameras.at(0).widthPixels << "," << scenario.cameras.at(0).heightPixels << "\n";

        RunOptions options;
        options.shouldEvaluate = true;
        options.shouldRecordFrames = true;
        LocalizerConfig evaluationConfig = robotConfig;
        evaluationConfig.tags = {{HOME_TRUSTED_TAG_ID, robotConfig.tags.at(HOME_TRUSTED_TAG_ID)}};
        evaluationConfig.smootherLagSeconds = getLagSeconds(CalibrationSettings(), segment);
        for (auto &[cameraID, cameraConfig] : evaluationConfig.cameras)
            cameraConfig.timeOffsetSeconds = calibration->cameras.at(cameraID).timeOffsetSeconds;
        std::ofstream errors = openCsv(folder / "errors.csv", "mount,time,e0,e1,e2,e3,e4,e5,e6,e7");
        for (const auto &[name, mount] : {std::pair("configured", robotConfig.cameras.at(0).robotToCamera), std::pair("calibrated", calibratedMount)}) {
            LocalizerConfig config = evaluationConfig;
            config.cameras.at(0).robotToCamera = mount;
            const RunResult run = runSegment(segment, config, options);
            for (const TagResidual &residual : run.residuals) {
                if (residual.cameraID != 0)
                    continue;
                errors << name << "," << residual.captureTimeSeconds;
                for (const double value : residual.errorsPixels)
                    errors << "," << value;
                errors << "\n";
            }
            if (std::string(name) == "configured") {
                std::ofstream corners = openCsv(folder / "corners.csv", "time,c0,c1,c2,c3,c4,c5,c6,c7");
                for (const FrameSample &sample : run.frames) {
                    if (sample.frame.cameraID != 0)
                        continue;
                    for (const TagObservation &tag : sample.frame.tags) {
                        if (tag.tagID != HOME_TRUSTED_TAG_ID)
                            continue;
                        corners << sample.frame.captureTimeSeconds;
                        for (const double value : tag.cornersPixels)
                            corners << "," << value;
                        corners << "\n";
                    }
                }

                // Each tag camera 0 sees, placed on the field from the robot's true pose through the configured mount and through the
                // calibrated one, from the camera's true view of the tag: what each mount makes of the same view, without detection noise.
                const simulator::Trajectory trajectory(scenario.trajectory, scenario.shifts);
                std::ofstream placed = openCsv(folder / "placed-tags.csv", "time,tag,distance_m," + getPoseColumns("robot") + "," +
                                                                               getPoseColumns("configured") + "," + getPoseColumns("calibrated"));
                for (const FrameSample &sample : run.frames) {
                    if (sample.frame.cameraID != 0)
                        continue;
                    const gtsam::Pose3 fieldToRobot = trajectory.getTruePose(sample.captureTimeSeconds);
                    for (const TagObservation &tag : sample.frame.tags) {
                        const gtsam::Pose3 cameraToTag = (fieldToRobot * trueMount).between(scenario.trueLayout.tags.at(tag.tagID).fieldToTag);
                        placed << sample.captureTimeSeconds << "," << tag.tagID << "," << cameraToTag.translation().norm() << ",";
                        writePose(placed, fieldToRobot);
                        placed << ",";
                        writePose(placed, fieldToRobot * robotConfig.cameras.at(0).robotToCamera * cameraToTag);
                        placed << ",";
                        writePose(placed, fieldToRobot * calibratedMount * cameraToTag);
                        placed << "\n";
                    }
                }
            }
        }

        std::ofstream truth = openCsv(folder / "truth.csv", "time," + getPoseColumns("robot"));
        for (const simulator::CycleRecord &record : simulation.records) {
            truth << record.timeSeconds << ",";
            writePose(truth, record.truePose);
            truth << "\n";
        }
        std::ofstream tags = openCsv(folder / "tags.csv", "id," + getPoseColumns("tag"));
        for (const auto &[tagID, tag] : scenario.trueLayout.tags) {
            tags << tagID << ",";
            writePose(tags, tag.fieldToTag);
            tags << "\n";
        }
    }

    gtsam::Pose3 toPose(const std::vector<double> &value) {
        return gtsam::Pose3(gtsam::Rot3::Ypr(value[5], value[4], value[3]), gtsam::Point3(value[0], value[1], value[2]));
    }

    /**
     * The default field and cameras, with camera 0's configured mount 2.2 cm and 1.9 degrees off the true one, three times: with the mount
     * estimated while driving (its estimate reported every 0.1 s), with the wrong mount kept, and with the true mount. Writes each run as
     * writeRun does, the mount's estimate over time, and the true and the configured mounts.
     */
    void exportMountLearning(const std::filesystem::path &folder) {
        simulator::ScenarioConfig scenario = simulator::Simulation::createDefaultScenario();
        scenario.durationSeconds = 40;
        const int cameraID = scenario.cameras.front().cameraID;
        const gtsam::Pose3 trueMount = scenario.cameras.front().robotToCamera;
        const LocalizerConfig trueConfig = simulator::Simulation::createLocalizerConfig(scenario);
        const gtsam::Pose3 mountError(gtsam::Rot3::Ypr(1.5 * DEGREES, -1.0 * DEGREES, 0.7 * DEGREES), gtsam::Point3(0.015, -0.012, 0.01));
        LocalizerConfig fixedConfig = trueConfig;
        fixedConfig.cameras.at(cameraID).robotToCamera = trueMount * mountError;
        LocalizerConfig learningConfig = fixedConfig;
        learningConfig.cameras.at(cameraID).mountMode = EstimationMode::ESTIMATED;
        learningConfig.estimationReportIntervalSeconds = 0.1;

        std::ofstream mounts = openCsv(folder / "mounts.csv", "mount,x,y,z,roll,pitch,yaw");
        for (const auto &[name, mount] : {std::pair("true", trueMount), std::pair("configured", fixedConfig.cameras.at(cameraID).robotToCamera)})
            mounts << name << "," << mount.x() << "," << mount.y() << "," << mount.z() << "," << mount.rotation().roll() << ","
                   << mount.rotation().pitch() << "," << mount.rotation().yaw() << "\n";

        scenario.shouldRecordBatches = true;
        for (const auto &[name, config] : {std::pair("learning", learningConfig), std::pair("fixed", fixedConfig), std::pair("true", trueConfig)}) {
            const simulator::SimulationResult result = simulator::Simulation::run(scenario, config);
            std::filesystem::create_directories(folder / name);
            writeRun(scenario, result, folder / name);
            if (std::string(name) != "learning")
                continue;
            // The estimate's error from the true mount, in the robot's frame, its standard deviations, in the mount's own frame
            // ({roll, pitch, yaw, x, y, z}), as reported, and the estimate itself, for AdvantageScope.
            std::ofstream estimates = openCsv(folder / "mount-estimates.csv",
                                              "time,dx,dy,dz,translation_error_m,rotation_error_rad,sd_roll,sd_pitch,sd_yaw,sd_x,sd_y,sd_z,"
                                              "x,y,z,qw,qx,qy,qz");
            for (const CycleResult &cycle : result.cycleResults) {
                if (!cycle.estimationReport.has_value())
                    continue;
                for (const gtsamlocalizer::QuantityEstimate &estimate : cycle.estimationReport->quantities) {
                    if (estimate.kind != QuantityKind::CAMERA_MOUNT || estimate.id != cameraID)
                        continue;
                    const gtsam::Pose3 mount = toPose(estimate.value);
                    const gtsam::Pose3 error = trueMount.between(mount);
                    const gtsam::Point3 offset = mount.translation() - trueMount.translation();
                    estimates << cycle.estimationReport->timeSeconds << "," << offset.x() << "," << offset.y() << "," << offset.z() << ","
                              << error.translation().norm() << "," << gtsam::Rot3::Logmap(error.rotation()).norm();
                    for (const double deviation : estimate.standardDeviations)
                        estimates << "," << deviation;
                    const gtsam::Quaternion rotation = mount.rotation().toQuaternion();
                    estimates << "," << mount.x() << "," << mount.y() << "," << mount.z() << "," << rotation.w() << "," << rotation.x() << ","
                              << rotation.y() << "," << rotation.z() << "\n";
                }
            }
        }
    }

    /** Writes a run's batches as a batch file, as robot code's batch writer would. */
    void writeBenchmarkLog(const std::filesystem::path &path, const LocalizerConfig &config, const std::vector<CycleBatch> &batches) {
        std::vector<uint8_t> bytes = BatchFile::encodeHeader(LIBRARY_VERSION);
        const auto append = [&](const std::vector<uint8_t> &message) {
            const std::vector<uint8_t> entry = BatchFile::encodeEntry(message);
            bytes.insert(bytes.end(), entry.begin(), entry.end());
        };
        append(WireFormat::encodeConfig(config));
        append(WireFormat::encodeMap(""));
        for (const CycleBatch &batch : batches)
            append(WireFormat::encodeBatch(batch));
        std::ofstream file(path, std::ios::binary);
        file.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        if (!file)
            throw std::runtime_error("cannot write " + path.string());
    }

    /**
     * Two minutes on the default field with the default four cameras, as batch files for gtsamcalibrator benchmark: a match (tags fixed)
     * with the cameras at 30 and at 60 frames a second, one camera's mount and time offset estimated, and the whole field learned
     * (createLearnFull).
     */
    void exportBenchmark(const std::filesystem::path &folder) {
        simulator::ScenarioConfig scenario = simulator::Simulation::createDefaultScenario();
        scenario.durationSeconds = 120;
        scenario.shouldRecordBatches = true;
        simulator::ScenarioConfig fastScenario = scenario;
        for (simulator::SimulatedCamera::Config &camera : fastScenario.cameras)
            camera.framesPerSecond = 60;
        const LocalizerConfig matchConfig = simulator::Simulation::createLocalizerConfig(scenario);
        LocalizerConfig mountConfig = matchConfig;
        mountConfig.cameras.at(0).mountMode = EstimationMode::ESTIMATED;
        mountConfig.cameras.at(0).timeOffsetMode = EstimationMode::ESTIMATED;
        LocalizerConfig learnConfig = matchConfig;
        learnConfig.tagEstimation = TagEstimationConfig::createLearnFull();
        const auto write = [&](const std::string &name, const simulator::ScenarioConfig &runScenario, const LocalizerConfig &config) {
            writeBenchmarkLog(folder / (name + ".batches"), config, simulator::Simulation::run(runScenario, config).batches);
        };
        write("match-30fps", scenario, matchConfig);
        write("match-60fps", fastScenario, simulator::Simulation::createLocalizerConfig(fastScenario));
        write("one-camera-mount-and-time-offset", scenario, mountConfig);
        write("learn-full", scenario, learnConfig);
    }
}

int main(int argumentCount, char **argumentValues) {
    if (argumentCount != 3) {
        std::cerr << "usage: gtsamlocalizer_docs_runs <recovery|robustness|uncertainty|calibration|mount-learning|benchmark> <output folder>\n";
        return 2;
    }
    const std::string scenario = argumentValues[1];
    const std::filesystem::path folder = argumentValues[2];
    std::filesystem::create_directories(folder);
    try {
        if (scenario == "recovery")
            exportRecovery(folder);
        else if (scenario == "robustness")
            exportRobustness(folder);
        else if (scenario == "uncertainty")
            exportUncertainty(folder);
        else if (scenario == "calibration")
            exportCalibration(folder);
        else if (scenario == "mount-learning")
            exportMountLearning(folder);
        else if (scenario == "benchmark")
            exportBenchmark(folder);
        else {
            std::cerr << "unknown scenario " << scenario << "\n";
            return 2;
        }
    } catch (const std::exception &exception) {
        std::cerr << "error: " << exception.what() << "\n";
        return 1;
    }
    std::cout << "wrote " << folder.string() << "\n";
    return 0;
}
