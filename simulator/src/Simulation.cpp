#include "gtsamlocalizer/simulator/Simulation.h"

#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/simulator/Random.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <optional>

namespace gtsamlocalizer::simulator {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        constexpr double TIME_TOLERANCE_SECONDS = 1e-9;
        /** The standard deviation reported for the motions odometry cannot make: height, roll and pitch. */
        constexpr double REPORTED_OFF_PLANE_STANDARD_DEVIATION = 1e-4;

        struct PendingDelivery {
            double deliveryTimeSeconds;
            TagFrame frame;
            std::optional<PoseCandidate> candidate;
        };

        double calculateHeadingDifferenceRadians(const gtsam::Pose3 &first, const gtsam::Pose3 &second) {
            return std::abs(std::remainder(first.rotation().yaw() - second.rotation().yaw(), 2 * PI));
        }

        double calculatePlanarDistanceMeters(const gtsam::Pose3 &first, const gtsam::Pose3 &second) {
            return (first.translation() - second.translation()).head<2>().norm();
        }

        bool isInBlackout(const ScenarioConfig &scenario, double timeSeconds) {
            for (const auto &[startSeconds, endSeconds] : scenario.blackouts)
                if (timeSeconds >= startSeconds && timeSeconds < endSeconds)
                    return true;
            return false;
        }

        /** The quality signals' random numbers are their own, seeded from the scenario's seed and this. */
        constexpr std::uint64_t QUALITY_SIGNAL_SEED_OFFSET = 0x9E3779B97F4A7C15ULL;

        OdometryStep createNoisyOdometryStep(const ScenarioConfig &scenario, const gtsam::Pose3 &trueMotion, double startTimeSeconds,
                                             double endTimeSeconds, Random &random, Random &qualitySignalRandom) {
            const gtsam::Point3 trueTranslation = trueMotion.translation();
            const double translationNoise = scenario.odometryTranslationNoiseFloorMeters + scenario.odometryTranslationNoiseFraction * trueTranslation.norm();
            const gtsam::Point3 measuredTranslation = trueTranslation * (1 + scenario.odometryScaleError) +
                                                      gtsam::Point3(random.normal(translationNoise), random.normal(translationNoise),
                                                                    random.normal(scenario.odometryOffPlaneNoise));
            const gtsam::Rot3 measuredRotation = trueMotion.rotation() * gtsam::Rot3::Ypr(random.normal(scenario.odometryHeadingNoiseRadians),
                                                                                         random.normal(scenario.odometryOffPlaneNoise),
                                                                                         random.normal(scenario.odometryOffPlaneNoise));

            OdometryStep step;
            step.startTimeSeconds = startTimeSeconds;
            step.endTimeSeconds = endTimeSeconds;
            step.motion = gtsam::Pose3(measuredRotation, measuredTranslation);
            step.standardDeviations.x = scenario.reportedOdometryNoiseMultiplier * translationNoise;
            step.standardDeviations.y = scenario.reportedOdometryNoiseMultiplier * translationNoise;
            step.standardDeviations.yaw = scenario.reportedOdometryNoiseMultiplier * scenario.odometryHeadingNoiseRadians;
            const double offPlaneStandardDeviation = std::max(REPORTED_OFF_PLANE_STANDARD_DEVIATION,
                                                              scenario.reportedOdometryNoiseMultiplier * scenario.odometryOffPlaneNoise);
            step.standardDeviations.z = offPlaneStandardDeviation;
            step.standardDeviations.roll = offPlaneStandardDeviation;
            step.standardDeviations.pitch = offPlaneStandardDeviation;

            const double trueYawChangeRadians = trueMotion.rotation().yaw();
            step.wheelYawChangeRadians = trueYawChangeRadians * (1 + scenario.odometryScaleError) +
                                         qualitySignalRandom.normal(scenario.wheelYawNoiseFloorRadians +
                                                                    scenario.wheelYawNoiseFraction * std::abs(trueYawChangeRadians));
            step.kinematicResidualMeters = 0;
            return step;
        }

        gtsam::Pose3 addPlanarNoise(const gtsam::Pose3 &pose, double positionNoiseMeters, double headingNoiseRadians, Random &random) {
            return pose * gtsam::Pose3(gtsam::Rot3::Yaw(random.normal(headingNoiseRadians)),
                                       gtsam::Point3(random.normal(positionNoiseMeters), random.normal(positionNoiseMeters), 0));
        }

        /**
         * Takes a frame at the capture time, with pixel noise and any injected faults, and its candidate: a pose from an independent solve.
         */
        std::optional<PendingDelivery> captureFrame(const ScenarioConfig &scenario, const SimulatedCamera::Config &camera, const gtsam::Pose3 &truePose,
                                                    double captureTimeSeconds, Random &random, SimulationResult &result) {
            TagFrame frame;
            frame.cameraID = camera.cameraID;
            frame.captureTimeSeconds = captureTimeSeconds - camera.clockOffsetSeconds;

            for (const auto &[tagID, tag] : scenario.trueLayout.tags) {
                const std::optional<std::array<Eigen::Vector2d, 4>> corners = SimulatedCamera::detectTag(camera, truePose, tag);
                if (!corners.has_value())
                    continue;

                TagObservation observation;
                observation.tagID = tagID;
                for (int i = 0; i < 4; i++) {
                    observation.cornersPixels[i * 2] = corners.value()[i].x() + random.normal(camera.pixelNoiseStandardDeviation);
                    observation.cornersPixels[i * 2 + 1] = corners.value()[i].y() + random.normal(camera.pixelNoiseStandardDeviation);
                }
                frame.tags.push_back(observation);
            }
            if (frame.tags.empty())
                return std::nullopt;

            if (random.chance(scenario.flippedFrameProbability)) {
                // A mirrored detection: left and right corners swapped in every tag.
                for (TagObservation &tag : frame.tags) {
                    std::swap(tag.cornersPixels[0], tag.cornersPixels[2]);
                    std::swap(tag.cornersPixels[1], tag.cornersPixels[3]);
                    std::swap(tag.cornersPixels[4], tag.cornersPixels[6]);
                    std::swap(tag.cornersPixels[5], tag.cornersPixels[7]);
                }
                result.framesWithFlippedCorners++;
            }
            if (random.chance(scenario.outlierCornerProbability)) {
                TagObservation &tag = frame.tags[static_cast<size_t>(random.uniform() * frame.tags.size()) % frame.tags.size()];
                const int corner = static_cast<int>(random.uniform() * 4) % 4;
                tag.cornersPixels[corner * 2] += scenario.outlierCornerPixels;
                tag.cornersPixels[corner * 2 + 1] -= scenario.outlierCornerPixels / 2;
                result.framesWithOutlierCorner++;
            }

            PendingDelivery delivery;
            delivery.deliveryTimeSeconds = captureTimeSeconds + camera.meanLatencySeconds + random.uniform(-camera.latencyJitterSeconds, camera.latencyJitterSeconds);
            delivery.frame = frame;

            if (scenario.shouldGenerateCandidates) {
                PoseCandidate candidate;
                candidate.cameraID = camera.cameraID;
                candidate.timeSeconds = frame.captureTimeSeconds;
                candidate.tagCount = scenario.areCandidatesSingleTag ? 1 : static_cast<int>(frame.tags.size());
                candidate.ambiguity = candidate.tagCount >= 2 ? 0 : random.uniform(0, 0.3);
                candidate.fieldToRobot = addPlanarNoise(truePose, scenario.candidatePositionNoiseMeters, scenario.candidateHeadingNoiseRadians, random) *
                                         scenario.candidateError;
                if (candidate.tagCount == 1 && random.chance(scenario.flippedSingleTagCandidateProbability)) {
                    // The other solution of a single tag: a wrong heading, and a position thrown off with it, the same for every flipped
                    // candidate of this camera.
                    const double sign = camera.cameraID % 2 == 0 ? 1 : -1;
                    candidate.fieldToRobot = candidate.fieldToRobot * gtsam::Pose3(gtsam::Rot3::Yaw(sign * 1.0), gtsam::Point3(0.4, 0.3 * sign, 0));
                }
                delivery.candidate = candidate;
            }

            return delivery;
        }
    }

    double SimulationResult::calculateRmsPositionErrorMeters(double fromTimeSeconds) const {
        double squaredErrorSum = 0;
        int count = 0;
        for (const CycleRecord &record : records) {
            if (!record.hasPose || record.timeSeconds < fromTimeSeconds)
                continue;
            const double error = calculatePlanarDistanceMeters(record.estimatedPose, record.truePose);
            squaredErrorSum += error * error;
            count++;
        }
        return count == 0 ? INFINITY : std::sqrt(squaredErrorSum / count);
    }

    double SimulationResult::calculateMaximumPositionErrorMeters(double fromTimeSeconds) const {
        double maximumError = 0;
        for (const CycleRecord &record : records)
            if (record.timeSeconds >= fromTimeSeconds)
                maximumError = std::max(maximumError, record.hasPose ? calculatePlanarDistanceMeters(record.estimatedPose, record.truePose) : INFINITY);
        return maximumError;
    }

    double SimulationResult::calculateMaximumHeadingErrorRadians(double fromTimeSeconds) const {
        double maximumError = 0;
        for (const CycleRecord &record : records)
            if (record.timeSeconds >= fromTimeSeconds)
                maximumError = std::max(maximumError, record.hasPose ? calculateHeadingDifferenceRadians(record.estimatedPose, record.truePose) : INFINITY);
        return maximumError;
    }

    double SimulationResult::calculateMaximumOdometryOnlyErrorMeters(double fromTimeSeconds) const {
        double maximumError = 0;
        for (const CycleRecord &record : records)
            if (record.timeSeconds >= fromTimeSeconds)
                maximumError = std::max(maximumError, calculatePlanarDistanceMeters(record.odometryOnlyPose, record.truePose));
        return maximumError;
    }

    std::string Simulation::getDataPath(const std::string &fileName) {
        const char *overridingDirectory = std::getenv("GTSAMLOCALIZER_SIMULATOR_DATA_DIRECTORY");
        const std::string directory = overridingDirectory != nullptr && *overridingDirectory != '\0' ? overridingDirectory
                                                                                                      : GTSAMLOCALIZER_SIMULATOR_DATA_DIRECTORY;
        return directory + "/" + fileName;
    }

    ScenarioConfig Simulation::createDefaultScenario() {
        ScenarioConfig scenario;
        scenario.trueLayout = FieldLayout::load(getDataPath(DEFAULT_LAYOUT_FILE_NAME));
        scenario.cameras = SimulatedCamera::loadRig(getDataPath(GENERIC_CAMERA_RIG_FILE_NAME));
        return scenario;
    }

    LocalizerConfig Simulation::createLocalizerConfig(const ScenarioConfig &scenario) {
        LocalizerConfig config;
        config.tags = scenario.trueLayout.tags;
        config.fieldLengthMeters = scenario.trueLayout.lengthMeters;
        config.fieldWidthMeters = scenario.trueLayout.widthMeters;
        for (const SimulatedCamera::Config &simulatedCamera : scenario.cameras) {
            CameraConfig camera;
            camera.robotToCamera = simulatedCamera.robotToCamera;
            camera.intrinsics = simulatedCamera.intrinsics;
            camera.pixelStandardDeviation = 1.0;
            config.cameras[simulatedCamera.cameraID] = camera;
        }
        return config;
    }

    SimulationResult Simulation::run(const ScenarioConfig &scenario, const LocalizerConfig &localizerConfig, const std::optional<MapState> &map) {
        SimulationResult result;
        Random random(scenario.seed);
        Random qualitySignalRandom(scenario.seed ^ QUALITY_SIGNAL_SEED_OFFSET);
        const Trajectory trajectory(scenario.trajectory, scenario.shifts);
        Localizer localizer(localizerConfig, map);

        const double odometryPeriodSeconds = 1.0 / scenario.odometryRateHertz;
        int64_t odometrySampleIndex = 0;
        gtsam::Pose3 odometryOnlyPose = trajectory.getTruePose(0);
        std::vector<double> nextCaptureTimesSeconds;
        for (const SimulatedCamera::Config &camera : scenario.cameras)
            nextCaptureTimesSeconds.push_back(camera.firstCaptureTimeSeconds);
        std::vector<PendingDelivery> pendingDeliveries;

        const int cycleCount = static_cast<int>(std::llround(scenario.durationSeconds / scenario.loopPeriodSeconds));
        for (int cycle = 1; cycle <= cycleCount; cycle++) {
            const double nowSeconds = cycle * scenario.loopPeriodSeconds;
            const double previousSeconds = (cycle - 1) * scenario.loopPeriodSeconds;
            CycleBatch batch;
            batch.cycleID = cycle;
            batch.cycleTimeSeconds = nowSeconds;

            while ((odometrySampleIndex + 1) * odometryPeriodSeconds <= nowSeconds + TIME_TOLERANCE_SECONDS) {
                const double startSeconds = odometrySampleIndex * odometryPeriodSeconds;
                const double endSeconds = (odometrySampleIndex + 1) * odometryPeriodSeconds;
                const gtsam::Pose3 trueMotion = trajectory.getSmoothPose(startSeconds).between(trajectory.getSmoothPose(endSeconds));
                const OdometryStep step = createNoisyOdometryStep(scenario, trueMotion, startSeconds, endSeconds, random, qualitySignalRandom);
                odometryOnlyPose = odometryOnlyPose * step.motion;
                batch.odometry.push_back(step);
                odometrySampleIndex++;
            }

            for (const ScenarioConfig::Reset &reset : scenario.resets) {
                const bool isDue = (reset.timeSeconds > previousSeconds && reset.timeSeconds <= nowSeconds) || (cycle == 1 && reset.timeSeconds <= 0);
                if (!isDue)
                    continue;
                PoseReset poseReset;
                poseReset.timeSeconds = std::max(reset.timeSeconds, 0.0);
                poseReset.fieldToRobot = trajectory.getTruePose(poseReset.timeSeconds) * reset.error;
                poseReset.standardDeviations = reset.standardDeviations;
                batch.resets.push_back(poseReset);
            }

            for (size_t i = 0; i < scenario.cameras.size(); i++) {
                while (nextCaptureTimesSeconds[i] <= nowSeconds + TIME_TOLERANCE_SECONDS) {
                    const double captureTimeSeconds = nextCaptureTimesSeconds[i];
                    nextCaptureTimesSeconds[i] += 1.0 / scenario.cameras[i].framesPerSecond;
                    if (isInBlackout(scenario, captureTimeSeconds))
                        continue;
                    std::optional<PendingDelivery> delivery = captureFrame(
                            scenario, scenario.cameras[i], trajectory.getTruePose(captureTimeSeconds), captureTimeSeconds, random, result);
                    if (delivery.has_value())
                        pendingDeliveries.push_back(std::move(delivery.value()));
                }
            }

            std::stable_sort(pendingDeliveries.begin(), pendingDeliveries.end(), [](const PendingDelivery &first, const PendingDelivery &second) {
                return first.deliveryTimeSeconds < second.deliveryTimeSeconds;
            });
            while (!pendingDeliveries.empty() && pendingDeliveries.front().deliveryTimeSeconds <= nowSeconds) {
                batch.tagFrames.push_back(pendingDeliveries.front().frame);
                if (pendingDeliveries.front().candidate.has_value())
                    batch.poseCandidates.push_back(pendingDeliveries.front().candidate.value());
                pendingDeliveries.erase(pendingDeliveries.begin());
            }

            for (const auto &[timeSeconds, wrongPose] : scenario.wrongCandidates) {
                if (timeSeconds <= previousSeconds || timeSeconds > nowSeconds)
                    continue;
                PoseCandidate candidate;
                candidate.cameraID = 0;
                candidate.timeSeconds = timeSeconds;
                candidate.fieldToRobot = wrongPose;
                candidate.tagCount = 3;
                batch.poseCandidates.push_back(candidate);
            }
            for (const double requestTimeSeconds : scenario.reinitRequestTimesSeconds)
                if (requestTimeSeconds > previousSeconds && requestTimeSeconds <= nowSeconds)
                    batch.shouldReinit = true;
            for (const double freezeTimeSeconds : scenario.freezeMapTimesSeconds)
                if (freezeTimeSeconds > previousSeconds && freezeTimeSeconds <= nowSeconds)
                    batch.shouldFreezeMap = true;

            if (scenario.shouldRecordBatches)
                result.batches.push_back(batch);
            const CycleResult cycleResult = localizer.process(batch);

            CycleRecord record;
            record.timeSeconds = cycleResult.hasPose ? cycleResult.poseTimeSeconds : nowSeconds;
            record.hasPose = cycleResult.hasPose;
            record.truePose = trajectory.getTruePose(record.timeSeconds);
            record.estimatedPose = cycleResult.fieldToRobot;
            record.odometryOnlyPose = odometryOnlyPose;
            record.health = cycleResult.health;
            record.fieldXStandardDeviationMeters = cycleResult.fieldXStandardDeviationMeters;
            record.fieldYStandardDeviationMeters = cycleResult.fieldYStandardDeviationMeters;
            record.isFaulted = cycleResult.isFaulted;
            result.records.push_back(record);

            for (const FrameReport &report : cycleResult.frameReports)
                result.frameDecisionCounts[report.decision]++;
            result.reinitEvents.insert(result.reinitEvents.end(), cycleResult.reinitEvents.begin(), cycleResult.reinitEvents.end());
            result.cycleResults.push_back(cycleResult);
        }

        result.finalEstimationReport = localizer.createEstimationReport();
        result.finalMap = localizer.exportMap();
        return result;
    }
}
