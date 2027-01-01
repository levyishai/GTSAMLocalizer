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
        /** So are the noise formula's slips and collisions. */
        constexpr std::uint64_t SLIP_SEED_OFFSET = 0xD1B54A32D192ED03ULL;
        /** And the cameras' timing errors. */
        constexpr std::uint64_t CAPTURE_TIME_SEED_OFFSET = 0x94D049BB133111EBULL;

        /** The noise formula's slip and collision in progress. */
        struct SlipState {
            double slipEndSeconds = -1;
            double collisionEndSeconds = -1;
        };

        double square(double value) {
            return value * value;
        }

        /** @return a step's translation noise by the scenario's noise formula, without the collision factor, in meters */
        double calculateFormulaTranslationNoise(const ScenarioConfig::NoiseFormula &formula, double durationSeconds, double lengthMeters,
                                                double kinematicResidualMeters, double yawMismatchRadians) {
            return std::sqrt(square(formula.translationFloorMetersPerSquareRootSecond) * durationSeconds +
                             square(formula.translationMetersPerSquareRootMeter) * lengthMeters +
                             square(formula.kinematicResidualSpeedGainSquareRootSeconds * kinematicResidualMeters) / durationSeconds +
                             square(formula.yawMismatchSpeedGainMeterSquareRootSecondsPerRadian * yawMismatchRadians) / durationSeconds);
        }

        /** @return a step's rotation noise by the scenario's noise formula, without the collision factor, in radians */
        double calculateFormulaRotationNoise(const ScenarioConfig::NoiseFormula &formula, double durationSeconds, double rotationRadians) {
            return std::sqrt(square(formula.rotationFloorRadiansPerSquareRootSecond) * durationSeconds +
                             square(formula.rotationRadiansPerSquareRootRadian) * std::abs(rotationRadians));
        }

        /**
         * A step whose real noise follows the scenario's noise formula, from the step's own quality signals.
         */
        OdometryStep createFormulaOdometryStep(const ScenarioConfig &scenario, const gtsam::Pose3 &trueMotion, double startTimeSeconds,
                                               double endTimeSeconds, Random &random, Random &qualitySignalRandom, Random &slipRandom,
                                               SlipState &slipState) {
            const ScenarioConfig::NoiseFormula &formula = scenario.odometryNoiseFormula;
            const double durationSeconds = endTimeSeconds - startTimeSeconds;
            if (startTimeSeconds >= slipState.slipEndSeconds && slipRandom.chance(formula.slipsPerSecond * durationSeconds))
                slipState.slipEndSeconds = startTimeSeconds + slipRandom.uniform(formula.minimumSlipSeconds, formula.maximumSlipSeconds);
            if (startTimeSeconds >= slipState.collisionEndSeconds && slipRandom.chance(formula.collisionsPerSecond * durationSeconds))
                slipState.collisionEndSeconds = startTimeSeconds + formula.collisionSeconds;
            const bool isSlipping = startTimeSeconds < slipState.slipEndSeconds;
            const bool isColliding = startTimeSeconds < slipState.collisionEndSeconds;
            const double factor = isColliding ? formula.collisionFactor : 1;

            const double trueYawChangeRadians = trueMotion.rotation().yaw();
            const double rotationNoise = factor * calculateFormulaRotationNoise(formula, durationSeconds, trueYawChangeRadians);
            const double yawErrorRadians = random.normal(rotationNoise);
            const double rollErrorRadians = random.normal(scenario.odometryOffPlaneNoise);
            const double pitchErrorRadians = random.normal(scenario.odometryOffPlaneNoise);
            const gtsam::Rot3 measuredRotation = trueMotion.rotation() * gtsam::Rot3::Ypr(yawErrorRadians, pitchErrorRadians, rollErrorRadians);

            OdometryStep step;
            step.startTimeSeconds = startTimeSeconds;
            step.endTimeSeconds = endTimeSeconds;
            step.wheelYawChangeRadians = trueYawChangeRadians * (1 + scenario.odometryScaleError) +
                                         qualitySignalRandom.normal(scenario.wheelYawNoiseFloorRadians +
                                                                    scenario.wheelYawNoiseFraction * std::abs(trueYawChangeRadians));
            if (isSlipping)
                step.wheelYawChangeRadians += slipRandom.normal(formula.slipYawMismatchRadiansPerSecond * durationSeconds);
            step.kinematicResidualMeters = std::abs(slipRandom.normal(
                    (isSlipping ? formula.slipKinematicResidualMetersPerSecond : formula.kinematicResidualMetersPerSecond) * durationSeconds));
            step.isCollisionDetected = isColliding;

            const gtsam::Point3 trueTranslation = trueMotion.translation() * (1 + scenario.odometryScaleError);
            const double yawMismatchRadians = std::abs(std::remainder(step.wheelYawChangeRadians - measuredRotation.yaw(), 2 * PI));
            const double translationNoise = factor * calculateFormulaTranslationNoise(formula, durationSeconds, trueTranslation.head<2>().norm(),
                                                                                      step.kinematicResidualMeters, yawMismatchRadians);
            const double xErrorMeters = random.normal(translationNoise);
            const double yErrorMeters = random.normal(translationNoise);
            const double zErrorMeters = random.normal(scenario.odometryOffPlaneNoise);
            step.motion = gtsam::Pose3(measuredRotation, trueTranslation + gtsam::Point3(xErrorMeters, yErrorMeters, zErrorMeters));

            // The reported noise is the formula's from what the step measured, as a step builder computes it, times the multiplier.
            const double reportedTranslationNoise = factor * calculateFormulaTranslationNoise(
                    formula, durationSeconds, step.motion.translation().head<2>().norm(), step.kinematicResidualMeters, yawMismatchRadians);
            const double reportedRotationNoise = factor * calculateFormulaRotationNoise(formula, durationSeconds, measuredRotation.yaw());
            step.standardDeviations.x = scenario.reportedOdometryNoiseMultiplier * reportedTranslationNoise;
            step.standardDeviations.y = scenario.reportedOdometryNoiseMultiplier * reportedTranslationNoise;
            step.standardDeviations.yaw = scenario.reportedOdometryNoiseMultiplier * reportedRotationNoise;
            const double offPlaneStandardDeviation = std::max(REPORTED_OFF_PLANE_STANDARD_DEVIATION,
                                                              scenario.reportedOdometryNoiseMultiplier * scenario.odometryOffPlaneNoise);
            step.standardDeviations.z = offPlaneStandardDeviation;
            step.standardDeviations.roll = offPlaneStandardDeviation;
            step.standardDeviations.pitch = offPlaneStandardDeviation;
            return step;
        }

        OdometryStep createNoisyOdometryStep(const ScenarioConfig &scenario, const gtsam::Pose3 &trueMotion, double startTimeSeconds,
                                             double endTimeSeconds, Random &random, Random &qualitySignalRandom) {
            const gtsam::Point3 trueTranslation = trueMotion.translation();
            const double translationNoise = scenario.odometryTranslationNoiseFloorMeters + scenario.odometryTranslationNoiseFraction * trueTranslation.norm();
            // One draw per statement: the arguments of a call are evaluated in an order the language leaves to the compiler, so draws
            // inside one call would simulate different noise on different compilers. Each value is drawn last argument first, the
            // order in which MSVC and GCC evaluate the calls, which made the published results.
            const double zNoise = random.normal(scenario.odometryOffPlaneNoise);
            const double yNoise = random.normal(translationNoise);
            const double xNoise = random.normal(translationNoise);
            const gtsam::Point3 measuredTranslation = trueTranslation * (1 + scenario.odometryScaleError) + gtsam::Point3(xNoise, yNoise, zNoise);
            const double rollNoise = random.normal(scenario.odometryOffPlaneNoise);
            const double pitchNoise = random.normal(scenario.odometryOffPlaneNoise);
            const double yawNoise = random.normal(scenario.odometryHeadingNoiseRadians);
            const gtsam::Rot3 measuredRotation = trueMotion.rotation() * gtsam::Rot3::Ypr(yawNoise, pitchNoise, rollNoise);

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
            // The wheels' yaw and a residual of zero are reported, so the odometry calibration runs on these steps; their standard
            // deviations do not follow the noise formula (only the formula mode's do), which the noise fit finds and says.
            step.kinematicResidualMeters = 0;
            return step;
        }

        /** The robot's roll, pitch and height on the scenario's bumps. */
        struct Tilt {
            double rollRadians = 0;
            double pitchRadians = 0;
            double heightMeters = 0;

            /** @return the tilted robot's pose in the frame of its pose on the flat floor */
            gtsam::Pose3 toPose() const {
                return gtsam::Pose3(gtsam::Rot3::RzRyRx(rollRadians, pitchRadians, 0), gtsam::Point3(0, 0, heightMeters));
            }
        };

        Tilt getTilt(const ScenarioConfig &scenario, double timeSeconds) {
            for (const ScenarioConfig::Bump &bump : scenario.bumps) {
                const double progress = (timeSeconds - bump.startTimeSeconds) / bump.durationSeconds;
                if (progress <= 0 || progress >= 1)
                    continue;
                // A nose that points up is a negative pitch.
                const double tilt = std::sin(2 * PI * progress);
                return {bump.peakRollRadians * tilt, -bump.peakPitchRadians * tilt, bump.peakHeightMeters * square(std::sin(PI * progress))};
            }
            return {};
        }

        gtsam::Pose3 addPlanarNoise(const gtsam::Pose3 &pose, double positionNoiseMeters, double headingNoiseRadians, Random &random) {
            // One draw per statement, last argument first, as in createNoisyOdometryStep.
            const double yNoise = random.normal(positionNoiseMeters);
            const double xNoise = random.normal(positionNoiseMeters);
            const double headingNoise = random.normal(headingNoiseRadians);
            return pose * gtsam::Pose3(gtsam::Rot3::Yaw(headingNoise), gtsam::Point3(xNoise, yNoise, 0));
        }

        /**
         * Takes a frame at the capture time, with pixel noise and any injected faults, and its candidate: a pose from an independent solve.
         */
        std::optional<PendingDelivery> captureFrame(const ScenarioConfig &scenario, const SimulatedCamera::Config &camera, const gtsam::Pose3 &truePose,
                                                    double captureTimeSeconds, Random &random, Random &captureTimeRandom,
                                                    SimulationResult &result) {
            TagFrame frame;
            frame.cameraID = camera.cameraID;
            frame.captureTimeSeconds = captureTimeSeconds - camera.clockOffsetSeconds +
                                       captureTimeRandom.normal(camera.captureTimeStandardDeviationSeconds);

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
        config.gyroTilt.isEnabled = false;
        for (const SimulatedCamera::Config &simulatedCamera : scenario.cameras) {
            CameraConfig camera;
            camera.robotToCamera = simulatedCamera.robotToCamera;
            camera.intrinsics = simulatedCamera.intrinsics;
            // The simulated field and cameras are exact but for the errors a scenario asks for, so none of the defaults that allow for a real
            // field's apply.
            camera.pixelStandardDeviation = 1.0;
            camera.tagShiftStandardDeviationPixels = 0;
            camera.captureTimeStandardDeviationSeconds = 0;
            config.cameras[simulatedCamera.cameraID] = camera;
        }
        return config;
    }

    SimulationResult Simulation::run(const ScenarioConfig &scenario, const LocalizerConfig &localizerConfig, const std::optional<MapState> &map) {
        SimulationResult result;
        Random random(scenario.seed);
        Random qualitySignalRandom(scenario.seed ^ QUALITY_SIGNAL_SEED_OFFSET);
        Random slipRandom(scenario.seed ^ SLIP_SEED_OFFSET);
        Random captureTimeRandom(scenario.seed ^ CAPTURE_TIME_SEED_OFFSET);
        SlipState slipState;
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
                OdometryStep step = scenario.odometryNoiseFormula.isEnabled
                                          ? createFormulaOdometryStep(scenario, trueMotion, startSeconds, endSeconds, random, qualitySignalRandom,
                                                                      slipRandom, slipState)
                                          : createNoisyOdometryStep(scenario, trueMotion, startSeconds, endSeconds, random, qualitySignalRandom);
                if (scenario.isGyroTiltReported) {
                    const Tilt tilt = getTilt(scenario, endSeconds);
                    step.gyroRollRadians = tilt.rollRadians + scenario.gyroTiltErrorRadians;
                    step.gyroPitchRadians = tilt.pitchRadians + scenario.gyroTiltErrorRadians;
                }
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
                            scenario, scenario.cameras[i], trajectory.getTruePose(captureTimeSeconds) * getTilt(scenario, captureTimeSeconds).toPose(),
                            captureTimeSeconds, random, captureTimeRandom, result);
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
