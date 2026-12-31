#include "gtsamlocalizer/Localizer.h"

#include "gtsamlocalizer/PoseValidation.h"

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <exception>
#include <initializer_list>
#include <limits>
#include <set>
#include <string>
#include <utility>

namespace gtsamlocalizer {
    namespace {
        /**
         * Eigen splits large matrix products to fit the processor's caches, and another split rounds differently. It asks the processor for
         * their sizes at the first product, so the same inputs could give results that differ in their last digits on another computer, or
         * from one run to the next on a processor whose cores differ. Its own default sizes are used on every processor instead, set as the
         * library loads, before anything is solved.
         */
        const bool ARE_CACHE_SIZES_FIXED = [] {
            Eigen::setCpuCacheSizes(Eigen::internal::defaultL1CacheSize, Eigen::internal::defaultL2CacheSize, Eigen::internal::defaultL3CacheSize);
            return true;
        }();

        /** A cap on the rewind buffer, so it stays bounded even if neither the odometry time nor the cycle time advances. */
        constexpr size_t MAXIMUM_REWIND_BUFFER_BATCHES = 1000;
        /** A cycle time is used only up to this long after the LOST time past the newest odometry. */
        constexpr double CYCLE_TIME_MARGIN_SECONDS = 1.0;
        /** With the gyro's tilt, how long a robot takes to climb about as high as its height may vary: the front half of a bump at speed. */
        constexpr double HEIGHT_CHANGE_SECONDS = 0.2;
        /** How far ahead of the newest odometry a reset may be stamped: enough for one given late in a slow robot loop. */
        constexpr double MAXIMUM_RESET_WAIT_SECONDS = 0.5;
        /** Above this the poses are closer together than any odometry, and only cost time. */
        constexpr int MAXIMUM_POSE_KEY_RATE_HERTZ = 250;
        /** A window of fewer poses leaves no room for a frame that arrives a little late. */
        constexpr int MINIMUM_SMOOTHER_LAG_KEYS = 5;
        constexpr double LOWEST_MINIMUM_STANDARD_DEVIATION = 1e-9;

        bool isFinite(double value) {
            return std::isfinite(value);
        }

        bool isFinitePositive(double value) {
            return std::isfinite(value) && value > 0;
        }

        bool isFiniteNonNegative(double value) {
            return std::isfinite(value) && value >= 0;
        }

        bool isNotNanPositive(double value) {
            return !std::isnan(value) && value > 0;
        }

        bool isNotNanNonNegative(double value) {
            return !std::isnan(value) && value >= 0;
        }

        bool isFinitePositiveStandardDeviations(const PoseStandardDeviations &standardDeviations) {
            for (const double value : {standardDeviations.x, standardDeviations.y, standardDeviations.z,
                                       standardDeviations.roll, standardDeviations.pitch, standardDeviations.yaw})
                if (!isFinitePositive(value))
                    return false;
            return true;
        }

        /**
         * @return whether the time can be a robot clock time, which starts at zero when the robot boots
         */
        bool isValidTime(double timeSeconds) {
            return std::isfinite(timeSeconds) && timeSeconds >= 0;
        }

        /** @return the first line with text in it: GTSAM's messages go on for many lines */
        std::string getFirstLine(const std::string &text) {
            const size_t start = text.find_first_not_of(" \r\n\t");
            return start == std::string::npos ? "" : text.substr(start, text.find_first_of("\r\n", start) - start);
        }

        /** A value of the config, with the name its error message calls it. */
        struct NamedValue {
            const char *name;
            double value;
        };

        /**
         * @param values       the values to check
         * @param isValueValid the check every value must pass
         * @param requirement  what the check requires, as it follows "must be" in the message
         * @return the error of the first value that fails the check, or an empty string when every value passes
         */
        std::string findValueError(std::initializer_list<NamedValue> values, bool (*isValueValid)(double), const std::string &requirement) {
            for (const NamedValue &namedValue : values)
                if (!isValueValid(namedValue.value))
                    return std::string(namedValue.name) + " must be " + requirement;
            return "";
        }

        /**
         * @return the first of the errors that is not empty, or an empty string
         */
        std::string findFirstError(std::initializer_list<std::string> errors) {
            for (const std::string &error : errors)
                if (!error.empty())
                    return error;
            return "";
        }

        const std::string FINITE_POSITIVE = "finite and positive";
        const std::string FINITE_NON_NEGATIVE = "finite and not negative";
        /** An upper limit may be infinite, to turn its check off. */
        const std::string POSITIVE = "positive (it may be infinite)";
        const std::string NON_NEGATIVE = "not negative (it may be infinite)";

        std::string findGeneralError(const LocalizerConfig &config) {
            const std::string valueError = findFirstError({
                findValueError({{"fieldLengthMeters", config.fieldLengthMeters},
                                {"fieldWidthMeters", config.fieldWidthMeters},
                                {"poseKeyRateHertz", config.poseKeyRateHertz},
                                {"smootherLagSeconds", config.smootherLagSeconds},
                                {"planarHeightStandardDeviationMeters", config.planarHeightStandardDeviationMeters},
                                {"planarTiltStandardDeviationRadians", config.planarTiltStandardDeviationRadians},
                                {"gyroTilt.heightStandardDeviationMeters", config.gyroTilt.heightStandardDeviationMeters},
                                {"gyroTilt.tiltStandardDeviationRadians", config.gyroTilt.tiltStandardDeviationRadians},
                                {"minimumStandardDeviation", config.minimumStandardDeviation},
                                // The speeds give a bridged gap its standard deviations, so they must be finite.
                                {"maximumSpeedMetersPerSecond", config.maximumSpeedMetersPerSecond},
                                {"maximumAngularSpeedRadiansPerSecond", config.maximumAngularSpeedRadiansPerSecond},
                                {"odometryScale", config.odometryScale}}, isFinitePositive, FINITE_POSITIVE),
                findValueError({{"degradedAfterSeconds", config.degradedAfterSeconds},
                                {"maximumFrameWaitSeconds", config.maximumFrameWaitSeconds},
                                {"covarianceIntervalSeconds", config.covarianceIntervalSeconds},
                                {"estimationReportIntervalSeconds", config.estimationReportIntervalSeconds},
                                {"estimationUpdateIntervalSeconds", config.estimationUpdateIntervalSeconds}}, isFiniteNonNegative, FINITE_NON_NEGATIVE),
                // A LOST time that never comes, a Huber threshold that keeps every corner quadratic, no limit on a step or a pixel.
                findValueError({{"lostAfterSeconds", config.lostAfterSeconds},
                                {"huberThreshold", config.huberThreshold},
                                {"maximumStandardDeviation", config.maximumStandardDeviation},
                                {"maximumOdometryStepSeconds", config.maximumOdometryStepSeconds},
                                {"maximumOdometryStepMeters", config.maximumOdometryStepMeters},
                                {"maximumOdometryStepRadians", config.maximumOdometryStepRadians},
                                {"maximumAbsolutePixel", config.maximumAbsolutePixel},
                                {"maximumAbsoluteFieldCoordinateMeters", config.maximumAbsoluteFieldCoordinateMeters},
                                {"maximumOdometryGapSeconds", config.maximumOdometryGapSeconds}}, isNotNanPositive, POSITIVE)});
            if (!valueError.empty())
                return valueError;
            if (config.relinearizeSkip < 1)
                return "relinearizeSkip must be at least 1";
            if (config.poseKeyRateHertz > MAXIMUM_POSE_KEY_RATE_HERTZ)
                return "poseKeyRateHertz must be at most " + std::to_string(MAXIMUM_POSE_KEY_RATE_HERTZ);
            if (config.smootherLagSeconds * config.poseKeyRateHertz < MINIMUM_SMOOTHER_LAG_KEYS)
                return "smootherLagSeconds must hold at least " + std::to_string(MINIMUM_SMOOTHER_LAG_KEYS) + " poses at poseKeyRateHertz";
            if (config.minimumStandardDeviation < LOWEST_MINIMUM_STANDARD_DEVIATION)
                return "minimumStandardDeviation must be at least 1e-9: the solver cannot work with smaller ones";
            if (!(config.degradedAfterSeconds < config.lostAfterSeconds))
                return "degradedAfterSeconds must be below lostAfterSeconds: health becomes DEGRADED before it becomes LOST";
            if (!(config.frameGateProbability > 0 && config.frameGateProbability < 1))
                return "frameGateProbability must be strictly between 0 and 1";
            if (!(config.minimumStandardDeviation < config.maximumStandardDeviation))
                return "minimumStandardDeviation must be below maximumStandardDeviation";
            if (config.odometryScaleMode == EstimationMode::ESTIMATED && !isFinitePositive(config.odometryScalePriorStandardDeviation))
                return "odometryScalePriorStandardDeviation must be finite and positive when the odometry scale is estimated";
            return "";
        }

        std::string findReinitError(const LocalizerConfig::Reinit &reinit) {
            if (reinit.minimumAgreeingCandidates < 1)
                return "reinit.minimumAgreeingCandidates must be at least 1";
            return findFirstError({
                findValueError({{"reinit.rewindBufferSeconds", reinit.rewindBufferSeconds}}, isFiniteNonNegative, FINITE_NON_NEGATIVE),
                findValueError({{"reinit.candidateWindowSeconds", reinit.candidateWindowSeconds},
                                {"reinit.agreementDistanceMeters", reinit.agreementDistanceMeters},
                                {"reinit.agreementAngleRadians", reinit.agreementAngleRadians},
                                {"reinit.positionStandardDeviationMeters", reinit.positionStandardDeviationMeters},
                                {"reinit.headingStandardDeviationRadians", reinit.headingStandardDeviationRadians}}, isFinitePositive, FINITE_POSITIVE),
                findValueError({{"reinit.maximumCandidateTagDistanceMeters", reinit.maximumCandidateTagDistanceMeters},
                                {"reinit.maximumCandidateReprojectionErrorPixels", reinit.maximumCandidateReprojectionErrorPixels}}, isNotNanPositive, POSITIVE),
                findValueError({{"reinit.maximumSingleTagAmbiguity", reinit.maximumSingleTagAmbiguity},
                                {"reinit.singleTagHeadingToleranceRadians", reinit.singleTagHeadingToleranceRadians},
                                {"reinit.headingCorrectionMinimumAngleRadians", reinit.headingCorrectionMinimumAngleRadians},
                                {"reinit.headingCorrectionMinimumSpanSeconds", reinit.headingCorrectionMinimumSpanSeconds},
                                {"reinit.cooldownSeconds", reinit.cooldownSeconds},
                                {"reinit.contradictionSeconds", reinit.contradictionSeconds}}, isNotNanNonNegative, NON_NEGATIVE)});
        }

        std::string findTagError(const LocalizerConfig &config) {
            for (const auto &[tagID, tag] : config.tags) {
                if (tagID < 0 || !isFinitePositive(tag.sizeMeters))
                    return "tag " + std::to_string(tagID) + " needs a non-negative ID and a finite positive size";
                if (!isPoseValid(tag.fieldToTag, config.maximumAbsoluteFieldCoordinateMeters))
                    return "tag " + std::to_string(tagID) + " has an invalid pose";
            }

            const TagEstimationConfig &tagEstimation = config.tagEstimation;
            if (tagEstimation.mode != EstimationMode::ESTIMATED)
                return "";
            const std::string priorError = findValueError(
                {{"tagEstimation.priorPositionStandardDeviationMeters", tagEstimation.priorPositionStandardDeviationMeters},
                 {"tagEstimation.priorAngleStandardDeviationRadians", tagEstimation.priorAngleStandardDeviationRadians},
                 {"tagEstimation.referenceTagHoldStandardDeviation", tagEstimation.referenceTagHoldStandardDeviation}},
                isFinitePositive, FINITE_POSITIVE + " when the tags are estimated");
            if (!priorError.empty())
                return priorError;
            if (tagEstimation.gauge != TagGauge::REFERENCE_TAG)
                return "";
            if (config.tags.count(tagEstimation.referenceTagID) == 0)
                return "the reference tag " + std::to_string(tagEstimation.referenceTagID) + " is not in the tag layout";
            // Holding only x, y and yaw needs a yaw: a tag lying flat (its face up or down) has none.
            if (tagEstimation.referenceTagHold == ReferenceTagHold::PLANAR_POSE &&
                std::abs(config.tags.at(tagEstimation.referenceTagID).fieldToTag.rotation().matrix()(2, 0)) > 0.9)
                return "the reference tag " + std::to_string(tagEstimation.referenceTagID) + " lies flat, so its yaw cannot be held";
            return "";
        }

        std::string findCameraError(int cameraID, const CameraConfig &camera) {
            const std::string cameraName = "camera " + std::to_string(cameraID);
            if (cameraID < 0)
                return cameraName + " needs a non-negative ID";
            if (!camera.intrinsics.allFinite() || !(camera.intrinsics[0] > 0) || !(camera.intrinsics[1] > 0))
                return cameraName + " needs finite intrinsics with positive focal lengths";
            if (!isFinitePositive(camera.pixelStandardDeviation))
                return cameraName + " needs a finite positive pixel standard deviation";
            if (!isFinite(camera.timeOffsetSeconds))
                return cameraName + " needs a finite time offset";
            // A mount is not a place on the field, so the field's coordinate limit does not apply to it.
            if (!isPoseValid(camera.robotToCamera))
                return cameraName + " has an invalid mount pose";
            if (camera.mountMode == EstimationMode::ESTIMATED && !isFinitePositiveStandardDeviations(camera.mountPriorStandardDeviations))
                return cameraName + "'s estimated mount needs finite positive prior standard deviations";
            if (camera.intrinsicsMode == EstimationMode::ESTIMATED &&
                (!camera.intrinsicsPriorStandardDeviations.allFinite() || !(camera.intrinsicsPriorStandardDeviations.minCoeff() > 0)))
                return cameraName + "'s estimated intrinsics need finite positive prior standard deviations";
            if (camera.timeOffsetMode == EstimationMode::ESTIMATED && !isFinitePositive(camera.timeOffsetPriorStandardDeviationSeconds))
                return cameraName + "'s estimated time offset needs a finite positive prior standard deviation";
            if (!isFiniteNonNegative(camera.captureTimeStandardDeviationSeconds) ||
                !isFinite(camera.captureTimeStandardDeviationSeconds * camera.captureTimeStandardDeviationSeconds))
                return cameraName + " needs a finite non-negative capture time standard deviation";
            if (!isFiniteNonNegative(camera.tagShiftStandardDeviationPixels) ||
                !isFinite(camera.tagShiftStandardDeviationPixels * camera.tagShiftStandardDeviationPixels))
                return cameraName + " needs a finite non-negative tag shift standard deviation";
            return "";
        }

        double getBatchLatestOdometryTimeSeconds(const CycleBatch &batch, double fallbackSeconds) {
            double latestSeconds = fallbackSeconds;
            for (const OdometryStep &step : batch.odometry)
                latestSeconds = std::max(latestSeconds, step.endTimeSeconds);
            return latestSeconds;
        }

        /**
         * @return the newest time in the batch: its cycle time or its newest odometry
         */
        double getBatchTimeSeconds(const CycleBatch &batch) {
            return getBatchLatestOdometryTimeSeconds(batch, batch.cycleTimeSeconds);
        }

        double limit(double value, double minimum, double maximum) {
            return std::min(std::max(value, minimum), maximum);
        }
    }

    Localizer::Localizer(const LocalizerConfig &config, const std::optional<MapState> &map)
            : config(map.has_value() ? applyMap(config, map.value()) : config) {
        try {
            const std::string mapError = map.has_value() ? map->findError() : "";
            if (!mapError.empty()) {
                enterFault("Invalid map: " + mapError);
                return;
            }
            const std::string configError = findConfigError(this->config);
            if (!configError.empty()) {
                enterFault("Invalid config: " + configError);
                return;
            }
            core = map.has_value() ? std::make_unique<LocalizerCore>(this->config, EstimatedQuantities(this->config, map.value()).createCarryOver(nullptr))
                                   : std::make_unique<LocalizerCore>(this->config);
            reinitManager = std::make_unique<ReinitManager>(this->config);
        } catch (const std::exception &exception) {
            enterFault("The localizer could not be created: " + getFirstLine(exception.what()));
        } catch (...) {
            enterFault("Unknown exception while creating the localizer");
        }
    }

    CycleResult Localizer::process(const CycleBatch &batch) {
        CycleResult result;
        result.cycleID = batch.cycleID;

        if (!isLocalizerFaulted) {
            try {
                bool hasOdometryTimeJumped = false;
                CycleBatch validBatch = removeInvalidInputs(batch, hasOdometryTimeJumped);
                if (hasOdometryTimeJumped)
                    startOver();
                if (validBatch.shouldFreezeMap)
                    freezeMap();
                addToRewindBuffer(validBatch);
                core->process(validBatch, result.frameReports);
                for (const FrameReport &report : result.frameReports) {
                    if (report.decision == FrameDecision::ACCEPTED)
                        acceptedFramesSinceReinit++;
                    else
                        rejectedFramesSinceReinit++;
                }

                reinitManager->addCandidates(validBatch.poseCandidates, validBatch.tagFrames);
                const std::optional<ReinitManager::Decision> decision = reinitManager->evaluate(*core, validBatch.shouldReinit);
                if (decision.has_value()) {
                    rewindAndReplay(decision.value());
                    ReinitEvent event = decision->event;
                    event.acceptedFramesSincePreviousReinit = acceptedFramesSinceReinit;
                    event.rejectedFramesSincePreviousReinit = rejectedFramesSinceReinit;
                    acceptedFramesSinceReinit = 0;
                    rejectedFramesSinceReinit = 0;
                    reinitCount++;
                    result.reinitEvents.push_back(event);
                }

                core->fillResult(result);
            } catch (const std::exception &exception) {
                enterFault("The solver failed: " + getFirstLine(exception.what()));
            } catch (...) {
                enterFault("Unknown exception while processing a batch");
            }
        }

        result.inputProblemCounts = inputProblemCounts;
        result.reinitCount = reinitCount;
        if (isLocalizerFaulted) {
            result.isFaulted = true;
            result.faultMessage = faultMessage;
            result.hasPose = false;
            result.hasCovariance = false;
            result.health = Health::LOST;
        }
        return result;
    }

    std::optional<gtsam::Pose3> Localizer::getPoseAt(double timeSeconds) const {
        if (isLocalizerFaulted)
            return std::nullopt;
        try {
            return core->getPoseAt(timeSeconds);
        } catch (...) {
            return std::nullopt;
        }
    }

    gtsam::Rot3 Localizer::getTiltAt(double timeSeconds) const {
        return isLocalizerFaulted ? gtsam::Rot3() : core->getTilt(timeSeconds);
    }

    bool Localizer::isFaulted() const {
        return isLocalizerFaulted;
    }

    const std::string &Localizer::getFaultMessage() const {
        return faultMessage;
    }

    std::string Localizer::findConfigError(const LocalizerConfig &config) {
        const std::string error = findFirstError({findGeneralError(config), findReinitError(config.reinit), findTagError(config)});
        if (!error.empty())
            return error;
        for (const auto &[cameraID, camera] : config.cameras) {
            const std::string cameraError = findCameraError(cameraID, camera);
            if (!cameraError.empty())
                return cameraError;
        }
        return "";
    }

    std::vector<std::string> Localizer::findConfigWarnings(const LocalizerConfig &config) {
        std::vector<std::string> warnings;
        const bool areTagsEstimated = config.tagEstimation.mode == EstimationMode::ESTIMATED;
        bool isAnyMountEstimated = false, isAnyIntrinsicsEstimated = false;
        for (const auto &[cameraID, camera] : config.cameras) {
            isAnyMountEstimated = isAnyMountEstimated || camera.mountMode == EstimationMode::ESTIMATED;
            isAnyIntrinsicsEstimated = isAnyIntrinsicsEstimated || camera.intrinsicsMode == EstimationMode::ESTIMATED;
            if (camera.mountMode == EstimationMode::ESTIMATED && camera.intrinsicsMode == EstimationMode::ESTIMATED)
                warnings.push_back("Camera " + std::to_string(cameraID) + "'s mount and intrinsics are both estimated, and they trade off: the "
                                   "principal point against the mount's rotation. Calibrate the intrinsics first.");
        }
        if (areTagsEstimated && isAnyMountEstimated)
            warnings.push_back("Tags and camera mounts are both estimated, and they trade off: a mount error and a tag error can explain the same "
                               "pixels. Calibrate the mounts first, then learn the tags.");
        if (areTagsEstimated && isAnyIntrinsicsEstimated)
            warnings.push_back("Tags and intrinsics are both estimated, and they trade off. Calibrate the intrinsics first, then learn the tags.");
        if ((areTagsEstimated || isAnyMountEstimated) && config.gyroTilt.isEnabled)
            warnings.push_back("Tags or camera mounts are estimated while the gyro's tilt is on, which holds the robot to the floor less tightly, "
                               "and the floor is what keeps them level. Estimate them on the flat part of the field with gyroTilt off.");
        if (config.reinit.isEnabled && config.reinit.rewindBufferSeconds < config.reinit.candidateWindowSeconds)
            warnings.push_back("reinit.rewindBufferSeconds is below reinit.candidateWindowSeconds, so a recovery can start from a pose older than "
                               "the odometry kept for it, and miss the robot's motion in between.");
        return warnings;
    }

    std::vector<std::string> Localizer::getConfigWarnings() const {
        return findConfigWarnings(config);
    }

    MapState Localizer::exportMap() const {
        if (isLocalizerFaulted)
            return {};
        // After a freeze nothing is estimated any more, so the map learned up to the freeze is the one to save.
        if (frozenMap.has_value())
            return frozenMap.value();
        try {
            return core->exportMap();
        } catch (...) {
            return {};
        }
    }

    std::optional<MapState> Localizer::refineMap(int maximumIterations, RefineSummary *summary) {
        if (isLocalizerFaulted || frozenMap.has_value())
            return std::nullopt;
        // What is pending changes the smoother, and a failure there can leave it half updated, so it faults as a cycle would; the batch solve
        // after it works on a copy, and its failure leaves the localizer as it was.
        try {
            core->solvePending();
        } catch (const std::exception &exception) {
            enterFault(exception.what());
            return std::nullopt;
        } catch (...) {
            enterFault("Unknown exception while solving what was pending");
            return std::nullopt;
        }
        try {
            return core->refineMap(maximumIterations, summary);
        } catch (...) {
            return std::nullopt;
        }
    }

    /**
     * Fixes every estimated quantity at its current estimate, in a graph that takes over the robot's odometry history and pose, so nothing
     * jumps and later reinits still work. With nothing estimated, as when the flag is held for several cycles, it does nothing.
     */
    void Localizer::freezeMap() {
        if (!core->getEstimatedQuantities().hasVariables())
            return;
        core->solvePending();
        frozenMap = core->exportMap();

        LocalizerConfig frozenConfig = applyMap(config, frozenMap.value());
        frozenConfig.tagEstimation.mode = EstimationMode::FIXED;
        frozenConfig.odometryScaleMode = EstimationMode::FIXED;
        for (auto &[cameraID, camera] : frozenConfig.cameras) {
            camera.mountMode = EstimationMode::FIXED;
            camera.intrinsicsMode = EstimationMode::FIXED;
            camera.timeOffsetMode = EstimationMode::FIXED;
        }
        config = frozenConfig;
        std::unique_ptr<LocalizerCore> frozenCore = std::make_unique<LocalizerCore>(config);
        frozenCore->continueFrom(*core);
        core = std::move(frozenCore);
    }

    EstimationReport Localizer::createEstimationReport() const {
        if (isLocalizerFaulted)
            return {};
        try {
            return core->createEstimationReport();
        } catch (...) {
            return {};
        }
    }

    /**
     * Odometry steps are differences of absolute encoder readings, so a long step still measures the motion, and consecutive steps meet.
     * A gap between steps means samples were lost, or a step was dropped as invalid. A gap is bridged with a step that admits the robot may
     * have moved anywhere it could reach, so the pose becomes uncertain instead of confidently wrong. A step much further away in time is held
     * until the next step: if the odometry continues from it, the clock changed and the history cannot be joined to it; if not, it was a bad
     * sample and is dropped.
     */
    CycleBatch Localizer::removeInvalidInputs(const CycleBatch &batch, bool &hasOdometryTimeJumped) {
        CycleBatch validBatch;
        validBatch.cycleID = batch.cycleID;
        validBatch.shouldReinit = batch.shouldReinit;
        validBatch.shouldFreezeMap = batch.shouldFreezeMap;
        validBatch.odometry.reserve(batch.odometry.size());
        validBatch.tagFrames.reserve(batch.tagFrames.size());
        validBatch.poseCandidates.reserve(batch.poseCandidates.size());
        hasOdometryTimeJumped = false;

        const auto addOdometryStep = [&](const OdometryStep &step) {
            OdometryStep limitedStep = step;
            // The motion of dropped overlapping steps, such as after the clock stepped back, is lost, so this step admits it too.
            if (droppedOverlapSeconds > 0) {
                const PoseStandardDeviations lostMotion = createOdometryGapStep(0, droppedOverlapSeconds).standardDeviations;
                limitedStep.standardDeviations.x = std::hypot(step.standardDeviations.x, lostMotion.x);
                limitedStep.standardDeviations.y = std::hypot(step.standardDeviations.y, lostMotion.y);
                limitedStep.standardDeviations.yaw = std::hypot(step.standardDeviations.yaw, lostMotion.yaw);
                droppedOverlapSeconds = 0;
            }
            // The wheels do not measure a climb, so while the height is free, a step says that it may have changed.
            if (config.gyroTilt.isEnabled) {
                limitedStep.standardDeviations.z = std::hypot(step.standardDeviations.z, config.gyroTilt.heightStandardDeviationMeters *
                        std::sqrt((step.endTimeSeconds - step.startTimeSeconds) / HEIGHT_CHANGE_SECONDS));
            }
            limitedStep.standardDeviations = limitStandardDeviations(limitedStep.standardDeviations);
            validBatch.odometry.push_back(std::move(limitedStep));
            lastOdometryEndTimeSeconds = step.endTimeSeconds;
            lastGyroRollRadians = step.gyroRollRadians;
            lastGyroPitchRadians = step.gyroPitchRadians;
            hasOdometry = true;
        };
        for (const OdometryStep &step : batch.odometry) {
            if (!isValid(step)) {
                inputProblemCounts.odometry++;
                continue;
            }
            if (timeJumpStep.has_value()) {
                if (std::abs(step.startTimeSeconds - timeJumpStep->endTimeSeconds) <= config.maximumOdometryGapSeconds) {
                    validBatch.odometry.clear();
                    hasOdometryTimeJumped = true;
                    inputProblemCounts.odometryTimeJumps++;
                    addOdometryStep(timeJumpStep.value());
                } else {
                    inputProblemCounts.odometry++;
                }
                timeJumpStep.reset();
            }
            if (hasOdometry) {
                const double gapSeconds = step.startTimeSeconds - lastOdometryEndTimeSeconds;
                if (std::abs(gapSeconds) > config.maximumOdometryGapSeconds) {
                    timeJumpStep = step;
                    continue;
                }
                if (gapSeconds < -OdometryChain::CONTINUITY_TOLERANCE_SECONDS) {
                    // It overlaps odometry already received: a repeated step, or the clock stepped back a little.
                    inputProblemCounts.odometry++;
                    droppedOverlapSeconds += step.endTimeSeconds - step.startTimeSeconds;
                    continue;
                }
                if (gapSeconds > OdometryChain::CONTINUITY_TOLERANCE_SECONDS) {
                    validBatch.odometry.push_back(createOdometryGapStep(lastOdometryEndTimeSeconds, step.startTimeSeconds));
                    inputProblemCounts.odometryGaps++;
                }
            }
            addOdometryStep(step);
        }

        // A cycle time far past the odometry is a bad clock value: kept, it would hold the health at LOST and prune every candidate for good.
        const bool isCycleTimeUsable = hasOdometry && isValidTime(batch.cycleTimeSeconds) &&
                                       batch.cycleTimeSeconds <= lastOdometryEndTimeSeconds + config.lostAfterSeconds + CYCLE_TIME_MARGIN_SECONDS;
        validBatch.cycleTimeSeconds = isCycleTimeUsable ? batch.cycleTimeSeconds : 0;

        // A reset older than the odometry history cannot be placed at its own time, so it is dropped instead of being applied at a wrong one.
        // Only a reset given before the odometry starts, while the robot is still disabled after boot, may be up to a gap older. One far ahead
        // of the odometry has a wrong time, and would move the pose by surprise once the odometry reached it, so it is dropped too.
        double oldestResetTimeSeconds = -std::numeric_limits<double>::infinity();
        if (!hasOdometryTimeJumped && !core->getOdometryChain().isEmpty())
            oldestResetTimeSeconds = core->getOdometryChain().getStartTimeSeconds() - OdometryChain::CONTINUITY_TOLERANCE_SECONDS;
        else if (!validBatch.odometry.empty())
            oldestResetTimeSeconds = validBatch.odometry.front().startTimeSeconds - config.maximumOdometryGapSeconds;
        // Before any odometry, or while a step far away in time waits to show whether the clock changed, a reset cannot be judged yet, so
        // it waits (the newest by time) until it can.
        const bool canPlaceResets = hasOdometry && !timeJumpStep.has_value();
        const bool hasWaitingResetToPlace = resetWaitingForOdometry.has_value() && canPlaceResets;
        if (!batch.resets.empty() || hasWaitingResetToPlace) {
            std::vector<PoseReset> resets;
            resets.reserve(batch.resets.size() + (hasWaitingResetToPlace ? 1 : 0));
            if (hasWaitingResetToPlace) {
                resets.push_back(resetWaitingForOdometry.value());
                resetWaitingForOdometry.reset();
            }
            resets.insert(resets.end(), batch.resets.begin(), batch.resets.end());
            for (const PoseReset &reset : resets) {
                if (!isValid(reset)) {
                    inputProblemCounts.resets++;
                    continue;
                }
                PoseReset limitedReset = reset;
                limitedReset.standardDeviations = limitStandardDeviations(reset.standardDeviations);
                if (!canPlaceResets) {
                    if (!resetWaitingForOdometry.has_value() || limitedReset.timeSeconds >= resetWaitingForOdometry->timeSeconds)
                        resetWaitingForOdometry = limitedReset;
                    continue;
                }
                if (limitedReset.timeSeconds < oldestResetTimeSeconds ||
                    limitedReset.timeSeconds > lastOdometryEndTimeSeconds + MAXIMUM_RESET_WAIT_SECONDS) {
                    inputProblemCounts.resets++;
                    continue;
                }
                validBatch.resets.push_back(limitedReset);
            }
        }

        for (const TagFrame &frame : batch.tagFrames) {
            if (frame.tags.empty())
                continue;
            if (!isValid(frame)) {
                inputProblemCounts.tagFrames++;
                continue;
            }
            for (const TagObservation &tag : frame.tags)
                if (config.tags.count(tag.tagID) == 0)
                    inputProblemCounts.unknownTags++;
            validBatch.tagFrames.push_back(frame);
        }
        for (const PoseCandidate &candidate : batch.poseCandidates) {
            if (isValid(candidate))
                validBatch.poseCandidates.push_back(candidate);
            else
                inputProblemCounts.poseCandidates++;
        }

        return validBatch;
    }

    OdometryStep Localizer::createOdometryGapStep(double startTimeSeconds, double endTimeSeconds) const {
        const double gapSeconds = endTimeSeconds - startTimeSeconds;
        OdometryStep step;
        step.startTimeSeconds = startTimeSeconds;
        step.endTimeSeconds = endTimeSeconds;
        step.standardDeviations.x = config.maximumSpeedMetersPerSecond * gapSeconds;
        step.standardDeviations.y = config.maximumSpeedMetersPerSecond * gapSeconds;
        step.standardDeviations.yaw = config.maximumAngularSpeedRadiansPerSecond * gapSeconds;
        step.standardDeviations.z = config.getFloorHeightStandardDeviationMeters();
        step.standardDeviations.roll = config.getFloorTiltStandardDeviationRadians();
        step.standardDeviations.pitch = config.getFloorTiltStandardDeviationRadians();
        step.gyroRollRadians = lastGyroRollRadians;
        step.gyroPitchRadians = lastGyroPitchRadians;
        step.standardDeviations = limitStandardDeviations(step.standardDeviations);
        return step;
    }

    PoseStandardDeviations Localizer::limitStandardDeviations(const PoseStandardDeviations &standardDeviations) const {
        const double minimum = config.minimumStandardDeviation, maximum = config.maximumStandardDeviation;
        return {limit(standardDeviations.x, minimum, maximum), limit(standardDeviations.y, minimum, maximum),
                limit(standardDeviations.z, minimum, maximum), limit(standardDeviations.roll, minimum, maximum),
                limit(standardDeviations.pitch, minimum, maximum), limit(standardDeviations.yaw, minimum, maximum)};
    }

    void Localizer::startOver() {
        core = std::make_unique<LocalizerCore>(config, core->createCarryOver());
        reinitManager = std::make_unique<ReinitManager>(config);
        rewindBuffer.clear();
    }

    bool Localizer::isValid(const OdometryStep &step) const {
        if (!isValidTime(step.startTimeSeconds) || !isValidTime(step.endTimeSeconds) || !isValid(step.motion) || !isValid(step.standardDeviations))
            return false;
        if (!(step.endTimeSeconds > step.startTimeSeconds) || step.endTimeSeconds - step.startTimeSeconds > config.maximumOdometryStepSeconds)
            return false;
        return step.motion.translation().norm() <= config.maximumOdometryStepMeters &&
               gtsam::Rot3::Logmap(step.motion.rotation()).norm() <= config.maximumOdometryStepRadians;
    }

    bool Localizer::isValid(const PoseReset &reset) const {
        return isValidTime(reset.timeSeconds) && isValid(reset.fieldToRobot) && isValid(reset.standardDeviations);
    }

    bool Localizer::isValid(const TagFrame &frame) const {
        if (!isValidTime(frame.captureTimeSeconds))
            return false;
        if (frame.robotToCamera.has_value() && !isValid(frame.robotToCamera.value()))
            return false;

        std::set<int> tagIDs;
        for (const TagObservation &tag : frame.tags) {
            if (!tagIDs.insert(tag.tagID).second)
                return false;
            for (const double pixel : tag.cornersPixels)
                if (!isFinite(pixel) || std::abs(pixel) > config.maximumAbsolutePixel)
                    return false;
        }
        return true;
    }

    bool Localizer::isValid(const PoseCandidate &candidate) const {
        return isValidTime(candidate.timeSeconds) && isValid(candidate.fieldToRobot) && isFinite(candidate.ambiguity) &&
               candidate.ambiguity >= 0 && candidate.tagCount >= 1;
    }

    /**
     * A pose is valid when it is finite, inside the limit, and its rotation is a real rotation: orthonormal, and not a reflection.
     */
    bool Localizer::isValid(const gtsam::Pose3 &pose) const {
        return isPoseValid(pose, config.maximumAbsoluteFieldCoordinateMeters);
    }

    bool Localizer::isValid(const PoseStandardDeviations &standardDeviations) const {
        const double values[] = {standardDeviations.x, standardDeviations.y, standardDeviations.z,
                                 standardDeviations.roll, standardDeviations.pitch, standardDeviations.yaw};
        for (const double value : values)
            if (!isFinite(value) || !(value > 0))
                return false;
        return true;
    }

    void Localizer::addToRewindBuffer(const CycleBatch &batch) {
        rewindBuffer.push_back(batch);

        const double latestSeconds = std::max(lastOdometryEndTimeSeconds, getBatchTimeSeconds(batch));
        while (rewindBuffer.size() > MAXIMUM_REWIND_BUFFER_BATCHES ||
               (rewindBuffer.size() > 1 && getBatchTimeSeconds(rewindBuffer.front()) < latestSeconds - config.reinit.rewindBufferSeconds))
            rewindBuffer.pop_front();
    }

    void Localizer::rewindAndReplay(const ReinitManager::Decision &decision) {
        PoseReset reset;
        reset.timeSeconds = decision.timeSeconds;
        reset.fieldToRobot = decision.fieldToRobot;
        reset.standardDeviations.x = config.reinit.positionStandardDeviationMeters;
        reset.standardDeviations.y = config.reinit.positionStandardDeviationMeters;
        reset.standardDeviations.z = config.getFloorHeightStandardDeviationMeters();
        reset.standardDeviations.roll = config.getFloorTiltStandardDeviationRadians();
        reset.standardDeviations.pitch = config.getFloorTiltStandardDeviationRadians();
        reset.standardDeviations.yaw = config.reinit.headingStandardDeviationRadians;

        // What the old graph learned about tags and cameras carries over. It already holds the buffered frames, which the replay adds
        // again: a slight double counting of a few seconds of frames, accepted because a reinit is rare.
        std::unique_ptr<LocalizerCore> rebuiltCore = std::make_unique<LocalizerCore>(config, core->createCarryOver());
        bool hasAddedReset = false;
        std::vector<FrameReport> replayFrameReports;
        for (size_t i = 0; i < rewindBuffer.size(); i++) {
            CycleBatch batch = rewindBuffer[i];
            const bool isLastBatch = i == rewindBuffer.size() - 1;
            if (!hasAddedReset && (getBatchLatestOdometryTimeSeconds(batch, -1) >= decision.timeSeconds || isLastBatch)) {
                batch.resets.push_back(reset);
                hasAddedReset = true;
            } else if (!hasAddedReset) {
                // Before the reinit's time only the odometry matters. Its resets and frames would only build a graph that is thrown away.
                batch.resets.clear();
                batch.tagFrames.clear();
            }
            // A reset older than the reinit's time is older evidence, so it must not undo the reinit. A newer one still applies.
            batch.resets.erase(std::remove_if(batch.resets.begin(), batch.resets.end(), [&](const PoseReset &bufferedReset) {
                return bufferedReset.timeSeconds < decision.timeSeconds;
            }), batch.resets.end());
            rebuiltCore->process(batch, replayFrameReports);
        }

        core = std::move(rebuiltCore);
    }

    void Localizer::enterFault(const std::string &message) {
        isLocalizerFaulted = true;
        faultMessage = message;
    }
}
