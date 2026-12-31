#include "AllCalibration.h"

#include "ConfigOverrides.h"

#include <algorithm>
#include <cmath>
#include <ostream>
#include <sstream>

namespace gtsamlocalizer::tools {
    namespace {
        /** The joint refinement's tag priors: around the staged result, about what is left after the staged tags solve. */
        constexpr double REFINEMENT_TAG_PRIOR_POSITION_METERS = 0.05;
        constexpr double REFINEMENT_TAG_PRIOR_ANGLE_RADIANS = 3 * 3.14159265358979323846 / 180;

        std::optional<OdometryCalibrationResult> calibrateOdometryIfPossible(const std::vector<LogSegment> &segments,
                                                                             std::vector<LocalizerConfig> &configs, std::string &errorMessage,
                                                                             std::ostream &log) {
            std::optional<OdometryCalibrationResult> odometry = calibrateOdometry(segments, configs, errorMessage);
            applyOdometryScale(odometry, configs, log);
            return odometry;
        }

        /**
         * Moves every tag by the transform that brings the learned trusted tag onto its held pose, so the tags' relative geometry is kept in
         * the frame the joint solve holds.
         */
        std::vector<LocalizerConfig> moveTagsToTrustedFrame(std::vector<LocalizerConfig> configs, const TagsCalibrationResult &tags,
                                                           int trustedTagID, const gtsam::Pose3 &heldTrustedTagPose) {
            const auto trustedTag = tags.tags.find(trustedTagID);
            const gtsam::Pose3 correction = trustedTag != tags.tags.end() && (trustedTag->second.isSeen || trustedTag->second.isHeld)
                                            ? heldTrustedTagPose * trustedTag->second.value.inverse() : gtsam::Pose3();
            for (LocalizerConfig &config : configs) {
                for (const auto &[tagID, tag] : tags.tags)
                    if (config.tags.count(tagID) > 0)
                        config.tags.at(tagID).fieldToTag = correction * tag.value;
                if (config.tags.count(trustedTagID) > 0)
                    config.tags.at(trustedTagID).fieldToTag = heldTrustedTagPose;
            }
            return configs;
        }

        /**
         * @return why the segments cannot be calibrated, or an empty text when they can
         */
        std::string findSegmentsError(const std::vector<LogSegment> &segments, const std::vector<LocalizerConfig> &startConfigs) {
            if (segments.empty())
                return "No segments to calibrate";
            if (segments.size() != startConfigs.size())
                return "There are " + std::to_string(segments.size()) + " segments but " + std::to_string(startConfigs.size()) +
                       " start configs: every segment needs its own";
            return "";
        }

        void mergeTagStatistics(const TagObservationStatistics &statistics, TagObservationStatistics &merged) {
            if (statistics.frameCount == 0)
                return;
            if (merged.frameCount == 0) {
                merged = statistics;
                return;
            }
            const double squaredErrorSum = merged.rmsPixelError * merged.rmsPixelError * merged.frameCount +
                                           statistics.rmsPixelError * statistics.rmsPixelError * statistics.frameCount;
            merged.frameCount += statistics.frameCount;
            merged.rmsPixelError = std::sqrt(squaredErrorSum / merged.frameCount);
            merged.minimumDistanceMeters = std::min(merged.minimumDistanceMeters, statistics.minimumDistanceMeters);
            merged.maximumDistanceMeters = std::max(merged.maximumDistanceMeters, statistics.maximumDistanceMeters);
            merged.minimumViewAngleRadians = std::min(merged.minimumViewAngleRadians, statistics.minimumViewAngleRadians);
            merged.maximumViewAngleRadians = std::max(merged.maximumViewAngleRadians, statistics.maximumViewAngleRadians);
        }

        void setCamerasFree(LocalizerConfig &config, const CamerasOptions &camerasOptions) {
            for (auto &[cameraID, camera] : config.cameras) {
                camera.mountMode = EstimationMode::ESTIMATED;
                camera.timeOffsetMode = camerasOptions.shouldEstimateTimeOffsets ? EstimationMode::ESTIMATED : EstimationMode::FIXED;
                camera.intrinsicsMode = camerasOptions.shouldRefineIntrinsics ? EstimationMode::ESTIMATED : EstimationMode::FIXED;
                camera.mountPriorStandardDeviations = camerasOptions.mountPriorStandardDeviations;
                camera.timeOffsetPriorStandardDeviationSeconds = camerasOptions.timeOffsetPriorStandardDeviationSeconds;
            }
        }

        std::vector<LocalizerConfig> createStagedJointConfigs(const std::vector<LogSegment> &segments,
                                                              const std::vector<LocalizerConfig> &stagedCameraConfigs,
                                                              const CamerasCalibrationResult &cameras, const TagsCalibrationResult &tags,
                                                              const CamerasOptions &camerasOptions, const CalibrationSettings &settings) {
            std::vector<LocalizerConfig> jointConfigs = moveTagsToTrustedFrame(stagedCameraConfigs, tags, cameras.trustedTagID, cameras.trustedTagPose);
            for (size_t index = 0; index < jointConfigs.size(); index++) {
                LocalizerConfig &config = jointConfigs[index];
                config.smootherLagSeconds = getLagSeconds(settings, segments[index]);
                config.odometryScaleMode = EstimationMode::FIXED;
                config.tagEstimation.mode = EstimationMode::ESTIMATED;
                config.tagEstimation.gauge = TagGauge::REFERENCE_TAG;
                config.tagEstimation.referenceTagID = cameras.trustedTagID;
                config.tagEstimation.referenceTagHold = ReferenceTagHold::FULL_POSE;
                config.tagEstimation.priorPositionStandardDeviationMeters = REFINEMENT_TAG_PRIOR_POSITION_METERS;
                config.tagEstimation.priorAngleStandardDeviationRadians = REFINEMENT_TAG_PRIOR_ANGLE_RADIANS;
                setCamerasFree(config, camerasOptions);
                if (settings.priorOverrides.has_value()) {
                    std::string ignoredError;
                    applyConfigOverrides(settings.priorOverrides.value(), config, ignoredError);
                }
            }
            return jointConfigs;
        }

        /**
         * Solves the cameras and the tags at once on every segment, with each config as the caller set it up, and fills both results from
         * the combined estimates.
         *
         * @param startCameras             the cameras' values before this solve, for the results' start values
         * @param layoutConfig             the config with the layout, for the tags' start values
         * @param minimumFrameCount        a camera with fewer accepted frames, of any tags, keeps its start values
         * @param shouldReportTradeOffs    whether the localizer's warnings about quantities that trade off are passed on: not when the
         *                                 trusted tag is held, which removes the trade-off they warn about
         * @param heldTag                  the tag the solve holds whole, with its pose, if any
         * @param segmentEstimates         set to each segment's own estimates, for the check (unusable for a segment left out)
         */
        bool solveJointly(const std::vector<LogSegment> &segments, const std::vector<LocalizerConfig> &configs, const LocalizerConfig &startCameras,
                          const LocalizerConfig &layoutConfig, const TagsOptions &tagsOptions, const CalibrationSettings &settings,
                          int minimumFrameCount, bool shouldReportTradeOffs, const std::optional<std::pair<int, gtsam::Pose3>> &heldTag, std::ostream &log,
                          CamerasCalibrationResult &cameras, TagsCalibrationResult &tags, std::vector<FoldEstimates> &segmentEstimates,
                          std::string &errorMessage) {
            segmentEstimates.assign(segments.size(), FoldEstimates());
            std::map<int, std::vector<std::pair<gtsam::Pose3, Estimate>>> mounts, tagEstimates;
            std::map<int, std::vector<Estimate>> timeOffsets, intrinsics;
            std::map<int, TagObservationStatistics> statistics;
            std::map<int, int> acceptedFrameCounts;
            std::optional<MapState> lastMap;
            for (size_t index = 0; index < segments.size(); index++) {
                log << "Solving the cameras and the tags together, " << segments[index].name << "\n";
                RunOptions runOptions;
                runOptions.odometryNoise = settings.odometryNoise;
                const RunResult run = runSegment(segments[index], configs[index], runOptions);
                if (run.isFaulted || !run.hasStarted) {
                    cameras.excludedSegments.push_back(segments[index].name + (run.isFaulted ? ": the localizer faulted: " + run.faultMessage
                                                                                             : ": no pose candidate could start the solve"));
                    continue;
                }
                cameras.usedSegments.push_back(segments[index].name);
                if (!describeRefine(run).empty())
                    cameras.warnings.push_back(describeRefine(run));
                if (run.reinitCount > 0)
                    cameras.warnings.push_back(describeReinits(run));
                segmentEstimates[index] = collectFoldEstimates(run.map, configs[index]);
                for (const std::string &warning : run.configWarnings)
                    if (shouldReportTradeOffs && std::find(cameras.warnings.begin(), cameras.warnings.end(), warning) == cameras.warnings.end())
                        cameras.warnings.push_back(warning);
                for (const auto &[cameraID, decisionCounts] : run.frameDecisionCountsByCamera)
                    if (decisionCounts.count(FrameDecision::ACCEPTED) > 0)
                        acceptedFrameCounts[cameraID] += decisionCounts.at(FrameDecision::ACCEPTED);
                for (const auto &[tagID, tagStatistics] : run.report.tagStatistics)
                    mergeTagStatistics(tagStatistics, statistics[tagID]);
                for (const QuantityEstimate &quantity : collectQuantityEstimates(run.map, configs[index])) {
                    if (quantity.kind == QuantityKind::CAMERA_MOUNT) {
                        mounts[quantity.id].emplace_back(quantity.pose, quantity.estimate);
                    } else if (quantity.kind == QuantityKind::CAMERA_TIME_OFFSET) {
                        timeOffsets[quantity.id].push_back(quantity.estimate);
                    } else if (quantity.kind == QuantityKind::CAMERA_INTRINSICS) {
                        intrinsics[quantity.id].push_back(quantity.estimate);
                    } else if (quantity.kind == QuantityKind::TAG_POSE) {
                        const auto tagStatistics = run.report.tagStatistics.find(quantity.id);
                        if (tagStatistics != run.report.tagStatistics.end() && tagStatistics->second.frameCount > 0)
                            tagEstimates[quantity.id].emplace_back(quantity.pose, quantity.estimate);
                    }
                }
                lastMap = run.map;
                tags.tagEstimation = configs[index].tagEstimation;
            }
            if (!lastMap.has_value()) {
                errorMessage = "No segment can be used for the joint solve";
                return false;
            }
            tags.usedSegments = cameras.usedSegments;
            tags.excludedSegments = cameras.excludedSegments;
            tags.fieldLengthMeters = layoutConfig.fieldLengthMeters;
            tags.fieldWidthMeters = layoutConfig.fieldWidthMeters;

            for (const auto &[cameraID, camera] : startCameras.cameras) {
                CameraCalibration &calibration = cameras.cameras[cameraID];
                calibration.cameraID = cameraID;
                calibration.startMount = calibration.mount = camera.robotToCamera;
                calibration.startTimeOffsetSeconds = calibration.timeOffsetSeconds = camera.timeOffsetSeconds;
                calibration.startIntrinsics = calibration.intrinsics = camera.intrinsics;
                if (acceptedFrameCounts[cameraID] < minimumFrameCount) {
                    calibration.notCalibratedReason = "only " + std::to_string(acceptedFrameCounts[cameraID]) + " accepted frames (at least " +
                                                      std::to_string(minimumFrameCount) + " needed)";
                    continue;
                }
                if (mounts.count(cameraID) > 0) {
                    const auto [pose, estimate] = combinePoses(mounts.at(cameraID));
                    calibration.mount = pose;
                    calibration.mountCovariance = estimate.covariance;
                    calibration.isMountTightened = isTightened(estimate.covariance, estimate.priorStandardDeviations);
                }
                if (timeOffsets.count(cameraID) > 0) {
                    const Estimate estimate = combineEstimates(timeOffsets.at(cameraID));
                    calibration.timeOffsetSeconds = estimate.value(0);
                    calibration.timeOffsetStandardDeviationSeconds = std::sqrt(std::max(0.0, estimate.covariance(0, 0)));
                    calibration.isTimeOffsetTightened = isTightened(estimate.covariance, estimate.priorStandardDeviations);
                }
                if (intrinsics.count(cameraID) > 0) {
                    const Estimate estimate = combineEstimates(intrinsics.at(cameraID));
                    calibration.intrinsics = estimate.value;
                    calibration.intrinsicsCovariance = estimate.covariance;
                    calibration.areIntrinsicsTightened = isTightened(estimate.covariance, estimate.priorStandardDeviations);
                }
                calibration.isCalibrated = calibration.isMountTightened;
                calibration.notCalibratedReason = calibration.isCalibrated ? "" : "the data did not tighten its mount";
            }
            MapState baseMap = lastMap.value();
            for (auto &[cameraID, camera] : baseMap.cameras) {
                if (cameras.cameras.count(cameraID) == 0)
                    continue;
                camera.robotToCamera = cameras.cameras.at(cameraID).mount;
                camera.timeOffsetSeconds = cameras.cameras.at(cameraID).timeOffsetSeconds;
                camera.intrinsics = cameras.cameras.at(cameraID).intrinsics;
            }
            fillTagsResult(layoutConfig, tagEstimates, statistics, baseMap, tagsOptions, heldTag, tags);
            return true;
        }

        /**
         * Checks a joint result on logs it was not fitted on: the segments, each held out in turn, or the halves of the only one, each
         * solved jointly alone with the same config.
         *
         * @param startConfigs the values the calibration started from, for the comparison
         */
        MapValidation validateJointly(const std::vector<LogSegment> &segments, const std::vector<LocalizerConfig> &jointConfigs,
                                      const std::vector<LocalizerConfig> &startConfigs, const std::vector<FoldEstimates> &segmentEstimates,
                                      const CalibrationSettings &settings, std::ostream &log) {
            std::vector<size_t> usedIndices;
            for (size_t index = 0; index < segments.size(); index++)
                if (segmentEstimates[index].isUsable)
                    usedIndices.push_back(index);
            const ValidationFolds folds = createValidationFolds(segments, usedIndices);
            std::vector<FoldEstimates> foldEstimates;
            for (size_t fold = 0; fold < folds.segments.size(); fold++) {
                const size_t index = folds.segmentIndices[fold];
                if (!folds.isSplit) {
                    foldEstimates.push_back(segmentEstimates[index]);
                    continue;
                }
                log << "Checking: solving the cameras and the tags on " << folds.segments[fold].name << " alone\n";
                RunOptions runOptions;
                runOptions.odometryNoise = settings.odometryNoise;
                const RunResult run = runSegment(folds.segments[fold], jointConfigs[index], runOptions);
                foldEstimates.push_back(!run.isFaulted && run.hasStarted ? collectFoldEstimates(run.map, jointConfigs[index]) : FoldEstimates());
            }
            return validateMap(folds, foldEstimates, startConfigs, settings, log);
        }

        /**
         * Calibrates one fold alone from its start config, through the same three stages as the whole calibration: the cameras against the
         * trusted tag, the tags with those cameras, then both together.
         *
         * @return the fold's estimates, which say why when the fold cannot be calibrated alone
         */
        FoldEstimates calibrateFoldAlone(const LogSegment &segment, const LocalizerConfig &startConfig, const CamerasOptions &trustedTagOptions,
                                         const TagsOptions &stagedTagsOptions, const CamerasOptions &camerasOptions,
                                         const CalibrationSettings &settings) {
            const std::vector<LogSegment> foldSegments = {segment};
            const std::vector<LocalizerConfig> foldStartConfigs = {startConfig};
            // The fold's stages are not reported: only what they give is checked.
            std::ostringstream foldLog;
            std::string foldError;
            FoldEstimates notChecked;
            const std::optional<CamerasCalibrationResult> foldCameras = calibrateCameras(
                    foldSegments, foldStartConfigs, trustedTagOptions, settings, foldLog, foldError);
            // A fold too short to calibrate on its own is not checked, rather than counted against the result.
            if (!foldCameras.has_value()) {
                notChecked.unusableReason = "not checked: its cameras cannot be calibrated from it alone (" + foldError + ")";
                return notChecked;
            }
            const std::vector<LocalizerConfig> foldCameraConfigs = applyCameras(foldStartConfigs, foldCameras.value());
            const std::optional<TagsCalibrationResult> foldTags = calibrateTags(
                    foldSegments, foldCameraConfigs, stagedTagsOptions, settings, foldLog, foldError);
            if (!foldTags.has_value()) {
                notChecked.unusableReason = "not checked: its tags cannot be calibrated from it alone (" + foldError + ")";
                return notChecked;
            }
            const std::vector<LocalizerConfig> foldJointConfigs = createStagedJointConfigs(
                    foldSegments, foldCameraConfigs, foldCameras.value(), foldTags.value(), camerasOptions, settings);
            RunOptions runOptions;
            runOptions.odometryNoise = settings.odometryNoise;
            const RunResult run = runSegment(segment, foldJointConfigs.front(), runOptions);
            return !run.isFaulted && run.hasStarted ? collectFoldEstimates(run.map, foldJointConfigs.front()) : FoldEstimates();
        }

        /**
         * Checks a staged joint result on logs it was not fitted on. Each fold is calibrated alone from its own start config, so no held-out
         * fold leaks into the priors of another fold; the check therefore takes about as long as the calibration itself, once per fold.
         */
        MapValidation validateStagedJointly(const std::vector<LogSegment> &segments, const std::vector<LocalizerConfig> &startConfigs,
                                            const std::vector<FoldEstimates> &segmentEstimates, const CamerasOptions &trustedTagOptions,
                                            const TagsOptions &stagedTagsOptions, const CamerasOptions &camerasOptions,
                                            const std::pair<int, gtsam::Pose3> &heldTrustedTag, const CalibrationSettings &settings,
                                            std::ostream &log) {
            std::vector<size_t> usedIndices;
            for (size_t index = 0; index < segments.size(); index++)
                if (segmentEstimates[index].isUsable)
                    usedIndices.push_back(index);
            const ValidationFolds folds = createValidationFolds(segments, usedIndices);
            log << "Checking: each of the " << folds.segments.size() << " parts is calibrated alone, which takes about as long as the "
                   "calibration did, once per part\n";
            std::vector<FoldEstimates> foldEstimates;
            for (size_t fold = 0; fold < folds.segments.size(); fold++) {
                log << "Checking: calibrating " << folds.segments[fold].name << " alone from start values\n";
                foldEstimates.push_back(calibrateFoldAlone(folds.segments[fold], startConfigs[folds.segmentIndices[fold]], trustedTagOptions,
                                                           stagedTagsOptions, camerasOptions, settings));
            }
            // The folds' values are around the trusted tag as it was given, which may not be the layout's pose.
            std::vector<LocalizerConfig> comparedConfigs = startConfigs;
            for (LocalizerConfig &config : comparedConfigs)
                if (config.tags.count(heldTrustedTag.first) > 0)
                    config.tags.at(heldTrustedTag.first).fieldToTag = heldTrustedTag.second;
            return validateMap(folds, foldEstimates, comparedConfigs, settings, log);
        }
    }

    std::vector<LocalizerConfig> applyCameras(std::vector<LocalizerConfig> configs, const CamerasCalibrationResult &cameras) {
        for (LocalizerConfig &config : configs) {
            for (const auto &[cameraID, camera] : cameras.cameras) {
                const auto configCamera = config.cameras.find(cameraID);
                if (configCamera == config.cameras.end())
                    continue;
                configCamera->second.robotToCamera = camera.mount;
                configCamera->second.timeOffsetSeconds = camera.timeOffsetSeconds;
                configCamera->second.intrinsics = camera.intrinsics;
            }
        }
        return configs;
    }

    std::optional<AllCalibrationResult> calibrateAll(const std::vector<LogSegment> &segments, std::vector<LocalizerConfig> startConfigs,
                                                     const CamerasOptions &camerasOptions, const TagsOptions &tagsOptions,
                                                     const CalibrationSettings &settings, std::ostream &log, std::string &errorMessage) {
        errorMessage = findSegmentsError(segments, startConfigs);
        if (!errorMessage.empty())
            return std::nullopt;
        AllCalibrationResult result;
        result.odometry = calibrateOdometryIfPossible(segments, startConfigs, result.odometryErrorMessage, log);

        log << "Stage 1: the cameras against the trusted tag\n";
        // The joint solve learns the tags, so the first stage needs only the trusted tag, which keeps it fast on a field full of tags.
        CamerasOptions trustedTagOptions = camerasOptions;
        trustedTagOptions.shouldUseOtherTags = false;
        // The stages are checked as part of the result, which is checked as a whole at the end.
        trustedTagOptions.shouldValidate = false;
        TagsOptions stagedTagsOptions = tagsOptions;
        stagedTagsOptions.shouldValidate = false;
        stagedTagsOptions.shouldKeepUncertainTagsAtLayout = false;
        std::optional<CamerasCalibrationResult> cameras = calibrateCameras(segments, startConfigs, trustedTagOptions, settings, log, errorMessage);
        if (!cameras.has_value())
            return std::nullopt;
        result.cameras = cameras.value();
        const std::vector<LocalizerConfig> stagedCameraConfigs = applyCameras(startConfigs, result.cameras);

        log << "Stage 2: the tags with those cameras\n";
        std::optional<TagsCalibrationResult> tags = calibrateTags(segments, stagedCameraConfigs, stagedTagsOptions, settings, log, errorMessage);
        if (!tags.has_value())
            return std::nullopt;
        result.tags = tags.value();

        log << "Stage 3: the cameras and the tags together, the trusted tag held\n";
        const std::vector<LocalizerConfig> jointConfigs = createStagedJointConfigs(
                segments, stagedCameraConfigs, result.cameras, result.tags, camerasOptions, settings);
        std::vector<FoldEstimates> segmentEstimates;
        // The trusted tag is held whole, at the pose the cameras were calibrated against, so it is in the map at that pose, not the layout's.
        const std::optional<std::pair<int, gtsam::Pose3>> heldTrustedTag = std::pair(result.cameras.trustedTagID, result.cameras.trustedTagPose);
        if (!solveJointly(segments, jointConfigs, stagedCameraConfigs.front(), startConfigs.front(), tagsOptions, settings,
                          camerasOptions.minimumFrameCount, false, heldTrustedTag, log, result.refinedCameras, result.refinedTags, segmentEstimates, errorMessage))
            return std::nullopt;
        result.validation = validateStagedJointly(segments, startConfigs, segmentEstimates, trustedTagOptions, stagedTagsOptions, camerasOptions,
                                                  heldTrustedTag.value(), settings, log);
        // The tags were solved with the trusted tag held; on the average gauge, the map is put back where that gauge pins it.
        result.refinedTags.tagEstimation = result.tags.tagEstimation;
        result.refinedTags.map.tagEstimation = result.tags.tagEstimation;
        if (tagsOptions.gauge == TagGauge::AVERAGE)
            alignToLayoutAverage(result.refinedTags, tagsOptions);
        if (tagsOptions.shouldKeepUncertainTagsAtLayout)
            keepUncertainTagsAtLayout(result.refinedTags);
        for (auto &[cameraID, camera] : result.refinedCameras.cameras) {
            const CameraCalibration &staged = result.cameras.cameras.at(cameraID);
            camera.startMount = startConfigs.front().cameras.at(cameraID).robotToCamera;
            camera.startTimeOffsetSeconds = startConfigs.front().cameras.at(cameraID).timeOffsetSeconds;
            camera.startIntrinsics = startConfigs.front().cameras.at(cameraID).intrinsics;
            camera.frameCount = staged.frameCount;
            camera.minimumDistanceMeters = staged.minimumDistanceMeters;
            camera.maximumDistanceMeters = staged.maximumDistanceMeters;
            camera.minimumViewAngleRadians = staged.minimumViewAngleRadians;
            camera.maximumViewAngleRadians = staged.maximumViewAngleRadians;
            camera.inPlaceTurnLeftRadians = staged.inPlaceTurnLeftRadians;
            camera.inPlaceTurnRightRadians = staged.inPlaceTurnRightRadians;
            camera.startRmsPixels = staged.startRmsPixels;
            camera.finalRmsPixels = NAN;
        }
        result.refinedCameras.trustedTagID = result.cameras.trustedTagID;
        result.refinedCameras.trustedTagPose = result.cameras.trustedTagPose;
        result.refinedCameras.warnings.insert(result.refinedCameras.warnings.begin(), result.cameras.warnings.begin(), result.cameras.warnings.end());
        return result;
    }

    std::optional<AllCalibrationResult> calibrateAllFromScratch(const std::vector<LogSegment> &segments,
                                                                std::vector<LocalizerConfig> startConfigs, const CamerasOptions &camerasOptions,
                                                                const TagsOptions &tagsOptions, const CalibrationSettings &settings,
                                                                std::ostream &log, std::string &errorMessage) {
        errorMessage = findSegmentsError(segments, startConfigs);
        if (!errorMessage.empty())
            return std::nullopt;
        AllCalibrationResult result;
        result.odometry = calibrateOdometryIfPossible(segments, startConfigs, result.odometryErrorMessage, log);
        std::vector<LocalizerConfig> configs = startConfigs;
        for (size_t index = 0; index < configs.size(); index++) {
            LocalizerConfig &config = configs[index];
            config.smootherLagSeconds = getLagSeconds(settings, segments[index]);
            config.odometryScaleMode = EstimationMode::FIXED;
            config.tagEstimation.mode = EstimationMode::ESTIMATED;
            config.tagEstimation.gauge = tagsOptions.gauge;
            config.tagEstimation.referenceTagID = tagsOptions.referenceTagID.value_or(config.tagEstimation.referenceTagID);
            config.tagEstimation.referenceTagHold = tagsOptions.referenceTagHold;
            config.tagEstimation.priorPositionStandardDeviationMeters = tagsOptions.priorPositionStandardDeviationMeters;
            config.tagEstimation.priorAngleStandardDeviationRadians = tagsOptions.priorAngleStandardDeviationRadians;
            setCamerasFree(config, camerasOptions);
            if (settings.priorOverrides.has_value()) {
                std::string ignoredError;
                applyConfigOverrides(settings.priorOverrides.value(), config, ignoredError);
            }
        }
        std::vector<FoldEstimates> segmentEstimates;
        std::optional<std::pair<int, gtsam::Pose3>> heldTag;
        const int referenceTagID = configs.front().tagEstimation.referenceTagID;
        if (tagsOptions.gauge == TagGauge::REFERENCE_TAG && tagsOptions.referenceTagHold == ReferenceTagHold::FULL_POSE &&
            configs.front().tags.count(referenceTagID) > 0)
            heldTag = std::pair(referenceTagID, configs.front().tags.at(referenceTagID).fieldToTag);
        if (!solveJointly(segments, configs, startConfigs.front(), startConfigs.front(), tagsOptions, settings,
                          camerasOptions.minimumFrameCount, true, heldTag, log, result.refinedCameras, result.refinedTags, segmentEstimates, errorMessage))
            return std::nullopt;
        result.validation = validateJointly(segments, configs, startConfigs, segmentEstimates, settings, log);
        if (tagsOptions.shouldKeepUncertainTagsAtLayout)
            keepUncertainTagsAtLayout(result.refinedTags);
        result.cameras = result.refinedCameras;
        result.tags = result.refinedTags;
        return result;
    }

    namespace {
        /**
         * @return why the cameras and the tags, which are checked together, are not confirmed, or empty when they are
         */
        std::string getUnconfirmedReason(const AllCalibrationResult &result) {
            return result.validation.has_value() && !result.validation->isConfirmed ? result.validation->confirmation : "";
        }
    }

    std::string formatAllReport(const AllCalibrationResult &result) {
        std::ostringstream out;
        out << (result.odometry.has_value() ? formatOdometryReport(result.odometry.value())
                                            : "warning: the odometry scale was not calibrated, so the batch files' own is used: " +
                                              result.odometryErrorMessage + "\n");
        if (result.odometry.has_value() && !result.odometry->isConfirmed)
            out << "warning: the odometry scale is not confirmed, so the batch files' own is used\n";
        out << "\n=== Stage 1: the cameras against the trusted tag ===\n" << formatCamerasReport(result.cameras, false);
        out << "\n=== Stage 2: the tags with those cameras ===\n" << formatTagsReport(result.tags);
        out << "\n=== The result: the cameras and the tags solved together ===\n" << formatCamerasReport(result.refinedCameras, true, getUnconfirmedReason(result));
        out << "\n" << formatTagsReport(result.refinedTags);
        if (result.validation.has_value())
            out << "\nChecked on " << result.validation->folds << ": " << result.validation->confirmation << "\n";
        return out.str();
    }

    nlohmann::json toJson(const AllCalibrationResult &result) {
        const nlohmann::json cameras = toJson(result.refinedCameras);
        const nlohmann::json tags = toJson(result.refinedTags);
        nlohmann::json warnings = cameras.at("warnings");
        for (const nlohmann::json &warning : tags.at("warnings"))
            if (std::find(warnings.begin(), warnings.end(), warning) == warnings.end())
                warnings.push_back(warning);
        nlohmann::json json = {{"cameras", cameras.at("cameras")}, {"tags", tags.at("tags")}, {"gauge", tags.at("gauge")},
                               {"stages", {{"cameras", toJson(result.cameras)}, {"tags", toJson(result.tags)}}},
                               {"warnings", warnings}};
        if (result.validation.has_value())
            json["validation"] = toJson(result.validation.value());
        std::vector<RobotCode> robotCode = createRobotCode(result.refinedCameras, getUnconfirmedReason(result));
        if (result.odometry.has_value())
            robotCode = join(createRobotCode(result.odometry.value()), robotCode);
        json["robotCode"] = toJson(robotCode);
        if (result.odometry.has_value()) {
            const nlohmann::json odometry = toJson(result.odometry.value());
            json["odometryScale"] = odometry.at("odometryScale");
            json["wheelRadiusFactor"] = odometry.at("wheelRadiusFactor");
            json["odometry"] = odometry;
        }
        return json;
    }
}
