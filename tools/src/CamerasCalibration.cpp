/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "CamerasCalibration.h"

#include "ConfigOverrides.h"
#include "TagPlacement.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ostream>
#include <set>
#include <sstream>

namespace gtsamlocalizer::tools {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        constexpr double DEGREES_PER_RADIAN = 180 / PI;
        /** The other tags are free: priors this weak carry no information next to what the frames give. */
        constexpr double OTHER_TAG_PRIOR_POSITION_METERS = 1.0;
        constexpr double OTHER_TAG_PRIOR_ANGLE_RADIANS = 0.5;
        /** The robot counts as turning in place below this speed, and as seeing the tag within this time of one of the tag's frames. */
        constexpr double IN_PLACE_MAXIMUM_SPEED_METERS_PER_SECOND = 0.2;
        constexpr double IN_PLACE_VIEW_WINDOW_SECONDS = 0.25;
        /** How much worse, as a fraction, a stage may leave the residuals and still be kept. */
        constexpr double RMS_TOLERANCE = 0.02;
        /**
         * A time offset this large, and clearly beyond its standard deviation, is worth a warning even when the time offsets are kept. It is
         * set for a camera whose time sync is broken (tens of milliseconds): with the mounts fixed, one late camera also moves the other
         * cameras' estimates a little.
         */
        constexpr double MINIMUM_REPORTED_TIME_OFFSET_SECONDS = 0.005;

        std::string format(const char *pattern, double value) {
            char text[64];
            std::snprintf(text, sizeof(text), pattern, value);
            return text;
        }

        struct CameraValues {
            gtsam::Pose3 mount;
            double timeOffsetSeconds = 0;
            CameraModel::Intrinsics intrinsics = CameraModel::Intrinsics::Zero();
        };

        enum class Stage {
            MOUNTS,
            TIME_OFFSETS,
            JOINT
        };

        std::string getStageName(Stage stage) {
            switch (stage) {
                case Stage::MOUNTS:
                    return "mounts";
                case Stage::TIME_OFFSETS:
                    return "time offsets";
                case Stage::JOINT:
                    return "joint";
            }
            return "";
        }

        /** A stage's combined result: per camera, the estimates of what it estimated. */
        struct StageResult {
            std::map<int, std::pair<gtsam::Pose3, Estimate>> mounts;
            std::map<int, Estimate> timeOffsets;
            std::map<int, Estimate> intrinsics;
            std::map<int, std::pair<gtsam::Pose3, Estimate>> otherTags;
        };

        double getTagSize(const LocalizerConfig &config, int tagID) {
            const auto tag = config.tags.find(tagID);
            return tag != config.tags.end() ? tag->second.sizeMeters : TagConfig().sizeMeters;
        }

        /**
         * @return the config with every camera's values set, every quantity fixed, and the solve's lag
         */
        LocalizerConfig createFixedConfig(const LocalizerConfig &startConfig, const std::map<int, CameraValues> &values,
                                          const std::map<int, TagConfig> &tags, double lagSeconds) {
            LocalizerConfig config = startConfig;
            config.tags = tags;
            config.tagEstimation.mode = EstimationMode::FIXED;
            config.odometryScaleMode = EstimationMode::FIXED;
            config.smootherLagSeconds = lagSeconds;
            for (auto &[cameraID, camera] : config.cameras) {
                const auto cameraValues = values.find(cameraID);
                if (cameraValues != values.end()) {
                    camera.robotToCamera = cameraValues->second.mount;
                    camera.timeOffsetSeconds = cameraValues->second.timeOffsetSeconds;
                    camera.intrinsics = cameraValues->second.intrinsics;
                }
                camera.mountMode = EstimationMode::FIXED;
                camera.timeOffsetMode = EstimationMode::FIXED;
                camera.intrinsicsMode = EstimationMode::FIXED;
            }
            return config;
        }

        class CamerasCalibrator {
        public:
            CamerasCalibrator(const std::vector<LogSegment> &segments, const std::vector<LocalizerConfig> &startConfigs,
                              const CamerasOptions &options, const CalibrationSettings &settings, std::ostream &log)
                    : segments(segments), startConfigs(startConfigs), options(options), settings(settings), log(log) {
            }

            std::optional<CamerasCalibrationResult> calibrate(std::string &errorMessage) {
                if (!prepareTrustedTag(errorMessage))
                    return std::nullopt;
                collectStartValues();

                log << "Evaluating the start values against " << describeReference() << "\n";
                std::vector<RunResult> startEvaluations = evaluate(values, true);
                for (size_t i = 0; i < segments.size(); i++) {
                    if (startEvaluations[i].isFaulted)
                        excludeSegment(i, "the localizer faulted: " + startEvaluations[i].faultMessage);
                    else if (!startEvaluations[i].hasStarted)
                        excludeSegment(i, isReferenceSeen(segments[i])
                                          ? "no pose candidate of a frame that sees " + describeReference() + " could start the solve (a multi-tag solve, "
                                            "or a single tag's with a low ambiguity)"
                                          : "no camera sees " + describeReference() + " in it");
                }
                if (activeSegments().empty()) {
                    errorMessage = "No segment can be used: " + joinExclusions();
                    return std::nullopt;
                }
                if (options.shouldUseOtherTags && !options.heldTags.has_value())
                    placeOtherTags(startEvaluations);

                std::map<int, double> rmsBefore = calculateRmsByCamera(startEvaluations);
                for (const auto &[cameraID, rms] : rmsBefore)
                    result.cameras[cameraID].startRmsPixels = rms;
                rmsBefore = runStage(Stage::MOUNTS, rmsBefore);
                if (options.shouldEstimateTimeOffsets)
                    rmsBefore = runStage(Stage::TIME_OFFSETS, rmsBefore);
                else
                    checkTimeOffsets();
                if (options.shouldEstimateTimeOffsets || options.shouldRefineIntrinsics)
                    rmsBefore = runStage(Stage::JOINT, rmsBefore);

                finish(evaluate(values, false));
                if (options.shouldValidate)
                    validate();
                return result;
            }

        private:
            /**
             * Takes each camera's start values from the first segment that has it; a camera whose values differ in a later segment is
             * calibrated from the first one's, with a warning.
             */
            void collectStartValues() {
                for (const LocalizerConfig &config : startConfigs) {
                    for (const auto &[cameraID, camera] : config.cameras) {
                        const CameraValues cameraValues{camera.robotToCamera, camera.timeOffsetSeconds, camera.intrinsics};
                        const auto known = values.find(cameraID);
                        if (known == values.end()) {
                            values[cameraID] = cameraValues;
                        } else if (!known->second.mount.equals(cameraValues.mount, 1e-9) ||
                                   known->second.timeOffsetSeconds != cameraValues.timeOffsetSeconds ||
                                   !known->second.intrinsics.isApprox(cameraValues.intrinsics)) {
                            addWarning("Camera " + std::to_string(cameraID) + "'s start values differ between the batch files; it is "
                                       "calibrated from the first one's, as one camera that did not change between the logs");
                        }
                    }
                }
                startValues = values;
            }

            bool isReferenceSeen(const LogSegment &segment) const {
                for (const CycleBatch &batch : segment.batches)
                    for (const TagFrame &frame : batch.tagFrames)
                        for (const TagObservation &tag : frame.tags)
                            if (referenceTags.count(tag.tagID) > 0)
                                return true;
                return false;
            }

            bool prepareTrustedTag(std::string &errorMessage) {
                const LocalizerConfig &config = startConfigs.front();
                if (options.heldTags.has_value()) {
                    if (options.heldTags->empty()) {
                        errorMessage = "No tags to calibrate the cameras against";
                        return false;
                    }
                    referenceTags = options.heldTags.value();
                    result.heldTagCount = referenceTags.size();
                    result.trustedTagID = referenceTags.begin()->first;
                    return true;
                }
                result.trustedTagID = options.trustedTagID.value_or(config.tagEstimation.referenceTagID);
                const auto tag = config.tags.find(result.trustedTagID);
                if (tag == config.tags.end()) {
                    errorMessage = "The trusted tag " + std::to_string(result.trustedTagID) +
                                   " is not in the batch file's layout; its x, y and yaw are taken from there, so choose a tag the layout has";
                    return false;
                }
                const gtsam::Pose3 &layoutPose = tag->second.fieldToTag;
                const gtsam::Rot3 rotation = gtsam::Rot3::Ypr(layoutPose.rotation().yaw(), options.tagPitchRadians.value_or(layoutPose.rotation().pitch()),
                                                              options.tagRollRadians.value_or(layoutPose.rotation().roll()));
                result.trustedTagPose = gtsam::Pose3(rotation, gtsam::Point3(layoutPose.x(), layoutPose.y(),
                                                                            options.tagHeightMeters.value_or(layoutPose.z())));
                trustedTag = tag->second;
                trustedTag.fieldToTag = result.trustedTagPose;
                referenceTags = {{result.trustedTagID, trustedTag}};
                return true;
            }

            std::vector<size_t> activeSegments() const {
                std::vector<size_t> indices;
                for (size_t i = 0; i < segments.size(); i++)
                    if (excluded.count(i) == 0)
                        indices.push_back(i);
                return indices;
            }

            void excludeSegment(size_t index, const std::string &reason) {
                if (excluded.insert(index).second)
                    result.excludedSegments.push_back(segments[index].name + ": " + reason);
            }

            std::string joinExclusions() const {
                std::string text;
                for (const std::string &exclusion : result.excludedSegments)
                    text += (text.empty() ? "" : "; ") + exclusion;
                return text;
            }

            std::string describeReference() const {
                return options.heldTags.has_value() ? "the " + std::to_string(referenceTags.size()) + " held tags"
                                                    : "tag " + std::to_string(result.trustedTagID);
            }

            /**
             * Runs every active segment with the trusted tag only and every value fixed, recording the hindsight path and residuals.
             */
            std::vector<RunResult> evaluate(const std::map<int, CameraValues> &cameraValues, bool shouldRecordSightings) {
                std::vector<RunResult> evaluations(segments.size());
                RunOptions runOptions;
                runOptions.shouldEvaluate = true;
                runOptions.odometryNoise = settings.odometryNoise;
                for (const size_t index : activeSegments()) {
                    if (shouldRecordSightings && options.shouldUseOtherTags)
                        runOptions.sightingTagIDs = findOtherTagIDs(segments[index]);
                    evaluations[index] = runSegment(segments[index], createFixedConfig(startConfigs[index], cameraValues, referenceTags,
                                                                                       getLagSeconds(settings, segments[index])), runOptions);
                }
                return evaluations;
            }

            std::set<int> findOtherTagIDs(const LogSegment &segment) const {
                std::set<int> tagIDs;
                for (const CycleBatch &batch : segment.batches)
                    for (const TagFrame &frame : batch.tagFrames)
                        for (const TagObservation &tag : frame.tags)
                            if (referenceTags.count(tag.tagID) == 0)
                                tagIDs.insert(tag.tagID);
                return tagIDs;
            }

            static std::map<int, std::vector<TagSighting>> groupByTag(const std::vector<TagSighting> &sightings,
                                                                      std::map<int, std::vector<TagSighting>> sightingsByTag = {}) {
                for (const TagSighting &sighting : sightings)
                    sightingsByTag[sighting.tag.tagID].push_back(sighting);
                return sightingsByTag;
            }

            /**
             * @param warnings gets a warning for every tag whose sightings disagree or cannot place it
             * @return the tags placed from their sightings, with the given camera values
             */
            std::map<int, TagConfig> placeOtherTagsFromSightings(const std::map<int, std::vector<TagSighting>> &sightingsByTag,
                                                                 const std::map<int, CameraValues> &cameraValues,
                                                                 std::vector<std::string> &warnings) const {
                std::map<int, TagConfig> placed;
                for (const auto &[tagID, sightings] : sightingsByTag) {
                    const double sizeMeters = getTagSize(startConfigs.front(), tagID);
                    double agreeingFraction = 1;
                    const std::optional<gtsam::Pose3> pose = placeTag(sightings, createFixedConfig(startConfigs.front(), cameraValues, {}, 0),
                                                                      sizeMeters, 3, &agreeingFraction);
                    if (pose.has_value() && agreeingFraction < 0.5)
                        warnings.push_back("Tag " + std::to_string(tagID) + "'s sightings disagree on its orientation (" +
                                   format("%.0f", agreeingFraction * 100) + "% agree with its placement): a tag seen steeply from one side "
                                   "can be read flipped, so check the tag's pose in the report");
                    if (!pose.has_value()) {
                        warnings.push_back("Tag " + std::to_string(tagID) + " was seen " + std::to_string(sightings.size()) +
                                           " times but could not be placed from its sightings, so it is left out");
                        continue;
                    }
                    TagConfig tag;
                    tag.fieldToTag = pose.value();
                    tag.sizeMeters = sizeMeters;
                    placed[tagID] = tag;
                }
                return placed;
            }

            void placeOtherTags(const std::vector<RunResult> &evaluations) {
                std::map<int, std::vector<TagSighting>> sightingsByTag;
                for (const size_t index : activeSegments())
                    sightingsByTag = groupByTag(evaluations[index].sightings, std::move(sightingsByTag));
                for (const auto &[tagID, sightings] : sightingsByTag)
                    for (const TagSighting &sighting : sightings)
                        camerasByOtherTag[tagID].insert(sighting.cameraID);
                std::vector<std::string> warnings;
                otherTags = placeOtherTagsFromSightings(sightingsByTag, values, warnings);
                for (const std::string &warning : warnings)
                    addWarning(warning);
                log << "Placed " << otherTags.size() << " other tags from their sightings\n";
            }

            /**
             * @return the config of a stage's estimation: the stage's quantities estimated around the current values with the default priors
             * (and the --priors file's), and the other tags free
             */
            LocalizerConfig createStageConfig(Stage stage, size_t segmentIndex, const std::map<int, CameraValues> &cameraValues,
                                              const std::map<int, TagConfig> &stageOtherTags) const {
                std::map<int, TagConfig> tags = stageOtherTags;
                tags.insert(referenceTags.begin(), referenceTags.end());
                LocalizerConfig config = createFixedConfig(startConfigs[segmentIndex], cameraValues, tags, getLagSeconds(settings, segments[segmentIndex]));
                if (!stageOtherTags.empty()) {
                    config.tagEstimation.mode = EstimationMode::ESTIMATED;
                    config.tagEstimation.gauge = TagGauge::REFERENCE_TAG;
                    config.tagEstimation.referenceTagID = result.trustedTagID;
                    config.tagEstimation.referenceTagHold = ReferenceTagHold::FULL_POSE;
                    config.tagEstimation.priorPositionStandardDeviationMeters = OTHER_TAG_PRIOR_POSITION_METERS;
                    config.tagEstimation.priorAngleStandardDeviationRadians = OTHER_TAG_PRIOR_ANGLE_RADIANS;
                }
                for (auto &[cameraID, camera] : config.cameras) {
                    camera.mountPriorStandardDeviations = options.mountPriorStandardDeviations;
                    camera.timeOffsetPriorStandardDeviationSeconds = options.timeOffsetPriorStandardDeviationSeconds;
                    camera.mountMode = stage != Stage::TIME_OFFSETS ? EstimationMode::ESTIMATED : EstimationMode::FIXED;
                    camera.timeOffsetMode = stage == Stage::TIME_OFFSETS || (stage == Stage::JOINT && options.shouldEstimateTimeOffsets)
                                            ? EstimationMode::ESTIMATED : EstimationMode::FIXED;
                    camera.intrinsicsMode = stage == Stage::JOINT && options.shouldRefineIntrinsics ? EstimationMode::ESTIMATED : EstimationMode::FIXED;
                }
                if (settings.priorOverrides.has_value()) {
                    std::string ignoredError;
                    applyConfigOverrides(settings.priorOverrides.value(), config, ignoredError);
                }
                return config;
            }

            /**
             * Runs a stage on every active segment (each pass starting from the previous pass's values), combines the segments' estimates,
             * evaluates them, and keeps each camera's new values only if its residuals improved and the data tightened them.
             *
             * @return each camera's RMS after the stage, kept or not
             */
            std::map<int, double> runStage(Stage stage, const std::map<int, double> &rmsBefore) {
                const StageResult stageResult = estimateStage(stage);
                std::map<int, CameraValues> proposed = values;
                for (const auto &[cameraID, mount] : stageResult.mounts)
                    proposed[cameraID].mount = mount.first;
                for (const auto &[cameraID, timeOffset] : stageResult.timeOffsets)
                    proposed[cameraID].timeOffsetSeconds = timeOffset.value(0);
                for (const auto &[cameraID, cameraIntrinsics] : stageResult.intrinsics)
                    proposed[cameraID].intrinsics = cameraIntrinsics.value;

                log << "Evaluating stage " << getStageName(stage) << "\n";
                const std::vector<RunResult> evaluations = evaluate(proposed, false);
                const std::map<int, double> rmsProposed = calculateRmsByCamera(evaluations);
                std::map<int, double> rmsAfter = rmsBefore;
                std::set<int> keptCameras;
                for (auto &[cameraID, calibration] : result.cameras) {
                    StageDecision decision;
                    decision.stage = getStageName(stage);
                    decision.rmsBeforePixels = rmsBefore.count(cameraID) > 0 ? rmsBefore.at(cameraID) : NAN;
                    decision.rmsAfterPixels = rmsProposed.count(cameraID) > 0 ? rmsProposed.at(cameraID) : NAN;
                    decision.isTightened = isStageTightened(stageResult, cameraID);
                    decision.frameCount = countAcceptedFrames(evaluations, cameraID);
                    // Once the values are right, the residuals are at the pixel noise, and a better stage can show a hair more residual
                    // by chance, so a stage whose quantities tightened is kept unless it made the residuals clearly worse. A camera with
                    // too few frames is not calibrated at all, so its values must not move the other cameras' later stages either.
                    decision.isKept = decision.isTightened && decision.rmsAfterPixels <= decision.rmsBeforePixels * (1 + RMS_TOLERANCE) &&
                                      decision.frameCount >= options.minimumFrameCount;
                    if (decision.isKept) {
                        values[cameraID] = proposed[cameraID];
                        rmsAfter[cameraID] = decision.rmsAfterPixels;
                        keptCameras.insert(cameraID);
                        recordKeptEstimates(stageResult, cameraID, calibration);
                    }
                    calibration.stages.push_back(decision);
                }
                // A tag only rejected cameras see was solved together with their rejected mounts, so its pose goes with them.
                for (const auto &[tagID, otherTag] : stageResult.otherTags)
                    if (isSeenByAny(tagID, keptCameras))
                        otherTags[tagID].fieldToTag = otherTag.first;
                return rmsAfter;
            }

            bool isSeenByAny(int otherTagID, const std::set<int> &cameraIDs) const {
                const auto cameras = camerasByOtherTag.find(otherTagID);
                return cameras != camerasByOtherTag.end() && std::any_of(cameras->second.begin(), cameras->second.end(), [&](int cameraID) {
                    return cameraIDs.count(cameraID) > 0;
                });
            }

            /**
             * Estimates the time offsets with the mounts fixed, when the time offsets are kept, only to warn about a camera that looks clearly
             * late or early.
             */
            void checkTimeOffsets() {
                const StageResult stageResult = estimateStage(Stage::TIME_OFFSETS);
                for (const auto &[cameraID, timeOffset] : stageResult.timeOffsets) {
                    const double changeSeconds = timeOffset.value(0) - values.at(cameraID).timeOffsetSeconds;
                    const double standardDeviationSeconds = std::sqrt(std::max(0.0, timeOffset.covariance(0, 0)));
                    if (std::abs(changeSeconds) < MINIMUM_REPORTED_TIME_OFFSET_SECONDS || std::abs(changeSeconds) < 3 * standardDeviationSeconds)
                        continue;
                    char warning[400];
                    std::snprintf(warning, sizeof(warning),
                                  "Camera %d's frames look about %.1f ms %s than their timestamps say, and the time offsets were kept as they "
                                  "are: check the camera's time sync, or estimate the time offsets", cameraID, std::abs(changeSeconds) * 1000,
                                  changeSeconds > 0 ? "later" : "earlier");
                    addWarning(warning);
                }
            }

            /**
             * Runs a stage on every active segment, each pass starting from the previous pass's values, and combines the segments' estimates.
             */
            StageResult estimateStage(Stage stage) {
                std::map<int, std::vector<std::pair<gtsam::Pose3, Estimate>>> mounts, otherTagPoses;
                std::map<int, std::vector<Estimate>> timeOffsets, intrinsics;
                for (const size_t index : activeSegments()) {
                    LocalizerConfig runConfig;
                    const RunResult run = runEstimation(stage, segments[index], index, values, otherTags, runConfig);
                    if (run.isFaulted || !run.hasStarted) {
                        addWarning("Stage " + getStageName(stage) + " left out " + segments[index].name +
                                   (run.isFaulted ? ": the localizer faulted: " + run.faultMessage : ": the solve never started"));
                        continue;
                    }
                    if (!describeRefine(run).empty())
                        addWarning("Stage " + getStageName(stage) + ", " + describeRefine(run));
                    if (run.reinitCount > 0)
                        addWarning("Stage " + getStageName(stage) + ", " + describeReinits(run));
                    collectEstimates(run.map, runConfig, mounts, timeOffsets, intrinsics, otherTagPoses);
                }

                StageResult stageResult;
                for (const auto &[cameraID, estimates] : mounts)
                    stageResult.mounts[cameraID] = combinePoses(estimates);
                for (const auto &[cameraID, estimates] : timeOffsets)
                    stageResult.timeOffsets[cameraID] = combineEstimates(estimates);
                for (const auto &[cameraID, estimates] : intrinsics)
                    stageResult.intrinsics[cameraID] = combineEstimates(estimates);
                for (const auto &[tagID, estimates] : otherTagPoses)
                    stageResult.otherTags[tagID] = combinePoses(estimates);
                return stageResult;
            }

            /**
             * Runs a stage's estimation on one segment, or a part of one, each pass starting from the previous pass's values.
             *
             * @param index     the segment whose config it runs with
             * @param runConfig set to the last pass's config, where its priors were centered
             * @return the last pass's run
             */
            RunResult runEstimation(Stage stage, const LogSegment &segment, size_t index, std::map<int, CameraValues> segmentValues,
                                    const std::map<int, TagConfig> &stageOtherTags, LocalizerConfig &runConfig) {
                RunResult run;
                for (int pass = 0; pass < std::max(1, settings.passCount); pass++) {
                    runConfig = createStageConfig(stage, index, segmentValues, stageOtherTags);
                    log << "Stage " << getStageName(stage) << ", " << segment.name << ", pass " << pass + 1 << "\n";
                    RunOptions runOptions;
                    runOptions.odometryNoise = settings.odometryNoise;
                    run = runSegment(segment, runConfig, runOptions);
                    if (run.isFaulted || !run.hasStarted)
                        break;
                    for (auto &[cameraID, cameraValues] : segmentValues) {
                        const auto camera = run.map.cameras.find(cameraID);
                        if (camera == run.map.cameras.end())
                            continue;
                        cameraValues.mount = camera->second.robotToCamera;
                        cameraValues.timeOffsetSeconds = camera->second.timeOffsetSeconds;
                        cameraValues.intrinsics = camera->second.intrinsics;
                    }
                }
                return run;
            }

            /**
             * @return an evaluation run of one segment, or a part of one, with the reference tags and the given values
             */
            RunResult evaluateOn(const LogSegment &segment, size_t index, const std::map<int, CameraValues> &cameraValues) const {
                return evaluateOn(segment, index, cameraValues, {});
            }

            /**
             * @return the same evaluation run, which also records every sighting of a tag that is not a reference tag
             */
            RunResult evaluateWithSightings(const LogSegment &segment, size_t index, const std::map<int, CameraValues> &cameraValues) const {
                return evaluateOn(segment, index, cameraValues, findOtherTagIDs(segment));
            }

            RunResult evaluateOn(const LogSegment &segment, size_t index, const std::map<int, CameraValues> &cameraValues,
                                 const std::set<int> &sightingTagIDs) const {
                RunOptions runOptions;
                runOptions.shouldEvaluate = true;
                runOptions.odometryNoise = settings.odometryNoise;
                runOptions.sightingTagIDs = sightingTagIDs;
                return runSegment(segment, createFixedConfig(startConfigs[index], cameraValues, referenceTags, getLagSeconds(settings, segment)),
                                  runOptions);
            }

            /**
             * Checks the result on logs it was not fitted on: each fold (a segment, or a half of the only one) is calibrated alone from the
             * start values, in the last stage's way; the folds' estimates must agree within their uncertainties, and each fold, run with the
             * values the other folds give, must fit the reference tags at least as well as with the start values.
             */
            void validate() {
                const ValidationFolds folds = createValidationFolds(segments, activeSegments());
                result.validation = describeFolds(folds);
                const Stage stage = options.shouldEstimateTimeOffsets || options.shouldRefineIntrinsics ? Stage::JOINT : Stage::MOUNTS;
                const size_t foldCount = folds.segments.size();
                std::vector<std::map<int, std::pair<gtsam::Pose3, Estimate>>> foldMounts(foldCount);
                std::vector<std::map<int, Estimate>> foldTimeOffsets(foldCount), foldIntrinsics(foldCount);
                for (size_t fold = 0; fold < foldCount; fold++) {
                    log << "Checking: " << folds.segments[fold].name << " alone\n";
                    std::map<int, TagConfig> foldOtherTags;
                    if (options.shouldUseOtherTags && !options.heldTags.has_value()) {
                        const RunResult foldStartEvaluation = evaluateWithSightings(folds.segments[fold], folds.segmentIndices[fold], startValues);
                        // The whole calibration already warned about its tags, so a fold's warnings are not reported again.
                        std::vector<std::string> ignoredWarnings;
                        foldOtherTags = placeOtherTagsFromSightings(groupByTag(foldStartEvaluation.sightings), startValues, ignoredWarnings);
                    }
                    LocalizerConfig runConfig;
                    const RunResult run = runEstimation(stage, folds.segments[fold], folds.segmentIndices[fold], startValues, foldOtherTags, runConfig);
                    if (run.isFaulted || !run.hasStarted)
                        continue;
                    std::map<int, std::vector<std::pair<gtsam::Pose3, Estimate>>> mounts, otherTagPoses;
                    std::map<int, std::vector<Estimate>> timeOffsets, intrinsics;
                    collectEstimates(run.map, runConfig, mounts, timeOffsets, intrinsics, otherTagPoses);
                    // A fold calibrates a camera alone when it tightens the camera's mount.
                    for (const auto &[cameraID, estimates] : mounts)
                        if (isTightened(estimates.front().second.covariance, estimates.front().second.priorStandardDeviations))
                            foldMounts[fold][cameraID] = estimates.front();
                    for (const auto &[cameraID, estimates] : timeOffsets)
                        if (foldMounts[fold].count(cameraID) > 0)
                            foldTimeOffsets[fold][cameraID] = estimates.front();
                    for (const auto &[cameraID, estimates] : intrinsics)
                        if (foldMounts[fold].count(cameraID) > 0)
                            foldIntrinsics[fold][cameraID] = estimates.front();
                }

                std::map<int, std::vector<TagResidual>> heldOutResiduals, startResiduals;
                for (size_t fold = 0; fold < foldCount; fold++) {
                    std::map<int, CameraValues> heldOutValues = startValues;
                    std::set<int> changedCameraIDs;
                    for (auto &[cameraID, cameraValues] : heldOutValues) {
                        std::vector<std::pair<gtsam::Pose3, Estimate>> mounts;
                        std::vector<Estimate> timeOffsets, intrinsics;
                        for (size_t other = 0; other < foldCount; other++) {
                            if (other == fold || foldMounts[other].count(cameraID) == 0)
                                continue;
                            mounts.push_back(foldMounts[other].at(cameraID));
                            if (foldTimeOffsets[other].count(cameraID) > 0)
                                timeOffsets.push_back(foldTimeOffsets[other].at(cameraID));
                            if (foldIntrinsics[other].count(cameraID) > 0)
                                intrinsics.push_back(foldIntrinsics[other].at(cameraID));
                        }
                        if (!mounts.empty()) {
                            cameraValues.mount = combinePoses(mounts).first;
                            changedCameraIDs.insert(cameraID);
                        }
                        if (!timeOffsets.empty())
                            cameraValues.timeOffsetSeconds = combineEstimates(timeOffsets).value(0);
                        if (!intrinsics.empty())
                            cameraValues.intrinsics = combineEstimates(intrinsics).value;
                    }
                    log << "Checking: " << folds.segments[fold].name << " with the values of the others\n";
                    for (const auto &[foldValues, foldResiduals] : {std::pair(&heldOutValues, &heldOutResiduals),
                                                                    std::pair(&startValues, &startResiduals)}) {
                        const RunResult evaluation = evaluateOn(folds.segments[fold], folds.segmentIndices[fold], *foldValues);
                        // A camera no other fold calibrated has its start values in both runs, which would only pull them together.
                        for (const TagResidual &residual : evaluation.residuals)
                            if (referenceTags.count(residual.tagID) > 0 && changedCameraIDs.count(residual.cameraID) > 0)
                                (*foldResiduals)[residual.cameraID].push_back(residual);
                    }
                }

                std::vector<int> unconfirmedCameras;
                bool hasCalibratedCamera = false;
                for (auto &[cameraID, calibration] : result.cameras) {
                    std::vector<std::pair<gtsam::Pose3, Estimate>> mounts;
                    std::vector<Estimate> timeOffsets;
                    for (size_t fold = 0; fold < foldCount; fold++) {
                        if (foldMounts[fold].count(cameraID) > 0)
                            mounts.push_back(foldMounts[fold].at(cameraID));
                        if (foldTimeOffsets[fold].count(cameraID) > 0)
                            timeOffsets.push_back(foldTimeOffsets[fold].at(cameraID));
                    }
                    calibration.validationFoldCount = mounts.size();
                    calibration.mountConsistency = checkConsistency(mounts);
                    calibration.timeOffsetConsistency = checkConsistency(timeOffsets);
                    if (!mounts.empty()) {
                        // The reported mount comes from the staged solve of every fold at once, so it must sit where the folds put it.
                        const auto [foldsMount, foldsEstimate] = combinePoses(mounts);
                        const gtsam::Vector difference = foldsMount.localCoordinates(calibration.mount);
                        calibration.reportedMountChiSquare = difference.dot(foldsEstimate.covariance.ldlt().solve(difference));
                    }
                    if (heldOutResiduals.count(cameraID) > 0)
                        calibration.heldOutRmsPixels = calculateCappedRmsPixels(heldOutResiduals.at(cameraID));
                    if (startResiduals.count(cameraID) > 0)
                        calibration.startHeldOutRmsPixels = calculateCappedRmsPixels(startResiduals.at(cameraID));
                    calibration.confirmation = confirmCamera(calibration, folds);
                    calibration.isConfirmed = calibration.confirmation.rfind("confirmed", 0) == 0;
                    if (calibration.isCalibrated) {
                        hasCalibratedCamera = true;
                        if (!calibration.isConfirmed)
                            unconfirmedCameras.push_back(cameraID);
                    }
                }
                result.isConfirmed = hasCalibratedCamera && unconfirmedCameras.empty();
                if (!hasCalibratedCamera) {
                    result.confirmation = "not confirmed: no camera was calibrated";
                } else if (unconfirmedCameras.empty()) {
                    result.confirmation = "confirmed: every calibrated camera";
                } else {
                    result.confirmation = "not confirmed: camera";
                    for (size_t i = 0; i < unconfirmedCameras.size(); i++)
                        result.confirmation += (i == 0 ? " " : ", ") + std::to_string(unconfirmedCameras[i]);
                    result.confirmation += " (see each camera)";
                }
            }

            static std::string describeConsistency(const Consistency &consistency) {
                char text[128];
                std::snprintf(text, sizeof(text), "chi-square %.3g for %d degrees of freedom, p = %.2g", consistency.chiSquare,
                              consistency.degreesOfFreedom, consistency.pValue);
                return text;
            }

            static std::string confirmCamera(const CameraCalibration &calibration, const ValidationFolds &folds) {
                if (!calibration.isCalibrated)
                    return "not confirmed: not calibrated";
                if (calibration.validationFoldCount < 2)
                    return folds.isSplit ? "not confirmed: a half of its one log is too short to calibrate it alone (" +
                                           std::to_string(calibration.validationFoldCount) + " of 2 did); a second log would check it"
                                         : "not confirmed: only " + std::to_string(calibration.validationFoldCount) + " of the " +
                                           std::to_string(folds.segments.size()) + " segments calibrate it alone";
                if (!calibration.mountConsistency.isChecked)
                    return "not confirmed: the folds' mounts share no direction that each of them determined well, so they cannot be compared";
                if (!calibration.mountConsistency.isConsistent)
                    return "not confirmed: the folds disagree on its mount (" + describeConsistency(calibration.mountConsistency) +
                           "): did the camera move between the logs, or is the data too little to say?";
                if (calculateChiSquareUpperTail(calibration.reportedMountChiSquare, 6) < MINIMUM_CONSISTENCY_P_VALUE)
                    return "not confirmed: the reported mount is not where the folds put it (chiSquare " +
                           format("%.3g", calibration.reportedMountChiSquare) + " for 6 degrees of freedom), so the staged solve went elsewhere";
                if (!calibration.timeOffsetConsistency.isConsistent)
                    return "not confirmed: the folds disagree on its time offset (" + describeConsistency(calibration.timeOffsetConsistency) +
                           "): is the camera's time sync steady?";
                char text[256];
                if (!(calibration.heldOutRmsPixels <= calibration.startHeldOutRmsPixels * (1 + RMS_TOLERANCE))) {
                    std::snprintf(text, sizeof(text), "not confirmed: on the folds they were not fitted on, its values fit the reference tags "
                                                      "worse than the start values (%.3f px against %.3f px)", calibration.heldOutRmsPixels,
                                  calibration.startHeldOutRmsPixels);
                    return text;
                }
                std::snprintf(text, sizeof(text), "confirmed: %zu folds agree (mount p = %.2g%s), and on the folds they were not fitted on its "
                                                  "values fit the reference tags %.3f px against %.3f px with the start values",
                              calibration.validationFoldCount, calibration.mountConsistency.pValue,
                              calibration.timeOffsetConsistency.isChecked ? (", time offset p = " + format("%.2g", calibration.timeOffsetConsistency.pValue)).c_str()
                                                                          : "",
                              calibration.heldOutRmsPixels, calibration.startHeldOutRmsPixels);
                return text;
            }

            void collectEstimates(const MapState &map, const LocalizerConfig &runConfig,
                                  std::map<int, std::vector<std::pair<gtsam::Pose3, Estimate>>> &mounts,
                                  std::map<int, std::vector<Estimate>> &timeOffsets, std::map<int, std::vector<Estimate>> &intrinsics,
                                  std::map<int, std::vector<std::pair<gtsam::Pose3, Estimate>>> &otherTagPoses) const {
                for (const QuantityEstimate &quantity : collectQuantityEstimates(map, runConfig)) {
                    if (quantity.kind == QuantityKind::CAMERA_MOUNT)
                        mounts[quantity.id].emplace_back(quantity.pose, quantity.estimate);
                    else if (quantity.kind == QuantityKind::CAMERA_TIME_OFFSET)
                        timeOffsets[quantity.id].push_back(quantity.estimate);
                    else if (quantity.kind == QuantityKind::CAMERA_INTRINSICS)
                        intrinsics[quantity.id].push_back(quantity.estimate);
                    else if (quantity.kind == QuantityKind::TAG_POSE && referenceTags.count(quantity.id) == 0)
                        otherTagPoses[quantity.id].emplace_back(quantity.pose, quantity.estimate);
                }
            }

            static bool isStageTightened(const StageResult &stageResult, int cameraID) {
                bool hasEstimate = false, isAnyLoose = false;
                const auto check = [&](const Estimate &estimate) {
                    hasEstimate = true;
                    isAnyLoose |= !isTightened(estimate.covariance, estimate.priorStandardDeviations);
                };
                if (stageResult.mounts.count(cameraID) > 0)
                    check(stageResult.mounts.at(cameraID).second);
                if (stageResult.timeOffsets.count(cameraID) > 0)
                    check(stageResult.timeOffsets.at(cameraID));
                if (stageResult.intrinsics.count(cameraID) > 0)
                    check(stageResult.intrinsics.at(cameraID));
                return hasEstimate && !isAnyLoose;
            }

            static void recordKeptEstimates(const StageResult &stageResult, int cameraID, CameraCalibration &calibration) {
                if (stageResult.mounts.count(cameraID) > 0) {
                    calibration.mountCovariance = stageResult.mounts.at(cameraID).second.covariance;
                    calibration.isMountTightened = true;
                }
                if (stageResult.timeOffsets.count(cameraID) > 0) {
                    calibration.timeOffsetStandardDeviationSeconds = std::sqrt(stageResult.timeOffsets.at(cameraID).covariance(0, 0));
                    calibration.isTimeOffsetTightened = true;
                }
                if (stageResult.intrinsics.count(cameraID) > 0) {
                    calibration.intrinsicsCovariance = stageResult.intrinsics.at(cameraID).covariance;
                    calibration.areIntrinsicsTightened = true;
                }
            }

            int countAcceptedFrames(const std::vector<RunResult> &evaluations, int cameraID) const {
                int frameCount = 0;
                for (const size_t index : activeSegments())
                    for (const TagResidual &residual : evaluations[index].residuals)
                        if (residual.cameraID == cameraID && referenceTags.count(residual.tagID) > 0 && residual.wasFrameAccepted)
                            frameCount++;
                return frameCount;
            }

            /**
             * @return each camera's robust RMS of the trusted tag's residuals, over every active segment
             */
            std::map<int, double> calculateRmsByCamera(const std::vector<RunResult> &evaluations) {
                std::map<int, std::vector<TagResidual>> residualsByCamera;
                for (const size_t index : activeSegments())
                    for (const TagResidual &residual : evaluations[index].residuals)
                        if (referenceTags.count(residual.tagID) > 0)
                            residualsByCamera[residual.cameraID].push_back(residual);
                std::map<int, double> rmsByCamera;
                for (const auto &[cameraID, camera] : startValues) {
                    result.cameras[cameraID].cameraID = cameraID;
                    rmsByCamera[cameraID] = residualsByCamera.count(cameraID) > 0 ? calculateCappedRmsPixels(residualsByCamera.at(cameraID)) : NAN;
                }
                return rmsByCamera;
            }

            void finish(const std::vector<RunResult> &evaluations) {
                const std::map<int, double> finalRms = calculateRmsByCamera(evaluations);
                for (auto &[cameraID, calibration] : result.cameras) {
                    calibration.startMount = startValues.at(cameraID).mount;
                    calibration.mount = values.at(cameraID).mount;
                    calibration.startTimeOffsetSeconds = startValues.at(cameraID).timeOffsetSeconds;
                    calibration.timeOffsetSeconds = values.at(cameraID).timeOffsetSeconds;
                    calibration.startIntrinsics = startValues.at(cameraID).intrinsics;
                    calibration.intrinsics = values.at(cameraID).intrinsics;
                    calibration.finalRmsPixels = finalRms.at(cameraID);
                    describeCoverage(evaluations, calibration);
                    if (calibration.frameCount < options.minimumFrameCount)
                        calibration.notCalibratedReason = "only " + std::to_string(calibration.frameCount) + " accepted frames of " +
                                                          describeReference() + " (at least " +
                                                          std::to_string(options.minimumFrameCount) + " needed)";
                    else if (!calibration.isMountTightened)
                        calibration.notCalibratedReason = "the data did not tighten its mount";
                    calibration.isCalibrated = calibration.notCalibratedReason.empty();
                    if (!calibration.isCalibrated)
                        keepStartValues(calibration);
                }
                for (const size_t index : activeSegments())
                    result.usedSegments.push_back(segments[index].name);
                collectOtherTags();
                result.priors = createPriorsJson();
            }

            /**
             * Reports the other tags that a calibrated camera sees. The others are only as right as the start values of the cameras that see
             * them.
             */
            void collectOtherTags() {
                std::set<int> calibratedCameras;
                for (const auto &[cameraID, calibration] : result.cameras)
                    if (calibration.isCalibrated)
                        calibratedCameras.insert(cameraID);
                std::string leftOutTags;
                for (const auto &[tagID, tag] : otherTags) {
                    if (isSeenByAny(tagID, calibratedCameras))
                        result.otherTags[tagID] = tag.fieldToTag;
                    else
                        leftOutTags += (leftOutTags.empty() ? "" : ", ") + std::to_string(tagID);
                }
                if (!leftOutTags.empty())
                    addWarning("Other tags left out, since no calibrated camera sees them: " + leftOutTags);
            }

            /**
             * Leaves a camera that is not calibrated at its start values, so its result can be applied without moving it on too little data.
             */
            static void keepStartValues(CameraCalibration &calibration) {
                calibration.mount = calibration.startMount;
                calibration.timeOffsetSeconds = calibration.startTimeOffsetSeconds;
                calibration.intrinsics = calibration.startIntrinsics;
                calibration.mountCovariance.reset();
                calibration.timeOffsetStandardDeviationSeconds.reset();
                calibration.intrinsicsCovariance.reset();
                calibration.isMountTightened = false;
                calibration.isTimeOffsetTightened = false;
                calibration.areIntrinsicsTightened = false;
            }

            void describeCoverage(const std::vector<RunResult> &evaluations, CameraCalibration &calibration) const {
                calibration.frameCount = 0;
                calibration.inPlaceTurnLeftRadians = 0;
                calibration.inPlaceTurnRightRadians = 0;
                for (const size_t index : activeSegments()) {
                    std::vector<double> segmentFrameTimes;
                    for (const TagResidual &residual : evaluations[index].residuals) {
                        if (residual.cameraID != calibration.cameraID || referenceTags.count(residual.tagID) == 0 || !residual.wasFrameAccepted)
                            continue;
                        calibration.frameCount++;
                        const auto updateRange = [](double value, double &minimum, double &maximum) {
                            minimum = std::isnan(minimum) ? value : std::min(minimum, value);
                            maximum = std::isnan(maximum) ? value : std::max(maximum, value);
                        };
                        updateRange(residual.distanceMeters, calibration.minimumDistanceMeters, calibration.maximumDistanceMeters);
                        updateRange(residual.viewAngleRadians, calibration.minimumViewAngleRadians, calibration.maximumViewAngleRadians);
                        segmentFrameTimes.push_back(residual.captureTimeSeconds);
                    }
                    std::sort(segmentFrameTimes.begin(), segmentFrameTimes.end());
                    const std::vector<PathSample> &path = evaluations[index].path;
                    for (size_t i = 1; i < path.size(); i++) {
                        const double durationSeconds = path[i].timeSeconds - path[i - 1].timeSeconds;
                        const gtsam::Pose3 motion = path[i - 1].fieldToRobot.between(path[i].fieldToRobot);
                        if (!(durationSeconds > 0) || motion.translation().head<2>().norm() / durationSeconds > IN_PLACE_MAXIMUM_SPEED_METERS_PER_SECOND)
                            continue;
                        const auto nearby = std::lower_bound(segmentFrameTimes.begin(), segmentFrameTimes.end(),
                                                             path[i - 1].timeSeconds - IN_PLACE_VIEW_WINDOW_SECONDS);
                        if (nearby != segmentFrameTimes.end() && *nearby <= path[i].timeSeconds + IN_PLACE_VIEW_WINDOW_SECONDS)
                            (motion.rotation().yaw() > 0 ? calibration.inPlaceTurnLeftRadians : calibration.inPlaceTurnRightRadians) +=
                                    std::abs(motion.rotation().yaw());
                    }
                }
            }

            nlohmann::json createPriorsJson() const {
                nlohmann::json camerasJson = nlohmann::json::object();
                const LocalizerConfig config = createStageConfig(Stage::JOINT, activeSegments().front(), values, otherTags);
                for (const auto &[cameraID, camera] : config.cameras) {
                    const PoseStandardDeviations &mount = camera.mountPriorStandardDeviations;
                    nlohmann::json cameraJson = {
                            {"mountPriorStandardDeviations", {{"x", mount.x}, {"y", mount.y}, {"z", mount.z}, {"roll", mount.roll},
                                                              {"pitch", mount.pitch}, {"yaw", mount.yaw}}},
                    };
                    if (options.shouldEstimateTimeOffsets)
                        cameraJson["timeOffsetPriorStandardDeviationSeconds"] = camera.timeOffsetPriorStandardDeviationSeconds;
                    if (options.shouldRefineIntrinsics)
                        cameraJson["intrinsicsPriorStandardDeviations"] = std::vector<double>(camera.intrinsicsPriorStandardDeviations.data(),
                                                                                              camera.intrinsicsPriorStandardDeviations.data() +
                                                                                              CameraModel::INTRINSICS_DIMENSION);
                    camerasJson[std::to_string(cameraID)] = cameraJson;
                }
                nlohmann::json priors = {{"cameras", camerasJson}, {"smootherLagSeconds", config.smootherLagSeconds}};
                if (!otherTags.empty())
                    priors["tagEstimation"] = {{"priorPositionStandardDeviationMeters", config.tagEstimation.priorPositionStandardDeviationMeters},
                                               {"priorAngleStandardDeviationRadians", config.tagEstimation.priorAngleStandardDeviationRadians}};
                return priors;
            }

            void addWarning(const std::string &warning) {
                if (std::find(result.warnings.begin(), result.warnings.end(), warning) == result.warnings.end())
                    result.warnings.push_back(warning);
            }

            const std::vector<LogSegment> &segments;
            const std::vector<LocalizerConfig> &startConfigs;
            const CamerasOptions &options;
            const CalibrationSettings &settings;
            std::ostream &log;
            CamerasCalibrationResult result;
            TagConfig trustedTag;
            /** The tags held as they are, whose residuals judge each stage: the trusted tag, or the held tags. */
            std::map<int, TagConfig> referenceTags;
            std::map<int, TagConfig> otherTags;
            /** The cameras whose sightings each of the other tags was placed from. */
            std::map<int, std::set<int>> camerasByOtherTag;
            std::map<int, CameraValues> values, startValues;
            std::set<size_t> excluded;
        };

        std::string formatPose(const gtsam::Pose3 &pose) {
            char text[160];
            std::snprintf(text, sizeof(text), "x %.4f, y %.4f, z %.4f m, roll %.3f, pitch %.3f, yaw %.3f deg", pose.x(), pose.y(), pose.z(),
                          pose.rotation().roll() * DEGREES_PER_RADIAN, pose.rotation().pitch() * DEGREES_PER_RADIAN,
                          pose.rotation().yaw() * DEGREES_PER_RADIAN);
            return text;
        }

        /**
         * @param unconfirmedReason why no camera is confirmed, when the cameras were checked together with something else
         * @return each calibrated camera's values as Java lines for the library's CameraConfig: the mount as the WPILib Transform3d robot
         * code passes on, and the time offset and the intrinsics only when they were estimated. A camera that is not confirmed says so.
         */
        std::string formatCamerasRobotCode(const CamerasCalibrationResult &result, const std::string &unconfirmedReason) {
            std::ostringstream out;
            bool hasCalibratedCamera = false;
            for (const auto &[cameraID, camera] : result.cameras) {
                if (!camera.isCalibrated)
                    continue;
                if (!hasCalibratedCamera)
                    out << "\nFor the robot code, ready to paste (cameraConfig is the camera's CameraConfig; the Transform3d is its robot-to-camera "
                           "transform wherever the robot code keeps it):\n";
                hasCalibratedCamera = true;
                out << "    // camera " << cameraID;
                if (!unconfirmedReason.empty())
                    out << ", " << unconfirmedReason;
                else if (!result.validation.empty() && !camera.isConfirmed)
                    out << ", " << camera.confirmation;
                char line[400];
                std::snprintf(line, sizeof(line),
                              "\n    cameraConfig.robotToCamera = new Transform3d(new Translation3d(%.6f, %.6f, %.6f), "
                              "new Rotation3d(%.6f, %.6f, %.6f));\n", camera.mount.x(), camera.mount.y(), camera.mount.z(),
                              camera.mount.rotation().roll(), camera.mount.rotation().pitch(), camera.mount.rotation().yaw());
                out << line;
                if (camera.timeOffsetStandardDeviationSeconds.has_value()) {
                    std::snprintf(line, sizeof(line), "    cameraConfig.timeOffsetSeconds = %.6f;\n", camera.timeOffsetSeconds);
                    out << line;
                }
                if (camera.intrinsicsCovariance.has_value()) {
                    out << "    cameraConfig.intrinsics = new double[]{";
                    for (Eigen::Index i = 0; i < camera.intrinsics.size(); i++) {
                        std::snprintf(line, sizeof(line), "%s%.9g", i == 0 ? "" : ", ", camera.intrinsics(i));
                        out << line;
                    }
                    out << "};\n";
                }
            }
            return out.str();
        }

        /**
         * @return the priors the estimates used, as the report prints them before the results: a standard deviation tightened well below
         * its prior's is what the data said, one near it is mostly the prior
         */
        std::string formatPriors(const nlohmann::json &priors) {
            if (!priors.is_object() || !priors.contains("cameras") || priors.at("cameras").empty())
                return "";
            std::ostringstream out;
            out << "Priors (each estimate starts from its start value with these standard deviations):\n";
            for (const auto &[cameraID, camera] : priors.at("cameras").items()) {
                const nlohmann::json &mount = camera.at("mountPriorStandardDeviations");
                char line[300];
                std::snprintf(line, sizeof(line), "  camera %s: mount x %.3f, y %.3f, z %.3f m, roll %.2f, pitch %.2f, yaw %.2f deg", cameraID.c_str(),
                              mount.at("x").get<double>(), mount.at("y").get<double>(), mount.at("z").get<double>(),
                              mount.at("roll").get<double>() * DEGREES_PER_RADIAN, mount.at("pitch").get<double>() * DEGREES_PER_RADIAN,
                              mount.at("yaw").get<double>() * DEGREES_PER_RADIAN);
                out << line;
                if (camera.contains("timeOffsetPriorStandardDeviationSeconds"))
                    out << "; time offset " << format("%.4f", camera.at("timeOffsetPriorStandardDeviationSeconds").get<double>()) << " s";
                if (camera.contains("intrinsicsPriorStandardDeviations"))
                    out << "; focal lengths " << format("%.2f", camera.at("intrinsicsPriorStandardDeviations")[0].get<double>()) << " px";
                out << "\n";
            }
            if (priors.contains("tagEstimation"))
                out << "  other tags: " << format("%.2f", priors.at("tagEstimation").at("priorPositionStandardDeviationMeters").get<double>())
                    << " m, " << format("%.1f", priors.at("tagEstimation").at("priorAngleStandardDeviationRadians").get<double>() * DEGREES_PER_RADIAN)
                    << " deg (free: placed from their sightings)\n";
            return out.str();
        }

        nlohmann::json toStandardDeviationsJson(const std::optional<gtsam::Matrix> &covariance) {
            if (!covariance.has_value())
                return nullptr;
            std::vector<double> standardDeviations;
            for (Eigen::Index i = 0; i < covariance->rows(); i++)
                standardDeviations.push_back(std::sqrt(std::max(0.0, (*covariance)(i, i))));
            return standardDeviations;
        }
    }

    std::optional<CamerasCalibrationResult> calibrateCameras(const std::vector<LogSegment> &segments,
                                                             const std::vector<LocalizerConfig> &startConfigs, const CamerasOptions &options,
                                                             const CalibrationSettings &settings, std::ostream &log, std::string &errorMessage) {
        if (segments.empty() || segments.size() != startConfigs.size()) {
            errorMessage = "No segments to calibrate";
            return std::nullopt;
        }
        return CamerasCalibrator(segments, startConfigs, options, settings, log).calibrate(errorMessage);
    }

    std::string formatCamerasReport(const CamerasCalibrationResult &result, bool shouldPrintRobotCode, const std::string &unconfirmedReason) {
        std::ostringstream out;
        if (result.heldTagCount > 0)
            out << "Cameras, against the " << result.heldTagCount << " tags of the learned field, held as they are\n";
        else
            out << "Cameras, against tag " << result.trustedTagID << " at " << formatPose(result.trustedTagPose) << "\n";
        out << "Segments used: " << result.usedSegments.size() << "\n";
        for (const std::string &excluded : result.excludedSegments)
            out << "  left out: " << excluded << "\n";
        if (!result.validation.empty())
            out << "Checked on " << result.validation << ": " << result.confirmation << "\n";
        out << formatPriors(result.priors);
        for (const auto &[cameraID, camera] : result.cameras) {
            out << "\nCamera " << cameraID << ": " << (camera.isCalibrated ? "calibrated" : "NOT calibrated: " + camera.notCalibratedReason +
                                                                                 "; its values stay at the start") << "\n";
            out << "  mount:       " << formatPose(camera.mount) << "\n";
            out << "    from:      " << formatPose(camera.startMount) << "\n";
            if (camera.mountCovariance.has_value()) {
                const gtsam::Matrix &covariance = camera.mountCovariance.value();
                char line[200];
                std::snprintf(line, sizeof(line), "    std dev:   x %.4f, y %.4f, z %.4f m, roll %.3f, pitch %.3f, yaw %.3f deg, along the camera's own axes\n",
                              std::sqrt(covariance(3, 3)), std::sqrt(covariance(4, 4)), std::sqrt(covariance(5, 5)),
                              std::sqrt(covariance(0, 0)) * DEGREES_PER_RADIAN, std::sqrt(covariance(1, 1)) * DEGREES_PER_RADIAN,
                              std::sqrt(covariance(2, 2)) * DEGREES_PER_RADIAN);
                out << line;
            }
            out << "  time offset: " << format("%.4f", camera.timeOffsetSeconds) << " s (from " << format("%.4f", camera.startTimeOffsetSeconds) << " s";
            if (camera.timeOffsetStandardDeviationSeconds.has_value())
                out << ", std dev " << format("%.4f", camera.timeOffsetStandardDeviationSeconds.value()) << " s";
            out << ")\n";
            if (camera.intrinsicsCovariance.has_value())
                out << "  focal length: " << format("%.2f", camera.intrinsics(0)) << ", " << format("%.2f", camera.intrinsics(1)) << " px (from "
                    << format("%.2f", camera.startIntrinsics(0)) << ", " << format("%.2f", camera.startIntrinsics(1)) << ")\n";
            if (std::isfinite(camera.finalRmsPixels))
                out << "  residuals: " << format("%.3f", camera.startRmsPixels) << " px at the start, "
                    << format("%.3f", camera.finalRmsPixels) << " px now\n";
            if (camera.frameCount == 0)
                out << "  coverage: no accepted frames of the trusted tag\n";
            else
                out << "  coverage: " << camera.frameCount << " frames, " << format("%.2f", camera.minimumDistanceMeters) << " to "
                << format("%.2f", camera.maximumDistanceMeters) << " m, view angles " << format("%.0f", camera.minimumViewAngleRadians * DEGREES_PER_RADIAN)
                << " to " << format("%.0f", camera.maximumViewAngleRadians * DEGREES_PER_RADIAN) << " deg, turned in place in view "
                << format("%.0f", camera.inPlaceTurnLeftRadians * DEGREES_PER_RADIAN) << " deg left and "
                << format("%.0f", camera.inPlaceTurnRightRadians * DEGREES_PER_RADIAN) << " deg right\n";
            for (const StageDecision &stage : camera.stages)
                out << "  stage " << stage.stage << ": " << format("%.3f", stage.rmsBeforePixels) << " -> " << format("%.3f", stage.rmsAfterPixels)
                    << " px, " << stage.frameCount << " frames, " << (stage.isTightened ? "tightened" : "not tightened") << ", "
                    << (stage.isKept ? "kept" : "not kept") << "\n";
            if (!result.validation.empty())
                out << "  check: " << camera.confirmation << "\n";
        }
        if (shouldPrintRobotCode)
            out << formatCamerasRobotCode(result, unconfirmedReason);
        if (!result.otherTags.empty()) {
            out << "\nOther tags, placed relative to tag " << result.trustedTagID << ":\n";
            for (const auto &[tagID, pose] : result.otherTags)
                out << "  tag " << tagID << ": " << formatPose(pose) << "\n";
        }
        for (const std::string &warning : result.warnings)
            out << "warning: " << warning << "\n";
        return out.str();
    }

    nlohmann::json toJson(const CamerasCalibrationResult &result) {
        nlohmann::json cameras = nlohmann::json::array();
        for (const auto &[cameraID, camera] : result.cameras) {
            nlohmann::json cameraJson = {
                    {"id", cameraID},
                    {"isCalibrated", camera.isCalibrated},
                    {"robotToCamera", {{"value", toJson(camera.mount)}, {"start", toJson(camera.startMount)},
                                       {"estimated", camera.mountCovariance.has_value()},
                                       {"standardDeviations", toStandardDeviationsJson(camera.mountCovariance)},
                                       {"tightened", camera.isMountTightened}}},
                    {"timeOffsetSeconds", {{"value", camera.timeOffsetSeconds}, {"start", camera.startTimeOffsetSeconds},
                                           {"estimated", camera.timeOffsetStandardDeviationSeconds.has_value()},
                                           {"standardDeviation", camera.timeOffsetStandardDeviationSeconds.has_value()
                                                                 ? nlohmann::json(camera.timeOffsetStandardDeviationSeconds.value()) : nullptr},
                                           {"tightened", camera.isTimeOffsetTightened}}},
                    {"residualRmsPixels", {{"start", camera.startRmsPixels}, {"final", camera.finalRmsPixels}}},
                    {"coverage", {{"frames", camera.frameCount}, {"minimumDistanceMeters", camera.minimumDistanceMeters},
                                  {"maximumDistanceMeters", camera.maximumDistanceMeters},
                                  {"minimumViewAngleRadians", camera.minimumViewAngleRadians},
                                  {"maximumViewAngleRadians", camera.maximumViewAngleRadians},
                                  {"inPlaceTurnLeftRadians", camera.inPlaceTurnLeftRadians},
                                  {"inPlaceTurnRightRadians", camera.inPlaceTurnRightRadians}}}
            };
            if (!camera.isCalibrated)
                cameraJson["notCalibratedReason"] = camera.notCalibratedReason;
            const double cameraMatrix[] = {camera.intrinsics(0), 0, camera.intrinsics(2), 0, camera.intrinsics(1), camera.intrinsics(3), 0, 0, 1};
            const double startCameraMatrix[] = {camera.startIntrinsics(0), 0, camera.startIntrinsics(2), 0, camera.startIntrinsics(1),
                                                camera.startIntrinsics(3), 0, 0, 1};
            cameraJson["intrinsics"] = {
                    {"value", {{"cameraMatrix", std::vector<double>(cameraMatrix, cameraMatrix + 9)},
                               {"distortionCoefficients", std::vector<double>(camera.intrinsics.data() + 4, camera.intrinsics.data() + 12)}}},
                    {"start", {{"cameraMatrix", std::vector<double>(startCameraMatrix, startCameraMatrix + 9)},
                               {"distortionCoefficients", std::vector<double>(camera.startIntrinsics.data() + 4, camera.startIntrinsics.data() + 12)}}},
                    {"estimated", camera.intrinsicsCovariance.has_value()},
                    {"standardDeviations", toStandardDeviationsJson(camera.intrinsicsCovariance)},
                    {"tightened", camera.areIntrinsicsTightened}};
            nlohmann::json stages = nlohmann::json::array();
            for (const StageDecision &stage : camera.stages)
                stages.push_back({{"stage", stage.stage}, {"rmsBeforePixels", stage.rmsBeforePixels}, {"rmsAfterPixels", stage.rmsAfterPixels},
                                  {"frames", stage.frameCount}, {"tightened", stage.isTightened}, {"kept", stage.isKept}});
            cameraJson["stages"] = stages;
            if (!result.validation.empty())
                cameraJson["validation"] = {{"folds", camera.validationFoldCount}, {"mountConsistency", toJson(camera.mountConsistency)},
                                            {"timeOffsetConsistency", toJson(camera.timeOffsetConsistency)},
                                            {"reportedMountChiSquare", camera.reportedMountChiSquare},
                                            {"heldOutRmsPixels", camera.heldOutRmsPixels}, {"startHeldOutRmsPixels", camera.startHeldOutRmsPixels},
                                            {"confirmed", camera.isConfirmed}, {"confirmation", camera.confirmation}};
            cameras.push_back(cameraJson);
        }
        nlohmann::json otherTags = nlohmann::json::array();
        for (const auto &[tagID, pose] : result.otherTags)
            otherTags.push_back({{"id", tagID}, {"value", toJson(pose)}});
        nlohmann::json json = {
                {"against", result.heldTagCount > 0 ? nlohmann::json({{"heldTags", result.heldTagCount}})
                                                     : nlohmann::json({{"trustedTag", result.trustedTagID}, {"pose", toJson(result.trustedTagPose)}})},
                {"cameras", cameras},
                {"otherTags", otherTags},
                {"segments", {{"used", result.usedSegments}, {"leftOut", result.excludedSegments}}},
                {"priors", result.priors},
                {"warnings", result.warnings}
        };
        if (!result.validation.empty())
            json["validation"] = {{"on", result.validation}, {"confirmed", result.isConfirmed}, {"confirmation", result.confirmation}};
        return json;
    }
}
