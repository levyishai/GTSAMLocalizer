#include "Validation.h"

#include "SegmentRun.h"

#include <cmath>
#include <cstdio>
#include <ostream>

namespace gtsamlocalizer::tools {
    namespace {
        /** How much worse, as a fraction, held-out residuals may be than the start values' and still confirm a result. */
        constexpr double HELD_OUT_RMS_TOLERANCE = 0.02;

        /**
         * @return the config with every quantity fixed at the values the folds other than one give, and at the start values elsewhere
         */
        LocalizerConfig createHeldOutConfig(LocalizerConfig config, const std::vector<FoldEstimates> &foldEstimates, size_t heldOutFold) {
            std::map<int, std::vector<std::pair<gtsam::Pose3, Estimate>>> tags, mounts;
            std::map<int, std::vector<Estimate>> timeOffsets, intrinsics;
            for (size_t fold = 0; fold < foldEstimates.size(); fold++) {
                if (fold == heldOutFold)
                    continue;
                for (const auto &[id, estimate] : foldEstimates[fold].tags)
                    tags[id].push_back(estimate);
                for (const auto &[id, estimate] : foldEstimates[fold].mounts)
                    mounts[id].push_back(estimate);
                for (const auto &[id, estimate] : foldEstimates[fold].timeOffsets)
                    timeOffsets[id].push_back(estimate);
                for (const auto &[id, estimate] : foldEstimates[fold].intrinsics)
                    intrinsics[id].push_back(estimate);
            }
            for (const auto &[id, estimates] : tags)
                if (config.tags.count(id) > 0)
                    config.tags.at(id).fieldToTag = combinePoses(estimates).first;
            for (auto &[id, camera] : config.cameras) {
                if (mounts.count(id) > 0)
                    camera.robotToCamera = combinePoses(mounts.at(id)).first;
                if (timeOffsets.count(id) > 0)
                    camera.timeOffsetSeconds = combineEstimates(timeOffsets.at(id)).value(0);
                if (intrinsics.count(id) > 0)
                    camera.intrinsics = combineEstimates(intrinsics.at(id)).value;
            }
            return config;
        }

        LocalizerConfig fixEverything(LocalizerConfig config, double lagSeconds) {
            config.tagEstimation.mode = EstimationMode::FIXED;
            config.odometryScaleMode = EstimationMode::FIXED;
            config.smootherLagSeconds = lagSeconds;
            for (auto &[cameraID, camera] : config.cameras) {
                camera.mountMode = EstimationMode::FIXED;
                camera.timeOffsetMode = EstimationMode::FIXED;
                camera.intrinsicsMode = EstimationMode::FIXED;
            }
            return config;
        }

        std::string describeConsistency(const Consistency &consistency) {
            char text[128];
            std::snprintf(text, sizeof(text), "chi-square %.3g for %d degrees of freedom, p = %.2g", consistency.chiSquare,
                          consistency.degreesOfFreedom, consistency.pValue);
            return text;
        }

        std::string joinIDs(const std::vector<int> &ids) {
            std::string text;
            for (const int id : ids)
                text += (text.empty() ? "" : ", ") + std::to_string(id);
            return text;
        }

        Consistency finishConsistency(double chiSquare, size_t estimateCount, int dimension) {
            Consistency consistency;
            consistency.estimateCount = estimateCount;
            if (estimateCount < 2)
                return consistency;
            consistency.isChecked = true;
            consistency.chiSquare = chiSquare;
            consistency.degreesOfFreedom = static_cast<int>(estimateCount - 1) * dimension;
            consistency.pValue = calculateChiSquareUpperTail(chiSquare, consistency.degreesOfFreedom);
            consistency.isConsistent = consistency.pValue >= MINIMUM_CONSISTENCY_P_VALUE;
            return consistency;
        }
    }

    Consistency checkConsistency(const std::vector<Estimate> &estimates) {
        if (estimates.size() < 2)
            return finishConsistency(0, estimates.size(), 0);
        const Estimate combined = combineEstimates(estimates);
        double chiSquare = 0;
        for (const Estimate &estimate : estimates) {
            const gtsam::Vector difference = estimate.value - combined.value;
            chiSquare += difference.dot(estimate.covariance.ldlt().solve(difference));
        }
        return finishConsistency(chiSquare, estimates.size(), static_cast<int>(combined.value.size()));
    }

    Consistency checkConsistency(const std::vector<std::pair<gtsam::Pose3, Estimate>> &poses) {
        if (poses.size() < 2)
            return finishConsistency(0, poses.size(), 0);
        const gtsam::Pose3 combined = combinePoses(poses).first;
        double chiSquare = 0;
        for (const auto &[pose, estimate] : poses) {
            const gtsam::Vector difference = combined.localCoordinates(pose);
            chiSquare += difference.dot(estimate.covariance.ldlt().solve(difference));
        }
        return finishConsistency(chiSquare, poses.size(), 6);
    }

    double calculateChiSquareUpperTail(double value, int degreesOfFreedom) {
        if (degreesOfFreedom < 1)
            return NAN;
        if (!(value > 0))
            return 1;
        const double k = degreesOfFreedom;
        const double z = (std::cbrt(value / k) - (1 - 2 / (9 * k))) / std::sqrt(2 / (9 * k));
        return 0.5 * std::erfc(z / std::sqrt(2.0));
    }

    std::pair<LogSegment, LogSegment> splitInHalves(const LogSegment &segment) {
        LogSegment first = segment, second = segment;
        first.name = segment.name + " (first half)";
        second.name = segment.name + " (second half)";
        first.batches.clear();
        second.batches.clear();
        if (segment.batches.empty())
            return {first, second};
        const double middleSeconds = (segment.batches.front().cycleTimeSeconds + segment.batches.back().cycleTimeSeconds) / 2;
        for (const CycleBatch &batch : segment.batches)
            (batch.cycleTimeSeconds < middleSeconds ? first : second).batches.push_back(batch);
        return {first, second};
    }

    ValidationFolds createValidationFolds(const std::vector<LogSegment> &segments, const std::vector<size_t> &indices) {
        ValidationFolds folds;
        if (indices.size() == 1) {
            auto [first, second] = splitInHalves(segments[indices.front()]);
            folds.segments = {std::move(first), std::move(second)};
            folds.segmentIndices = {indices.front(), indices.front()};
            folds.isSplit = true;
            return folds;
        }
        for (const size_t index : indices) {
            folds.segments.push_back(segments[index]);
            folds.segmentIndices.push_back(index);
        }
        return folds;
    }

    std::string describeFolds(const ValidationFolds &folds) {
        return folds.isSplit ? "the two halves of its one segment, each held out in turn"
                             : "its " + std::to_string(folds.segments.size()) + " segments, each held out in turn";
    }

    FoldEstimates collectFoldEstimates(const MapState &map) {
        FoldEstimates estimates;
        estimates.isUsable = true;
        for (const auto &[kind, id] : map.estimatedQuantities) {
            const std::optional<gtsam::Matrix> covariance = findCovariance(map, kind, id);
            const std::optional<gtsam::Vector> priorStandardDeviations = findPriorStandardDeviations(map, kind, id);
            if (!covariance.has_value() || !priorStandardDeviations.has_value() ||
                !isTightened(covariance.value(), priorStandardDeviations.value()))
                continue;
            if (kind == QuantityKind::TAG_POSE && map.tags.count(id) > 0)
                estimates.tags[id] = {map.tags.at(id).fieldToTag, Estimate{gtsam::Vector::Zero(6), covariance.value(), priorStandardDeviations.value()}};
            else if (kind == QuantityKind::CAMERA_MOUNT && map.cameras.count(id) > 0)
                estimates.mounts[id] = {map.cameras.at(id).robotToCamera,
                                        Estimate{gtsam::Vector::Zero(6), covariance.value(), priorStandardDeviations.value()}};
            else if (kind == QuantityKind::CAMERA_TIME_OFFSET && map.cameras.count(id) > 0)
                estimates.timeOffsets[id] = Estimate{gtsam::Vector1(map.cameras.at(id).timeOffsetSeconds), covariance.value(),
                                                     priorStandardDeviations.value()};
            else if (kind == QuantityKind::CAMERA_INTRINSICS && map.cameras.count(id) > 0)
                estimates.intrinsics[id] = Estimate{map.cameras.at(id).intrinsics, covariance.value(), priorStandardDeviations.value()};
        }
        for (auto estimate = estimates.timeOffsets.begin(); estimate != estimates.timeOffsets.end();)
            estimate = estimates.mounts.count(estimate->first) > 0 ? std::next(estimate) : estimates.timeOffsets.erase(estimate);
        for (auto estimate = estimates.intrinsics.begin(); estimate != estimates.intrinsics.end();)
            estimate = estimates.mounts.count(estimate->first) > 0 ? std::next(estimate) : estimates.intrinsics.erase(estimate);
        return estimates;
    }

    MapValidation validateMap(const ValidationFolds &folds, const std::vector<FoldEstimates> &foldEstimates,
                              const std::vector<LocalizerConfig> &startConfigs, const CalibrationSettings &settings, std::ostream &log) {
        MapValidation validation;
        validation.folds = describeFolds(folds);
        std::map<int, std::vector<std::pair<gtsam::Pose3, Estimate>>> tags, mounts;
        std::map<int, std::vector<Estimate>> timeOffsets;
        for (const FoldEstimates &estimates : foldEstimates) {
            for (const auto &[id, estimate] : estimates.tags)
                tags[id].push_back(estimate);
            for (const auto &[id, estimate] : estimates.mounts)
                mounts[id].push_back(estimate);
            for (const auto &[id, estimate] : estimates.timeOffsets)
                timeOffsets[id].push_back(estimate);
        }
        for (const auto &[id, estimates] : tags)
            validation.tagConsistency[id] = checkConsistency(estimates);
        for (const auto &[id, estimates] : mounts)
            validation.mountConsistency[id] = checkConsistency(estimates);
        for (const auto &[id, estimates] : timeOffsets)
            validation.timeOffsetConsistency[id] = checkConsistency(estimates);

        std::vector<TagResidual> heldOutResiduals, startResiduals;
        RunOptions runOptions;
        runOptions.shouldEvaluate = true;
        runOptions.odometryNoise = settings.odometryNoise;
        for (size_t fold = 0; fold < folds.segments.size(); fold++) {
            if (!foldEstimates[fold].isUsable)
                continue;
            const LogSegment &segment = folds.segments[fold];
            const LocalizerConfig &startConfig = startConfigs[folds.segmentIndices[fold]];
            const double lagSeconds = getLagSeconds(settings, segment);
            log << "Checking: " << segment.name << " with the values of the others, and with the start values\n";
            const RunResult heldOut = runSegment(segment, fixEverything(createHeldOutConfig(startConfig, foldEstimates, fold), lagSeconds), runOptions);
            const RunResult start = runSegment(segment, fixEverything(startConfig, lagSeconds), runOptions);
            heldOutResiduals.insert(heldOutResiduals.end(), heldOut.residuals.begin(), heldOut.residuals.end());
            startResiduals.insert(startResiduals.end(), start.residuals.begin(), start.residuals.end());
        }
        validation.heldOutRmsPixels = calculateCappedRmsPixels(heldOutResiduals);
        validation.startHeldOutRmsPixels = calculateCappedRmsPixels(startResiduals);

        std::vector<int> inconsistentTags, inconsistentCameras;
        size_t checkedTagCount = 0, checkedCameraCount = 0;
        for (const auto &[id, consistency] : validation.tagConsistency) {
            checkedTagCount += consistency.isChecked ? 1 : 0;
            if (!consistency.isConsistent)
                inconsistentTags.push_back(id);
        }
        for (const auto &[id, consistency] : validation.mountConsistency) {
            checkedCameraCount += consistency.isChecked ? 1 : 0;
            const auto timeOffset = validation.timeOffsetConsistency.find(id);
            if (!consistency.isConsistent || (timeOffset != validation.timeOffsetConsistency.end() && !timeOffset->second.isConsistent))
                inconsistentCameras.push_back(id);
        }
        char comparison[160];
        std::snprintf(comparison, sizeof(comparison), "%.3f px against %.3f px with the start values", validation.heldOutRmsPixels,
                      validation.startHeldOutRmsPixels);
        if (checkedTagCount == 0) {
            validation.confirmation = folds.isSplit ? "not confirmed: no tag was learned on both halves of its one log; a second log would check it"
                                                    : "not confirmed: no tag was learned on two or more segments";
        } else if (!inconsistentTags.empty() || !inconsistentCameras.empty()) {
            validation.confirmation = "not confirmed: the folds disagree on" +
                                      (inconsistentTags.empty() ? std::string() : " tag " + joinIDs(inconsistentTags)) +
                                      (inconsistentTags.empty() || inconsistentCameras.empty() ? "" : " and") +
                                      (inconsistentCameras.empty() ? std::string() : " camera " + joinIDs(inconsistentCameras)) +
                                      ": did something move between the logs?";
        } else if (!(validation.heldOutRmsPixels <= validation.startHeldOutRmsPixels * (1 + HELD_OUT_RMS_TOLERANCE))) {
            validation.confirmation = std::string("not confirmed: on the folds they were not fitted on, the values fit the tags worse than the "
                                                  "start values (") + comparison + ")";
        } else {
            validation.isConfirmed = true;
            validation.confirmation = "confirmed: the " + std::to_string(checkedTagCount) + " tags" +
                                      (checkedCameraCount > 0 ? " and " + std::to_string(checkedCameraCount) + " cameras" : std::string()) +
                                      " estimated on two or more folds agree, and on the folds they were not fitted on, the values fit the tags " +
                                      comparison;
        }
        for (const int id : inconsistentTags)
            log << "Tag " << id << ": the folds disagree (" << describeConsistency(validation.tagConsistency.at(id)) << ")\n";
        return validation;
    }

    nlohmann::json toJson(const MapValidation &validation) {
        nlohmann::json tags = nlohmann::json::array(), cameras = nlohmann::json::array();
        for (const auto &[id, consistency] : validation.tagConsistency)
            tags.push_back({{"id", id}, {"consistency", toJson(consistency)}});
        for (const auto &[id, consistency] : validation.mountConsistency) {
            nlohmann::json camera = {{"id", id}, {"mountConsistency", toJson(consistency)}};
            if (validation.timeOffsetConsistency.count(id) > 0)
                camera["timeOffsetConsistency"] = toJson(validation.timeOffsetConsistency.at(id));
            cameras.push_back(camera);
        }
        return {{"on", validation.folds}, {"tags", tags}, {"cameras", cameras}, {"heldOutRmsPixels", validation.heldOutRmsPixels},
                {"startHeldOutRmsPixels", validation.startHeldOutRmsPixels}, {"confirmed", validation.isConfirmed},
                {"confirmation", validation.confirmation}};
    }

    nlohmann::json toJson(const Consistency &consistency) {
        return {{"estimates", consistency.estimateCount}, {"checked", consistency.isChecked}, {"chiSquare", consistency.chiSquare},
                {"degreesOfFreedom", consistency.degreesOfFreedom}, {"pValue", consistency.pValue}, {"consistent", consistency.isConsistent}};
    }
}
