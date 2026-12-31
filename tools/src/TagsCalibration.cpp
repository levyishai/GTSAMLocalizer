#include "TagsCalibration.h"

#include "ConfigOverrides.h"

#include <cmath>
#include <cstdio>
#include <ostream>
#include <sstream>

namespace gtsamlocalizer::tools {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        constexpr double DEGREES_PER_RADIAN = 180 / PI;

        /**
         * @param firstIndex 0 for the rotation's axes, 3 for the translation's
         */
        double getLargestVariance(const gtsam::Matrix &covariance, int firstIndex) {
            return std::max(0.0, covariance.block<3, 3>(firstIndex, firstIndex).diagonal().maxCoeff());
        }

        /**
         * @return whether a tag is far enough from its layout pose to be reported: it was tightened, and its distance or its angle from the
         * layout is past the option's threshold and past three of its own standard deviations
         */
        bool isFlagged(const TagCalibration &tag, const gtsam::Matrix &covariance, const TagsOptions &options) {
            const double translationStandardDeviation = std::sqrt(getLargestVariance(covariance, 3));
            const double rotationStandardDeviation = std::sqrt(getLargestVariance(covariance, 0));
            return tag.isTightened &&
                   ((tag.deviationMeters > options.flagDistanceMeters && tag.deviationMeters > 3 * translationStandardDeviation) ||
                    (tag.deviationRadians > options.flagAngleRadians && tag.deviationRadians > 3 * rotationStandardDeviation));
        }

        void mergeStatistics(const TagObservationStatistics &statistics, TagObservationStatistics &merged) {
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

        LocalizerConfig createTagsConfig(const LocalizerConfig &startConfig, const TagsOptions &options, const CalibrationSettings &settings,
                                         const LogSegment &segment) {
            LocalizerConfig config = startConfig;
            config.tagEstimation.mode = EstimationMode::ESTIMATED;
            config.tagEstimation.gauge = options.gauge;
            config.tagEstimation.referenceTagID = options.referenceTagID.value_or(startConfig.tagEstimation.referenceTagID);
            config.tagEstimation.referenceTagHold = options.referenceTagHold;
            config.tagEstimation.priorPositionStandardDeviationMeters = options.priorPositionStandardDeviationMeters;
            config.tagEstimation.priorAngleStandardDeviationRadians = options.priorAngleStandardDeviationRadians;
            config.odometryScaleMode = EstimationMode::FIXED;
            config.smootherLagSeconds = getLagSeconds(settings, segment);
            for (auto &[cameraID, camera] : config.cameras) {
                camera.mountMode = EstimationMode::FIXED;
                camera.intrinsicsMode = EstimationMode::FIXED;
                camera.timeOffsetMode = EstimationMode::FIXED;
            }
            if (settings.priorOverrides.has_value()) {
                std::string ignoredError;
                applyConfigOverrides(settings.priorOverrides.value(), config, ignoredError);
            }
            return config;
        }

        std::string format(const char *pattern, double value) {
            char text[64];
            std::snprintf(text, sizeof(text), pattern, value);
            return text;
        }

        std::string formatPose(const gtsam::Pose3 &pose) {
            char text[160];
            std::snprintf(text, sizeof(text), "x %.4f, y %.4f, z %.4f m, roll %.2f, pitch %.2f, yaw %.2f deg", pose.x(), pose.y(), pose.z(),
                          pose.rotation().roll() * DEGREES_PER_RADIAN, pose.rotation().pitch() * DEGREES_PER_RADIAN,
                          pose.rotation().yaw() * DEGREES_PER_RADIAN);
            return text;
        }

        /**
         * @return the joint covariance of some of the quantities a map estimated, in the order given
         */
        gtsam::Matrix selectCovariance(const MapState &map, const std::vector<std::pair<QuantityKind, int>> &quantities) {
            std::vector<Eigen::Index> indices;
            for (const std::pair<QuantityKind, int> &quantity : quantities) {
                Eigen::Index offset = 0;
                for (const std::pair<QuantityKind, int> &estimated : map.estimatedQuantities) {
                    const int dimension = MapState::getDimension(estimated.first);
                    for (int i = 0; estimated == quantity && i < dimension; i++)
                        indices.push_back(offset + i);
                    offset += dimension;
                }
            }
            return map.covariance(indices, indices);
        }

        gtsam::Matrix joinTagCovariances(const std::vector<gtsam::Matrix> &tagCovariances) {
            const Eigen::Index dimension = static_cast<Eigen::Index>(tagCovariances.size()) * 6;
            gtsam::Matrix covariance = gtsam::Matrix::Zero(dimension, dimension);
            for (size_t i = 0; i < tagCovariances.size(); i++)
                covariance.block<6, 6>(static_cast<Eigen::Index>(i) * 6, static_cast<Eigen::Index>(i) * 6) = tagCovariances[i];
            return covariance;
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

    std::optional<TagsCalibrationResult> calibrateTags(const std::vector<LogSegment> &segments, const std::vector<LocalizerConfig> &startConfigs,
                                                       const TagsOptions &options, const CalibrationSettings &settings, std::ostream &log,
                                                       std::string &errorMessage) {
        TagsCalibrationResult result;
        if (segments.empty() || segments.size() != startConfigs.size()) {
            errorMessage = "No segments to calibrate";
            return std::nullopt;
        }
        const LocalizerConfig &firstConfig = startConfigs.front();
        result.fieldLengthMeters = firstConfig.fieldLengthMeters;
        result.fieldWidthMeters = firstConfig.fieldWidthMeters;
        const int referenceTagID = options.referenceTagID.value_or(firstConfig.tagEstimation.referenceTagID);
        if (options.gauge == TagGauge::REFERENCE_TAG && firstConfig.tags.count(referenceTagID) == 0) {
            errorMessage = "The reference tag " + std::to_string(referenceTagID) + " is not in the batch file's layout";
            return std::nullopt;
        }

        std::map<int, std::vector<std::pair<gtsam::Pose3, Estimate>>> estimates;
        std::map<int, TagObservationStatistics> statistics;
        std::optional<MapState> lastMap;
        std::vector<size_t> usedIndices;
        std::vector<FoldEstimates> segmentEstimates;
        for (size_t index = 0; index < segments.size(); index++) {
            const LocalizerConfig config = createTagsConfig(startConfigs[index], options, settings, segments[index]);
            log << "Learning the tags, " << segments[index].name << "\n";
            RunOptions runOptions;
            runOptions.odometryNoise = settings.odometryNoise;
            const RunResult run = runSegment(segments[index], config, runOptions);
            if (run.isFaulted || !run.hasStarted) {
                result.excludedSegments.push_back(segments[index].name + (run.isFaulted ? ": the localizer faulted: " + run.faultMessage
                                                                                        : ": no pose candidate could start the solve"));
                continue;
            }
            if (!describeRefine(run).empty())
                result.warnings.push_back(describeRefine(run));
            if (run.reinitCount > 0)
                result.warnings.push_back(describeReinits(run));
            result.usedSegments.push_back(segments[index].name);
            usedIndices.push_back(index);
            segmentEstimates.push_back(collectFoldEstimates(run.map, config));
            result.tagEstimation = config.tagEstimation;
            for (const auto &[tagID, tagStatistics] : run.report.tagStatistics)
                mergeStatistics(tagStatistics, statistics[tagID]);
            for (const QuantityEstimate &quantity : collectQuantityEstimates(run.map, config)) {
                const auto tagStatistics = run.report.tagStatistics.find(quantity.id);
                if (quantity.kind == QuantityKind::TAG_POSE && tagStatistics != run.report.tagStatistics.end() && tagStatistics->second.frameCount > 0)
                    estimates[quantity.id].emplace_back(quantity.pose, quantity.estimate);
            }
            lastMap = run.map;
        }
        if (!lastMap.has_value()) {
            errorMessage = "No segment can be used:";
            for (const std::string &excluded : result.excludedSegments)
                errorMessage += "\n  " + excluded;
            return std::nullopt;
        }

        std::optional<std::pair<int, gtsam::Pose3>> heldTag;
        if (options.gauge == TagGauge::REFERENCE_TAG && options.referenceTagHold == ReferenceTagHold::FULL_POSE)
            heldTag = std::pair(referenceTagID, firstConfig.tags.at(referenceTagID).fieldToTag);
        fillTagsResult(firstConfig, estimates, statistics, lastMap.value(), options, heldTag, result);
        if (options.shouldKeepUncertainTagsAtLayout)
            keepUncertainTagsAtLayout(result);
        if (!options.shouldValidate)
            return result;

        // The check: on the segments, each held out in turn, or on the halves of the only one, each learned alone.
        const ValidationFolds folds = createValidationFolds(segments, usedIndices);
        std::vector<FoldEstimates> foldEstimates = segmentEstimates;
        if (folds.isSplit) {
            foldEstimates.assign(folds.segments.size(), FoldEstimates());
            for (size_t fold = 0; fold < folds.segments.size(); fold++) {
                const size_t index = folds.segmentIndices[fold];
                log << "Checking: learning the tags on " << folds.segments[fold].name << " alone\n";
                RunOptions runOptions;
                runOptions.odometryNoise = settings.odometryNoise;
                const LocalizerConfig config = createTagsConfig(startConfigs[index], options, settings, segments[index]);
                const RunResult run = runSegment(folds.segments[fold], config, runOptions);
                if (!run.isFaulted && run.hasStarted)
                    foldEstimates[fold] = collectFoldEstimates(run.map, config);
            }
        }
        result.validation = validateMap(folds, foldEstimates, startConfigs, settings, log);
        return result;
    }

    void fillTagsResult(const LocalizerConfig &layoutConfig, const std::map<int, std::vector<std::pair<gtsam::Pose3, Estimate>>> &estimates,
                        const std::map<int, TagObservationStatistics> &statistics, const MapState &baseMap, const TagsOptions &options,
                        const std::optional<std::pair<int, gtsam::Pose3>> &heldTag, TagsCalibrationResult &result) {
        MapState map = baseMap;
        map.estimatedQuantities.clear();
        std::vector<gtsam::Matrix> covarianceBlocks;
        std::vector<double> priorStandardDeviations;
        result.tags.clear();
        for (const auto &[tagID, tag] : layoutConfig.tags) {
            TagCalibration calibration;
            calibration.tagID = tagID;
            calibration.start = tag.fieldToTag;
            calibration.value = tag.fieldToTag;
            const auto tagEstimates = estimates.find(tagID);
            if (heldTag.has_value() && heldTag->first == tagID) {
                calibration.isHeld = true;
                calibration.value = heldTag->second;
                calibration.statistics = statistics.count(tagID) > 0 ? statistics.at(tagID) : TagObservationStatistics();
                const gtsam::Pose3 deviation = calibration.start.between(calibration.value);
                calibration.deviationMeters = deviation.translation().norm();
                calibration.deviationRadians = gtsam::Rot3::Logmap(deviation.rotation()).norm();
            } else if (tagEstimates != estimates.end()) {
                const auto [pose, combined] = combinePoses(tagEstimates->second);
                calibration.isSeen = true;
                calibration.value = pose;
                calibration.covariance = combined.covariance;
                calibration.isTightened = isTightened(combined.covariance, combined.priorStandardDeviations);
                calibration.statistics = statistics.count(tagID) > 0 ? statistics.at(tagID) : TagObservationStatistics();
                map.estimatedQuantities.emplace_back(QuantityKind::TAG_POSE, tagID);
                covarianceBlocks.push_back(combined.covariance);
                priorStandardDeviations.insert(priorStandardDeviations.end(), combined.priorStandardDeviations.data(),
                                               combined.priorStandardDeviations.data() + combined.priorStandardDeviations.size());
                const gtsam::Pose3 deviation = calibration.start.between(calibration.value);
                calibration.deviationMeters = deviation.translation().norm();
                calibration.deviationRadians = gtsam::Rot3::Logmap(deviation.rotation()).norm();
                calibration.isFlagged = isFlagged(calibration, combined.covariance, options);
            }
            map.tags[tagID].fieldToTag = calibration.value;
            result.tags[tagID] = calibration;
        }
        // One segment's solve also knows the tags relative to each other, far better than where each one is. Several segments' estimates are
        // combined tag by tag, which leaves only each tag's own covariance.
        map.covariance = result.usedSegments.size() == 1 ? selectCovariance(baseMap, map.estimatedQuantities)
                                                         : joinTagCovariances(covarianceBlocks);
        map.priorStandardDeviations = Eigen::Map<const gtsam::Vector>(priorStandardDeviations.data(),
                                                                       static_cast<Eigen::Index>(priorStandardDeviations.size()));
        map.tagEstimation = result.tagEstimation;
        const std::string mapError = map.findError();
        if (!mapError.empty())
            result.warnings.push_back("The learned map is not consistent (" + mapError + "), so map.txt (--map) may not load");
        result.map = map;
        result.priors = {{"tagEstimation", {{"priorPositionStandardDeviationMeters", result.tagEstimation.priorPositionStandardDeviationMeters},
                                            {"priorAngleStandardDeviationRadians", result.tagEstimation.priorAngleStandardDeviationRadians}}}};
    }

    void alignToLayoutAverage(TagsCalibrationResult &tags, const TagsOptions &options) {
        std::vector<const TagCalibration *> fitted;
        for (const auto &[tagID, tag] : tags.tags)
            if (tag.isTightened || tag.isHeld)
                fitted.push_back(&tag);
        if (fitted.size() < 2)
            return;
        Eigen::Vector2d center = Eigen::Vector2d::Zero(), layoutCenter = Eigen::Vector2d::Zero();
        for (const TagCalibration *tag : fitted) {
            center += tag->value.translation().head<2>() / static_cast<double>(fitted.size());
            layoutCenter += tag->start.translation().head<2>() / static_cast<double>(fitted.size());
        }
        double crossSum = 0, dotSum = 0;
        for (const TagCalibration *tag : fitted) {
            const Eigen::Vector2d learned = tag->value.translation().head<2>() - center, layout = tag->start.translation().head<2>() - layoutCenter;
            crossSum += learned.x() * layout.y() - learned.y() * layout.x();
            dotSum += learned.dot(layout);
        }
        const double yaw = std::atan2(crossSum, dotSum);
        const Eigen::Vector2d rotatedCenter = Eigen::Rotation2Dd(yaw) * center;
        const gtsam::Pose3 alignment(gtsam::Rot3::Yaw(yaw), gtsam::Point3(layoutCenter.x() - rotatedCenter.x(), layoutCenter.y() - rotatedCenter.y(), 0));
        for (auto &[tagID, tag] : tags.tags) {
            if (!tag.isSeen && !tag.isHeld)
                continue;
            tag.value = alignment * tag.value;
            const gtsam::Pose3 deviation = tag.start.between(tag.value);
            tag.deviationMeters = deviation.translation().norm();
            tag.deviationRadians = gtsam::Rot3::Logmap(deviation.rotation()).norm();
            tag.isFlagged = tag.covariance.has_value() && isFlagged(tag, tag.covariance.value(), options);
            tags.map.tags[tagID].fieldToTag = tag.value;
        }
    }

    void keepUncertainTagsAtLayout(TagsCalibrationResult &tags) {
        const TagEstimationConfig layoutErrors = TagEstimationConfig::createLearn();
        const auto isEstimate = [](const TagCalibration &tag) { return tag.isSeen && !tag.isHeld && tag.covariance.has_value(); };
        // The whole map's place and direction are uncertain too. The best placed tag shows by how much, and a direction error moves a tag more
        // the farther it is from that tag.
        double sharedPositionVariance = INFINITY, sharedAngleVariance = INFINITY;
        gtsam::Point3 bestPlacedTag(0, 0, 0);
        for (const auto &[tagID, tag] : tags.tags) {
            if (!isEstimate(tag))
                continue;
            sharedAngleVariance = std::min(sharedAngleVariance, getLargestVariance(tag.covariance.value(), 0));
            const double positionVariance = getLargestVariance(tag.covariance.value(), 3);
            if (positionVariance < sharedPositionVariance) {
                sharedPositionVariance = positionVariance;
                bestPlacedTag = tag.value.translation();
            }
        }
        std::vector<std::pair<QuantityKind, int>> estimatedQuantities;
        std::vector<double> priorStandardDeviations;
        Eigen::Index offset = 0;
        for (const std::pair<QuantityKind, int> &quantity : tags.map.estimatedQuantities) {
            const int dimension = MapState::getDimension(quantity.first);
            const auto tag = tags.tags.find(quantity.second);
            bool isKept = false;
            if (quantity.first == QuantityKind::TAG_POSE && tag != tags.tags.end() && isEstimate(tag->second) && !tag->second.isFlagged) {
                const gtsam::Matrix &covariance = tag->second.covariance.value();
                const double distanceSquared = (tag->second.value.translation() - bestPlacedTag).squaredNorm();
                const double ownPositionVariance = getLargestVariance(covariance, 3) - sharedPositionVariance - sharedAngleVariance * distanceSquared;
                isKept = ownPositionVariance > std::pow(layoutErrors.priorPositionStandardDeviationMeters, 2) ||
                         getLargestVariance(covariance, 0) > std::pow(layoutErrors.priorAngleStandardDeviationRadians, 2);
            }
            if (isKept) {
                tag->second.isKeptAtLayout = true;
                tag->second.value = tag->second.start;
                tags.map.tags[quantity.second].fieldToTag = tag->second.start;
            } else {
                estimatedQuantities.push_back(quantity);
                for (int i = 0; i < dimension; i++)
                    priorStandardDeviations.push_back(tags.map.priorStandardDeviations(offset + i));
            }
            offset += dimension;
        }
        tags.map.covariance = selectCovariance(tags.map, estimatedQuantities);
        tags.map.estimatedQuantities = estimatedQuantities;
        tags.map.priorStandardDeviations = Eigen::Map<const gtsam::Vector>(priorStandardDeviations.data(),
                                                                           static_cast<Eigen::Index>(priorStandardDeviations.size()));
    }

    std::string formatTagsReport(const TagsCalibrationResult &result) {
        std::ostringstream out;
        out << "Tags, pinned by " << (result.tagEstimation.gauge == TagGauge::AVERAGE
                                      ? std::string("the average of all tags")
                                      : "tag " + std::to_string(result.tagEstimation.referenceTagID) +
                                        (result.tagEstimation.referenceTagHold == ReferenceTagHold::PLANAR_POSE ? " (its x, y and yaw)" : " (its whole pose)"))
            << "\n";
        out << "Segments used: " << result.usedSegments.size() << "\n";
        for (const std::string &excluded : result.excludedSegments)
            out << "  left out: " << excluded << "\n";
        out << "Prior of every tag, around its start: " << format("%.3f", result.tagEstimation.priorPositionStandardDeviationMeters) << " m, "
            << format("%.2f", result.tagEstimation.priorAngleStandardDeviationRadians * DEGREES_PER_RADIAN) << " deg\n";
        std::vector<int> unseen, keptAtLayout, notTightened, flagged;
        for (const auto &[tagID, tag] : result.tags) {
            if (tag.isHeld) {
                char line[320];
                std::snprintf(line, sizeof(line), "  tag %2d: %s, HELD, not estimated: every other tag is placed relative to it, so an error in "
                                                  "this pose moves them all (%.1f mm and %.2f deg from the layout, %d frames)\n",
                              tagID, formatPose(tag.value).c_str(), tag.deviationMeters * 1000, tag.deviationRadians * DEGREES_PER_RADIAN,
                              tag.statistics.frameCount);
                out << line;
                continue;
            }
            if (!tag.isSeen) {
                unseen.push_back(tagID);
                continue;
            }
            char line[320];
            if (tag.isKeptAtLayout) {
                keptAtLayout.push_back(tagID);
                std::snprintf(line, sizeof(line), "  tag %2d: %s, KEPT AT THE LAYOUT: %d frames, %.1f to %.1f m, place it only to +/- %.0f mm and %.1f deg "
                                                  "(%.1f mm and %.2f deg from the layout)\n",
                              tagID, formatPose(tag.value).c_str(), tag.statistics.frameCount, tag.statistics.minimumDistanceMeters,
                              tag.statistics.maximumDistanceMeters, std::sqrt(getLargestVariance(tag.covariance.value(), 3)) * 1000,
                              std::sqrt(getLargestVariance(tag.covariance.value(), 0)) * DEGREES_PER_RADIAN, tag.deviationMeters * 1000,
                              tag.deviationRadians * DEGREES_PER_RADIAN);
                out << line;
                continue;
            }
            std::snprintf(line, sizeof(line), "  tag %2d: %s, %.1f mm and %.2f deg from the layout, %d frames, %.1f to %.1f m, %.0f to %.0f deg%s%s\n",
                          tagID, formatPose(tag.value).c_str(), tag.deviationMeters * 1000, tag.deviationRadians * DEGREES_PER_RADIAN,
                          tag.statistics.frameCount, tag.statistics.minimumDistanceMeters, tag.statistics.maximumDistanceMeters,
                          tag.statistics.minimumViewAngleRadians * DEGREES_PER_RADIAN, tag.statistics.maximumViewAngleRadians * DEGREES_PER_RADIAN,
                          tag.isTightened ? "" : ", NOT tightened", tag.isFlagged ? ", FLAGGED: clearly away from its layout pose" : "");
            out << line;
            if (!tag.isTightened)
                notTightened.push_back(tagID);
            if (tag.isFlagged)
                flagged.push_back(tagID);
        }
        const auto listTags = [&](const std::string &title, const std::vector<int> &tagIDs) {
            if (tagIDs.empty())
                return;
            out << title << ":";
            for (const int tagID : tagIDs)
                out << " " << tagID;
            out << "\n";
        };
        listTags("Never seen (left at the layout)", unseen);
        listTags("Kept at the layout (seen too little to place them better than the layout does: drive past them slowly, close and from both sides)",
                 keptAtLayout);
        listTags("Not tightened (seen too little, from too far, or from one angle: do not trust them for long shots)", notTightened);
        listTags("Flagged (check them with a tape measure)", flagged);
        if (result.validation.has_value())
            out << "Checked on " << result.validation->folds << ": " << result.validation->confirmation << "\n";
        for (const std::string &warning : result.warnings)
            out << "warning: " << warning << "\n";
        return out.str();
    }

    nlohmann::json toJson(const TagsCalibrationResult &result) {
        nlohmann::json tags = nlohmann::json::array();
        for (const auto &[tagID, tag] : result.tags)
            tags.push_back({{"id", tagID}, {"value", toJson(tag.value)}, {"start", toJson(tag.start)}, {"estimated", tag.isSeen},
                            {"held", tag.isHeld}, {"keptAtLayout", tag.isKeptAtLayout},
                            {"standardDeviations", toStandardDeviationsJson(tag.covariance)}, {"tightened", tag.isTightened},
                            {"deviationFromLayoutMeters", tag.deviationMeters}, {"deviationFromLayoutRadians", tag.deviationRadians},
                            {"flagged", tag.isFlagged},
                            {"observations", {{"frames", tag.statistics.frameCount}, {"minimumDistanceMeters", tag.statistics.minimumDistanceMeters},
                                              {"maximumDistanceMeters", tag.statistics.maximumDistanceMeters},
                                              {"minimumViewAngleRadians", tag.statistics.minimumViewAngleRadians},
                                              {"maximumViewAngleRadians", tag.statistics.maximumViewAngleRadians},
                                              {"rmsPixelError", tag.statistics.rmsPixelError}}}});
        nlohmann::json json = {
                {"tags", tags},
                {"gauge", {{"gauge", result.tagEstimation.gauge == TagGauge::AVERAGE ? "AVERAGE" : "REFERENCE_TAG"},
                           {"referenceTagID", result.tagEstimation.referenceTagID},
                           {"referenceTagHold", result.tagEstimation.referenceTagHold == ReferenceTagHold::PLANAR_POSE ? "PLANAR_POSE" : "FULL_POSE"}}},
                {"segments", {{"used", result.usedSegments}, {"leftOut", result.excludedSegments}}},
                {"priors", result.priors},
                {"warnings", result.warnings}
        };
        if (result.validation.has_value())
            json["validation"] = toJson(result.validation.value());
        return json;
    }
}
