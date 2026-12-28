/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "Validation.h"

#include "SegmentRun.h"

#include <cmath>
#include <cstdio>
#include <ostream>
#include <set>

#include <Eigen/Eigenvalues>

namespace gtsamlocalizer::tools {
    namespace {
        /** How much worse, as a fraction, held-out residuals may be than the start values' and still confirm a result. */
        constexpr double HELD_OUT_RMS_TOLERANCE = 0.02;
        /**
         * A direction of a data-only information counts towards its rank when its eigenvalue is above this fraction of the largest one, and
         * above this value when the largest is below 1. The informations come from findDataInformation, which keeps only the directions the
         * data told at least as much as the prior and rebuilds the matrix from them, in units of the prior's information. So a direction
         * that was not kept is zero up to rounding, far below this, and a kept one is 1 or more.
         */
        constexpr double RANK_EIGENVALUE_TOLERANCE = 1e-9;

        /**
         * @param changedTagIDs    set to the tags the other folds gave values for
         * @param changedCameraIDs set to the cameras the other folds gave values for
         * @return the config with every quantity fixed at the values the folds other than one give, and at the start values elsewhere
         */
        LocalizerConfig createHeldOutConfig(LocalizerConfig config, const std::vector<FoldEstimates> &foldEstimates, size_t heldOutFold,
                                            std::set<int> &changedTagIDs, std::set<int> &changedCameraIDs) {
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
            for (const auto &[id, estimates] : tags) {
                if (config.tags.count(id) > 0) {
                    config.tags.at(id).fieldToTag = combinePoses(estimates).first;
                    changedTagIDs.insert(id);
                }
            }
            for (auto &[id, camera] : config.cameras) {
                if (mounts.count(id) > 0) {
                    camera.robotToCamera = combinePoses(mounts.at(id)).first;
                    changedCameraIDs.insert(id);
                }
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

        Consistency finishConsistency(double chiSquare, size_t estimateCount, int degreesOfFreedom) {
            Consistency consistency;
            consistency.estimateCount = estimateCount;
            if (estimateCount < 2 || degreesOfFreedom < 1)
                return consistency;
            consistency.isChecked = true;
            consistency.chiSquare = std::max(0.0, chiSquare);
            consistency.degreesOfFreedom = degreesOfFreedom;
            consistency.pValue = calculateChiSquareUpperTail(consistency.chiSquare, consistency.degreesOfFreedom);
            consistency.isConsistent = consistency.pValue >= MINIMUM_CONSISTENCY_P_VALUE;
            return consistency;
        }

        /**
         * @param estimates estimates in common coordinates, with their prior values there
         */
        Consistency checkLocalConsistency(const std::vector<Estimate> &estimates) {
            if (estimates.size() < 2)
                return finishConsistency(0, estimates.size(), 0);
            const DataInformation data = findDataInformation(estimates);
            if (!data.hasPriors) {
                // Without the priors, the estimates are taken as independent.
                const Estimate combined = combineEstimates(estimates);
                double chiSquare = 0;
                for (const Estimate &estimate : estimates) {
                    const gtsam::Vector difference = estimate.value - combined.value;
                    chiSquare += difference.dot(estimate.covariance.ldlt().solve(difference));
                }
                return finishConsistency(chiSquare, estimates.size(), static_cast<int>(estimates.size() - 1) * static_cast<int>(combined.value.size()));
            }
            // The generalized least squares residual of the data-only estimates: sum of eta_i' D_i^+ eta_i, minus that of their sum.
            const auto addQuadratic = [](const gtsam::Matrix &information, const gtsam::Vector &informationVector, double &quadratic) {
                const Eigen::SelfAdjointEigenSolver<gtsam::Matrix> solver((information + information.transpose()) / 2);
                const double largestEigenvalue = solver.eigenvalues().size() > 0 ? solver.eigenvalues().maxCoeff() : 0.0;
                const double threshold = RANK_EIGENVALUE_TOLERANCE * std::max(1.0, largestEigenvalue);
                int rank = 0;
                for (Eigen::Index i = 0; i < information.rows(); i++) {
                    if (!(solver.eigenvalues()(i) > threshold))
                        continue;
                    const double projection = solver.eigenvectors().col(i).dot(informationVector);
                    quadratic += projection * projection / solver.eigenvalues()(i);
                    rank++;
                }
                return rank;
            };
            const Eigen::Index dimension = estimates.front().value.size();
            gtsam::Matrix totalInformation = gtsam::Matrix::Zero(dimension, dimension);
            gtsam::Vector totalInformationVector = gtsam::Vector::Zero(dimension);
            double estimatesQuadratic = 0, combinationQuadratic = 0;
            int estimatesRank = 0;
            for (size_t i = 0; i < estimates.size(); i++) {
                estimatesRank += addQuadratic(data.information[i], data.informationVectors[i], estimatesQuadratic);
                totalInformation += data.information[i];
                totalInformationVector += data.informationVectors[i];
            }
            const int combinationRank = addQuadratic(totalInformation, totalInformationVector, combinationQuadratic);
            return finishConsistency(estimatesQuadratic - combinationQuadratic, estimates.size(), estimatesRank - combinationRank);
        }
    }

    Consistency checkConsistency(const std::vector<Estimate> &estimates) {
        return checkLocalConsistency(estimates);
    }

    Consistency checkConsistency(const std::vector<std::pair<gtsam::Pose3, Estimate>> &poses) {
        if (poses.size() < 2)
            return finishConsistency(0, poses.size(), 0);
        const gtsam::Pose3 combined = combinePoses(poses).first;
        std::vector<Estimate> localEstimates;
        for (const auto &[pose, estimate] : poses) {
            Estimate local = estimate;
            local.value = combined.localCoordinates(pose);
            local.priorValue = estimate.priorPose.has_value() ? gtsam::Vector(combined.localCoordinates(estimate.priorPose.value())) : gtsam::Vector();
            local.priorPose.reset();
            localEstimates.push_back(local);
        }
        return checkLocalConsistency(localEstimates);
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
        // A cycle time of zero or less means the log did not record one, so the batch's newest odometry stands in for it.
        const auto getBatchTimeSeconds = [](const CycleBatch &batch) {
            if (batch.cycleTimeSeconds > 0)
                return batch.cycleTimeSeconds;
            double latestOdometrySeconds = 0;
            for (const OdometryStep &step : batch.odometry)
                latestOdometrySeconds = std::max(latestOdometrySeconds, step.endTimeSeconds);
            return latestOdometrySeconds;
        };
        const double startSeconds = getBatchTimeSeconds(segment.batches.front());
        const double endSeconds = getBatchTimeSeconds(segment.batches.back());
        if (endSeconds > startSeconds) {
            const double middleSeconds = (startSeconds + endSeconds) / 2;
            for (const CycleBatch &batch : segment.batches)
                (getBatchTimeSeconds(batch) < middleSeconds ? first : second).batches.push_back(batch);
        } else {
            const size_t midpoint = segment.batches.size() / 2;
            for (size_t i = 0; i < segment.batches.size(); i++)
                (i < midpoint ? first : second).batches.push_back(segment.batches[i]);
        }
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

    FoldEstimates collectFoldEstimates(const MapState &map, const LocalizerConfig &runConfig) {
        FoldEstimates estimates;
        estimates.isUsable = true;
        for (const QuantityEstimate &quantity : collectQuantityEstimates(map, runConfig)) {
            if (!isTightened(quantity.estimate.covariance, quantity.estimate.priorStandardDeviations))
                continue;
            if (quantity.kind == QuantityKind::TAG_POSE)
                estimates.tags[quantity.id] = {quantity.pose, quantity.estimate};
            else if (quantity.kind == QuantityKind::CAMERA_MOUNT)
                estimates.mounts[quantity.id] = {quantity.pose, quantity.estimate};
            else if (quantity.kind == QuantityKind::CAMERA_TIME_OFFSET)
                estimates.timeOffsets[quantity.id] = quantity.estimate;
            else if (quantity.kind == QuantityKind::CAMERA_INTRINSICS)
                estimates.intrinsics[quantity.id] = quantity.estimate;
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
            const LogSegment &segment = folds.segments[fold];
            if (!foldEstimates[fold].isUsable) {
                const std::string &reason = foldEstimates[fold].unusableReason;
                validation.skippedFolds.push_back(segment.name + ": " + (reason.empty() ? "its own solve failed" : reason));
                continue;
            }
            const LocalizerConfig &startConfig = startConfigs[folds.segmentIndices[fold]];
            const double lagSeconds = getLagSeconds(settings, segment);
            log << "Checking: " << segment.name << " with the values of the others, and with the start values\n";
            std::set<int> changedTagIDs, changedCameraIDs;
            const LocalizerConfig heldOutConfig = createHeldOutConfig(startConfig, foldEstimates, fold, changedTagIDs, changedCameraIDs);
            const RunResult heldOut = runSegment(segment, fixEverything(heldOutConfig, lagSeconds), runOptions);
            const RunResult start = runSegment(segment, fixEverything(startConfig, lagSeconds), runOptions);
            if (heldOut.isFaulted || start.isFaulted || !heldOut.hasStarted || !start.hasStarted) {
                const RunResult &failed = heldOut.isFaulted || !heldOut.hasStarted ? heldOut : start;
                validation.skippedFolds.push_back(segment.name + (failed.isFaulted ? ": the localizer faulted: " + failed.faultMessage
                                                                                   : ": the solve never started"));
                continue;
            }
            // Elsewhere both runs have the start values, which would only pull the two RMS values together.
            const auto isCompared = [&](const TagResidual &residual) {
                return changedTagIDs.count(residual.tagID) > 0 || changedCameraIDs.count(residual.cameraID) > 0;
            };
            std::copy_if(heldOut.residuals.begin(), heldOut.residuals.end(), std::back_inserter(heldOutResiduals), isCompared);
            std::copy_if(start.residuals.begin(), start.residuals.end(), std::back_inserter(startResiduals), isCompared);
        }
        validation.heldOutRmsPixels = calculateCappedRmsPixels(heldOutResiduals);
        validation.startHeldOutRmsPixels = calculateCappedRmsPixels(startResiduals);

        std::vector<int> inconsistentTags, inconsistentCameras;
        size_t checkedTagCount = 0, checkedCameraCount = 0;
        for (const auto &[id, consistency] : validation.tagConsistency) {
            checkedTagCount += consistency.isChecked ? 1 : 0;
            if (!consistency.isChecked)
                validation.uncheckedTagIDs.push_back(id);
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
        } else if (std::isnan(validation.heldOutRmsPixels) || std::isnan(validation.startHeldOutRmsPixels)) {
            validation.confirmation = "not confirmed: no fold could be run with the values the other folds give";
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
        if (!validation.uncheckedTagIDs.empty())
            validation.confirmation += "; not checked, as only one fold estimated them well: tag " + joinIDs(validation.uncheckedTagIDs);
        for (const std::string &skipped : validation.skippedFolds)
            validation.confirmation += "; left out of the comparison: " + skipped;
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
                {"startHeldOutRmsPixels", validation.startHeldOutRmsPixels}, {"uncheckedTags", validation.uncheckedTagIDs},
                {"skippedFolds", validation.skippedFolds}, {"confirmed", validation.isConfirmed}, {"confirmation", validation.confirmation}};
    }

    nlohmann::json toJson(const Consistency &consistency) {
        return {{"estimates", consistency.estimateCount}, {"checked", consistency.isChecked}, {"chiSquare", consistency.chiSquare},
                {"degreesOfFreedom", consistency.degreesOfFreedom}, {"pValue", consistency.pValue}, {"consistent", consistency.isConsistent}};
    }
}
