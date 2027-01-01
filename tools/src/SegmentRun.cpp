#include "SegmentRun.h"

#include "gtsamlocalizer/CameraModel.h"
#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/MapFile.h"
#include "gtsamlocalizer/ReprojectionFactor.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>

namespace gtsamlocalizer::tools {
    namespace {
        /** A candidate starts the solve only if its own frame's corners, projected from it, land at most this far off (RMS, in pixels). */
        constexpr double MAXIMUM_START_CANDIDATE_ERROR_PIXELS = 20;
        /** The batch solve at the end converges in a few iterations from the smoother's estimate; this many is far more than it needs. */
        constexpr int REFINE_ITERATIONS = 50;

        struct PendingFrame {
            TagFrame frame;
            bool isDecided = false;
            bool isAccepted = false;
        };

        /**
         * @return the tag's residual against a robot pose at the frame's real capture time, or nothing if the tag or camera is unknown or a
         * corner cannot be projected
         */
        std::optional<TagResidual> calculateTagResidual(const TagFrame &frame, const TagObservation &tag, const gtsam::Pose3 &fieldToRobot,
                                                        const LocalizerConfig &config) {
            const auto camera = config.cameras.find(frame.cameraID);
            const auto tagConfig = config.tags.find(tag.tagID);
            if (camera == config.cameras.end() || tagConfig == config.tags.end())
                return std::nullopt;
            const gtsam::Pose3 robotToCamera = frame.robotToCamera.value_or(camera->second.robotToCamera);

            ReprojectionFactor::Measurement measurement;
            measurement.maximumNormalizedRadius = CameraModel::calculateMaximumNormalizedRadius(camera->second.intrinsics);
            const std::array<Eigen::Vector3d, 4> corners = getTagCornersInTagFrame(tagConfig->second.sizeMeters);
            TagResidual residual;
            residual.cameraID = frame.cameraID;
            residual.tagID = tag.tagID;
            residual.captureTimeSeconds = frame.captureTimeSeconds;
            for (int corner = 0; corner < 4; corner++) {
                measurement.cornerInTagFrame = corners[corner];
                const std::optional<Eigen::Vector2d> pixel = ReprojectionFactor::predictPixel(
                        fieldToRobot, measurement, tagConfig->second.fieldToTag, robotToCamera, camera->second.intrinsics, 0);
                if (!pixel.has_value())
                    return std::nullopt;
                residual.errorsPixels[corner * 2] = pixel->x() - tag.cornersPixels[corner * 2];
                residual.errorsPixels[corner * 2 + 1] = pixel->y() - tag.cornersPixels[corner * 2 + 1];
            }
            const gtsam::Point3 tagToCamera = (fieldToRobot * robotToCamera).translation() - tagConfig->second.fieldToTag.translation();
            residual.distanceMeters = tagToCamera.norm();
            const gtsam::Point3 faceNormal = tagConfig->second.fieldToTag.rotation().rotate(gtsam::Point3(1, 0, 0));
            residual.viewAngleRadians = std::acos(std::clamp(faceNormal.dot(tagToCamera) / std::max(residual.distanceMeters, 1e-9), -1.0, 1.0));
            return residual;
        }

        double calculateFrameRmsPixels(const TagFrame &frame, const gtsam::Pose3 &fieldToRobot, const LocalizerConfig &config) {
            double squaredErrorSum = 0;
            int valueCount = 0;
            for (const TagObservation &tag : frame.tags) {
                const std::optional<TagResidual> residual = calculateTagResidual(frame, tag, fieldToRobot, config);
                if (!residual.has_value())
                    continue;
                for (const double error : residual->errorsPixels)
                    squaredErrorSum += error * error;
                valueCount += 8;
            }
            return valueCount == 0 ? INFINITY : std::sqrt(squaredErrorSum / valueCount);
        }

        /**
         * @return the frame's error from the pose at the height that fits the corners best, by Newton steps on the height alone
         */
        double calculateFrameRmsPixelsAtAnyHeight(const TagFrame &frame, const gtsam::Pose3 &fieldToRobot, const LocalizerConfig &config) {
            constexpr double STEP_METERS = 0.01;
            constexpr int MAXIMUM_ITERATIONS = 10;
            const auto calculateSquaredError = [&](double heightMeters) {
                const gtsam::Pose3 pose(fieldToRobot.rotation(), fieldToRobot.translation() + gtsam::Point3(0, 0, heightMeters));
                const double rmsPixels = calculateFrameRmsPixels(frame, pose, config);
                return rmsPixels * rmsPixels;
            };
            double heightMeters = 0, best = calculateSquaredError(0);
            for (int i = 0; i < MAXIMUM_ITERATIONS; i++) {
                const double above = calculateSquaredError(heightMeters + STEP_METERS), below = calculateSquaredError(heightMeters - STEP_METERS);
                const double curvature = above - 2 * best + below;
                if (!(curvature > 0))
                    break;
                const double nextMeters = heightMeters - 0.5 * STEP_METERS * (above - below) / curvature;
                const double next = calculateSquaredError(nextMeters);
                if (!(next < best))
                    break;
                heightMeters = nextMeters;
                best = next;
            }
            return std::sqrt(best);
        }

        /**
         * A candidate may be at any height. The robot code solved it against its own layout, so when the tag hangs lower or higher than there,
         * as a tag at home does, the solve puts the robot that much above or below the floor. The rest of the pose is right, and has to fit
         * the frame as it is: its tilt is not taken out for the check, since it holds the error of the start mount.
         *
         * @return a reset at the first candidate of the batch that can be trusted to start from: a multi-tag solve, or a single tag's with a
         * low ambiguity, whose own frame in the batch agrees with it
         */
        std::optional<PoseReset> findStartReset(const CycleBatch &batch, const LocalizerConfig &config, const RunOptions &options) {
            for (const PoseCandidate &candidate : batch.poseCandidates) {
                if (candidate.tagCount < 2 && !(candidate.ambiguity <= options.maximumStartCandidateAmbiguity))
                    continue;
                const auto frame = std::find_if(batch.tagFrames.begin(), batch.tagFrames.end(), [&](const TagFrame &tagFrame) {
                    return tagFrame.cameraID == candidate.cameraID && std::abs(tagFrame.captureTimeSeconds - candidate.timeSeconds) < 1e-6;
                });
                if (frame == batch.tagFrames.end() ||
                    !(calculateFrameRmsPixelsAtAnyHeight(*frame, candidate.fieldToRobot, config) <= MAXIMUM_START_CANDIDATE_ERROR_PIXELS))
                    continue;
                PoseReset reset;
                reset.timeSeconds = candidate.timeSeconds;
                reset.fieldToRobot = gtsam::Pose3(gtsam::Rot3::Yaw(candidate.fieldToRobot.rotation().yaw()),
                                                  gtsam::Point3(candidate.fieldToRobot.x(), candidate.fieldToRobot.y(), 0));
                reset.standardDeviations = options.startResetStandardDeviations;
                return reset;
            }
            return std::nullopt;
        }

        /**
         * Reads the hindsight pose of every frame, and of the path, once the smoother has had the evaluation delay to correct it.
         */
        class Evaluator {
        public:
            Evaluator(const LocalizerConfig &config, const RunOptions &options, RunResult &result) : config(config), options(options),
                                                                                                    result(result) {
            }

            void addBatch(const CycleBatch &batch, const CycleResult &cycleResult) {
                for (const TagFrame &frame : batch.tagFrames)
                    pendingFrames.push_back(PendingFrame{frame});
                for (const FrameReport &report : cycleResult.frameReports) {
                    for (PendingFrame &pending : pendingFrames) {
                        if (!pending.isDecided && pending.frame.cameraID == report.cameraID &&
                            pending.frame.captureTimeSeconds == report.captureTimeSeconds) {
                            pending.isDecided = true;
                            pending.isAccepted = report.decision == FrameDecision::ACCEPTED;
                            break;
                        }
                    }
                }
            }

            /**
             * Evaluates every frame and path sample up to the time.
             */
            void evaluateUpTo(const Localizer &localizer, double timeSeconds) {
                for (auto frame = pendingFrames.begin(); frame != pendingFrames.end();) {
                    if (frame->frame.captureTimeSeconds <= timeSeconds) {
                        evaluateFrame(localizer, *frame);
                        frame = pendingFrames.erase(frame);
                    } else {
                        ++frame;
                    }
                }
                if (!nextSampleTimeSeconds.has_value())
                    return;
                while (nextSampleTimeSeconds.value() <= timeSeconds) {
                    const std::optional<gtsam::Pose3> pose = localizer.getPoseAt(nextSampleTimeSeconds.value());
                    if (pose.has_value())
                        result.path.push_back(PathSample{nextSampleTimeSeconds.value(), pose.value()});
                    nextSampleTimeSeconds = nextSampleTimeSeconds.value() + options.pathSamplePeriodSeconds;
                }
            }

            void startPathAt(double timeSeconds) {
                if (!nextSampleTimeSeconds.has_value())
                    nextSampleTimeSeconds = std::ceil(timeSeconds / options.pathSamplePeriodSeconds) * options.pathSamplePeriodSeconds;
            }

        private:
            void evaluateFrame(const Localizer &localizer, const PendingFrame &pending) {
                const auto camera = config.cameras.find(pending.frame.cameraID);
                if (camera == config.cameras.end())
                    return;
                const double captureTimeSeconds = pending.frame.captureTimeSeconds + camera->second.timeOffsetSeconds;
                const std::optional<gtsam::Pose3> pose = localizer.getPoseAt(captureTimeSeconds);
                if (!pose.has_value())
                    return;
                const gtsam::Pose3 tilt(localizer.getTiltAt(captureTimeSeconds), gtsam::Point3(0, 0, 0));
                if (options.shouldRecordFrames)
                    result.frames.push_back(FrameSample{pending.frame, captureTimeSeconds, pose.value(), pending.isAccepted, tilt});
                for (const TagObservation &tag : pending.frame.tags) {
                    if (options.sightingTagIDs.count(tag.tagID) > 0) {
                        result.sightings.push_back(TagSighting{pending.frame.cameraID, pending.frame.captureTimeSeconds, pose.value(),
                                                               tilt * pending.frame.robotToCamera.value_or(camera->second.robotToCamera), tag});
                        continue;
                    }
                    std::optional<TagResidual> residual = calculateTagResidual(pending.frame, tag, pose.value() * tilt, config);
                    if (!residual.has_value())
                        continue;
                    residual->wasFrameAccepted = pending.isAccepted;
                    result.residuals.push_back(residual.value());
                }
            }

            const LocalizerConfig &config;
            const RunOptions &options;
            RunResult &result;
            std::deque<PendingFrame> pendingFrames;
            std::optional<double> nextSampleTimeSeconds;
        };
    }

    namespace {
        /** Smoother updates between relinearizations in a calibration. */
        constexpr int CALIBRATION_RELINEARIZE_SKIP = 10;
    }

    void holdToCalibrationConditions(LocalizerConfig &config, bool isTiltingAllowed) {
        const LocalizerConfig defaults;
        config.relinearizeSkip = std::max(config.relinearizeSkip, CALIBRATION_RELINEARIZE_SKIP);
        for (auto &[cameraID, camera] : config.cameras) {
            camera.tagShiftStandardDeviationPixels = 0;
            camera.captureTimeStandardDeviationSeconds = 0;
        }
        config.gyroTilt.isEnabled = config.gyroTilt.isEnabled && isTiltingAllowed;
        config.gyroTilt.isUsedWhileEstimating = isTiltingAllowed;
        config.planarHeightStandardDeviationMeters = std::min(config.planarHeightStandardDeviationMeters, defaults.planarHeightStandardDeviationMeters);
        config.planarTiltStandardDeviationRadians = std::min(config.planarTiltStandardDeviationRadians, defaults.planarTiltStandardDeviationRadians);
    }

    LocalizerConfig getStartConfig(const LogSegment &segment, std::string *mapErrorMessage) {
        if (mapErrorMessage != nullptr)
            mapErrorMessage->clear();
        if (segment.mapText.empty())
            return segment.config;
        std::string errorMessage;
        const std::optional<MapState> map = MapFile::parse(segment.mapText, errorMessage);
        if (!map.has_value() && mapErrorMessage != nullptr)
            *mapErrorMessage = errorMessage;
        return map.has_value() ? applyMap(segment.config, map.value()) : segment.config;
    }

    RunResult runSegment(const LogSegment &segment, const LocalizerConfig &config, const RunOptions &options) {
        RunResult result;
        result.segmentName = segment.name;
        if (options.shouldEvaluate && !(config.smootherLagSeconds > options.evaluationDelaySeconds)) {
            result.isFaulted = true;
            result.faultMessage = "the smoother's window (" + std::to_string(config.smootherLagSeconds) + " s) must be longer than the " +
                                  std::to_string(options.evaluationDelaySeconds) + " s after which the checks read each pose";
            return result;
        }
        const auto start = std::chrono::steady_clock::now();
        Localizer localizer(config);
        result.configWarnings = localizer.getConfigWarnings();
        Evaluator evaluator(config, options, result);
        bool hasPose = false;
        double latestTimeSeconds = 0;

        for (const CycleBatch &loggedBatch : segment.batches) {
            CycleBatch batch = loggedBatch;
            if (options.odometryNoise.has_value())
                options.odometryNoise->applyTo(batch);
            if (options.shouldReplaceResets) {
                batch.resets.clear();
                batch.shouldReinit = false;
                batch.shouldFreezeMap = false;
                if (!hasPose) {
                    const std::optional<PoseReset> reset = findStartReset(batch, config, options);
                    if (reset.has_value())
                        batch.resets.push_back(reset.value());
                }
            }

            const CycleResult cycleResult = localizer.process(batch);
            result.cycleCount++;
            if (cycleResult.isFaulted) {
                result.isFaulted = true;
                result.faultMessage = cycleResult.faultMessage;
                break;
            }
            if (cycleResult.hasPose && !result.hasStarted) {
                result.hasStarted = true;
                result.startTimeSeconds = cycleResult.poseTimeSeconds;
            }
            hasPose = cycleResult.hasPose;
            for (const FrameReport &report : cycleResult.frameReports) {
                result.frameDecisionCounts[report.decision]++;
                result.frameDecisionCountsByCamera[report.cameraID][report.decision]++;
            }
            result.reinitCount = cycleResult.reinitCount;

            if (options.shouldEvaluate) {
                evaluator.addBatch(batch, cycleResult);
                if (cycleResult.hasPose) {
                    latestTimeSeconds = cycleResult.poseTimeSeconds;
                    evaluator.startPathAt(result.startTimeSeconds);
                    evaluator.evaluateUpTo(localizer, latestTimeSeconds - options.evaluationDelaySeconds);
                }
            }
        }
        if (options.shouldEvaluate && !result.isFaulted)
            evaluator.evaluateUpTo(localizer, latestTimeSeconds);

        if (!result.isFaulted) {
            const std::optional<MapState> refinedMap = options.shouldRefine && result.hasStarted
                                                        ? localizer.refineMap(REFINE_ITERATIONS, &result.refineSummary) : std::nullopt;
            if (localizer.isFaulted()) {
                result.isFaulted = true;
                result.faultMessage = localizer.getFaultMessage();
            } else {
                result.isRefined = refinedMap.has_value();
                result.map = refinedMap.value_or(localizer.exportMap());
                result.report = localizer.createEstimationReport();
            }
        }
        result.solveSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        return result;
    }

    std::string describeRefine(const RunResult &run) {
        if (!run.isRefined)
            return run.segmentName + ": the batch solve at the end failed, so the smoother's running estimate is used";
        if (!run.refineSummary.isConverged)
            return run.segmentName + ": the batch solve at the end stopped at " + std::to_string(run.refineSummary.iterations) +
                   " iterations before it converged, so its values may be short of the best fit";
        return "";
    }

    std::string describeReinits(const RunResult &run) {
        if (run.reinitCount == 0)
            return "";
        return run.segmentName + ": the localizer reinitialized " + std::to_string(run.reinitCount) + " times (its pose and the tags "
                                 "disagreed), so the path jumps there; check the log there for a slip, a collision or a misplaced tag";
    }

    std::array<Eigen::Vector3d, 4> getTagCornersInTagFrame(double sizeMeters) {
        const double halfSizeMeters = sizeMeters / 2;
        return {Eigen::Vector3d(0, -halfSizeMeters, -halfSizeMeters), Eigen::Vector3d(0, halfSizeMeters, -halfSizeMeters),
                Eigen::Vector3d(0, halfSizeMeters, halfSizeMeters), Eigen::Vector3d(0, -halfSizeMeters, halfSizeMeters)};
    }

    double calculateCappedRmsPixels(const std::vector<TagResidual> &residuals, double capPixels) {
        double squaredErrorSum = 0;
        size_t valueCount = 0;
        for (const TagResidual &residual : residuals) {
            for (const double error : residual.errorsPixels)
                squaredErrorSum += std::min(error * error, capPixels * capPixels);
            valueCount += residual.errorsPixels.size();
        }
        return valueCount == 0 ? NAN : std::sqrt(squaredErrorSum / static_cast<double>(valueCount));
    }
}
