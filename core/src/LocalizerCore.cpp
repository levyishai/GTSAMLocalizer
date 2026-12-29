#include "gtsamlocalizer/LocalizerCore.h"

#include "gtsamlocalizer/BatchedReprojectionFactor.h"
#include "gtsamlocalizer/BayesTreeCovariance.h"
#include "gtsamlocalizer/ChiSquare.h"
#include "gtsamlocalizer/PlanarFactor.h"
#include "gtsamlocalizer/ReprojectionFactor.h"
#include "gtsamlocalizer/ScaledOdometryFactor.h"

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/LinearContainerFactor.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <cmath>

namespace gtsamlocalizer {
    namespace {
        constexpr double GRID_ROUNDING_TOLERANCE = 1e-6;
        /** Frames are only attached to poses this many grid periods inside the window, so the smoother cannot drop the pose in the same update. */
        constexpr int WINDOW_MARGIN_KEYS = 2;
        /** Odometry is kept this much longer than the smoother's window. */
        constexpr double ODOMETRY_HISTORY_MARGIN_SECONDS = 1.0;
        /**
         * A frame's velocity, which carries its time offset, is the odometry's average over this long either side of its capture. One
         * step's velocity is noisy, and its noise is also in the motion to the capture, so with it the time offset absorbs odometry noise:
         * in the simulator, cameras with exact clocks came out 1.6 ms early (11 standard deviations), and 0.5 ms (1.2) with this window.
         */
        constexpr double CAPTURE_VELOCITY_HALF_WINDOW_SECONDS = 0.05;
        /**
         * A key-to-key odometry step more uncertain than this (a bridged gap, a collision) makes the cached pose covariance stale: the gate
         * and the reported uncertainty then propagate it through the step until it is recalculated, instead of waiting for the interval.
         */
        constexpr double STALE_COVARIANCE_STEP_STANDARD_DEVIATION_METERS = 0.05;
        constexpr double STALE_COVARIANCE_STEP_STANDARD_DEVIATION_RADIANS = 0.05;
        /** Where the yaw, x and y are in a pose's tangent vector, whose order is roll, pitch, yaw, x, y, z. */
        constexpr int YAW_TANGENT_INDEX = 2;
        constexpr int X_TANGENT_INDEX = 3;
        constexpr int Y_TANGENT_INDEX = 4;

        /**
         * The smoother tells the robot poses, which leave its window, from every other variable by their keys' symbol.
         */
        gtsam::Key getPoseKey(int64_t keyIndex) {
            return gtsam::Symbol(OrderedFixedLagSmoother::POSE_SYMBOL, static_cast<std::uint64_t>(keyIndex));
        }

        std::array<Eigen::Vector3d, 4> createTagCornersInTagFrame(double sizeMeters) {
            const double halfSizeMeters = sizeMeters / 2;
            return {
                    Eigen::Vector3d(0, -halfSizeMeters, -halfSizeMeters),
                    Eigen::Vector3d(0, halfSizeMeters, -halfSizeMeters),
                    Eigen::Vector3d(0, halfSizeMeters, halfSizeMeters),
                    Eigen::Vector3d(0, -halfSizeMeters, halfSizeMeters)
            };
        }

        gtsam::ISAM2Params createSmootherParameters(int relinearizeSkip) {
            gtsam::ISAM2Params parameters;
            parameters.relinearizeSkip = relinearizeSkip;
            // Reuses the slots of removed factors, so the factor list does not grow during a long run.
            parameters.findUnusedFactorSlots = true;
            // QR instead of Cholesky: GTSAM's Cholesky rejects a pivot far below its diagonal entry, which a very uncertain reset chained
            // by very precise odometry produces, and then throws "indeterminate linear system" although the system is well posed.
            // QR does not square the problem and costs about 4% more here.
            parameters.factorization = gtsam::ISAM2Params::QR;
            return parameters;
        }
    }

    LocalizerCore::LocalizerCore(const LocalizerConfig &config, std::optional<EstimatedQuantities::CarryOver> carryOver,
                                 SmootherFactory smootherFactory)
            : config(config),
              keyPeriodSeconds(1.0 / config.poseKeyRateHertz),
              smootherFactory(std::move(smootherFactory)),
              quantities(carryOver.has_value() ? EstimatedQuantities(config, std::move(carryOver.value())) : EstimatedQuantities(config)),
              planarNoise(gtsam::noiseModel::Diagonal::Sigmas(
                      gtsam::Vector3(config.planarHeightStandardDeviationMeters, config.planarTiltStandardDeviationRadians,
                                     config.planarTiltStandardDeviationRadians))) {
        // The corners in the tag frame (x out of the face, y left, z up), in PhotonLib's TargetModel order: point 0 is at
        // (0, -size / 2, -size / 2), which a camera facing the tag sees at the bottom left, and the rest go counter-clockwise in the image.
        for (const auto &[tagID, tagConfig] : config.tags)
            tagCornersInTagFrame[tagID] = createTagCornersInTagFrame(tagConfig.sizeMeters);
        for (const auto &[cameraID, cameraConfig] : config.cameras)
            cameraMaximumNormalizedRadii[cameraID] = CameraModel::calculateMaximumNormalizedRadius(cameraConfig.intrinsics);
    }

    void LocalizerCore::process(const CycleBatch &batch, std::vector<FrameReport> &frameReports) {
        estimationReport.reset();
        latestCycleTimeSeconds = std::max(latestCycleTimeSeconds, batch.cycleTimeSeconds);
        for (const OdometryStep &step : batch.odometry)
            odometryChain.add(step);
        // Of several resets in one batch, the newest by time wins.
        if (!batch.resets.empty())
            pendingReset = *std::max_element(batch.resets.begin(), batch.resets.end(), [](const PoseReset &first, const PoseReset &second) {
                return first.timeSeconds < second.timeSeconds;
            });

        tryInitializeFromPendingReset();
        if (isCoreInitialized)
            addPosesUpToLatestOdometry();

        std::vector<TagFrame> framesToHandle = std::move(framesWaitingForOdometry);
        framesWaitingForOdometry.clear();
        framesToHandle.insert(framesToHandle.end(), batch.tagFrames.begin(), batch.tagFrames.end());
        for (const TagFrame &frame : framesToHandle) {
            const std::optional<FrameReport> report = handleFrame(frame);
            if (report.has_value())
                frameReports.push_back(report.value());
        }

        if (isSmootherUpdateDue())
            updateSmoother();
        if (!odometryChain.isEmpty())
            odometryChain.removeStepsBefore(odometryChain.getLatestTimeSeconds() - config.smootherLagSeconds - ODOMETRY_HISTORY_MARGIN_SECONDS);

        const double currentTimeSeconds = getCurrentTimeSeconds();
        if (isCoreInitialized && hasUpdatedSmoother && quantities.hasVariables() &&
            (currentTimeSeconds - lastEstimationReportTimeSeconds >= config.estimationReportIntervalSeconds - GRID_ROUNDING_TOLERANCE ||
             currentTimeSeconds < lastEstimationReportTimeSeconds)) {
            quantities.updateCovariances(smoother->getISAM2());
            estimationReport = quantities.createReport(currentTimeSeconds);
            lastEstimationReportTimeSeconds = currentTimeSeconds;
        }
    }

    EstimatedQuantities::CarryOver LocalizerCore::createCarryOver() {
        // What the last cycles added and did not solve yet is part of what was learned.
        updateSmoother();
        return quantities.createCarryOver(smoother != nullptr ? &smoother->getISAM2() : nullptr);
    }

    MapState LocalizerCore::exportMap() const {
        return quantities.createMapState(smoother != nullptr ? &smoother->getISAM2() : nullptr, getCurrentTimeSeconds());
    }

    EstimationReport LocalizerCore::createEstimationReport() const {
        return quantities.createReport(getCurrentTimeSeconds());
    }

    const EstimatedQuantities &LocalizerCore::getEstimatedQuantities() const {
        return quantities;
    }

    void LocalizerCore::fillResult(CycleResult &result) const {
        result.health = getHealth();
        result.secondsSinceLastAcceptedFrame = getSecondsSinceLastAcceptedFrame();
        if (!isCoreInitialized)
            return;

        result.estimationReport = estimationReport;
        const double keyTimeSeconds = getKeyTimeSeconds(lastKeyIndex);
        const double latestTimeSeconds = odometryChain.getLatestTimeSeconds();
        const gtsam::Pose3 motionSinceKey = scaleMotion(odometryChain.getMotion(keyTimeSeconds, latestTimeSeconds));

        result.hasPose = true;
        result.poseTimeSeconds = latestTimeSeconds;
        result.fieldToRobot = lastKeyEstimate * motionSinceKey;
        result.hasCovariance = true;
        result.covariance = getLatestPoseCovariance().value();
        result.covarianceAgeSeconds = hasKeyCovariance ? latestTimeSeconds - keyCovarianceTimeSeconds : latestTimeSeconds - getKeyTimeSeconds(firstKeyIndex);

        const gtsam::Matrix3 rotation = result.fieldToRobot.rotation().matrix();
        const gtsam::Matrix3 fieldTranslationCovariance = rotation * result.covariance.block<3, 3>(3, 3) * rotation.transpose();
        result.fieldXStandardDeviationMeters = std::sqrt(std::max(0.0, fieldTranslationCovariance(0, 0)));
        result.fieldYStandardDeviationMeters = std::sqrt(std::max(0.0, fieldTranslationCovariance(1, 1)));
        result.headingStandardDeviationRadians = std::sqrt(std::max(0.0, result.covariance(2, 2)));

        result.variableCount = smoother->getLinearizationPoint().size();
        result.factorCount = smoother->getFactors().nrFactors();
    }

    bool LocalizerCore::isInitialized() const {
        return isCoreInitialized;
    }

    std::optional<gtsam::Pose3> LocalizerCore::getPoseAt(double timeSeconds) const {
        if (!isCoreInitialized || !odometryChain.covers(timeSeconds))
            return std::nullopt;

        const int64_t keyIndex = std::min(getKeyIndexAtOrBefore(timeSeconds), lastKeyIndex);
        if (keyIndex < firstKeyIndex || !(newValues.exists(getPoseKey(keyIndex)) || smoother->getTimestamps().count(getPoseKey(keyIndex)) > 0))
            return std::nullopt;

        return getPoseKeyEstimate(keyIndex) * scaleMotion(odometryChain.getMotion(getKeyTimeSeconds(keyIndex), timeSeconds));
    }

    double LocalizerCore::getLatestTimeSeconds() const {
        return odometryChain.isEmpty() ? 0 : odometryChain.getLatestTimeSeconds();
    }

    double LocalizerCore::getCurrentTimeSeconds() const {
        return std::max(getLatestTimeSeconds(), latestCycleTimeSeconds);
    }

    Health LocalizerCore::getHealth() const {
        if (!isCoreInitialized)
            return Health::LOST;

        const double secondsSinceLastAcceptedFrame = getSecondsSinceLastAcceptedFrame();
        if (secondsSinceLastAcceptedFrame < config.degradedAfterSeconds)
            return Health::OK;
        if (secondsSinceLastAcceptedFrame < config.lostAfterSeconds)
            return Health::DEGRADED;
        return Health::LOST;
    }

    const OdometryChain &LocalizerCore::getOdometryChain() const {
        return odometryChain;
    }

    std::optional<gtsam::Matrix6> LocalizerCore::getLatestPoseCovariance() const {
        if (!isCoreInitialized)
            return std::nullopt;
        return getPoseCovarianceAt(odometryChain.getLatestTimeSeconds());
    }

    /**
     * The cached covariance stands for the newest key's: the frames accepted since it was calculated keep the uncertainty from growing,
     * so only the odometry after the newest key adds to it. Once a step too uncertain for that has made it stale, it is propagated from
     * its own time, through that step, until it is recalculated.
     */
    gtsam::Matrix6 LocalizerCore::getPoseCovarianceAt(double timeSeconds) const {
        const gtsam::Matrix6 &baseCovariance = hasKeyCovariance ? keyCovariance : initialCovariance;
        const double referenceTimeSeconds = hasKeyCovariance ? keyCovarianceTimeSeconds : getKeyTimeSeconds(firstKeyIndex);
        const auto canPropagateFrom = [&](double fromTimeSeconds) {
            return timeSeconds > fromTimeSeconds && odometryChain.covers(fromTimeSeconds) && odometryChain.covers(timeSeconds);
        };
        // A stale covariance whose own time the odometry history no longer covers is propagated from the newest key, like a fresh one.
        const double fromTimeSeconds = isKeyCovarianceStale && canPropagateFrom(referenceTimeSeconds) ? referenceTimeSeconds
                                                                                                     : getKeyTimeSeconds(lastKeyIndex);
        if (!canPropagateFrom(fromTimeSeconds))
            return baseCovariance;
        const gtsam::Matrix6 adjoint = scaleMotion(odometryChain.getMotion(fromTimeSeconds, timeSeconds)).inverse().AdjointMap();
        return gtsam::Matrix6(adjoint * baseCovariance * adjoint.transpose() + odometryChain.getMotionCovariance(fromTimeSeconds, timeSeconds));
    }

    void LocalizerCore::updateCameraMaximumNormalizedRadii() {
        // Fixed intrinsics never change, so their camera keeps the radius it got when the core was built.
        for (const auto &[cameraID, cameraConfig] : config.cameras) {
            if (cameraConfig.intrinsicsMode == EstimationMode::ESTIMATED)
                cameraMaximumNormalizedRadii[cameraID] = CameraModel::calculateMaximumNormalizedRadius(quantities.getIntrinsics(cameraID));
        }
    }

    std::optional<double> LocalizerCore::calculateReprojectionErrorPixels(const TagFrame &frame, const gtsam::Pose3 &fieldToRobot) const {
        if (config.cameras.count(frame.cameraID) == 0)
            return std::nullopt;
        const gtsam::Pose3 robotToCamera = frame.robotToCamera.value_or(quantities.getMount(frame.cameraID));
        const CameraModel::Intrinsics intrinsics = quantities.getIntrinsics(frame.cameraID);

        ReprojectionFactor::Measurement measurement;
        measurement.maximumNormalizedRadius = cameraMaximumNormalizedRadii.at(frame.cameraID);
        double squaredErrorSum = 0;
        int pixelValueCount = 0;
        for (const TagObservation &tag : frame.tags) {
            const auto cornersEntry = tagCornersInTagFrame.find(tag.tagID);
            if (cornersEntry == tagCornersInTagFrame.end())
                continue;
            for (int corner = 0; corner < 4; corner++) {
                measurement.cornerInTagFrame = cornersEntry->second[corner];
                const std::optional<Eigen::Vector2d> predictedPixel = ReprojectionFactor::predictPixel(
                        fieldToRobot, measurement, quantities.getTagPose(tag.tagID), robotToCamera, intrinsics, 0);
                if (!predictedPixel.has_value())
                    return std::nullopt;
                squaredErrorSum += (predictedPixel.value() - Eigen::Vector2d(tag.cornersPixels[corner * 2], tag.cornersPixels[corner * 2 + 1])).squaredNorm();
                pixelValueCount += 2;
            }
        }
        if (pixelValueCount == 0)
            return std::nullopt;
        return std::sqrt(squaredErrorSum / pixelValueCount);
    }

    std::optional<double> LocalizerCore::calculateMeanTagDistanceMeters(const TagFrame &frame, const gtsam::Pose3 &fieldToRobot) const {
        if (config.cameras.count(frame.cameraID) == 0)
            return std::nullopt;
        const gtsam::Point3 cameraPosition = (fieldToRobot * frame.robotToCamera.value_or(quantities.getMount(frame.cameraID))).translation();

        double distanceSumMeters = 0;
        int tagCount = 0;
        for (const TagObservation &tag : frame.tags) {
            if (config.tags.count(tag.tagID) == 0)
                continue;
            distanceSumMeters += (quantities.getTagPose(tag.tagID).translation() - cameraPosition).norm();
            tagCount++;
        }
        if (tagCount == 0)
            return std::nullopt;
        return distanceSumMeters / tagCount;
    }

    void LocalizerCore::tryInitializeFromPendingReset() {
        if (!pendingReset.has_value() || odometryChain.isEmpty())
            return;

        PoseReset reset = pendingReset.value();
        reset.timeSeconds = std::max(reset.timeSeconds, odometryChain.getStartTimeSeconds());
        // A reset stamped now is usually a little ahead of the newest odometry sample, so it waits until the odometry reaches it.
        if (!odometryChain.covers(reset.timeSeconds) || !odometryChain.covers(getKeyTimeSeconds(getFirstKeyIndex(reset.timeSeconds))))
            return;

        initialize(reset);
        pendingReset.reset();
    }

    /**
     * Starts a new graph: a fresh smoother with a prior at the first grid pose after the reset's time.
     * A reset is a known pose, such as the start of autonomous, so it throws away all earlier robot history. What was learned
     * about the tags, cameras and odometry scale is kept: it carries over into the new smoother as one joint prior.
     */
    void LocalizerCore::initialize(const PoseReset &reset) {
        initialize(reset.timeSeconds, reset.fieldToRobot, OdometryChain::toCovariance(reset.standardDeviations));
    }

    void LocalizerCore::initialize(double timeSeconds, const gtsam::Pose3 &fieldToRobot, const gtsam::Matrix6 &covariance) {
        if (smoother != nullptr && quantities.hasVariables())
            quantities.startFrom(createCarryOver());
        // Relinearization is checked every relinearizeSkip updates. With batched updates, the skip shrinks to keep the same rate in time.
        const int configuredSkip = config.relinearizeSkip;
        const int relinearizeSkip = quantities.hasVariables() ? std::max(1, static_cast<int>(std::lround(
                configuredSkip * keyPeriodSeconds / std::max(keyPeriodSeconds, config.estimationUpdateIntervalSeconds)))) : configuredSkip;
        const gtsam::ISAM2Params smootherParameters = createSmootherParameters(relinearizeSkip);
        smoother = smootherFactory ? smootherFactory(config.smootherLagSeconds, smootherParameters)
                                   : std::make_unique<OrderedFixedLagSmoother>(config.smootherLagSeconds, smootherParameters);
        hasUpdatedSmoother = false;
        newFactors = gtsam::NonlinearFactorGraph();
        newValues.clear();
        newTimestamps.clear();

        firstKeyIndex = getFirstKeyIndex(timeSeconds);
        lastKeyIndex = firstKeyIndex;
        const double keyTimeSeconds = getKeyTimeSeconds(firstKeyIndex);
        const gtsam::Pose3 keyPose = fieldToRobot * scaleMotion(odometryChain.getMotion(timeSeconds, keyTimeSeconds));
        initialCovariance = covariance;

        newFactors.addPrior(getPoseKey(firstKeyIndex), keyPose, gtsam::noiseModel::Gaussian::Covariance(initialCovariance));
        newFactors.emplace_shared<PlanarFactor>(getPoseKey(firstKeyIndex), planarNoise);
        newValues.insert(getPoseKey(firstKeyIndex), keyPose);
        newTimestamps[getPoseKey(firstKeyIndex)] = keyTimeSeconds;
        quantities.addTo(newFactors, newValues, newTimestamps, keyTimeSeconds);

        lastKeyEstimate = keyPose;
        hasKeyCovariance = false;
        isKeyCovarianceStale = false;
        lastAcceptedFrameTimeSeconds = timeSeconds;
        isCoreInitialized = true;
    }

    /**
     * Takes over the robot's state from a graph this one replaces, as when the map is frozen: the odometry history, the frames waiting for
     * it, a pending reset, and the pose and its covariance at the newest grid pose, from which this graph starts. Frames captured before
     * that pose are too old for this graph.
     */
    void LocalizerCore::continueFrom(const LocalizerCore &previous) {
        odometryChain = previous.odometryChain;
        latestCycleTimeSeconds = previous.latestCycleTimeSeconds;
        pendingReset = previous.pendingReset;
        if (previous.isCoreInitialized) {
            const double lastKeyTimeSeconds = previous.getKeyTimeSeconds(previous.lastKeyIndex);
            initialize(lastKeyTimeSeconds, previous.lastKeyEstimate, previous.getPoseCovarianceAt(lastKeyTimeSeconds));
            lastAcceptedFrameTimeSeconds = previous.lastAcceptedFrameTimeSeconds;
            updateSmoother();
        }
        framesWaitingForOdometry = previous.framesWaitingForOdometry;
    }

    void LocalizerCore::solvePending() {
        updateSmoother();
    }

    std::optional<MapState> LocalizerCore::refineMap(int maximumIterations, RefineSummary *summary) {
        if (!isCoreInitialized || !quantities.hasVariables())
            return std::nullopt;
        updateSmoother();
        const gtsam::NonlinearFactorGraph graph = withLinearizationPoints(smoother->getFactors(), smoother->getLinearizationPoint());
        gtsam::LevenbergMarquardtParams parameters;
        parameters.maxIterations = maximumIterations;
        // QR for the same reason as the smoother: a very uncertain reset chained by very precise odometry.
        parameters.linearSolverType = gtsam::NonlinearOptimizerParams::MULTIFRONTAL_QR;
        gtsam::LevenbergMarquardtOptimizer optimizer(graph, smoother->calculateEstimate(), parameters);
        const gtsam::Values solution = optimizer.optimize();
        if (summary != nullptr) {
            summary->iterations = static_cast<int>(optimizer.iterations());
            // The optimizer also stops early when no step lowers the error, with its damping at the limit.
            summary->isConverged = optimizer.iterations() < static_cast<size_t>(maximumIterations) &&
                                   optimizer.lambda() < parameters.lambdaUpperBound;
        }
        const gtsam::Marginals marginals(graph, solution, gtsam::Marginals::QR);
        return quantities.createMapState(solution, marginals.jointMarginalCovariance(quantities.getKeys()), getCurrentTimeSeconds());
    }

    gtsam::NonlinearFactorGraph LocalizerCore::withLinearizationPoints(const gtsam::NonlinearFactorGraph &factors,
                                                                       const gtsam::Values &linearizationPoint) {
        gtsam::NonlinearFactorGraph graph;
        for (const gtsam::NonlinearFactor::shared_ptr &factor : factors) {
            if (factor == nullptr)
                continue;
            const auto linear = std::dynamic_pointer_cast<gtsam::LinearContainerFactor>(factor);
            if (linear != nullptr && !linear->hasLinearizationPoint())
                graph.emplace_shared<gtsam::LinearContainerFactor>(linear->factor(), linearizationPoint);
            else
                graph.push_back(factor);
        }
        return graph;
    }

    gtsam::Pose3 LocalizerCore::getMotion(double fromTimeSeconds, double toTimeSeconds) const {
        return scaleMotion(odometryChain.getMotion(fromTimeSeconds, toTimeSeconds));
    }

    void LocalizerCore::addPosesUpToLatestOdometry() {
        const double latestTimeSeconds = odometryChain.getLatestTimeSeconds();

        while (getKeyTimeSeconds(lastKeyIndex + 1) <= latestTimeSeconds) {
            const int64_t keyIndex = lastKeyIndex + 1;
            const double previousKeyTimeSeconds = getKeyTimeSeconds(lastKeyIndex);
            const double keyTimeSeconds = getKeyTimeSeconds(keyIndex);
            const gtsam::Pose3 motion = odometryChain.getMotion(previousKeyTimeSeconds, keyTimeSeconds);
            const gtsam::Matrix6 motionCovariance = odometryChain.getMotionCovariance(previousKeyTimeSeconds, keyTimeSeconds);
            if (std::max(motionCovariance(X_TANGENT_INDEX, X_TANGENT_INDEX), motionCovariance(Y_TANGENT_INDEX, Y_TANGENT_INDEX)) >
                std::pow(STALE_COVARIANCE_STEP_STANDARD_DEVIATION_METERS, 2) ||
                motionCovariance(YAW_TANGENT_INDEX, YAW_TANGENT_INDEX) > std::pow(STALE_COVARIANCE_STEP_STANDARD_DEVIATION_RADIANS, 2))
                isKeyCovarianceStale = true;
            const gtsam::SharedNoiseModel motionNoise = gtsam::noiseModel::Gaussian::Covariance(motionCovariance);

            const std::optional<gtsam::Key> odometryScaleKey = quantities.getOdometryScaleKey();
            if (odometryScaleKey.has_value())
                newFactors.emplace_shared<ScaledOdometryFactor>(getPoseKey(lastKeyIndex), getPoseKey(keyIndex), odometryScaleKey.value(), motion, motionNoise);
            else
                newFactors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(getPoseKey(lastKeyIndex), getPoseKey(keyIndex), scaleMotion(motion), motionNoise);
            newFactors.emplace_shared<PlanarFactor>(getPoseKey(keyIndex), planarNoise);

            lastKeyEstimate = lastKeyEstimate * scaleMotion(motion);
            newValues.insert(getPoseKey(keyIndex), lastKeyEstimate);
            newTimestamps[getPoseKey(keyIndex)] = keyTimeSeconds;
            lastKeyIndex = keyIndex;
        }
    }

    /**
     * The gate compares the frame's corners with where the current estimate predicts them, taking into account both the pixel noise and
     * the pose's own uncertainty: S = H P H^T + sigma^2 I, where H is the derivative of the pixels by the pose and P is the pose covariance.
     * The frame is rejected when r^T S^-1 r is above the chi-square quantile for its number of pixel values, so a pose that is uncertain,
     * right after a reset, still accepts frames that a confident pose would reject.
     */
    std::optional<FrameReport> LocalizerCore::handleFrame(const TagFrame &frame) {
        FrameReport report;
        report.cameraID = frame.cameraID;
        report.captureTimeSeconds = frame.captureTimeSeconds;

        const auto cameraEntry = config.cameras.find(frame.cameraID);
        if (cameraEntry == config.cameras.end()) {
            report.decision = FrameDecision::REJECTED_UNKNOWN_CAMERA;
            return report;
        }
        const CameraConfig &camera = cameraEntry->second;

        std::vector<const TagObservation *> knownTags;
        for (const TagObservation &tag : frame.tags) {
            if (tagCornersInTagFrame.count(tag.tagID) == 0)
                continue;
            knownTags.push_back(&tag);
            report.tagIDs.push_back(tag.tagID);
        }
        if (knownTags.empty()) {
            report.decision = FrameDecision::REJECTED_NO_KNOWN_TAGS;
            return report;
        }
        if (!isCoreInitialized) {
            report.decision = FrameDecision::REJECTED_NOT_INITIALIZED;
            return report;
        }

        const double captureTimeSeconds = frame.captureTimeSeconds;
        if (captureTimeSeconds > odometryChain.getLatestTimeSeconds()) {
            if (captureTimeSeconds - odometryChain.getLatestTimeSeconds() <= config.maximumFrameWaitSeconds) {
                framesWaitingForOdometry.push_back(frame);
                return std::nullopt;
            }
            report.decision = FrameDecision::REJECTED_TOO_NEW;
            return report;
        }

        const int64_t keyIndex = std::min(getKeyIndexAtOrBefore(captureTimeSeconds), lastKeyIndex);
        if (!isPoseKeyInWindow(keyIndex) || !odometryChain.covers(captureTimeSeconds)) {
            report.decision = FrameDecision::REJECTED_TOO_OLD;
            return report;
        }

        // A camera that reports its own pose per frame (one that moves) keeps it as a constant: there is no single mount to estimate.
        const gtsam::Pose3 keyPose = getPoseKeyEstimate(keyIndex);
        const gtsam::Pose3 robotToCamera = frame.robotToCamera.value_or(quantities.getMount(frame.cameraID));
        const CameraModel::Intrinsics intrinsics = quantities.getIntrinsics(frame.cameraID);
        const double timeOffsetSeconds = quantities.getTimeOffsetSeconds(frame.cameraID);
        const FactorSlot<gtsam::Pose3> mountSlot = frame.robotToCamera.has_value() ? FactorSlot<gtsam::Pose3>::constant(robotToCamera)
                                                                                   : quantities.getMountSlot(frame.cameraID);
        const FactorSlot<CameraModel::Intrinsics> intrinsicsSlot = quantities.getIntrinsicsSlot(frame.cameraID);
        const FactorSlot<double> timeOffsetSlot = quantities.getTimeOffsetSlot(frame.cameraID);

        ReprojectionFactor::Measurement measurementTemplate;
        measurementTemplate.keyToCapture = scaleMotion(odometryChain.getMotion(getKeyTimeSeconds(keyIndex), captureTimeSeconds));
        const bool isMountVar = mountSlot.isVariable();
        const bool isIntrVar = intrinsicsSlot.isVariable();
        const bool isTimeVar = timeOffsetSlot.isVariable();
        const double captureTimeVariance = camera.captureTimeStandardDeviationSeconds * camera.captureTimeStandardDeviationSeconds;
        const bool hasCaptureTimeNoise = captureTimeVariance > 0;
        if (isTimeVar || timeOffsetSeconds != 0.0 || hasCaptureTimeNoise) {
            measurementTemplate.captureVelocity = odometryChain.getVelocity(captureTimeSeconds, CAPTURE_VELOCITY_HALF_WINDOW_SECONDS);
            measurementTemplate.captureVelocity.tail<3>() *= quantities.getOdometryScale();
        }
        measurementTemplate.maximumNormalizedRadius = cameraMaximumNormalizedRadii.at(frame.cameraID);

        bool hasVariableTag = false;
        if (config.tagEstimation.mode == EstimationMode::ESTIMATED) {
            for (const TagObservation *tag : knownTags) {
                if (quantities.getTagSlot(tag->tagID).isVariable()) {
                    hasVariableTag = true;
                    break;
                }
            }
        }

        // Hoist frame-level pose chain once for all tags and corners.
        const gtsam::Pose3 keyToCorrectedCapture = (timeOffsetSeconds == 0.0)
                                                   ? measurementTemplate.keyToCapture
                                                   : (measurementTemplate.keyToCapture *
                                                      gtsam::Pose3::Expmap(measurementTemplate.captureVelocity * timeOffsetSeconds));
        const gtsam::Pose3 keyToCam = keyToCorrectedCapture * robotToCamera;
        const gtsam::Matrix3 keyToCamRot = keyToCam.rotation().matrix();
        const gtsam::Matrix3 keyToCamRotT = keyToCamRot.transpose();
        const Eigen::Vector3d keyToCamTrans = keyToCam.translation();
        const gtsam::Pose3 fieldToCamera = keyPose * keyToCam;
        const CameraModel cameraModel(intrinsics);
        const double maxRadius = measurementTemplate.maximumNormalizedRadius;

        int pixelValueCount = static_cast<int>(knownTags.size()) * 8;
        std::array<double, 16> stackTagSqErrors{};
        std::vector<double> heapTagSqErrors;
        double *tagSqErrors = stackTagSqErrors.data();
        if (knownTags.size() > stackTagSqErrors.size()) {
            heapTagSqErrors.resize(knownTags.size(), 0.0);
            tagSqErrors = heapTagSqErrors.data();
        }

        // With nothing estimated in the frame, only the pose is uncertain, so the gate needs H^T H and H^T r alone, whatever the
        // number of tags (every frame of a fixed map). Otherwise it needs the rows themselves, for the other covariances.
        const bool isOnlyPoseUncertain = !hasVariableTag && !isMountVar && !isIntrVar && !isTimeVar;
        // The capture time's uncertainty adds a seventh column to H with its variance: u, the pixels' derivatives by the capture time
        // (the factor's u, before whitening).
        gtsam::Matrix6 HtH = gtsam::Matrix6::Zero();
        gtsam::Vector6 Htr = gtsam::Vector6::Zero();
        gtsam::Vector6 Htu = gtsam::Vector6::Zero();
        double utu = 0.0;
        double utr = 0.0;
        double totalSqError = 0.0;

        const bool needsPixelVelocity = isTimeVar || hasCaptureTimeNoise;
        const gtsam::Vector6 cameraVelocity = needsPixelVelocity
                                              ? gtsam::Vector6(robotToCamera.inverse().AdjointMap() * measurementTemplate.captureVelocity)
                                              : gtsam::Vector6::Zero();
        const int rowCount = isOnlyPoseUncertain ? 0 : pixelValueCount;
        Eigen::VectorXd residuals(rowCount);
        Eigen::MatrixXd residualsByPose(rowCount, 6);
        Eigen::MatrixXd residualsByTag(hasVariableTag ? rowCount : 0, 6);
        Eigen::MatrixXd residualsByMount(isMountVar ? rowCount : 0, 6);
        Eigen::MatrixXd residualsByIntrinsics(isIntrVar ? rowCount : 0, CameraModel::INTRINSICS_DIMENSION);
        Eigen::MatrixXd residualsByTime(needsPixelVelocity ? rowCount : 0, 1);

        int row = 0;
        size_t inViewCount = 0;
        for (size_t tagIndex = 0; tagIndex < knownTags.size(); tagIndex++) {
            const TagObservation *tag = knownTags[tagIndex];
            const gtsam::Pose3 fieldToTag = quantities.getTagPose(tag->tagID);
            const bool isThisTagVar = hasVariableTag && quantities.getTagSlot(tag->tagID).isVariable();
            const gtsam::Pose3 camToTag = fieldToCamera.between(fieldToTag);
            const gtsam::Matrix3 Rct = camToTag.rotation().matrix();
            const Eigen::Vector3d tct = camToTag.translation();
            const auto &cornersInTag = tagCornersInTagFrame.at(tag->tagID);

            std::array<Eigen::Vector3d, 4> pCams;
            std::array<Eigen::Vector3d, 4> opts;
            bool isTagInView = true;
            for (int c = 0; c < 4; c++) {
                pCams[c] = Rct * cornersInTag[c] + tct;
                opts[c] = Eigen::Vector3d(-pCams[c].y(), -pCams[c].z(), pCams[c].x());
                if (!CameraModel::canProject(opts[c], maxRadius)) {
                    isTagInView = false;
                    break;
                }
            }
            if (!isTagInView)
                continue;

            double tagSqErr = 0.0;
            for (int pair = 0; pair < 4; pair += 2) {
                Eigen::Vector2d pix0, pix1;
                CameraModel::PointJacobian jPt0, jPt1;
                CameraModel::IntrinsicsJacobian jIntr0, jIntr1;
                cameraModel.project2(opts[pair], opts[pair + 1], pix0, pix1, &jPt0, &jPt1,
                                     isIntrVar ? &jIntr0 : nullptr, isIntrVar ? &jIntr1 : nullptr);

                auto addCorner = [&](int cIdx, const Eigen::Vector3d &pCam, const Eigen::Vector2d &pred,
                                     const CameraModel::PointJacobian &jPt, const CameraModel::IntrinsicsJacobian *jIntr) {
                    const Eigen::Vector2d res(pred.x() - tag->cornersPixels[cIdx * 2],
                                              pred.y() - tag->cornersPixels[cIdx * 2 + 1]);
                    tagSqErr += res.squaredNorm();

                    const Eigen::Matrix<double, 2, 3> pixelByCam = ReprojectionFactor::multiplyByCameraToOpticalRotation(jPt);
                    const Eigen::Matrix<double, 2, 3> pixelByKey = pixelByCam * keyToCamRotT;
                    const Eigen::Vector3d pKey = keyToCamRot * pCam + keyToCamTrans;
                    const Eigen::Matrix<double, 2, 6> H = ReprojectionFactor::calculatePixelByObserverPose(pixelByKey, pKey);
                    const Eigen::Vector2d pixelByTime = needsPixelVelocity
                                                        ? ReprojectionFactor::calculatePixelByTimeOffset(pixelByCam, pCam, cameraVelocity.head<3>(),
                                                                                                         cameraVelocity.tail<3>())
                                                        : Eigen::Vector2d::Zero();
                    if (isOnlyPoseUncertain) {
                        HtH.noalias() += H.transpose() * H;
                        Htr.noalias() += H.transpose() * res;
                        if (hasCaptureTimeNoise) {
                            Htu.noalias() += H.transpose() * pixelByTime;
                            utu += pixelByTime.squaredNorm();
                            utr += pixelByTime.dot(res);
                        }
                        return;
                    }

                    residuals.segment<2>(row) = res;
                    residualsByPose.block<2, 6>(row, 0) = H;
                    if (isThisTagVar) {
                        const Eigen::Matrix<double, 2, 3> pixelByTag = pixelByCam * Rct;
                        residualsByTag.block<2, 6>(row, 0) = ReprojectionFactor::calculatePixelByObjectPose(pixelByTag, cornersInTag[cIdx]);
                    }
                    if (isMountVar)
                        residualsByMount.block<2, 6>(row, 0) = ReprojectionFactor::calculatePixelByObserverPose(pixelByCam, pCam);
                    if (isIntrVar)
                        residualsByIntrinsics.block<2, CameraModel::INTRINSICS_DIMENSION>(row, 0) = *jIntr;
                    if (needsPixelVelocity)
                        residualsByTime.block<2, 1>(row, 0) = pixelByTime;
                    row += 2;
                };
                addCorner(pair, pCams[pair], pix0, jPt0, isIntrVar ? &jIntr0 : nullptr);
                addCorner(pair + 1, pCams[pair + 1], pix1, jPt1, isIntrVar ? &jIntr1 : nullptr);
            }
            knownTags[inViewCount] = tag;
            tagSqErrors[inViewCount] = tagSqErr;
            totalSqError += tagSqErr;
            inViewCount++;
        }

        if (inViewCount == 0) {
            report.decision = FrameDecision::REJECTED_OUT_OF_VIEW;
            return report;
        }
        if (inViewCount < knownTags.size()) {
            knownTags.resize(inViewCount);
            report.tagIDs.clear();
            report.tagIDs.reserve(inViewCount);
            for (const TagObservation *tag : knownTags)
                report.tagIDs.push_back(tag->tagID);
            pixelValueCount = static_cast<int>(inViewCount) * 8;
            if (!isOnlyPoseUncertain) {
                residuals.conservativeResize(row);
                residualsByPose.conservativeResize(row, Eigen::NoChange);
                if (hasVariableTag)
                    residualsByTag.conservativeResize(row, Eigen::NoChange);
                if (isMountVar)
                    residualsByMount.conservativeResize(row, Eigen::NoChange);
                if (isIntrVar)
                    residualsByIntrinsics.conservativeResize(row, Eigen::NoChange);
                if (needsPixelVelocity)
                    residualsByTime.conservativeResize(row, Eigen::NoChange);
            }
        }

        gtsam::Matrix6 poseCovariance = gtsam::Matrix6::Zero();
        Eigen::Matrix<double, 7, 7> augmentedCovariance = Eigen::Matrix<double, 7, 7>::Zero();
        Eigen::MatrixXd innovationCovariance;
        Eigen::LDLT<Eigen::MatrixXd> innovationLdlt;
        if (isOnlyPoseUncertain) {
            poseCovariance = getGatePoseCovariance(getKeyTimeSeconds(keyIndex));
            if (hasCaptureTimeNoise) {
                augmentedCovariance.topLeftCorner<6, 6>() = poseCovariance;
                augmentedCovariance(6, 6) = captureTimeVariance;
                Eigen::Matrix<double, 7, 7> GtG;
                GtG << HtH, Htu, Htu.transpose(), utu;
                Eigen::Matrix<double, 7, 1> Gtr;
                Gtr << Htr, utr;
                report.chiSquare = ChiSquare::calculateWoodburyStatistic<7>(GtG, Gtr, totalSqError, augmentedCovariance,
                                                                            camera.pixelStandardDeviation);
            } else {
                report.chiSquare = ChiSquare::calculateWoodburyStatistic<6>(HtH, Htr, totalSqError, poseCovariance,
                                                                            camera.pixelStandardDeviation);
            }
        } else {
            innovationCovariance = calculateInnovationCovariance(
                    frame.cameraID, getKeyTimeSeconds(keyIndex), knownTags, residualsByPose, residualsByTag, hasVariableTag,
                    mountSlot, residualsByMount, intrinsicsSlot, residualsByIntrinsics, timeOffsetSlot, residualsByTime);
            innovationLdlt.compute(innovationCovariance);
            report.chiSquare = residuals.dot(innovationLdlt.solve(residuals));
        }
        report.rmsPixelError = std::sqrt(totalSqError / pixelValueCount);
        report.chiSquareThreshold = ChiSquare::calculateQuantile(config.frameGateProbability, pixelValueCount);
        if (!(report.chiSquare <= report.chiSquareThreshold)) {
            std::optional<ChiSquare::IsolatedTagSubset> isolated;
            if (knownTags.size() >= 2 && std::isfinite(report.chiSquare)) {
                if (isOnlyPoseUncertain) {
                    std::vector<ChiSquare::WoodburyTagStats<6>> stats6;
                    std::vector<ChiSquare::WoodburyTagStats<7>> stats7;
                    if (hasCaptureTimeNoise)
                        stats7.resize(knownTags.size());
                    else
                        stats6.resize(knownTags.size());
                    for (size_t tIdx = 0; tIdx < knownTags.size(); tIdx++) {
                        const TagObservation *tag = knownTags[tIdx];
                        const gtsam::Pose3 camToTag = fieldToCamera.between(quantities.getTagPose(tag->tagID));
                        const gtsam::Matrix3 Rct = camToTag.rotation().matrix();
                        const Eigen::Vector3d tct = camToTag.translation();
                        const auto &cornersInTag = tagCornersInTagFrame.at(tag->tagID);
                        if (hasCaptureTimeNoise)
                            stats7[tIdx].squaredError = tagSqErrors[tIdx];
                        else
                            stats6[tIdx].squaredError = tagSqErrors[tIdx];
                        for (int pair = 0; pair < 4; pair += 2) {
                            const Eigen::Vector3d pCam0 = Rct * cornersInTag[pair] + tct;
                            const Eigen::Vector3d pCam1 = Rct * cornersInTag[pair + 1] + tct;
                            const Eigen::Vector3d opt0(-pCam0.y(), -pCam0.z(), pCam0.x());
                            const Eigen::Vector3d opt1(-pCam1.y(), -pCam1.z(), pCam1.x());
                            Eigen::Vector2d pix0, pix1;
                            CameraModel::PointJacobian jPt0, jPt1;
                            cameraModel.project2(opt0, opt1, pix0, pix1, &jPt0, &jPt1, nullptr, nullptr);
                            for (int k = 0; k < 2; k++) {
                                const int cIdx = pair + k;
                                const Eigen::Vector3d &pCam = k == 0 ? pCam0 : pCam1;
                                const Eigen::Vector2d &pred = k == 0 ? pix0 : pix1;
                                const CameraModel::PointJacobian &jPt = k == 0 ? jPt0 : jPt1;
                                const Eigen::Vector2d res(pred.x() - tag->cornersPixels[cIdx * 2],
                                                          pred.y() - tag->cornersPixels[cIdx * 2 + 1]);
                                const Eigen::Matrix<double, 2, 3> pixelByCam = ReprojectionFactor::multiplyByCameraToOpticalRotation(jPt);
                                const Eigen::Matrix<double, 2, 3> pixelByKey = pixelByCam * keyToCamRotT;
                                const Eigen::Vector3d pKey = keyToCamRot * pCam + keyToCamTrans;
                                const Eigen::Matrix<double, 2, 6> H = ReprojectionFactor::calculatePixelByObserverPose(pixelByKey, pKey);
                                if (hasCaptureTimeNoise) {
                                    const Eigen::Vector2d pixelByTime = ReprojectionFactor::calculatePixelByTimeOffset(
                                            pixelByCam, pCam, cameraVelocity.head<3>(), cameraVelocity.tail<3>());
                                    Eigen::Matrix<double, 2, 7> G;
                                    G.leftCols<6>() = H;
                                    G.col(6) = pixelByTime;
                                    stats7[tIdx].GtG.noalias() += G.transpose() * G;
                                    stats7[tIdx].Gtr.noalias() += G.transpose() * res;
                                } else {
                                    stats6[tIdx].GtG.noalias() += H.transpose() * H;
                                    stats6[tIdx].Gtr.noalias() += H.transpose() * res;
                                }
                            }
                        }
                    }
                    if (hasCaptureTimeNoise) {
                        isolated = ChiSquare::isolateWoodburyInliers<7>(stats7, augmentedCovariance, camera.pixelStandardDeviation,
                                                                        config.frameGateProbability, report.chiSquare);
                    } else {
                        isolated = ChiSquare::isolateWoodburyInliers<6>(stats6, poseCovariance, camera.pixelStandardDeviation,
                                                                        config.frameGateProbability, report.chiSquare);
                    }
                } else {
                    isolated = ChiSquare::isolateDenseInliers(innovationCovariance, residuals, tagSqErrors, knownTags.size(),
                                                              config.frameGateProbability, report.chiSquare, innovationLdlt);
                }
            }
            if (!isolated.has_value()) {
                report.decision = FrameDecision::REJECTED_CHI_SQUARE;
                return report;
            }
            const std::vector<size_t> &keptIndices = isolated->keptIndices;
            report.tagIDs.clear();
            report.tagIDs.reserve(keptIndices.size());
            for (size_t i = 0; i < keptIndices.size(); i++) {
                const size_t src = keptIndices[i];
                knownTags[i] = knownTags[src];
                tagSqErrors[i] = tagSqErrors[src];
                report.tagIDs.push_back(knownTags[i]->tagID);
            }
            knownTags.resize(keptIndices.size());
            report.chiSquare = isolated->chiSquare;
            report.chiSquareThreshold = isolated->chiSquareThreshold;
            report.rmsPixelError = std::sqrt(isolated->totalSquaredError / static_cast<double>(keptIndices.size() * 8));
        }

        const BatchedReprojectionFactor::Noise noise{camera.pixelStandardDeviation, config.huberThreshold,
                                                     camera.captureTimeStandardDeviationSeconds};
        std::vector<BatchedReprojectionFactor::Corner> fixedTagCorners;
        if (!hasVariableTag)
            fixedTagCorners.reserve(knownTags.size() * 4);

        for (const TagObservation *tag : knownTags) {
            const FactorSlot<gtsam::Pose3> tagSlot = quantities.getTagSlot(tag->tagID);
            const auto &cornersInTag = tagCornersInTagFrame.at(tag->tagID);
            if (tagSlot.isVariable()) {
                std::vector<BatchedReprojectionFactor::Corner> tagCorners;
                tagCorners.reserve(4);
                for (int corner = 0; corner < 4; corner++) {
                    tagCorners.push_back({cornersInTag[corner], Eigen::Vector2d(tag->cornersPixels[corner * 2], tag->cornersPixels[corner * 2 + 1])});
                }
                newFactors.emplace_shared<BatchedReprojectionFactor>(
                        getPoseKey(keyIndex), measurementTemplate.keyToCapture, measurementTemplate.captureVelocity,
                        measurementTemplate.maximumNormalizedRadius, noise, tagSlot, mountSlot, intrinsicsSlot, timeOffsetSlot,
                        std::move(tagCorners));
            } else {
                const gtsam::Pose3 &fieldToTag = tagSlot.constantValue;
                for (int corner = 0; corner < 4; corner++) {
                    fixedTagCorners.push_back({
                            fieldToTag.transformFrom(cornersInTag[corner]),
                            Eigen::Vector2d(tag->cornersPixels[corner * 2], tag->cornersPixels[corner * 2 + 1])});
                }
            }
        }
        if (!fixedTagCorners.empty()) {
            newFactors.emplace_shared<BatchedReprojectionFactor>(
                    getPoseKey(keyIndex), measurementTemplate.keyToCapture, measurementTemplate.captureVelocity,
                    measurementTemplate.maximumNormalizedRadius, noise, FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()), mountSlot,
                    intrinsicsSlot, timeOffsetSlot,
                    std::move(fixedTagCorners));
        }

        // The tags' statistics describe the frame at the capture time the camera reported, so they use the camera's pose at that time,
        // without the time offset's correction.
        const gtsam::Pose3 observationCameraPose = (timeOffsetSeconds == 0.0)
                                                   ? fieldToCamera
                                                   : (keyPose * measurementTemplate.keyToCapture * robotToCamera);
        recordTagObservations(knownTags, tagSqErrors, observationCameraPose, captureTimeSeconds);
        lastAcceptedFrameTimeSeconds = std::max(lastAcceptedFrameTimeSeconds, captureTimeSeconds);
        report.decision = FrameDecision::ACCEPTED;
        return report;
    }

    /**
     * The predicted corners are uncertain through every uncertain input: the robot pose, each estimated tag, mount, intrinsics and time
     * offset, and the frame's capture time. Each adds H P H^T with its own covariance (their correlations are left out). A tag that is
     * still uncertain, such as a badly placed one being learned, so widens the gate for its own frames, which narrows again as it is
     * learned.
     */
    Eigen::MatrixXd LocalizerCore::calculateInnovationCovariance(int cameraID, double keyTimeSeconds, const std::vector<const TagObservation *> &tags,
                                                                 const Eigen::MatrixXd &residualsByPose, const Eigen::MatrixXd &residualsByTag,
                                                                 bool hasVariableTag,
                                                                 const FactorSlot<gtsam::Pose3> &mountSlot, const Eigen::MatrixXd &residualsByMount,
                                                                 const FactorSlot<CameraModel::Intrinsics> &intrinsicsSlot,
                                                                 const Eigen::MatrixXd &residualsByIntrinsics, const FactorSlot<double> &timeOffsetSlot,
                                                                 const Eigen::MatrixXd &residualsByTime) const {
        const CameraConfig &camera = config.cameras.at(cameraID);
        const double pixelStandardDeviation = camera.pixelStandardDeviation;
        Eigen::MatrixXd innovationCovariance(residualsByPose.rows(), residualsByPose.rows());
        innovationCovariance.noalias() = (residualsByPose * getGatePoseCovariance(keyTimeSeconds)) * residualsByPose.transpose();
        innovationCovariance.diagonal().array() += pixelStandardDeviation * pixelStandardDeviation;
        if (hasVariableTag) {
            for (size_t tagIndex = 0; tagIndex < tags.size(); tagIndex++) {
                const FactorSlot<gtsam::Pose3> tagSlot = quantities.getTagSlot(tags[tagIndex]->tagID);
                if (!tagSlot.isVariable())
                    continue;
                const Eigen::Index firstRow = static_cast<Eigen::Index>(tagIndex) * 8;
                const auto tagRows = residualsByTag.middleRows(firstRow, 8);
                innovationCovariance.block<8, 8>(firstRow, firstRow).noalias() +=
                        (tagRows * quantities.getCovariance(tagSlot.key.value())) * tagRows.transpose();
            }
        }
        if (mountSlot.isVariable())
            innovationCovariance.noalias() += (residualsByMount * quantities.getCovariance(mountSlot.key.value())) *
                                              residualsByMount.transpose();
        if (intrinsicsSlot.isVariable())
            innovationCovariance.noalias() += (residualsByIntrinsics * quantities.getCovariance(intrinsicsSlot.key.value())) *
                                              residualsByIntrinsics.transpose();
        if (timeOffsetSlot.isVariable())
            innovationCovariance.noalias() += (residualsByTime * quantities.getCovariance(timeOffsetSlot.key.value())) *
                                              residualsByTime.transpose();
        const double captureTimeVariance = camera.captureTimeStandardDeviationSeconds * camera.captureTimeStandardDeviationSeconds;
        if (captureTimeVariance > 0)
            innovationCovariance.noalias() += captureTimeVariance * (residualsByTime * residualsByTime.transpose());
        return innovationCovariance;
    }

    gtsam::Matrix6 LocalizerCore::getGatePoseCovariance(double keyTimeSeconds) const {
        return isKeyCovarianceStale ? getPoseCovarianceAt(keyTimeSeconds) : (hasKeyCovariance ? keyCovariance : initialCovariance);
    }

    void LocalizerCore::recordTagObservations(const std::vector<const TagObservation *> &tags, const double *tagSquaredErrors,
                                              const gtsam::Pose3 &fieldToCamera, double timeSeconds) {
        for (size_t tagIndex = 0; tagIndex < tags.size(); tagIndex++) {
            const gtsam::Pose3 fieldToTag = quantities.getTagPose(tags[tagIndex]->tagID);
            const gtsam::Point3 tagToCamera = fieldToCamera.translation() - fieldToTag.translation();
            const double distanceMeters = tagToCamera.norm();
            const gtsam::Point3 faceNormal = fieldToTag.rotation().rotate(gtsam::Point3(1, 0, 0));
            const double viewAngleRadians = std::acos(std::clamp(faceNormal.dot(tagToCamera) / std::max(distanceMeters, 1e-9), -1.0, 1.0));
            quantities.recordTagObservation(tags[tagIndex]->tagID, timeSeconds, distanceMeters, viewAngleRadians,
                                            tagSquaredErrors[tagIndex], 8);
        }
    }

    void LocalizerCore::updateSmoother() {
        if (smoother == nullptr || (newFactors.empty() && newValues.empty()))
            return;

        // The estimated quantities need no timestamps here: the smoother keeps every key that is not a pose.
        smoother->update(newFactors, newValues, newTimestamps);
        newFactors = gtsam::NonlinearFactorGraph();
        newValues.clear();
        newTimestamps.clear();

        quantities.readEstimates(smoother->getISAM2());
        updateCameraMaximumNormalizedRadii();
        hasUpdatedSmoother = true;
        lastSmootherUpdateKeyTimeSeconds = getKeyTimeSeconds(lastKeyIndex);
        lastKeyEstimate = smoother->calculateEstimate<gtsam::Pose3>(getPoseKey(lastKeyIndex));
        const double keyTimeSeconds = getKeyTimeSeconds(lastKeyIndex);
        if (!hasKeyCovariance || isKeyCovarianceStale || keyTimeSeconds - keyCovarianceTimeSeconds >= config.covarianceIntervalSeconds) {
            keyCovariance = BayesTreeCovariance::calculateMarginalCovariance(smoother->getISAM2(), getPoseKey(lastKeyIndex));
            keyCovarianceTimeSeconds = keyTimeSeconds;
            hasKeyCovariance = true;
            isKeyCovarianceStale = false;
        }
    }

    gtsam::Pose3 LocalizerCore::getPoseKeyEstimate(int64_t keyIndex) const {
        if (newValues.exists(getPoseKey(keyIndex)))
            return newValues.at<gtsam::Pose3>(getPoseKey(keyIndex));
        if (keyIndex == lastKeyIndex)
            return lastKeyEstimate;
        return smoother->calculateEstimate<gtsam::Pose3>(getPoseKey(keyIndex));
    }

    bool LocalizerCore::isPoseKeyInWindow(int64_t keyIndex) const {
        if (keyIndex < firstKeyIndex || keyIndex > lastKeyIndex)
            return false;
        if (getKeyTimeSeconds(keyIndex) < getKeyTimeSeconds(lastKeyIndex) - config.smootherLagSeconds + WINDOW_MARGIN_KEYS * keyPeriodSeconds)
            return false;
        return newValues.exists(getPoseKey(keyIndex)) || smoother->getTimestamps().count(getPoseKey(keyIndex)) > 0;
    }

    double LocalizerCore::getKeyTimeSeconds(int64_t keyIndex) const {
        return static_cast<double>(keyIndex) * keyPeriodSeconds;
    }

    /**
     * The first pose key of a graph is the one at or before the reset, so a reset at any time the odometry covers starts the graph at once.
     * Only when that key is before the odometry's start is the next one used.
     */
    int64_t LocalizerCore::getFirstKeyIndex(double resetTimeSeconds) const {
        const int64_t keyIndex = getKeyIndexAtOrBefore(resetTimeSeconds);
        return odometryChain.covers(getKeyTimeSeconds(keyIndex)) ? keyIndex : keyIndex + 1;
    }

    /**
     * With fixed quantities the smoother is updated every cycle. With estimated ones, at most once per update interval, plus the first
     * update after a reset.
     */
    bool LocalizerCore::isSmootherUpdateDue() const {
        if (!quantities.hasVariables() || !hasUpdatedSmoother)
            return true;
        const double keyTimeSeconds = getKeyTimeSeconds(lastKeyIndex);
        return keyTimeSeconds - lastSmootherUpdateKeyTimeSeconds >= config.estimationUpdateIntervalSeconds - GRID_ROUNDING_TOLERANCE ||
               keyTimeSeconds < lastSmootherUpdateKeyTimeSeconds;
    }

    gtsam::Pose3 LocalizerCore::scaleMotion(const gtsam::Pose3 &motion) const {
        const double odometryScale = quantities.getOdometryScale();
        return odometryScale == 1.0 ? motion : gtsam::Pose3(motion.rotation(), odometryScale * motion.translation());
    }

    int64_t LocalizerCore::getKeyIndexAtOrBefore(double timeSeconds) const {
        return static_cast<int64_t>(std::floor(timeSeconds / keyPeriodSeconds + GRID_ROUNDING_TOLERANCE));
    }

    double LocalizerCore::getSecondsSinceLastAcceptedFrame() const {
        if (!isCoreInitialized)
            return 0;
        return std::max(0.0, getCurrentTimeSeconds() - lastAcceptedFrameTimeSeconds);
    }
}
