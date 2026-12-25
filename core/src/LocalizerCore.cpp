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

        gtsam::Key getPoseKey(int64_t keyIndex) {
            return gtsam::symbol_shorthand::X(static_cast<std::uint64_t>(keyIndex));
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

        // Multiply 2x3 optical-frame Jacobian by cameraToOptical = [0 -1 0; 0 0 -1; 1 0 0].
        inline Eigen::Matrix<double, 2, 3> multiplyByCameraToOpticalRotation(const CameraModel::PointJacobian &pixelByOptical) {
            Eigen::Matrix<double, 2, 3> out;
            out.col(0) = pixelByOptical.col(2);
            out.col(1) = -pixelByOptical.col(0);
            out.col(2) = -pixelByOptical.col(1);
            return out;
        }

        // Compute J * [p]_x where [p]_x = [0, -pz, py; pz, 0, -px; -py, px, 0].
        inline Eigen::Matrix<double, 2, 3> multiplyBySkew(const Eigen::Matrix<double, 2, 3> &J, const Eigen::Vector3d &p) {
            Eigen::Matrix<double, 2, 3> out;
            out.col(0) = J.col(1) * p.z() - J.col(2) * p.y();
            out.col(1) = J.col(2) * p.x() - J.col(0) * p.z();
            out.col(2) = J.col(0) * p.y() - J.col(1) * p.x();
            return out;
        }

        gtsam::ISAM2Params createSmootherParameters(int relinearizeSkip, bool hasEstimatedIntrinsics) {
            gtsam::ISAM2Params parameters;
            parameters.relinearizeSkip = relinearizeSkip;
            if (hasEstimatedIntrinsics) {
                // Camera intrinsics mix pixel-scale entries (fx, fy, cx, cy ~ 500-1000 px, linear in the projection model)
                // with small dimensionless distortion coefficients; using a scalar 0.1 threshold triggers frequent full-graph
                // relinearization on sub-pixel focal/principal-point updates.
                gtsam::ISAM2ThresholdMap thresholds;
                thresholds['x'] = gtsam::Vector6::Constant(0.1);
                thresholds['t'] = gtsam::Vector6::Constant(0.1);
                thresholds['c'] = gtsam::Vector6::Constant(0.1);
                thresholds['d'] = gtsam::Vector1::Constant(0.1);
                thresholds['s'] = gtsam::Vector1::Constant(0.1);
                CameraModel::Intrinsics kThresh;
                kThresh << 2.0, 2.0, 2.0, 2.0, 0.05, 0.05, 0.01, 0.01, 0.05, 0.05, 0.05, 0.05;
                thresholds['k'] = kThresh;
                parameters.relinearizeThreshold = thresholds;
            }
            // Reuses the slots of removed factors, so the factor list does not grow during a long run.
            parameters.findUnusedFactorSlots = true;
            // QR instead of Cholesky: GTSAM's Cholesky rejects a pivot far below its diagonal entry, which a very uncertain reset chained
            // by very precise odometry produces, and then throws "indeterminate linear system" although the system is well posed.
            // QR does not square the problem and costs about 4% more here.
            parameters.factorization = gtsam::ISAM2Params::QR;
            return parameters;
        }
    }

    LocalizerCore::LocalizerCore(const LocalizerConfig &config, std::optional<EstimatedQuantities::CarryOver> carryOver)
            : config(config),
              keyPeriodSeconds(1.0 / config.poseKeyRateHertz),
              quantities(carryOver.has_value() ? EstimatedQuantities(config, std::move(carryOver.value())) : EstimatedQuantities(config)),
              planarNoise(gtsam::noiseModel::Diagonal::Sigmas(
                      gtsam::Vector3(config.planarHeightStandardDeviationMeters, config.planarTiltStandardDeviationRadians,
                                     config.planarTiltStandardDeviationRadians))) {
        // The corners in the tag frame (x out of the face, y left, z up), in PhotonLib's TargetModel order: point 0 is at
        // (0, -size / 2, -size / 2), which a camera facing the tag sees at the bottom left, and the rest go counter-clockwise in the image.
        for (const auto &[tagID, tagConfig] : config.tags)
            tagCornersInTagFrame[tagID] = createTagCornersInTagFrame(tagConfig.sizeMeters);
        for (const auto &[cameraID, cameraConfig] : config.cameras) {
            if (cameraConfig.intrinsicsMode == EstimationMode::ESTIMATE)
                hasEstimatedIntrinsics = true;
            const CameraModel::Intrinsics intrinsics = quantities.getIntrinsics(cameraID);
            cameraMaximumNormalizedRadii[cameraID] = CameraModel::calculateMaximumNormalizedRadius(intrinsics);
            lastIntrinsicsForMaxRadius[cameraID] = intrinsics;
        }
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
        return smoother != nullptr ? quantities.createCarryOver(smoother->getISAM2()) : quantities.createCarryOver(nullptr);
    }

    MapState LocalizerCore::exportMap() const {
        return smoother != nullptr ? quantities.createMapState(smoother->getISAM2(), getCurrentTimeSeconds())
                                   : quantities.createMapState(nullptr, getCurrentTimeSeconds());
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
        if (keyIndex < firstKeyIndex || !(newValues.exists(getPoseKey(keyIndex)) || smoother->timestamps().count(getPoseKey(keyIndex)) > 0))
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

    gtsam::Matrix6 LocalizerCore::getPoseCovarianceAt(double timeSeconds) const {
        const double referenceTimeSeconds = hasKeyCovariance ? keyCovarianceTimeSeconds : getKeyTimeSeconds(firstKeyIndex);
        const gtsam::Matrix6 &baseCovariance = hasKeyCovariance ? keyCovariance : initialCovariance;
        if (timeSeconds > referenceTimeSeconds && odometryChain.covers(referenceTimeSeconds) && odometryChain.covers(timeSeconds)) {
            const gtsam::Matrix6 adjoint = scaleMotion(odometryChain.getMotion(referenceTimeSeconds, timeSeconds)).inverse().AdjointMap();
            return gtsam::Matrix6(adjoint * baseCovariance * adjoint.transpose() +
                                  odometryChain.getMotionCovariance(referenceTimeSeconds, timeSeconds));
        }
        const double keyTimeSeconds = getKeyTimeSeconds(lastKeyIndex);
        if (timeSeconds > keyTimeSeconds && odometryChain.covers(keyTimeSeconds) && odometryChain.covers(timeSeconds)) {
            const gtsam::Matrix6 adjoint = scaleMotion(odometryChain.getMotion(keyTimeSeconds, timeSeconds)).inverse().AdjointMap();
            return gtsam::Matrix6(adjoint * baseCovariance * adjoint.transpose() +
                                  odometryChain.getMotionCovariance(keyTimeSeconds, timeSeconds));
        }
        return baseCovariance;
    }

    void LocalizerCore::updateCameraMaximumNormalizedRadii() {
        if (!hasEstimatedIntrinsics)
            return;
        for (const auto &[cameraID, cameraConfig] : config.cameras) {
            if (cameraConfig.intrinsicsMode != EstimationMode::ESTIMATE)
                continue;
            const CameraModel::Intrinsics intrinsics = quantities.getIntrinsics(cameraID);
            if (intrinsics.tail<8>() != lastIntrinsicsForMaxRadius.at(cameraID).tail<8>()) {
                cameraMaximumNormalizedRadii[cameraID] = CameraModel::calculateMaximumNormalizedRadius(intrinsics);
                lastIntrinsicsForMaxRadius[cameraID] = intrinsics;
            }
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
        const int configuredSkip = std::max(1, config.relinearizeSkip);
        const int relinearizeSkip = quantities.hasVariables() ? std::max(1, static_cast<int>(std::lround(
                configuredSkip * keyPeriodSeconds / std::max(keyPeriodSeconds, config.estimationUpdateIntervalSeconds)))) : configuredSkip;
        smoother = std::make_unique<OrderedFixedLagSmoother>(config.smootherLagSeconds, createSmootherParameters(relinearizeSkip, hasEstimatedIntrinsics));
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
        framesWaitingForOdometry.clear();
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
            summary->isConverged = optimizer.iterations() < static_cast<size_t>(maximumIterations);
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
            if (motionCovariance(3, 3) > 0.05 * 0.05 || motionCovariance(4, 4) > 0.05 * 0.05 || motionCovariance(2, 2) > 0.05 * 0.05)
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
        if (isTimeVar || timeOffsetSeconds != 0.0) {
            measurementTemplate.captureVelocity = odometryChain.getVelocity(captureTimeSeconds, CAPTURE_VELOCITY_HALF_WINDOW_SECONDS);
            measurementTemplate.captureVelocity.tail<3>() *= quantities.getOdometryScale();
        }
        measurementTemplate.maximumNormalizedRadius = cameraMaximumNormalizedRadii.at(frame.cameraID);

        bool hasVariableTag = false;
        if (config.tagEstimation.mode == EstimationMode::ESTIMATE) {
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

        const int pixelValueCount = static_cast<int>(knownTags.size()) * 8;
        std::array<double, 16> stackTagSqErrors{};
        std::vector<double> heapTagSqErrors;
        double *tagSqErrors = stackTagSqErrors.data();
        if (knownTags.size() > stackTagSqErrors.size()) {
            heapTagSqErrors.resize(knownTags.size(), 0.0);
            tagSqErrors = heapTagSqErrors.data();
        }

        const bool useFixedMapWoodburyPath = !hasVariableTag && !isMountVar && !isIntrVar && !isTimeVar;
        if (useFixedMapWoodburyPath) {
            // Zero-allocation O(6^3) Woodbury chi-square gate for any number of fixed tags (100% of MATCH frames).
            gtsam::Matrix6 HtH = gtsam::Matrix6::Zero();
            gtsam::Vector6 Htr = gtsam::Vector6::Zero();
            double totalSqError = 0.0;

            for (size_t tagIndex = 0; tagIndex < knownTags.size(); tagIndex++) {
                const TagObservation *tag = knownTags[tagIndex];
                const gtsam::Pose3 fieldToTag = quantities.getTagPose(tag->tagID);
                const gtsam::Pose3 camToTag = fieldToCamera.between(fieldToTag);
                const gtsam::Matrix3 Rct = camToTag.rotation().matrix();
                const Eigen::Vector3d tct = camToTag.translation();
                const auto &cornersInTag = tagCornersInTagFrame.at(tag->tagID);

                double tagSqErr = 0.0;
                for (int pair = 0; pair < 4; pair += 2) {
                    const Eigen::Vector3d pCam0 = Rct * cornersInTag[pair] + tct;
                    const Eigen::Vector3d pCam1 = Rct * cornersInTag[pair + 1] + tct;
                    const Eigen::Vector3d opt0(-pCam0.y(), -pCam0.z(), pCam0.x());
                    const Eigen::Vector3d opt1(-pCam1.y(), -pCam1.z(), pCam1.x());
                    if (!CameraModel::canProject(opt0, maxRadius) || !CameraModel::canProject(opt1, maxRadius)) {
                        report.decision = FrameDecision::REJECTED_OUT_OF_VIEW;
                        return report;
                    }
                    Eigen::Vector2d pix0, pix1;
                    CameraModel::PointJacobian jPt0, jPt1;
                    cameraModel.project2(opt0, opt1, pix0, pix1, &jPt0, &jPt1);

                    auto accumCorner = [&](int cIdx, const Eigen::Vector3d &pCam, const Eigen::Vector2d &pred,
                                           const CameraModel::PointJacobian &jPt) {
                        const Eigen::Vector2d res(pred.x() - tag->cornersPixels[cIdx * 2],
                                                  pred.y() - tag->cornersPixels[cIdx * 2 + 1]);
                        const Eigen::Matrix<double, 2, 3> jKey = multiplyByCameraToOpticalRotation(jPt) * keyToCamRotT;
                        const Eigen::Vector3d pKey = keyToCamRot * pCam + keyToCamTrans;
                        Eigen::Matrix<double, 2, 6> H;
                        H.leftCols<3>() = multiplyBySkew(jKey, pKey);
                        H.rightCols<3>() = -jKey;
                        HtH.noalias() += H.transpose() * H;
                        Htr.noalias() += H.transpose() * res;
                        tagSqErr += res.squaredNorm();
                    };
                    accumCorner(pair, pCam0, pix0, jPt0);
                    accumCorner(pair + 1, pCam1, pix1, jPt1);
                }
                tagSqErrors[tagIndex] = tagSqErr;
                totalSqError += tagSqErr;
            }

            const double pixelVariance = camera.pixelStandardDeviation * camera.pixelStandardDeviation;
            const double invPixelVariance = 1.0 / pixelVariance;
            const gtsam::Matrix6 poseCovariance = isKeyCovarianceStale ? getPoseCovarianceAt(getKeyTimeSeconds(keyIndex))
                                                                       : (hasKeyCovariance ? keyCovariance : initialCovariance);
            const Eigen::LLT<gtsam::Matrix6> covLlt(poseCovariance);
            if (covLlt.info() == Eigen::Success) {
                const gtsam::Matrix6 L = covLlt.matrixL();
                gtsam::Matrix6 M = gtsam::Matrix6::Identity();
                M.noalias() += invPixelVariance * ((L.transpose() * HtH) * L);
                const gtsam::Vector6 u = L.transpose() * Htr;
                report.chiSquare = invPixelVariance * (totalSqError - invPixelVariance * u.dot(M.llt().solve(u)));
            } else {
                // Fallback for non-positive-definite poseCovariance via eigendecomposition / LDLT.
                const gtsam::Matrix6 A = gtsam::Matrix6::Identity() + invPixelVariance * (poseCovariance * HtH);
                const gtsam::Vector6 y = A.lu().solve(poseCovariance * Htr);
                report.chiSquare = invPixelVariance * (totalSqError - invPixelVariance * Htr.dot(y));
            }
            report.chiSquareThreshold = ChiSquare::calculateQuantile(config.frameGateProbability, pixelValueCount);
            report.rmsPixelError = std::sqrt(totalSqError / pixelValueCount);
        } else {
            Eigen::Vector3d camAngularVel = Eigen::Vector3d::Zero();
            Eigen::Vector3d camLinearVel = Eigen::Vector3d::Zero();
            if (isTimeVar) {
                const gtsam::Vector6 vCam = robotToCamera.inverse().AdjointMap() * measurementTemplate.captureVelocity;
                camAngularVel = vCam.head<3>();
                camLinearVel = vCam.tail<3>();
            }

            Eigen::VectorXd residuals(pixelValueCount);
            Eigen::MatrixXd residualsByPose(pixelValueCount, 6);
            Eigen::MatrixXd residualsByTag(hasVariableTag ? pixelValueCount : 0, 6);
            Eigen::MatrixXd residualsByMount(isMountVar ? pixelValueCount : 0, 6);
            Eigen::MatrixXd residualsByIntrinsics(isIntrVar ? pixelValueCount : 0, CameraModel::INTRINSICS_DIMENSION);
            Eigen::MatrixXd residualsByTimeOffset(isTimeVar ? pixelValueCount : 0, 1);

            int row = 0;
            for (size_t tagIndex = 0; tagIndex < knownTags.size(); tagIndex++) {
                const TagObservation *tag = knownTags[tagIndex];
                const gtsam::Pose3 fieldToTag = quantities.getTagPose(tag->tagID);
                const bool isThisTagVar = hasVariableTag && quantities.getTagSlot(tag->tagID).isVariable();
                const gtsam::Pose3 camToTag = fieldToCamera.between(fieldToTag);
                const gtsam::Matrix3 Rct = camToTag.rotation().matrix();
                const Eigen::Vector3d tct = camToTag.translation();
                const auto &cornersInTag = tagCornersInTagFrame.at(tag->tagID);

                double tagSqErr = 0.0;
                for (int pair = 0; pair < 4; pair += 2) {
                    const Eigen::Vector3d pCam0 = Rct * cornersInTag[pair] + tct;
                    const Eigen::Vector3d pCam1 = Rct * cornersInTag[pair + 1] + tct;
                    const Eigen::Vector3d opt0(-pCam0.y(), -pCam0.z(), pCam0.x());
                    const Eigen::Vector3d opt1(-pCam1.y(), -pCam1.z(), pCam1.x());
                    if (!CameraModel::canProject(opt0, maxRadius) || !CameraModel::canProject(opt1, maxRadius)) {
                        report.decision = FrameDecision::REJECTED_OUT_OF_VIEW;
                        return report;
                    }
                    Eigen::Vector2d pix0, pix1;
                    CameraModel::PointJacobian jPt0, jPt1;
                    CameraModel::IntrinsicsJacobian jIntr0, jIntr1;
                    cameraModel.project2(opt0, opt1, pix0, pix1, &jPt0, &jPt1,
                                         isIntrVar ? &jIntr0 : nullptr, isIntrVar ? &jIntr1 : nullptr);

                    auto writeCorner = [&](int cIdx, const Eigen::Vector3d &pCam, const Eigen::Vector2d &pred,
                                           const CameraModel::PointJacobian &jPt, const CameraModel::IntrinsicsJacobian *jIntr) {
                        const Eigen::Vector2d res(pred.x() - tag->cornersPixels[cIdx * 2],
                                                  pred.y() - tag->cornersPixels[cIdx * 2 + 1]);
                        residuals.segment<2>(row) = res;
                        tagSqErr += res.squaredNorm();

                        const Eigen::Matrix<double, 2, 3> pixelByCam = multiplyByCameraToOpticalRotation(jPt);
                        const Eigen::Matrix<double, 2, 3> pixelByKey = pixelByCam * keyToCamRotT;
                        const Eigen::Vector3d pKey = keyToCamRot * pCam + keyToCamTrans;
                        residualsByPose.block<2, 3>(row, 0) = multiplyBySkew(pixelByKey, pKey);
                        residualsByPose.block<2, 3>(row, 3) = -pixelByKey;
                        if (isThisTagVar) {
                            const Eigen::Matrix<double, 2, 3> pixelByTag = pixelByCam * Rct;
                            residualsByTag.block<2, 3>(row, 0) = -multiplyBySkew(pixelByTag, cornersInTag[cIdx]);
                            residualsByTag.block<2, 3>(row, 3) = pixelByTag;
                        }
                        if (isMountVar) {
                            residualsByMount.block<2, 3>(row, 0) = multiplyBySkew(pixelByCam, pCam);
                            residualsByMount.block<2, 3>(row, 3) = -pixelByCam;
                        }
                        if (isIntrVar)
                            residualsByIntrinsics.block<2, CameraModel::INTRINSICS_DIMENSION>(row, 0) = *jIntr;
                        if (isTimeVar)
                            residualsByTimeOffset.block<2, 1>(row, 0).noalias() = pixelByCam * (pCam.cross(camAngularVel) - camLinearVel);
                        row += 2;
                    };
                    writeCorner(pair, pCam0, pix0, jPt0, isIntrVar ? &jIntr0 : nullptr);
                    writeCorner(pair + 1, pCam1, pix1, jPt1, isIntrVar ? &jIntr1 : nullptr);
                }
                tagSqErrors[tagIndex] = tagSqErr;
            }

            const Eigen::MatrixXd innovationCov = calculateInnovationCovariance(
                    frame.cameraID, getKeyTimeSeconds(keyIndex), knownTags, residualsByPose, residualsByTag, hasVariableTag,
                    mountSlot, residualsByMount, intrinsicsSlot, residualsByIntrinsics, timeOffsetSlot, residualsByTimeOffset);
            report.chiSquare = residuals.dot(innovationCov.ldlt().solve(residuals));
            report.chiSquareThreshold = ChiSquare::calculateQuantile(config.frameGateProbability, pixelValueCount);
            report.rmsPixelError = std::sqrt(residuals.squaredNorm() / pixelValueCount);
        }
        if (!(report.chiSquare <= report.chiSquareThreshold)) {
            report.decision = FrameDecision::REJECTED_CHI_SQUARE;
            return report;
        }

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
                        measurementTemplate.maximumNormalizedRadius, camera.pixelStandardDeviation, config.huberThreshold,
                        tagSlot, mountSlot, intrinsicsSlot, timeOffsetSlot, std::move(tagCorners));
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
                    measurementTemplate.maximumNormalizedRadius, camera.pixelStandardDeviation, config.huberThreshold,
                    FactorSlot<gtsam::Pose3>::constant(gtsam::Pose3()), mountSlot, intrinsicsSlot, timeOffsetSlot,
                    std::move(fixedTagCorners));
        }

        const gtsam::Pose3 observationCameraPose = (timeOffsetSeconds == 0.0)
                                                   ? fieldToCamera
                                                   : (keyPose * measurementTemplate.keyToCapture * robotToCamera);
        recordTagObservations(knownTags, tagSqErrors, observationCameraPose, captureTimeSeconds);
        lastAcceptedFrameTimeSeconds = std::max(lastAcceptedFrameTimeSeconds, captureTimeSeconds);
        report.decision = FrameDecision::ACCEPTED;
        return report;
    }

    /**
     * The predicted corners are uncertain through every uncertain input: the robot pose, and each estimated tag, mount, intrinsics and time
     * offset. Each adds H P H^T with its own covariance (their correlations are left out). A tag that is still uncertain, such as a badly
     * placed one being learned, so widens the gate for its own frames, which narrows again as it is learned.
     */
    Eigen::MatrixXd LocalizerCore::calculateInnovationCovariance(int cameraID, double keyTimeSeconds, const std::vector<const TagObservation *> &tags,
                                                                 const Eigen::MatrixXd &residualsByPose, const Eigen::MatrixXd &residualsByTag,
                                                                 bool hasVariableTag,
                                                                 const FactorSlot<gtsam::Pose3> &mountSlot, const Eigen::MatrixXd &residualsByMount,
                                                                 const FactorSlot<CameraModel::Intrinsics> &intrinsicsSlot,
                                                                 const Eigen::MatrixXd &residualsByIntrinsics, const FactorSlot<double> &timeOffsetSlot,
                                                                 const Eigen::MatrixXd &residualsByTimeOffset) const {
        const Eigen::Index pixelValueCount = residualsByPose.rows();
        const double pixelStandardDeviation = config.cameras.at(cameraID).pixelStandardDeviation;
        const gtsam::Matrix6 poseCovariance = isKeyCovarianceStale ? getPoseCovarianceAt(keyTimeSeconds)
                                                                   : (hasKeyCovariance ? keyCovariance : initialCovariance);

        Eigen::MatrixXd innovationCovariance(pixelValueCount, pixelValueCount);
        innovationCovariance.noalias() = (residualsByPose * poseCovariance) * residualsByPose.transpose();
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
            innovationCovariance.noalias() += (residualsByTimeOffset * quantities.getCovariance(timeOffsetSlot.key.value())) *
                                              residualsByTimeOffset.transpose();
        return innovationCovariance;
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

        // OrderedFixedLagSmoother keeps persistent quantity keys alive permanently, so no per-update timestamp churn is needed.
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
            const std::optional<gtsam::Matrix> fastCov =
                    BayesTreeCovariance::calculateSingleKeyCovariance(smoother->getISAM2(), getPoseKey(lastKeyIndex));
            if (fastCov.has_value())
                keyCovariance = *fastCov;
            else
                keyCovariance = smoother->marginalCovariance(getPoseKey(lastKeyIndex));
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
        return newValues.exists(getPoseKey(keyIndex)) || smoother->timestamps().count(getPoseKey(keyIndex)) > 0;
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
