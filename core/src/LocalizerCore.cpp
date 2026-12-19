#include "frcgtsamlocalizer/LocalizerCore.h"

#include "frcgtsamlocalizer/ChiSquare.h"
#include "frcgtsamlocalizer/PlanarFactor.h"
#include "frcgtsamlocalizer/ReprojectionFactor.h"

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <cmath>

namespace frcgtsamlocalizer {
    namespace {
        constexpr double GRID_ROUNDING_TOLERANCE = 1e-6;
        /** Frames are only attached to poses this many grid periods inside the window, so the smoother cannot drop the pose in the same update. */
        constexpr int WINDOW_MARGIN_KEYS = 2;
        /** Odometry is kept this much longer than the smoother's window. */
        constexpr double ODOMETRY_HISTORY_MARGIN_SECONDS = 1.0;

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

    LocalizerCore::LocalizerCore(const LocalizerConfig &config) : config(config), keyPeriodSeconds(1.0 / config.poseKeyRateHertz) {
        // The corners in the tag frame (x out of the face, y left, z up), in PhotonLib's TargetModel order: point 0 is at
        // (0, -size / 2, -size / 2), which a camera facing the tag sees at the bottom left, and the rest go counter-clockwise in the image.
        for (const auto &[tagID, tagConfig] : config.tags)
            tagCornersInTagFrame[tagID] = createTagCornersInTagFrame(tagConfig.sizeMeters);
        for (const auto &[cameraID, cameraConfig] : config.cameras)
            cameraMaximumNormalizedRadii[cameraID] = CameraModel::calculateMaximumNormalizedRadius(cameraConfig.intrinsics);
    }

    void LocalizerCore::process(const CycleBatch &batch, std::vector<FrameReport> &frameReports) {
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

        updateSmoother();
        if (!odometryChain.isEmpty())
            odometryChain.removeStepsBefore(odometryChain.getLatestTimeSeconds() - config.smootherLagSeconds - ODOMETRY_HISTORY_MARGIN_SECONDS);
    }

    void LocalizerCore::fillResult(CycleResult &result) const {
        result.health = getHealth();
        result.secondsSinceLastAcceptedFrame = getSecondsSinceLastAcceptedFrame();
        if (!isCoreInitialized)
            return;

        const double keyTimeSeconds = getKeyTimeSeconds(lastKeyIndex);
        const double latestTimeSeconds = odometryChain.getLatestTimeSeconds();
        const gtsam::Pose3 motionSinceKey = odometryChain.getMotion(keyTimeSeconds, latestTimeSeconds);

        result.hasPose = true;
        result.poseTimeSeconds = latestTimeSeconds;
        result.fieldToRobot = lastKeyEstimate * motionSinceKey;
        result.hasCovariance = true;
        result.covariance = getLatestPoseCovariance().value();
        result.covarianceAgeSeconds = hasKeyCovariance ? latestTimeSeconds - keyCovarianceTimeSeconds : latestTimeSeconds - getKeyTimeSeconds(firstKeyIndex);

        const gtsam::Matrix3 rotation = result.fieldToRobot.rotation().matrix();
        const gtsam::Matrix3 fieldTranslationCovariance = rotation * result.covariance.block<3, 3>(3, 3) * rotation.transpose();
        result.fieldXStandardDeviationMeters = std::sqrt(fieldTranslationCovariance(0, 0));
        result.fieldYStandardDeviationMeters = std::sqrt(fieldTranslationCovariance(1, 1));
        result.headingStandardDeviationRadians = std::sqrt(result.covariance(2, 2));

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

        return getPoseKeyEstimate(keyIndex) * odometryChain.getMotion(getKeyTimeSeconds(keyIndex), timeSeconds);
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

        const double keyTimeSeconds = getKeyTimeSeconds(lastKeyIndex);
        const double latestTimeSeconds = odometryChain.getLatestTimeSeconds();
        const gtsam::Matrix6 adjoint = odometryChain.getMotion(keyTimeSeconds, latestTimeSeconds).inverse().AdjointMap();
        const gtsam::Matrix6 &keyPoseCovariance = hasKeyCovariance ? keyCovariance : initialCovariance;
        return gtsam::Matrix6(adjoint * keyPoseCovariance * adjoint.transpose() + odometryChain.getMotionCovariance(keyTimeSeconds, latestTimeSeconds));
    }

    std::optional<double> LocalizerCore::calculateReprojectionErrorPixels(const TagFrame &frame, const gtsam::Pose3 &fieldToRobot) const {
        const auto cameraEntry = config.cameras.find(frame.cameraID);
        if (cameraEntry == config.cameras.end())
            return std::nullopt;
        const CameraConfig &camera = cameraEntry->second;
        const gtsam::Pose3 robotToCamera = frame.robotToCamera.value_or(camera.robotToCamera);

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
                        fieldToRobot, measurement, config.tags.at(tag.tagID).fieldToTag, robotToCamera, camera.intrinsics, 0);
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
        const auto cameraEntry = config.cameras.find(frame.cameraID);
        if (cameraEntry == config.cameras.end())
            return std::nullopt;
        const gtsam::Point3 cameraPosition = (fieldToRobot * frame.robotToCamera.value_or(cameraEntry->second.robotToCamera)).translation();

        double distanceSumMeters = 0;
        int tagCount = 0;
        for (const TagObservation &tag : frame.tags) {
            const auto tagEntry = config.tags.find(tag.tagID);
            if (tagEntry == config.tags.end())
                continue;
            distanceSumMeters += (tagEntry->second.fieldToTag.translation() - cameraPosition).norm();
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
     * A reset throws away all earlier history, as the spec asks for a known pose such as the start of autonomous.
     */
    void LocalizerCore::initialize(const PoseReset &reset) {
        smoother = std::make_unique<gtsam::IncrementalFixedLagSmoother>(config.smootherLagSeconds, createSmootherParameters(config.relinearizeSkip));
        newFactors = gtsam::NonlinearFactorGraph();
        newValues.clear();
        newTimestamps.clear();

        firstKeyIndex = getFirstKeyIndex(reset.timeSeconds);
        lastKeyIndex = firstKeyIndex;
        const double keyTimeSeconds = getKeyTimeSeconds(firstKeyIndex);
        const gtsam::Pose3 keyPose = reset.fieldToRobot * odometryChain.getMotion(reset.timeSeconds, keyTimeSeconds);
        initialCovariance = OdometryChain::toCovariance(reset.standardDeviations);

        newFactors.addPrior(getPoseKey(firstKeyIndex), keyPose, gtsam::noiseModel::Gaussian::Covariance(initialCovariance));
        newFactors.emplace_shared<PlanarFactor>(getPoseKey(firstKeyIndex), config.planarHeightStandardDeviationMeters, config.planarTiltStandardDeviationRadians);
        newValues.insert(getPoseKey(firstKeyIndex), keyPose);
        newTimestamps[getPoseKey(firstKeyIndex)] = keyTimeSeconds;

        lastKeyEstimate = keyPose;
        hasKeyCovariance = false;
        lastAcceptedFrameTimeSeconds = reset.timeSeconds;
        framesWaitingForOdometry.clear();
        isCoreInitialized = true;
    }

    void LocalizerCore::addPosesUpToLatestOdometry() {
        const double latestTimeSeconds = odometryChain.getLatestTimeSeconds();

        while (getKeyTimeSeconds(lastKeyIndex + 1) <= latestTimeSeconds) {
            const int64_t keyIndex = lastKeyIndex + 1;
            const double previousKeyTimeSeconds = getKeyTimeSeconds(lastKeyIndex);
            const double keyTimeSeconds = getKeyTimeSeconds(keyIndex);
            const gtsam::Pose3 motion = odometryChain.getMotion(previousKeyTimeSeconds, keyTimeSeconds);
            const gtsam::Matrix6 motionCovariance = odometryChain.getMotionCovariance(previousKeyTimeSeconds, keyTimeSeconds);

            newFactors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
                    getPoseKey(lastKeyIndex), getPoseKey(keyIndex), motion, gtsam::noiseModel::Gaussian::Covariance(motionCovariance));
            newFactors.emplace_shared<PlanarFactor>(getPoseKey(keyIndex), config.planarHeightStandardDeviationMeters, config.planarTiltStandardDeviationRadians);

            lastKeyEstimate = lastKeyEstimate * motion;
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

        const gtsam::Pose3 keyPose = getPoseKeyEstimate(keyIndex);
        const gtsam::Pose3 robotToCamera = frame.robotToCamera.value_or(camera.robotToCamera);
        ReprojectionFactor::Measurement measurementTemplate;
        measurementTemplate.keyToCapture = odometryChain.getMotion(getKeyTimeSeconds(keyIndex), captureTimeSeconds);
        measurementTemplate.captureVelocity = odometryChain.getVelocity(captureTimeSeconds);
        measurementTemplate.maximumNormalizedRadius = cameraMaximumNormalizedRadii.at(frame.cameraID);

        const int pixelValueCount = static_cast<int>(knownTags.size()) * 8;
        std::vector<std::pair<ReprojectionFactor::Measurement, gtsam::Pose3>> measurements;
        Eigen::VectorXd residuals(pixelValueCount);
        Eigen::MatrixXd residualsByPose(pixelValueCount, 6);
        int row = 0;
        for (const TagObservation *tag : knownTags) {
            const gtsam::Pose3 &fieldToTag = config.tags.at(tag->tagID).fieldToTag;
            for (int corner = 0; corner < 4; corner++) {
                ReprojectionFactor::Measurement measurement = measurementTemplate;
                measurement.pixel = Eigen::Vector2d(tag->cornersPixels[corner * 2], tag->cornersPixels[corner * 2 + 1]);
                measurement.cornerInTagFrame = tagCornersInTagFrame.at(tag->tagID)[corner];

                ReprojectionFactor::Jacobians jacobians;
                const std::optional<Eigen::Vector2d> predictedPixel = ReprojectionFactor::predictPixel(
                        keyPose, measurement, fieldToTag, robotToCamera, camera.intrinsics, camera.timeOffsetSeconds, &jacobians);
                if (!predictedPixel.has_value()) {
                    report.decision = FrameDecision::REJECTED_OUT_OF_VIEW;
                    return report;
                }

                residuals.segment<2>(row) = predictedPixel.value() - measurement.pixel;
                residualsByPose.block<2, 6>(row, 0) = jacobians.robotPose;
                measurements.emplace_back(measurement, fieldToTag);
                row += 2;
            }
        }

        const gtsam::Matrix6 &poseCovariance = hasKeyCovariance ? keyCovariance : initialCovariance;
        const double pixelVariance = camera.pixelStandardDeviation * camera.pixelStandardDeviation;
        const Eigen::MatrixXd innovationCovariance = residualsByPose * poseCovariance * residualsByPose.transpose() +
                                                     pixelVariance * Eigen::MatrixXd::Identity(pixelValueCount, pixelValueCount);
        report.chiSquare = residuals.dot(innovationCovariance.ldlt().solve(residuals));
        report.chiSquareThreshold = ChiSquare::calculateQuantile(config.frameGateProbability, pixelValueCount);
        report.rmsPixelError = std::sqrt(residuals.squaredNorm() / pixelValueCount);
        if (!(report.chiSquare <= report.chiSquareThreshold)) {
            report.decision = FrameDecision::REJECTED_CHI_SQUARE;
            return report;
        }

        const gtsam::SharedNoiseModel cornerNoise = gtsam::noiseModel::Robust::Create(
                gtsam::noiseModel::mEstimator::Huber::Create(config.huberThreshold),
                gtsam::noiseModel::Isotropic::Sigma(2, camera.pixelStandardDeviation));
        for (const auto &[measurement, fieldToTag] : measurements) {
            newFactors.emplace_shared<ReprojectionFactor>(
                    getPoseKey(keyIndex), measurement,
                    FactorSlot<gtsam::Pose3>::constant(fieldToTag),
                    FactorSlot<gtsam::Pose3>::constant(robotToCamera),
                    FactorSlot<CameraModel::Intrinsics>::constant(camera.intrinsics),
                    FactorSlot<double>::constant(camera.timeOffsetSeconds),
                    cornerNoise);
        }

        lastAcceptedFrameTimeSeconds = std::max(lastAcceptedFrameTimeSeconds, captureTimeSeconds);
        report.decision = FrameDecision::ACCEPTED;
        return report;
    }

    void LocalizerCore::updateSmoother() {
        if (smoother == nullptr || (newFactors.empty() && newValues.empty()))
            return;

        smoother->update(newFactors, newValues, newTimestamps);
        newFactors = gtsam::NonlinearFactorGraph();
        newValues.clear();
        newTimestamps.clear();

        lastKeyEstimate = smoother->calculateEstimate<gtsam::Pose3>(getPoseKey(lastKeyIndex));
        const double keyTimeSeconds = getKeyTimeSeconds(lastKeyIndex);
        if (!hasKeyCovariance || keyTimeSeconds - keyCovarianceTimeSeconds >= config.covarianceIntervalSeconds) {
            keyCovariance = smoother->marginalCovariance(getPoseKey(lastKeyIndex));
            keyCovarianceTimeSeconds = keyTimeSeconds;
            hasKeyCovariance = true;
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

    int64_t LocalizerCore::getKeyIndexAtOrBefore(double timeSeconds) const {
        return static_cast<int64_t>(std::floor(timeSeconds / keyPeriodSeconds + GRID_ROUNDING_TOLERANCE));
    }

    double LocalizerCore::getSecondsSinceLastAcceptedFrame() const {
        if (!isCoreInitialized)
            return 0;
        return std::max(0.0, getCurrentTimeSeconds() - lastAcceptedFrameTimeSeconds);
    }
}
