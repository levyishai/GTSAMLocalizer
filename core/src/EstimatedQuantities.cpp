#include "gtsamlocalizer/EstimatedQuantities.h"

#include "gtsamlocalizer/BayesTreeCovariance.h"
#include "gtsamlocalizer/FieldPlanarPriorFactor.h"

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/LinearContainerFactor.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/PriorFactor.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gtsamlocalizer {
    namespace {
        /** A quantity counts as tightened when some standard deviation fell below this fraction of its prior's. */
        constexpr double TIGHTENED_RATIO = 0.5;
        /** How far a tag or a mount may move before it is linearized again, in meters and radians. */
        constexpr double POSE_RELINEARIZE_THRESHOLD = 0.01;
        const gtsam::Key ODOMETRY_SCALE_KEY = gtsam::symbol_shorthand::S(0);

        gtsam::Key getTagKey(int tagID) {
            return gtsam::symbol_shorthand::T(static_cast<std::uint64_t>(tagID));
        }

        gtsam::Key getMountKey(int cameraID) {
            return gtsam::symbol_shorthand::C(static_cast<std::uint64_t>(cameraID));
        }

        gtsam::Key getIntrinsicsKey(int cameraID) {
            return gtsam::symbol_shorthand::K(static_cast<std::uint64_t>(cameraID));
        }

        gtsam::Key getTimeOffsetKey(int cameraID) {
            return gtsam::symbol_shorthand::D(static_cast<std::uint64_t>(cameraID));
        }

        /**
         * @return the standard deviations in GTSAM's pose tangent order {roll, pitch, yaw, x, y, z}
         */
        gtsam::Vector6 toPoseSigmas(const PoseStandardDeviations &standardDeviations) {
            return (gtsam::Vector6() << standardDeviations.roll, standardDeviations.pitch, standardDeviations.yaw,
                    standardDeviations.x, standardDeviations.y, standardDeviations.z).finished();
        }

        std::vector<double> toPoseVector(const gtsam::Pose3 &pose) {
            return {pose.x(), pose.y(), pose.z(), pose.rotation().roll(), pose.rotation().pitch(), pose.rotation().yaw()};
        }

        std::vector<double> toVector(const gtsam::Vector &vector) {
            return std::vector<double>(vector.data(), vector.data() + vector.size());
        }

        /**
         * @return which quantity a key belongs to, from its symbol's character (GTSAM's shorthand T(j) is the symbol 't', j)
         */
        QuantityKind getKind(gtsam::Key key) {
            const unsigned char character = gtsam::Symbol(key).chr();
            if (character == gtsam::Symbol(getTagKey(0)).chr())
                return QuantityKind::TAG_POSE;
            if (character == gtsam::Symbol(getMountKey(0)).chr())
                return QuantityKind::CAMERA_MOUNT;
            if (character == gtsam::Symbol(getIntrinsicsKey(0)).chr())
                return QuantityKind::CAMERA_INTRINSICS;
            if (character == gtsam::Symbol(getTimeOffsetKey(0)).chr())
                return QuantityKind::CAMERA_TIME_OFFSET;
            return QuantityKind::ODOMETRY_SCALE;
        }

        std::vector<double> toValueVector(gtsam::Key key, const gtsam::Values &values) {
            switch (getKind(key)) {
                case QuantityKind::TAG_POSE:
                case QuantityKind::CAMERA_MOUNT:
                    return toPoseVector(values.at<gtsam::Pose3>(key));
                case QuantityKind::CAMERA_INTRINSICS:
                    return toVector(values.at<CameraModel::Intrinsics>(key));
                default:
                    return {values.at<double>(key)};
            }
        }

        bool haveSameKeys(const gtsam::Values &values, const gtsam::KeyVector &keys) {
            if (values.size() != keys.size())
                return false;
            return std::all_of(keys.begin(), keys.end(), [&values](gtsam::Key key) {
                return values.exists(key);
            });
        }
    }

    EstimatedQuantities::EstimatedQuantities(const LocalizerConfig &config) : config(config) {
        addVariableKeys();
        prior = createConfigPrior();
        startValues = prior.values;
        estimates = prior.values;
        calculatePriorCovariances();
    }

    /**
     * The config must already have the map's values (see applyMap). Quantities the map estimated get the map's joint covariance as their
     * prior, so learning goes on from where it stopped. The others get their configured priors.
     */
    EstimatedQuantities::EstimatedQuantities(const LocalizerConfig &config, const MapState &map) : config(config) {
        addVariableKeys();
        prior = createConfigPrior();
        startValues = prior.values;

        std::map<std::pair<QuantityKind, int>, Eigen::Index> mapOffsets;
        Eigen::Index offset = 0;
        for (const std::pair<QuantityKind, int> &quantity : map.estimatedQuantities) {
            mapOffsets[quantity] = offset;
            offset += MapState::getDimension(quantity.first);
        }

        Prior mapPrior;
        gtsam::KeyVector mapKeys;
        std::vector<Eigen::Index> keyOffsets;
        for (const gtsam::Key key : keys) {
            const auto offsetEntry = mapOffsets.find({getKind(key), static_cast<int>(gtsam::Symbol(key).index())});
            if (offsetEntry == mapOffsets.end()) {
                addConfigPrior(key, mapPrior);
                continue;
            }
            mapKeys.push_back(key);
            keyOffsets.push_back(offsetEntry->second);
            mapPrior.values.insert(key, prior.values.at(key));
            // The reference tag is held whatever map it came from.
            if (getKind(key) == QuantityKind::TAG_POSE && config.tagEstimation.gauge == TagGauge::REFERENCE_TAG &&
                static_cast<int>(gtsam::Symbol(key).index()) == config.tagEstimation.referenceTagID)
                mapPrior.factors.emplace_shared<FieldPlanarPriorFactor>(key, prior.values.at<gtsam::Pose3>(key),
                                                                        config.tagEstimation.referenceTagHoldStandardDeviation,
                                                                        config.tagEstimation.referenceTagHoldStandardDeviation);
        }
        if (!mapKeys.empty()) {
            std::vector<Eigen::Index> dimensions;
            Eigen::Index dimension = 0;
            for (const gtsam::Key key : mapKeys) {
                dimensions.push_back(static_cast<Eigen::Index>(prior.values.at(key).dim()));
                dimension += dimensions.back();
            }
            gtsam::Matrix covariance(dimension, dimension);
            Eigen::Index rowOffset = 0;
            for (size_t row = 0; row < mapKeys.size(); row++) {
                Eigen::Index columnOffset = 0;
                for (size_t column = 0; column < mapKeys.size(); column++) {
                    covariance.block(rowOffset, columnOffset, dimensions[row], dimensions[column]) =
                            map.covariance.block(keyOffsets[row], keyOffsets[column], dimensions[row], dimensions[column]);
                    columnOffset += dimensions[column];
                }
                rowOffset += dimensions[row];
            }
            mapPrior.factors.push_back(createJointPrior(mapKeys, mapPrior.values, covariance));
            prior = std::move(mapPrior);
        }
        estimates = prior.values;
        calculatePriorCovariances();
    }

    EstimatedQuantities::EstimatedQuantities(const LocalizerConfig &config, CarryOver carryOver) : config(config) {
        addVariableKeys();
        // The config prior is always made, since it also records the configured prior standard deviations the report compares with.
        // A carry-over from a graph with other variables (the config changed, as when the map is frozen) does not apply.
        prior = createConfigPrior();
        startValues = prior.values;
        if (haveSameKeys(carryOver.prior.values, keys)) {
            prior = std::move(carryOver.prior);
            startValues = std::move(carryOver.startValues);
        }
        tagStatistics = std::move(carryOver.tagStatistics);
        dataStartTimeSeconds = carryOver.dataStartTimeSeconds;
        estimates = prior.values;
        calculatePriorCovariances();
    }

    bool EstimatedQuantities::hasVariables() const {
        return !keys.empty();
    }

    const gtsam::KeyVector &EstimatedQuantities::getKeys() const {
        return keys;
    }

    void EstimatedQuantities::addTo(gtsam::NonlinearFactorGraph &factors, gtsam::Values &values,
                                    gtsam::FixedLagSmoother::KeyTimestampMap &timestamps, double timeSeconds) const {
        factors.push_back(prior.factors);
        values.insert(prior.values);
        for (const gtsam::Key key : keys)
            timestamps[key] = timeSeconds;
    }

    void EstimatedQuantities::readEstimates(const gtsam::ISAM2 &isam) {
        if (!keys.empty())
            estimates = isam.calculateEstimate(keys);
    }

    gtsam::Pose3 EstimatedQuantities::getTagPose(int tagID) const {
        return isTagVariable(tagID) ? estimates.at<gtsam::Pose3>(getTagKey(tagID)) : config.tags.at(tagID).fieldToTag;
    }

    gtsam::Pose3 EstimatedQuantities::getMount(int cameraID) const {
        const CameraConfig &camera = config.cameras.at(cameraID);
        return camera.mountMode == EstimationMode::ESTIMATED ? estimates.at<gtsam::Pose3>(getMountKey(cameraID)) : camera.robotToCamera;
    }

    CameraModel::Intrinsics EstimatedQuantities::getIntrinsics(int cameraID) const {
        const CameraConfig &camera = config.cameras.at(cameraID);
        return camera.intrinsicsMode == EstimationMode::ESTIMATED ? estimates.at<CameraModel::Intrinsics>(getIntrinsicsKey(cameraID)) : camera.intrinsics;
    }

    double EstimatedQuantities::getTimeOffsetSeconds(int cameraID) const {
        const CameraConfig &camera = config.cameras.at(cameraID);
        return camera.timeOffsetMode == EstimationMode::ESTIMATED ? estimates.at<double>(getTimeOffsetKey(cameraID)) : camera.timeOffsetSeconds;
    }

    double EstimatedQuantities::getOdometryScale() const {
        return config.odometryScaleMode == EstimationMode::ESTIMATED ? estimates.at<double>(ODOMETRY_SCALE_KEY) : config.odometryScale;
    }

    FactorSlot<gtsam::Pose3> EstimatedQuantities::getTagSlot(int tagID) const {
        return isTagVariable(tagID) ? FactorSlot<gtsam::Pose3>::variable(getTagKey(tagID)) : FactorSlot<gtsam::Pose3>::constant(getTagPose(tagID));
    }

    void EstimatedQuantities::addRelinearizeThresholds(double defaultThreshold, gtsam::ISAM2ThresholdMap &thresholds) {
        for (const gtsam::Key key : {getTagKey(0), getMountKey(0)})
            thresholds[static_cast<char>(gtsam::Symbol(key).chr())] = gtsam::Vector6::Constant(POSE_RELINEARIZE_THRESHOLD);
        thresholds[static_cast<char>(gtsam::Symbol(getIntrinsicsKey(0)).chr())] =
                gtsam::Vector::Constant(CameraModel::INTRINSICS_DIMENSION, defaultThreshold);
        for (const gtsam::Key key : {getTimeOffsetKey(0), ODOMETRY_SCALE_KEY})
            thresholds[static_cast<char>(gtsam::Symbol(key).chr())] = gtsam::Vector1::Constant(defaultThreshold);
    }

    FactorSlot<gtsam::Pose3> EstimatedQuantities::getMountSlot(int cameraID) const {
        return config.cameras.at(cameraID).mountMode == EstimationMode::ESTIMATED ? FactorSlot<gtsam::Pose3>::variable(getMountKey(cameraID))
                                                                                 : FactorSlot<gtsam::Pose3>::constant(getMount(cameraID));
    }

    FactorSlot<CameraModel::Intrinsics> EstimatedQuantities::getIntrinsicsSlot(int cameraID) const {
        return config.cameras.at(cameraID).intrinsicsMode == EstimationMode::ESTIMATED
               ? FactorSlot<CameraModel::Intrinsics>::variable(getIntrinsicsKey(cameraID))
               : FactorSlot<CameraModel::Intrinsics>::constant(getIntrinsics(cameraID));
    }

    FactorSlot<double> EstimatedQuantities::getTimeOffsetSlot(int cameraID) const {
        return config.cameras.at(cameraID).timeOffsetMode == EstimationMode::ESTIMATED ? FactorSlot<double>::variable(getTimeOffsetKey(cameraID))
                                                                                      : FactorSlot<double>::constant(getTimeOffsetSeconds(cameraID));
    }

    std::optional<gtsam::Key> EstimatedQuantities::getOdometryScaleKey() const {
        if (config.odometryScaleMode != EstimationMode::ESTIMATED)
            return std::nullopt;
        return ODOMETRY_SCALE_KEY;
    }

    const gtsam::Matrix &EstimatedQuantities::getCovariance(gtsam::Key key) const {
        const auto cachedEntry = smootherCovariances.find(key);
        return cachedEntry != smootherCovariances.end() ? cachedEntry->second : priorCovariances.at(key);
    }

    void EstimatedQuantities::updateCovariances(const gtsam::ISAM2 &isam) {
        if (keys.empty())
            return;
        for (auto &[key, covariance] : BayesTreeCovariance::calculateMarginalCovariances(isam, keys))
            smootherCovariances[key] = std::move(covariance);
    }

    void EstimatedQuantities::recordTagObservation(int tagID, double timeSeconds, double distanceMeters, double viewAngleRadians,
                                                   double squaredPixelErrorSum, int pixelValueCount) {
        if (!dataStartTimeSeconds.has_value())
            dataStartTimeSeconds = timeSeconds;
        TagStatisticsAccumulator &accumulator = tagStatistics[tagID];
        TagObservationStatistics &statistics = accumulator.statistics;
        if (statistics.frameCount == 0) {
            statistics.minimumDistanceMeters = statistics.maximumDistanceMeters = distanceMeters;
            statistics.minimumViewAngleRadians = statistics.maximumViewAngleRadians = viewAngleRadians;
        }
        statistics.frameCount++;
        statistics.minimumDistanceMeters = std::min(statistics.minimumDistanceMeters, distanceMeters);
        statistics.maximumDistanceMeters = std::max(statistics.maximumDistanceMeters, distanceMeters);
        statistics.minimumViewAngleRadians = std::min(statistics.minimumViewAngleRadians, viewAngleRadians);
        statistics.maximumViewAngleRadians = std::max(statistics.maximumViewAngleRadians, viewAngleRadians);
        accumulator.squaredPixelErrorSum += squaredPixelErrorSum;
        accumulator.pixelValueCount += pixelValueCount;
        statistics.rmsPixelError = std::sqrt(accumulator.squaredPixelErrorSum / accumulator.pixelValueCount);
    }

    EstimatedQuantities::CarryOver EstimatedQuantities::createCarryOver(const gtsam::ISAM2 *isam) const {
        CarryOver carryOver;
        carryOver.startValues = startValues;
        carryOver.tagStatistics = tagStatistics;
        carryOver.dataStartTimeSeconds = dataStartTimeSeconds;
        if (!isInSmoother(isam)) {
            carryOver.prior = prior;
            return carryOver;
        }

        for (const gtsam::Key key : keys)
            carryOver.prior.values.insert(key, estimates.at(key));
        carryOver.prior.factors.push_back(createJointPrior(keys, carryOver.prior.values, calculateJointCovariance(*isam)));
        return carryOver;
    }

    MapState EstimatedQuantities::createMapState(const gtsam::ISAM2 *isam, double timeSeconds) const {
        MapState map;
        for (const auto &[tagID, tag] : config.tags)
            map.tags[tagID] = {getTagPose(tagID), tag.sizeMeters};
        for (const auto &[cameraID, camera] : config.cameras)
            map.cameras[cameraID] = {getMount(cameraID), getIntrinsics(cameraID), getTimeOffsetSeconds(cameraID)};
        map.odometryScale = getOdometryScale();
        map.tagEstimation = config.tagEstimation;
        map.startTimeSeconds = dataStartTimeSeconds.value_or(timeSeconds);
        map.endTimeSeconds = timeSeconds;

        std::vector<double> priorSigmas;
        for (const gtsam::Key key : keys) {
            map.estimatedQuantities.emplace_back(getKind(key), static_cast<int>(gtsam::Symbol(key).index()));
            const gtsam::Vector &sigmas = configPriorStandardDeviations.at(key);
            priorSigmas.insert(priorSigmas.end(), sigmas.data(), sigmas.data() + sigmas.size());
        }
        map.priorStandardDeviations = Eigen::Map<const gtsam::Vector>(priorSigmas.data(), static_cast<Eigen::Index>(priorSigmas.size()));
        map.covariance = isInSmoother(isam) ? calculateJointCovariance(*isam) : priorJointCovariance;
        return map;
    }

    bool EstimatedQuantities::isInSmoother(const gtsam::ISAM2 *isam) const {
        return isam != nullptr && !keys.empty() && isam->getLinearizationPoint().exists(keys.front());
    }

    MapState EstimatedQuantities::createMapState(const gtsam::Values &solution, const gtsam::JointMarginal &marginal, double timeSeconds) const {
        EstimatedQuantities solved = *this;
        for (const gtsam::Key key : keys)
            solved.estimates.update(key, solution.at(key));
        MapState map = solved.createMapState(nullptr, timeSeconds);
        map.covariance = assembleJointCovariance(marginal);
        return map;
    }

    gtsam::Matrix EstimatedQuantities::calculateJointCovariance(const gtsam::ISAM2 &isam) const {
        return BayesTreeCovariance::calculateJointCovariance(isam, keys);
    }

    gtsam::Matrix EstimatedQuantities::assembleJointCovariance(const gtsam::JointMarginal &jointMarginal) const {
        std::vector<size_t> offsets;
        size_t dimension = 0;
        for (const gtsam::Key key : keys) {
            offsets.push_back(dimension);
            dimension += estimates.at(key).dim();
        }

        gtsam::Matrix covariance(dimension, dimension);
        for (size_t row = 0; row < keys.size(); row++)
            for (size_t column = 0; column < keys.size(); column++)
                covariance.block(offsets[row], offsets[column], estimates.at(keys[row]).dim(), estimates.at(keys[column]).dim()) =
                        jointMarginal(keys[row], keys[column]);
        return covariance;
    }

    /**
     * A Gaussian prior on all the keys together, from their joint covariance: a linear factor R * delta = 0 with R^T R the information
     * matrix, held at the given values (GTSAM's LinearContainerFactor, which is what the fixed-lag smoother uses for its own marginals).
     * <p>
     * The quantities' variances differ by many orders of magnitude (a time offset's 1e-8 s^2 beside a focal length's 25 px^2), so the
     * covariance is factored as a correlation matrix: C = D Sigma D with D the inverse standard deviations, C = L L^T, and R = L^-1 D.
     * The information matrix is never formed, which would square the condition number.
     * <p>
     * A covariance that rounding left slightly short of positive definite gets a tiny diagonal added to its correlations, a bit more
     * each try, so every quantity's variance grows by the same fraction and a small one is not swamped by a large one's. A variance that
     * is zero or below is raised to that fraction of the largest variance first. As a last resort the correlations are dropped, which
     * keeps each quantity's own uncertainty, so a rebuild faults the localizer only over a variance that is still not positive then.
     */
    gtsam::NonlinearFactor::shared_ptr EstimatedQuantities::createJointPrior(const gtsam::KeyVector &priorKeys, const gtsam::Values &values,
                                                                             const gtsam::Matrix &covariance) {
        const gtsam::Matrix symmetricCovariance = (covariance + covariance.transpose()) / 2;
        const double largestVariance = covariance.rows() > 0 ? symmetricCovariance.diagonal().cwiseAbs().maxCoeff() : 0.0;
        std::optional<gtsam::Matrix> squareRootInformation;
        for (const double jitter : {0.0, 1e-12, 1e-9, 1e-6}) {
            const gtsam::Vector variances = (symmetricCovariance.diagonal().array() > 0)
                    .select(symmetricCovariance.diagonal(), jitter * largestVariance);
            if (!variances.allFinite() || !(variances.minCoeff() > 0))
                continue;
            const gtsam::Vector inverseStandardDeviations = variances.cwiseSqrt().cwiseInverse();
            gtsam::Matrix correlation = inverseStandardDeviations.asDiagonal() * symmetricCovariance * inverseStandardDeviations.asDiagonal();
            correlation.diagonal().setConstant(1.0 + jitter);
            const Eigen::LLT<gtsam::Matrix> cholesky(correlation);
            if (cholesky.info() != Eigen::Success)
                continue;
            gtsam::Matrix root = inverseStandardDeviations.asDiagonal();
            cholesky.matrixL().solveInPlace(root);
            if (root.allFinite()) {
                squareRootInformation = std::move(root);
                break;
            }
        }
        if (!squareRootInformation.has_value()) {
            if (covariance.rows() > 0 && !(symmetricCovariance.diagonal().minCoeff() > 0))
                throw std::runtime_error("The covariance of the estimated quantities has a variance that is not positive");
            squareRootInformation = gtsam::Matrix(symmetricCovariance.diagonal().cwiseSqrt().cwiseInverse().asDiagonal());
        }

        std::vector<std::pair<gtsam::Key, gtsam::Matrix>> terms;
        size_t offset = 0;
        for (const gtsam::Key key : priorKeys) {
            const size_t dimension = values.at(key).dim();
            terms.emplace_back(key, squareRootInformation->middleCols(offset, dimension));
            offset += dimension;
        }
        const gtsam::JacobianFactor jointFactor(terms, gtsam::Vector::Zero(covariance.rows()));
        return std::make_shared<gtsam::LinearContainerFactor>(jointFactor, values);
    }

    EstimationReport EstimatedQuantities::createReport(double timeSeconds) const {
        EstimationReport report;
        report.timeSeconds = timeSeconds;
        for (const gtsam::Key key : keys)
            report.quantities.push_back(createQuantityEstimate(key, getCovariance(key)));
        for (const auto &[tagID, accumulator] : tagStatistics)
            report.tagStatistics[tagID] = accumulator.statistics;
        return report;
    }

    void EstimatedQuantities::addVariableKeys() {
        if (config.tagEstimation.mode == EstimationMode::ESTIMATED)
            for (const auto &[tagID, tag] : config.tags)
                if (isTagVariable(tagID))
                    keys.push_back(getTagKey(tagID));
        for (const auto &[cameraID, camera] : config.cameras) {
            if (camera.mountMode == EstimationMode::ESTIMATED)
                keys.push_back(getMountKey(cameraID));
            if (camera.intrinsicsMode == EstimationMode::ESTIMATED)
                keys.push_back(getIntrinsicsKey(cameraID));
            if (camera.timeOffsetMode == EstimationMode::ESTIMATED)
                keys.push_back(getTimeOffsetKey(cameraID));
        }
        if (config.odometryScaleMode == EstimationMode::ESTIMATED)
            keys.push_back(ODOMETRY_SCALE_KEY);
    }

    EstimatedQuantities::Prior EstimatedQuantities::createConfigPrior() {
        Prior configPrior;
        for (const gtsam::Key key : keys)
            addConfigPrior(key, configPrior);
        return configPrior;
    }

    void EstimatedQuantities::addConfigPrior(gtsam::Key key, Prior &configPrior) {
        const TagEstimationConfig &tagEstimation = config.tagEstimation;
        const int id = static_cast<int>(gtsam::Symbol(key).index());
        gtsam::Vector sigmas;
        switch (getKind(key)) {
            case QuantityKind::TAG_POSE: {
                const gtsam::Pose3 &fieldToTag = config.tags.at(id).fieldToTag;
                const double angle = tagEstimation.priorAngleStandardDeviationRadians, position = tagEstimation.priorPositionStandardDeviationMeters;
                sigmas = (gtsam::Vector6() << angle, angle, angle, position, position, position).finished();
                configPrior.values.insert(key, fieldToTag);
                configPrior.factors.addPrior(key, fieldToTag, gtsam::noiseModel::Diagonal::Sigmas(sigmas));
                // A variable reference tag holds only its x, y and yaw (ReferenceTagHold::PLANAR_POSE). Held fully, it is a constant and
                // has no key.
                if (tagEstimation.gauge == TagGauge::REFERENCE_TAG && id == tagEstimation.referenceTagID)
                    configPrior.factors.emplace_shared<FieldPlanarPriorFactor>(key, fieldToTag, tagEstimation.referenceTagHoldStandardDeviation,
                                                                                tagEstimation.referenceTagHoldStandardDeviation);
                break;
            }
            case QuantityKind::CAMERA_MOUNT: {
                const CameraConfig &camera = config.cameras.at(id);
                sigmas = toPoseSigmas(camera.mountPriorStandardDeviations);
                configPrior.values.insert(key, camera.robotToCamera);
                configPrior.factors.addPrior(key, camera.robotToCamera, gtsam::noiseModel::Diagonal::Sigmas(sigmas));
                break;
            }
            case QuantityKind::CAMERA_INTRINSICS: {
                const CameraConfig &camera = config.cameras.at(id);
                sigmas = camera.intrinsicsPriorStandardDeviations;
                configPrior.values.insert(key, camera.intrinsics);
                configPrior.factors.addPrior(key, camera.intrinsics, gtsam::noiseModel::Diagonal::Sigmas(sigmas));
                break;
            }
            case QuantityKind::CAMERA_TIME_OFFSET: {
                const CameraConfig &camera = config.cameras.at(id);
                sigmas = gtsam::Vector1(camera.timeOffsetPriorStandardDeviationSeconds);
                configPrior.values.insert(key, camera.timeOffsetSeconds);
                configPrior.factors.addPrior(key, camera.timeOffsetSeconds, gtsam::noiseModel::Isotropic::Sigma(1, sigmas(0)));
                break;
            }
            default: {
                sigmas = gtsam::Vector1(config.odometryScalePriorStandardDeviation);
                configPrior.values.insert(key, config.odometryScale);
                configPrior.factors.addPrior(key, config.odometryScale, gtsam::noiseModel::Isotropic::Sigma(1, sigmas(0)));
                break;
            }
        }
        configPriorStandardDeviations[key] = sigmas;
    }

    void EstimatedQuantities::calculatePriorCovariances() {
        priorCovariances.clear();
        smootherCovariances.clear();
        if (keys.empty())
            return;

        const gtsam::GaussianFactorGraph::shared_ptr linearPrior = prior.factors.linearize(prior.values);
        const gtsam::Matrix information = linearPrior->hessian(gtsam::Ordering(keys)).first;
        priorJointCovariance = information.ldlt().solve(gtsam::Matrix::Identity(information.rows(), information.cols()));
        size_t offset = 0;
        for (const gtsam::Key key : keys) {
            const size_t dimension = prior.values.at(key).dim();
            priorCovariances[key] = priorJointCovariance.block(offset, offset, dimension, dimension);
            offset += dimension;
        }
    }

    void EstimatedQuantities::startFrom(CarryOver carryOver) {
        if (!haveSameKeys(carryOver.prior.values, keys))
            return;
        prior = std::move(carryOver.prior);
        estimates = prior.values;
        calculatePriorCovariances();
    }

    bool EstimatedQuantities::isTagVariable(int tagID) const {
        const TagEstimationConfig &tagEstimation = config.tagEstimation;
        if (tagEstimation.mode != EstimationMode::ESTIMATED || config.tags.count(tagID) == 0)
            return false;
        return !(tagEstimation.gauge == TagGauge::REFERENCE_TAG && tagID == tagEstimation.referenceTagID &&
                 tagEstimation.referenceTagHold == ReferenceTagHold::FULL_POSE);
    }

    QuantityEstimate EstimatedQuantities::createQuantityEstimate(gtsam::Key key, const gtsam::Matrix &covariance) const {
        QuantityEstimate estimate;
        estimate.kind = getKind(key);
        estimate.id = static_cast<int>(gtsam::Symbol(key).index());
        estimate.value = toValueVector(key, estimates);
        estimate.startValue = toValueVector(key, startValues);
        const gtsam::Vector &priorSigmas = configPriorStandardDeviations.at(key);
        for (Eigen::Index i = 0; i < covariance.rows(); i++) {
            const double standardDeviation = std::sqrt(std::max(covariance(i, i), 0.0));
            estimate.standardDeviations.push_back(standardDeviation);
            estimate.priorStandardDeviations.push_back(priorSigmas(i));
            if (standardDeviation < TIGHTENED_RATIO * priorSigmas(i))
                estimate.isTightened = true;
        }
        return estimate;
    }
}
