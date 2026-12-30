#include "Calibration.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <Eigen/Eigenvalues>

namespace gtsamlocalizer::tools {
    namespace {
        /** The localizer's ratio for tightened: some standard deviation below this fraction of its prior's. */
        constexpr double TIGHTENED_RATIO = 0.5;
        /** A window for the whole segment reaches this much further back than its first step. */
        constexpr double WHOLE_SEGMENT_MARGIN_SECONDS = 5;
        /**
         * A direction counts as told by the data when the data's information along it is at least this fraction of the prior's (the
         * posterior's variance at most half the prior's); along the others, an estimate is mostly its prior, and the data's small share
         * of it is lost in the rounding of a difference of nearly equal informations.
         */
        constexpr double MINIMUM_DATA_INFORMATION_RATIO = 1;

        gtsam::Matrix invertSymmetric(const gtsam::Matrix &matrix) {
            const gtsam::Matrix inverse = matrix.ldlt().solve(gtsam::Matrix::Identity(matrix.rows(), matrix.cols()));
            return (inverse + inverse.transpose()) / 2;
        }

        bool hasPrior(const Estimate &estimate, Eigen::Index dimension) {
            return estimate.priorValue.size() == dimension && estimate.priorStandardDeviations.size() == dimension &&
                   estimate.priorValue.allFinite() && (estimate.priorStandardDeviations.array() > 0).all() &&
                   estimate.priorStandardDeviations.allFinite();
        }

        gtsam::Vector getPriorPrecision(const Estimate &estimate) {
            return estimate.priorStandardDeviations.array().square().inverse().matrix();
        }

        /**
         * @return the information with every eigenvalue, in the coordinates whitened by the prior, at least 1: the data can only add to the
         * prior's information, so less is rounding
         */
        gtsam::Matrix keepAtLeastPrior(const gtsam::Matrix &information, const gtsam::Vector &priorPrecision) {
            const gtsam::Vector scale = priorPrecision.cwiseSqrt().cwiseInverse();
            const gtsam::Matrix whitened = scale.asDiagonal() * information * scale.asDiagonal();
            const Eigen::SelfAdjointEigenSolver<gtsam::Matrix> solver((whitened + whitened.transpose()) / 2);
            const gtsam::Vector eigenvalues = solver.eigenvalues().cwiseMax(1.0);
            const gtsam::Matrix clamped = solver.eigenvectors() * eigenvalues.asDiagonal() * solver.eigenvectors().transpose();
            return scale.cwiseInverse().asDiagonal() * clamped * scale.cwiseInverse().asDiagonal();
        }
    }

    Estimate combineEstimates(const std::vector<Estimate> &estimates) {
        const Eigen::Index dimension = estimates.front().value.size();
        const bool hasSharedPrior = estimates.size() > 1 && std::all_of(estimates.begin(), estimates.end(), [&](const Estimate &estimate) {
            return hasPrior(estimate, dimension);
        });
        gtsam::Matrix information = gtsam::Matrix::Zero(dimension, dimension);
        gtsam::Vector informationVector = gtsam::Vector::Zero(dimension);
        gtsam::Vector priorPrecisionSum = gtsam::Vector::Zero(dimension), priorInformationVectorSum = gtsam::Vector::Zero(dimension);
        for (const Estimate &estimate : estimates) {
            const gtsam::Matrix estimateInformation = invertSymmetric(estimate.covariance);
            information += estimateInformation;
            informationVector += estimateInformation * estimate.value;
            if (hasSharedPrior) {
                const gtsam::Vector precision = getPriorPrecision(estimate);
                priorPrecisionSum += precision;
                priorInformationVectorSum += precision.cwiseProduct(estimate.priorValue);
            }
        }
        Estimate combined;
        combined.priorStandardDeviations = estimates.front().priorStandardDeviations;
        if (estimates.size() == 1) {
            combined.priorValue = estimates.front().priorValue;
            combined.priorPose = estimates.front().priorPose;
        }
        if (hasSharedPrior) {
            const double count = static_cast<double>(estimates.size());
            // Each estimate holds the prior once; all but one of them come out, which leaves the priors' average.
            information -= gtsam::Matrix(((count - 1) / count * priorPrecisionSum).asDiagonal());
            informationVector -= (count - 1) / count * priorInformationVectorSum;
            const gtsam::Vector averagePrecision = priorPrecisionSum / count;
            information = keepAtLeastPrior(information, averagePrecision);
            combined.priorStandardDeviations = averagePrecision.cwiseSqrt().cwiseInverse();
            combined.priorValue = priorInformationVectorSum.cwiseQuotient(priorPrecisionSum);
        }
        combined.covariance = invertSymmetric(information);
        combined.value = combined.covariance * informationVector;
        return combined;
    }

    std::pair<gtsam::Pose3, Estimate> combinePoses(const std::vector<std::pair<gtsam::Pose3, Estimate>> &poses) {
        const gtsam::Pose3 &reference = poses.front().first;
        std::vector<Estimate> localEstimates;
        for (const auto &[pose, estimate] : poses) {
            Estimate local = estimate;
            local.value = reference.localCoordinates(pose);
            local.priorValue = estimate.priorPose.has_value() ? gtsam::Vector(reference.localCoordinates(estimate.priorPose.value())) : gtsam::Vector();
            local.priorPose.reset();
            localEstimates.push_back(local);
        }
        Estimate combined = combineEstimates(localEstimates);
        const gtsam::Pose3 combinedPose = reference.retract(combined.value);
        combined.value = gtsam::Vector::Zero(6);
        if (combined.priorValue.size() == 6)
            combined.priorPose = reference.retract(combined.priorValue);
        combined.priorValue = gtsam::Vector();
        return {combinedPose, combined};
    }

    DataInformation findDataInformation(const std::vector<Estimate> &estimates) {
        DataInformation data;
        if (estimates.empty())
            return data;
        const Eigen::Index dimension = estimates.front().value.size();
        data.hasPriors = std::all_of(estimates.begin(), estimates.end(), [&](const Estimate &estimate) {
            return hasPrior(estimate, dimension);
        });
        if (!data.hasPriors)
            return data;
        gtsam::Vector averagePrecision = gtsam::Vector::Zero(dimension);
        for (const Estimate &estimate : estimates)
            averagePrecision += getPriorPrecision(estimate) / static_cast<double>(estimates.size());
        const gtsam::Vector scale = averagePrecision.cwiseSqrt().cwiseInverse();
        for (const Estimate &estimate : estimates) {
            const gtsam::Matrix posteriorInformation = invertSymmetric(estimate.covariance);
            const gtsam::Vector precision = getPriorPrecision(estimate);
            const gtsam::Matrix dataInformation = scale.asDiagonal() * (posteriorInformation - gtsam::Matrix(precision.asDiagonal())) *
                                                  scale.asDiagonal();
            const gtsam::Vector dataInformationVector = scale.asDiagonal() * (posteriorInformation * estimate.value -
                                                                              precision.cwiseProduct(estimate.priorValue));
            // Only the directions the data told, at least as much as the prior did.
            const Eigen::SelfAdjointEigenSolver<gtsam::Matrix> solver((dataInformation + dataInformation.transpose()) / 2);
            gtsam::Matrix kept = gtsam::Matrix::Zero(dimension, dimension);
            gtsam::Vector keptVector = gtsam::Vector::Zero(dimension);
            for (Eigen::Index i = 0; i < dimension; i++) {
                if (!(solver.eigenvalues()(i) >= MINIMUM_DATA_INFORMATION_RATIO))
                    continue;
                const gtsam::Vector direction = solver.eigenvectors().col(i);
                kept += solver.eigenvalues()(i) * direction * direction.transpose();
                keptVector += direction * direction.dot(dataInformationVector);
            }
            data.information.push_back(kept);
            data.informationVectors.push_back(keptVector);
        }
        return data;
    }

    std::vector<QuantityEstimate> collectQuantityEstimates(const MapState &map, const LocalizerConfig &runConfig) {
        std::vector<QuantityEstimate> estimates;
        for (const auto &[kind, id] : map.estimatedQuantities) {
            const std::optional<gtsam::Matrix> covariance = findCovariance(map, kind, id);
            const std::optional<gtsam::Vector> priorStandardDeviations = findPriorStandardDeviations(map, kind, id);
            if (!covariance.has_value() || !priorStandardDeviations.has_value())
                continue;
            QuantityEstimate quantity;
            quantity.kind = kind;
            quantity.id = id;
            quantity.estimate.covariance = covariance.value();
            quantity.estimate.priorStandardDeviations = priorStandardDeviations.value();
            if (kind == QuantityKind::TAG_POSE) {
                const auto tag = map.tags.find(id);
                if (tag == map.tags.end())
                    continue;
                quantity.pose = tag->second.fieldToTag;
                quantity.estimate.value = gtsam::Vector::Zero(6);
                const auto configTag = runConfig.tags.find(id);
                if (configTag != runConfig.tags.end())
                    quantity.estimate.priorPose = configTag->second.fieldToTag;
            } else if (kind == QuantityKind::CAMERA_MOUNT || kind == QuantityKind::CAMERA_TIME_OFFSET || kind == QuantityKind::CAMERA_INTRINSICS) {
                const auto camera = map.cameras.find(id);
                if (camera == map.cameras.end())
                    continue;
                const auto configCamera = runConfig.cameras.find(id);
                const bool hasConfigCamera = configCamera != runConfig.cameras.end();
                if (kind == QuantityKind::CAMERA_MOUNT) {
                    quantity.pose = camera->second.robotToCamera;
                    quantity.estimate.value = gtsam::Vector::Zero(6);
                    if (hasConfigCamera)
                        quantity.estimate.priorPose = configCamera->second.robotToCamera;
                } else if (kind == QuantityKind::CAMERA_TIME_OFFSET) {
                    quantity.estimate.value = gtsam::Vector1(camera->second.timeOffsetSeconds);
                    if (hasConfigCamera)
                        quantity.estimate.priorValue = gtsam::Vector1(configCamera->second.timeOffsetSeconds);
                } else {
                    quantity.estimate.value = camera->second.intrinsics;
                    if (hasConfigCamera)
                        quantity.estimate.priorValue = configCamera->second.intrinsics;
                }
            } else {
                continue;
            }
            estimates.push_back(quantity);
        }
        return estimates;
    }

    double getLagSeconds(const CalibrationSettings &settings, const LogSegment &segment) {
        if (settings.lagSeconds.has_value())
            return settings.lagSeconds.value();
        double firstTimeSeconds = INFINITY, lastTimeSeconds = -INFINITY;
        for (const CycleBatch &batch : segment.batches) {
            for (const OdometryStep &step : batch.odometry) {
                firstTimeSeconds = std::min(firstTimeSeconds, step.startTimeSeconds);
                lastTimeSeconds = std::max(lastTimeSeconds, step.endTimeSeconds);
            }
        }
        return lastTimeSeconds > firstTimeSeconds ? lastTimeSeconds - firstTimeSeconds + WHOLE_SEGMENT_MARGIN_SECONDS : WHOLE_SEGMENT_MARGIN_SECONDS;
    }

    std::optional<gtsam::Matrix> findCovariance(const MapState &map, QuantityKind kind, int id) {
        int offset = 0;
        for (const auto &[estimatedKind, estimatedID] : map.estimatedQuantities) {
            const int dimension = MapState::getDimension(estimatedKind);
            if (estimatedKind == kind && estimatedID == id && offset + dimension <= map.covariance.rows())
                return gtsam::Matrix(map.covariance.block(offset, offset, dimension, dimension));
            offset += dimension;
        }
        return std::nullopt;
    }

    std::optional<gtsam::Vector> findPriorStandardDeviations(const MapState &map, QuantityKind kind, int id) {
        int offset = 0;
        for (const auto &[estimatedKind, estimatedID] : map.estimatedQuantities) {
            const int dimension = MapState::getDimension(estimatedKind);
            if (estimatedKind == kind && estimatedID == id && offset + dimension <= map.priorStandardDeviations.size())
                return gtsam::Vector(map.priorStandardDeviations.segment(offset, dimension));
            offset += dimension;
        }
        return std::nullopt;
    }

    bool isTightened(const gtsam::Matrix &covariance, const gtsam::Vector &priorStandardDeviations) {
        for (Eigen::Index i = 0; i < covariance.rows() && i < priorStandardDeviations.size(); i++)
            if (std::sqrt(std::max(0.0, covariance(i, i))) < TIGHTENED_RATIO * priorStandardDeviations(i))
                return true;
        return false;
    }

    gtsam::Vector toTangentStandardDeviations(const PoseStandardDeviations &standardDeviations) {
        gtsam::Vector tangent(6);
        tangent << standardDeviations.roll, standardDeviations.pitch, standardDeviations.yaw, standardDeviations.x, standardDeviations.y,
                standardDeviations.z;
        return tangent;
    }

    nlohmann::json toJson(const gtsam::Pose3 &pose) {
        return {{"x", pose.x()}, {"y", pose.y()}, {"z", pose.z()}, {"roll", pose.rotation().roll()}, {"pitch", pose.rotation().pitch()},
                {"yaw", pose.rotation().yaw()}};
    }

    std::optional<gtsam::Pose3> readPoseJson(const nlohmann::json &json) {
        if (!json.is_object())
            return std::nullopt;
        for (const char *name : {"x", "y", "z", "roll", "pitch", "yaw"})
            if (!json.contains(name) || !json.at(name).is_number())
                return std::nullopt;
        return gtsam::Pose3(gtsam::Rot3::Ypr(json.at("yaw").get<double>(), json.at("pitch").get<double>(), json.at("roll").get<double>()),
                            gtsam::Point3(json.at("x").get<double>(), json.at("y").get<double>(), json.at("z").get<double>()));
    }

    bool isSameFieldCenter(const gtsam::Pose2 &first, const gtsam::Pose2 &second) {
        constexpr double MAXIMUM_DISTANCE_METERS = 0.5, MAXIMUM_ANGLE_RADIANS = 0.1;
        const gtsam::Pose2 difference = first.between(second);
        return difference.translation().norm() < MAXIMUM_DISTANCE_METERS && std::abs(difference.theta()) < MAXIMUM_ANGLE_RADIANS;
    }

    std::string formatFieldCenter(const gtsam::Pose2 &fieldCenter) {
        constexpr double DEGREES_PER_RADIAN = 180 / 3.14159265358979323846;
        char text[96];
        std::snprintf(text, sizeof(text), "(%.2f, %.2f) m, %.0f deg", fieldCenter.x(), fieldCenter.y(),
                      fieldCenter.theta() * DEGREES_PER_RADIAN);
        return text;
    }
}
