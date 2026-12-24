#include "Calibration.h"

#include <algorithm>
#include <cmath>

namespace gtsamlocalizer::tools {
    namespace {
        /** The localizer's ratio for tightened: some standard deviation below this fraction of its prior's. */
        constexpr double TIGHTENED_RATIO = 0.5;
        /** A window for the whole segment reaches this much further back than its first step. */
        constexpr double WHOLE_SEGMENT_MARGIN_SECONDS = 5;
    }

    Estimate combineEstimates(const std::vector<Estimate> &estimates) {
        gtsam::Matrix information = gtsam::Matrix::Zero(estimates.front().covariance.rows(), estimates.front().covariance.cols());
        gtsam::Vector weightedSum = gtsam::Vector::Zero(estimates.front().value.size());
        for (const Estimate &estimate : estimates) {
            const gtsam::Matrix estimateInformation = estimate.covariance.inverse();
            information += estimateInformation;
            weightedSum += estimateInformation * estimate.value;
        }
        Estimate combined;
        combined.covariance = information.inverse();
        combined.value = combined.covariance * weightedSum;
        combined.priorStandardDeviations = estimates.front().priorStandardDeviations;
        return combined;
    }

    std::pair<gtsam::Pose3, Estimate> combinePoses(const std::vector<std::pair<gtsam::Pose3, Estimate>> &poses) {
        const gtsam::Pose3 &reference = poses.front().first;
        std::vector<Estimate> localEstimates;
        for (const auto &[pose, estimate] : poses) {
            Estimate local = estimate;
            local.value = reference.localCoordinates(pose);
            localEstimates.push_back(local);
        }
        Estimate combined = combineEstimates(localEstimates);
        const gtsam::Pose3 combinedPose = reference.retract(combined.value);
        combined.value = gtsam::Vector::Zero(6);
        return {combinedPose, combined};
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
}
