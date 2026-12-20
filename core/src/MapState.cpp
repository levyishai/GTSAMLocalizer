#include "frcgtsamlocalizer/MapState.h"

#include <Eigen/Cholesky>

#include <set>

namespace frcgtsamlocalizer {
    int MapState::getDimension(QuantityKind kind) {
        switch (kind) {
            case QuantityKind::TAG_POSE:
            case QuantityKind::CAMERA_MOUNT:
                return 6;
            case QuantityKind::CAMERA_INTRINSICS:
                return CameraModel::INTRINSICS_DIMENSION;
            default:
                return 1;
        }
    }

    std::string MapState::findError() const {
        for (const auto &[tagID, tag] : tags)
            if (tagID < 0 || !(tag.sizeMeters > 0))
                return "tag " + std::to_string(tagID) + " needs a non-negative ID and a size";
        for (const auto &[cameraID, camera] : cameras)
            if (cameraID < 0)
                return "camera IDs must not be negative";
        if (!(odometryScale > 0))
            return "the odometry scale must be positive";

        int dimension = 0;
        std::set<std::pair<QuantityKind, int>> seenQuantities;
        for (const auto &[kind, id] : estimatedQuantities) {
            const bool isTag = kind == QuantityKind::TAG_POSE, isScale = kind == QuantityKind::ODOMETRY_SCALE;
            if ((isTag && tags.count(id) == 0) || (!isTag && !isScale && cameras.count(id) == 0))
                return "an estimated quantity's tag or camera is not in the map";
            if (!seenQuantities.insert({kind, id}).second)
                return "a quantity is listed as estimated twice";
            dimension += getDimension(kind);
            if (dimension > MAXIMUM_ESTIMATED_DIMENSION)
                return "too many estimated quantities";
        }
        if (covariance.rows() != dimension || covariance.cols() != dimension || priorStandardDeviations.size() != dimension)
            return "the covariance and prior standard deviations do not match the estimated quantities";
        if (!covariance.allFinite() || !priorStandardDeviations.allFinite() || (dimension > 0 && !(priorStandardDeviations.minCoeff() > 0)))
            return "a covariance or prior standard deviation is not finite and positive";
        if (dimension > 0 && Eigen::LLT<gtsam::Matrix>(covariance).info() != Eigen::Success)
            return "the covariance is not positive definite";
        return "";
    }

    LocalizerConfig applyMap(const LocalizerConfig &config, const MapState &map) {
        LocalizerConfig mappedConfig = config;
        for (const auto &[kind, id] : map.estimatedQuantities) {
            if (kind == QuantityKind::TAG_POSE) {
                const auto tagEntry = mappedConfig.tags.find(id);
                const auto mapTagEntry = map.tags.find(id);
                if (tagEntry != mappedConfig.tags.end() && mapTagEntry != map.tags.end())
                    tagEntry->second.fieldToTag = mapTagEntry->second.fieldToTag;
                continue;
            }
            if (kind == QuantityKind::ODOMETRY_SCALE) {
                mappedConfig.odometryScale = map.odometryScale;
                continue;
            }
            const auto cameraEntry = mappedConfig.cameras.find(id);
            const auto mapCameraEntry = map.cameras.find(id);
            if (cameraEntry == mappedConfig.cameras.end() || mapCameraEntry == map.cameras.end())
                continue;
            if (kind == QuantityKind::CAMERA_MOUNT)
                cameraEntry->second.robotToCamera = mapCameraEntry->second.robotToCamera;
            else if (kind == QuantityKind::CAMERA_INTRINSICS)
                cameraEntry->second.intrinsics = mapCameraEntry->second.intrinsics;
            else
                cameraEntry->second.timeOffsetSeconds = mapCameraEntry->second.timeOffsetSeconds;
        }
        return mappedConfig;
    }
}
