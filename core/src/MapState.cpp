#include "gtsamlocalizer/MapState.h"

#include <Eigen/Cholesky>

#include <algorithm>
#include <cmath>
#include <set>

namespace gtsamlocalizer {
    namespace {
        constexpr double ROTATION_MATRIX_TOLERANCE = 1e-6;
        constexpr double COVARIANCE_SYMMETRY_TOLERANCE = 1e-6;

        bool isValidPose(const gtsam::Pose3 &pose) {
            const gtsam::Matrix3 rotation = pose.rotation().matrix();
            if (!pose.translation().allFinite() || !rotation.allFinite())
                return false;
            const double orthonormalityError = (rotation.transpose() * rotation - gtsam::Matrix3::Identity()).cwiseAbs().maxCoeff();
            return orthonormalityError <= ROTATION_MATRIX_TOLERANCE && rotation.determinant() > 0;
        }
    }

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
        for (const auto &[tagID, tag] : tags) {
            if (tagID < 0 || !std::isfinite(tag.sizeMeters) || !(tag.sizeMeters > 0))
                return "tag " + std::to_string(tagID) + " needs a non-negative ID and a finite positive size";
            if (!isValidPose(tag.fieldToTag))
                return "tag " + std::to_string(tagID) + " has an invalid pose";
        }
        for (const auto &[cameraID, camera] : cameras) {
            if (cameraID < 0)
                return "camera IDs must not be negative";
            if (!isValidPose(camera.robotToCamera))
                return "camera " + std::to_string(cameraID) + " has an invalid mount pose";
            if (!camera.intrinsics.allFinite() || !(camera.intrinsics(0) > 0) || !(camera.intrinsics(1) > 0) ||
                !std::isfinite(camera.timeOffsetSeconds))
                return "camera " + std::to_string(cameraID) + " has invalid intrinsics or time offset";
        }
        if (!std::isfinite(odometryScale) || !(odometryScale > 0))
            return "the odometry scale must be finite and positive";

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
        if (dimension > 0) {
            const double scale = std::max(1.0, covariance.cwiseAbs().maxCoeff());
            if ((covariance - covariance.transpose()).cwiseAbs().maxCoeff() > COVARIANCE_SYMMETRY_TOLERANCE * scale)
                return "the covariance is not symmetric";
            if (Eigen::LLT<gtsam::Matrix>(covariance).info() != Eigen::Success)
                return "the covariance is not positive definite";
        }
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
