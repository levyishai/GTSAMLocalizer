#include "frcgtsamlocalizer/MapState.h"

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

    LocalizerConfig applyMap(const LocalizerConfig &config, const MapState &map) {
        LocalizerConfig mappedConfig = config;
        for (const auto &[tagID, tag] : map.tags) {
            const auto tagEntry = mappedConfig.tags.find(tagID);
            if (tagEntry != mappedConfig.tags.end())
                tagEntry->second.fieldToTag = tag.fieldToTag;
        }
        for (const auto &[cameraID, camera] : map.cameras) {
            const auto cameraEntry = mappedConfig.cameras.find(cameraID);
            if (cameraEntry == mappedConfig.cameras.end())
                continue;
            cameraEntry->second.robotToCamera = camera.robotToCamera;
            cameraEntry->second.intrinsics = camera.intrinsics;
            cameraEntry->second.timeOffsetSeconds = camera.timeOffsetSeconds;
        }
        mappedConfig.odometryScale = map.odometryScale;
        return mappedConfig;
    }
}
