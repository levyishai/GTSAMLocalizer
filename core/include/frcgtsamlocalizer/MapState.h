#pragma once

#include "frcgtsamlocalizer/CameraModel.h"
#include "frcgtsamlocalizer/LocalizerConfig.h"
#include "frcgtsamlocalizer/LocalizerTypes.h"

#include <gtsam/geometry/Pose3.h>

#include <map>
#include <utility>
#include <vector>

namespace frcgtsamlocalizer {
    /**
     * Everything the localizer can learn, at one moment: every tag's pose, every camera's mount, intrinsics and time offset, and the
     * odometry scale, with the joint covariance of the ones that were estimated and the settings that produced them.
     * <p>
     * A saved map carries one practice session into the next session or into matches: loaded, each quantity becomes a constant (FIXED) or
     * a variable whose prior is what was learned (ESTIMATE), per the localizer's switches.
     */
    struct MapState {
        struct Camera {
            gtsam::Pose3 robotToCamera;
            CameraModel::Intrinsics intrinsics = CameraModel::Intrinsics::Zero();
            double timeOffsetSeconds = 0;
        };

        std::map<int, TagConfig> tags;
        std::map<int, Camera> cameras;
        double odometryScale = 1;

        /** The estimated quantities, as {kind, tag or camera ID}, in the order of the covariance's blocks. */
        std::vector<std::pair<QuantityKind, int>> estimatedQuantities;
        /**
         * The joint covariance of the estimated quantities, each in its own tangent space: a pose's {roll, pitch, yaw, x, y, z} in its own
         * frame, the 12 intrinsics, a time offset, the scale.
         */
        gtsam::Matrix covariance;
        /** The standard deviations of each quantity's configured prior, in the same order, to tell how much the data tightened it. */
        gtsam::Vector priorStandardDeviations;

        /** The tag settings the map was learned with. */
        TagEstimationConfig tagEstimation;
        /** The robot time span of the data behind the map. */
        double startTimeSeconds = 0;
        double endTimeSeconds = 0;

        /**
         * @return the dimension of a quantity in the covariance
         */
        static int getDimension(QuantityKind kind);
    };

    /**
     * @return the config with every tag, camera and odometry scale value the map has replaced by the map's. Tags and cameras the config
     * does not have are left out. The estimation switches are unchanged.
     */
    LocalizerConfig applyMap(const LocalizerConfig &config, const MapState &map);
}
