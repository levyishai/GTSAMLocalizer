/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "gtsamlocalizer/CameraModel.h"
#include "gtsamlocalizer/LocalizerConfig.h"
#include "gtsamlocalizer/LocalizerTypes.h"

#include <gtsam/geometry/Pose3.h>

#include <map>
#include <string>
#include <utility>
#include <vector>

namespace gtsamlocalizer {
    /**
     * Everything the localizer can learn, at one moment: every tag's pose, every camera's mount, intrinsics and time offset, and the
     * odometry scale, with the joint covariance of the ones that were estimated and the settings that produced them.
     * <p>
     * A saved map carries one practice session into the next session or into matches: loaded, each quantity becomes a constant (FIXED) or
     * a variable whose prior is what was learned (ESTIMATED), according to the config's estimation modes.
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

        /** A map's estimated quantities may have at most this many dimensions together, which bounds what a corrupt file can allocate. */
        static constexpr int MAXIMUM_ESTIMATED_DIMENSION = 2000;

        /**
         * @return the dimension of a quantity in the covariance
         */
        static int getDimension(QuantityKind kind);

        /**
         * @return an empty string if the map is consistent (sizes, positive standard deviations, a positive definite covariance, estimated
         * quantities that exist in the map), or the reason it is not
         */
        std::string findError() const;
    };

    /**
     * @return the config with the values of the quantities the map estimated replaced by the map's. Values the map only recorded as fixed
     * are left as the config has them, so a mount or a wheel scale calibrated after the map was learned is not undone by loading it. Tags
     * and cameras the config does not have are left out. The estimation switches are unchanged.
     */
    LocalizerConfig applyMap(const LocalizerConfig &config, const MapState &map);
}
