/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "SegmentRun.h"

#include "gtsamlocalizer/LocalizerConfig.h"

#include <optional>
#include <vector>

namespace gtsamlocalizer::tools {
    /**
     * Places a tag from its sightings, so a tag whose pose is in no layout (or a wrong one) can join a solve: each sighting, with the robot's
     * hindsight pose and the camera's mount and lens, gives the tag's pose on its own (a small solve from both of a tag's possible
     * orientations), and the sighting whose pose agrees best with all the others is the result. The solve that uses the tag then refines
     * it with every frame.
     *
     * @param sightings         the tag's sightings
     * @param config            the cameras' mounts and lenses
     * @param sizeMeters        the tag's size
     * @param minimumCount      how many sightings must fit for a placement
     * @param agreeingFraction  when given, set to the fraction of the sightings whose orientation is within 20 degrees of the placement's:
     *                          a low one means the sightings disagree, as when most of them read the tag flipped
     * @return the tag's pose in the field, or nothing with too few sightings that fit
     */
    std::optional<gtsam::Pose3> placeTag(const std::vector<TagSighting> &sightings, const LocalizerConfig &config, double sizeMeters,
                                         int minimumCount = 3, double *agreeingFraction = nullptr);

    /**
     * @return the tag's pose from one sighting, or nothing if no orientation fits its corners within a few pixels
     */
    std::optional<gtsam::Pose3> placeTagFromSighting(const TagSighting &sighting, const CameraConfig &camera, double sizeMeters);
}
