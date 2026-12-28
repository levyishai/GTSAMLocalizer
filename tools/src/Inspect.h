/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "LogSegment.h"

#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /** A step's yaw rate, in radians per second, above which it counts as turning in place, if it also barely moves. */
    constexpr double SPIN_MINIMUM_YAW_RATE_RADIANS_PER_SECOND = 1.0;
    /**
     * A step's speed, in meters per second, below which a turning step counts as turning in place. A single step's speed is noisy (a few
     * millimeters of wheel noise over a few milliseconds), so this only rules out driving; a stretch of turning in place is also checked for
     * how far it moved in all.
     */
    constexpr double SPIN_MAXIMUM_SPEED_METERS_PER_SECOND = 0.3;

    /**
     * @return whether a step turns in place: fast enough, nearly without moving, with no collision or gyro jump, by the gyro's yaw
     */
    bool isSpinningInPlace(const OdometryStep &step);

    /**
     * @return what each segment holds, as text: its config, time span, odometry, frames, tags, resets, candidates and turns in place
     */
    std::string inspectSegments(const std::vector<LogSegment> &segments);
}
