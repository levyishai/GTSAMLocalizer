/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include <gtsam/geometry/Pose3.h>

#include <vector>

namespace gtsamlocalizer::simulator {
    /**
     * A smooth robot path over the field that is known exactly at every time: x and y follow sines, and the heading follows a sine plus a steady spin.
     * <p>
     * Shifts move the robot suddenly, like a collision or someone moving the robot while it is disabled. Odometry follows the smooth path,
     * so it never sees a shift: the true pose after a shift is the shift applied to the smooth pose.
     */
    class Trajectory {
    public:
        struct Config {
            double centerXMeters = 8.27;
            double centerYMeters = 4.03;
            double amplitudeXMeters = 5.0;
            double amplitudeYMeters = 2.5;
            double frequencyXRadiansPerSecond = 0.5;
            double frequencyYRadiansPerSecond = 0.7;
            double phaseXRadians = 0;
            double phaseYRadians = 0;
            double initialHeadingRadians = 0;
            double headingAmplitudeRadians = 0.8;
            double headingFrequencyRadiansPerSecond = 0.9;
            double spinRadiansPerSecond = 0.4;
        };

        /**
         * A sudden move of the robot: from its time on, the robot is moved by the offset, and turned by the yaw about its own position.
         */
        struct Shift {
            double timeSeconds = 0;
            double offsetXMeters = 0;
            double offsetYMeters = 0;
            double yawRadians = 0;
        };

        Trajectory(const Config &config, const std::vector<Shift> &shifts);

        /**
         * @return the pose odometry follows, without any shifts
         */
        gtsam::Pose3 getSmoothPose(double timeSeconds) const;

        /**
         * @return where the robot really is, with every shift up to the time applied
         */
        gtsam::Pose3 getTruePose(double timeSeconds) const;

    private:
        Config config;
        std::vector<Shift> shifts;
    };
}
