/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/simulator/Trajectory.h"

#include <cmath>

namespace gtsamlocalizer::simulator {
    Trajectory::Trajectory(const Config &config, const std::vector<Shift> &shifts) : config(config), shifts(shifts) {
    }

    gtsam::Pose3 Trajectory::getSmoothPose(double timeSeconds) const {
        const double x = config.centerXMeters + config.amplitudeXMeters * std::sin(config.frequencyXRadiansPerSecond * timeSeconds + config.phaseXRadians);
        const double y = config.centerYMeters + config.amplitudeYMeters * std::sin(config.frequencyYRadiansPerSecond * timeSeconds + config.phaseYRadians);
        const double yaw = config.initialHeadingRadians +
                           config.headingAmplitudeRadians * std::sin(config.headingFrequencyRadiansPerSecond * timeSeconds) +
                           config.spinRadiansPerSecond * timeSeconds;
        return {gtsam::Rot3::Yaw(yaw), gtsam::Point3(x, y, 0)};
    }

    /**
     * A shift is a fixed field-frame transform S applied on the left: true = S * smooth.
     * S turns about the robot's position at the shift's time and then moves it, so the robot jumps without the rest of its path rotating
     * around the field's origin. Because S is constant afterwards, the true motion between two later times equals the smooth motion,
     * which is exactly what odometry reports.
     */
    gtsam::Pose3 Trajectory::getTruePose(double timeSeconds) const {
        gtsam::Pose3 cumulativeShift;

        for (const Shift &shift : shifts) {
            if (timeSeconds < shift.timeSeconds)
                continue;
            const gtsam::Point3 pivot = (cumulativeShift * getSmoothPose(shift.timeSeconds)).translation();
            const gtsam::Pose3 turnAboutPivot = gtsam::Pose3(gtsam::Rot3(), pivot) * gtsam::Pose3(gtsam::Rot3::Yaw(shift.yawRadians), gtsam::Point3::Zero()) *
                                                gtsam::Pose3(gtsam::Rot3(), -pivot);
            const gtsam::Pose3 move(gtsam::Rot3(), gtsam::Point3(shift.offsetXMeters, shift.offsetYMeters, 0));
            cumulativeShift = move * turnAboutPivot * cumulativeShift;
        }

        return cumulativeShift * getSmoothPose(timeSeconds);
    }
}
