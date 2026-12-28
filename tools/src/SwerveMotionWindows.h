/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "LogSegment.h"

#include <Eigen/Core>

#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /**
     * A short stretch of driving, as the swerve modules read it: each module's displacement summed over the stretch's steps, in the
     * robot's frame at the stretch's start. A window is long enough for the encoders' noise to be small against the motion, which one
     * odometry step is not.
     */
    struct SwerveMotionWindow {
        /** Each module's displacement as its sensors read it, in meters, in the order of the module locations. */
        std::vector<Eigen::Vector2d> moduleDisplacementsMeters;
        /**
         * How each module's displacement changes with every second the steering angles are older than the distances they are paired with:
         * a module that steers has turned farther by the time of its distance.
         */
        std::vector<Eigen::Vector2d> moduleDisplacementsPerSteeringLag;
        /** The gyro's yaw change over the window, in radians. */
        double gyroYawChangeRadians = 0;
    };

    /** How many odometry steps took no part in a window, by the reason. */
    struct LeftOutStepCounts {
        size_t collision = 0;
        size_t gyroJump = 0;
        /** A step whose times are not numbers, or that does not end after it starts. */
        size_t unusableTime = 0;
        /** A step with a reading no sensor gives: a drive distance beyond what a step can hold, a yaw change beyond half a turn. */
        size_t unusableReading = 0;
        /** A step in which a steering angle changed by more than a quarter turn: the reading was set anew, not steered. */
        size_t steeringJump = 0;
        /**
         * The steps of a stretch that ended before it had driven a window's distance: at one of the above, at a gap in time, or at the
         * log's end.
         */
        size_t unfinishedWindow = 0;
        /** The steps of a stretch that drove too slowly to make a window, such as standing still. */
        size_t tooSlow = 0;
    };

    struct SwerveMotionWindows {
        std::vector<SwerveMotionWindow> windows;
        size_t stepCount = 0;
        LeftOutStepCounts leftOutSteps;
        /** How many times a step did not follow the one before it. The step starts a new stretch, and is not left out itself. */
        size_t timeGapCount = 0;
    };

    /**
     * Checks that a segment can calibrate its swerve modules: its config has the modules' locations, and every odometry step carries
     * the gyro's reading and one reading per module (GTSAMOdometryStepBuilder records them).
     *
     * @param errorMessage set to what is missing, with what to do about it
     * @return whether the segment has them
     */
    bool hasSwerveModuleReadings(const LogSegment &segment, std::string &errorMessage);

    /**
     * Cuts a segment's odometry steps into windows of driving and adds them. A window sums each module's displacement, step by step,
     * turned into the robot's frame at the window's start by the gyro's yaw so far; each step's displacement is the chord of the arc the
     * module drove while it steered and the robot turned. A step with a collision, a gyro jump, a steering jump or values that cannot be
     * used ends the stretch before it, and so do a gap in time and driving too slowly.
     *
     * @param segment a segment that hasSwerveModuleReadings
     * @param windows gets the segment's windows and step counts
     */
    void addMotionWindows(const LogSegment &segment, SwerveMotionWindows &windows);
}
