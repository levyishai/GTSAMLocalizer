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
        /** The gyro's yaw change over the window, in radians. */
        double gyroYawChangeRadians = 0;
    };

    /** How many odometry steps took no part in a window, by the reason. */
    struct LeftOutStepCounts {
        size_t collision = 0;
        size_t gyroJump = 0;
        /** A step that does not follow the one before it, or has no duration. */
        size_t timeGap = 0;
        /** A step in which a steering angle changed by more than a quarter turn: the reading was set anew, not steered. */
        size_t steeringJump = 0;
        /** The steps of a stretch that ended, at one of the above or at the log's end, before it had driven a window's distance. */
        size_t unfinishedWindow = 0;
        /** The steps of a stretch that drove too slowly to make a window, such as standing still. */
        size_t tooSlow = 0;
    };

    struct SwerveMotionWindows {
        std::vector<SwerveMotionWindow> windows;
        size_t stepCount = 0;
        LeftOutStepCounts leftOutSteps;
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
     * module drove while it steered and the robot turned. Steps with a collision, a gyro jump, a time gap or a steering jump end the
     * stretch they are in, and so does a stretch that drives too slowly.
     *
     * @param segment a segment that hasSwerveModuleReadings
     * @param windows gets the segment's windows and step counts
     */
    void addMotionWindows(const LogSegment &segment, SwerveMotionWindows &windows);
}
