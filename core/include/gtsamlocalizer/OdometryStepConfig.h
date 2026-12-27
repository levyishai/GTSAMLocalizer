#pragma once

#include <string>

namespace gtsamlocalizer {
    /**
     * The settings of SwerveOdometryStepBuilder: the odometry noise formula, when a step counts as a gyro jump or a collision, and the
     * optional ways of reading the modules. The fields and the defaults are those of the Java library's OdometryStepConfig.
     * <p>
     * Each step's translation standard deviation is
     * factor * (floor * sqrt(duration) + perMeter * length + residualGain * kinematicResidual + mismatchGain * yawMismatch), and its
     * rotation standard deviation is factor * (floor * sqrt(duration) + perRadian * |rotation| + gyroJump), where gyroJump is the gyro
     * jump's standard deviation on a gyro jump and 0 otherwise. The factor is the collision factor during a collision, and 1 otherwise.
     */
    struct OdometryStepConfig {
        /** The translation standard deviation of a step that does not move, per square root of its duration, in meters per sqrt(second). */
        double translationStandardDeviationFloorMetersPerSquareRootSecond = 0.003;
        /** The translation standard deviation per meter the step moves. */
        double translationStandardDeviationPerMeter = 0.02;
        /** How much of the kinematic residual (meters the wheels measured that no rigid motion explains) is added to the translation's. */
        double kinematicResidualGain = 1;
        /** How much the wheel versus gyro yaw mismatch adds to the translation standard deviation, in meters per radian. */
        double yawMismatchGainMetersPerRadian = 0.1;
        /** The rotation standard deviation of a step that does not turn, per square root of its duration, in radians per sqrt(second). */
        double rotationStandardDeviationFloorRadiansPerSquareRootSecond = 0.0015;
        /** The rotation standard deviation per radian the step turns. */
        double rotationStandardDeviationPerRadian = 0.01;

        /** A step whose wheel and gyro yaw changes differ by more than this, in radians, is a gyro jump whenever it happens... */
        double unexpectedGyroJumpThresholdRadians = 0.5;
        /** ...and by more than this within the window after the gyro is expected to be set. */
        double expectedGyroJumpThresholdRadians = 3 * 0.017453292519943295;
        /** How long after the gyro is expected to be set the smaller threshold applies, in seconds. */
        double expectedGyroJumpWindowSeconds = 0.25;
        /** The rotation standard deviation added to a gyro jump's step, which takes its rotation from the wheels, in radians. */
        double gyroJumpRotationStandardDeviationRadians = 2 * 0.017453292519943295;

        /** A horizontal acceleration above this, in g, is a collision... */
        double collisionHorizontalAccelerationThresholdG = 2;
        /** ...and so is a pitch or roll above this, in degrees, which means a wheel left the floor. */
        double collisionTiltThresholdDegrees = 5;
        /** How long after a collision its steps keep the collision factor, in seconds. */
        double collisionHoldSeconds = 0.25;
        /** What the standard deviations are multiplied by during a collision. */
        double collisionStandardDeviationFactor = 10;

        /**
         * Whether a module's displacement over a step points along the angle halfway between the step's two steering angles (on the
         * shorter way around), instead of along the angle at the step's end. Off by default, which is WPILib's swerve odometry.
         */
        bool isMidpointSteeringAngleEnabled = false;
        /**
         * When above zero, a step's translation is the one most modules agree on once the gyro's yaw change is taken as the chassis's,
         * and a module is counted less the farther the translation it implies is from the others': its weight is
         * 1 / (1 + (distance / this)^2), with this in meters. Zero, the default, turns it off: the translation is the least squares fit
         * of all the modules. It is never used on a gyro jump, or with fewer than 3 modules.
         */
        double moduleSlipRobustScaleMeters = 0;

        /**
         * @param durationSeconds         the step's duration, in seconds
         * @param lengthMeters            how far the step moved, in meters
         * @param kinematicResidualMeters the step's kinematic residual, in meters
         * @param yawMismatchRadians      the step's wheel versus gyro yaw mismatch, in radians (zero on a gyro jump, whose mismatch is the jump)
         * @param isCollision             whether the step is in a collision
         * @return the step's translation standard deviation by the noise formula, in meters
         */
        double calculateTranslationStandardDeviationMeters(double durationSeconds, double lengthMeters, double kinematicResidualMeters,
                                                           double yawMismatchRadians, bool isCollision) const;

        /**
         * @param durationSeconds the step's duration, in seconds
         * @param rotationRadians how far the step turned, in radians
         * @param isGyroJump      whether the step is a gyro jump
         * @param isCollision     whether the step is in a collision
         * @return the step's rotation standard deviation by the noise formula, in radians
         */
        double calculateRotationStandardDeviationRadians(double durationSeconds, double rotationRadians, bool isGyroJump,
                                                         bool isCollision) const;

        /**
         * Checks that every value can be used: the floors and the collision factor above zero, the other noise values zero or more, and
         * the thresholds and times above zero.
         *
         * @param errorMessage set to the first value that cannot be used
         * @return whether every value can be used
         */
        bool isValid(std::string &errorMessage) const;
    };
}
