#pragma once

#include <array>
#include <cstddef>
#include <string>

namespace gtsamlocalizer {
    /**
     * The settings of SwerveOdometryStepBuilder: the odometry noise formula, when a step counts as a gyro jump or a collision, and the
     * builder's options. The fields, their order and their defaults are those of the Java library's OdometryStepConfig.
     * <p>
     * Each step's translation standard deviation is
     * factor * (floor * sqrt(duration) + perMeter * length + residualGain * kinematicResidual + mismatchGain * yawMismatch), and its
     * rotation standard deviation is factor * (floor * sqrt(duration) + perRadian * |rotation| + gyroJump), where gyroJump is the gyro
     * jump's standard deviation on a gyro jump and 0 otherwise. The factor is the collision factor during a collision, and 1 otherwise.
     */
    struct OdometryStepConfig {
        /** How many fields the config has, which is how many values toValues gives. */
        static constexpr size_t FIELD_COUNT = 17;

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
         * Whether a module's displacement over a step is taken along its steering angle halfway through the step, and shortened to the
         * chord of the arc it drove, instead of along its steering angle at the step's end. Off by default.
         */
        bool isMidpointSteeringAngleEnabled = false;
        /**
         * Gives a slipping module less say in a step's translation, when set above zero: given the gyro's yaw change, each module implies
         * the chassis translation on its own, and the step's translation becomes their weighted mean instead of the fit of all modules. A
         * module whose translation is this speed times the step's duration away from the others' has half the weight. A gyro jump's step,
         * and a drive of fewer than three modules, keep the fit of all modules. Zero, the default, turns it off.
         */
        double moduleSlipRejectionSpeedMetersPerSecond = 0;
        /**
         * Whether a step built from samples carries what each module read over it. It changes neither the step's motion nor its
         * uncertainty. A step built again from its readings keeps them either way.
         */
        bool shouldRecordModuleReadings = true;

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
         * Checks that every value can be used: the floors, the collision factor and the thresholds above zero, and the other values zero
         * or more.
         *
         * @param errorMessage set to the first value that cannot be used
         * @return whether every value can be used
         */
        bool isValid(std::string &errorMessage) const;

        /** @return the fields' names, in the order they are declared in, which is the order of toValues */
        static const std::array<const char *, FIELD_COUNT> &getFieldNames();

        /** @return whether the field at the index is a flag, whose value is 1 when it is set and 0 otherwise */
        static bool isFlag(size_t fieldIndex);

        /** @return every field's value, in the order of getFieldNames */
        std::array<double, FIELD_COUNT> toValues() const;

        /**
         * @param values every field's value, in the order of getFieldNames; a flag is set by any value but zero
         * @return the config with these values, which are not checked
         */
        static OdometryStepConfig fromValues(const std::array<double, FIELD_COUNT> &values);
    };
}
