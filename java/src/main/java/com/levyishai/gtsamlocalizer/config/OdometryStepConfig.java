/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.config;

/**
 * The settings of {@link com.levyishai.gtsamlocalizer.GTSAMOdometryStepBuilder}: the odometry noise formula, when a step counts as a
 * gyro jump or a collision, and the builder's options.
 * <p>
 * Each step's translation standard deviation is
 * {@code factor * (floor * sqrt(duration) + perMeter * length + residualGain * kinematicResidual + mismatchGain * yawMismatch)}, and its
 * rotation standard deviation is {@code factor * (floor * sqrt(duration) + perRadian * |rotation| + gyroJump)}, where {@code gyroJump} is
 * the gyro jump's standard deviation on a gyro jump and 0 otherwise. The factor, which multiplies everything in the parentheses, is the
 * collision factor during a collision, and 1 otherwise. The floors grow with the square root of the duration, so they add up the same at
 * any odometry rate, and they must be above zero: a robot at rest would otherwise get a standard deviation of zero, and the localizer drops
 * such steps.
 * <p>
 * The defaults are starting points for a typical swerve drive. The offline tools fit the noise formula's values from logs, and their result
 * uses these field names.
 */
public class OdometryStepConfig {
    /** The translation standard deviation of a step that does not move, per square root of its duration, in meters per sqrt(second). */
    public double translationStandardDeviationFloorMetersPerSquareRootSecond = 0.003;
    /** The translation standard deviation per meter the step moves. */
    public double translationStandardDeviationPerMeter = 0.02;
    /** How much of the kinematic residual (meters the wheels measured that no rigid motion explains) is added to the translation's. */
    public double kinematicResidualGain = 1;
    /** How much the wheel versus gyro yaw mismatch adds to the translation standard deviation, in meters per radian. */
    public double yawMismatchGainMetersPerRadian = 0.1;
    /** The rotation standard deviation of a step that does not turn, per square root of its duration, in radians per sqrt(second). */
    public double rotationStandardDeviationFloorRadiansPerSquareRootSecond = 0.0015;
    /** The rotation standard deviation per radian the step turns. */
    public double rotationStandardDeviationPerRadian = 0.01;

    /** A step whose wheel and gyro yaw changes differ by more than this, in radians, is a gyro jump whenever it happens... */
    public double unexpectedGyroJumpThresholdRadians = 0.5;
    /**
     * ...and by more than this within the window after the gyro is expected to be set. A jump below it is taken as a real rotation, so it is
     * small: a step that is taken as a jump by mistake only gets its rotation from the wheels.
     */
    public double expectedGyroJumpThresholdRadians = Math.toRadians(0.5);
    /** How long after the gyro is expected to be set the smaller threshold applies, in seconds. */
    public double expectedGyroJumpWindowSeconds = 0.25;
    /** The rotation standard deviation added to a gyro jump's step, which takes its rotation from the wheels, in radians. */
    public double gyroJumpRotationStandardDeviationRadians = Math.toRadians(2);

    /** A horizontal acceleration above this, in g, is a collision... */
    public double collisionHorizontalAccelerationThresholdG = 2;
    /** ...and so is a pitch or roll above this, in degrees, which means a wheel left the floor. */
    public double collisionTiltThresholdDegrees = 5;
    /** How long after a collision its steps keep the collision factor, in seconds. */
    public double collisionHoldSeconds = 0.25;
    /** What the standard deviations are multiplied by during a collision. */
    public double collisionStandardDeviationFactor = 10;

    /**
     * Whether a module's displacement over a step is taken along its steering angle halfway through the step, and shortened to the chord of
     * the arc it drove, instead of along its steering angle at the step's end. It is exact for a module that steers at a steady rate, where
     * the end angle is off by half the steering change. Off by default, so steps stay as they were; turning it on changes the motion, the
     * kinematic residual and the wheels' yaw change of every step in which a module steers, so noise values fitted with it off are to be
     * fitted again.
     */
    public boolean isMidpointSteeringAngleEnabled = false;
    /**
     * Gives a slipping module less say in a step's translation, when set above zero. Given the gyro's yaw change, each module implies the
     * chassis translation on its own, and the step's translation becomes their weighted mean instead of the fit of all modules: a
     * module whose translation is this speed, in meters per second, times the step's duration away from the others' has half the weight,
     * and one much farther has next to none. 0.5 is a value to start from: 2 mm on a step of 4 ms.
     * <p>
     * It helps while one module slips and the others agree. It cannot tell which modules are right: when most slip alike (three of
     * four spinning by the same amount), it follows them, and the step is farther off than the fit of all modules would be. A value near
     * the modules' ordinary disagreement gives good modules less weight too. A gyro jump's step, and a drive of fewer than three
     * modules, keep the fit of all modules.
     * <p>
     * The step's standard deviations, kinematic residual and wheel yaw change stay those of the fit of all modules, so the noise formula
     * keeps describing a step from its logged signals, and a step with a module that disagreed stays less trusted. Zero, the default,
     * turns it off.
     */
    public double moduleSlipRejectionSpeedMetersPerSecond = 0;
    /**
     * Whether every step carries what each module read over it, for the offline tools that calibrate the modules. The localizer does not
     * use the readings, so this never changes a step's motion or its uncertainty. Turning it off makes the batch messages and the batch
     * files smaller, by 96 bytes a step with four modules, and leaves the files of no use to {@code gtsamcalibrator swerve}.
     */
    public boolean shouldRecordModuleReadings = true;

    /**
     * @param durationSeconds         the step's duration, in seconds
     * @param lengthMeters            how far the step moved, in meters
     * @param kinematicResidualMeters the step's kinematic residual, in meters
     * @param yawMismatchRadians      the step's wheel versus gyro yaw mismatch, in radians (zero on a gyro jump, whose mismatch is the jump)
     * @param isCollision             whether the step is in a collision
     * @return the step's translation standard deviation by the noise formula, in meters
     */
    public double calculateTranslationStandardDeviationMeters(double durationSeconds, double lengthMeters, double kinematicResidualMeters,
                                                              double yawMismatchRadians, boolean isCollision) {
        return getCollisionFactor(isCollision) * (
                translationStandardDeviationFloorMetersPerSquareRootSecond * Math.sqrt(durationSeconds) +
                        translationStandardDeviationPerMeter * lengthMeters +
                        kinematicResidualGain * kinematicResidualMeters +
                        yawMismatchGainMetersPerRadian * yawMismatchRadians
        );
    }

    /**
     * @param durationSeconds the step's duration, in seconds
     * @param rotationRadians how far the step turned, in radians
     * @param isGyroJump      whether the step is a gyro jump
     * @param isCollision     whether the step is in a collision
     * @return the step's rotation standard deviation by the noise formula, in radians
     */
    public double calculateRotationStandardDeviationRadians(double durationSeconds, double rotationRadians, boolean isGyroJump,
                                                            boolean isCollision) {
        return getCollisionFactor(isCollision) * (
                rotationStandardDeviationFloorRadiansPerSquareRootSecond * Math.sqrt(durationSeconds) +
                        rotationStandardDeviationPerRadian * Math.abs(rotationRadians) +
                        (isGyroJump ? gyroJumpRotationStandardDeviationRadians : 0)
        );
    }

    /**
     * Checks that every value can be used: the floors and the collision factor above zero, the other noise values and the slip rejection
     * speed zero or more, and the thresholds and times above zero.
     *
     * @throws IllegalArgumentException naming the first value that cannot
     */
    public void validate() {
        requirePositive("translationStandardDeviationFloorMetersPerSquareRootSecond", translationStandardDeviationFloorMetersPerSquareRootSecond);
        requirePositive("rotationStandardDeviationFloorRadiansPerSquareRootSecond", rotationStandardDeviationFloorRadiansPerSquareRootSecond);
        requirePositive("collisionStandardDeviationFactor", collisionStandardDeviationFactor);
        requireNotNegative("translationStandardDeviationPerMeter", translationStandardDeviationPerMeter);
        requireNotNegative("kinematicResidualGain", kinematicResidualGain);
        requireNotNegative("yawMismatchGainMetersPerRadian", yawMismatchGainMetersPerRadian);
        requireNotNegative("rotationStandardDeviationPerRadian", rotationStandardDeviationPerRadian);
        requireNotNegative("gyroJumpRotationStandardDeviationRadians", gyroJumpRotationStandardDeviationRadians);
        requirePositive("unexpectedGyroJumpThresholdRadians", unexpectedGyroJumpThresholdRadians);
        requirePositive("expectedGyroJumpThresholdRadians", expectedGyroJumpThresholdRadians);
        requireNotNegative("expectedGyroJumpWindowSeconds", expectedGyroJumpWindowSeconds);
        requirePositive("collisionHorizontalAccelerationThresholdG", collisionHorizontalAccelerationThresholdG);
        requirePositive("collisionTiltThresholdDegrees", collisionTiltThresholdDegrees);
        requireNotNegative("collisionHoldSeconds", collisionHoldSeconds);
        requireNotNegative("moduleSlipRejectionSpeedMetersPerSecond", moduleSlipRejectionSpeedMetersPerSecond);
    }

    private static void requirePositive(String name, double value) {
        if (!(value > 0) || !Double.isFinite(value))
            throw new IllegalArgumentException("OdometryStepConfig." + name + " must be above zero, not " + value);
    }

    private static void requireNotNegative(String name, double value) {
        if (!(value >= 0) || !Double.isFinite(value))
            throw new IllegalArgumentException("OdometryStepConfig." + name + " must be zero or more, not " + value);
    }

    private double getCollisionFactor(boolean isCollision) {
        return isCollision ? collisionStandardDeviationFactor : 1;
    }
}
