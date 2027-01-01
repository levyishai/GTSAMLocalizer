package com.levyishai.gtsamlocalizer.config;

/**
 * The settings of {@link com.levyishai.gtsamlocalizer.GTSAMOdometryStepBuilder}: the odometry noise formula, when a step counts as a
 * gyro jump or a collision, and the builder's options.
 * <p>
 * The formula adds up variances (squared standard deviations), so the same drive gets the same uncertainty at any odometry rate:
 * <pre>
 * translation = factor * sqrt(floor^2 * duration + perSquareRootMeter^2 * length
 *                             + residualGain^2 * residualSpeed^2 * duration + mismatchGain^2 * mismatchSpeed^2 * duration)
 * rotation    = factor * sqrt(floor^2 * duration + perSquareRootRadian^2 * |rotation| + gyroJump^2)
 * </pre>
 * where {@code residualSpeed} is the step's kinematic residual divided by its duration, {@code mismatchSpeed} is its wheel versus gyro yaw
 * mismatch divided by its duration, and {@code gyroJump} is the gyro jump's standard deviation on a gyro jump and 0 otherwise. The factor
 * is the collision factor during a collision, and 1 otherwise. Every term but the gyro jump's adds up the same over a drive cut into
 * many short steps or a few long ones. The floors must be above zero: a robot at rest would otherwise get a standard deviation of zero,
 * and the localizer drops such steps.
 * <p>
 * The defaults are starting points for a typical swerve drive. The offline tools fit the noise formula's values from logs, and their result
 * uses these field names.
 */
public class OdometryStepConfig {
    /**
     * The shortest duration a residual or a mismatch is divided by. Two samples with almost the same time would otherwise turn the sensors'
     * ordinary noise into a very fast slip.
     */
    private static final double MINIMUM_SLIP_DURATION_SECONDS = 0.001;

    /** The translation standard deviation of a step that does not move, per square root of its duration, in meters per sqrt(second). */
    public double translationStandardDeviationFloorMetersPerSquareRootSecond = 0.003;
    /**
     * The translation standard deviation after moving one meter. It grows with the square root of the distance: twice as much after 4 m. The
     * default is larger than the random errors of a good drive, since a slip pushes many steps the same way.
     */
    public double translationStandardDeviationMetersPerSquareRootMeter = 0.1;
    /**
     * How much a slip adds to the translation standard deviation, by the kinematic residual (meters the wheels measured that no rigid
     * motion explains): the standard deviation, in meters, after one second in which the residual grows by one meter per second. It is
     * proportional to that speed, and to the square root of how long it lasts.
     */
    public double kinematicResidualSpeedGainSquareRootSeconds = 0.1;
    /**
     * How much a slip adds to the translation standard deviation, by the wheel versus gyro yaw mismatch: the standard deviation, in
     * meters, after one second in which the mismatch grows by one radian per second.
     */
    public double yawMismatchSpeedGainMeterSquareRootSecondsPerRadian = 0.015;
    /** The rotation standard deviation of a step that does not turn, per square root of its duration, in radians per sqrt(second). */
    public double rotationStandardDeviationFloorRadiansPerSquareRootSecond = 0.0015;
    /** The rotation standard deviation after turning one radian. It grows with the square root of the angle. */
    public double rotationStandardDeviationRadiansPerSquareRootRadian = 0.002;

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
    /**
     * What the standard deviations are multiplied by during a collision. A robot that leans for half a second on a ramp is usually off by
     * centimeters, and a large factor makes the localizer expect a meter, which lets one far tag move the pose by as much as its own error.
     */
    public double collisionStandardDeviationFactor = 3;

    /**
     * Whether a module's displacement over a step is taken along its steering angle halfway through the step, and shortened to the chord of
     * the arc it drove, instead of along its steering angle at the step's end. It is exact for a module that steers at a steady rate, where
     * the end angle, which WPILib's swerve odometry uses, is off by half the steering change. It affects the motion, the kinematic residual
     * and the wheels' yaw change of every step in which a module steers, so noise values fitted with the other setting are to be fitted
     * again.
     */
    public boolean isMidpointSteeringAngleEnabled = true;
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
     * keeps describing a step from its logged signals, and a step with a module that disagreed stays less trusted. Zero turns it
     * off.
     */
    public double moduleSlipRejectionSpeedMetersPerSecond = 0.5;
    /**
     * How long the robot's velocity takes to follow its wheels' velocity while they grip, in seconds. A tire only pushes while it slips a
     * little, so under acceleration the wheels are ahead of the robot by about this time's worth of it, and while braking behind it. A
     * step's translation is the robot's, not the wheels'. At a steady velocity the two are the same.
     * <p>
     * It grows as the tread wears, and its exact value matters little. Zero turns the grip model off, and the robot then moves exactly as
     * its wheels.
     */
    public double wheelGripLagSeconds = 0.03;
    /**
     * The acceleration the tires' grip allows, in meters per second squared, about the friction coefficient times gravity. Wheels that
     * change their velocity faster slide, and the robot follows at this rate. It is above zero, and has no effect with a
     * {@link #wheelGripLagSeconds} of zero.
     */
    public double wheelGripMaximumAccelerationMetersPerSecondSquared = 10;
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
        final double slipDurationSeconds = Math.max(durationSeconds, MINIMUM_SLIP_DURATION_SECONDS);
        final double variance = square(translationStandardDeviationFloorMetersPerSquareRootSecond) * durationSeconds +
                square(translationStandardDeviationMetersPerSquareRootMeter) * lengthMeters +
                square(kinematicResidualSpeedGainSquareRootSeconds * kinematicResidualMeters) / slipDurationSeconds +
                square(yawMismatchSpeedGainMeterSquareRootSecondsPerRadian * yawMismatchRadians) / slipDurationSeconds;
        return getCollisionFactor(isCollision) * Math.sqrt(variance);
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
        final double variance = square(rotationStandardDeviationFloorRadiansPerSquareRootSecond) * durationSeconds +
                square(rotationStandardDeviationRadiansPerSquareRootRadian) * Math.abs(rotationRadians) +
                (isGyroJump ? square(gyroJumpRotationStandardDeviationRadians) : 0);
        return getCollisionFactor(isCollision) * Math.sqrt(variance);
    }

    /**
     * Checks that every value can be used: the floors, the collision factor and the thresholds above zero, and the other noise values, the
     * times and the slip rejection speed zero or more, and the grip's acceleration above zero.
     *
     * @throws IllegalArgumentException naming the first value that cannot
     */
    public void validate() {
        requirePositive("translationStandardDeviationFloorMetersPerSquareRootSecond", translationStandardDeviationFloorMetersPerSquareRootSecond);
        requirePositive("rotationStandardDeviationFloorRadiansPerSquareRootSecond", rotationStandardDeviationFloorRadiansPerSquareRootSecond);
        requirePositive("collisionStandardDeviationFactor", collisionStandardDeviationFactor);
        requireNotNegative("translationStandardDeviationMetersPerSquareRootMeter", translationStandardDeviationMetersPerSquareRootMeter);
        requireNotNegative("kinematicResidualSpeedGainSquareRootSeconds", kinematicResidualSpeedGainSquareRootSeconds);
        requireNotNegative("yawMismatchSpeedGainMeterSquareRootSecondsPerRadian", yawMismatchSpeedGainMeterSquareRootSecondsPerRadian);
        requireNotNegative("rotationStandardDeviationRadiansPerSquareRootRadian", rotationStandardDeviationRadiansPerSquareRootRadian);
        requireNotNegative("gyroJumpRotationStandardDeviationRadians", gyroJumpRotationStandardDeviationRadians);
        requirePositive("unexpectedGyroJumpThresholdRadians", unexpectedGyroJumpThresholdRadians);
        requirePositive("expectedGyroJumpThresholdRadians", expectedGyroJumpThresholdRadians);
        requireNotNegative("expectedGyroJumpWindowSeconds", expectedGyroJumpWindowSeconds);
        requirePositive("collisionHorizontalAccelerationThresholdG", collisionHorizontalAccelerationThresholdG);
        requirePositive("collisionTiltThresholdDegrees", collisionTiltThresholdDegrees);
        requireNotNegative("collisionHoldSeconds", collisionHoldSeconds);
        requireNotNegative("moduleSlipRejectionSpeedMetersPerSecond", moduleSlipRejectionSpeedMetersPerSecond);
        requireNotNegative("wheelGripLagSeconds", wheelGripLagSeconds);
        requirePositive("wheelGripMaximumAccelerationMetersPerSecondSquared", wheelGripMaximumAccelerationMetersPerSecondSquared);
    }

    private static void requirePositive(String name, double value) {
        if (!(value > 0) || !Double.isFinite(value))
            throw new IllegalArgumentException("OdometryStepConfig." + name + " must be above zero, not " + value);
    }

    private static void requireNotNegative(String name, double value) {
        if (!(value >= 0) || !Double.isFinite(value))
            throw new IllegalArgumentException("OdometryStepConfig." + name + " must be zero or more, not " + value);
    }

    private static double square(double value) {
        return value * value;
    }

    private double getCollisionFactor(boolean isCollision) {
        return isCollision ? collisionStandardDeviationFactor : 1;
    }
}
