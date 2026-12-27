package com.levyishai.gtsamlocalizer.config;

/**
 * The settings of {@link com.levyishai.gtsamlocalizer.GTSAMOdometryStepBuilder}: the odometry noise formula, and when a step counts as a
 * gyro jump or a collision.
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
    /** ...and by more than this within the window after the gyro is expected to be set. */
    public double expectedGyroJumpThresholdRadians = Math.toRadians(3);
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
     * Scale parameter (in meters) for robust per-module Cauchy IRLS slip rejection when combining swerve modules into a chassis
     * translation. Modules whose per-step displacement disagrees with the chassis consensus by much more than this are smoothly
     * downweighted so a single slipping wheel does not bias the step's translation. Set to 0 to disable robust downweighting and use
     * unweighted least squares.
     */
    public double moduleSlipRobustScaleMeters = 0.002;
    /**
     * Whether to split the kinematic residual's translation uncertainty along the robot's x and y axes (with a 0.25 cross-axis floor)
     * rather than inflating both axes equally when slip occurs along one axis. When the kinematic residual is zero, x and y match.
     */
    public boolean enableAnisotropicResidualUncertainty = true;
    /**
     * Scale parameter (in meters per second) for downweighting a module when its instantaneous wheel speed (from raw module states)
     * disagrees with its integrated drive-encoder displacement over the step. Set to 0 to disable velocity consistency downweighting.
     */
    public double wheelVelocityMismatchScaleMetersPerSecond = 0.5;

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
     * Checks that every value can be used: the floors and the collision factor above zero, the other noise values zero or more, and the
     * thresholds and times above zero.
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
        requireNotNegative("moduleSlipRobustScaleMeters", moduleSlipRobustScaleMeters);
        requireNotNegative("wheelVelocityMismatchScaleMetersPerSecond", wheelVelocityMismatchScaleMetersPerSecond);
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
