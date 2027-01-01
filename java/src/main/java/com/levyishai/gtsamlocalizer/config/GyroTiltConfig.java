package com.levyishai.gtsamlocalizer.config;

/**
 * For a robot that leans, on ramps and bumps, when it is pushed and when it brakes hard: the cameras tilt with the robot, by the roll and
 * pitch the gyro read, which every odometry step carries ({@link com.levyishai.gtsamlocalizer.OdometryStep#gyroRollRadians} and
 * {@link com.levyishai.gtsamlocalizer.OdometryStep#gyroPitchRadians}). Without it, a tilted robot's cameras are taken to be level, and what
 * they see moves the pose by meters. It is on by default, and needs a gyro whose pitch and roll have the right signs: with the robot's nose
 * lifted the pitch is negative, and with its left side lifted the roll is positive. Check them once, since with wrong ones it is worse than
 * without. Steps that carry no roll and pitch count as level.
 * <p>
 * The robot's pose stays the one on the flat floor: its height, roll and pitch stay near zero, and the gyro's tilt is not part of it. It is
 * held there by this class's standard deviations instead of the config's {@link AdvancedConfig#planarHeightStandardDeviationMeters}
 * and {@link AdvancedConfig#planarTiltStandardDeviationRadians}: the tags show how high the robot stands on a ramp, and what the
 * gyro's tilt is wrong by.
 * <p>
 * It is not used while tags or camera mounts are estimated, whatever the setting: the floor is what keeps those level, so the robot is then
 * held to it strictly.
 */
public class GyroTiltConfig {
    /** Whether the gyro's roll and pitch tilt the cameras. */
    public boolean isEnabled = true;
    /** How much the robot's height may vary, as a standard deviation in meters. Two or three times this still fits. */
    public double heightStandardDeviationMeters = 0.1;
    /** How far the gyro's roll and pitch may be from the robot's real ones, as a standard deviation in radians. */
    public double tiltStandardDeviationRadians = Math.toRadians(2);
}
