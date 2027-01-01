package com.levyishai.gtsamlocalizer.config;

/**
 * For a field with ramps or bumps: the cameras tilt with the robot, by the roll and pitch the gyro read, which every odometry step carries
 * ({@link com.levyishai.gtsamlocalizer.OdometryStep#gyroRollRadians} and
 * {@link com.levyishai.gtsamlocalizer.OdometryStep#gyroPitchRadians}). Without it, a tilted robot's cameras are taken to be level, and what
 * they see moves the pose by meters. It is off by default: on a flat field it adds nothing but the gyro's own errors.
 * <p>
 * The robot's pose stays the one on the flat floor: its height, roll and pitch stay near zero, and the gyro's tilt is not part of it. It is
 * held there by this class's standard deviations instead of the config's {@link GTSAMLocalizerConfig#planarHeightStandardDeviationMeters}
 * and {@link GTSAMLocalizerConfig#planarTiltStandardDeviationRadians}: the tags show how high the robot stands on a ramp, and what the
 * gyro's tilt is wrong by.
 * <p>
 * It is not used while tags or camera mounts are estimated, whatever the setting: the floor is what keeps those level, so the robot is then
 * held to it strictly.
 */
public class GyroTiltConfig {
    /** Whether the gyro's roll and pitch tilt the cameras. */
    public boolean isEnabled = false;
    /** How much the robot's height may vary, as a standard deviation in meters. Two or three times this still fits. */
    public double heightStandardDeviationMeters = 0.05;
    /** How far the gyro's roll and pitch may be from the robot's real ones, as a standard deviation in radians. */
    public double tiltStandardDeviationRadians = Math.toRadians(1);
}
