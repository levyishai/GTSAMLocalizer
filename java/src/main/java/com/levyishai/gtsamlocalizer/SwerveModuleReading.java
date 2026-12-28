package com.levyishai.gtsamlocalizer;

/**
 * What one swerve module's sensors read over an odometry step, before anything is fitted to it. The localizer does not use it: it is
 * saved in batch files, from which the offline tools can calibrate the modules.
 *
 * @param driveDistanceChangeMeters the change of the module's drive distance over the step, in meters, negative when it drove backwards
 * @param startSteeringAngleRadians the module's steering angle at the step's start, in radians, counter-clockwise from the robot's forward
 * @param endSteeringAngleRadians   the module's steering angle at the step's end, in radians
 */
public record SwerveModuleReading(double driveDistanceChangeMeters, double startSteeringAngleRadians, double endSteeringAngleRadians) {
}
