package com.levyishai.frcgtsamlocalizer;

/**
 * Standard deviations of a pose, in the robot's own frame: meters for x, y and z, and radians for roll, pitch and yaw.
 */
public record PoseStandardDeviations(double x, double y, double z, double roll, double pitch, double yaw) {
}
