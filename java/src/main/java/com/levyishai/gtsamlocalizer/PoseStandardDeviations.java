package com.levyishai.gtsamlocalizer;

/**
 * Standard deviations of a pose or a motion, along and about the axes of its own frame (for the robot: x forward, y left, z up).
 *
 * @param x     along the x axis, in meters
 * @param y     along the y axis, in meters
 * @param z     along the z axis, in meters
 * @param roll  about the x axis, in radians
 * @param pitch about the y axis, in radians
 * @param yaw   about the z axis, in radians
 */
public record PoseStandardDeviations(double x, double y, double z, double roll, double pitch, double yaw) {
}
