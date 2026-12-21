package com.levyishai.gtsamlocalizer;

import edu.wpi.first.math.geometry.Transform3d;

/**
 * How the robot moved between two times, as its odometry (wheels and gyro) measured it.
 * <p>
 * Steps are expected in time order, each starting where the previous one ended, as consecutive odometry samples give them. A short gap
 * between steps is bridged with the uncertainty of the robot moving at full speed; a step that overlaps earlier ones is dropped. Invalid
 * steps (a time below zero or not finite, an end not after the start, or a step longer or larger than the config's limits) are dropped and
 * counted.
 *
 * @param startTimeSeconds   the robot clock time the motion starts, in seconds
 * @param endTimeSeconds     the robot clock time the motion ends, in seconds
 * @param motion             the motion in the robot's frame at the start time: the start pose transformed by it is the end pose. For
 *                           odometry poses {@code start} and {@code end}, it is {@code new Transform3d(start, end)}
 * @param standardDeviations the motion's uncertainty, in the robot's frame at the start time; every value must be above zero
 */
public record OdometryStep(double startTimeSeconds, double endTimeSeconds, Transform3d motion, PoseStandardDeviations standardDeviations) {
}
