package com.levyishai.frcgtsamlocalizer;

import edu.wpi.first.math.geometry.Transform3d;

/**
 * One odometry step: how the robot moved, in its own frame, between two times. All times are seconds on the robot clock.
 */
public record OdometryStep(double startTimeSeconds, double endTimeSeconds, Transform3d motion, PoseStandardDeviations standardDeviations) {
}
