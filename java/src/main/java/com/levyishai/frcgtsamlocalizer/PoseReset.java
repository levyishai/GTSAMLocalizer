package com.levyishai.frcgtsamlocalizer;

import edu.wpi.first.math.geometry.Pose3d;

/**
 * Sets the robot's pose at a time, for example at the start of autonomous.
 */
public record PoseReset(double timeSeconds, Pose3d fieldToRobot, PoseStandardDeviations standardDeviations) {
}
