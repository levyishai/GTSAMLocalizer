/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import edu.wpi.first.math.geometry.Pose3d;

/**
 * Sets the robot's pose at a time, from a pose robot code trusts, such as the known starting pose of autonomous. The localizer has no pose
 * before its first reset, unless it reinitializes from pose candidates. A reset discards the robot's earlier history; what was learned
 * about the field and the cameras is kept.
 *
 * @param timeSeconds        the robot clock time of the pose, in seconds. A reset newer than the newest odometry waits until odometry
 *                           reaches it; one older than the kept odometry history is dropped
 * @param fieldToRobot       the robot's pose on the field
 * @param standardDeviations how certain the pose is, in the robot's own frame; every value must be above zero
 */
public record PoseReset(double timeSeconds, Pose3d fieldToRobot, PoseStandardDeviations standardDeviations) {
}
