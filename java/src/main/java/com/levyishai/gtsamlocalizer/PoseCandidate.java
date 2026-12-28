/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import edu.wpi.first.math.geometry.Pose3d;

/**
 * A robot pose solved without the localizer, such as PhotonVision's multi-tag or single-tag estimate. The localizer uses candidates only to
 * reinitialize, when it is lost (which includes having no pose yet) or a batch requests it, and only from candidates that agree (see
 * {@link com.levyishai.gtsamlocalizer.config.ReinitConfig}).
 *
 * @param cameraID     the ID of the camera whose frame gave the pose. With the capture time, it pairs the candidate with that frame's tags
 *                     when the frame is in the same batch, for extra checks
 * @param timeSeconds  the frame's capture time, on the robot clock, in seconds
 * @param fieldToRobot the robot's pose on the field
 * @param ambiguity    the solve's ambiguity as PhotonVision reports it, from 0 to 1, lower being better; it must be at least zero, and is
 *                     used only when {@code tagCount} is 1
 * @param tagCount     how many tags the solve used, at least 1. A single-tag candidate is trusted only with a low ambiguity and a heading
 *                     close to the localizer's, so only multi-tag candidates can give a localizer its first pose
 */
public record PoseCandidate(int cameraID, double timeSeconds, Pose3d fieldToRobot, double ambiguity, int tagCount) {
}
