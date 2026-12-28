/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.result;

import com.levyishai.gtsamlocalizer.PoseCandidate;
import edu.wpi.first.math.geometry.Pose3d;

import java.util.List;

/**
 * One reinitialization, with the evidence behind it.
 *
 * @param timeSeconds                       the robot clock time of the new pose: the newest agreeing candidate's time
 * @param wasRequested                      whether a batch requested it, rather than the localizer being lost
 * @param hadPreviousPose                   whether the localizer had a pose at that time
 * @param previousPose                      the pose it had at that time; the identity without one
 * @param newPose                           the pose it restarted from, on the floor
 * @param distanceMeters                    how far the new position is from the previous one, in meters; zero without a previous pose
 * @param distanceStandardDeviations        how far the new pose is from the previous one, in the previous pose's own standard deviations
 *                                          (x, y and heading together); zero without a previous pose
 * @param agreeingCandidates                how many candidates agreed
 * @param agreeingCameras                   how many cameras the agreeing candidates came from
 * @param candidates                        the agreeing candidates, as they arrived
 * @param isHeadingCorrected                whether it also replaced the heading, because the candidates disagreed with the localizer's
 *                                          (gyro) heading by more than the configured angle, over at least the configured time
 * @param acceptedFramesSincePreviousReinit the tag frames accepted since the previous reinitialization, or since the localizer was created
 * @param rejectedFramesSincePreviousReinit the tag frames rejected since then
 */
public record ReinitEvent(double timeSeconds, boolean wasRequested, boolean hadPreviousPose, Pose3d previousPose, Pose3d newPose,
                          double distanceMeters, double distanceStandardDeviations, int agreeingCandidates, int agreeingCameras,
                          List<PoseCandidate> candidates, boolean isHeadingCorrected, int acceptedFramesSincePreviousReinit,
                          int rejectedFramesSincePreviousReinit) {
}
