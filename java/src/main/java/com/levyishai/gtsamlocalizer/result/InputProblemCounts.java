/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.result;

/**
 * Counts of input problems since the localizer was created. Invalid inputs never fault the localizer: they are dropped and counted.
 *
 * @param odometry          odometry steps dropped as invalid, or for overlapping earlier steps
 * @param resets            resets dropped as invalid, or as older than the kept odometry history
 * @param tagFrames         tag frames dropped as invalid, such as for a repeated tag ID or a corner that is not finite. A frame without
 *                          tags is ignored and not counted, so a caller can pass every frame a camera produced
 * @param poseCandidates    pose candidates dropped as invalid
 * @param unknownTags       detections of tags that are not in the layout, which are ignored
 * @param odometryGaps      gaps between odometry steps, each bridged by a step that allows any motion the robot could make in the gap
 * @param odometryTimeJumps jumps in the odometry time too large to bridge; each one starts the localizer over without a pose, until a reset
 *                          or a reinitialization
 */
public record InputProblemCounts(int odometry, int resets, int tagFrames, int poseCandidates, int unknownTags, int odometryGaps,
                                 int odometryTimeJumps) {
}
