package com.levyishai.frcgtsamlocalizer.result;

/**
 * Counts of input problems since the localizer was created.
 *
 * @param odometry          odometry steps dropped as invalid, and likewise for the next four
 * @param odometryGaps      gaps between odometry steps, bridged by a step that says the robot may have moved anywhere it could reach
 * @param odometryTimeJumps jumps of the odometry time too large to bridge, each of which starts the graph over without a pose
 */
public record InputProblemCounts(int odometry, int resets, int tagFrames, int poseCandidates, int unknownTags, int odometryGaps,
                                 int odometryTimeJumps) {
}
