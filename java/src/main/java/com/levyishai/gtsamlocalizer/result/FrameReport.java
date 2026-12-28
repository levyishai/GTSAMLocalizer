/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.result;

import java.util.List;

/**
 * What happened to one tag frame. A frame captured shortly after the newest odometry waits for odometry to reach it, so its report comes in
 * the result of the batch that decides it.
 *
 * @param cameraID           the frame's camera ID
 * @param captureTimeSeconds the frame's capture time, on the robot clock, in seconds
 * @param decision           whether it was accepted, and why not
 * @param chiSquare          the frame's chi-square value against the current estimate; zero if it was rejected before the gate
 * @param chiSquareThreshold the gate's threshold for the frame; zero if it was rejected before the gate
 * @param rmsPixelError      the RMS distance, in pixels, between the detected corners and where the current estimate puts them, before the
 *                           frame was added; zero if it was rejected before the gate
 * @param tagIDs             the frame's tags that are in the layout
 */
public record FrameReport(int cameraID, double captureTimeSeconds, FrameDecision decision, double chiSquare, double chiSquareThreshold,
                          double rmsPixelError, List<Integer> tagIDs) {
}
