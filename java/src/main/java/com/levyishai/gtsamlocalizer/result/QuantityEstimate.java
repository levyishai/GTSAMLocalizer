/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.result;

import java.util.List;

/**
 * One estimated quantity's current estimate, and how much the data has narrowed it.
 *
 * @param kind                    what the quantity is
 * @param id                      the tag ID for a tag pose, the camera ID for a camera quantity, or 0 for the odometry scale
 * @param value                   the estimate: a pose (a tag's on the field, or a camera's on the robot) as {x, y, z, roll, pitch, yaw} in
 *                                meters and radians, the 12 intrinsics, a time offset in seconds, or the scale
 * @param startValue              the value it started from: the config's, or a loaded map's
 * @param standardDeviations      the standard deviations now, in the quantity's own tangent space: for a pose, {roll, pitch, yaw, x, y, z}
 *                                in its own frame
 * @param priorStandardDeviations the prior's standard deviations, in the same space
 * @param isTightened             whether some standard deviation is below half its prior's. If none is, the data has not narrowed the
 *                                quantity so far, so it cannot be learned from this data
 */
public record QuantityEstimate(QuantityKind kind, int id, List<Double> value, List<Double> startValue, List<Double> standardDeviations,
                               List<Double> priorStandardDeviations, boolean isTightened) {
}
