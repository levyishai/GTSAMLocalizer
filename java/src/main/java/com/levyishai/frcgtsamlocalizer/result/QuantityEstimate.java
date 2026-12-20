package com.levyishai.frcgtsamlocalizer.result;

import java.util.List;

/**
 * One estimated quantity's current estimate, and how much the data has told about it.
 *
 * @param id                      the tag ID or camera ID, or 0 for the odometry scale
 * @param value                   a pose as {x, y, z, roll, pitch, yaw} (meters and radians), the 12 intrinsics, a time offset in seconds, or
 *                                the scale
 * @param startValue              the value it started from: the layout or the config, or a loaded map
 * @param standardDeviations      the standard deviations now, in the quantity's own tangent space: for a pose, {roll, pitch, yaw, x, y, z}
 *                                in its own frame
 * @param priorStandardDeviations the configured prior's standard deviations, in the same space
 * @param isTightened             whether some standard deviation is below half its prior's. If not, the data has not helped so far
 */
public record QuantityEstimate(QuantityKind kind, int id, List<Double> value, List<Double> startValue, List<Double> standardDeviations,
                               List<Double> priorStandardDeviations, boolean isTightened) {
}
