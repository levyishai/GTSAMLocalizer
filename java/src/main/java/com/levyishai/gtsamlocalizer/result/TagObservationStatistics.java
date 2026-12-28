/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.result;

/**
 * How one tag was seen in accepted frames. A view angle is the angle between the tag's face normal and the direction to the camera.
 *
 * @param frameCount              the accepted frames that saw it
 * @param minimumDistanceMeters   the closest a camera saw it from, in meters
 * @param maximumDistanceMeters   the farthest a camera saw it from, in meters
 * @param minimumViewAngleRadians the smallest view angle, in radians
 * @param maximumViewAngleRadians the largest view angle, in radians
 * @param rmsPixelError           the RMS pixel error of its corners in accepted frames, measured before each frame was added
 */
public record TagObservationStatistics(int frameCount, double minimumDistanceMeters, double maximumDistanceMeters,
                                       double minimumViewAngleRadians, double maximumViewAngleRadians, double rmsPixelError) {
}
