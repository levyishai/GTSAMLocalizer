/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import java.util.Arrays;

/**
 * One detected tag, as PhotonVision reports it.
 *
 * @param tagID         the tag's ID
 * @param cornersPixels the 4 corners as {x0, y0, x1, y1, x2, y2, x3, y3}, in pixels of the raw (distorted) image, with the origin at the
 *                      top left, x to the right and y down. The corners go counter-clockwise around the tag from its bottom left corner,
 *                      the order of PhotonVision's {@code PhotonTrackedTarget.getDetectedCorners()}. Copied in and out
 */
public record TagObservation(int tagID, double[] cornersPixels) {
    /** The length of {@code cornersPixels}: 4 corners, with 2 coordinates each. */
    public static final int CORNER_COORDINATE_COUNT = 8;

    /**
     * @param tagID         the tag's ID
     * @param cornersPixels the 4 corners as {x0, y0, x1, y1, x2, y2, x3, y3}, as the record describes them; copied
     * @throws IllegalArgumentException if {@code cornersPixels} does not hold 8 values
     */
    public TagObservation {
        if (cornersPixels.length != CORNER_COORDINATE_COUNT)
            throw new IllegalArgumentException("A tag has 4 corners, so 8 coordinates, not " + cornersPixels.length);
        cornersPixels = cornersPixels.clone();
    }

    /**
     * @return a copy of the corner coordinates
     */
    @Override
    public double[] cornersPixels() {
        return cornersPixels.clone();
    }

    @Override
    public boolean equals(Object other) {
        if (this == other)
            return true;
        if (!(other instanceof TagObservation that))
            return false;
        return tagID == that.tagID && Arrays.equals(cornersPixels, that.cornersPixels);
    }

    @Override
    public int hashCode() {
        return 31 * Integer.hashCode(tagID) + Arrays.hashCode(cornersPixels);
    }

    @Override
    public String toString() {
        return "TagObservation[tagID=" + tagID + ", cornersPixels=" + Arrays.toString(cornersPixels) + "]";
    }
}
