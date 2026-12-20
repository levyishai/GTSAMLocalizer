package com.levyishai.frcgtsamlocalizer;

/**
 * One detected tag: its ID and its 4 corners {x0, y0, x1, y1, x2, y2, x3, y3}, in distorted pixels, exactly as PhotonVision reports them.
 *
 * @param tagID         the tag's ID
 * @param cornersPixels the 8 corner coordinates, copied
 */
public record TagObservation(int tagID, double[] cornersPixels) {
    public static final int CORNER_COORDINATE_COUNT = 8;

    public TagObservation {
        if (cornersPixels.length != CORNER_COORDINATE_COUNT)
            throw new IllegalArgumentException("A tag has 4 corners, so 8 coordinates, not " + cornersPixels.length);
        cornersPixels = cornersPixels.clone();
    }

    @Override
    public double[] cornersPixels() {
        return cornersPixels.clone();
    }
}
