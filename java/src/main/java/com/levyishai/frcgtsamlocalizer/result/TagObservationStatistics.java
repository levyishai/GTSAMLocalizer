package com.levyishai.frcgtsamlocalizer.result;

/**
 * How a tag was seen in the accepted frames. View angles are between the tag's face normal and the direction to the camera.
 *
 * @param rmsPixelError the RMS pixel error of the tag's corners in accepted frames, before the frame was added
 */
public record TagObservationStatistics(int frameCount, double minimumDistanceMeters, double maximumDistanceMeters,
                                       double minimumViewAngleRadians, double maximumViewAngleRadians, double rmsPixelError) {
}
