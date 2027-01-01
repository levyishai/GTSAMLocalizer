package com.levyishai.gtsamlocalizer.config;

/**
 * How far a camera's corners and timestamps may be off, which weighs the camera against the odometry. The two pixel values are for a camera that
 * runs at about 1280 by 800; for a very different resolution, scale them with the picture's width.
 */
public class CameraNoiseConfig {
    /** The standard deviation of a detected corner's position, in pixels. */
    public double pixelStandardDeviation = 1.5;
    /**
     * How far a whole tag may be shifted in this camera's picture, all four corners alike, as a standard deviation in pixels along each axis.
     * A tag a little off its place on the field, a camera pointed a little off and a leaning robot all do that, and it does not average out
     * over the corners as their own noise ({@link #pixelStandardDeviation}) does. Zero for none, as
     * in a simulation whose tags are exactly at the layout's poses.
     */
    public double tagShiftStandardDeviationPixels = 15;
    /**
     * How far a frame's real capture time may be from the one it reports, frame to frame (after {@link CameraConfig#timeOffsetSeconds}), in seconds:
     * timestamp jitter, the exposure, a rolling shutter's readout. A timing error moves every corner of the frame by its image velocity
     * times the error, which grows with the camera's speed and turn rate, so the localizer counts it as noise shared by the frame's
     * corners. Zero trusts the timestamps exactly; a timing noise set where there is none, as in some simulations, costs the frames
     * information on every fast turn. Its scale is milliseconds: 0.005 is 5 ms.
     */
    public double captureTimeStandardDeviationSeconds = 0.01;
}
