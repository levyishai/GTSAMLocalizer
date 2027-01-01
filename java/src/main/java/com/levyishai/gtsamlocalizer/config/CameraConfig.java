package com.levyishai.gtsamlocalizer.config;

import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import edu.wpi.first.math.geometry.Transform3d;

/**
 * One camera: its pose on the robot, its lens model, its time offset, and which of these the localizer estimates. An estimated quantity
 * starts from its configured value, with a prior of the configured standard deviations around it.
 */
public class CameraConfig {
    /** The number of intrinsics: {fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6}. */
    public static final int INTRINSICS_COUNT = 12;

    /**
     * The camera's pose relative to the robot's origin (the point odometry tracks, normally the robot's center on the floor), in WPILib's
     * convention: x forward, y left, z up, with the camera looking along its own x axis.
     */
    public Transform3d robotToCamera = new Transform3d();
    /**
     * The lens model, {fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6}: the focal lengths and principal point in pixels, then OpenCV's
     * rational distortion coefficients. {@link #setIntrinsics} fills it from a calibration.
     */
    public double[] intrinsics = new double[INTRINSICS_COUNT];
    /** The standard deviation of a detected corner's position, in pixels. */
    public double pixelStandardDeviation = 1.5;
    /** How much later than its reported capture time the camera really captures a frame, in seconds; negative if earlier. */
    public double timeOffsetSeconds = 0;
    /**
     * How far a frame's real capture time may be from the one it reports, frame to frame (after {@link #timeOffsetSeconds}), in seconds:
     * timestamp jitter, the exposure, a rolling shutter's readout. A timing error moves every corner of the frame by its image velocity
     * times the error, which grows with the camera's speed and turn rate, so the localizer counts it as noise shared by the frame's
     * corners. Zero trusts the timestamps exactly; a timing noise set where there is none, as in some simulations, costs the frames
     * information on every fast turn. Its scale is milliseconds: 0.005 is 5 ms.
     */
    public double captureTimeStandardDeviationSeconds = 0.01;
    /**
     * How far a whole tag may be shifted in this camera's picture, all four corners alike, as a standard deviation in pixels along each axis.
     * A tag a little off its place on the field, a camera pointed a little off and a leaning robot all do that, and it does not average out
     * over the corners as their own noise ({@link #pixelStandardDeviation}) does. Zero for none, as
     * in a simulation whose tags are exactly at the layout's poses.
     */
    public double tagShiftStandardDeviationPixels = 15;
    /** Whether the camera's pose on the robot ({@link #robotToCamera}) is estimated. */
    public EstimationMode mountMode = EstimationMode.FIXED;
    /** Whether the lens model ({@link #intrinsics}) is estimated. */
    public EstimationMode intrinsicsMode = EstimationMode.FIXED;
    /** Whether the time offset ({@link #timeOffsetSeconds}) is estimated. */
    public EstimationMode timeOffsetMode = EstimationMode.FIXED;
    /** The prior standard deviations of an estimated camera pose, in the camera's own frame. */
    public PoseStandardDeviations mountPriorStandardDeviations = new PoseStandardDeviations(0.01, 0.01, 0.01, Math.PI / 180, Math.PI / 180,
            Math.PI / 180);
    /**
     * The prior standard deviations of estimated intrinsics, in the order of {@link #intrinsics}. The defaults are 5 pixels on the focal
     * lengths and principal point, 0.01 on the radial coefficients and 0.001 on the tangential ones; set them from how good the calibration
     * is.
     */
    public double[] intrinsicsPriorStandardDeviations = {5, 5, 5, 5, 0.01, 0.01, 0.001, 0.001, 0.01, 0.01, 0.01, 0.01};
    /** The prior standard deviation of an estimated time offset, in seconds. */
    public double timeOffsetPriorStandardDeviationSeconds = 0.005;

    /**
     * Sets the intrinsics from a calibration in OpenCV's form, which PhotonVision reports.
     *
     * @param cameraMatrix           the 3 by 3 camera matrix, row by row
     * @param distortionCoefficients the 8 distortion coefficients, in OpenCV's order {k1, k2, p1, p2, k3, k4, k5, k6}
     * @throws IllegalArgumentException if the matrix does not have 9 values, or the coefficients are not 8
     */
    public void setIntrinsics(double[] cameraMatrix, double[] distortionCoefficients) {
        if (cameraMatrix.length != 9 || distortionCoefficients.length != 8)
            throw new IllegalArgumentException("A camera matrix has 9 values and the distortion 8");
        intrinsics = new double[INTRINSICS_COUNT];
        intrinsics[0] = cameraMatrix[0];
        intrinsics[1] = cameraMatrix[4];
        intrinsics[2] = cameraMatrix[2];
        intrinsics[3] = cameraMatrix[5];
        System.arraycopy(distortionCoefficients, 0, intrinsics, 4, 8);
    }
}
