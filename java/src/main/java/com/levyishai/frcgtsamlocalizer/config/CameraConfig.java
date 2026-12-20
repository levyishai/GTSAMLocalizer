package com.levyishai.frcgtsamlocalizer.config;

import com.levyishai.frcgtsamlocalizer.PoseStandardDeviations;
import edu.wpi.first.math.geometry.Transform3d;

/**
 * One camera: where it is on the robot, its lens, and which of these the localizer estimates.
 */
public class CameraConfig {
    /** The intrinsics: {fx, fy, cx, cy, k1, k2, p1, p2, k3, k4, k5, k6}, focal lengths and principal point in pixels, distortion in OpenCV's order. */
    public static final int INTRINSICS_COUNT = 12;

    /** The camera's pose relative to the robot, in WPILib's camera frame (x forward, y left, z up). */
    public Transform3d robotToCamera = new Transform3d();
    public double[] intrinsics = new double[INTRINSICS_COUNT];
    public double pixelStandardDeviation = 1.0;
    /** How much later than its reported capture time the camera really captures a frame. */
    public double timeOffsetSeconds = 0;
    public EstimationMode mountMode = EstimationMode.FIXED;
    public EstimationMode intrinsicsMode = EstimationMode.FIXED;
    public EstimationMode timeOffsetMode = EstimationMode.FIXED;
    /** The priors of the estimated quantities, around the values above. The mount's are in its own frame. */
    public PoseStandardDeviations mountPriorStandardDeviations = new PoseStandardDeviations(0.01, 0.01, 0.01, Math.PI / 180, Math.PI / 180,
            Math.PI / 180);
    /** 5 pixels on the focal lengths and principal point, 0.01 on the radial coefficients and 0.001 on the tangential ones. */
    public double[] intrinsicsPriorStandardDeviations = {5, 5, 5, 5, 0.01, 0.01, 0.001, 0.001, 0.01, 0.01, 0.01, 0.01};
    public double timeOffsetPriorStandardDeviationSeconds = 0.005;

    /**
     * Sets the intrinsics from a camera calibration in PhotonVision's form.
     *
     * @param cameraMatrix           the 3 by 3 camera matrix, in row-major order
     * @param distortionCoefficients the 8 distortion coefficients, in OpenCV's order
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
