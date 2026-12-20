package com.levyishai.gtsamlocalizer.config;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;

import java.util.TreeMap;

/**
 * Every setting of the localizer, with the core's starting values, to be tuned from logs. The fields mirror the native config one to one.
 */
public class GTSAMLocalizerConfig {
    public TreeMap<Integer, TagConfig> tags = new TreeMap<>();
    public TagEstimationConfig tagEstimation = new TagEstimationConfig();
    /** The robot really moved this many times the distance odometry reports (a wheel radius error). Estimated, it starts here. */
    public double odometryScale = 1.0;
    public EstimationMode odometryScaleMode = EstimationMode.FIXED;
    public double odometryScalePriorStandardDeviation = 0.01;
    public TreeMap<Integer, CameraConfig> cameras = new TreeMap<>();
    /** The field's size, from the tag layout. The defaults are the 2026 field. */
    public double fieldLengthMeters = 16.541;
    public double fieldWidthMeters = 8.069;
    /** Robot poses are created on a fixed time grid at this rate. */
    public double poseKeyRateHertz = 50;
    /** How far back in time the smoother keeps robot poses. Older frames are rejected. */
    public double smootherLagSeconds = 2.0;
    /** The smoother relinearizes after this many updates. */
    public int relinearizeSkip = 10;
    /** The pose covariance is recalculated at most this often, in robot time. */
    public double covarianceIntervalSeconds = 0.1;
    /** When any quantity is estimated, the results carry an estimation report at most this often, in robot time. */
    public double estimationReportIntervalSeconds = 1.0;
    /** When any quantity is estimated, the smoother is updated at most this often, in robot time. */
    public double estimationUpdateIntervalSeconds = 0.1;
    /** Pixel error, in standard deviations, after which the robust loss stops growing quadratically. */
    public double huberThreshold = 1.345;
    /** A frame is rejected when its chi-square value is above this quantile of its chi-square distribution. */
    public double frameGateProbability = 0.999;
    /** A frame captured more than this long after the newest odometry waits for odometry. Later than that, it is rejected. */
    public double maximumFrameWaitSeconds = 0.1;
    /** The flat floor: tight standard deviations on the robot's height, roll and pitch. */
    public double planarHeightStandardDeviationMeters = 0.001;
    public double planarTiltStandardDeviationRadians = 0.001;
    /** Health becomes DEGRADED after this long without an accepted tag frame, and LOST after the second limit. */
    public double degradedAfterSeconds = 1.5;
    public double lostAfterSeconds = 5.0;
    /** Inputs above these limits are treated as invalid and dropped. */
    public double maximumOdometryStepSeconds = 0.5;
    public double maximumOdometryStepMeters = 1.0;
    public double maximumOdometryStepRadians = 1.0;
    public double maximumAbsolutePixel = 100000;
    public double maximumAbsoluteFieldCoordinateMeters = 100;
    /** Input standard deviations are limited to this range, which keeps the solver well conditioned. */
    public double minimumStandardDeviation = 1e-6;
    public double maximumStandardDeviation = 1e3;
    /** A gap between odometry steps up to this long is bridged by a step that says the robot may have moved as far as it can in the gap. */
    public double maximumOdometryGapSeconds = 2.0;
    /** How far the robot can move during an odometry gap. */
    public double maximumSpeedMetersPerSecond = 6.0;
    public double maximumAngularSpeedRadiansPerSecond = 4 * Math.PI;
    public ReinitConfig reinit = new ReinitConfig();

    /**
     * @param layout the tag layout, such as the official one for the season
     * @return a config with the layout's tags, all of the default size, and its field size
     */
    public static GTSAMLocalizerConfig createFromLayout(AprilTagFieldLayout layout) {
        final GTSAMLocalizerConfig config = new GTSAMLocalizerConfig();
        for (AprilTag tag : layout.getTags())
            config.tags.put(tag.ID, new TagConfig(tag.pose));
        config.fieldLengthMeters = layout.getFieldLength();
        config.fieldWidthMeters = layout.getFieldWidth();
        return config;
    }
}
