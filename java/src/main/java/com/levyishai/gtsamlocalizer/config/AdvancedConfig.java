package com.levyishai.gtsamlocalizer.config;

/**
 * How the localizer works inside: its solver, its floor, when it rejects a frame, when it recovers. The defaults are meant for every robot, and
 * a pose that is off almost never comes from here: look at the cameras' poses and the gyro's signs first. Compare a change on a log of your
 * own, solved with and without it.
 */
public class AdvancedConfig {
    /** The rate, in hertz, of the fixed time grid of robot poses the smoother estimates. Odometry connects them. */
    public double poseKeyRateHertz = 50;
    /** How far back in time the smoother keeps robot poses, in seconds. Frames captured before that are rejected. */
    public double smootherLagSeconds = 2.0;
    /** How many smoother updates pass between relinearizations. */
    public int relinearizeSkip = 1;
    /** The shortest time between recalculations of the pose covariance, which costs solver time, in seconds. */
    public double covarianceIntervalSeconds = 0.1;
    /**
     * When anything is estimated: the shortest time between estimation reports in the results, in seconds. The estimated quantities'
     * covariances, which the frame gate uses, are recalculated at the same rate.
     */
    public double estimationReportIntervalSeconds = 1.0;
    /**
     * When anything is estimated: the shortest time between smoother updates, in seconds. Estimated tags tie the whole graph together,
     * which makes an update far more expensive. Between updates the pose follows odometry, and new frames wait for the next update.
     */
    public double estimationUpdateIntervalSeconds = 0.1;
    /** The corner error, in standard deviations, beyond which the robust (Huber) loss grows linearly instead of quadratically. */
    public double huberThreshold = 1.345;
    /** A whole frame is rejected when its chi-square value is above this quantile of its chi-square distribution. */
    public double frameGateProbability = 0.999;
    /** A frame captured up to this long after the newest odometry waits for odometry to reach it, in seconds; a later one is rejected. */
    public double maximumFrameWaitSeconds = 0.1;
    /** The flat floor: how much the robot's height may vary, as a standard deviation in meters. */
    public double planarHeightStandardDeviationMeters = 0.001;
    /** The flat floor: how much the robot's roll and pitch may vary, as a standard deviation in radians. */
    public double planarTiltStandardDeviationRadians = 0.001;
    /** Tilting the cameras with the robot, by the gyro's roll and pitch. On by default; the gyro's signs need one check. */
    public GyroTiltConfig gyroTilt = new GyroTiltConfig();
    /** Health becomes DEGRADED after this long without an accepted tag frame, in seconds. */
    public double degradedAfterSeconds = 1.5;
    /** Health becomes LOST after this long without an accepted tag frame, in seconds. */
    public double lostAfterSeconds = 5.0;
    /** Odometry steps longer than this, in seconds, are dropped as invalid. */
    public double maximumOdometryStepSeconds = 0.5;
    /** Odometry steps that move farther than this, in meters, are dropped as invalid. */
    public double maximumOdometryStepMeters = 1.0;
    /** Odometry steps that turn more than this, in radians, are dropped as invalid. */
    public double maximumOdometryStepRadians = 1.0;
    /** Tag frames with a corner coordinate beyond this, in pixels, are dropped as invalid. */
    public double maximumAbsolutePixel = 100000;
    /** Input poses with a coordinate beyond this, in meters, are dropped as invalid. */
    public double maximumAbsoluteFieldCoordinateMeters = 100;
    /** Input standard deviations below this are raised to it, which keeps the solver well conditioned. */
    public double minimumStandardDeviation = 1e-6;
    /** Input standard deviations above this are lowered to it. */
    public double maximumStandardDeviation = 1e3;
    /**
     * A gap of up to this long between odometry steps, in seconds, such as from a CAN dropout, is bridged by a step that allows any motion
     * the robot could make in the gap. A longer jump in the odometry time that the next step confirms is taken as a clock change: the
     * localizer starts over without a pose. A single step that far from the rest is dropped.
     */
    public double maximumOdometryGapSeconds = 2.0;
    /** Reinitialization settings. */
    public ReinitConfig reinit = new ReinitConfig();
}
