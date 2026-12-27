package com.levyishai.gtsamlocalizer.config;

import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation2d;

import java.util.TreeMap;

/**
 * Every setting of the localizer. The defaults are reasonable starting values: usually only the tags ({@link #createFromLayout}) and the
 * cameras need setting. The localizer copies the config when it is created. All times are robot clock seconds.
 */
public class GTSAMLocalizerConfig {
    /** The tag layout, by tag ID. Detections of other tags are ignored. */
    public TreeMap<Integer, TagConfig> tags = new TreeMap<>();
    /** Whether and how tag poses are estimated. */
    public TagEstimationConfig tagEstimation = new TagEstimationConfig();
    /**
     * How many times farther the robot really moves than its odometry reports, which corrects a wheel radius error. When estimated, the
     * estimate starts here.
     */
    public double odometryScale = 1.0;
    /** Whether the odometry scale is estimated. */
    public EstimationMode odometryScaleMode = EstimationMode.FIXED;
    /** The prior standard deviation of an estimated odometry scale. */
    public double odometryScalePriorStandardDeviation = 0.01;
    /** The cameras, by camera ID: the ID that tag frames and pose candidates carry. */
    public TreeMap<Integer, CameraConfig> cameras = new TreeMap<>();
    /** The field's length along x, in meters; pose candidates outside the field are not trusted. The default is the 2026 field's. */
    public double fieldLengthMeters = 16.541;
    /** The field's width along y, in meters. The default is the 2026 field's. */
    public double fieldWidthMeters = 8.069;
    /**
     * The field's center in the coordinates of the tags' poses, with x toward the blue alliance wall. The default is WPILib's own
     * coordinates, whose origin is the center. {@link #createFromLayout} takes it from the layout's origin.
     */
    public Pose2d fieldCenter = Pose2d.ZERO;
    /** The rate, in hertz, of the fixed time grid of robot poses the smoother estimates. Odometry connects them. */
    public double poseKeyRateHertz = 50;
    /** How far back in time the smoother keeps robot poses, in seconds. Frames captured before that are rejected. */
    public double smootherLagSeconds = 2.0;
    /** How many smoother updates pass between relinearizations. */
    public int relinearizeSkip = 10;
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
    /** The robot's top speed, in meters per second, for bridging odometry gaps. */
    public double maximumSpeedMetersPerSecond = 6.0;
    /** The robot's top turn rate, in radians per second, for bridging odometry gaps. */
    public double maximumAngularSpeedRadiansPerSecond = 4 * Math.PI;
    /** Reinitialization settings. */
    public ReinitConfig reinit = new ReinitConfig();
    /**
     * The swerve modules' locations relative to the robot's center, in meters, in the order of the wheel positions, or none when unknown.
     * The localizer does not use them: a batch file carries them once, in its config, for the offline tools that calibrate the modules
     * from the readings {@link com.levyishai.gtsamlocalizer.GTSAMOdometryStepBuilder} puts on every step. The step builder can be made
     * from this same array, so the two cannot differ.
     */
    public Translation2d[] swerveModuleLocations = new Translation2d[0];

    /**
     * The localizer's coordinates are the ones the field's poses are in: an origin set with {@link Field#setOrigin} is respected.
     *
     * @param field a field with its tags, such as {@code Field.loadField(Fields.DEFAULT_FIELD)}
     * @return a config with the field's tags, each of the default size, its size and its center; everything else at its default
     */
    public static GTSAMLocalizerConfig createFromLayout(Field field) {
        final GTSAMLocalizerConfig config = new GTSAMLocalizerConfig();
        for (FieldTag tag : field.getTags())
            config.tags.put(tag.getID(), new TagConfig(tag.getPose().relativeTo(field.getOrigin())));
        config.fieldLengthMeters = field.getFieldLength();
        config.fieldWidthMeters = field.getFieldWidth();
        config.fieldCenter = Pose3d.ZERO.relativeTo(field.getOrigin()).toPose2d();
        return config;
    }
}
