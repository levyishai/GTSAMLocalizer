package com.levyishai.gtsamlocalizer.config;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Translation2d;

import java.util.TreeMap;

/**
 * Every setting of the localizer. A team sets a few of them:
 * <ul>
 *     <li><b>Your robot</b>, before the first drive: {@link #tags} (with {@link #createFromLayout}) and {@link #cameras}.</li>
 *     <li><b>Measured values</b>, with gtsamcalibrator: each camera's {@link CameraConfig#robotToCamera} and
 *     {@link CameraConfig#timeOffsetSeconds}, and {@link #odometryScale}.</li>
 *     <li><b>Options</b>, when needed: {@link #tagEstimation} to learn a field, and the modes of {@link CameraConfig}.</li>
 *     <li><b>Advanced</b>, to leave alone: {@link #advanced}, and each camera's {@link CameraConfig#noiseValues}.</li>
 * </ul>
 * The localizer copies the config when it is created. All times are robot clock seconds.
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
    /** The robot's top speed, in meters per second, for bridging odometry gaps. */
    public double maximumSpeedMetersPerSecond = 6.0;
    /** The robot's top turn rate, in radians per second, for bridging odometry gaps. */
    public double maximumAngularSpeedRadiansPerSecond = 4 * Math.PI;
    /** How the localizer works inside: noise, gates, recovery. Most teams never touch these. */
    public AdvancedConfig advanced = new AdvancedConfig();
    /**
     * The swerve modules' locations relative to the robot's center, in meters, in the order of the wheel positions, or none when unknown.
     * The localizer does not use them: a batch file carries them once, in its config, for the offline tools that calibrate the modules
     * from the readings {@link com.levyishai.gtsamlocalizer.GTSAMOdometryStepBuilder} puts on every step. The step builder can be made
     * from this same array, so the two cannot differ.
     */
    public Translation2d[] swerveModuleLocations = new Translation2d[0];

    /**
     * @param layout a tag layout, such as {@code AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField)}
     * @return a config with the layout's tags, each of the default size, and its field size; everything else at its default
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
