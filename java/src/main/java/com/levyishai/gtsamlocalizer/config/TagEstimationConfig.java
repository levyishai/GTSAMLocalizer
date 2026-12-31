package com.levyishai.gtsamlocalizer.config;

/**
 * Whether and how tag poses are estimated, to learn a field whose tags are not exactly where the layout says. The presets
 * {@link #createLearn()} and {@link #createLearnFull()} cover the usual cases. To use what was learned without changing it, make
 * the config from the learned field layout and keep {@link EstimationMode#FIXED}.
 */
public class TagEstimationConfig {
    /** Whether tag poses are estimated. */
    public EstimationMode mode = EstimationMode.FIXED;
    /** What holds the estimated map's overall position and heading in place. */
    public TagGauge gauge = TagGauge.AVERAGE;
    /** The tag held in place with {@link TagGauge#REFERENCE_TAG}. */
    public int referenceTagID = 8;
    /** Which parts of the reference tag's pose are held. */
    public ReferenceTagHold referenceTagHold = ReferenceTagHold.FULL_POSE;
    /** The prior every estimated tag gets at its layout pose: the standard deviation on each translation axis, in meters... */
    public double priorPositionStandardDeviationMeters = 0.02;
    /** ...and on each rotation axis, in radians. */
    public double priorAngleStandardDeviationRadians = 1.5 * Math.PI / 180;
    /** How tightly the reference tag's held parts are held, as a standard deviation in meters and radians. */
    public double referenceTagHoldStandardDeviation = 1e-4;

    /**
     * @return a config that estimates tags, for a field whose layout is close to right: priors of 2 cm and 1.5 degrees
     */
    public static TagEstimationConfig createLearn() {
        final TagEstimationConfig config = new TagEstimationConfig();
        config.mode = EstimationMode.ESTIMATED;
        return config;
    }

    /**
     * @return a config that estimates tags, for a field whose layout may be far off: priors of 10 cm and 5 degrees, so a badly placed tag
     * can move, and a reference tag (if one is used) that holds only its x, y and yaw. Camera mounts and intrinsics should be calibrated
     * and FIXED with it
     */
    public static TagEstimationConfig createLearnFull() {
        final TagEstimationConfig config = createLearn();
        config.referenceTagHold = ReferenceTagHold.PLANAR_POSE;
        config.priorPositionStandardDeviationMeters = 0.10;
        config.priorAngleStandardDeviationRadians = 5 * Math.PI / 180;
        return config;
    }
}
