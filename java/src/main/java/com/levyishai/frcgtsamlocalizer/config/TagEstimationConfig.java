package com.levyishai.frcgtsamlocalizer.config;

/**
 * Tag estimation. The modes are presets of it: LEARN and LEARN-FULL estimate tags, with narrow and wide priors. MATCH is FIXED with a learned
 * map loaded.
 */
public class TagEstimationConfig {
    public EstimationMode mode = EstimationMode.FIXED;
    public TagGauge gauge = TagGauge.AVERAGE;
    public int referenceTagID = 8;
    public ReferenceTagHold referenceTagHold = ReferenceTagHold.FULL_POSE;
    /** The prior every estimated tag gets at its layout pose, on each translation and each rotation axis. */
    public double priorPositionStandardDeviationMeters = 0.02;
    public double priorAngleStandardDeviationRadians = 1.5 * Math.PI / 180;
    /** How tightly the reference tag's held parts are held, in meters and radians. */
    public double referenceTagHoldStandardDeviation = 1e-4;

    /**
     * @return LEARN, for a field whose layout is close to right: priors of 2 cm and 1.5 degrees
     */
    public static TagEstimationConfig createLearn() {
        final TagEstimationConfig config = new TagEstimationConfig();
        config.mode = EstimationMode.ESTIMATE;
        return config;
    }

    /**
     * @return LEARN-FULL, for a new field: priors of 10 cm and 5 degrees, so a badly placed tag can move, and a reference tag (if used) that
     * holds only its x, y and yaw. It needs calibrated, FIXED camera mounts and intrinsics.
     */
    public static TagEstimationConfig createLearnFull() {
        final TagEstimationConfig config = createLearn();
        config.referenceTagHold = ReferenceTagHold.PLANAR_POSE;
        config.priorPositionStandardDeviationMeters = 0.10;
        config.priorAngleStandardDeviationRadians = 5 * Math.PI / 180;
        return config;
    }
}
