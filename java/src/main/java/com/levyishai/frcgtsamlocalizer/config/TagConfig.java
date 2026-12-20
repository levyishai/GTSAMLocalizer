package com.levyishai.frcgtsamlocalizer.config;

import edu.wpi.first.math.geometry.Pose3d;

/**
 * One tag of the layout.
 */
public class TagConfig {
    public static final double DEFAULT_SIZE_METERS = 6.5 * 0.0254;

    public Pose3d fieldToTag;
    public double sizeMeters;

    public TagConfig(Pose3d fieldToTag, double sizeMeters) {
        this.fieldToTag = fieldToTag;
        this.sizeMeters = sizeMeters;
    }

    public TagConfig(Pose3d fieldToTag) {
        this(fieldToTag, DEFAULT_SIZE_METERS);
    }
}
