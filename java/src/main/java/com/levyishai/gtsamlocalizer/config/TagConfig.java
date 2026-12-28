/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.config;

import edu.wpi.first.math.geometry.Pose3d;

/**
 * One tag of the layout.
 */
public class TagConfig {
    /** The side length of the square whose corners the detector reports, in meters: 6.5 inches for FRC's 36h11 tags. */
    public static final double DEFAULT_SIZE_METERS = 6.5 * 0.0254;

    /** The tag's pose on the field, as WPILib's AprilTagFieldLayout gives it. */
    public Pose3d fieldToTag;
    /** The side length of the tag's square, in meters. */
    public double sizeMeters;

    /**
     * @param fieldToTag the tag's pose on the field, as WPILib's AprilTagFieldLayout gives it
     * @param sizeMeters the side length of the tag's square, in meters
     */
    public TagConfig(Pose3d fieldToTag, double sizeMeters) {
        this.fieldToTag = fieldToTag;
        this.sizeMeters = sizeMeters;
    }

    /**
     * Creates a tag of the default size.
     *
     * @param fieldToTag the tag's pose on the field, as WPILib's AprilTagFieldLayout gives it
     */
    public TagConfig(Pose3d fieldToTag) {
        this(fieldToTag, DEFAULT_SIZE_METERS);
    }
}
