package com.levyishai.gtsamlocalizer.result;

/**
 * A quantity the localizer can estimate.
 */
public enum QuantityKind {
    /** A tag's pose on the field. */
    TAG_POSE(0),
    /** A camera's pose on the robot. */
    CAMERA_MOUNT(1),
    /** A camera's lens model. */
    CAMERA_INTRINSICS(2),
    /** A camera's time offset. */
    CAMERA_TIME_OFFSET(3),
    /** The odometry scale. */
    ODOMETRY_SCALE(4);

    /** The value's code in the binary format, which never changes. */
    public final int code;

    QuantityKind(int code) {
        this.code = code;
    }
}
