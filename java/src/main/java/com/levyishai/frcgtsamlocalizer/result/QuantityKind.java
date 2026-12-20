package com.levyishai.frcgtsamlocalizer.result;

/**
 * A quantity the localizer can estimate.
 */
public enum QuantityKind {
    TAG_POSE(0),
    CAMERA_MOUNT(1),
    CAMERA_INTRINSICS(2),
    CAMERA_TIME_OFFSET(3),
    ODOMETRY_SCALE(4);

    /** The code in the binary format, which never changes. */
    public final int code;

    QuantityKind(int code) {
        this.code = code;
    }
}
