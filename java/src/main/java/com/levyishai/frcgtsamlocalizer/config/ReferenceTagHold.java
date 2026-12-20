package com.levyishai.frcgtsamlocalizer.config;

/**
 * Which parts of the reference tag are held.
 */
public enum ReferenceTagHold {
    /** Its whole pose: it is a constant (LEARN). */
    FULL_POSE(0),
    /** Only its x, y and yaw. Its height, roll and pitch are learned like every other tag's (LEARN-FULL). */
    PLANAR_POSE(1);

    /** The code in the binary format, which never changes. */
    public final int code;

    ReferenceTagHold(int code) {
        this.code = code;
    }
}
