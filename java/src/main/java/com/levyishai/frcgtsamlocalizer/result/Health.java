package com.levyishai.frcgtsamlocalizer.result;

/**
 * How recently the localizer accepted a tag frame: OK, DEGRADED after a while without one, LOST after longer or before any pose.
 */
public enum Health {
    OK(0),
    DEGRADED(1),
    LOST(2);

    /** The code in the binary format, which never changes. */
    public final int code;

    Health(int code) {
        this.code = code;
    }
}
