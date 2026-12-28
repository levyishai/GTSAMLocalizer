package com.levyishai.gtsamlocalizer.result;

/**
 * How recently the localizer accepted a tag frame. A reset counts as an accepted frame, since it is a pose robot code trusts.
 */
public enum Health {
    /** A frame was accepted within the config's {@code degradedAfterSeconds}. */
    OK(0),
    /** No frame was accepted for longer than {@code degradedAfterSeconds}: the pose follows odometry alone. */
    DEGRADED(1),
    /** No frame was accepted for longer than {@code lostAfterSeconds}, the localizer has no pose, or it is faulted. */
    LOST(2);

    /** The value's code in the binary format, which never changes. */
    public final int code;

    Health(int code) {
        this.code = code;
    }
}
