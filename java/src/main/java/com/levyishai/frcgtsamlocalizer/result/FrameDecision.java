package com.levyishai.frcgtsamlocalizer.result;

/**
 * Whether a tag frame was accepted, and why not.
 */
public enum FrameDecision {
    ACCEPTED(0),
    REJECTED_CHI_SQUARE(1),
    REJECTED_TOO_OLD(2),
    REJECTED_TOO_NEW(3),
    REJECTED_NOT_INITIALIZED(4),
    REJECTED_UNKNOWN_CAMERA(5),
    REJECTED_NO_KNOWN_TAGS(6),
    /** A corner is behind the camera, or outside the part of the view the lens model describes. */
    REJECTED_OUT_OF_VIEW(7),
    REJECTED_INVALID(8);

    /** The code in the binary format, which never changes. */
    public final int code;

    FrameDecision(int code) {
        this.code = code;
    }
}
