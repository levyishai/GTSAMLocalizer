/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.result;

/**
 * What the localizer did with a tag frame.
 */
public enum FrameDecision {
    /** The frame was added to the solver. */
    ACCEPTED(0),
    /** Its corners disagree with the current estimate by more than the frame gate allows. */
    REJECTED_CHI_SQUARE(1),
    /** It was captured before the smoother's window, or before the odometry history. */
    REJECTED_TOO_OLD(2),
    /** It was captured more than the config's maximum frame wait after the newest odometry. */
    REJECTED_TOO_NEW(3),
    /** The localizer has no pose yet. */
    REJECTED_NOT_INITIALIZED(4),
    /** Its camera ID is not in the config. */
    REJECTED_UNKNOWN_CAMERA(5),
    /** None of its tags is in the layout. */
    REJECTED_NO_KNOWN_TAGS(6),
    /** A corner is behind the camera, or outside the part of the view the lens model describes. */
    REJECTED_OUT_OF_VIEW(7),
    /**
     * Its values are invalid. Invalid frames are normally dropped before solving, without a report, and counted in
     * {@link InputProblemCounts#tagFrames()}.
     */
    REJECTED_INVALID(8);

    /** The value's code in the binary format, which never changes. */
    public final int code;

    FrameDecision(int code) {
        this.code = code;
    }
}
