/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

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
