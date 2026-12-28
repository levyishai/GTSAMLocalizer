/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.config;

/**
 * Which parts of the reference tag's pose are held at its layout pose, with {@link TagGauge#REFERENCE_TAG}.
 */
public enum ReferenceTagHold {
    /** Its whole pose: the reference tag is a constant. The default of {@link TagEstimationConfig#createLearn()}. */
    FULL_POSE(0),
    /**
     * Only its x, y and yaw; its height, roll and pitch are estimated like every other tag's. The default of
     * {@link TagEstimationConfig#createLearnFull()}.
     */
    PLANAR_POSE(1);

    /** The value's code in the binary format, which never changes. */
    public final int code;

    ReferenceTagHold(int code) {
        this.code = code;
    }
}
