/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.config;

/**
 * What holds the whole tag map in place when tags are estimated. The data measures tags only relative to each other and to the robot, so
 * the map's overall position and heading need something else.
 */
public enum TagGauge {
    /** Every tag has a prior at its layout pose, so the average of all tags holds the map, and one badly placed tag barely moves it. */
    AVERAGE(0),
    /**
     * One tag, the reference, is held at its layout pose. A small heading error in that one tag turns the whole map (0.5 degrees is about
     * 7 cm at 8 m), so this suits a reference tag whose pose was measured.
     */
    REFERENCE_TAG(1);

    /** The value's code in the binary format, which never changes. */
    public final int code;

    TagGauge(int code) {
        this.code = code;
    }
}
