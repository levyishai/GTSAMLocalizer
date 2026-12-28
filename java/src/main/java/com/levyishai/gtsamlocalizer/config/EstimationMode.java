/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.config;

/**
 * Whether a quantity is a known constant or estimated. An estimated quantity is a variable the solver refines from the data, starting from
 * its configured value, with a prior of the configured standard deviations around it. Every quantity defaults to FIXED.
 */
public enum EstimationMode {
    /** A constant at its configured value. */
    FIXED(0),
    /** Estimated from the data, with a prior around its configured value. */
    ESTIMATED(1);

    /** The value's code in the binary format, which never changes. */
    public final int code;

    EstimationMode(int code) {
        this.code = code;
    }
}
