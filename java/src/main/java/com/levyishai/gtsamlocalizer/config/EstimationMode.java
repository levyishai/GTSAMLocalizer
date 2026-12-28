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
