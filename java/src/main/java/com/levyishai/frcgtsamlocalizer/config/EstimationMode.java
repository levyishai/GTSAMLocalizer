package com.levyishai.frcgtsamlocalizer.config;

/**
 * Whether a quantity is a known constant, or a variable the solver estimates with a prior around its configured value. Every quantity
 * defaults to FIXED, so turning one switch on never changes anything else.
 */
public enum EstimationMode {
    FIXED(0),
    ESTIMATE(1);

    /** The code in the binary format, which never changes. */
    public final int code;

    EstimationMode(int code) {
        this.code = code;
    }
}
