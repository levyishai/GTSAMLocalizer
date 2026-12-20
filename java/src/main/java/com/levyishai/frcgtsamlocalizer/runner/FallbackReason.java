package com.levyishai.frcgtsamlocalizer.runner;

/**
 * Why the robot uses the localizer's pose or the existing estimator's, checked in this order.
 */
public enum FallbackReason {
    USING_LOCALIZER,
    DISABLED,
    /** A FAULT result, or a failure on the Java side. */
    FAULT,
    STALL,
    OVERLOADED,
    /** No result since the start, or a result without a pose. */
    NO_POSE,
    LOST,
    /** Everything is fine, for fewer cycles in a row than switching back needs. */
    SWITCHING_BACK
}
