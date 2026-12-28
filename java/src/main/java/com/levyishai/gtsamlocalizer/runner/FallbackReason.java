/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.runner;

/**
 * Why {@link GTSAMFallbackPolicy} uses the localizer's pose or the other pose source's. The problems are checked in the order listed, and
 * the first one found is the reason.
 */
public enum FallbackReason {
    /** The localizer is usable, and has been for long enough to use its pose. */
    USING_LOCALIZER,
    /** The caller turned the localizer off. */
    DISABLED,
    /** The newest result is faulted, or the status has a {@link FaultCode} other than NONE. */
    FAULT,
    /** A batch has waited longer than the runner's stall limit. */
    STALLED,
    /** The runner's queue is full, and whole batches are being dropped. */
    OVERLOADED,
    /** No result since the localizer started, or a result without a pose. */
    NO_POSE,
    /** The newest result's health is LOST. */
    LOST,
    /** The localizer is usable, but not yet for as many cycles in a row as switching back to it needs. */
    SWITCHING_BACK
}
