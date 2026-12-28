/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

/**
 * Thrown when the localizer cannot be used from Java: its native library cannot be loaded, a native call fails, or the localizer is closed.
 * Problems inside the solver never throw; they show as faulted results.
 */
public class GTSAMLocalizerException extends RuntimeException {
    /**
     * @param message what went wrong
     */
    public GTSAMLocalizerException(String message) {
        super(message);
    }
}
