/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.runner;

/**
 * One cycle's decision of {@link GTSAMFallbackPolicy}.
 *
 * @param isUsingLocalizer whether to use the localizer's pose this cycle; otherwise, use the other pose source
 * @param shouldRestart    whether to restart the localizer now with {@link GTSAMLocalizerRunner#start}, and then reset it to the other pose
 *                         source's pose
 * @param reason           why the decision is what it is
 * @param hasChanged       whether the reason differs from the previous cycle's, which marks a transition worth logging
 */
public record FallbackDecision(boolean isUsingLocalizer, boolean shouldRestart, FallbackReason reason, boolean hasChanged) {
}
