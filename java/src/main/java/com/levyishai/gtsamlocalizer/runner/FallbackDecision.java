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
