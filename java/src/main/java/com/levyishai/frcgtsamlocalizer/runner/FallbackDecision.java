package com.levyishai.frcgtsamlocalizer.runner;

/**
 * One cycle's decision of the fallback policy.
 *
 * @param isUsingLocalizer whether the robot should use the localizer's pose; otherwise the existing estimator's
 * @param shouldRestart    whether to restart the localizer now, from the existing estimator's pose
 * @param reason           why, which robot code logs
 * @param hasChanged       whether isUsingLocalizer or the reason differs from the previous cycle's, a transition to log
 */
public record FallbackDecision(boolean isUsingLocalizer, boolean shouldRestart, FallbackReason reason, boolean hasChanged) {
}
