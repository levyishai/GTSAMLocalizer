package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;

/**
 * Decides each cycle whether the robot uses the localizer's pose or the existing estimator's, which runs all the time, so falling back is
 * instant. The localizer is usable while it is enabled, has no fault, no stall and no overload, has a pose, and is not LOST. Switching back
 * to it needs it usable for a number of cycles in a row, so it does not flap. After a fault it asks for a restart, a limited number of times
 * per program run; after that it stays off. There is no blending, so the pose can jump at a switch.
 * <p>
 * It decides only from the values it is given, which robot code logs, so a replay makes the same decisions on the same cycles.
 */
public class GTSAMFallbackPolicy {
    /** Half a second of a 50 Hz loop. */
    public static final int DEFAULT_CYCLES_TO_SWITCH_BACK = 25;
    public static final int DEFAULT_MAXIMUM_RESTARTS = 2;

    private final int cyclesToSwitchBack, maximumRestarts;
    private int consecutiveUsableCycles = 0;
    private int restartCount = 0;
    private boolean isUsingLocalizer = false;
    /**
     * Whether a restart was asked for and has not happened yet, so one fault asks once even while its result is still the newest. A restart
     * clears the newest result, after which the next fault may ask again.
     */
    private boolean hasRequestedRestart = false;
    private FallbackReason previousReason = null;

    /**
     * @return the first reason the localizer is not usable this cycle, or null if it is
     */
    private static FallbackReason findProblem(boolean isEnabled, RunnerStatus status, GTSAMLocalizerResult result, boolean isFaulted) {
        if (!isEnabled)
            return FallbackReason.DISABLED;
        if (isFaulted)
            return FallbackReason.FAULT;
        if (status.isStalled())
            return FallbackReason.STALL;
        if (status.isOverloaded())
            return FallbackReason.OVERLOADED;
        if (result == null || !result.hasPose())
            return FallbackReason.NO_POSE;
        if (result.health() == Health.LOST)
            return FallbackReason.LOST;
        return null;
    }

    /**
     * @return false for faults a restart cannot fix: a native library that cannot be used, and a config that cannot create a localizer
     */
    private static boolean canRestartFix(FaultCode faultCode) {
        return faultCode != FaultCode.NATIVE_LIBRARY_UNAVAILABLE && faultCode != FaultCode.CREATE_FAILED;
    }

    public GTSAMFallbackPolicy(int cyclesToSwitchBack, int maximumRestarts) {
        this.cyclesToSwitchBack = cyclesToSwitchBack;
        this.maximumRestarts = maximumRestarts;
    }

    public GTSAMFallbackPolicy() {
        this(DEFAULT_CYCLES_TO_SWITCH_BACK, DEFAULT_MAXIMUM_RESTARTS);
    }

    /**
     * @param isEnabled whether the localizer may drive the robot (the dashboard switch)
     * @param status    this cycle's runner status, as logged
     * @return this cycle's decision
     */
    public FallbackDecision update(boolean isEnabled, RunnerStatus status) {
        final GTSAMLocalizerResult result = status.latestResult();
        final boolean isFaulted = status.faultCode() != FaultCode.NONE || (result != null && result.isFaulted());
        final FallbackReason problem = findProblem(isEnabled, status, result, isFaulted);
        if ((result == null && status.faultCode() == FaultCode.NONE) || (result != null && !isFaulted))
            hasRequestedRestart = false;
        final boolean shouldRestart = isFaulted && !hasRequestedRestart && restartCount < maximumRestarts && canRestartFix(status.faultCode());
        if (shouldRestart) {
            hasRequestedRestart = true;
            restartCount++;
        }

        consecutiveUsableCycles = problem == null ? consecutiveUsableCycles + 1 : 0;
        if (problem != null)
            isUsingLocalizer = false;
        else if (consecutiveUsableCycles >= cyclesToSwitchBack)
            isUsingLocalizer = true;

        final FallbackReason reason = isUsingLocalizer ? FallbackReason.USING_LOCALIZER : problem == null ? FallbackReason.SWITCHING_BACK : problem;
        final boolean hasChanged = reason != previousReason;
        previousReason = reason;
        return new FallbackDecision(isUsingLocalizer, shouldRestart, reason, hasChanged);
    }

    public int getRestartCount() {
        return restartCount;
    }
}
