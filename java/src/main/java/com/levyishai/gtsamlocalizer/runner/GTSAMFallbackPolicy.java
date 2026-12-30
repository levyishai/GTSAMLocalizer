package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import com.levyishai.gtsamlocalizer.result.Health;

/**
 * Decides each cycle whether to use the localizer's pose or another pose source's, such as WPILib's SwerveDrivePoseEstimator. Keep the
 * other source running all the time, so falling back is instant. The localizer is usable while it is enabled, has no fault, stall or
 * overload, has a pose, and is not LOST. Switching back to it needs it usable for a number of cycles in a row, so the choice does not flap.
 * After a fault, the policy asks for a restart, up to a limited number of times over the policy's life; after that, the localizer stays
 * unused. One restart asked for before the localizer's first result, as when a coprocessor boots long after the robot, does not count
 * toward the limit. The poses are not blended, so the pose used can jump at a switch.
 * <p>
 * It decides only from the values it is given, so with AdvantageKit, a replay that feeds it the logged status makes the same decisions on
 * the same cycles. It is not thread-safe; call it from the robot's main loop.
 */
public class GTSAMFallbackPolicy {
    /** The default number of usable cycles in a row before switching back: half a second of a 50 Hz loop. */
    public static final int DEFAULT_CYCLES_TO_SWITCH_BACK = 25;
    /** The default number of restarts the policy asks for, not counting one before the localizer's first result. */
    public static final int DEFAULT_MAXIMUM_RESTARTS = 2;

    private final int cyclesToSwitchBack, maximumRestarts;
    private int consecutiveUsableCycles = 0;
    private int restartCount = 0;
    private boolean hasHadResult = false;
    /**
     * Whether a restart was asked for before the localizer's first result, which does not count toward the limit: it had not run yet, so
     * the restarts are kept for a localizer that ran and failed. Only one is left out, so one that never runs is not restarted forever.
     */
    private boolean hasRestartedBeforeFirstResult = false;
    private boolean isUsingLocalizer = false;
    /**
     * Whether a restart was asked for and has not happened yet, so one fault asks once even while its result is still the newest. A status
     * without a result, or with one that is not faulted, shows the restart happened, after which the next fault may ask again. A restarted
     * localizer that faults on its very first batch may show neither, and then no further restart is asked for.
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
            return FallbackReason.STALLED;
        if (status.isOverloaded())
            return FallbackReason.OVERLOADED;
        if (result == null || !result.hasPose())
            return FallbackReason.NO_POSE;
        if (result.health() == Health.LOST)
            return FallbackReason.LOST;
        return null;
    }

    /**
     * @return false for faults a restart cannot fix: a native library that cannot be used, and a config or map that cannot create a localizer
     */
    private static boolean canRestartFix(FaultCode faultCode, GTSAMLocalizerResult result) {
        if (faultCode == FaultCode.NATIVE_LIBRARY_UNAVAILABLE || faultCode == FaultCode.CREATE_FAILED)
            return false;
        // A status rebuilt from a logged result may carry the result without the runner's fault code.
        return result == null || !result.isCreationFault();
    }

    /**
     * @param cyclesToSwitchBack how many usable cycles in a row it takes to switch to the localizer's pose
     * @param maximumRestarts    how many restarts the policy asks for at most, over its life, not counting one before the localizer's
     *                           first result; 0 for none at all
     */
    public GTSAMFallbackPolicy(int cyclesToSwitchBack, int maximumRestarts) {
        this.cyclesToSwitchBack = cyclesToSwitchBack;
        this.maximumRestarts = maximumRestarts;
    }

    /**
     * Creates a policy with the default switch-back delay and restart limit.
     */
    public GTSAMFallbackPolicy() {
        this(DEFAULT_CYCLES_TO_SWITCH_BACK, DEFAULT_MAXIMUM_RESTARTS);
    }

    /**
     * Decides for one cycle. Call it once per cycle, with the status read before submitting the cycle's batch, so that when the decision
     * asks for a restart, robot code can restart the localizer with {@link GTSAMLocalizerRunner#start} and put a reset to the other pose
     * source's pose into that batch. A fault that a restart cannot fix (a missing native library, or a config that cannot create a
     * localizer) never asks for one.
     *
     * @param isEnabled whether the localizer's pose may be used at all; when false, the decision is always to use the other pose source,
     *                  though a fault still asks for a restart
     * @param status    the runner's status this cycle, or the logged one in replay
     * @return this cycle's decision
     */
    public FallbackDecision update(boolean isEnabled, RunnerStatus status) {
        final GTSAMLocalizerResult result = status.latestResult();
        final boolean isFaulted = status.faultCode() != FaultCode.NONE || (result != null && result.isFaulted());
        final FallbackReason problem = findProblem(isEnabled, status, result, isFaulted);
        if ((result == null && status.faultCode() == FaultCode.NONE) || (result != null && !isFaulted))
            hasRequestedRestart = false;
        hasHadResult |= result != null;
        final int countedRestarts = hasRestartedBeforeFirstResult ? restartCount - 1 : restartCount;
        final boolean shouldRestart = isFaulted && !hasRequestedRestart && countedRestarts < maximumRestarts &&
                canRestartFix(status.faultCode(), result);
        if (shouldRestart) {
            hasRequestedRestart = true;
            hasRestartedBeforeFirstResult |= !hasHadResult;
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

    /**
     * @return how many restarts the policy has asked for so far
     */
    public int getRestartCount() {
        return restartCount;
    }
}
