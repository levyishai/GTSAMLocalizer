package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.result.Health;
import com.levyishai.gtsamlocalizer.result.InputProblemCounts;
import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import edu.wpi.first.math.geometry.Pose3d;
import org.junit.jupiter.api.Test;

import java.util.Collections;
import java.util.List;
import java.util.Optional;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The fallback policy decides only from the status it is given, so these tests build the statuses directly.
 */
class GTSAMFallbackPolicyTest {
    private static RunnerStatus createStatus(Health health, boolean isFaulted, boolean isStalled, boolean isOverloaded, FaultCode faultCode) {
        final GTSAMLocalizerResult result = new GTSAMLocalizerResult(1, true, 0, new Pose3d(), false, Collections.nCopies(36, 0.0), 0, 0, 0, 0, health, 0,
                isFaulted, "", List.of(), List.of(), 0, Optional.empty(), new InputProblemCounts(0, 0, 0, 0, 0, 0, 0), 0, 0, List.of());
        return new RunnerStatus(result, isStalled, isOverloaded, 0, 0, 0, 0, 0, 0, faultCode, "", "", false, false);
    }

    private static RunnerStatus createGoodStatus() {
        return createStatus(Health.OK, false, false, false, FaultCode.NONE);
    }

    private static RunnerStatus createFaultedStatus() {
        return createStatus(Health.OK, true, false, false, FaultCode.NONE);
    }

    /**
     * Uses the localizer, then gives it the status, which must make it fall back with the reason.
     */
    private static void assertReasonAfterUsing(FallbackReason expectedReason, boolean isEnabled, RunnerStatus status) {
        final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy(1, 2);
        assertTrue(policy.update(true, createGoodStatus()).isUsingLocalizer());

        final FallbackDecision decision = policy.update(isEnabled, status);

        assertFalse(decision.isUsingLocalizer(), expectedReason.name());
        assertEquals(expectedReason, decision.reason());
        assertTrue(decision.hasChanged());
    }

    @Test
    void localizerIsUsedOnlyAfterItWasUsableForEnoughCyclesInARow() {
        final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy(25, 2);
        for (int cycle = 1; cycle < 25; cycle++) {
            final FallbackDecision decision = policy.update(true, createGoodStatus());
            assertFalse(decision.isUsingLocalizer());
            assertEquals(FallbackReason.SWITCHING_BACK, decision.reason());
        }

        final FallbackDecision decision = policy.update(true, createGoodStatus());

        assertTrue(decision.isUsingLocalizer());
        assertTrue(decision.hasChanged());
        assertEquals(FallbackReason.USING_LOCALIZER, decision.reason());
    }

    @Test
    void anyProblemFallsBackAtOnceWithItsReason() {
        final RunnerStatus noResult = RunnerStatus.EMPTY;
        assertReasonAfterUsing(FallbackReason.DISABLED, false, createGoodStatus());
        assertReasonAfterUsing(FallbackReason.FAULT, true, createFaultedStatus());
        assertReasonAfterUsing(FallbackReason.FAULT, true, createStatus(Health.OK, false, false, false, FaultCode.NATIVE_CALL_FAILED));
        assertReasonAfterUsing(FallbackReason.STALLED, true, createStatus(Health.OK, false, true, false, FaultCode.NONE));
        assertReasonAfterUsing(FallbackReason.OVERLOADED, true, createStatus(Health.OK, false, false, true, FaultCode.NONE));
        assertReasonAfterUsing(FallbackReason.NO_POSE, true, noResult);
        assertReasonAfterUsing(FallbackReason.LOST, true, createStatus(Health.LOST, false, false, false, FaultCode.NONE));
    }

    /**
     * One fault asks for one restart, and restarts stop at the limit, so a localizer that faults again and again stays off.
     */
    @Test
    void faultsAskForALimitedNumberOfRestarts() {
        final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy(25, 2);
        assertTrue(policy.update(true, createFaultedStatus()).shouldRestart());
        assertFalse(policy.update(true, createFaultedStatus()).shouldRestart());

        policy.update(true, createGoodStatus());
        assertTrue(policy.update(true, createFaultedStatus()).shouldRestart());
        policy.update(true, createGoodStatus());

        assertFalse(policy.update(true, createFaultedStatus()).shouldRestart());
        assertEquals(2, policy.getRestartCount());
    }

    /**
     * A restart clears the newest result, so a localizer that faults again after its restart, before any good result, asks again.
     */
    @Test
    void faultAfterARestartAsksAgain() {
        final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy(25, 2);
        final RunnerStatus restarted = RunnerStatus.EMPTY;
        assertTrue(policy.update(true, createFaultedStatus()).shouldRestart());
        assertFalse(policy.update(true, createFaultedStatus()).shouldRestart());

        assertFalse(policy.update(true, restarted).shouldRestart());

        assertTrue(policy.update(true, createFaultedStatus()).shouldRestart());
        assertEquals(2, policy.getRestartCount());
    }

    /**
     * A coprocessor that boots long after the robot makes the localizer restart before it has ever run. The restarts for a localizer that
     * ran and then failed are still there afterwards. Only one is left out of the count, so a localizer that never runs is given up.
     */
    @Test
    void oneRestartBeforeTheFirstResultDoesNotCount() {
        final RunnerStatus failedWithoutResult = new RunnerStatus(null, true, true, 0, 0, 0, 0, 0, 0, FaultCode.NATIVE_CALL_FAILED, "", "", false,
                false);
        final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy(25, 2);
        assertTrue(policy.update(true, failedWithoutResult).shouldRestart());
        policy.update(true, createGoodStatus());
        for (int i = 0; i < 2; i++) {
            assertTrue(policy.update(true, createFaultedStatus()).shouldRestart());
            policy.update(true, createGoodStatus());
        }
        assertFalse(policy.update(true, createFaultedStatus()).shouldRestart());
        assertEquals(3, policy.getRestartCount());

        final GTSAMFallbackPolicy policyWithoutAnyResult = new GTSAMFallbackPolicy(25, 2);
        for (int i = 0; i < 10; i++) {
            policyWithoutAnyResult.update(true, failedWithoutResult);
            policyWithoutAnyResult.update(true, RunnerStatus.EMPTY);
        }
        assertEquals(3, policyWithoutAnyResult.getRestartCount());

        assertFalse(new GTSAMFallbackPolicy(25, 0).update(true, failedWithoutResult).shouldRestart(), "a policy without restarts asks for none");
    }

    @Test
    void configThatCannotCreateALocalizerIsNotRestarted() {
        final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy();
        final RunnerStatus createFailed = new RunnerStatus(null, false, false, 0, 0, 0, 0, 0, 0, FaultCode.CREATE_FAILED, "", "", false, false);

        assertFalse(policy.update(true, createFailed).shouldRestart());
        assertEquals(FallbackReason.FAULT, policy.update(true, createFailed).reason());
    }

    @Test
    void missingNativeLibraryIsNotRestarted() {
        final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy();

        final FallbackDecision decision = policy.update(true, createStatus(Health.OK, false, false, false, FaultCode.NATIVE_LIBRARY_UNAVAILABLE));

        assertFalse(decision.shouldRestart());
        assertEquals(FallbackReason.FAULT, decision.reason());
    }

    @Test
    void onlyChangesAreMarkedAsChanges() {
        final GTSAMFallbackPolicy policy = new GTSAMFallbackPolicy(2, 2);
        assertTrue(policy.update(true, createGoodStatus()).hasChanged());
        assertTrue(policy.update(true, createGoodStatus()).hasChanged());
        assertFalse(policy.update(true, createGoodStatus()).hasChanged());
        assertTrue(policy.update(false, createGoodStatus()).hasChanged());
        assertFalse(policy.update(false, createGoodStatus()).hasChanged());
    }
}
