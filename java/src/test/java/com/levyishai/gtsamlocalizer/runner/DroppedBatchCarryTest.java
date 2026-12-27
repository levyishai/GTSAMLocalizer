package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.PoseReset;
import com.levyishai.gtsamlocalizer.PoseStandardDeviations;
import com.levyishai.gtsamlocalizer.TestBatches;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

class DroppedBatchCarryTest {
    private static final PoseStandardDeviations STANDARD_DEVIATIONS = new PoseStandardDeviations(0.02, 0.02, 0.001, 0.001, 0.001, 0.02);

    private static PoseReset createReset(double timeSeconds) {
        return new PoseReset(timeSeconds, new Pose3d(timeSeconds, 1, 0, new Rotation3d()), STANDARD_DEVIATIONS);
    }

    private static GTSAMCycleBatch createBatch(long cycle, PoseReset... resets) {
        final GTSAMCycleBatch batch = TestBatches.createDrivingBatch(cycle + 1, 1, true);
        for (PoseReset reset : resets)
            batch.addReset(reset);
        return batch;
    }

    @Test
    void aBatchPassesUnchangedWhenNothingWasDropped() {
        final DroppedBatchCarry carry = new DroppedBatchCarry();
        final GTSAMCycleBatch batch = createBatch(1, createReset(1));

        assertSame(batch, carry.addTo(batch));

        carry.keep(createBatch(2));
        assertSame(batch, carry.addTo(batch), "a dropped batch without a reset or a command leaves nothing");
    }

    /**
     * Of the resets of every batch dropped in a row, the newest by time is kept, unchanged, and goes before the next batch's own resets.
     * It is handed over once.
     */
    @Test
    void theNewestResetOfTheDroppedBatchesGoesIntoTheNextBatchOnce() {
        final DroppedBatchCarry carry = new DroppedBatchCarry();
        final PoseReset newestDroppedReset = createReset(3), ownReset = createReset(5);
        carry.keep(createBatch(1, createReset(1), newestDroppedReset));
        carry.keep(createBatch(2, createReset(2)));
        final GTSAMCycleBatch batch = createBatch(3, ownReset);

        final GTSAMCycleBatch batchWithCarry = carry.addTo(batch);

        assertNotSame(batch, batchWithCarry);
        assertEquals(List.of(newestDroppedReset, ownReset), batchWithCarry.getResets());
        assertEquals(List.of(ownReset), batch.getResets(), "the caller's batch is not changed");
        assertEquals(batch.getCycleID(), batchWithCarry.getCycleID());
        assertEquals(batch.getCycleTimeSeconds(), batchWithCarry.getCycleTimeSeconds());
        assertEquals(batch.getOdometry(), batchWithCarry.getOdometry());
        assertEquals(batch.getTagFrames(), batchWithCarry.getTagFrames());
        assertEquals(batch.getPoseCandidates(), batchWithCarry.getPoseCandidates());
        assertFalse(batchWithCarry.shouldReinit());
        assertFalse(batchWithCarry.shouldFreezeMap());
        final GTSAMCycleBatch nextBatch = createBatch(4);
        assertSame(nextBatch, carry.addTo(nextBatch));
    }

    @Test
    void aReinitRequestAndAMapFreezeAreKept() {
        final DroppedBatchCarry carry = new DroppedBatchCarry();
        final GTSAMCycleBatch droppedWithRequest = createBatch(1), droppedWithFreeze = createBatch(2);
        droppedWithRequest.requestReinit();
        droppedWithFreeze.freezeMap();

        carry.keep(droppedWithRequest);
        final GTSAMCycleBatch withRequest = carry.addTo(createBatch(3));
        carry.keep(droppedWithFreeze);
        final GTSAMCycleBatch withFreeze = carry.addTo(createBatch(4));

        assertTrue(withRequest.shouldReinit());
        assertFalse(withRequest.shouldFreezeMap());
        assertTrue(withRequest.getResets().isEmpty());
        assertTrue(withFreeze.shouldFreezeMap());
        assertFalse(withFreeze.shouldReinit());
    }

    @Test
    void aClearedCarryHoldsNothing() {
        final DroppedBatchCarry carry = new DroppedBatchCarry();
        final GTSAMCycleBatch dropped = createBatch(1, createReset(1));
        dropped.requestReinit();
        dropped.freezeMap();
        carry.keep(dropped);

        carry.clear();

        final GTSAMCycleBatch batch = createBatch(2);
        assertSame(batch, carry.addTo(batch));
    }
}
