/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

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
     * The kept reset goes into the next batch unchanged, with the batch's own inputs, and is handed over once.
     */
    @Test
    void theKeptResetGoesIntoTheNextBatchOnce() {
        final DroppedBatchCarry carry = new DroppedBatchCarry();
        final PoseReset droppedReset = createReset(3);
        carry.keep(createBatch(1, droppedReset));
        final GTSAMCycleBatch batch = createBatch(3);

        final GTSAMCycleBatch batchWithCarry = carry.addTo(batch);

        assertNotSame(batch, batchWithCarry);
        assertEquals(List.of(droppedReset), batchWithCarry.getResets());
        assertTrue(batch.getResets().isEmpty(), "the caller's batch is not changed");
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

    /**
     * Of one dropped batch's resets, the one kept is the one the localizer would have used: the newest by time, and of two with the same
     * time, the first.
     */
    @Test
    void ofOneBatchsResetsTheOneTheLocalizerUsesIsKept() {
        final DroppedBatchCarry carry = new DroppedBatchCarry();
        final PoseReset newest = createReset(3);
        carry.keep(createBatch(1, createReset(1), newest, createReset(2)));
        assertEquals(List.of(newest), carry.addTo(createBatch(2)).getResets());

        final PoseReset firstOfATie = new PoseReset(5, new Pose3d(1, 1, 0, new Rotation3d()), STANDARD_DEVIATIONS);
        final PoseReset secondOfATie = new PoseReset(5, new Pose3d(2, 2, 0, new Rotation3d()), STANDARD_DEVIATIONS);
        carry.keep(createBatch(3, firstOfATie, secondOfATie));
        final List<PoseReset> resets = carry.addTo(createBatch(4)).getResets();
        assertEquals(1, resets.size());
        assertSame(firstOfATie, resets.get(0));
    }

    /**
     * A reset given in a later batch replaces one given in an earlier batch, whatever their times, as it does when no batch is dropped.
     * So the later dropped batch's reset is the one kept, with an older time, the same time or a newer one.
     */
    @Test
    void aLaterDroppedBatchsResetReplacesAnEarlierOnes() {
        for (double laterTimeSeconds : new double[]{1, 3, 5}) {
            final DroppedBatchCarry carry = new DroppedBatchCarry();
            final PoseReset laterReset = new PoseReset(laterTimeSeconds, new Pose3d(9, 9, 0, new Rotation3d()), STANDARD_DEVIATIONS);
            carry.keep(createBatch(1, createReset(3)));
            carry.keep(createBatch(2));
            carry.keep(createBatch(3, laterReset));

            final List<PoseReset> resets = carry.addTo(createBatch(4)).getResets();

            assertEquals(1, resets.size(), "a later reset at " + laterTimeSeconds);
            assertSame(laterReset, resets.get(0), "a later reset at " + laterTimeSeconds);
        }
    }

    /**
     * The batch that is taken has a reset of its own, which was given after the kept one. It stands, as it would had no batch been
     * dropped, and the kept reset is left out, whether its time is older, the same or newer, and is not handed to a later batch either.
     */
    @Test
    void theTakenBatchsOwnResetReplacesTheKeptOne() {
        for (double keptTimeSeconds : new double[]{1, 5, 9}) {
            final DroppedBatchCarry carry = new DroppedBatchCarry();
            final PoseReset ownReset = createReset(5);
            carry.keep(createBatch(1, new PoseReset(keptTimeSeconds, new Pose3d(9, 9, 0, new Rotation3d()), STANDARD_DEVIATIONS)));
            final GTSAMCycleBatch batch = createBatch(2, ownReset);

            assertSame(batch, carry.addTo(batch), "a kept reset at " + keptTimeSeconds);
            assertEquals(List.of(ownReset), batch.getResets());
            final GTSAMCycleBatch nextBatch = createBatch(3);
            assertSame(nextBatch, carry.addTo(nextBatch), "the kept reset is forgotten");
        }
    }

    /**
     * A kept command goes with the taken batch's own reset, which replaces only the kept reset.
     */
    @Test
    void aKeptCommandGoesWithTheTakenBatchsOwnReset() {
        final DroppedBatchCarry carry = new DroppedBatchCarry();
        final PoseReset ownReset = createReset(5);
        final GTSAMCycleBatch dropped = createBatch(1, createReset(9));
        dropped.freezeMap();
        carry.keep(dropped);

        final GTSAMCycleBatch batchWithCarry = carry.addTo(createBatch(2, ownReset));

        assertEquals(List.of(ownReset), batchWithCarry.getResets());
        assertTrue(batchWithCarry.shouldFreezeMap());
        assertFalse(batchWithCarry.shouldReinit());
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
