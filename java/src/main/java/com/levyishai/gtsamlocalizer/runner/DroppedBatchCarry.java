/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.PoseReset;

/**
 * What a runner keeps of the whole batches it drops, for the next batch it takes: a reset, a reinitialization request and a map freeze.
 * Robot code gives each of these once, so they must still reach the localizer; the dropped odometry, tag frames and pose candidates are
 * lost, and the localizer bridges the gap in the odometry.
 * <p>
 * The reset that reaches the localizer is the one that would stand had no batch been dropped. Of one batch's resets the localizer uses
 * the newest by time, and the first of those with the same time; a later batch's reset replaces an earlier batch's, whatever their
 * times. So the reset kept is the last dropped batch's that had one, and it is left out when the batch that is taken has a reset of its
 * own. It is not thread-safe.
 */
final class DroppedBatchCarry {
    private PoseReset keptReset = null;
    private boolean shouldReinit = false;
    private boolean shouldFreezeMap = false;

    /**
     * Keeps what a dropped batch holds that must not be lost.
     *
     * @param droppedBatch the batch the runner drops
     */
    void keep(GTSAMCycleBatch droppedBatch) {
        final PoseReset batchReset = findResetTheLocalizerUses(droppedBatch);
        if (batchReset != null)
            keptReset = batchReset;
        shouldReinit |= droppedBatch.shouldReinit();
        shouldFreezeMap |= droppedBatch.shouldFreezeMap();
    }

    /**
     * Hands over what was kept, which is then forgotten.
     *
     * @param batch the batch the runner takes
     * @return the batch itself when it needs nothing of what was kept, and otherwise a copy that also holds it: the kept reset, unchanged,
     * unless the batch has a reset of its own, which was given later and so replaces the kept one
     */
    GTSAMCycleBatch addTo(GTSAMCycleBatch batch) {
        final PoseReset resetToAdd = batch.getResets().isEmpty() ? keptReset : null;
        final boolean shouldAddReinit = shouldReinit && !batch.shouldReinit(), shouldAddFreeze = shouldFreezeMap && !batch.shouldFreezeMap();
        clear();
        if (resetToAdd == null && !shouldAddReinit && !shouldAddFreeze)
            return batch;
        final GTSAMCycleBatch batchWithCarry = new GTSAMCycleBatch(batch.getCycleID(), batch.getCycleTimeSeconds());
        batch.getOdometry().forEach(batchWithCarry::addOdometry);
        if (resetToAdd != null)
            batchWithCarry.addReset(resetToAdd);
        batch.getResets().forEach(batchWithCarry::addReset);
        batch.getTagFrames().forEach(batchWithCarry::addTagFrame);
        batch.getPoseCandidates().forEach(batchWithCarry::addPoseCandidate);
        if (shouldAddReinit || batch.shouldReinit())
            batchWithCarry.requestReinit();
        if (shouldAddFreeze || batch.shouldFreezeMap())
            batchWithCarry.freezeMap();
        return batchWithCarry;
    }

    /**
     * Forgets what was kept, such as when a new localizer starts, which the batches before it were not meant for.
     */
    void clear() {
        keptReset = null;
        shouldReinit = false;
        shouldFreezeMap = false;
    }

    /**
     * @return the batch's reset that the localizer uses: the newest by time, and the first of those with the same time; null without one
     */
    private static PoseReset findResetTheLocalizerUses(GTSAMCycleBatch batch) {
        PoseReset newestReset = null;
        for (PoseReset reset : batch.getResets())
            if (newestReset == null || reset.timeSeconds() > newestReset.timeSeconds())
                newestReset = reset;
        return newestReset;
    }
}
