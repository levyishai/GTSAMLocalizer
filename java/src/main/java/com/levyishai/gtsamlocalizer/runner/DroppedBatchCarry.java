package com.levyishai.gtsamlocalizer.runner;

import com.levyishai.gtsamlocalizer.GTSAMCycleBatch;
import com.levyishai.gtsamlocalizer.PoseReset;

/**
 * What a runner keeps of the whole batches it drops, for the next batch it takes: the newest reset by time, a reinitialization request
 * and a map freeze. Robot code gives each of these once, so they must still reach the localizer; the dropped odometry, tag frames and pose
 * candidates are lost, and the localizer bridges the gap in the odometry. It is not thread-safe.
 */
final class DroppedBatchCarry {
    private PoseReset newestReset = null;
    private boolean shouldReinit = false;
    private boolean shouldFreezeMap = false;

    /**
     * Keeps what a dropped batch holds that must not be lost.
     *
     * @param droppedBatch the batch the runner drops
     */
    void keep(GTSAMCycleBatch droppedBatch) {
        for (PoseReset reset : droppedBatch.getResets())
            if (newestReset == null || reset.timeSeconds() >= newestReset.timeSeconds())
                newestReset = reset;
        shouldReinit |= droppedBatch.shouldReinit();
        shouldFreezeMap |= droppedBatch.shouldFreezeMap();
    }

    /**
     * Hands over what was kept, which is then forgotten.
     *
     * @param batch the batch the runner takes
     * @return the batch itself when nothing was kept, and otherwise a copy that also holds what was kept: the kept reset, unchanged, before
     * the batch's own resets
     */
    GTSAMCycleBatch addTo(GTSAMCycleBatch batch) {
        if (newestReset == null && !shouldReinit && !shouldFreezeMap)
            return batch;
        final GTSAMCycleBatch batchWithCarry = new GTSAMCycleBatch(batch.getCycleID(), batch.getCycleTimeSeconds());
        batch.getOdometry().forEach(batchWithCarry::addOdometry);
        if (newestReset != null)
            batchWithCarry.addReset(newestReset);
        batch.getResets().forEach(batchWithCarry::addReset);
        batch.getTagFrames().forEach(batchWithCarry::addTagFrame);
        batch.getPoseCandidates().forEach(batchWithCarry::addPoseCandidate);
        if (shouldReinit || batch.shouldReinit())
            batchWithCarry.requestReinit();
        if (shouldFreezeMap || batch.shouldFreezeMap())
            batchWithCarry.freezeMap();
        clear();
        return batchWithCarry;
    }

    /**
     * Forgets what was kept, such as when a new localizer starts, which the batches before it were not meant for.
     */
    void clear() {
        newestReset = null;
        shouldReinit = false;
        shouldFreezeMap = false;
    }
}
