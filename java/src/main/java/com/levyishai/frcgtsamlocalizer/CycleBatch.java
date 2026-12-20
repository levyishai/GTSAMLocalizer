package com.levyishai.frcgtsamlocalizer;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Everything that arrived during one robot loop cycle. The localizer processes one batch per cycle, in order.
 * <p>
 * Fill it from the robot's main loop, with the values the robot logged, never from another thread: which batch an input lands in must not
 * depend on timing, so a replay builds the same batches.
 */
public class CycleBatch {
    private final long cycleID;
    private final double cycleTimeSeconds;
    private final List<OdometryStep> odometry = new ArrayList<>();
    private final List<PoseReset> resets = new ArrayList<>();
    private final List<TagFrame> tagFrames = new ArrayList<>();
    private final List<PoseCandidate> poseCandidates = new ArrayList<>();
    private boolean shouldReinit = false;
    private boolean shouldFreezeMap = false;

    /**
     * @param cycleID          the cycle's ID, which the result carries back
     * @param cycleTimeSeconds the robot clock when the batch was closed, or 0 if unknown. Health and the buffers use it, so they keep
     *                         advancing when odometry stops
     */
    public CycleBatch(long cycleID, double cycleTimeSeconds) {
        this.cycleID = cycleID;
        this.cycleTimeSeconds = cycleTimeSeconds;
    }

    public void addOdometry(OdometryStep step) {
        odometry.add(step);
    }

    public void addReset(PoseReset reset) {
        resets.add(reset);
    }

    public void addTagFrame(TagFrame frame) {
        tagFrames.add(frame);
    }

    public void addPoseCandidate(PoseCandidate candidate) {
        poseCandidates.add(candidate);
    }

    /**
     * Asks for a reinitialization from the pose candidates, even if the localizer is not lost.
     */
    public void requestReinit() {
        shouldReinit = true;
    }

    /**
     * Freezes the map: from this batch on, every estimated quantity becomes a constant at its current estimate. The robot pose is kept.
     */
    public void freezeMap() {
        shouldFreezeMap = true;
    }

    /**
     * @return a copy of this batch without its tag frames and pose candidates, for a solver that fell behind: odometry, resets and commands
     * are never dropped
     */
    public CycleBatch createWithoutVision() {
        final CycleBatch batch = new CycleBatch(cycleID, cycleTimeSeconds);
        batch.odometry.addAll(odometry);
        batch.resets.addAll(resets);
        batch.shouldReinit = shouldReinit;
        batch.shouldFreezeMap = shouldFreezeMap;
        return batch;
    }

    public long getCycleID() {
        return cycleID;
    }

    public double getCycleTimeSeconds() {
        return cycleTimeSeconds;
    }

    public List<OdometryStep> getOdometry() {
        return Collections.unmodifiableList(odometry);
    }

    public List<PoseReset> getResets() {
        return Collections.unmodifiableList(resets);
    }

    public List<TagFrame> getTagFrames() {
        return Collections.unmodifiableList(tagFrames);
    }

    public List<PoseCandidate> getPoseCandidates() {
        return Collections.unmodifiableList(poseCandidates);
    }

    public boolean shouldReinit() {
        return shouldReinit;
    }

    public boolean shouldFreezeMap() {
        return shouldFreezeMap;
    }
}
