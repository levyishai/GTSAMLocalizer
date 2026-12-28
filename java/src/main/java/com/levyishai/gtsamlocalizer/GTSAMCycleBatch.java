/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * The inputs of one robot loop cycle, which the localizer processes as one unit. Submit one batch every cycle, in cycle order.
 * <p>
 * Build each batch on the robot loop's thread, from values robot code also logs, never from another thread: which batch an input lands in
 * must not depend on thread timing, so replaying the logged inputs (with AdvantageKit, for example) rebuilds the same batches and gives the
 * same results.
 * <p>
 * The localizer has no pose until it gets a {@link PoseReset}, or reinitializes from {@link PoseCandidate}s. Invalid inputs never fault it:
 * they are dropped and counted in {@link com.levyishai.gtsamlocalizer.result.InputProblemCounts}.
 */
public class GTSAMCycleBatch {
    private final long cycleID;
    private final double cycleTimeSeconds;
    private final List<OdometryStep> odometry = new ArrayList<>();
    private final List<PoseReset> resets = new ArrayList<>();
    private final List<TagFrame> tagFrames = new ArrayList<>();
    private final List<PoseCandidate> poseCandidates = new ArrayList<>();
    private boolean shouldReinit = false;
    private boolean shouldFreezeMap = false;

    /**
     * @param cycleID          an ID that increases every cycle, such as a loop counter; the batch's result carries it back
     * @param cycleTimeSeconds the robot clock time when the batch was closed, in seconds, or 0 if unknown. The localizer's health and
     *                         buffers use it to keep advancing while no odometry arrives
     */
    public GTSAMCycleBatch(long cycleID, double cycleTimeSeconds) {
        this.cycleID = cycleID;
        this.cycleTimeSeconds = cycleTimeSeconds;
    }

    /**
     * Adds an odometry step. Add steps in time order, each starting where the previous one ended.
     *
     * @param step the step
     */
    public void addOdometry(OdometryStep step) {
        odometry.add(step);
    }

    /**
     * Sets the robot's pose at a time, such as at the start of autonomous. Of several resets in one batch, the newest by time is used.
     *
     * @param reset the reset
     */
    public void addReset(PoseReset reset) {
        resets.add(reset);
    }

    /**
     * Adds the tags one camera frame detected. A frame without tags is ignored, so a caller can pass every frame a camera produced.
     *
     * @param frame the frame
     */
    public void addTagFrame(TagFrame frame) {
        tagFrames.add(frame);
    }

    /**
     * Adds a robot pose solved without the localizer, such as PhotonVision's multi-tag estimate. Candidates are used only to reinitialize
     * the localizer; they never move a tracked pose directly.
     *
     * @param candidate the candidate
     */
    public void addPoseCandidate(PoseCandidate candidate) {
        poseCandidates.add(candidate);
    }

    /**
     * Asks the localizer to reinitialize from agreeing pose candidates even though it is not lost, for example after the robot was moved by
     * hand. Nothing happens until enough candidates agree (see {@link com.levyishai.gtsamlocalizer.config.ReinitConfig}).
     */
    public void requestReinit() {
        shouldReinit = true;
    }

    /**
     * Freezes the map from this batch on: every estimated quantity becomes a constant at its current estimate, and the robot's pose is
     * kept. It is part of the batch, so a replay freezes at the same point.
     */
    public void freezeMap() {
        shouldFreezeMap = true;
    }

    /**
     * @return a copy of this batch without its tag frames and pose candidates, keeping its odometry, resets, reinit request and map freeze,
     * for catching up when solving falls behind
     */
    public GTSAMCycleBatch createWithoutVision() {
        final GTSAMCycleBatch batch = new GTSAMCycleBatch(cycleID, cycleTimeSeconds);
        batch.odometry.addAll(odometry);
        batch.resets.addAll(resets);
        batch.shouldReinit = shouldReinit;
        batch.shouldFreezeMap = shouldFreezeMap;
        return batch;
    }

    /**
     * @return the cycle's ID
     */
    public long getCycleID() {
        return cycleID;
    }

    /**
     * @return the robot clock time when the batch was closed, in seconds, or 0 if unknown
     */
    public double getCycleTimeSeconds() {
        return cycleTimeSeconds;
    }

    /**
     * @return the odometry steps, in the order they were added, as a read-only view
     */
    public List<OdometryStep> getOdometry() {
        return Collections.unmodifiableList(odometry);
    }

    /**
     * @return the resets, in the order they were added, as a read-only view
     */
    public List<PoseReset> getResets() {
        return Collections.unmodifiableList(resets);
    }

    /**
     * @return the tag frames, in the order they were added, as a read-only view
     */
    public List<TagFrame> getTagFrames() {
        return Collections.unmodifiableList(tagFrames);
    }

    /**
     * @return the pose candidates, in the order they were added, as a read-only view
     */
    public List<PoseCandidate> getPoseCandidates() {
        return Collections.unmodifiableList(poseCandidates);
    }

    /**
     * @return whether this batch asks for a reinitialization
     */
    public boolean shouldReinit() {
        return shouldReinit;
    }

    /**
     * @return whether the map freezes at this batch
     */
    public boolean shouldFreezeMap() {
        return shouldFreezeMap;
    }
}
