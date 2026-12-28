/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Transform3d;

import java.util.ArrayDeque;
import java.util.Optional;

/**
 * Gives the robot's pose now, or at any recent time, from the localizer's newest result and the odometry since then.
 * <p>
 * A result describes the robot at the time it was solved ({@link GTSAMLocalizerResult#poseTimeSeconds()}). When solving runs on another
 * thread, as with {@link com.levyishai.gtsamlocalizer.runner.GTSAMAsyncRunner}, the newest result is a loop or more old by the time it is
 * read, and the robot has kept moving. The provider applies the odometry recorded since the result's time to bring the pose up to date, and
 * applies it backwards for an earlier time, such as when a camera frame was captured. A pose at an earlier time is the newest estimate
 * moved back with odometry, not a re-solved past pose.
 * <p>
 * After a reset, results solved before it still describe the old pose for a loop or two, so until a result from the reset's cycle or later
 * arrives, poses start from the reset instead.
 * <p>
 * It uses only the values it is given, never the native solver, so it works the same with every runner and in an AdvantageKit replay. Give
 * it the same odometry steps and resets that go into the batches, from the robot loop's thread. It is not thread-safe.
 */
public class GTSAMSmartPoseProvider {
    /** Steps overlapping by less than this are treated as following each other, matching C++ OdometryChain. */
    private static final double TIME_TOLERANCE_SECONDS = 1e-4;

    private final ArrayDeque<OdometryStep> steps = new ArrayDeque<>();
    private final double historySeconds;
    private PoseReset newestReset = null;
    private long newestResetCycleID = Long.MIN_VALUE;

    private static boolean isValid(OdometryStep step) {
        return step != null && Double.isFinite(step.startTimeSeconds()) && Double.isFinite(step.endTimeSeconds()) &&
                step.endTimeSeconds() > step.startTimeSeconds() && isFinite(new Pose3d().transformBy(step.motion()));
    }

    private static boolean isFinite(Pose3d pose) {
        final Quaternion quaternion = pose.getRotation().getQuaternion();
        return Double.isFinite(pose.getX()) && Double.isFinite(pose.getY()) && Double.isFinite(pose.getZ()) &&
                Double.isFinite(quaternion.getW()) && Double.isFinite(quaternion.getX()) && Double.isFinite(quaternion.getY()) &&
                Double.isFinite(quaternion.getZ());
    }

    /**
     * @param historySeconds how many seconds of odometry to keep. A pose can be moved only within this history, so it must cover the age of
     *                       the oldest result in use, and any earlier time asked for
     */
    public GTSAMSmartPoseProvider(double historySeconds) {
        if (!Double.isFinite(historySeconds) || historySeconds < 0)
            throw new IllegalArgumentException("historySeconds must be finite and not negative, not " + historySeconds);
        this.historySeconds = historySeconds;
    }

    /**
     * Adds an odometry step. Add every step that goes into the batches, in time order. A step that starts before the previous one ends
     * means the robot clock changed, so the kept history starts over. A step with a time or motion that is not finite, or that does not end
     * after it starts, is ignored; the localizer drops such steps too.
     *
     * @param step the step
     */
    public void addOdometry(OdometryStep step) {
        if (!isValid(step))
            return;
        if (!steps.isEmpty() && step.startTimeSeconds() < steps.peekLast().endTimeSeconds() - TIME_TOLERANCE_SECONDS)
            steps.clear();
        steps.addLast(step);
        // The step just added is never removed, as the history is not negative, so the steps do not run out.
        while (steps.peekFirst().endTimeSeconds() < step.endTimeSeconds() - historySeconds)
            steps.removeFirst();
    }

    /**
     * Records a reset added to a batch: until a result of that batch's cycle or later arrives, poses start from the reset. A reset whose
     * time or pose is not finite is ignored, and so is one older than the newest recorded reset: one of an earlier cycle, or of the same
     * cycle with an earlier time.
     *
     * @param cycleID the ID of the batch the reset was added to
     * @param reset   the reset
     */
    public void addReset(long cycleID, PoseReset reset) {
        if (reset == null || !Double.isFinite(reset.timeSeconds()) || !isFinite(reset.fieldToRobot()))
            return;
        if (isOlderThanNewestReset(cycleID, reset))
            return;
        newestReset = reset;
        newestResetCycleID = cycleID;
    }

    /**
     * @return the end time of the newest odometry step, in robot clock seconds, or empty before any step
     */
    public Optional<Double> getNewestOdometryTimeSeconds() {
        return steps.isEmpty() ? Optional.empty() : Optional.of(steps.peekLast().endTimeSeconds());
    }

    /**
     * @param result the newest result, or null before the first one
     * @return the robot's pose at the newest odometry time; empty without a pose (no result with a pose, and no reset), or without odometry
     * covering the time between the pose and now
     */
    public Optional<Pose3d> getNewestPose(GTSAMLocalizerResult result) {
        return getNewestOdometryTimeSeconds().flatMap(timeSeconds -> getPoseAt(result, timeSeconds));
    }

    /**
     * @param result      the newest result, or null before the first one
     * @param timeSeconds the robot clock time to give the pose at, in seconds
     * @return the robot's pose at that time, moved with odometry from the result's pose, or from a newer reset's; empty without a pose, or
     * without odometry covering the time between the pose and the requested time
     */
    public Optional<Pose3d> getPoseAt(GTSAMLocalizerResult result, double timeSeconds) {
        if (!Double.isFinite(timeSeconds))
            return Optional.empty();
        if (newestReset != null && (result == null || result.cycleID() < newestResetCycleID))
            return movePose(newestReset.fieldToRobot(), newestReset.timeSeconds(), timeSeconds);
        if (result == null || !result.hasPose())
            return Optional.empty();
        return movePose(result.fieldToRobot(), result.poseTimeSeconds(), timeSeconds);
    }

    private boolean isOlderThanNewestReset(long cycleID, PoseReset reset) {
        if (newestReset == null)
            return false;
        return cycleID < newestResetCycleID || (cycleID == newestResetCycleID && reset.timeSeconds() < newestReset.timeSeconds());
    }

    private Optional<Pose3d> movePose(Pose3d pose, double fromSeconds, double toSeconds) {
        if (!Double.isFinite(fromSeconds) || !isFinite(pose))
            return Optional.empty();
        final Optional<Transform3d> motion = toSeconds >= fromSeconds ? calculateMotion(fromSeconds, toSeconds)
                : calculateMotion(toSeconds, fromSeconds).map(Transform3d::inverse);
        return motion.map(pose::transformBy);
    }

    /**
     * Composes the steps between two times, with the steps at the ends taken in part: a part of a step is its translation and rotation
     * scaled by the part of its time, which is exact enough for a step a few milliseconds long. Gaps between steps count as no motion.
     *
     * @return the motion in the robot's frame from the first time to the second, or empty if the odometry does not cover both
     */
    private Optional<Transform3d> calculateMotion(double fromSeconds, double toSeconds) {
        if (steps.isEmpty() || fromSeconds < steps.peekFirst().startTimeSeconds() - TIME_TOLERANCE_SECONDS ||
                toSeconds > steps.peekLast().endTimeSeconds() + TIME_TOLERANCE_SECONDS)
            return Optional.empty();
        Transform3d motion = new Transform3d();
        for (OdometryStep step : steps) {
            final double overlapStartSeconds = Math.max(fromSeconds, step.startTimeSeconds());
            final double overlapEndSeconds = Math.min(toSeconds, step.endTimeSeconds());
            final double durationSeconds = step.endTimeSeconds() - step.startTimeSeconds();
            if (overlapEndSeconds <= overlapStartSeconds || durationSeconds <= 0)
                continue;
            final double part = (overlapEndSeconds - overlapStartSeconds) / durationSeconds;
            final Transform3d stepMotion = part >= 1 ? step.motion()
                    : new Transform3d(step.motion().getTranslation().times(part), step.motion().getRotation().times(part));
            motion = motion.plus(stepMotion);
        }
        return Optional.of(motion);
    }
}
