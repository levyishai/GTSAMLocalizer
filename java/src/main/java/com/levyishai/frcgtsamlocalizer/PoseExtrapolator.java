package com.levyishai.frcgtsamlocalizer;

import com.levyishai.frcgtsamlocalizer.result.LocalizerResult;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;

import java.util.ArrayDeque;
import java.util.Optional;

/**
 * Moves a result's pose to another time with the odometry the robot submitted: to now, since a result from a solver thread is a loop or
 * two old, and to an earlier time, for a frame or a shot captured then. It answers from the logged odometry and the logged result, never from
 * the native core, so it works the same with every runner and in replay. The pose at an earlier time is the newest estimate moved back, not
 * the smoothed past pose.
 */
public class PoseExtrapolator {
    /** Steps overlapping by less than this are treated as following each other. */
    private static final double TIME_TOLERANCE_SECONDS = 1e-9;

    private final ArrayDeque<OdometryStep> steps = new ArrayDeque<>();
    private final double historySeconds;

    /**
     * @param historySeconds how much odometry to keep, which bounds how far a pose can be moved
     */
    public PoseExtrapolator(double historySeconds) {
        this.historySeconds = historySeconds;
    }

    /**
     * Adds a step, in time order. A step that starts before the newest one ends means the clock changed, so the history starts over.
     */
    public void addOdometry(OdometryStep step) {
        if (!steps.isEmpty() && step.startTimeSeconds() < steps.peekLast().endTimeSeconds() - TIME_TOLERANCE_SECONDS)
            steps.clear();
        steps.addLast(step);
        while (steps.peekFirst().endTimeSeconds() < step.endTimeSeconds() - historySeconds)
            steps.removeFirst();
    }

    /**
     * @return the newest odometry time, or nothing without odometry
     */
    public Optional<Double> getNewestOdometryTimeSeconds() {
        return steps.isEmpty() ? Optional.empty() : Optional.of(steps.peekLast().endTimeSeconds());
    }

    /**
     * @return the result's pose moved to the newest odometry time, or nothing without a pose or odometry covering both times
     */
    public Optional<Pose3d> getNewestPose(LocalizerResult result) {
        return getNewestOdometryTimeSeconds().flatMap(timeSeconds -> getPoseAt(result, timeSeconds));
    }

    /**
     * @return the result's pose moved to the given time, or nothing without a pose or odometry covering both times
     */
    public Optional<Pose3d> getPoseAt(LocalizerResult result, double timeSeconds) {
        if (result == null || !result.hasPose())
            return Optional.empty();
        final double resultTimeSeconds = result.poseTimeSeconds();
        final Optional<Transform3d> motion = timeSeconds >= resultTimeSeconds ? calculateMotion(resultTimeSeconds, timeSeconds)
                : calculateMotion(timeSeconds, resultTimeSeconds).map(Transform3d::inverse);
        return motion.map(result.fieldToRobot()::transformBy);
    }

    /**
     * Composes the steps between two times, with the steps at the ends taken in part: a part of a step is its translation and rotation
     * scaled by the part of its time, which is exact enough for a step a few milliseconds long. Gaps between steps count as no motion.
     *
     * @return the motion in the robot's frame from the first time to the second, or nothing if the odometry does not cover both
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
