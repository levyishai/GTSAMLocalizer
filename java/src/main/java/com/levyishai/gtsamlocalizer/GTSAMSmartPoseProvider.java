package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Transform3d;

import java.util.ArrayDeque;
import java.util.Optional;

/**
 * Moves a result's pose to another time with the odometry the robot submitted: to now, since a result from a solver thread is a loop or
 * two old, and to an earlier time, for a frame or a shot captured then. It answers from the logged odometry, resets and results, never from
 * the native core, so it works the same with every runner and in replay. The pose at an earlier time is the newest estimate moved back, not
 * the smoothed past pose.
 * <p>
 * After a reset (or a restart, which robot code follows with a reset), the newest result can still be from before it for a loop or two, so
 * until a result of the reset's cycle or later arrives, poses start from the reset instead.
 */
public class GTSAMSmartPoseProvider {
    /** Steps overlapping by less than this are treated as following each other. */
    private static final double TIME_TOLERANCE_SECONDS = 1e-9;

    private final ArrayDeque<OdometryStep> steps = new ArrayDeque<>();
    private final double historySeconds;
    private PoseReset newestReset = null;
    private long newestResetCycleID = Long.MIN_VALUE;

    private static boolean isValid(OdometryStep step) {
        return Double.isFinite(step.startTimeSeconds()) && Double.isFinite(step.endTimeSeconds()) &&
                step.endTimeSeconds() >= step.startTimeSeconds() && isFinite(new Pose3d().transformBy(step.motion()));
    }

    private static boolean isFinite(Pose3d pose) {
        final Quaternion quaternion = pose.getRotation().getQuaternion();
        return Double.isFinite(pose.getX()) && Double.isFinite(pose.getY()) && Double.isFinite(pose.getZ()) &&
                Double.isFinite(quaternion.getW()) && Double.isFinite(quaternion.getX()) && Double.isFinite(quaternion.getY()) &&
                Double.isFinite(quaternion.getZ());
    }

    /**
     * @param historySeconds how much odometry to keep, which bounds how far a pose can be moved
     */
    public GTSAMSmartPoseProvider(double historySeconds) {
        this.historySeconds = historySeconds;
    }

    /**
     * Adds a step, in time order. A step that starts before the newest one ends means the clock changed, so the history starts over. A step
     * with a time or motion that is not finite, or that ends before it starts, is ignored, as the core drops it too.
     */
    public void addOdometry(OdometryStep step) {
        if (!isValid(step))
            return;
        if (!steps.isEmpty() && step.startTimeSeconds() < steps.peekLast().endTimeSeconds() - TIME_TOLERANCE_SECONDS)
            steps.clear();
        steps.addLast(step);
        while (steps.peekFirst().endTimeSeconds() < step.endTimeSeconds() - historySeconds)
            steps.removeFirst();
    }

    /**
     * Notes a reset submitted in the given cycle: until a result of that cycle or later arrives, poses start from the reset.
     */
    public void addReset(long cycleID, PoseReset reset) {
        if (!Double.isFinite(reset.timeSeconds()) || !isFinite(reset.fieldToRobot()))
            return;
        newestReset = reset;
        newestResetCycleID = cycleID;
    }

    /**
     * @return the newest odometry time, or nothing without odometry
     */
    public Optional<Double> getNewestOdometryTimeSeconds() {
        return steps.isEmpty() ? Optional.empty() : Optional.of(steps.peekLast().endTimeSeconds());
    }

    /**
     * @param result the newest result, or null before the first one
     * @return the pose moved to the newest odometry time, or nothing without a pose or odometry covering both times
     */
    public Optional<Pose3d> getNewestPose(GTSAMLocalizerResult result) {
        return getNewestOdometryTimeSeconds().flatMap(timeSeconds -> getPoseAt(result, timeSeconds));
    }

    /**
     * @param result the newest result, or null before the first one
     * @return the pose moved to the given time: the result's, or a newer reset's, or nothing without a pose or odometry covering both times
     */
    public Optional<Pose3d> getPoseAt(GTSAMLocalizerResult result, double timeSeconds) {
        if (newestReset != null && (result == null || result.cycleID() < newestResetCycleID))
            return movePose(newestReset.fieldToRobot(), newestReset.timeSeconds(), timeSeconds);
        if (result == null || !result.hasPose())
            return Optional.empty();
        return movePose(result.fieldToRobot(), result.poseTimeSeconds(), timeSeconds);
    }

    private Optional<Pose3d> movePose(Pose3d pose, double fromSeconds, double toSeconds) {
        final Optional<Transform3d> motion = toSeconds >= fromSeconds ? calculateMotion(fromSeconds, toSeconds)
                : calculateMotion(toSeconds, fromSeconds).map(Transform3d::inverse);
        return motion.map(pose::transformBy);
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
