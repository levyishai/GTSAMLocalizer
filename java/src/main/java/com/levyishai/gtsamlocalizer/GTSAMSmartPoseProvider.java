package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.result.GTSAMLocalizerResult;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Transform3d;

import java.util.ArrayList;
import java.util.List;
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
 * After a reset, results solved before it still describe the old pose for a loop or two, so poses start from the reset instead until a
 * result includes it: one from the reset's cycle or later, whose pose is at the reset's time or later. A reset stamped with the current
 * time is a little ahead of the newest odometry, and the localizer applies it once the odometry reaches it.
 * <p>
 * It uses only the values it is given, never the native solver, so it works the same with every runner and in an AdvantageKit replay. Give
 * it the same odometry steps and resets that go into the batches, from the robot loop's thread. It is not thread-safe.
 */
public class GTSAMSmartPoseProvider {
    /** Steps overlapping by less than this are treated as following each other, matching C++ OdometryChain. */
    private static final double TIME_TOLERANCE_SECONDS = 1e-4;
    /**
     * How long after its time a reset may still be waiting to be applied while no result has a pose: the solver is a few loops behind at
     * most. After that, a result without a pose means that there is none.
     */
    private static final double MAXIMUM_PENDING_RESET_SECONDS = 0.2;

    private final List<OdometryStep> steps = new ArrayList<>();
    private final double historySeconds;
    private final double odometryScale;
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
     * A provider for odometry that is used as it is reported, which is an odometry scale of 1.
     *
     * @param historySeconds how many seconds of odometry to keep. A pose can be moved only within this history, so it must cover the age of
     *                       the oldest result in use, and any earlier time asked for
     */
    public GTSAMSmartPoseProvider(double historySeconds) {
        this(historySeconds, 1);
    }

    /**
     * @param historySeconds how many seconds of odometry to keep. A pose can be moved only within this history, so it must cover the age of
     *                       the oldest result in use, and any earlier time asked for
     * @param odometryScale  how many times farther the robot really moves than its odometry reports: the config's
     *                       {@link com.levyishai.gtsamlocalizer.config.GTSAMLocalizerConfig#odometryScale}, so the pose is moved as the
     *                       localizer itself moves it
     */
    public GTSAMSmartPoseProvider(double historySeconds, double odometryScale) {
        if (!Double.isFinite(historySeconds) || historySeconds < 0)
            throw new IllegalArgumentException("historySeconds must be finite and not negative, not " + historySeconds);
        if (!Double.isFinite(odometryScale) || odometryScale <= 0)
            throw new IllegalArgumentException("odometryScale must be finite and above zero, not " + odometryScale);
        this.historySeconds = historySeconds;
        this.odometryScale = odometryScale;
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
        if (!steps.isEmpty() && step.startTimeSeconds() < getNewestStep().endTimeSeconds() - TIME_TOLERANCE_SECONDS)
            steps.clear();
        steps.add(step);
        // The step just added is never removed, as the history is not negative, so the steps do not run out.
        while (steps.get(0).endTimeSeconds() < step.endTimeSeconds() - historySeconds)
            steps.remove(0);
    }

    /**
     * Records a reset added to a batch: until a result that includes it arrives, poses start from the reset. A reset whose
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
        return steps.isEmpty() ? Optional.empty() : Optional.of(getNewestStep().endTimeSeconds());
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
        if (newestReset != null && !includesNewestReset(result))
            return movePose(newestReset.fieldToRobot(), getNewestResetTimeSeconds(), timeSeconds);
        if (result == null || !result.hasPose())
            return Optional.empty();
        return movePose(result.fieldToRobot(), result.poseTimeSeconds(), timeSeconds);
    }

    private boolean includesNewestReset(GTSAMLocalizerResult result) {
        if (result == null || result.cycleID() < newestResetCycleID)
            return false;
        if (result.hasPose())
            return result.poseTimeSeconds() >= newestReset.timeSeconds() - TIME_TOLERANCE_SECONDS;
        return result.isFaulted() || steps.isEmpty() ||
                getNewestStep().endTimeSeconds() > newestReset.timeSeconds() + MAXIMUM_PENDING_RESET_SECONDS;
    }

    /**
     * @return the newest reset's time, or the newest odometry time for a reset ahead of it: no motion since the reset is known yet
     */
    private double getNewestResetTimeSeconds() {
        return steps.isEmpty() ? newestReset.timeSeconds() : Math.min(newestReset.timeSeconds(), getNewestStep().endTimeSeconds());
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
        return motion.map(this::scale).map(pose::transformBy);
    }

    /**
     * Scales a motion's translation by the odometry scale, as the localizer scales the motion since its newest solved pose.
     */
    private Transform3d scale(Transform3d motion) {
        return new Transform3d(motion.getTranslation().times(odometryScale), motion.getRotation());
    }

    /**
     * Composes the steps between two times, with the steps at the ends taken in part: a part of a step is its translation and rotation
     * scaled by the part of its time, which is exact enough for a step a few milliseconds long. Gaps between steps count as no motion.
     *
     * @return the motion in the robot's frame from the first time to the second, or empty if the odometry does not cover both
     */
    private Optional<Transform3d> calculateMotion(double fromSeconds, double toSeconds) {
        if (steps.isEmpty() || fromSeconds < steps.get(0).startTimeSeconds() - TIME_TOLERANCE_SECONDS ||
                toSeconds > getNewestStep().endTimeSeconds() + TIME_TOLERANCE_SECONDS)
            return Optional.empty();
        Transform3d motion = new Transform3d();
        for (OdometryStep step : steps.subList(findFirstStepAfter(fromSeconds), steps.size())) {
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

    /**
     * Looks from the newest step back, since the times asked for are recent and the history can be much longer.
     *
     * @return the index of the first of the newest steps that all end after a time, or the number of steps if the newest one does not
     */
    private int findFirstStepAfter(double timeSeconds) {
        int index = steps.size();
        while (index > 0 && steps.get(index - 1).endTimeSeconds() > timeSeconds)
            index--;
        return index;
    }

    private OdometryStep getNewestStep() {
        return steps.get(steps.size() - 1);
    }
}
