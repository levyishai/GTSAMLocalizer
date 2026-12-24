package com.levyishai.gtsamlocalizer;

import edu.wpi.first.math.geometry.Transform3d;

/**
 * How the robot moved between two times, as its odometry (wheels and gyro) measured it.
 * <p>
 * Steps are expected in time order, each starting where the previous one ended, as consecutive odometry samples give them. A short gap
 * between steps is bridged with the uncertainty of the robot moving at full speed; a step that overlaps earlier ones is dropped. Invalid
 * steps (a time below zero or not finite, an end not after the start, or a step longer or larger than the config's limits) are dropped and
 * counted.
 * <p>
 * The quality signals at the end are optional, and the localizer does not use them. They are saved in batch files, so the offline tools can
 * calibrate the wheel scale from in-place spins and fit the odometry noise. {@link GTSAMOdometryStepBuilder} fills them for a swerve drive;
 * a step built without them has them unknown.
 *
 * @param startTimeSeconds        the robot clock time the motion starts, in seconds
 * @param endTimeSeconds          the robot clock time the motion ends, in seconds
 * @param motion                  the motion in the robot's frame at the start time: the start pose transformed by it is the end pose. For
 *                                odometry poses {@code start} and {@code end}, it is {@code new Transform3d(start, end)}
 * @param standardDeviations      the motion's uncertainty, in the robot's frame at the end time (for a step of a few milliseconds, the
 *                                same as at the start time); every value must be above zero
 * @param wheelYawChangeRadians   the yaw change the wheels alone imply over the step, in radians, or NaN when unknown. It differs from the
 *                                motion's yaw when the motion's rotation comes from a gyro
 * @param kinematicResidualMeters what the wheels measured that no rigid motion of the chassis explains, in meters, or NaN when unknown
 * @param isCollisionDetected     whether a collision or airtime was detected during the step or shortly before it
 * @param isGyroJump              whether the gyro was set during the step, so its rotation came from the wheels instead
 */
public record OdometryStep(double startTimeSeconds, double endTimeSeconds, Transform3d motion, PoseStandardDeviations standardDeviations,
                           double wheelYawChangeRadians, double kinematicResidualMeters, boolean isCollisionDetected, boolean isGyroJump) {
    /**
     * Creates a step without quality signals.
     *
     * @param startTimeSeconds   the robot clock time the motion starts, in seconds
     * @param endTimeSeconds     the robot clock time the motion ends, in seconds
     * @param motion             the motion in the robot's frame at the start time
     * @param standardDeviations the motion's uncertainty, in the robot's frame at the end time; every value must be above zero
     */
    public OdometryStep(double startTimeSeconds, double endTimeSeconds, Transform3d motion, PoseStandardDeviations standardDeviations) {
        this(startTimeSeconds, endTimeSeconds, motion, standardDeviations, Double.NaN, Double.NaN, false, false);
    }
}
