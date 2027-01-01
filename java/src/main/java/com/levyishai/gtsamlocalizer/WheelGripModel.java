package com.levyishai.gtsamlocalizer;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * How the robot moves when its wheels move: a tire only pushes while it slips a little, so the robot's velocity follows the wheels' with a
 * short lag, and its acceleration has a limit, the tires' grip. While the robot speeds up its wheels are ahead of it, and while it brakes
 * they are behind.
 * <p>
 * With the slip {@code s} as the difference between the wheels' velocity and the robot's, the robot accelerates along {@code s} by
 * {@code min(|s| / lag, maximumAcceleration)}. At a steady velocity there is no slip, and the robot moves exactly as its wheels.
 * <p>
 * The equation is solved exactly over a step, in which the wheels' velocity is taken as constant, so the result hardly depends on the
 * odometry rate.
 */
final class WheelGripModel {
    /** A slip below this, in meters per second, has no direction worth following. */
    private static final double MINIMUM_SLIP_METERS_PER_SECOND = 1e-9;
    /** The robot's velocity at the end of the last step, in the frame of the robot at that time. Null before the first step. */
    private Translation2d velocityMetersPerSecond = null;

    /**
     * Moves the model over one step. Before the first step the robot is taken to move with its wheels.
     *
     * @param wheelTranslation                           the translation the wheels measured over the step, as the first two values of its twist
     * @param yawChangeRadians                           the robot's yaw change over the step
     * @param durationSeconds                            the step's duration, above zero
     * @param lagSeconds                                 how long the robot's velocity takes to follow the wheels', or zero to move the robot
     *                                                   exactly with its wheels
     * @param maximumAccelerationMetersPerSecondSquared the acceleration the tires' grip allows
     * @return the robot's translation over the step, as the first two values of its twist
     */
    Translation2d calculateRobotTranslation(Translation2d wheelTranslation, double yawChangeRadians, double durationSeconds,
                                            double lagSeconds, double maximumAccelerationMetersPerSecondSquared) {
        final Translation2d wheelVelocity = wheelTranslation.div(durationSeconds);
        // A twist's translation is along the robot's heading halfway through the step.
        final Translation2d startVelocity = velocityMetersPerSecond == null ? wheelVelocity :
                turnFrame(velocityMetersPerSecond, yawChangeRadians / 2);
        final Translation2d slip = wheelVelocity.minus(startVelocity);
        final double slipSpeed = slip.getNorm();
        if (!(lagSeconds > 0) || slipSpeed < MINIMUM_SLIP_METERS_PER_SECOND) {
            velocityMetersPerSecond = turnFrame(wheelVelocity, yawChangeRadians / 2);
            return wheelTranslation;
        }

        final double slidingSeconds = MathUtil.clamp(slipSpeed / maximumAccelerationMetersPerSecondSquared - lagSeconds, 0, durationSeconds);
        final double slidingEndSlipSpeed = slipSpeed - maximumAccelerationMetersPerSecondSquared * slidingSeconds;
        final double keptShare = Math.exp(-(durationSeconds - slidingSeconds) / lagSeconds);
        final double slippedMeters = (slipSpeed + slidingEndSlipSpeed) / 2 * slidingSeconds + slidingEndSlipSpeed * lagSeconds * (1 - keptShare);
        velocityMetersPerSecond = turnFrame(wheelVelocity.minus(slip.times(slidingEndSlipSpeed * keptShare / slipSpeed)), yawChangeRadians / 2);
        return wheelTranslation.minus(slip.times(slippedMeters / slipSpeed));
    }

    /**
     * @return a vector of the robot's frame, in that frame after the robot turned
     */
    private static Translation2d turnFrame(Translation2d vector, double radians) {
        final double cos = Math.cos(radians), sin = Math.sin(radians);
        return new Translation2d(cos * vector.getX() + sin * vector.getY(), cos * vector.getY() - sin * vector.getX());
    }
}
