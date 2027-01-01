package com.levyishai.gtsamlocalizer;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class WheelGripModelTest {
    private static final double LAG_SECONDS = 0.03, MAXIMUM_ACCELERATION = 10, STEP_SECONDS = 0.02;

    private static Translation2d move(WheelGripModel model, double wheelVelocityX, double wheelVelocityY, double yawChangeRadians, double durationSeconds) {
        return model.calculateRobotTranslation(new Translation2d(wheelVelocityX, wheelVelocityY).times(durationSeconds), yawChangeRadians,
                durationSeconds, LAG_SECONDS, MAXIMUM_ACCELERATION);
    }

    private static WheelGripModel createModelAtRest() {
        final WheelGripModel model = new WheelGripModel();
        move(model, 0, 0, 0, STEP_SECONDS);
        return model;
    }

    @Test
    void atASteadyVelocityTheRobotMovesExactlyAsItsWheels() {
        final WheelGripModel model = new WheelGripModel();
        for (int i = 0; i < 50; i++) {
            final Translation2d translation = move(model, 3, -1, 0, STEP_SECONDS);
            assertEquals(3 * STEP_SECONDS, translation.getX(), 1e-12);
            assertEquals(-STEP_SECONDS, translation.getY(), 1e-12);
        }
    }

    /**
     * Wheels that speed up by 5 m/s^2, half the grip, end up ahead of the robot by the lag's worth of it: 0.15 m/s.
     */
    @Test
    void underAccelerationTheWheelsAreAheadByTheLag() {
        final WheelGripModel model = createModelAtRest();
        final double acceleration = 5, stepSeconds = 0.001;
        double robotMeters = 0, wheelMeters = 0;
        for (int i = 0; i < 500; i++) {
            final double wheelVelocity = acceleration * (i + 0.5) * stepSeconds;
            final double stepMeters = move(model, wheelVelocity, 0, 0, stepSeconds).getX();
            robotMeters += stepMeters;
            wheelMeters += wheelVelocity * stepSeconds;
            if (i == 499)
                assertEquals(acceleration * LAG_SECONDS, wheelVelocity - stepMeters / stepSeconds, 1e-3);
        }
        assertTrue(robotMeters < wheelMeters, "the robot " + robotMeters + " m, its wheels " + wheelMeters + " m");
    }

    /**
     * Wheels that spin up to 4 m/s at once slide: the robot speeds up by the grip alone, so after 0.2 s it has moved a g t^2 / 2 = 0.2 m, where
     * the wheels say 0.8 m.
     */
    @Test
    void wheelsThatSpinUpAtOnceMoveTheRobotByItsGripAlone() {
        final WheelGripModel model = createModelAtRest();
        double robotMeters = 0;
        for (int i = 0; i < 10; i++)
            robotMeters += move(model, 4, 0, 0, STEP_SECONDS).getX();
        assertEquals(MAXIMUM_ACCELERATION * 0.2 * 0.2 / 2, robotMeters, 1e-9);
    }

    /**
     * From 2 m/s to wheels that stand still, the robot slides at the grip's limit until its slip is the lag's worth of it, 0.3 m/s, and the
     * rest fades: (2^2 - 0.3^2) / (2 * 10) + 0.3 * 0.03 meters in all.
     */
    @Test
    void afterTheWheelsLockTheRobotSlidesOn() {
        final WheelGripModel model = new WheelGripModel();
        move(model, 2, 0, 0, STEP_SECONDS);
        double slideMeters = 0;
        for (int i = 0; i < 100; i++)
            slideMeters += move(model, 0, 0, 0, STEP_SECONDS).getX();
        assertEquals((2 * 2 - 0.3 * 0.3) / (2 * MAXIMUM_ACCELERATION) + 0.3 * LAG_SECONDS, slideMeters, 1e-9);
    }

    @Test
    void oneStepEqualsTheSameTimeInManySteps() {
        final WheelGripModel once = createModelAtRest(), often = createModelAtRest();
        final Translation2d whole = move(once, 3, 2, 0, 0.5);
        Translation2d sum = Translation2d.kZero;
        for (int i = 0; i < 125; i++)
            sum = sum.plus(move(often, 3, 2, 0, 0.004));
        assertEquals(whole.getX(), sum.getX(), 1e-9);
        assertEquals(whole.getY(), sum.getY(), 1e-9);
    }

    /**
     * A robot that spins while it drives in a straight line on the field does not accelerate, although its velocity turns in its own frame.
     */
    @Test
    void turningWhileDrivingStraightIsNoSlip() {
        final WheelGripModel model = new WheelGripModel();
        final double yawChangeRadians = 0.15;
        for (int i = 0; i < 100; i++) {
            final Translation2d wheelVelocity = new Translation2d(3, 1).rotateBy(new Rotation2d(-(i + 0.5) * yawChangeRadians));
            final Translation2d translation = move(model, wheelVelocity.getX(), wheelVelocity.getY(), yawChangeRadians, STEP_SECONDS);
            assertEquals(wheelVelocity.getX() * STEP_SECONDS, translation.getX(), 1e-12);
            assertEquals(wheelVelocity.getY() * STEP_SECONDS, translation.getY(), 1e-12);
        }
    }

    @Test
    void withoutALagTheRobotMovesExactlyAsItsWheels() {
        final WheelGripModel model = new WheelGripModel();
        for (final double wheelMeters : new double[]{0, 0.1, -0.05, 0.02})
            assertEquals(wheelMeters, model.calculateRobotTranslation(new Translation2d(wheelMeters, 0), 0.1, STEP_SECONDS, 0,
                    MAXIMUM_ACCELERATION).getX(), 0);
    }
}
