package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The step builder's options, each of which is off by default.
 */
class GTSAMOdometryStepBuilderOptionsTest {
    private static final Translation2d[] MODULE_LOCATIONS = {
            new Translation2d(0.3, 0.3),
            new Translation2d(0.3, -0.3),
            new Translation2d(-0.3, 0.3),
            new Translation2d(-0.3, -0.3)
    };
    private static final double[] NO_SIGNAL = new double[0];
    private static final double STEP_SECONDS = 0.02;

    private static OdometryStepConfig createMidpointConfig() {
        final OdometryStepConfig config = new OdometryStepConfig();
        config.isMidpointSteeringAngleEnabled = true;
        return config;
    }

    private static OdometryStep createStep(OdometryStepConfig config, SwerveModulePosition[] start, SwerveModulePosition[] end,
                                           double gyroYawChangeRadians) {
        final List<OdometryStep> steps = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, config).addSamples(
                new SwerveModulePosition[][]{start, end}, new Rotation2d[]{Rotation2d.kZero, new Rotation2d(gyroYawChangeRadians)},
                new double[]{0, STEP_SECONDS}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);
        assertEquals(1, steps.size());
        return steps.get(0);
    }

    private static SwerveModulePosition[] createEqualPositions(double distanceMeters, double steeringAngleRadians) {
        final SwerveModulePosition[] positions = new SwerveModulePosition[MODULE_LOCATIONS.length];
        for (int i = 0; i < positions.length; i++)
            positions[i] = new SwerveModulePosition(distanceMeters, new Rotation2d(steeringAngleRadians));
        return positions;
    }

    /**
     * All modules steer through 30 degrees at a steady rate while driving 5 cm, so the robot moves along an arc. Its displacement is the
     * arc's chord: along the angle halfway, and shorter than 5 cm by the sinc of half the steering change. The end angle alone puts the
     * robot 13 mm away from there.
     */
    @Test
    void midpointSteeringAngleGivesTheChordOfTheArcTheModulesDrove() {
        final double drivenMeters = 0.05, startAngleRadians = 0.4, steeringChangeRadians = Math.toRadians(30);
        final SwerveModulePosition[] start = createEqualPositions(1, startAngleRadians);
        final SwerveModulePosition[] end = createEqualPositions(1 + drivenMeters, startAngleRadians + steeringChangeRadians);
        final double chordMeters = drivenMeters * Math.sin(steeringChangeRadians / 2) / (steeringChangeRadians / 2);
        final double chordAngleRadians = startAngleRadians + steeringChangeRadians / 2;

        final OdometryStep midpointStep = createStep(createMidpointConfig(), start, end, 0);
        final OdometryStep endAngleStep = createStep(new OdometryStepConfig(), start, end, 0);

        assertEquals(chordMeters * Math.cos(chordAngleRadians), midpointStep.motion().getX(), 1e-12);
        assertEquals(chordMeters * Math.sin(chordAngleRadians), midpointStep.motion().getY(), 1e-12);
        assertEquals(drivenMeters * Math.cos(startAngleRadians + steeringChangeRadians), endAngleStep.motion().getX(), 1e-12);
        assertEquals(drivenMeters * Math.sin(startAngleRadians + steeringChangeRadians), endAngleStep.motion().getY(), 1e-12);
    }

    /**
     * The robot drives and turns as one rigid body while each module steers at its own steady rate. With the midpoint angle the modules
     * agree on that motion, so nothing is left as a kinematic residual and the wheels' yaw change is the robot's. With the end angle each
     * module is off by half its own steering change, which shows up as a residual of millimeters that no wheel slip caused.
     */
    @Test
    void midpointSteeringAngleLeavesNoResidualWhenModulesSteerAtDifferentRates() {
        final double forwardMeters = 0.04, leftMeters = 0.01, yawChangeRadians = 0.03;
        final double[] steeringChangesRadians = {0.3, -0.2, 0.1, 0.25};
        final SwerveModulePosition[] start = new SwerveModulePosition[MODULE_LOCATIONS.length];
        final SwerveModulePosition[] end = new SwerveModulePosition[MODULE_LOCATIONS.length];
        for (int i = 0; i < MODULE_LOCATIONS.length; i++) {
            final double displacementXMeters = forwardMeters - yawChangeRadians * MODULE_LOCATIONS[i].getY();
            final double displacementYMeters = leftMeters + yawChangeRadians * MODULE_LOCATIONS[i].getX();
            final double chordAngleRadians = Math.atan2(displacementYMeters, displacementXMeters);
            final double halfSteeringChangeRadians = steeringChangesRadians[i] / 2;
            final double drivenMeters = Math.hypot(displacementXMeters, displacementYMeters) * halfSteeringChangeRadians /
                    Math.sin(halfSteeringChangeRadians);
            start[i] = new SwerveModulePosition(0, new Rotation2d(chordAngleRadians - halfSteeringChangeRadians));
            end[i] = new SwerveModulePosition(drivenMeters, new Rotation2d(chordAngleRadians + halfSteeringChangeRadians));
        }

        final OdometryStep midpointStep = createStep(createMidpointConfig(), start, end, yawChangeRadians);
        final OdometryStep endAngleStep = createStep(new OdometryStepConfig(), start, end, yawChangeRadians);

        assertEquals(0, midpointStep.kinematicResidualMeters(), 1e-12);
        assertEquals(yawChangeRadians, midpointStep.wheelYawChangeRadians(), 1e-12);
        assertTrue(endAngleStep.kinematicResidualMeters() > 0.005, "residual " + endAngleStep.kinematicResidualMeters());
    }

    /**
     * A steering reading that jumps by about half a turn within one step is not steering. The angle halfway along the shorter way would
     * point one way for a jump just under half a turn and the opposite way for one just over it; the end angle does not, so a jump past a
     * quarter turn gives the step the option's absence gives.
     */
    @Test
    void aSteeringJumpPastAQuarterTurnIsTakenAlongTheEndAngle() {
        final double drivenMeters = 0.02;
        final SwerveModulePosition[] start = createEqualPositions(0, 0);
        for (double steeringChangeDegrees : new double[]{91, 179.9, 180.1, -135}) {
            final SwerveModulePosition[] end = createEqualPositions(drivenMeters, Math.toRadians(steeringChangeDegrees));

            final OdometryStep midpointStep = createStep(createMidpointConfig(), start, end, 0);
            final OdometryStep endAngleStep = createStep(new OdometryStepConfig(), start, end, 0);

            assertEquals(endAngleStep.motion().getX(), midpointStep.motion().getX(), 0, steeringChangeDegrees + " degrees");
            assertEquals(endAngleStep.motion().getY(), midpointStep.motion().getY(), 0, steeringChangeDegrees + " degrees");
        }
        final OdometryStep justUnderHalfATurn = createStep(createMidpointConfig(), start, createEqualPositions(drivenMeters, Math.toRadians(179.9)), 0);
        final OdometryStep justOverHalfATurn = createStep(createMidpointConfig(), start, createEqualPositions(drivenMeters, Math.toRadians(180.1)), 0);
        assertEquals(justUnderHalfATurn.motion().getX(), justOverHalfATurn.motion().getX(), 1e-4);
        assertEquals(justUnderHalfATurn.motion().getY(), justOverHalfATurn.motion().getY(), 1e-4);
    }

    /**
     * A module that reverses its drive direction keeps its steering angle while its distance runs backwards, so it needs no special case:
     * the step moves backwards along the angle halfway.
     */
    @Test
    void aModuleDrivingBackwardsMovesTheRobotBackwardsAlongTheMidpointAngle() {
        final double steeringChangeRadians = 0.2;
        final SwerveModulePosition[] start = createEqualPositions(1, 0);
        final SwerveModulePosition[] end = createEqualPositions(0.97, steeringChangeRadians);

        final OdometryStep step = createStep(createMidpointConfig(), start, end, 0);

        final double chordMeters = -0.03 * Math.sin(steeringChangeRadians / 2) / (steeringChangeRadians / 2);
        assertEquals(chordMeters * Math.cos(steeringChangeRadians / 2), step.motion().getX(), 1e-12);
        assertEquals(chordMeters * Math.sin(steeringChangeRadians / 2), step.motion().getY(), 1e-12);
    }

    /**
     * The shorter way between two steering angles may cross the turn's seam at plus or minus 180 degrees.
     */
    @Test
    void midpointSteeringAngleCrossesTheSeamTheShortWay() {
        final double drivenMeters = 0.02;
        final SwerveModulePosition[] start = createEqualPositions(0, Math.toRadians(175));
        final SwerveModulePosition[] end = createEqualPositions(drivenMeters, Math.toRadians(-175));

        final OdometryStep step = createStep(createMidpointConfig(), start, end, 0);

        final double chordMeters = drivenMeters * Math.sin(Math.toRadians(5)) / Math.toRadians(5);
        assertEquals(-chordMeters, step.motion().getX(), 1e-12);
        assertEquals(0, step.motion().getY(), 1e-12);
    }

    @Test
    void midpointSteeringAngleChangesNothingWhileNoModuleSteers() {
        final SwerveModulePosition[] start = createEqualPositions(0, 0.7);
        final SwerveModulePosition[] end = createEqualPositions(0.02, 0.7);

        final OdometryStep midpointStep = createStep(createMidpointConfig(), start, end, 0);
        final OdometryStep endAngleStep = createStep(new OdometryStepConfig(), start, end, 0);

        assertEquals(endAngleStep.motion(), midpointStep.motion());
        assertEquals(endAngleStep.standardDeviations(), midpointStep.standardDeviations());
        assertEquals(endAngleStep.kinematicResidualMeters(), midpointStep.kinematicResidualMeters(), 0);
    }
}
