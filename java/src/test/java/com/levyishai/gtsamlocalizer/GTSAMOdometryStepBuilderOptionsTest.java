package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The step builder's options. Those that change a step's motion are off by default.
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
    /** At the 4 ms steps of the slip tests, a slip scale of 2 mm. */
    private static final double SLIP_REJECTION_SPEED_METERS_PER_SECOND = 0.5, SLIP_STEP_SECONDS = 0.004;
    private static final double ROBOT_METERS = 0.02, SLIP_METERS = 0.02;

    private static OdometryStepConfig createEndAngleConfig() {
        final OdometryStepConfig config = new OdometryStepConfig();
        config.isMidpointSteeringAngleEnabled = false;
        return config;
    }

    private static OdometryStepConfig createFitOfAllModulesConfig() {
        final OdometryStepConfig config = new OdometryStepConfig();
        config.moduleSlipRejectionSpeedMetersPerSecond = 0;
        return config;
    }

    private static OdometryStepConfig createSlipRejectionConfig() {
        final OdometryStepConfig config = new OdometryStepConfig();
        config.moduleSlipRejectionSpeedMetersPerSecond = SLIP_REJECTION_SPEED_METERS_PER_SECOND;
        return config;
    }

    private static OdometryStep createStep(OdometryStepConfig config, SwerveModulePosition[] start, SwerveModulePosition[] end,
                                           double gyroYawChangeRadians) {
        return createStep(config, start, end, gyroYawChangeRadians, STEP_SECONDS);
    }

    private static OdometryStep createStep(OdometryStepConfig config, SwerveModulePosition[] start, SwerveModulePosition[] end,
                                           double gyroYawChangeRadians, double durationSeconds) {
        final List<OdometryStep> steps = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, config).addSamples(
                new SwerveModulePosition[][]{start, end}, new Rotation2d[]{Rotation2d.kZero, new Rotation2d(gyroYawChangeRadians)},
                new double[]{0, durationSeconds}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);
        assertEquals(1, steps.size());
        return steps.get(0);
    }

    /**
     * @return the positions after every module drove straight ahead, the first few of them farther than the robot moved
     */
    private static SwerveModulePosition[] createSlippingPositions(double robotMeters, double slipMeters, int slippingModuleCount) {
        final SwerveModulePosition[] positions = createEqualPositions(robotMeters, 0);
        for (int i = 0; i < slippingModuleCount; i++)
            positions[i] = new SwerveModulePosition(robotMeters + slipMeters, Rotation2d.kZero);
        return positions;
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

        final OdometryStep midpointStep = createStep(new OdometryStepConfig(), start, end, 0);
        final OdometryStep endAngleStep = createStep(createEndAngleConfig(), start, end, 0);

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

        final OdometryStep midpointStep = createStep(new OdometryStepConfig(), start, end, yawChangeRadians);
        final OdometryStep endAngleStep = createStep(createEndAngleConfig(), start, end, yawChangeRadians);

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

            final OdometryStep midpointStep = createStep(new OdometryStepConfig(), start, end, 0);
            final OdometryStep endAngleStep = createStep(createEndAngleConfig(), start, end, 0);

            assertEquals(endAngleStep.motion().getX(), midpointStep.motion().getX(), 0, steeringChangeDegrees + " degrees");
            assertEquals(endAngleStep.motion().getY(), midpointStep.motion().getY(), 0, steeringChangeDegrees + " degrees");
        }
        final OdometryStep justUnderHalfATurn = createStep(new OdometryStepConfig(), start, createEqualPositions(drivenMeters, Math.toRadians(179.9)), 0);
        final OdometryStep justOverHalfATurn = createStep(new OdometryStepConfig(), start, createEqualPositions(drivenMeters, Math.toRadians(180.1)), 0);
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

        final OdometryStep step = createStep(new OdometryStepConfig(), start, end, 0);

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

        final OdometryStep step = createStep(new OdometryStepConfig(), start, end, 0);

        final double chordMeters = drivenMeters * Math.sin(Math.toRadians(5)) / Math.toRadians(5);
        assertEquals(-chordMeters, step.motion().getX(), 1e-12);
        assertEquals(0, step.motion().getY(), 1e-12);
    }

    @Test
    void midpointSteeringAngleChangesNothingWhileNoModuleSteers() {
        final SwerveModulePosition[] start = createEqualPositions(0, 0.7);
        final SwerveModulePosition[] end = createEqualPositions(0.02, 0.7);

        final OdometryStep midpointStep = createStep(new OdometryStepConfig(), start, end, 0);
        final OdometryStep endAngleStep = createStep(createEndAngleConfig(), start, end, 0);

        assertEquals(endAngleStep.motion(), midpointStep.motion());
        assertEquals(endAngleStep.standardDeviations(), midpointStep.standardDeviations());
        assertEquals(endAngleStep.kinematicResidualMeters(), midpointStep.kinematicResidualMeters(), 0);
    }

    /**
     * The readings are the samples' own differences, whatever the step makes of them: here the gyro is set by 2 radians during the step,
     * so the step's rotation is the wheels', and the gyro's reading still holds the jump.
     */
    @Test
    void everyStepCarriesWhatTheGyroAndEachModuleRead() {
        final SwerveModulePosition[] start = createEqualPositions(1, 0.25);
        final SwerveModulePosition[] end = createEqualPositions(1.02, 0.5);
        end[2] = new SwerveModulePosition(0.99, new Rotation2d(-0.75));

        final OdometryStep step = createStep(new OdometryStepConfig(), start, end, 2);

        assertTrue(step.isGyroJump());
        assertEquals(2, step.gyroYawChangeRadians(), 1e-12);
        assertEquals(MODULE_LOCATIONS.length, step.moduleReadings().size());
        assertEquals(new SwerveModuleReading(1.02 - 1, 0.25, 0.5), step.moduleReadings().get(0));
        assertEquals(new SwerveModuleReading(0.99 - 1, 0.25, -0.75), step.moduleReadings().get(2));
    }

    /**
     * Without the module readings a step is the same in everything else, the gyro's reading included.
     */
    @Test
    void moduleReadingsCanBeLeftOut() {
        final SwerveModulePosition[] start = createEqualPositions(1, 0.25);
        final SwerveModulePosition[] end = createEqualPositions(1.02, 0.5);
        end[2] = new SwerveModulePosition(0.99, new Rotation2d(-0.75));
        final OdometryStepConfig config = new OdometryStepConfig();
        final OdometryStep recorded = createStep(config, start, end, 0.01);
        config.shouldRecordModuleReadings = false;

        final OdometryStep step = createStep(config, start, end, 0.01);

        assertEquals(MODULE_LOCATIONS.length, recorded.moduleReadings().size());
        assertEquals(new OdometryStep(recorded.startTimeSeconds(), recorded.endTimeSeconds(), recorded.motion(), recorded.standardDeviations(),
                recorded.wheelYawChangeRadians(), recorded.kinematicResidualMeters(), recorded.isCollisionDetected(), recorded.isGyroJump(),
                recorded.gyroYawChangeRadians(), List.of()), step);
    }

    @Test
    void aHandMadeStepHasNoReadings() {
        final OdometryStep step = new OdometryStep(0, STEP_SECONDS, new Transform3d(),
                new PoseStandardDeviations(1, 1, 1, 1, 1, 1), 0.01, 0.001, false, false);

        assertTrue(Double.isNaN(step.gyroYawChangeRadians()));
        assertTrue(step.moduleReadings().isEmpty());
    }

    /**
     * One module of four spins 2 cm farther than the robot moved. The fit of all modules takes a quarter of that as motion, 5 mm; the
     * slip rejection leaves under a tenth of a millimeter of it.
     */
    @Test
    void slipRejectionAllButLeavesOutOneSlippingModule() {
        final SwerveModulePosition[] start = createEqualPositions(0, 0);
        final SwerveModulePosition[] end = createSlippingPositions(ROBOT_METERS, SLIP_METERS, 1);

        final OdometryStep rejectingStep = createStep(createSlipRejectionConfig(), start, end, 0, SLIP_STEP_SECONDS);
        final OdometryStep fittedStep = createStep(createFitOfAllModulesConfig(), start, end, 0, SLIP_STEP_SECONDS);

        assertEquals(ROBOT_METERS + SLIP_METERS / 4, fittedStep.motion().getX(), 1e-12);
        assertEquals(ROBOT_METERS, rejectingStep.motion().getX(), 1e-4);
        assertEquals(0, rejectingStep.motion().getY(), 1e-12);
    }

    /**
     * The limit: three modules of four spin 2 cm farther than the robot moved, all alike. Nothing in one step tells that from a robot
     * that moved 2 cm farther with one module lagging, so the slip rejection follows the three, and the step is farther off than the
     * fit of all modules, which takes three quarters of the slip as motion.
     */
    @Test
    void slipRejectionFollowsThreeModulesThatSlipAlike() {
        final SwerveModulePosition[] start = createEqualPositions(0, 0);
        final SwerveModulePosition[] end = createSlippingPositions(ROBOT_METERS, SLIP_METERS, 3);

        final OdometryStep rejectingStep = createStep(createSlipRejectionConfig(), start, end, 0, SLIP_STEP_SECONDS);
        final OdometryStep fittedStep = createStep(createFitOfAllModulesConfig(), start, end, 0, SLIP_STEP_SECONDS);

        assertEquals(ROBOT_METERS + 3 * SLIP_METERS / 4, fittedStep.motion().getX(), 1e-12);
        assertEquals(ROBOT_METERS + SLIP_METERS, rejectingStep.motion().getX(), 1e-4);
    }

    /**
     * The scale is a speed, so a module that runs 0.8 m/s faster than the robot is rejected as much at 50 steps a second as at 250: the
     * part of its slip that is left in the motion is the same fraction, where a scale in meters per step would leave five times less
     * of it in the longer step.
     */
    @Test
    void slipRejectionDoesNotDependOnTheOdometryRate() {
        final double robotMetersPerSecond = 3, slipMetersPerSecond = 0.8;
        final double[] slipFractionsLeft = new double[2];
        final double[] durationsSeconds = {0.004, 0.02};
        for (int i = 0; i < durationsSeconds.length; i++) {
            final OdometryStep step = createStep(createSlipRejectionConfig(), createEqualPositions(0, 0),
                    createSlippingPositions(robotMetersPerSecond * durationsSeconds[i], slipMetersPerSecond * durationsSeconds[i], 1), 0,
                    durationsSeconds[i]);
            slipFractionsLeft[i] = (step.motion().getX() - robotMetersPerSecond * durationsSeconds[i]) /
                    (slipMetersPerSecond * durationsSeconds[i]);
        }

        assertTrue(slipFractionsLeft[0] > 0.01 && slipFractionsLeft[0] < 0.25, "fraction left " + slipFractionsLeft[0]);
        assertEquals(slipFractionsLeft[0], slipFractionsLeft[1], 1e-9);
    }

    /**
     * The quality signals and the standard deviations stay those of the fit of all modules: the noise formula gives the step's standard
     * deviation from the signals the step carries, as the offline tools compute it from a log, and the module that disagreed still
     * raises it.
     */
    @Test
    void slipRejectionKeepsTheSignalsAndTheNoiseFormulaOfTheFitOfAllModules() {
        final SwerveModulePosition[] start = createEqualPositions(0, 0);
        final SwerveModulePosition[] end = createSlippingPositions(ROBOT_METERS, SLIP_METERS, 1);
        final OdometryStepConfig config = createSlipRejectionConfig();

        final OdometryStep rejectingStep = createStep(config, start, end, 0, SLIP_STEP_SECONDS);
        final OdometryStep fittedStep = createStep(createFitOfAllModulesConfig(), start, end, 0, SLIP_STEP_SECONDS);

        assertEquals(fittedStep.kinematicResidualMeters(), rejectingStep.kinematicResidualMeters(), 0);
        assertEquals(fittedStep.wheelYawChangeRadians(), rejectingStep.wheelYawChangeRadians(), 0);
        assertTrue(rejectingStep.kinematicResidualMeters() > 0.01);
        assertEquals(config.calculateTranslationStandardDeviationMeters(SLIP_STEP_SECONDS, rejectingStep.motion().getTranslation().getNorm(),
                        rejectingStep.kinematicResidualMeters(), Math.abs(rejectingStep.wheelYawChangeRadians()), false),
                rejectingStep.standardDeviations().x(), 1e-15);
    }

    /**
     * While the robot turns, each module moves its own way, and the gyro's yaw change is what brings them to one translation: here the
     * robot drives and turns, one module slips, and the motion is still the robot's.
     */
    @Test
    void slipRejectionFindsTheTranslationOfARobotThatTurns() {
        final double forwardMeters = 0.012, leftMeters = 0.004, yawChangeRadians = 0.01;
        final SwerveModulePosition[] start = new SwerveModulePosition[MODULE_LOCATIONS.length];
        final SwerveModulePosition[] end = new SwerveModulePosition[MODULE_LOCATIONS.length];
        for (int i = 0; i < MODULE_LOCATIONS.length; i++) {
            final double displacementXMeters = forwardMeters - yawChangeRadians * MODULE_LOCATIONS[i].getY();
            final double displacementYMeters = leftMeters + yawChangeRadians * MODULE_LOCATIONS[i].getX();
            final Rotation2d angle = new Rotation2d(Math.atan2(displacementYMeters, displacementXMeters));
            start[i] = new SwerveModulePosition(0, angle);
            end[i] = new SwerveModulePosition(Math.hypot(displacementXMeters, displacementYMeters) + (i == 3 ? SLIP_METERS : 0), angle);
        }

        final OdometryStep rejectingStep = createStep(createSlipRejectionConfig(), start, end, yawChangeRadians, SLIP_STEP_SECONDS);
        final OdometryStep cleanStep = createStep(new OdometryStepConfig(), start,
                createModulePositionsWithoutSlip(end, 3, SLIP_METERS), yawChangeRadians, SLIP_STEP_SECONDS);

        assertEquals(cleanStep.motion().getX(), rejectingStep.motion().getX(), 1e-4);
        assertEquals(cleanStep.motion().getY(), rejectingStep.motion().getY(), 1e-4);
        assertEquals(yawChangeRadians, rejectingStep.motion().getRotation().getZ(), 1e-12);
    }

    private static SwerveModulePosition[] createModulePositionsWithoutSlip(SwerveModulePosition[] positions, int slippingModule,
                                                                         double slipMeters) {
        final SwerveModulePosition[] withoutSlip = positions.clone();
        withoutSlip[slippingModule] = new SwerveModulePosition(positions[slippingModule].distanceMeters - slipMeters,
                positions[slippingModule].angle);
        return withoutSlip;
    }

    /**
     * A gyro jump's yaw change is not the chassis's, so its step keeps the fit of all modules.
     */
    @Test
    void slipRejectionLeavesAGyroJumpsStepAsItIs() {
        final SwerveModulePosition[] start = createEqualPositions(0, 0);
        final SwerveModulePosition[] end = createSlippingPositions(ROBOT_METERS, SLIP_METERS, 1);

        final OdometryStep rejectingStep = createStep(createSlipRejectionConfig(), start, end, 2, SLIP_STEP_SECONDS);
        final OdometryStep fittedStep = createStep(new OdometryStepConfig(), start, end, 2, SLIP_STEP_SECONDS);

        assertTrue(rejectingStep.isGyroJump());
        assertEquals(fittedStep.motion(), rejectingStep.motion());
    }

    @Test
    void slipRejectionChangesNothingWhileTheModulesAgree() {
        final SwerveModulePosition[] start = createEqualPositions(0, 0.3);
        final SwerveModulePosition[] end = createEqualPositions(ROBOT_METERS, 0.3);

        final OdometryStep rejectingStep = createStep(createSlipRejectionConfig(), start, end, 0, SLIP_STEP_SECONDS);
        final OdometryStep fittedStep = createStep(createFitOfAllModulesConfig(), start, end, 0, SLIP_STEP_SECONDS);

        assertEquals(fittedStep.motion().getX(), rejectingStep.motion().getX(), 1e-15);
        assertEquals(fittedStep.motion().getY(), rejectingStep.motion().getY(), 1e-15);
    }

    /**
     * With two modules, one that disagrees with the other cannot be told from the other disagreeing with it, so the slip rejection
     * stays out: the step is the fit of both modules. Here the left module drives 2 mm farther than the right one while the gyro
     * does not turn. The fit reads that as the wheels turning, and moves the robot 1 mm sideways; the slip rejection would take
     * the gyro's word and move it straight ahead.
     */
    @Test
    void slipRejectionStaysOutWithTwoModules() {
        final Translation2d[] twoModuleLocations = {MODULE_LOCATIONS[0], MODULE_LOCATIONS[1]};
        final SwerveModulePosition[] start = {new SwerveModulePosition(0, Rotation2d.kZero), new SwerveModulePosition(0, Rotation2d.kZero)};
        final SwerveModulePosition[] end = {new SwerveModulePosition(ROBOT_METERS + 0.002, Rotation2d.kZero),
                new SwerveModulePosition(ROBOT_METERS, Rotation2d.kZero)};
        final Rotation2d[] gyroYaws = {Rotation2d.kZero, Rotation2d.kZero};
        final double[] timestampsSeconds = {0, SLIP_STEP_SECONDS};

        final OdometryStep rejectingStep = new GTSAMOdometryStepBuilder(twoModuleLocations, createSlipRejectionConfig()).addSamples(
                new SwerveModulePosition[][]{start, end}, gyroYaws, timestampsSeconds, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL).get(0);
        final OdometryStep fittedStep = new GTSAMOdometryStepBuilder(twoModuleLocations, new OdometryStepConfig()).addSamples(
                new SwerveModulePosition[][]{start, end}, gyroYaws, timestampsSeconds, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL).get(0);

        assertFalse(fittedStep.isGyroJump());
        assertEquals(0.001, fittedStep.motion().getY(), 1e-12);
        assertEquals(fittedStep.motion(), rejectingStep.motion());
    }

    /**
     * A slip rejection speed so small that every module's weight rounds to zero keeps the median of the modules, and not a step that
     * is not a number.
     */
    @Test
    void aSlipRejectionSpeedNearZeroKeepsTheMedianOfTheModules() {
        final OdometryStepConfig config = new OdometryStepConfig();
        config.moduleSlipRejectionSpeedMetersPerSecond = 1e-200;
        final SwerveModulePosition[] start = createEqualPositions(0, 0);
        final SwerveModulePosition[] end = createSlippingPositions(ROBOT_METERS, SLIP_METERS, 1);
        end[1] = new SwerveModulePosition(ROBOT_METERS + 0.001, Rotation2d.kZero);

        final OdometryStep step = createStep(config, start, end, 0, SLIP_STEP_SECONDS);

        assertEquals(ROBOT_METERS + 0.0005, step.motion().getX(), 1e-12);
        assertEquals(0, step.motion().getY(), 1e-12);
    }

    /**
     * A step keeps its own copy of the readings, so the caller's list can change afterwards, and a missing list is refused where the
     * step is made, by name.
     */
    @Test
    void aStepKeepsItsReadingsAndRefusesAMissingList() {
        final List<SwerveModuleReading> readings = new ArrayList<>(List.of(new SwerveModuleReading(0.02, 0.25, 0.5)));
        final PoseStandardDeviations standardDeviations = new PoseStandardDeviations(1, 1, 1, 1, 1, 1);

        final OdometryStep step = new OdometryStep(0, STEP_SECONDS, new Transform3d(), standardDeviations, 0.01, 0.001, false, false, 0.1, readings);
        readings.clear();

        assertEquals(List.of(new SwerveModuleReading(0.02, 0.25, 0.5)), step.moduleReadings());
        assertThrows(UnsupportedOperationException.class, () -> step.moduleReadings().clear());
        final NullPointerException error = assertThrows(NullPointerException.class,
                () -> new OdometryStep(0, STEP_SECONDS, new Transform3d(), standardDeviations, 0.01, 0.001, false, false, 0.1, null));
        assertTrue(error.getMessage().contains("OdometryStep.moduleReadings"), error.getMessage());
    }

    @Test
    void aNegativeSlipRejectionSpeedIsRefused() {
        final OdometryStepConfig config = new OdometryStepConfig();
        config.moduleSlipRejectionSpeedMetersPerSecond = -0.5;

        final IllegalArgumentException error = assertThrows(IllegalArgumentException.class,
                () -> new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, config));
        assertTrue(error.getMessage().contains("moduleSlipRejectionSpeedMetersPerSecond"), error.getMessage());
    }
}
