package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class GTSAMOdometryStepBuilderTest {
    private static final OdometryStepConfig CONFIG = new OdometryStepConfig();
    private static final Translation2d[] MODULE_LOCATIONS = {
            new Translation2d(0.3, 0.3),
            new Translation2d(0.3, -0.3),
            new Translation2d(-0.3, 0.3),
            new Translation2d(-0.3, -0.3)
    };
    private static final double[] NO_SIGNAL = new double[0];
    private static final double STRAIGHT_STEP_METERS = 0.02;
    private static final double STEP_SECONDS = 0.02;
    private static final double STRAIGHT_STEP_STANDARD_DEVIATION_METERS =
            Math.hypot(CONFIG.translationStandardDeviationFloorMetersPerSquareRootSecond * Math.sqrt(STEP_SECONDS),
                    CONFIG.translationStandardDeviationMetersPerSquareRootMeter * Math.sqrt(STRAIGHT_STEP_METERS));

    private static SwerveModulePosition[] createModulePositions(double[] distancesMeters, Rotation2d[] angles) {
        final SwerveModulePosition[] positions = new SwerveModulePosition[distancesMeters.length];
        for (int i = 0; i < positions.length; i++)
            positions[i] = new SwerveModulePosition(distancesMeters[i], angles[i]);
        return positions;
    }

    private static SwerveModulePosition[] createStraightPositions(double distanceMeters) {
        return createModulePositions(
                new double[]{distanceMeters, distanceMeters, distanceMeters, distanceMeters},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero}
        );
    }

    private static List<OdometryStep> addStraightSamples(GTSAMOdometryStepBuilder builder, int sampleCount, double[] horizontalAccelerationsG) {
        final SwerveModulePosition[][] positions = new SwerveModulePosition[sampleCount][];
        final Rotation2d[] gyroRotations = new Rotation2d[sampleCount];
        final double[] timestamps = new double[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            positions[i] = createStraightPositions(i * STRAIGHT_STEP_METERS);
            gyroRotations[i] = Rotation2d.kZero;
            timestamps[i] = i * 0.02;
        }
        return builder.addSamples(positions, gyroRotations, timestamps, NO_SIGNAL, NO_SIGNAL, horizontalAccelerationsG);
    }

    /**
     * A step carries the gyro's roll and pitch at its end, in radians, and NaN for what was not given.
     */
    @Test
    void stepsCarryTheGyrosTiltAtTheirEnd() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        final SwerveModulePosition[][] positions = {createStraightPositions(0), createStraightPositions(STRAIGHT_STEP_METERS),
                createStraightPositions(2 * STRAIGHT_STEP_METERS)};
        final Rotation2d[] gyroRotations = {Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero};

        final List<OdometryStep> steps = builder.addSamples(positions, gyroRotations, new double[]{0, STEP_SECONDS, 2 * STEP_SECONDS},
                new double[]{1, -2, 3}, new double[]{4, 5}, NO_SIGNAL);

        assertEquals(2, steps.size());
        assertEquals(Math.toRadians(-2), steps.get(0).gyroPitchRadians(), 1e-12);
        assertEquals(Math.toRadians(5), steps.get(0).gyroRollRadians(), 1e-12);
        assertEquals(Math.toRadians(3), steps.get(1).gyroPitchRadians(), 1e-12);
        assertTrue(Double.isNaN(steps.get(1).gyroRollRadians()));
    }

    @Test
    void straightDriveHasOnlyTheFloorAndTheDistancesNoise() {
        final List<OdometryStep> steps = addStraightSamples(new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG), 2, NO_SIGNAL);

        assertEquals(1, steps.size());
        final OdometryStep step = steps.get(0);
        assertEquals(0, step.startTimeSeconds(), 1e-12);
        assertEquals(0.02, step.endTimeSeconds(), 1e-12);
        assertEquals(STRAIGHT_STEP_METERS, step.motion().getX(), 1e-12);
        assertEquals(0, step.motion().getY(), 1e-12);
        assertEquals(STRAIGHT_STEP_STANDARD_DEVIATION_METERS, step.standardDeviations().x(), 1e-12);
        assertEquals(STRAIGHT_STEP_STANDARD_DEVIATION_METERS, step.standardDeviations().y(), 1e-12);
    }

    @Test
    void rotationInPlaceHasNoResidualAndTurnsWithTheGyro() {
        final double yawChangeRadians = 0.04;
        final SwerveModulePosition[] start = new SwerveModulePosition[4];
        final SwerveModulePosition[] end = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            final Rotation2d angle = new Rotation2d(Math.atan2(MODULE_LOCATIONS[i].getX(), -MODULE_LOCATIONS[i].getY()));
            start[i] = new SwerveModulePosition(0, angle);
            end[i] = new SwerveModulePosition(yawChangeRadians * MODULE_LOCATIONS[i].getNorm(), angle);
        }
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);

        final List<OdometryStep> steps = builder.addSamples(new SwerveModulePosition[][]{start, end},
                new Rotation2d[]{Rotation2d.kZero, new Rotation2d(yawChangeRadians)}, new double[]{0, 0.02}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertEquals(1, steps.size());
        assertEquals(0, builder.getLatestKinematicResidualMeters(), 1e-9);
        assertEquals(0, builder.getLatestYawMismatchRadians(), 1e-9);
        assertEquals(yawChangeRadians, steps.get(0).motion().getRotation().getZ(), 1e-9);
        assertEquals(0, steps.get(0).motion().getTranslation().getNorm(), 1e-9);
        assertEquals(yawChangeRadians, steps.get(0).wheelYawChangeRadians(), 1e-9);
        assertEquals(0, steps.get(0).kinematicResidualMeters(), 1e-9);
    }

    /**
     * The step keeps the wheels' own yaw change next to the gyro's rotation, which is how the offline tools see a wheel scale error in an
     * in-place spin: here the wheels report 2% more turning than the gyro.
     */
    @Test
    void stepKeepsTheWheelsYawChangeNextToTheGyros() {
        final double gyroYawChangeRadians = 0.04, wheelScale = 1.02;
        final SwerveModulePosition[] start = new SwerveModulePosition[4];
        final SwerveModulePosition[] end = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            final Rotation2d angle = new Rotation2d(Math.atan2(MODULE_LOCATIONS[i].getX(), -MODULE_LOCATIONS[i].getY()));
            start[i] = new SwerveModulePosition(0, angle);
            end[i] = new SwerveModulePosition(wheelScale * gyroYawChangeRadians * MODULE_LOCATIONS[i].getNorm(), angle);
        }
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);

        final List<OdometryStep> steps = builder.addSamples(new SwerveModulePosition[][]{start, end},
                new Rotation2d[]{Rotation2d.kZero, new Rotation2d(gyroYawChangeRadians)}, new double[]{0, 0.02}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertEquals(gyroYawChangeRadians, steps.get(0).motion().getRotation().getZ(), 1e-9);
        assertEquals(wheelScale * gyroYawChangeRadians, steps.get(0).wheelYawChangeRadians(), 1e-9);
        assertTrue(!steps.get(0).isGyroJump() && !steps.get(0).isCollisionDetected());
    }

    @Test
    void slippingModuleRaisesTheUncertainty() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        final SwerveModulePosition[] end = createModulePositions(
                new double[]{0.03, STRAIGHT_STEP_METERS, STRAIGHT_STEP_METERS, STRAIGHT_STEP_METERS},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero}
        );

        final List<OdometryStep> steps = builder.addSamples(new SwerveModulePosition[][]{createStraightPositions(0), end},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero}, new double[]{0, 0.02}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertTrue(builder.getLatestKinematicResidualMeters() > 0.004, "residual " + builder.getLatestKinematicResidualMeters());
        final double slipStandardDeviationMeters =
                CONFIG.kinematicResidualSpeedGainSquareRootSeconds * builder.getLatestKinematicResidualMeters() / Math.sqrt(STEP_SECONDS);
        assertTrue(steps.get(0).standardDeviations().x() > 1.05 * STRAIGHT_STEP_STANDARD_DEVIATION_METERS, "slip " + slipStandardDeviationMeters);
        assertEquals(Math.hypot(STRAIGHT_STEP_STANDARD_DEVIATION_METERS, slipStandardDeviationMeters), steps.get(0).standardDeviations().x(), 2e-3,
                "the slipping wheel makes the step slightly longer");
        assertEquals(builder.getLatestKinematicResidualMeters(), steps.get(0).kinematicResidualMeters(), 1e-12);
    }

    @Test
    void wheelVersusGyroYawMismatchRaisesTheUncertainty() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        final double gyroYawChangeRadians = 0.05;

        final List<OdometryStep> steps = builder.addSamples(
                new SwerveModulePosition[][]{createStraightPositions(0), createStraightPositions(STRAIGHT_STEP_METERS)},
                new Rotation2d[]{Rotation2d.kZero, new Rotation2d(gyroYawChangeRadians)}, new double[]{0, 0.02}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertEquals(gyroYawChangeRadians, builder.getLatestYawMismatchRadians(), 1e-9);
        assertEquals(gyroYawChangeRadians, steps.get(0).motion().getRotation().getZ(), 1e-9);
        assertEquals(Math.hypot(STRAIGHT_STEP_STANDARD_DEVIATION_METERS,
                        CONFIG.yawMismatchSpeedGainMeterSquareRootSecondsPerRadian * gyroYawChangeRadians / Math.sqrt(STEP_SECONDS)),
                steps.get(0).standardDeviations().x(), 1e-6, "the turning step's chord is slightly shorter than the wheels' 2 cm");
    }

    /**
     * One second of driving and turning, with one wheel slipping and the gyro turning more than the wheels, has the same uncertainty at
     * every odometry rate: the steps' variances add up to the same sum.
     */
    @Test
    void theSameDriveHasTheSameUncertaintyAtEveryOdometryRate() {
        final double[] expectedVariances = calculateSlippingDriveVariances(50);

        for (int rateHertz : new int[]{100, 250}) {
            final double[] variances = calculateSlippingDriveVariances(rateHertz);
            assertEquals(1, variances[0] / expectedVariances[0], 0.001, "translation at " + rateHertz + " Hz");
            assertEquals(1, variances[1] / expectedVariances[1], 0.001, "rotation at " + rateHertz + " Hz");
        }
    }

    /**
     * @return the sums of the steps' translation and rotation variances
     */
    private static double[] calculateSlippingDriveVariances(int rateHertz) {
        final SwerveModulePosition[][] positions = new SwerveModulePosition[rateHertz + 1][];
        final Rotation2d[] gyroRotations = new Rotation2d[rateHertz + 1];
        final double[] timestamps = new double[rateHertz + 1];
        for (int i = 0; i <= rateHertz; i++) {
            timestamps[i] = (double) i / rateHertz;
            positions[i] = createStraightPositions(2 * timestamps[i]);
            positions[i][0].distanceMeters += 0.5 * timestamps[i];
            gyroRotations[i] = new Rotation2d(1.2 * timestamps[i]);
        }
        final List<OdometryStep> steps = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG)
                .addSamples(positions, gyroRotations, timestamps, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);
        return new double[]{
                steps.stream().mapToDouble(step -> step.standardDeviations().x() * step.standardDeviations().x()).sum(),
                steps.stream().mapToDouble(step -> step.standardDeviations().yaw() * step.standardDeviations().yaw()).sum()
        };
    }

    /**
     * A jump past the unexpected threshold (the gyro was set) takes its rotation from the wheels, so it never reaches the localizer.
     */
    @Test
    void largeGyroJumpTakesTheWheelsRotation() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);

        final List<OdometryStep> steps = builder.addSamples(
                new SwerveModulePosition[][]{createStraightPositions(0), createStraightPositions(STRAIGHT_STEP_METERS)},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.fromDegrees(90)}, new double[]{0, STEP_SECONDS}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertEquals(1, steps.size());
        assertEquals(0, steps.get(0).motion().getRotation().getZ(), 1e-9);
        assertEquals(STRAIGHT_STEP_METERS, steps.get(0).motion().getX(), 1e-9);
        assertTrue(steps.get(0).standardDeviations().yaw() >= CONFIG.gyroJumpRotationStandardDeviationRadians);
        assertEquals(1, builder.getGyroJumpCount());
        assertTrue(steps.get(0).isGyroJump());
    }

    /**
     * After a pose reset sets the gyro, a jump too small for the unexpected threshold, landing in the middle of a batch, is still taken
     * from the wheels. Without the reset, the same mismatch counts as wheel slip and keeps the gyro's rotation.
     */
    @Test
    void smallGyroJumpAfterAResetTakesTheWheelsRotation() {
        final SwerveModulePosition[][] positions = {createStraightPositions(0), createStraightPositions(0.004), createStraightPositions(0.008)};
        final Rotation2d[] gyroRotations = {Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(10)};
        final double[] timestamps = {1.0, 1.004, 1.008};

        final GTSAMOdometryStepBuilder resetBuilder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        resetBuilder.expectGyroJump(1.0);
        final List<OdometryStep> resetSteps = resetBuilder.addSamples(positions, gyroRotations, timestamps, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);
        final GTSAMOdometryStepBuilder plainBuilder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        final List<OdometryStep> plainSteps = plainBuilder.addSamples(positions, gyroRotations, timestamps, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertEquals(2, resetSteps.size());
        assertEquals(0, resetSteps.get(1).motion().getRotation().getZ(), 1e-9);
        assertEquals(1, resetBuilder.getGyroJumpCount());
        assertEquals(Math.toRadians(10), plainSteps.get(1).motion().getRotation().getZ(), 1e-9);
        assertEquals(0, plainBuilder.getGyroJumpCount());
    }

    /**
     * Setting the gyro of a robot that was placed almost straight moves it by a degree or two. That jump is also taken from the wheels,
     * even after a step the wheels slipped in, instead of reaching the localizer as a real rotation.
     */
    @Test
    void anExpectedGyroJumpOfTwoDegreesTakesTheWheelsRotation() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        builder.expectGyroJump(1.0);
        final List<OdometryStep> steps = builder.addSamples(
                new SwerveModulePosition[][]{createStraightPositions(0), createStraightPositions(0), createStraightPositions(0),
                        createStraightPositions(0)},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.fromDegrees(0.6), Rotation2d.fromDegrees(2.6), Rotation2d.fromDegrees(3)},
                new double[]{1.0, 1.004, 1.008, 1.012}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertEquals(List.of(true, true, false), steps.stream().map(OdometryStep::isGyroJump).toList());
        assertEquals(0, steps.get(1).motion().getRotation().getZ(), 1e-9);
        assertEquals(Math.toRadians(0.4), steps.get(2).motion().getRotation().getZ(), 1e-9);
    }

    /**
     * An expected jump whose time is not finite is ignored, so it does not undo the one expected before it.
     */
    @Test
    void anExpectedGyroJumpWithoutATimeIsIgnored() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        builder.expectGyroJump(1.0);

        builder.expectGyroJump(Double.NaN);
        builder.addSamples(
                new SwerveModulePosition[][]{createStraightPositions(0), createStraightPositions(0.004), createStraightPositions(0.008)},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero, Rotation2d.fromDegrees(10)}, new double[]{1.0, 1.004, 1.008},
                NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertEquals(1, builder.getGyroJumpCount());
    }

    /**
     * A sample whose time does not move forward is skipped, and the next step spans it, so no wheel motion is lost.
     */
    @Test
    void sampleWhoseTimeDoesNotMoveForwardIsSpannedByTheNextStep() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);

        final List<OdometryStep> steps = builder.addSamples(
                new SwerveModulePosition[][]{createStraightPositions(0), createStraightPositions(0.01), createStraightPositions(0.02)},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero}, new double[]{0, 0, STEP_SECONDS},
                NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertEquals(1, steps.size());
        assertEquals(0.02, steps.get(0).motion().getX(), 1e-12);
        assertEquals(0, steps.get(0).startTimeSeconds(), 1e-12);
        assertEquals(1, builder.getDroppedSampleCount());
    }

    /**
     * The collision factor covers the step with the spike and the hold time after it, then the uncertainty returns to normal.
     */
    @Test
    void accelerationSpikeMultipliesTheUncertaintyForTheHoldTime() {
        final int sampleCount = 40;
        final double[] horizontalAccelerationsG = new double[sampleCount];
        horizontalAccelerationsG[5] = CONFIG.collisionHorizontalAccelerationThresholdG + 1;
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);

        final List<OdometryStep> steps = addStraightSamples(builder, sampleCount, horizontalAccelerationsG);

        final double collisionStandardDeviation = STRAIGHT_STEP_STANDARD_DEVIATION_METERS * CONFIG.collisionStandardDeviationFactor;
        final int holdSamples = (int) Math.round(CONFIG.collisionHoldSeconds / 0.02);
        assertEquals(STRAIGHT_STEP_STANDARD_DEVIATION_METERS, steps.get(3).standardDeviations().x(), 1e-12);
        assertEquals(collisionStandardDeviation, steps.get(4).standardDeviations().x(), 1e-12);
        assertEquals(collisionStandardDeviation, steps.get(4 + holdSamples - 1).standardDeviations().x(), 1e-12);
        assertEquals(STRAIGHT_STEP_STANDARD_DEVIATION_METERS, steps.get(4 + holdSamples + 1).standardDeviations().x(), 1e-12);
        assertTrue(builder.wasCollisionDetected());
        assertTrue(!steps.get(3).isCollisionDetected() && steps.get(4).isCollisionDetected());
    }

    @Test
    void tiltCountsAsACollision() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        final double tiltedDegrees = CONFIG.collisionTiltThresholdDegrees + 1;

        final List<OdometryStep> steps = builder.addSamples(
                new SwerveModulePosition[][]{createStraightPositions(0), createStraightPositions(STRAIGHT_STEP_METERS)},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero}, new double[]{0, 0.02}, new double[]{0, 0}, new double[]{0, tiltedDegrees},
                NO_SIGNAL);

        assertEquals(STRAIGHT_STEP_STANDARD_DEVIATION_METERS * CONFIG.collisionStandardDeviationFactor,
                steps.get(0).standardDeviations().x(), 1e-12);
    }

    @Test
    void stepsContinueAcrossCalls() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        final SwerveModulePosition[][] firstSample = {createStraightPositions(0)};
        final SwerveModulePosition[][] secondSample = {createStraightPositions(STRAIGHT_STEP_METERS)};

        assertTrue(builder.addSamples(firstSample, new Rotation2d[]{Rotation2d.kZero}, new double[]{0}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL).isEmpty());
        final List<OdometryStep> steps = builder.addSamples(secondSample, new Rotation2d[]{Rotation2d.kZero}, new double[]{STEP_SECONDS},
                NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);
        assertEquals(1, steps.size());
        assertEquals(STRAIGHT_STEP_METERS, steps.get(0).motion().getX(), 1e-12);
    }

    /**
     * Robot code often keeps one array of module positions and updates it in place; the builder copies a sample, so the next step still
     * measures from where the wheels were.
     */
    @Test
    void theCallersPositionsMayBeUpdatedInPlace() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        final SwerveModulePosition[] reusedPositions = createStraightPositions(0);
        builder.addSamples(new SwerveModulePosition[][]{reusedPositions}, new Rotation2d[]{Rotation2d.kZero}, new double[]{0}, NO_SIGNAL, NO_SIGNAL,
                NO_SIGNAL);
        for (final SwerveModulePosition position : reusedPositions)
            position.distanceMeters = STRAIGHT_STEP_METERS;

        final List<OdometryStep> steps = builder.addSamples(new SwerveModulePosition[][]{reusedPositions}, new Rotation2d[]{Rotation2d.kZero},
                new double[]{STEP_SECONDS}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        assertEquals(1, steps.size());
        assertEquals(STRAIGHT_STEP_METERS, steps.get(0).motion().getX(), 1e-12);
    }

    /**
     * A sample without a time is skipped: kept as the previous one, it would hold back every later sample, none of which comes after it.
     */
    @Test
    void aSampleWithoutATimeIsSkipped() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        final SwerveModulePosition[][] positions = {createStraightPositions(0), createStraightPositions(0), createStraightPositions(STRAIGHT_STEP_METERS)};
        final Rotation2d[] gyroRotations = {Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero};

        final List<OdometryStep> steps = builder.addSamples(positions, gyroRotations, new double[]{Double.NaN, 0, STEP_SECONDS}, NO_SIGNAL,
                NO_SIGNAL, NO_SIGNAL);

        assertEquals(1, steps.size());
        assertEquals(1, builder.getDroppedSampleCount());
    }

    /**
     * A floor of zero would give a robot at rest a standard deviation of zero, which the localizer drops, so such a config is refused when
     * the builder is made, naming the value.
     */
    @Test
    void aConfigThatCannotBeUsedIsRefused() {
        final OdometryStepConfig zeroFloor = new OdometryStepConfig();
        zeroFloor.translationStandardDeviationFloorMetersPerSquareRootSecond = 0;
        final OdometryStepConfig negativeGain = new OdometryStepConfig();
        negativeGain.kinematicResidualSpeedGainSquareRootSeconds = -1;

        final IllegalArgumentException floorError = assertThrows(IllegalArgumentException.class,
                () -> new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, zeroFloor));
        assertTrue(floorError.getMessage().contains("translationStandardDeviationFloorMetersPerSquareRootSecond"), floorError.getMessage());
        assertThrows(IllegalArgumentException.class, () -> new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, negativeGain));
        final OdometryStepConfig noGrip = new OdometryStepConfig();
        noGrip.wheelGripMaximumAccelerationMetersPerSecondSquared = 0;
        assertThrows(IllegalArgumentException.class, () -> new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, noGrip));
    }

    @Test
    void droppedOutOfOrderAndNonFiniteSamplesDoNotCorruptCollisionHoldOrState() {
        final OdometryStepConfig config = new OdometryStepConfig();
        config.collisionHoldSeconds = 0.5;
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, config);

        // Collision at t=1.0 holds until 1.5; stale out-of-order sample at t=0.2 must not shorten hold; NaN wheel sample must be dropped cleanly.
        final List<OdometryStep> steps = builder.addSamples(
                new SwerveModulePosition[][]{
                        createStraightPositions(0),
                        createStraightPositions(0),
                        createStraightPositions(Double.NaN),
                        createStraightPositions(STRAIGHT_STEP_METERS)
                },
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero},
                new double[]{1.0, 0.2, 1.05, 1.1},
                NO_SIGNAL,
                NO_SIGNAL,
                new double[]{5.0, 5.0, 0.0, 0.0}
        );

        assertEquals(2, builder.getDroppedSampleCount());
        assertEquals(1, steps.size());
        assertTrue(steps.get(0).isCollisionDetected());
        assertEquals(STRAIGHT_STEP_METERS, steps.get(0).motion().getX(), 1e-12);
    }
}
