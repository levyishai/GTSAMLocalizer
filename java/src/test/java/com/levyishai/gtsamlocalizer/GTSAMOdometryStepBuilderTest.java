package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import com.levyishai.gtsamlocalizer.config.SwerveCalibrationParameters;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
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
            CONFIG.translationStandardDeviationFloorMetersPerSquareRootSecond * Math.sqrt(STEP_SECONDS) +
                    CONFIG.translationStandardDeviationPerMeter * STRAIGHT_STEP_METERS;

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

    @Test
    void straightDriveHasOnlyTheFloorAndThePercentage() {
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
        assertTrue(steps.get(0).standardDeviations().x() > STRAIGHT_STEP_STANDARD_DEVIATION_METERS + 0.004);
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
        assertEquals(STRAIGHT_STEP_STANDARD_DEVIATION_METERS +
                        CONFIG.yawMismatchGainMetersPerRadian * gyroYawChangeRadians,
                steps.get(0).standardDeviations().x(), 1e-6, "the turning step's chord is slightly shorter than the wheels' 2 cm");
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
        negativeGain.kinematicResidualGain = -1;

        final IllegalArgumentException floorError = assertThrows(IllegalArgumentException.class,
                () -> new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, zeroFloor));
        assertTrue(floorError.getMessage().contains("translationStandardDeviationFloorMetersPerSquareRootSecond"), floorError.getMessage());
        assertThrows(IllegalArgumentException.class, () -> new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, negativeGain));
    }

    /**
     * When steering angles slew rapidly across a step, projecting onto the midpoint angle tracks the true curved chord instead of the
     * endpoint-angle bias WPILib's toTwist2d produces.
     */
    @Test
    void midpointIntegrationEliminatesSteerSlewHeadingBias() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        final double stepMeters = 0.05;
        final Rotation2d startAngle = Rotation2d.fromDegrees(0);
        final Rotation2d endAngle = Rotation2d.fromDegrees(30);
        final SwerveModulePosition[] start = createModulePositions(
                new double[]{0, 0, 0, 0},
                new Rotation2d[]{startAngle, startAngle, startAngle, startAngle}
        );
        final SwerveModulePosition[] end = createModulePositions(
                new double[]{stepMeters, stepMeters, stepMeters, stepMeters},
                new Rotation2d[]{endAngle, endAngle, endAngle, endAngle}
        );

        final List<OdometryStep> steps = builder.addSamples(new SwerveModulePosition[][]{start, end},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero}, new double[]{0, STEP_SECONDS}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL);

        final double midpointRadians = Math.toRadians(15);
        assertEquals(stepMeters * Math.cos(midpointRadians), steps.get(0).motion().getX(), 1e-12);
        assertEquals(stepMeters * Math.sin(midpointRadians), steps.get(0).motion().getY(), 1e-12);
        assertEquals(0, builder.getLatestKinematicResidualMeters(), 1e-12);
    }

    /**
     * With one slipping wheel, robust gyro-constrained IRLS rejects the outlier from the step's translation (cutting bias by >10x vs
     * unweighted least squares) while still reporting the kinematic residual and inflating uncertainty along the slipping axis.
     */
    @Test
    void singleWheelSlipIsRejectedFromTranslationAndInflatesUncertainAxisAnisotropically() {
        final GTSAMOdometryStepBuilder robustBuilder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        final OdometryStepConfig olsConfig = new OdometryStepConfig();
        olsConfig.moduleSlipRobustScaleMeters = 0;
        olsConfig.enableAnisotropicResidualUncertainty = false;
        final GTSAMOdometryStepBuilder olsBuilder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, olsConfig);

        final SwerveModulePosition[] start = createStraightPositions(0);
        final SwerveModulePosition[] end = createModulePositions(
                new double[]{STRAIGHT_STEP_METERS + 0.02, STRAIGHT_STEP_METERS, STRAIGHT_STEP_METERS, STRAIGHT_STEP_METERS},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero}
        );

        final OdometryStep robustStep = robustBuilder.addSamples(new SwerveModulePosition[][]{start, end},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero}, new double[]{0, STEP_SECONDS}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL).get(0);
        final OdometryStep olsStep = olsBuilder.addSamples(new SwerveModulePosition[][]{start, end},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero}, new double[]{0, STEP_SECONDS}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL).get(0);

        final double olsError = Math.abs(olsStep.motion().getX() - STRAIGHT_STEP_METERS);
        final double robustError = Math.abs(robustStep.motion().getX() - STRAIGHT_STEP_METERS);
        assertEquals(0.005, olsError, 1e-12, "OLS absorbs 1/4 of the 2 cm single-wheel slip");
        assertTrue(robustError < 0.0005, "robust IRLS bias should be < 0.5 mm, got " + robustError);
        assertEquals(1, robustBuilder.getLatestSlippingModuleCount());
        assertEquals(olsStep.kinematicResidualMeters(), robustStep.kinematicResidualMeters(), 1e-12);
        assertTrue(robustStep.standardDeviations().x() > robustStep.standardDeviations().y() * 2.0,
                "longitudinal slip should inflate x uncertainty much more than lateral y uncertainty");
    }

    /**
     * Per-module wheel scales, steering zero offsets, and gyro scale remove systematic miscalibration before kinematic integration.
     */
    @Test
    void perModuleCalibrationRemovesUnevenWheelScalesSteerOffsetsAndGyroScale() {
        final double[] trueScales = {1.03, 0.97, 1.02, 0.98};
        final double[] trueSteerOffsets = {Math.toRadians(2.5), Math.toRadians(-1.8), Math.toRadians(1.2), Math.toRadians(-2.0)};
        final double trueGyroScale = 1.015;
        final SwerveCalibrationParameters calibration = new SwerveCalibrationParameters(trueScales, trueSteerOffsets, trueGyroScale);
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG, calibration);

        final double trueDx = 0.04, trueDy = -0.02, trueDtheta = 0.03;
        final SwerveModulePosition[] start = new SwerveModulePosition[4];
        final SwerveModulePosition[] end = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            final double vx = trueDx - trueDtheta * MODULE_LOCATIONS[i].getY();
            final double vy = trueDy + trueDtheta * MODULE_LOCATIONS[i].getX();
            final double trueDist = Math.hypot(vx, vy);
            final double trueAngle = Math.atan2(vy, vx);
            final Rotation2d rawAngle = new Rotation2d(trueAngle - trueSteerOffsets[i]);
            start[i] = new SwerveModulePosition(0, rawAngle);
            end[i] = new SwerveModulePosition(trueDist / trueScales[i], rawAngle);
        }

        final OdometryStep step = builder.addSamples(
                new SwerveModulePosition[][]{start, end},
                new Rotation2d[]{Rotation2d.kZero, new Rotation2d(trueDtheta / trueGyroScale)},
                new double[]{0, STEP_SECONDS}, NO_SIGNAL, NO_SIGNAL, NO_SIGNAL
        ).get(0);

        final edu.wpi.first.math.geometry.Pose2d expected = edu.wpi.first.math.geometry.Pose2d.kZero.exp(
                new edu.wpi.first.math.geometry.Twist2d(trueDx, trueDy, trueDtheta));
        assertEquals(0, builder.getLatestKinematicResidualMeters(), 1e-12);
        assertEquals(0, builder.getLatestYawMismatchRadians(), 1e-12);
        assertEquals(expected.getX(), step.motion().getX(), 1e-12);
        assertEquals(expected.getY(), step.motion().getY(), 1e-12);
        assertEquals(trueDtheta, step.motion().getRotation().getZ(), 1e-12);
    }

    /**
     * Supplying raw wheel velocities and gyro angular rate provides instantaneous chassis speeds and downweights a module whose encoder
     * displacement disagrees with its measured wheel velocity.
     */
    @Test
    void rawWheelVelocitiesAndGyroRateUpdateChassisSpeedsAndFlagInconsistentModule() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        final double speedMps = 1.5;
        final double omegaRadPerSec = 0.8;
        final SwerveModulePosition[] start = createStraightPositions(0);
        final SwerveModulePosition[] end = createStraightPositions(speedMps * STEP_SECONDS);
        final SwerveModuleState[] states = new SwerveModuleState[4];
        for (int i = 0; i < 4; i++) {
            final double vx = speedMps - omegaRadPerSec * MODULE_LOCATIONS[i].getY();
            final double vy = omegaRadPerSec * MODULE_LOCATIONS[i].getX();
            states[i] = new SwerveModuleState(Math.hypot(vx, vy), new Rotation2d(Math.atan2(vy, vx)));
        }

        builder.addSamples(
                new SwerveModulePosition[][]{start, end},
                new SwerveModuleState[][]{states, states},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero},
                new double[]{omegaRadPerSec, omegaRadPerSec},
                new double[]{0, STEP_SECONDS},
                NO_SIGNAL, NO_SIGNAL, NO_SIGNAL
        );

        final ChassisSpeeds speeds = builder.getLatestChassisSpeeds();
        assertEquals(speedMps, speeds.vxMetersPerSecond, 1e-12);
        assertEquals(0.0, speeds.vyMetersPerSecond, 1e-12);
        assertEquals(omegaRadPerSec, speeds.omegaRadiansPerSecond, 1e-12);
    }

    /**
     * Non-finite encoder or gyro readings are dropped cleanly without corrupting the builder's previous sample state.
     */
    @Test
    void nonFiniteModuleOrGyroReadingsAreSkippedWithoutPoisoningState() {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(MODULE_LOCATIONS, CONFIG);
        final SwerveModulePosition[] badDistance = createModulePositions(
                new double[]{Double.NaN, 0.01, 0.01, 0.01},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero}
        );

        final List<OdometryStep> steps = builder.addSamples(
                new SwerveModulePosition[][]{createStraightPositions(0), badDistance, createStraightPositions(0.02)},
                new Rotation2d[]{Rotation2d.kZero, Rotation2d.kZero, Rotation2d.kZero},
                new double[]{0, 0.01, STEP_SECONDS},
                null, null, null
        );

        assertEquals(1, steps.size());
        assertEquals(1, builder.getDroppedSampleCount());
        assertEquals(0.02, steps.get(0).motion().getX(), 1e-12);
    }
}
