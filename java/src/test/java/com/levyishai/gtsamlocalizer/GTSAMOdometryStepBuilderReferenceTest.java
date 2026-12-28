/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * With every option at its default, the step builder gives the steps it gave before it had options, to the last bit: the same motion,
 * standard deviations and quality signals as {@link ReferenceOdometryStepBuilder}, on drives with steering, slipping modules, gyro jumps,
 * collisions and samples that are dropped.
 */
class GTSAMOdometryStepBuilderReferenceTest {
    private static final int CALL_COUNT = 300, SAMPLES_PER_CALL = 5;
    private static final double SAMPLE_SECONDS = 0.004;
    private static final Translation2d[] CENTERED_LOCATIONS = {
            new Translation2d(0.3, 0.3),
            new Translation2d(0.3, -0.3),
            new Translation2d(-0.3, 0.3),
            new Translation2d(-0.3, -0.3)
    };
    private static final Translation2d[] OFF_CENTER_LOCATIONS = {
            new Translation2d(0.45, 0.28),
            new Translation2d(0.45, -0.31),
            new Translation2d(-0.12, 0.28),
            new Translation2d(-0.12, -0.31)
    };
    private static final Translation2d[] THREE_MODULE_LOCATIONS = {
            new Translation2d(0.35, 0),
            new Translation2d(-0.2, 0.3),
            new Translation2d(-0.2, -0.3)
    };

    @Test
    void defaultsGiveTheReferenceStepsOnACenteredLayout() {
        assertStepsMatchTheReference(CENTERED_LOCATIONS, 1);
    }

    @Test
    void defaultsGiveTheReferenceStepsOnAnOffCenterLayout() {
        assertStepsMatchTheReference(OFF_CENTER_LOCATIONS, 2);
    }

    @Test
    void defaultsGiveTheReferenceStepsWithThreeModules() {
        assertStepsMatchTheReference(THREE_MODULE_LOCATIONS, 3);
    }

    private static void assertStepsMatchTheReference(Translation2d[] moduleLocations, long seed) {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(moduleLocations, new OdometryStepConfig());
        final ReferenceOdometryStepBuilder reference = new ReferenceOdometryStepBuilder(moduleLocations, new OdometryStepConfig());
        final RandomDrive drive = new RandomDrive(moduleLocations.length, seed);
        int stepCount = 0, gyroJumpCount = 0, collisionCount = 0, slippingStepCount = 0;

        for (int call = 0; call < CALL_COUNT; call++) {
            drive.createNextSamples();
            if (drive.isGyroSetThisCall) {
                builder.expectGyroJump(drive.timestampsSeconds[0]);
                reference.expectGyroJump(drive.timestampsSeconds[0]);
            }
            final List<OdometryStep> steps = builder.addSamples(drive.wheelPositions, drive.gyroRotations, drive.timestampsSeconds,
                    drive.pitchDegrees, drive.rollDegrees, drive.horizontalAccelerationsG);
            final List<OdometryStep> referenceSteps = reference.addSamples(drive.wheelPositions, drive.gyroRotations, drive.timestampsSeconds,
                    drive.pitchDegrees, drive.rollDegrees, drive.horizontalAccelerationsG);

            assertEquals(referenceSteps.size(), steps.size());
            for (int i = 0; i < steps.size(); i++) {
                assertSameBits(referenceSteps.get(i), steps.get(i));
                stepCount++;
                gyroJumpCount += steps.get(i).isGyroJump() ? 1 : 0;
                collisionCount += steps.get(i).isCollisionDetected() ? 1 : 0;
                slippingStepCount += steps.get(i).kinematicResidualMeters() > 1e-3 ? 1 : 0;
            }
            assertSameBits(reference.getLatestKinematicResidualMeters(), builder.getLatestKinematicResidualMeters());
            assertSameBits(reference.getLatestYawMismatchRadians(), builder.getLatestYawMismatchRadians());
            assertEquals(reference.wasCollisionDetected(), builder.wasCollisionDetected());
        }

        assertEquals(reference.getDroppedSampleCount(), builder.getDroppedSampleCount());
        assertEquals(reference.getGyroJumpCount(), builder.getGyroJumpCount());
        // The drive must have reached every branch for the comparison to mean anything.
        assertTrue(stepCount > CALL_COUNT * SAMPLES_PER_CALL * 0.9);
        assertTrue(builder.getDroppedSampleCount() > 10);
        assertTrue(gyroJumpCount > 3);
        assertTrue(collisionCount > 10);
        assertTrue(slippingStepCount > 10);
    }

    private static void assertSameBits(OdometryStep expected, OdometryStep actual) {
        assertSameBits(expected.startTimeSeconds(), actual.startTimeSeconds());
        assertSameBits(expected.endTimeSeconds(), actual.endTimeSeconds());
        assertSameBits(expected.motion().getX(), actual.motion().getX());
        assertSameBits(expected.motion().getY(), actual.motion().getY());
        assertSameBits(expected.motion().getZ(), actual.motion().getZ());
        assertSameBits(expected.motion().getRotation().getQuaternion().getW(), actual.motion().getRotation().getQuaternion().getW());
        assertSameBits(expected.motion().getRotation().getQuaternion().getX(), actual.motion().getRotation().getQuaternion().getX());
        assertSameBits(expected.motion().getRotation().getQuaternion().getY(), actual.motion().getRotation().getQuaternion().getY());
        assertSameBits(expected.motion().getRotation().getQuaternion().getZ(), actual.motion().getRotation().getQuaternion().getZ());
        assertSameBits(expected.standardDeviations().x(), actual.standardDeviations().x());
        assertSameBits(expected.standardDeviations().y(), actual.standardDeviations().y());
        assertSameBits(expected.standardDeviations().z(), actual.standardDeviations().z());
        assertSameBits(expected.standardDeviations().roll(), actual.standardDeviations().roll());
        assertSameBits(expected.standardDeviations().pitch(), actual.standardDeviations().pitch());
        assertSameBits(expected.standardDeviations().yaw(), actual.standardDeviations().yaw());
        assertSameBits(expected.wheelYawChangeRadians(), actual.wheelYawChangeRadians());
        assertSameBits(expected.kinematicResidualMeters(), actual.kinematicResidualMeters());
        assertEquals(expected.isCollisionDetected(), actual.isCollisionDetected());
        assertEquals(expected.isGyroJump(), actual.isGyroJump());
    }

    private static void assertSameBits(double expected, double actual) {
        assertEquals(Double.doubleToRawLongBits(expected), Double.doubleToRawLongBits(actual));
    }

    /**
     * Samples of a drive that steers and turns all the time, with a module that slips now and then, a gyro that is set now and then, with
     * and without notice, collisions, and samples that must be dropped. The same seed gives the same drive.
     */
    private static final class RandomDrive {
        private final Random random;
        private final double[] distancesMeters, steeringAnglesRadians;
        private double gyroYawRadians = 0, timeSeconds = 0;
        final SwerveModulePosition[][] wheelPositions = new SwerveModulePosition[SAMPLES_PER_CALL][];
        final Rotation2d[] gyroRotations = new Rotation2d[SAMPLES_PER_CALL];
        final double[] timestampsSeconds = new double[SAMPLES_PER_CALL];
        final double[] pitchDegrees = new double[SAMPLES_PER_CALL];
        final double[] rollDegrees = new double[SAMPLES_PER_CALL];
        final double[] horizontalAccelerationsG = new double[SAMPLES_PER_CALL];
        boolean isGyroSetThisCall = false;

        RandomDrive(int moduleCount, long seed) {
            random = new Random(seed);
            distancesMeters = new double[moduleCount];
            steeringAnglesRadians = new double[moduleCount];
        }

        void createNextSamples() {
            isGyroSetThisCall = random.nextInt(60) == 0;
            for (int i = 0; i < SAMPLES_PER_CALL; i++) {
                advance(i == 0 && isGyroSetThisCall);
                wheelPositions[i] = createWheelPositions();
                gyroRotations[i] = new Rotation2d(gyroYawRadians);
                timestampsSeconds[i] = timeSeconds;
                pitchDegrees[i] = random.nextInt(150) == 0 ? 8 : random.nextGaussian();
                rollDegrees[i] = random.nextGaussian();
                horizontalAccelerationsG[i] = random.nextInt(150) == 0 ? 3 : 0.3 * random.nextGaussian();
                damageNowAndThen(i);
            }
        }

        private void advance(boolean isGyroSet) {
            timeSeconds += SAMPLE_SECONDS;
            for (int module = 0; module < distancesMeters.length; module++) {
                final boolean isSlipping = random.nextInt(40) == 0;
                distancesMeters[module] += 0.012 + 0.002 * random.nextGaussian() + (isSlipping ? 0.01 : 0);
                steeringAnglesRadians[module] += 0.05 * random.nextGaussian();
            }
            gyroYawRadians += 0.01 * random.nextGaussian();
            if (isGyroSet)
                gyroYawRadians += 0.2;
            else if (random.nextInt(400) == 0)
                gyroYawRadians += 2;
        }

        private SwerveModulePosition[] createWheelPositions() {
            final SwerveModulePosition[] positions = new SwerveModulePosition[distancesMeters.length];
            for (int module = 0; module < positions.length; module++)
                positions[module] = new SwerveModulePosition(distancesMeters[module], new Rotation2d(steeringAnglesRadians[module]));
            return positions;
        }

        private void damageNowAndThen(int sampleIndex) {
            switch (random.nextInt(120)) {
                case 0 -> timestampsSeconds[sampleIndex] = Double.NaN;
                case 1 -> timestampsSeconds[sampleIndex] = timeSeconds - 3 * SAMPLE_SECONDS;
                case 2 -> wheelPositions[sampleIndex][0] = new SwerveModulePosition(Double.NaN, Rotation2d.kZero);
                case 3 -> gyroRotations[sampleIndex] = null;
                default -> {
                }
            }
        }
    }
}
