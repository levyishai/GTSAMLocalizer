package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import com.levyishai.gtsamlocalizer.jni.GTSAMLocalizerJNI;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.lang.reflect.Field;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.concurrent.TimeUnit;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The step builder builds its steps in the native library, and in Java when the native library cannot be used. The two give the same
 * steps: to the last bit while the midpoint steering angle is off, whatever the samples hold, and to rounding with it on, where each
 * takes a sine and a cosine from its own library ({@link GTSAMOdometryStepBuilderTableTest} replays both with it on).
 */
class GTSAMOdometryStepBuilderNativeTest {
    private static final double[] NO_SIGNAL = new double[0];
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
    void theNativeLibraryBuildsTheSteps() {
        assertEquals(java.util.Optional.empty(), new GTSAMOdometryStepBuilder(OFF_CENTER_LOCATIONS, new OdometryStepConfig()).getNativeLibraryProblem());
        assertTrue(new GTSAMOdometryStepBuilder(OFF_CENTER_LOCATIONS, new OdometryStepConfig(), false).getNativeLibraryProblem().isPresent());
    }

    @Test
    void nativeAndJavaStepsAreTheSameBitsWithTheDefaults() {
        assertNativeAndJavaStepsAreTheSameBits(OFF_CENTER_LOCATIONS, new OdometryStepConfig(), 1);
        assertNativeAndJavaStepsAreTheSameBits(THREE_MODULE_LOCATIONS, new OdometryStepConfig(), 2);
    }

    @Test
    void nativeAndJavaStepsAreTheSameBitsWithTheSlipRejection() {
        final OdometryStepConfig config = new OdometryStepConfig();
        config.moduleSlipRejectionSpeedMetersPerSecond = 0.5;
        assertNativeAndJavaStepsAreTheSameBits(OFF_CENTER_LOCATIONS, config, 3);
        assertNativeAndJavaStepsAreTheSameBits(THREE_MODULE_LOCATIONS, config, 4);
    }

    /**
     * The native builder reads the config on every call, as the Java builder reads it on every step.
     */
    @Test
    void aChangedConfigAppliesFromTheNextCall() {
        final OdometryStepConfig config = new OdometryStepConfig();
        final GTSAMOdometryStepBuilder nativeBuilder = new GTSAMOdometryStepBuilder(OFF_CENTER_LOCATIONS, config);
        final GTSAMOdometryStepBuilder javaBuilder = new GTSAMOdometryStepBuilder(OFF_CENTER_LOCATIONS, config, false);
        final VariedDrive drive = new VariedDrive(OFF_CENTER_LOCATIONS.length, 5);
        for (int call = 0; call < 60; call++) {
            if (call == 20) {
                config.moduleSlipRejectionSpeedMetersPerSecond = 0.3;
                config.unexpectedGyroJumpThresholdRadians = 0.1;
                config.collisionStandardDeviationFactor = 3;
                config.kinematicResidualGain = 2;
            }
            drive.createNextSamples();
            assertSameBits(drive.addTo(javaBuilder), drive.addTo(nativeBuilder), "call " + call);
        }
    }

    /**
     * The native library reads the config's values from an array, in the order the fields are declared in, which the list the native
     * tests check their own order against holds.
     */
    @Test
    void theConfigCrossesInTheOrderOfTheSharedList() throws ReflectiveOperationException {
        final List<String> fieldNames = TestFiles.readSharedTable("odometry-step-config-fields.csv");
        final OdometryStepConfig config = new OdometryStepConfig();
        for (int i = 0; i < fieldNames.size(); i++) {
            final Field field = OdometryStepConfig.class.getField(fieldNames.get(i));
            if (field.getType() == boolean.class)
                field.setBoolean(config, true);
            else
                field.setDouble(config, 100 + i);
        }

        final double[] values = NativeOdometryStepBuilder.writeConfigValues(config, new double[fieldNames.size()]);

        for (int i = 0; i < fieldNames.size(); i++) {
            final boolean isFlag = OdometryStepConfig.class.getField(fieldNames.get(i)).getType() == boolean.class;
            assertEquals(isFlag ? 1 : 100 + i, values[i], fieldNames.get(i));
        }
    }

    /**
     * Should the native builder ever fail in a call, the Java builder takes over: steps keep coming, and the counts go on.
     */
    @Test
    void aNativeBuilderThatFailsIsReplacedByTheJavaBuilder() throws ReflectiveOperationException {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(OFF_CENTER_LOCATIONS, new OdometryStepConfig());
        final VariedDrive drive = new VariedDrive(OFF_CENTER_LOCATIONS.length, 6);
        int droppedSampleCount = 0;
        for (int call = 0; call < 40; call++) {
            drive.createNextSamples();
            drive.addTo(builder);
            droppedSampleCount = builder.getDroppedSampleCount();
        }
        assertTrue(droppedSampleCount > 0);
        destroyNativeBuilder(builder);

        drive.createNextSamples();
        final int samplesInFailedCall = drive.timestampsSeconds.length;
        final List<OdometryStep> stepsOfFailedCall = drive.addTo(builder);
        drive.createNextSamples();
        final List<OdometryStep> laterSteps = drive.addTo(builder);

        assertTrue(builder.getNativeLibraryProblem().isPresent());
        assertTrue(stepsOfFailedCall.size() >= samplesInFailedCall - 3, "only the step into the call's first sample is missing");
        assertFalse(laterSteps.isEmpty());
        assertTrue(builder.getDroppedSampleCount() >= droppedSampleCount);
        builder.expectGyroJump(drive.timestampsSeconds[0]);
    }

    /**
     * A missing native library must not stop odometry. A JVM loads a native library once, so this runs in a JVM of its own, whose
     * library path holds no native library.
     */
    @Test
    void aMissingNativeLibraryLeavesTheStepsToTheJavaBuilder(@TempDir Path emptyFolder) throws IOException, InterruptedException {
        final Process process = new ProcessBuilder(Path.of(System.getProperty("java.home"), "bin", "java").toString(),
                "-Djava.library.path=" + emptyFolder, "-cp", System.getProperty("java.class.path"),
                GTSAMOdometryStepBuilderNativeTest.class.getName())
                .redirectErrorStream(true)
                .start();
        assertTrue(process.waitFor(60, TimeUnit.SECONDS));
        final String output = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);

        assertEquals(0, process.exitValue(), output);
        assertTrue(output.trim().matches("(?s)[1-9] steps, built in Java: The native library gtsamlocalizerjni could not be loaded.*"), output);
    }

    /**
     * Run in the other JVM: builds steps, and prints how many and why the native library did not build them.
     */
    public static void main(String[] arguments) {
        final GTSAMOdometryStepBuilder builder = new GTSAMOdometryStepBuilder(OFF_CENTER_LOCATIONS, new OdometryStepConfig());
        final VariedDrive drive = new VariedDrive(OFF_CENTER_LOCATIONS.length, 7);
        drive.createNextSamples();
        final int stepCount = builder.addSamples(drive.wheelPositions, drive.gyroRotations, drive.timestampsSeconds, NO_SIGNAL, NO_SIGNAL,
                NO_SIGNAL).size();
        System.out.print(stepCount + " steps, built in Java: " + builder.getNativeLibraryProblem().orElse("no, in the native library"));
    }

    private static void assertNativeAndJavaStepsAreTheSameBits(Translation2d[] moduleLocations, OdometryStepConfig config, long seed) {
        final GTSAMOdometryStepBuilder nativeBuilder = new GTSAMOdometryStepBuilder(moduleLocations, config);
        final GTSAMOdometryStepBuilder javaBuilder = new GTSAMOdometryStepBuilder(moduleLocations, config, false);
        assertFalse(nativeBuilder.getNativeLibraryProblem().isPresent());
        final VariedDrive drive = new VariedDrive(moduleLocations.length, seed);
        int stepCount = 0, gyroJumpCount = 0, collisionCount = 0, restingStepCount = 0;
        for (int call = 0; call < 400; call++) {
            drive.createNextSamples();
            if (drive.isGyroSetThisCall) {
                nativeBuilder.expectGyroJump(drive.timestampsSeconds[0]);
                javaBuilder.expectGyroJump(drive.timestampsSeconds[0]);
            }
            final List<OdometryStep> javaSteps = drive.addTo(javaBuilder), nativeSteps = drive.addTo(nativeBuilder);
            assertSameBits(javaSteps, nativeSteps, "call " + call);
            assertSameBits(javaBuilder.getLatestKinematicResidualMeters(), nativeBuilder.getLatestKinematicResidualMeters(), "the residual");
            assertSameBits(javaBuilder.getLatestYawMismatchRadians(), nativeBuilder.getLatestYawMismatchRadians(), "the mismatch");
            assertEquals(javaBuilder.wasCollisionDetected(), nativeBuilder.wasCollisionDetected());
            for (OdometryStep step : nativeSteps) {
                stepCount++;
                gyroJumpCount += step.isGyroJump() ? 1 : 0;
                collisionCount += step.isCollisionDetected() ? 1 : 0;
                restingStepCount += step.motion().getX() == 0 && step.motion().getY() == 0 ? 1 : 0;
            }
        }
        assertEquals(javaBuilder.getDroppedSampleCount(), nativeBuilder.getDroppedSampleCount());
        assertEquals(javaBuilder.getGyroJumpCount(), nativeBuilder.getGyroJumpCount());
        // The drive must have reached every branch for the comparison to mean anything.
        assertTrue(stepCount > 1500);
        assertTrue(nativeBuilder.getDroppedSampleCount() > 20);
        assertTrue(gyroJumpCount > 3);
        assertTrue(collisionCount > 10);
        assertTrue(restingStepCount > 20);
    }

    private static void assertSameBits(List<OdometryStep> expected, List<OdometryStep> actual, String message) {
        assertEquals(expected.size(), actual.size(), message);
        for (int i = 0; i < expected.size(); i++) {
            final double[] expectedValues = toValues(expected.get(i)), actualValues = toValues(actual.get(i));
            for (int value = 0; value < expectedValues.length; value++)
                assertSameBits(expectedValues[value], actualValues[value], message + ", step " + i + ", value " + value);
            assertEquals(expected.get(i).isCollisionDetected(), actual.get(i).isCollisionDetected(), message);
            assertEquals(expected.get(i).isGyroJump(), actual.get(i).isGyroJump(), message);
        }
    }

    private static void assertSameBits(double expected, double actual, String message) {
        assertEquals(Double.doubleToRawLongBits(expected), Double.doubleToRawLongBits(actual), message + ": " + expected + " and " + actual);
    }

    /**
     * @return every number a step holds: its times, its motion with the rotation as the quaternion it is held as, its standard deviations,
     * its signals and its raw readings
     */
    private static double[] toValues(OdometryStep step) {
        final List<Double> values = new ArrayList<>(List.of(
                step.startTimeSeconds(), step.endTimeSeconds(), step.motion().getX(), step.motion().getY(), step.motion().getZ(),
                step.motion().getRotation().getQuaternion().getW(), step.motion().getRotation().getQuaternion().getX(),
                step.motion().getRotation().getQuaternion().getY(), step.motion().getRotation().getQuaternion().getZ(),
                step.standardDeviations().x(), step.standardDeviations().y(), step.standardDeviations().z(),
                step.standardDeviations().roll(), step.standardDeviations().pitch(), step.standardDeviations().yaw(),
                step.wheelYawChangeRadians(), step.kinematicResidualMeters(), step.gyroYawChangeRadians()));
        for (SwerveModuleReading reading : step.moduleReadings()) {
            values.add(reading.driveDistanceChangeMeters());
            values.add(reading.startSteeringAngleRadians());
            values.add(reading.endSteeringAngleRadians());
        }
        return values.stream().mapToDouble(Double::doubleValue).toArray();
    }

    /**
     * Frees the native builder behind a step builder, so its next native call fails.
     */
    private static void destroyNativeBuilder(GTSAMOdometryStepBuilder builder) throws ReflectiveOperationException {
        final Field stepBuilderField = GTSAMOdometryStepBuilder.class.getDeclaredField("stepBuilder");
        stepBuilderField.setAccessible(true);
        final Object nativeBuilder = stepBuilderField.get(builder);
        final Field handleField = NativeOdometryStepBuilder.class.getDeclaredField("handle");
        handleField.setAccessible(true);
        GTSAMLocalizerJNI.destroySwerveStepBuilder(handleField.getLong(nativeBuilder));
    }

    /**
     * Samples of a drive that covers what robot code may hand the builder: rotations made from an angle, from a direction and by
     * turning another rotation, which hold different cosines for the same angle; a robot that stands still for a while; a module that
     * slips; a gyro that is set, with and without notice; collisions; signal arrays that are short or missing; and samples that must be
     * dropped. The same seed gives the same drive.
     */
    private static final class VariedDrive {
        private static final double SAMPLE_SECONDS = 0.004;
        private final Random random;
        private final double[] distancesMeters, steeringAnglesRadians;
        private double gyroYawRadians = 0, timeSeconds = 0;
        private int restingSampleCount = 0;
        SwerveModulePosition[][] wheelPositions;
        Rotation2d[] gyroRotations;
        double[] timestampsSeconds, pitchDegrees, rollDegrees, horizontalAccelerationsG;
        boolean isGyroSetThisCall = false;

        VariedDrive(int moduleCount, long seed) {
            random = new Random(seed);
            distancesMeters = new double[moduleCount];
            steeringAnglesRadians = new double[moduleCount];
        }

        void createNextSamples() {
            final int sampleCount = 3 + random.nextInt(4);
            isGyroSetThisCall = random.nextInt(60) == 0;
            wheelPositions = new SwerveModulePosition[sampleCount][];
            gyroRotations = new Rotation2d[sampleCount];
            timestampsSeconds = new double[sampleCount];
            pitchDegrees = random.nextInt(10) == 0 ? null : new double[random.nextInt(8) == 0 ? sampleCount - 1 : sampleCount];
            rollDegrees = new double[sampleCount];
            horizontalAccelerationsG = random.nextInt(10) == 0 ? NO_SIGNAL : new double[sampleCount];
            for (int i = 0; i < sampleCount; i++) {
                advance(i == 0 && isGyroSetThisCall);
                wheelPositions[i] = new SwerveModulePosition[distancesMeters.length];
                for (int module = 0; module < distancesMeters.length; module++)
                    wheelPositions[i][module] = new SwerveModulePosition(distancesMeters[module], createRotation(steeringAnglesRadians[module]));
                gyroRotations[i] = createRotation(gyroYawRadians);
                timestampsSeconds[i] = timeSeconds;
                if (pitchDegrees != null && i < pitchDegrees.length)
                    pitchDegrees[i] = random.nextInt(150) == 0 ? 8 : random.nextGaussian();
                rollDegrees[i] = random.nextInt(300) == 0 ? Double.NaN : random.nextGaussian();
                if (i < horizontalAccelerationsG.length)
                    horizontalAccelerationsG[i] = random.nextInt(150) == 0 ? 3 : 0.3 * random.nextGaussian();
                damageNowAndThen(i);
            }
        }

        List<OdometryStep> addTo(GTSAMOdometryStepBuilder builder) {
            return builder.addSamples(wheelPositions, gyroRotations, timestampsSeconds, pitchDegrees, rollDegrees, horizontalAccelerationsG);
        }

        private void advance(boolean isGyroSet) {
            timeSeconds += SAMPLE_SECONDS;
            if (restingSampleCount == 0 && random.nextInt(200) == 0)
                restingSampleCount = 30;
            if (isGyroSet)
                gyroYawRadians += 0.2;
            if (restingSampleCount > 0) {
                restingSampleCount--;
                return;
            }
            for (int module = 0; module < distancesMeters.length; module++) {
                final boolean isSlipping = random.nextInt(40) == 0;
                distancesMeters[module] += (random.nextInt(50) == 0 ? -1 : 1) * (0.012 + 0.002 * random.nextGaussian()) + (isSlipping ? 0.01 : 0);
                steeringAnglesRadians[module] += (random.nextInt(100) == 0 ? 2.5 : 0.05) * random.nextGaussian();
            }
            gyroYawRadians += 0.01 * random.nextGaussian();
            if (random.nextInt(400) == 0)
                gyroYawRadians += 2;
        }

        private Rotation2d createRotation(double radians) {
            return switch (random.nextInt(3)) {
                case 0 -> new Rotation2d(radians);
                case 1 -> new Rotation2d(3 * Math.cos(radians), 3 * Math.sin(radians));
                default -> new Rotation2d(radians - 0.7).rotateBy(new Rotation2d(0.7));
            };
        }

        private void damageNowAndThen(int sampleIndex) {
            switch (random.nextInt(150)) {
                case 0 -> timestampsSeconds[sampleIndex] = Double.NaN;
                case 1 -> timestampsSeconds[sampleIndex] = timeSeconds - 3 * SAMPLE_SECONDS;
                case 2 -> wheelPositions[sampleIndex][0] = new SwerveModulePosition(Double.NaN, Rotation2d.kZero);
                case 3 -> gyroRotations[sampleIndex] = null;
                case 4 -> wheelPositions[sampleIndex] = new SwerveModulePosition[distancesMeters.length - 1];
                case 5 -> wheelPositions[sampleIndex][distancesMeters.length - 1] = null;
                case 6 -> wheelPositions[sampleIndex] = null;
                case 7 -> timestampsSeconds[sampleIndex] = Double.POSITIVE_INFINITY;
                default -> {
                }
            }
        }
    }
}
