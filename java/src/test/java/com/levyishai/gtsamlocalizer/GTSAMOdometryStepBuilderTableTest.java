package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.lang.reflect.Field;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The step builder's golden table, which the native library's tests replay too: samples, the calls that expect a gyro jump, and the
 * steps they give, with the default config and with each option. Here it is replayed through the step builder as robot code gets it,
 * which builds its steps in the native library, and through the Java builder that stands in when the native library cannot be used.
 * The table's steps were written with one platform's sines and cosines, so they are compared to rounding, not to the last bit.
 * <p>
 * When the step builder is changed on purpose, run this test once with the environment variable GTSAMLOCALIZER_WRITE_STEP_TABLE set:
 * it then writes the table's steps again from the Java builder instead of checking them, and the native tests must follow.
 */
class GTSAMOdometryStepBuilderTableTest {
    private static final double TOLERANCE = 1e-12;
    private static final String TABLE_NAME = "swerve-odometry-steps.csv";
    private static final String WRITE_TABLE_VARIABLE = "GTSAMLOCALIZER_WRITE_STEP_TABLE";
    /** Where a step line's two flags are among its values, which are written as 1 or 0. */
    private static final int COLLISION_VALUE = 9, GYRO_JUMP_VALUE = 10;

    @Test
    void stepsMatchTheTableTheNativeTestsShare() throws ReflectiveOperationException, IOException {
        if (System.getenv(WRITE_TABLE_VARIABLE) != null) {
            writeStepsAgain(Path.of(System.getProperty("gtsamlocalizer.coreTestDataDirectory"), TABLE_NAME));
            return;
        }
        int scenarioCount = 0, stepCount = 0, gyroJumpCount = 0, collisionCount = 0;
        Scenario scenario = null;
        for (String line : TestFiles.readSharedTable(TABLE_NAME)) {
            final String[] fields = line.split(",", -1);
            switch (fields[0]) {
                case "scenario" -> {
                    if (scenario != null)
                        scenario.assertEveryStepWasInTheTable();
                    scenario = new Scenario(fields);
                    scenarioCount++;
                }
                case "sample" -> scenario.addSample(fields);
                case "expectGyroJump" -> scenario.expectGyroJump(Double.parseDouble(fields[1]));
                case "step" -> {
                    scenario.assertNextStepIs(fields);
                    stepCount++;
                    collisionCount += fields[COLLISION_VALUE + 1].equals("1") ? 1 : 0;
                    gyroJumpCount += fields[GYRO_JUMP_VALUE + 1].equals("1") ? 1 : 0;
                }
                default -> throw new IllegalStateException("The table has an unknown line: " + line);
            }
        }
        scenario.assertEveryStepWasInTheTable();
        assertTrue(scenarioCount >= 6);
        assertTrue(stepCount > 300);
        assertTrue(gyroJumpCount > 5);
        assertTrue(collisionCount > 10);
    }

    /**
     * Keeps the table's comments, scenarios, samples and expected gyro jumps, and writes the Java builder's steps after each call's
     * samples in place of the steps the table had.
     */
    private static void writeStepsAgain(Path tablePath) throws ReflectiveOperationException, IOException {
        final List<String> writtenLines = new ArrayList<>();
        Scenario scenario = null;
        for (String line : Files.readAllLines(tablePath)) {
            final String[] fields = line.split(",", -1);
            // Any line but a sample ends a call, a step of the table too: the call's new steps go where the table's were.
            if (scenario != null && !fields[0].equals("sample"))
                writtenLines.addAll(scenario.takeJavaStepLines());
            if (fields[0].equals("step"))
                continue;
            switch (fields[0]) {
                case "scenario" -> scenario = new Scenario(fields);
                case "sample" -> scenario.addSample(fields);
                case "expectGyroJump" -> scenario.expectGyroJump(Double.parseDouble(fields[1]));
                default -> {
                }
            }
            writtenLines.add(line);
        }
        if (scenario != null)
            writtenLines.addAll(scenario.takeJavaStepLines());
        Files.write(tablePath, writtenLines);
    }

    /** One scenario of the table as it is replayed: its builders, the samples waiting for the next call, and the steps so far. */
    private static final class Scenario {
        private final String name;
        private final GTSAMOdometryStepBuilder builder, javaBuilder;
        private final List<double[]> waitingSamples = new ArrayList<>();
        private final List<OdometryStep> steps = new ArrayList<>(), javaSteps = new ArrayList<>();
        private final int moduleCount;
        private int comparedStepCount = 0, writtenStepCount = 0;

        /** A scenario line is "scenario,name,field=value;...,x:y;x:y;...": the config's changed fields and the module locations. */
        Scenario(String[] fields) throws ReflectiveOperationException {
            name = fields[1];
            final OdometryStepConfig config = new OdometryStepConfig();
            for (String assignment : fields[2].isEmpty() ? new String[0] : fields[2].split(";")) {
                final String[] nameAndValue = assignment.split("=");
                final Field field = OdometryStepConfig.class.getField(nameAndValue[0]);
                if (field.getType() == boolean.class)
                    field.setBoolean(config, Boolean.parseBoolean(nameAndValue[1]));
                else
                    field.setDouble(config, Double.parseDouble(nameAndValue[1]));
            }
            final String[] locations = fields[3].split(";");
            final Translation2d[] moduleLocations = new Translation2d[locations.length];
            for (int i = 0; i < locations.length; i++) {
                final String[] coordinates = locations[i].split(":");
                moduleLocations[i] = new Translation2d(Double.parseDouble(coordinates[0]), Double.parseDouble(coordinates[1]));
            }
            moduleCount = moduleLocations.length;
            builder = new GTSAMOdometryStepBuilder(moduleLocations, config);
            javaBuilder = new GTSAMOdometryStepBuilder(moduleLocations, config, false);
            assertTrue(builder.getNativeLibraryProblem().isEmpty(), "the native library builds the steps");
        }

        /** A sample line is "sample,time,gyro yaw,pitch,roll,acceleration,distance,angle,...", a distance and an angle per module. */
        void addSample(String[] fields) {
            final double[] values = new double[fields.length - 1];
            for (int i = 0; i < values.length; i++)
                values[i] = Double.parseDouble(fields[i + 1]);
            waitingSamples.add(values);
        }

        void expectGyroJump(double timestampSeconds) {
            addWaitingSamples();
            builder.expectGyroJump(timestampSeconds);
            javaBuilder.expectGyroJump(timestampSeconds);
        }

        void assertNextStepIs(String[] fields) {
            addWaitingSamples();
            assertTrue(comparedStepCount < steps.size(), name + " is missing a step of the table");
            final double[] values = toTableValues(steps.get(comparedStepCount)), javaValues = toTableValues(javaSteps.get(comparedStepCount));
            comparedStepCount++;
            for (int i = 0; i < values.length; i++) {
                final String message = name + ", the step starting at " + fields[1] + ", value " + i;
                assertEquals(Double.parseDouble(fields[i + 1]), values[i], TOLERANCE, message);
                assertEquals(Double.parseDouble(fields[i + 1]), javaValues[i], TOLERANCE, message + ", built in Java");
            }
        }

        void assertEveryStepWasInTheTable() {
            addWaitingSamples();
            assertEquals(comparedStepCount, steps.size(), name + " built steps the table does not have");
            assertEquals(comparedStepCount, javaSteps.size(), name + " built steps in Java that the table does not have");
        }

        /** @return the lines of the Java builder's steps since the last call of this, with the waiting samples added first */
        List<String> takeJavaStepLines() {
            addWaitingSamples();
            final List<String> lines = new ArrayList<>();
            for (; writtenStepCount < javaSteps.size(); writtenStepCount++) {
                final double[] values = toTableValues(javaSteps.get(writtenStepCount));
                final StringBuilder line = new StringBuilder("step");
                for (int i = 0; i < values.length; i++)
                    line.append(',').append(i == COLLISION_VALUE || i == GYRO_JUMP_VALUE ? Integer.toString((int) values[i]) : Double.toString(values[i]));
                lines.add(line.toString());
            }
            return lines;
        }

        /** The samples since the last line of another kind go to each builder in one call. */
        private void addWaitingSamples() {
            if (waitingSamples.isEmpty())
                return;
            final int sampleCount = waitingSamples.size();
            final SwerveModulePosition[][] wheelPositions = new SwerveModulePosition[sampleCount][moduleCount];
            final Rotation2d[] gyroRotations = new Rotation2d[sampleCount];
            final double[] timestampsSeconds = new double[sampleCount], pitchDegrees = new double[sampleCount],
                    rollDegrees = new double[sampleCount], horizontalAccelerationsG = new double[sampleCount];
            for (int i = 0; i < sampleCount; i++) {
                final double[] sample = waitingSamples.get(i);
                timestampsSeconds[i] = sample[0];
                gyroRotations[i] = new Rotation2d(sample[1]);
                pitchDegrees[i] = sample[2];
                rollDegrees[i] = sample[3];
                horizontalAccelerationsG[i] = sample[4];
                for (int module = 0; module < moduleCount; module++)
                    wheelPositions[i][module] = new SwerveModulePosition(sample[5 + 2 * module], new Rotation2d(sample[6 + 2 * module]));
            }
            waitingSamples.clear();
            steps.addAll(builder.addSamples(wheelPositions, gyroRotations, timestampsSeconds, pitchDegrees, rollDegrees, horizontalAccelerationsG));
            javaSteps.addAll(javaBuilder.addSamples(wheelPositions, gyroRotations, timestampsSeconds, pitchDegrees, rollDegrees,
                    horizontalAccelerationsG));
        }

        /** @return a step's values in the order of the table's step lines */
        private static double[] toTableValues(OdometryStep step) {
            return new double[]{step.startTimeSeconds(), step.endTimeSeconds(), step.motion().getX(), step.motion().getY(),
                    step.motion().getRotation().getZ(), step.standardDeviations().x(), step.standardDeviations().yaw(),
                    step.wheelYawChangeRadians(), step.kinematicResidualMeters(), step.isCollisionDetected() ? 1 : 0, step.isGyroJump() ? 1 : 0,
                    step.gyroYawChangeRadians()};
        }
    }
}
