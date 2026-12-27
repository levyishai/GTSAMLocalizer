package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.junit.jupiter.api.Test;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The step builder's golden table, which the native library's tests replay through its own step builder too: samples, the calls that
 * expect a gyro jump, and the steps they give, with the default config and with each option. A change to either builder that the other
 * does not get fails one of the two tests. The two take sines and cosines from different libraries, so the table is compared to
 * rounding, not to the last bit.
 */
class GTSAMOdometryStepBuilderTableTest {
    private static final double TOLERANCE = 1e-12;

    @Test
    void stepsMatchTheTableTheNativeTestsShare() throws ReflectiveOperationException {
        int scenarioCount = 0, stepCount = 0, gyroJumpCount = 0, collisionCount = 0;
        Scenario scenario = null;
        for (String line : TestFiles.readSharedTable("swerve-odometry-steps.csv")) {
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
                    collisionCount += fields[10].equals("1") ? 1 : 0;
                    gyroJumpCount += fields[11].equals("1") ? 1 : 0;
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

    /** One scenario of the table as it is replayed: its builder, the samples waiting for the next call, and the steps so far. */
    private static final class Scenario {
        private final String name;
        private final GTSAMOdometryStepBuilder builder;
        private final List<double[]> waitingSamples = new ArrayList<>();
        private final List<OdometryStep> steps = new ArrayList<>();
        private final int moduleCount;
        private int comparedStepCount = 0;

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
        }

        void assertNextStepIs(String[] fields) {
            addWaitingSamples();
            assertTrue(comparedStepCount < steps.size(), name + " is missing a step of the table");
            final double[] values = toTableValues(steps.get(comparedStepCount++));
            for (int i = 0; i < values.length; i++)
                assertEquals(Double.parseDouble(fields[i + 1]), values[i], TOLERANCE, name + ", the step starting at " + fields[1] + ", value " + i);
        }

        void assertEveryStepWasInTheTable() {
            addWaitingSamples();
            assertEquals(comparedStepCount, steps.size(), name + " built steps the table does not have");
        }

        /** The samples since the last line of another kind go to the builder in one call. */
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
