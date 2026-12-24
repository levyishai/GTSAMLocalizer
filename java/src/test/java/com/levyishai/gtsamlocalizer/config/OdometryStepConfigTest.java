package com.levyishai.gtsamlocalizer.config;

import com.levyishai.gtsamlocalizer.TestFiles;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class OdometryStepConfigTest {
    /**
     * The noise formula matches the table the calibration tools' C++ formula is checked against too, so a fit from the tools means the same
     * in robot code.
     */
    @Test
    void noiseFormulaMatchesTheTableTheToolsShare() {
        final OdometryStepConfig config = new OdometryStepConfig();
        final List<String> lines = TestFiles.readSharedTable("odometry-noise-formula.csv");
        assertTrue(lines.size() > 2);
        for (String line : lines.subList(1, lines.size())) {
            final String[] values = line.split(",");
            final double durationSeconds = Double.parseDouble(values[0]), lengthMeters = Double.parseDouble(values[1]),
                    rotationRadians = Double.parseDouble(values[2]), kinematicResidualMeters = Double.parseDouble(values[3]),
                    yawMismatchRadians = Double.parseDouble(values[4]);
            final boolean isGyroJump = values[5].equals("1"), isCollision = values[6].equals("1");

            assertEquals(Double.parseDouble(values[7]), config.calculateTranslationStandardDeviationMeters(durationSeconds, lengthMeters,
                    kinematicResidualMeters, yawMismatchRadians, isCollision), 1e-15, line);
            assertEquals(Double.parseDouble(values[8]), config.calculateRotationStandardDeviationRadians(durationSeconds, rotationRadians,
                    isGyroJump, isCollision), 1e-15, line);
        }
    }
}
