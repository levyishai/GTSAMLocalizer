package com.levyishai.gtsamlocalizer.config;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

class SwerveCalibrationParametersTest {
    @Test
    void identityHasNominalValues() {
        final SwerveCalibrationParameters params = SwerveCalibrationParameters.identity(4);

        assertEquals(4, params.moduleCount());
        assertEquals(1.0, params.gyroScale(), 1e-12);
        for (int i = 0; i < 4; i++) {
            assertEquals(1.0, params.wheelRadiusScale(i), 1e-12);
            assertEquals(0.0, params.steerZeroOffsetRadians(i), 1e-12);
        }
    }

    @Test
    void defensiveCopiesProtectInternalArrays() {
        final double[] scales = {1.01, 0.99, 1.02, 0.98};
        final double[] offsets = {0.01, -0.01, 0.02, -0.02};
        final SwerveCalibrationParameters params = new SwerveCalibrationParameters(scales, offsets, 1.005);

        scales[0] = 999.0;
        offsets[0] = 999.0;
        assertEquals(1.01, params.wheelRadiusScale(0), 1e-12);
        assertEquals(0.01, params.steerZeroOffsetRadians(0), 1e-12);

        final double[] exportedScales = params.wheelRadiusScales();
        exportedScales[1] = -5.0;
        assertEquals(0.99, params.wheelRadiusScale(1), 1e-12);
    }

    @Test
    void invalidParametersAreRejected() {
        assertThrows(IllegalArgumentException.class, () -> SwerveCalibrationParameters.identity(0));
        assertThrows(IllegalArgumentException.class, () -> new SwerveCalibrationParameters(
                new double[]{1.0, 0.0}, new double[]{0.0, 0.0}, 1.0));
        assertThrows(IllegalArgumentException.class, () -> new SwerveCalibrationParameters(
                new double[]{1.0, 1.0}, new double[]{0.0, Double.NaN}, 1.0));
        assertThrows(IllegalArgumentException.class, () -> new SwerveCalibrationParameters(
                new double[]{1.0, 1.0}, new double[]{0.0, 0.0}, -1.0));
        assertThrows(IllegalArgumentException.class, () -> new SwerveCalibrationParameters(
                new double[]{1.0}, new double[]{0.0, 0.0}, 1.0));

        final SwerveCalibrationParameters threeModules = SwerveCalibrationParameters.identity(3);
        assertThrows(IllegalArgumentException.class, () -> threeModules.validate(4));
    }
}
