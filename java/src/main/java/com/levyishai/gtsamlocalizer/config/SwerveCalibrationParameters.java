package com.levyishai.gtsamlocalizer.config;

import java.util.Arrays;

/**
 * Optional per-module swerve and gyro calibration parameters applied by {@link com.levyishai.gtsamlocalizer.GTSAMOdometryStepBuilder}
 * before kinematic integration.
 * <p>
 * A single drivetrain-wide wheel radius factor cannot correct uneven tread wear between modules, a single misaligned steering encoder
 * zero, or a gyro scale error. Supplying calibrated per-module values here corrects those systematic biases before the step reaches the
 * localizer, with zero extra cost in the native solver.
 */
public final class SwerveCalibrationParameters {
    private final double[] wheelRadiusScales;
    private final double[] steerZeroOffsetsRadians;
    private final double gyroScale;

    /**
     * @param wheelRadiusScales       per-module drive distance multipliers (1.0 when nominal), each finite and above zero
     * @param steerZeroOffsetsRadians per-module steering angle zero offsets added to each raw angle, in radians, each finite
     * @param gyroScale               multiplier applied to the gyro's yaw change (1.0 when nominal), finite and above zero
     * @throws IllegalArgumentException if arrays differ in length, are empty, or contain invalid values
     */
    public SwerveCalibrationParameters(double[] wheelRadiusScales, double[] steerZeroOffsetsRadians, double gyroScale) {
        if (wheelRadiusScales == null || steerZeroOffsetsRadians == null)
            throw new IllegalArgumentException("SwerveCalibrationParameters arrays must not be null");
        if (wheelRadiusScales.length == 0 || wheelRadiusScales.length != steerZeroOffsetsRadians.length)
            throw new IllegalArgumentException("SwerveCalibrationParameters arrays must be non-empty and the same length");
        this.wheelRadiusScales = wheelRadiusScales.clone();
        this.steerZeroOffsetsRadians = steerZeroOffsetsRadians.clone();
        this.gyroScale = gyroScale;
        validate(this.wheelRadiusScales.length);
    }

    /**
     * @param moduleCount the number of swerve modules
     * @return nominal uncalibrated parameters (all scales 1.0, all steering offsets 0.0, gyro scale 1.0)
     */
    public static SwerveCalibrationParameters identity(int moduleCount) {
        if (moduleCount <= 0)
            throw new IllegalArgumentException("moduleCount must be above zero, not " + moduleCount);
        final double[] scales = new double[moduleCount];
        Arrays.fill(scales, 1.0);
        return new SwerveCalibrationParameters(scales, new double[moduleCount], 1.0);
    }

    /**
     * @return the number of swerve modules
     */
    public int moduleCount() {
        return wheelRadiusScales.length;
    }

    /**
     * @param moduleIndex the module index
     * @return the wheel radius multiplier applied to the module's drive distance
     */
    public double wheelRadiusScale(int moduleIndex) {
        return wheelRadiusScales[moduleIndex];
    }

    /**
     * @param moduleIndex the module index
     * @return the steering angle zero offset added to the module's raw angle, in radians
     */
    public double steerZeroOffsetRadians(int moduleIndex) {
        return steerZeroOffsetsRadians[moduleIndex];
    }

    /**
     * @return a defensive copy of all per-module wheel radius multipliers
     */
    public double[] wheelRadiusScales() {
        return wheelRadiusScales.clone();
    }

    /**
     * @return a defensive copy of all per-module steering zero offsets, in radians
     */
    public double[] steerZeroOffsetsRadians() {
        return steerZeroOffsetsRadians.clone();
    }

    /**
     * @return the multiplier applied to the gyro's yaw change
     */
    public double gyroScale() {
        return gyroScale;
    }

    /**
     * Checks that these parameters match the given module count and contain only valid finite numbers.
     *
     * @param expectedModuleCount the drivetrain's module count
     * @throws IllegalArgumentException if the count does not match or a value is invalid
     */
    public void validate(int expectedModuleCount) {
        if (wheelRadiusScales.length != expectedModuleCount)
            throw new IllegalArgumentException("SwerveCalibrationParameters expects " + expectedModuleCount + " modules, not " +
                    wheelRadiusScales.length);
        for (int i = 0; i < wheelRadiusScales.length; i++) {
            if (!Double.isFinite(wheelRadiusScales[i]) || !(wheelRadiusScales[i] > 0))
                throw new IllegalArgumentException("SwerveCalibrationParameters.wheelRadiusScales[" + i + "] must be above zero, not " +
                        wheelRadiusScales[i]);
            if (!Double.isFinite(steerZeroOffsetsRadians[i]))
                throw new IllegalArgumentException("SwerveCalibrationParameters.steerZeroOffsetsRadians[" + i + "] must be finite, not " +
                        steerZeroOffsetsRadians[i]);
        }
        if (!Double.isFinite(gyroScale) || !(gyroScale > 0))
            throw new IllegalArgumentException("SwerveCalibrationParameters.gyroScale must be above zero, not " + gyroScale);
    }
}
