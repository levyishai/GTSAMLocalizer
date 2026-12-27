package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import com.levyishai.gtsamlocalizer.jni.NativeLibrary;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

import java.util.List;
import java.util.Optional;

/**
 * An optional helper that turns consecutive swerve odometry samples (module positions and gyro yaw) into odometry steps. Robot code may
 * build its {@link OdometryStep}s any other way.
 * <p>
 * Each step's uncertainty grows when the wheels are probably wrong, after the formula in {@link OdometryStepConfig}:
 * <ul>
 *     <li>the kinematic residual: what is left after fitting the chassis motion to the module displacements by least squares;</li>
 *     <li>the wheel versus gyro yaw mismatch: the yaw change the modules imply minus the gyro's, over the same step;</li>
 *     <li>a collision or airtime: the gyro's horizontal acceleration spikes, or its pitch or roll pass a bound. The uncertainty is then
 *     multiplied for the step and a short time after it.</li>
 * </ul>
 * Every step carries these signals too, so the offline tools can fit the formula's values and calibrate the wheel scale. It also carries
 * what the gyro and each module read over the step, for the offline tools that calibrate the modules, so any log a robot has can be
 * used for that; the localizer uses neither.
 * <p>
 * The step's rotation comes from the gyro, like WPILib's swerve odometry, except on a gyro jump: when the gyro is set (as a pose reset
 * usually does), the step across the jump takes its rotation from the wheels instead, with a larger uncertainty, so the jump never reaches
 * the localizer as motion. A jump is recognized by a large wheel versus gyro mismatch, or a smaller one shortly after
 * {@link #expectGyroJump}.
 * <p>
 * Two options, both off by default, change how a step's motion is made: a module's displacement along its steering angle halfway
 * through the step ({@link OdometryStepConfig#isMidpointSteeringAngleEnabled}), and less weight for a module that disagrees with the
 * others ({@link OdometryStepConfig#moduleSlipRejectionSpeedMetersPerSecond}).
 * <p>
 * The steps are built by the native library, with the builder the offline tools build a log's steps again with, in one native call per
 * call of {@link #addSamples}. When the native library cannot be used, the steps are built in Java instead, so odometry never stops,
 * and {@link #getNativeLibraryProblem} says why. The steps are the same either way: to the last bit with the midpoint steering angle
 * off, and to rounding with it on.
 * <p>
 * It is not thread-safe: call it from one thread (the odometry thread, say), or synchronize the calls.
 */
public class GTSAMOdometryStepBuilder {
    private final Translation2d[] moduleLocations;
    private final OdometryStepConfig config;
    private SwerveStepBuilder stepBuilder;
    private String nativeLibraryProblem;
    /** The counts of the native builder when the Java one took over from it, which the Java builder's counts continue from. */
    private int droppedSampleCountBefore = 0, gyroJumpCountBefore = 0;

    /**
     * @param moduleLocations the swerve modules' locations relative to the robot's center, in the order of the wheel positions
     * @param config          the noise formula and the thresholds, read on every step, so a change to it takes effect on the next step
     * @throws IllegalArgumentException if a value of the config cannot be used (see {@link OdometryStepConfig#validate})
     */
    public GTSAMOdometryStepBuilder(Translation2d[] moduleLocations, OdometryStepConfig config) {
        this(moduleLocations, config, true);
    }

    /**
     * @param shouldUseNativeLibrary false builds the steps in Java, as when the native library cannot be used
     */
    GTSAMOdometryStepBuilder(Translation2d[] moduleLocations, OdometryStepConfig config, boolean shouldUseNativeLibrary) {
        config.validate();
        this.moduleLocations = moduleLocations.clone();
        this.config = config;
        this.nativeLibraryProblem = shouldUseNativeLibrary ? NativeLibrary.load().orElse(null) : "The native library was not asked for";
        this.stepBuilder = nativeLibraryProblem == null ? createNativeStepBuilder() : new JavaOdometryStepBuilder(this.moduleLocations, config);
    }

    /**
     * Builds the steps between consecutive samples, including the step from the previous call's last sample. All arrays hold one value
     * per sample, in time order. A sample is skipped, so the next step spans it, when its time is not finite or does not move forward, when a
     * wheel position or the gyro rotation is missing or not finite, or when it does not hold one wheel position per module. The samples
     * are copied, so the caller may reuse its arrays and positions.
     *
     * @param wheelPositions           the module positions of each sample
     * @param gyroRotations            the gyro's yaw at each sample
     * @param timestampsSeconds        the time of each sample, on the robot clock
     * @param pitchDegrees             the gyro's pitch at each sample, or an empty array when unknown
     * @param rollDegrees              the gyro's roll at each sample, or an empty array when unknown
     * @param horizontalAccelerationsG the gyro's horizontal acceleration magnitude at each sample, in g, or an empty array when unknown
     * @return the steps, in time order
     */
    public List<OdometryStep> addSamples(SwerveModulePosition[][] wheelPositions, Rotation2d[] gyroRotations, double[] timestampsSeconds,
                                         double[] pitchDegrees, double[] rollDegrees, double[] horizontalAccelerationsG) {
        try {
            return stepBuilder.addSamples(wheelPositions, gyroRotations, timestampsSeconds, pitchDegrees, rollDegrees, horizontalAccelerationsG);
        } catch (IllegalStateException exception) {
            continueInJava(exception);
            return stepBuilder.addSamples(wheelPositions, gyroRotations, timestampsSeconds, pitchDegrees, rollDegrees, horizontalAccelerationsG);
        }
    }

    /**
     * Notes that the gyro is about to be set, as a pose reset usually does, so the first step with a wheel versus gyro mismatch past the
     * smaller threshold in the following moments is taken as the jump.
     *
     * @param timestampSeconds the time the gyro is set, on the robot clock; a time that is not finite is ignored
     */
    public void expectGyroJump(double timestampSeconds) {
        try {
            stepBuilder.expectGyroJump(timestampSeconds);
        } catch (IllegalStateException exception) {
            continueInJava(exception);
            stepBuilder.expectGyroJump(timestampSeconds);
        }
    }

    /**
     * @return the kinematic residual of the newest step, in meters
     */
    public double getLatestKinematicResidualMeters() {
        return stepBuilder.getLatestKinematicResidualMeters();
    }

    /**
     * @return the wheel versus gyro yaw mismatch of the newest step, in radians
     */
    public double getLatestYawMismatchRadians() {
        return stepBuilder.getLatestYawMismatchRadians();
    }

    /**
     * @return whether a collision was detected, or was still being held, during the last call's samples
     */
    public boolean wasCollisionDetected() {
        return stepBuilder.wasCollisionDetected();
    }

    /**
     * @return how many samples were skipped since this builder was created, for any of the reasons {@link #addSamples} lists
     */
    public int getDroppedSampleCount() {
        return droppedSampleCountBefore + stepBuilder.getDroppedSampleCount();
    }

    /**
     * @return how many steps were taken as gyro jumps since this builder was created
     */
    public int getGyroJumpCount() {
        return gyroJumpCountBefore + stepBuilder.getGyroJumpCount();
    }

    /**
     * @return nothing while the native library builds the steps, or why they are built in Java instead: the reason the native library
     * could not be loaded, or how its step builder failed. It is worth logging once after the builder is created, since a native library
     * that cannot be loaded keeps a localizer on the robot from starting too
     */
    public Optional<String> getNativeLibraryProblem() {
        return Optional.ofNullable(nativeLibraryProblem);
    }

    private SwerveStepBuilder createNativeStepBuilder() {
        try {
            return new NativeOdometryStepBuilder(moduleLocations, config);
        } catch (IllegalStateException | LinkageError exception) {
            nativeLibraryProblem = exception.toString();
            return new JavaOdometryStepBuilder(moduleLocations, config);
        }
    }

    /**
     * The native builder failed in a call, which should never happen. The Java builder takes over from here: it starts without a previous
     * sample, so the one step that would have ended at this call's first sample is missing, which the localizer bridges as it bridges any
     * short gap, and the counts go on from the native builder's.
     */
    private void continueInJava(IllegalStateException exception) {
        if (stepBuilder instanceof JavaOdometryStepBuilder)
            throw exception;
        nativeLibraryProblem = exception.toString();
        droppedSampleCountBefore = stepBuilder.getDroppedSampleCount();
        gyroJumpCountBefore = stepBuilder.getGyroJumpCount();
        stepBuilder = new JavaOdometryStepBuilder(moduleLocations, config);
    }
}
