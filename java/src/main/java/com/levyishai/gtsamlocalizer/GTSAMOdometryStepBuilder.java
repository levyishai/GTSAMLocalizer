package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

import java.util.ArrayList;
import java.util.List;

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
 * used for that; the localizer uses neither. The gyro's roll and pitch, when they are given, tilt the cameras with
 * {@link com.levyishai.gtsamlocalizer.config.GyroTiltConfig#isEnabled}. {@link OdometryStepConfig#shouldRecordModuleReadings} leaves the modules' readings out.
 * <p>
 * The step's rotation comes from the gyro, like WPILib's swerve odometry, except on a gyro jump: when the gyro is set (as a pose reset
 * usually does), the step across the jump takes its rotation from the wheels instead, with a larger uncertainty, so the jump never reaches
 * the localizer as motion. A jump is recognized by a large wheel versus gyro mismatch, or a smaller one shortly after
 * {@link #expectGyroJump}.
 * <p>
 * Three options change how a step's motion is made, all on by default: a module's displacement along its steering angle halfway through the
 * step ({@link OdometryStepConfig#isMidpointSteeringAngleEnabled}), less weight for a module that disagrees with the others
 * ({@link OdometryStepConfig#moduleSlipRejectionSpeedMetersPerSecond}), and the lag and the limit of the tires' grip between the wheels'
 * motion and the robot's ({@link OdometryStepConfig#wheelGripLagSeconds}).
 * <p>
 * It is not thread-safe: call it from one thread (the odometry thread, say), or synchronize the calls.
 */
public class GTSAMOdometryStepBuilder {
    private final OdometryStepConfig config;
    private final SwerveStepKinematics kinematics;
    private final WheelGripModel wheelGripModel = new WheelGripModel();
    private SwerveModulePosition[] previousWheelPositions = null;
    private Rotation2d previousGyroRotation = null;
    private double previousTimestampSeconds = 0;
    private double collisionEndTimestampSeconds = Double.NEGATIVE_INFINITY;
    private double expectedGyroJumpEndTimestampSeconds = Double.NEGATIVE_INFINITY;
    private double latestKinematicResidualMeters = 0, latestYawMismatchRadians = 0;
    private boolean wasCollisionDetected = false;
    private int droppedSampleCount = 0, gyroJumpCount = 0;

    /**
     * A builder that uses {@link OdometryStepConfig}'s defaults, its noise formula included, which suit most swerve drives.
     *
     * @param moduleLocations the swerve modules' locations relative to the robot's center, in the order of the wheel positions
     */
    public GTSAMOdometryStepBuilder(Translation2d[] moduleLocations) {
        this(moduleLocations, new OdometryStepConfig());
    }

    /**
     * @param moduleLocations the swerve modules' locations relative to the robot's center, in the order of the wheel positions
     * @param config          the noise formula and the thresholds, read on every step, so a change to it takes effect on the next step
     * @throws IllegalArgumentException if a value of the config cannot be used (see {@link OdometryStepConfig#validate})
     */
    public GTSAMOdometryStepBuilder(Translation2d[] moduleLocations, OdometryStepConfig config) {
        config.validate();
        this.kinematics = new SwerveStepKinematics(moduleLocations);
        this.config = config;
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
     * @param pitchDegrees             the robot's pitch at each sample, from its gyro, positive when its nose points down, or an empty array
     *                                 when unknown
     * @param rollDegrees              the robot's roll at each sample, from its gyro, positive when it leans to its right, or an empty array
     *                                 when unknown
     * @param horizontalAccelerationsG the gyro's horizontal acceleration magnitude at each sample, in g, or an empty array when unknown
     * @return the steps, in time order
     */
    public List<OdometryStep> addSamples(SwerveModulePosition[][] wheelPositions, Rotation2d[] gyroRotations, double[] timestampsSeconds,
                                         double[] pitchDegrees, double[] rollDegrees, double[] horizontalAccelerationsG) {
        final List<OdometryStep> steps = new ArrayList<>();
        final int sampleCount = Math.min(wheelPositions.length, Math.min(gyroRotations.length, timestampsSeconds.length));
        wasCollisionDetected = false;
        for (int i = 0; i < sampleCount; i++) {
            if (shouldDropSample(wheelPositions[i], gyroRotations[i], timestampsSeconds[i])) {
                droppedSampleCount++;
                continue;
            }
            if (isCollision(i, pitchDegrees, rollDegrees, horizontalAccelerationsG))
                collisionEndTimestampSeconds = Math.max(collisionEndTimestampSeconds, timestampsSeconds[i] + config.collisionHoldSeconds);
            if (previousWheelPositions != null)
                steps.add(createStep(wheelPositions[i], gyroRotations[i], timestampsSeconds[i], getRadians(rollDegrees, i),
                        getRadians(pitchDegrees, i)));
            previousWheelPositions = copy(wheelPositions[i]);
            previousGyroRotation = gyroRotations[i];
            previousTimestampSeconds = timestampsSeconds[i];
        }
        return steps;
    }

    /**
     * Notes that the gyro is about to be set, as a pose reset usually does, so in the following moments a step with a wheel versus gyro
     * mismatch past the smaller threshold is taken as the jump: its rotation comes from the wheels.
     *
     * @param timestampSeconds the time the gyro is set, on the robot clock; a time that is not finite is ignored
     */
    public void expectGyroJump(double timestampSeconds) {
        if (!Double.isFinite(timestampSeconds))
            return;
        expectedGyroJumpEndTimestampSeconds = timestampSeconds + config.expectedGyroJumpWindowSeconds;
    }

    /**
     * @return the kinematic residual of the newest step, in meters
     */
    public double getLatestKinematicResidualMeters() {
        return latestKinematicResidualMeters;
    }

    /**
     * @return the wheel versus gyro yaw mismatch of the newest step, in radians
     */
    public double getLatestYawMismatchRadians() {
        return latestYawMismatchRadians;
    }

    /**
     * @return whether a collision was detected, or was still being held, during the last call's samples
     */
    public boolean wasCollisionDetected() {
        return wasCollisionDetected;
    }

    /**
     * @return how many samples were skipped since this builder was created, for any of the reasons {@link #addSamples} lists
     */
    public int getDroppedSampleCount() {
        return droppedSampleCount;
    }

    /**
     * @return how many steps were taken as gyro jumps since this builder was created
     */
    public int getGyroJumpCount() {
        return gyroJumpCount;
    }

    /**
     * A sample without a usable time or value would hold every later one back, as no step could be built from it, and a sample whose time
     * does not move forward cannot end a step. Either is dropped before it changes the collision hold or the previous sample.
     */
    private boolean shouldDropSample(SwerveModulePosition[] wheelPositions, Rotation2d gyroRotation, double timestampSeconds) {
        if (!Double.isFinite(timestampSeconds) || !isValidSample(wheelPositions, gyroRotation))
            return true;
        return previousWheelPositions != null && !(timestampSeconds > previousTimestampSeconds);
    }

    private boolean isValidSample(SwerveModulePosition[] wheelPositions, Rotation2d gyroRotation) {
        if (wheelPositions == null || wheelPositions.length != kinematics.getModuleCount() || gyroRotation == null)
            return false;
        if (!Double.isFinite(gyroRotation.getCos()) || !Double.isFinite(gyroRotation.getSin()))
            return false;
        for (SwerveModulePosition position : wheelPositions) {
            if (position == null || position.angle == null || !Double.isFinite(position.distanceMeters) ||
                    !Double.isFinite(position.angle.getCos()) || !Double.isFinite(position.angle.getSin()))
                return false;
        }
        return true;
    }

    private OdometryStep createStep(SwerveModulePosition[] wheelPositions, Rotation2d gyroRotation, double timestampSeconds,
                                    double gyroRollRadians, double gyroPitchRadians) {
        final SwerveModulePosition[] moduleDisplacements = calculateModuleDisplacements(wheelPositions);
        final Twist2d wheelTwist = kinematics.fitChassisTwist(moduleDisplacements);
        final double gyroYawChangeRadians = MathUtil.angleModulus(gyroRotation.minus(previousGyroRotation).getRadians());
        final double yawMismatchRadians = Math.abs(MathUtil.angleModulus(wheelTwist.dtheta - gyroYawChangeRadians));
        latestKinematicResidualMeters = kinematics.calculateKinematicResidualMeters(wheelTwist, moduleDisplacements);
        latestYawMismatchRadians = yawMismatchRadians;
        final boolean isGyroJump = isGyroJump(yawMismatchRadians, timestampSeconds);
        if (isGyroJump)
            gyroJumpCount++;

        final double durationSeconds = timestampSeconds - previousTimestampSeconds;
        final double yawChangeRadians = isGyroJump ? wheelTwist.dtheta : gyroYawChangeRadians;
        final Translation2d wheelTranslation = shouldRejectSlip(isGyroJump) ?
                kinematics.calculateSlipRejectingTranslation(moduleDisplacements, gyroYawChangeRadians,
                        config.moduleSlipRejectionSpeedMetersPerSecond * durationSeconds) :
                new Translation2d(wheelTwist.dx, wheelTwist.dy);
        final Translation2d translation = wheelGripModel.calculateRobotTranslation(wheelTranslation, yawChangeRadians, durationSeconds,
                config.wheelGripLagSeconds, config.wheelGripMaximumAccelerationMetersPerSecondSquared);
        final Pose2d endPose = Pose2d.kZero.exp(new Twist2d(translation.getX(), translation.getY(), yawChangeRadians));
        final boolean isCollision = timestampSeconds <= collisionEndTimestampSeconds;
        wasCollisionDetected |= isCollision;
        return new OdometryStep(
                previousTimestampSeconds,
                timestampSeconds,
                new Transform3d(Pose3d.kZero, new Pose3d(endPose)),
                calculateStandardDeviations(
                        durationSeconds,
                        endPose.getTranslation().getNorm(),
                        Math.abs(yawChangeRadians),
                        latestKinematicResidualMeters,
                        isGyroJump ? 0 : yawMismatchRadians,
                        isGyroJump,
                        isCollision
                ),
                wheelTwist.dtheta,
                latestKinematicResidualMeters,
                isCollision,
                isGyroJump,
                gyroYawChangeRadians,
                config.shouldRecordModuleReadings ? createModuleReadings(wheelPositions) : List.of(),
                gyroRollRadians,
                gyroPitchRadians
        );
    }

    private SwerveModulePosition[] calculateModuleDisplacements(SwerveModulePosition[] wheelPositions) {
        return config.isMidpointSteeringAngleEnabled ?
                kinematics.calculateMidpointAngleDisplacements(previousWheelPositions, wheelPositions) :
                kinematics.calculateEndAngleDisplacements(previousWheelPositions, wheelPositions);
    }

    private boolean isGyroJump(double yawMismatchRadians, double timestampSeconds) {
        if (yawMismatchRadians > config.unexpectedGyroJumpThresholdRadians)
            return true;
        // No lower bound: robot code may set the gyro and stamp the call a little after the sample that carries the jump.
        return timestampSeconds <= expectedGyroJumpEndTimestampSeconds && yawMismatchRadians > config.expectedGyroJumpThresholdRadians;
    }

    /**
     * The slip rejection takes the gyro's yaw change as the chassis's, which a gyro jump's is not.
     */
    private boolean shouldRejectSlip(boolean isGyroJump) {
        return config.moduleSlipRejectionSpeedMetersPerSecond > 0 && !isGyroJump && kinematics.canRejectSlip();
    }

    private PoseStandardDeviations calculateStandardDeviations(double durationSeconds, double stepLengthMeters, double stepRotationRadians,
                                                               double kinematicResidualMeters, double yawMismatchRadians, boolean isGyroJump,
                                                               boolean isCollision) {
        final double translationStandardDeviationMeters = config.calculateTranslationStandardDeviationMeters(durationSeconds, stepLengthMeters,
                kinematicResidualMeters, yawMismatchRadians, isCollision);
        final double rotationStandardDeviationRadians = config.calculateRotationStandardDeviationRadians(durationSeconds, stepRotationRadians,
                isGyroJump, isCollision);
        return new PoseStandardDeviations(
                translationStandardDeviationMeters,
                translationStandardDeviationMeters,
                translationStandardDeviationMeters,
                rotationStandardDeviationRadians,
                rotationStandardDeviationRadians,
                rotationStandardDeviationRadians
        );
    }

    private List<SwerveModuleReading> createModuleReadings(SwerveModulePosition[] wheelPositions) {
        final SwerveModuleReading[] moduleReadings = new SwerveModuleReading[wheelPositions.length];
        for (int i = 0; i < wheelPositions.length; i++) {
            moduleReadings[i] = new SwerveModuleReading(
                    wheelPositions[i].distanceMeters - previousWheelPositions[i].distanceMeters,
                    previousWheelPositions[i].angle.getRadians(),
                    wheelPositions[i].angle.getRadians()
            );
        }
        return List.of(moduleReadings);
    }

    private boolean isCollision(int sampleIndex, double[] pitchDegrees, double[] rollDegrees, double[] horizontalAccelerationsG) {
        return isAbove(pitchDegrees, sampleIndex, config.collisionTiltThresholdDegrees) ||
                isAbove(rollDegrees, sampleIndex, config.collisionTiltThresholdDegrees) ||
                isAbove(horizontalAccelerationsG, sampleIndex, config.collisionHorizontalAccelerationThresholdG);
    }

    private double getRadians(double[] valuesDegrees, int index) {
        return valuesDegrees != null && index < valuesDegrees.length ? Math.toRadians(valuesDegrees[index]) : Double.NaN;
    }

    private boolean isAbove(double[] values, int index, double threshold) {
        return values != null && index < values.length && Double.isFinite(values[index]) && Math.abs(values[index]) > threshold;
    }

    private static SwerveModulePosition[] copy(SwerveModulePosition[] wheelPositions) {
        final SwerveModulePosition[] copied = new SwerveModulePosition[wheelPositions.length];
        for (int i = 0; i < wheelPositions.length; i++)
            copied[i] = wheelPositions[i].copy();
        return copied;
    }
}
