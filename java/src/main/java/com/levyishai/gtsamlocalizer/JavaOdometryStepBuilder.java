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
import java.util.Collections;
import java.util.List;

/**
 * The step builder in Java: what {@link GTSAMOdometryStepBuilder} builds its steps with when the native library cannot be used, so a
 * robot's odometry never depends on it. It makes the steps the native builder makes: with every option off the same to the last bit, and
 * with the midpoint steering angle on the same to rounding, since the two take a sine and a cosine from different libraries. A table of
 * samples and steps that both are tested against keeps them equal.
 * <p>
 * It is not thread-safe.
 */
final class JavaOdometryStepBuilder implements SwerveStepBuilder {
    private final OdometryStepConfig config;
    private final SwerveStepKinematics kinematics;
    private SwerveModulePosition[] previousWheelPositions = null;
    private Rotation2d previousGyroRotation = null;
    private double previousTimestampSeconds = 0;
    private double collisionEndTimestampSeconds = Double.NEGATIVE_INFINITY;
    private double expectedGyroJumpEndTimestampSeconds = Double.NEGATIVE_INFINITY;
    private double latestKinematicResidualMeters = 0, latestYawMismatchRadians = 0;
    private boolean wasCollisionDetected = false;
    private int droppedSampleCount = 0, gyroJumpCount = 0;

    /**
     * @param moduleLocations the swerve modules' locations relative to the robot's center, in the order of the wheel positions
     * @param config          the noise formula and the thresholds, read on every step, so a change to it takes effect on the next step
     */
    JavaOdometryStepBuilder(Translation2d[] moduleLocations, OdometryStepConfig config) {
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
     * @param pitchDegrees             the gyro's pitch at each sample, or an empty array when unknown
     * @param rollDegrees              the gyro's roll at each sample, or an empty array when unknown
     * @param horizontalAccelerationsG the gyro's horizontal acceleration magnitude at each sample, in g, or an empty array when unknown
     * @return the steps, in time order
     */
    @Override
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
                steps.add(createStep(wheelPositions[i], gyroRotations[i], timestampsSeconds[i]));
            previousWheelPositions = copy(wheelPositions[i]);
            previousGyroRotation = gyroRotations[i];
            previousTimestampSeconds = timestampsSeconds[i];
        }
        return steps;
    }

    /**
     * Notes that the gyro is about to be set, as a pose reset usually does, so the first step with a wheel versus gyro mismatch past the
     * smaller threshold in the following moments is taken as the jump.
     *
     * @param timestampSeconds the time the gyro is set, on the robot clock; a time that is not finite is ignored
     */
    @Override
    public void expectGyroJump(double timestampSeconds) {
        if (!Double.isFinite(timestampSeconds))
            return;
        expectedGyroJumpEndTimestampSeconds = timestampSeconds + config.expectedGyroJumpWindowSeconds;
    }

    /**
     * @return the kinematic residual of the newest step, in meters
     */
    @Override
    public double getLatestKinematicResidualMeters() {
        return latestKinematicResidualMeters;
    }

    /**
     * @return the wheel versus gyro yaw mismatch of the newest step, in radians
     */
    @Override
    public double getLatestYawMismatchRadians() {
        return latestYawMismatchRadians;
    }

    /**
     * @return whether a collision was detected, or was still being held, during the last call's samples
     */
    @Override
    public boolean wasCollisionDetected() {
        return wasCollisionDetected;
    }

    /**
     * @return how many samples were skipped since this builder was created, for any of the reasons {@link #addSamples} lists
     */
    @Override
    public int getDroppedSampleCount() {
        return droppedSampleCount;
    }

    /**
     * @return how many steps were taken as gyro jumps since this builder was created
     */
    @Override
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

    private OdometryStep createStep(SwerveModulePosition[] wheelPositions, Rotation2d gyroRotation, double timestampSeconds) {
        final SwerveModulePosition[] moduleDisplacements = calculateModuleDisplacements(wheelPositions);
        final Twist2d wheelTwist = kinematics.fitChassisTwist(moduleDisplacements);
        final double gyroYawChangeRadians = MathUtil.angleModulus(gyroRotation.minus(previousGyroRotation).getRadians());
        final double yawMismatchRadians = Math.abs(MathUtil.angleModulus(wheelTwist.dtheta - gyroYawChangeRadians));
        latestKinematicResidualMeters = kinematics.calculateKinematicResidualMeters(wheelTwist, moduleDisplacements);
        latestYawMismatchRadians = yawMismatchRadians;
        final boolean isGyroJump = isGyroJump(yawMismatchRadians, timestampSeconds);
        if (isGyroJump) {
            gyroJumpCount++;
            expectedGyroJumpEndTimestampSeconds = Double.NEGATIVE_INFINITY;
        }

        final double durationSeconds = timestampSeconds - previousTimestampSeconds;
        final double yawChangeRadians = isGyroJump ? wheelTwist.dtheta : gyroYawChangeRadians;
        final Translation2d translation = shouldRejectSlip(isGyroJump) ?
                kinematics.calculateSlipRejectingTranslation(moduleDisplacements, gyroYawChangeRadians,
                        config.moduleSlipRejectionSpeedMetersPerSecond * durationSeconds) :
                new Translation2d(wheelTwist.dx, wheelTwist.dy);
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
                createModuleReadings(wheelPositions)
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
        final List<SwerveModuleReading> moduleReadings = new ArrayList<>(wheelPositions.length);
        for (int i = 0; i < wheelPositions.length; i++) {
            moduleReadings.add(new SwerveModuleReading(
                    wheelPositions[i].distanceMeters - previousWheelPositions[i].distanceMeters,
                    previousWheelPositions[i].angle.getRadians(),
                    wheelPositions[i].angle.getRadians()
            ));
        }
        return Collections.unmodifiableList(moduleReadings);
    }

    private boolean isCollision(int sampleIndex, double[] pitchDegrees, double[] rollDegrees, double[] horizontalAccelerationsG) {
        return isAbove(pitchDegrees, sampleIndex, config.collisionTiltThresholdDegrees) ||
                isAbove(rollDegrees, sampleIndex, config.collisionTiltThresholdDegrees) ||
                isAbove(horizontalAccelerationsG, sampleIndex, config.collisionHorizontalAccelerationThresholdG);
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
