/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import com.levyishai.gtsamlocalizer.config.OdometryStepConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

import java.util.ArrayList;
import java.util.List;

/**
 * The step builder as it was before it had any option, kept unchanged so that a test can require {@link GTSAMOdometryStepBuilder}, with
 * every option off, to give the very same steps. It is not to be edited: a difference from it is a change of what every robot gets.
 */
final class ReferenceOdometryStepBuilder {
    private final OdometryStepConfig config;
    private final SwerveDriveKinematics kinematics;
    private final Translation2d[] moduleLocations;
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
     * @throws IllegalArgumentException if a value of the config cannot be used (see {@link OdometryStepConfig#validate})
     */
    ReferenceOdometryStepBuilder(Translation2d[] moduleLocations, OdometryStepConfig config) {
        config.validate();
        this.moduleLocations = moduleLocations.clone();
        this.kinematics = new SwerveDriveKinematics(this.moduleLocations);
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
    List<OdometryStep> addSamples(SwerveModulePosition[][] wheelPositions, Rotation2d[] gyroRotations, double[] timestampsSeconds,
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
     * Notes that the gyro is about to be set, as a pose reset usually does, so in the following moments a step with a wheel versus gyro
     * mismatch past the smaller threshold is taken as the jump: its rotation comes from the wheels.
     *
     * @param timestampSeconds the time the gyro is set, on the robot clock; a time that is not finite is ignored
     */
    void expectGyroJump(double timestampSeconds) {
        if (!Double.isFinite(timestampSeconds))
            return;
        expectedGyroJumpEndTimestampSeconds = timestampSeconds + config.expectedGyroJumpWindowSeconds;
    }

    /**
     * @return the kinematic residual of the newest step, in meters
     */
    double getLatestKinematicResidualMeters() {
        return latestKinematicResidualMeters;
    }

    /**
     * @return the wheel versus gyro yaw mismatch of the newest step, in radians
     */
    double getLatestYawMismatchRadians() {
        return latestYawMismatchRadians;
    }

    /**
     * @return whether a collision was detected, or was still being held, during the last call's samples
     */
    boolean wasCollisionDetected() {
        return wasCollisionDetected;
    }

    /**
     * @return how many samples were skipped since this builder was created, for any of the reasons {@link #addSamples} lists
     */
    int getDroppedSampleCount() {
        return droppedSampleCount;
    }

    /**
     * @return how many steps were taken as gyro jumps since this builder was created
     */
    int getGyroJumpCount() {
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
        if (wheelPositions == null || wheelPositions.length != moduleLocations.length || gyroRotation == null)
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
        final Twist2d wheelTwist = kinematics.toTwist2d(previousWheelPositions, wheelPositions);
        final double gyroYawChangeRadians = MathUtil.angleModulus(gyroRotation.minus(previousGyroRotation).getRadians());
        final double yawMismatchRadians = Math.abs(MathUtil.angleModulus(wheelTwist.dtheta - gyroYawChangeRadians));
        latestKinematicResidualMeters = calculateKinematicResidualMeters(wheelTwist, wheelPositions);
        latestYawMismatchRadians = yawMismatchRadians;
        final boolean isGyroJump = isGyroJump(yawMismatchRadians, timestampSeconds);
        if (isGyroJump)
            gyroJumpCount++;

        final double yawChangeRadians = isGyroJump ? wheelTwist.dtheta : gyroYawChangeRadians;
        final Pose2d endPose = Pose2d.kZero.exp(new Twist2d(wheelTwist.dx, wheelTwist.dy, yawChangeRadians));
        final boolean isCollision = timestampSeconds <= collisionEndTimestampSeconds;
        wasCollisionDetected |= isCollision;
        return new OdometryStep(
                previousTimestampSeconds,
                timestampSeconds,
                new Transform3d(Pose3d.kZero, new Pose3d(endPose)),
                calculateStandardDeviations(
                        timestampSeconds - previousTimestampSeconds,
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
                isGyroJump
        );
    }

    private boolean isGyroJump(double yawMismatchRadians, double timestampSeconds) {
        if (yawMismatchRadians > config.unexpectedGyroJumpThresholdRadians)
            return true;
        // No lower bound: robot code may set the gyro and stamp the call a little after the sample that carries the jump.
        return timestampSeconds <= expectedGyroJumpEndTimestampSeconds && yawMismatchRadians > config.expectedGyroJumpThresholdRadians;
    }

    /**
     * Compares each module's measured displacement with the one the fitted chassis motion predicts for it.
     */
    private double calculateKinematicResidualMeters(Twist2d wheelTwist, SwerveModulePosition[] wheelPositions) {
        double squaredResidualSum = 0;
        for (int i = 0; i < moduleLocations.length; i++) {
            final double distanceMeters = wheelPositions[i].distanceMeters - previousWheelPositions[i].distanceMeters;
            final Rotation2d angle = wheelPositions[i].angle;
            final double predictedXMeters = wheelTwist.dx - wheelTwist.dtheta * moduleLocations[i].getY();
            final double predictedYMeters = wheelTwist.dy + wheelTwist.dtheta * moduleLocations[i].getX();
            final double errorXMeters = distanceMeters * angle.getCos() - predictedXMeters;
            final double errorYMeters = distanceMeters * angle.getSin() - predictedYMeters;
            squaredResidualSum += errorXMeters * errorXMeters + errorYMeters * errorYMeters;
        }
        return Math.sqrt(squaredResidualSum);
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
