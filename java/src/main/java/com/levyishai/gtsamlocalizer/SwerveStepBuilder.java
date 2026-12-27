package com.levyishai.gtsamlocalizer;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

import java.util.List;

/**
 * What builds the steps behind {@link GTSAMOdometryStepBuilder}, whose methods these are: the native library's step builder, or the
 * Java one that stands in for it when the native library cannot be used.
 */
interface SwerveStepBuilder {
    List<OdometryStep> addSamples(SwerveModulePosition[][] wheelPositions, Rotation2d[] gyroRotations, double[] timestampsSeconds,
                                  double[] pitchDegrees, double[] rollDegrees, double[] horizontalAccelerationsG);

    void expectGyroJump(double timestampSeconds);

    double getLatestKinematicResidualMeters();

    double getLatestYawMismatchRadians();

    boolean wasCollisionDetected();

    int getDroppedSampleCount();

    int getGyroJumpCount();
}
