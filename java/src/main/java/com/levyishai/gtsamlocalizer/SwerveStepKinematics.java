package com.levyishai.gtsamlocalizer;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

/**
 * The swerve kinematics of one odometry step: each module's displacement over the step, the chassis motion that fits the displacements
 * best, and what that fit leaves unexplained.
 * <p>
 * A module's displacement is a {@link SwerveModulePosition} whose distance is how far the module moved over the step and whose angle is
 * the direction it moved in, in the robot's frame.
 */
final class SwerveStepKinematics {
    /**
     * A steering angle that changes by more than this within one step, a quarter turn, is not taken as steering: no module steers that far
     * between two samples, so the reading was set anew or flipped by half a turn. The shorter way between two such angles also changes
     * sides at half a turn, where an angle in the middle of it would turn the whole displacement around.
     */
    private static final double MAXIMUM_STEERING_CHANGE_RADIANS = Math.PI / 2;
    private final Translation2d[] moduleLocations;
    private final SwerveDriveKinematics kinematics;

    /**
     * @param moduleLocations the swerve modules' locations relative to the robot's center, in the order of the wheel positions
     */
    SwerveStepKinematics(Translation2d[] moduleLocations) {
        this.moduleLocations = moduleLocations.clone();
        this.kinematics = new SwerveDriveKinematics(this.moduleLocations);
    }

    int getModuleCount() {
        return moduleLocations.length;
    }

    /**
     * @param startPositions the module positions at the step's start
     * @param endPositions   the module positions at the step's end
     * @return each module's displacement over the step: the change of its drive distance, along its steering angle at the step's end
     */
    SwerveModulePosition[] calculateEndAngleDisplacements(SwerveModulePosition[] startPositions, SwerveModulePosition[] endPositions) {
        final SwerveModulePosition[] moduleDisplacements = new SwerveModulePosition[moduleLocations.length];
        for (int i = 0; i < moduleLocations.length; i++)
            moduleDisplacements[i] = calculateEndAngleDisplacement(startPositions[i], endPositions[i]);
        return moduleDisplacements;
    }

    /**
     * A module that steers at a steady rate while it drives at a steady speed moves along an arc. Its displacement is the arc's chord: along
     * the steering angle halfway through the step, and shorter than the driven distance by the sinc of half the steering change. A module
     * whose steering angle changes by more than a quarter turn gets its displacement along the end angle instead.
     *
     * @param startPositions the module positions at the step's start
     * @param endPositions   the module positions at the step's end
     * @return each module's displacement over the step, as the chord of the arc it drove
     */
    SwerveModulePosition[] calculateMidpointAngleDisplacements(SwerveModulePosition[] startPositions, SwerveModulePosition[] endPositions) {
        final SwerveModulePosition[] moduleDisplacements = new SwerveModulePosition[moduleLocations.length];
        for (int i = 0; i < moduleLocations.length; i++)
            moduleDisplacements[i] = calculateMidpointAngleDisplacement(startPositions[i], endPositions[i]);
        return moduleDisplacements;
    }

    /**
     * @param moduleDisplacements each module's displacement over the step
     * @return the chassis motion that fits the displacements best, by least squares over all modules
     */
    Twist2d fitChassisTwist(SwerveModulePosition[] moduleDisplacements) {
        return kinematics.toTwist2d(moduleDisplacements);
    }

    /**
     * Compares each module's displacement with the one the chassis motion predicts for it.
     *
     * @param chassisTwist        the chassis motion fitted to the displacements
     * @param moduleDisplacements each module's displacement over the step
     * @return what the modules measured that the chassis motion does not explain, in meters
     */
    double calculateKinematicResidualMeters(Twist2d chassisTwist, SwerveModulePosition[] moduleDisplacements) {
        double squaredResidualSum = 0;
        for (int i = 0; i < moduleLocations.length; i++) {
            final double distanceMeters = moduleDisplacements[i].distanceMeters;
            final double predictedXMeters = chassisTwist.dx - chassisTwist.dtheta * moduleLocations[i].getY();
            final double predictedYMeters = chassisTwist.dy + chassisTwist.dtheta * moduleLocations[i].getX();
            final double errorXMeters = distanceMeters * moduleDisplacements[i].angle.getCos() - predictedXMeters;
            final double errorYMeters = distanceMeters * moduleDisplacements[i].angle.getSin() - predictedYMeters;
            squaredResidualSum += errorXMeters * errorXMeters + errorYMeters * errorYMeters;
        }
        return Math.sqrt(squaredResidualSum);
    }

    private static SwerveModulePosition calculateEndAngleDisplacement(SwerveModulePosition startPosition, SwerveModulePosition endPosition) {
        return new SwerveModulePosition(endPosition.distanceMeters - startPosition.distanceMeters, endPosition.angle);
    }

    private static SwerveModulePosition calculateMidpointAngleDisplacement(SwerveModulePosition startPosition,
                                                                           SwerveModulePosition endPosition) {
        final double steeringChangeRadians = MathUtil.angleModulus(endPosition.angle.getRadians() - startPosition.angle.getRadians());
        if (steeringChangeRadians == 0 || Math.abs(steeringChangeRadians) > MAXIMUM_STEERING_CHANGE_RADIANS)
            return calculateEndAngleDisplacement(startPosition, endPosition);
        final double halfSteeringChangeRadians = steeringChangeRadians / 2;
        final double chordPerArcLength = Math.sin(halfSteeringChangeRadians) / halfSteeringChangeRadians;
        return new SwerveModulePosition(
                (endPosition.distanceMeters - startPosition.distanceMeters) * chordPerArcLength,
                startPosition.angle.plus(new Rotation2d(halfSteeringChangeRadians))
        );
    }
}
