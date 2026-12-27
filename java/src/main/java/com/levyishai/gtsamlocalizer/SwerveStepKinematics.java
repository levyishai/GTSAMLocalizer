package com.levyishai.gtsamlocalizer;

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
    SwerveModulePosition[] calculateModuleDisplacements(SwerveModulePosition[] startPositions, SwerveModulePosition[] endPositions) {
        final SwerveModulePosition[] moduleDisplacements = new SwerveModulePosition[moduleLocations.length];
        for (int i = 0; i < moduleLocations.length; i++) {
            moduleDisplacements[i] = new SwerveModulePosition(endPositions[i].distanceMeters - startPositions[i].distanceMeters,
                    endPositions[i].angle);
        }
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
}
