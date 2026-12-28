/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

package com.levyishai.gtsamlocalizer;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

import java.util.Arrays;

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
    /** With two modules, a module that disagrees with the other cannot be told from the other disagreeing with it. */
    private static final int MINIMUM_MODULE_COUNT_FOR_SLIP_REJECTION = 3;
    /**
     * How many times the modules are weighted again around the translation their weights gave. The weights settle within a few rounds,
     * and a fixed count keeps a step's cost and its result the same every time.
     */
    private static final int SLIP_REJECTION_ROUND_COUNT = 6;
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

    boolean canRejectSlip() {
        return moduleLocations.length >= MINIMUM_MODULE_COUNT_FOR_SLIP_REJECTION;
    }

    /**
     * Given the chassis yaw change, every module implies the chassis translation on its own. The translation here is their weighted mean,
     * where a module's weight falls with its distance from the mean: 1 on it, a half at the slip scale, a fifth at twice the scale. It
     * starts from the median of each coordinate, which one module cannot move far, and weights the modules again a fixed number of times.
     * <p>
     * One module that slips is all but left out. It cannot tell which modules are right: when most of them slip alike, the result follows
     * them, and the module that did not slip is the one left out.
     *
     * @param moduleDisplacements each module's displacement over the step
     * @param yawChangeRadians    the chassis yaw change over the step, from the gyro
     * @param slipScaleMeters     the distance from the others at which a module's weight is a half, above zero
     * @return the chassis translation, as the first two values of the chassis twist
     */
    Translation2d calculateSlipRejectingTranslation(SwerveModulePosition[] moduleDisplacements, double yawChangeRadians,
                                                    double slipScaleMeters) {
        final Translation2d[] impliedTranslations = calculateImpliedTranslations(moduleDisplacements, yawChangeRadians);
        Translation2d translation = calculateMedian(impliedTranslations);
        for (int round = 0; round < SLIP_REJECTION_ROUND_COUNT; round++)
            translation = calculateWeightedMean(impliedTranslations, translation, slipScaleMeters);
        return translation;
    }

    /**
     * A chassis twist of (dx, dy, yaw) moves the module at (x, y) by (dx - yaw * y, dy + yaw * x), which is solved here for (dx, dy).
     */
    private Translation2d[] calculateImpliedTranslations(SwerveModulePosition[] moduleDisplacements, double yawChangeRadians) {
        final Translation2d[] impliedTranslations = new Translation2d[moduleLocations.length];
        for (int i = 0; i < moduleLocations.length; i++) {
            final double distanceMeters = moduleDisplacements[i].distanceMeters;
            impliedTranslations[i] = new Translation2d(
                    distanceMeters * moduleDisplacements[i].angle.getCos() + yawChangeRadians * moduleLocations[i].getY(),
                    distanceMeters * moduleDisplacements[i].angle.getSin() - yawChangeRadians * moduleLocations[i].getX()
            );
        }
        return impliedTranslations;
    }

    private static Translation2d calculateMedian(Translation2d[] translations) {
        return new Translation2d(
                calculateMedian(Arrays.stream(translations).mapToDouble(Translation2d::getX).toArray()),
                calculateMedian(Arrays.stream(translations).mapToDouble(Translation2d::getY).toArray())
        );
    }

    private static double calculateMedian(double[] values) {
        Arrays.sort(values);
        final int middleIndex = values.length / 2;
        return values.length % 2 == 1 ? values[middleIndex] : (values[middleIndex - 1] + values[middleIndex]) / 2;
    }

    /**
     * The weight is Cauchy's: 1 / (1 + (distance / scale)^2). With a scale so small that every weight rounds to zero, no module is near
     * the center, and the center is kept.
     */
    private static Translation2d calculateWeightedMean(Translation2d[] translations, Translation2d center, double slipScaleMeters) {
        double weightedXSum = 0, weightedYSum = 0, weightSum = 0;
        for (Translation2d translation : translations) {
            final double scaledDistance = translation.getDistance(center) / slipScaleMeters;
            final double weight = 1 / (1 + scaledDistance * scaledDistance);
            weightedXSum += weight * translation.getX();
            weightedYSum += weight * translation.getY();
            weightSum += weight;
        }
        if (!(weightSum > 0))
            return center;
        return new Translation2d(weightedXSum / weightSum, weightedYSum / weightSum);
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
