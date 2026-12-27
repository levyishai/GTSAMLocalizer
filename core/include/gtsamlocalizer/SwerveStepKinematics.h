#pragma once

#include "gtsamlocalizer/LocalizerConfig.h"

#include <vector>

namespace gtsamlocalizer {
    /**
     * A planar angle held with its cosine and sine, as WPILib's Rotation2d holds one. A caller that has the cosine and the sine passes
     * them on, so nothing is calculated twice and a step repeats the caller's own arithmetic to the last bit.
     */
    struct PlanarRotation {
        double radians = 0;
        double cosine = 1;
        double sine = 0;

        /** @return the rotation by the angle, with the cosine and sine of the platform's C library */
        static PlanarRotation fromRadians(double radians);

        /**
         * @return the rotation whose cosine and sine are the direction (x, y) scaled to a length of one, and whose angle follows from them.
         * A direction of no length gives no rotation
         */
        static PlanarRotation fromDirection(double x, double y);

        /** @return this rotation followed by the other, from the cosines and sines of both */
        PlanarRotation rotateBy(const PlanarRotation &other) const;
    };

    /** What one swerve module read over a step: how far its wheel drove, and the angle it steered at when the step started and ended. */
    struct SwerveModuleStep {
        /** The change of the module's drive distance, in meters, negative when it drove backwards. */
        double driveDistanceChangeMeters = 0;
        PlanarRotation startSteeringAngle;
        PlanarRotation endSteeringAngle;
    };

    /** A displacement in the robot's frame, in meters: x forward and y to the left. */
    struct PlanarDisplacement {
        double xMeters = 0;
        double yMeters = 0;
    };

    /** A chassis motion in the robot's frame at its start, as a twist: the motion along an arc of constant curvature. */
    struct ChassisTwist {
        double xMeters = 0;
        double yMeters = 0;
        double yawRadians = 0;
    };

    /**
     * The swerve kinematics of one odometry step: each module's displacement over the step, the chassis motion that fits the displacements
     * best, and what that fit leaves unexplained. It repeats the Java library's step kinematics operation by operation, in the same order,
     * so the two give the same results wherever both use the same cosines, sines and fit matrix.
     */
    class SwerveStepKinematics {
    public:
        /**
         * @param moduleLocations   the modules' locations relative to the robot's center, in the order of every step's modules
         * @param forwardKinematics the matrix that gives the chassis twist from the modules' displacements {x1, y1, x2, y2, ...}, as 3 rows
         *                          of two values per module, row by row, when the caller has one (WPILib's SwerveDriveKinematics holds
         *                          one), so the fit repeats the caller's exactly. Empty, the default, for the pseudo-inverse calculated here
         * @throws std::invalid_argument if the matrix is given and does not hold 3 rows of two values per module
         */
        explicit SwerveStepKinematics(const std::vector<SwerveModuleLocation> &moduleLocations,
                                      const std::vector<double> &forwardKinematics = {});

        size_t getModuleCount() const;

        /** @return the module's displacement over the step: the change of its drive distance, along its steering angle at the step's end */
        static PlanarDisplacement calculateEndAngleDisplacement(const SwerveModuleStep &moduleStep);

        /**
         * A module that steers at a steady rate while it drives at a steady speed moves along an arc. Its displacement is the arc's chord:
         * along the steering angle halfway through the step, and shorter than the driven distance by the sinc of half the steering
         * change. A module whose steering angle changes by more than a quarter turn gets its displacement along the end angle instead: no
         * module steers that far between two samples, so the reading was set anew or flipped by half a turn.
         *
         * @return the module's displacement over the step, as the chord of the arc it drove
         */
        static PlanarDisplacement calculateMidpointAngleDisplacement(const SwerveModuleStep &moduleStep);

        /**
         * @param moduleDisplacements each module's displacement over the step
         * @return the chassis motion that fits the displacements best, by least squares over all modules
         */
        ChassisTwist fitChassisTwist(const std::vector<PlanarDisplacement> &moduleDisplacements) const;

        /**
         * Compares each module's displacement with the one the chassis motion predicts for it.
         *
         * @return what the modules measured that the chassis motion does not explain, in meters
         */
        double calculateKinematicResidualMeters(const ChassisTwist &chassisTwist, const std::vector<PlanarDisplacement> &moduleDisplacements) const;

        /** @return whether there are enough modules to tell one that disagrees from the others: with two, neither can be told from the other */
        bool canRejectSlip() const;

        /**
         * Given the chassis yaw change, every module implies the chassis translation on its own. The translation here is their weighted
         * mean, where a module's weight falls with its distance from the mean: 1 on it, a half at the slip scale, a fifth at twice the
         * scale. It starts from the median of each coordinate, which one module cannot move far, and weights the modules again a fixed
         * number of times, so a step's cost and its result are the same every time.
         *
         * @param moduleDisplacements each module's displacement over the step
         * @param yawChangeRadians    the chassis yaw change over the step, from the gyro
         * @param slipScaleMeters     the distance from the others at which a module's weight is a half, above zero
         * @return the chassis translation, as the first two values of the chassis twist
         */
        PlanarDisplacement calculateSlipRejectingTranslation(const std::vector<PlanarDisplacement> &moduleDisplacements, double yawChangeRadians,
                                                             double slipScaleMeters);

    private:
        double calculateMedian(double PlanarDisplacement::*coordinate);

        PlanarDisplacement calculateWeightedMean(const PlanarDisplacement &center, double slipScaleMeters) const;

        std::vector<SwerveModuleLocation> moduleLocations;
        std::vector<double> forwardKinematics;
        /** Kept between steps, so that a step allocates nothing. */
        std::vector<PlanarDisplacement> impliedTranslations;
        std::vector<double> sortedValues;
    };

    /**
     * @return the angle wrapped to -pi..pi, with the operations of WPILib's MathUtil.angleModulus
     */
    double wrapAngleRadians(double radians);
}
