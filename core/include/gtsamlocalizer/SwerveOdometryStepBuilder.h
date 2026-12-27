#pragma once

#include "gtsamlocalizer/LocalizerTypes.h"
#include "gtsamlocalizer/OdometryStepConfig.h"

#include <limits>
#include <vector>

namespace gtsamlocalizer {
    /** Where a swerve module is, relative to the robot's center, in the robot's frame. */
    struct SwerveModuleLocation {
        double xMeters = 0;
        double yMeters = 0;
    };

    /** One swerve module's reading: how far its wheel has driven, and the angle it steers at. */
    struct SwerveModulePosition {
        double distanceMeters = 0;
        double angleRadians = 0;
    };

    /**
     * One swerve odometry sample: the modules and the gyro read at one time. The tilt and the acceleration only detect collisions, and
     * NaN means unknown.
     */
    struct SwerveOdometrySample {
        /** The time of the sample, on the robot clock. */
        double timeSeconds = 0;
        double gyroYawRadians = 0;
        /** One position per module, in the order of the module locations. */
        std::vector<SwerveModulePosition> modulePositions;
        double pitchDegrees = std::numeric_limits<double>::quiet_NaN();
        double rollDegrees = std::numeric_limits<double>::quiet_NaN();
        /** The magnitude of the gyro's horizontal acceleration, in g. */
        double horizontalAccelerationG = std::numeric_limits<double>::quiet_NaN();
    };

    /**
     * Turns consecutive swerve odometry samples into odometry steps, as the Java library's GTSAMOdometryStepBuilder does, calculation by
     * calculation, so the two give the same steps up to rounding.
     * <p>
     * A step's translation and its wheel yaw change are the least squares fit of a chassis motion to the module displacements. Its
     * rotation is the gyro's yaw change, except on a gyro jump (the gyro was set, as a pose reset usually does), where it is the wheels'.
     * Its uncertainty follows the noise formula of OdometryStepConfig, and grows with the kinematic residual, the wheel versus gyro yaw
     * mismatch, and during a collision.
     * <p>
     * It is not thread-safe.
     */
    class SwerveOdometryStepBuilder {
    public:
        /**
         * @param moduleLocations the modules' locations, in the order of every sample's module positions
         * @param config          the noise formula, the thresholds and the options
         * @throws std::invalid_argument if a value of the config cannot be used
         */
        SwerveOdometryStepBuilder(const std::vector<SwerveModuleLocation> &moduleLocations, const OdometryStepConfig &config);

        /**
         * Changes the config from the next step on.
         *
         * @throws std::invalid_argument if a value of the config cannot be used
         */
        void setConfig(const OdometryStepConfig &newConfig);

        /**
         * Builds the steps between consecutive samples, including the step from the previous call's last sample, and adds them to the end
         * of the given steps. A sample is skipped, so the next step spans it, when its time is not finite or does not move forward, when
         * a module position or the gyro yaw is not finite, or when it does not hold one position per module.
         *
         * @param samples the samples, in time order
         * @param steps   the list the steps are added to, in time order
         */
        void addSamples(const std::vector<SwerveOdometrySample> &samples, std::vector<OdometryStep> &steps);

        /**
         * Notes that the gyro is about to be set, so the first step with a wheel versus gyro mismatch past the smaller threshold in the
         * following moments is taken as the jump.
         *
         * @param timeSeconds the time the gyro is set, on the robot clock; a time that is not finite is ignored
         */
        void expectGyroJump(double timeSeconds);

        /** @return the kinematic residual of the newest step, in meters */
        double getLatestKinematicResidualMeters() const;

        /** @return the wheel versus gyro yaw mismatch of the newest step, in radians */
        double getLatestYawMismatchRadians() const;

        /** @return whether a collision was detected, or was still being held, during the last call's samples */
        bool wasCollisionDetected() const;

        /** @return how many samples were skipped since this builder was created */
        int getDroppedSampleCount() const;

        /** @return how many steps were taken as gyro jumps since this builder was created */
        int getGyroJumpCount() const;

    private:
        /** A planar motion in the robot's frame at its start, as a twist: the motion along a constant-curvature arc. */
        struct ChassisTwist {
            double xMeters = 0;
            double yMeters = 0;
            double yawRadians = 0;
        };

        /** A planar displacement in the robot's frame. */
        struct Displacement {
            double xMeters = 0;
            double yMeters = 0;
        };

        bool shouldDropSample(const SwerveOdometrySample &sample) const;

        bool isValidSample(const SwerveOdometrySample &sample) const;

        bool isCollision(const SwerveOdometrySample &sample) const;

        OdometryStep createStep(const SwerveOdometrySample &sample);

        /** Fills moduleDisplacements with how far each module moved since the previous sample, along the angle the config chooses. */
        void calculateModuleDisplacements(const SwerveOdometrySample &sample);

        /** @return the chassis motion that fits the module displacements best, by least squares */
        ChassisTwist fitChassisTwist() const;

        /** Compares each module's displacement with the one the fitted chassis motion predicts for it. */
        double calculateKinematicResidualMeters(const ChassisTwist &wheelTwist) const;

        bool isGyroJump(double yawMismatchRadians, double timeSeconds) const;

        bool shouldRejectSlip(bool isGyroJump) const;

        /**
         * With the gyro's yaw change taken as the chassis's, each module alone implies a chassis translation. Starts from the median of
         * those, and reweights them a fixed number of times by how far each is from the weighted mean.
         */
        Displacement calculateSlipRejectingTranslation(double gyroYawChangeRadians);

        PoseStandardDeviations calculateStandardDeviations(double durationSeconds, double stepLengthMeters, double stepRotationRadians,
                                                           double yawMismatchRadians, bool isGyroJump, bool isCollision) const;

        OdometryStepConfig config;
        std::vector<SwerveModuleLocation> moduleLocations;
        /** Maps the module displacements {x1, y1, x2, y2, ...} to the chassis twist: 3 rows of two values per module, row by row. */
        std::vector<double> forwardKinematics;

        bool hasPreviousSample = false;
        SwerveOdometrySample previousSample;
        double collisionEndTimeSeconds = -std::numeric_limits<double>::infinity();
        double expectedGyroJumpEndTimeSeconds = -std::numeric_limits<double>::infinity();
        double latestKinematicResidualMeters = 0;
        double latestYawMismatchRadians = 0;
        bool isCollisionDetectedInLastCall = false;
        int droppedSampleCount = 0;
        int gyroJumpCount = 0;

        /** Kept between steps so that a step allocates nothing. */
        std::vector<Displacement> moduleDisplacements;
        std::vector<Displacement> impliedTranslations;
        std::vector<double> medianValues;
    };
}
