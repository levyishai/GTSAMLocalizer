#pragma once

#include "gtsamlocalizer/LocalizerTypes.h"
#include "gtsamlocalizer/OdometryStepConfig.h"
#include "gtsamlocalizer/SwerveStepKinematics.h"

#include <limits>
#include <vector>

namespace gtsamlocalizer {
    /** One swerve module's reading at one time: how far its wheel has driven, and the angle it steers at. */
    struct SwerveModulePosition {
        double distanceMeters = 0;
        PlanarRotation steeringAngle;
    };

    /**
     * One swerve odometry sample: the modules and the gyro read at one time. The tilt and the acceleration only detect collisions, and
     * NaN means unknown.
     */
    struct SwerveOdometrySample {
        /** The time of the sample, on the robot clock. */
        double timeSeconds = 0;
        PlanarRotation gyroYaw;
        /**
         * The gyro's yaw turned the other way, which the gyro's yaw change since the previous sample is made from. It is a field of its
         * own so that a caller whose rotation type calculates it (WPILib's Rotation2d.unaryMinus) passes that on; setGyroYaw fills both.
         */
        PlanarRotation inverseGyroYaw;
        /** One position per module, in the order of the module locations. */
        std::vector<SwerveModulePosition> modulePositions;
        double pitchDegrees = std::numeric_limits<double>::quiet_NaN();
        double rollDegrees = std::numeric_limits<double>::quiet_NaN();
        /** The magnitude of the gyro's horizontal acceleration, in g. */
        double horizontalAccelerationG = std::numeric_limits<double>::quiet_NaN();

        /** Sets the gyro's yaw and its inverse from an angle. */
        void setGyroYaw(double radians);
    };

    /**
     * A step as the modules and the gyro give it, before its motion becomes a pose and its uncertainty is calculated: the chassis twist,
     * the quality signals and the raw readings.
     */
    struct SwerveStepFit {
        double startTimeSeconds = 0;
        double endTimeSeconds = 0;
        /** The step's motion as a twist: its translation along the arc, and its yaw change (the gyro's, or the wheels' on a gyro jump). */
        ChassisTwist twist;
        /** The yaw change the wheels alone imply, from the fit of all modules. */
        double wheelYawChangeRadians = 0;
        /** What the modules measured that the fit of all modules does not explain. */
        double kinematicResidualMeters = 0;
        /** How far the wheels' yaw change is from the gyro's. */
        double yawMismatchRadians = 0;
        bool isCollisionDetected = false;
        bool isGyroJump = false;
        /** The gyro's yaw change as it was read, which on a gyro jump holds the jump. */
        double gyroYawChangeRadians = 0;
        std::vector<SwerveModuleReading> moduleReadings;
    };

    /**
     * Turns consecutive swerve odometry samples into odometry steps, as the Java library's GTSAMOdometryStepBuilder does, calculation
     * by calculation, and builds a logged step again from the raw readings it carries, which the offline tools use.
     * <p>
     * A step's translation and its wheel yaw change are the least squares fit of a chassis motion to the module displacements. Its
     * rotation is the gyro's yaw change, except on a gyro jump (the gyro was set, as a pose reset usually does), where it is the wheels'.
     * Its uncertainty follows the noise formula of OdometryStepConfig, and grows with the kinematic residual, the wheel versus gyro yaw
     * mismatch, and during a collision. The config's two options change how a step's motion is made.
     * <p>
     * It is not thread-safe.
     */
    class SwerveOdometryStepBuilder {
    public:
        /**
         * @param moduleLocations   the modules' locations, in the order of every sample's module positions
         * @param config            the noise formula, the thresholds and the options
         * @param forwardKinematics the fit's matrix when the caller has one, as SwerveStepKinematics takes it, or empty
         * @throws std::invalid_argument if a value of the config cannot be used, or the matrix has the wrong size
         */
        SwerveOdometryStepBuilder(const std::vector<SwerveModuleLocation> &moduleLocations, const OdometryStepConfig &config,
                                  const std::vector<double> &forwardKinematics = {});

        /** Changes the config from the next step on. The values are taken as given: check them with OdometryStepConfig::isValid first. */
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
         * As addSamples, but stops before a step's motion becomes a pose and its uncertainty is calculated, for a caller that finishes
         * the steps itself; createStep finishes one here.
         */
        void fitSamples(const std::vector<SwerveOdometrySample> &samples, std::vector<SwerveStepFit> &fits);

        /**
         * @return the fit as an odometry step: the pose at the end of its twist, and the standard deviations of the noise formula. The
         * sine and cosine of the yaw change are the platform's C library's, so the last bit of the pose may differ between platforms
         */
        OdometryStep createStep(const SwerveStepFit &fit) const;

        /**
         * Builds a step again from the raw readings it carries, with this builder's module locations and config: its motion, standard
         * deviations, wheel yaw change and kinematic residual. Its times and its raw readings stay, and so do its gyro jump and collision
         * flags, since what decided them (the calls of expectGyroJump, and the gyro's tilt and acceleration) is not in the step.
         *
         * @return whether the step was built again: false, leaving the step as it was, when it does not carry a finite gyro yaw change
         * and one finite reading per module
         */
        bool rebuildStep(OdometryStep &step);

        /**
         * Notes that the gyro is about to be set, so the first step with a wheel versus gyro mismatch past the smaller threshold in the
         * following moments is taken as the jump.
         *
         * @param timeSeconds the time the gyro is set, on the robot clock; a time that is not finite is ignored
         */
        void expectGyroJump(double timeSeconds);

        /** @return the kinematic residual of the newest step from samples, in meters */
        double getLatestKinematicResidualMeters() const;

        /** @return the wheel versus gyro yaw mismatch of the newest step from samples, in radians */
        double getLatestYawMismatchRadians() const;

        /** @return whether a collision was detected, or was still being held, during the last call's samples */
        bool wasCollisionDetected() const;

        /** @return how many samples were skipped since this builder was created */
        int getDroppedSampleCount() const;

        /** @return how many steps from samples were taken as gyro jumps since this builder was created */
        int getGyroJumpCount() const;

        size_t getModuleCount() const;

    private:
        /** What the fit of all modules says about a step, before the step's motion is chosen. */
        struct WheelFit {
            ChassisTwist twist;
            double kinematicResidualMeters = 0;
            double yawMismatchRadians = 0;
        };

        bool shouldDropSample(const SwerveOdometrySample &sample) const;

        bool isValidSample(const SwerveOdometrySample &sample) const;

        bool isCollision(const SwerveOdometrySample &sample) const;

        SwerveStepFit fitStepSince(const SwerveOdometrySample &sample);

        /** Fits the chassis motion to moduleSteps, along the steering angle the config chooses. */
        WheelFit fitWheels(double gyroYawChangeRadians);

        bool isGyroJump(double yawMismatchRadians, double timeSeconds) const;

        /** Chooses the motion of a step whose modules were fitted: the gyro's rotation or the wheels', with or without slip rejection. */
        SwerveStepFit createFit(double startTimeSeconds, double endTimeSeconds, const WheelFit &wheelFit, double gyroYawChangeRadians,
                                bool isStepGyroJump, bool isStepInCollision);

        bool shouldRejectSlip(bool isStepGyroJump) const;

        /** The fit as a step, but for its module readings, which the caller copies or moves into it. */
        OdometryStep createStepWithoutReadings(const SwerveStepFit &fit) const;

        OdometryStepConfig config;
        SwerveStepKinematics kinematics;

        bool hasPreviousSample = false;
        SwerveOdometrySample previousSample;
        double collisionEndTimeSeconds = -std::numeric_limits<double>::infinity();
        double expectedGyroJumpEndTimeSeconds = -std::numeric_limits<double>::infinity();
        double latestKinematicResidualMeters = 0;
        double latestYawMismatchRadians = 0;
        bool isCollisionDetectedInLastCall = false;
        int droppedSampleCount = 0;
        int gyroJumpCount = 0;

        /** What each module read over the step being built, and its displacement. Kept between steps, so that a step allocates little. */
        std::vector<SwerveModuleStep> moduleSteps;
        std::vector<PlanarDisplacement> moduleDisplacements;
        std::vector<SwerveStepFit> fitsOfLastCall;
    };
}
