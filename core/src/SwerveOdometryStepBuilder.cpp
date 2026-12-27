#include "gtsamlocalizer/SwerveOdometryStepBuilder.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace gtsamlocalizer {
    namespace {
        /** Below this yaw change, the arc of a twist is calculated by its series, as WPILib's Pose2d.exp does. */
        constexpr double SMALL_YAW_RADIANS = 1e-9;

        bool isAbove(double value, double threshold) {
            return std::isfinite(value) && std::abs(value) > threshold;
        }

        bool isFinite(const PlanarRotation &rotation) {
            return std::isfinite(rotation.cosine) && std::isfinite(rotation.sine);
        }

        /** A planar pose: where a twist ends. */
        struct PlanarPose {
            double xMeters = 0;
            double yMeters = 0;
            double yawRadians = 0;
        };

        /**
         * @return the pose at the end of the twist's arc, from a start at the origin, with the operations of WPILib's Pose2d.exp on a
         * pose of zero, in their order: the arc, then the transform of the start pose by it
         */
        PlanarPose calculateTwistEnd(const ChassisTwist &twist) {
            const double sineOfYaw = std::sin(twist.yawRadians);
            const double cosineOfYaw = std::cos(twist.yawRadians);
            double sineOverYaw, oneMinusCosineOverYaw;
            if (std::abs(twist.yawRadians) < SMALL_YAW_RADIANS) {
                sineOverYaw = 1.0 - 1.0 / 6.0 * twist.yawRadians * twist.yawRadians;
                oneMinusCosineOverYaw = 0.5 * twist.yawRadians;
            } else {
                sineOverYaw = sineOfYaw / twist.yawRadians;
                oneMinusCosineOverYaw = (1 - cosineOfYaw) / twist.yawRadians;
            }
            const double arcXMeters = twist.xMeters * sineOverYaw - twist.yMeters * oneMinusCosineOverYaw;
            const double arcYMeters = twist.xMeters * oneMinusCosineOverYaw + twist.yMeters * sineOverYaw;
            const PlanarRotation noRotation;
            const PlanarRotation endRotation = PlanarRotation::fromDirection(cosineOfYaw, sineOfYaw).rotateBy(noRotation);
            return {0.0 + (arcXMeters * noRotation.cosine - arcYMeters * noRotation.sine),
                    0.0 + (arcXMeters * noRotation.sine + arcYMeters * noRotation.cosine),
                    endRotation.radians};
        }

        void requireValid(const OdometryStepConfig &config) {
            std::string errorMessage;
            if (!config.isValid(errorMessage))
                throw std::invalid_argument(errorMessage);
        }

        bool hasFiniteReadings(const OdometryStep &step) {
            return std::all_of(step.moduleReadings.begin(), step.moduleReadings.end(), [](const SwerveModuleReading &reading) {
                return std::isfinite(reading.driveDistanceChangeMeters) && std::isfinite(reading.startSteeringAngleRadians) &&
                       std::isfinite(reading.endSteeringAngleRadians);
            });
        }
    }

    void SwerveOdometrySample::setGyroYaw(double radians) {
        gyroYaw = PlanarRotation::fromRadians(radians);
        inverseGyroYaw = PlanarRotation::fromRadians(-radians);
    }

    SwerveOdometryStepBuilder::SwerveOdometryStepBuilder(const std::vector<SwerveModuleLocation> &moduleLocations,
                                                         const OdometryStepConfig &config, const std::vector<double> &forwardKinematics) :
            config(config),
            kinematics(moduleLocations, forwardKinematics),
            moduleSteps(moduleLocations.size()),
            moduleDisplacements(moduleLocations.size()) {
        requireValid(config);
    }

    void SwerveOdometryStepBuilder::setConfig(const OdometryStepConfig &newConfig) {
        config = newConfig;
    }

    void SwerveOdometryStepBuilder::addSamples(const std::vector<SwerveOdometrySample> &samples, std::vector<OdometryStep> &steps) {
        fitsOfLastCall.clear();
        fitSamples(samples, fitsOfLastCall);
        for (SwerveStepFit &fit : fitsOfLastCall) {
            steps.push_back(createStepWithoutReadings(fit));
            if (config.shouldRecordModuleReadings)
                steps.back().moduleReadings = std::move(fit.moduleReadings);
        }
    }

    void SwerveOdometryStepBuilder::fitSamples(const std::vector<SwerveOdometrySample> &samples, std::vector<SwerveStepFit> &fits) {
        isCollisionDetectedInLastCall = false;
        for (const SwerveOdometrySample &sample : samples) {
            if (shouldDropSample(sample)) {
                droppedSampleCount++;
                continue;
            }
            if (isCollision(sample))
                collisionEndTimeSeconds = std::max(collisionEndTimeSeconds, sample.timeSeconds + config.collisionHoldSeconds);
            if (hasPreviousSample)
                fits.push_back(fitStepSince(sample));
            previousSample = sample;
            hasPreviousSample = true;
        }
    }

    OdometryStep SwerveOdometryStepBuilder::createStep(const SwerveStepFit &fit) const {
        OdometryStep step = createStepWithoutReadings(fit);
        if (config.shouldRecordModuleReadings)
            step.moduleReadings = fit.moduleReadings;
        return step;
    }

    OdometryStep SwerveOdometryStepBuilder::createStepWithoutReadings(const SwerveStepFit &fit) const {
        const PlanarPose endPose = calculateTwistEnd(fit.twist);
        const double durationSeconds = fit.endTimeSeconds - fit.startTimeSeconds;
        const double translationStandardDeviationMeters = config.calculateTranslationStandardDeviationMeters(
                durationSeconds, std::hypot(endPose.xMeters, endPose.yMeters), fit.kinematicResidualMeters,
                fit.isGyroJump ? 0 : fit.yawMismatchRadians, fit.isCollisionDetected);
        const double rotationStandardDeviationRadians = config.calculateRotationStandardDeviationRadians(
                durationSeconds, std::abs(fit.twist.yawRadians), fit.isGyroJump, fit.isCollisionDetected);

        OdometryStep step;
        step.startTimeSeconds = fit.startTimeSeconds;
        step.endTimeSeconds = fit.endTimeSeconds;
        step.motion = gtsam::Pose3(gtsam::Rot3::Yaw(endPose.yawRadians), gtsam::Point3(endPose.xMeters, endPose.yMeters, 0));
        step.standardDeviations = {translationStandardDeviationMeters, translationStandardDeviationMeters, translationStandardDeviationMeters,
                                   rotationStandardDeviationRadians, rotationStandardDeviationRadians, rotationStandardDeviationRadians};
        step.wheelYawChangeRadians = fit.wheelYawChangeRadians;
        step.kinematicResidualMeters = fit.kinematicResidualMeters;
        step.isCollisionDetected = fit.isCollisionDetected;
        step.isGyroJump = fit.isGyroJump;
        step.gyroYawChangeRadians = fit.gyroYawChangeRadians;
        return step;
    }

    bool SwerveOdometryStepBuilder::rebuildStep(OdometryStep &step) {
        if (step.moduleReadings.size() != kinematics.getModuleCount() || !std::isfinite(step.gyroYawChangeRadians) || !hasFiniteReadings(step))
            return false;
        for (size_t i = 0; i < moduleSteps.size(); i++) {
            const SwerveModuleReading &reading = step.moduleReadings[i];
            moduleSteps[i] = {reading.driveDistanceChangeMeters, PlanarRotation::fromRadians(reading.startSteeringAngleRadians),
                              PlanarRotation::fromRadians(reading.endSteeringAngleRadians)};
        }
        const WheelFit wheelFit = fitWheels(step.gyroYawChangeRadians);
        SwerveStepFit fit = createFit(step.startTimeSeconds, step.endTimeSeconds, wheelFit, step.gyroYawChangeRadians, step.isGyroJump,
                                      step.isCollisionDetected);
        step = createStepWithoutReadings(fit);
        step.moduleReadings = std::move(fit.moduleReadings);
        return true;
    }

    void SwerveOdometryStepBuilder::expectGyroJump(double timeSeconds) {
        if (!std::isfinite(timeSeconds))
            return;
        expectedGyroJumpEndTimeSeconds = timeSeconds + config.expectedGyroJumpWindowSeconds;
    }

    double SwerveOdometryStepBuilder::getLatestKinematicResidualMeters() const {
        return latestKinematicResidualMeters;
    }

    double SwerveOdometryStepBuilder::getLatestYawMismatchRadians() const {
        return latestYawMismatchRadians;
    }

    bool SwerveOdometryStepBuilder::wasCollisionDetected() const {
        return isCollisionDetectedInLastCall;
    }

    int SwerveOdometryStepBuilder::getDroppedSampleCount() const {
        return droppedSampleCount;
    }

    int SwerveOdometryStepBuilder::getGyroJumpCount() const {
        return gyroJumpCount;
    }

    size_t SwerveOdometryStepBuilder::getModuleCount() const {
        return kinematics.getModuleCount();
    }

    /**
     * A sample without a usable time or value would hold every later one back, as no step could be built from it, and a sample whose
     * time does not move forward cannot end a step. Either is dropped before it changes the collision hold or the previous sample.
     */
    bool SwerveOdometryStepBuilder::shouldDropSample(const SwerveOdometrySample &sample) const {
        if (!std::isfinite(sample.timeSeconds) || !isValidSample(sample))
            return true;
        return hasPreviousSample && !(sample.timeSeconds > previousSample.timeSeconds);
    }

    bool SwerveOdometryStepBuilder::isValidSample(const SwerveOdometrySample &sample) const {
        if (sample.modulePositions.size() != kinematics.getModuleCount() || !isFinite(sample.gyroYaw))
            return false;
        return std::all_of(sample.modulePositions.begin(), sample.modulePositions.end(), [](const SwerveModulePosition &position) {
            return std::isfinite(position.distanceMeters) && isFinite(position.steeringAngle);
        });
    }

    bool SwerveOdometryStepBuilder::isCollision(const SwerveOdometrySample &sample) const {
        return isAbove(sample.pitchDegrees, config.collisionTiltThresholdDegrees) ||
               isAbove(sample.rollDegrees, config.collisionTiltThresholdDegrees) ||
               isAbove(sample.horizontalAccelerationG, config.collisionHorizontalAccelerationThresholdG);
    }

    SwerveStepFit SwerveOdometryStepBuilder::fitStepSince(const SwerveOdometrySample &sample) {
        for (size_t i = 0; i < moduleSteps.size(); i++) {
            const SwerveModulePosition &previousPosition = previousSample.modulePositions[i];
            const SwerveModulePosition &position = sample.modulePositions[i];
            moduleSteps[i] = {position.distanceMeters - previousPosition.distanceMeters, previousPosition.steeringAngle, position.steeringAngle};
        }
        const double gyroYawChangeRadians = wrapAngleRadians(sample.gyroYaw.rotateBy(previousSample.inverseGyroYaw).radians);
        const WheelFit wheelFit = fitWheels(gyroYawChangeRadians);
        latestKinematicResidualMeters = wheelFit.kinematicResidualMeters;
        latestYawMismatchRadians = wheelFit.yawMismatchRadians;
        const bool isStepGyroJump = isGyroJump(wheelFit.yawMismatchRadians, sample.timeSeconds);
        if (isStepGyroJump) {
            gyroJumpCount++;
            expectedGyroJumpEndTimeSeconds = -std::numeric_limits<double>::infinity();
        }
        const bool isStepInCollision = sample.timeSeconds <= collisionEndTimeSeconds;
        isCollisionDetectedInLastCall |= isStepInCollision;
        return createFit(previousSample.timeSeconds, sample.timeSeconds, wheelFit, gyroYawChangeRadians, isStepGyroJump, isStepInCollision);
    }

    SwerveOdometryStepBuilder::WheelFit SwerveOdometryStepBuilder::fitWheels(double gyroYawChangeRadians) {
        for (size_t i = 0; i < moduleSteps.size(); i++) {
            moduleDisplacements[i] = config.isMidpointSteeringAngleEnabled ?
                                     SwerveStepKinematics::calculateMidpointAngleDisplacement(moduleSteps[i]) :
                                     SwerveStepKinematics::calculateEndAngleDisplacement(moduleSteps[i]);
        }
        WheelFit wheelFit;
        wheelFit.twist = kinematics.fitChassisTwist(moduleDisplacements);
        wheelFit.yawMismatchRadians = std::abs(wrapAngleRadians(wheelFit.twist.yawRadians - gyroYawChangeRadians));
        wheelFit.kinematicResidualMeters = kinematics.calculateKinematicResidualMeters(wheelFit.twist, moduleDisplacements);
        return wheelFit;
    }

    bool SwerveOdometryStepBuilder::isGyroJump(double yawMismatchRadians, double timeSeconds) const {
        if (yawMismatchRadians > config.unexpectedGyroJumpThresholdRadians)
            return true;
        // No lower bound: robot code may set the gyro and stamp the call a little after the sample that carries the jump.
        return timeSeconds <= expectedGyroJumpEndTimeSeconds && yawMismatchRadians > config.expectedGyroJumpThresholdRadians;
    }

    /**
     * The standard deviations, the kinematic residual and the wheel yaw change stay those of the fit of all modules when the slip
     * rejection chooses the translation, so the noise formula keeps describing a step from its signals.
     */
    SwerveStepFit SwerveOdometryStepBuilder::createFit(double startTimeSeconds, double endTimeSeconds, const WheelFit &wheelFit,
                                                       double gyroYawChangeRadians, bool isStepGyroJump, bool isStepInCollision) {
        const double durationSeconds = endTimeSeconds - startTimeSeconds;
        const PlanarDisplacement translation = shouldRejectSlip(isStepGyroJump) ?
                                               kinematics.calculateSlipRejectingTranslation(
                                                       moduleDisplacements, gyroYawChangeRadians,
                                                       config.moduleSlipRejectionSpeedMetersPerSecond * durationSeconds) :
                                               PlanarDisplacement{wheelFit.twist.xMeters, wheelFit.twist.yMeters};
        SwerveStepFit fit;
        fit.startTimeSeconds = startTimeSeconds;
        fit.endTimeSeconds = endTimeSeconds;
        fit.twist = {translation.xMeters, translation.yMeters, isStepGyroJump ? wheelFit.twist.yawRadians : gyroYawChangeRadians};
        fit.wheelYawChangeRadians = wheelFit.twist.yawRadians;
        fit.kinematicResidualMeters = wheelFit.kinematicResidualMeters;
        fit.yawMismatchRadians = wheelFit.yawMismatchRadians;
        fit.isCollisionDetected = isStepInCollision;
        fit.isGyroJump = isStepGyroJump;
        fit.gyroYawChangeRadians = gyroYawChangeRadians;
        fit.moduleReadings.reserve(moduleSteps.size());
        for (const SwerveModuleStep &moduleStep : moduleSteps)
            fit.moduleReadings.push_back({moduleStep.driveDistanceChangeMeters, moduleStep.startSteeringAngle.radians,
                                          moduleStep.endSteeringAngle.radians});
        return fit;
    }

    /**
     * The slip rejection takes the gyro's yaw change as the chassis's, which a gyro jump's is not.
     */
    bool SwerveOdometryStepBuilder::shouldRejectSlip(bool isStepGyroJump) const {
        return config.moduleSlipRejectionSpeedMetersPerSecond > 0 && !isStepGyroJump && kinematics.canRejectSlip();
    }
}
