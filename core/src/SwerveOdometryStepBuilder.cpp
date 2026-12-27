#include "gtsamlocalizer/SwerveOdometryStepBuilder.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gtsamlocalizer {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        /** How many times the slip rejection reweights the modules. */
        constexpr int SLIP_REJECTION_ITERATIONS = 6;
        /** The fewest modules the slip rejection needs: with two, neither can be told from the other. */
        constexpr size_t MINIMUM_SLIP_REJECTION_MODULES = 3;
        /** Below this yaw change, the arc of a twist is calculated by its series, as WPILib's Pose2d.exp does. */
        constexpr double SMALL_YAW_RADIANS = 1e-9;

        /**
         * Wraps an angle to -pi..pi with the operations of WPILib's MathUtil.angleModulus, whose counts are 32-bit integers that stop at
         * their limits.
         */
        double wrapAngle(double radians) {
            constexpr double FULL_TURN = PI - -PI;
            constexpr double LARGEST_COUNT = 2147483647.0;
            const auto countTurns = [](double turns) {
                return static_cast<double>(static_cast<int>(std::clamp(turns, -LARGEST_COUNT - 1, LARGEST_COUNT)));
            };
            radians -= countTurns((radians - -PI) / FULL_TURN) * FULL_TURN;
            radians -= countTurns((radians - PI) / FULL_TURN) * FULL_TURN;
            return radians;
        }

        bool isAbove(double value, double threshold) {
            return std::isfinite(value) && std::abs(value) > threshold;
        }

        /**
         * @return the forward kinematics of the modules: the pseudo-inverse of the matrix that gives each module's displacement
         * {x - yaw * moduleY, y + yaw * moduleX} from a chassis twist, row by row
         */
        std::vector<double> calculateForwardKinematics(const std::vector<SwerveModuleLocation> &moduleLocations) {
            const Eigen::Index moduleCount = static_cast<Eigen::Index>(moduleLocations.size());
            Eigen::MatrixXd inverseKinematics(moduleCount * 2, 3);
            for (Eigen::Index i = 0; i < moduleCount; i++) {
                inverseKinematics.row(i * 2) << 1, 0, -moduleLocations[i].yMeters;
                inverseKinematics.row(i * 2 + 1) << 0, 1, moduleLocations[i].xMeters;
            }
            const Eigen::MatrixXd pseudoInverse = inverseKinematics.completeOrthogonalDecomposition().pseudoInverse();
            std::vector<double> forwardKinematics;
            forwardKinematics.reserve(pseudoInverse.size());
            for (Eigen::Index row = 0; row < pseudoInverse.rows(); row++)
                for (Eigen::Index column = 0; column < pseudoInverse.cols(); column++)
                    forwardKinematics.push_back(pseudoInverse(row, column));
            return forwardKinematics;
        }

        void requireValid(const OdometryStepConfig &config) {
            std::string errorMessage;
            if (!config.isValid(errorMessage))
                throw std::invalid_argument(errorMessage);
        }
    }

    SwerveOdometryStepBuilder::SwerveOdometryStepBuilder(const std::vector<SwerveModuleLocation> &moduleLocations,
                                                         const OdometryStepConfig &config) :
            config(config),
            moduleLocations(moduleLocations),
            forwardKinematics(calculateForwardKinematics(moduleLocations)),
            moduleDisplacements(moduleLocations.size()),
            impliedTranslations(moduleLocations.size()),
            medianValues(moduleLocations.size()) {
        requireValid(config);
    }

    void SwerveOdometryStepBuilder::setConfig(const OdometryStepConfig &newConfig) {
        requireValid(newConfig);
        config = newConfig;
    }

    void SwerveOdometryStepBuilder::addSamples(const std::vector<SwerveOdometrySample> &samples, std::vector<OdometryStep> &steps) {
        isCollisionDetectedInLastCall = false;
        for (const SwerveOdometrySample &sample : samples) {
            if (shouldDropSample(sample)) {
                droppedSampleCount++;
                continue;
            }
            if (isCollision(sample))
                collisionEndTimeSeconds = std::max(collisionEndTimeSeconds, sample.timeSeconds + config.collisionHoldSeconds);
            if (hasPreviousSample)
                steps.push_back(createStep(sample));
            previousSample = sample;
            hasPreviousSample = true;
        }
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
        if (sample.modulePositions.size() != moduleLocations.size() || !std::isfinite(sample.gyroYawRadians))
            return false;
        for (const SwerveModulePosition &position : sample.modulePositions) {
            if (!std::isfinite(position.distanceMeters) || !std::isfinite(position.angleRadians))
                return false;
        }
        return true;
    }

    bool SwerveOdometryStepBuilder::isCollision(const SwerveOdometrySample &sample) const {
        return isAbove(sample.pitchDegrees, config.collisionTiltThresholdDegrees) ||
               isAbove(sample.rollDegrees, config.collisionTiltThresholdDegrees) ||
               isAbove(sample.horizontalAccelerationG, config.collisionHorizontalAccelerationThresholdG);
    }

    OdometryStep SwerveOdometryStepBuilder::createStep(const SwerveOdometrySample &sample) {
        calculateModuleDisplacements(sample);
        const ChassisTwist wheelTwist = fitChassisTwist();
        const double gyroYawChangeRadians = wrapAngle(sample.gyroYawRadians - previousSample.gyroYawRadians);
        const double yawMismatchRadians = std::abs(wrapAngle(wheelTwist.yawRadians - gyroYawChangeRadians));
        latestKinematicResidualMeters = calculateKinematicResidualMeters(wheelTwist);
        latestYawMismatchRadians = yawMismatchRadians;
        const bool isStepGyroJump = isGyroJump(yawMismatchRadians, sample.timeSeconds);
        if (isStepGyroJump) {
            gyroJumpCount++;
            expectedGyroJumpEndTimeSeconds = -std::numeric_limits<double>::infinity();
        }

        const double yawChangeRadians = isStepGyroJump ? wheelTwist.yawRadians : gyroYawChangeRadians;
        const Displacement twistTranslation = shouldRejectSlip(isStepGyroJump) ?
                                              calculateSlipRejectingTranslation(gyroYawChangeRadians) :
                                              Displacement{wheelTwist.xMeters, wheelTwist.yMeters};
        // The twist's arc, with the operations of WPILib's Pose2d.exp.
        const double sineOverYaw = std::abs(yawChangeRadians) < SMALL_YAW_RADIANS ?
                                   1.0 - 1.0 / 6.0 * yawChangeRadians * yawChangeRadians : std::sin(yawChangeRadians) / yawChangeRadians;
        const double oneMinusCosineOverYaw = std::abs(yawChangeRadians) < SMALL_YAW_RADIANS ?
                                             0.5 * yawChangeRadians : (1 - std::cos(yawChangeRadians)) / yawChangeRadians;
        const double xMeters = twistTranslation.xMeters * sineOverYaw - twistTranslation.yMeters * oneMinusCosineOverYaw;
        const double yMeters = twistTranslation.xMeters * oneMinusCosineOverYaw + twistTranslation.yMeters * sineOverYaw;

        const bool isStepInCollision = sample.timeSeconds <= collisionEndTimeSeconds;
        isCollisionDetectedInLastCall |= isStepInCollision;
        OdometryStep step;
        step.startTimeSeconds = previousSample.timeSeconds;
        step.endTimeSeconds = sample.timeSeconds;
        step.motion = gtsam::Pose3(gtsam::Rot3::Yaw(yawChangeRadians), gtsam::Point3(xMeters, yMeters, 0));
        step.standardDeviations = calculateStandardDeviations(
                sample.timeSeconds - previousSample.timeSeconds,
                std::hypot(xMeters, yMeters),
                std::abs(yawChangeRadians),
                isStepGyroJump ? 0 : yawMismatchRadians,
                isStepGyroJump,
                isStepInCollision);
        step.wheelYawChangeRadians = wheelTwist.yawRadians;
        step.kinematicResidualMeters = latestKinematicResidualMeters;
        step.isCollisionDetected = isStepInCollision;
        step.isGyroJump = isStepGyroJump;
        return step;
    }

    void SwerveOdometryStepBuilder::calculateModuleDisplacements(const SwerveOdometrySample &sample) {
        for (size_t i = 0; i < moduleLocations.size(); i++) {
            const SwerveModulePosition &previousPosition = previousSample.modulePositions[i];
            const SwerveModulePosition &position = sample.modulePositions[i];
            const double distanceMeters = position.distanceMeters - previousPosition.distanceMeters;
            const double angleRadians = config.isMidpointSteeringAngleEnabled ?
                                        previousPosition.angleRadians + 0.5 * wrapAngle(position.angleRadians - previousPosition.angleRadians) :
                                        position.angleRadians;
            moduleDisplacements[i] = {distanceMeters * std::cos(angleRadians), distanceMeters * std::sin(angleRadians)};
        }
    }

    /**
     * Each value is summed module by module, in order, as WPILib's SwerveDriveKinematics.toTwist2d multiplies, so the sums round the same.
     */
    SwerveOdometryStepBuilder::ChassisTwist SwerveOdometryStepBuilder::fitChassisTwist() const {
        const size_t columnCount = moduleLocations.size() * 2;
        double twist[3];
        for (size_t row = 0; row < 3; row++) {
            const double *kinematicsRow = forwardKinematics.data() + row * columnCount;
            double sum = 0;
            for (size_t i = 0; i < moduleLocations.size(); i++) {
                sum += kinematicsRow[i * 2] * moduleDisplacements[i].xMeters;
                sum += kinematicsRow[i * 2 + 1] * moduleDisplacements[i].yMeters;
            }
            twist[row] = sum;
        }
        return {twist[0], twist[1], twist[2]};
    }

    double SwerveOdometryStepBuilder::calculateKinematicResidualMeters(const ChassisTwist &wheelTwist) const {
        double squaredResidualSum = 0;
        for (size_t i = 0; i < moduleLocations.size(); i++) {
            const double predictedXMeters = wheelTwist.xMeters - wheelTwist.yawRadians * moduleLocations[i].yMeters;
            const double predictedYMeters = wheelTwist.yMeters + wheelTwist.yawRadians * moduleLocations[i].xMeters;
            const double errorXMeters = moduleDisplacements[i].xMeters - predictedXMeters;
            const double errorYMeters = moduleDisplacements[i].yMeters - predictedYMeters;
            squaredResidualSum += errorXMeters * errorXMeters + errorYMeters * errorYMeters;
        }
        return std::sqrt(squaredResidualSum);
    }

    bool SwerveOdometryStepBuilder::isGyroJump(double yawMismatchRadians, double timeSeconds) const {
        if (yawMismatchRadians > config.unexpectedGyroJumpThresholdRadians)
            return true;
        // No lower bound: robot code may set the gyro and stamp the call a little after the sample that carries the jump.
        return timeSeconds <= expectedGyroJumpEndTimeSeconds && yawMismatchRadians > config.expectedGyroJumpThresholdRadians;
    }

    /**
     * The slip rejection takes the gyro's yaw change as the chassis's, which a gyro jump's is not.
     */
    bool SwerveOdometryStepBuilder::shouldRejectSlip(bool isGyroJump) const {
        return config.moduleSlipRobustScaleMeters > 0 && !isGyroJump && moduleLocations.size() >= MINIMUM_SLIP_REJECTION_MODULES;
    }

    SwerveOdometryStepBuilder::Displacement SwerveOdometryStepBuilder::calculateSlipRejectingTranslation(double gyroYawChangeRadians) {
        const size_t moduleCount = moduleLocations.size();
        for (size_t i = 0; i < moduleCount; i++) {
            impliedTranslations[i] = {moduleDisplacements[i].xMeters + gyroYawChangeRadians * moduleLocations[i].yMeters,
                                      moduleDisplacements[i].yMeters - gyroYawChangeRadians * moduleLocations[i].xMeters};
        }

        // The median stands even when a module is arbitrarily wrong, so the weights start from a translation the slip did not move.
        const auto calculateMedian = [this, moduleCount](double Displacement::*coordinate) {
            for (size_t i = 0; i < moduleCount; i++)
                medianValues[i] = impliedTranslations[i].*coordinate;
            std::sort(medianValues.begin(), medianValues.end());
            const size_t middle = moduleCount / 2;
            return moduleCount % 2 == 1 ? medianValues[middle] : 0.5 * (medianValues[middle - 1] + medianValues[middle]);
        };
        Displacement translation{calculateMedian(&Displacement::xMeters), calculateMedian(&Displacement::yMeters)};

        const double inverseSquaredScale = 1.0 / (config.moduleSlipRobustScaleMeters * config.moduleSlipRobustScaleMeters);
        for (int iteration = 0; iteration < SLIP_REJECTION_ITERATIONS; iteration++) {
            double weightedXSum = 0, weightedYSum = 0, weightSum = 0;
            for (size_t i = 0; i < moduleCount; i++) {
                const double errorXMeters = impliedTranslations[i].xMeters - translation.xMeters;
                const double errorYMeters = impliedTranslations[i].yMeters - translation.yMeters;
                const double squaredErrorMeters = errorXMeters * errorXMeters + errorYMeters * errorYMeters;
                const double weight = 1.0 / (1.0 + squaredErrorMeters * inverseSquaredScale);
                weightedXSum += weight * impliedTranslations[i].xMeters;
                weightedYSum += weight * impliedTranslations[i].yMeters;
                weightSum += weight;
            }
            if (!(weightSum > 0))
                break;
            translation = {weightedXSum / weightSum, weightedYSum / weightSum};
        }
        return translation;
    }

    PoseStandardDeviations SwerveOdometryStepBuilder::calculateStandardDeviations(double durationSeconds, double stepLengthMeters,
                                                                                  double stepRotationRadians, double yawMismatchRadians,
                                                                                  bool isGyroJump, bool isCollision) const {
        const double translationMeters = config.calculateTranslationStandardDeviationMeters(
                durationSeconds, stepLengthMeters, latestKinematicResidualMeters, yawMismatchRadians, isCollision);
        const double rotationRadians = config.calculateRotationStandardDeviationRadians(durationSeconds, stepRotationRadians, isGyroJump,
                                                                                        isCollision);
        return {translationMeters, translationMeters, translationMeters, rotationRadians, rotationRadians, rotationRadians};
    }
}
