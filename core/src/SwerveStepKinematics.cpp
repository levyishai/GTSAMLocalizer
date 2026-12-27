#include "gtsamlocalizer/SwerveStepKinematics.h"

#include "gtsamlocalizer/FdlibmMath.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gtsamlocalizer {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        /** A steering angle that changes by more than this within one step, a quarter turn, is not taken as steering. */
        constexpr double MAXIMUM_STEERING_CHANGE_RADIANS = PI / 2;
        constexpr size_t MINIMUM_MODULE_COUNT_FOR_SLIP_REJECTION = 3;
        /** How many times the modules are weighted again around the translation their weights gave. The weights settle within a few rounds. */
        constexpr int SLIP_REJECTION_ROUND_COUNT = 6;
        /** A direction shorter than this has no angle, as in WPILib's Rotation2d. */
        constexpr double MINIMUM_DIRECTION_LENGTH = 1e-6;
        constexpr size_t TWIST_SIZE = 3;

        /**
         * @return how many whole turns the value holds, as Java's conversion of a double to an int counts them: towards zero, stopping at
         * the int's limits, and zero for NaN
         */
        double countWholeTurns(double turns) {
            constexpr double LARGEST_COUNT = 2147483647.0, SMALLEST_COUNT = -2147483648.0;
            if (std::isnan(turns))
                return 0;
            return std::trunc(std::clamp(turns, SMALLEST_COUNT, LARGEST_COUNT));
        }

        /**
         * @return the pseudo-inverse of the matrix that gives each module's displacement {x - yaw * moduleY, y + yaw * moduleX} from a
         * chassis twist, row by row
         */
        std::vector<double> calculateForwardKinematics(const std::vector<SwerveModuleLocation> &moduleLocations) {
            const Eigen::Index moduleCount = static_cast<Eigen::Index>(moduleLocations.size());
            Eigen::MatrixXd inverseKinematics(moduleCount * 2, TWIST_SIZE);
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

        /** Orders the values as Java's Arrays.sort does, which puts -0 before 0, so the median is the same value to its sign. */
        bool isOrderedBefore(double first, double second) {
            return first < second || (first == second && std::signbit(first) && !std::signbit(second));
        }
    }

    PlanarRotation PlanarRotation::fromRadians(double radians) {
        return {radians, std::cos(radians), std::sin(radians)};
    }

    PlanarRotation PlanarRotation::fromDirection(double x, double y) {
        const double length = fdlibm::hypot(x, y);
        PlanarRotation rotation;
        if (length > MINIMUM_DIRECTION_LENGTH) {
            rotation.cosine = x / length;
            rotation.sine = y / length;
        }
        rotation.radians = fdlibm::atan2(rotation.sine, rotation.cosine);
        return rotation;
    }

    PlanarRotation PlanarRotation::rotateBy(const PlanarRotation &other) const {
        return fromDirection(cosine * other.cosine - sine * other.sine, cosine * other.sine + sine * other.cosine);
    }

    SwerveStepKinematics::SwerveStepKinematics(const std::vector<SwerveModuleLocation> &moduleLocations,
                                               const std::vector<double> &forwardKinematics) :
            moduleLocations(moduleLocations),
            forwardKinematics(forwardKinematics.empty() ? calculateForwardKinematics(moduleLocations) : forwardKinematics),
            impliedTranslations(moduleLocations.size()),
            sortedValues(moduleLocations.size()) {
        if (this->forwardKinematics.size() != TWIST_SIZE * 2 * moduleLocations.size())
            throw std::invalid_argument("The forward kinematics must hold 3 rows of two values per module");
    }

    size_t SwerveStepKinematics::getModuleCount() const {
        return moduleLocations.size();
    }

    PlanarDisplacement SwerveStepKinematics::calculateEndAngleDisplacement(const SwerveModuleStep &moduleStep) {
        return {moduleStep.driveDistanceChangeMeters * moduleStep.endSteeringAngle.cosine,
                moduleStep.driveDistanceChangeMeters * moduleStep.endSteeringAngle.sine};
    }

    PlanarDisplacement SwerveStepKinematics::calculateMidpointAngleDisplacement(const SwerveModuleStep &moduleStep) {
        const double steeringChangeRadians = wrapAngleRadians(moduleStep.endSteeringAngle.radians - moduleStep.startSteeringAngle.radians);
        if (steeringChangeRadians == 0 || std::abs(steeringChangeRadians) > MAXIMUM_STEERING_CHANGE_RADIANS)
            return calculateEndAngleDisplacement(moduleStep);
        const double halfSteeringChangeRadians = steeringChangeRadians / 2;
        const double chordPerArcLength = std::sin(halfSteeringChangeRadians) / halfSteeringChangeRadians;
        const double chordLengthMeters = moduleStep.driveDistanceChangeMeters * chordPerArcLength;
        const PlanarRotation midpointAngle = moduleStep.startSteeringAngle.rotateBy(PlanarRotation::fromRadians(halfSteeringChangeRadians));
        return {chordLengthMeters * midpointAngle.cosine, chordLengthMeters * midpointAngle.sine};
    }

    /**
     * Each value starts from the first module's term and adds the others in order, as the matrix product in WPILib's
     * SwerveDriveKinematics.toTwist2d does, so the sums round the same.
     */
    ChassisTwist SwerveStepKinematics::fitChassisTwist(const std::vector<PlanarDisplacement> &moduleDisplacements) const {
        const size_t columnCount = moduleLocations.size() * 2;
        double twist[TWIST_SIZE] = {0, 0, 0};
        for (size_t row = 0; row < TWIST_SIZE && columnCount > 0; row++) {
            const double *kinematicsRow = forwardKinematics.data() + row * columnCount;
            double total = kinematicsRow[0] * moduleDisplacements[0].xMeters;
            total += kinematicsRow[1] * moduleDisplacements[0].yMeters;
            for (size_t i = 1; i < moduleLocations.size(); i++) {
                total += kinematicsRow[i * 2] * moduleDisplacements[i].xMeters;
                total += kinematicsRow[i * 2 + 1] * moduleDisplacements[i].yMeters;
            }
            twist[row] = total;
        }
        return {twist[0], twist[1], twist[2]};
    }

    double SwerveStepKinematics::calculateKinematicResidualMeters(const ChassisTwist &chassisTwist,
                                                                  const std::vector<PlanarDisplacement> &moduleDisplacements) const {
        double squaredResidualSum = 0;
        for (size_t i = 0; i < moduleLocations.size(); i++) {
            const double predictedXMeters = chassisTwist.xMeters - chassisTwist.yawRadians * moduleLocations[i].yMeters;
            const double predictedYMeters = chassisTwist.yMeters + chassisTwist.yawRadians * moduleLocations[i].xMeters;
            const double errorXMeters = moduleDisplacements[i].xMeters - predictedXMeters;
            const double errorYMeters = moduleDisplacements[i].yMeters - predictedYMeters;
            squaredResidualSum += errorXMeters * errorXMeters + errorYMeters * errorYMeters;
        }
        return std::sqrt(squaredResidualSum);
    }

    bool SwerveStepKinematics::canRejectSlip() const {
        return moduleLocations.size() >= MINIMUM_MODULE_COUNT_FOR_SLIP_REJECTION;
    }

    /**
     * A chassis twist of (dx, dy, yaw) moves the module at (x, y) by (dx - yaw * y, dy + yaw * x), which is solved here for (dx, dy).
     */
    PlanarDisplacement SwerveStepKinematics::calculateSlipRejectingTranslation(const std::vector<PlanarDisplacement> &moduleDisplacements,
                                                                               double yawChangeRadians, double slipScaleMeters) {
        for (size_t i = 0; i < moduleLocations.size(); i++) {
            impliedTranslations[i] = {moduleDisplacements[i].xMeters + yawChangeRadians * moduleLocations[i].yMeters,
                                      moduleDisplacements[i].yMeters - yawChangeRadians * moduleLocations[i].xMeters};
        }
        PlanarDisplacement translation{calculateMedian(&PlanarDisplacement::xMeters), calculateMedian(&PlanarDisplacement::yMeters)};
        for (int round = 0; round < SLIP_REJECTION_ROUND_COUNT; round++)
            translation = calculateWeightedMean(translation, slipScaleMeters);
        return translation;
    }

    double SwerveStepKinematics::calculateMedian(double PlanarDisplacement::*coordinate) {
        for (size_t i = 0; i < impliedTranslations.size(); i++)
            sortedValues[i] = impliedTranslations[i].*coordinate;
        std::sort(sortedValues.begin(), sortedValues.end(), isOrderedBefore);
        const size_t middleIndex = sortedValues.size() / 2;
        return sortedValues.size() % 2 == 1 ? sortedValues[middleIndex] : (sortedValues[middleIndex - 1] + sortedValues[middleIndex]) / 2;
    }

    /**
     * The weight is Cauchy's: 1 / (1 + (distance / scale)^2), which is never zero, so the weights always sum to more than nothing.
     */
    PlanarDisplacement SwerveStepKinematics::calculateWeightedMean(const PlanarDisplacement &center, double slipScaleMeters) const {
        double weightedXSum = 0, weightedYSum = 0, weightSum = 0;
        for (const PlanarDisplacement &translation : impliedTranslations) {
            const double scaledDistance = fdlibm::hypot(center.xMeters - translation.xMeters, center.yMeters - translation.yMeters) / slipScaleMeters;
            const double weight = 1 / (1 + scaledDistance * scaledDistance);
            weightedXSum += weight * translation.xMeters;
            weightedYSum += weight * translation.yMeters;
            weightSum += weight;
        }
        return {weightedXSum / weightSum, weightedYSum / weightSum};
    }

    double wrapAngleRadians(double radians) {
        constexpr double FULL_TURN = PI - -PI;
        radians -= countWholeTurns((radians - -PI) / FULL_TURN) * FULL_TURN;
        radians -= countWholeTurns((radians - PI) / FULL_TURN) * FULL_TURN;
        return radians;
    }
}
