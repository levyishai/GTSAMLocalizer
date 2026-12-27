#pragma once

#include "LogSegment.h"
#include "SwerveMotionWindows.h"

#include <nlohmann/json.hpp>

#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools {
    /** One estimated value of a module, with the two parts of the logs it was checked on. */
    struct SwerveModuleValue {
        double value = 0;
        double standardDeviation = 0;
        /** The value from each part of the logs alone. NaN when a part could not be solved. */
        double firstPartValue = NAN;
        double secondPartValue = NAN;
        bool isConfirmed = false;
        std::string confirmation;
    };

    struct SwerveModuleResult {
        SwerveModuleLocation location;
        /**
         * What the module's wheel radius in the drivetrain's constants is multiplied by. The factors' mean is 1: they say how the modules
         * differ, and the scale they share is the odometry calibration's.
         */
        SwerveModuleValue wheelRadiusFactor;
        /** What is added to the module's steering angle as the robot code reads it, in radians, counter-clockwise positive. */
        SwerveModuleValue steeringOffsetChangeRadians;
    };

    struct SwerveCalibrationResult {
        std::vector<SwerveModuleResult> modules;
        size_t windowCount = 0;
        size_t stepCount = 0;
        LeftOutStepCounts leftOutSteps;
        /** How far the gyro turned in the windows, each way, in turns. */
        double leftTurns = 0;
        double rightTurns = 0;
        /** How many times the solve weighted the windows again before its values stopped changing. */
        int iterationCount = 0;
        /**
         * The kinematic residual: what the modules' displacements over a window leave, per coordinate, that no rigid motion of the robot
         * explains, as a robust standard deviation in meters. Without the values, and with them.
         */
        double startResidualMeters = NAN;
        double residualMeters = NAN;
        /** The same on each part of the logs with the values fitted on the other part, averaged. NaN when a part could not be solved. */
        double heldOutStartResidualMeters = NAN;
        double heldOutResidualMeters = NAN;
        std::vector<std::string> usedSegments;
        std::vector<std::string> warnings;
        bool isConfirmed = false;
        std::string confirmation;
    };

    /**
     * Calibrates each swerve module's wheel radius relative to the others, and its steering offset, from driving. Over a window of
     * driving a rigid robot's modules move together: each module's displacement, with its wheel radius factor and steering offset
     * applied, must equal the robot's translation plus its turn about the module's location. The values that leave the least of the
     * modules' displacements unexplained, over all windows, are the result.
     *
     * The gyro only turns each step into its window's frame and gives the direction of the window's turn; how far the robot turned is
     * fitted from the wheels, per window. So the gyro's scale does not reach the result, and the scale all wheels share cannot be found:
     * the factors are normalized to a mean of 1.
     *
     * The values are the smallest eigenvector of the windows' summed residuals, which treats every module's displacement as measured.
     * A least-squares fit that takes some of them as exact is pulled toward smaller factors by their noise. Windows that fit badly (a
     * wheel slipping) get less weight.
     *
     * A value's standard deviation is the larger of two: what the residuals' variance gives, over the degrees of freedom the windows
     * have left, and the spread of the value when each eighth of the logs is left out in turn, which also sees errors that last longer
     * than a window.
     *
     * The result is confirmed when the logs' two parts (alternating eighths), each solved alone, agree on every value within their
     * uncertainties, and each part's values lower the other part's kinematic residual.
     *
     * @param segments     segments of one robot, each with its module locations and readings (hasSwerveModuleReadings)
     * @param errorMessage set to the reason when there is no result
     * @return the result, or nothing when the segments do not fit together, hold too little driving, do not determine the values, or
     * give values no working drivetrain has
     */
    std::optional<SwerveCalibrationResult> calibrateSwerveModules(const std::vector<LogSegment> &segments, std::string &errorMessage);

    std::string formatSwerveReport(const SwerveCalibrationResult &result);

    /**
     * @return the result as swerve.json. Its values go into the drivetrain's constants by hand; --apply does not take it.
     */
    nlohmann::json toJson(const SwerveCalibrationResult &result);
}
