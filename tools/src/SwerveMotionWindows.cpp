/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "SwerveMotionWindows.h"

#include <cmath>

namespace gtsamlocalizer::tools {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        /**
         * A window ends once its modules have driven this far on average. Encoder noise of a millimeter is then half a percent of the
         * motion, and its square, which is what biases a fit of noisy displacements, is a few parts in a hundred thousand.
         */
        constexpr double WINDOW_DISTANCE_METERS = 0.2;
        /** A stretch that has not driven a window's distance in this long is left out: standing still or creeping adds noise only. */
        constexpr double MAXIMUM_WINDOW_SECONDS = 2;
        /** Steps this close together follow each other, as for the odometry calibration's stretches. */
        constexpr double MAXIMUM_STEP_GAP_SECONDS = 0.05;
        /** Steps overlapping by less than this follow each other, as in the localizer's odometry history. */
        constexpr double TIME_TOLERANCE_SECONDS = 1e-4;
        /** A steering angle that changes by more than this within one step was set anew, as the step builder takes it. */
        constexpr double MAXIMUM_STEERING_CHANGE_RADIANS = PI / 2;
        /** No module drives this far in one odometry step: a reading beyond it is not a distance. */
        constexpr double MAXIMUM_STEP_DISTANCE_METERS = 1;
        /** Below this angle the chord of an arc equals the arc to double precision. */
        constexpr double MINIMUM_ARC_ANGLE_RADIANS = 1e-8;

        double wrapAngle(double radians) {
            return std::remainder(radians, 2 * PI);
        }

        /**
         * @return how much shorter than the arc its chord is, for an arc that turns by the angle
         */
        double getChordFactor(double arcAngleRadians) {
            const double halfAngleRadians = arcAngleRadians / 2;
            return std::abs(halfAngleRadians) < MINIMUM_ARC_ANGLE_RADIANS ? 1 : std::sin(halfAngleRadians) / halfAngleRadians;
        }

        bool hasReadings(const OdometryStep &step, size_t moduleCount) {
            return std::isfinite(step.gyroYawChangeRadians) && step.moduleReadings.size() == moduleCount;
        }

        bool hasSteeringJump(const OdometryStep &step) {
            for (const SwerveModuleReading &reading : step.moduleReadings)
                if (!(std::abs(wrapAngle(reading.endSteeringAngleRadians - reading.startSteeringAngleRadians)) <= MAXIMUM_STEERING_CHANGE_RADIANS))
                    return true;
            return false;
        }

        bool hasUsableReadings(const OdometryStep &step) {
            if (!(std::abs(step.gyroYawChangeRadians) <= PI))
                return false;
            for (const SwerveModuleReading &reading : step.moduleReadings)
                if (!(std::abs(reading.driveDistanceChangeMeters) <= MAXIMUM_STEP_DISTANCE_METERS) ||
                    !std::isfinite(reading.startSteeringAngleRadians) || !std::isfinite(reading.endSteeringAngleRadians))
                    return false;
            return true;
        }

        bool hasUsableTime(const OdometryStep &step) {
            return std::isfinite(step.startTimeSeconds) && std::isfinite(step.endTimeSeconds) && step.endTimeSeconds > step.startTimeSeconds;
        }

        /** The stretch of steps being summed into the next window. */
        class OpenWindow {
        public:
            explicit OpenWindow(size_t moduleCount) : moduleCount(moduleCount) {
                reset();
            }

            void reset() {
                window.moduleDisplacementsMeters.assign(moduleCount, Eigen::Vector2d::Zero());
                window.moduleDisplacementsPerSteeringLag.assign(moduleCount, Eigen::Vector2d::Zero());
                window.gyroYawChangeRadians = 0;
                drivenMeters = 0;
                stepCount = 0;
            }

            /**
             * @return whether the step follows the last one added, for a stretch that has one
             */
            bool follows(const OdometryStep &step) const {
                const double gapSeconds = step.startTimeSeconds - endTimeSeconds;
                return gapSeconds >= -TIME_TOLERANCE_SECONDS && gapSeconds <= MAXIMUM_STEP_GAP_SECONDS;
            }

            /**
             * Adds a step: each module's chord, along the direction halfway through its steering and the robot's turning, in the frame of
             * the window's start.
             */
            void add(const OdometryStep &step) {
                if (stepCount == 0)
                    startTimeSeconds = step.startTimeSeconds;
                double stepDrivenMeters = 0;
                for (size_t i = 0; i < moduleCount; i++) {
                    const SwerveModuleReading &reading = step.moduleReadings[i];
                    const double steeringChangeRadians = wrapAngle(reading.endSteeringAngleRadians - reading.startSteeringAngleRadians);
                    const double directionChangeRadians = steeringChangeRadians + step.gyroYawChangeRadians;
                    const double directionRadians = window.gyroYawChangeRadians + reading.startSteeringAngleRadians + directionChangeRadians / 2;
                    const double chordMeters = reading.driveDistanceChangeMeters * getChordFactor(directionChangeRadians);
                    const Eigen::Vector2d direction(std::cos(directionRadians), std::sin(directionRadians));
                    const double steeringRateRadiansPerSecond = steeringChangeRadians / (step.endTimeSeconds - step.startTimeSeconds);
                    window.moduleDisplacementsMeters[i] += chordMeters * direction;
                    window.moduleDisplacementsPerSteeringLag[i] += chordMeters * steeringRateRadiansPerSecond * Eigen::Vector2d(-direction.y(), direction.x());
                    stepDrivenMeters += std::abs(reading.driveDistanceChangeMeters);
                }
                window.gyroYawChangeRadians += step.gyroYawChangeRadians;
                drivenMeters += stepDrivenMeters / static_cast<double>(moduleCount);
                endTimeSeconds = step.endTimeSeconds;
                stepCount++;
            }

            bool isComplete() const {
                return drivenMeters >= WINDOW_DISTANCE_METERS;
            }

            bool isTooSlow() const {
                return endTimeSeconds - startTimeSeconds > MAXIMUM_WINDOW_SECONDS;
            }

            SwerveMotionWindow window;
            size_t stepCount = 0;

        private:
            size_t moduleCount;
            double drivenMeters = 0;
            double startTimeSeconds = 0;
            double endTimeSeconds = 0;
        };

        /**
         * @return the counter of the reason a step can take no part in any window, or nothing for a step that can
         */
        size_t *findLeftOutCounter(const OdometryStep &step, LeftOutStepCounts &counts) {
            if (step.isCollisionDetected)
                return &counts.collision;
            if (step.isGyroJump)
                return &counts.gyroJump;
            if (!hasUsableTime(step))
                return &counts.unusableTime;
            if (!hasUsableReadings(step))
                return &counts.unusableReading;
            if (hasSteeringJump(step))
                return &counts.steeringJump;
            return nullptr;
        }
    }

    bool hasSwerveModuleReadings(const LogSegment &segment, std::string &errorMessage) {
        const size_t moduleCount = segment.config.swerveModuleLocations.size();
        if (moduleCount == 0) {
            errorMessage = segment.name + " has no swerve module locations: set the config's swerveModuleLocations in the robot code (the "
                                          "array the step builder is made from) and write the batch file again";
            return false;
        }
        size_t stepCount = 0, stepWithoutReadingsCount = 0;
        for (const CycleBatch &batch : segment.batches) {
            for (const OdometryStep &step : batch.odometry) {
                stepCount++;
                stepWithoutReadingsCount += hasReadings(step, moduleCount) ? 0 : 1;
            }
        }
        if (stepWithoutReadingsCount > 0) {
            errorMessage = segment.name + ": " + std::to_string(stepWithoutReadingsCount) + " of its " + std::to_string(stepCount) +
                           " odometry steps do not carry the gyro's reading and one reading for each of the " + std::to_string(moduleCount) +
                           " modules: build the steps with GTSAMOdometryStepBuilder, made from the config's swerveModuleLocations and with "
                           "its config's shouldRecordModuleReadings on, and write the batch file again";
            return false;
        }
        return true;
    }

    void addMotionWindows(const LogSegment &segment, SwerveMotionWindows &windows) {
        OpenWindow open(segment.config.swerveModuleLocations.size());
        bool hasPreviousStep = false;
        const auto leaveOut = [&](size_t &counter) {
            counter += open.stepCount;
            open.reset();
        };
        for (const CycleBatch &batch : segment.batches) {
            for (const OdometryStep &step : batch.odometry) {
                windows.stepCount++;
                size_t *const leftOutCounter = findLeftOutCounter(step, windows.leftOutSteps);
                if (leftOutCounter != nullptr) {
                    leaveOut(windows.leftOutSteps.unfinishedWindow);
                    (*leftOutCounter)++;
                    hasPreviousStep = false;
                    continue;
                }
                if (hasPreviousStep && !open.follows(step)) {
                    leaveOut(windows.leftOutSteps.unfinishedWindow);
                    windows.timeGapCount++;
                }
                hasPreviousStep = true;
                open.add(step);
                if (open.isComplete()) {
                    windows.windows.push_back(open.window);
                    open.reset();
                } else if (open.isTooSlow()) {
                    leaveOut(windows.leftOutSteps.tooSlow);
                }
            }
        }
        leaveOut(windows.leftOutSteps.unfinishedWindow);
    }
}
