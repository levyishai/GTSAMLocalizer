#include "OdometryCalibration.h"

#include "Inspect.h"
#include "OdometryNoiseModel.h"

#include <cmath>
#include <cstdio>
#include <sstream>

namespace gtsamlocalizer::tools {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        /** A stretch shorter than this turn is left out: the wheels' and the gyro's small errors at its ends weigh too much in it. */
        constexpr double MINIMUM_STRETCH_RADIANS = PI / 2;
        /** Steps this close together, turning the same way, belong to one stretch. */
        constexpr double MAXIMUM_STEP_GAP_SECONDS = 0.05;
        /** Steps overlapping by less than this follow each other, as in the localizer's odometry history. */
        constexpr double TIME_TOLERANCE_SECONDS = 1e-4;
        /** A stretch counts as turning in place only if it moved no faster than this in all, in meters per second. */
        constexpr double MAXIMUM_STRETCH_SPEED_METERS_PER_SECOND = 0.1;
        /** A confirmed result needs this many stretches and this many turns in all, both ways. */
        constexpr size_t MINIMUM_CONFIRMING_STRETCHES = 3;
        constexpr double MINIMUM_CONFIRMING_TURNS = 3;
        /** Left and right turns disagree when their scales differ by more than this and by more than three of their standard deviations. */
        constexpr double MINIMUM_REPORTED_DISAGREEMENT = 0.002;
        /** A result this uncertain is not confirmed: the stretches scatter far more than a wheel radius error can explain. */
        constexpr double MAXIMUM_CONFIRMING_STANDARD_DEVIATION = 0.005;

        struct Combined {
            double scale = NAN;
            double standardDeviation = NAN;
            double turns = 0;
            size_t count = 0;
        };

        /**
         * Combines stretches by how far each turned: the total gyro turn over the total wheel turn, with the weighted spread of the
         * stretches' own scales as the uncertainty.
         */
        Combined combine(const std::vector<SpinStretch> &stretches) {
            Combined combined;
            double gyroSum = 0, wheelSum = 0, weightSum = 0, squaredWeightSum = 0;
            for (const SpinStretch &stretch : stretches) {
                gyroSum += std::abs(stretch.gyroYawRadians);
                wheelSum += std::abs(stretch.wheelYawRadians);
            }
            combined.count = stretches.size();
            combined.turns = gyroSum / (2 * PI);
            if (stretches.empty() || !(wheelSum > 0))
                return combined;
            combined.scale = gyroSum / wheelSum;
            double squaredDeviationSum = 0;
            for (const SpinStretch &stretch : stretches) {
                const double weight = std::abs(stretch.wheelYawRadians);
                const double deviation = stretch.gyroYawRadians / stretch.wheelYawRadians - combined.scale;
                weightSum += weight;
                squaredWeightSum += weight * weight;
                squaredDeviationSum += weight * deviation * deviation;
            }
            if (stretches.size() >= 2) {
                const double effectiveCount = weightSum * weightSum / squaredWeightSum;
                const double variance = squaredDeviationSum / weightSum * effectiveCount / std::max(1.0, effectiveCount - 1);
                combined.standardDeviation = std::sqrt(variance / effectiveCount);
            }
            return combined;
        }

        void findStretches(const LogSegment &segment, std::vector<SpinStretch> &stretches, bool &hasQualitySignals) {
            std::optional<SpinStretch> current;
            gtsam::Pose3 stretchMotion;
            const auto finish = [&]() {
                const double durationSeconds = current.has_value() ? current->endTimeSeconds - current->startTimeSeconds : 0;
                const bool isLongEnough = current.has_value() && durationSeconds > 0 && std::abs(current->gyroYawRadians) >= MINIMUM_STRETCH_RADIANS;
                // The net displacement, not the path length: a real spin's center wobbles a few centimeters at 0.1 m/s and more, and that
                // barely changes the wheels' yaw against the gyro's.
                if (isLongEnough && stretchMotion.translation().head<2>().norm() <= MAXIMUM_STRETCH_SPEED_METERS_PER_SECOND * durationSeconds)
                    stretches.push_back(current.value());
                current.reset();
                stretchMotion = gtsam::Pose3();
            };
            for (const CycleBatch &batch : segment.batches) {
                for (const OdometryStep &step : batch.odometry) {
                    hasQualitySignals |= tools::hasQualitySignals(step);
                    if (!std::isfinite(step.startTimeSeconds) || !std::isfinite(step.endTimeSeconds) ||
                        !(step.endTimeSeconds > step.startTimeSeconds)) {
                        finish();
                        continue;
                    }
                    const double gyroYawRadians = getYawRadians(step);
                    const bool isTurning = tools::hasQualitySignals(step) && isSpinningInPlace(step) &&
                                           step.wheelYawChangeRadians * gyroYawRadians > 0;
                    if (!isTurning) {
                        finish();
                        continue;
                    }
                    const double gapSeconds = current.has_value() ? step.startTimeSeconds - current->endTimeSeconds : 0;
                    const bool continuesStretch = current.has_value() && gapSeconds >= -TIME_TOLERANCE_SECONDS &&
                                                  gapSeconds <= MAXIMUM_STEP_GAP_SECONDS &&
                                                  current->gyroYawRadians * gyroYawRadians > 0;
                    if (!continuesStretch) {
                        finish();
                        current = SpinStretch{segment.name, step.startTimeSeconds, step.endTimeSeconds, 0, 0};
                    }
                    current->endTimeSeconds = std::max(current->endTimeSeconds, step.endTimeSeconds);
                    current->gyroYawRadians += gyroYawRadians;
                    current->wheelYawRadians += step.wheelYawChangeRadians;
                    stretchMotion = stretchMotion * step.motion;
                }
            }
            finish();
        }

        std::string formatScale(double scale) {
            char text[32];
            std::snprintf(text, sizeof(text), "%.5f", scale);
            return text;
        }

        std::string formatTurns(double turns) {
            char text[32];
            std::snprintf(text, sizeof(text), "%.1f", turns);
            return text;
        }

        std::string formatPercent(double fraction) {
            char text[32];
            std::snprintf(text, sizeof(text), "%.3f%%", fraction * 100);
            return text;
        }
    }

    std::optional<OdometryCalibrationResult> calibrateOdometry(const std::vector<LogSegment> &segments,
                                                               const std::vector<LocalizerConfig> &startConfigs, std::string &errorMessage) {
        OdometryCalibrationResult result;
        result.startOdometryScale = startConfigs.empty() ? 1 : startConfigs.front().odometryScale;
        for (const LogSegment &segment : segments) {
            bool hasQualitySignals = false;
            const size_t stretchCount = result.stretches.size();
            findStretches(segment, result.stretches, hasQualitySignals);
            if (!hasQualitySignals)
                result.excludedSegments.push_back(segment.name + ": its odometry steps carry no quality signals (GTSAMOdometryStepBuilder fills them)");
            else if (result.stretches.size() == stretchCount)
                result.excludedSegments.push_back(segment.name + ": no turning in place");
            else
                result.usedSegments.push_back(segment.name);
        }
        if (result.stretches.empty()) {
            errorMessage = "No segment turns in place: spin the robot in place, several full turns each way, at a steady speed";
            for (const std::string &excluded : result.excludedSegments)
                errorMessage += "\n  " + excluded;
            return std::nullopt;
        }

        std::vector<SpinStretch> leftStretches, rightStretches;
        for (const SpinStretch &stretch : result.stretches)
            (stretch.gyroYawRadians > 0 ? leftStretches : rightStretches).push_back(stretch);
        const Combined all = combine(result.stretches), left = combine(leftStretches), right = combine(rightStretches);
        result.odometryScale = all.scale;
        result.standardDeviation = all.standardDeviation;
        result.leftTurns = left.turns;
        result.rightTurns = right.turns;
        if (left.count > 0)
            result.leftScale = left.scale;
        if (right.count > 0)
            result.rightScale = right.scale;

        // A side with a single stretch has no spread of its own, so it is judged by the other side's spread per stretch.
        bool doDirectionsDisagree = false;
        if (left.count > 0 && right.count > 0 && left.count + right.count >= 3) {
            const auto getPerStretchSpread = [](const Combined &side) {
                return side.standardDeviation * std::sqrt(static_cast<double>(side.count));
            };
            const double leftStandardDeviation = left.count >= 2 ? left.standardDeviation : getPerStretchSpread(right);
            const double rightStandardDeviation = right.count >= 2 ? right.standardDeviation : getPerStretchSpread(left);
            const double difference = std::abs(left.scale - right.scale);
            const double differenceStandardDeviation = std::hypot(leftStandardDeviation, rightStandardDeviation);
            doDirectionsDisagree = difference > MINIMUM_REPORTED_DISAGREEMENT && !(difference <= 3 * differenceStandardDeviation);
            if (doDirectionsDisagree)
                result.warnings.push_back("Turning left gives " + formatScale(left.scale) + " and right " + formatScale(right.scale) +
                                          ": a wheel radius error is the same both ways, so check the modules' steering offsets and locations, "
                                          "and wheel slip, before trusting the scale");
        }
        if (left.count == 0 || right.count == 0)
            result.confirmation = "not confirmed: the robot turned one way only, so a direction-dependent error cannot be ruled out";
        else if (all.count < MINIMUM_CONFIRMING_STRETCHES || all.turns < MINIMUM_CONFIRMING_TURNS)
            result.confirmation = "not confirmed: " + std::to_string(all.count) + " stretches of turning in place, " +
                                  formatTurns(all.turns) + " turns (at least " + std::to_string(MINIMUM_CONFIRMING_STRETCHES) +
                                  " stretches and " + formatTurns(MINIMUM_CONFIRMING_TURNS) + " turns needed)";
        else if (doDirectionsDisagree)
            result.confirmation = "not confirmed: left and right turns disagree";
        else if (!(all.standardDeviation <= MAXIMUM_CONFIRMING_STANDARD_DEVIATION))
            result.confirmation = "not confirmed: the stretches scatter too much (std dev " + formatScale(all.standardDeviation) +
                                  "): wheel slip, or turning too fast for the carpet";
        else
            result.confirmation = "confirmed by " + std::to_string(all.count) + " stretches, both ways, that agree";
        result.isConfirmed = result.confirmation.rfind("confirmed by", 0) == 0;
        return result;
    }

    void applyOdometryScale(const std::optional<OdometryCalibrationResult> &odometry, std::vector<LocalizerConfig> &configs, std::ostream &log) {
        if (!odometry.has_value())
            return;
        log << "Odometry scale " << odometry->odometryScale << (odometry->isConfirmed ? "" : ", left out of what follows: " + odometry->confirmation)
            << "\n";
        if (!odometry->isConfirmed)
            return;
        for (LocalizerConfig &config : configs)
            config.odometryScale = odometry->odometryScale;
    }

    std::vector<SpinStretch> findSpinStretches(const LogSegment &segment) {
        std::vector<SpinStretch> stretches;
        bool hasQualitySignals = false;
        findStretches(segment, stretches, hasQualitySignals);
        return stretches;
    }

    std::vector<RobotCode> createRobotCode(const OdometryCalibrationResult &result) {
        char line[160];
        std::snprintf(line, sizeof(line), "    localizerConfig.odometryScale = %.6f;\n", result.odometryScale);
        return {{"wheel scale", line, result.isConfirmed ? "" : result.confirmation,
                 "Use it, or multiply the wheel radius in the drivetrain's constants by it: never both."}};
    }

    std::string formatOdometryReport(const OdometryCalibrationResult &result) {
        std::ostringstream out;
        out << "Odometry scale: " << formatScale(result.odometryScale);
        if (!std::isnan(result.standardDeviation))
            out << " (std dev " << formatScale(result.standardDeviation) << ")";
        out << ", from " << formatScale(result.startOdometryScale) << " in the batch files' config\n";
        out << "  " << result.confirmation << "\n";
        out << "  turned in place: " << formatTurns(result.leftTurns) << " turns left";
        if (result.leftScale.has_value())
            out << " (scale " << formatScale(result.leftScale.value()) << ")";
        out << ", " << formatTurns(result.rightTurns) << " turns right";
        if (result.rightScale.has_value())
            out << " (scale " << formatScale(result.rightScale.value()) << ")";
        out << ", in " << result.stretches.size() << " stretches\n";
        out << "  The robot moves " << formatPercent(result.odometryScale - 1) << " more than its wheels report: multiply the wheel radius in "
            << "the drivetrain's constants by " << formatScale(result.odometryScale) << " (and keep odometryScale at 1), or set the localizer's "
            << "odometryScale to " << formatScale(result.odometryScale) << ".\n";
        out << "  Limits: the gyro's own scale error is in this result, and so is any error in the module locations, which turning in place "
               "cannot tell from the wheel radius.\n";
        const RobotCode robotCode = createRobotCode(result).front();
        out << "  For the robot code, ready to paste (localizerConfig is your GTSAMLocalizerConfig; or multiply the wheel radius instead):\n"
            << (robotCode.unconfirmedReason.empty() ? "" : "    // " + robotCode.unconfirmedReason + "\n") << robotCode.code;
        out << "Segments used: " << result.usedSegments.size() << "\n";
        for (const std::string &excluded : result.excludedSegments)
            out << "  left out: " << excluded << "\n";
        for (const std::string &warning : result.warnings)
            out << "warning: " << warning << "\n";
        return out.str();
    }

    nlohmann::json toJson(const OdometryCalibrationResult &result) {
        nlohmann::json stretches = nlohmann::json::array();
        for (const SpinStretch &stretch : result.stretches)
            stretches.push_back({{"segment", stretch.segmentName}, {"startTimeSeconds", stretch.startTimeSeconds},
                                 {"endTimeSeconds", stretch.endTimeSeconds}, {"gyroYawRadians", stretch.gyroYawRadians},
                                 {"wheelYawRadians", stretch.wheelYawRadians}});
        return {
                {"odometryScale", {{"value", result.odometryScale}, {"start", result.startOdometryScale}, {"estimated", true},
                                   {"standardDeviation", std::isnan(result.standardDeviation) ? nlohmann::json(nullptr)
                                                                                              : nlohmann::json(result.standardDeviation)},
                                   {"confirmed", result.isConfirmed}, {"confirmation", result.confirmation}}},
                {"wheelRadiusFactor", result.odometryScale},
                {"robotCode", toJson(createRobotCode(result))},
                {"turns", {{"left", result.leftTurns}, {"right", result.rightTurns},
                           {"leftScale", result.leftScale.has_value() ? nlohmann::json(result.leftScale.value()) : nlohmann::json(nullptr)},
                           {"rightScale", result.rightScale.has_value() ? nlohmann::json(result.rightScale.value()) : nlohmann::json(nullptr)}}},
                {"stretches", stretches},
                {"segments", {{"used", result.usedSegments}, {"leftOut", result.excludedSegments}}},
                {"warnings", result.warnings}
        };
    }
}
