#include "OdometryNoiseFit.h"

#include "SegmentRun.h"

#include "gtsamlocalizer/CameraModel.h"
#include "gtsamlocalizer/ReprojectionFactor.h"

#include <gtsam/geometry/Pose2.h>

#include <Eigen/Cholesky>
#include <Eigen/QR>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <ostream>
#include <sstream>

namespace gtsamlocalizer::tools {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        /** The windows' lengths, taken in turn. Different lengths tell the odometry's noise, which grows with time, from the fixes', which does not. */
        constexpr std::array<double, 3> WINDOW_LENGTHS_SECONDS = {0.5, 1.0, 2.0};
        /** A window's end fix may be this fraction of its length early or late, and at least this many seconds. */
        constexpr double WINDOW_LENGTH_TOLERANCE = 0.1;
        constexpr double MINIMUM_WINDOW_LENGTH_TOLERANCE_SECONDS = 0.05;
        /** Of the fixes this close together, a window starts at the best one. */
        constexpr double START_FIX_SPAN_SECONDS = 0.05;
        /** Odometry steps farther apart than this leave motion out, so a window with such a gap is not used. */
        constexpr double MAXIMUM_STEP_GAP_SECONDS = 0.001;
        /** A fix is used only if its corners fit this well, in the camera's pixel standard deviations (RMS)... */
        constexpr double MAXIMUM_FIX_RMS_PIXEL_STANDARD_DEVIATIONS = 3;
        /** ...if its position is known this well... */
        constexpr double MAXIMUM_FIX_POSITION_STANDARD_DEVIATION_METERS = 0.1;
        /** ...and if it is this close to the hindsight path: farther is a misplaced tag or the other solution of a single tag. */
        constexpr double MAXIMUM_FIX_DISTANCE_FROM_PATH_METERS = 0.25;
        constexpr double MAXIMUM_FIX_HEADING_FROM_PATH_RADIANS = 5 * PI / 180;
        constexpr int FIX_ITERATIONS = 10;
        /** A window is an outlier when its error is this far out, as a squared Mahalanobis distance: by chance, 1 window in 70000. */
        constexpr double OUTLIER_SQUARED_DISTANCE = 25;
        constexpr int OUTLIER_ROUNDS = 3;
        /** A signal's value is fitted, or dropped, only with this many windows that have its event: a slip, a collision or a gyro jump. */
        constexpr size_t MINIMUM_EVENT_WINDOWS = 5;
        /**
         * A window holds a slip when its kinematic residual or its yaw mismatch grows at least this fast for this long in all. Slower, it is
         * the sensors' own noise, and shorter, the wheels steering around. Every log has both, and neither says how far off the odometry is
         * in a slip.
         */
        constexpr double MINIMUM_SLIP_KINEMATIC_RESIDUAL_METERS_PER_SECOND = 0.2;
        constexpr double MINIMUM_SLIP_YAW_MISMATCH_RADIANS_PER_SECOND = 0.4;
        constexpr double MINIMUM_SLIP_SECONDS = 0.1;
        /** A signal helped when the logs are this unlikely without it. */
        constexpr double SIGNAL_P_VALUE = 0.05;
        /** A fitted value is determined when its standard deviation is at most this fraction of it. */
        constexpr double MAXIMUM_RELATIVE_STANDARD_DEVIATION = 0.5;
        constexpr size_t MINIMUM_WINDOWS = 30;
        /** The held-out check needs this many windows in each half. */
        constexpr size_t MINIMUM_HELD_OUT_WINDOWS = 15;
        constexpr double HELD_OUT_BLOCK_SECONDS = 10;
        constexpr double MAXIMUM_EXPECTED_FIX_NOISE_FACTOR = 2;
        constexpr double MAXIMUM_EXPECTED_OUTLIER_FRACTION = 0.05;
        /** Too unlikely to be considered, for a covariance that is not positive definite. */
        constexpr double IMPOSSIBLE_NEGATIVE_LOG_LIKELIHOOD = 1e30;
        /**
         * The floors stay at least this (in meters or radians per square root of a second): a floor of zero gives a robot at rest a
         * standard deviation of zero, and the localizer drops such steps.
         */
        constexpr double MINIMUM_FLOOR = 1e-4;
        /** The fixes' covariance factor stays positive, so the fixes keep a finite weight. */
        constexpr double MINIMUM_FIX_FACTOR = 1e-4;
        /** Logged variances follow the formula exactly when they are this close to it, relative to their size. */
        constexpr double EXACT_TOLERANCE = 1e-6;

        /**
         * What the fit works on: the squares of the formula's values. The covariances are linear in them, so the likelihood behaves well down
         * to a value of zero.
         */
        enum Parameter : size_t {
            FLOOR,
            PER_METER,
            RESIDUAL_GAIN,
            MISMATCH_GAIN,
            ROTATION_FLOOR,
            ROTATION_PER_RADIAN,
            GYRO_JUMP,
            COLLISION_FACTOR,
            /** The factor on the fixes' covariances, which the fit needs but the formula does not have. */
            FIX_FACTOR,
            PARAMETER_COUNT
        };
        using Parameters = std::array<double, PARAMETER_COUNT>;
        using ParameterFlags = std::array<bool, PARAMETER_COUNT>;
        const std::array<const char *, PARAMETER_COUNT> PARAMETER_NAMES = {
                "translationStandardDeviationFloorMetersPerSquareRootSecond", "translationStandardDeviationMetersPerSquareRootMeter",
                "kinematicResidualSpeedGainSquareRootSeconds", "yawMismatchSpeedGainMeterSquareRootSecondsPerRadian",
                "rotationStandardDeviationFloorRadiansPerSquareRootSecond", "rotationStandardDeviationRadiansPerSquareRootRadian",
                "gyroJumpRotationStandardDeviationRadians", "collisionStandardDeviationFactor", "fixNoiseFactor"
        };

        double getLowerBound(size_t parameter) {
            if (parameter == FIX_FACTOR)
                return MINIMUM_FIX_FACTOR;
            return parameter == FLOOR || parameter == ROTATION_FLOOR ? MINIMUM_FLOOR * MINIMUM_FLOOR : 0;
        }

        bool isSignal(size_t parameter) {
            return parameter == RESIDUAL_GAIN || parameter == MISMATCH_GAIN || parameter == GYRO_JUMP || parameter == COLLISION_FACTOR;
        }

        /** @return a signal's value without it, which is its own square: no added noise, or no collision factor */
        double getDroppedValue(size_t parameter) {
            return parameter == COLLISION_FACTOR ? 1 : 0;
        }

        double square(double value) {
            return value * value;
        }

        Parameters toParameters(const OdometryNoiseModel &model) {
            return {square(model.translationStandardDeviationFloorMetersPerSquareRootSecond),
                    square(model.translationStandardDeviationMetersPerSquareRootMeter),
                    square(model.kinematicResidualSpeedGainSquareRootSeconds),
                    square(model.yawMismatchSpeedGainMeterSquareRootSecondsPerRadian),
                    square(model.rotationStandardDeviationFloorRadiansPerSquareRootSecond),
                    square(model.rotationStandardDeviationRadiansPerSquareRootRadian),
                    square(model.gyroJumpRotationStandardDeviationRadians), square(model.collisionStandardDeviationFactor), 1};
        }

        OdometryNoiseModel toModel(const Parameters &parameters) {
            OdometryNoiseModel model;
            model.translationStandardDeviationFloorMetersPerSquareRootSecond = std::sqrt(parameters[FLOOR]);
            model.translationStandardDeviationMetersPerSquareRootMeter = std::sqrt(parameters[PER_METER]);
            model.kinematicResidualSpeedGainSquareRootSeconds = std::sqrt(parameters[RESIDUAL_GAIN]);
            model.yawMismatchSpeedGainMeterSquareRootSecondsPerRadian = std::sqrt(parameters[MISMATCH_GAIN]);
            model.rotationStandardDeviationFloorRadiansPerSquareRootSecond = std::sqrt(parameters[ROTATION_FLOOR]);
            model.rotationStandardDeviationRadiansPerSquareRootRadian = std::sqrt(parameters[ROTATION_PER_RADIAN]);
            model.gyroJumpRotationStandardDeviationRadians = std::sqrt(parameters[GYRO_JUMP]);
            model.collisionStandardDeviationFactor = std::sqrt(parameters[COLLISION_FACTOR]);
            return model;
        }

        /**
         * @return the standard deviation of a value, from its square's: how much larger the value is with its square one standard deviation
         * larger, which also holds for a value fitted at zero
         */
        double toValueStandardDeviation(double squaredValue, double squaredValueStandardDeviation) {
            return std::sqrt(squaredValue + squaredValueStandardDeviation) - std::sqrt(squaredValue);
        }

        /** An odometry step in the plane, with what the noise formula reads from it. */
        struct PlanarStep {
            double startTimeSeconds = 0;
            double endTimeSeconds = 0;
            /** The motion with the config's odometry scale, as the localizer uses it. */
            gtsam::Pose2 motion;
            bool hasQualitySignals = false;
            /** What the step adds to its variances for each of the formula's squared values, as OdometryNoiseModel.h says. */
            std::array<double, 4> translationInputs{};
            std::array<double, 3> rotationInputs{};
            bool isGyroJump = false;
            bool isKinematicSlip = false;
            bool isYawSlip = false;
            bool isCollision = false;
            double loggedTranslationStandardDeviation = 0;
            double loggedYStandardDeviation = 0;
            double loggedYawStandardDeviation = 0;
        };

        std::vector<PlanarStep> collectSteps(const LogSegment &segment, double odometryScale) {
            std::vector<PlanarStep> steps;
            for (const CycleBatch &batch : segment.batches) {
                for (const OdometryStep &step : batch.odometry) {
                    PlanarStep planar;
                    planar.startTimeSeconds = step.startTimeSeconds;
                    planar.endTimeSeconds = step.endTimeSeconds;
                    const double yawRadians = getYawRadians(step);
                    planar.motion = gtsam::Pose2(odometryScale * step.motion.x(), odometryScale * step.motion.y(), yawRadians);
                    planar.hasQualitySignals = hasQualitySignals(step);
                    if (planar.hasQualitySignals) {
                        const double durationSeconds = step.endTimeSeconds - step.startTimeSeconds;
                        const double yawMismatchRadians = step.isGyroJump ? 0 : std::abs(std::remainder(step.wheelYawChangeRadians - yawRadians, 2 * PI));
                        planar.translationInputs = calculateTranslationVarianceInputs(durationSeconds, std::hypot(step.motion.x(), step.motion.y()),
                                                                                      step.kinematicResidualMeters, yawMismatchRadians);
                        planar.rotationInputs = calculateRotationVarianceInputs(durationSeconds, yawRadians, step.isGyroJump);
                        planar.isGyroJump = step.isGyroJump;
                        planar.isKinematicSlip = step.kinematicResidualMeters >= MINIMUM_SLIP_KINEMATIC_RESIDUAL_METERS_PER_SECOND * durationSeconds;
                        planar.isYawSlip = yawMismatchRadians >= MINIMUM_SLIP_YAW_MISMATCH_RADIANS_PER_SECOND * durationSeconds;
                        planar.isCollision = step.isCollisionDetected;
                    }
                    planar.loggedTranslationStandardDeviation = step.standardDeviations.x;
                    planar.loggedYStandardDeviation = step.standardDeviations.y;
                    planar.loggedYawStandardDeviation = step.standardDeviations.yaw;
                    steps.push_back(planar);
                }
            }
            std::stable_sort(steps.begin(), steps.end(), [](const PlanarStep &first, const PlanarStep &second) {
                return first.startTimeSeconds < second.startTimeSeconds;
            });
            return steps;
        }

        /**
         * Solves a linear least squares problem that must fit exactly, over the inputs' columns that are not all zero, for values of zero or
         * more.
         *
         * @return the values, with the fallback's for the columns that are all zero, or nothing if the inputs do not determine the values or
         * no values of zero or more fit exactly
         */
        template<size_t N>
        std::optional<std::array<double, N>> solveExactly(const std::vector<std::array<double, N>> &inputs, const std::vector<double> &values,
                                                          const std::array<double, N> &fallback) {
            std::vector<size_t> columns;
            for (size_t column = 0; column < N; column++)
                if (std::any_of(inputs.begin(), inputs.end(), [&](const std::array<double, N> &row) { return row[column] != 0; }))
                    columns.push_back(column);
            if (columns.empty() || inputs.size() < columns.size())
                return std::nullopt;
            Eigen::MatrixXd matrix(inputs.size(), columns.size());
            Eigen::VectorXd vector(inputs.size());
            for (size_t row = 0; row < inputs.size(); row++) {
                for (size_t column = 0; column < columns.size(); column++)
                    matrix(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(column)) = inputs[row][columns[column]];
                vector(static_cast<Eigen::Index>(row)) = values[row];
            }
            const Eigen::ColPivHouseholderQR<Eigen::MatrixXd> decomposition(matrix);
            if (decomposition.rank() < static_cast<Eigen::Index>(columns.size()))
                return std::nullopt;
            // A value of zero can come out a hair below it.
            const Eigen::VectorXd solution = decomposition.solve(vector).cwiseMax(0.0);
            const double tolerance = EXACT_TOLERANCE * vector.maxCoeff();
            if (!((matrix * solution - vector).cwiseAbs().maxCoeff() <= tolerance))
                return std::nullopt;
            std::array<double, N> result = fallback;
            for (size_t column = 0; column < columns.size(); column++)
                result[columns[column]] = solution(static_cast<Eigen::Index>(column));
            return result;
        }

        /**
         * @return the factor that turns every value into its multiple in the same place, or the fallback without values, or nothing if
         * the multiples differ
         */
        std::optional<double> findCommonFactor(const std::vector<double> &values, const std::vector<double> &bases, double fallback) {
            if (values.empty())
                return fallback;
            if (!std::isfinite(bases.front()) || bases.front() == 0)
                return std::nullopt;
            const double factor = values.front() / bases.front();
            if (!std::isfinite(factor))
                return std::nullopt;
            for (size_t i = 0; i < values.size(); i++)
                if (!(std::abs(values[i] - factor * bases[i]) <= 1e-12 + EXACT_TOLERANCE * std::abs(values[i])))
                    return std::nullopt;
            return factor;
        }

        double evaluate(const std::array<double, 4> &values, const std::array<double, 4> &inputs) {
            return values[0] * inputs[0] + values[1] * inputs[1] + values[2] * inputs[2] + values[3] * inputs[3];
        }

        double evaluate(const std::array<double, 3> &values, const std::array<double, 3> &inputs) {
            return values[0] * inputs[0] + values[1] * inputs[1] + values[2] * inputs[2];
        }

        /**
         * @return the formula's values the steps' logged standard deviations were computed with, when every step follows the formula exactly
         * (as a step builder that uses the formula computes them), or nothing
         */
        std::optional<OdometryNoiseModel> recoverModel(const std::vector<const PlanarStep *> &steps) {
            const OdometryNoiseModel defaults;
            const Parameters fallback = toParameters(defaults);
            std::vector<std::array<double, 4>> translationInputs;
            std::vector<double> translationValues;
            std::vector<std::array<double, 2>> rotationInputs;
            std::vector<double> rotationValues;
            for (const PlanarStep *step : steps) {
                if (!(step->loggedTranslationStandardDeviation == step->loggedYStandardDeviation))
                    return std::nullopt;
                if (step->isCollision)
                    continue;
                translationInputs.push_back(step->translationInputs);
                translationValues.push_back(square(step->loggedTranslationStandardDeviation));
                if (!step->isGyroJump) {
                    rotationInputs.push_back({step->rotationInputs[0], step->rotationInputs[1]});
                    rotationValues.push_back(square(step->loggedYawStandardDeviation));
                }
            }
            const std::optional<std::array<double, 4>> translation = solveExactly<4>(
                    translationInputs, translationValues, {fallback[FLOOR], fallback[PER_METER], fallback[RESIDUAL_GAIN], fallback[MISMATCH_GAIN]});
            const std::optional<std::array<double, 2>> rotation = solveExactly<2>(rotationInputs, rotationValues,
                                                                                   {fallback[ROTATION_FLOOR], fallback[ROTATION_PER_RADIAN]});
            if (!translation.has_value() || !rotation.has_value())
                return std::nullopt;

            // The squared collision factor multiplies a step's whole variance, so a collision's translation gives it; the gyro jump's is what
            // a jump step adds to its rotation variance, inside the factor on a collision.
            std::vector<double> jumpValues, jumpBases, collisionValues, collisionBases;
            for (const PlanarStep *step : steps) {
                if (step->isCollision) {
                    collisionValues.push_back(square(step->loggedTranslationStandardDeviation));
                    collisionBases.push_back(evaluate(translation.value(), step->translationInputs));
                }
            }
            const std::optional<double> collision = findCommonFactor(collisionValues, collisionBases, fallback[COLLISION_FACTOR]);
            if (!collision.has_value() || !std::isfinite(collision.value()) || !(collision.value() > 0))
                return std::nullopt;
            const std::array<double, 3> rotationValuesWithoutJump = {rotation.value()[0], rotation.value()[1], 0};
            for (const PlanarStep *step : steps) {
                if (step->isGyroJump) {
                    jumpValues.push_back(square(step->loggedYawStandardDeviation) / (step->isCollision ? collision.value() : 1) -
                                         evaluate(rotationValuesWithoutJump, step->rotationInputs));
                    jumpBases.push_back(1);
                }
            }
            const std::optional<double> jump = findCommonFactor(jumpValues, jumpBases, fallback[GYRO_JUMP]);
            if (!jump.has_value())
                return std::nullopt;
            const std::array<double, 3> rotationWithJump = {rotation.value()[0], rotation.value()[1], jump.value()};
            for (const PlanarStep *step : steps) {
                const double expected = collision.value() * evaluate(rotationWithJump, step->rotationInputs);
                if (step->isCollision && !(std::abs(square(step->loggedYawStandardDeviation) - expected) <= EXACT_TOLERANCE * expected))
                    return std::nullopt;
            }
            return toModel({translation.value()[0], translation.value()[1], translation.value()[2], translation.value()[3], rotation.value()[0],
                            rotation.value()[1], jump.value(), collision.value(), 1});
        }

        /** The robot's pose from one frame's corners alone. */
        struct Fix {
            double timeSeconds = 0;
            gtsam::Pose2 pose;
            /** In the pose's own tangent space {x, y, heading}. */
            gtsam::Matrix3 covariance = gtsam::Matrix3::Identity();
        };

        /**
         * Solves the robot's pose in the plane from one frame, by Gauss-Newton on the corners' pixel errors, with the robot's height, roll and
         * pitch as the hindsight path has them (on the floor), starting from the hindsight pose.
         *
         * @return the fix, or nothing if the frame does not give a good one
         */
        std::optional<Fix> solveFix(const FrameSample &sample, const LocalizerConfig &config) {
            const auto camera = config.cameras.find(sample.frame.cameraID);
            if (camera == config.cameras.end())
                return std::nullopt;
            const gtsam::Pose3 robotToCamera = sample.tilt * sample.frame.robotToCamera.value_or(camera->second.robotToCamera);
            ReprojectionFactor::Measurement measurement;
            measurement.maximumNormalizedRadius = CameraModel::calculateMaximumNormalizedRadius(camera->second.intrinsics);

            Eigen::MatrixXd jacobian;
            Eigen::VectorXd errors;
            const auto linearize = [&](const gtsam::Pose3 &fieldToRobot) {
                std::vector<Eigen::Matrix<double, 8, 3>> tagJacobians;
                std::vector<Eigen::Matrix<double, 8, 1>> tagErrors;
                for (const TagObservation &tag : sample.frame.tags) {
                    const auto tagConfig = config.tags.find(tag.tagID);
                    if (tagConfig == config.tags.end())
                        continue;
                    const std::array<Eigen::Vector3d, 4> corners = getTagCornersInTagFrame(tagConfig->second.sizeMeters);
                    Eigen::Matrix<double, 8, 3> tagJacobian;
                    Eigen::Matrix<double, 8, 1> tagError;
                    bool isProjected = true;
                    for (int corner = 0; corner < 4 && isProjected; corner++) {
                        measurement.cornerInTagFrame = corners[corner];
                        ReprojectionFactor::Jacobians jacobians;
                        const std::optional<Eigen::Vector2d> pixel = ReprojectionFactor::predictPixel(
                                fieldToRobot, measurement, tagConfig->second.fieldToTag, robotToCamera, camera->second.intrinsics, 0, &jacobians);
                        if (!pixel.has_value()) {
                            isProjected = false;
                            break;
                        }
                        for (int axis = 0; axis < 2; axis++) {
                            // The pose's tangent is {roll, pitch, yaw, x, y, z}: the plane's {x, y, heading} are 3, 4 and 2.
                            tagJacobian.row(corner * 2 + axis) << jacobians.robotPose(axis, 3), jacobians.robotPose(axis, 4),
                                    jacobians.robotPose(axis, 2);
                            tagError(corner * 2 + axis) = (*pixel)(axis) - tag.cornersPixels[corner * 2 + axis];
                        }
                    }
                    if (isProjected) {
                        tagJacobians.push_back(tagJacobian);
                        tagErrors.push_back(tagError);
                    }
                }
                jacobian.resize(static_cast<Eigen::Index>(8 * tagJacobians.size()), 3);
                errors.resize(static_cast<Eigen::Index>(8 * tagErrors.size()));
                for (size_t i = 0; i < tagJacobians.size(); i++) {
                    jacobian.middleRows<8>(static_cast<Eigen::Index>(8 * i)) = tagJacobians[i];
                    errors.segment<8>(static_cast<Eigen::Index>(8 * i)) = tagErrors[i];
                }
                return !tagJacobians.empty();
            };

            gtsam::Pose3 fieldToRobot = sample.fieldToRobot;
            for (int iteration = 0; iteration < FIX_ITERATIONS; iteration++) {
                if (!linearize(fieldToRobot))
                    return std::nullopt;
                const gtsam::Vector3 step = (jacobian.transpose() * jacobian).ldlt().solve(-jacobian.transpose() * errors);
                if (!step.allFinite())
                    return std::nullopt;
                gtsam::Vector6 tangent;
                tangent << 0, 0, step(2), step(0), step(1), 0;
                fieldToRobot = fieldToRobot * gtsam::Pose3::Expmap(tangent);
                if (step.norm() < 1e-10)
                    break;
            }
            if (!linearize(fieldToRobot))
                return std::nullopt;
            const gtsam::Matrix3 information = jacobian.transpose() * jacobian;
            const Eigen::LLT<gtsam::Matrix3> decomposition(information);
            if (decomposition.info() != Eigen::Success)
                return std::nullopt;
            const double pixelStandardDeviation = camera->second.pixelStandardDeviation;
            const double rmsPixels = std::sqrt(errors.squaredNorm() / static_cast<double>(errors.size()));
            if (!(rmsPixels <= MAXIMUM_FIX_RMS_PIXEL_STANDARD_DEVIATIONS * pixelStandardDeviation))
                return std::nullopt;

            Fix fix;
            fix.timeSeconds = sample.captureTimeSeconds;
            fix.pose = gtsam::Pose2(fieldToRobot.x(), fieldToRobot.y(), fieldToRobot.rotation().yaw());
            fix.covariance = pixelStandardDeviation * pixelStandardDeviation * decomposition.solve(gtsam::Matrix3::Identity());
            const double headingDifferenceRadians = std::abs(std::remainder(fieldToRobot.rotation().yaw() - sample.fieldToRobot.rotation().yaw(),
                                                                            2 * PI));
            if (!(std::sqrt(std::max(fix.covariance(0, 0), fix.covariance(1, 1))) <= MAXIMUM_FIX_POSITION_STANDARD_DEVIATION_METERS) ||
                !((fieldToRobot.translation() - sample.fieldToRobot.translation()).head<2>().norm() <= MAXIMUM_FIX_DISTANCE_FROM_PATH_METERS) ||
                !(headingDifferenceRadians <= MAXIMUM_FIX_HEADING_FROM_PATH_RADIANS))
                return std::nullopt;
            return fix;
        }

        double getPositionVariance(const Fix &fix) {
            return fix.covariance(0, 0) + fix.covariance(1, 1);
        }

        /** The odometry between two fixes, against the fixes' own motion. */
        struct Window {
            size_t segmentIndex = 0;
            double startTimeSeconds = 0;
            size_t lengthIndex = 0;
            /** The half of the logs the window is in, for the held-out check. */
            int half = 0;
            /** The odometry's motion against the fixes', in the tangent space {x, y, heading} at the odometry's end. */
            gtsam::Vector3 error = gtsam::Vector3::Zero();
            /**
             * The odometry's covariance over the window is the sum, over the steps without a collision (group 0) and with one (group 1, times
             * the squared collision factor), of every squared value of the formula times its term: translationTerms[group][k] for the
             * translation's value k, and the same for the rotation's.
             */
            std::array<std::array<gtsam::Matrix3, 4>, 2> translationTerms;
            std::array<std::array<gtsam::Matrix3, 3>, 2> rotationTerms;
            /** The odometry's covariance from the steps' logged standard deviations. */
            gtsam::Matrix3 loggedCovariance = gtsam::Matrix3::Zero();
            /** The two fixes' covariance, in the same tangent space as the error. */
            gtsam::Matrix3 fixCovariance = gtsam::Matrix3::Zero();
            bool hasCollision = false;
            bool hasGyroJump = false;
            double kinematicSlipSeconds = 0;
            double yawSlipSeconds = 0;
        };

        /**
         * @return the window between two fixes, or nothing if the odometry does not cover it without gaps and with the quality signals
         */
        std::optional<Window> createWindow(const std::vector<PlanarStep> &steps, const Fix &startFix, const Fix &endFix) {
            const double startSeconds = startFix.timeSeconds;
            const double endSeconds = endFix.timeSeconds;
            auto first = std::upper_bound(steps.begin(), steps.end(), startSeconds, [](double timeSeconds, const PlanarStep &step) {
                return timeSeconds < step.endTimeSeconds;
            });
            if (first == steps.end() || first->startTimeSeconds > startSeconds + 1e-9)
                return std::nullopt;
            auto last = first;
            while (last != steps.end() && last->endTimeSeconds < endSeconds - 1e-9) {
                const auto next = std::next(last);
                if (next == steps.end() || next->startTimeSeconds - last->endTimeSeconds > MAXIMUM_STEP_GAP_SECONDS)
                    return std::nullopt;
                last = next;
            }
            if (last == steps.end())
                return std::nullopt;

            Window window;
            for (auto &group : window.translationTerms)
                group.fill(gtsam::Matrix3::Zero());
            for (auto &group : window.rotationTerms)
                group.fill(gtsam::Matrix3::Zero());
            // From the last step back, so each step's noise can be carried to the window's end through the motion after it.
            gtsam::Pose2 motionAfter;
            for (auto step = std::next(last); step != first;) {
                --step;
                if (!step->hasQualitySignals)
                    return std::nullopt;
                const double durationSeconds = step->endTimeSeconds - step->startTimeSeconds;
                const double fraction = durationSeconds <= 0 ? 1 : std::clamp(
                        (std::min(step->endTimeSeconds, endSeconds) - std::max(step->startTimeSeconds, startSeconds)) / durationSeconds, 0.0, 1.0);
                const gtsam::Pose2 motion = fraction == 1 ? step->motion : gtsam::Pose2::Expmap(fraction * gtsam::Pose2::Logmap(step->motion));
                const gtsam::Matrix3 adjoint = motionAfter.inverse().AdjointMap();
                const gtsam::Matrix3 translationBasis = adjoint.leftCols<2>() * adjoint.leftCols<2>().transpose();
                const gtsam::Matrix3 rotationBasis = adjoint.col(2) * adjoint.col(2).transpose();
                // A part of a step gets that fraction of the step's variance, as the logged standard deviations are taken below.
                const int group = step->isCollision ? 1 : 0;
                for (size_t k = 0; k < 4; k++)
                    window.translationTerms[group][k] += fraction * step->translationInputs[k] * translationBasis;
                for (size_t k = 0; k < 3; k++)
                    window.rotationTerms[group][k] += fraction * step->rotationInputs[k] * rotationBasis;
                const gtsam::Vector3 loggedVariances(step->loggedTranslationStandardDeviation * step->loggedTranslationStandardDeviation,
                                                     step->loggedYStandardDeviation * step->loggedYStandardDeviation,
                                                     step->loggedYawStandardDeviation * step->loggedYawStandardDeviation);
                window.loggedCovariance += fraction * adjoint * loggedVariances.asDiagonal() * adjoint.transpose();
                window.hasCollision = window.hasCollision || step->isCollision;
                window.hasGyroJump = window.hasGyroJump || step->isGyroJump;
                if (step->isKinematicSlip)
                    window.kinematicSlipSeconds += fraction * durationSeconds;
                if (step->isYawSlip)
                    window.yawSlipSeconds += fraction * durationSeconds;
                motionAfter = motion * motionAfter;
            }
            const gtsam::Pose2 &odometryMotion = motionAfter;
            window.startTimeSeconds = startSeconds;
            window.error = gtsam::Pose2::Logmap(startFix.pose.between(endFix.pose).between(odometryMotion));
            const gtsam::Matrix3 startAdjoint = odometryMotion.inverse().AdjointMap();
            window.fixCovariance = startAdjoint * startFix.covariance * startAdjoint.transpose() + endFix.covariance;
            return window;
        }

        /**
         * @return the best fix (the smallest position variance) of the fixes from the first index on whose times are at most the latest
         * time, with the index past them
         */
        std::pair<size_t, size_t> findBestFix(const std::vector<Fix> &fixes, size_t firstIndex, double latestTimeSeconds) {
            size_t bestIndex = firstIndex;
            size_t index = firstIndex;
            for (; index < fixes.size() && fixes[index].timeSeconds <= latestTimeSeconds; index++)
                if (getPositionVariance(fixes[index]) < getPositionVariance(fixes[bestIndex]))
                    bestIndex = index;
            return {bestIndex, index};
        }

        /**
         * Tiles a segment with windows of the lengths in turn, each from the best fix at its start to the best fix near its length, with no
         * fix or step shared between windows.
         */
        std::vector<Window> createWindows(const std::vector<PlanarStep> &steps, const std::vector<Fix> &fixes, size_t segmentIndex) {
            std::vector<Window> windows;
            size_t lengthIndex = 0;
            size_t index = 0;
            while (index < fixes.size()) {
                const auto [startIndex, afterStartIndex] = findBestFix(fixes, index, fixes[index].timeSeconds + START_FIX_SPAN_SECONDS);
                const Fix &startFix = fixes[startIndex];
                const double lengthSeconds = WINDOW_LENGTHS_SECONDS[lengthIndex];
                const double toleranceSeconds = std::max(WINDOW_LENGTH_TOLERANCE * lengthSeconds, MINIMUM_WINDOW_LENGTH_TOLERANCE_SECONDS);
                size_t endSearchIndex = startIndex + 1;
                while (endSearchIndex < fixes.size() && fixes[endSearchIndex].timeSeconds < startFix.timeSeconds + lengthSeconds - toleranceSeconds)
                    endSearchIndex++;
                if (endSearchIndex >= fixes.size() || fixes[endSearchIndex].timeSeconds > startFix.timeSeconds + lengthSeconds + toleranceSeconds) {
                    index = afterStartIndex;
                    continue;
                }
                const auto [endIndex, afterEndIndex] = findBestFix(fixes, endSearchIndex, startFix.timeSeconds + lengthSeconds + toleranceSeconds);
                std::optional<Window> window = createWindow(steps, startFix, fixes[endIndex]);
                if (!window.has_value()) {
                    index = afterStartIndex;
                    continue;
                }
                window->segmentIndex = segmentIndex;
                window->lengthIndex = lengthIndex;
                window->half = static_cast<int>(std::floor((startFix.timeSeconds - fixes.front().timeSeconds) / HELD_OUT_BLOCK_SECONDS)) % 2;
                windows.push_back(std::move(window.value()));
                lengthIndex = (lengthIndex + 1) % WINDOW_LENGTHS_SECONDS.size();
                index = endIndex + 1;
                while (index < fixes.size() && fixes[index].timeSeconds <= fixes[endIndex].timeSeconds)
                    index++;
            }
            return windows;
        }

        /** How the odometry's covariance is computed: by the formula, or from the steps' logged standard deviations. */
        enum class NoiseSource {
            FORMULA,
            LOGGED
        };

        /** @return the covariance of the window's steps without a collision (group 0) or with one (group 1), without the collision factor */
        gtsam::Matrix3 calculateGroupCovariance(const Window &window, const Parameters &parameters, int group) {
            gtsam::Matrix3 covariance = gtsam::Matrix3::Zero();
            for (size_t k = 0; k < 4; k++)
                covariance += parameters[FLOOR + k] * window.translationTerms[group][k];
            for (size_t k = 0; k < 3; k++)
                covariance += parameters[ROTATION_FLOOR + k] * window.rotationTerms[group][k];
            return covariance;
        }

        gtsam::Matrix3 calculateOdometryCovariance(const Window &window, const Parameters &parameters, NoiseSource source) {
            if (source == NoiseSource::LOGGED)
                return window.loggedCovariance;
            gtsam::Matrix3 covariance = gtsam::Matrix3::Zero();
            for (int group = 0; group < (window.hasCollision ? 2 : 1); group++)
                covariance += (group == 1 ? parameters[COLLISION_FACTOR] : 1.0) * calculateGroupCovariance(window, parameters, group);
            return covariance;
        }

        gtsam::Matrix3 calculateCovariance(const Window &window, const Parameters &parameters, NoiseSource source) {
            return calculateOdometryCovariance(window, parameters, source) + parameters[FIX_FACTOR] * window.fixCovariance;
        }

        double calculateNegativeLogLikelihood(const gtsam::Vector3 &error, const gtsam::Matrix3 &covariance) {
            const Eigen::LLT<gtsam::Matrix3> decomposition(covariance);
            if (decomposition.info() != Eigen::Success)
                return IMPOSSIBLE_NEGATIVE_LOG_LIKELIHOOD;
            const gtsam::Vector3 whitened = decomposition.matrixL().solve(error);
            const double logDeterminant = 2 * decomposition.matrixLLT().diagonal().array().log().sum();
            const double value = 0.5 * (whitened.squaredNorm() + logDeterminant + 3 * std::log(2 * PI));
            return std::isfinite(value) ? value : IMPOSSIBLE_NEGATIVE_LOG_LIKELIHOOD;
        }

        double calculateNegativeLogLikelihood(const std::vector<const Window *> &windows, const Parameters &parameters, NoiseSource source) {
            double sum = 0;
            for (const Window *window : windows)
                sum += calculateNegativeLogLikelihood(window->error, calculateCovariance(*window, parameters, source));
            return sum;
        }

        /**
         * @return the negative log-likelihood with each window's squared distance capped at the outliers': windows of the half a fit did not
         * see are all scored, outliers too, and the cap keeps one blunder from deciding the comparison
         */
        double calculateCappedNegativeLogLikelihood(const std::vector<const Window *> &windows, const Parameters &parameters, NoiseSource source) {
            double sum = 0;
            for (const Window *window : windows) {
                const Eigen::LLT<gtsam::Matrix3> decomposition(calculateCovariance(*window, parameters, source));
                if (decomposition.info() != Eigen::Success)
                    return IMPOSSIBLE_NEGATIVE_LOG_LIKELIHOOD;
                const double squaredDistance = std::min(decomposition.matrixL().solve(window->error).squaredNorm(), OUTLIER_SQUARED_DISTANCE);
                const double logDeterminant = 2 * decomposition.matrixLLT().diagonal().array().log().sum();
                sum += 0.5 * (squaredDistance + logDeterminant + 3 * std::log(2 * PI));
            }
            return std::isfinite(sum) ? sum : IMPOSSIBLE_NEGATIVE_LOG_LIKELIHOOD;
        }

        double calculateSquaredDistance(const Window &window, const Parameters &parameters, NoiseSource source) {
            const Eigen::LLT<gtsam::Matrix3> decomposition(calculateCovariance(window, parameters, source));
            return decomposition.info() == Eigen::Success ? decomposition.matrixL().solve(window.error).squaredNorm() : INFINITY;
        }

        /**
         * @return the derivatives of a window's covariance by each value, at the values
         */
        std::array<gtsam::Matrix3, PARAMETER_COUNT> calculateCovarianceDerivatives(const Window &window, const Parameters &parameters,
                                                                                   NoiseSource source) {
            std::array<gtsam::Matrix3, PARAMETER_COUNT> derivatives;
            derivatives.fill(gtsam::Matrix3::Zero());
            derivatives[FIX_FACTOR] = window.fixCovariance;
            if (source == NoiseSource::LOGGED)
                return derivatives;
            for (int group = 0; group < (window.hasCollision ? 2 : 1); group++) {
                const double squaredFactor = group == 1 ? parameters[COLLISION_FACTOR] : 1.0;
                for (size_t k = 0; k < 4; k++)
                    derivatives[FLOOR + k] += squaredFactor * window.translationTerms[group][k];
                for (size_t k = 0; k < 3; k++)
                    derivatives[ROTATION_FLOOR + k] += squaredFactor * window.rotationTerms[group][k];
            }
            if (window.hasCollision)
                derivatives[COLLISION_FACTOR] = calculateGroupCovariance(window, parameters, 1);
            return derivatives;
        }

        std::vector<size_t> getFreeParameters(const ParameterFlags &isFree) {
            std::vector<size_t> freeParameters;
            for (size_t parameter = 0; parameter < PARAMETER_COUNT; parameter++)
                if (isFree[parameter])
                    freeParameters.push_back(parameter);
            return freeParameters;
        }

        /**
         * @return the gradient of the negative log-likelihood by the free values, and their Fisher information
         */
        std::pair<Eigen::VectorXd, Eigen::MatrixXd> calculateScore(const std::vector<const Window *> &windows, const Parameters &parameters,
                                                                   const std::vector<size_t> &freeParameters, NoiseSource source) {
            const Eigen::Index count = static_cast<Eigen::Index>(freeParameters.size());
            Eigen::VectorXd gradient = Eigen::VectorXd::Zero(count);
            Eigen::MatrixXd information = Eigen::MatrixXd::Zero(count, count);
            std::vector<gtsam::Matrix3> weightedDerivatives(freeParameters.size());
            for (const Window *window : windows) {
                const Eigen::LLT<gtsam::Matrix3> decomposition(calculateCovariance(*window, parameters, source));
                if (decomposition.info() != Eigen::Success)
                    continue;
                const gtsam::Matrix3 inverse = decomposition.solve(gtsam::Matrix3::Identity());
                const gtsam::Vector3 whitened = inverse * window->error;
                const std::array<gtsam::Matrix3, PARAMETER_COUNT> derivatives = calculateCovarianceDerivatives(*window, parameters, source);
                for (Eigen::Index a = 0; a < count; a++) {
                    const gtsam::Matrix3 &derivative = derivatives[freeParameters[static_cast<size_t>(a)]];
                    weightedDerivatives[static_cast<size_t>(a)] = inverse * derivative;
                    gradient(a) += 0.5 * (weightedDerivatives[static_cast<size_t>(a)].trace() - whitened.dot(derivative * whitened));
                }
                for (Eigen::Index a = 0; a < count; a++)
                    for (Eigen::Index b = a; b < count; b++)
                        information(a, b) += 0.5 * (weightedDerivatives[static_cast<size_t>(a)] * weightedDerivatives[static_cast<size_t>(b)]).trace();
            }
            information = information.selfadjointView<Eigen::Upper>();
            return {gradient, information};
        }

        struct Fit {
            Parameters parameters{};
            double negativeLogLikelihood = 0;
        };

        /**
         * Maximizes the likelihood over the free values from a start, by Fisher scoring with a step-halving line search; a value at zero that
         * would go below it is held there for the step.
         */
        Fit scoreParameters(const std::vector<const Window *> &windows, const Parameters &start, const ParameterFlags &isFree,
                            NoiseSource source) {
            const std::vector<size_t> freeParameters = getFreeParameters(isFree);
            Fit fit;
            fit.parameters = start;
            for (const size_t parameter : freeParameters)
                fit.parameters[parameter] = std::max(getLowerBound(parameter), fit.parameters[parameter]);
            fit.negativeLogLikelihood = calculateNegativeLogLikelihood(windows, fit.parameters, source);
            for (int iteration = 0; iteration < 200 && !freeParameters.empty(); iteration++) {
                const auto [gradient, information] = calculateScore(windows, fit.parameters, freeParameters, source);
                std::vector<Eigen::Index> moving;
                for (Eigen::Index a = 0; a < gradient.size(); a++) {
                    const size_t parameter = freeParameters[static_cast<size_t>(a)];
                    if (!(fit.parameters[parameter] <= getLowerBound(parameter) && gradient(a) > 0))
                        moving.push_back(a);
                }
                if (moving.empty())
                    break;
                const Eigen::Index count = static_cast<Eigen::Index>(moving.size());
                Eigen::MatrixXd movingInformation(count, count);
                Eigen::VectorXd movingGradient(count);
                for (Eigen::Index a = 0; a < count; a++) {
                    movingGradient(a) = gradient(moving[static_cast<size_t>(a)]);
                    for (Eigen::Index b = 0; b < count; b++)
                        movingInformation(a, b) = information(moving[static_cast<size_t>(a)], moving[static_cast<size_t>(b)]);
                }
                // Scaled to a unit diagonal: the values' sizes, and so their information, differ by many orders of magnitude.
                const Eigen::VectorXd scale = movingInformation.diagonal().unaryExpr([](double value) { return value > 0 ? 1 / std::sqrt(value) : 1; });
                movingInformation = (scale.asDiagonal() * movingInformation * scale.asDiagonal()).eval();
                movingInformation.diagonal().array() += 1e-12;
                const Eigen::VectorXd step = -scale.cwiseProduct(movingInformation.ldlt().solve(scale.cwiseProduct(movingGradient)));
                if (!step.allFinite())
                    break;
                bool isImproved = false;
                Fit candidate;
                for (double amount = 1; amount > 1e-6; amount /= 2) {
                    candidate.parameters = fit.parameters;
                    for (Eigen::Index a = 0; a < count; a++) {
                        const size_t parameter = freeParameters[static_cast<size_t>(moving[static_cast<size_t>(a)])];
                        candidate.parameters[parameter] = std::max(getLowerBound(parameter), fit.parameters[parameter] + amount * step(a));
                    }
                    candidate.negativeLogLikelihood = calculateNegativeLogLikelihood(windows, candidate.parameters, source);
                    if (candidate.negativeLogLikelihood < fit.negativeLogLikelihood) {
                        isImproved = true;
                        break;
                    }
                }
                if (!isImproved)
                    break;
                const double improvement = fit.negativeLogLikelihood - candidate.negativeLogLikelihood;
                fit = candidate;
                if (improvement < 1e-9 * (1 + std::abs(fit.negativeLogLikelihood)))
                    break;
            }
            return fit;
        }

        /**
         * Fits the free values by maximum likelihood, with the others held: from the start, and from the start with the odometry's values
         * several times larger and smaller, since the likelihood can have more than one peak; the best wins.
         */
        Fit fitParameters(const std::vector<const Window *> &windows, const Parameters &start, const ParameterFlags &isFree, NoiseSource source) {
            Fit best = scoreParameters(windows, start, isFree, source);
            if (source == NoiseSource::LOGGED)
                return best;
            for (const double scale : {3.0, 10.0, 0.3}) {
                Parameters scaled = start;
                for (size_t parameter = 0; parameter < COLLISION_FACTOR; parameter++)
                    if (isFree[parameter])
                        scaled[parameter] *= scale * scale;
                const Fit candidate = scoreParameters(windows, scaled, isFree, source);
                if (candidate.negativeLogLikelihood < best.negativeLogLikelihood)
                    best = candidate;
            }
            return best;
        }

        /**
         * @return the covariance of the free values (in the order of getFreeParameters), from their Fisher information at the fit, or
         * nothing when the information is singular
         */
        std::optional<Eigen::MatrixXd> calculateParameterCovariance(const std::vector<const Window *> &windows, const Parameters &parameters,
                                                                   const ParameterFlags &isFree, NoiseSource source) {
            const std::vector<size_t> freeParameters = getFreeParameters(isFree);
            if (freeParameters.empty())
                return std::nullopt;
            const Eigen::MatrixXd information = calculateScore(windows, parameters, freeParameters, source).second;
            const Eigen::LLT<Eigen::MatrixXd> decomposition(information);
            if (decomposition.info() != Eigen::Success)
                return std::nullopt;
            return decomposition.solve(Eigen::MatrixXd::Identity(information.rows(), information.cols()));
        }

        /**
         * @return the free values' standard deviations, NaN for the others or without a covariance
         */
        Parameters toStandardDeviations(const std::optional<Eigen::MatrixXd> &covariance, const ParameterFlags &isFree) {
            Parameters standardDeviations;
            standardDeviations.fill(NAN);
            if (!covariance.has_value())
                return standardDeviations;
            const std::vector<size_t> freeParameters = getFreeParameters(isFree);
            for (size_t i = 0; i < freeParameters.size(); i++)
                standardDeviations[freeParameters[i]] = std::sqrt((*covariance)(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(i)));
            return standardDeviations;
        }

        /**
         * @return the odometry's mean predicted variance over the windows: per translation axis, or of the heading
         */
        double calculateMeanOdometryVariance(const std::vector<const Window *> &windows, const Parameters &parameters, bool isHeading) {
            double sum = 0;
            for (const Window *window : windows) {
                const gtsam::Matrix3 covariance = calculateOdometryCovariance(*window, parameters, NoiseSource::FORMULA);
                sum += isHeading ? covariance(2, 2) : covariance.topLeftCorner<2, 2>().trace() / 2;
            }
            return sum / static_cast<double>(windows.size());
        }

        /**
         * @return how well the logs determine the odometry's noise as a whole, in translation or in heading: the relative standard
         * deviation of its mean predicted variance over the windows, from the fit's covariance of the values in the group, or infinity
         * without one
         */
        double calculateGroupUncertainty(const std::vector<const Window *> &windows, const Parameters &parameters, const ParameterFlags &isFree,
                                         const std::optional<Eigen::MatrixXd> &covariance, const std::vector<size_t> &group, bool isHeading) {
            if (!covariance.has_value())
                return INFINITY;
            // The group's own share of the noise: with the signals' share in it, the relative uncertainty would look smaller than it is.
            Parameters none = parameters;
            for (size_t parameter = 0; parameter < COLLISION_FACTOR; parameter++)
                none[parameter] = 0;
            double value = 0;
            const std::vector<size_t> freeParameters = getFreeParameters(isFree);
            Eigen::VectorXd gradient = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(freeParameters.size()));
            for (const size_t parameter : group) {
                Parameters unit = none;
                unit[parameter] = 1;
                const double variancePerUnit = calculateMeanOdometryVariance(windows, unit, isHeading);
                value += parameters[parameter] * variancePerUnit;
                const auto position = std::find(freeParameters.begin(), freeParameters.end(), parameter);
                if (position != freeParameters.end())
                    gradient(position - freeParameters.begin()) = variancePerUnit;
            }
            const double variance = gradient.dot(*covariance * gradient);
            return value > 0 && variance >= 0 ? std::sqrt(variance) / value : INFINITY;
        }

        /** @return the p-value of a likelihood ratio with one degree of freedom, halved for a value tested at the edge of its range */
        double calculatePValue(double likelihoodRatio, bool isAtEdge) {
            return (isAtEdge ? 0.5 : 1.0) * std::erfc(std::sqrt(std::max(0.0, likelihoodRatio) / 2));
        }

        /**
         * Fits, leaves out the windows past the outlier distance, and fits again, for a few rounds.
         *
         * @param inliers set to the windows left in
         */
        Fit fitWithoutOutliers(const std::vector<const Window *> &windows, const Parameters &start, const ParameterFlags &isFree, NoiseSource source,
                               std::vector<const Window *> &inliers) {
            inliers = windows;
            Fit fit = fitParameters(inliers, start, isFree, source);
            for (int round = 0; round < OUTLIER_ROUNDS; round++) {
                std::vector<const Window *> kept;
                for (const Window *window : windows)
                    if (calculateSquaredDistance(*window, fit.parameters, source) <= OUTLIER_SQUARED_DISTANCE)
                        kept.push_back(window);
                if (kept.empty() || kept.size() == inliers.size())
                    break;
                inliers = kept;
                fit = fitParameters(inliers, fit.parameters, isFree, source);
            }
            return fit;
        }

        /** The values fitted to a set of windows, with the decision on each. */
        struct DecidedFit {
            std::vector<const Window *> inliers;
            double translationNoiseUncertainty = INFINITY;
            double headingNoiseUncertainty = INFINITY;
            std::vector<NoiseCoefficient> coefficients;
            ParameterFlags isFinalFree{};
            /** With every value as decided: the fitted ones free, the others at the start or dropped. */
            Fit finalFit;
        };

        /**
         * Fits the values to the windows and decides each: the signals by the likelihood they add, the rest by how well the windows determine
         * them. The whole of it, outliers and decisions too, so the held-out check can run it on half of the windows.
         */
        DecidedFit fitAndDecide(const std::vector<const Window *> &windows, const Parameters &start) {
            DecidedFit result;
            ParameterFlags isFree{};
            for (const size_t parameter : {FLOOR, PER_METER, ROTATION_FLOOR, ROTATION_PER_RADIAN, FIX_FACTOR})
                isFree[parameter] = true;
            const auto hasEnoughWindows = [&](bool (*hasEvent)(const Window &)) {
                return static_cast<size_t>(std::count_if(windows.begin(), windows.end(), [&](const Window *window) { return hasEvent(*window); })) >=
                       MINIMUM_EVENT_WINDOWS;
            };
            isFree[RESIDUAL_GAIN] = hasEnoughWindows([](const Window &window) { return window.kinematicSlipSeconds >= MINIMUM_SLIP_SECONDS; });
            isFree[MISMATCH_GAIN] = hasEnoughWindows([](const Window &window) { return window.yawSlipSeconds >= MINIMUM_SLIP_SECONDS; });
            isFree[GYRO_JUMP] = hasEnoughWindows([](const Window &window) { return window.hasGyroJump; });
            isFree[COLLISION_FACTOR] = hasEnoughWindows([](const Window &window) { return window.hasCollision; });

            const Fit full = fitWithoutOutliers(windows, start, isFree, NoiseSource::FORMULA, result.inliers);
            const std::vector<const Window *> &inliers = result.inliers;
            const std::optional<Eigen::MatrixXd> fullCovariance = calculateParameterCovariance(inliers, full.parameters, isFree, NoiseSource::FORMULA);
            const Parameters fullStandardDeviations = toStandardDeviations(fullCovariance, isFree);
            // The floors and the values per square root of a meter and radian trade off with each other, so they are judged together: by how well the
            // windows determine the odometry's noise as a whole. Small against the fixes' noise, it is not determined, and they are kept.
            result.translationNoiseUncertainty = calculateGroupUncertainty(inliers, full.parameters, isFree, fullCovariance, {FLOOR, PER_METER}, false);
            result.headingNoiseUncertainty = calculateGroupUncertainty(inliers, full.parameters, isFree, fullCovariance,
                                                                       {ROTATION_FLOOR, ROTATION_PER_RADIAN}, true);

            Parameters decided = start;
            decided[FIX_FACTOR] = full.parameters[FIX_FACTOR];
            result.isFinalFree[FIX_FACTOR] = true;
            for (size_t parameter = 0; parameter < FIX_FACTOR; parameter++) {
                NoiseCoefficient coefficient;
                coefficient.name = PARAMETER_NAMES[parameter];
                coefficient.isSignal = isSignal(parameter);
                coefficient.startValue = std::sqrt(start[parameter]);
                if (isFree[parameter]) {
                    coefficient.fittedValue = std::sqrt(full.parameters[parameter]);
                    coefficient.standardDeviation = toValueStandardDeviation(full.parameters[parameter], fullStandardDeviations[parameter]);
                    const double upperBound = coefficient.fittedValue + 2 * coefficient.standardDeviation;
                    if (coefficient.isSignal) {
                        const double droppedValue = getDroppedValue(parameter);
                        Parameters restrictedStart = full.parameters;
                        restrictedStart[parameter] = droppedValue;
                        ParameterFlags isRestrictedFree = isFree;
                        isRestrictedFree[parameter] = false;
                        const Fit restricted = fitParameters(inliers, restrictedStart, isRestrictedFree, NoiseSource::FORMULA);
                        coefficient.likelihoodRatio = std::max(0.0, 2 * (restricted.negativeLogLikelihood - full.negativeLogLikelihood));
                        coefficient.pValue = calculatePValue(coefficient.likelihoodRatio, parameter != COLLISION_FACTOR);
                        if (coefficient.pValue < SIGNAL_P_VALUE && coefficient.fittedValue > droppedValue)
                            coefficient.decision = NoiseCoefficient::Decision::FITTED;
                        else if (upperBound < coefficient.startValue)
                            coefficient.decision = NoiseCoefficient::Decision::DROPPED;
                        else
                            coefficient.decision = NoiseCoefficient::Decision::KEPT_NOT_SHOWN;
                        if (coefficient.decision == NoiseCoefficient::Decision::DROPPED)
                            decided[parameter] = droppedValue;
                    } else {
                        // Fitted together with the other value of its group even when it alone is uncertain: holding one at its start
                        // would push the other wrong.
                        const double groupUncertainty = parameter == FLOOR || parameter == PER_METER ? result.translationNoiseUncertainty
                                                                                                     : result.headingNoiseUncertainty;
                        coefficient.decision = groupUncertainty <= MAXIMUM_RELATIVE_STANDARD_DEVIATION ? NoiseCoefficient::Decision::FITTED
                                                                                                        : NoiseCoefficient::Decision::KEPT_NOT_DETERMINED;
                        coefficient.isUncertain = coefficient.decision == NoiseCoefficient::Decision::FITTED &&
                                                  !(coefficient.standardDeviation <= MAXIMUM_RELATIVE_STANDARD_DEVIATION * coefficient.fittedValue);
                    }
                    if (coefficient.decision == NoiseCoefficient::Decision::FITTED) {
                        result.isFinalFree[parameter] = true;
                        decided[parameter] = full.parameters[parameter];
                    }
                }
                result.coefficients.push_back(coefficient);
            }
            result.finalFit = fitParameters(inliers, decided, result.isFinalFree, NoiseSource::FORMULA);
            for (size_t parameter = 0; parameter < FIX_FACTOR; parameter++)
                result.coefficients[parameter].value = std::sqrt(result.finalFit.parameters[parameter]);
            return result;
        }

        NoiseFitRow createRow(const std::string &label, const std::vector<const Window *> &windows, const Parameters &parameters,
                              const Parameters &startParameters, NoiseSource startSource, bool isHeading) {
            NoiseFitRow row;
            row.label = label;
            row.windowCount = windows.size();
            if (windows.empty())
                return row;
            double odometryVarianceSum = 0, varianceSum = 0, squaredErrorSum = 0, normalizedSum = 0, startNormalizedSum = 0;
            for (const Window *window : windows) {
                const gtsam::Matrix3 odometryCovariance = calculateOdometryCovariance(*window, parameters, NoiseSource::FORMULA);
                const gtsam::Matrix3 covariance = odometryCovariance + parameters[FIX_FACTOR] * window->fixCovariance;
                const gtsam::Matrix3 startCovariance = calculateCovariance(*window, startParameters, startSource);
                if (isHeading) {
                    odometryVarianceSum += odometryCovariance(2, 2);
                    varianceSum += covariance(2, 2);
                    squaredErrorSum += window->error(2) * window->error(2);
                    normalizedSum += window->error(2) * window->error(2) / covariance(2, 2);
                    startNormalizedSum += window->error(2) * window->error(2) / startCovariance(2, 2);
                } else {
                    const Eigen::Vector2d error = window->error.head<2>();
                    odometryVarianceSum += odometryCovariance.topLeftCorner<2, 2>().trace() / 2;
                    varianceSum += covariance.topLeftCorner<2, 2>().trace() / 2;
                    squaredErrorSum += error.squaredNorm() / 2;
                    normalizedSum += error.dot(covariance.topLeftCorner<2, 2>().ldlt().solve(error)) / 2;
                    startNormalizedSum += error.dot(startCovariance.topLeftCorner<2, 2>().ldlt().solve(error)) / 2;
                }
            }
            const double count = static_cast<double>(windows.size());
            row.predictedOdometryStandardDeviation = std::sqrt(odometryVarianceSum / count);
            row.predictedStandardDeviation = std::sqrt(varianceSum / count);
            row.actualRms = std::sqrt(squaredErrorSum / count);
            row.normalizedSquaredError = normalizedSum / count;
            row.startNormalizedSquaredError = startNormalizedSum / count;
            return row;
        }

        LocalizerConfig createEvaluationConfig(const LocalizerConfig &calibratedConfig, double lagSeconds) {
            LocalizerConfig config = calibratedConfig;
            config.tagEstimation.mode = EstimationMode::FIXED;
            config.odometryScaleMode = EstimationMode::FIXED;
            config.smootherLagSeconds = lagSeconds;
            for (auto &[cameraID, camera] : config.cameras) {
                camera.mountMode = EstimationMode::FIXED;
                camera.timeOffsetMode = EstimationMode::FIXED;
                camera.intrinsicsMode = EstimationMode::FIXED;
            }
            return config;
        }

        double findMedian(std::vector<double> values) {
            if (values.empty())
                return NAN;
            const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
            std::nth_element(values.begin(), middle, values.end());
            return *middle;
        }

        std::string formatNumber(double value) {
            if (!std::isfinite(value))
                return "-";
            char text[32];
            std::snprintf(text, sizeof(text), "%.3g", value);
            return text;
        }

        std::string formatFixed(double value, int decimals) {
            if (!std::isfinite(value))
                return "-";
            char text[32];
            std::snprintf(text, sizeof(text), "%.*f", decimals, value);
            return text;
        }

        /**
         * @return the model with the translation's floor and value per square root of a meter at least the library's defaults, which are larger
         * than the random errors the fit measures (see fitOdometryNoise); the coefficients raised are marked
         */
        OdometryNoiseModel raiseToDefaults(OdometryNoiseModel model, std::vector<NoiseCoefficient> &coefficients) {
            const Parameters defaults = toParameters(OdometryNoiseModel());
            Parameters parameters = toParameters(model);
            for (const size_t parameter : {FLOOR, PER_METER}) {
                if (parameters[parameter] >= defaults[parameter])
                    continue;
                parameters[parameter] = defaults[parameter];
                coefficients[parameter].value = std::sqrt(defaults[parameter]);
                coefficients[parameter].isRaisedToDefault = true;
            }
            return toModel(parameters);
        }

        const char *describeDecision(NoiseCoefficient::Decision decision) {
            switch (decision) {
                case NoiseCoefficient::Decision::FITTED:
                    return "fitted";
                case NoiseCoefficient::Decision::KEPT_NOT_FITTED:
                    return "kept: too little in the logs to fit it from";
                case NoiseCoefficient::Decision::KEPT_NOT_DETERMINED:
                    return "kept: the logs do not determine this noise";
                case NoiseCoefficient::Decision::KEPT_NOT_SHOWN:
                    return "kept: the logs neither show it helps nor rule it out";
                case NoiseCoefficient::Decision::DROPPED:
                    return "dropped: it did not help, and the logs rule out its start value";
            }
            return "";
        }

        const char *getDecisionName(NoiseCoefficient::Decision decision) {
            switch (decision) {
                case NoiseCoefficient::Decision::FITTED:
                    return "fitted";
                case NoiseCoefficient::Decision::KEPT_NOT_FITTED:
                    return "keptNotFitted";
                case NoiseCoefficient::Decision::KEPT_NOT_DETERMINED:
                    return "keptNotDetermined";
                case NoiseCoefficient::Decision::KEPT_NOT_SHOWN:
                    return "keptNotShown";
                case NoiseCoefficient::Decision::DROPPED:
                    return "dropped";
            }
            return "";
        }

        nlohmann::json toJson(const NoiseFitRow &row) {
            return {{"label", row.label}, {"windows", row.windowCount}, {"predictedOdometryStandardDeviation", row.predictedOdometryStandardDeviation},
                    {"predictedStandardDeviation", row.predictedStandardDeviation}, {"actualRms", row.actualRms},
                    {"normalizedSquaredError", row.normalizedSquaredError}, {"startNormalizedSquaredError", row.startNormalizedSquaredError}};
        }
    }

    std::optional<NoiseFitResult> fitOdometryNoise(const std::vector<LogSegment> &segments, const std::vector<LocalizerConfig> &configs,
                                                   const CalibrationSettings &settings, std::ostream &log, std::string &errorMessage,
                                                   const std::optional<OdometryNoiseModel> &pathNoise) {
        NoiseFitResult result;
        std::vector<std::vector<PlanarStep>> stepsBySegment(segments.size());
        std::vector<Window> windows;
        std::vector<double> fixPositionStandardDeviations, fixHeadingStandardDeviations;
        for (size_t index = 0; index < segments.size(); index++) {
            const LogSegment &segment = segments[index];
            std::vector<PlanarStep> steps = collectSteps(segment, configs[index].odometryScale);
            if (std::none_of(steps.begin(), steps.end(), [](const PlanarStep &step) { return step.hasQualitySignals; })) {
                result.excludedSegments.push_back(segment.name + ": its odometry steps have no quality signals (GTSAMOdometryStepBuilder fills them)");
                continue;
            }
            RunOptions options;
            options.shouldEvaluate = true;
            options.shouldRecordFrames = true;
            options.shouldRefine = false;
            options.odometryNoise = pathNoise.has_value() ? pathNoise : settings.odometryNoise;
            log << "Fitting the odometry noise: the hindsight path of " << segment.name << "\n";
            const RunResult run = runSegment(segment, createEvaluationConfig(configs[index], getLagSeconds(settings, segment)), options);
            if (run.isFaulted) {
                result.excludedSegments.push_back(segment.name + ": the localizer faulted: " + run.faultMessage);
                continue;
            }
            if (!run.hasStarted) {
                result.excludedSegments.push_back(segment.name + ": no camera frame gave a trustworthy pose to start from");
                continue;
            }
            if (run.reinitCount > 0)
                result.warnings.push_back(describeReinits(run));
            std::vector<Fix> fixes;
            for (const FrameSample &sample : run.frames) {
                if (!sample.wasAccepted)
                    continue;
                const std::optional<Fix> fix = solveFix(sample, configs[index]);
                if (!fix.has_value())
                    continue;
                fixes.push_back(fix.value());
                fixPositionStandardDeviations.push_back(std::sqrt(getPositionVariance(fix.value()) / 2));
                fixHeadingStandardDeviations.push_back(std::sqrt(fix->covariance(2, 2)));
            }
            std::stable_sort(fixes.begin(), fixes.end(), [](const Fix &first, const Fix &second) { return first.timeSeconds < second.timeSeconds; });
            result.fixCount += fixes.size();
            std::vector<Window> segmentWindows = createWindows(steps, fixes, index);
            if (segmentWindows.empty()) {
                result.excludedSegments.push_back(segment.name + ": no two good camera fixes 0.5 s or more apart with the odometry between them");
                continue;
            }
            result.usedSegments.push_back(segment.name);
            stepsBySegment[index] = std::move(steps);
            for (Window &window : segmentWindows)
                windows.push_back(std::move(window));
        }
        result.windowCount = windows.size();
        result.medianFixPositionStandardDeviationMeters = findMedian(fixPositionStandardDeviations);
        result.medianFixHeadingStandardDeviationRadians = findMedian(fixHeadingStandardDeviations);
        if (windows.size() < MINIMUM_WINDOWS) {
            errorMessage = "Too few windows to fit the odometry noise: " + std::to_string(windows.size()) + ", from " +
                           std::to_string(result.fixCount) + " camera fixes (" + std::to_string(MINIMUM_WINDOWS) +
                           " are needed). The logs need more driving with tags in view.";
            for (const std::string &excluded : result.excludedSegments)
                errorMessage += "\n  " + excluded;
            return std::nullopt;
        }

        // The start values: the applied formula, or the one the steps were logged with, or the steps' own standard deviations.
        Parameters start = toParameters(OdometryNoiseModel());
        NoiseSource startSource = NoiseSource::FORMULA;
        if (settings.odometryNoise.has_value()) {
            start = toParameters(settings.odometryNoise.value());
            result.startDescription = "the applied odometryNoise values";
        } else {
            std::vector<const PlanarStep *> usedSteps;
            for (const std::vector<PlanarStep> &steps : stepsBySegment)
                for (const PlanarStep &step : steps)
                    if (step.hasQualitySignals)
                        usedSteps.push_back(&step);
            const std::optional<OdometryNoiseModel> recovered = recoverModel(usedSteps);
            if (recovered.has_value()) {
                start = toParameters(recovered.value());
                result.startDescription = "the values the steps were logged with (recovered from their standard deviations)";
            } else {
                startSource = NoiseSource::LOGGED;
                result.isStartFromSteps = true;
                result.startDescription = "the library's defaults; the start's predictions are the steps' own logged standard deviations";
                result.warnings.push_back("The steps' logged standard deviations do not follow the noise formula, so the values the robot code "
                                          "used are unknown: the fit starts from the library's defaults, and a value it keeps is the default, "
                                          "not the robot code's. --apply a result with the robot code's odometryNoise values to start from them.");
            }
        }
        result.startModel = toModel(start);

        log << "Fitting the odometry noise: " << windows.size() << " windows between " << result.fixCount << " camera fixes\n";
        std::vector<const Window *> allWindows;
        for (const Window &window : windows)
            allWindows.push_back(&window);
        const DecidedFit decidedFit = fitAndDecide(allWindows, start);
        const std::vector<const Window *> &activeWindows = decidedFit.inliers;
        const Fit &finalFit = decidedFit.finalFit;
        const ParameterFlags &isFinalFree = decidedFit.isFinalFree;
        result.outlierCount = windows.size() - activeWindows.size();
        result.translationNoiseUncertainty = decidedFit.translationNoiseUncertainty;
        result.headingNoiseUncertainty = decidedFit.headingNoiseUncertainty;
        result.coefficients = decidedFit.coefficients;
        const Parameters finalStandardDeviations = toStandardDeviations(
                calculateParameterCovariance(activeWindows, finalFit.parameters, isFinalFree, NoiseSource::FORMULA), isFinalFree);
        result.fittedModel = toModel(finalFit.parameters);
        result.model = raiseToDefaults(result.fittedModel, result.coefficients);
        result.fixNoiseFactor = std::sqrt(std::max(0.0, finalFit.parameters[FIX_FACTOR]));
        result.fixNoiseFactorStandardDeviation = result.fixNoiseFactor > 0 ? finalStandardDeviations[FIX_FACTOR] / (2 * result.fixNoiseFactor) : NAN;

        // The start values get their own fixes' factor, so the comparison is of the odometry noise alone.
        ParameterFlags isOnlyFixFree{};
        isOnlyFixFree[FIX_FACTOR] = true;
        const Fit startFit = fitParameters(activeWindows, start, isOnlyFixFree, startSource);

        for (size_t lengthIndex = 0; lengthIndex < WINDOW_LENGTHS_SECONDS.size(); lengthIndex++) {
            std::vector<const Window *> group;
            for (const Window *window : activeWindows)
                if (window->lengthIndex == lengthIndex)
                    group.push_back(window);
            result.translationByLength.push_back(createRow(formatFixed(WINDOW_LENGTHS_SECONDS[lengthIndex], 1) + " s windows", group,
                                                           finalFit.parameters, startFit.parameters, startSource, false));
        }
        std::vector<std::pair<double, const Window *>> byPrediction;
        for (const Window *window : activeWindows)
            byPrediction.emplace_back(calculateOdometryCovariance(*window, finalFit.parameters, NoiseSource::FORMULA).topLeftCorner<2, 2>().trace(), window);
        std::sort(byPrediction.begin(), byPrediction.end(), [](const auto &first, const auto &second) { return first.first < second.first; });
        constexpr size_t PREDICTION_GROUP_COUNT = 5;
        for (size_t group = 0; group < PREDICTION_GROUP_COUNT; group++) {
            const size_t begin = group * byPrediction.size() / PREDICTION_GROUP_COUNT;
            const size_t end = (group + 1) * byPrediction.size() / PREDICTION_GROUP_COUNT;
            if (begin == end)
                continue;
            std::vector<const Window *> members;
            for (size_t i = begin; i < end; i++)
                members.push_back(byPrediction[i].second);
            const std::string label = formatFixed(std::sqrt(byPrediction[begin].first / 2) * 1000, 1) + " to " +
                                      formatFixed(std::sqrt(byPrediction[end - 1].first / 2) * 1000, 1) + " mm";
            result.translationByPrediction.push_back(createRow(label, members, finalFit.parameters, startFit.parameters, startSource, false));
        }
        result.heading = createRow("heading", activeWindows, finalFit.parameters, startFit.parameters, startSource, true);

        // Each half of the logs, by values fitted on the other half alone: its outliers and decisions too, so nothing the fit did saw the
        // half it is scored on, and every window of that half is scored.
        double heldOutLogLikelihood = 0, startHeldOutLogLikelihood = 0;
        size_t heldOutCount = 0;
        bool isHeldOutPossible = true;
        for (int half = 0; half < 2 && isHeldOutPossible; half++) {
            std::vector<const Window *> training, testing;
            for (const Window *window : allWindows)
                (window->half == half ? testing : training).push_back(window);
            if (training.size() < MINIMUM_HELD_OUT_WINDOWS || testing.size() < MINIMUM_HELD_OUT_WINDOWS) {
                isHeldOutPossible = false;
                break;
            }
            log << "Fitting the odometry noise: checking on half " << half + 1 << " of the logs\n";
            const DecidedFit fitted = fitAndDecide(training, start);
            std::vector<const Window *> startInliers;
            const Fit startOnTraining = fitWithoutOutliers(training, start, isOnlyFixFree, startSource, startInliers);
            heldOutLogLikelihood -= calculateCappedNegativeLogLikelihood(testing, fitted.finalFit.parameters, NoiseSource::FORMULA);
            startHeldOutLogLikelihood -= calculateCappedNegativeLogLikelihood(testing, startOnTraining.parameters, startSource);
            heldOutCount += testing.size();
        }
        const bool hasChange = std::any_of(result.coefficients.begin(), result.coefficients.end(), [](const NoiseCoefficient &coefficient) {
            return coefficient.decision == NoiseCoefficient::Decision::FITTED || coefficient.decision == NoiseCoefficient::Decision::DROPPED;
        });
        if (isHeldOutPossible) {
            result.heldOutWindowCount = heldOutCount;
            result.heldOutLogLikelihoodPerWindow = heldOutLogLikelihood / static_cast<double>(heldOutCount);
            result.startHeldOutLogLikelihoodPerWindow = startHeldOutLogLikelihood / static_cast<double>(heldOutCount);
        }
        const std::string comparison = isHeldOutPossible ? " (log-likelihood " + formatFixed(result.heldOutLogLikelihoodPerWindow, 2) +
                                                           " per window against " + formatFixed(result.startHeldOutLogLikelihoodPerWindow, 2) + ")"
                                                         : "";
        if (!hasChange) {
            result.confirmation = "not confirmed: the logs determined none of the values, so they all stay as they were";
        } else if (!isHeldOutPossible) {
            result.confirmation = "not confirmed: too few windows in each half of the logs (10 s blocks, in turn) to check the values on windows "
                                  "they were not fitted on (" + std::to_string(MINIMUM_HELD_OUT_WINDOWS) + " in each are needed)";
        } else if (result.heldOutLogLikelihoodPerWindow > result.startHeldOutLogLikelihoodPerWindow) {
            result.isConfirmed = true;
            result.confirmation = "confirmed: on the half of the logs each fit did not use, the fitted values predict the odometry's errors better "
                                  "than the start values" + comparison;
        } else {
            const bool isEqual = result.heldOutLogLikelihoodPerWindow == result.startHeldOutLogLikelihoodPerWindow;
            result.confirmation = std::string("not confirmed: on the half of the logs each fit did not use, the fitted values predict the "
                                              "odometry's errors ") + (isEqual ? "no better" : "worse") + " than the start values" + comparison;
        }

        if (result.fixNoiseFactor > MAXIMUM_EXPECTED_FIX_NOISE_FACTOR)
            result.warnings.push_back("The camera fixes scatter " + formatNumber(result.fixNoiseFactor) + " times more than their pixel noise "
                                      "predicts: the cameras' calibration, the tags' poses or pixelStandardDeviation may be off.");
        if (static_cast<double>(result.outlierCount) > MAXIMUM_EXPECTED_OUTLIER_FRACTION * static_cast<double>(windows.size()))
            result.warnings.push_back(std::to_string(result.outlierCount) + " of " + std::to_string(windows.size()) + " windows were left out, "
                                      "as no values explain them: bumps or slips the quality signals did not flag, or camera blunders.");
        return result;
    }

    std::vector<RobotCode> createRobotCode(const NoiseFitResult &result) {
        RobotCode lines{"odometry noise", "", result.isConfirmed ? "" : result.confirmation, "Optional: most teams can keep the defaults."};
        for (const NoiseCoefficient &coefficient : result.coefficients) {
            char line[200];
            std::snprintf(line, sizeof(line), "    odometryStepConfig.%s = %.6g;\n", coefficient.name.c_str(), coefficient.value);
            lines.code += line;
        }
        return {lines};
    }

    std::string formatNoiseFitReport(const NoiseFitResult &result) {
        std::ostringstream out;
        out << "Odometry noise, from " << result.windowCount << " windows (0.5, 1 and 2 s in turn) between " << result.fixCount
            << " camera fixes\n";
        out << "  Start values: " << result.startDescription << "\n";
        out << "  The fixes: median position standard deviation " << formatFixed(result.medianFixPositionStandardDeviationMeters * 1000, 1)
            << " mm, heading " << formatFixed(result.medianFixHeadingStandardDeviationRadians * 180 / PI, 3) << " deg; they scatter "
            << formatNumber(result.fixNoiseFactor) << " (+/- " << formatNumber(result.fixNoiseFactorStandardDeviation)
            << ") times what their pixel noise predicts\n";
        if (result.outlierCount > 0)
            out << "  " << result.outlierCount << " windows left out as outliers\n";
        out << "  The logs determine the odometry's translation noise to +/- " << formatFixed(result.translationNoiseUncertainty * 100, 0)
            << "% and its heading noise to +/- " << formatFixed(result.headingNoiseUncertainty * 100, 0) << "% (in variance; above "
            << formatFixed(MAXIMUM_RELATIVE_STANDARD_DEVIATION * 100, 0) << "%, that noise's floor and its value per square root of a meter or radian are kept)\n";
        out << "\n  OdometryStepConfig value                                       start        fitted (+/- sd)           result\n";
        for (const NoiseCoefficient &coefficient : result.coefficients) {
            char line[512];
            const std::string fitted = std::isfinite(coefficient.fittedValue)
                                       ? formatNumber(coefficient.fittedValue) + " +/- " + formatNumber(coefficient.standardDeviation) : "-";
            std::snprintf(line, sizeof(line), "  %-62s %-12s %-25s %-10s ", coefficient.name.c_str(), formatNumber(coefficient.startValue).c_str(),
                          fitted.c_str(), formatNumber(coefficient.value).c_str());
            out << line << describeDecision(coefficient.decision);
            if (coefficient.isUncertain)
                out << " (uncertain alone: it trades off with the other values)";
            if (coefficient.isRaisedToDefault)
                out << " (raised to the library's default)";
            if (coefficient.isSignal && std::isfinite(coefficient.pValue))
                out << " (" << (coefficient.pValue < SIGNAL_P_VALUE ? "helped" : "did not clearly help") << ", p = "
                    << formatNumber(coefficient.pValue) << ")";
            out << "\n";
        }
        if (std::any_of(result.coefficients.begin(), result.coefficients.end(), [](const NoiseCoefficient &coefficient) { return coefficient.isRaisedToDefault; }))
            out << "\n  Raised to the library's default: the fit measures only errors that are random from step to step. A slip pushes many steps the\n"
                   "  same way, partly without a signal, and with a lower value the localizer would follow the wheels too far where tags are weak.\n"
                   "  The comparisons below are of the fitted values.\n";
        out << "\n  Predicted against actual error, per axis. The ratio is the mean squared error in predicted standard deviations: 1 when the\n"
               "  prediction is right, above 1 when the noise is underestimated.\n";
        out << "  windows                      count   odometry   with fixes   actual   ratio   ratio with the start values\n";
        const auto writeRow = [&](const NoiseFitRow &row, double unit, int decimals, const char *unitName) {
            char line[256];
            std::snprintf(line, sizeof(line), "  %-28s %5zu   %7s %-2s %8s %-2s %7s %-2s %6s   %s\n", row.label.c_str(), row.windowCount,
                          formatFixed(row.predictedOdometryStandardDeviation * unit, decimals).c_str(), unitName,
                          formatFixed(row.predictedStandardDeviation * unit, decimals).c_str(), unitName,
                          formatFixed(row.actualRms * unit, decimals).c_str(), unitName, formatFixed(row.normalizedSquaredError, 2).c_str(),
                          formatFixed(row.startNormalizedSquaredError, 2).c_str());
            out << line;
        };
        out << "  Translation, by window length:\n";
        for (const NoiseFitRow &row : result.translationByLength)
            writeRow(row, 1000, 1, "mm");
        out << "  Translation, by the predicted odometry error:\n";
        for (const NoiseFitRow &row : result.translationByPrediction)
            writeRow(row, 1000, 1, "mm");
        out << "  Heading:\n";
        writeRow(result.heading, 180 / PI, 3, "d");
        if (result.heldOutWindowCount > 0)
            out << "\n  Held out (" << result.heldOutWindowCount << " windows): log-likelihood per window "
                << formatFixed(result.heldOutLogLikelihoodPerWindow, 2) << " with the fitted values, "
                << formatFixed(result.startHeldOutLogLikelihoodPerWindow, 2) << " with the start values\n";
        out << "  Result: " << result.confirmation << "\n";
        for (const std::string &segment : result.excludedSegments)
            out << "  Left out: " << segment << "\n";
        out << "\n  For the robot code, ready to paste (odometryStepConfig is your OdometryStepConfig):\n";
        const RobotCode robotCode = createRobotCode(result).front();
        out << (robotCode.unconfirmedReason.empty() ? "" : "    // " + robotCode.unconfirmedReason + "\n") << robotCode.code;
        for (const std::string &warning : result.warnings)
            out << "warning: " << warning << "\n";
        out << "  Limits: the windows' errors are the odometry against single-frame camera fixes, so a noise far below the fixes' (as the\n"
               "  gyro's heading noise usually is) is not determined, and a value is fitted only from what the logs did: a slip, collision or\n"
               "  gyro jump that never happened in them cannot be fitted. The fixes are the frames the hindsight solve accepted, near its\n"
               "  path: a slip so large that the solve rejected the frames after it leaves no window across it, so the fit can lean low on\n"
               "  the largest slips. The floors stay at least " << formatNumber(MINIMUM_FLOOR) << " per square root of a second.\n";
        return out.str();
    }

    nlohmann::json toJson(const NoiseFitResult &result) {
        nlohmann::json coefficients = nlohmann::json::array();
        for (const NoiseCoefficient &coefficient : result.coefficients) {
            nlohmann::json json = {{"name", coefficient.name}, {"start", coefficient.startValue}, {"fitted", coefficient.fittedValue},
                                   {"standardDeviation", coefficient.standardDeviation}, {"decision", getDecisionName(coefficient.decision)},
                                   {"isUncertain", coefficient.isUncertain}, {"raisedToDefault", coefficient.isRaisedToDefault},
                                   {"value", coefficient.value}};
            if (coefficient.isSignal) {
                json["likelihoodRatio"] = coefficient.likelihoodRatio;
                json["pValue"] = coefficient.pValue;
            }
            coefficients.push_back(json);
        }
        nlohmann::json byLength = nlohmann::json::array(), byPrediction = nlohmann::json::array();
        for (const NoiseFitRow &row : result.translationByLength)
            byLength.push_back(toJson(row));
        for (const NoiseFitRow &row : result.translationByPrediction)
            byPrediction.push_back(toJson(row));
        return {{"start", result.startDescription}, {"startValues", result.startModel.toJson()},
                {"coefficients", coefficients},
                {"fixNoiseFactor", {{"value", result.fixNoiseFactor}, {"standardDeviation", result.fixNoiseFactorStandardDeviation}}},
                {"fixes", {{"count", result.fixCount}, {"medianPositionStandardDeviationMeters", result.medianFixPositionStandardDeviationMeters},
                           {"medianHeadingStandardDeviationRadians", result.medianFixHeadingStandardDeviationRadians}}},
                {"windows", result.windowCount}, {"outliers", result.outlierCount},
                {"translationNoiseUncertainty", result.translationNoiseUncertainty}, {"headingNoiseUncertainty", result.headingNoiseUncertainty},
                {"translationByLength", byLength}, {"translationByPrediction", byPrediction}, {"heading", toJson(result.heading)},
                {"heldOut", {{"windows", result.heldOutWindowCount}, {"logLikelihoodPerWindow", result.heldOutLogLikelihoodPerWindow},
                             {"startLogLikelihoodPerWindow", result.startHeldOutLogLikelihoodPerWindow}}},
                {"usedSegments", result.usedSegments}, {"excludedSegments", result.excludedSegments}, {"warnings", result.warnings},
                {"confirmed", result.isConfirmed}, {"confirmation", result.confirmation}};
    }

    nlohmann::json toNoiseValuesJson(const NoiseFitResult &result) {
        return result.model.toJson();
    }
}
