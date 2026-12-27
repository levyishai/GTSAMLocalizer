#include "SwerveCalibration.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

namespace gtsamlocalizer::tools {
    namespace {
        constexpr double PI = 3.14159265358979323846;
        constexpr double MINIMUM_CONFIRMING_TRANSLATION_METERS = 2.0;
        constexpr double MINIMUM_CONFIRMING_TURNS_EACH_WAY = 0.5;
        constexpr double MAXIMUM_CONFIRMING_SCALE_STD = 0.01;
        constexpr double MAXIMUM_CONFIRMING_STEER_STD_RAD = 0.015; // ~0.86 deg
        constexpr double MINIMUM_GYRO_CALIBRATION_TURNS = 0.5;
        constexpr int MAX_LM_ITERATIONS = 50;

        double wrapAngle(double radians) {
            return std::remainder(radians, 2.0 * PI);
        }

        double cauchyWeight(double residualNorm, double scale) {
            if (!(scale > 0))
                return 1.0;
            const double ratio = residualNorm / scale;
            return 1.0 / (1.0 + ratio * ratio);
        }

        double medianOf(std::vector<double> &buf) {
            const size_t n = buf.size();
            std::sort(buf.begin(), buf.end());
            const size_t mid = n / 2;
            return (n % 2 == 1) ? buf[mid] : 0.5 * (buf[mid - 1] + buf[mid]);
        }

        std::string trim(const std::string &text) {
            size_t start = 0;
            while (start < text.size() && std::isspace(static_cast<unsigned char>(text[start])))
                start++;
            size_t end = text.size();
            while (end > start && std::isspace(static_cast<unsigned char>(text[end - 1])))
                end--;
            return text.substr(start, end - start);
        }

        std::vector<std::string> splitCsv(const std::string &line) {
            std::vector<std::string> fields;
            std::stringstream ss(line);
            std::string item;
            while (std::getline(ss, item, ','))
                fields.push_back(trim(item));
            if (!line.empty() && line.back() == ',')
                fields.emplace_back();
            return fields;
        }

        bool parseFiniteDouble(const std::string &text, double &out) {
            if (text.empty())
                return false;
            try {
                size_t consumed = 0;
                const double v = std::stod(text, &consumed);
                if (consumed != text.size() || !std::isfinite(v))
                    return false;
                out = v;
                return true;
            } catch (const std::logic_error &) {
                return false;
            }
        }

        /**
         * Exact inverse SE(2) exponential mapping body-frame relative displacement (dx_body, dy_body, dtheta) to planar twist
         * (tx, ty, dtheta) matching Pose2d.kZero.exp(Twist2d).
         */
        Eigen::Vector2d relativeDisplacementToTwistTranslation(double dxBody, double dyBody, double dtheta) {
            if (std::abs(dtheta) < 1e-9)
                return {dxBody, dyBody};
            const double half = 0.5 * dtheta;
            const double halfCot = half / std::tan(half);
            return {
                    halfCot * dxBody + half * dyBody,
                    -half * dxBody + halfCot * dyBody
            };
        }

        struct SwerveStep {
            double dt = 0;
            double rawGyroDtheta = 0;
            std::vector<double> deltaDist;
            std::vector<double> midAngle;

            bool hasReference = false;
            Eigen::Vector2d refTwistTranslation = Eigen::Vector2d::Zero();
            double refDtheta = 0;
        };

        struct CostAndLinearSystem {
            double cost = 0;
            double unweightedResidualSqSum = 0;
            size_t kinematicResidualCount = 0;
            size_t totalScalarResiduals = 0;
            Eigen::MatrixXd H;
            Eigen::VectorXd g;
        };

        CostAndLinearSystem evaluateSystem(const std::vector<SwerveStep> &steps,
                                           const std::vector<Eigen::Vector2d> &moduleLocations,
                                           const Eigen::VectorXd &params,
                                           bool estimateGyro,
                                           const SwerveCalibrationOptions &options,
                                           bool buildLinearSystem) {
            const size_t nMod = moduleLocations.size();
            const Eigen::Index dim = params.size();
            const double invN = 1.0 / static_cast<double>(nMod);
            const double gyroScale = estimateGyro ? params(static_cast<Eigen::Index>(2 * nMod)) : 1.0;
            const double gyroBias = estimateGyro ? params(static_cast<Eigen::Index>(2 * nMod + 1)) : 0.0;

            CostAndLinearSystem out;
            if (buildLinearSystem) {
                out.H = Eigen::MatrixXd::Zero(dim, dim);
                out.g = Eigen::VectorXd::Zero(dim);
            }

            std::vector<Eigen::Vector2d> implied(nMod);
            std::vector<Eigen::Vector2d> dImplied_dScale(nMod);
            std::vector<Eigen::Vector2d> dImplied_dSteer(nMod);
            std::vector<double> modWeights(nMod, 1.0);
            std::vector<double> txBuf(nMod);
            std::vector<double> tyBuf(nMod);

            Eigen::Matrix<double, 2, Eigen::Dynamic> J(2, dim);

            for (const SwerveStep &step : steps) {
                const double dtheta = gyroScale * step.rawGyroDtheta - gyroBias * step.dt;
                for (size_t i = 0; i < nMod; i++) {
                    const double s = params(static_cast<Eigen::Index>(2 * i));
                    const double delta = params(static_cast<Eigen::Index>(2 * i + 1));
                    const double phi = step.midAngle[i] + delta;
                    const double c = std::cos(phi);
                    const double sn = std::sin(phi);
                    const double dd = step.deltaDist[i];

                    const Eigen::Vector2d lever(moduleLocations[i].y(), -moduleLocations[i].x());
                    implied[i] = Eigen::Vector2d(s * dd * c, s * dd * sn) + dtheta * lever;
                    txBuf[i] = implied[i].x();
                    tyBuf[i] = implied[i].y();

                    if (buildLinearSystem) {
                        dImplied_dScale[i] = Eigen::Vector2d(dd * c, dd * sn);
                        dImplied_dSteer[i] = Eigen::Vector2d(-s * dd * sn, s * dd * c);
                    }
                }

                // Median-initialized Cauchy IRLS consensus translation for this step so a single slipping wheel does not pull meanT.
                Eigen::Vector2d meanT(medianOf(txBuf), medianOf(tyBuf));
                double weightSum = static_cast<double>(nMod);
                if (options.robustScaleMeters > 0) {
                    for (int inner = 0; inner < 4; inner++) {
                        Eigen::Vector2d num = Eigen::Vector2d::Zero();
                        weightSum = 0.0;
                        for (size_t i = 0; i < nMod; i++) {
                            const double w = cauchyWeight((implied[i] - meanT).norm(), options.robustScaleMeters);
                            modWeights[i] = w;
                            num += w * implied[i];
                            weightSum += w;
                        }
                        if (weightSum > 1e-12)
                            meanT = num / weightSum;
                    }
                } else {
                    meanT.setZero();
                    for (size_t i = 0; i < nMod; i++) {
                        modWeights[i] = 1.0;
                        meanT += implied[i];
                    }
                    meanT *= invN;
                }
                const double invWeightSum = weightSum > 1e-12 ? (1.0 / weightSum) : invN;

                Eigen::Vector2d weightedLever = Eigen::Vector2d::Zero();
                if (buildLinearSystem && estimateGyro) {
                    for (size_t i = 0; i < nMod; i++)
                        weightedLever += (modWeights[i] * invWeightSum) * Eigen::Vector2d(moduleLocations[i].y(), -moduleLocations[i].x());
                }
                const Eigen::Vector2d meanDImplied_dGyroScale = step.rawGyroDtheta * weightedLever;
                const Eigen::Vector2d meanDImplied_dGyroBias = -step.dt * weightedLever;

                // 1. Multi-module kinematic consistency residuals: r_i = implied_i - meanT (Cauchy robust M-estimator).
                for (size_t i = 0; i < nMod; i++) {
                    const Eigen::Vector2d r = implied[i] - meanT;
                    const double rSq = r.squaredNorm();
                    out.unweightedResidualSqSum += rSq;
                    out.kinematicResidualCount += 1;
                    out.totalScalarResiduals += 2;

                    const double k = options.robustScaleMeters;
                    const double w = modWeights[i];
                    if (k > 0)
                        out.cost += 0.5 * k * k * std::log(1.0 + rSq / (k * k));
                    else
                        out.cost += 0.5 * rSq;

                    if (buildLinearSystem) {
                        J.setZero();
                        for (size_t j = 0; j < nMod; j++) {
                            const double coeff = (j == i ? 1.0 : 0.0) - modWeights[j] * invWeightSum;
                            J.col(static_cast<Eigen::Index>(2 * j)) = coeff * dImplied_dScale[j];
                            J.col(static_cast<Eigen::Index>(2 * j + 1)) = coeff * dImplied_dSteer[j];
                        }
                        if (estimateGyro) {
                            const Eigen::Vector2d lever(moduleLocations[i].y(), -moduleLocations[i].x());
                            J.col(static_cast<Eigen::Index>(2 * nMod)) = step.rawGyroDtheta * lever - meanDImplied_dGyroScale;
                            J.col(static_cast<Eigen::Index>(2 * nMod + 1)) = -step.dt * lever - meanDImplied_dGyroBias;
                        }
                        out.H.noalias() += w * (J.transpose() * J);
                        out.g.noalias() += w * (J.transpose() * r);
                    }
                }

                // 2. Optional reference-pose anchors (separate global wheel scale from gyro scale & bias).
                if (step.hasReference) {
                    if (options.referenceTranslationWeight > 0) {
                        const Eigen::Vector2d rTrans = options.referenceTranslationWeight * (meanT - step.refTwistTranslation);
                        const double kRef = options.robustScaleMeters * 2.0;
                        const double w = cauchyWeight(rTrans.norm(), kRef);
                        if (kRef > 0)
                            out.cost += 0.5 * kRef * kRef * std::log(1.0 + rTrans.squaredNorm() / (kRef * kRef));
                        else
                            out.cost += 0.5 * rTrans.squaredNorm();
                        out.totalScalarResiduals += 2;

                        if (buildLinearSystem) {
                            J.setZero();
                            for (size_t j = 0; j < nMod; j++) {
                                const double c = options.referenceTranslationWeight * modWeights[j] * invWeightSum;
                                J.col(static_cast<Eigen::Index>(2 * j)) = c * dImplied_dScale[j];
                                J.col(static_cast<Eigen::Index>(2 * j + 1)) = c * dImplied_dSteer[j];
                            }
                            if (estimateGyro) {
                                J.col(static_cast<Eigen::Index>(2 * nMod)) = options.referenceTranslationWeight * meanDImplied_dGyroScale;
                                J.col(static_cast<Eigen::Index>(2 * nMod + 1)) = options.referenceTranslationWeight * meanDImplied_dGyroBias;
                            }
                            out.H.noalias() += w * (J.transpose() * J);
                            out.g.noalias() += w * (J.transpose() * rTrans);
                        }
                    }
                    if (estimateGyro && options.referenceYawWeight > 0) {
                        const double rYaw = options.referenceYawWeight * (dtheta - step.refDtheta);
                        const double kYaw = options.referenceYawWeight * 0.02;
                        const double w = cauchyWeight(std::abs(rYaw), kYaw);
                        out.cost += 0.5 * kYaw * kYaw * std::log(1.0 + (rYaw * rYaw) / (kYaw * kYaw));
                        out.totalScalarResiduals += 1;

                        if (buildLinearSystem) {
                            const Eigen::Index gsIdx = static_cast<Eigen::Index>(2 * nMod);
                            const Eigen::Index gbIdx = static_cast<Eigen::Index>(2 * nMod + 1);
                            const double jGs = options.referenceYawWeight * step.rawGyroDtheta;
                            const double jGb = -options.referenceYawWeight * step.dt;
                            out.H(gsIdx, gsIdx) += w * jGs * jGs;
                            out.H(gsIdx, gbIdx) += w * jGs * jGb;
                            out.H(gbIdx, gsIdx) += w * jGb * jGs;
                            out.H(gbIdx, gbIdx) += w * jGb * jGb;
                            out.g(gsIdx) += w * jGs * rYaw;
                            out.g(gbIdx) += w * jGb * rYaw;
                        }
                    }
                }
            }
            return out;
        }

        std::string formatFixed(double value, int decimals) {
            char buffer[64];
            std::snprintf(buffer, sizeof(buffer), "%.*f", decimals, value);
            return buffer;
        }
    }

    std::optional<RawSwerveLog> loadRawSwerveLog(const std::string &path, std::string &errorMessage) {
        std::ifstream file(path);
        if (!file) {
            errorMessage = "Cannot open raw swerve log " + path;
            return std::nullopt;
        }

        RawSwerveLog log;
        log.name = path;
        bool hasHeader = false;
        bool hasReferenceColumns = false;
        size_t expectedColumns = 0;

        std::string line;
        size_t lineNumber = 0;
        while (std::getline(file, line)) {
            lineNumber++;
            if (!line.empty() && line.back() == '\r')
                line.pop_back();
            const std::string trimmed = trim(line);
            if (trimmed.empty())
                continue;

            if (trimmed[0] == '#') {
                const std::string directive = trim(trimmed.substr(1));
                const std::string prefix = "module:";
                if (directive.rfind(prefix, 0) == 0) {
                    const std::vector<std::string> coords = splitCsv(directive.substr(prefix.size()));
                    double x = 0, y = 0;
                    if (coords.size() != 2 || !parseFiniteDouble(coords[0], x) || !parseFiniteDouble(coords[1], y)) {
                        errorMessage = path + ":" + std::to_string(lineNumber) + ": invalid # module: x,y metadata";
                        return std::nullopt;
                    }
                    log.moduleLocations.emplace_back(x, y);
                }
                continue;
            }

            const std::vector<std::string> fields = splitCsv(trimmed);
            if (!hasHeader) {
                if (log.moduleLocations.size() < 2) {
                    errorMessage = path + ": expected at least 2 '# module: x,y' metadata lines before the CSV header";
                    return std::nullopt;
                }
                const size_t baseColumns = 3 + 2 * log.moduleLocations.size();
                if (fields.size() == baseColumns) {
                    hasReferenceColumns = false;
                } else if (fields.size() == baseColumns + 3) {
                    hasReferenceColumns = true;
                } else {
                    errorMessage = path + ":" + std::to_string(lineNumber) + ": expected " + std::to_string(baseColumns) + " or " +
                                   std::to_string(baseColumns + 3) + " columns for " + std::to_string(log.moduleLocations.size()) +
                                   " modules, found " + std::to_string(fields.size());
                    return std::nullopt;
                }
                expectedColumns = fields.size();
                hasHeader = true;
                continue;
            }

            if (fields.size() != expectedColumns) {
                errorMessage = path + ":" + std::to_string(lineNumber) + ": expected " + std::to_string(expectedColumns) +
                               " columns, found " + std::to_string(fields.size());
                return std::nullopt;
            }

            RawSwerveSample sample;
            double collisionFlag = 0;
            if (!parseFiniteDouble(fields[0], sample.timestampSeconds) ||
                !parseFiniteDouble(fields[1], sample.gyroYawRadians) ||
                !parseFiniteDouble(fields[2], collisionFlag)) {
                errorMessage = path + ":" + std::to_string(lineNumber) + ": invalid timestamp, gyro yaw, or collision flag";
                return std::nullopt;
            }
            sample.isCollision = collisionFlag != 0.0;
            const size_t nMod = log.moduleLocations.size();
            sample.moduleDistancesMeters.resize(nMod);
            sample.moduleAnglesRadians.resize(nMod);
            for (size_t i = 0; i < nMod; i++) {
                if (!parseFiniteDouble(fields[3 + 2 * i], sample.moduleDistancesMeters[i]) ||
                    !parseFiniteDouble(fields[3 + 2 * i + 1], sample.moduleAnglesRadians[i])) {
                    errorMessage = path + ":" + std::to_string(lineNumber) + ": invalid module " + std::to_string(i) + " reading";
                    return std::nullopt;
                }
            }
            if (hasReferenceColumns) {
                const size_t refStart = 3 + 2 * nMod;
                if (!fields[refStart].empty() && !fields[refStart + 1].empty() && !fields[refStart + 2].empty()) {
                    if (!parseFiniteDouble(fields[refStart], sample.referenceX) ||
                        !parseFiniteDouble(fields[refStart + 1], sample.referenceY) ||
                        !parseFiniteDouble(fields[refStart + 2], sample.referenceYawRadians)) {
                        errorMessage = path + ":" + std::to_string(lineNumber) + ": invalid reference pose";
                        return std::nullopt;
                    }
                    sample.hasReferencePose = true;
                }
            }
            log.samples.push_back(std::move(sample));
        }

        if (!hasHeader || log.samples.size() < 2) {
            errorMessage = path + ": raw swerve log needs a header and at least two samples";
            return std::nullopt;
        }
        return log;
    }

    std::optional<SwerveCalibrationResult> calibrateSwerve(const std::vector<RawSwerveLog> &logs,
                                                           const SwerveCalibrationOptions &options,
                                                           std::string &errorMessage) {
        if (logs.empty()) {
            errorMessage = "At least one raw swerve log is required";
            return std::nullopt;
        }
        const std::vector<Eigen::Vector2d> &moduleLocations = logs.front().moduleLocations;
        const size_t nMod = moduleLocations.size();
        if (nMod < 3) {
            errorMessage = "Per-module swerve calibration requires at least 3 modules, found " + std::to_string(nMod);
            return std::nullopt;
        }
        for (const Eigen::Vector2d &loc : moduleLocations) {
            if (!loc.allFinite()) {
                errorMessage = "Module locations must be finite";
                return std::nullopt;
            }
        }
        for (size_t li = 1; li < logs.size(); li++) {
            if (logs[li].moduleLocations.size() != nMod) {
                errorMessage = "All raw swerve logs must have the same number of modules";
                return std::nullopt;
            }
            for (size_t i = 0; i < nMod; i++) {
                if ((logs[li].moduleLocations[i] - moduleLocations[i]).norm() > 1e-6) {
                    errorMessage = "All raw swerve logs must share the same module locations";
                    return std::nullopt;
                }
            }
        }

        SwerveCalibrationResult result;
        std::vector<SwerveStep> steps;
        double refTurnRadians = 0;
        size_t refStepCount = 0;

        for (const RawSwerveLog &log : logs) {
            const size_t stepsBefore = steps.size();
            for (size_t k = 1; k < log.samples.size(); k++) {
                const RawSwerveSample &prev = log.samples[k - 1];
                const RawSwerveSample &curr = log.samples[k];
                result.totalSteps++;

                if (prev.moduleDistancesMeters.size() != nMod || prev.moduleAnglesRadians.size() != nMod ||
                    curr.moduleDistancesMeters.size() != nMod || curr.moduleAnglesRadians.size() != nMod) {
                    result.droppedSteps++;
                    continue;
                }
                const double dt = curr.timestampSeconds - prev.timestampSeconds;
                if (!std::isfinite(dt) || !(dt > 0) || dt > options.maximumStepDurationSeconds) {
                    result.droppedSteps++;
                    continue;
                }
                if (prev.isCollision || curr.isCollision || !std::isfinite(prev.gyroYawRadians) || !std::isfinite(curr.gyroYawRadians)) {
                    result.droppedSteps++;
                    continue;
                }
                const double rawGyroDtheta = wrapAngle(curr.gyroYawRadians - prev.gyroYawRadians);
                if (std::abs(rawGyroDtheta) > options.maximumGyroJumpRadians) {
                    result.droppedSteps++;
                    continue;
                }

                bool validModules = true;
                SwerveStep step;
                step.dt = dt;
                step.rawGyroDtheta = rawGyroDtheta;
                step.deltaDist.resize(nMod);
                step.midAngle.resize(nMod);
                Eigen::Vector2d meanT = Eigen::Vector2d::Zero();
                for (size_t i = 0; i < nMod; i++) {
                    const double dPrev = prev.moduleDistancesMeters[i];
                    const double dCurr = curr.moduleDistancesMeters[i];
                    const double aPrev = prev.moduleAnglesRadians[i];
                    const double aCurr = curr.moduleAnglesRadians[i];
                    if (!std::isfinite(dPrev) || !std::isfinite(dCurr) || !std::isfinite(aPrev) || !std::isfinite(aCurr)) {
                        validModules = false;
                        break;
                    }
                    step.deltaDist[i] = dCurr - dPrev;
                    step.midAngle[i] = aPrev + 0.5 * wrapAngle(aCurr - aPrev);
                    const Eigen::Vector2d lever(moduleLocations[i].y(), -moduleLocations[i].x());
                    meanT += Eigen::Vector2d(step.deltaDist[i] * std::cos(step.midAngle[i]),
                                             step.deltaDist[i] * std::sin(step.midAngle[i])) +
                             rawGyroDtheta * lever;
                }
                if (!validModules) {
                    result.droppedSteps++;
                    continue;
                }
                meanT /= static_cast<double>(nMod);
                result.totalTranslationMeters += meanT.norm();
                if (rawGyroDtheta > 0)
                    result.leftTurns += rawGyroDtheta / (2.0 * PI);
                else
                    result.rightTurns += (-rawGyroDtheta) / (2.0 * PI);

                if (prev.hasReferencePose && curr.hasReferencePose &&
                    std::isfinite(prev.referenceX) && std::isfinite(prev.referenceY) && std::isfinite(prev.referenceYawRadians) &&
                    std::isfinite(curr.referenceX) && std::isfinite(curr.referenceY) && std::isfinite(curr.referenceYawRadians)) {
                    const double dxField = curr.referenceX - prev.referenceX;
                    const double dyField = curr.referenceY - prev.referenceY;
                    const double c = std::cos(prev.referenceYawRadians);
                    const double s = std::sin(prev.referenceYawRadians);
                    const double dxBody = c * dxField + s * dyField;
                    const double dyBody = -s * dxField + c * dyField;
                    const double refDtheta = wrapAngle(curr.referenceYawRadians - prev.referenceYawRadians);
                    step.hasReference = true;
                    step.refDtheta = refDtheta;
                    step.refTwistTranslation = relativeDisplacementToTwistTranslation(dxBody, dyBody, refDtheta);
                    refTurnRadians += std::abs(refDtheta);
                    refStepCount++;
                }

                steps.push_back(std::move(step));
            }
            if (steps.size() > stepsBefore)
                result.usedLogs.push_back(log.name);
        }

        result.usedSteps = steps.size();
        if (steps.size() < 20) {
            errorMessage = "Too few usable swerve steps (" + std::to_string(steps.size()) + "): drive and spin the robot smoothly";
            return std::nullopt;
        }

        const bool estimateGyro = options.estimateGyroScaleAndBias && refStepCount >= 20 &&
                                  (refTurnRadians / (2.0 * PI)) >= MINIMUM_GYRO_CALIBRATION_TURNS;
        result.hasGyroCalibration = estimateGyro;
        const Eigen::Index dim = static_cast<Eigen::Index>(2 * nMod + (estimateGyro ? 2 : 0));

        Eigen::VectorXd params = Eigen::VectorXd::Zero(dim);
        for (size_t i = 0; i < nMod; i++) {
            params(static_cast<Eigen::Index>(2 * i)) = 1.0;
            params(static_cast<Eigen::Index>(2 * i + 1)) = 0.0;
        }
        if (estimateGyro) {
            params(static_cast<Eigen::Index>(2 * nMod)) = 1.0;
            params(static_cast<Eigen::Index>(2 * nMod + 1)) = 0.0;
        }

        CostAndLinearSystem current = evaluateSystem(steps, moduleLocations, params, estimateGyro, options, true);
        result.initialRmsKinematicResidualMeters = std::sqrt(
                current.unweightedResidualSqSum / static_cast<double>(std::max<size_t>(1, current.kinematicResidualCount)));

        double lambda = 1e-4;
        for (int iter = 0; iter < MAX_LM_ITERATIONS; iter++) {
            Eigen::MatrixXd dampedH = current.H;
            for (Eigen::Index d = 0; d < dim; d++)
                dampedH(d, d) += lambda * std::max(1.0, dampedH(d, d));

            const Eigen::VectorXd delta = dampedH.ldlt().solve(-current.g);
            if (!delta.allFinite())
                break;

            Eigen::VectorXd candidate = params + delta;
            // Keep wheel scales and gyro scale physically positive and steer offsets wrapped to [-pi, pi].
            for (size_t i = 0; i < nMod; i++) {
                candidate(static_cast<Eigen::Index>(2 * i)) = std::clamp(candidate(static_cast<Eigen::Index>(2 * i)), 0.5, 2.0);
                candidate(static_cast<Eigen::Index>(2 * i + 1)) = wrapAngle(candidate(static_cast<Eigen::Index>(2 * i + 1)));
            }
            if (estimateGyro) {
                candidate(static_cast<Eigen::Index>(2 * nMod)) = std::clamp(candidate(static_cast<Eigen::Index>(2 * nMod)), 0.5, 2.0);
            }

            const CostAndLinearSystem eval = evaluateSystem(steps, moduleLocations, candidate, estimateGyro, options, false);
            if (eval.cost < current.cost) {
                const double stepNorm = (candidate - params).norm();
                params = candidate;
                current = evaluateSystem(steps, moduleLocations, params, estimateGyro, options, true);
                lambda = std::max(1e-9, lambda * 0.3);
                if (stepNorm < 1e-9)
                    break;
            } else {
                lambda = std::min(1e6, lambda * 5.0);
                if (lambda >= 1e6)
                    break;
            }
        }

        result.finalRmsKinematicResidualMeters = std::sqrt(
                current.unweightedResidualSqSum / static_cast<double>(std::max<size_t>(1, current.kinematicResidualCount)));

        // Compute parameter covariance and observability from the converged Gauss-Newton Hessian H = J^T W J.
        const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(current.H);
        const Eigen::VectorXd eigenvalues = eig.eigenvalues();
        const double maxEigenvalue = eigenvalues.maxCoeff();
        const double minEigenvalue = eigenvalues.minCoeff();
        const bool isWellConditioned = maxEigenvalue > 0 && minEigenvalue > maxEigenvalue * 1e-8;

        Eigen::VectorXd stdDevs = Eigen::VectorXd::Constant(dim, NAN);
        if (isWellConditioned) {
            const double dof = static_cast<double>(std::max<size_t>(1, current.totalScalarResiduals > static_cast<size_t>(dim)
                                                                               ? current.totalScalarResiduals - static_cast<size_t>(dim)
                                                                               : 1));
            const double residualVariance = (2.0 * current.cost) / dof;
            const Eigen::MatrixXd covariance = current.H.ldlt().solve(Eigen::MatrixXd::Identity(dim, dim)) * residualVariance;
            for (Eigen::Index d = 0; d < dim; d++)
                stdDevs(d) = std::sqrt(std::max(0.0, covariance(d, d)));
        }

        result.modules.resize(nMod);
        bool allModulesTight = isWellConditioned;
        for (size_t i = 0; i < nMod; i++) {
            SwerveModuleCalibrationResult &mod = result.modules[i];
            mod.moduleIndex = static_cast<int>(i);
            mod.location = moduleLocations[i];
            mod.wheelRadiusScale = params(static_cast<Eigen::Index>(2 * i));
            mod.wheelRadiusScaleStandardDeviation = stdDevs(static_cast<Eigen::Index>(2 * i));
            mod.steerZeroOffsetRadians = params(static_cast<Eigen::Index>(2 * i + 1));
            mod.steerZeroOffsetStandardDeviationRadians = stdDevs(static_cast<Eigen::Index>(2 * i + 1));
            if (!(mod.wheelRadiusScaleStandardDeviation <= MAXIMUM_CONFIRMING_SCALE_STD) ||
                !(mod.steerZeroOffsetStandardDeviationRadians <= MAXIMUM_CONFIRMING_STEER_STD_RAD)) {
                allModulesTight = false;
            }
        }
        if (estimateGyro) {
            result.gyroScale = params(static_cast<Eigen::Index>(2 * nMod));
            result.gyroScaleStandardDeviation = stdDevs(static_cast<Eigen::Index>(2 * nMod));
            result.gyroBiasRadPerSec = params(static_cast<Eigen::Index>(2 * nMod + 1));
            result.gyroBiasStandardDeviationRadPerSec = stdDevs(static_cast<Eigen::Index>(2 * nMod + 1));
        } else {
            result.warnings.push_back("No reference vision poses with sufficient rotation: gyro scale stays 1.0 (any gyro scale error is "
                                      "absorbed into the common wheel scale)");
        }

        if (!isWellConditioned) {
            result.confirmation = "not confirmed: parameters are not individually observable (drive straight, strafe, and spin in place both ways)";
        } else if (result.leftTurns < MINIMUM_CONFIRMING_TURNS_EACH_WAY || result.rightTurns < MINIMUM_CONFIRMING_TURNS_EACH_WAY) {
            result.confirmation = "not confirmed: spin at least 0.5 turns both left and right to observe all wheel scales and steering offsets";
        } else if (result.totalTranslationMeters < MINIMUM_CONFIRMING_TRANSLATION_METERS) {
            result.confirmation = "not confirmed: drive at least 2 m in addition to spinning to separate per-module parameters";
        } else if (!allModulesTight) {
            result.confirmation = "not confirmed: parameter uncertainty is too large (check for excessive slip or collect more motion)";
        } else {
            result.confirmation = "confirmed by " + std::to_string(result.usedSteps) + " steps (" +
                                  formatFixed(result.totalTranslationMeters, 1) + " m driven, " +
                                  formatFixed(result.leftTurns, 1) + " left / " + formatFixed(result.rightTurns, 1) + " right turns)";
            result.isConfirmed = true;
        }
        return result;
    }

    std::string formatSwerveReport(const SwerveCalibrationResult &result) {
        std::ostringstream out;
        out << "Swerve per-module calibration (" << result.modules.size() << " modules):\n";
        out << "  " << result.confirmation << "\n";
        out << "  steps used: " << result.usedSteps << " (dropped " << result.droppedSteps << "), distance "
            << formatFixed(result.totalTranslationMeters, 2) << " m, turns " << formatFixed(result.leftTurns, 2) << " left / "
            << formatFixed(result.rightTurns, 2) << " right\n";
        out << "  RMS kinematic residual: " << formatFixed(result.initialRmsKinematicResidualMeters * 1000.0, 3) << " mm -> "
            << formatFixed(result.finalRmsKinematicResidualMeters * 1000.0, 3) << " mm\n";
        for (const SwerveModuleCalibrationResult &mod : result.modules) {
            out << "  module " << mod.moduleIndex << " (" << formatFixed(mod.location.x(), 3) << ", "
                << formatFixed(mod.location.y(), 3) << " m): scale " << formatFixed(mod.wheelRadiusScale, 5);
            if (std::isfinite(mod.wheelRadiusScaleStandardDeviation))
                out << " (+/- " << formatFixed(mod.wheelRadiusScaleStandardDeviation, 5) << ")";
            out << ", steer offset " << formatFixed(mod.steerZeroOffsetRadians * 180.0 / PI, 3) << " deg ("
                << formatFixed(mod.steerZeroOffsetRadians, 5) << " rad";
            if (std::isfinite(mod.steerZeroOffsetStandardDeviationRadians))
                out << " +/- " << formatFixed(mod.steerZeroOffsetStandardDeviationRadians * 180.0 / PI, 3) << " deg";
            out << ")\n";
        }
        if (result.hasGyroCalibration) {
            out << "  gyro: scale " << formatFixed(result.gyroScale, 5);
            if (std::isfinite(result.gyroScaleStandardDeviation))
                out << " (+/- " << formatFixed(result.gyroScaleStandardDeviation, 5) << ")";
            out << ", bias " << formatFixed(result.gyroBiasRadPerSec * 180.0 / PI, 4) << " deg/s ("
                << formatFixed(result.gyroBiasRadPerSec, 6) << " rad/s)\n";
        }
        for (const std::string &warning : result.warnings)
            out << "warning: " << warning << "\n";
        return out.str();
    }

    nlohmann::json toJson(const SwerveCalibrationResult &result) {
        nlohmann::json modulesJson = nlohmann::json::array();
        nlohmann::json scalesJson = nlohmann::json::array();
        nlohmann::json offsetsJson = nlohmann::json::array();
        for (const SwerveModuleCalibrationResult &mod : result.modules) {
            scalesJson.push_back(mod.wheelRadiusScale);
            offsetsJson.push_back(mod.steerZeroOffsetRadians);
            modulesJson.push_back({
                    {"index", mod.moduleIndex},
                    {"locationMeters", {{"x", mod.location.x()}, {"y", mod.location.y()}}},
                    {"wheelRadiusScale", mod.wheelRadiusScale},
                    {"wheelRadiusScaleStandardDeviation",
                     std::isfinite(mod.wheelRadiusScaleStandardDeviation) ? nlohmann::json(mod.wheelRadiusScaleStandardDeviation) : nlohmann::json(nullptr)},
                    {"steerZeroOffsetRadians", mod.steerZeroOffsetRadians},
                    {"steerZeroOffsetDegrees", mod.steerZeroOffsetRadians * 180.0 / PI},
                    {"steerZeroOffsetStandardDeviationRadians",
                     std::isfinite(mod.steerZeroOffsetStandardDeviationRadians) ? nlohmann::json(mod.steerZeroOffsetStandardDeviationRadians) : nlohmann::json(nullptr)}
            });
        }
        return {
                {"confirmed", result.isConfirmed},
                {"confirmation", result.confirmation},
                {"wheelRadiusScales", scalesJson},
                {"steerZeroOffsetsRadians", offsetsJson},
                {"modules", modulesJson},
                {"gyro", {
                        {"estimated", result.hasGyroCalibration},
                        {"scale", result.gyroScale},
                        {"scaleStandardDeviation",
                         std::isfinite(result.gyroScaleStandardDeviation) ? nlohmann::json(result.gyroScaleStandardDeviation) : nlohmann::json(nullptr)},
                        {"biasRadPerSec", result.gyroBiasRadPerSec},
                        {"biasStandardDeviationRadPerSec",
                         std::isfinite(result.gyroBiasStandardDeviationRadPerSec) ? nlohmann::json(result.gyroBiasStandardDeviationRadPerSec) : nlohmann::json(nullptr)}
                }},
                {"steps", {{"total", result.totalSteps}, {"used", result.usedSteps}, {"dropped", result.droppedSteps}}},
                {"motion", {{"translationMeters", result.totalTranslationMeters}, {"leftTurns", result.leftTurns}, {"rightTurns", result.rightTurns}}},
                {"rmsKinematicResidualMeters", {{"initial", result.initialRmsKinematicResidualMeters}, {"final", result.finalRmsKinematicResidualMeters}}},
                {"logsUsed", result.usedLogs},
                {"warnings", result.warnings}
        };
    }
}
