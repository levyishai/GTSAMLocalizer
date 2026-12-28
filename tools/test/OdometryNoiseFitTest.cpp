/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "OdometryNoiseFit.h"
#include "ToolScenarios.h"

#include <gtest/gtest.h>

#include <iostream>
#include <map>

namespace gtsamlocalizer::tools::test {
    namespace {
        /**
         * A robot driving all over the field whose odometry's real noise follows the noise formula, with slips and collisions. The noise is
         * larger than a real robot's per step, so that in a few minutes the windows' errors are as large as the camera fixes' noise, but still
         * small against a step's length, which the formula reads from the noisy step as a step builder does. The wheels' yaw mismatch grows
         * in a slip, but the real noise does not follow it: a signal that does not help.
         */
        simulator::ScenarioConfig createNoiseScenario(double durationSeconds) {
            simulator::ScenarioConfig scenario = simulator::Simulation::createDefaultScenario();
            scenario.durationSeconds = durationSeconds;
            scenario.shouldRecordBatches = true;
            simulator::ScenarioConfig::NoiseFormula &formula = scenario.odometryNoiseFormula;
            formula.isEnabled = true;
            formula.translationFloorMetersPerSquareRootSecond = 0.006;
            formula.translationPerMeter = 0.08;
            formula.kinematicResidualGain = 2;
            formula.yawMismatchGainMetersPerRadian = 0;
            formula.collisionFactor = 4;
            formula.slipsPerSecond = 0.4;
            formula.slipKinematicResidualMetersPerSecond = 0.3;
            formula.slipYawMismatchRadiansPerSecond = 0.6;
            formula.collisionsPerSecond = 0.05;
            return scenario;
        }

        OdometryNoiseModel getTrueModel(const simulator::ScenarioConfig::NoiseFormula &formula) {
            OdometryNoiseModel model;
            model.translationStandardDeviationFloorMetersPerSquareRootSecond = formula.translationFloorMetersPerSquareRootSecond;
            model.translationStandardDeviationPerMeter = formula.translationPerMeter;
            model.kinematicResidualGain = formula.kinematicResidualGain;
            model.yawMismatchGainMetersPerRadian = formula.yawMismatchGainMetersPerRadian;
            model.rotationStandardDeviationFloorRadiansPerSquareRootSecond = formula.rotationFloorRadiansPerSquareRootSecond;
            model.rotationStandardDeviationPerRadian = formula.rotationPerRadian;
            model.gyroJumpRotationStandardDeviationRadians = 0;
            model.collisionStandardDeviationFactor = formula.collisionFactor;
            return model;
        }

        const NoiseCoefficient &findCoefficient(const NoiseFitResult &result, const std::string &name) {
            return *std::find_if(result.coefficients.begin(), result.coefficients.end(),
                                 [&](const NoiseCoefficient &coefficient) { return coefficient.name == name; });
        }
    }

    TEST(OdometryNoiseFitTest, theStartIsTheFormulaTheStepsWereLoggedWith) {
        const simulator::ScenarioConfig scenario = createNoiseScenario(60);
        const LocalizerConfig config = simulator::Simulation::createLocalizerConfig(scenario);
        const simulator::SimulationResult run = simulator::Simulation::run(scenario, config);
        std::string errorMessage;
        const std::optional<NoiseFitResult> result = fitOdometryNoise({createSegment(run, config, "noise")}, {config}, CalibrationSettings(),
                                                                      std::cout, errorMessage);
        ASSERT_TRUE(result.has_value()) << errorMessage;
        // The simulator logs every step with 1.5 times its real noise, by the formula.
        EXPECT_FALSE(result->isStartFromSteps);
        const nlohmann::json trueValues = getTrueModel(scenario.odometryNoiseFormula).toJson();
        const nlohmann::json startValues = result->startModel.toJson();
        for (const auto &[name, value] : startValues.items()) {
            const double expected = name == "collisionStandardDeviationFactor" ? trueValues.at(name).get<double>()
                                                                                : name == "gyroJumpRotationStandardDeviationRadians"
                                                                                  ? OdometryNoiseModel().gyroJumpRotationStandardDeviationRadians
                                                                                  : 1.5 * trueValues.at(name).get<double>();
            EXPECT_NEAR(value.get<double>(), expected, 1e-12 + 1e-6 * std::abs(expected)) << name;
        }
    }

    TEST(OdometryNoiseFitTest, theFormulaIsRecoveredAndAUselessSignalIsDropped) {
        const simulator::ScenarioConfig scenario = createNoiseScenario(300);
        const LocalizerConfig config = simulator::Simulation::createLocalizerConfig(scenario);
        const simulator::SimulationResult run = simulator::Simulation::run(scenario, config);
        // The start: values half again as large as the real ones, and a large yaw mismatch gain where the real noise has none.
        const OdometryNoiseModel trueModel = getTrueModel(scenario.odometryNoiseFormula);
        CalibrationSettings settings;
        OdometryNoiseModel start = trueModel;
        start.translationStandardDeviationFloorMetersPerSquareRootSecond *= 1.5;
        start.translationStandardDeviationPerMeter *= 1.5;
        start.kinematicResidualGain *= 1.5;
        start.yawMismatchGainMetersPerRadian = 3;
        settings.odometryNoise = start;
        std::string errorMessage;
        const std::optional<NoiseFitResult> result = fitOdometryNoise({createSegment(run, config, "noise")}, {config}, settings, std::cout,
                                                                      errorMessage);
        ASSERT_TRUE(result.has_value()) << errorMessage;
        std::cout << formatNoiseFitReport(result.value());

        const nlohmann::json trueValues = trueModel.toJson();
        for (const NoiseCoefficient &coefficient : result->coefficients) {
            const double trueValue = trueValues.at(coefficient.name).get<double>();
            std::cout << "[noise fit] " << coefficient.name << ": fitted " << coefficient.fittedValue << " +/- " << coefficient.standardDeviation
                      << ", result " << coefficient.value << " (true " << trueValue << ")\n";
            if (coefficient.decision == NoiseCoefficient::Decision::FITTED && !coefficient.isUncertain)
                EXPECT_LT(std::abs(coefficient.fittedValue - trueValue), 3 * coefficient.standardDeviation) << coefficient.name;
        }
        for (const char *name : {"translationStandardDeviationPerMeter", "kinematicResidualGain", "collisionStandardDeviationFactor"}) {
            EXPECT_EQ(findCoefficient(result.value(), name).decision, NoiseCoefficient::Decision::FITTED) << name;
            EXPECT_FALSE(findCoefficient(result.value(), name).isUncertain) << name;
        }
        const NoiseCoefficient &mismatch = findCoefficient(result.value(), "yawMismatchGainMetersPerRadian");
        EXPECT_EQ(mismatch.decision, NoiseCoefficient::Decision::DROPPED);
        EXPECT_EQ(mismatch.value, 0);
        // No step had a gyro jump.
        EXPECT_EQ(findCoefficient(result.value(), "gyroJumpRotationStandardDeviationRadians").decision,
                  NoiseCoefficient::Decision::KEPT_NOT_FITTED);
        // The simulated corners have half the pixel noise the config states.
        EXPECT_NEAR(result->fixNoiseFactor, 0.5, 3 * result->fixNoiseFactorStandardDeviation);
        for (const NoiseFitRow &row : result->translationByLength)
            EXPECT_NEAR(row.normalizedSquaredError, 1, 0.3) << row.label;
        EXPECT_TRUE(result->isConfirmed) << result->confirmation;
        // Every value, for the robot code: the kept ones as they started.
        const nlohmann::json values = toNoiseValuesJson(result.value());
        EXPECT_NEAR(values.at("kinematicResidualGain").get<double>(), findCoefficient(result.value(), "kinematicResidualGain").value, 1e-12);
        EXPECT_EQ(values.at("yawMismatchGainMetersPerRadian").get<double>(), 0);
        EXPECT_EQ(values.at("gyroJumpRotationStandardDeviationRadians").get<double>(), start.gyroJumpRotationStandardDeviationRadians);
    }

    /**
     * On logs without a slip the kinematic residual and the yaw mismatch are the sensors' noise, which says nothing of what a slip does:
     * both gains stay as they were, and the lines to paste say when the fit is not confirmed.
     */
    TEST(OdometryNoiseFitTest, withoutASlipTheSlipGainsAreKept) {
        simulator::ScenarioConfig scenario = createNoiseScenario(180);
        simulator::ScenarioConfig::NoiseFormula &formula = scenario.odometryNoiseFormula;
        formula.kinematicResidualGain = 0;
        formula.collisionsPerSecond = 0;
        formula.slipsPerSecond = 2;
        formula.slipKinematicResidualMetersPerSecond = 0.05;
        formula.slipYawMismatchRadiansPerSecond = 0.1;
        const LocalizerConfig config = simulator::Simulation::createLocalizerConfig(scenario);
        const simulator::SimulationResult run = simulator::Simulation::run(scenario, config);
        CalibrationSettings settings;
        OdometryNoiseModel start = getTrueModel(formula);
        start.kinematicResidualGain = 5;
        start.yawMismatchGainMetersPerRadian = 3;
        settings.odometryNoise = start;
        std::string errorMessage;

        const std::optional<NoiseFitResult> result = fitOdometryNoise({createSegment(run, config, "noise")}, {config}, settings, std::cout,
                                                                      errorMessage);

        ASSERT_TRUE(result.has_value()) << errorMessage;
        const std::string report = formatNoiseFitReport(result.value());
        std::cout << report;
        for (const char *name : {"kinematicResidualGain", "yawMismatchGainMetersPerRadian"}) {
            const NoiseCoefficient &coefficient = findCoefficient(result.value(), name);
            EXPECT_EQ(coefficient.decision, NoiseCoefficient::Decision::KEPT_NOT_FITTED) << name;
            EXPECT_EQ(coefficient.value, coefficient.startValue) << name;
        }
        EXPECT_EQ(result->isConfirmed, report.find("    // not confirmed") == std::string::npos);
    }
}
