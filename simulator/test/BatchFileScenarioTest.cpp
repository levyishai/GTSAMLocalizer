/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/BatchFile.h"
#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/Version.h"
#include "gtsamlocalizer/WireFormat.h"
#include "gtsamlocalizer/simulator/Simulation.h"

#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <random>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::simulator;

namespace {
    std::string getTestOutputPath(const std::string &fileName) {
        const char *overridingDirectory = std::getenv("GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY");
        const std::string directory = overridingDirectory != nullptr && *overridingDirectory != '\0' ? overridingDirectory
                                                                                                      : GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY;
        std::filesystem::create_directories(directory);
        return directory + "/" + fileName;
    }

    void appendEntry(std::vector<uint8_t> &file, const std::vector<uint8_t> &message) {
        const std::vector<uint8_t> entry = BatchFile::encodeEntry(message);
        file.insert(file.end(), entry.begin(), entry.end());
    }

    void writeFile(const std::string &path, const std::vector<uint8_t> &bytes) {
        std::ofstream file(path, std::ios::binary);
        file.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    }

    /**
     * Fills the stack below the caller with a pattern, so a later call that reads a variable it never set reads the pattern.
     */
#ifdef _MSC_VER
    __declspec(noinline)
#else
    __attribute__((noinline))
#endif
    void scribbleStack(uint8_t pattern) {
        volatile uint8_t stack[512 * 1024];
        for (size_t i = 0; i < sizeof(stack); i++)
            stack[i] = pattern;
    }

    /**
     * @return a simulator run with live tag learning, recorded as batch messages, and its config
     */
    std::pair<LocalizerConfig, std::vector<std::vector<uint8_t>>> recordLearningRun(double durationSeconds) {
        ScenarioConfig scenario = Simulation::createDefaultScenario();
        scenario.durationSeconds = durationSeconds;
        scenario.shouldRecordBatches = true;
        LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
        config.tagEstimation = TagEstimationConfig::createLearn();
        const SimulationResult run = Simulation::run(scenario, config);
        std::vector<std::vector<uint8_t>> batchMessages;
        for (const CycleBatch &batch : run.batches)
            batchMessages.push_back(WireFormat::encodeBatch(batch));
        return {config, batchMessages};
    }

    /**
     * Processes the batch messages, calling the function before each one, and gives each result's message.
     */
    template<typename BeforeEachBatch>
    std::vector<std::vector<uint8_t>> processAll(const LocalizerConfig &config, const std::vector<std::vector<uint8_t>> &batchMessages,
                                                 BeforeEachBatch beforeEachBatch) {
        Localizer localizer(config);
        std::vector<std::vector<uint8_t>> resultMessages;
        std::string errorMessage;
        for (const std::vector<uint8_t> &batchMessage : batchMessages) {
            const std::optional<CycleBatch> batch = WireFormat::decodeBatch(batchMessage.data(), batchMessage.size(), errorMessage);
            beforeEachBatch();
            resultMessages.push_back(WireFormat::encodeResult(localizer.process(batch.value())));
        }
        return resultMessages;
    }
}

/**
 * Writes a simulator run, with live tag learning, as a batch file, and the result the core gives for each of its batches, for the Java tests:
 * the same batches through JNI must give the same result bytes. The core here processes the batches as read back from the file, since a
 * rotation read back from its quaternion can differ from the original in the last bits. Reading the file back checks the batch file reader.
 */
TEST(BatchFileScenarioTest, writesASimulatorRunForTheJavaTests) {
    ScenarioConfig scenario = Simulation::createDefaultScenario();
    scenario.durationSeconds = 6;
    scenario.shouldRecordBatches = true;
    LocalizerConfig config = Simulation::createLocalizerConfig(scenario);
    config.tagEstimation = TagEstimationConfig::createLearn();
    const SimulationResult run = Simulation::run(scenario, config);
    ASSERT_FALSE(run.batches.empty());

    std::vector<uint8_t> batchFile = BatchFile::encodeHeader(LIBRARY_VERSION);
    appendEntry(batchFile, WireFormat::encodeConfig(config));
    appendEntry(batchFile, WireFormat::encodeMap(""));
    for (const CycleBatch &batch : run.batches)
        appendEntry(batchFile, WireFormat::encodeBatch(batch));
    std::string errorMessage;
    const std::optional<BatchFile::Contents> contents = BatchFile::decode(batchFile.data(), batchFile.size(), errorMessage);
    ASSERT_TRUE(contents.has_value()) << errorMessage;
    ASSERT_EQ(run.batches.size() + 2, contents->messages.size());

    const std::vector<uint8_t> &configMessage = contents->messages[0];
    const std::optional<LocalizerConfig> decodedConfig = WireFormat::decodeConfig(configMessage.data(), configMessage.size(), errorMessage);
    ASSERT_TRUE(decodedConfig.has_value()) << errorMessage;
    Localizer localizer(decodedConfig.value());
    std::vector<uint8_t> resultFile = BatchFile::encodeHeader(LIBRARY_VERSION);
    CycleResult lastResult;
    for (size_t i = 2; i < contents->messages.size(); i++) {
        const std::vector<uint8_t> &batchMessage = contents->messages[i];
        const std::optional<CycleBatch> batch = WireFormat::decodeBatch(batchMessage.data(), batchMessage.size(), errorMessage);
        ASSERT_TRUE(batch.has_value()) << errorMessage;
        lastResult = localizer.process(batch.value());
        appendEntry(resultFile, WireFormat::encodeResult(lastResult));
    }

    ASSERT_TRUE(lastResult.hasPose);
    EXPECT_LT((lastResult.fieldToRobot.translation() - run.records.back().estimatedPose.translation()).norm(), 1e-6);
    writeFile(getTestOutputPath("simulator-run.batches"), batchFile);
    writeFile(getTestOutputPath("simulator-run.results"), resultFile);
}

/**
 * Replay must give the same results whatever else the program does, so the results may depend on nothing but the batches: not on where
 * the heap puts things, nor on what was left on the stack, which would show a variable read before it is set.
 */
TEST(BatchFileScenarioTest, resultsDependOnNothingButTheBatches) {
    const auto [config, batchMessages] = recordLearningRun(3);
    const std::vector<std::vector<uint8_t>> reference = processAll(config, batchMessages, [] {});

    std::mt19937 random(5990);
    std::vector<std::vector<uint8_t>> keptBlocks;
    const std::vector<std::vector<uint8_t>> withScatteredHeap = processAll(config, batchMessages, [&] {
        for (int i = 0; i < 20; i++) {
            keptBlocks.emplace_back(16 + random() % 4096, static_cast<uint8_t>(random()));
            if (random() % 2 == 0)
                keptBlocks.erase(keptBlocks.begin() + static_cast<std::ptrdiff_t>(random() % keptBlocks.size()));
        }
    });
    EXPECT_TRUE(reference == withScatteredHeap);

    for (const uint8_t pattern : {0x00, 0xFF, 0x3F}) {
        const std::vector<std::vector<uint8_t>> withScribbledStack = processAll(config, batchMessages, [pattern] {
            scribbleStack(pattern);
        });
        EXPECT_TRUE(reference == withScribbledStack) << "stack pattern " << static_cast<int>(pattern);
    }
}
