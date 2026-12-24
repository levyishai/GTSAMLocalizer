#include "LogSegment.h"

#include "gtsamlocalizer/BatchFile.h"
#include "gtsamlocalizer/WireFormat.h"
#include "gtsamlocalizer/simulator/Simulation.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

using namespace gtsamlocalizer;
using namespace gtsamlocalizer::tools;

namespace {
    std::string getOutputPath(const std::string &fileName) {
        std::filesystem::create_directories(GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY);
        return std::string(GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY) + "/" + fileName;
    }

    void writeFile(const std::string &path, const std::vector<uint8_t> &bytes) {
        std::ofstream file(path, std::ios::binary);
        file.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    }

    void appendEntry(std::vector<uint8_t> &file, const std::vector<uint8_t> &message) {
        const std::vector<uint8_t> entry = BatchFile::encodeEntry(message);
        file.insert(file.end(), entry.begin(), entry.end());
    }

    simulator::SimulationResult runShortScenario() {
        simulator::ScenarioConfig scenario = simulator::Simulation::createDefaultScenario();
        scenario.durationSeconds = 5;
        scenario.shouldRecordBatches = true;
        return simulator::Simulation::run(scenario, simulator::Simulation::createLocalizerConfig(scenario));
    }
}

/**
 * A file with two localizers, as after a restart, reads as two segments, each with its own config, map and batches.
 */
TEST(LogSegmentTest, eachLocalizerInAFileIsASegment) {
    const simulator::SimulationResult run = runShortScenario();
    ASSERT_GT(run.batches.size(), 200u);
    LocalizerConfig secondConfig = simulator::Simulation::createLocalizerConfig(simulator::Simulation::createDefaultScenario());
    secondConfig.smootherLagSeconds = 7;
    std::vector<uint8_t> file = BatchFile::encodeHeader("9.8.7");
    appendEntry(file, WireFormat::encodeConfig(simulator::Simulation::createLocalizerConfig(simulator::Simulation::createDefaultScenario())));
    appendEntry(file, WireFormat::encodeMap(""));
    for (size_t i = 0; i < 100; i++)
        appendEntry(file, WireFormat::encodeBatch(run.batches[i]));
    appendEntry(file, WireFormat::encodeConfig(secondConfig));
    appendEntry(file, WireFormat::encodeMap("a map"));
    for (size_t i = 100; i < run.batches.size(); i++)
        appendEntry(file, WireFormat::encodeBatch(run.batches[i]));
    const std::string path = getOutputPath("two-localizers.batches");
    writeFile(path, file);
    std::string errorMessage;

    const std::optional<LoadedFile> loaded = loadBatchFile(path, errorMessage);

    ASSERT_TRUE(loaded.has_value()) << errorMessage;
    ASSERT_EQ(2u, loaded->segments.size());
    EXPECT_TRUE(loaded->warnings.empty());
    EXPECT_EQ("two-localizers.batches#1", loaded->segments[0].name);
    EXPECT_EQ("two-localizers.batches#2", loaded->segments[1].name);
    EXPECT_EQ("9.8.7", loaded->segments[0].libraryVersion);
    EXPECT_EQ(100u, loaded->segments[0].batches.size());
    EXPECT_EQ(run.batches.size() - 100, loaded->segments[1].batches.size());
    EXPECT_EQ("", loaded->segments[0].mapText);
    EXPECT_EQ("a map", loaded->segments[1].mapText);
    EXPECT_DOUBLE_EQ(7, loaded->segments[1].config.smootherLagSeconds);
    // A general rotation reads back to within rounding, so the loaded batch is compared with the same message decoded directly.
    const std::vector<uint8_t> message = WireFormat::encodeBatch(run.batches[150]);
    const std::optional<CycleBatch> decoded = WireFormat::decodeBatch(message.data(), message.size(), errorMessage);
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(WireFormat::encodeBatch(decoded.value()), WireFormat::encodeBatch(loaded->segments[1].batches[50]));
}

TEST(LogSegmentTest, aCutOffFileKeepsItsWholeEntriesWithAWarning) {
    std::vector<uint8_t> file = BatchFile::encodeHeader("1.0.0");
    appendEntry(file, WireFormat::encodeConfig(LocalizerConfig()));
    appendEntry(file, WireFormat::encodeBatch(CycleBatch()));
    file.resize(file.size() - 3);
    const std::string path = getOutputPath("cut-off.batches");
    writeFile(path, file);
    std::string errorMessage;

    const std::optional<LoadedFile> loaded = loadBatchFile(path, errorMessage);

    ASSERT_TRUE(loaded.has_value()) << errorMessage;
    ASSERT_EQ(1u, loaded->segments.size());
    EXPECT_TRUE(loaded->segments[0].batches.empty());
    ASSERT_EQ(1u, loaded->warnings.size());
}

TEST(LogSegmentTest, filesThatAreNotBatchFilesAreRefused) {
    std::string errorMessage;
    EXPECT_FALSE(loadBatchFile(getOutputPath("missing.batches"), errorMessage).has_value());

    const std::string notABatchFile = getOutputPath("not-a-batch-file.batches");
    writeFile(notABatchFile, {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16});
    EXPECT_FALSE(loadBatchFile(notABatchFile, errorMessage).has_value());

    std::vector<uint8_t> batchBeforeConfig = BatchFile::encodeHeader("1.0.0");
    appendEntry(batchBeforeConfig, WireFormat::encodeBatch(CycleBatch()));
    const std::string batchBeforeConfigPath = getOutputPath("batch-before-config.batches");
    writeFile(batchBeforeConfigPath, batchBeforeConfig);
    EXPECT_FALSE(loadBatchFile(batchBeforeConfigPath, errorMessage).has_value());
    EXPECT_NE(std::string::npos, errorMessage.find("before any config")) << errorMessage;
}

/**
 * A tag's distance follows from its size in the image, and tags past the limit are left out, with frames left empty.
 */
TEST(LogSegmentTest, farTagsAreLeftOutByTheirSizeInTheImage) {
    constexpr double focalLengthPixels = 900, tagSizeMeters = 0.1651;
    const auto createTag = [&](int tagID, double distanceMeters) {
        const double halfEdgePixels = focalLengthPixels * tagSizeMeters / distanceMeters / 2;
        TagObservation tag;
        tag.tagID = tagID;
        tag.cornersPixels = {800 - halfEdgePixels, 600 + halfEdgePixels, 800 + halfEdgePixels, 600 + halfEdgePixels,
                             800 + halfEdgePixels, 600 - halfEdgePixels, 800 - halfEdgePixels, 600 - halfEdgePixels};
        return tag;
    };
    EXPECT_NEAR(4.0, estimateTagDistanceMeters(createTag(1, 4), focalLengthPixels, tagSizeMeters), 1e-9);

    LogSegment segment;
    segment.config.cameras[0].intrinsics(0) = focalLengthPixels;
    segment.config.cameras[0].intrinsics(1) = focalLengthPixels;
    for (const int tagID : {1, 2})
        segment.config.tags[tagID].sizeMeters = tagSizeMeters;
    CycleBatch batch;
    TagFrame nearAndFar, onlyFar;
    nearAndFar.tags = {createTag(1, 3), createTag(2, 8), createTag(99, 8)};
    onlyFar.tags = {createTag(2, 9)};
    batch.tagFrames = {nearAndFar, onlyFar};
    segment.batches.push_back(batch);

    EXPECT_EQ(2, removeFarTags(segment, 7));
    ASSERT_EQ(1u, segment.batches[0].tagFrames.size());
    ASSERT_EQ(2u, segment.batches[0].tagFrames[0].tags.size());
    EXPECT_EQ(1, segment.batches[0].tagFrames[0].tags[0].tagID);
    EXPECT_EQ(99, segment.batches[0].tagFrames[0].tags[1].tagID) << "a tag the layout lacks is kept, for the localizer to count";
}
