#include "gtsamlocalizer/CoprocessorProgram.h"
#include "gtsamlocalizer/CoprocessorProtocol.h"
#include "gtsamlocalizer/MessageLocalizer.h"
#include "gtsamlocalizer/WireFormat.h"

#include <gtest/gtest.h>

#include <cstdlib>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

using namespace gtsamlocalizer;
namespace protocol = gtsamlocalizer::CoprocessorProtocol;

namespace {
    constexpr double LOOP_PERIOD_SECONDS = 0.02;
    constexpr int ODOMETRY_STEPS_PER_LOOP = 5;

    LocalizerConfig createConfig() {
        LocalizerConfig config;
        config.tags[8].fieldToTag = gtsam::Pose3(gtsam::Rot3::Yaw(-3.14159265358979323846 / 2), gtsam::Point3(12.27, 3.43, 1.12));
        CameraConfig camera;
        camera.intrinsics << 910, 910, 640, 400, 0, 0, 0, 0, 0, 0, 0, 0;
        config.cameras[0] = camera;
        return config;
    }

    CycleBatch createDrivingBatch(int64_t cycleID) {
        CycleBatch batch;
        batch.cycleID = cycleID;
        const double stepSeconds = LOOP_PERIOD_SECONDS / ODOMETRY_STEPS_PER_LOOP;
        for (int i = 0; i < ODOMETRY_STEPS_PER_LOOP; i++) {
            OdometryStep step;
            step.startTimeSeconds = (cycleID - 1) * LOOP_PERIOD_SECONDS + i * stepSeconds;
            step.endTimeSeconds = step.startTimeSeconds + stepSeconds;
            step.motion = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(stepSeconds, 0, 0));
            step.standardDeviations = {1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4};
            batch.odometry.push_back(step);
        }
        if (cycleID == 1) {
            PoseReset reset;
            reset.fieldToRobot = gtsam::Pose3(gtsam::Rot3(), gtsam::Point3(2, 3, 0));
            reset.standardDeviations = {0.01, 0.01, 0.01, 0.01, 0.01, 0.01};
            batch.resets.push_back(reset);
        }
        return batch;
    }

    std::vector<uint8_t> createStart(int64_t sessionID) {
        protocol::Start start;
        start.sessionID = sessionID;
        start.configMessage = WireFormat::encodeConfig(createConfig());
        start.mapMessage = WireFormat::encodeMap("");
        return protocol::encode(start);
    }

    std::vector<uint8_t> createBatch(int64_t sessionID, int64_t cycleID) {
        protocol::Batch batch;
        batch.sessionID = sessionID;
        batch.batchMessage = WireFormat::encodeBatch(createDrivingBatch(cycleID));
        return protocol::encode(batch);
    }

    std::vector<uint8_t> readResultMessage(const std::vector<uint8_t> &message) {
        const std::optional<protocol::Result> result = protocol::decodeResult(message);
        return result.has_value() ? result->resultMessage : std::vector<uint8_t>();
    }

    std::string getTestDataPath(const std::string &fileName) {
        const char *overridingDirectory = std::getenv("GTSAMLOCALIZER_CORE_TEST_DATA_DIRECTORY");
        const std::string directory = overridingDirectory != nullptr && *overridingDirectory != '\0' ? overridingDirectory
                                                                                                      : GTSAMLOCALIZER_CORE_TEST_DATA_DIRECTORY;
        return directory + "/" + fileName;
    }
}

TEST(CoprocessorTest, everyMessageReadsBackAndNothingElseDoes) {
    protocol::Start start{-7, {1, 2, 3}, {}};
    protocol::Request request{9, 1234567890123LL, protocol::RequestKind::ESTIMATION_REPORT};
    protocol::Response response{9, 42, protocol::RequestKind::WARNINGS, {'a', 'b'}};
    protocol::State state{9, 3, "26.0.0", "an error"};
    const std::vector<uint8_t> startBytes = protocol::encode(start);

    const std::optional<protocol::Start> decodedStart = protocol::decodeStart(startBytes);
    ASSERT_TRUE(decodedStart.has_value());
    EXPECT_EQ(-7, decodedStart->sessionID);
    EXPECT_EQ(start.configMessage, decodedStart->configMessage);
    EXPECT_TRUE(decodedStart->mapMessage.empty());
    EXPECT_EQ(protocol::RequestKind::ESTIMATION_REPORT, protocol::decodeRequest(protocol::encode(request))->kind);
    EXPECT_EQ(1234567890123LL, protocol::decodeRequest(protocol::encode(request))->requestID);
    EXPECT_EQ(response.payload, protocol::decodeResponse(protocol::encode(response))->payload);
    EXPECT_EQ("an error", protocol::decodeState(protocol::encode(state))->startError);

    // Another kind, a cut-off message, extra bytes and another format version are all refused.
    EXPECT_FALSE(protocol::decodeBatch(startBytes).has_value());
    for (size_t size = 0; size < startBytes.size(); size++)
        EXPECT_FALSE(protocol::decodeStart(std::vector<uint8_t>(startBytes.begin(), startBytes.begin() + static_cast<std::ptrdiff_t>(size))));
    std::vector<uint8_t> longer = startBytes;
    longer.push_back(0);
    EXPECT_FALSE(protocol::decodeStart(longer).has_value());
    std::vector<uint8_t> otherVersion = startBytes;
    otherVersion[2] = protocol::FORMAT_VERSION + 1;
    EXPECT_FALSE(protocol::decodeStart(otherVersion).has_value());
    std::vector<uint8_t> unknownRequest = protocol::encode(request);
    unknownRequest.back() = 99;
    EXPECT_FALSE(protocol::decodeRequest(unknownRequest).has_value());
}

/**
 * The format is fixed by golden files, which the Java side reads too. Set GTSAMLOCALIZER_WRITE_GOLDEN_FILES to write them.
 */
TEST(CoprocessorTest, bytesMatchTheGoldenFiles) {
    const std::vector<std::pair<std::string, std::vector<uint8_t>>> messages = {
            {"start", protocol::encode(protocol::Start{0x0102030405060708LL, {1, 2}, {3}})},
            {"batch", protocol::encode(protocol::Batch{-2, {4, 5, 6}})},
            {"request", protocol::encode(protocol::Request{-2, 77, protocol::RequestKind::EXPORT_CALIBRATION_JSON})},
            {"result", protocol::encode(protocol::Result{-2, {7}})},
            {"response", protocol::encode(protocol::Response{-2, 77, protocol::RequestKind::EXPORT_CALIBRATION_JSON, {'{', '}'}})},
            {"state", protocol::encode(protocol::State{-2, 12, "26.0.0-alpha-3", "why"})}};
    const bool shouldWriteGoldenFiles = std::getenv("GTSAMLOCALIZER_WRITE_GOLDEN_FILES") != nullptr;
    for (const auto &[name, bytes] : messages) {
        const std::string path = getTestDataPath("coprocessor/" + name + ".bin");
        if (shouldWriteGoldenFiles) {
            std::ofstream file(path, std::ios::binary);
            file.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        }
        std::ifstream file(path, std::ios::binary);
        EXPECT_EQ(bytes, std::vector<uint8_t>(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>())) << path;
    }
}

TEST(CoprocessorTest, theProgramGivesTheSameResultsAsTheJniLibrary) {
    std::unique_ptr<MessageLocalizer> direct = MessageLocalizer::create(WireFormat::encodeConfig(createConfig()), WireFormat::encodeMap(""));
    ASSERT_NE(nullptr, direct);
    CoprocessorProgram program;
    CoprocessorProgram::Output output;
    program.receiveStart(createStart(11), output);
    EXPECT_TRUE(output.hasStateChanged);
    EXPECT_EQ(11, protocol::decodeState(program.createState())->sessionID);

    for (int64_t cycle = 1; cycle <= 20; cycle++) {
        CoprocessorProgram::Output cycleOutput;
        program.receiveBatch(createBatch(11, cycle), cycleOutput);
        ASSERT_EQ(1u, cycleOutput.results.size()) << cycle;
        EXPECT_EQ(direct->process(WireFormat::encodeBatch(createDrivingBatch(cycle))), readResultMessage(cycleOutput.results.front())) << cycle;
    }
}

TEST(CoprocessorTest, batchesBeforeTheirStartAreSolvedOnceItComes) {
    CoprocessorProgram program;
    CoprocessorProgram::Output output;
    program.receiveBatch(createBatch(5, 1), output);
    program.receiveBatch(createBatch(5, 2), output);
    program.receiveBatch(createBatch(99, 1), output);
    EXPECT_TRUE(output.results.empty());

    program.receiveStart(createStart(5), output);
    ASSERT_EQ(2u, output.results.size());
    std::string errorMessage;
    const std::vector<uint8_t> second = readResultMessage(output.results.back());
    EXPECT_EQ(2, WireFormat::decodeResult(second.data(), second.size(), errorMessage)->cycleID);

    // A Start of the session already running, sent again on a reconnect, changes nothing.
    CoprocessorProgram::Output again;
    program.receiveStart(createStart(5), again);
    EXPECT_FALSE(again.hasStateChanged);
    program.receiveBatch(createBatch(5, 3), again);
    const std::vector<uint8_t> third = readResultMessage(again.results.front());
    EXPECT_EQ(3, WireFormat::decodeResult(third.data(), third.size(), errorMessage)->cycleID);
    EXPECT_TRUE(WireFormat::decodeResult(third.data(), third.size(), errorMessage)->hasPose) << "the localizer kept its history";
}

TEST(CoprocessorTest, requestsAreAnsweredOnlyForTheRunningSession) {
    CoprocessorProgram program;
    CoprocessorProgram::Output output;
    program.receiveStart(createStart(3), output);
    program.receiveBatch(createBatch(3, 1), output);

    program.receiveRequest(protocol::encode(protocol::Request{4, 1, protocol::RequestKind::EXPORT_MAP}), output);
    EXPECT_TRUE(output.responses.empty());
    program.receiveRequest(protocol::encode(protocol::Request{3, 2, protocol::RequestKind::EXPORT_MAP}), output);
    ASSERT_EQ(1u, output.responses.size());
    const std::optional<protocol::Response> response = protocol::decodeResponse(output.responses.front());
    EXPECT_EQ(2, response->requestID);
    EXPECT_FALSE(response->payload.empty()) << "the map's text";

    // An injected fault makes the next result faulted, as with the JNI library.
    program.receiveRequest(protocol::encode(protocol::Request{3, 3, protocol::RequestKind::INJECT_FAULT}), output);
    CoprocessorProgram::Output faulted;
    program.receiveBatch(createBatch(3, 2), faulted);
    std::string errorMessage;
    const std::vector<uint8_t> result = readResultMessage(faulted.results.front());
    EXPECT_TRUE(WireFormat::decodeResult(result.data(), result.size(), errorMessage)->isFaulted);
}

TEST(CoprocessorTest, aConfigThatCannotBeReadIsReportedInTheState) {
    CoprocessorProgram program;
    CoprocessorProgram::Output output;
    protocol::Start start;
    start.sessionID = 8;
    start.configMessage = {1, 2, 3};
    program.receiveStart(protocol::encode(start), output);
    program.receiveBatch(createBatch(8, 1), output);

    EXPECT_TRUE(output.results.empty());
    const std::optional<protocol::State> state = protocol::decodeState(program.createState());
    EXPECT_EQ(8, state->sessionID);
    EXPECT_FALSE(state->startError.empty());
    EXPECT_EQ(2, protocol::decodeState(program.createState())->heartbeat);
}
