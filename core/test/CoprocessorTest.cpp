/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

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
    constexpr int64_t INSTANCE_ID = 77;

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

    CycleResult readResult(const std::vector<uint8_t> &message) {
        const std::vector<uint8_t> resultMessage = readResultMessage(message);
        std::string errorMessage;
        return WireFormat::decodeResult(resultMessage.data(), resultMessage.size(), errorMessage).value_or(CycleResult());
    }

    /** Checks that a message reads back as itself, and that no changed copy of its bytes reads back at all. */
    template<typename Message, typename Decode>
    void expectOnlyTheWholeMessageReadsBack(const Message &message, Decode decode, const std::string &name) {
        const std::vector<uint8_t> bytes = protocol::encode(message);
        const std::optional<Message> decoded = decode(bytes);
        ASSERT_TRUE(decoded.has_value()) << name;
        EXPECT_TRUE(message == decoded.value()) << name;

        for (size_t size = 0; size < bytes.size(); size++)
            EXPECT_FALSE(decode(std::vector<uint8_t>(bytes.begin(), bytes.begin() + static_cast<std::ptrdiff_t>(size))).has_value())
                                << name << " cut off at " << size;
        std::vector<uint8_t> longer = bytes;
        longer.push_back(0);
        EXPECT_FALSE(decode(longer).has_value()) << name << " with a byte after it";
        std::vector<uint8_t> otherVersion = bytes;
        otherVersion[2] = protocol::FORMAT_VERSION + 1;
        EXPECT_FALSE(decode(otherVersion).has_value()) << name << " of another format version";
        std::vector<uint8_t> otherKind = bytes;
        otherKind[1] = static_cast<uint8_t>(otherKind[1] % 6 + 1);
        EXPECT_FALSE(decode(otherKind).has_value()) << name << " as another kind of message";
    }

    std::vector<uint8_t> readFile(const std::string &path) {
        std::ifstream file(path, std::ios::binary);
        return std::vector<uint8_t>(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
    }

    /** Checks the message's bytes against its golden file, both ways. Set GTSAMLOCALIZER_WRITE_GOLDEN_FILES to write the file. */
    template<typename Message, typename Decode>
    void expectGoldenFile(const std::string &name, const Message &message, Decode decode) {
        const std::vector<uint8_t> bytes = protocol::encode(message);
        const std::string path = getTestDataPath("coprocessor/" + name + ".bin");
        if (std::getenv("GTSAMLOCALIZER_WRITE_GOLDEN_FILES") != nullptr) {
            std::ofstream file(path, std::ios::binary);
            file.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        }
        const std::vector<uint8_t> golden = readFile(path);
        EXPECT_EQ(bytes, golden) << path;
        const std::optional<Message> decoded = decode(golden);
        ASSERT_TRUE(decoded.has_value()) << path;
        EXPECT_TRUE(message == decoded.value()) << path;
    }
}

TEST(CoprocessorTest, onlyAWholeMessageOfItsKindAndVersionReadsBack) {
    expectOnlyTheWholeMessageReadsBack(protocol::Start{-7, {1, 2, 3}, {}}, protocol::decodeStart, "Start");
    expectOnlyTheWholeMessageReadsBack(protocol::Batch{-7, {4, 5}}, protocol::decodeBatch, "Batch");
    expectOnlyTheWholeMessageReadsBack(protocol::Request{9, 1234567890123LL, protocol::RequestKind::ESTIMATION_REPORT}, protocol::decodeRequest,
                                       "Request");
    expectOnlyTheWholeMessageReadsBack(protocol::Result{9, {6}}, protocol::decodeResult, "Result");
    expectOnlyTheWholeMessageReadsBack(protocol::Response{9, 42, protocol::RequestKind::WARNINGS, {'a', 'b'}}, protocol::decodeResponse,
                                       "Response");
    expectOnlyTheWholeMessageReadsBack(protocol::State{"26.0.0", 5, 9, 3, "an error"}, protocol::decodeState, "State");

    std::vector<uint8_t> unknownRequest = protocol::encode(protocol::Request{9, 1, protocol::RequestKind::EXPORT_MAP});
    unknownRequest.back() = 99;
    EXPECT_FALSE(protocol::decodeRequest(unknownRequest).has_value());
}

/**
 * Each side names the other's version when their formats differ, so the start of a State reads back in any format version, whatever
 * follows it.
 */
TEST(CoprocessorTest, aStateOfAnotherFormatVersionStillNamesItsVersions) {
    std::vector<uint8_t> bytes = protocol::encode(protocol::State{"27.1.0", 5, 9, 3, ""});
    bytes[2] = protocol::FORMAT_VERSION + 1;
    bytes.resize(bytes.size() - 4);
    bytes.insert(bytes.end(), {1, 2, 3});

    EXPECT_FALSE(protocol::decodeState(bytes).has_value());
    const std::optional<protocol::StateVersion> version = protocol::decodeStateVersion(bytes);
    ASSERT_TRUE(version.has_value());
    EXPECT_EQ(protocol::FORMAT_VERSION + 1, version->formatVersion);
    EXPECT_EQ("27.1.0", version->libraryVersion);

    EXPECT_FALSE(protocol::decodeStateVersion(protocol::encode(protocol::Result{9, {6}})).has_value()) << "another kind of message";
    EXPECT_FALSE(protocol::decodeStateVersion({bytes.begin(), bytes.begin() + 5}).has_value()) << "cut off inside the library version";
}

/** The format is fixed by golden files, which the Java side reads and writes too. */
TEST(CoprocessorTest, bytesMatchTheGoldenFiles) {
    expectGoldenFile("start", protocol::Start{0x0102030405060708LL, {1, 2}, {3}}, protocol::decodeStart);
    expectGoldenFile("batch", protocol::Batch{-2, {4, 5, 6}}, protocol::decodeBatch);
    expectGoldenFile("request", protocol::Request{-2, 77, protocol::RequestKind::EXPORT_CALIBRATION_JSON}, protocol::decodeRequest);
    expectGoldenFile("result", protocol::Result{-2, {7}}, protocol::decodeResult);
    expectGoldenFile("response", protocol::Response{-2, 77, protocol::RequestKind::EXPORT_CALIBRATION_JSON, {'{', '}'}},
                     protocol::decodeResponse);
    expectGoldenFile("state", protocol::State{"26.0.0-alpha-3", 0x1112131415161718LL, -2, 12, "why"}, protocol::decodeState);
}

TEST(CoprocessorTest, theProgramGivesTheResultsOfALocalizerCalledDirectly) {
    std::string errorMessage;
    std::unique_ptr<MessageLocalizer> direct = MessageLocalizer::create(WireFormat::encodeConfig(createConfig()), WireFormat::encodeMap(""),
                                                                        errorMessage);
    ASSERT_NE(nullptr, direct) << errorMessage;
    CoprocessorProgram program(INSTANCE_ID);
    CoprocessorProgram::Output output;
    program.receiveStart(createStart(11), output);
    EXPECT_TRUE(output.hasStateChanged);
    EXPECT_EQ(11, protocol::decodeState(program.createNextState())->sessionID);

    for (int64_t cycle = 1; cycle <= 20; cycle++) {
        CoprocessorProgram::Output cycleOutput;
        program.receiveBatch(createBatch(11, cycle), cycleOutput);
        ASSERT_EQ(1u, cycleOutput.results.size()) << cycle;
        EXPECT_EQ(direct->process(WireFormat::encodeBatch(createDrivingBatch(cycle))), readResultMessage(cycleOutput.results.front())) << cycle;
    }
}

TEST(CoprocessorTest, batchesBeforeTheirStartAreSolvedOnceItComes) {
    CoprocessorProgram program(INSTANCE_ID);
    CoprocessorProgram::Output output;
    program.receiveBatch(createBatch(5, 1), output);
    program.receiveBatch(createBatch(5, 2), output);
    program.receiveBatch(createBatch(99, 1), output);
    EXPECT_TRUE(output.results.empty());

    program.receiveStart(createStart(5), output);
    ASSERT_EQ(2u, output.results.size());
    EXPECT_EQ(2, readResult(output.results.back()).cycleID);

    // A Start of the session already running, sent again on a reconnect, changes nothing.
    CoprocessorProgram::Output again;
    program.receiveStart(createStart(5), again);
    EXPECT_FALSE(again.hasStateChanged);
    program.receiveBatch(createBatch(5, 3), again);
    ASSERT_EQ(1u, again.results.size());
    EXPECT_EQ(3, readResult(again.results.front()).cycleID);
    EXPECT_TRUE(readResult(again.results.front()).hasPose) << "the localizer kept its history";
}

/**
 * NetworkTables may send a topic's last value again after a reconnect. Solved twice, the batch's odometry would count as lost motion, and
 * its frames as new ones.
 */
TEST(CoprocessorTest, aBatchDeliveredTwiceIsSolvedOnce) {
    CoprocessorProgram program(INSTANCE_ID);
    CoprocessorProgram::Output output;
    program.receiveStart(createStart(5), output);
    program.receiveBatch(createBatch(5, 1), output);
    program.receiveBatch(createBatch(5, 1), output);
    EXPECT_EQ(1u, output.results.size());

    program.receiveBatch(createBatch(5, 2), output);
    ASSERT_EQ(2u, output.results.size());
    EXPECT_EQ(0, readResult(output.results.back()).inputProblemCounts.odometry);

    CoprocessorProgram::Output nextSession;
    program.receiveStart(createStart(6), nextSession);
    program.receiveBatch(createBatch(6, 2), nextSession);
    EXPECT_EQ(1u, nextSession.results.size()) << "a new session's localizer has not solved it";
}

TEST(CoprocessorTest, requestsAreAnsweredOnlyForTheRunningSession) {
    CoprocessorProgram program(INSTANCE_ID);
    CoprocessorProgram::Output output;
    program.receiveStart(createStart(3), output);
    program.receiveBatch(createBatch(3, 1), output);

    program.receiveRequest(protocol::encode(protocol::Request{4, 1, protocol::RequestKind::EXPORT_MAP}), output);
    EXPECT_TRUE(output.responses.empty());
    program.receiveRequest(protocol::encode(protocol::Request{3, 2, protocol::RequestKind::EXPORT_MAP}), output);
    ASSERT_EQ(1u, output.responses.size());
    const std::optional<protocol::Response> response = protocol::decodeResponse(output.responses.front());
    ASSERT_TRUE(response.has_value());
    EXPECT_EQ(2, response->requestID);
    EXPECT_FALSE(response->payload.empty()) << "the map's text";
}

/** The test request that makes the solver fail is refused by a program as it ships, and honored by one started for tests. */
TEST(CoprocessorTest, aFaultIsInjectedOnlyWhenTheProgramAllowsIt) {
    const std::vector<uint8_t> injection = protocol::encode(protocol::Request{3, 1, protocol::RequestKind::INJECT_FAULT});
    CoprocessorProgram shipped(INSTANCE_ID);
    CoprocessorProgram::Output shippedOutput;
    shipped.receiveStart(createStart(3), shippedOutput);
    shipped.receiveRequest(injection, shippedOutput);
    shipped.receiveBatch(createBatch(3, 1), shippedOutput);
    EXPECT_TRUE(shippedOutput.responses.empty());
    ASSERT_EQ(1u, shippedOutput.results.size());
    EXPECT_FALSE(readResult(shippedOutput.results.front()).isFaulted);

    CoprocessorProgram tested(INSTANCE_ID, true);
    CoprocessorProgram::Output testedOutput;
    tested.receiveStart(createStart(3), testedOutput);
    tested.receiveRequest(injection, testedOutput);
    tested.receiveBatch(createBatch(3, 1), testedOutput);
    EXPECT_EQ(1u, testedOutput.responses.size());
    ASSERT_EQ(1u, testedOutput.results.size());
    EXPECT_TRUE(readResult(testedOutput.results.front()).isFaulted);
}

TEST(CoprocessorTest, aConfigThatCannotBeReadIsReportedInTheStateWithItsReason) {
    const std::vector<uint8_t> unreadableConfig = {1, 2, 3};
    std::string configError;
    ASSERT_FALSE(WireFormat::decodeConfig(unreadableConfig.data(), unreadableConfig.size(), configError).has_value());
    ASSERT_FALSE(configError.empty());
    std::string createError;
    EXPECT_EQ(nullptr, MessageLocalizer::create(unreadableConfig, {}, createError));
    EXPECT_EQ(configError, createError);

    CoprocessorProgram program(INSTANCE_ID);
    CoprocessorProgram::Output output;
    protocol::Start start;
    start.sessionID = 8;
    start.configMessage = unreadableConfig;
    program.receiveStart(protocol::encode(start), output);
    program.receiveBatch(createBatch(8, 1), output);

    EXPECT_TRUE(output.results.empty());
    const std::optional<protocol::State> state = protocol::decodeState(program.createNextState());
    ASSERT_TRUE(state.has_value());
    EXPECT_EQ(8, state->sessionID);
    EXPECT_NE(std::string::npos, state->startError.find(configError)) << state->startError;
}

/**
 * Robot code of another format version cannot be served. The program says so in its state, which robot code of any version can read the
 * start of, and stops answering for the session it ran before.
 */
TEST(CoprocessorTest, aStartOfAnotherFormatVersionEndsTheSessionAndSaysWhy) {
    CoprocessorProgram program(INSTANCE_ID);
    CoprocessorProgram::Output output;
    program.receiveStart(createStart(5), output);
    std::vector<uint8_t> otherVersion = createStart(6);
    otherVersion[2] = protocol::FORMAT_VERSION + 1;

    CoprocessorProgram::Output refused;
    program.receiveStart(otherVersion, refused);
    program.receiveBatch(createBatch(5, 1), refused);

    EXPECT_TRUE(refused.hasStateChanged);
    EXPECT_TRUE(refused.results.empty());
    EXPECT_EQ(0, program.getSessionID());
    const std::optional<protocol::State> state = protocol::decodeState(program.createNextState());
    ASSERT_TRUE(state.has_value());
    EXPECT_NE(std::string::npos, state->startError.find("format version " + std::to_string(protocol::FORMAT_VERSION + 1))) << state->startError;

    // The same Start again, as on a reconnect, is no news; a Start that can be read starts a session and clears the error.
    CoprocessorProgram::Output again;
    program.receiveStart(otherVersion, again);
    EXPECT_FALSE(again.hasStateChanged);
    program.receiveStart(createStart(7), again);
    EXPECT_EQ(7, program.getSessionID());
    EXPECT_TRUE(program.getStartError().empty());
}

TEST(CoprocessorTest, theStateNamesTheProgramsRunAndCountsItsPublications) {
    CoprocessorProgram program(INSTANCE_ID);
    const std::optional<protocol::State> first = protocol::decodeState(program.createNextState());
    const std::optional<protocol::State> second = protocol::decodeState(program.createNextState());

    ASSERT_TRUE(first.has_value() && second.has_value());
    EXPECT_EQ(INSTANCE_ID, first->instanceID);
    EXPECT_EQ(INSTANCE_ID, second->instanceID);
    EXPECT_EQ(0, first->sessionID);
    EXPECT_EQ(1, first->heartbeat);
    EXPECT_EQ(2, second->heartbeat);
}
