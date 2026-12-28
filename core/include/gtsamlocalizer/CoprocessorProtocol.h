/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer {
    /**
     * The messages between robot code (GTSAMCoprocessorRunner, in Java) and the coprocessor program, each the value of one NetworkTables
     * topic under /GTSAMLocalizer/<name>/. They wrap the same WireFormat messages the JNI library takes and gives, with the session they
     * belong to: robot code starts a session with Start, and the program answers a session's batches and requests only once it has started
     * it, so a result never mixes two localizers.
     * <p>
     * Each message is a magic byte, its kind, the format version, then its fields: integers little-endian, byte strings and texts as a 32-bit
     * length and their bytes. A message of another format version is refused whole, except for the start of a State, which keeps its layout
     * in every version (see decodeStateVersion), so each side can name the other's version when they differ.
     */
    namespace CoprocessorProtocol {
        constexpr uint8_t FORMAT_VERSION = 1;

        /** Every topic is under this prefix and the localizer's name: /GTSAMLocalizer/<name>/<topic>. */
        constexpr const char *TOPIC_PREFIX = "/GTSAMLocalizer/";
        /** The topics. Robot code publishes the first three; the program the last three. */
        constexpr const char *START_TOPIC = "Start";
        constexpr const char *BATCH_TOPIC = "Batches";
        constexpr const char *REQUEST_TOPIC = "Requests";
        constexpr const char *RESULT_TOPIC = "Results";
        constexpr const char *RESPONSE_TOPIC = "Responses";
        constexpr const char *STATE_TOPIC = "State";
        /** The NetworkTables type string of every topic. */
        constexpr const char *TYPE_STRING = "gtsamlocalizer";
        /** How many values a subscriber of batches, requests, results or responses keeps between two reads. */
        constexpr unsigned int POLL_STORAGE = 1024;
        /**
         * How long NetworkTables may hold a batch, request, result or response before it sends it, in seconds. Its default, 0.1, would add
         * that much to every result's age.
         */
        constexpr double SEND_PERIOD_SECONDS = 0.005;

        enum class RequestKind : uint8_t {
            EXPORT_MAP = 1,
            EXPORT_LAYOUT_JSON = 2,
            EXPORT_CALIBRATION_JSON = 3,
            ESTIMATION_REPORT = 4,
            WARNINGS = 5,
            /** For tests: the next batch fails inside the solver. The program refuses it unless it was started to allow it. */
            INJECT_FAULT = 6
        };

        /** A new localizer: its session and the config and map messages to create it from. */
        struct Start {
            int64_t sessionID = 0;
            std::vector<uint8_t> configMessage;
            std::vector<uint8_t> mapMessage;
        };

        struct Batch {
            int64_t sessionID = 0;
            std::vector<uint8_t> batchMessage;
        };

        struct Request {
            int64_t sessionID = 0;
            int64_t requestID = 0;
            RequestKind kind = RequestKind::EXPORT_MAP;
        };

        struct Result {
            int64_t sessionID = 0;
            std::vector<uint8_t> resultMessage;
        };

        /** A request's answer: the JNI library's answer to the same call, as bytes. */
        struct Response {
            int64_t sessionID = 0;
            int64_t requestID = 0;
            RequestKind kind = RequestKind::EXPORT_MAP;
            std::vector<uint8_t> payload;
        };

        /**
         * What the program is doing, published again a few times a second: its library version, which run of the program this is (a
         * random number it picks when it starts, never 0, so robot code can tell a restart), the session it runs (0 for none), a count
         * that grows with each publication, and why the newest Start could not start a session, if it could not.
         */
        struct State {
            std::string libraryVersion;
            int64_t instanceID = 0;
            int64_t sessionID = 0;
            int64_t heartbeat = 0;
            std::string startError;
        };

        /** The start of a State of any format version: the version it was written in, and the library that wrote it. */
        struct StateVersion {
            uint8_t formatVersion = 0;
            std::string libraryVersion;
        };

        bool operator==(const Start &first, const Start &second);
        bool operator==(const Batch &first, const Batch &second);
        bool operator==(const Request &first, const Request &second);
        bool operator==(const Result &first, const Result &second);
        bool operator==(const Response &first, const Response &second);
        bool operator==(const State &first, const State &second);

        /** Each encodes its kind of message. A byte string or text of 4 GiB or more throws std::length_error. */
        std::vector<uint8_t> encode(const Start &message);
        std::vector<uint8_t> encode(const Batch &message);
        std::vector<uint8_t> encode(const Request &message);
        std::vector<uint8_t> encode(const Result &message);
        std::vector<uint8_t> encode(const Response &message);
        std::vector<uint8_t> encode(const State &message);

        /** Each decodes its kind of message, or gives nothing for bytes that are not one, whole, of this format version. */
        std::optional<Start> decodeStart(const std::vector<uint8_t> &bytes);
        std::optional<Batch> decodeBatch(const std::vector<uint8_t> &bytes);
        std::optional<Request> decodeRequest(const std::vector<uint8_t> &bytes);
        std::optional<Result> decodeResult(const std::vector<uint8_t> &bytes);
        std::optional<Response> decodeResponse(const std::vector<uint8_t> &bytes);
        std::optional<State> decodeState(const std::vector<uint8_t> &bytes);

        /** @return the format version and library version of a State of any format version, or nothing for bytes that are not a State */
        std::optional<StateVersion> decodeStateVersion(const std::vector<uint8_t> &bytes);

        /** @return the format version a Start was written in, whatever the version, or nothing for bytes that are not a Start */
        std::optional<uint8_t> readStartFormatVersion(const std::vector<uint8_t> &bytes);
    }
}
