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
     * length and their bytes.
     */
    namespace CoprocessorProtocol {
        constexpr uint8_t FORMAT_VERSION = 1;

        /** The topics, under /GTSAMLocalizer/<name>/. Robot code publishes the first three; the program the last three. */
        constexpr const char *START_TOPIC = "Start";
        constexpr const char *BATCH_TOPIC = "Batches";
        constexpr const char *REQUEST_TOPIC = "Requests";
        constexpr const char *RESULT_TOPIC = "Results";
        constexpr const char *RESPONSE_TOPIC = "Responses";
        constexpr const char *STATE_TOPIC = "State";
        /** The NetworkTables type string of every topic. */
        constexpr const char *TYPE_STRING = "gtsamlocalizer";

        enum class RequestKind : uint8_t {
            EXPORT_MAP = 1,
            EXPORT_LAYOUT_JSON = 2,
            EXPORT_CALIBRATION_JSON = 3,
            ESTIMATION_REPORT = 4,
            WARNINGS = 5,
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
         * What the program is doing, published again a few times a second, so robot code can tell it is alive: the session it runs (0 for
         * none), a count that grows with each publication, its library version, and why the session could not start, if it could not.
         */
        struct State {
            int64_t sessionID = 0;
            int64_t heartbeat = 0;
            std::string libraryVersion;
            std::string startError;
        };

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
    }
}
