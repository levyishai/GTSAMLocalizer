#include "gtsamlocalizer/CoprocessorProtocol.h"

#include <cstring>
#include <limits>

namespace gtsamlocalizer::CoprocessorProtocol {
    namespace {
        constexpr uint8_t MAGIC = 0x47;

        enum class Kind : uint8_t {
            START = 1,
            BATCH = 2,
            REQUEST = 3,
            RESULT = 4,
            RESPONSE = 5,
            STATE = 6
        };

        class Writer {
        public:
            explicit Writer(Kind kind) {
                bytes = {MAGIC, static_cast<uint8_t>(kind), FORMAT_VERSION};
            }

            Writer &integer(int64_t value) {
                for (int i = 0; i < 8; i++)
                    bytes.push_back(static_cast<uint8_t>(static_cast<uint64_t>(value) >> (8 * i)));
                return *this;
            }

            Writer &byte(uint8_t value) {
                bytes.push_back(value);
                return *this;
            }

            Writer &data(const uint8_t *values, size_t size) {
                const uint32_t length = static_cast<uint32_t>(size);
                for (int i = 0; i < 4; i++)
                    bytes.push_back(static_cast<uint8_t>(length >> (8 * i)));
                bytes.insert(bytes.end(), values, values + size);
                return *this;
            }

            Writer &data(const std::vector<uint8_t> &values) {
                return data(values.data(), values.size());
            }

            Writer &text(const std::string &value) {
                return data(reinterpret_cast<const uint8_t *>(value.data()), value.size());
            }

            std::vector<uint8_t> bytes;
        };

        /** Reads fields in order; after a field past the end, it is failed, and every later read gives zeros. */
        class Reader {
        public:
            Reader(const std::vector<uint8_t> &bytes, Kind kind) : bytes(bytes) {
                isOk = bytes.size() >= 3 && bytes[0] == MAGIC && bytes[1] == static_cast<uint8_t>(kind) && bytes[2] == FORMAT_VERSION;
                position = 3;
            }

            int64_t integer() {
                if (!take(8))
                    return 0;
                uint64_t value = 0;
                for (int i = 0; i < 8; i++)
                    value |= static_cast<uint64_t>(bytes[position - 8 + i]) << (8 * i);
                return static_cast<int64_t>(value);
            }

            uint8_t byte() {
                return take(1) ? bytes[position - 1] : 0;
            }

            std::vector<uint8_t> data() {
                if (!take(4))
                    return {};
                uint32_t length = 0;
                for (int i = 0; i < 4; i++)
                    length |= static_cast<uint32_t>(bytes[position - 4 + i]) << (8 * i);
                if (!take(length))
                    return {};
                return std::vector<uint8_t>(bytes.begin() + static_cast<std::ptrdiff_t>(position - length),
                                            bytes.begin() + static_cast<std::ptrdiff_t>(position));
            }

            std::string text() {
                const std::vector<uint8_t> values = data();
                return std::string(values.begin(), values.end());
            }

            /** Whether every field was there and nothing follows them. */
            bool isWhole() const {
                return isOk && position == bytes.size();
            }

        private:
            bool take(size_t count) {
                if (!isOk || bytes.size() - position < count) {
                    isOk = false;
                    return false;
                }
                position += count;
                return true;
            }

            const std::vector<uint8_t> &bytes;
            size_t position = 0;
            bool isOk = false;
        };

        bool isRequestKind(uint8_t value) {
            return value >= static_cast<uint8_t>(RequestKind::EXPORT_MAP) && value <= static_cast<uint8_t>(RequestKind::INJECT_FAULT);
        }

        template<typename Message>
        std::optional<Message> finish(const Reader &reader, Message message) {
            return reader.isWhole() ? std::optional<Message>(std::move(message)) : std::nullopt;
        }
    }

    std::vector<uint8_t> encode(const Start &message) {
        return Writer(Kind::START).integer(message.sessionID).data(message.configMessage).data(message.mapMessage).bytes;
    }

    std::vector<uint8_t> encode(const Batch &message) {
        return Writer(Kind::BATCH).integer(message.sessionID).data(message.batchMessage).bytes;
    }

    std::vector<uint8_t> encode(const Request &message) {
        return Writer(Kind::REQUEST).integer(message.sessionID).integer(message.requestID).byte(static_cast<uint8_t>(message.kind)).bytes;
    }

    std::vector<uint8_t> encode(const Result &message) {
        return Writer(Kind::RESULT).integer(message.sessionID).data(message.resultMessage).bytes;
    }

    std::vector<uint8_t> encode(const Response &message) {
        return Writer(Kind::RESPONSE).integer(message.sessionID).integer(message.requestID).byte(static_cast<uint8_t>(message.kind))
                .data(message.payload).bytes;
    }

    std::vector<uint8_t> encode(const State &message) {
        return Writer(Kind::STATE).integer(message.sessionID).integer(message.heartbeat).text(message.libraryVersion).text(message.startError)
                .bytes;
    }

    std::optional<Start> decodeStart(const std::vector<uint8_t> &bytes) {
        Reader reader(bytes, Kind::START);
        Start message;
        message.sessionID = reader.integer();
        message.configMessage = reader.data();
        message.mapMessage = reader.data();
        return finish(reader, std::move(message));
    }

    std::optional<Batch> decodeBatch(const std::vector<uint8_t> &bytes) {
        Reader reader(bytes, Kind::BATCH);
        Batch message;
        message.sessionID = reader.integer();
        message.batchMessage = reader.data();
        return finish(reader, std::move(message));
    }

    std::optional<Request> decodeRequest(const std::vector<uint8_t> &bytes) {
        Reader reader(bytes, Kind::REQUEST);
        Request message;
        message.sessionID = reader.integer();
        message.requestID = reader.integer();
        const uint8_t kind = reader.byte();
        if (!isRequestKind(kind))
            return std::nullopt;
        message.kind = static_cast<RequestKind>(kind);
        return finish(reader, message);
    }

    std::optional<Result> decodeResult(const std::vector<uint8_t> &bytes) {
        Reader reader(bytes, Kind::RESULT);
        Result message;
        message.sessionID = reader.integer();
        message.resultMessage = reader.data();
        return finish(reader, std::move(message));
    }

    std::optional<Response> decodeResponse(const std::vector<uint8_t> &bytes) {
        Reader reader(bytes, Kind::RESPONSE);
        Response message;
        message.sessionID = reader.integer();
        message.requestID = reader.integer();
        const uint8_t kind = reader.byte();
        if (!isRequestKind(kind))
            return std::nullopt;
        message.kind = static_cast<RequestKind>(kind);
        message.payload = reader.data();
        return finish(reader, std::move(message));
    }

    std::optional<State> decodeState(const std::vector<uint8_t> &bytes) {
        Reader reader(bytes, Kind::STATE);
        State message;
        message.sessionID = reader.integer();
        message.heartbeat = reader.integer();
        message.libraryVersion = reader.text();
        message.startError = reader.text();
        return finish(reader, std::move(message));
    }
}
