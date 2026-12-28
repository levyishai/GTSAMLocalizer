/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/CoprocessorProtocol.h"

#include <limits>
#include <stdexcept>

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

        constexpr size_t HEADER_SIZE = 3;

        bool hasHeader(const std::vector<uint8_t> &bytes, Kind kind) {
            return bytes.size() >= HEADER_SIZE && bytes[0] == MAGIC && bytes[1] == static_cast<uint8_t>(kind);
        }

        class Writer {
        public:
            explicit Writer(Kind kind) {
                bytes = {MAGIC, static_cast<uint8_t>(kind), FORMAT_VERSION};
            }

            Writer &writeInt64(int64_t value) {
                for (int i = 0; i < 8; i++)
                    bytes.push_back(static_cast<uint8_t>(static_cast<uint64_t>(value) >> (8 * i)));
                return *this;
            }

            Writer &writeUint8(uint8_t value) {
                bytes.push_back(value);
                return *this;
            }

            Writer &writeBytes(const uint8_t *values, size_t size) {
                if (size > std::numeric_limits<uint32_t>::max())
                    throw std::length_error("A coprocessor message's field exceeds the 32-bit unsigned limit");
                const uint32_t length = static_cast<uint32_t>(size);
                for (int i = 0; i < 4; i++)
                    bytes.push_back(static_cast<uint8_t>(length >> (8 * i)));
                bytes.insert(bytes.end(), values, values + size);
                return *this;
            }

            Writer &writeBytes(const std::vector<uint8_t> &values) {
                return writeBytes(values.data(), values.size());
            }

            Writer &writeString(const std::string &value) {
                return writeBytes(reinterpret_cast<const uint8_t *>(value.data()), value.size());
            }

            std::vector<uint8_t> bytes;
        };

        /** Reads fields in order; after a field past the end, it is failed, and every later read gives zeros. */
        class Reader {
        public:
            /** Reads a message of this format version. */
            Reader(const std::vector<uint8_t> &bytes, Kind kind) : Reader(bytes, kind, FORMAT_VERSION) {
            }

            /** Reads a message of the given format version, for the fields that keep their layout in every version. */
            Reader(const std::vector<uint8_t> &bytes, Kind kind, uint8_t formatVersion) : bytes(bytes) {
                isOk = hasHeader(bytes, kind) && bytes[2] == formatVersion;
                position = HEADER_SIZE;
            }

            int64_t readInt64() {
                if (!take(8))
                    return 0;
                uint64_t value = 0;
                for (int i = 0; i < 8; i++)
                    value |= static_cast<uint64_t>(bytes[position - 8 + i]) << (8 * i);
                return static_cast<int64_t>(value);
            }

            uint8_t readUint8() {
                return take(1) ? bytes[position - 1] : 0;
            }

            std::vector<uint8_t> readBytes() {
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

            std::string readString() {
                const std::vector<uint8_t> values = readBytes();
                return std::string(values.begin(), values.end());
            }

            /** Whether every field read so far was there. */
            bool hasEveryField() const {
                return isOk;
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

    bool operator==(const Start &first, const Start &second) {
        return first.sessionID == second.sessionID && first.configMessage == second.configMessage && first.mapMessage == second.mapMessage;
    }

    bool operator==(const Batch &first, const Batch &second) {
        return first.sessionID == second.sessionID && first.batchMessage == second.batchMessage;
    }

    bool operator==(const Request &first, const Request &second) {
        return first.sessionID == second.sessionID && first.requestID == second.requestID && first.kind == second.kind;
    }

    bool operator==(const Result &first, const Result &second) {
        return first.sessionID == second.sessionID && first.resultMessage == second.resultMessage;
    }

    bool operator==(const Response &first, const Response &second) {
        return first.sessionID == second.sessionID && first.requestID == second.requestID && first.kind == second.kind &&
               first.payload == second.payload;
    }

    bool operator==(const State &first, const State &second) {
        return first.libraryVersion == second.libraryVersion && first.instanceID == second.instanceID && first.sessionID == second.sessionID &&
               first.heartbeat == second.heartbeat && first.startError == second.startError;
    }

    std::vector<uint8_t> encode(const Start &message) {
        return Writer(Kind::START).writeInt64(message.sessionID).writeBytes(message.configMessage).writeBytes(message.mapMessage).bytes;
    }

    std::vector<uint8_t> encode(const Batch &message) {
        return Writer(Kind::BATCH).writeInt64(message.sessionID).writeBytes(message.batchMessage).bytes;
    }

    std::vector<uint8_t> encode(const Request &message) {
        return Writer(Kind::REQUEST).writeInt64(message.sessionID).writeInt64(message.requestID).writeUint8(static_cast<uint8_t>(message.kind))
                .bytes;
    }

    std::vector<uint8_t> encode(const Result &message) {
        return Writer(Kind::RESULT).writeInt64(message.sessionID).writeBytes(message.resultMessage).bytes;
    }

    std::vector<uint8_t> encode(const Response &message) {
        return Writer(Kind::RESPONSE).writeInt64(message.sessionID).writeInt64(message.requestID).writeUint8(static_cast<uint8_t>(message.kind))
                .writeBytes(message.payload).bytes;
    }

    std::vector<uint8_t> encode(const State &message) {
        // The library version comes first: it is the part decodeStateVersion reads in every format version.
        return Writer(Kind::STATE).writeString(message.libraryVersion).writeInt64(message.instanceID).writeInt64(message.sessionID)
                .writeInt64(message.heartbeat).writeString(message.startError).bytes;
    }

    std::optional<Start> decodeStart(const std::vector<uint8_t> &bytes) {
        Reader reader(bytes, Kind::START);
        Start message;
        message.sessionID = reader.readInt64();
        message.configMessage = reader.readBytes();
        message.mapMessage = reader.readBytes();
        return finish(reader, std::move(message));
    }

    std::optional<Batch> decodeBatch(const std::vector<uint8_t> &bytes) {
        Reader reader(bytes, Kind::BATCH);
        Batch message;
        message.sessionID = reader.readInt64();
        message.batchMessage = reader.readBytes();
        return finish(reader, std::move(message));
    }

    std::optional<Request> decodeRequest(const std::vector<uint8_t> &bytes) {
        Reader reader(bytes, Kind::REQUEST);
        Request message;
        message.sessionID = reader.readInt64();
        message.requestID = reader.readInt64();
        const uint8_t kind = reader.readUint8();
        if (!isRequestKind(kind))
            return std::nullopt;
        message.kind = static_cast<RequestKind>(kind);
        return finish(reader, message);
    }

    std::optional<Result> decodeResult(const std::vector<uint8_t> &bytes) {
        Reader reader(bytes, Kind::RESULT);
        Result message;
        message.sessionID = reader.readInt64();
        message.resultMessage = reader.readBytes();
        return finish(reader, std::move(message));
    }

    std::optional<Response> decodeResponse(const std::vector<uint8_t> &bytes) {
        Reader reader(bytes, Kind::RESPONSE);
        Response message;
        message.sessionID = reader.readInt64();
        message.requestID = reader.readInt64();
        const uint8_t kind = reader.readUint8();
        if (!isRequestKind(kind))
            return std::nullopt;
        message.kind = static_cast<RequestKind>(kind);
        message.payload = reader.readBytes();
        return finish(reader, std::move(message));
    }

    std::optional<State> decodeState(const std::vector<uint8_t> &bytes) {
        Reader reader(bytes, Kind::STATE);
        State message;
        message.libraryVersion = reader.readString();
        message.instanceID = reader.readInt64();
        message.sessionID = reader.readInt64();
        message.heartbeat = reader.readInt64();
        message.startError = reader.readString();
        return finish(reader, std::move(message));
    }

    std::optional<StateVersion> decodeStateVersion(const std::vector<uint8_t> &bytes) {
        if (!hasHeader(bytes, Kind::STATE))
            return std::nullopt;
        Reader reader(bytes, Kind::STATE, bytes[2]);
        StateVersion version;
        version.formatVersion = bytes[2];
        version.libraryVersion = reader.readString();
        return reader.hasEveryField() ? std::optional<StateVersion>(std::move(version)) : std::nullopt;
    }

    std::optional<uint8_t> readStartFormatVersion(const std::vector<uint8_t> &bytes) {
        return hasHeader(bytes, Kind::START) ? std::optional<uint8_t>(bytes[2]) : std::nullopt;
    }
}
