/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/BatchFile.h"

#include <algorithm>
#include <exception>

namespace gtsamlocalizer {
    namespace {
        constexpr char MAGIC[] = {'G', 'T', 'L', 'B', 'A', 'T', 'C', 'H'};
        constexpr size_t MAGIC_SIZE = sizeof(MAGIC);
        constexpr size_t LENGTH_SIZE = 4;

        void appendLittleEndian(std::vector<uint8_t> &bytes, uint64_t value, size_t size) {
            for (size_t i = 0; i < size; i++)
                bytes.push_back(static_cast<uint8_t>(value >> (8 * i)));
        }

        uint64_t readLittleEndian(const uint8_t *data, size_t size) {
            uint64_t value = 0;
            for (size_t i = 0; i < size; i++)
                value |= static_cast<uint64_t>(data[i]) << (8 * i);
            return value;
        }
    }

    std::vector<uint8_t> BatchFile::encodeHeader(const std::string &libraryVersion) {
        std::vector<uint8_t> bytes(MAGIC, MAGIC + MAGIC_SIZE);
        appendLittleEndian(bytes, FORMAT_VERSION, 2);
        appendLittleEndian(bytes, libraryVersion.size(), LENGTH_SIZE);
        bytes.insert(bytes.end(), libraryVersion.begin(), libraryVersion.end());
        return bytes;
    }

    std::vector<uint8_t> BatchFile::encodeEntry(const std::vector<uint8_t> &message) {
        std::vector<uint8_t> bytes;
        bytes.reserve(LENGTH_SIZE + message.size());
        appendLittleEndian(bytes, message.size(), LENGTH_SIZE);
        bytes.insert(bytes.end(), message.begin(), message.end());
        return bytes;
    }

    std::optional<BatchFile::Contents> BatchFile::decode(const uint8_t *data, size_t size, std::string &errorMessage) {
        try {
            const size_t fixedHeaderSize = MAGIC_SIZE + 2 + LENGTH_SIZE;
            if (data == nullptr || size < fixedHeaderSize || !std::equal(MAGIC, MAGIC + MAGIC_SIZE, data)) {
                errorMessage = "This is not a batch file";
                return std::nullopt;
            }
            const auto version = static_cast<uint16_t>(readLittleEndian(data + MAGIC_SIZE, 2));
            if (version != FORMAT_VERSION) {
                errorMessage = "The batch file has format version " + std::to_string(version) + ", not " + std::to_string(FORMAT_VERSION);
                return std::nullopt;
            }
            const uint64_t versionLength = readLittleEndian(data + MAGIC_SIZE + 2, LENGTH_SIZE);
            if (versionLength > size - fixedHeaderSize) {
                errorMessage = "The batch file's header is cut off";
                return std::nullopt;
            }

            Contents contents;
            contents.libraryVersion.assign(reinterpret_cast<const char *>(data + fixedHeaderSize), versionLength);
            size_t position = fixedHeaderSize + versionLength;
            while (position < size) {
                if (size - position < LENGTH_SIZE) {
                    contents.isCutOff = true;
                    break;
                }
                const uint64_t messageSize = readLittleEndian(data + position, LENGTH_SIZE);
                position += LENGTH_SIZE;
                if (messageSize > size - position) {
                    contents.isCutOff = true;
                    break;
                }
                contents.messages.emplace_back(data + position, data + position + messageSize);
                position += messageSize;
            }
            return contents;
        } catch (const std::exception &exception) {
            errorMessage = std::string("The batch file could not be read: ") + exception.what();
        } catch (...) {
            errorMessage = "The batch file could not be read";
        }
        return std::nullopt;
    }
}
