/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "gtsamlocalizer/LocalizerConfig.h"
#include "gtsamlocalizer/LocalizerTypes.h"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace gtsamlocalizer {
    /**
     * The binary format that carries the config, the map, the batches and the results between Java and the core, and in batch files. The
     * Java library has a mirror of it.
     * <p>
     * A message is its type, the format version, and one record. A record is its length followed by its fields, and a struct inside it is a
     * record of its own. So a newer writer can append fields at the end of any record: an older reader skips them, and a newer reader gives a
     * field an older writer did not write its default value. Changing or removing a field needs a new format version, which old readers
     * refuse. A new enum value needs none, but a reader that does not know it refuses the messages that use it.
     * <p>
     * Integers are little-endian, doubles are their IEEE-754 bits (NaN and infinity pass through, because validating inputs is the core's job),
     * booleans are 0 or 1, enums are explicit codes, strings are UTF-8 with their length, and maps are written in key order. A rotation is a
     * quaternion {w, x, y, z} with w made non-negative, read back without normalizing, so the core's own check rejects a rotation that is not
     * one. Decoding never throws: corrupt or hostile bytes of any size give nothing and the reason. A list's count is bounded by the bytes
     * left and its element's smallest size (its version 1 fields, which every writer writes), so what decoding allocates stays within about
     * ten times the input's size.
     */
    class WireFormat {
    public:
        static constexpr uint16_t FORMAT_VERSION = 1;

        enum class MessageType : uint8_t {
            CONFIG = 1,
            /** A saved map's text, as MapFile writes it, or an empty text for no map. */
            MAP = 2,
            BATCH = 3,
            RESULT = 4
        };

        static std::vector<uint8_t> encodeConfig(const LocalizerConfig &config);

        static std::vector<uint8_t> encodeMap(const std::string &mapText);

        static std::vector<uint8_t> encodeBatch(const CycleBatch &batch);

        static std::vector<uint8_t> encodeResult(const CycleResult &result);

        /**
         * @param data         the message
         * @param size         its size in bytes
         * @param errorMessage set to the reason when the bytes are not a config message of this format version
         * @return the config, or nothing
         */
        static std::optional<LocalizerConfig> decodeConfig(const uint8_t *data, size_t size, std::string &errorMessage);

        static std::optional<std::string> decodeMap(const uint8_t *data, size_t size, std::string &errorMessage);

        static std::optional<CycleBatch> decodeBatch(const uint8_t *data, size_t size, std::string &errorMessage);

        /**
         * Decodes a batch for the localizer, which does not use the odometry steps' module readings: they are checked as decodeBatch
         * checks them and left out, so reading a step allocates nothing for them.
         *
         * @param data         the message
         * @param size         its size in bytes
         * @param errorMessage set to the reason when the bytes are not a batch message of this format version
         * @return the batch, with every step's module readings empty, or nothing
         */
        static std::optional<CycleBatch> decodeBatchWithoutModuleReadings(const uint8_t *data, size_t size, std::string &errorMessage);

        static std::optional<CycleResult> decodeResult(const uint8_t *data, size_t size, std::string &errorMessage);

        /**
         * @return the type of the message the bytes start, or nothing if they do not start a message of this format version
         */
        static std::optional<MessageType> readMessageType(const uint8_t *data, size_t size);
    };
}
