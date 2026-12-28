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
     * A batch file: everything a localizer received, so the run can be processed again offline, without robot code. The Java library writes
     * it when asked to, typically while replaying a log. The core never touches files, so this only converts bytes.
     * <p>
     * The file is a header (a magic word, the file format version and the library version), then entries until its end. Each entry is one
     * WireFormat message with its length: a CONFIG and a MAP for each localizer created, then its BATCH messages in order. A file can hold
     * more than one localizer, for example after a restart. Entries are appended one at a time, so a file whose writer stopped in the middle
     * of an entry still gives every whole entry before it.
     */
    class BatchFile {
    public:
        static constexpr uint16_t FORMAT_VERSION = 1;

        struct Contents {
            std::string libraryVersion;
            std::vector<std::vector<uint8_t>> messages;
            /** Whether the file ends in the middle of an entry, which was dropped. */
            bool isCutOff = false;
        };

        static std::vector<uint8_t> encodeHeader(const std::string &libraryVersion);

        static std::vector<uint8_t> encodeEntry(const std::vector<uint8_t> &message);

        /**
         * Reads a batch file. It never throws.
         *
         * @param errorMessage set to the reason when the bytes are not a batch file of this format version
         * @return the file's contents, or nothing
         */
        static std::optional<Contents> decode(const uint8_t *data, size_t size, std::string &errorMessage);
    };
}
