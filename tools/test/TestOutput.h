/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#pragma once

#include "LogSegment.h"

#include "gtsamlocalizer/BatchFile.h"
#include "gtsamlocalizer/WireFormat.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace gtsamlocalizer::tools::test {
    /**
     * @return the path of a file of the running test case, in a folder of its own: test-output/<suite>.<test>/<fileName>. ctest runs test
     * cases at once, each in its own process, so two of them never write the same file.
     */
    inline std::string getTestCaseOutputPath(const std::string &fileName) {
        const ::testing::TestInfo *testCase = ::testing::UnitTest::GetInstance()->current_test_info();
        const std::filesystem::path folder = std::filesystem::path(GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY) /
                                             (std::string(testCase->test_suite_name()) + "." + testCase->name());
        std::filesystem::create_directories(folder);
        return (folder / fileName).string();
    }

    /**
     * Writes a segment as a batch file of the running test case, as the robot code's batch writer would, so the executable can be run on
     * it.
     *
     * @return the file's path
     */
    inline std::string writeBatchFile(const LogSegment &segment, const std::string &fileName) {
        const std::string path = getTestCaseOutputPath(fileName);
        std::vector<uint8_t> bytes = BatchFile::encodeHeader("test");
        const auto append = [&](const std::vector<uint8_t> &message) {
            const std::vector<uint8_t> entry = BatchFile::encodeEntry(message);
            bytes.insert(bytes.end(), entry.begin(), entry.end());
        };
        append(WireFormat::encodeConfig(segment.config));
        append(WireFormat::encodeMap(segment.mapText));
        for (const CycleBatch &batch : segment.batches)
            append(WireFormat::encodeBatch(batch));
        std::ofstream file(path, std::ios::binary);
        file.write(reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        return path;
    }
}
