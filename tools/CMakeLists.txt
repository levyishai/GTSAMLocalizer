# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

# nlohmann/json reads and writes the tools' JSON files. Only the tools use it, never the robot's native library.
FetchContent_Declare(
        nlohmann_json
        URL https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz
        URL_HASH SHA256=42f6e95cad6ec532fd372391373363b62a14af6d771056dbfc86160e6dfff7aa
)
FetchContent_MakeAvailable(nlohmann_json)

# The calibrator's page (tools/gui/index.html) is compiled in as bytes, so the executable is the only file a team needs.
set(GTSAMLOCALIZER_CALIBRATOR_PAGE "${CMAKE_CURRENT_SOURCE_DIR}/gui/index.html")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${GTSAMLOCALIZER_CALIBRATOR_PAGE}")
file(READ "${GTSAMLOCALIZER_CALIBRATOR_PAGE}" CALIBRATOR_PAGE_HEX HEX)
string(LENGTH "${CALIBRATOR_PAGE_HEX}" CALIBRATOR_PAGE_HEX_LENGTH)
math(EXPR CALIBRATOR_PAGE_SIZE "${CALIBRATOR_PAGE_HEX_LENGTH} / 2")
string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," CALIBRATOR_PAGE_BYTES "${CALIBRATOR_PAGE_HEX}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/CalibratorPageHtml.cpp"
        "#include <cstddef>\nnamespace gtsamlocalizer::tools {\n"
        "    extern const unsigned char CALIBRATOR_PAGE_HTML[] = {${CALIBRATOR_PAGE_BYTES}};\n"
        "    extern const size_t CALIBRATOR_PAGE_HTML_SIZE = ${CALIBRATOR_PAGE_SIZE};\n}\n")

add_library(gtsamlocalizer_tools STATIC
        src/AllCalibration.cpp
        src/Benchmark.cpp
        src/CalibratorPage.cpp
        "${CMAKE_CURRENT_BINARY_DIR}/CalibratorPageHtml.cpp"
        src/Calibration.cpp
        src/CamerasCalibration.cpp
        src/CommandDescriptions.cpp
        src/CommandLine.cpp
        src/Commands.cpp
        src/ConfigOverrides.cpp
        src/HttpServer.cpp
        src/Inspect.cpp
        src/LargeStack.cpp
        src/LogSegment.cpp
        src/OdometryCalibration.cpp
        src/OdometryNoiseFit.cpp
        src/OdometryNoiseModel.cpp
        src/ResultFiles.cpp
        src/RobotCalibration.cpp
        src/SegmentRun.cpp
        src/SwerveCalibration.cpp
        src/SwerveMotionWindows.cpp
        src/TagPlacement.cpp
        src/TagsCalibration.cpp
        src/Validation.cpp
)
target_include_directories(gtsamlocalizer_tools PUBLIC src)
target_link_libraries(gtsamlocalizer_tools PUBLIC gtsamlocalizer_core nlohmann_json::nlohmann_json)
find_package(Threads REQUIRED)
target_link_libraries(gtsamlocalizer_tools PRIVATE Threads::Threads)
if(WIN32)
    # The benchmark reads the process's peak memory; the page serves over sockets and opens the browser and the file manager.
    target_link_libraries(gtsamlocalizer_tools PRIVATE psapi ws2_32 shell32)
endif()

# The calibrator: one executable whose commands calibrate a robot and a field from batch files. The solves of long logs need a large
# stack, which runOnLargeStack (src/LargeStack.h) gives them on every platform.
add_executable(gtsamcalibrator src/Main.cpp)
target_link_libraries(gtsamcalibrator PRIVATE gtsamlocalizer_tools)
if(MSVC)
    # Its code page is UTF-8, so paths in any language reach it whole.
    target_sources(gtsamcalibrator PRIVATE src/gtsamcalibrator.manifest)
endif()
