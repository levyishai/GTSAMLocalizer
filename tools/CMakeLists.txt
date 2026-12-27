# nlohmann/json reads and writes the tools' JSON files. Only the tools use it, never the robot's native library.
FetchContent_Declare(
        nlohmann_json
        URL https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz
        URL_HASH SHA256=42f6e95cad6ec532fd372391373363b62a14af6d771056dbfc86160e6dfff7aa
)
FetchContent_MakeAvailable(nlohmann_json)

add_library(gtsamlocalizer_tools STATIC
        src/AllCalibration.cpp
        src/Benchmark.cpp
        src/Calibration.cpp
        src/CamerasCalibration.cpp
        src/CommandLine.cpp
        src/ConfigOverrides.cpp
        src/Inspect.cpp
        src/LogSegment.cpp
        src/OdometryCalibration.cpp
        src/OdometryNoiseFit.cpp
        src/OdometryNoiseModel.cpp
        src/ResultFiles.cpp
        src/RobotCalibration.cpp
        src/SegmentRun.cpp
        src/SwerveCalibration.cpp
        src/TagPlacement.cpp
        src/TagsCalibration.cpp
        src/Validation.cpp
)
target_include_directories(gtsamlocalizer_tools PUBLIC src)
target_link_libraries(gtsamlocalizer_tools PUBLIC gtsamlocalizer_core nlohmann_json::nlohmann_json)
if(WIN32)
    # The benchmark reads the process's peak memory.
    target_link_libraries(gtsamlocalizer_tools PRIVATE psapi)
endif()

# The calibrator: one executable whose commands calibrate a robot and a field from batch files.
add_executable(gtsamcalibrator src/Main.cpp)
target_link_libraries(gtsamcalibrator PRIVATE gtsamlocalizer_tools)
if(MSVC)
    # Its code page is UTF-8, so paths in any language reach it whole.
    target_sources(gtsamcalibrator PRIVATE src/gtsamcalibrator.manifest)
endif()
# The solves recurse through GTSAM's elimination trees, as deep as a log is long, so a long log needs a far larger stack than the usual
# one. 512 MB is only reserved: it costs nothing until a solve uses it. Elsewhere, Main.cpp runs the command in a thread with that stack.
if(MSVC)
    target_link_options(gtsamcalibrator PRIVATE /STACK:536870912)
elseif(WIN32)
    target_link_options(gtsamcalibrator PRIVATE -Wl,--stack,536870912)
else()
    find_package(Threads REQUIRED)
    target_link_libraries(gtsamcalibrator PRIVATE Threads::Threads)
endif()
