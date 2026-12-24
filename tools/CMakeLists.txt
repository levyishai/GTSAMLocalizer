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
        src/OdometryNoiseModel.cpp
        src/ResultFiles.cpp
        src/RobotCalibration.cpp
        src/SegmentRun.cpp
        src/TagPlacement.cpp
        src/TagsCalibration.cpp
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
