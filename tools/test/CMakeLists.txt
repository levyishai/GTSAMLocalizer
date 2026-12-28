# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

add_executable(gtsamlocalizer_tools_tests
        AllCalibrationTest.cpp
        CalibrationTest.cpp
        CalibratorPageTest.cpp
        CamerasCalibrationTest.cpp
        CommandLineTest.cpp
        ConfigOverridesTest.cpp
        HttpServerTest.cpp
        LogSegmentTest.cpp
        OdometryCalibrationTest.cpp
        OdometryNoiseFitTest.cpp
        OdometryNoiseModelTest.cpp
        ResultFilesTest.cpp
        RobotCalibrationTest.cpp
        SegmentRunTest.cpp
        SwerveCalibrationTest.cpp
        TagsCalibrationTest.cpp
)
target_link_libraries(gtsamlocalizer_tools_tests PRIVATE gtsamlocalizer_tools gtsamlocalizer_simulator GTest::gtest_main)
# The tables the tools' tests share with the core's and the Java tests.
target_compile_definitions(gtsamlocalizer_tools_tests PRIVATE GTSAMLOCALIZER_CORE_TEST_DATA_DIRECTORY="${PROJECT_SOURCE_DIR}/core/test/data"
        GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY="${CMAKE_BINARY_DIR}/test-output")
gtest_discover_tests(gtsamlocalizer_tools_tests DISCOVERY_MODE PRE_TEST DISCOVERY_TIMEOUT 60 PROPERTIES TIMEOUT 1800)
# The solves of long logs need a large stack, as the calibrator has (see ../CMakeLists.txt).
if(MSVC)
    target_link_options(gtsamlocalizer_tools_tests PRIVATE /STACK:536870912)
elseif(WIN32)
    target_link_options(gtsamlocalizer_tools_tests PRIVATE -Wl,--stack,536870912)
endif()
