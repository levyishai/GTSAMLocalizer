# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

add_executable(gtsamlocalizer_simulator_tests
        BatchFileScenarioTest.cpp
        EstimationScenarioTest.cpp
        ScenarioTest.cpp
        SimulatorTest.cpp
        SmootherComparisonTest.cpp
)
target_link_libraries(gtsamlocalizer_simulator_tests PRIVATE gtsamlocalizer_simulator GTest::gtest_main)
# Where the tests write files for the Java tests, such as a simulator run as a batch file.
target_compile_definitions(gtsamlocalizer_simulator_tests PRIVATE GTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY="${CMAKE_BINARY_DIR}/test-output")
gtest_discover_tests(gtsamlocalizer_simulator_tests DISCOVERY_MODE PRE_TEST DISCOVERY_TIMEOUT 60 PROPERTIES TIMEOUT 1800)
