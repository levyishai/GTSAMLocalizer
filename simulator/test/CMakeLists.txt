add_executable(frcgtsamlocalizer_simulator_tests
        BatchFileScenarioTest.cpp
        EstimationScenarioTest.cpp
        ScenarioTest.cpp
        SimulatorTest.cpp
)
target_link_libraries(frcgtsamlocalizer_simulator_tests PRIVATE frcgtsamlocalizer_simulator GTest::gtest_main)
# Where the tests write files for the Java tests, such as a simulator run as a batch file.
target_compile_definitions(frcgtsamlocalizer_simulator_tests PRIVATE FRCGTSAMLOCALIZER_TEST_OUTPUT_DIRECTORY="${CMAKE_BINARY_DIR}/test-output")
gtest_discover_tests(frcgtsamlocalizer_simulator_tests DISCOVERY_MODE PRE_TEST DISCOVERY_TIMEOUT 60 PROPERTIES TIMEOUT 1800)
