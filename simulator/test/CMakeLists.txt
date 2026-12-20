add_executable(frcgtsamlocalizer_simulator_tests
        EstimationScenarioTest.cpp
        ScenarioTest.cpp
        SimulatorTest.cpp
)
target_link_libraries(frcgtsamlocalizer_simulator_tests PRIVATE frcgtsamlocalizer_simulator GTest::gtest_main)
gtest_discover_tests(frcgtsamlocalizer_simulator_tests DISCOVERY_MODE PRE_TEST DISCOVERY_TIMEOUT 60 PROPERTIES TIMEOUT 1800)
