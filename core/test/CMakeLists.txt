add_executable(frcgtsamlocalizer_core_tests
        CameraModelTest.cpp
        CoreMathTest.cpp
        LocalizerTest.cpp
        MapFileTest.cpp
        ReprojectionFactorTest.cpp
)
target_link_libraries(frcgtsamlocalizer_core_tests PRIVATE frcgtsamlocalizer_core GTest::gtest_main)
# Tests are listed when ctest runs, not at build time, so a cross-compiled test program is never run on the machine that built it.
gtest_discover_tests(frcgtsamlocalizer_core_tests DISCOVERY_MODE PRE_TEST)
