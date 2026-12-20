add_executable(frcgtsamlocalizer_core_tests
        CameraModelTest.cpp
        CoreMathTest.cpp
        LocalizerTest.cpp
        MapFileTest.cpp
        ReprojectionFactorTest.cpp
        WireFormatTest.cpp
)
target_link_libraries(frcgtsamlocalizer_core_tests PRIVATE frcgtsamlocalizer_core GTest::gtest_main)
# The golden files of the binary format, which the Java tests check too.
target_compile_definitions(frcgtsamlocalizer_core_tests PRIVATE FRCGTSAMLOCALIZER_CORE_TEST_DATA_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/data")
# Tests are listed when ctest runs, not at build time, so a cross-compiled test program is never run on the machine that built it.
gtest_discover_tests(frcgtsamlocalizer_core_tests DISCOVERY_MODE PRE_TEST)
