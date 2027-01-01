add_executable(gtsamlocalizer_core_tests
        BatchedReprojectionFactorTest.cpp
        BayesTreeCovarianceTest.cpp
        CameraModelTest.cpp
        CaptureTimeNoiseTest.cpp
        CoprocessorTest.cpp
        CoreMathTest.cpp
        LocalizerTest.cpp
        MapFileTest.cpp
        OrderedFixedLagSmootherTest.cpp
        ReprojectionFactorTest.cpp
        TriangularEliminationTest.cpp
        WireFormatTest.cpp
)
target_link_libraries(gtsamlocalizer_core_tests PRIVATE gtsamlocalizer_core GTest::gtest_main)
if (MSVC)
    # The tests of the frame factor hold more template code than a plain object file may.
    target_compile_options(gtsamlocalizer_core_tests PRIVATE /bigobj)
endif ()
# The golden files of the binary format, which the Java tests check too.
target_compile_definitions(gtsamlocalizer_core_tests PRIVATE GTSAMLOCALIZER_CORE_TEST_DATA_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/data")
# Tests are listed when ctest runs, not at build time, so a cross-compiled test program is never run on the machine that built it.
gtest_discover_tests(gtsamlocalizer_core_tests DISCOVERY_MODE PRE_TEST)
