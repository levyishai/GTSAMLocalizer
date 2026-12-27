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
        SwerveOdometryStepBuilderTest.cpp
        WireFormatTest.cpp
)
target_link_libraries(gtsamlocalizer_core_tests PRIVATE gtsamlocalizer_core GTest::gtest_main)
# The golden files of the binary format, which the Java tests check too.
target_compile_definitions(gtsamlocalizer_core_tests PRIVATE GTSAMLOCALIZER_CORE_TEST_DATA_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/data")
# Tests are listed when ctest runs, not at build time, so a cross-compiled test program is never run on the machine that built it.
gtest_discover_tests(gtsamlocalizer_core_tests DISCOVERY_MODE PRE_TEST)

# A developer's check of the swerve step builder against the Java library's steps from real match logs, to the last bit, and its timing.
# It needs the logs' samples, so ctest does not run it, and nothing installs it.
add_executable(gtsamlocalizer_swerve_odometry_parity SwerveOdometryStepParity.cpp)
target_link_libraries(gtsamlocalizer_swerve_odometry_parity PRIVATE gtsamlocalizer_core)
