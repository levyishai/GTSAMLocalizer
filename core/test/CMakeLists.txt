add_executable(frcgtsamlocalizer_core_tests
        CameraModelTest.cpp
        CoreMathTest.cpp
        LocalizerTest.cpp
        MapFileTest.cpp
        ReprojectionFactorTest.cpp
)
target_link_libraries(frcgtsamlocalizer_core_tests PRIVATE frcgtsamlocalizer_core GTest::gtest_main)
gtest_discover_tests(frcgtsamlocalizer_core_tests)
