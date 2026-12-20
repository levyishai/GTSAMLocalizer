cmake_minimum_required(VERSION 3.24)
project(FRCGtsamLocalizer VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(FRCGTSAMLOCALIZER_BUILD_TESTS "Build the core and simulator tests" ON)
option(FRCGTSAMLOCALIZER_ENABLE_ADDRESS_SANITIZER "Build everything with AddressSanitizer, to find memory errors" OFF)
option(FRCGTSAMLOCALIZER_ENABLE_ASSERTIONS "Keep assertions on in the library's own code and tests in release builds, for test runs" OFF)

if(FRCGTSAMLOCALIZER_ENABLE_ADDRESS_SANITIZER)
    if(MSVC)
        add_compile_options(/fsanitize=address /Zi)
        add_link_options(/INCREMENTAL:NO)
    else()
        add_compile_options(-fsanitize=address -fno-omit-frame-pointer)
        add_link_options(-fsanitize=address)
    endif()
endif()

include(FetchContent)

# GTSAM is built single-threaded and without Boost, so the solver's results only depend on its inputs.
set(GTSAM_WITH_TBB OFF CACHE BOOL "" FORCE)
set(GTSAM_USE_BOOST_FEATURES OFF CACHE BOOL "" FORCE)
set(GTSAM_ENABLE_BOOST_SERIALIZATION OFF CACHE BOOL "" FORCE)
set(GTSAM_WITH_EIGEN_MKL OFF CACHE BOOL "" FORCE)
set(GTSAM_WITH_EIGEN_MKL_OPENMP OFF CACHE BOOL "" FORCE)
set(GTSAM_USE_SYSTEM_EIGEN OFF CACHE BOOL "" FORCE)
set(GTSAM_SUPPORT_NESTED_DISSECTION OFF CACHE BOOL "" FORCE)
set(GTSAM_BUILD_WITH_MARCH_NATIVE OFF CACHE BOOL "" FORCE)
set(GTSAM_BUILD_UNSTABLE OFF CACHE BOOL "" FORCE)
set(GTSAM_BUILD_PYTHON OFF CACHE BOOL "" FORCE)
set(GTSAM_INSTALL_MATLAB_TOOLBOX OFF CACHE BOOL "" FORCE)
set(GTSAM_BUILD_EXAMPLES_ALWAYS OFF CACHE BOOL "" FORCE)
set(GTSAM_BUILD_TIMING_ALWAYS OFF CACHE BOOL "" FORCE)
set(GTSAM_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GTSAM_FORCE_STATIC_LIB ON CACHE BOOL "" FORCE)
set(GTSAM_ALLOW_DEPRECATED_SINCE_V43 OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
        gtsam
        URL https://github.com/borglab/gtsam/archive/refs/tags/4.3.0.tar.gz
        URL_HASH SHA256=4539afcd47d336864deb8399e0a9a5c283a638f605892c942ec46f3541fd4fb0
)
FetchContent_MakeAvailable(gtsam)

add_subdirectory(core)
add_subdirectory(simulator)

if(FRCGTSAMLOCALIZER_BUILD_TESTS)
    enable_testing()

    # GTSAM turns shared libraries on, and a GoogleTest DLL would not be found next to the test programs, so GoogleTest is built static.
    set(BUILD_SHARED_LIBS OFF)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(
            googletest
            URL https://github.com/google/googletest/archive/refs/tags/v1.17.0.tar.gz
            URL_HASH SHA256=65fab701d9829d38cb77c14acdc431d2108bfdbf8979e40eb8ae567edf10b27c
    )
    FetchContent_MakeAvailable(googletest)
    include(GoogleTest)

    add_subdirectory(core/test)
    add_subdirectory(simulator/test)
endif()
