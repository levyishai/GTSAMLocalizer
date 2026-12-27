cmake_minimum_required(VERSION 3.24)
# The version lives in version.txt, which the Java side's build reads too: <year>.<minor>.<patch>, the year being the FRC season's (26 for
# 2026), with -alpha-<n>, -beta-<n> or -rc-<n> for a pre-release. CMake's own version takes the numbers only; the library reports all of it.
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/version.txt" GTSAMLOCALIZER_VERSION LIMIT_COUNT 1)
string(STRIP "${GTSAMLOCALIZER_VERSION}" GTSAMLOCALIZER_VERSION)
if(NOT GTSAMLOCALIZER_VERSION MATCHES "^([0-9]+\\.[0-9]+\\.[0-9]+)(-(alpha|beta|rc)-[0-9]+)?$")
    message(FATAL_ERROR "version.txt must hold <year>.<minor>.<patch>, or that with -alpha-<n>, -beta-<n> or -rc-<n> (26.0.2, 27.0.0-beta-1), "
                        "not ${GTSAMLOCALIZER_VERSION}")
endif()
project(GTSAMLocalizer VERSION ${CMAKE_MATCH_1} LANGUAGES CXX)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/version.txt")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(GTSAMLOCALIZER_BUILD_TESTS "Build the core and simulator tests" ON)
option(GTSAMLOCALIZER_ENABLE_ADDRESS_SANITIZER "Build everything with AddressSanitizer, to find memory errors" OFF)
option(GTSAMLOCALIZER_ENABLE_ASSERTIONS "Keep assertions on in the library's own code and tests in release builds, for test runs" OFF)

if(GTSAMLOCALIZER_ENABLE_ADDRESS_SANITIZER)
    if(MSVC)
        add_compile_options(/fsanitize=address /Zi)
        add_link_options(/INCREMENTAL:NO)
    else()
        add_compile_options(-fsanitize=address -fno-omit-frame-pointer)
        add_link_options(-fsanitize=address)
    endif()
endif()

option(GTSAMLOCALIZER_BUILD_JNI "Build the JNI library, when a JDK's jni.h is found" ON)
option(GTSAMLOCALIZER_REQUIRE_JNI "Fail the configure when the JNI library cannot be built, as CI does, so no stale library is tested" OFF)

if(GTSAMLOCALIZER_ENABLE_ADDRESS_SANITIZER OR GTSAMLOCALIZER_ENABLE_ASSERTIONS)
    # In the checked builds, every Eigen matrix and vector that is not given a value starts as NaN, in GTSAM too, so code that reads one
    # before setting it gets NaN, which the tests see, instead of whatever was in memory, which can look right on one platform and not on
    # another. gtsam::Point3() is such a vector, not a zero.
    add_compile_definitions(EIGEN_INITIALIZE_MATRICES_BY_NAN)
endif()

if(MSVC)
    # RelWithDebInfo is the configuration that ships, with its PDB: it gets the full inlining of Release, which Eigen needs to be fast.
    string(REPLACE "/Ob1" "/Ob2" CMAKE_CXX_FLAGS_RELWITHDEBINFO "${CMAKE_CXX_FLAGS_RELWITHDEBINFO}")
    # The shipped DLL is linked once, not incrementally, without the code it never calls, and with identical functions folded.
    string(REPLACE "/INCREMENTAL" "/INCREMENTAL:NO /OPT:REF /OPT:ICF" CMAKE_SHARED_LINKER_FLAGS_RELWITHDEBINFO "${CMAKE_SHARED_LINKER_FLAGS_RELWITHDEBINFO}")
    # MSVC 14.40 and later made std::mutex's constructor constexpr, which crashes when the process has an older msvcp140.dll loaded, as a
    # JVM that bundles one does. The old constructor works with every runtime. GTSAM uses std::mutex too, so this applies to everything.
    add_compile_definitions(_DISABLE_CONSTEXPR_MUTEX_CONSTRUCTOR)
else()
    # Every function in its own section, so the JNI library's link drops the parts of GTSAM it never calls.
    add_compile_options(-ffunction-sections -fdata-sections)
    # Hide internal symbols across GTSAM, Eigen, CCOLAMD, and core so intra-library calls avoid GOT/PLT indirections and enable IPA.
    # The JNI entry points remain exported via JNIEXPORT (__attribute__((visibility("default")))).
    set(CMAKE_C_VISIBILITY_PRESET hidden)
    set(CMAKE_CXX_VISIBILITY_PRESET hidden)
    set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
    # Strict IEEE-754-safe performance flags (never -ffast-math or -ffinite-math-only: NaN/Inf checks are safety-critical):
    # - -fno-math-errno: emits single-instruction hardware fsqrt instead of errno-guarded bl sqrt (NaN/Inf/rounding unchanged).
    # - -fno-trapping-math: assumes no SIGFPE FP trap handlers (NaN/Inf/rounding unchanged).
    # - -fno-semantic-interposition: enables IPA/inlining across non-inline calls in -fPIC code.
    add_compile_options(-fno-math-errno -fno-trapping-math -fno-semantic-interposition)
    # On Linux only: a universal macOS build gives its Intel half the same flags, and an Apple silicon Mac is no Cortex-A76.
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
        # The instruction set stays the baseline every ARMv8-A processor runs; only the instruction scheduling is tuned, for the
        # Cortex-A76 class of coprocessors. No shipped library is built this way yet: CI's ARM64 build has no JNI library, so today
        # this changes only the ARM64 test programs.
        add_compile_options(-march=armv8-a -mtune=cortex-a76)
    endif()
    # Off by default, so the shipped RoboRIO library is linked as it always was until link-time optimization is timed on the hardware.
    option(GTSAMLOCALIZER_ENABLE_LTO "Enable link-time optimization in Release builds on GCC/Clang" OFF)
    if(GTSAMLOCALIZER_ENABLE_LTO AND NOT GTSAMLOCALIZER_ENABLE_ADDRESS_SANITIZER)
        include(CheckIPOSupported)
        check_ipo_supported(RESULT gtsamlocalizer_ipo_supported OUTPUT gtsamlocalizer_ipo_error)
        if(gtsamlocalizer_ipo_supported)
            set(CMAKE_INTERPROCEDURAL_OPTIMIZATION_RELEASE ON)
        else()
            message(STATUS "LTO not supported by toolchain (${gtsamlocalizer_ipo_error}); continuing without LTO")
        endif()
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
if(GTSAMLOCALIZER_BUILD_JNI)
    add_subdirectory(jni)
endif()
# The calibration tools run on a laptop, so they are not built for the robot or a coprocessor.
if(NOT CMAKE_CROSSCOMPILING)
    set(GTSAMLOCALIZER_BUILD_TOOLS_DEFAULT ON)
else()
    set(GTSAMLOCALIZER_BUILD_TOOLS_DEFAULT OFF)
endif()
option(GTSAMLOCALIZER_BUILD_TOOLS "Build the offline calibration tools" ${GTSAMLOCALIZER_BUILD_TOOLS_DEFAULT})
if(GTSAMLOCALIZER_BUILD_TOOLS)
    add_subdirectory(tools)
endif()

if(GTSAMLOCALIZER_BUILD_TESTS)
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
    if(GTSAMLOCALIZER_BUILD_TOOLS)
        add_subdirectory(tools/test)
        add_subdirectory(tools/docs)
    endif()
endif()
