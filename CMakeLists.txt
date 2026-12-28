# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

cmake_minimum_required(VERSION 3.24)
# The version lives in version.txt, which the Java side's build reads too: <year>.<minor>.<patch>, the year being the FRC
# season's, with -alpha-<n>, -beta-<n> or -rc-<n> for a pre-release. CMake's own version takes the numbers only; the library reports all of it.
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/version.txt" GTSAMLOCALIZER_VERSION LIMIT_COUNT 1)
string(STRIP "${GTSAMLOCALIZER_VERSION}" GTSAMLOCALIZER_VERSION)
if(NOT GTSAMLOCALIZER_VERSION MATCHES "^(20[0-9][0-9]\\.[0-9]+\\.[0-9]+)(-(alpha|beta|rc)-[0-9]+)?$")
    message(FATAL_ERROR "version.txt must hold <year>.<minor>.<patch>, or that with -alpha-<n>, -beta-<n> or -rc-<n> (2026.0.2, 2027.0.0-beta-1), "
                        "not ${GTSAMLOCALIZER_VERSION}")
endif()
set(GTSAMLOCALIZER_NUMERIC_VERSION "${CMAKE_MATCH_1}")
# A development build, which CI makes of each commit of the main branch, adds a suffix that names the commit: -dev-<commits since the
# newest release>-g<the commit's short hash> (scripts/build-version.py), so it is never a release's version. CI passes the suffix in the
# environment, to this build and to the Java side's alike; it is read at each configuration and never cached, so a build folder a
# development build left behind builds a release again.
set(GTSAMLOCALIZER_DEV_SUFFIX "$ENV{GTSAMLOCALIZER_DEV_SUFFIX}")
if(NOT GTSAMLOCALIZER_DEV_SUFFIX STREQUAL "")
    if(NOT GTSAMLOCALIZER_DEV_SUFFIX MATCHES "^dev-[0-9]+-g[0-9a-f][0-9a-f][0-9a-f][0-9a-f][0-9a-f][0-9a-f][0-9a-f]+$")
        message(FATAL_ERROR "GTSAMLOCALIZER_DEV_SUFFIX must be dev-<commits>-g<a commit's hash, 7 digits or more> (dev-0012-g1a2b3c4), "
                            "not ${GTSAMLOCALIZER_DEV_SUFFIX}")
    endif()
    string(APPEND GTSAMLOCALIZER_VERSION "-${GTSAMLOCALIZER_DEV_SUFFIX}")
endif()
message(STATUS "GTSAMLocalizer ${GTSAMLOCALIZER_VERSION}")
project(GTSAMLocalizer VERSION ${GTSAMLOCALIZER_NUMERIC_VERSION} LANGUAGES CXX)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/version.txt")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(GTSAMLOCALIZER_BUILD_TESTS "Build the core and simulator tests" ON)
option(GTSAMLOCALIZER_ENABLE_ADDRESS_SANITIZER "Build everything with AddressSanitizer, to find memory errors" OFF)
option(GTSAMLOCALIZER_ENABLE_ASSERTIONS "Keep assertions on in the library's own code and tests in release builds, for test runs" OFF)
# Off by default, so the shipped RoboRIO library is linked as it always was until link-time optimization is timed on the hardware.
option(GTSAMLOCALIZER_ENABLE_LTO "Link-time optimization of the Release configuration (not RelWithDebInfo) with GCC or Clang" OFF)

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
    # The Visual Studio generator compiles a project's files one at a time; /MP compiles them in parallel, one compiler per logical
    # processor in each of the projects that build at once (with cmake --build --parallel <n>, up to n per processor). Ninja already
    # compiles every file in parallel.
    if(CMAKE_GENERATOR MATCHES "Visual Studio")
        add_compile_options(/MP)
    endif()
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
    # Symbols are hidden unless they are marked for export, in GTSAM and the libraries it bundles too, so a call inside the library is
    # direct and can be inlined. The JNI entry points stay exported through JNIEXPORT, which scripts/check-jni-library.sh checks on the
    # RoboRIO library.
    set(CMAKE_C_VISIBILITY_PRESET hidden)
    set(CMAKE_CXX_VISIBILITY_PRESET hidden)
    set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
    # These three keep every IEEE 754 result: NaN, infinity and rounding are unchanged. -ffast-math and -ffinite-math-only are never
    # used, since the input checks rely on NaN and infinity.
    # -fno-math-errno: a square root is the processor's instruction, not a library call that also sets errno.
    # -fno-trapping-math: no code is assumed to handle floating-point traps.
    # -fno-semantic-interposition: a function of the library cannot be replaced when it is loaded, so calls to it can be inlined.
    add_compile_options(-fno-math-errno -fno-trapping-math -fno-semantic-interposition)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
        # Linux ARM64 coprocessors: the instruction set stays the baseline every ARMv8-A processor runs, and only the instruction
        # scheduling is tuned, for the Cortex-A76 class. The coprocessor program is the one Linux ARM64 binary that ships, and it is
        # built this way. Other ARM64 systems, such as Apple silicon, keep their compiler's defaults.
        add_compile_options(-march=armv8-a -mtune=cortex-a76)
    endif()
endif()

if(GTSAMLOCALIZER_ENABLE_LTO)
    if(MSVC)
        message(WARNING "GTSAMLOCALIZER_ENABLE_LTO is for GCC and Clang, so it is not applied with MSVC")
    elseif(GTSAMLOCALIZER_ENABLE_ADDRESS_SANITIZER)
        message(WARNING "GTSAMLOCALIZER_ENABLE_LTO is not applied together with AddressSanitizer")
    else()
        include(CheckIPOSupported)
        check_ipo_supported(RESULT gtsamlocalizer_ipo_supported OUTPUT gtsamlocalizer_ipo_error)
        if(gtsamlocalizer_ipo_supported)
            set(CMAKE_INTERPROCEDURAL_OPTIMIZATION_RELEASE ON)
        else()
            message(WARNING "GTSAMLOCALIZER_ENABLE_LTO is not applied: the toolchain does not support it (${gtsamlocalizer_ipo_error})")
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
include(cmake/PatchGTSAM.cmake)

add_subdirectory(core)
add_subdirectory(simulator)
if(GTSAMLOCALIZER_BUILD_JNI)
    add_subdirectory(jni)
endif()
add_subdirectory(coprocessor)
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
