# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

# The JNI library: the core, a static GTSAM and the JNI glue in one shared library per platform, which the vendordep ships.
# jni.h is the same for every platform, so any JDK's copy works. A Windows build uses the JDK's own platform header, and a Linux build
# uses the one in include-linux, so the RoboRIO library can be cross-compiled with a Windows JDK. libjvm is never linked: the JVM that
# loads the library provides the JNI functions.
# The JDK is looked up at every configure, not kept in the cache, so a cached build folder never holds a JDK path that no longer exists.
set(GTSAMLOCALIZER_JNI_JAVA_HOME "" CACHE PATH "A JDK whose jni.h the JNI library is built with, instead of JAVA_HOME or WPILib's")
set(javaHome "${GTSAMLOCALIZER_JNI_JAVA_HOME}")
if(NOT EXISTS "${javaHome}/include/jni.h")
    set(javaHome "$ENV{JAVA_HOME}")
endif()
if(NOT EXISTS "${javaHome}/include/jni.h")
    set(javaHome "C:/Users/Public/wpilib/2026/jdk")
endif()
if(NOT EXISTS "${javaHome}/include/jni.h")
    if(GTSAMLOCALIZER_REQUIRE_JNI)
        message(FATAL_ERROR "No JDK found (set JAVA_HOME or GTSAMLOCALIZER_JNI_JAVA_HOME), and the JNI library is required")
    endif()
    message(STATUS "No JDK found (set JAVA_HOME or GTSAMLOCALIZER_JNI_JAVA_HOME), so the JNI library is not built")
    return()
endif()
message(STATUS "The JNI library is built with the JNI headers of ${javaHome}")

add_library(gtsamlocalizerjni SHARED src/GTSAMLocalizerJNI.cpp)
target_link_libraries(gtsamlocalizerjni PRIVATE gtsamlocalizer_core)
# The JDK's include folder is added directly: the RoboRIO toolchain file restricts header searches to its sysroot.
target_include_directories(gtsamlocalizerjni PRIVATE "${javaHome}/include")
if(WIN32)
    target_include_directories(gtsamlocalizerjni PRIVATE "${javaHome}/include/win32")
elseif(APPLE)
    target_include_directories(gtsamlocalizerjni PRIVATE "${javaHome}/include/darwin")
    # As on Linux, only the JNI functions are exported, the parts of GTSAM the library never calls are dropped, and the local symbols
    # are stripped.
    target_link_options(gtsamlocalizerjni PRIVATE
            "-Wl,-exported_symbols_list,${CMAKE_CURRENT_SOURCE_DIR}/exports-macos.txt"
            -Wl,-dead_strip
            -Wl,-x)
else()
    target_include_directories(gtsamlocalizerjni PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include-linux")
    # Only the JNI functions are exported, so the library's GTSAM and Eigen never clash with the copies inside WPILib's own libraries.
    # A missing symbol fails the link instead of the load on the robot, and the shipped library has no symbol table.
    set_target_properties(gtsamlocalizerjni PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
    target_link_options(gtsamlocalizerjni PRIVATE
            "-Wl,--version-script=${CMAKE_CURRENT_SOURCE_DIR}/exports.map"
            -Wl,--exclude-libs,ALL
            -Wl,--no-undefined
            -Wl,--gc-sections
            -s)
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "^arm")
        # 64-bit atomics on 32-bit ARM come from libatomic, as in WPILib's own RoboRIO builds.
        target_link_libraries(gtsamlocalizerjni PRIVATE atomic)
    endif()
endif()
