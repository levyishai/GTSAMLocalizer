# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

# The coprocessor program: the core and WPILib's NetworkTables (ntcore, with wpinet and wpiutil, as shared libraries). It is built only when
# GTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY names a folder with those libraries' headers in include/ and the libraries in lib/, as
# scripts/fetch-wpilib-native.py makes it; nothing else in the library needs them, and the vendordep never ships them.
set(GTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY "" CACHE PATH "WPILib's ntcore, wpinet and wpiutil for this platform (scripts/fetch-wpilib-native.py)")
if(NOT GTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY)
    return()
endif()
set(wpilibDirectory "${GTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY}")
set(wpilibLibraries ntcore wpinet wpiutil)
# What the program links, what it loads at run time, and where it looks for that: next to itself, as the release ships them.
if(WIN32)
    set(linkedLibraryPattern "<name>.lib")
    set(loadedLibraryPattern "<name>.dll")
elseif(APPLE)
    set(linkedLibraryPattern "lib<name>.dylib")
    set(loadedLibraryPattern "lib<name>.dylib")
    set(programFolderRunPath "@loader_path")
else()
    set(linkedLibraryPattern "lib<name>.so")
    set(loadedLibraryPattern "lib<name>.so")
    set(programFolderRunPath "$ORIGIN")
endif()

add_executable(gtsamlocalizer-coprocessor src/Main.cpp)
# WPILib's C++ headers need C++20; the rest of the library stays on C++17.
set_target_properties(gtsamlocalizer-coprocessor PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
target_include_directories(gtsamlocalizer-coprocessor PRIVATE "${wpilibDirectory}/include")
target_link_libraries(gtsamlocalizer-coprocessor PRIVATE gtsamlocalizer_core)
foreach(library IN LISTS wpilibLibraries)
    string(REPLACE "<name>" "${library}" linkedLibrary "${linkedLibraryPattern}")
    string(REPLACE "<name>" "${library}" loadedLibrary "${loadedLibraryPattern}")
    target_link_libraries(gtsamlocalizer-coprocessor PRIVATE "${wpilibDirectory}/lib/${linkedLibrary}")
    add_custom_command(TARGET gtsamlocalizer-coprocessor POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different "${wpilibDirectory}/lib/${loadedLibrary}" "$<TARGET_FILE_DIR:gtsamlocalizer-coprocessor>")
endforeach()
if(MSVC)
    target_compile_options(gtsamlocalizer-coprocessor PRIVATE /Zc:__cplusplus /permissive- /utf-8)
else()
    set_target_properties(gtsamlocalizer-coprocessor PROPERTIES BUILD_RPATH "${programFolderRunPath}" INSTALL_RPATH "${programFolderRunPath}")
    find_package(Threads REQUIRED)
    target_link_libraries(gtsamlocalizer-coprocessor PRIVATE Threads::Threads)
endif()
