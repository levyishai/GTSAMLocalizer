# The coprocessor program: the core and WPILib's NetworkTables (ntcore, with wpinet and wpiutil, as shared libraries). It is built only when
# GTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY names a folder with those libraries' headers in include/ and the libraries in lib/, as
# scripts/fetch-wpilib-native.py makes it; nothing else in the library needs them, and the vendordep never ships them.
set(GTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY "" CACHE PATH "WPILib's ntcore, wpinet and wpiutil for this platform (scripts/fetch-wpilib-native.py)")
if(NOT GTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY)
    message(STATUS "GTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY is not set, so the coprocessor program is not built")
    return()
endif()
set(wpilibDirectory "${GTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY}")

add_executable(gtsamlocalizer-coprocessor src/Main.cpp)
# WPILib's C++ headers need C++20; the rest of the library stays on C++17.
set_target_properties(gtsamlocalizer-coprocessor PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
target_include_directories(gtsamlocalizer-coprocessor PRIVATE "${wpilibDirectory}/include")
target_link_libraries(gtsamlocalizer-coprocessor PRIVATE gtsamlocalizer_core)
set(wpilibLibraries ntcore wpinet wpiutil)
foreach(library IN LISTS wpilibLibraries)
    if(WIN32)
        target_link_libraries(gtsamlocalizer-coprocessor PRIVATE "${wpilibDirectory}/lib/${library}.lib")
    else()
        target_link_libraries(gtsamlocalizer-coprocessor PRIVATE "${wpilibDirectory}/lib/lib${library}.so")
    endif()
endforeach()
if(MSVC)
    target_compile_options(gtsamlocalizer-coprocessor PRIVATE /Zc:__cplusplus /permissive- /utf-8)
    # The DLLs go next to the program, which runs from there.
    foreach(library IN LISTS wpilibLibraries)
        add_custom_command(TARGET gtsamlocalizer-coprocessor POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different "${wpilibDirectory}/lib/${library}.dll" "$<TARGET_FILE_DIR:gtsamlocalizer-coprocessor>")
    endforeach()
else()
    # The program finds WPILib's libraries next to itself, as the release ships them.
    set_target_properties(gtsamlocalizer-coprocessor PROPERTIES BUILD_RPATH "$ORIGIN" INSTALL_RPATH "$ORIGIN")
    find_package(Threads REQUIRED)
    target_link_libraries(gtsamlocalizer-coprocessor PRIVATE Threads::Threads)
    foreach(library IN LISTS wpilibLibraries)
        add_custom_command(TARGET gtsamlocalizer-coprocessor POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different "${wpilibDirectory}/lib/lib${library}.so" "$<TARGET_FILE_DIR:gtsamlocalizer-coprocessor>")
    endforeach()
endif()
