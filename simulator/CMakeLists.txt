# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

add_library(gtsamlocalizer_simulator STATIC
        src/FieldLayout.cpp
        src/Random.cpp
        src/SimulatedCamera.cpp
        src/Simulation.cpp
        src/Trajectory.cpp
)
target_include_directories(gtsamlocalizer_simulator PUBLIC include)
target_link_libraries(gtsamlocalizer_simulator PUBLIC gtsamlocalizer_core)
target_compile_definitions(gtsamlocalizer_simulator PUBLIC GTSAMLOCALIZER_SIMULATOR_DATA_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/data")
