add_library(frcgtsamlocalizer_simulator STATIC
        src/FieldLayout.cpp
        src/Random.cpp
        src/SimulatedCamera.cpp
        src/Simulation.cpp
        src/Trajectory.cpp
)
target_include_directories(frcgtsamlocalizer_simulator PUBLIC include)
target_link_libraries(frcgtsamlocalizer_simulator PUBLIC frcgtsamlocalizer_core)
target_compile_definitions(frcgtsamlocalizer_simulator PUBLIC FRCGTSAMLOCALIZER_SIMULATOR_DATA_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/data")
