add_library(frcgtsamlocalizer_core STATIC
        src/BatchFile.cpp
        src/CameraModel.cpp
        src/ChiSquare.cpp
        src/EstimatedQuantities.cpp
        src/FieldPlanarPriorFactor.cpp
        src/Localizer.cpp
        src/LocalizerCore.cpp
        src/MapFile.cpp
        src/MapState.cpp
        src/OdometryChain.cpp
        src/PlanarFactor.cpp
        src/ReinitManager.cpp
        src/ReprojectionFactor.cpp
        src/ScaledOdometryFactor.cpp
        src/WireFormat.cpp
)
configure_file(Version.h.in "${CMAKE_CURRENT_BINARY_DIR}/generated/frcgtsamlocalizer/Version.h" @ONLY)
target_include_directories(frcgtsamlocalizer_core PUBLIC include "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(frcgtsamlocalizer_core PUBLIC gtsam)
target_compile_definitions(frcgtsamlocalizer_core PUBLIC EIGEN_DONT_PARALLELIZE)
# The core goes into the JNI shared library, so it must be position independent on Linux.
set_target_properties(frcgtsamlocalizer_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(FRCGTSAMLOCALIZER_ENABLE_ASSERTIONS)
    # NDEBUG is undefined after the build type defines it, so Eigen's checks, such as for unaligned fixed-size types, run in our code.
    target_compile_options(frcgtsamlocalizer_core PUBLIC -UNDEBUG)
endif()
