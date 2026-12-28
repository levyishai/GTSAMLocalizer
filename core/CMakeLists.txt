# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

add_library(gtsamlocalizer_core STATIC
        src/BatchFile.cpp
        src/BatchedReprojectionFactor.cpp
        src/BayesTreeCovariance.cpp
        src/CameraModel.cpp
        src/ChiSquare.cpp
        src/CoprocessorProgram.cpp
        src/CoprocessorProtocol.cpp
        src/EstimatedQuantities.cpp
        src/FieldPlanarPriorFactor.cpp
        src/Localizer.cpp
        src/LocalizerCore.cpp
        src/MapFile.cpp
        src/MapState.cpp
        src/MessageLocalizer.cpp
        src/OdometryChain.cpp
        src/OrderedFixedLagSmoother.cpp
        src/PlanarFactor.cpp
        src/ReinitManager.cpp
        src/ReprojectionFactor.cpp
        src/ScaledOdometryFactor.cpp
        src/WireFormat.cpp
)
configure_file(Version.h.in "${CMAKE_CURRENT_BINARY_DIR}/generated/gtsamlocalizer/Version.h" @ONLY)
target_include_directories(gtsamlocalizer_core PUBLIC include "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(gtsamlocalizer_core PUBLIC gtsam)
target_compile_definitions(gtsamlocalizer_core PUBLIC EIGEN_DONT_PARALLELIZE)
# The core goes into the JNI shared library, so it must be position independent on Linux.
set_target_properties(gtsamlocalizer_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(GTSAMLOCALIZER_ENABLE_ASSERTIONS)
    # NDEBUG is undefined after the build type defines it, so Eigen's checks, such as for unaligned fixed-size types, run in the library's
    # own code.
    target_compile_options(gtsamlocalizer_core PUBLIC -UNDEBUG)
endif()
