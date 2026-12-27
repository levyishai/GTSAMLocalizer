add_library(gtsamlocalizer_core STATIC
        src/BatchFile.cpp
        src/BatchedReprojectionFactor.cpp
        src/BayesTreeCovariance.cpp
        src/CameraModel.cpp
        src/ChiSquare.cpp
        src/CoprocessorProgram.cpp
        src/CoprocessorProtocol.cpp
        src/EstimatedQuantities.cpp
        src/FdlibmMath.cpp
        src/FieldPlanarPriorFactor.cpp
        src/Localizer.cpp
        src/LocalizerCore.cpp
        src/MapFile.cpp
        src/MapState.cpp
        src/MessageLocalizer.cpp
        src/OdometryChain.cpp
        src/OdometryStepConfig.cpp
        src/OrderedFixedLagSmoother.cpp
        src/PlanarFactor.cpp
        src/ReinitManager.cpp
        src/ReprojectionFactor.cpp
        src/ScaledOdometryFactor.cpp
        src/SwerveOdometryStepBuilder.cpp
        src/SwerveStepArrays.cpp
        src/SwerveStepKinematics.cpp
        src/WireFormat.cpp
)
configure_file(Version.h.in "${CMAKE_CURRENT_BINARY_DIR}/generated/gtsamlocalizer/Version.h" @ONLY)
target_include_directories(gtsamlocalizer_core PUBLIC include "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(gtsamlocalizer_core PUBLIC gtsam)
target_compile_definitions(gtsamlocalizer_core PUBLIC EIGEN_DONT_PARALLELIZE)
# The core goes into the JNI shared library, so it must be position independent on Linux.
set_target_properties(gtsamlocalizer_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(NOT MSVC)
    # The swerve step builder gives the same steps on every platform, and the steps the Java library's own arithmetic gives, only when
    # each multiplication and addition is rounded on its own: GCC and Clang would otherwise join a multiplication and an addition into
    # one instruction with one rounding where the processor has it, as ARM64 does.
    set_source_files_properties(
            src/FdlibmMath.cpp
            src/OdometryStepConfig.cpp
            src/SwerveOdometryStepBuilder.cpp
            src/SwerveStepKinematics.cpp
            PROPERTIES COMPILE_OPTIONS -ffp-contract=off)
endif()
if(GTSAMLOCALIZER_ENABLE_ASSERTIONS)
    # NDEBUG is undefined after the build type defines it, so Eigen's checks, such as for unaligned fixed-size types, run in the library's
    # own code.
    target_compile_options(gtsamlocalizer_core PUBLIC -UNDEBUG)
endif()
