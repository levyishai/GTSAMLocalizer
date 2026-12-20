add_library(frcgtsamlocalizer_core STATIC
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
)
target_include_directories(frcgtsamlocalizer_core PUBLIC include)
target_link_libraries(frcgtsamlocalizer_core PUBLIC gtsam)
target_compile_definitions(frcgtsamlocalizer_core PUBLIC EIGEN_DONT_PARALLELIZE)
