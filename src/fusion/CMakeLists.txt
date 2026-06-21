add_library(fusioncore_fusion
    KalmanFilter.cpp
    Association.cpp
    TimeSyncBuffer.cpp
    TrackManager.cpp
    FusionEngine.cpp
)

target_include_directories(fusioncore_fusion PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(fusioncore_fusion PUBLIC
    fusioncore_idl
    Eigen3::Eigen
)
