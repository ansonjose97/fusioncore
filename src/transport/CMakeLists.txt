add_library(fusioncore_transport
    DdsMessageBus.cpp
    QosConfig.cpp
    InProcessBus.cpp
)

target_include_directories(fusioncore_transport PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(fusioncore_transport PUBLIC
    fusioncore_idl
    CycloneDDS-CXX::ddscxx
)
