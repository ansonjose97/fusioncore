add_library(fusioncore_pipeline
    PipelineStage.cpp
    Pipeline.cpp
)

target_include_directories(fusioncore_pipeline PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(fusioncore_pipeline PUBLIC
    fusioncore_transport
    fusioncore_fusion
)
