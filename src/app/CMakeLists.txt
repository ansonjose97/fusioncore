add_executable(fusioncore main.cpp)

target_link_libraries(fusioncore PRIVATE
    fusioncore_pipeline
    fusioncore_sensors
    fusioncore_transport
)
