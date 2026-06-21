add_library(fusioncore_sensors
    SensorBase.cpp
    LidarSensor.cpp
    RadarSensor.cpp
)

target_include_directories(fusioncore_sensors PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(fusioncore_sensors PUBLIC
    fusioncore_transport
)
