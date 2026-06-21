# Pre-generated DDS types from FusionCore.idl using CycloneDDS idlcxx.
# To regenerate: idlc -l cycloneddsidlcxx.dll -o idl/ idl/FusionCore.idl
add_library(fusioncore_idl
    FusionCore.cpp
)

target_include_directories(fusioncore_idl PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(fusioncore_idl PUBLIC
    CycloneDDS-CXX::ddscxx
)
