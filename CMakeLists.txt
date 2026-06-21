cmake_minimum_required(VERSION 3.16)
project(FusionCore LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ---------------------------------------------------------------------------
# Dependencies
# ---------------------------------------------------------------------------
include(FetchContent)

# Eigen (header-only linear algebra for Kalman math)
FetchContent_Declare(Eigen3
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG        3.4.0
    GIT_SHALLOW    TRUE
)
set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_PKGCONFIG OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(Eigen3)

# GoogleTest
FetchContent_Declare(googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG        v1.14.0
    GIT_SHALLOW    TRUE
)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

# CycloneDDS — expected to be pre-installed (see scripts/install_cyclonedds.bat)
# Set CYCLONEDDS_PREFIX to the install location if not in system path.
if(DEFINED CYCLONEDDS_PREFIX)
    list(APPEND CMAKE_PREFIX_PATH "${CYCLONEDDS_PREFIX}")
endif()

find_package(CycloneDDS REQUIRED)
find_package(CycloneDDS-CXX REQUIRED)

# ---------------------------------------------------------------------------
# Project sub-directories
# ---------------------------------------------------------------------------
add_subdirectory(idl)
add_subdirectory(src/transport)
add_subdirectory(src/fusion)
add_subdirectory(src/sensors)
add_subdirectory(src/pipeline)
add_subdirectory(src/app)

enable_testing()
add_subdirectory(tests)
