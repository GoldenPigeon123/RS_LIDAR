cmake_minimum_required(VERSION 3.18)
project(rs_lidar VERSION 1.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(RS_LIDAR_BUILD_PYTHON "Build Python bindings module" OFF)
option(RS_LIDAR_BUILD_EXAMPLES "Build C++ examples" ON)
option(RS_LIDAR_ENABLE_PCAP "Enable PCAP file replay support (requires libpcap)" ON)

# Fetch official RoboSense rs_driver from GitHub (header-only).
# We skip rs_driver's own CMakeLists.txt to avoid building its demos/tests/PCL viewer.
include(FetchContent)
set(RS_DRIVER_TAG "v1.5.20" CACHE STRING "Git tag of RoboSense-LiDAR/rs_driver")

FetchContent_Declare(
  rs_driver
  GIT_REPOSITORY https://github.com/RoboSense-LiDAR/rs_driver.git
  GIT_TAG        ${RS_DRIVER_TAG}
  GIT_SHALLOW    TRUE
  SOURCE_SUBDIR  _skip_subproject_cmakelists
)
FetchContent_MakeAvailable(rs_driver)

# Generate rs_driver/macro/version.hpp expected by lidar_driver_impl.hpp
string(REGEX REPLACE "^v" "" RS_DRIVER_VERSION_STR "${RS_DRIVER_TAG}")
if(RS_DRIVER_VERSION_STR MATCHES "^([0-9]+)\\.([0-9]+)\\.([0-9]+)")
  set(PROJECT_VERSION_MAJOR "${CMAKE_MATCH_1}")
  set(PROJECT_VERSION_MINOR "${CMAKE_MATCH_2}")
  set(PROJECT_VERSION_PATCH "${CMAKE_MATCH_3}")
else()
  set(PROJECT_VERSION_MAJOR 1)
  set(PROJECT_VERSION_MINOR 5)
  set(PROJECT_VERSION_PATCH 20)
endif()
set(RS_DRIVER_GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
configure_file(
  "${rs_driver_SOURCE_DIR}/src/rs_driver/macro/version.hpp.in"
  "${RS_DRIVER_GENERATED_DIR}/rs_driver/macro/version.hpp"
  @ONLY
)

find_package(Threads REQUIRED)

add_library(rs_driver_headers INTERFACE)
target_include_directories(rs_driver_headers SYSTEM INTERFACE
  "${RS_DRIVER_GENERATED_DIR}"
  "${rs_driver_SOURCE_DIR}/src"
)

if(RS_LIDAR_ENABLE_PCAP)
  if(WIN32)
    list(APPEND CMAKE_MODULE_PATH "${rs_driver_SOURCE_DIR}/cmake")
    find_package(PCAP REQUIRED)
    target_include_directories(rs_driver_headers INTERFACE "${PCAP_INCLUDE_DIR}")
    target_link_libraries(rs_driver_headers INTERFACE "${PCAP_LIBRARY}")
  else()
    target_link_libraries(rs_driver_headers INTERFACE pcap)
  endif()
else()
  target_compile_definitions(rs_driver_headers INTERFACE DISABLE_PCAP_PARSE)
endif()

if(WIN32)
  target_link_libraries(rs_driver_headers INTERFACE ws2_32)
else()
  target_link_libraries(rs_driver_headers INTERFACE Threads::Threads)
endif()

# Core library (zero PCL / VTK / Boost dependency; PIMPL hides rs_driver headers)
add_library(rs_lidar_core STATIC src/reader.cpp)
add_library(rs_lidar::core ALIAS rs_lidar_core)
target_include_directories(rs_lidar_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(rs_lidar_core PRIVATE rs_driver_headers)
target_compile_options(rs_lidar_core PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wno-unused-parameter>
)

if(RS_LIDAR_BUILD_EXAMPLES)
  add_executable(read_pcap examples/read_pcap.cpp)
  target_link_libraries(read_pcap PRIVATE rs_lidar::core)
endif()

if(RS_LIDAR_BUILD_PYTHON)
  set(PYBIND11_FINDPYTHON ON)
  find_package(pybind11 CONFIG REQUIRED)
  pybind11_add_module(_rs_lidar python/bindings.cpp)
  target_link_libraries(_rs_lidar PRIVATE rs_lidar::core)
  install(TARGETS _rs_lidar DESTINATION rs_lidar)
endif()
