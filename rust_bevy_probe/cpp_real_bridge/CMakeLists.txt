cmake_minimum_required(VERSION 3.22)
project(gz_real_bevy_bridge LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Allow linking against pre-installed workspace packages without extra flags.
get_filename_component(WS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
list(PREPEND CMAKE_PREFIX_PATH "${WS_ROOT}/install")
if(DEFINED ENV{CONDA_PREFIX} AND NOT "$ENV{CONDA_PREFIX}" STREQUAL "")
  list(APPEND CMAKE_PREFIX_PATH "$ENV{CONDA_PREFIX}")
endif()

find_package(gz-sim REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz-math REQUIRED)
find_package(gz-common REQUIRED)
find_package(sdformat REQUIRED)

find_package(tinyxml2 CONFIG QUIET)
if(TARGET tinyxml2::tinyxml2)
  set(TINYXML2_TARGET tinyxml2::tinyxml2)
else()
  find_path(TINYXML2_INCLUDE_DIR tinyxml2.h REQUIRED)
  find_library(TINYXML2_LIBRARY tinyxml2 REQUIRED)
endif()

add_library(gz_real_bevy_bridge SHARED
  src/bridge.cc
  src/bevy_bridge_system.cc
  src/bevy_bridge_system.hh
)

target_compile_definitions(gz_real_bevy_bridge PRIVATE GZ_REAL_BRIDGE_EXPORTS=1)

target_include_directories(gz_real_bevy_bridge
  PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/../abi"
  PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

if(TINYXML2_TARGET)
  target_link_libraries(gz_real_bevy_bridge PRIVATE ${TINYXML2_TARGET})
else()
  target_include_directories(gz_real_bevy_bridge PRIVATE "${TINYXML2_INCLUDE_DIR}")
  target_link_libraries(gz_real_bevy_bridge PRIVATE "${TINYXML2_LIBRARY}")
endif()

target_link_libraries(gz_real_bevy_bridge
  PRIVATE
    gz-sim::gz-sim
    gz-msgs::gz-msgs
    gz-math::gz-math
    gz-common::gz-common
    sdformat::sdformat
)

target_compile_options(gz_real_bevy_bridge PRIVATE -Wall -Wextra)

# Embed workspace rpath so pure-Cargo rust_gz_host can dlopen the bridge
# cleanly without manual DYLD_LIBRARY_PATH / LD_LIBRARY_PATH exports.
set_target_properties(gz_real_bevy_bridge PROPERTIES
  BUILD_RPATH "${WS_ROOT}/install/lib"
  INSTALL_RPATH "${WS_ROOT}/install/lib"
)
