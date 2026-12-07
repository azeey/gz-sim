cmake_minimum_required(VERSION 3.20)
project(gz_sim_wasm LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)

if(NOT EMSCRIPTEN)
  message(FATAL_ERROR "gz_sim_wasm must be configured with emcmake cmake!")
endif()

# Paths to workspace Gazebo repos
get_filename_component(WS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
set(GZ_SRC_ROOT "${WS_ROOT}/src" CACHE PATH "Gazebo workspace src directory")
set(EIGEN3_INCLUDE_DIR "${WS_ROOT}/.pixi/envs/default/include/eigen3" CACHE PATH "Eigen3 header directory")
set(MUJOCO_SRC_DIR "${WS_ROOT}/build/gz-physics/third_party/mujoco_vendor/mujoco_ext-prefix/src/mujoco_ext" CACHE PATH "MuJoCo source directory")
set(MUJOCO_BUILD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/build/mujoco" CACHE PATH "Prebuilt Emscripten MuJoCo build directory")
set(MUJOCO_DEPS_DIR "${WS_ROOT}/build/gz-physics/third_party/mujoco_vendor/mujoco_ext-prefix/src/mujoco_ext-build/_deps" CACHE PATH "MuJoCo fetched deps source directory")

find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Generate static-build Export.hh & config.hh headers
include("${CMAKE_CURRENT_SOURCE_DIR}/cmake/gen_headers.cmake")
set(GEN_INCLUDE_DIR "${CMAKE_CURRENT_BINARY_DIR}/gen_include")
gz_wasm_generate_headers("${GEN_INCLUDE_DIR}")

# Global Emscripten C++ flags (single-threaded Web Worker with C++ exceptions enabled for sdformat/MuJoCo)
add_compile_options(-fexceptions -O2 -Wno-deprecated-declarations)

# Common generated + shim include dirs
set(GZ_COMMON_SHIM_DIR "${CMAKE_CURRENT_SOURCE_DIR}/shims/gz_common_shim")
set(GZ_MSGS_SHIM_DIR "${CMAKE_CURRENT_SOURCE_DIR}/shims/gz_msgs_shim")
set(GZ_TRANSPORT_SHIM_DIR "${CMAKE_CURRENT_SOURCE_DIR}/shims/gz_transport_shim")
set(GZ_SIM_SHIM_DIR "${CMAKE_CURRENT_SOURCE_DIR}/shims/gz_sim_shim")
set(GZ_PLUGIN_STATIC_SHIM_DIR "${CMAKE_CURRENT_SOURCE_DIR}/shims/gz_plugin_static_shim")

# ---------------------------------------------------------------------------
# 1. Prebuilt MuJoCo 3.11.0 static libraries (built via build.sh)
# ---------------------------------------------------------------------------
set(MUJOCO_STATIC_LIBS
  "${MUJOCO_BUILD_DIR}/lib/libmujoco.a"
  "${MUJOCO_BUILD_DIR}/lib/libccd.a"
  "${MUJOCO_BUILD_DIR}/lib/liblodepng.a"
  "${MUJOCO_BUILD_DIR}/lib/libqhullstatic_r.a"
  "${MUJOCO_BUILD_DIR}/lib/libtinyobjloader.a"
  "${MUJOCO_BUILD_DIR}/lib/libtinyxml2.a"
  "${MUJOCO_BUILD_DIR}/lib/libminiz.a"
)
foreach(_lib ${MUJOCO_STATIC_LIBS})
  if(NOT EXISTS "${_lib}")
    message(FATAL_ERROR "Missing MuJoCo Emscripten static library: ${_lib}. Run build.sh first.")
  endif()
endforeach()

set(TINYXML2_INCLUDE_DIR "${MUJOCO_DEPS_DIR}/tinyxml2-src")
set(TINYOBJLOADER_INCLUDE_DIR "${MUJOCO_DEPS_DIR}/tinyobjloader-src")

# ---------------------------------------------------------------------------
# 2. gz-utils (core)
# ---------------------------------------------------------------------------
add_library(gz_utils_wasm STATIC
  "${GZ_SRC_ROOT}/gz-utils/src/Environment.cc"
)
target_include_directories(gz_utils_wasm PUBLIC
  "${GZ_SRC_ROOT}/gz-utils/include"
  "${GEN_INCLUDE_DIR}"
)

# ---------------------------------------------------------------------------
# 3. gz-math (core + eigen3 headers)
# ---------------------------------------------------------------------------
file(GLOB GZ_MATH_SRCS "${GZ_SRC_ROOT}/gz-math/src/*.cc")
list(FILTER GZ_MATH_SRCS EXCLUDE REGEX "_TEST\\.cc$")
add_library(gz_math_wasm STATIC ${GZ_MATH_SRCS})
target_include_directories(gz_math_wasm PUBLIC
  "${GZ_SRC_ROOT}/gz-math/include"
  "${GZ_SRC_ROOT}/gz-math/eigen3/include"
  "${EIGEN3_INCLUDE_DIR}"
  "${GEN_INCLUDE_DIR}"
)
target_link_libraries(gz_math_wasm PUBLIC gz_utils_wasm)

# ---------------------------------------------------------------------------
# 4. sdformat (real Gazebo SDF 1.4-1.12 parser + embedded schemas + internal URDF)
# ---------------------------------------------------------------------------
set(EMBEDDED_SDF_CC "${CMAKE_CURRENT_BINARY_DIR}/EmbeddedSdf.cc")
if(NOT EXISTS "${EMBEDDED_SDF_CC}")
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${GZ_SRC_ROOT}/sdformat/sdf/embedSdf.py"
            --output-file "${EMBEDDED_SDF_CC}"
    WORKING_DIRECTORY "${GZ_SRC_ROOT}/sdformat/sdf"
    RESULT_VARIABLE _embed_res
    ERROR_VARIABLE _embed_err
  )
  if(NOT _embed_res EQUAL 0)
    message(FATAL_ERROR "embedSdf.py failed: ${_embed_err}")
  endif()
endif()

file(GLOB SDF_SRCS "${GZ_SRC_ROOT}/sdformat/src/*.cc")
list(FILTER SDF_SRCS EXCLUDE REGEX "_TEST\\.cc$")
set(SDF_URDF_SRCS
  "${GZ_SRC_ROOT}/sdformat/src/urdf/urdf_parser/model.cpp"
  "${GZ_SRC_ROOT}/sdformat/src/urdf/urdf_parser/link.cpp"
  "${GZ_SRC_ROOT}/sdformat/src/urdf/urdf_parser/joint.cpp"
  "${GZ_SRC_ROOT}/sdformat/src/urdf/urdf_parser/pose.cpp"
  "${GZ_SRC_ROOT}/sdformat/src/urdf/urdf_parser/twist.cpp"
  "${GZ_SRC_ROOT}/sdformat/src/urdf/urdf_parser/urdf_model_state.cpp"
  "${GZ_SRC_ROOT}/sdformat/src/urdf/urdf_parser/urdf_sensor.cpp"
  "${GZ_SRC_ROOT}/sdformat/src/urdf/urdf_parser/world.cpp"
)
add_library(sdformat_wasm STATIC
  ${SDF_SRCS}
  ${SDF_URDF_SRCS}
  "${EMBEDDED_SDF_CC}"
  "${CMAKE_CURRENT_SOURCE_DIR}/shims/sdf_install_prefix.cc"
)
target_compile_definitions(sdformat_wasm PRIVATE
  CMAKE_INSTALL_RELATIVE_DATAROOTDIR="share"
  GZ_PHYSICS_ENGINE_RELATIVE_INSTALL_DIR="lib"
)
target_include_directories(sdformat_wasm PUBLIC
  "${GZ_SRC_ROOT}/sdformat/include"
  "${GEN_INCLUDE_DIR}"
  PRIVATE
  "${GZ_SRC_ROOT}/sdformat/src"
  "${GZ_SRC_ROOT}/sdformat/src/urdf"
  "${TINYXML2_INCLUDE_DIR}"
)
target_link_libraries(sdformat_wasm PUBLIC gz_math_wasm gz_utils_wasm)

# ---------------------------------------------------------------------------
# 5. gz-plugin (core — zero dlopen!)
# ---------------------------------------------------------------------------
file(GLOB GZ_PLUGIN_CORE_SRCS "${GZ_SRC_ROOT}/gz-plugin/core/src/*.cc")
list(FILTER GZ_PLUGIN_CORE_SRCS EXCLUDE REGEX "_TEST\\.cc$")
add_library(gz_plugin_wasm STATIC ${GZ_PLUGIN_CORE_SRCS})
target_include_directories(gz_plugin_wasm PUBLIC
  "${GZ_SRC_ROOT}/gz-plugin/core/include"
  "${GZ_SRC_ROOT}/gz-plugin/register/include"
  "${GEN_INCLUDE_DIR}"
)
target_link_libraries(gz_plugin_wasm PUBLIC gz_utils_wasm)

# ---------------------------------------------------------------------------
# 6. gz-physics (core + sdf/mesh/heightmap headers + mujoco-plugin!)
# ---------------------------------------------------------------------------
file(GLOB GZ_PHYSICS_CORE_SRCS "${GZ_SRC_ROOT}/gz-physics/src/*.cc")
list(FILTER GZ_PHYSICS_CORE_SRCS EXCLUDE REGEX "_TEST\\.cc$")
add_library(gz_physics_core_wasm STATIC
  ${GZ_PHYSICS_CORE_SRCS}
  "${CMAKE_CURRENT_SOURCE_DIR}/shims/physics_install_prefix.cc"
)
target_compile_definitions(gz_physics_core_wasm PRIVATE
  GZ_PHYSICS_ENGINE_RELATIVE_INSTALL_DIR="lib"
)
target_include_directories(gz_physics_core_wasm PUBLIC
  "${GZ_SRC_ROOT}/gz-physics/include"
  "${GZ_SRC_ROOT}/gz-physics/sdf/include"
  "${GZ_SRC_ROOT}/gz-physics/mesh/include"
  "${GZ_SRC_ROOT}/gz-physics/heightmap/include"
  "${GZ_COMMON_SHIM_DIR}"
  "${GEN_INCLUDE_DIR}"
)
target_link_libraries(gz_physics_core_wasm PUBLIC gz_math_wasm gz_plugin_wasm sdformat_wasm)

set(GZ_PHYSICS_MUJOCO_SRCS
  "${GZ_SRC_ROOT}/gz-physics/mujoco/src/Base.cc"
  "${GZ_SRC_ROOT}/gz-physics/mujoco/src/EntityManagementFeatures.cc"
  "${GZ_SRC_ROOT}/gz-physics/mujoco/src/FreeGroupFeatures.cc"
  "${GZ_SRC_ROOT}/gz-physics/mujoco/src/JointFeatures.cc"
  "${GZ_SRC_ROOT}/gz-physics/mujoco/src/KinematicsFeatures.cc"
  "${GZ_SRC_ROOT}/gz-physics/mujoco/src/LinkFeatures.cc"
  "${GZ_SRC_ROOT}/gz-physics/mujoco/src/SDFFeatures.cc"
  "${GZ_SRC_ROOT}/gz-physics/mujoco/src/ShapeFeatures.cc"
  "${GZ_SRC_ROOT}/gz-physics/mujoco/src/SimulationFeatures.cc"
  "${GZ_SRC_ROOT}/gz-physics/mujoco/src/WorldFeatures.cc"
)
add_library(gz_physics_mujoco_wasm STATIC ${GZ_PHYSICS_MUJOCO_SRCS})
target_include_directories(gz_physics_mujoco_wasm PUBLIC
  "${GZ_SRC_ROOT}/gz-physics/mujoco/src"
  "${MUJOCO_SRC_DIR}/include"
)
target_link_libraries(gz_physics_mujoco_wasm PUBLIC gz_physics_core_wasm)

# ---------------------------------------------------------------------------
# 6b. Unmodified upstream gz-sim System plugins compiled directly into Wasm!
#     Compiled as an OBJECT library so static GZ_ADD_PLUGIN constructors are
#     never stripped by the static linker, with ZERO edits to src/gz-sim/src/systems/.
# ---------------------------------------------------------------------------
add_library(gz_sim_systems_wasm OBJECT
  "${GZ_SRC_ROOT}/gz-sim/src/systems/diff_drive/DiffDrive.cc"
  "${GZ_SRC_ROOT}/gz-sim/src/systems/drive_to_pose_controller/DriveToPoseController.cc"
)
target_include_directories(gz_sim_systems_wasm PRIVATE
  "${GZ_PLUGIN_STATIC_SHIM_DIR}"
  "${GZ_SIM_SHIM_DIR}"
  "${GZ_MSGS_SHIM_DIR}"
  "${GZ_TRANSPORT_SHIM_DIR}"
  "${GZ_COMMON_SHIM_DIR}"
  "${GZ_SRC_ROOT}/gz-sim/src/systems/diff_drive"
  "${GZ_SRC_ROOT}/gz-sim/src/systems/drive_to_pose_controller"
  "${GZ_SRC_ROOT}/sdformat/include"
  "${GZ_SRC_ROOT}/gz-math/include"
  "${GZ_SRC_ROOT}/gz-utils/include"
  "${GEN_INCLUDE_DIR}"
)

# ---------------------------------------------------------------------------
# 7. gz_sim_worker (Phase W3 Wasm Worker executable)
# ---------------------------------------------------------------------------
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/gz_sim_worker_main.cc")
  add_executable(gz_sim_worker
    "${CMAKE_CURRENT_SOURCE_DIR}/src/wasm_mesh_loader.cc"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/wasm_sim_engine.cc"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/gz_sim_worker_main.cc"
    $<TARGET_OBJECTS:gz_sim_systems_wasm>
  )
  target_include_directories(gz_sim_worker PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${GZ_PLUGIN_STATIC_SHIM_DIR}"
    "${GZ_SIM_SHIM_DIR}"
    "${GZ_MSGS_SHIM_DIR}"
    "${GZ_TRANSPORT_SHIM_DIR}"
    "${GZ_COMMON_SHIM_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/shims"
    "${GZ_SRC_ROOT}/gz-rendering/include"
    "${GZ_SRC_ROOT}/gz-rendering/remote/include"
    "${TINYOBJLOADER_INCLUDE_DIR}"
    "${GEN_INCLUDE_DIR}"
  )
  target_link_libraries(gz_sim_worker PRIVATE
    gz_physics_mujoco_wasm
    gz_physics_core_wasm
    sdformat_wasm
    gz_math_wasm
    gz_plugin_wasm
    gz_utils_wasm
    ${MUJOCO_STATIC_LIBS}
  )
  set(WORKER_LINK_FLAGS
    "-fexceptions"
    "-O2"
    "-sMODULARIZE=1"
    "-sEXPORT_NAME=createGzSimWasm"
    "-sALLOW_MEMORY_GROWTH=1"
    "-sINITIAL_MEMORY=33554432"
    "-sMAXIMUM_MEMORY=1073741824"
    "-sSTACK_SIZE=4194304"
    "-sDISABLE_EXCEPTION_CATCHING=0"
    "-sENVIRONMENT=web,worker,node"
    "-sEXPORTED_FUNCTIONS=['_malloc','_free','_gz_wasm_init','_gz_wasm_clear_virtual_files','_gz_wasm_add_virtual_file','_gz_wasm_load_sdf','_gz_wasm_step','_gz_wasm_set_paused','_gz_wasm_is_paused','_gz_wasm_set_sensors_enabled','_gz_wasm_reset','_gz_wasm_handle_port_message','_gz_wasm_apply_wrench','_gz_wasm_set_cmd_vel','_gz_wasm_set_sensor_timeout_ms','_gz_wasm_get_step_size','_gz_wasm_get_stats_json','_gz_wasm_get_poses_json','_gz_wasm_destroy']"
    "-sEXPORTED_RUNTIME_METHODS=['ccall','cwrap','UTF8ToString','stringToUTF8','lengthBytesUTF8','HEAPU8','HEAPF32','FS']"
    "--extern-post-js"
    "\"${CMAKE_CURRENT_SOURCE_DIR}/src/worker_bootstrap.js\""
  )
  string(REPLACE ";" " " WORKER_LINK_FLAGS_STR "${WORKER_LINK_FLAGS}")
  set_target_properties(gz_sim_worker PROPERTIES
    OUTPUT_NAME "gz_sim_worker"
    SUFFIX ".js"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/dist"
    LINK_FLAGS "${WORKER_LINK_FLAGS_STR}"
    LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/worker_bootstrap.js"
  )
endif()
