cmake_minimum_required(VERSION 3.20)
project(gz_filament_wasm LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)

if(NOT EMSCRIPTEN)
  message(FATAL_ERROR "gz_filament_wasm must be configured with emcmake cmake!")
endif()

get_filename_component(FILAMENT_RENDERER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
get_filename_component(EXT_RENDERER_DIR "${FILAMENT_RENDERER_DIR}/.." ABSOLUTE)
get_filename_component(WS_ROOT "${EXT_RENDERER_DIR}/../../.." ABSOLUTE)

set(GZ_SRC_ROOT "${WS_ROOT}/src" CACHE PATH "Gazebo workspace src directory")
set(FILAMENT_WASM_ROOT "${WS_ROOT}/scratch/filament-wasm-install" CACHE PATH "Prebuilt Filament WebGL2 Emscripten install root")
set(FILAMENT_HOST_MATC "${WS_ROOT}/scratch/filament-install/bin/matc" CACHE FILEPATH "Host matc binary")
set(FILAMENT_HOST_RESGEN "${WS_ROOT}/scratch/filament/build/tools/resgen/resgen" CACHE FILEPATH "Host resgen binary")

if(NOT EXISTS "${FILAMENT_WASM_ROOT}/lib/libfilament.a")
  message(FATAL_ERROR "Missing Filament WebGL2 Wasm libs in ${FILAMENT_WASM_ROOT}/lib")
endif()
if(NOT EXISTS "${FILAMENT_HOST_MATC}")
  message(FATAL_ERROR "Missing host matc binary at ${FILAMENT_HOST_MATC}")
endif()
if(NOT EXISTS "${FILAMENT_HOST_RESGEN}")
  message(FATAL_ERROR "Missing host resgen binary at ${FILAMENT_HOST_RESGEN}")
endif()

# Generate minimal static config.hh / Export.hh headers for gz-math, gz-utils, gz-rendering
set(GEN_INCLUDE_DIR "${CMAKE_CURRENT_BINARY_DIR}/gen_include")
file(MAKE_DIRECTORY "${GEN_INCLUDE_DIR}/gz/math")
file(MAKE_DIRECTORY "${GEN_INCLUDE_DIR}/gz/utils")
file(MAKE_DIRECTORY "${GEN_INCLUDE_DIR}/gz/rendering")

file(WRITE "${GEN_INCLUDE_DIR}/gz/math/config.hh" "#ifndef GZ_MATH_CONFIG_HH_\n#define GZ_MATH_CONFIG_HH_\n#define GZ_MATH_MAJOR_VERSION 10\n#define GZ_MATH_MINOR_VERSION 0\n#define GZ_MATH_PATCH_VERSION 0\n#define GZ_MATH_VERSION_NAMESPACE v10\n#endif\n")
file(WRITE "${GEN_INCLUDE_DIR}/gz/math/Export.hh" "#ifndef GZ_MATH_EXPORT_HH_\n#define GZ_MATH_EXPORT_HH_\n#define GZ_MATH_VISIBLE\n#define GZ_MATH_HIDDEN\n#define GZ_DEPRECATED(v)\n#endif\n")
file(WRITE "${GEN_INCLUDE_DIR}/gz/utils/config.hh" "#ifndef GZ_UTILS_CONFIG_HH_\n#define GZ_UTILS_CONFIG_HH_\n#define GZ_UTILS_MAJOR_VERSION 5\n#define GZ_UTILS_MINOR_VERSION 0\n#define GZ_UTILS_PATCH_VERSION 0\n#define GZ_UTILS_VERSION_NAMESPACE v5\n#endif\n")
file(WRITE "${GEN_INCLUDE_DIR}/gz/utils/Export.hh" "#ifndef GZ_UTILS_EXPORT_HH_\n#define GZ_UTILS_EXPORT_HH_\n#define GZ_UTILS_VISIBLE\n#define GZ_UTILS_HIDDEN\n#define GZ_DEPRECATED(v)\n#endif\n")
file(WRITE "${GEN_INCLUDE_DIR}/gz/rendering/config.hh" "#ifndef GZ_RENDERING_CONFIG_HH_\n#define GZ_RENDERING_CONFIG_HH_\n#define GZ_RENDERING_MAJOR_VERSION 11\n#define GZ_RENDERING_MINOR_VERSION 0\n#define GZ_RENDERING_PATCH_VERSION 0\n#define GZ_RENDERING_VERSION_NAMESPACE v11\n#endif\n")
file(WRITE "${GEN_INCLUDE_DIR}/gz/rendering/Export.hh" "#ifndef GZ_RENDERING_EXPORT_HH_\n#define GZ_RENDERING_EXPORT_HH_\n#define GZ_RENDERING_VISIBLE\n#define GZ_RENDERING_HIDDEN\n#endif\n")

# Compile all 11 custom .mat materials for WebGL2 (-p mobile -a opengl) and pack via resgen
set(MAT_OUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/materials_webgl2")
file(MAKE_DIRECTORY "${MAT_OUT_DIR}")

file(GLOB FILAMENT_MAT_SRCS "${FILAMENT_RENDERER_DIR}/materials/*.mat")
list(SORT FILAMENT_MAT_SRCS)
set(FILAMENT_MAT_BINS)
foreach(_mat_src ${FILAMENT_MAT_SRCS})
  get_filename_component(_mat_name "${_mat_src}" NAME_WE)
  set(_mat_bin "${MAT_OUT_DIR}/${_mat_name}.filamat")
  add_custom_command(
    OUTPUT "${_mat_bin}"
    COMMAND "${FILAMENT_HOST_MATC}" -p mobile -a opengl -o "${_mat_bin}" "${_mat_src}"
    DEPENDS "${_mat_src}"
    COMMENT "Compiling WebGL2 material ${_mat_name}.mat"
  )
  list(APPEND FILAMENT_MAT_BINS "${_mat_bin}")
endforeach()

set(RESGEN_C "${MAT_OUT_DIR}/rf_wasm_materials.c")
set(RESGEN_H "${MAT_OUT_DIR}/rf_wasm_materials.h")
add_custom_command(
  OUTPUT "${RESGEN_C}" "${RESGEN_H}"
  COMMAND "${FILAMENT_HOST_RESGEN}" -qcx "${MAT_OUT_DIR}" -p rf_wasm_materials ${FILAMENT_MAT_BINS}
  DEPENDS ${FILAMENT_MAT_BINS}
  COMMENT "Packing 11 WebGL2 materials into rf_wasm_materials.c"
)

# Match Filament WASM build ABI (-fno-exceptions -fno-rtti)
add_compile_options(-O2 -fno-exceptions -fno-rtti -Wno-deprecated-declarations)

add_executable(gz_filament_renderer
  "${FILAMENT_RENDERER_DIR}/BvhRaytracer.cc"
  "${FILAMENT_RENDERER_DIR}/FilamentSceneEngine.cc"
  "${CMAKE_CURRENT_SOURCE_DIR}/SabBridge.cc"
  "${CMAKE_CURRENT_SOURCE_DIR}/FilamentWebApp.cc"
  "${CMAKE_CURRENT_SOURCE_DIR}/wasm_exports.cc"
  "${RESGEN_C}"
  "${RESGEN_H}"
)

target_include_directories(gz_filament_renderer PRIVATE
  "${FILAMENT_RENDERER_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}"
  "${MAT_OUT_DIR}"
  "${GEN_INCLUDE_DIR}"
  "${GZ_SRC_ROOT}/gz-rendering/remote/include"
  "${GZ_SRC_ROOT}/gz-math/include"
  "${GZ_SRC_ROOT}/gz-utils/include"
  "${FILAMENT_WASM_ROOT}/include"
)

set(FILAMENT_WASM_LIBS
  "${FILAMENT_WASM_ROOT}/lib/libgltfio_core.a"
  "${FILAMENT_WASM_ROOT}/lib/libuberarchive.a"
  "${FILAMENT_WASM_ROOT}/lib/libuberzlib.a"
  "${FILAMENT_WASM_ROOT}/lib/libfilament-iblprefilter.a"
  "${FILAMENT_WASM_ROOT}/lib/libfilament.a"
  "${FILAMENT_WASM_ROOT}/lib/libbackend.a"
  "${FILAMENT_WASM_ROOT}/lib/libfilabridge.a"
  "${FILAMENT_WASM_ROOT}/lib/libfilaflat.a"
  "${FILAMENT_WASM_ROOT}/lib/libibl.a"
  "${FILAMENT_WASM_ROOT}/lib/libibl-lite.a"
  "${FILAMENT_WASM_ROOT}/lib/libktxreader.a"
  "${FILAMENT_WASM_ROOT}/lib/libbasis_transcoder.a"
  "${FILAMENT_WASM_ROOT}/lib/libdracodec.a"
  "${FILAMENT_WASM_ROOT}/lib/libgeometry.a"
  "${FILAMENT_WASM_ROOT}/lib/libmeshoptimizer.a"
  "${FILAMENT_WASM_ROOT}/lib/libmikktspace.a"
  "${FILAMENT_WASM_ROOT}/lib/libimage.a"
  "${FILAMENT_WASM_ROOT}/lib/libstb.a"
  "${FILAMENT_WASM_ROOT}/lib/libsmol-v.a"
  "${FILAMENT_WASM_ROOT}/lib/libzstd.a"
  "${FILAMENT_WASM_ROOT}/lib/libutils.a"
  "${FILAMENT_WASM_ROOT}/lib/libmath.a"
)

target_link_libraries(gz_filament_renderer PRIVATE
  -Wl,--start-group
  ${FILAMENT_WASM_LIBS}
  -Wl,--end-group
)

set(EXPORTED_FUNCS
  "'_malloc','_free','_gz_filament_start_sab','_gz_filament_set_env_map','_gz_filament_set_quality_tier','_gz_filament_set_feature','_gz_filament_set_exposure_ev','_gz_filament_set_ibl_intensity','_gz_filament_reset_defaults','_gz_filament_set_camera_pose','_gz_filament_orbit_pan_zoom','_gz_filament_reset_camera','_gz_filament_set_viewport_size','_gz_filament_set_selected_entity','_gz_filament_clear_selection','_gz_filament_set_force_arrow','_gz_filament_set_transform_gizmo','_gz_filament_get_entity_pose_json','_gz_filament_ray_pick','_gz_filament_unproject_drag_point','_gz_filament_get_renderer_settings_json','_gz_filament_get_live_stats_json','_gz_filament_get_sensor_stats_json','_gz_filament_get_scene_entities_json','_gz_filament_get_camera_pose_json','_gz_filament_on_fetch_single','_gz_filament_on_fetch_gltf'"
)

set_target_properties(gz_filament_renderer PROPERTIES
  SUFFIX ".js"
  LINK_FLAGS "\
    -O2 \
    -sMODULARIZE=1 \
    -sEXPORT_ES6=1 \
    -sEXPORT_NAME=createFilamentCore \
    -sENVIRONMENT=web \
    -sUSE_WEBGL2=1 \
    -sMIN_WEBGL_VERSION=2 \
    -sMAX_WEBGL_VERSION=2 \
    -sFULL_ES3=1 \
    -sALLOW_MEMORY_GROWTH=1 \
    -sINITIAL_MEMORY=268435456 \
    -sMAXIMUM_MEMORY=2147483648 \
    -sSTACK_SIZE=8388608 \
    -sEXPORTED_FUNCTIONS=[${EXPORTED_FUNCS}] \
    -sEXPORTED_RUNTIME_METHODS=['HEAP8','HEAP16','HEAP32','HEAPU8','HEAPU16','HEAPU32','HEAPF32','HEAPF64','UTF8ToString','stringToUTF8','lengthBytesUTF8'] \
    -sASSERTIONS=0"
)
