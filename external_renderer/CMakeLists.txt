cmake_minimum_required(VERSION 3.22.1 FATAL_ERROR)
project(gz_external_renderer LANGUAGES C CXX)

if (APPLE)
  enable_language(OBJCXX)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

# Prefer the active Pixi / Conda environment first (when invoked via pixi run /
# conda activate), then the enclosing colcon workspace install/ and default .pixi env.
if (DEFINED ENV{CONDA_PREFIX} AND NOT "$ENV{CONDA_PREFIX}" STREQUAL "")
  list(APPEND CMAKE_PREFIX_PATH "$ENV{CONDA_PREFIX}")
endif()
list(APPEND CMAKE_PREFIX_PATH
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../install"
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../.pixi/envs/default"
)

find_package(gz-sim REQUIRED)
find_package(gz-gui REQUIRED)
find_package(gz-rendering REQUIRED)
find_package(gz-common REQUIRED COMPONENTS graphics)
find_package(gz-math REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(sdformat REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Core Gui Quick Qml Widgets)
find_package(Threads REQUIRED)

# Locate zenohc headers + library cleanly (supports ZENOHC_PREFIX, standard package, or system lib + staged headers)
set(ZENOHC_PREFIX "" CACHE PATH "Optional prefix containing include/zenoh.h and/or lib/libzenohc")
if (NOT ZENOHC_PREFIX AND DEFINED ENV{ZENOHC_PREFIX})
  set(ZENOHC_PREFIX "$ENV{ZENOHC_PREFIX}")
endif()

if (NOT ZENOHC_PREFIX)
  find_package(zenohc QUIET)
endif()

if (NOT TARGET zenohc::lib)
  find_path(ZENOHC_INCLUDE_DIR
    NAMES zenoh.h
    HINTS
      "${ZENOHC_PREFIX}/include"
      "$ENV{CONDA_PREFIX}/include"
      "${CMAKE_CURRENT_SOURCE_DIR}/../../../.pixi/envs/default/include"
      /usr/include
      /usr/local/include
    NO_DEFAULT_PATH
  )
  if (NOT ZENOHC_INCLUDE_DIR)
    find_path(ZENOHC_INCLUDE_DIR NAMES zenoh.h)
  endif()

  find_library(ZENOHC_LIBRARY
    NAMES zenohc
    HINTS
      "$ENV{CONDA_PREFIX}/lib"
      "${CMAKE_CURRENT_SOURCE_DIR}/../../../.pixi/envs/default/lib"
      /usr/lib
      /usr/lib/x86_64-linux-gnu
      /usr/local/lib
      "${ZENOHC_PREFIX}/lib"
  )

  if (NOT ZENOHC_INCLUDE_DIR OR NOT ZENOHC_LIBRARY)
    message(FATAL_ERROR
      "Could not find zenohc (zenoh.h='${ZENOHC_INCLUDE_DIR}', lib='${ZENOHC_LIBRARY}'). "
      "Install libzenohc-dev or pass -DZENOHC_PREFIX=...")
  endif()

  add_library(zenohc_external UNKNOWN IMPORTED)
  set_target_properties(zenohc_external PROPERTIES
    IMPORTED_LOCATION "${ZENOHC_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${ZENOHC_INCLUDE_DIR}"
    INTERFACE_COMPILE_DEFINITIONS "ZENOHC_DYN_LIB"
  )
  add_library(zenohc::lib ALIAS zenohc_external)
endif()

set(COMMON_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/common")

# ---------------------------------------------------------------------------
# 1. gz-sim System Plugin: gz-sim-external-renderer-system
# ---------------------------------------------------------------------------
add_library(gz-sim-external-renderer-system SHARED
  gz_sim_plugin/ExternalRendererSystem.hh
  gz_sim_plugin/ExternalRendererSystem.cc
)
target_include_directories(gz-sim-external-renderer-system PRIVATE
  "${COMMON_INCLUDE_DIR}"
)
target_link_libraries(gz-sim-external-renderer-system PRIVATE
  gz-sim::gz-sim
  gz-common::gz-common
  gz-common::graphics
  gz-math::gz-math
  gz-msgs::gz-msgs
  gz-transport::gz-transport
  gz-plugin::register
  sdformat::sdformat
  zenohc::lib
)

# ---------------------------------------------------------------------------
# 2. gz-gui Plugin: ExternalRendererGui
#    (Library name MUST match class name & QRC prefix per gz-gui convention)
# ---------------------------------------------------------------------------
set(GUI_PLUGIN_SOURCES
  gz_gui_plugin/ExternalRendererGui.hh
  gz_gui_plugin/ExternalRendererGui.cc
  gz_gui_plugin/MetalTextureBridge.hh
  gz_gui_plugin/ExternalRendererGui.qrc
)

set(GUI_PLATFORM_LIBS "")
if (APPLE)
  list(APPEND GUI_PLUGIN_SOURCES
    common/gpu_surface_ipc_macos.mm
    gz_gui_plugin/MetalTextureBridge.mm
  )
  set_source_files_properties(
    common/gpu_surface_ipc_macos.mm
    gz_gui_plugin/MetalTextureBridge.mm
    PROPERTIES
    COMPILE_FLAGS "-fobjc-arc -Wno-deprecated-declarations -Wno-nullability-completeness"
  )
  list(APPEND GUI_PLATFORM_LIBS
    "-framework Foundation"
    "-framework CoreFoundation"
    "-framework CoreVideo"
    "-framework IOSurface"
    "-framework Metal"
  )
elseif (UNIX)
  find_package(Vulkan REQUIRED)
  find_package(OpenGL REQUIRED)
  find_package(PNG REQUIRED)
  find_package(Threads REQUIRED)
  list(APPEND GUI_PLUGIN_SOURCES
    common/gpu_surface_ipc_linux.cc
    gz_gui_plugin/LinuxTextureBridge.cc
  )
  list(APPEND GUI_PLATFORM_LIBS
    Qt6::OpenGL
    Vulkan::Vulkan
    OpenGL::GL
  )
endif()

add_library(ExternalRendererGui SHARED ${GUI_PLUGIN_SOURCES})
target_include_directories(ExternalRendererGui PRIVATE
  "${COMMON_INCLUDE_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}/gz_gui_plugin"
)
target_link_libraries(ExternalRendererGui PRIVATE
  gz-gui::gz-gui
  gz-common::gz-common
  gz-math::gz-math
  gz-plugin::register
  zenohc::lib
  Qt6::Core
  Qt6::Gui
  Qt6::Quick
  Qt6::Qml
  Qt6::Widgets
  ${GUI_PLATFORM_LIBS}
)

# ---------------------------------------------------------------------------
# 3. Native Zenoh SHM + GPU Swapchain Bridge for Blender 5.x (.dylib / .so)
# ---------------------------------------------------------------------------
if (APPLE)
  add_library(gz_blender_bridge SHARED
    blender_bridge/gz_blender_bridge.mm
    blender_bridge/gz_blender_bridge_v2.cc
  )
  set_source_files_properties(
    blender_bridge/gz_blender_bridge.mm
    PROPERTIES
    COMPILE_FLAGS "-fobjc-arc -Wno-deprecated-declarations -Wno-nullability-completeness"
  )
  target_include_directories(gz_blender_bridge PRIVATE
    "${COMMON_INCLUDE_DIR}"
    $<TARGET_PROPERTY:gz-rendering::gz-rendering,INTERFACE_INCLUDE_DIRECTORIES>
  )
  target_link_libraries(gz_blender_bridge PRIVATE
    zenohc::lib
    "-framework Foundation"
    "-framework CoreFoundation"
    "-framework CoreGraphics"
    "-framework CoreVideo"
    "-framework ImageIO"
    "-framework UniformTypeIdentifiers"
    "-framework IOSurface"
    "-framework Metal"
  )
elseif (UNIX)
  add_library(gz_blender_bridge SHARED
    blender_bridge/gz_blender_bridge_linux.cc
    blender_bridge/gz_blender_bridge_v2.cc
    common/linux_surface_ipc_server.c
  )
  target_include_directories(gz_blender_bridge PRIVATE
    "${COMMON_INCLUDE_DIR}"
    $<TARGET_PROPERTY:gz-rendering::gz-rendering,INTERFACE_INCLUDE_DIRECTORIES>
  )
  target_link_libraries(gz_blender_bridge PRIVATE
    zenohc::lib
    Vulkan::Vulkan
    PNG::PNG
    Threads::Threads
    rt
  )
endif()

# ---------------------------------------------------------------------------
# 4. Wire Protocol v2 Reference External Renderer Server (Cross-Platform:
#    macOS Metal & Linux OpenGL/Vulkan + Universal Tier 1 CPU SHM Viewport Ring)
# ---------------------------------------------------------------------------
set(REMOTE_SERVER_PLATFORM_LIBS "")
if (UNIX AND NOT APPLE)
  list(APPEND REMOTE_SERVER_PLATFORM_LIBS rt)
endif()

add_executable(gz_remote_ogre2_server
  remote_server/main.cc
  remote_server/RemoteOgre2Server.hh
  remote_server/RemoteOgre2Server.cc
)
target_include_directories(gz_remote_ogre2_server PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/remote_server"
)
target_link_libraries(gz_remote_ogre2_server PRIVATE
  gz-rendering::gz-rendering
  gz-common::gz-common
  gz-common::graphics
  gz-math::gz-math
  zenohc::lib
  Threads::Threads
  ${REMOTE_SERVER_PLATFORM_LIBS}
)

add_executable(test_remote_ogre2_server
  remote_server/test_remote_ogre2_server.cc
)
target_link_libraries(test_remote_ogre2_server PRIVATE
  gz-rendering::gz-rendering
  gz-common::gz-common
  gz-common::graphics
  gz-math::gz-math
  zenohc::lib
  Threads::Threads
  ${REMOTE_SERVER_PLATFORM_LIBS}
)

# ---------------------------------------------------------------------------
# 5. Native Google Filament Wire Protocol v2 External Renderer Server
#    Supports BOTH:
#      (a) Pixi / conda-forge Filament (`filament` + `filament-gltfio` packages
#          providing FilamentConfig.cmake + shared libs + libuberarchive.a + matc)
#      (b) Static source-built Filament SDK (`FILAMENT_ROOT` or workspace
#          `scratch/filament-install` with `lib/<arch>/*.a` + `bin/matc`)
#    Gracefully skipped if neither SDK nor filament_renderer sources are found.
# ---------------------------------------------------------------------------
option(GZ_EXT_STAGE_EMBEDDED_LIBS
  "Stage embedded renderer shared libraries into workspace install/lib on build" ON)

set(_FILAMENT_DEFAULT_ROOT "")
if (DEFINED ENV{FILAMENT_ROOT} AND NOT "$ENV{FILAMENT_ROOT}" STREQUAL "")
  set(_FILAMENT_DEFAULT_ROOT "$ENV{FILAMENT_ROOT}")
endif()
set(FILAMENT_ROOT "${_FILAMENT_DEFAULT_ROOT}" CACHE PATH
  "Optional Google Filament C++ SDK install prefix (empty = auto-detect Pixi/conda-forge Filament, then workspace scratch/filament-install)")

set(_FILAMENT_MODE "")
set(_FILAMENT_PREFIX "")
set(_FILAMENT_INCLUDE_DIR "")
set(_FILAMENT_MATC "")
set(_FILAMENT_LINK_LIBS "")
set(_FILAMENT_RPATH_DIR "")
set(_FILAMENT_HAS_IBLPREFILTER 0)
set(_FILAMENT_HAS_JIT_SHADERS 0)
set(_FILAMENT_HAS_STB 0)

if (EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/filament_renderer/main.cc")
  # Priority 1: Explicit FILAMENT_ROOT (either conda-forge prefix or static SDK)
  if (FILAMENT_ROOT AND NOT "${FILAMENT_ROOT}" STREQUAL "")
    if (EXISTS "${FILAMENT_ROOT}/lib/cmake/Filament/FilamentConfig.cmake")
      find_package(Filament CONFIG QUIET NO_DEFAULT_PATH
        PATHS "${FILAMENT_ROOT}/lib/cmake/Filament")
      if (Filament_FOUND
          AND TARGET Filament::filament
          AND TARGET Filament::gltfio_core
          AND TARGET Filament::uberarchive
          AND TARGET Filament::matc)
        set(_FILAMENT_MODE "CONFIG")
        set(_FILAMENT_PREFIX "${FILAMENT_ROOT}")
      endif()
    elseif (EXISTS "${FILAMENT_ROOT}/include/filament/Engine.h"
            AND EXISTS "${FILAMENT_ROOT}/bin/matc")
      set(_FILAMENT_MODE "STATIC")
      set(_FILAMENT_PREFIX "${FILAMENT_ROOT}")
    endif()
  endif()

  # Priority 2: Auto-detect Pixi / conda-forge FilamentConfig.cmake via CMAKE_PREFIX_PATH
  if (NOT _FILAMENT_MODE AND (NOT FILAMENT_ROOT OR "${FILAMENT_ROOT}" STREQUAL ""))
    find_package(Filament CONFIG QUIET)
    if (Filament_FOUND AND TARGET Filament::filament AND TARGET Filament::matc)
      if (TARGET Filament::gltfio_core AND TARGET Filament::uberarchive)
        set(_FILAMENT_MODE "CONFIG")
        get_filename_component(_FILAMENT_PREFIX "${Filament_DIR}/../../.." ABSOLUTE)
      else()
        message(STATUS
          "Found Filament CMake package at ${Filament_DIR}, but filament-gltfio "
          "(Filament::gltfio_core + Filament::uberarchive) is missing — install "
          "`filament-gltfio` in Pixi/conda or set FILAMENT_ROOT to a full SDK.")
      endif()
    endif()
  endif()

  # Priority 3: Fallback to workspace scratch/filament-install static SDK
  if (NOT _FILAMENT_MODE AND (NOT FILAMENT_ROOT OR "${FILAMENT_ROOT}" STREQUAL ""))
    set(_FILAMENT_SCRATCH_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../scratch/filament-install")
    if (EXISTS "${_FILAMENT_SCRATCH_ROOT}/include/filament/Engine.h"
        AND EXISTS "${_FILAMENT_SCRATCH_ROOT}/bin/matc")
      set(_FILAMENT_MODE "STATIC")
      set(_FILAMENT_PREFIX "${_FILAMENT_SCRATCH_ROOT}")
    endif()
  endif()
endif()

if (_FILAMENT_MODE STREQUAL "CONFIG")
  get_target_property(_FILAMENT_MATC Filament::matc IMPORTED_LOCATION)
  get_target_property(_FILAMENT_INCLUDE_DIR Filament::filament INTERFACE_INCLUDE_DIRECTORIES)
  set(_FILAMENT_RPATH_DIR "${_FILAMENT_PREFIX}/lib")
  if (EXISTS "${_FILAMENT_INCLUDE_DIR}/filament-iblprefilter/IBLPrefilterContext.h")
    set(_FILAMENT_HAS_IBLPREFILTER 1)
  endif()
  set(_FILAMENT_LINK_LIBS
    Filament::gltfio_core
    Filament::uberarchive
    Filament::filament
    Filament::backend
    Filament::geometry
    Filament::utils
    Filament::filabridge
    Filament::filaflat
    Filament::ktxreader
    Filament::image
  )
  if (APPLE)
    list(APPEND _FILAMENT_LINK_LIBS
      objc
      "-framework Cocoa"
      "-framework QuartzCore"
      "-framework Metal"
      "-framework CoreVideo"
      "-framework Foundation"
    )
  else()
    list(APPEND _FILAMENT_LINK_LIBS
      ${CMAKE_DL_LIBS}
      rt
    )
  endif()
  message(STATUS
    "Found Pixi/conda-forge Google Filament SDK at ${_FILAMENT_PREFIX} "
    "(shared libs + gltfio_core + uberarchive + matc; "
    "iblprefilter=${_FILAMENT_HAS_IBLPREFILTER}, jit=${_FILAMENT_HAS_JIT_SHADERS}, "
    "stb=${_FILAMENT_HAS_STB}) — enabling gz_remote_filament_server")
elseif (_FILAMENT_MODE STREQUAL "STATIC")
  set(_FILAMENT_MATC "${_FILAMENT_PREFIX}/bin/matc")
  set(_FILAMENT_INCLUDE_DIR "${_FILAMENT_PREFIX}/include")
  file(GLOB FILAMENT_ARCHIVES "${_FILAMENT_PREFIX}/lib/${CMAKE_SYSTEM_PROCESSOR}/*.a")
  if (NOT FILAMENT_ARCHIVES)
    file(GLOB FILAMENT_ARCHIVES "${_FILAMENT_PREFIX}/lib/*/*.a")
  endif()
  if (NOT FILAMENT_ARCHIVES)
    file(GLOB FILAMENT_ARCHIVES "${_FILAMENT_PREFIX}/lib/*.a")
  endif()
  if (EXISTS "${_FILAMENT_INCLUDE_DIR}/filament-iblprefilter/IBLPrefilterContext.h")
    set(_FILAMENT_HAS_IBLPREFILTER 1)
  endif()
  if ("${FILAMENT_ARCHIVES}" MATCHES "libgltfio\\.a" AND "${FILAMENT_ARCHIVES}" MATCHES "libfilamat\\.a")
    set(_FILAMENT_HAS_JIT_SHADERS 1)
  endif()
  if ("${FILAMENT_ARCHIVES}" MATCHES "libstb\\.a")
    set(_FILAMENT_HAS_STB 1)
  endif()
  if (APPLE)
    set(_FILAMENT_LINK_LIBS
      ${FILAMENT_ARCHIVES}
      objc
      "-framework Cocoa"
      "-framework QuartzCore"
      "-framework Metal"
      "-framework CoreVideo"
      "-framework Foundation"
    )
  else()
    set(_FILAMENT_LINK_LIBS
      -Wl,--start-group ${FILAMENT_ARCHIVES} -Wl,--end-group
      ${CMAKE_DL_LIBS}
      rt
    )
  endif()
  message(STATUS
    "Found static Google Filament SDK at ${_FILAMENT_PREFIX} "
    "(iblprefilter=${_FILAMENT_HAS_IBLPREFILTER}, jit=${_FILAMENT_HAS_JIT_SHADERS}, "
    "stb=${_FILAMENT_HAS_STB}) — enabling gz_remote_filament_server")
endif()

if (_FILAMENT_MODE)
  set(FILAMENT_MATC "${_FILAMENT_MATC}")
  set(FILAMENT_MATERIALS_OUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/filament_materials")
  file(MAKE_DIRECTORY "${FILAMENT_MATERIALS_OUT_DIR}")

  file(GLOB FILAMENT_MAT_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/filament_renderer/materials/*.mat")

  set(FILAMENT_COMPILED_MATERIALS "")
  foreach(_mat ${FILAMENT_MAT_SOURCES})
    get_filename_component(_mat_name "${_mat}" NAME_WE)
    set(_mat_out "${FILAMENT_MATERIALS_OUT_DIR}/${_mat_name}.filamat")
    if (APPLE)
      add_custom_command(
        OUTPUT "${_mat_out}"
        COMMAND "${FILAMENT_MATC}" --platform=desktop --api=metal --optimize-size
                -o "${_mat_out}" "${_mat}"
        DEPENDS "${_mat}" "${FILAMENT_MATC}"
        COMMENT "Compiling Filament material ${_mat_name}.mat (Metal)"
      )
    else()
      add_custom_command(
        OUTPUT "${_mat_out}"
        COMMAND "${FILAMENT_MATC}" --platform=desktop --api=opengl --api=vulkan --optimize-size
                -o "${_mat_out}" "${_mat}"
        DEPENDS "${_mat}" "${FILAMENT_MATC}"
        COMMENT "Compiling Filament material ${_mat_name}.mat (OpenGL/Vulkan)"
      )
    endif()
    list(APPEND FILAMENT_COMPILED_MATERIALS "${_mat_out}")
  endforeach()

  add_custom_target(gz_remote_filament_materials DEPENDS ${FILAMENT_COMPILED_MATERIALS})

  if (APPLE)
    set(_FILAMENT_RPATH_ORIGIN "@loader_path")
  else()
    set(_FILAMENT_RPATH_ORIGIN "$ORIGIN")
  endif()
  set(_FILAMENT_INSTALL_RPATHS "${_FILAMENT_RPATH_ORIGIN}")
  if (_FILAMENT_RPATH_DIR)
    list(APPEND _FILAMENT_INSTALL_RPATHS "${_FILAMENT_RPATH_DIR}")
  endif()
  if (DEFINED ENV{CONDA_PREFIX} AND NOT "$ENV{CONDA_PREFIX}" STREQUAL "")
    list(APPEND _FILAMENT_INSTALL_RPATHS "$ENV{CONDA_PREFIX}/lib")
  endif()
  list(APPEND _FILAMENT_INSTALL_RPATHS
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../install/lib"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../.pixi/envs/default/lib"
  )
  list(REMOVE_DUPLICATES _FILAMENT_INSTALL_RPATHS)

  # Avoid duplicate -rpath warnings when Conda's LDFLAGS already passes -Wl,-rpath,$CONDA_PREFIX/lib
  set(_FILAMENT_BUILD_RPATHS "")
  set(_ENV_LDFLAGS "$ENV{LDFLAGS}")
  foreach(_rp ${_FILAMENT_INSTALL_RPATHS})
    string(FIND "${_ENV_LDFLAGS}" "${_rp}" _rp_in_ldflags)
    if (_rp_in_ldflags EQUAL -1)
      list(APPEND _FILAMENT_BUILD_RPATHS "${_rp}")
    endif()
  endforeach()

  set(_FILAMENT_COMPILE_DEFS
    FILAMENT_MATERIALS_DIR="${FILAMENT_MATERIALS_OUT_DIR}"
    GZ_FILAMENT_HAS_IBLPREFILTER=${_FILAMENT_HAS_IBLPREFILTER}
    GZ_FILAMENT_HAS_JIT_SHADERS=${_FILAMENT_HAS_JIT_SHADERS}
    GZ_FILAMENT_HAS_STB=${_FILAMENT_HAS_STB}
  )

  add_library(gz_filament_core_obj OBJECT
    filament_renderer/BvhRaytracer.hh
    filament_renderer/BvhRaytracer.cc
    filament_renderer/FilamentSceneEngine.hh
    filament_renderer/FilamentSceneEngine.cc
    filament_renderer/RemoteFilamentServer.hh
    filament_renderer/RemoteFilamentServer.cc
  )
  add_dependencies(gz_filament_core_obj gz_remote_filament_materials)
  set_target_properties(gz_filament_core_obj PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON
  )
  target_compile_features(gz_filament_core_obj PRIVATE cxx_std_20)
  target_compile_definitions(gz_filament_core_obj PRIVATE ${_FILAMENT_COMPILE_DEFS})
  target_include_directories(gz_filament_core_obj PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/filament_renderer"
    $<TARGET_PROPERTY:gz-rendering::gz-rendering,INTERFACE_INCLUDE_DIRECTORIES>
  )
  target_include_directories(gz_filament_core_obj SYSTEM PRIVATE
    "${_FILAMENT_INCLUDE_DIR}"
  )
  if (APPLE)
    target_compile_options(gz_filament_core_obj PRIVATE -Wno-nullability-extension)
  endif()
  target_link_libraries(gz_filament_core_obj PRIVATE
    gz-common::gz-common
    gz-common::graphics
    gz-math::gz-math
    zenohc::lib
    Threads::Threads
  )

  add_executable(gz_remote_filament_server
    filament_renderer/main.cc
    $<TARGET_OBJECTS:gz_filament_core_obj>
  )
  add_dependencies(gz_remote_filament_server gz_remote_filament_materials)
  set_target_properties(gz_remote_filament_server PROPERTIES
    BUILD_RPATH "${_FILAMENT_BUILD_RPATHS}"
    INSTALL_RPATH "${_FILAMENT_INSTALL_RPATHS}"
  )
  target_compile_features(gz_remote_filament_server PRIVATE cxx_std_20)
  target_compile_definitions(gz_remote_filament_server PRIVATE ${_FILAMENT_COMPILE_DEFS})
  target_include_directories(gz_remote_filament_server PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/filament_renderer"
    $<TARGET_PROPERTY:gz-rendering::gz-rendering,INTERFACE_INCLUDE_DIRECTORIES>
  )
  target_include_directories(gz_remote_filament_server SYSTEM PRIVATE
    "${_FILAMENT_INCLUDE_DIR}"
  )
  if (APPLE)
    target_compile_options(gz_remote_filament_server PRIVATE -Wno-nullability-extension)
  endif()
  target_link_libraries(gz_remote_filament_server PRIVATE
    ${_FILAMENT_LINK_LIBS}
    gz-common::gz-common
    gz-common::graphics
    gz-math::gz-math
    zenohc::lib
    Threads::Threads
  )

  # -------------------------------------------------------------------------
  # 5b. Intra-Process Embedded Filament Plugin (libgz_embedded_filament)
  #     Hides all internal Filament symbols so zero symbol clashes occur when
  #     dlopen'd inside gz-sim alongside Ogre2/Qt/etc.
  # -------------------------------------------------------------------------
  if (EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/filament_renderer/EmbeddedFilamentEntry.cc")
    message(STATUS "Enabling intra-process embedded Filament library: gz_embedded_filament")
    add_library(gz_embedded_filament SHARED
      filament_renderer/EmbeddedFilamentEntry.cc
      $<TARGET_OBJECTS:gz_filament_core_obj>
    )
    add_dependencies(gz_embedded_filament gz_remote_filament_materials)
    set_target_properties(gz_embedded_filament PROPERTIES
      CXX_VISIBILITY_PRESET hidden
      VISIBILITY_INLINES_HIDDEN ON
      BUILD_RPATH "${_FILAMENT_BUILD_RPATHS}"
      INSTALL_RPATH "${_FILAMENT_INSTALL_RPATHS}"
    )
    target_compile_features(gz_embedded_filament PRIVATE cxx_std_20)
    target_compile_definitions(gz_embedded_filament PRIVATE
      ${_FILAMENT_COMPILE_DEFS}
      GZ_EMBEDDED_FILAMENT_PLUGIN=1
    )
    target_include_directories(gz_embedded_filament PRIVATE
      "${CMAKE_CURRENT_SOURCE_DIR}/filament_renderer"
      $<TARGET_PROPERTY:gz-rendering::gz-rendering,INTERFACE_INCLUDE_DIRECTORIES>
    )
    target_include_directories(gz_embedded_filament SYSTEM PRIVATE
      "${_FILAMENT_INCLUDE_DIR}"
    )
    if (APPLE)
      target_compile_options(gz_embedded_filament PRIVATE -Wno-nullability-extension)
      target_link_options(gz_embedded_filament PRIVATE
        "-Wl,-exported_symbol,_gz_embedded_renderer_get_api"
      )
    else()
      set(_EMBED_VERSION_SCRIPT "${CMAKE_CURRENT_BINARY_DIR}/gz_embedded_filament.map")
      file(WRITE "${_EMBED_VERSION_SCRIPT}"
        "{\n  global:\n    gz_embedded_renderer_get_api;\n  local:\n    *;\n};\n"
      )
      target_link_options(gz_embedded_filament PRIVATE
        "-Wl,--exclude-libs,ALL"
        "-Wl,--version-script=${_EMBED_VERSION_SCRIPT}"
      )
    endif()
    target_link_libraries(gz_embedded_filament PRIVATE
      ${_FILAMENT_LINK_LIBS}
      gz-common::gz-common
      gz-common::graphics
      gz-math::gz-math
      zenohc::lib
      Threads::Threads
    )
    set(_WS_INSTALL_LIB "${CMAKE_CURRENT_SOURCE_DIR}/../../../install/lib")
    if (GZ_EXT_STAGE_EMBEDDED_LIBS AND EXISTS "${_WS_INSTALL_LIB}")
      add_custom_command(TARGET gz_embedded_filament POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
          "$<TARGET_FILE:gz_embedded_filament>"
          "${_WS_INSTALL_LIB}/$<TARGET_FILE_NAME:gz_embedded_filament>"
        COMMENT "Staging $<TARGET_FILE_NAME:gz_embedded_filament> into ${_WS_INSTALL_LIB}"
      )
    endif()
    install(TARGETS gz_embedded_filament LIBRARY DESTINATION lib)
  else()
    message(STATUS "Skipping gz_embedded_filament (filament_renderer/EmbeddedFilamentEntry.cc not found yet)")
  endif()
else()
  message(STATUS
    "Skipping gz_remote_filament_server (no Pixi/conda-forge Filament package "
    "or static SDK at FILAMENT_ROOT='${FILAMENT_ROOT}' / scratch/filament-install found)")
endif()
