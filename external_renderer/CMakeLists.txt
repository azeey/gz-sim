cmake_minimum_required(VERSION 3.22.1 FATAL_ERROR)
project(gz_external_renderer LANGUAGES C CXX)

if (APPLE)
  enable_language(OBJCXX)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

# Allow running cmake directly against rotary's install/ and .pixi/envs/default/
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
# 4. End-to-End Cross-Process GPU Swapchain + Zenoh SHM Consumer Verification Test
# ---------------------------------------------------------------------------
if (APPLE)
  add_executable(test_gpu_ipc_consumer
    tests/test_gpu_ipc_consumer.mm
    common/gpu_surface_ipc_macos.mm
  )
  set_source_files_properties(
    tests/test_gpu_ipc_consumer.mm
    common/gpu_surface_ipc_macos.mm
    PROPERTIES
    COMPILE_FLAGS "-fobjc-arc -Wno-deprecated-declarations -Wno-nullability-completeness"
  )
  target_include_directories(test_gpu_ipc_consumer PRIVATE "${COMMON_INCLUDE_DIR}")
  target_link_libraries(test_gpu_ipc_consumer PRIVATE
    zenohc::lib
    ${GUI_PLATFORM_LIBS}
  )
elseif (UNIX)
  find_library(EGL_LIBRARY NAMES EGL REQUIRED)
  add_executable(test_gpu_ipc_consumer
    tests/test_gpu_ipc_consumer_linux.cc
    common/gpu_surface_ipc_linux.cc
  )
  target_include_directories(test_gpu_ipc_consumer PRIVATE "${COMMON_INCLUDE_DIR}")
  target_link_libraries(test_gpu_ipc_consumer PRIVATE
    zenohc::lib
    ${EGL_LIBRARY}
    OpenGL::GL
    PNG::PNG
    Threads::Threads
  )

  # ---------------------------------------------------------------------------
  # 5. Standalone External Ogre2 Renderer (gz-rendering + Vulkan->GL zero-copy)
  # ---------------------------------------------------------------------------
  add_executable(gz_ogre2_renderer
    ogre2_renderer/main.cc
    ogre2_renderer/Ogre2ExternalRenderer.cc
    ogre2_renderer/VulkanGlSwapchain.cc
    common/linux_surface_ipc_server.c
  )
  target_include_directories(gz_ogre2_renderer PRIVATE
    "${COMMON_INCLUDE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/ogre2_renderer"
  )
  target_link_libraries(gz_ogre2_renderer PRIVATE
    gz-rendering::gz-rendering
    gz-common::gz-common
    gz-common::graphics
    gz-math::gz-math
    zenohc::lib
    Vulkan::Vulkan
    OpenGL::GL
    OpenGL::GLX
    ${EGL_LIBRARY}
    PNG::PNG
    Threads::Threads
  )
endif()

# ---------------------------------------------------------------------------
# 6. Wire Protocol v2 Reference External Renderer Server (Cross-Platform:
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
# 7. Native Google Filament Wire Protocol v2 External Renderer Server
#    (Optional: auto-detects FILAMENT_ROOT or workspace scratch/filament-install;
#    gracefully skipped if Filament SDK or filament_renderer sources are absent)
# ---------------------------------------------------------------------------
if (DEFINED ENV{FILAMENT_ROOT} AND NOT "$ENV{FILAMENT_ROOT}" STREQUAL "")
  set(_FILAMENT_DEFAULT_ROOT "$ENV{FILAMENT_ROOT}")
else()
  set(_FILAMENT_DEFAULT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../scratch/filament-install")
endif()
set(FILAMENT_ROOT "${_FILAMENT_DEFAULT_ROOT}" CACHE PATH
  "Google Filament C++ SDK install prefix for gz_remote_filament_server")

if (FILAMENT_ROOT
    AND EXISTS "${FILAMENT_ROOT}/include/filament/Engine.h"
    AND EXISTS "${FILAMENT_ROOT}/bin/matc"
    AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/filament_renderer/main.cc")
  message(STATUS "Found Google Filament SDK at ${FILAMENT_ROOT} — enabling gz_remote_filament_server")

  set(FILAMENT_MATC "${FILAMENT_ROOT}/bin/matc")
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

  file(GLOB FILAMENT_ARCHIVES "${FILAMENT_ROOT}/lib/${CMAKE_SYSTEM_PROCESSOR}/*.a")
  if (NOT FILAMENT_ARCHIVES)
    file(GLOB FILAMENT_ARCHIVES "${FILAMENT_ROOT}/lib/*/*.a")
  endif()

  if (APPLE)
    set(FILAMENT_LINK_LIBS
      ${FILAMENT_ARCHIVES}
      objc
      "-framework Cocoa"
      "-framework QuartzCore"
      "-framework Metal"
      "-framework CoreVideo"
      "-framework Foundation"
    )
  else()
    set(FILAMENT_LINK_LIBS
      -Wl,--start-group ${FILAMENT_ARCHIVES} -Wl,--end-group
      ${CMAKE_DL_LIBS}
      rt
    )
  endif()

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
  target_compile_definitions(gz_filament_core_obj PRIVATE
    FILAMENT_MATERIALS_DIR="${FILAMENT_MATERIALS_OUT_DIR}"
  )
  target_include_directories(gz_filament_core_obj PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/filament_renderer"
    $<TARGET_PROPERTY:gz-rendering::gz-rendering,INTERFACE_INCLUDE_DIRECTORIES>
  )
  target_include_directories(gz_filament_core_obj SYSTEM PRIVATE
    "${FILAMENT_ROOT}/include"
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
  target_compile_features(gz_remote_filament_server PRIVATE cxx_std_20)
  target_compile_definitions(gz_remote_filament_server PRIVATE
    FILAMENT_MATERIALS_DIR="${FILAMENT_MATERIALS_OUT_DIR}"
  )
  target_include_directories(gz_remote_filament_server PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/filament_renderer"
    $<TARGET_PROPERTY:gz-rendering::gz-rendering,INTERFACE_INCLUDE_DIRECTORIES>
  )
  target_include_directories(gz_remote_filament_server SYSTEM PRIVATE
    "${FILAMENT_ROOT}/include"
  )
  if (APPLE)
    target_compile_options(gz_remote_filament_server PRIVATE -Wno-nullability-extension)
  endif()
  target_link_libraries(gz_remote_filament_server PRIVATE
    ${FILAMENT_LINK_LIBS}
    gz-common::gz-common
    gz-common::graphics
    gz-math::gz-math
    zenohc::lib
    Threads::Threads
  )

  # -------------------------------------------------------------------------
  # 7b. Intra-Process Embedded Filament Plugin (libgz_embedded_filament)
  #     Hides all internal Filament static-archive symbols so zero symbol
  #     clashes occur when dlopen'd inside gz-sim alongside Ogre2/Qt/etc.
  # -------------------------------------------------------------------------
  if (EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/filament_renderer/EmbeddedFilamentEntry.cc")
    message(STATUS "Enabling intra-process embedded Filament library: gz_embedded_filament")
    add_library(gz_embedded_filament SHARED
      filament_renderer/EmbeddedFilamentEntry.cc
      $<TARGET_OBJECTS:gz_filament_core_obj>
    )
    add_dependencies(gz_embedded_filament gz_remote_filament_materials)
    if (APPLE)
      set(_EMBED_RPATH_ORIGIN "@loader_path")
    else()
      set(_EMBED_RPATH_ORIGIN "$ORIGIN")
    endif()
    set_target_properties(gz_embedded_filament PROPERTIES
      CXX_VISIBILITY_PRESET hidden
      VISIBILITY_INLINES_HIDDEN ON
      BUILD_RPATH "${_EMBED_RPATH_ORIGIN};${CMAKE_CURRENT_SOURCE_DIR}/../../../install/lib;${CMAKE_CURRENT_SOURCE_DIR}/../../../.pixi/envs/default/lib"
      INSTALL_RPATH "${_EMBED_RPATH_ORIGIN};${CMAKE_CURRENT_SOURCE_DIR}/../../../install/lib;${CMAKE_CURRENT_SOURCE_DIR}/../../../.pixi/envs/default/lib"
    )
    target_compile_features(gz_embedded_filament PRIVATE cxx_std_20)
    target_compile_definitions(gz_embedded_filament PRIVATE
      FILAMENT_MATERIALS_DIR="${FILAMENT_MATERIALS_OUT_DIR}"
      GZ_EMBEDDED_FILAMENT_PLUGIN=1
    )
    target_include_directories(gz_embedded_filament PRIVATE
      "${CMAKE_CURRENT_SOURCE_DIR}/filament_renderer"
      $<TARGET_PROPERTY:gz-rendering::gz-rendering,INTERFACE_INCLUDE_DIRECTORIES>
    )
    target_include_directories(gz_embedded_filament SYSTEM PRIVATE
      "${FILAMENT_ROOT}/include"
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
      ${FILAMENT_LINK_LIBS}
      gz-common::gz-common
      gz-common::graphics
      gz-math::gz-math
      zenohc::lib
      Threads::Threads
    )
    set(_WS_INSTALL_LIB "${CMAKE_CURRENT_SOURCE_DIR}/../../../install/lib")
    if (EXISTS "${_WS_INSTALL_LIB}")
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
  message(STATUS "Skipping gz_remote_filament_server (FILAMENT_ROOT='${FILAMENT_ROOT}' or filament_renderer/main.cc not found)")
endif()
