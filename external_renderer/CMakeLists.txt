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
