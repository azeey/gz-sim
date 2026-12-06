# Generates static-build Export.hh and config.hh headers (write-if-changed for fast incremental builds).

function(gz_wasm_write_if_changed full_path content)
  get_filename_component(parent_dir "${full_path}" DIRECTORY)
  file(MAKE_DIRECTORY "${parent_dir}")
  if(EXISTS "${full_path}")
    file(READ "${full_path}" _existing)
    if(_existing STREQUAL "${content}")
      return()
    endif()
  endif()
  file(WRITE "${full_path}" "${content}")
endfunction()

function(gz_wasm_write_export_header out_dir rel_path prefix)
  set(_content
"#ifndef ${prefix}_EXPORT_HH_\n"
"#define ${prefix}_EXPORT_HH_\n"
"#ifndef ${prefix}_VISIBLE\n"
"#define ${prefix}_VISIBLE\n"
"#endif\n"
"#ifndef ${prefix}_HIDDEN\n"
"#define ${prefix}_HIDDEN\n"
"#endif\n"
"#ifndef GZ_DEPRECATED_ALL_VERSIONS\n"
"#define GZ_DEPRECATED_ALL_VERSIONS\n"
"#endif\n"
"#ifndef GZ_DEPRECATED\n"
"#define GZ_DEPRECATED(version)\n"
"#endif\n"
"#endif\n"
  )
  string(CONCAT _joined ${_content})
  gz_wasm_write_if_changed("${out_dir}/${rel_path}" "${_joined}")
endfunction()

function(gz_wasm_generate_headers gen_inc)
  gz_wasm_write_export_header("${gen_inc}" "gz/utils/Export.hh" "GZ_UTILS")
  gz_wasm_write_export_header("${gen_inc}" "gz/math/Export.hh" "GZ_MATH")
  gz_wasm_write_export_header("${gen_inc}" "sdf/Export.hh" "GZ_SDFORMAT")
  gz_wasm_write_export_header("${gen_inc}" "gz/plugin/Export.hh" "GZ_PLUGIN")
  gz_wasm_write_export_header("${gen_inc}" "gz/physics/Export.hh" "GZ_PHYSICS")
  gz_wasm_write_export_header("${gen_inc}" "gz/physics/mujoco-plugin/Export.hh" "GZ_PHYSICS_MUJOCO_PLUGIN")
  gz_wasm_write_export_header("${gen_inc}" "gz/rendering/Export.hh" "GZ_RENDERING")
  gz_wasm_write_export_header("${gen_inc}" "gz/rendering/remote/Export.hh" "GZ_RENDERING_REMOTE")

  gz_wasm_write_if_changed("${gen_inc}/gz/utils/config.hh"
"#ifndef GZ_UTILS_CONFIG_HH_
#define GZ_UTILS_CONFIG_HH_
#define GZ_UTILS_MAJOR_VERSION 5
#define GZ_UTILS_MINOR_VERSION 0
#define GZ_UTILS_PATCH_VERSION 0
#define GZ_UTILS_VERSION \"5.0\"
#define GZ_UTILS_VERSION_FULL \"5.0.0\"
#define GZ_UTILS_VERSION_NAMESPACE v5
#define GZ_UTILS_VERSION_HEADER \"Gazebo Utils 5.0\"
#endif
")

  gz_wasm_write_if_changed("${gen_inc}/gz/math/config.hh"
"#ifndef GZ_MATH_CONFIG_HH_
#define GZ_MATH_CONFIG_HH_
#define GZ_MATH_MAJOR_VERSION 10
#define GZ_MATH_MINOR_VERSION 0
#define GZ_MATH_PATCH_VERSION 0
#define GZ_MATH_VERSION \"10.0\"
#define GZ_MATH_VERSION_FULL \"10.0.0\"
#define GZ_MATH_VERSION_NAMESPACE v10
#define GZ_MATH_VERSION_HEADER \"Gazebo Math 10.0\"
#endif
")

  gz_wasm_write_if_changed("${gen_inc}/gz/math.hh"
"#ifndef GZ_MATH_UMBRELLA_HH_
#define GZ_MATH_UMBRELLA_HH_
#include <gz/math/config.hh>
#include <gz/math/Angle.hh>
#include <gz/math/AxisAlignedBox.hh>
#include <gz/math/Box.hh>
#include <gz/math/Capsule.hh>
#include <gz/math/Color.hh>
#include <gz/math/Cone.hh>
#include <gz/math/Cylinder.hh>
#include <gz/math/Ellipsoid.hh>
#include <gz/math/Helpers.hh>
#include <gz/math/Inertial.hh>
#include <gz/math/MassMatrix3.hh>
#include <gz/math/Matrix3.hh>
#include <gz/math/Matrix4.hh>
#include <gz/math/Matrix6.hh>
#include <gz/math/Plane.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Sphere.hh>
#include <gz/math/Vector2.hh>
#include <gz/math/Vector3.hh>
#include <gz/math/Vector4.hh>
#endif
")

  gz_wasm_write_if_changed("${gen_inc}/sdf/config.hh"
"#ifndef SDF_CONFIG_HH_
#define SDF_CONFIG_HH_
#define SDF_PROTOCOL_VERSION \"1.12\"
#define SDF_VERSION \"1.12\"
#define SDF_MAJOR_VERSION 17
#define SDF_MINOR_VERSION 0
#define SDF_PATCH_VERSION 0
#define SDF_MAJOR_VERSION_STR \"17\"
#define SDF_MINOR_VERSION_STR \"0\"
#define SDF_PATCH_VERSION_STR \"0\"
#define SDF_PKG_VERSION \"17.0\"
#define SDF_VERSION_FULL \"17.0.0\"
#define SDF_VERSION_NAMESPACE v17
#define SDF_VERSION_HEADER \"SDFormat 1.12\"
#define SDFORMAT_DISABLE_CONSOLE_LOGFILE 1
#endif
")

  gz_wasm_write_if_changed("${gen_inc}/gz/plugin/config.hh"
"#ifndef GZ_PLUGIN_CONFIG_HH_
#define GZ_PLUGIN_CONFIG_HH_
#define GZ_PLUGIN_MAJOR_VERSION 5
#define GZ_PLUGIN_MINOR_VERSION 0
#define GZ_PLUGIN_PATCH_VERSION 0
#define GZ_PLUGIN_VERSION \"5.0\"
#define GZ_PLUGIN_VERSION_FULL \"5.0.0\"
#define GZ_PLUGIN_VERSION_NAMESPACE v5
#define GZ_PLUGIN_VERSION_HEADER \"Gazebo Plugin 5.0\"
#endif
")

  gz_wasm_write_if_changed("${gen_inc}/gz/physics/config.hh"
"#ifndef GZ_PHYSICS_CONFIG_HH_
#define GZ_PHYSICS_CONFIG_HH_
#define GZ_PHYSICS_MAJOR_VERSION 10
#define GZ_PHYSICS_MINOR_VERSION 0
#define GZ_PHYSICS_PATCH_VERSION 0
#define GZ_PHYSICS_VERSION \"10.0\"
#define GZ_PHYSICS_VERSION_FULL \"10.0.0\"
#define GZ_PHYSICS_VERSION_NAMESPACE v10
#define GZ_PHYSICS_VERSION_HEADER \"Gazebo Physics 10.0\"
#endif
")

  gz_wasm_write_if_changed("${gen_inc}/gz/rendering/config.hh"
"#ifndef GZ_RENDERING_CONFIG_HH_
#define GZ_RENDERING_CONFIG_HH_
#define GZ_RENDERING_MAJOR_VERSION 11
#define GZ_RENDERING_MINOR_VERSION 0
#define GZ_RENDERING_PATCH_VERSION 0
#define GZ_RENDERING_VERSION \"11.0\"
#define GZ_RENDERING_VERSION_FULL \"11.0.0\"
#define GZ_RENDERING_VERSION_NAMESPACE v11
#define GZ_RENDERING_VERSION_HEADER \"Gazebo Rendering 11.0\"
#define GZ_RENDERING_HAVE_REMOTE 1
#define HAVE_REMOTE 1
#endif
")
endfunction()
