#ifndef GZ_WASM_SIM_COMPONENTS_POSE_HH_
#define GZ_WASM_SIM_COMPONENTS_POSE_HH_

#include <gz/math/Pose3.hh>
#include <gz/sim/components/Component.hh>

namespace gz { namespace sim { inline namespace GZ_SIM_VERSION_NAMESPACE { namespace components {
struct PoseTag {};
using Pose = Component<gz::math::Pose3d, PoseTag>;
}}}}

#endif
