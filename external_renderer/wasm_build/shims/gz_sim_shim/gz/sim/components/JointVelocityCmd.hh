#ifndef GZ_WASM_SIM_COMPONENTS_JOINTVELOCITYCMD_HH_
#define GZ_WASM_SIM_COMPONENTS_JOINTVELOCITYCMD_HH_

#include <vector>
#include <gz/sim/components/Component.hh>

namespace gz { namespace sim { inline namespace GZ_SIM_VERSION_NAMESPACE { namespace components {
struct JointVelocityCmdTag {};
using JointVelocityCmd = Component<std::vector<double>, JointVelocityCmdTag>;
}}}}

#endif
