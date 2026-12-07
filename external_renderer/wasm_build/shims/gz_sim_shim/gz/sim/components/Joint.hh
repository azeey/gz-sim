#ifndef GZ_WASM_SIM_COMPONENTS_JOINT_HH_
#define GZ_WASM_SIM_COMPONENTS_JOINT_HH_

#include <gz/sim/components/Component.hh>

namespace gz { namespace sim { inline namespace GZ_SIM_VERSION_NAMESPACE { namespace components {
struct JointTag {};
using Joint = Component<NoData, JointTag>;
}}}}

#endif
