#ifndef GZ_WASM_SIM_COMPONENTS_JOINTPOSITION_HH_
#define GZ_WASM_SIM_COMPONENTS_JOINTPOSITION_HH_

#include <vector>
#include <gz/sim/components/Component.hh>

namespace gz { namespace sim { inline namespace GZ_SIM_VERSION_NAMESPACE { namespace components {
struct JointPositionTag {};
using JointPosition = Component<std::vector<double>, JointPositionTag>;
}}}}

#endif
