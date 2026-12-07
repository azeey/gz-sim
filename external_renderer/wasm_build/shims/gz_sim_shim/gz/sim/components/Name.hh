#ifndef GZ_WASM_SIM_COMPONENTS_NAME_HH_
#define GZ_WASM_SIM_COMPONENTS_NAME_HH_

#include <string>
#include <gz/sim/components/Component.hh>

namespace gz { namespace sim { inline namespace GZ_SIM_VERSION_NAMESPACE { namespace components {
struct NameTag {};
using Name = Component<std::string, NameTag>;
}}}}

#endif
