#ifndef GZ_WASM_SIM_COMPONENTS_NAMESPACE_HH_
#define GZ_WASM_SIM_COMPONENTS_NAMESPACE_HH_

#include <string>
#include <gz/sim/components/Component.hh>

namespace gz { namespace sim { inline namespace GZ_SIM_VERSION_NAMESPACE { namespace components {
struct NamespaceTag {};
using Namespace = Component<std::string, NamespaceTag>;
}}}}

#endif
