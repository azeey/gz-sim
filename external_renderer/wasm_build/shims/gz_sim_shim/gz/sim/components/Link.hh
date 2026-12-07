#ifndef GZ_WASM_SIM_COMPONENTS_LINK_HH_
#define GZ_WASM_SIM_COMPONENTS_LINK_HH_

#include <gz/sim/components/Component.hh>

namespace gz { namespace sim { inline namespace GZ_SIM_VERSION_NAMESPACE { namespace components {
struct LinkTag {};
using Link = Component<NoData, LinkTag>;
}}}}

#endif
