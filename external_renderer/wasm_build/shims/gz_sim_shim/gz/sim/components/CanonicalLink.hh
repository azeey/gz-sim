#ifndef GZ_WASM_SIM_COMPONENTS_CANONICALLINK_HH_
#define GZ_WASM_SIM_COMPONENTS_CANONICALLINK_HH_

#include <gz/sim/components/Component.hh>

namespace gz { namespace sim { inline namespace GZ_SIM_VERSION_NAMESPACE { namespace components {
struct CanonicalLinkTag {};
using CanonicalLink = Component<NoData, CanonicalLinkTag>;
}}}}

#endif
