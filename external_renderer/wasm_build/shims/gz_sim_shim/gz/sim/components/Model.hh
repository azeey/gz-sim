#ifndef GZ_WASM_SIM_COMPONENTS_MODEL_HH_
#define GZ_WASM_SIM_COMPONENTS_MODEL_HH_

#include <gz/sim/components/Component.hh>

namespace gz { namespace sim { inline namespace GZ_SIM_VERSION_NAMESPACE { namespace components {
struct ModelTag {};
using Model = Component<NoData, ModelTag>;
}}}}

#endif
