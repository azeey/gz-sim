#ifndef GZ_WASM_SIM_COMPONENTS_PARENTENTITY_HH_
#define GZ_WASM_SIM_COMPONENTS_PARENTENTITY_HH_

#include <gz/sim/Entity.hh>
#include <gz/sim/components/Component.hh>

namespace gz { namespace sim { inline namespace GZ_SIM_VERSION_NAMESPACE { namespace components {
struct ParentEntityTag {};
using ParentEntity = Component<Entity, ParentEntityTag>;
}}}}

#endif
