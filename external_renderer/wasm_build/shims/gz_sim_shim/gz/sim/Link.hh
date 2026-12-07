#ifndef GZ_WASM_SIM_LINK_HH_
#define GZ_WASM_SIM_LINK_HH_

#include <optional>
#include <string>

#include <gz/sim/config.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE
{

class Link
{
  public: explicit Link(gz::sim::Entity _entity = kNullEntity)
    : entity(_entity) {}

  public: gz::sim::Entity Entity() const { return this->entity; }

  public: bool Valid(const EntityComponentManager &_ecm) const
  {
    return this->entity != kNullEntity &&
           _ecm.HasEntity(this->entity) &&
           _ecm.EntityHasComponentType<components::Link>(this->entity);
  }

  public: std::optional<std::string> Name(const EntityComponentManager &_ecm) const
  {
    const auto *n = _ecm.Component<components::Name>(this->entity);
    if (!n)
      return std::nullopt;
    return n->Data();
  }

  private: gz::sim::Entity entity{kNullEntity};
};

}  // namespace GZ_SIM_VERSION_NAMESPACE
}  // namespace sim
}  // namespace gz

#endif
