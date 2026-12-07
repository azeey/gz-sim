#ifndef GZ_WASM_SIM_MODEL_HH_
#define GZ_WASM_SIM_MODEL_HH_

#include <string>
#include <vector>

#include <gz/sim/config.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE
{

class Model
{
  public: explicit Model(gz::sim::Entity _entity = kNullEntity)
    : entity(_entity) {}

  public: gz::sim::Entity Entity() const { return this->entity; }

  public: bool Valid(const EntityComponentManager &_ecm) const
  {
    return this->entity != kNullEntity &&
           _ecm.HasEntity(this->entity) &&
           _ecm.EntityHasComponentType<components::Model>(this->entity);
  }

  public: std::string Name(const EntityComponentManager &_ecm) const
  {
    const auto *n = _ecm.Component<components::Name>(this->entity);
    return n ? n->Data() : "";
  }

  public: gz::sim::Entity JointByName(
      const EntityComponentManager &_ecm, const std::string &_name) const
  {
    auto joints = _ecm.ChildrenByComponents(
        this->entity, components::Joint(), components::Name(_name));
    return joints.empty() ? kNullEntity : joints.front();
  }

  public: gz::sim::Entity LinkByName(
      const EntityComponentManager &_ecm, const std::string &_name) const
  {
    auto links = _ecm.ChildrenByComponents(
        this->entity, components::Link(), components::Name(_name));
    return links.empty() ? kNullEntity : links.front();
  }

  public: std::vector<gz::sim::Entity> Joints(const EntityComponentManager &_ecm) const
  {
    return _ecm.ChildrenByComponents(this->entity, components::Joint());
  }

  public: std::vector<gz::sim::Entity> Links(const EntityComponentManager &_ecm) const
  {
    return _ecm.ChildrenByComponents(this->entity, components::Link());
  }

  private: gz::sim::Entity entity{kNullEntity};
};

}  // namespace GZ_SIM_VERSION_NAMESPACE
}  // namespace sim
}  // namespace gz

#endif
