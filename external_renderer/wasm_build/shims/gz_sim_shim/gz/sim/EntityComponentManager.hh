#ifndef GZ_WASM_SIM_ENTITYCOMPONENTMANAGER_HH_
#define GZ_WASM_SIM_ENTITYCOMPONENTMANAGER_HH_

#include <algorithm>
#include <cstdint>
#include <memory>
#include <type_traits>
#include <typeindex>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <gz/sim/config.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/Types.hh>
#include <gz/sim/components/Component.hh>
#include <gz/sim/components/ParentEntity.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE
{

/// \brief Lightweight header-compatible EntityComponentManager for compiling
/// unmodified upstream Gazebo system plugins into WebAssembly.
class EntityComponentManager
{
  public: EntityComponentManager() = default;

  public: void Clear()
  {
    this->entities.clear();
    this->components.clear();
    this->children.clear();
    this->nextEntityId = 1;
  }

  public: Entity CreateEntity()
  {
    while (this->entities.count(this->nextEntityId) > 0 || this->nextEntityId == kNullEntity)
      ++this->nextEntityId;
    const Entity id = this->nextEntityId++;
    this->entities.insert(id);
    return id;
  }

  public: bool CreateEntityWithId(Entity _id)
  {
    if (_id == kNullEntity)
      return false;
    this->entities.insert(_id);
    if (_id >= this->nextEntityId)
      this->nextEntityId = _id + 1;
    return true;
  }

  public: bool HasEntity(Entity _entity) const
  {
    return this->entities.count(_entity) > 0;
  }

  public: void SetParentEntity(Entity _child, Entity _parent)
  {
    if (!this->HasEntity(_child))
      return;
    const Entity oldParent = this->ParentEntity(_child);
    if (oldParent != kNullEntity && oldParent != _parent)
    {
      auto it = this->children.find(oldParent);
      if (it != this->children.end())
      {
        auto &vec = it->second;
        vec.erase(std::remove(vec.begin(), vec.end(), _child), vec.end());
      }
    }
    this->SetComponentData<components::ParentEntity>(_child, _parent);
    if (_parent != kNullEntity)
    {
      auto &vec = this->children[_parent];
      if (std::find(vec.begin(), vec.end(), _child) == vec.end())
        vec.push_back(_child);
    }
  }

  public: Entity ParentEntity(Entity _entity) const
  {
    const auto *p = this->Component<components::ParentEntity>(_entity);
    return p ? p->Data() : kNullEntity;
  }

  public: template <typename CompT>
  CompT *Component(Entity _entity)
  {
    auto eit = this->components.find(_entity);
    if (eit == this->components.end())
      return nullptr;
    auto cit = eit->second.find(std::type_index(typeid(CompT)));
    if (cit == eit->second.end())
      return nullptr;
    return static_cast<CompT *>(cit->second.get());
  }

  public: template <typename CompT>
  const CompT *Component(Entity _entity) const
  {
    auto eit = this->components.find(_entity);
    if (eit == this->components.end())
      return nullptr;
    auto cit = eit->second.find(std::type_index(typeid(CompT)));
    if (cit == eit->second.end())
      return nullptr;
    return static_cast<const CompT *>(cit->second.get());
  }

  public: template <typename CompT>
  const typename CompT::Type *ComponentData(Entity _entity) const
  {
    const auto *c = this->Component<CompT>(_entity);
    return c ? &c->Data() : nullptr;
  }

  public: template <typename CompT>
  CompT *CreateComponent(Entity _entity, const CompT &_comp)
  {
    if (!this->HasEntity(_entity))
      return nullptr;
    auto ptr = std::make_unique<CompT>(_comp);
    CompT *raw = ptr.get();
    this->components[_entity][std::type_index(typeid(CompT))] = std::move(ptr);
    if constexpr (std::is_same_v<CompT, components::ParentEntity>)
    {
      const Entity parent = _comp.Data();
      if (parent != kNullEntity)
      {
        auto &vec = this->children[parent];
        if (std::find(vec.begin(), vec.end(), _entity) == vec.end())
          vec.push_back(_entity);
      }
    }
    return raw;
  }

  public: template <typename CompT>
  bool SetComponentData(Entity _entity, const typename CompT::Type &_data)
  {
    if (!this->HasEntity(_entity))
      return false;
    auto *existing = this->Component<CompT>(_entity);
    if (existing)
    {
      existing->Data() = _data;
      return true;
    }
    return this->CreateComponent<CompT>(_entity, CompT(_data)) != nullptr;
  }

  public: template <typename CompT>
  bool RemoveComponent(Entity _entity)
  {
    auto eit = this->components.find(_entity);
    if (eit == this->components.end())
      return false;
    return eit->second.erase(std::type_index(typeid(CompT))) > 0;
  }

  public: template <typename CompT>
  bool EntityHasComponentType(Entity _entity) const
  {
    return this->Component<CompT>(_entity) != nullptr;
  }

  public: template <typename... CompTs>
  std::vector<Entity> ChildrenByComponents(
      Entity _parent, const CompTs &..._comps) const
  {
    std::vector<Entity> result;
    auto it = this->children.find(_parent);
    if (it == this->children.end())
      return result;
    for (Entity child : it->second)
    {
      if (this->MatchesAll(child, _comps...))
        result.push_back(child);
    }
    return result;
  }

  public: template <typename... CompTs>
  Entity EntityByComponents(const CompTs &..._comps) const
  {
    for (Entity e : this->entities)
    {
      if (this->MatchesAll(e, _comps...))
        return e;
    }
    return kNullEntity;
  }

  private: template <typename CompT>
  bool MatchesOne(Entity _entity, const CompT &_query) const
  {
    const auto *c = this->Component<CompT>(_entity);
    if (!c)
      return false;
    if constexpr (std::is_same_v<typename CompT::Type, components::NoData>)
    {
      (void)_query;
      return true;
    }
    else
    {
      return c->Data() == _query.Data();
    }
  }

  private: template <typename... CompTs>
  bool MatchesAll(Entity _entity, const CompTs &..._comps) const
  {
    return (this->MatchesOne(_entity, _comps) && ...);
  }

  private: Entity nextEntityId{1};
  private: std::unordered_set<Entity> entities;
  private: std::unordered_map<
      Entity,
      std::unordered_map<std::type_index, std::unique_ptr<components::BaseComponent>>>
      components;
  private: std::unordered_map<Entity, std::vector<Entity>> children;
};

}  // namespace GZ_SIM_VERSION_NAMESPACE
}  // namespace sim
}  // namespace gz

#endif
