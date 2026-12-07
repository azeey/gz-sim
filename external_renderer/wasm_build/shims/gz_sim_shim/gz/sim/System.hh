#ifndef GZ_WASM_SIM_SYSTEM_HH_
#define GZ_WASM_SIM_SYSTEM_HH_

#include <cstdint>
#include <memory>
#include <string_view>

#include <gz/common/Console.hh>
#include <gz/sim/config.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Export.hh>
#include <gz/sim/Types.hh>
#include <sdf/Element.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE
{

namespace systems {}

class System
{
  public: using PriorityType = int32_t;
  public: constexpr static PriorityType kDefaultPriority = 0;

  public: System() = default;
  public: virtual ~System() = default;
};

class ISystemConfigure
{
  public: virtual ~ISystemConfigure() = default;
  public: virtual void Configure(
      const Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf,
      EntityComponentManager &_ecm,
      EventManager &_eventMgr) = 0;
};

class ISystemReset
{
  public: virtual ~ISystemReset() = default;
  public: virtual void Reset(
      const UpdateInfo &_info,
      EntityComponentManager &_ecm) = 0;
};

class ISystemPreUpdate
{
  public: virtual ~ISystemPreUpdate() = default;
  public: virtual void PreUpdate(
      const UpdateInfo &_info,
      EntityComponentManager &_ecm) = 0;
};

class ISystemUpdate
{
  public: virtual ~ISystemUpdate() = default;
  public: virtual void Update(
      const UpdateInfo &_info,
      EntityComponentManager &_ecm) = 0;
};

class ISystemPostUpdate
{
  public: virtual ~ISystemPostUpdate() = default;
  public: virtual void PostUpdate(
      const UpdateInfo &_info,
      const EntityComponentManager &_ecm) = 0;
};

}  // namespace GZ_SIM_VERSION_NAMESPACE
}  // namespace sim
}  // namespace gz

#endif
