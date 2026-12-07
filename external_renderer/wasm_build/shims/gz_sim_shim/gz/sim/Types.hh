#ifndef GZ_WASM_SIM_TYPES_HH_
#define GZ_WASM_SIM_TYPES_HH_

#include <chrono>
#include <cstdint>
#include <functional>

#include <gz/sim/config.hh>
#include <gz/sim/Entity.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE
{

class EntityComponentManager;

struct UpdateInfo
{
  std::chrono::steady_clock::duration simTime{0};
  std::chrono::steady_clock::duration realTime{0};
  std::chrono::steady_clock::duration dt{0};
  uint64_t iterations{0};
  bool paused{true};
};

enum class ComponentState
{
  NoChange = 0,
  PeriodicChange = 1,
  OneTimeChange = 2
};

using ComponentTypeId = uint64_t;
static constexpr ComponentTypeId kComponentTypeIdInvalid = UINT64_MAX;

}  // namespace GZ_SIM_VERSION_NAMESPACE
}  // namespace sim
}  // namespace gz

#endif
