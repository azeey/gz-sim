#ifndef GZ_WASM_SIM_ENTITY_HH_
#define GZ_WASM_SIM_ENTITY_HH_

#include <cstdint>
#include <gz/sim/config.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE
{

using Entity = uint64_t;
constexpr Entity kNullEntity = 0;

}  // namespace GZ_SIM_VERSION_NAMESPACE
}  // namespace sim
}  // namespace gz

#endif
