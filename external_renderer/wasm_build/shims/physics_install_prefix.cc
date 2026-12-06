#include <string>
#include <gz/physics/config.hh>
#include <gz/physics/InstallationDirectories.hh>

namespace gz
{
namespace physics
{
inline namespace GZ_PHYSICS_VERSION_NAMESPACE {
std::string getInstallPrefix()
{
  return "/wasm";
}
}
}
}
