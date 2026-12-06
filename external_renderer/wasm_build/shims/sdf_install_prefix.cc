#include <string>
#include <sdf/config.hh>
#include <sdf/InstallationDirectories.hh>

namespace sdf
{
inline namespace SDF_VERSION_NAMESPACE {
std::string getInstallPrefix()
{
  return "/wasm";
}
}
}
