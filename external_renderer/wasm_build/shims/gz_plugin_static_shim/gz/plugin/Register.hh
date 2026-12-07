#ifndef GZ_WASM_STATIC_PLUGIN_REGISTER_HH_
#define GZ_WASM_STATIC_PLUGIN_REGISTER_HH_

#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <vector>

#include <gz/sim/System.hh>

namespace gz
{
namespace sim
{
namespace wasm
{

/// \brief Static registry for unmodified upstream gz::sim::System plugins
/// compiled directly into gz_sim_worker.wasm without dlopen/dlsym.
class SystemPluginRegistry
{
  public: using FactoryFn = std::function<std::unique_ptr<gz::sim::System>()>;

  public: static SystemPluginRegistry &Instance()
  {
    static SystemPluginRegistry reg;
    return reg;
  }

  public: template <typename PluginClass>
  bool RegisterPlugin(const std::string &_className)
  {
    static_assert(std::is_base_of_v<gz::sim::System, PluginClass>,
        "Registered plugin must derive from gz::sim::System");
    auto factory = []() -> std::unique_ptr<gz::sim::System>
    {
      return std::make_unique<PluginClass>();
    };
    this->factories[_className] = factory;
    return true;
  }

  public: template <typename PluginClass, typename... Aliases>
  bool RegisterAliases(Aliases &&..._aliases)
  {
    static_assert(std::is_base_of_v<gz::sim::System, PluginClass>,
        "Registered plugin must derive from gz::sim::System");
    auto factory = []() -> std::unique_ptr<gz::sim::System>
    {
      return std::make_unique<PluginClass>();
    };
    std::vector<std::string> names{std::string(_aliases)...};
    for (const auto &alias : names)
    {
      this->factories[alias] = factory;
      if (this->canonicalAliases.find(alias) == this->canonicalAliases.end())
        this->canonicalAliases[alias] = alias;
    }
    return true;
  }

  public: static std::string NormalizeName(const std::string &_name)
  {
    std::string out = _name;
    const std::string oldPrefix = "ignition::gazebo::";
    if (out.rfind(oldPrefix, 0) == 0)
      out.replace(0, oldPrefix.size(), "gz::sim::");
    return out;
  }

  public: static std::string FilenameToCanonicalName(const std::string &_filename)
  {
    if (_filename.find("diff-drive") != std::string::npos)
      return "gz::sim::systems::DiffDrive";
    if (_filename.find("drive-to-pose-controller") != std::string::npos)
      return "gz::sim::systems::DriveToPoseController";
    return "";
  }

  public: std::unique_ptr<gz::sim::System> Create(
      const std::string &_name,
      const std::string &_filename,
      std::string *_resolvedNameOut = nullptr) const
  {
    const std::string norm = NormalizeName(_name);
    if (!norm.empty())
    {
      auto it = this->factories.find(norm);
      if (it != this->factories.end())
      {
        if (_resolvedNameOut)
          *_resolvedNameOut = norm;
        return it->second();
      }
      // Try matching unqualified class suffix (e.g. "DiffDrive")
      const size_t sep = norm.rfind("::");
      if (sep != std::string::npos)
      {
        const std::string suffix = norm.substr(sep + 2);
        auto sit = this->factories.find(suffix);
        if (sit != this->factories.end())
        {
          if (_resolvedNameOut)
            *_resolvedNameOut = norm;
          return sit->second();
        }
      }
    }

    const std::string fromFile = FilenameToCanonicalName(_filename);
    if (!fromFile.empty())
    {
      auto it = this->factories.find(fromFile);
      if (it != this->factories.end())
      {
        if (_resolvedNameOut)
          *_resolvedNameOut = fromFile;
        return it->second();
      }
    }

    return nullptr;
  }

  public: std::vector<std::string> RegisteredNames() const
  {
    std::vector<std::string> out;
    out.reserve(this->factories.size());
    for (const auto &kv : this->factories)
      out.push_back(kv.first);
    return out;
  }

  private: std::unordered_map<std::string, FactoryFn> factories;
  private: std::unordered_map<std::string, std::string> canonicalAliases;
};

}  // namespace wasm
}  // namespace sim
}  // namespace gz

#define GZ_WASM_DETAIL_CONCAT2(a, b) a##b
#define GZ_WASM_DETAIL_CONCAT(a, b) GZ_WASM_DETAIL_CONCAT2(a, b)

#define GZ_ADD_PLUGIN(PluginClass, ...) \
  static const bool GZ_WASM_DETAIL_CONCAT(gz_wasm_reg_plugin_, __COUNTER__) = \
      ::gz::sim::wasm::SystemPluginRegistry::Instance().RegisterPlugin<PluginClass>(#PluginClass);

#define GZ_ADD_PLUGIN_ALIAS(PluginClass, ...) \
  static const bool GZ_WASM_DETAIL_CONCAT(gz_wasm_reg_alias_, __COUNTER__) = \
      ::gz::sim::wasm::SystemPluginRegistry::Instance().RegisterAliases<PluginClass>(__VA_ARGS__);

#endif
