#ifndef GZ_COMMON_MESHMANAGER_HH_
#define GZ_COMMON_MESHMANAGER_HH_

#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <gz/common/Mesh.hh>

namespace gz
{
namespace common
{
inline namespace v7 {

class MeshManager
{
  public: using LoaderFn = std::function<std::unique_ptr<Mesh>(const std::string &)>;

  public: static MeshManager *Instance()
  {
    static MeshManager instance;
    return &instance;
  }

  public: void SetLoader(LoaderFn _loader)
  {
    this->loader = std::move(_loader);
  }

  public: void Clear()
  {
    this->meshes.clear();
  }

  public: const Mesh *Load(const std::string &_filename)
  {
    auto it = this->meshes.find(_filename);
    if (it != this->meshes.end())
      return it->second.get();

    if (this->loader)
    {
      auto loaded = this->loader(_filename);
      if (loaded)
      {
        const Mesh *raw = loaded.get();
        this->meshes[_filename] = std::move(loaded);
        return raw;
      }
    }
    return nullptr;
  }

  public: void RegisterMesh(const std::string &_uri, std::unique_ptr<Mesh> _mesh)
  {
    this->meshes[_uri] = std::move(_mesh);
  }

  private: LoaderFn loader;
  private: std::unordered_map<std::string, std::unique_ptr<Mesh>> meshes;
};

}  // namespace v7
}  // namespace common
}  // namespace gz

#endif
