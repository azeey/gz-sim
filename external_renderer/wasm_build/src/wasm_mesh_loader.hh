#ifndef GZ_SIM_WASM_MESH_LOADER_HH_
#define GZ_SIM_WASM_MESH_LOADER_HH_

#include <cstddef>
#include <cstdint>
#include <string>

namespace gz
{
namespace sim
{
namespace wasm
{

/// \brief Remove all files under `/virtual_world` in Emscripten MEMFS and
/// clear any cached virtual collision meshes in gz::common::MeshManager.
void ClearVirtualFiles();

/// \brief Write a user-uploaded virtual file (e.g. `.stl` or `.obj` from a
/// zipped SDF upload) into Emscripten MEMFS under `/virtual_world/<cleanPath>`
/// and index it for URI resolution (`model://`, `package://`, `file://`,
/// relative suffix, or unique basename).
bool AddVirtualFile(const std::string &_rawPath, const uint8_t *_data, size_t _byteLen);

/// \brief Ensure gz::common::MeshManager is hooked up to resolve & parse
/// virtual `.stl` (binary/ASCII) and `.obj` files for MuJoCo collision shapes.
void EnsureVirtualMeshLoaderRegistered();

/// \brief Resolve a Gazebo mesh URI against registered `/virtual_world/` files.
/// Returns the absolute MEMFS path if found, or empty string if not found.
std::string ResolveVirtualFilePath(const std::string &_uri);

}  // namespace wasm
}  // namespace sim
}  // namespace gz

#endif
