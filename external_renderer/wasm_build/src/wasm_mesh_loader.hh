#ifndef GZ_SIM_WASM_MESH_LOADER_HH_
#define GZ_SIM_WASM_MESH_LOADER_HH_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace gz
{
namespace sim
{
namespace wasm
{

struct DecomposedBox
{
  double cx = 0.0;
  double cy = 0.0;
  double cz = 0.0;
  double sx = 0.0;
  double sy = 0.0;
  double sz = 0.0;
};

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

/// \brief Inspect a static collision mesh (`.stl` / `.obj`) and, when it is
/// large & concave/hollow (e.g. a warehouse building whose MuJoCo convex hull
/// would seal the room into a solid brick), decompose its occupied surface into
/// merged tight axis-aligned boxes preserving open walkable interior space.
bool TryDecomposeConcaveStaticMesh(
    const std::string &_uri,
    std::vector<DecomposedBox> &_boxesOut,
    std::string *_summaryOut = nullptr);

}  // namespace wasm
}  // namespace sim
}  // namespace gz

#endif
