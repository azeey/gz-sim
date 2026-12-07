#include "wasm_mesh_loader.hh"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <sstream>
#include <unordered_map>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <tiny_obj_loader.h>

namespace gz
{
namespace sim
{
namespace wasm
{

namespace
{

constexpr const char *kVirtualRoot = "/virtual_world";

struct VirtualStore
{
  // relPath -> fullPath ("/virtual_world/<relPath>")
  std::unordered_map<std::string, std::string> exactMap;
  // lowercase relPath -> fullPath
  std::unordered_map<std::string, std::string> lowerMap;
  // lowercase basename -> list of fullPaths
  std::unordered_map<std::string, std::vector<std::string>> basenameMap;
  bool loaderRegistered = false;
};

VirtualStore &Store()
{
  static VirtualStore s;
  return s;
}

std::string ToLower(const std::string &_s)
{
  std::string out = _s;
  for (char &c : out)
  {
    if (c >= 'A' && c <= 'Z')
      c = static_cast<char>(c - 'A' + 'a');
  }
  return out;
}

std::string SanitizeRelPath(const std::string &_raw)
{
  std::string norm = _raw;
  for (char &c : norm)
  {
    if (c == '\\')
      c = '/';
  }
  // Split into safe path components, dropping empty, ".", and ".."
  std::vector<std::string> parts;
  std::istringstream iss(norm);
  std::string seg;
  while (std::getline(iss, seg, '/'))
  {
    if (seg.empty() || seg == ".")
      continue;
    if (seg == "..")
    {
      if (!parts.empty())
        parts.pop_back();
      continue;
    }
    parts.push_back(seg);
  }
  std::string out;
  for (size_t i = 0; i < parts.size(); ++i)
  {
    if (i > 0) out.push_back('/');
    out += parts[i];
  }
  return out;
}

std::string StripUriScheme(const std::string &_uri)
{
  std::string s = _uri;
  // Strip query string / fragment if present
  const size_t q = s.find_first_of("?#");
  if (q != std::string::npos)
    s.resize(q);

  for (const char *prefix : {"https://", "http://", "model://", "package://", "file://", "/virtual_world/"})
  {
    const size_t n = std::strlen(prefix);
    if (s.size() >= n && s.compare(0, n, prefix) == 0)
    {
      s = s.substr(n);
      break;
    }
  }
  return SanitizeRelPath(s);
}

constexpr uint32_t kMaxMujocoCollisionTriangles = 8000u;
constexpr std::streamoff kMaxRawMeshBytes = 2 * 1024 * 1024;  // 2 MiB

struct AabbAccumulator
{
  double minX = std::numeric_limits<double>::infinity();
  double minY = std::numeric_limits<double>::infinity();
  double minZ = std::numeric_limits<double>::infinity();
  double maxX = -std::numeric_limits<double>::infinity();
  double maxY = -std::numeric_limits<double>::infinity();
  double maxZ = -std::numeric_limits<double>::infinity();
  size_t count = 0;

  void Add(double _x, double _y, double _z)
  {
    if (!std::isfinite(_x) || !std::isfinite(_y) || !std::isfinite(_z))
      return;
    minX = std::min(minX, _x);
    minY = std::min(minY, _y);
    minZ = std::min(minZ, _z);
    maxX = std::max(maxX, _x);
    maxY = std::max(maxY, _y);
    maxZ = std::max(maxZ, _z);
    ++count;
  }

  bool Valid() const
  {
    return count > 0 &&
           std::isfinite(minX) && std::isfinite(minY) && std::isfinite(minZ) &&
           std::isfinite(maxX) && std::isfinite(maxY) && std::isfinite(maxZ);
  }
};

std::unique_ptr<gz::common::Mesh> MakeAabbBoxMesh(
    const std::string &_name, const AabbAccumulator &_aabb)
{
  if (!_aabb.Valid())
    return nullptr;

  auto padAxis = [](double &_lo, double &_hi)
  {
    if (_hi - _lo < 1e-3)
    {
      const double mid = 0.5 * (_lo + _hi);
      _lo = mid - 5e-4;
      _hi = mid + 5e-4;
    }
  };
  double x0 = _aabb.minX, x1 = _aabb.maxX;
  double y0 = _aabb.minY, y1 = _aabb.maxY;
  double z0 = _aabb.minZ, z1 = _aabb.maxZ;
  padAxis(x0, x1);
  padAxis(y0, y1);
  padAxis(z0, z1);

  auto mesh = std::make_unique<gz::common::Mesh>();
  mesh->SetName(_name);
  mesh->vertices = {
    x0, y0, z0,  // 0
    x1, y0, z0,  // 1
    x1, y1, z0,  // 2
    x0, y1, z0,  // 3
    x0, y0, z1,  // 4
    x1, y0, z1,  // 5
    x1, y1, z1,  // 6
    x0, y1, z1,  // 7
  };
  mesh->indices = {
    0, 2, 1,  0, 3, 2,  // -Z
    4, 5, 6,  4, 6, 7,  // +Z
    0, 1, 5,  0, 5, 4,  // -Y
    2, 3, 7,  2, 7, 6,  // +Y
    0, 4, 7,  0, 7, 3,  // -X
    1, 2, 6,  1, 6, 5,  // +X
  };
  return mesh;
}

bool ValidateMeshForMujoco(const gz::common::Mesh &_mesh)
{
  const size_t vCount = _mesh.VertexCount();
  const size_t iCount = _mesh.IndexCount();
  // MuJoCo qhull requires at least 4 non-coplanar vertices and non-empty triangles
  if (vCount < 4 || iCount < 12 || (iCount % 3) != 0)
    return false;

  double minX = std::numeric_limits<double>::infinity();
  double minY = std::numeric_limits<double>::infinity();
  double minZ = std::numeric_limits<double>::infinity();
  double maxX = -std::numeric_limits<double>::infinity();
  double maxY = -std::numeric_limits<double>::infinity();
  double maxZ = -std::numeric_limits<double>::infinity();

  for (size_t i = 0; i < vCount; ++i)
  {
    const double x = _mesh.vertices[i * 3 + 0];
    const double y = _mesh.vertices[i * 3 + 1];
    const double z = _mesh.vertices[i * 3 + 2];
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
      return false;
    minX = std::min(minX, x);
    minY = std::min(minY, y);
    minZ = std::min(minZ, z);
    maxX = std::max(maxX, x);
    maxY = std::max(maxY, y);
    maxZ = std::max(maxZ, z);
  }

  // Reject flat / zero-volume meshes (including tilted 2D planes) that would make MuJoCo qhull fail
  const double eps = 1e-6;
  if ((maxX - minX) <= eps || (maxY - minY) <= eps || (maxZ - minZ) <= eps)
    return false;

  // Find first non-degenerate triangle normal and verify a 4th vertex lies off its plane
  double nx = 0.0, ny = 0.0, nz = 0.0;
  double ox = 0.0, oy = 0.0, oz = 0.0;
  bool foundPlane = false;
  for (size_t t = 0; t + 2 < iCount; t += 3)
  {
    const size_t i0 = static_cast<size_t>(_mesh.indices[t + 0]) * 3;
    const size_t i1 = static_cast<size_t>(_mesh.indices[t + 1]) * 3;
    const size_t i2 = static_cast<size_t>(_mesh.indices[t + 2]) * 3;
    if (i0 + 2 >= _mesh.vertices.size() || i1 + 2 >= _mesh.vertices.size() || i2 + 2 >= _mesh.vertices.size())
      continue;
    const double ax = _mesh.vertices[i1 + 0] - _mesh.vertices[i0 + 0];
    const double ay = _mesh.vertices[i1 + 1] - _mesh.vertices[i0 + 1];
    const double az = _mesh.vertices[i1 + 2] - _mesh.vertices[i0 + 2];
    const double bx = _mesh.vertices[i2 + 0] - _mesh.vertices[i0 + 0];
    const double by = _mesh.vertices[i2 + 1] - _mesh.vertices[i0 + 1];
    const double bz = _mesh.vertices[i2 + 2] - _mesh.vertices[i0 + 2];
    const double cx = ay * bz - az * by;
    const double cy = az * bx - ax * bz;
    const double cz = ax * by - ay * bx;
    const double len = std::sqrt(cx * cx + cy * cy + cz * cz);
    if (len > 1e-8)
    {
      nx = cx / len;
      ny = cy / len;
      nz = cz / len;
      ox = _mesh.vertices[i0 + 0];
      oy = _mesh.vertices[i0 + 1];
      oz = _mesh.vertices[i0 + 2];
      foundPlane = true;
      break;
    }
  }
  if (!foundPlane)
    return false;

  for (size_t i = 0; i < vCount; ++i)
  {
    const double dx = _mesh.vertices[i * 3 + 0] - ox;
    const double dy = _mesh.vertices[i * 3 + 1] - oy;
    const double dz = _mesh.vertices[i * 3 + 2] - oz;
    if (std::abs(dx * nx + dy * ny + dz * nz) > 1e-5)
      return true;
  }
  return false;
}

std::unique_ptr<gz::common::Mesh> LoadStlFile(
    const std::string &_filePath, const std::string &_name)
{
  std::ifstream ifs(_filePath, std::ios::binary | std::ios::ate);
  if (!ifs.is_open())
    return nullptr;

  const std::streamoff fsize = ifs.tellg();
  if (fsize <= 0)
    return nullptr;
  ifs.seekg(0, std::ios::beg);

  // Peek 84-byte binary STL header before allocating whole file in Wasm RAM
  bool isBinary = false;
  uint32_t triCount = 0;
  if (fsize >= 84)
  {
    uint8_t hdr[84];
    if (ifs.read(reinterpret_cast<char *>(hdr), 84))
    {
      std::memcpy(&triCount, hdr + 80, sizeof(uint32_t));
      const uint64_t expectedBytes = 84ull + static_cast<uint64_t>(triCount) * 50ull;
      if (triCount > 0 && expectedBytes == static_cast<uint64_t>(fsize))
        isBinary = true;
    }
    ifs.clear();
    ifs.seekg(0, std::ios::beg);
  }

  // High-poly binary STL: stream exact 3D AABB in 64 KB chunks so MuJoCo qhull
  // never OOMs on CAD meshes (e.g. 23 MB / 465k-tri Spot payload STL).
  if (isBinary && (triCount > kMaxMujocoCollisionTriangles || fsize > kMaxRawMeshBytes))
  {
    ifs.seekg(84, std::ios::beg);
    constexpr uint32_t kBatchTris = 1024u;
    std::vector<uint8_t> chunk(kBatchTris * 50u);
    AabbAccumulator aabb;
    uint32_t remaining = triCount;
    while (remaining > 0)
    {
      const uint32_t batch = std::min(remaining, kBatchTris);
      const std::streamsize bytes = static_cast<std::streamsize>(batch) * 50;
      if (!ifs.read(reinterpret_cast<char *>(chunk.data()), bytes))
        break;
      for (uint32_t t = 0; t < batch; ++t)
      {
        const uint8_t *triPtr = chunk.data() + static_cast<size_t>(t) * 50u;
        for (int v = 0; v < 3; ++v)
        {
          float xyz[3];
          std::memcpy(xyz, triPtr + 12 + v * 12, 12);
          aabb.Add(static_cast<double>(xyz[0]),
                   static_cast<double>(xyz[1]),
                   static_cast<double>(xyz[2]));
        }
      }
      remaining -= batch;
    }
    gzwarn << "Simplified high-poly STL collision mesh '" << _name << "' ("
           << triCount << " triangles) to exact 12-triangle AABB hull for MuJoCo Wasm."
           << std::endl;
    return MakeAabbBoxMesh(_name, aabb);
  }

  // High-poly ASCII STL: stream vertices line-by-line into exact 3D AABB
  if (!isBinary && fsize > kMaxRawMeshBytes)
  {
    AabbAccumulator aabb;
    std::string line;
    size_t vCount = 0;
    while (std::getline(ifs, line))
    {
      std::istringstream ls(line);
      std::string tok;
      if (!(ls >> tok) || tok != "vertex")
        continue;
      double x = 0.0, y = 0.0, z = 0.0;
      if (ls >> x >> y >> z)
      {
        aabb.Add(x, y, z);
        ++vCount;
      }
    }
    gzwarn << "Simplified large ASCII STL collision mesh '" << _name << "' ("
           << (vCount / 3) << " triangles) to exact 12-triangle AABB hull for MuJoCo Wasm."
           << std::endl;
    return MakeAabbBoxMesh(_name, aabb);
  }

  std::vector<uint8_t> buf(static_cast<size_t>(fsize));
  if (!ifs.read(reinterpret_cast<char *>(buf.data()), fsize))
    return nullptr;

  auto mesh = std::make_unique<gz::common::Mesh>();
  mesh->SetName(_name);
  AabbAccumulator aabb;

  if (isBinary)
  {
    mesh->vertices.reserve(static_cast<size_t>(triCount) * 9u);
    mesh->indices.reserve(static_cast<size_t>(triCount) * 3u);
    for (uint32_t t = 0; t < triCount; ++t)
    {
      const uint8_t *triPtr = buf.data() + 84u + static_cast<size_t>(t) * 50u;
      // Skip 12-byte normal; read 3 vertices (each 3 float32 LE)
      for (int v = 0; v < 3; ++v)
      {
        float xyz[3];
        std::memcpy(xyz, triPtr + 12 + v * 12, 12);
        const int idx = static_cast<int>(mesh->vertices.size() / 3);
        const double x = static_cast<double>(xyz[0]);
        const double y = static_cast<double>(xyz[1]);
        const double z = static_cast<double>(xyz[2]);
        aabb.Add(x, y, z);
        mesh->vertices.push_back(x);
        mesh->vertices.push_back(y);
        mesh->vertices.push_back(z);
        mesh->indices.push_back(idx);
      }
    }
  }
  else
  {
    // ASCII STL parser
    std::string text(reinterpret_cast<const char *>(buf.data()), buf.size());
    std::istringstream iss(text);
    std::string line;
    double triVerts[9];
    int vInTri = 0;
    while (std::getline(iss, line))
    {
      std::istringstream ls(line);
      std::string tok;
      if (!(ls >> tok))
        continue;
      if (tok == "vertex")
      {
        double x = 0.0, y = 0.0, z = 0.0;
        if (ls >> x >> y >> z)
        {
          aabb.Add(x, y, z);
          triVerts[vInTri * 3 + 0] = x;
          triVerts[vInTri * 3 + 1] = y;
          triVerts[vInTri * 3 + 2] = z;
          ++vInTri;
          if (vInTri == 3)
          {
            const int baseIdx = static_cast<int>(mesh->vertices.size() / 3);
            for (int k = 0; k < 9; ++k)
              mesh->vertices.push_back(triVerts[k]);
            mesh->indices.push_back(baseIdx + 0);
            mesh->indices.push_back(baseIdx + 1);
            mesh->indices.push_back(baseIdx + 2);
            vInTri = 0;
          }
        }
      }
    }
  }

  if (mesh->IndexCount() / 3u > kMaxMujocoCollisionTriangles)
  {
    gzwarn << "Simplified high-poly STL collision mesh '" << _name << "' ("
           << (mesh->IndexCount() / 3u) << " triangles) to exact 12-triangle AABB hull."
           << std::endl;
    return MakeAabbBoxMesh(_name, aabb);
  }
  if (!ValidateMeshForMujoco(*mesh))
  {
    if (aabb.Valid())
      return MakeAabbBoxMesh(_name, aabb);
    return nullptr;
  }
  return mesh;
}

std::unique_ptr<gz::common::Mesh> LoadObjFile(
    const std::string &_filePath, const std::string &_name)
{
  std::ifstream sizeCheck(_filePath, std::ios::binary | std::ios::ate);
  if (!sizeCheck.is_open())
    return nullptr;
  const std::streamoff fsize = sizeCheck.tellg();
  if (fsize <= 0)
    return nullptr;

  // Large OBJ: stream vertex lines directly into exact 3D AABB without huge tinyobj RAM spikes
  if (fsize > kMaxRawMeshBytes)
  {
    sizeCheck.seekg(0, std::ios::beg);
    AabbAccumulator aabb;
    std::string line;
    while (std::getline(sizeCheck, line))
    {
      if (line.size() >= 2 && line[0] == 'v' && (line[1] == ' ' || line[1] == '\t'))
      {
        std::istringstream ls(line.c_str() + 2);
        double x = 0.0, y = 0.0, z = 0.0;
        if (ls >> x >> y >> z)
          aabb.Add(x, y, z);
      }
    }
    gzwarn << "Simplified large OBJ collision mesh '" << _name
           << "' to exact 12-triangle AABB hull for MuJoCo Wasm." << std::endl;
    return MakeAabbBoxMesh(_name, aabb);
  }
  sizeCheck.close();

  tinyobj::attrib_t attrib;
  std::vector<tinyobj::shape_t> shapes;
  std::vector<tinyobj::material_t> materials;
  std::string warn, err;

  const bool ok = tinyobj::LoadObj(
      &attrib, &shapes, &materials, &warn, &err,
      _filePath.c_str(), nullptr, /*triangulate=*/true);
  if (!ok || attrib.vertices.empty())
    return nullptr;

  AabbAccumulator aabb;
  for (size_t i = 0; i + 2 < attrib.vertices.size(); i += 3)
  {
    aabb.Add(static_cast<double>(attrib.vertices[i + 0]),
             static_cast<double>(attrib.vertices[i + 1]),
             static_cast<double>(attrib.vertices[i + 2]));
  }

  auto mesh = std::make_unique<gz::common::Mesh>();
  mesh->SetName(_name);
  mesh->vertices.reserve(attrib.vertices.size());
  for (float v : attrib.vertices)
    mesh->vertices.push_back(static_cast<double>(v));

  for (const auto &shape : shapes)
  {
    size_t offset = 0;
    for (size_t f = 0; f < shape.mesh.num_face_vertices.size(); ++f)
    {
      const size_t fv = static_cast<size_t>(shape.mesh.num_face_vertices[f]);
      if (fv == 3 && offset + 3 <= shape.mesh.indices.size())
      {
        const int i0 = shape.mesh.indices[offset + 0].vertex_index;
        const int i1 = shape.mesh.indices[offset + 1].vertex_index;
        const int i2 = shape.mesh.indices[offset + 2].vertex_index;
        const int maxV = static_cast<int>(mesh->VertexCount());
        if (i0 >= 0 && i0 < maxV && i1 >= 0 && i1 < maxV && i2 >= 0 && i2 < maxV)
        {
          mesh->indices.push_back(i0);
          mesh->indices.push_back(i1);
          mesh->indices.push_back(i2);
        }
      }
      offset += fv;
    }
  }

  if (mesh->IndexCount() / 3u > kMaxMujocoCollisionTriangles)
  {
    gzwarn << "Simplified high-poly OBJ collision mesh '" << _name << "' ("
           << (mesh->IndexCount() / 3u) << " triangles) to exact 12-triangle AABB hull."
           << std::endl;
    return MakeAabbBoxMesh(_name, aabb);
  }
  if (!ValidateMeshForMujoco(*mesh))
  {
    if (aabb.Valid())
      return MakeAabbBoxMesh(_name, aabb);
    return nullptr;
  }
  return mesh;
}

std::unique_ptr<gz::common::Mesh> LoadVirtualMeshByUri(const std::string &_uri)
{
  const std::string resolved = ResolveVirtualFilePath(_uri);
  if (resolved.empty())
    return nullptr;

  const std::string lower = ToLower(resolved);
  auto endsWith = [&](const char *_ext)
  {
    const size_t n = std::strlen(_ext);
    return lower.size() >= n && lower.compare(lower.size() - n, n, _ext) == 0;
  };

  if (endsWith(".stl"))
    return LoadStlFile(resolved, _uri);
  if (endsWith(".obj"))
    return LoadObjFile(resolved, _uri);

  return nullptr;
}

}  // namespace

void ClearVirtualFiles()
{
  auto &store = Store();
  store.exactMap.clear();
  store.lowerMap.clear();
  store.basenameMap.clear();

  std::error_code ec;
  std::filesystem::remove_all(kVirtualRoot, ec);
  gz::common::MeshManager::Instance()->Clear();
}

bool AddVirtualFile(const std::string &_rawPath, const uint8_t *_data, size_t _byteLen)
{
  const std::string rel = SanitizeRelPath(_rawPath);
  if (rel.empty())
    return false;

  const std::string fullPath = std::string(kVirtualRoot) + "/" + rel;
  std::error_code ec;
  const std::filesystem::path fsPath(fullPath);
  if (fsPath.has_parent_path())
    std::filesystem::create_directories(fsPath.parent_path(), ec);

  std::ofstream ofs(fullPath, std::ios::binary | std::ios::trunc);
  if (!ofs.is_open())
    return false;
  if (_data && _byteLen > 0)
    ofs.write(reinterpret_cast<const char *>(_data), static_cast<std::streamsize>(_byteLen));
  ofs.close();

  auto &store = Store();
  store.exactMap[rel] = fullPath;
  store.lowerMap[ToLower(rel)] = fullPath;
  const std::string base = ToLower(fsPath.filename().string());
  if (!base.empty())
  {
    auto &vec = store.basenameMap[base];
    if (std::find(vec.begin(), vec.end(), fullPath) == vec.end())
      vec.push_back(fullPath);
  }
  return true;
}

std::string ResolveVirtualFilePath(const std::string &_uri)
{
  if (_uri.empty())
    return "";

  const auto &store = Store();

  // Direct MEMFS path check
  if (_uri.rfind(kVirtualRoot, 0) == 0)
  {
    std::error_code ec;
    if (std::filesystem::is_regular_file(_uri, ec))
      return _uri;
  }

  const std::string rel = StripUriScheme(_uri);
  if (rel.empty())
    return "";

  // 1. Exact relative path match
  auto it = store.exactMap.find(rel);
  if (it != store.exactMap.end())
    return it->second;

  // 2. Case-insensitive relative path match
  const std::string lowerRel = ToLower(rel);
  auto lit = store.lowerMap.find(lowerRel);
  if (lit != store.lowerMap.end())
    return lit->second;

  // 3. Suffix match (handles zip root folder prefix or stripped model:// prefix)
  const std::string slashSuffix = "/" + lowerRel;
  for (const auto &kv : store.lowerMap)
  {
    if (kv.first.size() > slashSuffix.size() &&
        kv.first.compare(kv.first.size() - slashSuffix.size(), slashSuffix.size(), slashSuffix) == 0)
    {
      return kv.second;
    }
  }

  // 4. Reverse suffix match (when URI includes extra leading prefix not in zip path)
  for (const auto &kv : store.lowerMap)
  {
    const std::string keySuffix = "/" + kv.first;
    if (lowerRel.size() > keySuffix.size() &&
        lowerRel.compare(lowerRel.size() - keySuffix.size(), keySuffix.size(), keySuffix) == 0)
    {
      return kv.second;
    }
  }

  // 5. Unique basename fallback
  const std::string base = ToLower(std::filesystem::path(rel).filename().string());
  auto bit = store.basenameMap.find(base);
  if (bit != store.basenameMap.end() && bit->second.size() == 1)
    return bit->second.front();

  return "";
}

void EnsureVirtualMeshLoaderRegistered()
{
  auto &store = Store();
  if (store.loaderRegistered)
    return;
  gz::common::MeshManager::Instance()->SetLoader(LoadVirtualMeshByUri);
  store.loaderRegistered = true;
}

namespace
{

struct RawTri
{
  double v[3][3];
};

bool LoadRawTrianglesForDecomposition(
    const std::string &_filePath, std::vector<RawTri> &_trisOut)
{
  _trisOut.clear();
  const std::string lower = ToLower(_filePath);
  auto endsWith = [&](const char *_ext)
  {
    const size_t n = std::strlen(_ext);
    return lower.size() >= n && lower.compare(lower.size() - n, n, _ext) == 0;
  };

  std::ifstream ifs(_filePath, std::ios::binary | std::ios::ate);
  if (!ifs.is_open())
    return false;
  const std::streamoff fsize = ifs.tellg();
  if (fsize <= 0 || fsize > 16 * 1024 * 1024)
    return false;
  ifs.seekg(0, std::ios::beg);

  if (endsWith(".stl"))
  {
    bool isBinary = false;
    uint32_t triCount = 0;
    if (fsize >= 84)
    {
      uint8_t hdr[84];
      if (ifs.read(reinterpret_cast<char *>(hdr), 84))
      {
        std::memcpy(&triCount, hdr + 80, sizeof(uint32_t));
        const uint64_t expected = 84ull + static_cast<uint64_t>(triCount) * 50ull;
        if (triCount > 0 && expected == static_cast<uint64_t>(fsize))
          isBinary = true;
      }
      ifs.clear();
      ifs.seekg(0, std::ios::beg);
    }

    if (isBinary)
    {
      if (triCount > 150000u)
        return false;
      std::vector<uint8_t> buf(static_cast<size_t>(fsize));
      if (!ifs.read(reinterpret_cast<char *>(buf.data()), fsize))
        return false;
      _trisOut.reserve(triCount);
      for (uint32_t t = 0; t < triCount; ++t)
      {
        const uint8_t *p = buf.data() + 84u + static_cast<size_t>(t) * 50u;
        RawTri tri{};
        bool finite = true;
        for (int k = 0; k < 3; ++k)
        {
          float xyz[3];
          std::memcpy(xyz, p + 12 + k * 12, 12);
          for (int a = 0; a < 3; ++a)
          {
            tri.v[k][a] = static_cast<double>(xyz[a]);
            if (!std::isfinite(tri.v[k][a]))
              finite = false;
          }
        }
        if (finite)
          _trisOut.push_back(tri);
      }
      return !_trisOut.empty();
    }

    // ASCII STL
    std::string line;
    RawTri tri{};
    int vk = 0;
    while (std::getline(ifs, line))
    {
      std::istringstream ls(line);
      std::string tok;
      if (!(ls >> tok) || tok != "vertex")
        continue;
      double x = 0.0, y = 0.0, z = 0.0;
      if (ls >> x >> y >> z && std::isfinite(x) && std::isfinite(y) && std::isfinite(z))
      {
        tri.v[vk][0] = x;
        tri.v[vk][1] = y;
        tri.v[vk][2] = z;
        if (++vk == 3)
        {
          _trisOut.push_back(tri);
          vk = 0;
          if (_trisOut.size() > 150000u)
            return false;
        }
      }
    }
    return !_trisOut.empty();
  }

  if (endsWith(".obj"))
  {
    ifs.close();
    tinyobj::attrib_t attrib;
    std::vector<tinyobj::shape_t> shapes;
    std::vector<tinyobj::material_t> materials;
    std::string warn, err;
    if (!tinyobj::LoadObj(&attrib, &shapes, &materials, &warn, &err, _filePath.c_str(), nullptr, true))
      return false;
    const size_t nVerts = attrib.vertices.size() / 3u;
    for (const auto &shape : shapes)
    {
      size_t off = 0;
      for (size_t f = 0; f < shape.mesh.num_face_vertices.size(); ++f)
      {
        const size_t fv = static_cast<size_t>(shape.mesh.num_face_vertices[f]);
        if (fv == 3 && off + 3 <= shape.mesh.indices.size())
        {
          RawTri tri{};
          bool ok = true;
          for (int k = 0; k < 3; ++k)
          {
            const int vi = shape.mesh.indices[off + k].vertex_index;
            if (vi < 0 || static_cast<size_t>(vi) >= nVerts)
            {
              ok = false;
              break;
            }
            for (int a = 0; a < 3; ++a)
            {
              tri.v[k][a] = static_cast<double>(attrib.vertices[static_cast<size_t>(vi) * 3u + a]);
              if (!std::isfinite(tri.v[k][a]))
                ok = false;
            }
          }
          if (ok)
          {
            _trisOut.push_back(tri);
            if (_trisOut.size() > 150000u)
              return false;
          }
        }
        off += fv;
      }
    }
    return !_trisOut.empty();
  }

  return false;
}

struct CellBounds
{
  bool occupied = false;
  double minX = std::numeric_limits<double>::infinity();
  double minY = std::numeric_limits<double>::infinity();
  double minZ = std::numeric_limits<double>::infinity();
  double maxX = -std::numeric_limits<double>::infinity();
  double maxY = -std::numeric_limits<double>::infinity();
  double maxZ = -std::numeric_limits<double>::infinity();

  void AddPoint(double _x, double _y, double _z)
  {
    occupied = true;
    minX = std::min(minX, _x);
    minY = std::min(minY, _y);
    minZ = std::min(minZ, _z);
    maxX = std::max(maxX, _x);
    maxY = std::max(maxY, _y);
    maxZ = std::max(maxZ, _z);
  }

  void Merge(const CellBounds &_other)
  {
    if (!_other.occupied)
      return;
    occupied = true;
    minX = std::min(minX, _other.minX);
    minY = std::min(minY, _other.minY);
    minZ = std::min(minZ, _other.minZ);
    maxX = std::max(maxX, _other.maxX);
    maxY = std::max(maxY, _other.maxY);
    maxZ = std::max(maxZ, _other.maxZ);
  }
};

void BuildGreedyBoxesFromGrid(
    const std::vector<CellBounds> &_grid,
    int _nx, int _ny, int _nz,
    bool _mergeInZ,
    bool _padDownwardZ,
    std::vector<DecomposedBox> &_out)
{
  const size_t total = static_cast<size_t>(_nx) * _ny * _nz;
  std::vector<uint8_t> visited(total, 0u);
  auto idx = [&](int x, int y, int z) -> size_t
  {
    return (static_cast<size_t>(z) * _ny + y) * _nx + x;
  };

  // Compatibility checks guarantee greedy merges NEVER inflate a thin wall or floor
  // into adjacent empty air (e.g. a wall at x=15 never merges with an overhang at x=13,
  // and a floor at z=0.10 never merges with a platform at z=2.5).
  auto compatX = [&](const CellBounds &_ref, const CellBounds &_cand) -> bool
  {
    const double tolZ = _mergeInZ ? 0.25 : 0.05;
    return std::abs(_cand.minY - _ref.minY) <= 0.25 &&
           std::abs(_cand.maxY - _ref.maxY) <= 0.25 &&
           std::abs(_cand.minZ - _ref.minZ) <= tolZ &&
           std::abs(_cand.maxZ - _ref.maxZ) <= tolZ;
  };
  auto compatY = [&](const CellBounds &_ref, const CellBounds &_cand) -> bool
  {
    const double tolZ = _mergeInZ ? 0.25 : 0.05;
    return std::abs(_cand.minX - _ref.minX) <= 0.25 &&
           std::abs(_cand.maxX - _ref.maxX) <= 0.25 &&
           std::abs(_cand.minZ - _ref.minZ) <= tolZ &&
           std::abs(_cand.maxZ - _ref.maxZ) <= tolZ;
  };
  auto compatZ = [&](const CellBounds &_ref, const CellBounds &_cand) -> bool
  {
    return std::abs(_cand.minX - _ref.minX) <= 0.25 &&
           std::abs(_cand.maxX - _ref.maxX) <= 0.25 &&
           std::abs(_cand.minY - _ref.minY) <= 0.25 &&
           std::abs(_cand.maxY - _ref.maxY) <= 0.25;
  };

  for (int z = 0; z < _nz; ++z)
  {
    for (int y = 0; y < _ny; ++y)
    {
      for (int x = 0; x < _nx; ++x)
      {
        const size_t i0 = idx(x, y, z);
        if (!_grid[i0].occupied || visited[i0])
          continue;

        const CellBounds &seed = _grid[i0];

        // Expand along +X (matching Y/Z bounds)
        int x1 = x + 1;
        while (x1 < _nx &&
               _grid[idx(x1, y, z)].occupied &&
               !visited[idx(x1, y, z)] &&
               compatX(seed, _grid[idx(x1, y, z)]))
        {
          ++x1;
        }

        // Expand along +Y (matching each column's X/Z bounds)
        int y1 = y + 1;
        while (y1 < _ny)
        {
          bool rowOk = true;
          for (int ix = x; ix < x1; ++ix)
          {
            const size_t ci = idx(ix, y1, z);
            if (!_grid[ci].occupied || visited[ci] || !compatY(_grid[idx(ix, y, z)], _grid[ci]))
            {
              rowOk = false;
              break;
            }
          }
          if (!rowOk) break;
          ++y1;
        }

        // Expand along +Z (disabled for thin horizontal floor/roof slabs; matching X/Y bounds for walls)
        int z1 = z + 1;
        if (_mergeInZ)
        {
          while (z1 < _nz)
          {
            bool sliceOk = true;
            for (int iy = y; iy < y1 && sliceOk; ++iy)
            {
              for (int ix = x; ix < x1; ++ix)
              {
                const size_t ci = idx(ix, iy, z1);
                if (!_grid[ci].occupied || visited[ci] || !compatZ(_grid[idx(ix, iy, z)], _grid[ci]))
                {
                  sliceOk = false;
                  break;
                }
              }
            }
            if (!sliceOk) break;
            ++z1;
          }
        }

        CellBounds merged;
        for (int iz = z; iz < z1; ++iz)
        {
          for (int iy = y; iy < y1; ++iy)
          {
            for (int ix = x; ix < x1; ++ix)
            {
              const size_t ci = idx(ix, iy, iz);
              visited[ci] = 1u;
              merged.Merge(_grid[ci]);
            }
          }
        }

        if (!merged.occupied)
          continue;

        constexpr double kMinThick = 0.02;
        if (merged.maxX - merged.minX < kMinThick)
        {
          const double mid = 0.5 * (merged.minX + merged.maxX);
          merged.minX = mid - 0.5 * kMinThick;
          merged.maxX = mid + 0.5 * kMinThick;
        }
        if (merged.maxY - merged.minY < kMinThick)
        {
          const double mid = 0.5 * (merged.minY + merged.maxY);
          merged.minY = mid - 0.5 * kMinThick;
          merged.maxY = mid + 0.5 * kMinThick;
        }
        if (merged.maxZ - merged.minZ < kMinThick)
        {
          if (_padDownwardZ)
          {
            // Keep top walkable floor surface at exact triangle Z
            merged.minZ = merged.maxZ - kMinThick;
          }
          else
          {
            const double mid = 0.5 * (merged.minZ + merged.maxZ);
            merged.minZ = mid - 0.5 * kMinThick;
            merged.maxZ = mid + 0.5 * kMinThick;
          }
        }

        DecomposedBox box;
        box.cx = 0.5 * (merged.minX + merged.maxX);
        box.cy = 0.5 * (merged.minY + merged.maxY);
        box.cz = 0.5 * (merged.minZ + merged.maxZ);
        box.sx = merged.maxX - merged.minX;
        box.sy = merged.maxY - merged.minY;
        box.sz = merged.maxZ - merged.minZ;
        _out.push_back(box);
      }
    }
  }
}

}  // namespace

bool TryDecomposeConcaveStaticMesh(
    const std::string &_uri,
    std::vector<DecomposedBox> &_boxesOut,
    std::string *_summaryOut)
{
  _boxesOut.clear();
  const std::string resolved = ResolveVirtualFilePath(_uri);
  if (resolved.empty())
    return false;

  std::vector<RawTri> tris;
  if (!LoadRawTrianglesForDecomposition(resolved, tris) || tris.size() < 8u)
    return false;

  AabbAccumulator aabb;
  for (const auto &t : tris)
  {
    for (int k = 0; k < 3; ++k)
      aabb.Add(t.v[k][0], t.v[k][1], t.v[k][2]);
  }
  if (!aabb.Valid())
    return false;

  const double ex = aabb.maxX - aabb.minX;
  const double ey = aabb.maxY - aabb.minY;
  const double ez = aabb.maxZ - aabb.minZ;
  const double maxDim = std::max({ex, ey, ez});
  const double vol = ex * ey * ez;
  // Only decompose large static structures (buildings, rooms, enclosures, walls);
  // keep small static props as tight single convex hulls.
  if (maxDim < 2.5 || vol < 4.0)
    return false;

  auto runVoxelPass = [&](double _cellSize, std::vector<DecomposedBox> &_boxes,
                          double &_fillRatioOut, double &_emptyInteriorOut) -> bool
  {
    _boxes.clear();
    const int nx = std::clamp(static_cast<int>(std::ceil(ex / _cellSize)), 1, 64);
    const int ny = std::clamp(static_cast<int>(std::ceil(ey / _cellSize)), 1, 64);
    const int nz = std::clamp(static_cast<int>(std::ceil(ez / _cellSize)), 1, 32);
    if (nx < 3 && ny < 3 && nz < 3)
      return false;

    const double dx = ex / nx;
    const double dy = ey / ny;
    const double dz = ez / nz;
    const double minCell = std::max(0.05, std::min({dx, dy, dz}));

    const size_t total = static_cast<size_t>(nx) * ny * nz;
    std::vector<CellBounds> horizGrid(total);
    std::vector<CellBounds> wallGrid(total);

    auto idx = [&](int x, int y, int z) -> size_t
    {
      return (static_cast<size_t>(z) * ny + y) * nx + x;
    };
    auto toCell = [&](double _val, double _lo, double _span, int _n) -> int
    {
      if (_span <= 1e-9) return 0;
      const int c = static_cast<int>(std::floor(((_val - _lo) / _span) * _n));
      return std::clamp(c, 0, _n - 1);
    };

    for (const auto &t : tris)
    {
      const double ax = t.v[1][0] - t.v[0][0];
      const double ay = t.v[1][1] - t.v[0][1];
      const double az = t.v[1][2] - t.v[0][2];
      const double bx = t.v[2][0] - t.v[0][0];
      const double by = t.v[2][1] - t.v[0][1];
      const double bz = t.v[2][2] - t.v[0][2];
      const double cx = ay * bz - az * by;
      const double cy = az * bx - ax * bz;
      const double cz = ax * by - ay * bx;
      const double area2 = std::sqrt(cx * cx + cy * cy + cz * cz);
      if (area2 < 1e-6)
        continue;
      const double triMinZ = std::min({t.v[0][2], t.v[1][2], t.v[2][2]});
      const double triMaxZ = std::max({t.v[0][2], t.v[1][2], t.v[2][2]});
      const bool isHoriz = ((std::abs(cz) / area2) > 0.95) && ((triMaxZ - triMinZ) < 0.05);
      auto &targetGrid = isHoriz ? horizGrid : wallGrid;

      const double e0 = std::sqrt(ax * ax + ay * ay + az * az);
      const double e1 = std::sqrt(bx * bx + by * by + bz * bz);
      const double cx2 = t.v[2][0] - t.v[1][0];
      const double cy2 = t.v[2][1] - t.v[1][1];
      const double cz2 = t.v[2][2] - t.v[1][2];
      const double e2 = std::sqrt(cx2 * cx2 + cy2 * cy2 + cz2 * cz2);
      const double maxEdge = std::max({e0, e1, e2});
      const int steps = std::clamp(static_cast<int>(std::ceil(maxEdge / (0.45 * minCell))), 1, 48);

      for (int i = 0; i <= steps; ++i)
      {
        const double u = static_cast<double>(i) / steps;
        for (int j = 0; j <= steps - i; ++j)
        {
          const double v = static_cast<double>(j) / steps;
          const double w = 1.0 - u - v;
          const double px = w * t.v[0][0] + u * t.v[1][0] + v * t.v[2][0];
          const double py = w * t.v[0][1] + u * t.v[1][1] + v * t.v[2][1];
          const double pz = w * t.v[0][2] + u * t.v[1][2] + v * t.v[2][2];
          const int ix = toCell(px, aabb.minX, ex, nx);
          const int iy = toCell(py, aabb.minY, ey, ny);
          const int iz = toCell(pz, aabb.minZ, ez, nz);
          targetGrid[idx(ix, iy, iz)].AddPoint(px, py, pz);
        }
      }
    }

    size_t occCount = 0;
    size_t interiorTotal = 0;
    size_t interiorEmpty = 0;
    for (int z = 0; z < nz; ++z)
    {
      for (int y = 0; y < ny; ++y)
      {
        for (int x = 0; x < nx; ++x)
        {
          const size_t ci = idx(x, y, z);
          const bool occ = horizGrid[ci].occupied || wallGrid[ci].occupied;
          if (occ) ++occCount;
          const bool isInterior =
              (nx < 3 || (x > 0 && x < nx - 1)) &&
              (ny < 3 || (y > 0 && y < ny - 1)) &&
              (nz < 3 || (z > 0 && z < nz - 1));
          if (isInterior)
          {
            ++interiorTotal;
            if (!occ) ++interiorEmpty;
          }
        }
      }
    }

    _fillRatioOut = static_cast<double>(occCount) / static_cast<double>(total);
    _emptyInteriorOut = (interiorTotal > 0)
        ? (static_cast<double>(interiorEmpty) / static_cast<double>(interiorTotal))
        : 0.0;

    // Only treat as hollow/concave when a large fraction of the bounding box is empty air
    if (_fillRatioOut >= 0.45 && _emptyInteriorOut < 0.35)
      return false;

    BuildGreedyBoxesFromGrid(horizGrid, nx, ny, nz, /*_mergeInZ=*/false, /*_padDownwardZ=*/true, _boxes);
    BuildGreedyBoxesFromGrid(wallGrid, nx, ny, nz, /*_mergeInZ=*/true, /*_padDownwardZ=*/false, _boxes);
    return _boxes.size() >= 2u;
  };

  double cellSize = std::max(0.4, maxDim / 48.0);
  double fillRatio = 1.0;
  double emptyInterior = 0.0;
  std::vector<DecomposedBox> boxes;
  if (!runVoxelPass(cellSize, boxes, fillRatio, emptyInterior))
    return false;

  // Keep MuJoCo geom count compact by coarsening slightly if needed
  if (boxes.size() > 220u)
  {
    std::vector<DecomposedBox> coarseBoxes;
    double cFill = 1.0, cEmpty = 0.0;
    if (runVoxelPass(cellSize * 1.5, coarseBoxes, cFill, cEmpty) &&
        coarseBoxes.size() >= 2u && coarseBoxes.size() < boxes.size())
    {
      boxes = std::move(coarseBoxes);
      fillRatio = cFill;
      emptyInterior = cEmpty;
    }
  }

  if (boxes.size() < 2u || boxes.size() > 512u)
    return false;

  _boxesOut = std::move(boxes);
  if (_summaryOut)
  {
    std::ostringstream oss;
    oss << _boxesOut.size() << " boxes (fill="
        << static_cast<int>(std::round(fillRatio * 100.0))
        << "%, interior_open="
        << static_cast<int>(std::round(emptyInterior * 100.0)) << "%)";
    *_summaryOut = oss.str();
  }
  return true;
}

}  // namespace wasm
}  // namespace sim
}  // namespace gz
