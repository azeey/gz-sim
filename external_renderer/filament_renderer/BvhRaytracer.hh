/*
 * Copyright (C) 2026 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
#ifndef GZ_EXTERNAL_RENDERER_FILAMENT_BVH_RAYTRACER_HH_
#define GZ_EXTERNAL_RENDERER_FILAMENT_BVH_RAYTRACER_HH_

#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <gz/math/Matrix4.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>

namespace gz::ext_render::filament_server
{

struct BvhVec3
{
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;

  BvhVec3() = default;
  BvhVec3(float _x, float _y, float _z) : x(_x), y(_y), z(_z) {}

  BvhVec3 operator+(const BvhVec3 &_o) const { return {x + _o.x, y + _o.y, z + _o.z}; }
  BvhVec3 operator-(const BvhVec3 &_o) const { return {x - _o.x, y - _o.y, z - _o.z}; }
  BvhVec3 operator*(float _s) const { return {x * _s, y * _s, z * _s}; }
  BvhVec3 operator-() const { return {-x, -y, -z}; }

  float operator[](int _i) const { return _i == 0 ? x : (_i == 1 ? y : z); }
  float &operator[](int _i) { return _i == 0 ? x : (_i == 1 ? y : z); }
};

inline float Dot(const BvhVec3 &_a, const BvhVec3 &_b)
{
  return _a.x * _b.x + _a.y * _b.y + _a.z * _b.z;
}

inline BvhVec3 Cross(const BvhVec3 &_a, const BvhVec3 &_b)
{
  return {
      _a.y * _b.z - _a.z * _b.y,
      _a.z * _b.x - _a.x * _b.z,
      _a.x * _b.y - _a.y * _b.x};
}

inline BvhVec3 MinVec(const BvhVec3 &_a, const BvhVec3 &_b)
{
  return {std::min(_a.x, _b.x), std::min(_a.y, _b.y), std::min(_a.z, _b.z)};
}

inline BvhVec3 MaxVec(const BvhVec3 &_a, const BvhVec3 &_b)
{
  return {std::max(_a.x, _b.x), std::max(_a.y, _b.y), std::max(_a.z, _b.z)};
}

inline BvhVec3 Normalize(const BvhVec3 &_v)
{
  const float l2 = Dot(_v, _v);
  if (l2 <= 1e-20f)
    return {0.0f, 0.0f, 1.0f};
  const float inv = 1.0f / std::sqrt(l2);
  return {_v.x * inv, _v.y * inv, _v.z * inv};
}

struct BvhAabb
{
  BvhVec3 bmin{
      std::numeric_limits<float>::infinity(),
      std::numeric_limits<float>::infinity(),
      std::numeric_limits<float>::infinity()};
  BvhVec3 bmax{
      -std::numeric_limits<float>::infinity(),
      -std::numeric_limits<float>::infinity(),
      -std::numeric_limits<float>::infinity()};

  bool Valid() const
  {
    return bmin.x <= bmax.x && bmin.y <= bmax.y && bmin.z <= bmax.z;
  }

  void Expand(const BvhVec3 &_p)
  {
    bmin = MinVec(bmin, _p);
    bmax = MaxVec(bmax, _p);
  }

  void Expand(const BvhAabb &_o)
  {
    if (!_o.Valid())
      return;
    bmin = MinVec(bmin, _o.bmin);
    bmax = MaxVec(bmax, _o.bmax);
  }

  float SurfaceArea() const
  {
    if (!Valid())
      return 0.0f;
    const BvhVec3 e = bmax - bmin;
    return 2.0f * (e.x * e.y + e.y * e.z + e.z * e.x);
  }

  BvhVec3 Centroid() const
  {
    return (bmin + bmax) * 0.5f;
  }

  float Intersect(
      const BvhVec3 &_o,
      const BvhVec3 &_invDir,
      float _tMin,
      float _tMax) const
  {
    const float tx1 = (bmin.x - _o.x) * _invDir.x;
    const float tx2 = (bmax.x - _o.x) * _invDir.x;
    float tmin = std::max(_tMin, std::min(tx1, tx2));
    float tmax = std::min(_tMax, std::max(tx1, tx2));

    const float ty1 = (bmin.y - _o.y) * _invDir.y;
    const float ty2 = (bmax.y - _o.y) * _invDir.y;
    tmin = std::max(tmin, std::min(ty1, ty2));
    tmax = std::min(tmax, std::max(ty1, ty2));

    const float tz1 = (bmin.z - _o.z) * _invDir.z;
    const float tz2 = (bmax.z - _o.z) * _invDir.z;
    tmin = std::max(tmin, std::min(tz1, tz2));
    tmax = std::min(tmax, std::max(tz1, tz2));

    return (tmax >= tmin) ? tmin : std::numeric_limits<float>::infinity();
  }
};

struct CpuMeshData
{
  std::vector<BvhVec3> positions;
  std::vector<BvhVec3> normals;
  std::vector<float> uvs;  // 2 floats per vertex
  std::vector<uint32_t> indices;
};

/// \brief Procedural Gazebo-unit-dimension primitive mesh generators.
/// Dimensions match gz::rendering unit primitives:
/// - Box: [-0.5, 0.5]^3
/// - Sphere: radius 0.5 (diameter 1.0)
/// - Cylinder: radius 0.5, height 1.0 along Z
/// - Cone: radius 0.5, height 1.0 along Z (base at -0.5, apex at +0.5)
/// - Capsule: explicit radius & cylinder length along Z
/// - Plane: [-0.5, 0.5]^2 at Z = 0, normal +Z
CpuMeshData MakeUnitBoxMesh();
CpuMeshData MakeUnitSphereMesh(uint32_t _rings = 24, uint32_t _sectors = 32);
CpuMeshData MakeUnitCylinderMesh(uint32_t _sectors = 32);
CpuMeshData MakeUnitConeMesh(uint32_t _sectors = 32);
CpuMeshData MakeCapsuleMesh(
    float _radius, float _length, uint32_t _rings = 16, uint32_t _sectors = 24);
CpuMeshData MakeUnitPlaneMesh();

/// \brief Fast binary glTF 2.0 (.glb / .gltf) triangle extractor for CPU BVH.
/// Returns true if triangles were extracted directly without Assimp.
bool ExtractGltfTriangles(
    const std::string &_path,
    std::vector<BvhVec3> &_outPositions,
    std::vector<uint32_t> &_outIndices);

/// \brief Fast in-memory glTF 2.0 (.glb / .gltf) triangle extractor for CPU BVH.
/// Optionally resolves external buffer URIs from `_externalBuffers` or `_baseDir`.
bool ExtractGltfTrianglesFromMemory(
    const uint8_t *_bytes,
    size_t _len,
    const std::unordered_map<std::string, std::vector<uint8_t>> *_externalBuffers,
    const std::string &_baseDir,
    std::vector<BvhVec3> &_outPositions,
    std::vector<uint32_t> &_outIndices);

/// \brief Compact 32-byte cache-line-aligned SAH BVH node.
struct alignas(32) BvhNode
{
  BvhVec3 bmin;
  uint32_t leftFirst = 0;  // left child index if count==0, else first primitive
  BvhVec3 bmax;
  uint32_t count = 0;      // 0 = internal node, >0 = leaf primitive count
};
static_assert(sizeof(BvhNode) == 32, "BvhNode must be 32 bytes");

struct BvhTriangle
{
  BvhVec3 v0;
  BvhVec3 e1;
  BvhVec3 e2;
  BvhVec3 normal;
};

/// \brief Bottom-level SAH BVH built once per unique mesh asset.
class MeshBlas
{
 public:
  MeshBlas() = default;

  void Build(
      const std::vector<BvhVec3> &_positions,
      const std::vector<uint32_t> &_indices);

  void Build(const float *_pos3, size_t _vertCount,
             const uint32_t *_indices, size_t _indexCount);

  bool Empty() const { return this->nodes_.empty(); }
  const BvhAabb &LocalAabb() const { return this->localAabb_; }
  size_t TriangleCount() const { return this->tris_.size(); }
  const std::vector<BvhTriangle> &Triangles() const { return this->tris_; }

  /// \brief Closest-hit ray intersection in mesh local space.
  bool Intersect(
      const BvhVec3 &_origin,
      const BvhVec3 &_dir,
      float _tMin,
      float _tMax,
      float &_outT,
      BvhVec3 &_outNormal) const;

 private:
  void BuildFromTriangles(std::vector<BvhTriangle> &&_rawTris);

  std::vector<BvhTriangle> tris_;
  std::vector<BvhNode> nodes_;
  BvhAabb localAabb_;
};

/// \brief Row-major 4x4 float transform matrix for fast ray transformation.
struct BvhMat4
{
  float m[16] = {
      1, 0, 0, 0,
      0, 1, 0, 0,
      0, 0, 1, 0,
      0, 0, 0, 1};

  static BvhMat4 FromGz(const gz::math::Matrix4d &_gm);

  BvhVec3 TransformPoint(const BvhVec3 &_p) const
  {
    return {
        m[0] * _p.x + m[1] * _p.y + m[2] * _p.z + m[3],
        m[4] * _p.x + m[5] * _p.y + m[6] * _p.z + m[7],
        m[8] * _p.x + m[9] * _p.y + m[10] * _p.z + m[11]};
  }

  BvhVec3 TransformVector(const BvhVec3 &_v) const
  {
    return {
        m[0] * _v.x + m[1] * _v.y + m[2] * _v.z,
        m[4] * _v.x + m[5] * _v.y + m[6] * _v.z,
        m[8] * _v.x + m[9] * _v.y + m[10] * _v.z};
  }

  // Transform normal using transpose of upper 3x3 (given inverse matrix)
  BvhVec3 TransformNormalTranspose(const BvhVec3 &_n) const
  {
    return {
        m[0] * _n.x + m[4] * _n.y + m[8] * _n.z,
        m[1] * _n.x + m[5] * _n.y + m[9] * _n.z,
        m[2] * _n.x + m[6] * _n.y + m[10] * _n.z};
  }
};

struct TlasInstance
{
  uint64_t nodeId = 0;
  uint64_t entityId = 0;
  uint32_t visibilityFlags = 0xFFFFFFFFu;
  bool isGuiOnly = false;
  uint32_t label = 0;
  float temperature = 295.0f;
  float reflectance = 0.5f;
  bool hasVelocity = false;
  BvhVec3 linVel;
  BvhVec3 angVel;
  BvhMat4 worldFromLocal;
  BvhMat4 localFromWorld;
  BvhAabb worldAabb;
  std::shared_ptr<const MeshBlas> blas;
  std::string name;
};

struct RayHit
{
  bool hit = false;
  float t = std::numeric_limits<float>::infinity();
  BvhVec3 position;
  BvhVec3 normal{0.0f, 0.0f, 1.0f};
  uint64_t nodeId = 0;
  uint64_t entityId = 0;
  uint32_t label = 0;
  float reflectance = 0.5f;
  std::string visualName;
};

/// \brief Persistent lightweight worker pool for parallel CPU Lidar raytracing.
class RayThreadPool
{
 public:
  explicit RayThreadPool(size_t _numThreads = 0);
  ~RayThreadPool();

  RayThreadPool(const RayThreadPool &) = delete;
  RayThreadPool &operator=(const RayThreadPool &) = delete;

  /// \brief Parallel-for over [0, _total) in chunks of _chunkSize.
  void ParallelFor(
      size_t _total,
      size_t _chunkSize,
      const std::function<void(size_t _begin, size_t _end)> &_fn);

 private:
  void EnsureStarted();
  void WorkerLoop();

  size_t desiredThreads_ = 0;
  std::vector<std::thread> workers_;
  std::mutex mtx_;
  std::condition_variable cv_;
  std::condition_variable doneCv_;
  bool stop_ = false;
  uint64_t epoch_ = 0;
  size_t total_ = 0;
  size_t chunkSize_ = 256;
  std::atomic<size_t> nextIndex_{0};
  std::atomic<size_t> activeWorkers_{0};
  const std::function<void(size_t, size_t)> *currentFn_ = nullptr;
};

/// \brief Top-level SAH BVH over world visual instances for RayPick & GpuRays.
class SceneTlas
{
 public:
  SceneTlas();
  ~SceneTlas() = default;

  void Build(std::vector<TlasInstance> &&_instances);
  void Clear();
  bool Empty() const { return this->nodes_.empty(); }
  size_t InstanceCount() const { return this->instances_.size(); }

  /// \brief Single closest-hit world-space ray query.
  RayHit TraceRay(
      const BvhVec3 &_origin,
      const BvhVec3 &_dir,
      float _tMin,
      float _tMax,
      uint32_t _visibilityMask = 0xFFFFFFFFu,
      float _timeOffsetSec = 0.0f,
      bool _excludeGuiOnly = false) const;

  /// \brief Multi-threaded spherical GpuRays scan (Gazebo Z-up sensor frame).
  void TraceSphericalLidar(
      const gz::math::Pose3d &_sensorPose,
      uint32_t _hCount,
      uint32_t _vCount,
      double _hAngleMin,
      double _hAngleMax,
      double _vAngleMin,
      double _vAngleMax,
      float _rangeMin,
      float _rangeMax,
      uint32_t _visibilityMask,
      float *_outRanges,
      float *_outIntensities) const;

  /// \brief Multi-threaded explicit RayTable scan (with rolling-shutter offsets).
  void TraceRayTable(
      const gz::math::Pose3d &_sensorPose,
      uint32_t _rayCount,
      const float *_localDirs,
      const float *_localOrigins,
      const int64_t *_timeOffsetsNs,
      float _rangeMin,
      float _rangeMax,
      uint32_t _visibilityMask,
      float *_outRanges,
      float *_outIntensities) const;

 private:
  std::vector<TlasInstance> instances_;
  std::vector<BvhNode> nodes_;
  mutable RayThreadPool pool_;
};

}  // namespace gz::ext_render::filament_server

#endif  // GZ_EXTERNAL_RENDERER_FILAMENT_BVH_RAYTRACER_HH_
