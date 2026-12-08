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
#include "RemoteFilamentServer.hh"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <unordered_set>

#ifndef _WIN32
#include <unistd.h>
#else
#include <windows.h>
#endif

#include <backend/PixelBufferDescriptor.h>
#include <gz/common/Image.hh>
#include <gz/common/Util.hh>
#include <gz/math/Helpers.hh>
#include <gz/math/Quaternion.hh>

namespace fs = std::filesystem;

namespace gz::ext_render::filament_server
{

namespace proto = gz::rendering::remote;

namespace
{

std::atomic<uint32_t> gNextServerInstanceId{1u};

#ifdef __APPLE__
extern "C"
{
void *objc_autoreleasePoolPush(void);
void objc_autoreleasePoolPop(void *_pool);
}

struct ScopedAutoreleasePool
{
  void *pool = nullptr;
  ScopedAutoreleasePool() : pool(objc_autoreleasePoolPush()) {}
  ~ScopedAutoreleasePool()
  {
    if (this->pool)
      objc_autoreleasePoolPop(this->pool);
  }
  ScopedAutoreleasePool(const ScopedAutoreleasePool &) = delete;
  ScopedAutoreleasePool &operator=(const ScopedAutoreleasePool &) = delete;
};
#else
struct ScopedAutoreleasePool
{
  ScopedAutoreleasePool() = default;
  ~ScopedAutoreleasePool() = default;
};
#endif

// gz::rendering::PixelFormat numeric values (kept local so
// gz_remote_filament_server has zero link dependency on libgz-rendering).
constexpr uint32_t kPfL8 = 1u;
constexpr uint32_t kPfR8G8B8 = 2u;
constexpr uint32_t kPfB8G8R8 = 3u;
constexpr uint32_t kPfFloat32R = 8u;
constexpr uint32_t kPfL16 = 11u;
constexpr uint32_t kPfR8G8B8A8 = 12u;

gz::math::Pose3d FromWirePose(const proto::Pose3d &_p)
{
  gz::math::Quaterniond q(_p.qw, _p.qx, _p.qy, _p.qz);
  const double n2 =
      q.W() * q.W() + q.X() * q.X() + q.Y() * q.Y() + q.Z() * q.Z();
  if (n2 > 1e-12)
    q.Normalize();
  else
    q = gz::math::Quaterniond::Identity;
  return gz::math::Pose3d(_p.px, _p.py, _p.pz, q.W(), q.X(), q.Y(), q.Z());
}

proto::Pose3d ToWirePose(const gz::math::Pose3d &_p)
{
  proto::Pose3d out;
  out.px = _p.Pos().X();
  out.py = _p.Pos().Y();
  out.pz = _p.Pos().Z();
  out.qx = _p.Rot().X();
  out.qy = _p.Rot().Y();
  out.qz = _p.Rot().Z();
  out.qw = _p.Rot().W();
  return out;
}

gz::math::Matrix4d MakeTrsMatrix(
    const gz::math::Pose3d &_pose, const gz::math::Vector3d &_scale)
{
  gz::math::Matrix4d m(_pose);
  m(0, 0) *= _scale.X(); m(1, 0) *= _scale.X(); m(2, 0) *= _scale.X();
  m(0, 1) *= _scale.Y(); m(1, 1) *= _scale.Y(); m(2, 1) *= _scale.Y();
  m(0, 2) *= _scale.Z(); m(1, 2) *= _scale.Z(); m(2, 2) *= _scale.Z();
  return m;
}

gz::math::Vector3d ComputeGeomScale(
    proto::GeometryKind _kind, const float _params[4])
{
  switch (_kind)
  {
    case proto::GeometryKind::Box:
      if (_params[0] > 0.0f && _params[1] > 0.0f && _params[2] > 0.0f)
        return {_params[0], _params[1], _params[2]};
      return gz::math::Vector3d::One;
    case proto::GeometryKind::Sphere:
      if (_params[0] > 0.0f)
        return {_params[0], _params[0], _params[0]};
      return gz::math::Vector3d::One;
    case proto::GeometryKind::Cylinder:
    case proto::GeometryKind::Cone:
      if (_params[0] > 0.0f && _params[1] > 0.0f)
        return {_params[0], _params[0], _params[1]};
      return gz::math::Vector3d::One;
    case proto::GeometryKind::Plane:
      if (_params[0] > 0.0f && _params[1] > 0.0f)
        return {_params[0], _params[1], 1.0};
      return gz::math::Vector3d::One;
    default:
      return gz::math::Vector3d::One;
  }
}

std::string StripUriPrefix(const std::string &_uri)
{
  if (_uri.rfind("file://", 0) == 0)
    return _uri.substr(7);
  return _uri;
}

std::string StripModelPrefix(const std::string &_uri)
{
  if (_uri.rfind("model://", 0) == 0)
    return _uri.substr(8);
  if (_uri.rfind("package://", 0) == 0)
    return _uri.substr(10);
  return _uri;
}

std::vector<std::string> SplitEnvPaths(const char *_envName)
{
  std::vector<std::string> out;
  const char *val = std::getenv(_envName);
  if (!val || val[0] == '\0')
    return out;
  std::stringstream ss(val);
  std::string item;
  while (std::getline(ss, item, ':'))
  {
    if (!item.empty())
      out.push_back(item);
  }
  return out;
}

proto::AssetKind GuessAssetKind(const std::string &_path)
{
  std::string ext = fs::path(_path).extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  if (ext == ".glb" || ext == ".gltf") return proto::AssetKind::MeshGltf;
  if (ext == ".usd" || ext == ".usda" || ext == ".usdc")
    return proto::AssetKind::MeshUsd;
  if (ext == ".dae") return proto::AssetKind::MeshCollada;
  if (ext == ".obj") return proto::AssetKind::MeshObj;
  if (ext == ".stl") return proto::AssetKind::MeshStl;
  if (ext == ".png" || ext == ".jpg" || ext == ".jpeg" || ext == ".ktx2" ||
      ext == ".tga" || ext == ".bmp")
    return proto::AssetKind::Texture2D;
  if (ext == ".hdr" || ext == ".exr") return proto::AssetKind::EnvironmentHdr;
  if (ext == ".mtlx") return proto::AssetKind::MaterialX;
  if (ext == ".ies") return proto::AssetKind::IesProfile;
  return proto::AssetKind::Unknown;
}

void SegmentationPaletteColor(
    uint32_t _id, uint8_t &_r, uint8_t &_g, uint8_t &_b)
{
  if (_id == 0u)
  {
    _r = _g = _b = 0u;
    return;
  }
  // Golden-ratio bit-mix palette for distinct semantic/panoptic visualization
  uint32_t h = _id * 2654435761u;
  h ^= (h >> 16);
  _r = static_cast<uint8_t>(64u + ((h >> 0) & 0xBFu));
  _g = static_cast<uint8_t>(64u + ((h >> 8) & 0xBFu));
  _b = static_cast<uint8_t>(64u + ((h >> 16) & 0xBFu));
}

bool TryPropFloat(const proto::PropertyKV &_kv, float &_out)
{
  if (_kv.type == proto::PropertyValueType::Float32)
  {
    _out = _kv.vec_val[0];
    return true;
  }
  if (_kv.type == proto::PropertyValueType::Float64)
  {
    _out = static_cast<float>(_kv.double_val);
    return true;
  }
  if (_kv.type == proto::PropertyValueType::Int64)
  {
    _out = static_cast<float>(_kv.int_val);
    return true;
  }
  return false;
}

bool TryPropDouble(const proto::PropertyKV &_kv, double &_out)
{
  if (_kv.type == proto::PropertyValueType::Float64)
  {
    _out = _kv.double_val;
    return true;
  }
  if (_kv.type == proto::PropertyValueType::Float32)
  {
    _out = static_cast<double>(_kv.vec_val[0]);
    return true;
  }
  if (_kv.type == proto::PropertyValueType::Int64)
  {
    _out = static_cast<double>(_kv.int_val);
    return true;
  }
  return false;
}

bool TryPropInt64(const proto::PropertyKV &_kv, int64_t &_out)
{
  if (_kv.type == proto::PropertyValueType::Int64)
  {
    _out = _kv.int_val;
    return true;
  }
  if (_kv.type == proto::PropertyValueType::Bool)
  {
    _out = _kv.bool_val ? 1 : 0;
    return true;
  }
  if (_kv.type == proto::PropertyValueType::Float32)
  {
    _out = static_cast<int64_t>(_kv.vec_val[0]);
    return true;
  }
  if (_kv.type == proto::PropertyValueType::Float64)
  {
    _out = static_cast<int64_t>(_kv.double_val);
    return true;
  }
  return false;
}

bool TryPropBool(const proto::PropertyKV &_kv, bool &_out)
{
  if (_kv.type == proto::PropertyValueType::Bool)
  {
    _out = _kv.bool_val;
    return true;
  }
  if (_kv.type == proto::PropertyValueType::Int64)
  {
    _out = (_kv.int_val != 0);
    return true;
  }
  return false;
}

bool TryPropVec4(const proto::PropertyKV &_kv, float _out[4])
{
  if (_kv.type == proto::PropertyValueType::Vec4f)
  {
    _out[0] = _kv.vec_val[0];
    _out[1] = _kv.vec_val[1];
    _out[2] = _kv.vec_val[2];
    _out[3] = _kv.vec_val[3];
    return true;
  }
  if (_kv.type == proto::PropertyValueType::Vec3f)
  {
    _out[0] = _kv.vec_val[0];
    _out[1] = _kv.vec_val[1];
    _out[2] = _kv.vec_val[2];
    _out[3] = 1.0f;
    return true;
  }
  return false;
}

bool IsExplicitColorConvertFormat(uint32_t _pf) noexcept
{
  return _pf == kPfB8G8R8 || _pf == kPfL8 || _pf == kPfL16 ||
         _pf == kPfFloat32R;
}

uint32_t BytesPerPixelForColorFormat(uint32_t _pf) noexcept
{
  switch (_pf)
  {
    case kPfL8:
      return 1u;
    case kPfL16:
      return 2u;
    case kPfR8G8B8:
    case kPfB8G8R8:
      return 3u;
    case kPfFloat32R:
    case kPfR8G8B8A8:
    default:
      return 4u;
  }
}

void ConvertRgba8ToTargetFormat(
    const uint8_t *_rgba,
    uint32_t _w,
    uint32_t _h,
    uint32_t _targetPf,
    uint8_t *_dst,
    uint32_t &_outStrideBytes,
    uint32_t &_outPf,
    uint32_t &_outMaskBit)
{
  const size_t n = static_cast<size_t>(_w) * _h;
  if (_targetPf == kPfB8G8R8)
  {
    for (size_t i = 0; i < n; ++i)
    {
      _dst[i * 3u + 0u] = _rgba[i * 4u + 2u];
      _dst[i * 3u + 1u] = _rgba[i * 4u + 1u];
      _dst[i * 3u + 2u] = _rgba[i * 4u + 0u];
    }
    _outStrideBytes = _w * 3u;
    _outPf = kPfB8G8R8;
    _outMaskBit = proto::kSensorOutRgb;
    return;
  }
  if (_targetPf == kPfL8)
  {
    for (size_t i = 0; i < n; ++i)
    {
      const double lum = 0.299 * _rgba[i * 4u + 0u] +
                         0.587 * _rgba[i * 4u + 1u] +
                         0.114 * _rgba[i * 4u + 2u];
      _dst[i] = static_cast<uint8_t>(std::clamp(std::lround(lum), 0l, 255l));
    }
    _outStrideBytes = _w;
    _outPf = kPfL8;
    _outMaskBit = proto::kSensorOutRgb;
    return;
  }
  if (_targetPf == kPfL16)
  {
    auto *dst16 = reinterpret_cast<uint16_t *>(_dst);
    for (size_t i = 0; i < n; ++i)
    {
      const double lum = 0.299 * _rgba[i * 4u + 0u] +
                         0.587 * _rgba[i * 4u + 1u] +
                         0.114 * _rgba[i * 4u + 2u];
      dst16[i] = static_cast<uint16_t>(
          std::clamp(std::lround(lum * 257.0), 0l, 65535l));
    }
    _outStrideBytes = _w * 2u;
    _outPf = kPfL16;
    _outMaskBit = proto::kSensorOutRgb;
    return;
  }
  if (_targetPf == kPfFloat32R)
  {
    auto *dstF = reinterpret_cast<float *>(_dst);
    for (size_t i = 0; i < n; ++i)
    {
      const float lum = (0.299f * _rgba[i * 4u + 0u] +
                         0.587f * _rgba[i * 4u + 1u] +
                         0.114f * _rgba[i * 4u + 2u]) /
                        255.0f;
      dstF[i] = lum;
    }
    _outStrideBytes = _w * 4u;
    _outPf = kPfFloat32R;
    _outMaskBit = proto::kSensorOutRgb;
    return;
  }
  if (_targetPf == kPfR8G8B8)
  {
    for (size_t i = 0; i < n; ++i)
    {
      _dst[i * 3u + 0u] = _rgba[i * 4u + 0u];
      _dst[i * 3u + 1u] = _rgba[i * 4u + 1u];
      _dst[i * 3u + 2u] = _rgba[i * 4u + 2u];
    }
    _outStrideBytes = _w * 3u;
    _outPf = kPfR8G8B8;
    _outMaskBit = proto::kSensorOutRgb;
    return;
  }
  std::memcpy(_dst, _rgba, n * 4u);
  _outStrideBytes = _w * 4u;
  _outPf = kPfR8G8B8A8;
  _outMaskBit = proto::kSensorOutRgba;
}

// Compute exact OpenGL/Ogre camera view transform matching BaseCamera::ViewMatrix()
// (+X right, +Y up, -Z forward).
void ComputeCameraGlView(
    const gz::math::Pose3d &_camWorldPose,
    gz::math::Matrix3d &_outRGlWorld,
    gz::math::Vector3d &_outTGl,
    gz::math::Quaterniond &_outQGlWorld)
{
  gz::math::Matrix3d r(_camWorldPose.Rot());
  const gz::math::Matrix3d tf(0.0, 0.0, -1.0,
                              -1.0, 0.0,  0.0,
                               0.0, 1.0,  0.0);
  r = r * tf;
  r.Transpose();
  _outRGlWorld = r;
  _outTGl = -(r * _camWorldPose.Pos());
  _outQGlWorld = gz::math::Quaterniond(r);
  _outQGlWorld.Normalize();
}

// Compute exact OpenGL [-1, +1] NDC projection matrix matching Filament/BaseCamera.
gz::math::Matrix4d ComputeCameraGlProj(
    uint32_t _w,
    uint32_t _h,
    double _hfov,
    double _nearClip,
    double _farClip,
    bool _isOrtho,
    double _customAspect,
    bool _hasCustomProj,
    const double _customProj[16])
{
  if (_hasCustomProj && _customProj)
  {
    gz::math::Matrix4d m;
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c)
        m(r, c) = _customProj[r * 4 + c];
    return m;
  }
  const double aspect =
      (_customAspect > 1e-4)
          ? _customAspect
          : (static_cast<double>(std::max(1u, _w)) /
             static_cast<double>(std::max(1u, _h)));
  const double n = std::max(1e-4, _nearClip);
  const double f = std::max(n + 1e-3, _farClip);
  gz::math::Matrix4d m = gz::math::Matrix4d::Zero;
  if (_isOrtho)
  {
    const double halfH = 10.0;
    const double halfW = halfH * aspect;
    m(0, 0) = 1.0 / halfW;
    m(1, 1) = 1.0 / halfH;
    m(2, 2) = -2.0 / (f - n);
    m(2, 3) = -(f + n) / (f - n);
    m(3, 3) = 1.0;
  }
  else
  {
    const double fx = 1.0 / std::tan(_hfov * 0.5);
    const double fy = fx * aspect;
    m(0, 0) = fx;
    m(1, 1) = fy;
    m(2, 2) = -(f + n) / (f - n);
    m(2, 3) = -(2.0 * f * n) / (f - n);
    m(3, 2) = -1.0;
  }
  return m;
}

}  // namespace

// ===========================================================================
// Lifecycle
// ===========================================================================

RemoteFilamentServer::RemoteFilamentServer(FilamentServerOptions _opts)
    : opts_(std::move(_opts)),
      serverInstanceId_(gNextServerInstanceId.fetch_add(1u, std::memory_order_relaxed))
{
  this->sensorBufferKind_ = proto::PreferredSensorBufferKind();
  if (const char *p = std::getenv("GZ_REMOTE_PROFILE");
      p && p[0] != '\0' && std::string(p) != "0")
  {
    this->prof_.enabled = true;
  }
}

RemoteFilamentServer::~RemoteFilamentServer()
{
  this->Shutdown();
}

void RemoteFilamentServer::SensorProfileStats::MaybeLogAndReset(bool _force)
{
  if (!this->enabled || this->batches == 0)
    return;
  if (!_force && this->batches < 120)
    return;
  const double nb = static_cast<double>(this->batches);
  std::cerr << "[REMOTE_FILAMENT_PROFILE] batches=" << this->batches
            << " avg_items=" << (static_cast<double>(this->totalItems) / nb)
            << " avg_reply_KB="
            << (static_cast<double>(this->totalReplyBytes) / nb / 1024.0)
            << " | per-batch_us: queue=" << (this->sumQueueWaitUs / nb)
            << " drain=" << (this->sumDrainDeltasUs / nb)
            << " gpuSub=" << (this->sumGpuSubmitUs / nb)
            << " lidarCpu=" << (this->sumLidarCpuUs / nb)
            << " gpuWait=" << (this->sumGpuWaitUs / nb)
            << " post=" << (this->sumPostProcessUs / nb)
            << " enc=" << (this->sumEncodeUs / nb)
            << " handleTotal=" << (this->sumTotalHandleUs / nb)
            << " | counts: cam=" << this->camCount
            << " rgbd=" << this->rgbdCount
            << " lidar=" << this->lidarCount << std::endl;
  *this = SensorProfileStats{};
  this->enabled = true;
}

bool RemoteFilamentServer::Init()
{
  ScopedAutoreleasePool arp;
  if (this->initialized_)
    return true;

  this->stopping_.store(false, std::memory_order_release);

  this->opts_.engineOpts.verbose = this->opts_.verbose;
  this->opts_.engineOpts.isSensorWorker = this->opts_.isSensorWorker;
  this->engine_ = std::make_unique<FilamentSceneEngine>(this->opts_.engineOpts);
  if (!this->engine_->Init())
  {
    std::cerr << "[gz_remote_filament_server] Failed to initialize Filament engine"
              << std::endl;
    this->engine_.reset();
    return false;
  }

  // Pre-warm depth material instance before any frames start
  (void)this->engine_->GetDepthMaterialInstance();

  // Apply CLI rect lights (e.g. from --rect-light / ExternalRendererSystem)
  for (const auto &rl : this->opts_.rectLights)
  {
    this->engine_->CreateCliRectLight(
        rl.pose, rl.width, rl.height, rl.r, rl.g, rl.b, rl.intensity, rl.range);
  }

  if (!this->InitTransport())
  {
    this->Shutdown();
    return false;
  }

  if (this->opts_.enableDefaultViewport || !this->opts_.screenshotPath.empty())
  {
    if (!this->EnsureDefaultViewport())
    {
      std::cerr << "[gz_remote_filament_server] Failed to initialize default viewport"
                << std::endl;
      this->Shutdown();
      return false;
    }
  }

  this->initialized_ = true;
  const char *sensorBufStr = "inline";
  if (this->opts_.inprocApi &&
      this->sensorBufferKind_ != proto::BufferKind::InlineCpu)
  {
    sensorBufStr = this->transport_.HasZenoh() ? "inproc+ext" : "inproc";
  }
  else if (this->sensorBufferKind_ == proto::BufferKind::IosurfaceRing)
  {
    sensorBufStr = "iosurface";
  }
  else if (this->sensorBufferKind_ == proto::BufferKind::PosixShmRing)
  {
    sensorBufStr = "shm";
  }

  std::cerr << "[gz_remote_filament_server] Ready: session='" << this->opts_.session
            << "' endpoint='" << this->opts_.endpoint << "' backend='"
            << this->engine_->BackendDisplayName() << "' quality="
            << static_cast<int>(this->engine_->QualityState().tier)
            << " inproc=" << (this->transport_.HasInProc() ? "on" : "off")
            << " zenoh=" << (this->transport_.HasZenoh() ? "on" : "off")
            << " zenoh_shm=" << (this->transport_.HasShm() ? "on" : "off")
            << " sensor_buf=" << sensorBufStr
            << " target_fps=" << this->opts_.targetFps << std::endl;
  return true;
}

bool RemoteFilamentServer::InitTransport()
{
  if (!this->transport_.Open(
          this->opts_.endpoint, true, 64u * 1024u * 1024u,
          this->opts_.inprocApi))
  {
    std::cerr << "[gz_remote_filament_server] Failed to open transport on "
              << this->opts_.endpoint << std::endl;
    return false;
  }

  const std::string &s = this->opts_.session;

  auto regSingleRpc = [this](const std::string &_key, RpcKind _kind,
                             bool _highPrio) -> bool {
    return this->transport_.DeclareQueryable(
        _key,
        [this, _kind, _highPrio](const uint8_t *_reqData, size_t _reqLen,
                                 std::vector<uint8_t> &_replyOut) -> bool {
          std::vector<std::vector<uint8_t>> replies;
          if (!this->EnqueueRpcAndWait(_kind, _reqData, _reqLen, replies,
                                       _highPrio) ||
              replies.empty())
          {
            return false;
          }
          _replyOut = std::move(replies.front());
          return true;
        });
  };

  bool ok = true;
  ok = ok && regSingleRpc(proto::topics::HandshakeQuery(s), RpcKind::Handshake,
                          false);
  ok = ok && regSingleRpc(proto::topics::SceneMetaQuery(s), RpcKind::SceneMeta,
                          false);
  ok = ok && regSingleRpc(proto::topics::RayPickQuery(s), RpcKind::RayPick,
                          false);
  ok = ok && this->transport_.DeclareDirectQueryable(
      proto::topics::SensorBatchQuery(s),
      [this](const uint8_t *_reqData, size_t _reqLen,
             const proto::RemoteTransport::DirectReplySink &_reply) {
        this->EnqueueSensorBatchDirectAndWait(_reqData, _reqLen, _reply);
      });
  ok = ok && regSingleRpc(proto::topics::ViewportConfigQuery(s),
                          RpcKind::ViewportConfig, false);
  ok = ok && regSingleRpc(proto::topics::AssetBlobQuery(s), RpcKind::AssetBlob,
                          false);
  ok = ok && regSingleRpc(proto::topics::RendererSettingsQuery(s),
                          RpcKind::RendererSettings, false);

  ok = ok && this->transport_.DeclareMultiReplyQueryable(
      proto::topics::SnapshotQuery(s),
      [this](const uint8_t *_reqData, size_t _reqLen,
             const proto::RemoteTransport::ReplySender &_sendReply) {
        std::vector<std::vector<uint8_t>> replies;
        if (this->EnqueueRpcAndWait(RpcKind::Snapshot, _reqData, _reqLen,
                                    replies, false))
        {
          for (const auto &chunk : replies)
            _sendReply(chunk);
        }
      });

  ok = ok && this->transport_.DeclareSubscriber(
      proto::topics::SceneDeltaPub(s),
      [this](const uint8_t *_data, size_t _len, bool /*_isShm*/) {
        proto::SceneDeltaBatch batch;
        if (!proto::Decode(_data, _len, batch))
        {
          if (this->opts_.verbose)
          {
            std::cerr << "[gz_remote_filament_server] Failed to decode "
                         "SceneDeltaBatch ("
                      << _len << " bytes)" << std::endl;
          }
          return;
        }
        {
          std::lock_guard<std::mutex> lk(this->queueMtx_);
          this->deltaQueue_.push_back(std::move(batch));
        }
        this->wakeCv_.notify_one();
      });

  ok = ok && this->transport_.DeclareSubscriber(
      proto::topics::ClientDisconnectPub(s),
      [this](const uint8_t *_data, size_t _len, bool /*_isShm*/) {
        proto::ClientDisconnect msg;
        if (!proto::Decode(_data, _len, msg))
          return;
        {
          std::lock_guard<std::mutex> lk(this->queueMtx_);
          this->disconnectQueue_.push_back(std::move(msg));
        }
        this->wakeCv_.notify_one();
      });

  return ok;
}

void RemoteFilamentServer::AbortPendingRpcs()
{
  std::deque<std::shared_ptr<PendingRpc>> pendingSensors;
  std::deque<std::shared_ptr<PendingRpc>> pendingCtrl;
  {
    std::lock_guard<std::mutex> lk(this->queueMtx_);
    pendingSensors.swap(this->sensorBatchQueue_);
    pendingCtrl.swap(this->rpcQueue_);
  }
  for (auto &req : pendingSensors)
  {
    {
      std::lock_guard<std::mutex> slk(req->sinkMtx);
      req->sinkAlive = false;
      req->directSink = nullptr;
    }
    try
    {
      req->promise.set_value({});
    }
    catch (...)
    {
    }
  }
  for (auto &req : pendingCtrl)
  {
    try
    {
      req->promise.set_value({});
    }
    catch (...)
    {
    }
  }
}

void RemoteFilamentServer::RequestStop()
{
  this->stopping_.store(true, std::memory_order_release);
  this->wakeCv_.notify_all();
}

void RemoteFilamentServer::Shutdown()
{
  ScopedAutoreleasePool arp;
  this->prof_.MaybeLogAndReset(true);
  this->stopping_.store(true, std::memory_order_release);
  this->wakeCv_.notify_all();

  this->AbortPendingRpcs();
  this->transport_.Close();
  this->AbortPendingRpcs();

  for (auto &[key, vp] : this->viewports_)
  {
    if (!vp)
      continue;
    vp->shmWriter.Close(true);
    if (this->engine_ && vp->ownedCamView)
      this->engine_->DestroyCameraView(vp->ownedCamView);
    vp->camView = nullptr;
  }
  this->viewports_.clear();

  std::vector<std::string> nsNames;
  nsNames.reserve(this->namespaces_.size());
  for (const auto &kv : this->namespaces_)
    nsNames.push_back(kv.first);
  for (const auto &name : nsNames)
    this->ClearNamespace(name);
  this->namespaces_.clear();
  this->clients_.clear();
  this->tlas_.Clear();

  if (this->engine_)
  {
    this->engine_->Shutdown();
    this->engine_.reset();
  }

  this->initialized_ = false;
}

bool RemoteFilamentServer::EnqueueRpcAndWait(
    RpcKind _kind,
    const uint8_t *_reqData,
    size_t _reqLen,
    std::vector<std::vector<uint8_t>> &_repliesOut,
    bool _highPriority)
{
  if (this->stopping_.load(std::memory_order_acquire))
    return false;

  auto req = std::make_shared<PendingRpc>();
  req->kind = _kind;
  req->enqueuedAt = Clock::now();
  if (_reqData && _reqLen > 0)
    req->reqPayload.assign(_reqData, _reqData + _reqLen);
  auto fut = req->promise.get_future();

  {
    std::lock_guard<std::mutex> lk(this->queueMtx_);
    if (this->stopping_.load(std::memory_order_acquire))
      return false;
    if (_highPriority)
      this->sensorBatchQueue_.push_back(req);
    else
      this->rpcQueue_.push_back(req);
  }
  this->wakeCv_.notify_one();

  while (fut.wait_for(std::chrono::milliseconds(100)) !=
         std::future_status::ready)
  {
    if (this->stopping_.load(std::memory_order_acquire))
      return false;
  }

  _repliesOut = fut.get();
  return !_repliesOut.empty();
}

bool RemoteFilamentServer::EnqueueSensorBatchDirectAndWait(
    const uint8_t *_reqData,
    size_t _reqLen,
    const proto::RemoteTransport::DirectReplySink &_sink)
{
  if (this->stopping_.load(std::memory_order_acquire))
    return false;

  auto req = std::make_shared<PendingRpc>();
  req->kind = RpcKind::SensorBatch;
  req->enqueuedAt = Clock::now();
  req->sinkAlive = true;
  req->directSink = &_sink;
  if (_reqData && _reqLen > 0)
    req->reqPayload.assign(_reqData, _reqData + _reqLen);
  auto fut = req->promise.get_future();

  {
    std::lock_guard<std::mutex> lk(this->queueMtx_);
    if (this->stopping_.load(std::memory_order_acquire))
      return false;
    this->sensorBatchQueue_.push_back(req);
  }
  this->wakeCv_.notify_one();

  while (fut.wait_for(std::chrono::milliseconds(100)) !=
         std::future_status::ready)
  {
    if (this->stopping_.load(std::memory_order_acquire))
    {
      std::lock_guard<std::mutex> slk(req->sinkMtx);
      req->sinkAlive = false;
      req->directSink = nullptr;
      return false;
    }
  }

  (void)fut.get();
  return true;
}

// ===========================================================================
// Main Loop (Strict Sensor Priority Over Viewport Frames)
// ===========================================================================

int RemoteFilamentServer::Run(std::atomic<bool> &_stopFlag)
{
  const auto frameInterval = (this->opts_.targetFps > 0.0)
      ? std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / this->opts_.targetFps))
      : Clock::duration::zero();

  auto nextViewportTick = Clock::now();
  auto lastGcCheck = Clock::now();

  while (!_stopFlag.load(std::memory_order_acquire) &&
         !this->stopping_.load(std::memory_order_acquire))
  {
    ScopedAutoreleasePool arp;
    // 1. Disconnects & idle client GC
    this->DrainDisconnects();
    const auto now = Clock::now();
    if (this->opts_.clientTimeoutSec > 0.0 &&
        (now - lastGcCheck) >= std::chrono::milliseconds(500))
    {
      this->GarbageCollectTimedOutClients();
      lastGcCheck = now;
    }

    // 2. Apply all pending scene deltas before any sensor render or RPC
    this->DrainDeltas();

    // 3. STRICT PRIORITY: process all pending SensorBatch RPCs before viewport!
    bool processedSensors = false;
    {
      std::lock_guard<std::mutex> lk(this->queueMtx_);
      processedSensors = !this->sensorBatchQueue_.empty();
    }
    if (processedSensors)
    {
      this->ProcessSensorBatches();
      if (frameInterval > Clock::duration::zero())
      {
        const auto afterSensors = Clock::now();
        if (nextViewportTick < afterSensors)
          nextViewportTick = afterSensors;
      }
      continue;
    }

    // 4. Process control/query RPCs
    this->ProcessControlRpcs();

    {
      std::lock_guard<std::mutex> lk(this->queueMtx_);
      if (!this->sensorBatchQueue_.empty())
        continue;
    }

    // 5. Render active GUI viewports if due
    bool hasActiveViewport = false;
    for (const auto &[key, vp] : this->viewports_)
    {
      if (vp && vp->active && vp->camView && vp->shmWriter.IsOpen())
      {
        hasActiveViewport = true;
        break;
      }
    }

    if (hasActiveViewport)
    {
      const auto tNow = Clock::now();
      if (frameInterval == Clock::duration::zero() || tNow >= nextViewportTick)
      {
        this->RenderDueViewports();
        if (this->opts_.exitAfterScreenshot && this->screenshotSaved_)
          break;
        if (this->opts_.maxFrames > 0 &&
            this->totalViewportFrames_ >= this->opts_.maxFrames)
        {
          break;
        }
        if (frameInterval > Clock::duration::zero())
        {
          nextViewportTick += frameInterval;
          const auto afterVp = Clock::now();
          if (nextViewportTick < afterVp)
            nextViewportTick = afterVp;
        }
      }
    }

    // 6. Sleep until either work arrives or next viewport deadline
    if (!hasActiveViewport || frameInterval > Clock::duration::zero())
    {
      const auto wakeTarget = hasActiveViewport
          ? nextViewportTick
          : (Clock::now() + std::chrono::milliseconds(50));
      std::unique_lock<std::mutex> lk(this->queueMtx_);
      this->wakeCv_.wait_until(lk, wakeTarget, [&]() {
        return _stopFlag.load(std::memory_order_acquire) ||
               this->stopping_.load(std::memory_order_acquire) ||
               !this->sensorBatchQueue_.empty() || !this->rpcQueue_.empty() ||
               !this->deltaQueue_.empty() || !this->disconnectQueue_.empty();
      });
    }
  }

  this->prof_.MaybeLogAndReset(true);
  this->stopping_.store(true, std::memory_order_release);
  this->AbortPendingRpcs();
  return 0;
}

void RemoteFilamentServer::DrainDisconnects()
{
  std::deque<proto::ClientDisconnect> msgs;
  {
    std::lock_guard<std::mutex> lk(this->queueMtx_);
    msgs.swap(this->disconnectQueue_);
  }
  for (const auto &msg : msgs)
    this->RemoveClient(msg.client_id, msg.namespace_prefix);
}

void RemoteFilamentServer::GarbageCollectTimedOutClients()
{
  if (this->opts_.clientTimeoutSec <= 0.0)
    return;

  const auto now = Clock::now();
  const auto timeoutDur = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(this->opts_.clientTimeoutSec));

  std::vector<std::pair<uint64_t, std::string>> expired;
  for (const auto &[cid, cs] : this->clients_)
  {
    if (cs.role == proto::ClientRole::Authoritative)
      continue;
    if ((now - cs.lastActivity) > timeoutDur)
      expired.emplace_back(cid, cs.namespacePrefix);
  }

  for (const auto &[cid, ns] : expired)
  {
    std::cerr << "[gz_remote_filament_server] GC timed-out client_id=" << cid
              << " namespace='" << ns << "'" << std::endl;
    this->RemoveClient(cid, ns);
  }
}

void RemoteFilamentServer::RemoveClient(
    uint64_t _clientId, const std::string &_nsPrefix)
{
  std::string nsToClear = _nsPrefix;
  bool wasAuthoritative = false;

  if (auto it = this->clients_.find(_clientId); it != this->clients_.end())
  {
    if (nsToClear.empty())
      nsToClear = it->second.namespacePrefix;
    wasAuthoritative =
        (it->second.role == proto::ClientRole::Authoritative) ||
        (_clientId == this->authoritativeClientId_);
    this->clients_.erase(it);
  }
  else if (_clientId != 0 && _clientId == this->authoritativeClientId_)
  {
    wasAuthoritative = true;
    if (nsToClear.empty())
      nsToClear = "world";
  }

  // Destroy any viewports owned by this client
  for (auto it = this->viewports_.begin(); it != this->viewports_.end();)
  {
    if (it->first.clientId == _clientId)
    {
      auto &vp = it->second;
      if (vp)
      {
        vp->shmWriter.Close(true);
        if (this->engine_ && vp->ownedCamView)
          this->engine_->DestroyCameraView(vp->ownedCamView);
        vp->camView = nullptr;
      }
      it = this->viewports_.erase(it);
    }
    else
    {
      ++it;
    }
  }

  if (wasAuthoritative)
  {
    this->authoritativePresent_ = false;
    this->authoritativeClientId_ = 0;
    this->ClearNamespace("world");
    this->worldEpoch_ += 1;
    this->worldLatestSeq_ = 0;
    if (this->opts_.verbose)
    {
      std::cerr << "[gz_remote_filament_server] Authoritative client "
                << _clientId << " disconnected; world cleared, epoch="
                << this->worldEpoch_ << std::endl;
    }
    return;
  }

  if (!nsToClear.empty() && nsToClear != "world")
  {
    this->ClearNamespace(nsToClear);
    this->namespaces_.erase(nsToClear);
    if (this->opts_.verbose)
    {
      std::cerr << "[gz_remote_filament_server] Garbage-collected overlay client "
                << _clientId << " namespace='" << nsToClear << "'" << std::endl;
    }
  }

  // Standalone clients without an authoritative server receive namespacePrefix
  // "world" on handshake while RemoteRenderEngine sends their deltas under
  // "gui/<client_id>"; clean up that namespace on disconnect too.
  if (_clientId != 0)
  {
    const std::string guiNs = "gui/" + std::to_string(_clientId);
    if (guiNs != nsToClear &&
        this->namespaces_.find(guiNs) != this->namespaces_.end())
    {
      this->ClearNamespace(guiNs);
      this->namespaces_.erase(guiNs);
      if (this->opts_.verbose)
      {
        std::cerr << "[gz_remote_filament_server] Garbage-collected client "
                  << _clientId << " namespace='" << guiNs << "'" << std::endl;
      }
    }
  }
}

void RemoteFilamentServer::DrainDeltas()
{
  std::deque<proto::SceneDeltaBatch> batches;
  {
    std::lock_guard<std::mutex> lk(this->queueMtx_);
    batches.swap(this->deltaQueue_);
  }
  for (const auto &batch : batches)
    this->ApplyDeltaBatch(batch);
}

void RemoteFilamentServer::ProcessSensorBatches()
{
  while (!this->stopping_.load(std::memory_order_acquire))
  {
    std::shared_ptr<PendingRpc> req;
    {
      std::lock_guard<std::mutex> lk(this->queueMtx_);
      if (this->sensorBatchQueue_.empty())
        break;
      req = std::move(this->sensorBatchQueue_.front());
      this->sensorBatchQueue_.pop_front();
    }
    const auto tDeq = Clock::now();
    this->DrainDeltas();
    const auto tAfterDrain = Clock::now();
    size_t replyBytes = 0;
    std::vector<std::vector<uint8_t>> replies;
    {
      std::lock_guard<std::mutex> slk(req->sinkMtx);
      if (req->sinkAlive && req->directSink)
      {
        replyBytes = this->HandleSensorBatchDirect(
            req->reqPayload.data(), req->reqPayload.size(),
            req->directSink, nullptr);
      }
      else if (!req->directSink &&
               !this->stopping_.load(std::memory_order_acquire))
      {
        std::vector<uint8_t> fallback;
        replyBytes = this->HandleSensorBatchDirect(
            req->reqPayload.data(), req->reqPayload.size(),
            nullptr, &fallback);
        if (!fallback.empty())
          replies.push_back(std::move(fallback));
      }
    }
    const auto tAfterHandle = Clock::now();
    if (this->prof_.enabled)
    {
      this->prof_.sumQueueWaitUs +=
          std::chrono::duration<double, std::micro>(tDeq - req->enqueuedAt).count();
      this->prof_.sumDrainDeltasUs +=
          std::chrono::duration<double, std::micro>(tAfterDrain - tDeq).count();
      this->prof_.sumTotalHandleUs +=
          std::chrono::duration<double, std::micro>(tAfterHandle - tAfterDrain).count();
      this->prof_.totalReplyBytes += replyBytes;
      this->prof_.batches += 1;
      this->prof_.MaybeLogAndReset(false);
    }
    try
    {
      req->promise.set_value(std::move(replies));
    }
    catch (...)
    {
    }
  }
}

void RemoteFilamentServer::ProcessControlRpcs()
{
  while (!this->stopping_.load(std::memory_order_acquire))
  {
    std::shared_ptr<PendingRpc> req;
    {
      std::lock_guard<std::mutex> lk(this->queueMtx_);
      if (!this->sensorBatchQueue_.empty())
        break;
      if (this->rpcQueue_.empty())
        break;
      req = std::move(this->rpcQueue_.front());
      this->rpcQueue_.pop_front();
    }

    this->DrainDeltas();

    std::vector<std::vector<uint8_t>> replies;
    const uint8_t *d = req->reqPayload.data();
    const size_t n = req->reqPayload.size();

    switch (req->kind)
    {
      case RpcKind::Handshake:
        replies.push_back(this->HandleHandshake(d, n));
        break;
      case RpcKind::Snapshot:
        replies = this->HandleSnapshot(d, n);
        break;
      case RpcKind::SceneMeta:
        replies.push_back(this->HandleSceneMeta(d, n));
        break;
      case RpcKind::RayPick:
        replies.push_back(this->HandleRayPick(d, n));
        break;
      case RpcKind::ViewportConfig:
        replies.push_back(this->HandleViewportConfig(d, n));
        break;
      case RpcKind::AssetBlob:
        replies.push_back(this->HandleAssetBlob(d, n));
        break;
      case RpcKind::RendererSettings:
        replies.push_back(this->HandleRendererSettings(d, n));
        break;
      case RpcKind::SensorBatch:
        replies.push_back(this->HandleSensorBatch(d, n));
        break;
    }

    try
    {
      req->promise.set_value(std::move(replies));
    }
    catch (...)
    {
    }
  }
}

// ===========================================================================
// Protocol v2 RPC Handlers
// ===========================================================================

uint64_t RemoteFilamentServer::CapabilitiesMask() const
{
  return proto::kCapRayTracing | proto::kCapRayTable | proto::kCapAreaLights |
         proto::kCapHdriSky | proto::kCapSegmentation | proto::kCapThermal |
         proto::kCapBoundingBox | proto::kCapWideAngle;
}

std::vector<uint8_t> RemoteFilamentServer::HandleHandshake(
    const uint8_t *_data, size_t _len)
{
  proto::HandshakeRequest req;
  proto::HandshakeReply rep;
  rep.protocol_version = proto::kProtocolVersion;
  rep.backend_name =
      "gz_remote_filament_server(" +
      (this->engine_ ? this->engine_->BackendShortName() : std::string("none")) +
      ")";
  rep.capabilities_mask = this->CapabilitiesMask();
  rep.supported_transports = proto::kTransportShm;
  if (this->transport_.HasInProc())
    rep.supported_transports |= proto::kTransportInProc;

  if (!proto::Decode(_data, _len, req))
  {
    rep.accepted = 0;
    rep.error_message = "Malformed HandshakeRequest";
    return proto::Encode(rep);
  }

  if (req.protocol_version != proto::kProtocolVersion)
  {
    rep.accepted = 0;
    rep.error_message = "Unsupported protocol version: " +
                        std::to_string(req.protocol_version);
    return proto::Encode(rep);
  }

  const uint64_t cid = this->nextClientId_++;
  ClientSession cs;
  cs.clientId = cid;
  cs.role = req.role;
  cs.clientName = req.client_name;
  cs.assetRootUris = req.asset_root_uris;
  cs.lastActivity = Clock::now();
  cs.isInProc = ((req.supported_transports & proto::kTransportInProc) != 0u) &&
                (this->opts_.inprocApi != nullptr);
  cs.active = true;

  if (req.role == proto::ClientRole::Authoritative)
  {
    bool needWorldReset = (this->authoritativeClientId_ != 0);
    // Standalone-before-Authoritative demotion: if a standalone GUI client
    // joined first and wrote into "world", demote it cleanly to gui/<cid> and
    // reset "world" + bump epoch for the new authoritative server.
    for (auto &[existingId, existingCs] : this->clients_)
    {
      if (existingCs.role == proto::ClientRole::Standalone &&
          existingCs.namespacePrefix == "world")
      {
        needWorldReset = true;
        existingCs.namespacePrefix = "gui/" + std::to_string(existingId);
        this->GetOrCreateNamespace(existingCs.namespacePrefix);
        for (auto &[vk, vp] : this->viewports_)
        {
          if (vp && vp->clientId == existingId && vp->namespacePrefix == "world")
            vp->namespacePrefix = existingCs.namespacePrefix;
        }
      }
    }
    if (needWorldReset)
    {
      this->ClearNamespace("world");
      this->worldEpoch_ += 1;
      this->worldLatestSeq_ = 0;
    }
    cs.namespacePrefix = "world";
    this->authoritativeClientId_ = cid;
    this->authoritativePresent_ = true;
  }
  else if (req.role == proto::ClientRole::OverlayClient)
  {
    cs.namespacePrefix = "gui/" + std::to_string(cid);
  }
  else
  {
    cs.namespacePrefix =
        this->authoritativePresent_ ? ("gui/" + std::to_string(cid)) : "world";
  }

  cs.lastEpoch = this->worldEpoch_;
  this->clients_[cid] = cs;
  this->GetOrCreateNamespace(cs.namespacePrefix);

  rep.accepted = 1;
  rep.authoritative_present = this->authoritativePresent_ ? 1 : 0;
  rep.client_id = cid;
  rep.world_epoch = this->worldEpoch_;

  if (this->opts_.verbose)
  {
    std::cerr << "[gz_remote_filament_server] Handshake accepted: client_id="
              << cid << " role=" << static_cast<int>(req.role) << " ns='"
              << cs.namespacePrefix << "' auth_present="
              << static_cast<int>(rep.authoritative_present)
              << " epoch=" << rep.world_epoch << std::endl;
  }
  return proto::Encode(rep);
}

std::vector<std::vector<uint8_t>> RemoteFilamentServer::HandleSnapshot(
    const uint8_t *_data, size_t _len)
{
  proto::SnapshotRequest req;
  if (proto::Decode(_data, _len, req))
    this->TouchClient(req.client_id);

  constexpr size_t kMaxItemsPerChunk = 64u;
  std::vector<proto::SnapshotChunk> chunks;

  auto nextChunk = [&]() -> proto::SnapshotChunk & {
    proto::SnapshotChunk c;
    c.world_epoch = this->worldEpoch_;
    c.batch.namespace_prefix = "world";
    c.batch.world_epoch = this->worldEpoch_;
    c.batch.seq = this->worldLatestSeq_;
    c.batch.clear_namespace = chunks.empty();
    chunks.push_back(std::move(c));
    return chunks.back();
  };

  auto &first = nextChunk();
  if (this->hasWorldSceneConfig_)
  {
    first.batch.has_scene_config = true;
    first.batch.scene_config = this->lastWorldSceneConfig_;
  }

  auto itemCount = [](const proto::SceneDeltaBatch &_b) -> size_t {
    return _b.materials.size() + _b.nodes.size() + _b.lights.size() +
           _b.sensors.size() + _b.dynamic_geoms.size();
  };

  if (auto *world = this->FindNamespace("world"))
  {
    for (const auto &[id, rec] : world->materials)
    {
      if (itemCount(chunks.back().batch) >= kMaxItemsPerChunk)
        nextChunk();
      chunks.back().batch.materials.push_back(rec.spec);
    }
    for (const auto &[id, rec] : world->nodes)
    {
      if (itemCount(chunks.back().batch) >= kMaxItemsPerChunk)
        nextChunk();
      chunks.back().batch.nodes.push_back(rec.spec);
    }
    for (const auto &[id, rec] : world->lights)
    {
      if (itemCount(chunks.back().batch) >= kMaxItemsPerChunk)
        nextChunk();
      chunks.back().batch.lights.push_back(rec.spec);
    }
    for (const auto &[id, rec] : world->sensors)
    {
      if (!rec)
        continue;
      if (itemCount(chunks.back().batch) >= kMaxItemsPerChunk)
        nextChunk();
      chunks.back().batch.sensors.push_back(rec->spec);
    }
    for (const auto &[id, rec] : world->dynamicGeoms)
    {
      if (itemCount(chunks.back().batch) >= kMaxItemsPerChunk)
        nextChunk();
      chunks.back().batch.dynamic_geoms.push_back(rec.spec);
    }
  }

  const uint32_t total = static_cast<uint32_t>(chunks.size());
  std::vector<std::vector<uint8_t>> encoded;
  encoded.reserve(total);
  for (uint32_t i = 0; i < total; ++i)
  {
    chunks[i].chunk_index = i;
    chunks[i].total_chunks = total;
    encoded.push_back(proto::Encode(chunks[i]));
  }
  return encoded;
}

std::vector<uint8_t> RemoteFilamentServer::HandleSceneMeta(
    const uint8_t *_data, size_t _len)
{
  proto::SceneMetaRequest req;
  if (proto::Decode(_data, _len, req))
    this->TouchClient(req.client_id);

  proto::SceneMetaReply rep;
  rep.world_epoch = this->worldEpoch_;
  rep.latest_seq = this->worldLatestSeq_;
  rep.authoritative_present = this->authoritativePresent_ ? 1 : 0;

  if (auto *world = this->FindNamespace("world"))
  {
    // Precompute world matrices, world poses, and parent->children adjacency
    // so link/model parent nodes aggregate tight oriented local AABBs from all
    // descendant visuals (required for SelectEntities wireframes).
    std::unordered_map<uint64_t, gz::math::Matrix4d> worldMats;
    std::unordered_map<uint64_t, gz::math::Pose3d> worldPoses;
    std::unordered_map<uint64_t, bool> isGuiOnlyMap;
    std::unordered_map<uint64_t, std::vector<uint64_t>> childrenOf;
    worldMats.reserve(world->nodes.size());
    worldPoses.reserve(world->nodes.size());
    isGuiOnlyMap.reserve(world->nodes.size());

    for (const auto &[nid, rec] : world->nodes)
    {
      const auto eff = this->ComputeEffectiveNodeState(*world, rec);
      isGuiOnlyMap[nid] = eff.isGuiOnly;
      worldMats[nid] = this->ComputeNodeWorldMatrix(*world, nid, true);
      worldPoses[nid] = this->ComputeNodeWorldPose(*world, nid);
      if (rec.spec.parent_id != 0)
        childrenOf[rec.spec.parent_id].push_back(nid);
    }

    auto accumulateBounds = [&](uint64_t _rootId,
                                const gz::math::Pose3d &_rootWorldPose,
                                gz::math::Vector3d &_wMin,
                                gz::math::Vector3d &_wMax,
                                gz::math::Vector3d &_lMin,
                                gz::math::Vector3d &_lMax) -> bool {
      const gz::math::Pose3d invRoot = _rootWorldPose.Inverse();
      bool any = false;
      std::vector<uint64_t> stack;
      std::unordered_set<uint64_t> visited;
      stack.push_back(_rootId);
      while (!stack.empty())
      {
        const uint64_t cur = stack.back();
        stack.pop_back();
        if (!visited.insert(cur).second)
          continue;
        if (auto git = isGuiOnlyMap.find(cur);
            git != isGuiOnlyMap.end() && git->second)
        {
          continue;
        }

        if (auto nit = world->nodes.find(cur);
            nit != world->nodes.end() && nit->second.visual &&
            nit->second.visual->unscaledLocalAabb.Valid())
        {
          const BvhAabb &ub = nit->second.visual->unscaledLocalAabb;
          const auto &wm = worldMats[cur];
          const double xs[2] = {ub.bmin.x, ub.bmax.x};
          const double ys[2] = {ub.bmin.y, ub.bmax.y};
          const double zs[2] = {ub.bmin.z, ub.bmax.z};
          for (int ix = 0; ix < 2; ++ix)
          {
            for (int iy = 0; iy < 2; ++iy)
            {
              for (int iz = 0; iz < 2; ++iz)
              {
                const gz::math::Vector3d wc =
                    wm * gz::math::Vector3d(xs[ix], ys[iy], zs[iz]);
                const gz::math::Vector3d lc = invRoot.CoordPositionAdd(wc);
                if (!any)
                {
                  _wMin = _wMax = wc;
                  _lMin = _lMax = lc;
                  any = true;
                }
                else
                {
                  _wMin.Min(wc);
                  _wMax.Max(wc);
                  _lMin.Min(lc);
                  _lMax.Max(lc);
                }
              }
            }
          }
        }
        if (auto cit = childrenOf.find(cur); cit != childrenOf.end())
        {
          for (uint64_t ch : cit->second)
            stack.push_back(ch);
        }
      }
      return any;
    };

    rep.entries.reserve(world->nodes.size() + world->lights.size());
    for (const auto &[nodeId, rec] : world->nodes)
    {
      if (isGuiOnlyMap[nodeId])
        continue;
      proto::SceneMetaEntry entry;
      entry.entity_id = rec.spec.entity_id;
      entry.visual_id = rec.spec.node_id;
      entry.parent_id = rec.spec.parent_id;
      entry.name = rec.spec.name;
      entry.is_visual = rec.spec.is_visual;
      entry.is_light = false;

      const gz::math::Pose3d &wp = worldPoses[nodeId];
      entry.world_pose = ToWirePose(wp);

      gz::math::Vector3d wMin, wMax, lMin, lMax;
      if (accumulateBounds(nodeId, wp, wMin, wMax, lMin, lMax))
      {
        entry.aabb_min = {wMin.X(), wMin.Y(), wMin.Z()};
        entry.aabb_max = {wMax.X(), wMax.Y(), wMax.Z()};
        entry.has_local_aabb = true;
        entry.local_aabb_min = {lMin.X(), lMin.Y(), lMin.Z()};
        entry.local_aabb_max = {lMax.X(), lMax.Y(), lMax.Z()};
      }
      rep.entries.push_back(std::move(entry));
    }

    for (const auto &[lightId, rec] : world->lights)
    {
      proto::SceneMetaEntry entry;
      entry.entity_id = 0;
      entry.visual_id = rec.spec.light_id;
      entry.parent_id = rec.spec.parent_id;
      entry.name = rec.spec.name;
      entry.is_visual = false;
      entry.is_light = true;
      gz::math::Pose3d lp = FromWirePose(rec.spec.local_pose);
      if (rec.spec.parent_id != 0)
        lp = this->ComputeNodeWorldPose(*world, rec.spec.parent_id) * lp;
      entry.world_pose = ToWirePose(lp);
      rep.entries.push_back(std::move(entry));
    }
  }

  return proto::Encode(rep);
}

std::vector<uint8_t> RemoteFilamentServer::HandleRayPick(
    const uint8_t *_data, size_t _len)
{
  proto::RayPickReply rep;
  proto::RayPickRequest req;
  if (!proto::Decode(_data, _len, req))
    return proto::Encode(rep);

  this->TouchClient(req.client_id);
  this->EnsureTlasBuilt();

  BvhVec3 rayOrigin{0.0f, 0.0f, 0.0f};
  BvhVec3 rayDir{1.0f, 0.0f, 0.0f};
  bool validRay = false;

  if (req.use_explicit_ray)
  {
    rayOrigin = {static_cast<float>(req.ray_origin.x),
                 static_cast<float>(req.ray_origin.y),
                 static_cast<float>(req.ray_origin.z)};
    rayDir = Normalize({static_cast<float>(req.ray_dir.x),
                        static_cast<float>(req.ray_dir.y),
                        static_cast<float>(req.ray_dir.z)});
    validRay = true;
  }
  else
  {
    gz::math::Pose3d camPose;
    uint32_t w = 640, h = 480;
    double hfov = 1.0471975511965976;
    bool isOrtho = false;
    if (this->FindCameraForPick(
            req.client_id, req.camera_id, camPose, w, h, hfov, isOrtho))
    {
      const double ndcX = static_cast<double>(req.u) * 2.0 - 1.0;
      const double ndcY = 1.0 - static_cast<double>(req.v) * 2.0;
      const double aspect = (h > 0) ? (static_cast<double>(w) / h) : 1.0;
      if (isOrtho)
      {
        const double halfH = 10.0;
        const double halfW = halfH * aspect;
        const gz::math::Vector3d localOff(0.0, -ndcX * halfW, ndcY * halfH);
        const gz::math::Vector3d orig =
            camPose.Pos() + camPose.Rot().RotateVector(localOff);
        const gz::math::Vector3d dir =
            camPose.Rot().RotateVector(gz::math::Vector3d::UnitX).Normalized();
        rayOrigin = {static_cast<float>(orig.X()),
                     static_cast<float>(orig.Y()),
                     static_cast<float>(orig.Z())};
        rayDir = {static_cast<float>(dir.X()),
                  static_cast<float>(dir.Y()),
                  static_cast<float>(dir.Z())};
      }
      else
      {
        const double tanHalfH = std::tan(hfov * 0.5);
        const double tanHalfV = tanHalfH / aspect;
        const gz::math::Vector3d localDir(1.0, -ndcX * tanHalfH, ndcY * tanHalfV);
        const gz::math::Vector3d dir =
            camPose.Rot().RotateVector(localDir).Normalized();
        rayOrigin = {static_cast<float>(camPose.Pos().X()),
                     static_cast<float>(camPose.Pos().Y()),
                     static_cast<float>(camPose.Pos().Z())};
        rayDir = {static_cast<float>(dir.X()),
                  static_cast<float>(dir.Y()),
                  static_cast<float>(dir.Z())};
      }
      validRay = true;
    }
  }

  if (validRay && !this->tlas_.Empty())
  {
    const RayHit hit = this->tlas_.TraceRay(
        rayOrigin, rayDir, 1e-4f, 1e6f, req.visibility_mask, 0.0f);
    if (hit.hit)
    {
      rep.hit = 1;
      rep.entity_id = hit.entityId;
      rep.visual_id = hit.nodeId;
      rep.visual_name = hit.visualName;
      rep.distance = static_cast<double>(hit.t);
      rep.hit_pos[0] = static_cast<double>(hit.position.x);
      rep.hit_pos[1] = static_cast<double>(hit.position.y);
      rep.hit_pos[2] = static_cast<double>(hit.position.z);
      rep.hit_normal[0] = static_cast<double>(hit.normal.x);
      rep.hit_normal[1] = static_cast<double>(hit.normal.y);
      rep.hit_normal[2] = static_cast<double>(hit.normal.z);
    }
  }

  return proto::Encode(rep);
}

std::vector<uint8_t> RemoteFilamentServer::HandleSensorBatch(
    const uint8_t *_data, size_t _len)
{
  std::vector<uint8_t> out;
  this->HandleSensorBatchDirect(_data, _len, nullptr, &out);
  return out;
}

bool RemoteFilamentServer::EnsureSensorPool(
    SensorRecord &_rec, uint64_t _neededSlotBytes, bool _preferInProc)
{
  if (this->sensorBufferKind_ == proto::BufferKind::InlineCpu ||
      _neededSlotBytes == 0)
  {
    return false;
  }
  const proto::BufferKind targetKind =
      (_preferInProc && this->opts_.inprocApi != nullptr)
          ? proto::BufferKind::InProcHeap
          : this->sensorBufferKind_;

  if (_rec.bufferWriter.IsOpen() &&
      _rec.bufferWriter.Kind() == targetKind &&
      _rec.bufferWriter.SlotSizeBytes() >= _neededSlotBytes)
  {
    return true;
  }
#ifdef _WIN32
  const uint32_t pidTag = static_cast<uint32_t>(GetCurrentProcessId());
#else
  const uint32_t pidTag = static_cast<uint32_t>(::getpid());
#endif
  if (_rec.poolId == 0)
  {
    const uint32_t localSeq = this->nextSensorPoolId_++;
    const uint32_t mixedTag =
        (pidTag ^ (this->serverInstanceId_ * 2654435761u)) & 0xFFFFu;
    _rec.poolId = (mixedTag << 16) | (localSeq & 0xFFFFu);
    if (_rec.poolId == 0)
      _rec.poolId = 1u;
  }
  _rec.poolGeneration += 1u;

  const std::string shmSessionKey =
      this->opts_.session + "_p" + std::to_string(pidTag) + "_i" +
      std::to_string(this->serverInstanceId_);
  const std::string shmName = proto::MakeShmSensorName(
      shmSessionKey, _rec.spec.sensor_id, _rec.poolGeneration);
  if (!_rec.bufferWriter.Create(
          _rec.poolId, _neededSlotBytes, shmName, _rec.poolGeneration,
          targetKind, this->opts_.inprocApi))
  {
    return false;
  }
  if (this->opts_.verbose)
  {
    std::cerr << "[gz_remote_filament_server] Sensor buffer pool created: "
                 "sensor_id="
              << _rec.spec.sensor_id << " pool_id=" << _rec.poolId
              << " gen=" << _rec.poolGeneration
              << " kind=" << static_cast<int>(_rec.bufferWriter.Kind())
              << " iosurface_id=" << _rec.bufferWriter.IosurfaceId()
              << " shm='" << _rec.bufferWriter.PoolName()
              << "' slot_bytes=" << _rec.bufferWriter.SlotSizeBytes()
              << std::endl;
  }
  return true;
}

void RemoteFilamentServer::ClampDepthPlaneInPlace(
    SensorRecord &_rec,
    float *_depth,
    uint32_t _w,
    uint32_t _h,
    double _hfov,
    double _nearClip,
    double _farClip)
{
  if (!_depth || _w == 0 || _h == 0)
    return;

  const size_t total = static_cast<size_t>(_w) * _h;
  const double aspect =
      (_rec.ext.aspectRatio > 1e-4)
          ? _rec.ext.aspectRatio
          : (static_cast<double>(_w) / static_cast<double>(_h));
  const std::array<double, 4> projKey =
      _rec.ext.hasProjectionMatrix
          ? std::array<double, 4>{_rec.ext.projectionMatrix[0],
                                  _rec.ext.projectionMatrix[5],
                                  _rec.ext.projectionMatrix[2],
                                  _rec.ext.projectionMatrix[6]}
          : std::array<double, 4>{0.0, 0.0, 0.0, 0.0};

  if (_rec.cachedSlopeW != _w || _rec.cachedSlopeH != _h ||
      std::abs(_rec.cachedSlopeHfov - _hfov) > 1e-9 ||
      std::abs(_rec.cachedSlopeFar - _farClip) > 1e-9 ||
      std::abs(_rec.cachedSlopeAspect - aspect) > 1e-9 ||
      _rec.cachedSlopeHasProj != _rec.ext.hasProjectionMatrix ||
      _rec.cachedSlopeProjKey != projKey ||
      _rec.maxDepthLut.size() != total)
  {
    _rec.cachedSlopeW = _w;
    _rec.cachedSlopeH = _h;
    _rec.cachedSlopeHfov = _hfov;
    _rec.cachedSlopeFar = _farClip;
    _rec.cachedSlopeAspect = aspect;
    _rec.cachedSlopeHasProj = _rec.ext.hasProjectionMatrix;
    _rec.cachedSlopeProjKey = projKey;
    _rec.maxDepthLut.resize(total);

    double fx = (_w * 0.5) / std::tan(_hfov * 0.5);
    double fy = (_h * 0.5) * (aspect / std::tan(_hfov * 0.5));
    double cx = _w * 0.5;
    double cy = _h * 0.5;
    if (_rec.ext.hasProjectionMatrix &&
        std::abs(_rec.ext.projectionMatrix[0]) > 1e-6 &&
        std::abs(_rec.ext.projectionMatrix[5]) > 1e-6)
    {
      fx = _w * 0.5 * std::abs(_rec.ext.projectionMatrix[0]);
      fy = _h * 0.5 * std::abs(_rec.ext.projectionMatrix[5]);
      cx = _w * 0.5 * (1.0 - _rec.ext.projectionMatrix[2]);
      cy = _h * 0.5 * (1.0 + _rec.ext.projectionMatrix[6]);
    }
    const double farLim = std::max(0.0, _farClip - 1e-6);
    std::vector<double> colK2(_w);
    for (uint32_t u = 0; u < _w; ++u)
    {
      const double ku = -(u + 0.5 - cx) / fx;
      colK2[u] = ku * ku;
    }
    for (uint32_t v = 0; v < _h; ++v)
    {
      const double kv = -(v + 0.5 - cy) / fy;
      const double onePlusKv2 = 1.0 + kv * kv;
      float *dst = _rec.maxDepthLut.data() + static_cast<size_t>(v) * _w;
      for (uint32_t u = 0; u < _w; ++u)
        dst[u] = static_cast<float>(farLim / std::sqrt(onePlusKv2 + colK2[u]));
    }
  }

  const float minVal = -std::numeric_limits<float>::infinity();
  const float maxVal = std::numeric_limits<float>::infinity();
  const float nearF = static_cast<float>(_nearClip + 1e-6);
  const float *maxD = _rec.maxDepthLut.data();

  for (size_t i = 0; i < total; ++i)
  {
    const float d = _depth[i];
    if (!(d <= maxD[i]))
      _depth[i] = maxVal;
    else if (d < nearF)
      _depth[i] = minVal;
  }
}

size_t RemoteFilamentServer::HandleSensorBatchDirect(
    const uint8_t *_data,
    size_t _len,
    const proto::RemoteTransport::DirectReplySink *_sink,
    std::vector<uint8_t> *_fallbackOut)
{
  if (_fallbackOut)
    _fallbackOut->clear();

  proto::SensorBatchTrigger trig;
  proto::SensorBatchResult emptyRes;
  emptyRes.world_epoch = this->worldEpoch_;

  if (!proto::Decode(_data, _len, trig) || !this->engine_)
  {
    if (_sink)
    {
      _sink->SendSensorBatchResult(emptyRes);
      return proto::EncodedSize(emptyRes);
    }
    if (_fallbackOut)
    {
      *_fallbackOut = proto::Encode(emptyRes);
      return _fallbackOut->size();
    }
    return 0;
  }

  this->TouchClient(trig.client_id);

  bool preferInProc = (_sink != nullptr && _sink->IsInProc());
  if (!preferInProc)
  {
    if (auto cit = this->clients_.find(trig.client_id);
        cit != this->clients_.end())
    {
      preferInProc = cit->second.isInProc;
    }
  }

  struct BboxGroupInfo
  {
    uint64_t groupKey = 0;
    uint64_t topLevelNodeId = 0;
    uint32_t label = 0;
    std::vector<ActiveVisualRef> members;
  };

  // Per-item batched execution state: allows ALL GPU raster sensors in the
  // batch to share ONE BeginFrame()/EndFrame()/FlushAndWait() while CPU
  // multi-threaded SAH BVH Lidar runs in parallel during GPU execution!
  struct BatchPlan
  {
    SensorRecord *rec = nullptr;
    const proto::SensorTriggerItem *trigItem = nullptr;
    gz::math::Pose3d pose;
    uint32_t w = 0;
    uint32_t h = 0;
    uint32_t outMask = 0;
    bool wantColor = false;
    bool wantWideAngle = false;
    bool wantDepth = false;
    bool wantFlat = false;
    bool isLidar = false;
    bool isBbox = false;
    bool colorNeedsCpuConvert = false;
    uint32_t colorTargetPf = kPfR8G8B8A8;

    // External ring slot state
    bool useExtPool = false;
    uint32_t slot = proto::kSensorRingSlotNone;
    uint8_t *slotBase = nullptr;
    uint64_t depthOff = 0;
    uint64_t rgbOff = 0;
    uint64_t intenOff = 0;
    uint64_t semOff = 0;
    uint64_t thermOff = 0;

    // Direct GPU readback destinations
    uint8_t *colorReadbackDst = nullptr;
    size_t colorReadbackBytes = 0;
    float *depthReadbackDst = nullptr;
    size_t depthReadbackCount = 0;
    uint8_t *flatReadbackDst = nullptr;
    size_t flatReadbackBytes = 0;

    // Flat pass descriptor (Thermal, Segmentation, or BoundingBox ID pass)
    std::vector<std::pair<FilamentVisualHandle *, uint32_t>> flatVisualColors;
    std::unordered_map<FilamentVisualHandle *, filament::MaterialInstance *>
        flatCustomMats;
    filament::math::float4 flatClearColor{0.0f, 0.0f, 0.0f, 1.0f};
    std::vector<BboxGroupInfo> bboxGroups;  // 1-indexed by flat ID (index 0 unused)

    // Separate color vs depth clip planes (prevents depth_far clipping RGB!)
    double colorNearClip = 0.05;
    double colorFarClip = 100.0;
    double depthNearClip = 0.05;
    double depthFarClip = 100.0;
    double hfov = 1.0471975511965976;
    bool thermalIsL8 = false;
    bool segEmitRgb = true;
    float itemRenderMs = 0.0f;
  };

  std::vector<BatchPlan> plans;
  plans.reserve(trig.items.size());

  bool needGpuFrame = false;
  bool needVisualList = false;
  bool needTlas = false;

  // Phase 1: Resolve sensors, configure targets & acquire external ring slots
  for (const auto &item : trig.items)
  {
    SensorRecord *rec = this->FindSensor(trig.client_id, item.sensor_id);
    if (!rec)
    {
      if (this->opts_.verbose)
      {
        std::cerr << "[gz_remote_filament_server] SensorBatch: unknown sensor_id="
                  << item.sensor_id << " client_id=" << trig.client_id
                  << std::endl;
      }
      continue;
    }

    BatchPlan bp;
    bp.rec = rec;
    bp.trigItem = &item;
    bp.pose = FromWirePose(item.world_pose);
    rec->lastWorldPose = bp.pose;
    bp.outMask = (item.output_mask != 0) ? item.output_mask : rec->spec.output_mask;

    const auto kind = rec->spec.kind;
    if (kind == proto::SensorKind::WideAngleCamera)
    {
      bp.hfov = (rec->spec.hfov > 0.01 && rec->spec.hfov <= 2.0 * GZ_PI + 1e-3)
                    ? rec->spec.hfov : 1.0471975511965976;
    }
    else
    {
      bp.hfov = (rec->spec.hfov > 0.01 && rec->spec.hfov < 3.13)
                    ? rec->spec.hfov : 1.0471975511965976;
    }

    if (kind == proto::SensorKind::GpuRays)
    {
      bp.isLidar = true;
      needTlas = true;
      const uint32_t hc =
          std::max(1u, rec->spec.h_count > 0 ? rec->spec.h_count : rec->spec.width);
      const uint32_t vc =
          std::max(1u, rec->spec.v_count > 0 ? rec->spec.v_count : rec->spec.height);
      const uint32_t rayN =
          (rec->spec.has_ray_table && rec->spec.ray_table.ray_count > 0)
              ? rec->spec.ray_table.ray_count
              : (hc * vc);
      bp.w = (rec->spec.has_ray_table && rec->spec.ray_table.ray_count > 0)
                 ? rayN : hc;
      bp.h = (rec->spec.has_ray_table && rec->spec.ray_table.ray_count > 0)
                 ? 1u : vc;

      const uint64_t dBytes = static_cast<uint64_t>(rayN) * sizeof(float);
      bp.depthOff = 0u;
      bp.intenOff = proto::AlignSensorPlaneOffset(dBytes);
      const uint64_t totalSlot = bp.intenOff + dBytes;
      if (totalSlot > 0 && this->EnsureSensorPool(*rec, totalSlot, preferInProc))
      {
        bp.slotBase = rec->bufferWriter.BeginWrite(bp.slot);
        bp.useExtPool = (bp.slotBase != nullptr);
      }
      if (!bp.useExtPool)
      {
        rec->depthBuf.resize(rayN);
        rec->intensityBuf.resize(rayN);
      }
      if (this->prof_.enabled)
        this->prof_.lidarCount += 1;
    }
    else
    {
      bp.w = (item.width > 0) ? item.width : std::max(1u, rec->spec.width);
      bp.h = (item.height > 0) ? item.height : std::max(1u, rec->spec.height);
      const size_t n = static_cast<size_t>(bp.w) * bp.h;
      bp.colorNearClip = (rec->spec.near_clip > 0.0) ? rec->spec.near_clip : 0.05;
      bp.colorFarClip =
          (rec->spec.far_clip > bp.colorNearClip) ? rec->spec.far_clip : 100.0;
      bp.depthNearClip =
          (rec->spec.depth_near > 0.0) ? rec->spec.depth_near : bp.colorNearClip;
      bp.depthFarClip = (rec->spec.depth_far > bp.depthNearClip)
                            ? rec->spec.depth_far
                            : bp.colorFarClip;

      if (kind == proto::SensorKind::Camera ||
          kind == proto::SensorKind::WideAngleCamera)
      {
        if (kind == proto::SensorKind::WideAngleCamera)
          bp.wantWideAngle = true;
        else
          bp.wantColor = true;
        needGpuFrame = true;

        const bool explicitConv =
            IsExplicitColorConvertFormat(rec->spec.pixel_format);
        bp.colorNeedsCpuConvert = explicitConv;
        bp.colorTargetPf = explicitConv ? rec->spec.pixel_format : kPfR8G8B8A8;
        const uint64_t rgbaBytes = static_cast<uint64_t>(n) * 4u;
        const uint64_t slotBytes =
            explicitConv
                ? (static_cast<uint64_t>(n) *
                   BytesPerPixelForColorFormat(bp.colorTargetPf))
                : rgbaBytes;
        if (this->EnsureSensorPool(*rec, slotBytes, preferInProc))
        {
          bp.slotBase = rec->bufferWriter.BeginWrite(bp.slot);
          bp.useExtPool = (bp.slotBase != nullptr);
        }
        if (bp.useExtPool && !bp.colorNeedsCpuConvert)
        {
          // Zero-swizzle RGBA8 directly into IOSurface/SHM/InProcHeap ring slot!
          bp.rgbOff = 0u;
          bp.colorReadbackDst = bp.slotBase;
          bp.colorReadbackBytes = static_cast<size_t>(rgbaBytes);
        }
        else
        {
          bp.rgbOff = 0u;
          rec->rgbaTmpBuf.resize(static_cast<size_t>(rgbaBytes));
          bp.colorReadbackDst = rec->rgbaTmpBuf.data();
          bp.colorReadbackBytes = rec->rgbaTmpBuf.size();
        }
        if (this->prof_.enabled)
          this->prof_.camCount += 1;
      }
      else if (kind == proto::SensorKind::DepthCamera ||
               kind == proto::SensorKind::RgbdCamera)
      {
        bp.wantDepth =
            (bp.outMask == 0) || ((bp.outMask & proto::kSensorOutDepth) != 0);
        bp.wantColor =
            (kind == proto::SensorKind::RgbdCamera && bp.outMask == 0) ||
            ((bp.outMask & (proto::kSensorOutRgb | proto::kSensorOutRgba)) != 0);
        needGpuFrame = needGpuFrame || bp.wantColor || bp.wantDepth;
        needVisualList = needVisualList || bp.wantDepth;

        const bool explicitConv =
            bp.wantColor && IsExplicitColorConvertFormat(rec->spec.pixel_format);
        bp.colorNeedsCpuConvert = explicitConv;
        bp.colorTargetPf = explicitConv ? rec->spec.pixel_format : kPfR8G8B8A8;

        const uint64_t dBytes =
            bp.wantDepth ? (static_cast<uint64_t>(n) * sizeof(float)) : 0u;
        bp.depthOff = 0u;
        bp.rgbOff = bp.wantDepth ? proto::AlignSensorPlaneOffset(dBytes) : 0u;
        const uint64_t rgbaBytes = bp.wantColor ? (static_cast<uint64_t>(n) * 4u) : 0u;
        const uint64_t colorSlotBytes =
            bp.wantColor
                ? (explicitConv
                       ? (static_cast<uint64_t>(n) *
                          BytesPerPixelForColorFormat(bp.colorTargetPf))
                       : rgbaBytes)
                : 0u;
        const uint64_t totalSlot = bp.rgbOff + colorSlotBytes;

        if (totalSlot > 0 && this->EnsureSensorPool(*rec, totalSlot, preferInProc))
        {
          bp.slotBase = rec->bufferWriter.BeginWrite(bp.slot);
          bp.useExtPool = (bp.slotBase != nullptr);
        }

        if (bp.wantDepth)
        {
          if (bp.useExtPool)
          {
            bp.depthReadbackDst =
                reinterpret_cast<float *>(bp.slotBase + bp.depthOff);
          }
          else
          {
            rec->depthBuf.resize(n);
            bp.depthReadbackDst = rec->depthBuf.data();
          }
          bp.depthReadbackCount = n;
        }
        if (bp.wantColor)
        {
          if (bp.useExtPool && !bp.colorNeedsCpuConvert)
          {
            bp.colorReadbackDst = bp.slotBase + bp.rgbOff;
            bp.colorReadbackBytes = static_cast<size_t>(rgbaBytes);
          }
          else
          {
            rec->rgbaTmpBuf.resize(static_cast<size_t>(rgbaBytes));
            bp.colorReadbackDst = rec->rgbaTmpBuf.data();
            bp.colorReadbackBytes = rec->rgbaTmpBuf.size();
          }
        }
        if (this->prof_.enabled)
          this->prof_.rgbdCount += 1;
      }
      else if (kind == proto::SensorKind::ThermalCamera)
      {
        bp.wantFlat = true;
        bp.thermalIsL8 = (rec->spec.pixel_format == kPfL8);
        needGpuFrame = true;
        needVisualList = true;

        // Both PF_L8 and PF_L16 use uint16_t elements (RemoteThermalCamera contract;
        // PF_L8 clamps values to [0..255]).
        const uint64_t thermBytes = static_cast<uint64_t>(n) * sizeof(uint16_t);
        bp.thermOff = 0u;
        if (this->EnsureSensorPool(*rec, thermBytes, preferInProc))
        {
          bp.slotBase = rec->bufferWriter.BeginWrite(bp.slot);
          bp.useExtPool = (bp.slotBase != nullptr);
        }
        rec->rgbaTmpBuf.resize(n * 4u);
        bp.flatReadbackDst = rec->rgbaTmpBuf.data();
        bp.flatReadbackBytes = rec->rgbaTmpBuf.size();
      }
      else if (kind == proto::SensorKind::SegmentationCamera)
      {
        bp.wantFlat = true;
        bp.segEmitRgb =
            rec->ext.segColoredMap || ((bp.outMask & proto::kSensorOutRgb) != 0u);
        needGpuFrame = true;
        needVisualList = true;

        const uint64_t semBytes = static_cast<uint64_t>(n) * sizeof(uint32_t);
        bp.semOff = 0u;
        bp.rgbOff = proto::AlignSensorPlaneOffset(semBytes);
        const uint64_t rgbBytes = bp.segEmitRgb ? (static_cast<uint64_t>(n) * 3u) : 0u;
        const uint64_t totalSlot = bp.segEmitRgb ? (bp.rgbOff + rgbBytes) : semBytes;
        if (this->EnsureSensorPool(*rec, totalSlot, preferInProc))
        {
          bp.slotBase = rec->bufferWriter.BeginWrite(bp.slot);
          bp.useExtPool = (bp.slotBase != nullptr);
        }
        rec->rgbaTmpBuf.resize(n * 4u);
        bp.flatReadbackDst = rec->rgbaTmpBuf.data();
        bp.flatReadbackBytes = rec->rgbaTmpBuf.size();
      }
      else if (kind == proto::SensorKind::BoundingBoxCamera)
      {
        bp.wantFlat = true;
        bp.isBbox = true;
        needGpuFrame = true;
        needVisualList = true;
        rec->rgbaTmpBuf.resize(n * 4u);
        bp.flatReadbackDst = rec->rgbaTmpBuf.data();
        bp.flatReadbackBytes = rec->rgbaTmpBuf.size();
      }

      if (!rec->camView)
        rec->camView = this->engine_->CreateCameraView(false);
      if (rec->camView)
      {
        this->engine_->SetCameraExtensions(
            *rec->camView, rec->ext.aspectRatio, rec->ext.hasProjectionMatrix,
            rec->ext.hasProjectionMatrix ? rec->ext.projectionMatrix : nullptr,
            rec->ext.hasBackgroundColor, rec->ext.backgroundColor,
            rec->ext.antiAliasing);
        if (bp.wantWideAngle)
        {
          this->engine_->ConfigureWideAngleView(
              *rec->camView, bp.w, bp.h, bp.hfov, bp.colorNearClip,
              bp.colorFarClip, rec->spec.visibility_mask, rec->ext.lens);
        }
        else
        {
          this->engine_->ConfigureCameraView(
              *rec->camView, bp.w, bp.h, bp.hfov, bp.colorNearClip,
              bp.colorFarClip, rec->spec.is_orthographic,
              rec->spec.visibility_mask, bp.wantColor, bp.wantDepth,
              bp.wantFlat);
        }
        this->engine_->SetCameraWorldPose(*rec->camView, bp.pose);
      }
    }

    plans.push_back(std::move(bp));
  }

  // Prepare visual list + pre-warm flat/thermal material instances BEFORE
  // BeginFrame() so Filament commits every uniform buffer on BeginFrame()!
  std::vector<ActiveVisualRef> activeRefs;
  std::vector<FilamentVisualHandle *> allVisuals;
  if (needVisualList)
  {
    this->CollectAllActiveVisualRefs(activeRefs);
    allVisuals.reserve(activeRefs.size());
    for (const auto &r : activeRefs)
      allVisuals.push_back(r.vis);

    (void)this->engine_->GetDepthMaterialInstance();
    for (auto &bp : plans)
    {
      if (!bp.wantFlat)
        continue;
      const auto kind = bp.rec->spec.kind;
      if (kind == proto::SensorKind::ThermalCamera)
      {
        const float res = (bp.rec->spec.thermal_resolution > 0.0f)
                              ? bp.rec->spec.thermal_resolution : 0.01f;
        const float amb = (bp.rec->spec.ambient_temp > 0.0f)
                              ? bp.rec->spec.ambient_temp : 295.0f;
        const float ambRange = bp.rec->ext.thermalAmbientRange;
        const long maxQuantL = bp.thermalIsL8 ? 255l : 65535l;
        const float minT = (bp.rec->spec.thermal_min_temp > 0.0f)
                               ? bp.rec->spec.thermal_min_temp : 0.0f;
        const float defaultMaxT = static_cast<float>(maxQuantL) * res;
        const float maxT = (bp.rec->spec.thermal_max_temp > minT)
                               ? bp.rec->spec.thermal_max_temp : defaultMaxT;
        auto encodeTemp = [&](float _tempK) -> uint32_t {
          const float clamped = std::clamp(_tempK, minT, maxT);
          const long raw =
              std::clamp(std::lround(clamped / res), 0l, maxQuantL);
          return static_cast<uint32_t>(raw);
        };
        const uint32_t ambRaw = encodeTemp(amb);
        bp.flatClearColor = {
            ((ambRaw >> 0) & 0xFFu) / 255.0f,
            ((ambRaw >> 8) & 0xFFu) / 255.0f,
            0.0f, 1.0f};
        bp.flatVisualColors.reserve(activeRefs.size());
        for (const auto &ref : activeRefs)
        {
          auto *vis = ref.vis;
          if (!vis->temperatureMapPath.empty())
          {
            if (auto *tmi = this->engine_->GetThermalTextureMaterialInstance(
                    *vis, minT, maxT, res, static_cast<float>(maxQuantL)))
            {
              bp.flatCustomMats[vis] = tmi;
              bp.flatVisualColors.emplace_back(vis, ambRaw);
              continue;
            }
          }
          float effTemp = amb;
          if (vis->hasTemperature)
          {
            effTemp = vis->temperature;
          }
          else if (ambRange > 0.0f)
          {
            // Match thermal_camera_fs.glsl: darker albedo = warmer within
            // [amb - ambRange/2, amb + ambRange/2]
            const float dNorm = 1.0f - vis->albedoGray;
            effTemp = amb - ambRange * 0.5f + (1.0f - dNorm) * ambRange;
          }
          const uint32_t rgb24 = encodeTemp(effTemp);
          (void)this->engine_->GetFlatMaterialInstance(rgb24);
          bp.flatVisualColors.emplace_back(vis, rgb24);
        }
      }
      else if (kind == proto::SensorKind::SegmentationCamera)
      {
        const bool isPanoptic = (bp.rec->spec.segmentation_type == 1);
        const uint32_t bgLabel = bp.rec->ext.segBackgroundLabel & 0xFFu;
        const uint32_t bgId = isPanoptic ? (bgLabel << 16) : bgLabel;
        bp.flatClearColor = {
            ((bgId >> 0) & 0xFFu) / 255.0f,
            ((bgId >> 8) & 0xFFu) / 255.0f,
            ((bgId >> 16) & 0xFFu) / 255.0f,
            1.0f};
        bp.flatVisualColors.reserve(activeRefs.size());
        for (const auto &ref : activeRefs)
        {
          auto *vis = ref.vis;
          uint32_t id = bgId;
          if (vis->label != 0u)
          {
            if (isPanoptic)
            {
              const uint64_t effEnt =
                  this->ResolveEffectiveEntityId(*ref.ns, ref.nodeId);
              const uint64_t groupKey =
                  (vis->topLevelNodeId != 0u)
                      ? vis->topLevelNodeId
                      : (effEnt != 0u ? effEnt : ref.nodeId);
              const uint16_t instId =
                  this->GetOrAllocPanopticInstanceId(groupKey);
              id = ((vis->label & 0xFFu) << 16) | static_cast<uint32_t>(instId);
            }
            else
            {
              id = (vis->label & 0xFFu);
            }
          }
          (void)this->engine_->GetFlatMaterialInstance(id);
          bp.flatVisualColors.emplace_back(vis, id);
        }
      }
      else if (kind == proto::SensorKind::BoundingBoxCamera)
      {
        bp.flatClearColor = {0.0f, 0.0f, 0.0f, 1.0f};
        bp.bboxGroups.clear();
        bp.bboxGroups.emplace_back();  // slot 0 reserved for background/unlabeled
        std::unordered_map<uint64_t, uint32_t> groupKeyToIdx;
        const uint32_t effMask = bp.rec->spec.visibility_mask & ~0x1u;
        bp.flatVisualColors.reserve(activeRefs.size());
        (void)this->engine_->GetFlatMaterialInstance(0u);
        for (const auto &ref : activeRefs)
        {
          auto *vis = ref.vis;
          if ((vis->visibilityFlags & effMask) == 0u)
            continue;
          if (vis->label == 0u)
          {
            // Render unlabeled geometry as ID 0 so it properly occludes labeled
            // objects in the Z-buffer without generating boxes itself.
            bp.flatVisualColors.emplace_back(vis, 0u);
            continue;
          }
          const uint64_t effEnt =
              this->ResolveEffectiveEntityId(*ref.ns, ref.nodeId);
          const uint64_t groupKey =
              (vis->topLevelNodeId != 0u)
                  ? vis->topLevelNodeId
                  : (effEnt != 0u ? effEnt : ref.nodeId);
          uint32_t gid = 0u;
          if (auto it = groupKeyToIdx.find(groupKey); it != groupKeyToIdx.end())
          {
            gid = it->second;
          }
          else if (bp.bboxGroups.size() < 0xFFFFFFu)
          {
            gid = static_cast<uint32_t>(bp.bboxGroups.size());
            BboxGroupInfo gi;
            gi.groupKey = groupKey;
            gi.topLevelNodeId = vis->topLevelNodeId;
            gi.label = vis->label;
            bp.bboxGroups.push_back(std::move(gi));
            groupKeyToIdx[groupKey] = gid;
          }
          if (gid != 0u)
          {
            bp.bboxGroups[gid].members.push_back(ref);
            (void)this->engine_->GetFlatMaterialInstance(gid);
            bp.flatVisualColors.emplace_back(vis, gid);
          }
        }
      }
    }
  }

  // Phase 2: Submit ALL GPU sensor passes in ONE BeginFrame() / EndFrame()
  // and queue all async readPixels commands (non-blocking!).
  const auto tGpuSub0 = Clock::now();
  if (needGpuFrame && this->engine_->BeginFrame())
  {
    // 2a. Color & WideAngle views first (materials untouched)
    for (auto &bp : plans)
    {
      if (bp.wantWideAngle && bp.rec->camView)
        this->engine_->RenderWideAngleView(*bp.rec->camView);
      else if (bp.wantColor && bp.rec->camView)
        this->engine_->RenderColorView(*bp.rec->camView);
    }
    // 2b. Depth views (depth material override & restore)
    for (auto &bp : plans)
    {
      if (bp.wantDepth && bp.rec->camView)
        this->engine_->RenderDepthView(
            *bp.rec->camView, bp.depthNearClip, bp.depthFarClip, allVisuals);
    }
    // 2c. Flat views (Thermal, Segmentation, BoundingBox ID pass)
    for (auto &bp : plans)
    {
      if (bp.wantFlat && bp.rec->camView)
        this->engine_->RenderFlatPassView(
            *bp.rec->camView, bp.flatVisualColors, bp.flatClearColor,
            bp.flatCustomMats.empty() ? nullptr : &bp.flatCustomMats);
    }

    // Queue ALL non-blocking GPU->CPU readPixels BEFORE EndFrame() so Metal
    // packs every render pass + blit readback into ONE single command buffer!
    auto *renderer = this->engine_->Renderer();
    const bool packedDepth = this->engine_->PackedFloatTargets();
    for (auto &bp : plans)
    {
      if (!bp.rec->camView)
        continue;
      if ((bp.wantColor || bp.wantWideAngle) && bp.colorReadbackDst &&
          bp.rec->camView->colorTarget.target)
      {
        renderer->readPixels(
            bp.rec->camView->colorTarget.target, 0, 0, bp.w, bp.h,
            filament::backend::PixelBufferDescriptor(
                bp.colorReadbackDst, bp.colorReadbackBytes,
                filament::backend::PixelDataFormat::RGBA,
                filament::backend::PixelDataType::UBYTE));
      }
      if (bp.wantDepth && bp.depthReadbackDst && bp.rec->camView->depthTarget.target)
      {
        renderer->readPixels(
            bp.rec->camView->depthTarget.target, 0, 0, bp.w, bp.h,
            filament::backend::PixelBufferDescriptor(
                bp.depthReadbackDst, bp.depthReadbackCount * sizeof(float),
                packedDepth ? filament::backend::PixelDataFormat::RGBA
                            : filament::backend::PixelDataFormat::R,
                packedDepth ? filament::backend::PixelDataType::UBYTE
                            : filament::backend::PixelDataType::FLOAT));
      }
      if (bp.wantFlat && bp.flatReadbackDst && bp.rec->camView->flatTarget.target)
      {
        renderer->readPixels(
            bp.rec->camView->flatTarget.target, 0, 0, bp.w, bp.h,
            filament::backend::PixelBufferDescriptor(
                bp.flatReadbackDst, bp.flatReadbackBytes,
                filament::backend::PixelDataFormat::RGBA,
                filament::backend::PixelDataType::UBYTE));
      }
    }

    this->engine_->EndFrame();
  }
  const auto tGpuSub1 = Clock::now();

  // Phase 3: OVERLAP — execute ALL multi-threaded CPU SAH BVH GpuRays Lidar
  // scans while Metal GPU executes the queued command buffer asynchronously!
  const auto tLidar0 = Clock::now();
  if (needTlas)
  {
    this->EnsureTlasBuilt();
    for (auto &bp : plans)
    {
      if (!bp.isLidar)
        continue;
      const auto tl0 = Clock::now();
      const auto &spec = bp.rec->spec;
      const float rMin = static_cast<float>(
          spec.range_min > 0.0 ? spec.range_min
                               : (spec.near_clip > 0.0 ? spec.near_clip : 0.08));
      const float rMax = static_cast<float>(
          spec.range_max > rMin ? spec.range_max
                                : (spec.far_clip > rMin ? spec.far_clip : 10.0));
      float *dDst = bp.useExtPool
                        ? reinterpret_cast<float *>(bp.slotBase + bp.depthOff)
                        : bp.rec->depthBuf.data();
      float *iDst = bp.useExtPool
                        ? reinterpret_cast<float *>(bp.slotBase + bp.intenOff)
                        : bp.rec->intensityBuf.data();

      const uint32_t lidarMask =
          (spec.visibility_mask != 0u ? spec.visibility_mask : 0xFFFFFFFFu) &
          ~0x1u;

      if (spec.has_ray_table && spec.ray_table.ray_count > 0 &&
          spec.ray_table.ray_dirs.size() >=
              static_cast<size_t>(spec.ray_table.ray_count) * 3u)
      {
        const float *origPtr =
            (spec.ray_table.ray_origins.size() >=
             static_cast<size_t>(spec.ray_table.ray_count) * 3u)
                ? spec.ray_table.ray_origins.data()
                : nullptr;
        const int64_t *timePtr =
            (spec.ray_table.ray_time_offsets_ns.size() >=
             spec.ray_table.ray_count)
                ? spec.ray_table.ray_time_offsets_ns.data()
                : nullptr;
        this->tlas_.TraceRayTable(
            bp.pose, spec.ray_table.ray_count, spec.ray_table.ray_dirs.data(),
            origPtr, timePtr, rMin, rMax, lidarMask, dDst, iDst);
      }
      else
      {
        this->tlas_.TraceSphericalLidar(
            bp.pose, bp.w, bp.h, spec.h_angle_min, spec.h_angle_max,
            spec.v_angle_min, spec.v_angle_max, rMin, rMax,
            lidarMask, dDst, iDst);
      }
      bp.itemRenderMs =
          std::chrono::duration<float, std::milli>(Clock::now() - tl0).count();
    }
  }
  const auto tLidar1 = Clock::now();

  // Phase 4: ONE single flushAndWait() for ALL GPU readbacks!
  const auto tWait0 = Clock::now();
  if (needGpuFrame)
    this->engine_->FlushAndWait();
  const auto tWait1 = Clock::now();

  const float gpuBatchMs =
      std::chrono::duration<float, std::milli>((tGpuSub1 - tGpuSub0) +
                                               (tWait1 - tWait0))
          .count();
  size_t gpuItemCount = 0;
  for (const auto &bp : plans)
    if (!bp.isLidar)
      ++gpuItemCount;
  const float perGpuItemMs =
      gpuItemCount > 0 ? (gpuBatchMs / static_cast<float>(gpuItemCount)) : 0.0f;

  // Phase 5: In-place post-processing (depth clamp, flat decode, bbox extract) + publish slots
  const auto tPost0 = Clock::now();
  std::vector<RenderedSensorView> views;
  views.reserve(plans.size());

  for (auto &bp : plans)
  {
    RenderedSensorView v;
    v.sensorId = bp.rec->spec.sensor_id;
    v.kind = bp.rec->spec.kind;
    v.width = bp.w;
    v.height = bp.h;
    v.renderMs = bp.isLidar ? bp.itemRenderMs : perGpuItemMs;

    const size_t n = static_cast<size_t>(bp.w) * bp.h;

    if (bp.isLidar)
    {
      if (bp.useExtPool)
      {
        const uint64_t seq = bp.rec->bufferWriter.EndWrite(bp.slot);
        if (seq > 0)
        {
          const uint32_t rowBytes = bp.w * static_cast<uint32_t>(sizeof(float));
          v.depthBuf = bp.rec->bufferWriter.MakeDescriptor(
              bp.slot, seq, bp.depthOff, n * sizeof(float), bp.w, bp.h,
              rowBytes, kPfFloat32R);
          v.intensityBuf = bp.rec->bufferWriter.MakeDescriptor(
              bp.slot, seq, bp.intenOff, n * sizeof(float), bp.w, bp.h,
              rowBytes, kPfFloat32R);
          v.outputMask = proto::kSensorOutDepth | proto::kSensorOutIntensity;
        }
      }
      else
      {
        v.depthPtr = bp.rec->depthBuf.data();
        v.depthCount = bp.rec->depthBuf.size();
        v.intensityPtr = bp.rec->intensityBuf.data();
        v.intensityCount = bp.rec->intensityBuf.size();
        v.outputMask = proto::kSensorOutDepth | proto::kSensorOutIntensity;
      }
    }
    else if (bp.rec->spec.kind == proto::SensorKind::Camera ||
             bp.rec->spec.kind == proto::SensorKind::WideAngleCamera)
    {
      if (bp.useExtPool)
      {
        uint32_t strideBytes = bp.w * 4u;
        uint32_t outPf = kPfR8G8B8A8;
        uint32_t outBit = proto::kSensorOutRgba;
        uint64_t byteLen = static_cast<uint64_t>(n) * 4u;
        if (bp.colorNeedsCpuConvert)
        {
          ConvertRgba8ToTargetFormat(
              bp.rec->rgbaTmpBuf.data(), bp.w, bp.h, bp.colorTargetPf,
              bp.slotBase + bp.rgbOff, strideBytes, outPf, outBit);
          byteLen = static_cast<uint64_t>(strideBytes) * bp.h;
        }
        const uint64_t seq = bp.rec->bufferWriter.EndWrite(bp.slot);
        if (seq > 0)
        {
          v.pixelFormat = outPf;
          v.outputMask = outBit;
          v.rgbBuf = bp.rec->bufferWriter.MakeDescriptor(
              bp.slot, seq, bp.rgbOff, byteLen, bp.w, bp.h, strideBytes, outPf);
        }
      }
      else
      {
        uint32_t inlineTargetPf = bp.rec->spec.pixel_format;
        if (!IsExplicitColorConvertFormat(inlineTargetPf))
        {
          const bool wantRgba = (inlineTargetPf == kPfR8G8B8A8) ||
                                ((bp.outMask & proto::kSensorOutRgba) != 0 &&
                                 inlineTargetPf != kPfR8G8B8);
          inlineTargetPf = wantRgba ? kPfR8G8B8A8 : kPfR8G8B8;
        }
        if (inlineTargetPf == kPfR8G8B8A8)
        {
          v.pixelFormat = kPfR8G8B8A8;
          v.outputMask = proto::kSensorOutRgba;
          v.rgbPtr = bp.rec->rgbaTmpBuf.data();
          v.rgbBytes = bp.rec->rgbaTmpBuf.size();
        }
        else
        {
          const size_t outBytes =
              n * static_cast<size_t>(BytesPerPixelForColorFormat(inlineTargetPf));
          bp.rec->rgbBuf.resize(outBytes);
          uint32_t strideBytes = 0;
          uint32_t outPf = inlineTargetPf;
          uint32_t outBit = proto::kSensorOutRgb;
          ConvertRgba8ToTargetFormat(
              bp.rec->rgbaTmpBuf.data(), bp.w, bp.h, inlineTargetPf,
              bp.rec->rgbBuf.data(), strideBytes, outPf, outBit);
          v.pixelFormat = outPf;
          v.outputMask = outBit;
          v.rgbPtr = bp.rec->rgbBuf.data();
          v.rgbBytes = bp.rec->rgbBuf.size();
        }
      }
    }
    else if (bp.rec->spec.kind == proto::SensorKind::DepthCamera ||
             bp.rec->spec.kind == proto::SensorKind::RgbdCamera)
    {
      if (bp.wantDepth && bp.depthReadbackDst)
      {
        this->ClampDepthPlaneInPlace(
            *bp.rec, bp.depthReadbackDst, bp.w, bp.h, bp.hfov,
            bp.depthNearClip, bp.depthFarClip);
      }
      if (bp.useExtPool)
      {
        uint32_t cStride = bp.w * 4u;
        uint32_t cPf = kPfR8G8B8A8;
        uint32_t cBit = proto::kSensorOutRgba;
        uint64_t cLen = static_cast<uint64_t>(n) * 4u;
        if (bp.wantColor && bp.colorNeedsCpuConvert)
        {
          ConvertRgba8ToTargetFormat(
              bp.rec->rgbaTmpBuf.data(), bp.w, bp.h, bp.colorTargetPf,
              bp.slotBase + bp.rgbOff, cStride, cPf, cBit);
          cLen = static_cast<uint64_t>(cStride) * bp.h;
        }
        const uint64_t seq = bp.rec->bufferWriter.EndWrite(bp.slot);
        if (seq > 0)
        {
          if (bp.wantDepth)
          {
            v.depthBuf = bp.rec->bufferWriter.MakeDescriptor(
                bp.slot, seq, bp.depthOff, n * sizeof(float), bp.w, bp.h,
                bp.w * static_cast<uint32_t>(sizeof(float)), kPfFloat32R);
            v.outputMask |= proto::kSensorOutDepth;
          }
          if (bp.wantColor)
          {
            v.pixelFormat = cPf;
            v.outputMask |= cBit;
            v.rgbBuf = bp.rec->bufferWriter.MakeDescriptor(
                bp.slot, seq, bp.rgbOff, cLen, bp.w, bp.h, cStride, cPf);
          }
        }
      }
      else
      {
        if (bp.wantDepth)
        {
          v.depthPtr = bp.rec->depthBuf.data();
          v.depthCount = bp.rec->depthBuf.size();
          v.outputMask |= proto::kSensorOutDepth;
        }
        if (bp.wantColor)
        {
          uint32_t inlineTargetPf = bp.rec->spec.pixel_format;
          if (!IsExplicitColorConvertFormat(inlineTargetPf))
          {
            const bool wantRgba = (bp.outMask & proto::kSensorOutRgba) != 0;
            inlineTargetPf = wantRgba ? kPfR8G8B8A8 : kPfR8G8B8;
          }
          if (inlineTargetPf == kPfR8G8B8A8)
          {
            v.pixelFormat = kPfR8G8B8A8;
            v.outputMask |= proto::kSensorOutRgba;
            v.rgbPtr = bp.rec->rgbaTmpBuf.data();
            v.rgbBytes = bp.rec->rgbaTmpBuf.size();
          }
          else
          {
            const size_t outBytes =
                n * static_cast<size_t>(BytesPerPixelForColorFormat(inlineTargetPf));
            bp.rec->rgbBuf.resize(outBytes);
            uint32_t cStride = 0;
            uint32_t cPf = inlineTargetPf;
            uint32_t cBit = proto::kSensorOutRgb;
            ConvertRgba8ToTargetFormat(
                bp.rec->rgbaTmpBuf.data(), bp.w, bp.h, inlineTargetPf,
                bp.rec->rgbBuf.data(), cStride, cPf, cBit);
            v.pixelFormat = cPf;
            v.outputMask |= cBit;
            v.rgbPtr = bp.rec->rgbBuf.data();
            v.rgbBytes = bp.rec->rgbBuf.size();
          }
        }
      }
    }
    else if (bp.rec->spec.kind == proto::SensorKind::ThermalCamera)
    {
      uint16_t *tDst = nullptr;
      if (bp.useExtPool)
      {
        tDst = reinterpret_cast<uint16_t *>(bp.slotBase + bp.thermOff);
      }
      else
      {
        bp.rec->thermalBuf.resize(n);
        tDst = bp.rec->thermalBuf.data();
      }
      const uint16_t maxVal16 = bp.thermalIsL8 ? 255u : 65535u;
      const uint8_t *src = bp.rec->rgbaTmpBuf.data();
      for (size_t i = 0; i < n; ++i)
      {
        const uint16_t val =
            static_cast<uint16_t>(src[i * 4u + 0u]) |
            (static_cast<uint16_t>(src[i * 4u + 1u]) << 8u);
        tDst[i] = std::min(val, maxVal16);
      }
      const uint32_t thermPf = bp.thermalIsL8 ? kPfL8 : kPfL16;
      v.pixelFormat = thermPf;
      if (bp.useExtPool)
      {
        const uint64_t seq = bp.rec->bufferWriter.EndWrite(bp.slot);
        if (seq > 0)
        {
          v.thermalBuf = bp.rec->bufferWriter.MakeDescriptor(
              bp.slot, seq, bp.thermOff, n * sizeof(uint16_t), bp.w, bp.h,
              bp.w * static_cast<uint32_t>(sizeof(uint16_t)), thermPf);
          v.outputMask = proto::kSensorOutThermal;
        }
      }
      else
      {
        v.thermalPtr = bp.rec->thermalBuf.data();
        v.thermalCount = bp.rec->thermalBuf.size();
        v.outputMask = proto::kSensorOutThermal;
      }
    }
    else if (bp.rec->spec.kind == proto::SensorKind::SegmentationCamera)
    {
      const bool isPanoptic = (bp.rec->spec.segmentation_type == 1);
      const uint32_t bgLabel = bp.rec->ext.segBackgroundLabel & 0xFFu;
      uint8_t bgR = 0u, bgG = 0u, bgB = 0u;
      if (bp.rec->ext.hasSegBackgroundColor)
      {
        bgR = static_cast<uint8_t>(std::clamp(
            std::lround(bp.rec->ext.segBackgroundColor[0] * 255.0f), 0l, 255l));
        bgG = static_cast<uint8_t>(std::clamp(
            std::lround(bp.rec->ext.segBackgroundColor[1] * 255.0f), 0l, 255l));
        bgB = static_cast<uint8_t>(std::clamp(
            std::lround(bp.rec->ext.segBackgroundColor[2] * 255.0f), 0l, 255l));
      }

      uint32_t *semDst = nullptr;
      uint8_t *rgbDst = nullptr;
      if (bp.useExtPool)
      {
        semDst = reinterpret_cast<uint32_t *>(bp.slotBase + bp.semOff);
        if (bp.segEmitRgb)
          rgbDst = bp.slotBase + bp.rgbOff;
      }
      else
      {
        bp.rec->semanticBuf.resize(n);
        semDst = bp.rec->semanticBuf.data();
        if (bp.segEmitRgb)
        {
          bp.rec->segRgbBuf.resize(n * 3u);
          rgbDst = bp.rec->segRgbBuf.data();
        }
      }
      const uint8_t *src = bp.rec->rgbaTmpBuf.data();
      for (size_t i = 0; i < n; ++i)
      {
        const uint32_t raw24 =
            static_cast<uint32_t>(src[i * 4u + 0u]) |
            (static_cast<uint32_t>(src[i * 4u + 1u]) << 8u) |
            (static_cast<uint32_t>(src[i * 4u + 2u]) << 16u);
        const uint32_t id = isPanoptic ? raw24 : (raw24 & 0xFFu);
        semDst[i] = id;
        if (rgbDst)
        {
          const bool isBg =
              isPanoptic ? ((id & 0xFFFFu) == 0u) : (id == bgLabel);
          if (isBg)
          {
            rgbDst[i * 3u + 0u] = bgR;
            rgbDst[i * 3u + 1u] = bgG;
            rgbDst[i * 3u + 2u] = bgB;
          }
          else
          {
            uint8_t cr = 0, cg = 0, cb = 0;
            SegmentationPaletteColor(id, cr, cg, cb);
            rgbDst[i * 3u + 0u] = cr;
            rgbDst[i * 3u + 1u] = cg;
            rgbDst[i * 3u + 2u] = cb;
          }
        }
      }
      v.pixelFormat = kPfR8G8B8;
      if (bp.useExtPool)
      {
        const uint64_t seq = bp.rec->bufferWriter.EndWrite(bp.slot);
        if (seq > 0)
        {
          v.semanticBuf = bp.rec->bufferWriter.MakeDescriptor(
              bp.slot, seq, bp.semOff, n * sizeof(uint32_t), bp.w, bp.h,
              bp.w * static_cast<uint32_t>(sizeof(uint32_t)), 0u);
          v.outputMask = proto::kSensorOutSemanticId;
          if (bp.segEmitRgb)
          {
            v.rgbBuf = bp.rec->bufferWriter.MakeDescriptor(
                bp.slot, seq, bp.rgbOff, n * 3u, bp.w, bp.h, bp.w * 3u,
                kPfR8G8B8);
            v.outputMask |= proto::kSensorOutRgb;
          }
        }
      }
      else
      {
        v.semanticPtr = bp.rec->semanticBuf.data();
        v.semanticCount = bp.rec->semanticBuf.size();
        v.outputMask = proto::kSensorOutSemanticId;
        if (bp.segEmitRgb)
        {
          v.rgbPtr = bp.rec->segRgbBuf.data();
          v.rgbBytes = bp.rec->segRgbBuf.size();
          v.outputMask |= proto::kSensorOutRgb;
        }
      }
    }
    else if (bp.isBbox)
    {
      const size_t numGroups = bp.bboxGroups.size();
      std::vector<uint8_t> groupVis(numGroups, 0u);
      std::vector<uint32_t> visMinX(numGroups, bp.w);
      std::vector<uint32_t> visMinY(numGroups, bp.h);
      std::vector<uint32_t> visMaxX(numGroups, 0u);
      std::vector<uint32_t> visMaxY(numGroups, 0u);

      const uint8_t *src = bp.rec->rgbaTmpBuf.data();
      for (uint32_t py = 0; py < bp.h; ++py)
      {
        const size_t rowBase = static_cast<size_t>(py) * bp.w;
        for (uint32_t px = 0; px < bp.w; ++px)
        {
          const size_t idx4 = (rowBase + px) * 4u;
          const uint32_t gid =
              static_cast<uint32_t>(src[idx4 + 0u]) |
              (static_cast<uint32_t>(src[idx4 + 1u]) << 8u) |
              (static_cast<uint32_t>(src[idx4 + 2u]) << 16u);
          if (gid > 0u && gid < numGroups)
          {
            groupVis[gid] = 1u;
            if (px < visMinX[gid]) visMinX[gid] = px;
            if (py < visMinY[gid]) visMinY[gid] = py;
            if (px > visMaxX[gid]) visMaxX[gid] = px;
            if (py > visMaxY[gid]) visMaxY[gid] = py;
          }
        }
      }

      const auto bboxMode = bp.rec->ext.bboxType;
      gz::math::Matrix3d rGlWorld;
      gz::math::Vector3d tGl;
      gz::math::Quaterniond qGlWorld;
      gz::math::Matrix4d projGl;
      if (bboxMode != proto::BoundingBoxKind::Visible2D)
      {
        ComputeCameraGlView(bp.pose, rGlWorld, tGl, qGlWorld);
        if (bboxMode == proto::BoundingBoxKind::Full2D)
        {
          projGl = ComputeCameraGlProj(
              bp.w, bp.h, bp.hfov, bp.colorNearClip, bp.colorFarClip,
              bp.rec->spec.is_orthographic, bp.rec->ext.aspectRatio,
              bp.rec->ext.hasProjectionMatrix,
              bp.rec->ext.hasProjectionMatrix ? bp.rec->ext.projectionMatrix
                                              : nullptr);
        }
      }

      auto localAabbForVisual = [&](FilamentVisualHandle *_vis) -> BvhAabb {
        BvhAabb out;
        for (const auto &b : _vis->blasList)
        {
          if (b && !b->Empty())
            out.Expand(b->LocalAabb());
        }
        if (!out.Valid() && _vis->unscaledLocalAabb.Valid())
          out = _vis->unscaledLocalAabb;
        return out;
      };

      for (size_t gid = 1u; gid < numGroups; ++gid)
      {
        if (!groupVis[gid])
          continue;
        const auto &grp = bp.bboxGroups[gid];
        if (grp.members.empty())
          continue;

        if (bboxMode == proto::BoundingBoxKind::Visible2D)
        {
          const float minX = static_cast<float>(visMinX[gid]);
          const float minY = static_cast<float>(visMinY[gid]);
          const float bw = static_cast<float>(visMaxX[gid] - visMinX[gid]);
          const float bh = static_cast<float>(visMaxY[gid] - visMinY[gid]);
          proto::BoundingBoxResult bb;
          bb.label = grp.label;
          bb.center[0] = minX + bw * 0.5f;
          bb.center[1] = minY + bh * 0.5f;
          bb.center[2] = 0.0f;
          bb.size[0] = bw;
          bb.size[1] = bh;
          bb.size[2] = 0.0f;
          bb.orientation[0] = 0.0f;
          bb.orientation[1] = 0.0f;
          bb.orientation[2] = 0.0f;
          bb.orientation[3] = 1.0f;
          v.boundingBoxes.push_back(bb);
        }
        else if (bboxMode == proto::BoundingBoxKind::Full2D)
        {
          double sMinX = std::numeric_limits<double>::infinity();
          double sMinY = std::numeric_limits<double>::infinity();
          double sMaxX = -std::numeric_limits<double>::infinity();
          double sMaxY = -std::numeric_limits<double>::infinity();
          const double nearZ = -std::max(1e-4, bp.colorNearClip);
          const double dw = static_cast<double>(bp.w);
          const double dh = static_cast<double>(bp.h);

          auto addViewPoint = [&](const gz::math::Vector3d &_vp) {
            const double cx = projGl(0, 0) * _vp.X() + projGl(0, 1) * _vp.Y() +
                              projGl(0, 2) * _vp.Z() + projGl(0, 3);
            const double cy = projGl(1, 0) * _vp.X() + projGl(1, 1) * _vp.Y() +
                              projGl(1, 2) * _vp.Z() + projGl(1, 3);
            const double cw = projGl(3, 0) * _vp.X() + projGl(3, 1) * _vp.Y() +
                              projGl(3, 2) * _vp.Z() + projGl(3, 3);
            if (std::abs(cw) < 1e-9)
              return;
            const double ndcX = cx / cw;
            const double ndcY = cy / cw;
            const double sx = std::clamp((ndcX * 0.5 + 0.5) * dw, 0.0, dw);
            const double sy = std::clamp((1.0 - (ndcY * 0.5 + 0.5)) * dh, 0.0, dh);
            if (sx < sMinX) sMinX = sx;
            if (sy < sMinY) sMinY = sy;
            if (sx > sMaxX) sMaxX = sx;
            if (sy > sMaxY) sMaxY = sy;
          };

          static constexpr int kBoxEdges[12][2] = {
              {0, 1}, {1, 3}, {3, 2}, {2, 0},
              {4, 5}, {5, 7}, {7, 6}, {6, 4},
              {0, 4}, {1, 5}, {2, 6}, {3, 7}};

          for (const auto &m : grp.members)
          {
            if (m.vis->gltfBlasPending)
              this->engine_->EnsureVisualBlas(*m.vis);
            const BvhAabb lb = localAabbForVisual(m.vis);
            if (!lb.Valid())
              continue;
            const gz::math::Matrix4d wm =
                this->ComputeNodeWorldMatrix(*m.ns, m.nodeId, true);

            gz::math::Vector3d cornersV[8];
            bool allInFront = true;
            for (int ci = 0; ci < 8; ++ci)
            {
              const gz::math::Vector3d lp(
                  (ci & 1) ? lb.bmax.x : lb.bmin.x,
                  (ci & 2) ? lb.bmax.y : lb.bmin.y,
                  (ci & 4) ? lb.bmax.z : lb.bmin.z);
              const gz::math::Vector3d wp = wm * lp;
              cornersV[ci] = rGlWorld * wp + tGl;
              if (cornersV[ci].Z() > nearZ)
                allInFront = false;
            }

            size_t totalTris = 0;
            for (const auto &b : m.vis->blasList)
              if (b)
                totalTris += b->TriangleCount();

            if (allInFront && totalTris > 0 && totalTris <= 4096u)
            {
              for (const auto &b : m.vis->blasList)
              {
                if (!b)
                  continue;
                for (const auto &tri : b->Triangles())
                {
                  const BvhVec3 vs[3] = {tri.v0, tri.v0 + tri.e1, tri.v0 + tri.e2};
                  for (int k = 0; k < 3; ++k)
                  {
                    const gz::math::Vector3d wp =
                        wm * gz::math::Vector3d(vs[k].x, vs[k].y, vs[k].z);
                    addViewPoint(rGlWorld * wp + tGl);
                  }
                }
              }
            }
            else
            {
              for (int ei = 0; ei < 12; ++ei)
              {
                gz::math::Vector3d a = cornersV[kBoxEdges[ei][0]];
                gz::math::Vector3d b = cornersV[kBoxEdges[ei][1]];
                const bool aBehind = (a.Z() > nearZ);
                const bool bBehind = (b.Z() > nearZ);
                if (aBehind && bBehind)
                  continue;
                if (aBehind || bBehind)
                {
                  const double denom = b.Z() - a.Z();
                  if (std::abs(denom) < 1e-9)
                    continue;
                  const double t = (nearZ - a.Z()) / denom;
                  const gz::math::Vector3d clipP = a + (b - a) * t;
                  if (aBehind)
                    a = clipP;
                  else
                    b = clipP;
                }
                addViewPoint(a);
                addViewPoint(b);
              }
            }
          }

          if (sMaxX >= sMinX && sMaxY >= sMinY && std::isfinite(sMinX))
          {
            const float bw = static_cast<float>(sMaxX - sMinX);
            const float bh = static_cast<float>(sMaxY - sMinY);
            proto::BoundingBoxResult bb;
            bb.label = grp.label;
            bb.center[0] = static_cast<float>(sMinX) + bw * 0.5f;
            bb.center[1] = static_cast<float>(sMinY) + bh * 0.5f;
            bb.center[2] = 0.0f;
            bb.size[0] = bw;
            bb.size[1] = bh;
            bb.size[2] = 0.0f;
            bb.orientation[0] = 0.0f;
            bb.orientation[1] = 0.0f;
            bb.orientation[2] = 0.0f;
            bb.orientation[3] = 1.0f;
            v.boundingBoxes.push_back(bb);
          }
        }
        else  // BoundingBoxKind::Box3D
        {
          // Determine oriented reference frame from top-level model node
          // (or the visual itself for single-link objects).
          const auto &firstM = grp.members[0];
          gz::math::Quaterniond qBodyWorld =
              this->ComputeNodeWorldPose(*firstM.ns, firstM.nodeId).Rot();
          if (grp.topLevelNodeId != 0u &&
              this->FindNodeInScope(*firstM.ns, grp.topLevelNodeId) != nullptr)
          {
            qBodyWorld =
                this->ComputeNodeWorldPose(*firstM.ns, grp.topLevelNodeId).Rot();
          }
          qBodyWorld.Normalize();
          const gz::math::Quaterniond qBodyInv = qBodyWorld.Inverse();

          gz::math::Vector3d minL(
              std::numeric_limits<double>::infinity(),
              std::numeric_limits<double>::infinity(),
              std::numeric_limits<double>::infinity());
          gz::math::Vector3d maxL(
              -std::numeric_limits<double>::infinity(),
              -std::numeric_limits<double>::infinity(),
              -std::numeric_limits<double>::infinity());

          for (const auto &m : grp.members)
          {
            const BvhAabb lb = localAabbForVisual(m.vis);
            if (!lb.Valid())
              continue;
            const gz::math::Matrix4d wm =
                this->ComputeNodeWorldMatrix(*m.ns, m.nodeId, true);
            for (int ci = 0; ci < 8; ++ci)
            {
              const gz::math::Vector3d lp(
                  (ci & 1) ? lb.bmax.x : lb.bmin.x,
                  (ci & 2) ? lb.bmax.y : lb.bmin.y,
                  (ci & 4) ? lb.bmax.z : lb.bmin.z);
              const gz::math::Vector3d wp = wm * lp;
              const gz::math::Vector3d rp = qBodyInv.RotateVector(wp);
              minL.Min(rp);
              maxL.Max(rp);
            }
          }

          if (minL.X() <= maxL.X() && minL.Y() <= maxL.Y() && minL.Z() <= maxL.Z())
          {
            const gz::math::Vector3d obbSize = maxL - minL;
            const gz::math::Vector3d worldCenter =
                qBodyWorld.RotateVector((minL + maxL) * 0.5);
            const gz::math::Vector3d viewCenter = rGlWorld * worldCenter + tGl;
            gz::math::Quaterniond qViewBox = qGlWorld * qBodyWorld;
            qViewBox.Normalize();

            proto::BoundingBoxResult bb;
            bb.label = grp.label;
            bb.center[0] = static_cast<float>(viewCenter.X());
            bb.center[1] = static_cast<float>(viewCenter.Y());
            bb.center[2] = static_cast<float>(viewCenter.Z());
            bb.size[0] = static_cast<float>(obbSize.X());
            bb.size[1] = static_cast<float>(obbSize.Y());
            bb.size[2] = static_cast<float>(obbSize.Z());
            bb.orientation[0] = static_cast<float>(qViewBox.X());
            bb.orientation[1] = static_cast<float>(qViewBox.Y());
            bb.orientation[2] = static_cast<float>(qViewBox.Z());
            bb.orientation[3] = static_cast<float>(qViewBox.W());
            v.boundingBoxes.push_back(bb);
          }
        }
      }

      v.outputMask = proto::kSensorOutBoundingBoxes;
    }

    views.push_back(std::move(v));
  }
  const auto tPost1 = Clock::now();

  // Phase 6: Zero-copy binary serialization straight into Zenoh SHM
  const auto tEnc0 = Clock::now();
  size_t totalBytes = proto::kMsgHeaderBytes + 8u + 8u + 8u + 4u;
  for (const auto &v : views)
  {
    totalBytes += 53u + v.rgbBytes + v.depthCount * sizeof(float) +
                  v.intensityCount * sizeof(float) +
                  v.semanticCount * sizeof(uint32_t) +
                  v.thermalCount * sizeof(uint16_t) +
                  proto::EncodedSize(v.rgbBuf) +
                  proto::EncodedSize(v.depthBuf) +
                  proto::EncodedSize(v.intensityBuf) +
                  proto::EncodedSize(v.thermalBuf) +
                  proto::EncodedSize(v.semanticBuf);
    if ((v.outputMask & proto::kSensorOutBoundingBoxes) != 0u)
      totalBytes += 4u + v.boundingBoxes.size() * 44u;
  }

  auto serializeInto = [&](uint8_t *_dst, size_t _cap) -> bool {
    if (_cap < totalBytes)
      return false;
    uint8_t *p = _dst;
    auto putPod = [&p](const auto &_val) {
      std::memcpy(p, &_val, sizeof(_val));
      p += sizeof(_val);
    };
    auto putRaw = [&p](const void *_src, size_t _bytes) {
      if (_bytes > 0)
      {
        std::memcpy(p, _src, _bytes);
        p += _bytes;
      }
    };
    auto putExtBuf = [&putPod, &putRaw](const proto::ExternalBufferDescriptor &_d) {
      const uint8_t kindU8 = static_cast<uint8_t>(_d.kind);
      putPod(kindU8);
      if (_d.kind == proto::BufferKind::InlineCpu)
        return;
      putPod(_d.pool_id);
      putPod(_d.slot_index);
      putPod(_d.generation);
      putPod(_d.frame_seq);
      putPod(_d.byte_offset);
      putPod(_d.byte_length);
      putPod(_d.width);
      putPod(_d.height);
      putPod(_d.stride_bytes);
      putPod(_d.pixel_format);
      putPod(_d.iosurface_id);
      putPod(_d.dma_buf_fd);
      putPod(_d.sync_timeline_val);
      const uint32_t nameLen = static_cast<uint32_t>(_d.pool_name.size());
      putPod(nameLen);
      putRaw(_d.pool_name.data(), _d.pool_name.size());
    };

    const uint32_t magic = proto::kProtocolMagic;
    const uint16_t ver = proto::kProtocolVersion;
    const uint16_t msgType =
        static_cast<uint16_t>(proto::MsgType::SensorBatchResult);
    const uint32_t flags = 0u;
    const uint32_t payloadBytes =
        static_cast<uint32_t>(totalBytes - proto::kMsgHeaderBytes);
    putPod(magic);
    putPod(ver);
    putPod(msgType);
    putPod(flags);
    putPod(payloadBytes);

    const uint64_t worldEpoch = this->worldEpoch_;
    const uint64_t batchSeq = trig.batch_seq;
    const double simTime = trig.sim_time;
    const uint32_t count = static_cast<uint32_t>(views.size());
    putPod(worldEpoch);
    putPod(batchSeq);
    putPod(simTime);
    putPod(count);

    const uint32_t zeroLen = 0u;
    for (const auto &v : views)
    {
      const uint8_t kindU8 = static_cast<uint8_t>(v.kind);
      putPod(v.sensorId);
      putPod(kindU8);
      putPod(v.width);
      putPod(v.height);
      putPod(v.outputMask);
      putPod(v.pixelFormat);
      putPod(v.renderMs);

      const uint32_t rgbLen = static_cast<uint32_t>(v.rgbBytes);
      putPod(rgbLen);
      putRaw(v.rgbPtr, v.rgbBytes);

      const uint32_t depthLen = static_cast<uint32_t>(v.depthCount);
      putPod(depthLen);
      putRaw(v.depthPtr, v.depthCount * sizeof(float));

      const uint32_t intenLen = static_cast<uint32_t>(v.intensityCount);
      putPod(intenLen);
      putRaw(v.intensityPtr, v.intensityCount * sizeof(float));

      putPod(zeroLen);  // return_index_data

      const uint32_t semLen = static_cast<uint32_t>(v.semanticCount);
      putPod(semLen);
      putRaw(v.semanticPtr, v.semanticCount * sizeof(uint32_t));

      const uint32_t thermLen = static_cast<uint32_t>(v.thermalCount);
      putPod(thermLen);
      putRaw(v.thermalPtr, v.thermalCount * sizeof(uint16_t));

      putExtBuf(v.rgbBuf);
      putExtBuf(v.depthBuf);
      putExtBuf(v.intensityBuf);
      putExtBuf(v.thermalBuf);
      putExtBuf(v.semanticBuf);

      if ((v.outputMask & proto::kSensorOutBoundingBoxes) != 0u)
      {
        const uint32_t bbCount = static_cast<uint32_t>(v.boundingBoxes.size());
        putPod(bbCount);
        for (const auto &bb : v.boundingBoxes)
        {
          putPod(bb.label);
          putPod(bb.center[0]);
          putPod(bb.center[1]);
          putPod(bb.center[2]);
          putPod(bb.size[0]);
          putPod(bb.size[1]);
          putPod(bb.size[2]);
          putPod(bb.orientation[0]);
          putPod(bb.orientation[1]);
          putPod(bb.orientation[2]);
          putPod(bb.orientation[3]);
        }
      }
    }
    return true;
  };

  if (_sink)
  {
    _sink->SendDirect(totalBytes, serializeInto);
  }
  else if (_fallbackOut)
  {
    _fallbackOut->resize(totalBytes);
    serializeInto(_fallbackOut->data(), _fallbackOut->size());
  }

  if (this->prof_.enabled)
  {
    this->prof_.totalItems += plans.size();
    this->prof_.sumGpuSubmitUs +=
        std::chrono::duration<double, std::micro>(tGpuSub1 - tGpuSub0).count();
    this->prof_.sumLidarCpuUs +=
        std::chrono::duration<double, std::micro>(tLidar1 - tLidar0).count();
    this->prof_.sumGpuWaitUs +=
        std::chrono::duration<double, std::micro>(tWait1 - tWait0).count();
    this->prof_.sumPostProcessUs +=
        std::chrono::duration<double, std::micro>(tPost1 - tPost0).count();
    this->prof_.sumEncodeUs +=
        std::chrono::duration<double, std::micro>(Clock::now() - tEnc0).count();
  }
  return totalBytes;
}

std::vector<uint8_t> RemoteFilamentServer::HandleViewportConfig(
    const uint8_t *_data, size_t _len)
{
  proto::ViewportConfig req;
  proto::ViewportConfigReply rep;
  rep.ok = 0;

  if (!proto::Decode(_data, _len, req))
  {
    rep.error_message = "Malformed ViewportConfig";
    return proto::Encode(rep);
  }

  this->TouchClient(req.client_id);
  rep.camera_id = req.camera_id;

  const ViewportKey key{req.client_id, req.camera_id};
  auto &vpPtr = this->viewports_[key];
  if (!vpPtr)
  {
    vpPtr = std::make_unique<ViewportState>();
    vpPtr->clientId = req.client_id;
    vpPtr->cameraId = req.camera_id;
    if (auto cit = this->clients_.find(req.client_id);
        cit != this->clients_.end())
    {
      vpPtr->namespacePrefix = cit->second.namespacePrefix;
    }
    else
    {
      vpPtr->namespacePrefix = "gui/" + std::to_string(req.client_id);
    }
    vpPtr->lastFrameTime = Clock::now();
  }

  std::string err;
  if (!this->ConfigureOrResizeViewport(*vpPtr, req, err))
  {
    rep.ok = 0;
    rep.error_message = err;
    return proto::Encode(rep);
  }

  if (vpPtr->active)
  {
    float renderMs = 0.0f;
    this->RenderViewport(*vpPtr, renderMs);
  }

  rep.ok = 1;
  rep.camera_id = vpPtr->cameraId;
  rep.generation = vpPtr->generation;
  rep.width = vpPtr->shmWriter.Width();
  rep.height = vpPtr->shmWriter.Height();
  rep.pixel_format = static_cast<uint32_t>(vpPtr->shmWriter.PixelFormat());
  rep.active_transport = proto::kTransportShm;
  rep.shm_name = vpPtr->shmWriter.ShmName();
  return proto::Encode(rep);
}

std::vector<uint8_t> RemoteFilamentServer::HandleAssetBlob(
    const uint8_t *_data, size_t _len)
{
  proto::AssetBlobRequest req;
  proto::AssetBlobReply rep;
  rep.found = 0;
  if (!proto::Decode(_data, _len, req))
    return proto::Encode(rep);

  rep.asset_id = req.asset_id;
  proto::AssetRef ref;
  ref.asset_id = req.asset_id;
  ref.uri = req.uri;

  std::vector<std::string> allRoots;
  for (const auto &[cid, cs] : this->clients_)
  {
    allRoots.insert(allRoots.end(), cs.assetRootUris.begin(),
                    cs.assetRootUris.end());
  }

  const std::string resolved = this->ResolveAssetUri(ref, allRoots);
  if (!resolved.empty() && fs::is_regular_file(resolved))
  {
    std::ifstream ifs(resolved, std::ios::binary | std::ios::ate);
    if (ifs)
    {
      const std::streamsize sz = ifs.tellg();
      if (sz > 0 && sz <= 128 * 1024 * 1024)
      {
        ifs.seekg(0, std::ios::beg);
        rep.data.resize(static_cast<size_t>(sz));
        if (ifs.read(reinterpret_cast<char *>(rep.data.data()), sz))
        {
          rep.found = 1;
          rep.kind = GuessAssetKind(resolved);
          rep.extension = fs::path(resolved).extension().string();
        }
        else
        {
          rep.data.clear();
        }
      }
    }
  }
  return proto::Encode(rep);
}

proto::RendererSettings RemoteFilamentServer::BuildRendererSettings() const
{
  proto::RendererSettings s;
  if (!this->engine_)
    return s;
  const auto &qs = this->engine_->QualityState();
  s.quality_tier = static_cast<uint8_t>(qs.tier);
  s.enabled_features = qs.enabledFeatures;
  s.supported_features = qs.supportedFeatures;
  s.exposure_ev = qs.exposureEv;
  s.ibl_intensity = qs.iblIntensityLux;
  s.backend_name = this->engine_->BackendDisplayName();
  return s;
}

std::vector<uint8_t> RemoteFilamentServer::HandleRendererSettings(
    const uint8_t *_data, size_t _len)
{
  proto::RendererSettingsRequest req;
  proto::RendererSettingsReply rep;
  if (!proto::Decode(_data, _len, req) || !this->engine_)
  {
    rep.ok = 0;
    rep.error = "Malformed RendererSettingsRequest";
    rep.current = this->BuildRendererSettings();
    return proto::Encode(rep);
  }

  const auto op = static_cast<proto::RendererSettingsOp>(req.op);
  switch (op)
  {
    case proto::RendererSettingsOp::Get:
      rep.ok = 1;
      break;
    case proto::RendererSettingsOp::SetTier:
    {
      const uint8_t clampedTier = std::min<uint8_t>(
          req.quality_tier, static_cast<uint8_t>(proto::QualityTier::Ultra));
      this->engine_->SetQualityTier(
          static_cast<proto::QualityTier>(clampedTier));
      rep.ok = 1;
      break;
    }
    case proto::RendererSettingsOp::SetFeatures:
      if (req.feature_mask != 0u)
        this->engine_->ApplyFeatureMask(req.feature_mask, req.feature_values);
      if (req.has_exposure_ev != 0u)
        this->engine_->SetExposureEv(req.exposure_ev);
      if (req.has_ibl_intensity != 0u)
        this->engine_->SetIblIntensityLux(req.ibl_intensity);
      rep.ok = 1;
      break;
    case proto::RendererSettingsOp::ResetDefaults:
      this->engine_->ResetQualityDefaults();
      rep.ok = 1;
      break;
    default:
      rep.ok = 0;
      rep.error = "Unsupported RendererSettingsOp: " + std::to_string(req.op);
      break;
  }

  rep.current = this->BuildRendererSettings();
  if (this->opts_.verbose)
  {
    std::cerr << "[gz_remote_filament_server] RendererSettings op="
              << static_cast<int>(req.op) << " tier="
              << static_cast<int>(rep.current.quality_tier)
              << " feat=0x" << std::hex << rep.current.enabled_features << std::dec
              << " ev=" << rep.current.exposure_ev
              << " ibl=" << rep.current.ibl_intensity << std::endl;
  }
  return proto::Encode(rep);
}

// ===========================================================================
// Scene Delta Processing & Dual Namespaces
// ===========================================================================

void RemoteFilamentServer::ApplyDeltaBatch(const proto::SceneDeltaBatch &_batch)
{
  if (!this->engine_)
    return;

  this->TouchClient(_batch.client_id);

  std::string clientNs;
  if (auto cit = this->clients_.find(_batch.client_id);
      cit != this->clients_.end())
  {
    auto &cs = cit->second;
    if (_batch.seq > 0)
    {
      if (cs.lastSeq > 0 && _batch.seq != cs.lastSeq + 1)
      {
        std::cerr << "[gz_remote_filament_server] Sequence gap for client_id="
                  << _batch.client_id << " ns='" << _batch.namespace_prefix
                  << "': expected=" << (cs.lastSeq + 1)
                  << " got=" << _batch.seq << std::endl;
      }
      if (_batch.seq > cs.lastSeq)
        cs.lastSeq = _batch.seq;
    }
    cs.lastEpoch = _batch.world_epoch;
    clientNs = cs.namespacePrefix;
  }

  std::string nsPrefix = _batch.namespace_prefix;
  if (nsPrefix.empty())
    nsPrefix = clientNs.empty() ? "world" : clientNs;

  // Guard against demoted standalone clients sending stale "world" batches
  if (nsPrefix == "world" && this->authoritativePresent_ &&
      this->authoritativeClientId_ != 0 &&
      _batch.client_id != 0 &&
      _batch.client_id != this->authoritativeClientId_)
  {
    nsPrefix = clientNs.empty() ? ("gui/" + std::to_string(_batch.client_id))
                                : clientNs;
  }

  const bool isWorld = (nsPrefix == "world");
  if (isWorld && _batch.seq > this->worldLatestSeq_)
    this->worldLatestSeq_ = _batch.seq;

  if (_batch.clear_namespace)
  {
    this->ClearNamespace(nsPrefix);
    if (isWorld)
    {
      this->worldEpoch_ += 1;
      this->worldLatestSeq_ = _batch.seq;
      this->panopticGroupToInstId_.clear();
      this->nextPanopticInstId_ = 1u;
    }
  }

  NamespaceState &ns = this->GetOrCreateNamespace(nsPrefix);
  const auto assetRoots = this->AssetRootsForClient(_batch.client_id);

  // Overlay client scene_config guard: only "world" (or standalone when no
  // authoritative client is present) may modify scene sky/background/ambient!
  if (_batch.has_scene_config && (isWorld || !this->authoritativePresent_))
  {
    this->ApplySceneConfig(_batch.scene_config, assetRoots);
    if (isWorld)
    {
      this->lastWorldSceneConfig_ = _batch.scene_config;
      this->hasWorldSceneConfig_ = true;
    }
  }

  // 1. Destroys first
  for (uint64_t gid : _batch.destroy_dynamic_geoms)
    this->DestroyDynamicGeom(ns, gid);
  for (uint64_t sid : _batch.destroy_sensors)
    this->DestroySensor(ns, sid);
  for (uint64_t lid : _batch.destroy_lights)
    this->DestroyLight(ns, lid);
  for (uint64_t nid : _batch.destroy_nodes)
    this->DestroyNode(ns, nid);
  for (uint64_t mid : _batch.destroy_materials)
    this->DestroyMaterial(ns, mid);

  // 2. Materials before nodes/dynamic geoms
  for (const auto &mat : _batch.materials)
    this->UpsertMaterial(ns, mat, assetRoots);

  // 3. Nodes (two passes for parent-order independence)
  for (const auto &node : _batch.nodes)
    this->UpsertNode(ns, node, assetRoots);
  for (const auto &node : _batch.nodes)
  {
    auto it = ns.nodes.find(node.node_id);
    if (it == ns.nodes.end() || !it->second.visual)
      continue;
    const auto parentEnt = this->ResolveParentEntity(ns, node.parent_id);
    const gz::math::Vector3d localScale(
        node.local_scale.x, node.local_scale.y, node.local_scale.z);
    this->engine_->SetVisualTransform(
        *it->second.visual, parentEnt, FromWirePose(node.local_pose), localScale);
    this->RefreshNodeVisual(ns, it->second, false);
  }

  // 4. Transforms (track whether any geometry node actually moved so 60 Hz
  //    GUI camera orbiting doesn't needlessly invalidate the BVH TLAS)
  bool anyNodeTransform = false;
  for (const auto &tf : _batch.transforms)
  {
    if (this->ApplyTransform(ns, _batch.client_id, tf))
      anyNodeTransform = true;
  }

  // 5. Lights
  for (const auto &light : _batch.lights)
    this->UpsertLight(ns, light);

  // 6. Sensors
  for (const auto &sensor : _batch.sensors)
    this->UpsertSensor(ns, _batch.client_id, sensor);

  // 7. Dynamic overlay geometries
  for (const auto &dg : _batch.dynamic_geoms)
    this->UpsertDynamicGeom(ns, dg);

  // 8. Visual flags overrides
  for (const auto &vf : _batch.visual_flags)
    this->ApplyVisualFlags(ns, vf);

  if (!_batch.nodes.empty() || anyNodeTransform ||
      !_batch.destroy_nodes.empty() || !_batch.visual_flags.empty() ||
      !_batch.dynamic_geoms.empty() || !_batch.destroy_dynamic_geoms.empty() ||
      _batch.clear_namespace)
  {
    this->tlasDirty_ = true;
  }
}

void RemoteFilamentServer::ClearNamespace(const std::string &_nsPrefix)
{
  auto it = this->namespaces_.find(_nsPrefix);
  if (it == this->namespaces_.end())
    return;
  auto &ns = it->second;

  std::vector<uint64_t> ids;
  for (const auto &kv : ns.dynamicGeoms) ids.push_back(kv.first);
  for (uint64_t id : ids) this->DestroyDynamicGeom(ns, id);

  ids.clear();
  for (const auto &kv : ns.sensors) ids.push_back(kv.first);
  for (uint64_t id : ids) this->DestroySensor(ns, id);

  ids.clear();
  for (const auto &kv : ns.lights) ids.push_back(kv.first);
  for (uint64_t id : ids) this->DestroyLight(ns, id);

  ids.clear();
  for (const auto &kv : ns.nodes) ids.push_back(kv.first);
  for (uint64_t id : ids) this->DestroyNode(ns, id);

  ids.clear();
  for (const auto &kv : ns.materials) ids.push_back(kv.first);
  for (uint64_t id : ids) this->DestroyMaterial(ns, id);

  ns.entityToNodes.clear();
  this->tlasDirty_ = true;
}

void RemoteFilamentServer::ApplySceneConfig(
    const proto::SceneConfigDelta &_cfg,
    const std::vector<std::string> &_assetRoots)
{
  if (!this->engine_)
    return;
  if (_cfg.has_ambient)
  {
    this->engine_->SetAmbientColor(
        _cfg.ambient[0], _cfg.ambient[1], _cfg.ambient[2]);
  }
  if (_cfg.has_background)
  {
    this->engine_->SetBackgroundColor(
        _cfg.background[0], _cfg.background[1], _cfg.background[2],
        _cfg.background[3]);
  }
  if (_cfg.has_sky)
  {
    this->engine_->SetSkyEnabled(_cfg.sky_enabled != 0);
  }
  for (const auto &kv : _cfg.properties)
  {
    if (kv.key == proto::props::kHdriUri &&
        kv.type == proto::PropertyValueType::String && !kv.str_val.empty())
    {
      if (this->opts_.engineOpts.envMapPath.empty() &&
          !this->opts_.engineOpts.noDefaultIbl)
      {
        proto::AssetRef ref;
        ref.uri = kv.str_val;
        const std::string resolved = this->ResolveAssetUri(ref, _assetRoots);
        if (!resolved.empty())
          this->engine_->LoadEnvironmentHdr(resolved);
      }
    }
    else if (kv.key == proto::props::kHdriIntensity)
    {
      float v = 0.0f;
      if (!this->opts_.engineOpts.hasIblIntensityOverride && TryPropFloat(kv, v))
        this->engine_->SetIblIntensityLux(v);
    }
    else if (kv.key == proto::props::kExposureEv)
    {
      float v = 0.0f;
      if (!this->opts_.engineOpts.hasExposureOverride && TryPropFloat(kv, v))
        this->engine_->SetExposureEv(v);
    }
  }
}

MaterialParamsCache RemoteFilamentServer::BuildMaterialParams(
    const proto::MaterialUpsert &_m,
    const std::vector<std::string> &_assetRoots)
{
  MaterialParamsCache p;
  p.baseColor[0] = _m.diffuse[0];
  p.baseColor[1] = _m.diffuse[1];
  p.baseColor[2] = _m.diffuse[2];
  p.baseColor[3] = _m.diffuse[3];
  p.emissive[0] = _m.emissive[0];
  p.emissive[1] = _m.emissive[1];
  p.emissive[2] = _m.emissive[2];
  p.roughness = std::clamp(_m.roughness, 0.04f, 1.0f);
  p.metallic = std::clamp(_m.metallic, 0.0f, 1.0f);
  p.transparency = std::clamp(_m.transparency, 0.0f, 1.0f);
  if (_m.alpha_mode == proto::AlphaMode::Blend && _m.diffuse[3] < 0.995f)
  {
    p.transparency =
        std::max(p.transparency, std::clamp(1.0f - _m.diffuse[3], 0.0f, 1.0f));
  }
  p.alphaCutoff = _m.alpha_cutoff;
  p.alphaMode = _m.alpha_mode;
  p.lightingEnabled = _m.lighting_enabled;
  p.depthCheckEnabled = _m.depth_check_enabled;
  p.depthWriteEnabled = _m.depth_write_enabled;
  p.doubleSided = _m.double_sided;
  p.castShadows = _m.cast_shadows;
  p.receiveShadows = _m.receive_shadows;
  p.renderOrder = _m.render_order;

  if (!_m.albedo_map.Empty())
    p.albedoPath = this->ResolveAssetUri(_m.albedo_map, _assetRoots);
  if (!_m.normal_map.Empty())
    p.normalPath = this->ResolveAssetUri(_m.normal_map, _assetRoots);
  if (!_m.roughness_map.Empty())
    p.roughnessPath = this->ResolveAssetUri(_m.roughness_map, _assetRoots);
  if (!_m.metalness_map.Empty())
    p.metalnessPath = this->ResolveAssetUri(_m.metalness_map, _assetRoots);
  if (!_m.emissive_map.Empty())
    p.emissivePath = this->ResolveAssetUri(_m.emissive_map, _assetRoots);
  if (!_m.light_map.Empty())
    p.lightMapPath = this->ResolveAssetUri(_m.light_map, _assetRoots);

  for (const auto &kv : _m.properties)
  {
    float fv = 0.0f;
    if (kv.key == proto::props::kClearcoat && TryPropFloat(kv, fv))
      p.clearcoat = std::clamp(fv, 0.0f, 1.0f);
    else if (kv.key == proto::props::kClearcoatRoughness && TryPropFloat(kv, fv))
      p.clearcoatRoughness = std::clamp(fv, 0.04f, 1.0f);
    else if (kv.key == proto::props::kAoMap &&
             kv.type == proto::PropertyValueType::String && !kv.str_val.empty())
    {
      proto::AssetRef aoRef;
      aoRef.uri = kv.str_val;
      p.aoPath = this->ResolveAssetUri(aoRef, _assetRoots);
    }
  }
  return p;
}

void RemoteFilamentServer::UpsertMaterial(
    NamespaceState &_ns,
    const proto::MaterialUpsert &_m,
    const std::vector<std::string> &_assetRoots)
{
  if (_m.material_id == 0)
    return;
  const bool existed = (_ns.materials.find(_m.material_id) != _ns.materials.end());
  MaterialRecord rec;
  rec.spec = _m;
  rec.params = this->BuildMaterialParams(_m, _assetRoots);
  const MaterialParamsCache updatedParams = rec.params;
  _ns.materials[_m.material_id] = std::move(rec);

  if (!this->engine_)
    return;

  // Refresh any existing nodes & DynamicGeoms bound to this material_id
  // (also covers materials arriving after nodes or edited live).
  auto refreshInSpace = [&](NamespaceState &_space) {
    bool anyUpdated = false;
    for (auto &[nid, nrec] : _space.nodes)
    {
      if (nrec.spec.material_id == _m.material_id)
      {
        nrec.baseMaterial = updatedParams;
        nrec.hasCustomMaterial = true;
        this->RefreshNodeVisual(_space, nrec, true);
        anyUpdated = true;
      }
    }
    for (auto &[gid, dgRec] : _space.dynamicGeoms)
    {
      bool matches = (dgRec.spec.material_id == _m.material_id);
      if (!matches && dgRec.spec.material_id == 0 &&
          dgRec.spec.parent_visual_id != 0)
      {
        if (const auto *pNode =
                this->FindNodeInScope(_space, dgRec.spec.parent_visual_id))
        {
          matches = (pNode->spec.material_id == _m.material_id);
        }
      }
      if (matches)
      {
        this->RefreshDynamicGeom(_space, dgRec);
        anyUpdated = true;
      }
    }
    if (anyUpdated)
      this->tlasDirty_ = true;
  };

  if (existed || !_ns.nodes.empty() || !_ns.dynamicGeoms.empty() ||
      _ns.prefix == "world")
  {
    refreshInSpace(_ns);
    if (_ns.prefix == "world")
    {
      for (auto &[name, space] : this->namespaces_)
      {
        if (name != "world")
          refreshInSpace(space);
      }
    }
  }
}

void RemoteFilamentServer::UpsertNode(
    NamespaceState &_ns,
    const proto::NodeUpsert &_n,
    const std::vector<std::string> &_assetRoots)
{
  if (_n.node_id == 0 || !this->engine_)
    return;

  if (_ns.nodes.find(_n.node_id) != _ns.nodes.end())
    this->DestroyNode(_ns, _n.node_id);

  auto vis = this->engine_->CreateVisual();
  if (!vis)
    return;

  vis->visible = _n.visible;
  vis->visibilityFlags = _n.visibility_flags;
  vis->wireframe = _n.wireframe;
  vis->castShadows = _n.cast_shadows;
  vis->depthCheckEnabled = _n.depth_check_enabled;
  vis->transparency = std::clamp(_n.transparency, 0.0f, 1.0f);
  vis->label = _n.label;
  vis->hasTemperature = _n.has_temperature;
  vis->temperature = _n.has_temperature ? _n.temperature : 295.0f;

  // Resolve material (if specified)
  const MaterialRecord *matRec =
      (_n.material_id != 0) ? this->ResolveMaterial(_ns, _n.material_id)
                            : nullptr;
  MaterialParamsCache effMat;
  effMat.baseColor[0] = effMat.baseColor[1] = effMat.baseColor[2] = 0.72f;
  effMat.baseColor[3] = 1.0f;
  effMat.roughness = 0.5f;
  effMat.metallic = 0.0f;
  bool hasCustomMat = false;
  if (matRec)
  {
    effMat = matRec->params;
    hasCustomMat = true;
  }

  const gz::math::Vector3d geomScale =
      ComputeGeomScale(_n.geom_kind, _n.geom_params);

  NodeRecord rec;
  rec.spec = _n;
  rec.namespacePrefix = _ns.prefix;
  rec.visual = std::move(vis);
  rec.geomScale = geomScale;
  rec.baseMaterial = effMat;
  rec.hasCustomMaterial = hasCustomMat;

  // Parse extended per-node sensor metadata from NodeUpsert::properties
  for (const auto &kv : _n.properties)
  {
    float fv = 0.0f;
    int64_t iv = 0;
    if (kv.key == proto::props::kLaserRetro && TryPropFloat(kv, fv))
    {
      rec.hasLaserRetro = true;
      rec.laserRetro = std::clamp(fv, 0.0f, 2000.0f);
    }
    else if (kv.key == proto::props::kTemperatureMapUri &&
             kv.type == proto::PropertyValueType::String && !kv.str_val.empty())
    {
      proto::AssetRef ref;
      ref.uri = kv.str_val;
      const std::string resolved = this->ResolveAssetUri(ref, _assetRoots);
      rec.temperatureMapPath = !resolved.empty() ? resolved : kv.str_val;
    }
    else if (kv.key == proto::props::kTemperatureMin && TryPropFloat(kv, fv))
    {
      rec.hasTempMin = true;
      rec.tempMin = fv;
    }
    else if (kv.key == proto::props::kTemperatureMax && TryPropFloat(kv, fv))
    {
      rec.hasTempMax = true;
      rec.tempMax = fv;
    }
    else if (kv.key == proto::props::kTopLevelNodeId && TryPropInt64(kv, iv) &&
             iv > 0)
    {
      rec.topLevelNodeId = static_cast<uint64_t>(iv);
    }
  }

  const EffectiveNodeState eff = this->ComputeEffectiveNodeState(_ns, rec);
  rec.visual->visible = eff.visible;
  rec.visual->visibilityFlags = eff.visFlags;
  rec.visual->wireframe = eff.wireframe;
  rec.visual->castShadows = eff.castShadows;
  rec.visual->depthCheckEnabled = eff.depthCheck;
  rec.visual->transparency = eff.transparency;
  rec.visual->renderOrder = eff.renderOrder;
  rec.visual->label = eff.label;
  rec.visual->topLevelNodeId = eff.topLevelNodeId;
  rec.visual->hasTemperature = eff.hasTemperature;
  rec.visual->temperature = eff.temperature;
  rec.visual->temperatureMapPath = eff.temperatureMapPath;
  rec.visual->hasTempMin = eff.hasTempMin;
  rec.visual->tempMin = eff.tempMin;
  rec.visual->hasTempMax = eff.hasTempMax;
  rec.visual->tempMax = eff.tempMax;
  rec.visual->hasLaserRetro = eff.hasLaserRetro;
  rec.visual->laserRetro = eff.laserRetro;
  rec.visual->albedoGray =
      hasCustomMat
          ? std::clamp(0.299f * effMat.baseColor[0] +
                           0.587f * effMat.baseColor[1] +
                           0.114f * effMat.baseColor[2],
                       0.0f, 1.0f)
          : 0.5f;

  MaterialParamsCache attachMat = effMat;
  if (eff.transparency > 0.001f)
    attachMat.transparency = std::max(attachMat.transparency, eff.transparency);
  if (!eff.depthCheck)
  {
    attachMat.depthCheckEnabled = false;
    attachMat.depthWriteEnabled = false;
  }

  switch (_n.geom_kind)
  {
    case proto::GeometryKind::None:
      break;
    case proto::GeometryKind::Box:
    case proto::GeometryKind::Sphere:
    case proto::GeometryKind::Cylinder:
    case proto::GeometryKind::Capsule:
    case proto::GeometryKind::Cone:
    case proto::GeometryKind::Plane:
      this->engine_->AttachPrimitive(
          *rec.visual, _n.geom_kind, _n.geom_params, &attachMat);
      break;
    case proto::GeometryKind::MeshUri:
    {
      const std::string resolved =
          this->ResolveAssetUri(_n.mesh_asset, _assetRoots);
      if (!resolved.empty())
      {
        const MaterialParamsCache *overridePtr =
            hasCustomMat ? &attachMat : nullptr;
        if (!this->engine_->AttachMeshFromFile(
                *rec.visual, resolved, _n.mesh_asset.submesh_name,
                _n.mesh_asset.center_submesh, overridePtr) &&
            this->opts_.verbose)
        {
          std::cerr << "[gz_remote_filament_server] Failed to load mesh URI: "
                    << resolved << std::endl;
        }
      }
      else if (this->opts_.verbose)
      {
        std::cerr << "[gz_remote_filament_server] Could not resolve mesh URI: '"
                  << _n.mesh_asset.uri << "'" << std::endl;
      }
      break;
    }
    case proto::GeometryKind::MeshInline:
      if (_n.has_inline_mesh && !_n.inline_mesh.positions.empty())
      {
        this->engine_->AttachInlineMesh(
            *rec.visual, _n.inline_mesh.mesh_id, _n.inline_mesh, &attachMat);
      }
      break;
    case proto::GeometryKind::Text:
    case proto::GeometryKind::Heightmap:
    default:
      break;
  }

  // Keep primitive geomScale isolated on geomEntity so child visuals/DynamicGeoms
  // parented to rootEntity are never distorted!
  this->engine_->SetVisualGeomScale(*rec.visual, geomScale);
  const auto parentEnt = this->ResolveParentEntity(_ns, _n.parent_id);
  const gz::math::Vector3d localScale(
      _n.local_scale.x, _n.local_scale.y, _n.local_scale.z);
  this->engine_->SetVisualTransform(
      *rec.visual, parentEnt, FromWirePose(_n.local_pose), localScale);

  // Apply transparency / depth-check overrides on meshes without custom material
  // (e.g., glTF or Assimp models created with node-level transparency or X-ray).
  if (!rec.visual->primSlots.empty() && !hasCustomMat &&
      (eff.transparency > 0.001f || !eff.depthCheck))
  {
    this->engine_->SetVisualTransparencyAndDepth(
        *rec.visual, eff.transparency, eff.depthCheck, nullptr);
  }
  rec.appliedDepthCheck = eff.depthCheck;
  rec.appliedTransparency = eff.transparency;

  this->engine_->ApplyVisualVisualState(
      *rec.visual, eff.visible, eff.visFlags, eff.wireframe, eff.castShadows,
      eff.depthCheck, eff.transparency, eff.renderOrder);

  if (_n.entity_id != 0)
  {
    auto &vec = _ns.entityToNodes[_n.entity_id];
    if (std::find(vec.begin(), vec.end(), _n.node_id) == vec.end())
      vec.push_back(_n.node_id);
  }
  _ns.nodes[_n.node_id] = std::move(rec);

  // Re-parent any existing child visuals, lights, DynamicGeoms, or sensors
  // (covers parent re-upsert AND child-before-parent arrival across batches).
  this->ReattachChildrenOf(_ns, _n.node_id);
}

void RemoteFilamentServer::SyncViewportsForCamera(
    const NamespaceState &_ns,
    uint64_t _clientId,
    uint64_t _cameraId,
    const gz::math::Pose3d &_worldPose,
    const proto::SensorUpsert *_specOverride)
{
  if (!this->engine_)
    return;
  for (auto &[key, vp] : this->viewports_)
  {
    if (!vp || vp->cameraId != _cameraId || !vp->camView)
      continue;

    // Match by owning client_id as well as namespacePrefix: a Standalone GUI
    // client (no Authoritative server yet) gets vp->namespacePrefix = "world"
    // on handshake while RemoteRenderEngine sends its camera deltas under
    // "gui/<client_id>".
    const bool matchesOwner =
        (_clientId != 0 && vp->clientId == _clientId) ||
        (vp->namespacePrefix == _ns.prefix) ||
        (vp->clientId != 0 &&
         _ns.prefix == ("gui/" + std::to_string(vp->clientId)));
    if (!matchesOwner)
      continue;

    vp->config.camera_pose = ToWirePose(_worldPose);
    vp->worldPose = _worldPose;
    if (_specOverride)
    {
      const double hfov = (_specOverride->hfov > 0.01 && _specOverride->hfov < 3.13)
                              ? _specOverride->hfov
                              : vp->camView->hfov;
      const double nearC = (_specOverride->near_clip > 0.0)
                               ? _specOverride->near_clip
                               : vp->camView->nearClip;
      const double farC = (_specOverride->far_clip > nearC)
                              ? _specOverride->far_clip
                              : vp->camView->farClip;
      vp->config.hfov = hfov;
      vp->config.near_clip = nearC;
      vp->config.far_clip = farC;
      vp->config.is_orthographic = _specOverride->is_orthographic;
      vp->config.visibility_mask = _specOverride->visibility_mask;
      this->engine_->ConfigureCameraView(
          *vp->camView, vp->camView->width, vp->camView->height, hfov, nearC,
          farC, _specOverride->is_orthographic, _specOverride->visibility_mask,
          true, false, false);
    }
    this->engine_->SetCameraWorldPose(*vp->camView, _worldPose);
  }
}

bool RemoteFilamentServer::ApplyTransform(
    NamespaceState &_ns,
    uint64_t _clientId,
    const proto::TransformUpdate &_t)
{
  const auto pose = FromWirePose(_t.local_pose);
  const gz::math::Vector3d scale(_t.local_scale.x, _t.local_scale.y,
                                 _t.local_scale.z);

  if (auto it = _ns.nodes.find(_t.node_id); it != _ns.nodes.end())
  {
    auto &rec = it->second;
    rec.spec.local_pose = _t.local_pose;
    rec.spec.local_scale = _t.local_scale;
    if (_t.reparent)
      rec.spec.parent_id = _t.parent_id;

    const float linMag2 =
        _t.linear_velocity.x * _t.linear_velocity.x +
        _t.linear_velocity.y * _t.linear_velocity.y +
        _t.linear_velocity.z * _t.linear_velocity.z;
    const float angMag2 =
        _t.angular_velocity.x * _t.angular_velocity.x +
        _t.angular_velocity.y * _t.angular_velocity.y +
        _t.angular_velocity.z * _t.angular_velocity.z;
    rec.hasVelocity = (linMag2 > 1e-8f || angMag2 > 1e-8f);
    rec.linearVel.Set(_t.linear_velocity.x, _t.linear_velocity.y,
                      _t.linear_velocity.z);
    rec.angularVel.Set(_t.angular_velocity.x, _t.angular_velocity.y,
                       _t.angular_velocity.z);

    if (rec.visual)
    {
      const auto parentEnt = this->ResolveParentEntity(_ns, rec.spec.parent_id);
      this->engine_->SetVisualTransform(*rec.visual, parentEnt, pose, scale);
    }
    if (_t.reparent)
      this->RefreshSubtree(_ns, _t.node_id, false);

    // Refresh any camera/sensor parented under a moving node in this namespace
    for (auto &[sid, srec] : _ns.sensors)
    {
      if (!srec || srec->spec.parent_id == 0)
        continue;
      const gz::math::Pose3d swp =
          this->ComputeNodeWorldPose(_ns, srec->spec.parent_id) *
          FromWirePose(srec->spec.local_pose);
      srec->lastWorldPose = swp;
      if (srec->camView)
        this->engine_->SetCameraWorldPose(*srec->camView, swp);
      this->SyncViewportsForCamera(_ns, _clientId, sid, swp);
    }
    return true;
  }

  if (auto lit = _ns.lights.find(_t.node_id); lit != _ns.lights.end())
  {
    lit->second.spec.local_pose = _t.local_pose;
    if (_t.reparent)
      lit->second.spec.parent_id = _t.parent_id;
    if (lit->second.handle)
    {
      const auto parentEnt =
          this->ResolveParentEntity(_ns, lit->second.spec.parent_id);
      this->engine_->SetLightPose(*lit->second.handle, parentEnt, pose);
    }
    return false;
  }

  if (auto sit = _ns.sensors.find(_t.node_id);
      sit != _ns.sensors.end() && sit->second)
  {
    auto &rec = *sit->second;
    rec.spec.local_pose = _t.local_pose;
    if (_t.reparent)
      rec.spec.parent_id = _t.parent_id;
    gz::math::Pose3d wp = pose;
    if (rec.spec.parent_id != 0)
      wp = this->ComputeNodeWorldPose(_ns, rec.spec.parent_id) * pose;
    rec.lastWorldPose = wp;
    if (rec.camView)
      this->engine_->SetCameraWorldPose(*rec.camView, wp);
    // Keep any active SHM viewport bound to this camera ID in sync (fixes 3D
    // orbiting / pan / zoom when MinimalScene registers the camera as both a
    // SensorUpsert and a ViewportConfig!).
    this->SyncViewportsForCamera(_ns, _clientId, _t.node_id, wp);
    return false;
  }

  this->SyncViewportsForCamera(_ns, _clientId, _t.node_id, pose);
  return false;
}

void RemoteFilamentServer::UpsertLight(
    NamespaceState &_ns, const proto::LightUpsert &_l)
{
  if (_l.light_id == 0 || !this->engine_)
    return;

  this->DestroyLight(_ns, _l.light_id);

  const auto parentEnt = this->ResolveParentEntity(_ns, _l.parent_id);
  auto handle = this->engine_->CreateLight(_l, parentEnt);
  if (!handle)
    return;

  LightRecord rec;
  rec.spec = _l;
  rec.handle = std::move(handle);
  _ns.lights[_l.light_id] = std::move(rec);
}

RemoteFilamentServer::SensorExtConfig RemoteFilamentServer::ParseSensorExtConfig(
    const proto::SensorUpsert &_s)
{
  SensorExtConfig ext;
  // Pass 1: apply lens_type preset defaults before explicit overrides
  for (const auto &kv : _s.properties)
  {
    int64_t iv = 0;
    if (kv.key == proto::props::kLensType && TryPropInt64(kv, iv))
    {
      ext.lens.lensType = static_cast<int>(iv);
      switch (ext.lens.lensType)
      {
        case 0:  // Gnomonic
          ext.lens.c1 = 1.0; ext.lens.c2 = 1.0; ext.lens.c3 = 0.0;
          ext.lens.f = 1.0; ext.lens.funType = 2;
          break;
        case 1:  // Stereographic
          ext.lens.c1 = 2.0; ext.lens.c2 = 2.0; ext.lens.c3 = 0.0;
          ext.lens.f = 1.0; ext.lens.funType = 2;
          break;
        case 2:  // Equidistant
          ext.lens.c1 = 1.0; ext.lens.c2 = 1.0; ext.lens.c3 = 0.0;
          ext.lens.f = 1.0; ext.lens.funType = 0;
          break;
        case 3:  // EquisolidAngle
          ext.lens.c1 = 2.0; ext.lens.c2 = 2.0; ext.lens.c3 = 0.0;
          ext.lens.f = 1.0; ext.lens.funType = 1;
          break;
        case 4:  // Orthographic
          ext.lens.c1 = 1.0; ext.lens.c2 = 1.0; ext.lens.c3 = 0.0;
          ext.lens.f = 1.0; ext.lens.funType = 1;
          break;
        default:  // Custom (5)
          break;
      }
    }
  }

  // Pass 2: parse all sensor extension properties
  for (const auto &kv : _s.properties)
  {
    float fv = 0.0f;
    double dv = 0.0;
    int64_t iv = 0;
    bool bv = false;
    float v4[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    if (kv.key == proto::props::kAntiAliasing && TryPropInt64(kv, iv))
    {
      ext.antiAliasing = static_cast<int>(std::clamp<int64_t>(iv, 0, 16));
    }
    else if (kv.key == proto::props::kAspectRatio && TryPropDouble(kv, dv) &&
             dv > 1e-4)
    {
      ext.aspectRatio = dv;
    }
    else if (kv.key == proto::props::kBackgroundColor && TryPropVec4(kv, v4))
    {
      ext.hasBackgroundColor = true;
      std::memcpy(ext.backgroundColor, v4, sizeof(v4));
    }
    else if (kv.key == proto::props::kProjectionMatrix &&
             kv.type == proto::PropertyValueType::Bytes &&
             kv.bytes_val.size() >= 64u)
    {
      ext.hasProjectionMatrix = true;
      for (size_t i = 0; i < 16u; ++i)
      {
        float elem = 0.0f;
        std::memcpy(&elem, kv.bytes_val.data() + i * 4u, sizeof(float));
        ext.projectionMatrix[i] = static_cast<double>(elem);
      }
    }
    else if (kv.key == proto::props::kThermalAmbientRange && TryPropFloat(kv, fv))
    {
      ext.thermalAmbientRange = std::max(0.0f, fv);
    }
    else if (kv.key == proto::props::kThermalHeatSourceRange && TryPropFloat(kv, fv))
    {
      ext.thermalHeatSourceRange = std::max(0.0f, fv);
    }
    else if (kv.key == proto::props::kSegBackgroundLabel && TryPropInt64(kv, iv))
    {
      ext.segBackgroundLabel = static_cast<uint32_t>(iv & 0xFF);
    }
    else if (kv.key == proto::props::kSegBackgroundColor && TryPropVec4(kv, v4))
    {
      ext.hasSegBackgroundColor = true;
      std::memcpy(ext.segBackgroundColor, v4, sizeof(v4));
    }
    else if (kv.key == proto::props::kSegColoredMap && TryPropBool(kv, bv))
    {
      ext.segColoredMap = bv;
    }
    else if (kv.key == proto::props::kBboxType && TryPropInt64(kv, iv))
    {
      if (iv == 0)
        ext.bboxType = proto::BoundingBoxKind::Visible2D;
      else if (iv == 1)
        ext.bboxType = proto::BoundingBoxKind::Full2D;
      else if (iv == 2)
        ext.bboxType = proto::BoundingBoxKind::Box3D;
    }
    else if (kv.key == proto::props::kLensC1 && TryPropDouble(kv, dv))
    {
      ext.lens.c1 = dv;
    }
    else if (kv.key == proto::props::kLensC2 && TryPropDouble(kv, dv))
    {
      ext.lens.c2 = dv;
    }
    else if (kv.key == proto::props::kLensC3 && TryPropDouble(kv, dv))
    {
      ext.lens.c3 = dv;
    }
    else if (kv.key == proto::props::kLensF && TryPropDouble(kv, dv))
    {
      ext.lens.f = dv;
    }
    else if (kv.key == proto::props::kLensFun && TryPropInt64(kv, iv))
    {
      ext.lens.funType = static_cast<int>(std::clamp<int64_t>(iv, 0, 2));
    }
    else if (kv.key == proto::props::kLensCutoffAngle && TryPropDouble(kv, dv) &&
             dv > 0.0)
    {
      ext.lens.cutoffAngle = dv;
    }
    else if (kv.key == proto::props::kLensScaleToHfov && TryPropBool(kv, bv))
    {
      ext.lens.scaleToHfov = bv;
    }
    else if (kv.key == proto::props::kLensEnvTextureSize &&
             TryPropInt64(kv, iv) && iv > 0)
    {
      ext.lens.envTextureSize =
          static_cast<uint32_t>(std::clamp<int64_t>(iv, 64, 2048));
    }
  }
  return ext;
}

void RemoteFilamentServer::UpsertSensor(
    NamespaceState &_ns,
    uint64_t _clientId,
    const proto::SensorUpsert &_s)
{
  if (_s.sensor_id == 0 || !this->engine_)
    return;

  gz::math::Pose3d wp = FromWirePose(_s.local_pose);
  if (_s.parent_id != 0)
    wp = this->ComputeNodeWorldPose(_ns, _s.parent_id) * wp;

  const SensorExtConfig ext = ParseSensorExtConfig(_s);

  auto configureViewForSensor = [&](FilamentCameraView &_cv) {
    const uint32_t w = std::max(1u, _s.width);
    const uint32_t h = std::max(1u, _s.height);
    const double nearC = (_s.near_clip > 0.0) ? _s.near_clip : 0.05;
    const double farC = (_s.far_clip > nearC) ? _s.far_clip : 100.0;
    this->engine_->SetCameraExtensions(
        _cv, ext.aspectRatio, ext.hasProjectionMatrix,
        ext.hasProjectionMatrix ? ext.projectionMatrix : nullptr,
        ext.hasBackgroundColor, ext.backgroundColor, ext.antiAliasing);
    if (_s.kind == proto::SensorKind::WideAngleCamera)
    {
      const double hfov = (_s.hfov > 0.01 && _s.hfov <= 2.0 * GZ_PI + 1e-3)
                              ? _s.hfov : 1.0472;
      this->engine_->ConfigureWideAngleView(
          _cv, w, h, hfov, nearC, farC, _s.visibility_mask, ext.lens);
    }
    else
    {
      const double hfov = (_s.hfov > 0.01 && _s.hfov < 3.13) ? _s.hfov : 1.0472;
      const bool needColor =
          (_s.kind == proto::SensorKind::Camera ||
           _s.kind == proto::SensorKind::RgbdCamera ||
           (_s.kind == proto::SensorKind::DepthCamera &&
            (_s.output_mask & (proto::kSensorOutRgb | proto::kSensorOutRgba)) != 0));
      const bool needDepth = (_s.kind == proto::SensorKind::DepthCamera ||
                              _s.kind == proto::SensorKind::RgbdCamera);
      const bool needFlat = (_s.kind == proto::SensorKind::ThermalCamera ||
                             _s.kind == proto::SensorKind::SegmentationCamera ||
                             _s.kind == proto::SensorKind::BoundingBoxCamera);
      this->engine_->ConfigureCameraView(
          _cv, w, h, hfov, nearC, farC, _s.is_orthographic,
          _s.visibility_mask, needColor, needDepth, needFlat);
    }
    this->engine_->SetCameraWorldPose(_cv, wp);
  };

  if (auto it = _ns.sensors.find(_s.sensor_id);
      it != _ns.sensors.end() && it->second)
  {
    auto &existing = *it->second;
    if (existing.spec.kind == _s.kind)
    {
      existing.spec = _s;
      existing.ext = ext;
      existing.lastWorldPose = wp;
      if (existing.camView)
        configureViewForSensor(*existing.camView);
      this->SyncViewportsForCamera(_ns, _clientId, _s.sensor_id, wp, &_s);
      return;
    }
    this->DestroySensor(_ns, _s.sensor_id);
  }

  auto rec = std::make_unique<SensorRecord>();
  rec->spec = _s;
  rec->ext = ext;
  rec->namespacePrefix = _ns.prefix;
  rec->lastWorldPose = wp;

  if (_s.kind != proto::SensorKind::GpuRays)
  {
    rec->camView = this->engine_->CreateCameraView(_s.is_viewport);
    if (rec->camView)
      configureViewForSensor(*rec->camView);
  }

  // If a ViewportState already exists for this camera, keep its owned viewport
  // camera synced with the sensor pose & lens parameters.
  this->SyncViewportsForCamera(_ns, _clientId, _s.sensor_id, wp, &_s);

  _ns.sensors[_s.sensor_id] = std::move(rec);
}

void RemoteFilamentServer::UpsertDynamicGeom(
    NamespaceState &_ns, const proto::DynamicGeometryUpsert &_g)
{
  if (_g.geom_id == 0 || !this->engine_)
    return;

  auto &rec = _ns.dynamicGeoms[_g.geom_id];
  rec.spec = _g;
  this->RefreshDynamicGeom(_ns, rec);
}

void RemoteFilamentServer::ApplyVisualFlags(
    NamespaceState &_ns, const proto::VisualFlagsUpdate &_f)
{
  if (_f.mask_bits == 0 || !this->engine_)
    return;

  struct TargetRef
  {
    NamespaceState *space = nullptr;
    NodeRecord *rec = nullptr;
  };
  std::vector<TargetRef> targets;
  std::unordered_set<NodeRecord *> seen;

  auto addTarget = [&](NamespaceState &_space, NodeRecord *_rec) {
    if (_rec && seen.insert(_rec).second)
      targets.push_back({&_space, _rec});
  };

  // Prefer explicit visual_id over entity_id so per-visual flag updates
  // (e.g., hiding a collision child or re-coloring one sub-visual) target
  // that exact visual instead of colliding with sibling visuals sharing an
  // entity_id.
  if (_f.visual_id != 0)
  {
    if (auto nit = _ns.nodes.find(_f.visual_id); nit != _ns.nodes.end())
    {
      addTarget(_ns, &nit->second);
    }
    else if (_ns.prefix != "world")
    {
      if (auto *world = this->FindNamespace("world"))
      {
        if (auto wit = world->nodes.find(_f.visual_id);
            wit != world->nodes.end())
        {
          addTarget(*world, &wit->second);
        }
      }
    }
  }

  if (targets.empty() && _f.entity_id != 0)
  {
    auto collectByEntity = [&](NamespaceState &_space) {
      if (auto eit = _space.entityToNodes.find(_f.entity_id);
          eit != _space.entityToNodes.end())
      {
        for (uint64_t nid : eit->second)
        {
          if (auto nit = _space.nodes.find(nid); nit != _space.nodes.end())
            addTarget(_space, &nit->second);
        }
      }
    };
    collectByEntity(_ns);
    if (targets.empty() && _ns.prefix != "world")
    {
      if (auto *world = this->FindNamespace("world"))
        collectByEntity(*world);
    }
  }

  for (auto &[sp, rec] : targets)
  {
    if (!sp || !rec || !rec->visual)
      continue;

    if (_f.mask_bits & proto::kVisualFlagVisibilityMask)
      rec->spec.visibility_flags = _f.visibility_mask;
    if (_f.mask_bits & proto::kVisualFlagVisible)
      rec->spec.visible = _f.visible;
    if (_f.mask_bits & proto::kVisualFlagWireframe)
      rec->spec.wireframe = _f.wireframe;

    bool forceMatRebuild = false;
    if ((_f.mask_bits & proto::kVisualFlagMaterial) && _f.material_id != 0)
    {
      const MaterialRecord *matRec = this->ResolveMaterial(_ns, _f.material_id);
      if (!matRec && sp != &_ns)
        matRec = this->ResolveMaterial(*sp, _f.material_id);
      if (matRec)
      {
        rec->baseMaterial = matRec->params;
        rec->hasCustomMaterial = true;
        rec->spec.material_id = _f.material_id;
        forceMatRebuild = true;

        // If a container node (no own renderables) receives a material flag
        // override, also bind that material to its non-GUI descendant visuals.
        if (rec->visual->renderableEntities.empty())
        {
          std::vector<uint64_t> stack{rec->spec.node_id};
          std::unordered_set<uint64_t> visited{rec->spec.node_id};
          while (!stack.empty())
          {
            const uint64_t pid = stack.back();
            stack.pop_back();
            for (auto &[cid, crec] : sp->nodes)
            {
              if (crec.spec.parent_id != pid || !visited.insert(cid).second)
                continue;
              if (!IsGuiOnlyVisibilityFlags(crec.spec.visibility_flags))
              {
                crec.baseMaterial = matRec->params;
                crec.hasCustomMaterial = true;
                crec.spec.material_id = _f.material_id;
                stack.push_back(cid);
              }
            }
          }
        }
      }
    }

    if (_f.mask_bits & proto::kVisualFlagDepthCheck)
      rec->spec.depth_check_enabled = _f.depth_check_enabled;
    if (_f.mask_bits & proto::kVisualFlagTransparency)
      rec->spec.transparency = std::clamp(_f.transparency_override, 0.0f, 1.0f);
    if (_f.mask_bits & proto::kVisualFlagCastShadows)
      rec->spec.cast_shadows = _f.cast_shadows;

    // Cascade effective state through the entire descendant subtree & attached
    // DynamicGeoms (including across gui/* overlays attached to world parents).
    this->RefreshSubtree(*sp, rec->spec.node_id, forceMatRebuild);
  }
}

// ===========================================================================
// Destroys
// ===========================================================================

void RemoteFilamentServer::DestroyNode(NamespaceState &_ns, uint64_t _nodeId)
{
  auto it = _ns.nodes.find(_nodeId);
  if (it == _ns.nodes.end())
    return;

  if (it->second.spec.entity_id != 0)
  {
    auto eit = _ns.entityToNodes.find(it->second.spec.entity_id);
    if (eit != _ns.entityToNodes.end())
    {
      auto &vec = eit->second;
      vec.erase(std::remove(vec.begin(), vec.end(), _nodeId), vec.end());
      if (vec.empty())
        _ns.entityToNodes.erase(eit);
    }
  }

  if (this->engine_ && it->second.visual)
    this->engine_->DestroyVisual(it->second.visual);
  _ns.nodes.erase(it);
}

void RemoteFilamentServer::DestroyLight(NamespaceState &_ns, uint64_t _lightId)
{
  auto it = _ns.lights.find(_lightId);
  if (it == _ns.lights.end())
    return;
  if (this->engine_ && it->second.handle)
    this->engine_->DestroyLight(it->second.handle);
  _ns.lights.erase(it);
}

void RemoteFilamentServer::DestroySensor(
    NamespaceState &_ns, uint64_t _sensorId)
{
  auto it = _ns.sensors.find(_sensorId);
  if (it == _ns.sensors.end())
    return;
  if (auto &s = it->second)
  {
    s->bufferWriter.Close(true);
    for (auto &[key, vp] : this->viewports_)
    {
      if (vp && vp->camView && vp->camView == s->camView.get())
      {
        vp->camView = nullptr;
        vp->active = false;
      }
    }
    if (this->engine_ && s->camView)
      this->engine_->DestroyCameraView(s->camView);
  }
  _ns.sensors.erase(it);
}

void RemoteFilamentServer::DestroyMaterial(
    NamespaceState &_ns, uint64_t _matId)
{
  _ns.materials.erase(_matId);
}

void RemoteFilamentServer::DestroyDynamicGeom(
    NamespaceState &_ns, uint64_t _geomId)
{
  auto it = _ns.dynamicGeoms.find(_geomId);
  if (it == _ns.dynamicGeoms.end())
    return;
  if (this->engine_ && it->second.handle)
    this->engine_->DestroyDynamicGeom(it->second.handle);
  _ns.dynamicGeoms.erase(it);
}

// ===========================================================================
// Viewport SHM Ring Producer
// ===========================================================================

bool RemoteFilamentServer::EnsureDefaultViewport()
{
  proto::ViewportConfig cfg;
  cfg.client_id = 0;
  cfg.camera_id = 0;
  cfg.width = this->opts_.width;
  cfg.height = this->opts_.height;
  cfg.pixel_format = static_cast<uint32_t>(proto::ShmPixelFormat::RGBA8_SRGB);
  cfg.requested_transport = proto::kTransportShm;
  cfg.camera_pose = ToWirePose(this->opts_.cameraPose);
  cfg.hfov = this->opts_.cameraHfov;
  cfg.near_clip = 0.05;
  cfg.far_clip = 1000.0;
  cfg.active = true;

  const ViewportKey key{0, 0};
  auto vp = std::make_unique<ViewportState>();
  vp->clientId = 0;
  vp->cameraId = 0;
  vp->namespacePrefix = "world";
  vp->lastFrameTime = Clock::now();

  std::string err;
  if (!this->ConfigureOrResizeViewport(*vp, cfg, err))
  {
    std::cerr << "[gz_remote_filament_server] Default viewport error: " << err
              << std::endl;
    return false;
  }
  this->viewports_[key] = std::move(vp);
  return true;
}

bool RemoteFilamentServer::ConfigureOrResizeViewport(
    ViewportState &_vp,
    const proto::ViewportConfig &_cfg,
    std::string &_errOut)
{
  if (!this->engine_)
  {
    _errOut = "Filament engine not initialized";
    return false;
  }

  const uint32_t w = std::clamp(_cfg.width, 16u, 4096u);
  const uint32_t h = std::clamp(_cfg.height, 16u, 4096u);
  auto pixFmt = static_cast<proto::ShmPixelFormat>(_cfg.pixel_format);
  if (pixFmt != proto::ShmPixelFormat::RGBA8_SRGB &&
      pixFmt != proto::ShmPixelFormat::BGRA8_SRGB)
  {
    pixFmt = proto::ShmPixelFormat::RGBA8_SRGB;
  }

  if (!_vp.ownedCamView)
  {
    _vp.ownedCamView = this->engine_->CreateCameraView(true);
    if (!_vp.ownedCamView)
    {
      _errOut = "Failed to create Filament viewport camera view";
      return false;
    }
  }
  _vp.camView = _vp.ownedCamView.get();

  const double hfov =
      (_cfg.hfov > 0.01 && _cfg.hfov < 3.13) ? _cfg.hfov : 1.0471975511965976;
  const double nearC = (_cfg.near_clip > 0.0) ? _cfg.near_clip : 0.05;
  const double farC = (_cfg.far_clip > nearC) ? _cfg.far_clip : 1000.0;

  this->engine_->ConfigureCameraView(
      *_vp.camView, w, h, hfov, nearC, farC, _cfg.is_orthographic,
      _cfg.visibility_mask, true, false, false);
  _vp.worldPose = FromWirePose(_cfg.camera_pose);
  this->engine_->SetCameraWorldPose(*_vp.camView, _vp.worldPose);

  const bool needNewRing = !_vp.shmWriter.IsOpen() ||
                           _vp.shmWriter.Width() != w ||
                           _vp.shmWriter.Height() != h ||
                           _vp.shmWriter.PixelFormat() != pixFmt;
  if (needNewRing)
  {
    _vp.generation += 1;
    const std::string shmSessionKey =
        (_vp.clientId > 0)
            ? (this->opts_.session + "_c" + std::to_string(_vp.clientId))
            : this->opts_.session;
    const std::string shmName = proto::MakeShmViewportName(
        shmSessionKey, _vp.cameraId, _vp.generation);
    if (!_vp.shmWriter.Create(shmName, w, h, pixFmt, _vp.generation))
    {
      _errOut = "Failed to create SHM viewport ring: " + shmName;
      return false;
    }
    if (this->opts_.verbose)
    {
      std::cerr << "[gz_remote_filament_server] SHM viewport ring created: '"
                << _vp.shmWriter.ShmName() << "' " << w << "x" << h
                << " stride=" << _vp.shmWriter.StrideBytes()
                << " gen=" << _vp.generation << std::endl;
    }
  }

  if (!_vp.notifyPub)
  {
    _vp.notifyPub = this->transport_.DeclarePublisher(
        proto::topics::ViewportNotifyPub(this->opts_.session, _vp.cameraId),
        false);
  }

  _vp.config = _cfg;
  _vp.config.width = w;
  _vp.config.height = h;
  _vp.active = _cfg.active;
  return true;
}

void RemoteFilamentServer::RenderDueViewports()
{
  for (auto &[key, vp] : this->viewports_)
  {
    if (!vp || !vp->active || !vp->camView || !vp->shmWriter.IsOpen())
      continue;

    {
      std::lock_guard<std::mutex> lk(this->queueMtx_);
      if (!this->sensorBatchQueue_.empty())
        break;
    }

    float renderMs = 0.0f;
    if (this->RenderViewport(*vp, renderMs))
    {
      this->totalViewportFrames_ += 1;
      bool hasSceneNodes = false;
      for (const auto &[nsName, ns] : this->namespaces_)
      {
        if (!ns.nodes.empty() || !ns.dynamicGeoms.empty())
        {
          hasSceneNodes = true;
          break;
        }
      }
      if (hasSceneNodes)
        this->sceneViewportFrames_ += 1;
      if (!this->opts_.screenshotPath.empty() && !this->screenshotSaved_ &&
          this->opts_.screenshotAfterFrames > 0 &&
          this->sceneViewportFrames_ >= this->opts_.screenshotAfterFrames)
      {
        if (this->SaveViewportPng(*vp, this->opts_.screenshotPath))
        {
          std::cerr << "[gz_remote_filament_server] Saved screenshot: "
                    << this->opts_.screenshotPath << " (scene frame "
                    << this->sceneViewportFrames_ << ", total "
                    << this->totalViewportFrames_ << ")" << std::endl;
        }
        this->screenshotSaved_ = true;
      }
    }
  }
}

bool RemoteFilamentServer::RenderViewport(
    ViewportState &_vp, float &_outRenderMs)
{
  if (!this->engine_ || !_vp.camView || !_vp.camView->colorTarget.target ||
      !_vp.shmWriter.IsOpen())
  {
    return false;
  }

  const auto t0 = Clock::now();
  const uint32_t w = _vp.shmWriter.Width();
  const uint32_t h = _vp.shmWriter.Height();
  const uint32_t stride = _vp.shmWriter.StrideBytes();
  const uint32_t packedRowBytes = w * 4u;
  const auto fmt = _vp.shmWriter.PixelFormat();

  uint32_t slot = 0;
  uint8_t *dst = _vp.shmWriter.BeginWrite(slot);
  if (!dst)
    return false;

  if (!this->engine_->BeginFrame())
    return false;
  this->engine_->RenderColorView(*_vp.camView);

  auto *renderer = this->engine_->Renderer();
  const bool directIntoShm =
      (stride == packedRowBytes && fmt == proto::ShmPixelFormat::RGBA8_SRGB);

  if (directIntoShm)
  {
    renderer->readPixels(
        _vp.camView->colorTarget.target, 0, 0, w, h,
        filament::backend::PixelBufferDescriptor(
            dst, static_cast<size_t>(packedRowBytes) * h,
            filament::backend::PixelDataFormat::RGBA,
            filament::backend::PixelDataType::UBYTE));
    this->engine_->EndFrame();
    this->engine_->FlushAndWait();
  }
  else
  {
    const size_t rawBytes = static_cast<size_t>(packedRowBytes) * h;
    _vp.readbackBuf.resize(rawBytes);
    renderer->readPixels(
        _vp.camView->colorTarget.target, 0, 0, w, h,
        filament::backend::PixelBufferDescriptor(
            _vp.readbackBuf.data(), rawBytes,
            filament::backend::PixelDataFormat::RGBA,
            filament::backend::PixelDataType::UBYTE));
    this->engine_->EndFrame();
    this->engine_->FlushAndWait();

    for (uint32_t y = 0; y < h; ++y)
    {
      const uint8_t *srcRow =
          _vp.readbackBuf.data() + static_cast<size_t>(y) * packedRowBytes;
      uint8_t *dstRow = dst + static_cast<size_t>(y) * stride;
      if (fmt == proto::ShmPixelFormat::BGRA8_SRGB)
      {
        for (uint32_t x = 0; x < w; ++x)
        {
          dstRow[x * 4 + 0] = srcRow[x * 4 + 2];
          dstRow[x * 4 + 1] = srcRow[x * 4 + 1];
          dstRow[x * 4 + 2] = srcRow[x * 4 + 0];
          dstRow[x * 4 + 3] = srcRow[x * 4 + 3];
        }
      }
      else
      {
        std::memcpy(dstRow, srcRow, packedRowBytes);
      }
    }
  }

  const auto t1 = Clock::now();
  const float rawRenderMs =
      std::chrono::duration<float, std::milli>(t1 - t0).count();
  if (_vp.emaRenderMs <= 0.001)
    _vp.emaRenderMs = rawRenderMs;
  else
    _vp.emaRenderMs = _vp.emaRenderMs * 0.85 + rawRenderMs * 0.15;
  _outRenderMs = static_cast<float>(_vp.emaRenderMs);

  // Smooth FPS excluding idle gaps (and never counting inter-frame sleep as
  // render_ms)
  if (_vp.hasLastFrameTime)
  {
    const double dtMs =
        std::chrono::duration<double, std::milli>(t1 - _vp.lastFrameTime).count();
    if (dtMs > 0.1 && dtMs < 500.0)
      _vp.emaFrameMs = _vp.emaFrameMs * 0.9 + dtMs * 0.1;
  }
  _vp.lastFrameTime = t1;
  _vp.hasLastFrameTime = true;
  const float fps = (_vp.emaFrameMs > 0.05)
                        ? static_cast<float>(1000.0 / _vp.emaFrameMs)
                        : 0.0f;

  _vp.frameId += 1;
  _vp.shmWriter.EndWrite(slot, _vp.frameId, _outRenderMs, fps);

  if (_vp.notifyPub)
  {
    proto::ViewportFrameNotify notify;
    notify.camera_id = _vp.cameraId;
    notify.generation = _vp.generation;
    notify.latest_slot = slot;
    notify.frame_id = _vp.frameId;
    notify.width = w;
    notify.height = h;
    notify.pixel_format = static_cast<uint32_t>(fmt);
    notify.render_ms = _outRenderMs;
    notify.fps = fps;
    notify.shm_name = _vp.shmWriter.ShmName();
    _vp.notifyPub->Publish(proto::Encode(notify), false);
  }

  return true;
}

bool RemoteFilamentServer::SaveViewportPng(
    const ViewportState &_vp, const std::string &_path)
{
  if (!_vp.shmWriter.IsOpen())
    return false;

  proto::ShmViewportReader reader;
  if (!reader.Open(_vp.shmWriter.ShmName()))
    return false;

  auto frame = reader.AcquireScoped(0);
  if (!frame)
    return false;

  const auto &v = frame.View();
  std::vector<uint8_t> rgba(static_cast<size_t>(v.width) * v.height * 4u);
  for (uint32_t y = 0; y < v.height; ++y)
  {
    const uint8_t *srcRow = v.data + static_cast<size_t>(y) * v.stride_bytes;
    uint8_t *dstRow = rgba.data() + static_cast<size_t>(y) * v.width * 4u;
    if (v.pixel_format == proto::ShmPixelFormat::BGRA8_SRGB)
    {
      for (uint32_t x = 0; x < v.width; ++x)
      {
        dstRow[x * 4 + 0] = srcRow[x * 4 + 2];
        dstRow[x * 4 + 1] = srcRow[x * 4 + 1];
        dstRow[x * 4 + 2] = srcRow[x * 4 + 0];
        dstRow[x * 4 + 3] = srcRow[x * 4 + 3];
      }
    }
    else
    {
      std::memcpy(dstRow, srcRow, static_cast<size_t>(v.width) * 4u);
    }
  }

  gz::common::Image img;
  img.SetFromData(rgba.data(), v.width, v.height, gz::common::Image::RGBA_INT8);
  img.SavePNG(_path);
  return fs::exists(_path);
}

// ===========================================================================
// Hierarchy, BVH & Asset Resolution Helpers
// ===========================================================================

RemoteFilamentServer::NamespaceState &
RemoteFilamentServer::GetOrCreateNamespace(const std::string &_prefix)
{
  auto &ns = this->namespaces_[_prefix];
  if (ns.prefix.empty())
    ns.prefix = _prefix;
  return ns;
}

RemoteFilamentServer::NamespaceState *RemoteFilamentServer::FindNamespace(
    const std::string &_prefix)
{
  auto it = this->namespaces_.find(_prefix);
  return (it == this->namespaces_.end()) ? nullptr : &it->second;
}

const RemoteFilamentServer::NamespaceState *RemoteFilamentServer::FindNamespace(
    const std::string &_prefix) const
{
  auto it = this->namespaces_.find(_prefix);
  return (it == this->namespaces_.end()) ? nullptr : &it->second;
}

const RemoteFilamentServer::NodeRecord *RemoteFilamentServer::FindNodeInScope(
    const NamespaceState &_ns, uint64_t _nodeId) const
{
  if (_nodeId == 0)
    return nullptr;
  if (auto it = _ns.nodes.find(_nodeId); it != _ns.nodes.end())
    return &it->second;
  if (_ns.prefix != "world")
  {
    if (const auto *world = this->FindNamespace("world"))
    {
      if (auto wit = world->nodes.find(_nodeId); wit != world->nodes.end())
        return &wit->second;
    }
  }
  return nullptr;
}

::utils::Entity RemoteFilamentServer::ResolveParentEntity(
    const NamespaceState &_ns, uint64_t _parentId) const
{
  if (_parentId == 0)
    return ::utils::Entity();
  if (const auto *p = this->FindNodeInScope(_ns, _parentId); p && p->visual)
    return p->visual->rootEntity;
  return ::utils::Entity();
}

const RemoteFilamentServer::MaterialRecord *
RemoteFilamentServer::ResolveMaterial(
    const NamespaceState &_ns, uint64_t _matId) const
{
  if (_matId == 0)
    return nullptr;
  if (auto it = _ns.materials.find(_matId); it != _ns.materials.end())
    return &it->second;
  if (_ns.prefix != "world")
  {
    if (const auto *world = this->FindNamespace("world"))
    {
      if (auto wit = world->materials.find(_matId); wit != world->materials.end())
        return &wit->second;
    }
  }
  return nullptr;
}

gz::math::Matrix4d RemoteFilamentServer::ComputeNodeWorldMatrix(
    const NamespaceState &_ns,
    uint64_t _nodeId,
    bool _includeLeafGeomScale) const
{
  std::vector<const NodeRecord *> chain;
  uint64_t cur = _nodeId;
  for (int depth = 0; depth < 64 && cur != 0; ++depth)
  {
    const NodeRecord *rec = this->FindNodeInScope(_ns, cur);
    if (!rec)
      break;
    chain.push_back(rec);
    cur = rec->spec.parent_id;
  }

  gz::math::Matrix4d mat = gz::math::Matrix4d::Identity;
  for (size_t i = chain.size(); i-- > 0;)
  {
    const NodeRecord *rec = chain[i];
    gz::math::Vector3d effScale(
        rec->spec.local_scale.x,
        rec->spec.local_scale.y,
        rec->spec.local_scale.z);
    if (_includeLeafGeomScale && i == 0u)
    {
      effScale.X() *= rec->geomScale.X();
      effScale.Y() *= rec->geomScale.Y();
      effScale.Z() *= rec->geomScale.Z();
    }
    mat = mat * MakeTrsMatrix(FromWirePose(rec->spec.local_pose), effScale);
  }
  return mat;
}

RemoteFilamentServer::EffectiveNodeState
RemoteFilamentServer::ComputeEffectiveNodeState(
    const NamespaceState &_ns, const NodeRecord &_rec) const
{
  std::vector<const NodeRecord *> chain;
  chain.push_back(&_rec);
  uint64_t cur = _rec.spec.parent_id;
  for (int depth = 0; depth < 64 && cur != 0; ++depth)
  {
    const NodeRecord *parent = this->FindNodeInScope(_ns, cur);
    if (!parent || parent == &_rec)
      break;
    chain.push_back(parent);
    cur = parent->spec.parent_id;
  }

  EffectiveNodeState eff;
  // Determine first whether the leaf (or any ancestor) is GUI-only.
  bool leafGuiOnly = false;
  for (size_t i = chain.size(); i-- > 0;)
  {
    const uint32_t vf = chain[i]->spec.visibility_flags;
    if (vf == 0u)
    {
      eff.visFlags = 0u;
    }
    else if (IsGuiOnlyVisibilityFlags(eff.visFlags))
    {
      // Once an ancestor is GUI-only, keep the entire subtree GUI-only
      // (narrowing 0x3 -> 0x1 if a child is strictly non-selectable GUI).
      if (IsGuiOnlyVisibilityFlags(vf))
        eff.visFlags = ((eff.visFlags & vf) != 0u) ? (eff.visFlags & vf) : vf;
    }
    else if (IsGuiOnlyVisibilityFlags(vf))
    {
      eff.visFlags = vf;
    }
    else
    {
      const uint32_t next = eff.visFlags & vf;
      eff.visFlags = (next != 0u) ? next : vf;
    }
  }
  leafGuiOnly = IsGuiOnlyVisibilityFlags(eff.visFlags);
  eff.isGuiOnly = leafGuiOnly;

  // Walk root -> leaf for visible / wireframe / transparency / depthCheck / shadows.
  // World-ancestor wireframe/transparency does NOT bleed into GUI-only debug
  // overlays (COM, inertia, joints, axes) attached to that link, whereas a
  // GUI-only parent (e.g. COMVisual) DOES cascade to its GUI-only children!
  bool ancestorGuiOnly = false;
  for (size_t i = chain.size(); i-- > 0;)
  {
    const NodeRecord *node = chain[i];
    const bool isLeaf = (i == 0u);
    if (IsGuiOnlyVisibilityFlags(node->spec.visibility_flags))
      ancestorGuiOnly = true;

    eff.visible = eff.visible && node->spec.visible;

    // Inherit per-node sensor metadata down the hierarchy (leaf overrides parent).
    if (node->spec.label != 0u)
      eff.label = node->spec.label;
    if (node->topLevelNodeId != 0u)
      eff.topLevelNodeId = node->topLevelNodeId;
    if (node->spec.has_temperature)
    {
      eff.hasTemperature = true;
      eff.temperature = node->spec.temperature;
    }
    if (!node->temperatureMapPath.empty())
      eff.temperatureMapPath = node->temperatureMapPath;
    if (node->hasTempMin)
    {
      eff.hasTempMin = true;
      eff.tempMin = node->tempMin;
    }
    if (node->hasTempMax)
    {
      eff.hasTempMax = true;
      eff.tempMax = node->tempMax;
    }
    if (node->hasLaserRetro)
    {
      eff.hasLaserRetro = true;
      eff.laserRetro = node->laserRetro;
    }

    const bool bleedProtected = (!isLeaf && leafGuiOnly && !ancestorGuiOnly);
    if (!bleedProtected)
    {
      eff.wireframe = eff.wireframe || node->spec.wireframe;
      eff.transparency = std::max(
          eff.transparency, std::clamp(node->spec.transparency, 0.0f, 1.0f));
      eff.depthCheck = eff.depthCheck && node->spec.depth_check_enabled;
      eff.castShadows = eff.castShadows && node->spec.cast_shadows;
    }
  }

  // Combine with the leaf node's own material properties (depth check,
  // transparency, castShadows, renderOrder).
  const MaterialRecord *matRec =
      (_rec.spec.material_id != 0)
          ? this->ResolveMaterial(_ns, _rec.spec.material_id)
          : nullptr;
  const MaterialParamsCache *effMat =
      matRec ? &matRec->params
             : (_rec.hasCustomMaterial ? &_rec.baseMaterial : nullptr);
  if (effMat)
  {
    eff.depthCheck = eff.depthCheck && effMat->depthCheckEnabled;
    eff.castShadows = eff.castShadows && effMat->castShadows;
    eff.transparency =
        std::max(eff.transparency, std::clamp(effMat->transparency, 0.0f, 1.0f));
    eff.renderOrder = effMat->renderOrder;
  }
  if (eff.isGuiOnly)
    eff.castShadows = false;
  return eff;
}

void RemoteFilamentServer::RefreshNodeVisual(
    NamespaceState &_ns, NodeRecord &_rec, bool _forceRebuildMat)
{
  if (!this->engine_ || !_rec.visual)
    return;

  const EffectiveNodeState eff = this->ComputeEffectiveNodeState(_ns, _rec);
  const bool matChanged =
      _forceRebuildMat ||
      (eff.depthCheck != _rec.appliedDepthCheck) ||
      (std::abs(eff.transparency - _rec.appliedTransparency) > 1e-4f);

  if (matChanged && !_rec.visual->primSlots.empty())
  {
    const MaterialRecord *matRec =
        (_rec.spec.material_id != 0)
            ? this->ResolveMaterial(_ns, _rec.spec.material_id)
            : nullptr;
    const MaterialParamsCache *explicitMat =
        matRec ? &matRec->params
               : (_rec.hasCustomMaterial ? &_rec.baseMaterial : nullptr);
    this->engine_->SetVisualTransparencyAndDepth(
        *_rec.visual, eff.transparency, eff.depthCheck, explicitMat);
  }
  _rec.appliedDepthCheck = eff.depthCheck;
  _rec.appliedTransparency = eff.transparency;

  // Keep effective inherited sensor metadata synced on the Filament visual handle.
  _rec.visual->label = eff.label;
  _rec.visual->topLevelNodeId = eff.topLevelNodeId;
  _rec.visual->hasTemperature = eff.hasTemperature;
  _rec.visual->temperature = eff.temperature;
  _rec.visual->temperatureMapPath = eff.temperatureMapPath;
  _rec.visual->hasTempMin = eff.hasTempMin;
  _rec.visual->tempMin = eff.tempMin;
  _rec.visual->hasTempMax = eff.hasTempMax;
  _rec.visual->tempMax = eff.tempMax;
  _rec.visual->hasLaserRetro = eff.hasLaserRetro;
  _rec.visual->laserRetro = eff.laserRetro;
  if (const MaterialRecord *mr =
          (_rec.spec.material_id != 0)
              ? this->ResolveMaterial(_ns, _rec.spec.material_id)
              : nullptr)
  {
    _rec.visual->albedoGray = std::clamp(
        0.299f * mr->params.baseColor[0] +
            0.587f * mr->params.baseColor[1] +
            0.114f * mr->params.baseColor[2],
        0.0f, 1.0f);
  }
  else if (_rec.hasCustomMaterial)
  {
    _rec.visual->albedoGray = std::clamp(
        0.299f * _rec.baseMaterial.baseColor[0] +
            0.587f * _rec.baseMaterial.baseColor[1] +
            0.114f * _rec.baseMaterial.baseColor[2],
        0.0f, 1.0f);
  }

  this->engine_->ApplyVisualVisualState(
      *_rec.visual, eff.visible, eff.visFlags, eff.wireframe, eff.castShadows,
      eff.depthCheck, eff.transparency, eff.renderOrder);
}

void RemoteFilamentServer::RefreshDynamicGeom(
    NamespaceState &_ns, DynamicGeomRecord &_dgRec)
{
  if (!this->engine_ || _dgRec.spec.geom_id == 0)
    return;

  const auto &g = _dgRec.spec;
  const auto parentEnt = this->ResolveParentEntity(_ns, g.parent_visual_id);
  const MaterialRecord *matRec =
      (g.material_id != 0) ? this->ResolveMaterial(_ns, g.material_id)
                           : nullptr;
  bool depthCheck = true;
  bool visible = true;
  uint32_t visFlags = 0xFFFFFFFFu;
  if (g.parent_visual_id != 0)
  {
    if (const auto *pNode = this->FindNodeInScope(_ns, g.parent_visual_id))
    {
      const EffectiveNodeState peff =
          this->ComputeEffectiveNodeState(_ns, *pNode);
      depthCheck = peff.depthCheck;
      visible = peff.visible;
      visFlags = peff.visFlags;
      if (!matRec && pNode->spec.material_id != 0)
        matRec = this->ResolveMaterial(_ns, pNode->spec.material_id);
    }
  }

  _dgRec.handle = this->engine_->CreateOrUpdateDynamicGeom(
      std::move(_dgRec.handle), parentEnt, g,
      matRec ? &matRec->params : nullptr, depthCheck, visible, visFlags);
}

void RemoteFilamentServer::RefreshSubtree(
    NamespaceState &_ns, uint64_t _rootNodeId, bool _forceRebuildMat)
{
  if (!this->engine_ || _rootNodeId == 0)
    return;

  auto refreshInSpace = [&](NamespaceState &_space,
                            const std::vector<uint64_t> &_seeds,
                            bool _includeSelf) {
    std::vector<uint64_t> stack;
    std::unordered_set<uint64_t> visited;
    for (uint64_t s : _seeds)
    {
      if (visited.insert(s).second)
        stack.push_back(s);
    }

    while (!stack.empty())
    {
      const uint64_t nid = stack.back();
      stack.pop_back();

      if (_includeSelf || nid != _rootNodeId)
      {
        if (auto nit = _space.nodes.find(nid); nit != _space.nodes.end())
          this->RefreshNodeVisual(_space, nit->second, _forceRebuildMat);
      }

      for (auto &[gid, dgRec] : _space.dynamicGeoms)
      {
        if (dgRec.spec.parent_visual_id == nid)
          this->RefreshDynamicGeom(_space, dgRec);
      }

      for (auto &[cid, crec] : _space.nodes)
      {
        if (crec.spec.parent_id == nid && visited.insert(cid).second)
          stack.push_back(cid);
      }
    }
  };

  refreshInSpace(_ns, {_rootNodeId}, true);

  if (_ns.prefix == "world")
  {
    // Collect all world node IDs in this subtree so gui/* overlays parented
    // to any link/visual inside it also refresh cleanly.
    std::vector<uint64_t> worldIds{_rootNodeId};
    std::unordered_set<uint64_t> wSeen{_rootNodeId};
    for (size_t idx = 0; idx < worldIds.size(); ++idx)
    {
      const uint64_t pid = worldIds[idx];
      for (const auto &[cid, crec] : _ns.nodes)
      {
        if (crec.spec.parent_id == pid && wSeen.insert(cid).second)
          worldIds.push_back(cid);
      }
    }
    for (auto &[name, space] : this->namespaces_)
    {
      if (name != "world")
        refreshInSpace(space, worldIds, false);
    }
  }
}

void RemoteFilamentServer::ReattachChildrenOf(
    NamespaceState &_ns, uint64_t _parentId)
{
  if (!this->engine_ || _parentId == 0)
    return;

  auto reattachInSpace = [&](NamespaceState &_space) {
    const auto parentEnt = this->ResolveParentEntity(_space, _parentId);
    if (parentEnt.isNull())
      return;

    for (auto &[cid, crec] : _space.nodes)
    {
      if (crec.spec.parent_id == _parentId && crec.visual)
      {
        const gz::math::Vector3d localScale(
            crec.spec.local_scale.x, crec.spec.local_scale.y,
            crec.spec.local_scale.z);
        this->engine_->SetVisualTransform(
            *crec.visual, parentEnt, FromWirePose(crec.spec.local_pose),
            localScale);
        this->RefreshSubtree(_space, cid, false);
      }
    }

    for (auto &[lid, lrec] : _space.lights)
    {
      if (lrec.spec.parent_id == _parentId && lrec.handle)
      {
        this->engine_->SetLightPose(
            *lrec.handle, parentEnt, FromWirePose(lrec.spec.local_pose));
      }
    }

    for (auto &[gid, dgRec] : _space.dynamicGeoms)
    {
      if (dgRec.spec.parent_visual_id == _parentId)
      {
        if (dgRec.handle)
          this->engine_->SetDynamicGeomParent(*dgRec.handle, parentEnt);
        this->RefreshDynamicGeom(_space, dgRec);
      }
    }

    for (auto &[sid, srec] : _space.sensors)
    {
      if (srec && srec->spec.parent_id == _parentId)
      {
        const gz::math::Pose3d swp =
            this->ComputeNodeWorldPose(_space, _parentId) *
            FromWirePose(srec->spec.local_pose);
        srec->lastWorldPose = swp;
        if (srec->camView)
          this->engine_->SetCameraWorldPose(*srec->camView, swp);
        this->SyncViewportsForCamera(_space, 0, sid, swp);
      }
    }
  };

  reattachInSpace(_ns);
  if (_ns.prefix == "world")
  {
    for (auto &[name, space] : this->namespaces_)
    {
      if (name != "world")
        reattachInSpace(space);
    }
  }
}

gz::math::Pose3d RemoteFilamentServer::ComputeNodeWorldPose(
    const NamespaceState &_ns, uint64_t _nodeId) const
{
  std::vector<const NodeRecord *> chain;
  uint64_t cur = _nodeId;
  for (int depth = 0; depth < 64 && cur != 0; ++depth)
  {
    const NodeRecord *rec = this->FindNodeInScope(_ns, cur);
    if (!rec)
      break;
    chain.push_back(rec);
    cur = rec->spec.parent_id;
  }

  gz::math::Pose3d pose = gz::math::Pose3d::Zero;
  for (auto it = chain.rbegin(); it != chain.rend(); ++it)
    pose = pose * FromWirePose((*it)->spec.local_pose);
  return pose;
}

uint64_t RemoteFilamentServer::ResolveEffectiveEntityId(
    const NamespaceState &_ns, uint64_t _nodeId) const
{
  uint64_t cur = _nodeId;
  for (int depth = 0; depth < 64 && cur != 0; ++depth)
  {
    const NodeRecord *rec = this->FindNodeInScope(_ns, cur);
    if (!rec)
      break;
    if (rec->spec.entity_id != 0)
      return rec->spec.entity_id;
    cur = rec->spec.parent_id;
  }
  return 0;
}

void RemoteFilamentServer::CollectAllActiveVisuals(
    std::vector<FilamentVisualHandle *> &_out)
{
  _out.clear();
  for (auto &[nsName, ns] : this->namespaces_)
  {
    for (auto &[nid, rec] : ns.nodes)
    {
      if (!rec.visual || !rec.visual->inScene || rec.visual->primSlots.empty())
        continue;
      if (IsGuiOnlyVisibilityFlags(rec.visual->visibilityFlags))
        continue;
      _out.push_back(rec.visual.get());
    }
  }
}

void RemoteFilamentServer::CollectAllActiveVisualRefs(
    std::vector<ActiveVisualRef> &_out)
{
  _out.clear();
  for (auto &[nsName, ns] : this->namespaces_)
  {
    for (auto &[nid, rec] : ns.nodes)
    {
      if (!rec.visual || !rec.visual->inScene || rec.visual->primSlots.empty())
        continue;
      if (IsGuiOnlyVisibilityFlags(rec.visual->visibilityFlags))
        continue;
      _out.push_back({&ns, nid, &rec, rec.visual.get()});
    }
  }
}

uint16_t RemoteFilamentServer::GetOrAllocPanopticInstanceId(uint64_t _groupKey)
{
  if (auto it = this->panopticGroupToInstId_.find(_groupKey);
      it != this->panopticGroupToInstId_.end())
  {
    return it->second;
  }
  uint16_t id = this->nextPanopticInstId_++;
  if (id == 0u)
    id = this->nextPanopticInstId_++;
  this->panopticGroupToInstId_[_groupKey] = id;
  return id;
}

void RemoteFilamentServer::EnsureTlasBuilt()
{
  if (!this->tlasDirty_ || !this->engine_)
    return;

  std::vector<TlasInstance> instances;

  for (auto &[nsName, ns] : this->namespaces_)
  {
    for (auto &[nid, rec] : ns.nodes)
    {
      if (!rec.visual)
        continue;
      const EffectiveNodeState eff = this->ComputeEffectiveNodeState(ns, rec);
      if (!eff.visible)
        continue;
      // Exclude non-selectable GUI-only overlays (COM, inertia, joints,
      // collisions, frames, wireboxes) completely from BVH TLAS; keep
      // selectable GUI overlays (0x3u = GUI | SELECTABLE, e.g. light icons)
      // flagged isGuiOnly=true so Lidar always ignores them while GUI RayPick
      // can still pick them.
      if (eff.isGuiOnly && (eff.visFlags & 0x2u) == 0u)
        continue;
      if (rec.visual->gltfBlasPending)
        this->engine_->EnsureVisualBlas(*rec.visual);
      if (rec.visual->blasList.empty())
        continue;

      const gz::math::Matrix4d wm = this->ComputeNodeWorldMatrix(ns, nid, true);
      const gz::math::Matrix4d invWm = wm.Inverse();
      const BvhMat4 bvhWm = BvhMat4::FromGz(wm);
      const BvhMat4 bvhInv = BvhMat4::FromGz(invWm);
      const uint64_t effEntId = this->ResolveEffectiveEntityId(ns, nid);

      for (const auto &blas : rec.visual->blasList)
      {
        if (!blas || blas->Empty())
          continue;
        TlasInstance inst;
        inst.nodeId = nid;
        inst.entityId = effEntId;
        inst.visibilityFlags = eff.visFlags;
        inst.isGuiOnly = eff.isGuiOnly;
        inst.label = eff.label;
        inst.temperature = eff.temperature;
        inst.reflectance = eff.laserRetro;
        inst.hasVelocity = rec.hasVelocity;
        inst.linVel = {static_cast<float>(rec.linearVel.X()),
                       static_cast<float>(rec.linearVel.Y()),
                       static_cast<float>(rec.linearVel.Z())};
        inst.angVel = {static_cast<float>(rec.angularVel.X()),
                       static_cast<float>(rec.angularVel.Y()),
                       static_cast<float>(rec.angularVel.Z())};
        inst.worldFromLocal = bvhWm;
        inst.localFromWorld = bvhInv;
        inst.blas = blas;
        inst.name = rec.spec.name;

        const BvhAabb &lb = blas->LocalAabb();
        const float xs[2] = {lb.bmin.x, lb.bmax.x};
        const float ys[2] = {lb.bmin.y, lb.bmax.y};
        const float zs[2] = {lb.bmin.z, lb.bmax.z};
        for (int ix = 0; ix < 2; ++ix)
          for (int iy = 0; iy < 2; ++iy)
            for (int iz = 0; iz < 2; ++iz)
              inst.worldAabb.Expand(
                  bvhWm.TransformPoint({xs[ix], ys[iy], zs[iz]}));

        instances.push_back(std::move(inst));
      }
    }

    // Include pickable triangle dynamic geometries (excluding non-selectable
    // GUI overlays, and flagging GUI-only selectable overlays so Lidar skips them).
    for (auto &[gid, dgRec] : ns.dynamicGeoms)
    {
      if (!dgRec.handle || !dgRec.handle->visible || !dgRec.handle->triBlas ||
          dgRec.handle->triBlas->Empty())
      {
        continue;
      }
      const bool dgGuiOnly =
          IsGuiOnlyVisibilityFlags(dgRec.handle->visibilityFlags);
      if (dgGuiOnly && (dgRec.handle->visibilityFlags & 0x2u) == 0u)
        continue;
      const gz::math::Matrix4d wm =
          (dgRec.spec.parent_visual_id != 0)
              ? this->ComputeNodeWorldMatrix(ns, dgRec.spec.parent_visual_id, false)
              : gz::math::Matrix4d::Identity;
      const BvhMat4 bvhWm = BvhMat4::FromGz(wm);
      const BvhMat4 bvhInv = BvhMat4::FromGz(wm.Inverse());

      TlasInstance inst;
      inst.nodeId = dgRec.spec.parent_visual_id != 0
                        ? dgRec.spec.parent_visual_id : gid;
      inst.entityId = (dgRec.spec.parent_visual_id != 0)
                          ? this->ResolveEffectiveEntityId(
                                ns, dgRec.spec.parent_visual_id)
                          : 0u;
      inst.visibilityFlags = dgRec.handle->visibilityFlags;
      inst.isGuiOnly = dgGuiOnly;
      inst.worldFromLocal = bvhWm;
      inst.localFromWorld = bvhInv;
      inst.blas = dgRec.handle->triBlas;
      inst.name = "dynamic_geom_" + std::to_string(gid);

      const BvhAabb &lb = inst.blas->LocalAabb();
      const float xs[2] = {lb.bmin.x, lb.bmax.x};
      const float ys[2] = {lb.bmin.y, lb.bmax.y};
      const float zs[2] = {lb.bmin.z, lb.bmax.z};
      for (int ix = 0; ix < 2; ++ix)
        for (int iy = 0; iy < 2; ++iy)
          for (int iz = 0; iz < 2; ++iz)
            inst.worldAabb.Expand(
                bvhWm.TransformPoint({xs[ix], ys[iy], zs[iz]}));

      instances.push_back(std::move(inst));
    }
  }

  this->tlas_.Build(std::move(instances));
  this->tlasDirty_ = false;
}

std::string RemoteFilamentServer::ResolveAssetUri(
    const proto::AssetRef &_ref,
    const std::vector<std::string> &_assetRoots) const
{
  if (_ref.uri.empty())
    return {};

  const std::string cleaned = StripUriPrefix(_ref.uri);
  std::error_code ec;
  if (fs::exists(cleaned, ec) && fs::is_regular_file(cleaned, ec))
    return cleaned;

  const std::string rel = StripModelPrefix(cleaned);
  for (const auto &root : _assetRoots)
  {
    const std::string cleanRoot = StripUriPrefix(root);
    const fs::path cand = fs::path(cleanRoot) / rel;
    if (fs::exists(cand, ec) && fs::is_regular_file(cand, ec))
      return cand.string();
  }

  for (const char *envName :
       {"GZ_SIM_RESOURCE_PATH", "IGN_GAZEBO_RESOURCE_PATH", "SDF_PATH"})
  {
    for (const auto &dir : SplitEnvPaths(envName))
    {
      const fs::path cand = fs::path(dir) / rel;
      if (fs::exists(cand, ec) && fs::is_regular_file(cand, ec))
        return cand.string();
    }
  }

  const std::string found = gz::common::findFilePath(cleaned);
  if (!found.empty() && fs::exists(found, ec))
    return found;

  return {};
}

RemoteFilamentServer::SensorRecord *RemoteFilamentServer::FindSensor(
    uint64_t _clientId, uint64_t _sensorId)
{
  if (auto cit = this->clients_.find(_clientId); cit != this->clients_.end())
  {
    if (auto *ns = this->FindNamespace(cit->second.namespacePrefix))
    {
      if (auto sit = ns->sensors.find(_sensorId);
          sit != ns->sensors.end() && sit->second)
      {
        return sit->second.get();
      }
    }
  }
  if (auto *world = this->FindNamespace("world"))
  {
    if (auto sit = world->sensors.find(_sensorId);
        sit != world->sensors.end() && sit->second)
    {
      return sit->second.get();
    }
  }
  for (auto &[name, ns] : this->namespaces_)
  {
    if (auto sit = ns.sensors.find(_sensorId);
        sit != ns.sensors.end() && sit->second)
    {
      return sit->second.get();
    }
  }
  return nullptr;
}

bool RemoteFilamentServer::FindCameraForPick(
    uint64_t _clientId,
    uint64_t _cameraId,
    gz::math::Pose3d &_outPose,
    uint32_t &_outW,
    uint32_t &_outH,
    double &_outHfov,
    bool &_outOrtho)
{
  const ViewportKey exact{_clientId, _cameraId};
  if (auto vit = this->viewports_.find(exact);
      vit != this->viewports_.end() && vit->second && vit->second->camView)
  {
    const auto &vp = *vit->second;
    _outPose = vp.worldPose;
    _outW = vp.camView->width;
    _outH = vp.camView->height;
    _outHfov = vp.camView->hfov;
    _outOrtho = vp.camView->isOrthographic;
    return true;
  }

  if (auto *rec = this->FindSensor(_clientId, _cameraId); rec && rec->camView)
  {
    _outPose = rec->lastWorldPose;
    _outW = rec->camView->width;
    _outH = rec->camView->height;
    _outHfov = rec->camView->hfov;
    _outOrtho = rec->camView->isOrthographic;
    return true;
  }

  for (const auto &[key, vp] : this->viewports_)
  {
    if (vp && vp->camView && (_cameraId == 0 || key.cameraId == _cameraId))
    {
      _outPose = vp->worldPose;
      _outW = vp->camView->width;
      _outH = vp->camView->height;
      _outHfov = vp->camView->hfov;
      _outOrtho = vp->camView->isOrthographic;
      return true;
    }
  }
  for (const auto &[key, vp] : this->viewports_)
  {
    if (vp && vp->camView)
    {
      _outPose = vp->worldPose;
      _outW = vp->camView->width;
      _outH = vp->camView->height;
      _outHfov = vp->camView->hfov;
      _outOrtho = vp->camView->isOrthographic;
      return true;
    }
  }
  return false;
}

void RemoteFilamentServer::TouchClient(uint64_t _clientId)
{
  if (_clientId == 0)
    return;
  if (auto it = this->clients_.find(_clientId); it != this->clients_.end())
    it->second.lastActivity = Clock::now();
}

std::vector<std::string> RemoteFilamentServer::AssetRootsForClient(
    uint64_t _clientId) const
{
  if (auto it = this->clients_.find(_clientId); it != this->clients_.end())
    return it->second.assetRootUris;
  return {};
}

}  // namespace gz::ext_render::filament_server
