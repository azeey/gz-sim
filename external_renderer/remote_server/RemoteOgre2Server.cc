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
#include "RemoteOgre2Server.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>

#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>
#include <gz/common/SystemPaths.hh>
#include <gz/common/Util.hh>
#include <gz/math/AxisAlignedBox.hh>
#include <gz/math/Color.hh>
#include <gz/math/Quaternion.hh>
#include <gz/rendering/Capsule.hh>
#include <gz/rendering/Mesh.hh>
#include <gz/rendering/MeshDescriptor.hh>
#include <gz/rendering/PixelBuffer.hh>
#include <gz/rendering/PixelFormat.hh>
#include <gz/rendering/RenderEngineManager.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Text.hh>

namespace fs = std::filesystem;

namespace gz::ext_render::remote_server
{

namespace proto = gz::rendering::remote;

namespace
{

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

void DecodeRGBAFromFloat(
    float _rgbaVal, uint8_t &_r, uint8_t &_g, uint8_t &_b, uint8_t &_a)
{
  uint32_t bits = 0;
  std::memcpy(&bits, &_rgbaVal, sizeof(uint32_t));
  _r = static_cast<uint8_t>((bits >> 24) & 0xFFu);
  _g = static_cast<uint8_t>((bits >> 16) & 0xFFu);
  _b = static_cast<uint8_t>((bits >> 8) & 0xFFu);
  _a = static_cast<uint8_t>((bits >> 0) & 0xFFu);
}

gz::rendering::MarkerType ToOgreMarkerType(proto::DynamicPrimType _pt)
{
  switch (_pt)
  {
    case proto::DynamicPrimType::Points:
      return gz::rendering::MT_POINTS;
    case proto::DynamicPrimType::Lines:
      return gz::rendering::MT_LINE_LIST;
    case proto::DynamicPrimType::LineStrip:
      return gz::rendering::MT_LINE_STRIP;
    case proto::DynamicPrimType::Triangles:
      return gz::rendering::MT_TRIANGLE_LIST;
    case proto::DynamicPrimType::TriangleStrip:
      return gz::rendering::MT_TRIANGLE_STRIP;
    case proto::DynamicPrimType::TriangleFan:
      return gz::rendering::MT_TRIANGLE_FAN;
    default:
      return gz::rendering::MT_LINE_LIST;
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

void SafeScenePostRender(const gz::rendering::ScenePtr &_scene)
{
  if (_scene && !_scene->LegacyAutoGpuFlush())
  {
    _scene->PostRender();
  }
}

}  // namespace

// ===========================================================================
// Lifecycle
// ===========================================================================

RemoteOgre2Server::RemoteOgre2Server(ServerOptions _opts)
    : opts_(std::move(_opts))
{
  this->sensorBufferKind_ = proto::PreferredSensorBufferKind();
  if (const char *p = std::getenv("GZ_REMOTE_PROFILE");
      p && p[0] != '\0' && std::string(p) != "0")
  {
    this->prof_.enabled = true;
  }
}

void RemoteOgre2Server::SensorProfileStats::MaybeLogAndReset(bool _force)
{
  if (!this->enabled || this->batches == 0)
    return;
  if (!_force && this->batches < 120)
    return;
  const double nb = static_cast<double>(this->batches);
  const double nCam = std::max(1.0, static_cast<double>(this->camCount));
  const double nRgbd = std::max(1.0, static_cast<double>(this->rgbdCount));
  const double nLidar = std::max(1.0, static_cast<double>(this->lidarCount));
  std::cerr << "[REMOTE_OGRE2_PROFILE] batches=" << this->batches
            << " avg_items=" << (static_cast<double>(this->totalItems) / nb)
            << " avg_reply_KB=" << (static_cast<double>(this->totalReplyBytes) / nb / 1024.0)
            << " | per-batch_us: queue=" << (this->sumQueueWaitUs / nb)
            << " drain=" << (this->sumDrainDeltasUs / nb)
            << " decReq=" << (this->sumDecodeReqUs / nb)
            << " preRender=" << (this->sumPreRenderUs / nb)
            << " postRender=" << (this->sumPostRenderUs / nb)
            << " encode=" << (this->sumEncodeUs / nb)
            << " handleTotal=" << (this->sumTotalHandleUs / nb)
            << " | per-sensor_us:"
            << " cam(" << this->camCount << ")=[ren=" << (this->sumCamRenderUs / nCam)
            << " copy=" << (this->sumCamCopyUs / nCam) << "]"
            << " rgbd(" << this->rgbdCount << ")=[ren=" << (this->sumRgbdRenderUs / nRgbd)
            << " depthCb=" << (this->sumRgbdDepthCbUs / nRgbd)
            << " rgbPcCb=" << (this->sumRgbdRgbCbUs / nRgbd)
            << " vecCopy=" << (this->sumRgbdCopyUs / nRgbd) << "]"
            << " lidar(" << this->lidarCount << ")=[ren=" << (this->sumLidarRenderUs / nLidar)
            << "]" << std::endl;
  *this = SensorProfileStats{};
  this->enabled = true;
}

RemoteOgre2Server::~RemoteOgre2Server()
{
  this->Shutdown();
}

bool RemoteOgre2Server::Init()
{
  if (this->initialized_)
    return true;

  this->stopping_.store(false, std::memory_order_release);

  if (!this->InitOgre2())
    return false;

  if (!this->InitTransport())
  {
    this->Shutdown();
    return false;
  }

  if (this->opts_.enableDefaultViewport || !this->opts_.screenshotPath.empty())
  {
    if (!this->EnsureDefaultViewport())
    {
      std::cerr << "[gz_remote_ogre2_server] Failed to initialize default viewport"
                << std::endl;
      this->Shutdown();
      return false;
    }
  }

  this->initialized_ = true;
  const char *sensorBufStr = "inline";
  if (this->sensorBufferKind_ == proto::BufferKind::IosurfaceRing)
    sensorBufStr = "iosurface";
  else if (this->sensorBufferKind_ == proto::BufferKind::PosixShmRing)
    sensorBufStr = "shm";
  std::cerr << "[gz_remote_ogre2_server] Ready: session='" << this->opts_.session
            << "' endpoint='" << this->opts_.endpoint << "' backend='"
            << this->opts_.backend << "' zenoh_shm="
            << (this->transport_.HasShm() ? "on" : "off")
            << " sensor_buf=" << sensorBufStr
            << " target_fps=" << this->opts_.targetFps << std::endl;
  return true;
}

bool RemoteOgre2Server::InitOgre2()
{
  std::map<std::string, std::string> params;
  if (this->opts_.backend == "metal")
  {
    // Metal in gz-rendering ogre2 natively creates a surface_less null window
    // without EGL/X11; do not set headless="1" which tries EGL config.
    params["metal"] = "1";
  }
  else if (this->opts_.backend == "vulkan")
  {
    params["vulkan"] = "1";
    if (this->opts_.headless)
      params["headless"] = "1";
  }
  else
  {
    if (this->opts_.headless)
      params["headless"] = "1";
  }

  this->engine_ = gz::rendering::engine("ogre2", params);
  if (!this->engine_)
  {
    std::cerr << "[gz_remote_ogre2_server] Failed to load gz-rendering ogre2 "
                 "engine (backend="
              << this->opts_.backend << ")" << std::endl;
    return false;
  }

  this->scene_ = this->engine_->CreateScene("gz_remote_ogre2_scene");
  if (!this->scene_)
  {
    std::cerr << "[gz_remote_ogre2_server] Failed to create Ogre2 scene"
              << std::endl;
    return false;
  }

  this->scene_->SetAmbientLight(0.4f, 0.4f, 0.4f);
  this->scene_->SetBackgroundColor(0.22f, 0.22f, 0.22f);
  this->rayQuery_ = this->scene_->CreateRayQuery();
  this->sceneDirty_ = true;

  if (this->opts_.verbose)
  {
    std::cerr << "[gz_remote_ogre2_server] Ogre2 initialized (GraphicsAPI="
              << static_cast<int>(this->engine_->GraphicsAPI()) << ")"
              << std::endl;
  }
  return true;
}

bool RemoteOgre2Server::InitTransport()
{
  if (!this->transport_.Open(this->opts_.endpoint, true, 64u * 1024u * 1024u))
  {
    std::cerr << "[gz_remote_ogre2_server] Failed to open Zenoh listener on "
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
          {
            _sendReply(chunk);
          }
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
            std::cerr << "[gz_remote_ogre2_server] Failed to decode "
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

void RemoteOgre2Server::AbortPendingRpcs()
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

void RemoteOgre2Server::Shutdown()
{
  this->prof_.MaybeLogAndReset(true);
  this->stopping_.store(true, std::memory_order_release);
  this->wakeCv_.notify_all();

  // Unblock any Zenoh queryable callbacks waiting for main-thread results
  // before dropping Zenoh queryables in transport_.Close().
  this->AbortPendingRpcs();
  this->transport_.Close();
  this->AbortPendingRpcs();

  for (auto &[key, vp] : this->viewports_)
  {
    if (!vp)
      continue;
    vp->shmWriter.Close(true);
    if (this->scene_ && vp->ownsCam && vp->cam)
    {
      this->scene_->DestroySensor(vp->cam);
    }
    vp->cam.reset();
  }
  this->viewports_.clear();

  std::vector<std::string> nsNames;
  nsNames.reserve(this->namespaces_.size());
  for (const auto &kv : this->namespaces_)
    nsNames.push_back(kv.first);
  for (const auto &name : nsNames)
    this->ClearNamespace(name);
  this->namespaces_.clear();
  this->ogreVisualReverse_.clear();
  this->clients_.clear();

  for (const auto &[meshId, meshName] : this->inlineMeshNames_)
  {
    gz::common::MeshManager::Instance()->RemoveMesh(meshName);
  }
  this->inlineMeshNames_.clear();
  this->inlineMeshes_.clear();

  this->rayQuery_.reset();

  if (this->engine_ && this->scene_)
  {
    this->engine_->DestroyScene(this->scene_);
    this->scene_.reset();
  }
  if (this->engine_)
  {
    gz::rendering::unloadEngine("ogre2");
    this->engine_ = nullptr;
  }

  this->initialized_ = false;
}

bool RemoteOgre2Server::EnqueueRpcAndWait(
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

  // Wait cleanly so Zenoh worker threads never hang on shutdown.
  while (fut.wait_for(std::chrono::milliseconds(100)) !=
         std::future_status::ready)
  {
    if (this->stopping_.load(std::memory_order_acquire))
      return false;
  }

  _repliesOut = fut.get();
  return !_repliesOut.empty();
}

bool RemoteOgre2Server::EnqueueSensorBatchDirectAndWait(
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

int RemoteOgre2Server::Run(std::atomic<bool> &_stopFlag)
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
      // Skip stale viewport deadlines accumulated during sensor lockstep load.
      if (frameInterval > Clock::duration::zero())
      {
        const auto afterSensors = Clock::now();
        if (nextViewportTick < afterSensors)
          nextViewportTick = afterSensors;
      }
      // Loop immediately to check for any newly arrived sensor batches / deltas
      // before giving GPU time to viewport frames.
      continue;
    }

    // 4. Process control/query RPCs (Handshake, ViewportConfig, RayPick,
    //    SceneMeta, Snapshot, AssetBlob)
    this->ProcessControlRpcs();

    // Re-check if a high-priority sensor batch arrived during control RPCs
    {
      std::lock_guard<std::mutex> lk(this->queueMtx_);
      if (!this->sensorBatchQueue_.empty())
        continue;
    }

    // 5. Render active GUI viewports if due
    bool hasActiveViewport = false;
    for (const auto &[key, vp] : this->viewports_)
    {
      if (vp && vp->active && vp->cam && vp->shmWriter.IsOpen())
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

void RemoteOgre2Server::DrainDisconnects()
{
  std::deque<proto::ClientDisconnect> msgs;
  {
    std::lock_guard<std::mutex> lk(this->queueMtx_);
    msgs.swap(this->disconnectQueue_);
  }
  for (const auto &msg : msgs)
  {
    this->RemoveClient(msg.client_id, msg.namespace_prefix);
  }
}

void RemoteOgre2Server::GarbageCollectTimedOutClients()
{
  if (this->opts_.clientTimeoutSec <= 0.0)
    return;

  const auto now = Clock::now();
  const auto timeoutDur = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(this->opts_.clientTimeoutSec));

  std::vector<std::pair<uint64_t, std::string>> expired;
  for (const auto &[cid, cs] : this->clients_)
  {
    // Never auto-expire the authoritative world owner purely on idle time
    // (a paused simulation emits no deltas).
    if (cs.role == proto::ClientRole::Authoritative)
      continue;
    if ((now - cs.lastActivity) > timeoutDur)
    {
      expired.emplace_back(cid, cs.namespacePrefix);
    }
  }

  for (const auto &[cid, ns] : expired)
  {
    std::cerr << "[gz_remote_ogre2_server] GC timed-out client_id=" << cid
              << " namespace='" << ns << "'" << std::endl;
    this->RemoveClient(cid, ns);
  }
}

void RemoteOgre2Server::RemoveClient(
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
        if (this->scene_ && vp->ownsCam && vp->cam)
          this->scene_->DestroySensor(vp->cam);
        vp->cam.reset();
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
      std::cerr << "[gz_remote_ogre2_server] Authoritative client "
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
      std::cerr << "[gz_remote_ogre2_server] Garbage-collected overlay client "
                << _clientId << " namespace='" << nsToClear << "'" << std::endl;
    }
  }
}

void RemoteOgre2Server::DrainDeltas()
{
  std::deque<proto::SceneDeltaBatch> batches;
  {
    std::lock_guard<std::mutex> lk(this->queueMtx_);
    batches.swap(this->deltaQueue_);
  }
  for (const auto &batch : batches)
  {
    this->ApplyDeltaBatch(batch);
  }
}

void RemoteOgre2Server::ProcessSensorBatches()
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
    // Always flush any just-arrived world transforms before rendering sensors!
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
      else if (!req->directSink && !this->stopping_.load(std::memory_order_acquire))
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

void RemoteOgre2Server::ProcessControlRpcs()
{
  while (!this->stopping_.load(std::memory_order_acquire))
  {
    std::shared_ptr<PendingRpc> req;
    {
      std::lock_guard<std::mutex> lk(this->queueMtx_);
      // Preempt control RPCs if a SensorBatch arrived!
      if (!this->sensorBatchQueue_.empty())
        break;
      if (this->rpcQueue_.empty())
        break;
      req = std::move(this->rpcQueue_.front());
      this->rpcQueue_.pop_front();
    }

    // Drain any deltas that arrived prior to RayPick / SceneMeta / Snapshot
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

uint64_t RemoteOgre2Server::CapabilitiesMask() const
{
  return proto::kCapSegmentation | proto::kCapThermal;
}

std::vector<uint8_t> RemoteOgre2Server::HandleHandshake(
    const uint8_t *_data, size_t _len)
{
  proto::HandshakeRequest req;
  proto::HandshakeReply rep;
  rep.protocol_version = proto::kProtocolVersion;
  rep.backend_name = "gz_remote_ogre2_server(" + this->opts_.backend + ")";
  rep.capabilities_mask = this->CapabilitiesMask();
  rep.supported_transports = proto::kTransportShm;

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
  cs.active = true;

  if (req.role == proto::ClientRole::Authoritative)
  {
    // If a new authoritative server joins, bump world_epoch and start fresh.
    if (this->authoritativeClientId_ != 0)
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
    // Standalone GUI-only client writes into "world" if no authoritative
    // server is connected, else its own gui/<cid> namespace.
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
    std::cerr << "[gz_remote_ogre2_server] Handshake accepted: client_id="
              << cid << " role=" << static_cast<int>(req.role) << " ns='"
              << cs.namespacePrefix << "' auth_present="
              << static_cast<int>(rep.authoritative_present)
              << " epoch=" << rep.world_epoch << std::endl;
  }
  return proto::Encode(rep);
}

std::vector<std::vector<uint8_t>> RemoteOgre2Server::HandleSnapshot(
    const uint8_t *_data, size_t _len)
{
  proto::SnapshotRequest req;
  if (proto::Decode(_data, _len, req))
    this->TouchClient(req.client_id);

  // Build chunked snapshot of the authoritative "world" namespace.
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

std::vector<uint8_t> RemoteOgre2Server::HandleSceneMeta(
    const uint8_t *_data, size_t _len)
{
  proto::SceneMetaRequest req;
  if (proto::Decode(_data, _len, req))
    this->TouchClient(req.client_id);

  if (this->scene_ && this->sceneDirty_)
  {
    this->scene_->PreRender();
    SafeScenePostRender(this->scene_);
    this->sceneDirty_ = false;
  }

  proto::SceneMetaReply rep;
  rep.world_epoch = this->worldEpoch_;
  rep.latest_seq = this->worldLatestSeq_;
  rep.authoritative_present = this->authoritativePresent_ ? 1 : 0;

  if (auto *world = this->FindNamespace("world"))
  {
    rep.entries.reserve(world->nodes.size() + world->lights.size());
    for (const auto &[nodeId, rec] : world->nodes)
    {
      proto::SceneMetaEntry entry;
      entry.entity_id = rec.spec.entity_id;
      entry.visual_id = rec.spec.node_id;
      entry.parent_id = rec.spec.parent_id;
      entry.name = rec.spec.name;
      entry.is_visual = rec.spec.is_visual;
      entry.is_light = false;

      if (rec.visual)
      {
        entry.world_pose = ToWirePose(rec.visual->WorldPose());
        const auto aabb = rec.visual->BoundingBox();
        if (aabb.Min().IsFinite() && aabb.Max().IsFinite() &&
            aabb.Min().X() <= aabb.Max().X() &&
            aabb.Min().Y() <= aabb.Max().Y() &&
            aabb.Min().Z() <= aabb.Max().Z())
        {
          entry.aabb_min = {aabb.Min().X(), aabb.Min().Y(), aabb.Min().Z()};
          entry.aabb_max = {aabb.Max().X(), aabb.Max().Y(), aabb.Max().Z()};
        }
        const auto localAabb = rec.visual->LocalBoundingBox();
        if (localAabb.Min().IsFinite() && localAabb.Max().IsFinite() &&
            localAabb.Min().X() <= localAabb.Max().X() &&
            localAabb.Min().Y() <= localAabb.Max().Y() &&
            localAabb.Min().Z() <= localAabb.Max().Z())
        {
          entry.has_local_aabb = true;
          entry.local_aabb_min = {
              localAabb.Min().X(), localAabb.Min().Y(), localAabb.Min().Z()};
          entry.local_aabb_max = {
              localAabb.Max().X(), localAabb.Max().Y(), localAabb.Max().Z()};
        }
      }
      else
      {
        entry.world_pose = rec.spec.local_pose;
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
      entry.world_pose = rec.light ? ToWirePose(rec.light->WorldPose())
                                   : rec.spec.local_pose;
      rep.entries.push_back(std::move(entry));
    }
  }

  return proto::Encode(rep);
}

std::vector<uint8_t> RemoteOgre2Server::HandleRayPick(
    const uint8_t *_data, size_t _len)
{
  proto::RayPickReply rep;
  proto::RayPickRequest req;
  if (!proto::Decode(_data, _len, req) || !this->scene_)
    return proto::Encode(rep);

  this->TouchClient(req.client_id);

  if (this->sceneDirty_)
  {
    this->scene_->PreRender();
    SafeScenePostRender(this->scene_);
    this->sceneDirty_ = false;
  }

  if (!this->rayQuery_)
    this->rayQuery_ = this->scene_->CreateRayQuery();
  if (!this->rayQuery_)
    return proto::Encode(rep);

  // Temporarily hide visuals masked out by req.visibility_mask when performing
  // CPU ray intersection so visibility_mask is always respected.
  std::vector<std::pair<gz::rendering::VisualPtr, bool>> hiddenRestore;
  if (req.visibility_mask != 0xFFFFFFFFu)
  {
    for (auto &[nsName, ns] : this->namespaces_)
    {
      for (auto &[nid, rec] : ns.nodes)
      {
        if (rec.visual && rec.spec.visible &&
            (rec.spec.visibility_flags & req.visibility_mask) == 0u)
        {
          rec.visual->SetVisible(false);
          hiddenRestore.emplace_back(rec.visual, true);
        }
      }
    }
  }

  gz::rendering::RayQueryResult rqRes;
  gz::math::Vector3d rayDir(1.0, 0.0, 0.0);
  gz::rendering::CameraPtr pickCam;

  if (req.use_explicit_ray)
  {
    gz::math::Vector3d origin(req.ray_origin.x, req.ray_origin.y,
                              req.ray_origin.z);
    rayDir.Set(req.ray_dir.x, req.ray_dir.y, req.ray_dir.z);
    if (rayDir.SquaredLength() > 1e-12)
      rayDir.Normalize();
    this->rayQuery_->SetPreferGpu(false);
    this->rayQuery_->SetOrigin(origin);
    this->rayQuery_->SetDirection(rayDir);
    rqRes = this->rayQuery_->ClosestPoint(true);
  }
  else
  {
    pickCam = this->FindCameraForPick(req.client_id, req.camera_id);
    if (pickCam)
    {
      const double ndcX = static_cast<double>(req.u) * 2.0 - 1.0;
      const double ndcY = 1.0 - static_cast<double>(req.v) * 2.0;
      const uint32_t oldMask = pickCam->VisibilityMask();
      if (req.visibility_mask != oldMask)
        pickCam->SetVisibilityMask(req.visibility_mask);

      // Compute analytical ray direction for normal fallback and CPU fallback
      if (pickCam->ProjectionType() == gz::rendering::CPT_PERSPECTIVE)
      {
        const gz::math::Pose3d camPose = pickCam->WorldPose();
        const double hfov = pickCam->HFOV().Radian();
        double aspect = pickCam->AspectRatio();
        if (aspect <= 0.0 && pickCam->ImageHeight() > 0)
        {
          aspect = static_cast<double>(pickCam->ImageWidth()) /
                   static_cast<double>(pickCam->ImageHeight());
        }
        if (aspect <= 0.0)
          aspect = 1.0;
        const double tanHalfH = std::tan(hfov * 0.5);
        const double tanHalfV = tanHalfH / aspect;
        const gz::math::Vector3d localDir(
            1.0, -ndcX * tanHalfH, ndcY * tanHalfV);
        rayDir = camPose.Rot().RotateVector(localDir).Normalized();
      }

      // Ensure Ogre::Camera frustum and derived node transforms are synced
      this->scene_->PreRender();
      SafeScenePostRender(this->scene_);
      this->sceneDirty_ = false;

      // Primary path: GPU SelectionBuffer (hardware depth buffer -> exact
      // world-space nearest hit even with non-uniformly scaled ground planes
      // and dynamic overlay geometry).
      this->rayQuery_->SetPreferGpu(true);
      this->rayQuery_->SetFromCamera(pickCam, gz::math::Vector2d(ndcX, ndcY));
      rqRes = this->rayQuery_->ClosestPoint(true);

      // Fallback: analytical CPU triangle raycast if GPU selection returned
      // no hit (e.g. non-Ogre2Camera sensor or unsupported backend).
      if (!rqRes)
      {
        this->rayQuery_->SetPreferGpu(false);
        if (pickCam->ProjectionType() == gz::rendering::CPT_PERSPECTIVE)
        {
          this->rayQuery_->SetOrigin(pickCam->WorldPose().Pos());
          this->rayQuery_->SetDirection(rayDir);
        }
        else
        {
          this->rayQuery_->SetFromCamera(
              pickCam, gz::math::Vector2d(ndcX, ndcY));
          rayDir = this->rayQuery_->Direction();
        }
        rqRes = this->rayQuery_->ClosestPoint(true);
      }

      if (req.visibility_mask != oldMask)
        pickCam->SetVisibilityMask(oldMask);
    }
  }

  for (auto &[vis, wasVisible] : hiddenRestore)
  {
    vis->SetVisible(wasVisible);
  }

  if (rqRes && rqRes.distance >= 0.0)
  {
    rep.hit = 1;
    rep.distance = rqRes.distance;
    rep.hit_pos[0] = rqRes.point.X();
    rep.hit_pos[1] = rqRes.point.Y();
    rep.hit_pos[2] = rqRes.point.Z();

    // Estimate surface normal opposing the ray direction when triangle normal
    // is not returned by Ogre2RayQuery.
    gz::math::Vector3d normal =
        (rayDir.SquaredLength() > 1e-12) ? (-rayDir.Normalized())
                                         : gz::math::Vector3d::UnitZ;
    rep.hit_normal[0] = normal.X();
    rep.hit_normal[1] = normal.Y();
    rep.hit_normal[2] = normal.Z();

    if (rqRes.objectId != 0)
    {
      auto hitVis = this->scene_->VisualById(rqRes.objectId);
      // Resolve reverse mapping, walking up parent visuals to find entity_id.
      gz::rendering::VisualPtr cur = hitVis;
      bool foundVisual = false;
      while (cur)
      {
        auto it = this->ogreVisualReverse_.find(cur->Id());
        if (it != this->ogreVisualReverse_.end())
        {
          if (!foundVisual)
          {
            rep.visual_id = it->second.nodeId;
            rep.visual_name = it->second.name;
            foundVisual = true;
          }
          if (it->second.entityId != 0)
          {
            rep.entity_id = it->second.entityId;
            break;
          }
        }
        cur = std::dynamic_pointer_cast<gz::rendering::Visual>(cur->Parent());
      }
      if (!foundVisual && hitVis)
      {
        rep.visual_id = hitVis->Id();
        rep.visual_name = hitVis->Name();
      }
    }
  }

  return proto::Encode(rep);
}

std::vector<uint8_t> RemoteOgre2Server::HandleSensorBatch(
    const uint8_t *_data, size_t _len)
{
  std::vector<uint8_t> out;
  this->HandleSensorBatchDirect(_data, _len, nullptr, &out);
  return out;
}

size_t RemoteOgre2Server::HandleSensorBatchDirect(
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

  if (!proto::Decode(_data, _len, trig) || !this->scene_)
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

  if (trig.sim_time >= 0.0)
  {
    const auto ns = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(trig.sim_time));
    this->scene_->SetTime(ns);
  }

  // Locate and update all requested sensors before calling Scene::PreRender
  // once for the whole batch.
  struct QueuedItem
  {
    SensorRecord *rec = nullptr;
    const proto::SensorTriggerItem *trigItem = nullptr;
  };
  std::vector<QueuedItem> due;
  due.reserve(trig.items.size());

  for (const auto &item : trig.items)
  {
    SensorRecord *rec = this->FindSensor(trig.client_id, item.sensor_id);
    if (!rec)
    {
      if (this->opts_.verbose)
      {
        std::cerr << "[gz_remote_ogre2_server] SensorBatch: unknown sensor_id="
                  << item.sensor_id << " client_id=" << trig.client_id
                  << std::endl;
      }
      continue;
    }

    const auto pose = FromWirePose(item.world_pose);
    const uint32_t outMask =
        (item.output_mask != 0) ? item.output_mask : rec->spec.output_mask;

    if (rec->cam)
    {
      rec->cam->SetWorldPose(pose);
      if (item.width > 0 && item.height > 0 &&
          (item.width != rec->cam->ImageWidth() ||
           item.height != rec->cam->ImageHeight()))
      {
        rec->cam->SetImageWidth(item.width);
        rec->cam->SetImageHeight(item.height);
        rec->cam->SetAspectRatio(
            static_cast<double>(item.width) / static_cast<double>(item.height));
      }
    }
    if (rec->depthCam)
    {
      rec->depthCam->SetWorldPose(pose);
      const bool wantRgb =
          (outMask & (proto::kSensorOutRgb | proto::kSensorOutRgba)) != 0;
      if (wantRgb && !rec->rgbPcConn)
      {
        this->AttachDepthRgbCallback(*rec);
      }
    }
    if (rec->gpuRays)
    {
      rec->gpuRays->SetWorldPose(pose);
    }
    if (rec->thermalCam)
    {
      rec->thermalCam->SetWorldPose(pose);
    }
    if (rec->segCam)
    {
      rec->segCam->SetWorldPose(pose);
    }

    due.push_back({rec, &item});
  }

  std::vector<RenderedSensorView> views;
  if (!due.empty())
  {
    const auto tPre0 = Clock::now();
    this->scene_->PreRender();
    this->sceneDirty_ = false;
    const auto tPre1 = Clock::now();

    views.reserve(due.size());
    for (auto &q : due)
    {
      views.push_back(this->ExecuteSensorRenderZeroCopy(*q.rec, *q.trigItem));
    }

    const auto tPost0 = Clock::now();
    SafeScenePostRender(this->scene_);
    const auto tPost1 = Clock::now();
    if (this->prof_.enabled)
    {
      this->prof_.totalItems += due.size();
      this->prof_.sumPreRenderUs +=
          std::chrono::duration<double, std::micro>(tPre1 - tPre0).count();
      this->prof_.sumPostRenderUs +=
          std::chrono::duration<double, std::micro>(tPost1 - tPost0).count();
    }
  }

  // Direct binary serialization (tiny ~200 B ExternalBufferDescriptor replies
  // in zero-copy ring mode, or zero-copy direct-to-Zenoh-SHM in inline mode —
  // matching RemoteProtocol.hh::EncodeInto bit-for-bit!).
  const auto tEnc0 = this->prof_.enabled ? Clock::now() : Clock::time_point{};
  size_t totalBytes = proto::kMsgHeaderBytes + 8u + 8u + 8u + 4u;
  for (const auto &v : views)
  {
    // u64 + u8 + 4*u32 + f32 = 29 bytes + 6 * u32 lengths (24 bytes) = 53 bytes
    totalBytes += 53u + v.rgbBytes + v.depthCount * sizeof(float) +
                  v.intensityCount * sizeof(float) +
                  v.semanticCount * sizeof(uint32_t) +
                  v.thermalCount * sizeof(uint16_t) +
                  proto::EncodedSize(v.rgbBuf) +
                  proto::EncodedSize(v.depthBuf) +
                  proto::EncodedSize(v.intensityBuf) +
                  proto::EncodedSize(v.thermalBuf) +
                  proto::EncodedSize(v.semanticBuf);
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
    this->prof_.sumEncodeUs +=
        std::chrono::duration<double, std::micro>(Clock::now() - tEnc0).count();
  }
  return totalBytes;
}

bool RemoteOgre2Server::EnsureSensorPool(
    SensorRecord &_rec, uint64_t _neededSlotBytes)
{
  if (this->sensorBufferKind_ == proto::BufferKind::InlineCpu ||
      _neededSlotBytes == 0)
  {
    return false;
  }
  if (_rec.bufferWriter.IsOpen() &&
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
    _rec.poolId = ((pidTag & 0xFFFFu) << 16) | (localSeq & 0xFFFFu);
    if (_rec.poolId == 0)
      _rec.poolId = 1u;
  }
  _rec.poolGeneration += 1u;

  // Disambiguate POSIX SHM pool names by PID + sensor_id so multiple
  // gz_remote_ogre2_server workers sharing one session never collide.
  const std::string shmSessionKey =
      this->opts_.session + "_p" + std::to_string(pidTag);
  const std::string shmName = proto::MakeShmSensorName(
      shmSessionKey, _rec.spec.sensor_id, _rec.poolGeneration);
  if (!_rec.bufferWriter.Create(
          _rec.poolId, _neededSlotBytes, shmName, _rec.poolGeneration,
          this->sensorBufferKind_))
  {
    return false;
  }
  if (this->opts_.verbose)
  {
    std::cerr << "[gz_remote_ogre2_server] Sensor buffer pool created: sensor_id="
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

void RemoteOgre2Server::AttachDepthRgbCallback(SensorRecord &_rec)
{
  if (!_rec.depthCam || _rec.rgbPcConn)
    return;
  SensorRecord *raw = &_rec;
  _rec.rgbPcConn = _rec.depthCam->ConnectNewRgbPointCloud(
      [this, raw](const float *_scan, unsigned int _w, unsigned int _h,
                  unsigned int _ch, const std::string & /*_fmt*/) {
        if (_ch < 4)
          return;
        const auto t0 = this->prof_.enabled ? Clock::now() : Clock::time_point{};
        const size_t n = static_cast<size_t>(_w) * _h;
        const uint32_t *u32 = reinterpret_cast<const uint32_t *>(_scan);

        if (raw->directRgbDst)
        {
          const size_t bpp = raw->directRgbRgba ? 4u : 3u;
          if (n * bpp <= raw->directRgbCap)
          {
            uint8_t *dst = raw->directRgbDst;
            if (!raw->directRgbRgba)
            {
              if (_ch == 4u)
              {
                for (size_t i = 0; i < n; ++i)
                {
                  const uint32_t bits = u32[i * 4u + 3u];
                  dst[i * 3u + 0u] = static_cast<uint8_t>((bits >> 24) & 0xFFu);
                  dst[i * 3u + 1u] = static_cast<uint8_t>((bits >> 16) & 0xFFu);
                  dst[i * 3u + 2u] = static_cast<uint8_t>((bits >> 8) & 0xFFu);
                }
              }
              else
              {
                for (size_t i = 0; i < n; ++i)
                {
                  const uint32_t bits = u32[i * _ch + 3u];
                  dst[i * 3u + 0u] = static_cast<uint8_t>((bits >> 24) & 0xFFu);
                  dst[i * 3u + 1u] = static_cast<uint8_t>((bits >> 16) & 0xFFu);
                  dst[i * 3u + 2u] = static_cast<uint8_t>((bits >> 8) & 0xFFu);
                }
              }
            }
            else
            {
              for (size_t i = 0; i < n; ++i)
              {
                const uint32_t bits = u32[i * _ch + 3u];
                dst[i * 4u + 0u] = static_cast<uint8_t>((bits >> 24) & 0xFFu);
                dst[i * 4u + 1u] = static_cast<uint8_t>((bits >> 16) & 0xFFu);
                dst[i * 4u + 2u] = static_cast<uint8_t>((bits >> 8) & 0xFFu);
                dst[i * 4u + 3u] = 255u;
              }
            }
            raw->directWroteRgb = true;
            raw->gotRgb = true;
            if (this->prof_.enabled)
              this->prof_.sumRgbdRgbCbUs +=
                  std::chrono::duration<double, std::micro>(Clock::now() - t0).count();
            return;
          }
        }

        // Inline fallback
        raw->rgbBuf.resize(n * 3u);
        uint8_t *dst = raw->rgbBuf.data();
        if (_ch == 4u)
        {
          for (size_t i = 0; i < n; ++i)
          {
            const uint32_t bits = u32[i * 4u + 3u];
            dst[i * 3u + 0u] = static_cast<uint8_t>((bits >> 24) & 0xFFu);
            dst[i * 3u + 1u] = static_cast<uint8_t>((bits >> 16) & 0xFFu);
            dst[i * 3u + 2u] = static_cast<uint8_t>((bits >> 8) & 0xFFu);
          }
        }
        else
        {
          for (size_t i = 0; i < n; ++i)
          {
            const uint32_t bits = u32[i * _ch + 3u];
            dst[i * 3u + 0u] = static_cast<uint8_t>((bits >> 24) & 0xFFu);
            dst[i * 3u + 1u] = static_cast<uint8_t>((bits >> 16) & 0xFFu);
            dst[i * 3u + 2u] = static_cast<uint8_t>((bits >> 8) & 0xFFu);
          }
        }
        raw->gotRgb = true;
        if (this->prof_.enabled)
          this->prof_.sumRgbdRgbCbUs +=
              std::chrono::duration<double, std::micro>(Clock::now() - t0).count();
      });
}

RemoteOgre2Server::RenderedSensorView RemoteOgre2Server::ExecuteSensorRenderZeroCopy(
    SensorRecord &_rec,
    const proto::SensorTriggerItem &_trig)
{
  const auto t0 = Clock::now();
  const uint32_t outMask =
      (_trig.output_mask != 0) ? _trig.output_mask : _rec.spec.output_mask;

  RenderedSensorView v;
  v.sensorId = _rec.spec.sensor_id;
  v.kind = _rec.spec.kind;

  if (_rec.spec.kind == proto::SensorKind::Camera && _rec.cam)
  {
    const uint32_t w = _rec.cam->ImageWidth();
    const uint32_t h = _rec.cam->ImageHeight();
    v.width = w;
    v.height = h;

    gz::rendering::PixelFormat dstFmt = gz::rendering::PF_UNKNOWN;
    if (_rec.spec.pixel_format > 0 &&
        _rec.spec.pixel_format <
            static_cast<uint32_t>(gz::rendering::PF_COUNT))
    {
      dstFmt = static_cast<gz::rendering::PixelFormat>(_rec.spec.pixel_format);
    }
    if (dstFmt == gz::rendering::PF_UNKNOWN)
    {
      dstFmt = (outMask & proto::kSensorOutRgba) ? gz::rendering::PF_R8G8B8A8
                                                 : gz::rendering::PF_R8G8B8;
    }

    const auto tc0 = this->prof_.enabled ? Clock::now() : Clock::time_point{};
    _rec.cam->Render();
    _rec.cam->PostRender();
    const auto tc1 = this->prof_.enabled ? Clock::now() : Clock::time_point{};

    const size_t bytes = gz::rendering::PixelUtil::MemorySize(dstFmt, w, h);
    const uint32_t stride =
        w * static_cast<uint32_t>(gz::rendering::PixelUtil::BytesPerPixel(dstFmt));

    bool usedExternal = false;
    if (this->EnsureSensorPool(_rec, bytes))
    {
      uint32_t slot = proto::kSensorRingSlotNone;
      if (uint8_t *slotBase = _rec.bufferWriter.BeginWrite(slot))
      {
        gz::rendering::PixelBuffer pbuf(w, h, dstFmt, slotBase, bytes);
        const bool copied = _rec.cam->CopyTo(pbuf);
        const uint64_t seq = _rec.bufferWriter.EndWrite(slot);
        if (copied && seq > 0)
        {
          v.pixelFormat = static_cast<uint32_t>(dstFmt);
          v.outputMask = (dstFmt == gz::rendering::PF_R8G8B8A8)
                             ? proto::kSensorOutRgba
                             : proto::kSensorOutRgb;
          v.rgbBuf = _rec.bufferWriter.MakeDescriptor(
              slot, seq, 0u, bytes, w, h, stride, v.pixelFormat);
          usedExternal = v.rgbBuf.IsExternal();
        }
      }
    }

    if (!usedExternal)
    {
      _rec.rgbBuf.resize(bytes);
      gz::rendering::PixelBuffer pbuf(w, h, dstFmt, _rec.rgbBuf.data(), bytes);
      if (_rec.cam->CopyTo(pbuf))
      {
        v.pixelFormat = static_cast<uint32_t>(dstFmt);
        v.outputMask = (dstFmt == gz::rendering::PF_R8G8B8A8)
                           ? proto::kSensorOutRgba
                           : proto::kSensorOutRgb;
        v.rgbPtr = _rec.rgbBuf.data();
        v.rgbBytes = bytes;
      }
    }
    if (this->prof_.enabled)
    {
      this->prof_.camCount += 1;
      this->prof_.sumCamRenderUs +=
          std::chrono::duration<double, std::micro>(tc1 - tc0).count();
      this->prof_.sumCamCopyUs +=
          std::chrono::duration<double, std::micro>(Clock::now() - tc1).count();
    }
  }
  else if ((_rec.spec.kind == proto::SensorKind::DepthCamera ||
            _rec.spec.kind == proto::SensorKind::RgbdCamera) &&
           _rec.depthCam)
  {
    const uint32_t w = _rec.depthCam->ImageWidth();
    const uint32_t h = _rec.depthCam->ImageHeight();
    v.width = w;
    v.height = h;

    const bool wantDepth =
        (outMask == 0) || ((outMask & proto::kSensorOutDepth) != 0);
    const bool wantRgb =
        (_rec.spec.kind == proto::SensorKind::RgbdCamera && outMask == 0) ||
        ((outMask & proto::kSensorOutRgb) != 0);
    const bool wantRgba = (outMask & proto::kSensorOutRgba) != 0;
    const bool anyRgb = wantRgb || wantRgba;
    const size_t n = static_cast<size_t>(w) * h;
    const uint32_t rgbBpp = wantRgba ? 4u : 3u;
    const uint64_t depthOff = 0u;
    const uint64_t depthBytes = wantDepth ? (n * sizeof(float)) : 0u;
    const uint64_t rgbOff =
        wantDepth ? proto::AlignSensorPlaneOffset(depthBytes) : 0u;
    const uint64_t rgbBytes = anyRgb ? (n * rgbBpp) : 0u;
    const uint64_t neededSlotBytes = rgbOff + rgbBytes;

    _rec.gotDepth = false;
    _rec.gotRgb = false;
    _rec.directWroteDepth = false;
    _rec.directWroteRgb = false;
    _rec.directDepthDst = nullptr;
    _rec.directDepthCap = 0;
    _rec.directRgbDst = nullptr;
    _rec.directRgbCap = 0;
    _rec.directRgbRgba = wantRgba;

    uint32_t slot = proto::kSensorRingSlotNone;
    uint8_t *slotBase = nullptr;
    if (neededSlotBytes > 0 && this->EnsureSensorPool(_rec, neededSlotBytes))
    {
      slotBase = _rec.bufferWriter.BeginWrite(slot);
      if (slotBase)
      {
        if (wantDepth)
        {
          _rec.directDepthDst = reinterpret_cast<float *>(slotBase + depthOff);
          _rec.directDepthCap = n;
        }
        if (anyRgb)
        {
          _rec.directRgbDst = slotBase + rgbOff;
          _rec.directRgbCap = static_cast<size_t>(rgbBytes);
        }
      }
    }

    const auto td0 = this->prof_.enabled ? Clock::now() : Clock::time_point{};
    _rec.depthCam->Render();
    _rec.depthCam->PostRender();
    const auto td1 = this->prof_.enabled ? Clock::now() : Clock::time_point{};

    _rec.directDepthDst = nullptr;
    _rec.directDepthCap = 0;
    _rec.directRgbDst = nullptr;
    _rec.directRgbCap = 0;

    uint64_t seq = 0;
    if (slotBase)
      seq = _rec.bufferWriter.EndWrite(slot);

    if (wantDepth && _rec.gotDepth)
    {
      if (slotBase && seq > 0 && _rec.directWroteDepth)
      {
        v.depthBuf = _rec.bufferWriter.MakeDescriptor(
            slot, seq, depthOff, depthBytes, w, h,
            w * static_cast<uint32_t>(sizeof(float)),
            static_cast<uint32_t>(gz::rendering::PF_FLOAT32_R));
        v.outputMask |= proto::kSensorOutDepth;
      }
      else if (!_rec.depthBuf.empty())
      {
        v.depthPtr = _rec.depthBuf.data();
        v.depthCount = _rec.depthBuf.size();
        v.outputMask |= proto::kSensorOutDepth;
      }
    }
    if (anyRgb && _rec.gotRgb)
    {
      if (slotBase && seq > 0 && _rec.directWroteRgb)
      {
        v.pixelFormat = static_cast<uint32_t>(
            wantRgba ? gz::rendering::PF_R8G8B8A8 : gz::rendering::PF_R8G8B8);
        v.outputMask |=
            wantRgba ? proto::kSensorOutRgba : proto::kSensorOutRgb;
        v.rgbBuf = _rec.bufferWriter.MakeDescriptor(
            slot, seq, rgbOff, rgbBytes, w, h, w * rgbBpp, v.pixelFormat);
      }
      else if (!_rec.rgbBuf.empty())
      {
        if (wantRgba)
        {
          _rec.rgbaTmpBuf.resize(n * 4u);
          for (size_t i = 0; i < n && (i * 3u + 2u) < _rec.rgbBuf.size(); ++i)
          {
            _rec.rgbaTmpBuf[i * 4u + 0] = _rec.rgbBuf[i * 3u + 0];
            _rec.rgbaTmpBuf[i * 4u + 1] = _rec.rgbBuf[i * 3u + 1];
            _rec.rgbaTmpBuf[i * 4u + 2] = _rec.rgbBuf[i * 3u + 2];
            _rec.rgbaTmpBuf[i * 4u + 3] = 255u;
          }
          v.rgbPtr = _rec.rgbaTmpBuf.data();
          v.rgbBytes = _rec.rgbaTmpBuf.size();
          v.pixelFormat = static_cast<uint32_t>(gz::rendering::PF_R8G8B8A8);
          v.outputMask |= proto::kSensorOutRgba;
        }
        else
        {
          v.rgbPtr = _rec.rgbBuf.data();
          v.rgbBytes = _rec.rgbBuf.size();
          v.pixelFormat = static_cast<uint32_t>(gz::rendering::PF_R8G8B8);
          v.outputMask |= proto::kSensorOutRgb;
        }
      }
    }
    if (this->prof_.enabled)
    {
      this->prof_.rgbdCount += 1;
      this->prof_.sumRgbdRenderUs +=
          std::chrono::duration<double, std::micro>(td1 - td0).count();
      this->prof_.sumRgbdCopyUs +=
          std::chrono::duration<double, std::micro>(Clock::now() - td1).count();
    }
  }
  else if (_rec.spec.kind == proto::SensorKind::GpuRays && _rec.gpuRays)
  {
    const uint32_t hc = static_cast<uint32_t>(_rec.gpuRays->RayCount());
    const uint32_t vc = static_cast<uint32_t>(_rec.gpuRays->VerticalRayCount());
    const size_t n = static_cast<size_t>(hc) * vc;
    const uint64_t depthOff = 0u;
    const uint64_t depthBytes = n * sizeof(float);
    const uint64_t intenOff = proto::AlignSensorPlaneOffset(depthBytes);
    const uint64_t intenBytes = n * sizeof(float);
    const uint64_t neededSlotBytes = intenOff + intenBytes;

    _rec.gotRays = false;
    _rec.directWroteDepth = false;
    _rec.directWroteIntensity = false;
    _rec.directDepthDst = nullptr;
    _rec.directDepthCap = 0;
    _rec.directIntensityDst = nullptr;
    _rec.directIntensityCap = 0;

    uint32_t slot = proto::kSensorRingSlotNone;
    uint8_t *slotBase = nullptr;
    if (neededSlotBytes > 0 && this->EnsureSensorPool(_rec, neededSlotBytes))
    {
      slotBase = _rec.bufferWriter.BeginWrite(slot);
      if (slotBase)
      {
        _rec.directDepthDst = reinterpret_cast<float *>(slotBase + depthOff);
        _rec.directDepthCap = n;
        _rec.directIntensityDst =
            reinterpret_cast<float *>(slotBase + intenOff);
        _rec.directIntensityCap = n;
      }
    }

    const auto tl0 = this->prof_.enabled ? Clock::now() : Clock::time_point{};
    _rec.gpuRays->Render();
    _rec.gpuRays->PostRender();
    if (this->prof_.enabled)
    {
      this->prof_.lidarCount += 1;
      this->prof_.sumLidarRenderUs +=
          std::chrono::duration<double, std::micro>(Clock::now() - tl0).count();
    }

    _rec.directDepthDst = nullptr;
    _rec.directDepthCap = 0;
    _rec.directIntensityDst = nullptr;
    _rec.directIntensityCap = 0;

    uint64_t seq = 0;
    if (slotBase)
      seq = _rec.bufferWriter.EndWrite(slot);

    v.width = hc;
    v.height = vc;

    if (_rec.gotRays)
    {
      if (slotBase && seq > 0 && _rec.directWroteDepth)
      {
        const uint32_t rowBytes = hc * static_cast<uint32_t>(sizeof(float));
        v.depthBuf = _rec.bufferWriter.MakeDescriptor(
            slot, seq, depthOff, depthBytes, hc, vc, rowBytes,
            static_cast<uint32_t>(gz::rendering::PF_FLOAT32_R));
        v.outputMask |= proto::kSensorOutDepth;
        if (_rec.directWroteIntensity)
        {
          v.intensityBuf = _rec.bufferWriter.MakeDescriptor(
              slot, seq, intenOff, intenBytes, hc, vc, rowBytes,
              static_cast<uint32_t>(gz::rendering::PF_FLOAT32_R));
          v.outputMask |= proto::kSensorOutIntensity;
        }
      }
      else if (!_rec.depthBuf.empty())
      {
        v.depthPtr = _rec.depthBuf.data();
        v.depthCount = _rec.depthBuf.size();
        v.outputMask |= proto::kSensorOutDepth;
        if (!_rec.intensityBuf.empty())
        {
          v.intensityPtr = _rec.intensityBuf.data();
          v.intensityCount = _rec.intensityBuf.size();
          v.outputMask |= proto::kSensorOutIntensity;
        }
      }
    }
  }
  else if (_rec.spec.kind == proto::SensorKind::ThermalCamera &&
           _rec.thermalCam)
  {
    const uint32_t w = _rec.thermalCam->ImageWidth();
    const uint32_t h = _rec.thermalCam->ImageHeight();
    const size_t n = static_cast<size_t>(w) * h;
    const uint64_t thermalBytes = n * sizeof(uint16_t);

    _rec.gotThermal = false;
    _rec.directWroteThermal = false;
    _rec.directThermalDst = nullptr;
    _rec.directThermalCap = 0;

    uint32_t slot = proto::kSensorRingSlotNone;
    uint8_t *slotBase = nullptr;
    if (thermalBytes > 0 && this->EnsureSensorPool(_rec, thermalBytes))
    {
      slotBase = _rec.bufferWriter.BeginWrite(slot);
      if (slotBase)
      {
        _rec.directThermalDst = reinterpret_cast<uint16_t *>(slotBase);
        _rec.directThermalCap = n;
      }
    }

    _rec.thermalCam->Render();
    _rec.thermalCam->PostRender();

    _rec.directThermalDst = nullptr;
    _rec.directThermalCap = 0;

    uint64_t seq = 0;
    if (slotBase)
      seq = _rec.bufferWriter.EndWrite(slot);

    v.width = w;
    v.height = h;
    v.pixelFormat = static_cast<uint32_t>(gz::rendering::PF_L16);
    if (_rec.gotThermal)
    {
      if (slotBase && seq > 0 && _rec.directWroteThermal)
      {
        v.thermalBuf = _rec.bufferWriter.MakeDescriptor(
            slot, seq, 0u, thermalBytes, w, h,
            w * static_cast<uint32_t>(sizeof(uint16_t)), v.pixelFormat);
        v.outputMask |= proto::kSensorOutThermal;
      }
      else if (!_rec.thermalBuf.empty())
      {
        v.thermalPtr = _rec.thermalBuf.data();
        v.thermalCount = _rec.thermalBuf.size();
        v.outputMask |= proto::kSensorOutThermal;
      }
    }
  }
  else if (_rec.spec.kind == proto::SensorKind::SegmentationCamera &&
           _rec.segCam)
  {
    const uint32_t w = _rec.segCam->ImageWidth();
    const uint32_t h = _rec.segCam->ImageHeight();
    const size_t n = static_cast<size_t>(w) * h;
    const uint64_t semOff = 0u;
    const uint64_t semBytes = n * sizeof(uint32_t);
    const uint64_t rgbOff = proto::AlignSensorPlaneOffset(semBytes);
    const uint64_t rgbBytes = n * 3u;
    const uint64_t neededSlotBytes = rgbOff + rgbBytes;

    _rec.gotSeg = false;
    _rec.directWroteSemantic = false;
    _rec.directWroteRgb = false;
    _rec.directSemanticDst = nullptr;
    _rec.directSemanticCap = 0;
    _rec.directRgbDst = nullptr;
    _rec.directRgbCap = 0;

    uint32_t slot = proto::kSensorRingSlotNone;
    uint8_t *slotBase = nullptr;
    if (neededSlotBytes > 0 && this->EnsureSensorPool(_rec, neededSlotBytes))
    {
      slotBase = _rec.bufferWriter.BeginWrite(slot);
      if (slotBase)
      {
        _rec.directSemanticDst =
            reinterpret_cast<uint32_t *>(slotBase + semOff);
        _rec.directSemanticCap = n;
        _rec.directRgbDst = slotBase + rgbOff;
        _rec.directRgbCap = static_cast<size_t>(rgbBytes);
      }
    }

    _rec.segCam->Render();
    _rec.segCam->PostRender();

    _rec.directSemanticDst = nullptr;
    _rec.directSemanticCap = 0;
    _rec.directRgbDst = nullptr;
    _rec.directRgbCap = 0;

    uint64_t seq = 0;
    if (slotBase)
      seq = _rec.bufferWriter.EndWrite(slot);

    v.width = w;
    v.height = h;
    v.pixelFormat = static_cast<uint32_t>(gz::rendering::PF_R8G8B8);
    if (_rec.gotSeg)
    {
      if (slotBase && seq > 0 && _rec.directWroteSemantic)
      {
        v.semanticBuf = _rec.bufferWriter.MakeDescriptor(
            slot, seq, semOff, semBytes, w, h,
            w * static_cast<uint32_t>(sizeof(uint32_t)), 0u);
        v.outputMask |= proto::kSensorOutSemanticId;
      }
      else if (!_rec.semanticBuf.empty())
      {
        v.semanticPtr = _rec.semanticBuf.data();
        v.semanticCount = _rec.semanticBuf.size();
        v.outputMask |= proto::kSensorOutSemanticId;
      }

      if (slotBase && seq > 0 && _rec.directWroteRgb)
      {
        v.rgbBuf = _rec.bufferWriter.MakeDescriptor(
            slot, seq, rgbOff, rgbBytes, w, h, w * 3u, v.pixelFormat);
        v.outputMask |= proto::kSensorOutRgb;
      }
      else if (!_rec.segRgbBuf.empty())
      {
        v.rgbPtr = _rec.segRgbBuf.data();
        v.rgbBytes = _rec.segRgbBuf.size();
        v.outputMask |= proto::kSensorOutRgb;
      }
    }
  }

  const auto t1 = Clock::now();
  v.renderMs = std::chrono::duration<float, std::milli>(t1 - t0).count();
  return v;
}

proto::SensorResultItem RemoteOgre2Server::ExecuteSensorRender(
    SensorRecord &_rec,
    const proto::SensorTriggerItem &_trig)
{
  auto v = this->ExecuteSensorRenderZeroCopy(_rec, _trig);
  proto::SensorResultItem res;
  res.sensor_id = v.sensorId;
  res.kind = v.kind;
  res.width = v.width;
  res.height = v.height;
  res.output_mask = v.outputMask;
  res.pixel_format = v.pixelFormat;
  res.render_ms = v.renderMs;
  if (v.rgbPtr && v.rgbBytes > 0)
    res.rgb_data.assign(v.rgbPtr, v.rgbPtr + v.rgbBytes);
  if (v.depthPtr && v.depthCount > 0)
    res.depth_data.assign(v.depthPtr, v.depthPtr + v.depthCount);
  if (v.intensityPtr && v.intensityCount > 0)
    res.intensity_data.assign(v.intensityPtr, v.intensityPtr + v.intensityCount);
  if (v.semanticPtr && v.semanticCount > 0)
    res.semantic_id_data.assign(v.semanticPtr, v.semanticPtr + v.semanticCount);
  if (v.thermalPtr && v.thermalCount > 0)
    res.thermal_data.assign(v.thermalPtr, v.thermalPtr + v.thermalCount);
  res.rgb_buf = v.rgbBuf;
  res.depth_buf = v.depthBuf;
  res.intensity_buf = v.intensityBuf;
  res.thermal_buf = v.thermalBuf;
  res.semantic_buf = v.semanticBuf;
  return res;
}

std::vector<uint8_t> RemoteOgre2Server::HandleViewportConfig(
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

  // Render an immediate frame into the new SHM ring so the consumer has a
  // ready slot as soon as ViewportConfigReply returns.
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

std::vector<uint8_t> RemoteOgre2Server::HandleAssetBlob(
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

proto::RendererSettings RemoteOgre2Server::BuildRendererSettings() const
{
  proto::RendererSettings s;
  s.quality_tier = static_cast<uint8_t>(proto::QualityTier::High);
  s.supported_features = proto::kFeatureShadows;
  s.enabled_features = this->shadowsEnabled_ ? proto::kFeatureShadows : 0u;
  s.exposure_ev = 0.0f;
  s.ibl_intensity = 1.0f;
  s.backend_name = "Ogre2";
  return s;
}

void RemoteOgre2Server::ApplyShadowsEnabled(bool _enabled)
{
  this->shadowsEnabled_ = _enabled;
  for (auto &[nsName, ns] : this->namespaces_)
  {
    for (auto &[lid, rec] : ns.lights)
    {
      if (rec.light)
      {
        rec.light->SetCastShadows(_enabled && rec.spec.cast_shadows);
      }
    }
  }
  this->sceneDirty_ = true;
}

std::vector<uint8_t> RemoteOgre2Server::HandleRendererSettings(
    const uint8_t *_data, size_t _len)
{
  proto::RendererSettingsRequest req;
  proto::RendererSettingsReply rep;
  if (!proto::Decode(_data, _len, req))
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
    case proto::RendererSettingsOp::SetFeatures:
      if ((req.feature_mask & proto::kFeatureShadows) != 0u)
      {
        const bool enableShadows =
            (req.feature_values & proto::kFeatureShadows) != 0u;
        this->ApplyShadowsEnabled(enableShadows);
      }
      rep.ok = 1;
      break;
    case proto::RendererSettingsOp::SetTier:
      // Ogre2 does not expose quality tiers (kFeatureQualityTiers unset);
      // preserve current settings and reply ok=1 so GUI controls remain synced.
      rep.ok = 1;
      break;
    case proto::RendererSettingsOp::ResetDefaults:
      this->ApplyShadowsEnabled(true);
      rep.ok = 1;
      break;
    default:
      rep.ok = 0;
      rep.error =
          "Unsupported RendererSettingsOp: " + std::to_string(req.op);
      break;
  }

  rep.current = this->BuildRendererSettings();
  if (this->opts_.verbose)
  {
    std::cerr << "[gz_remote_ogre2_server] RendererSettings op="
              << static_cast<int>(req.op)
              << " ok=" << static_cast<int>(rep.ok)
              << " shadows=" << (this->shadowsEnabled_ ? "on" : "off")
              << std::endl;
  }
  return proto::Encode(rep);
}

// ===========================================================================
// Scene Delta Processing & Dual Namespaces
// ===========================================================================

void RemoteOgre2Server::ApplyDeltaBatch(const proto::SceneDeltaBatch &_batch)
{
  if (!this->scene_)
    return;

  this->TouchClient(_batch.client_id);

  // Track monotonic (world_epoch, seq) per client and detect gaps cleanly.
  if (auto cit = this->clients_.find(_batch.client_id);
      cit != this->clients_.end())
  {
    auto &cs = cit->second;
    if (_batch.seq > 0)
    {
      if (cs.lastSeq > 0 && _batch.seq != cs.lastSeq + 1)
      {
        std::cerr << "[gz_remote_ogre2_server] Sequence gap for client_id="
                  << _batch.client_id << " ns='" << _batch.namespace_prefix
                  << "': expected=" << (cs.lastSeq + 1)
                  << " got=" << _batch.seq << std::endl;
      }
      if (_batch.seq > cs.lastSeq)
        cs.lastSeq = _batch.seq;
    }
    cs.lastEpoch = _batch.world_epoch;
  }

  std::string nsPrefix = _batch.namespace_prefix;
  if (nsPrefix.empty())
  {
    if (auto cit = this->clients_.find(_batch.client_id);
        cit != this->clients_.end())
    {
      nsPrefix = cit->second.namespacePrefix;
    }
    else
    {
      nsPrefix = "world";
    }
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
    }
  }

  NamespaceState &ns = this->GetOrCreateNamespace(nsPrefix);
  const auto assetRoots = this->AssetRootsForClient(_batch.client_id);

  if (_batch.has_scene_config && (isWorld || !this->authoritativePresent_))
  {
    this->ApplySceneConfig(_batch.scene_config);
    if (isWorld)
    {
      this->lastWorldSceneConfig_ = _batch.scene_config;
      this->hasWorldSceneConfig_ = true;
    }
  }

  // 1. Destroys first (clean removal before potential ID reuse)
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

  // 2. Materials before nodes/dynamic geoms that reference them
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
    auto targetParent = this->ResolveParentVisual(ns, node.parent_id);
    if (targetParent && it->second.visual->Parent() != targetParent)
    {
      if (auto oldParent = it->second.visual->Parent())
        oldParent->RemoveChild(it->second.visual);
      targetParent->AddChild(it->second.visual);
    }
    it->second.visual->SetLocalPose(FromWirePose(node.local_pose));
  }

  // 4. Transforms
  for (const auto &tf : _batch.transforms)
    this->ApplyTransform(ns, tf);

  // 5. Lights
  for (const auto &light : _batch.lights)
    this->UpsertLight(ns, light);

  // 6. Sensors
  for (const auto &sensor : _batch.sensors)
    this->UpsertSensor(ns, _batch.client_id, sensor);

  // 7. Dynamic overlay geometries
  for (const auto &dg : _batch.dynamic_geoms)
    this->UpsertDynamicGeom(ns, dg);

  // 8. Visual flags overrides (works across gui/* and world/*)
  for (const auto &vf : _batch.visual_flags)
    this->ApplyVisualFlags(ns, vf);

  this->sceneDirty_ = true;
}

void RemoteOgre2Server::ClearNamespace(const std::string &_nsPrefix)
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
  this->sceneDirty_ = true;
}

void RemoteOgre2Server::ApplySceneConfig(const proto::SceneConfigDelta &_cfg)
{
  if (!this->scene_)
    return;
  if (_cfg.has_ambient)
  {
    this->scene_->SetAmbientLight(_cfg.ambient[0], _cfg.ambient[1],
                                  _cfg.ambient[2], _cfg.ambient[3]);
  }
  if (_cfg.has_background)
  {
    this->scene_->SetBackgroundColor(_cfg.background[0], _cfg.background[1],
                                     _cfg.background[2], _cfg.background[3]);
  }
  if (_cfg.has_sky)
  {
    this->scene_->SetSkyEnabled(_cfg.sky_enabled != 0);
  }
}

void RemoteOgre2Server::UpsertMaterial(
    NamespaceState &_ns,
    const proto::MaterialUpsert &_m,
    const std::vector<std::string> &_assetRoots)
{
  if (_m.material_id == 0 || !this->scene_)
    return;

  if (auto it = _ns.materials.find(_m.material_id); it != _ns.materials.end())
  {
    if (it->second.ogreMat)
      this->scene_->DestroyMaterial(it->second.ogreMat);
    _ns.materials.erase(it);
  }

  MaterialRecord rec;
  rec.spec = _m;
  rec.ogreMat = this->BuildOgreMaterial(_m, _assetRoots);
  if (rec.ogreMat)
  {
    _ns.materials[_m.material_id] = std::move(rec);
  }
}

gz::rendering::MaterialPtr RemoteOgre2Server::BuildOgreMaterial(
    const proto::MaterialUpsert &_m,
    const std::vector<std::string> &_assetRoots)
{
  auto mat = this->scene_->CreateMaterial();
  if (!mat)
    return nullptr;

  mat->SetAmbient(_m.ambient[0], _m.ambient[1], _m.ambient[2], _m.ambient[3]);
  mat->SetDiffuse(_m.diffuse[0], _m.diffuse[1], _m.diffuse[2], _m.diffuse[3]);
  mat->SetSpecular(_m.specular[0], _m.specular[1], _m.specular[2],
                   _m.specular[3]);
  mat->SetEmissive(_m.emissive[0], _m.emissive[1], _m.emissive[2],
                   _m.emissive[3]);
  mat->SetShininess(_m.shininess);
  mat->SetRoughness(std::clamp(_m.roughness, 0.04f, 1.0f));
  mat->SetMetalness(std::clamp(_m.metallic, 0.0f, 1.0f));
  mat->SetLightingEnabled(_m.lighting_enabled);
  mat->SetDepthCheckEnabled(_m.depth_check_enabled);
  mat->SetDepthWriteEnabled(_m.depth_write_enabled);
  mat->SetCastShadows(_m.cast_shadows);
  mat->SetReceiveShadows(_m.receive_shadows);
  if (_m.render_order != 0.0f)
    mat->SetRenderOrder(_m.render_order);

  double transp = std::clamp(static_cast<double>(_m.transparency), 0.0, 1.0);
  if (_m.alpha_mode == proto::AlphaMode::Blend && _m.diffuse[3] < 0.995f)
  {
    transp = std::max(transp,
                      std::clamp(1.0 - static_cast<double>(_m.diffuse[3]),
                                 0.0, 1.0));
  }
  if (transp > 0.001)
    mat->SetTransparency(transp);

  if (!_m.albedo_map.Empty())
  {
    const std::string p = this->ResolveAssetUri(_m.albedo_map, _assetRoots);
    if (!p.empty())
    {
      mat->SetTexture(p);
      if (_m.alpha_mode == proto::AlphaMode::Mask)
        mat->SetAlphaFromTexture(true, _m.alpha_cutoff, _m.double_sided);
      else if (_m.double_sided)
        mat->SetAlphaFromTexture(false, 0.5, true);
    }
  }
  else if (_m.double_sided)
  {
    mat->SetAlphaFromTexture(false, 0.5, true);
  }

  if (!_m.normal_map.Empty())
  {
    const std::string p = this->ResolveAssetUri(_m.normal_map, _assetRoots);
    if (!p.empty())
      mat->SetNormalMap(p);
  }
  if (!_m.roughness_map.Empty())
  {
    const std::string p = this->ResolveAssetUri(_m.roughness_map, _assetRoots);
    if (!p.empty())
      mat->SetRoughnessMap(p);
  }
  if (!_m.metalness_map.Empty())
  {
    const std::string p = this->ResolveAssetUri(_m.metalness_map, _assetRoots);
    if (!p.empty())
      mat->SetMetalnessMap(p);
  }
  if (!_m.emissive_map.Empty())
  {
    const std::string p = this->ResolveAssetUri(_m.emissive_map, _assetRoots);
    if (!p.empty())
      mat->SetEmissiveMap(p);
  }
  if (!_m.light_map.Empty())
  {
    const std::string p = this->ResolveAssetUri(_m.light_map, _assetRoots);
    if (!p.empty())
      mat->SetLightMap(p);
  }

  return mat;
}

void RemoteOgre2Server::UpsertNode(
    NamespaceState &_ns,
    const proto::NodeUpsert &_n,
    const std::vector<std::string> &_assetRoots)
{
  if (_n.node_id == 0 || !this->scene_)
    return;

  // Replace existing node cleanly if re-upserted (preserving children if any)
  std::vector<gz::rendering::NodePtr> detachedChildren;
  if (auto it = _ns.nodes.find(_n.node_id); it != _ns.nodes.end())
  {
    if (it->second.visual)
    {
      while (it->second.visual->ChildCount() > 0)
      {
        auto ch = it->second.visual->ChildByIndex(0);
        it->second.visual->RemoveChild(ch);
        detachedChildren.push_back(ch);
      }
    }
    this->DestroyNode(_ns, _n.node_id);
  }

  const std::string ogreName = _ns.prefix + "/node_" +
                               std::to_string(_n.node_id) + "_" +
                               std::to_string(this->nextOgreUid_++);
  auto vis = this->scene_->CreateVisual(ogreName);
  if (!vis)
    return;

  // Attach geometry if requested
  gz::rendering::GeometryPtr geom;
  gz::math::Vector3d geomScale(1.0, 1.0, 1.0);

  switch (_n.geom_kind)
  {
    case proto::GeometryKind::None:
      break;
    case proto::GeometryKind::Box:
      geom = this->scene_->CreateBox();
      if (_n.geom_params[0] > 0.0f && _n.geom_params[1] > 0.0f &&
          _n.geom_params[2] > 0.0f)
      {
        geomScale.Set(_n.geom_params[0], _n.geom_params[1], _n.geom_params[2]);
      }
      break;
    case proto::GeometryKind::Sphere:
      geom = this->scene_->CreateSphere();
      if (_n.geom_params[0] > 0.0f)
      {
        const double s = _n.geom_params[0];
        geomScale.Set(s, s, s);
      }
      break;
    case proto::GeometryKind::Cylinder:
      geom = this->scene_->CreateCylinder();
      if (_n.geom_params[0] > 0.0f && _n.geom_params[1] > 0.0f)
      {
        geomScale.Set(_n.geom_params[0], _n.geom_params[0], _n.geom_params[1]);
      }
      break;
    case proto::GeometryKind::Capsule:
    {
      auto cap = this->scene_->CreateCapsule();
      if (cap)
      {
        if (_n.geom_params[0] > 0.0f) cap->SetRadius(_n.geom_params[0]);
        if (_n.geom_params[1] > 0.0f) cap->SetLength(_n.geom_params[1]);
        geom = cap;
      }
      break;
    }
    case proto::GeometryKind::Cone:
      geom = this->scene_->CreateCone();
      if (_n.geom_params[0] > 0.0f && _n.geom_params[1] > 0.0f)
      {
        geomScale.Set(_n.geom_params[0], _n.geom_params[0], _n.geom_params[1]);
      }
      break;
    case proto::GeometryKind::Plane:
      geom = this->scene_->CreatePlane();
      if (_n.geom_params[0] > 0.0f && _n.geom_params[1] > 0.0f)
      {
        geomScale.Set(_n.geom_params[0], _n.geom_params[1], 1.0);
      }
      break;
    case proto::GeometryKind::MeshUri:
    {
      const std::string resolved =
          this->ResolveAssetUri(_n.mesh_asset, _assetRoots);
      if (!resolved.empty())
      {
        const gz::common::Mesh *mesh =
            gz::common::MeshManager::Instance()->Load(resolved);
        if (mesh)
        {
          gz::rendering::MeshDescriptor desc;
          desc.meshName = resolved;
          desc.mesh = mesh;
          desc.subMeshName = _n.mesh_asset.submesh_name;
          desc.centerSubMesh = _n.mesh_asset.center_submesh;
          geom = this->scene_->CreateMesh(desc);
        }
        else if (this->opts_.verbose)
        {
          std::cerr << "[gz_remote_ogre2_server] Failed to load mesh URI: "
                    << resolved << std::endl;
        }
      }
      else if (this->opts_.verbose)
      {
        std::cerr << "[gz_remote_ogre2_server] Could not resolve mesh URI: '"
                  << _n.mesh_asset.uri << "'" << std::endl;
      }
      break;
    }
    case proto::GeometryKind::MeshInline:
    {
      if (_n.has_inline_mesh && !_n.inline_mesh.positions.empty())
      {
        const uint64_t mid = _n.inline_mesh.mesh_id != 0
                                 ? _n.inline_mesh.mesh_id
                                 : (0x8000000000000000ull | this->nextOgreUid_++);
        std::string meshName;
        const gz::common::Mesh *meshPtr = nullptr;

        if (auto mit = this->inlineMeshNames_.find(mid);
            mit != this->inlineMeshNames_.end())
        {
          meshName = mit->second;
          meshPtr = gz::common::MeshManager::Instance()->MeshByName(meshName);
        }

        if (!meshPtr)
        {
          meshName = "remote_inline_mesh_" + std::to_string(mid) + "_" +
                     std::to_string(this->nextOgreUid_++);
          gz::common::Mesh *created =
              gz::common::MeshManager::Instance()->CreateMesh(meshName);
          if (created)
          {
            gz::common::SubMesh sub;
            sub.SetName(meshName + "_sub0");
            sub.SetPrimitiveType(gz::common::SubMesh::TRIANGLES);

            const size_t vcount = _n.inline_mesh.positions.size() / 3u;
            const bool hasNorm = _n.inline_mesh.normals.size() >= vcount * 3u;
            const bool hasUv = _n.inline_mesh.uvs.size() >= vcount * 2u;

            for (size_t i = 0; i < vcount; ++i)
            {
              sub.AddVertex(_n.inline_mesh.positions[i * 3 + 0],
                            _n.inline_mesh.positions[i * 3 + 1],
                            _n.inline_mesh.positions[i * 3 + 2]);
              if (hasNorm)
              {
                sub.AddNormal(_n.inline_mesh.normals[i * 3 + 0],
                              _n.inline_mesh.normals[i * 3 + 1],
                              _n.inline_mesh.normals[i * 3 + 2]);
              }
              if (hasUv)
              {
                sub.AddTexCoord(_n.inline_mesh.uvs[i * 2 + 0],
                                _n.inline_mesh.uvs[i * 2 + 1]);
              }
            }
            if (!_n.inline_mesh.indices.empty())
            {
              for (uint32_t idx : _n.inline_mesh.indices)
                sub.AddIndex(idx);
            }
            else
            {
              for (size_t i = 0; i < vcount; ++i)
                sub.AddIndex(static_cast<unsigned int>(i));
            }
            if (!hasNorm)
              sub.RecalculateNormals();

            created->AddSubMesh(sub);
            this->inlineMeshNames_[mid] = meshName;
            meshPtr = created;
          }
        }

        if (meshPtr)
        {
          gz::rendering::MeshDescriptor desc;
          desc.meshName = meshName;
          desc.mesh = meshPtr;
          geom = this->scene_->CreateMesh(desc);
        }
      }
      break;
    }
    case proto::GeometryKind::Text:
    {
      auto txt = this->scene_->CreateText();
      if (txt)
      {
        txt->SetTextString(_n.text_value);
        if (_n.geom_params[0] > 0.0f)
          txt->SetCharHeight(_n.geom_params[0]);
        geom = txt;
      }
      break;
    }
    case proto::GeometryKind::Heightmap:
    default:
      break;
  }

  if (geom)
    vis->AddGeometry(geom);

  // Set user-data for Sensors (ThermalCamera temperature, Segmentation label,
  // and Gazebo entity ID).
  if (_n.entity_id != 0)
    vis->SetUserData("gazebo-entity", _n.entity_id);
  if (_n.label != 0)
    vis->SetUserData("label", static_cast<int>(_n.label));
  if (_n.has_temperature)
    vis->SetUserData("temperature", _n.temperature);

  vis->SetLocalPose(FromWirePose(_n.local_pose));
  vis->SetLocalScale(gz::math::Vector3d(
      _n.local_scale.x * geomScale.X(),
      _n.local_scale.y * geomScale.Y(),
      _n.local_scale.z * geomScale.Z()));
  vis->SetVisibilityFlags(_n.visibility_flags);
  vis->SetVisible(_n.visible);
  vis->SetWireframe(_n.wireframe);

  NodeRecord rec;
  rec.spec = _n;
  rec.namespacePrefix = _ns.prefix;
  rec.visual = vis;
  rec.ogreVisualId = vis->Id();

  if (_n.material_id != 0)
  {
    if (auto mat = this->ResolveMaterial(_ns, _n.material_id))
    {
      vis->SetMaterial(mat, true);
      rec.origMaterial = mat;
      rec.hasCustomMaterial = true;
    }
  }
  else if (geom && _n.geom_kind != proto::GeometryKind::MeshUri &&
           _n.geom_kind != proto::GeometryKind::Text)
  {
    // Give untextured primitive geometries a clean default PBS material so
    // shadows/lighting and transparency/depth overrides work reliably.
    auto defMat = this->scene_->CreateMaterial();
    if (defMat)
    {
      defMat->SetAmbient(0.5, 0.5, 0.5, 1.0);
      defMat->SetDiffuse(0.7, 0.7, 0.7, 1.0);
      defMat->SetRoughness(0.5f);
      defMat->SetMetalness(0.0f);
      vis->SetMaterial(defMat, true);
      this->scene_->DestroyMaterial(defMat);
    }
  }

  if (!_n.depth_check_enabled || _n.transparency > 0.001f || !_n.cast_shadows)
  {
    this->ApplyMaterialVisualOverrides(
        rec,
        !_n.depth_check_enabled, _n.depth_check_enabled,
        _n.transparency > 0.001f, _n.transparency,
        !_n.cast_shadows, _n.cast_shadows);
  }

  // Re-attach any children that were previously parented under this node
  for (auto &ch : detachedChildren)
    vis->AddChild(ch);

  // Attach to parent (may be finalized again in pass 2 of ApplyDeltaBatch)
  if (auto parent = this->ResolveParentVisual(_ns, _n.parent_id))
    parent->AddChild(vis);

  this->ogreVisualReverse_[rec.ogreVisualId] =
      VisualReverseInfo{_ns.prefix, _n.node_id, _n.entity_id, _n.name};
  if (_n.entity_id != 0)
  {
    auto &vec = _ns.entityToNodes[_n.entity_id];
    if (std::find(vec.begin(), vec.end(), _n.node_id) == vec.end())
      vec.push_back(_n.node_id);
  }

  _ns.nodes[_n.node_id] = std::move(rec);
}

void RemoteOgre2Server::ApplyTransform(
    NamespaceState &_ns, const proto::TransformUpdate &_t)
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
    {
      rec.spec.parent_id = _t.parent_id;
      if (rec.visual)
      {
        auto newParent = this->ResolveParentVisual(_ns, _t.parent_id);
        if (newParent && rec.visual->Parent() != newParent)
        {
          if (auto oldParent = rec.visual->Parent())
            oldParent->RemoveChild(rec.visual);
          newParent->AddChild(rec.visual);
        }
      }
    }
    if (rec.visual)
    {
      rec.visual->SetLocalPose(pose);
      gz::math::Vector3d geomScale(1.0, 1.0, 1.0);
      if (rec.spec.geom_kind == proto::GeometryKind::Box &&
          rec.spec.geom_params[0] > 0.0f && rec.spec.geom_params[1] > 0.0f &&
          rec.spec.geom_params[2] > 0.0f)
      {
        geomScale.Set(rec.spec.geom_params[0], rec.spec.geom_params[1],
                      rec.spec.geom_params[2]);
      }
      else if (rec.spec.geom_kind == proto::GeometryKind::Sphere &&
               rec.spec.geom_params[0] > 0.0f)
      {
        geomScale.Set(rec.spec.geom_params[0], rec.spec.geom_params[0],
                      rec.spec.geom_params[0]);
      }
      else if ((rec.spec.geom_kind == proto::GeometryKind::Cylinder ||
                rec.spec.geom_kind == proto::GeometryKind::Cone) &&
               rec.spec.geom_params[0] > 0.0f &&
               rec.spec.geom_params[1] > 0.0f)
      {
        geomScale.Set(rec.spec.geom_params[0], rec.spec.geom_params[0],
                      rec.spec.geom_params[1]);
      }
      else if (rec.spec.geom_kind == proto::GeometryKind::Plane &&
               rec.spec.geom_params[0] > 0.0f &&
               rec.spec.geom_params[1] > 0.0f)
      {
        geomScale.Set(rec.spec.geom_params[0], rec.spec.geom_params[1], 1.0);
      }
      rec.visual->SetLocalScale(gz::math::Vector3d(
          scale.X() * geomScale.X(),
          scale.Y() * geomScale.Y(),
          scale.Z() * geomScale.Z()));
    }
    return;
  }

  if (auto lit = _ns.lights.find(_t.node_id); lit != _ns.lights.end())
  {
    lit->second.spec.local_pose = _t.local_pose;
    if (lit->second.light)
    {
      if (_t.reparent)
      {
        lit->second.spec.parent_id = _t.parent_id;
        auto newParent = this->ResolveParentVisual(_ns, _t.parent_id);
        if (newParent && lit->second.light->Parent() != newParent)
        {
          if (auto oldParent = lit->second.light->Parent())
            oldParent->RemoveChild(lit->second.light);
          newParent->AddChild(lit->second.light);
        }
      }
      lit->second.light->SetLocalPose(pose);
    }
    return;
  }

  if (auto sit = _ns.sensors.find(_t.node_id);
      sit != _ns.sensors.end() && sit->second)
  {
    auto &rec = *sit->second;
    rec.spec.local_pose = _t.local_pose;
    if (rec.cam) rec.cam->SetLocalPose(pose);
    if (rec.depthCam) rec.depthCam->SetLocalPose(pose);
    if (rec.gpuRays) rec.gpuRays->SetLocalPose(pose);
    if (rec.thermalCam) rec.thermalCam->SetLocalPose(pose);
    if (rec.segCam) rec.segCam->SetLocalPose(pose);
    return;
  }

  // Also check if this node_id matches an active viewport camera in this ns
  for (auto &[key, vp] : this->viewports_)
  {
    if (vp && vp->namespacePrefix == _ns.prefix &&
        vp->cameraId == _t.node_id && vp->cam)
    {
      vp->cam->SetLocalPose(pose);
      vp->config.camera_pose = _t.local_pose;
    }
  }
}

void RemoteOgre2Server::UpsertLight(
    NamespaceState &_ns, const proto::LightUpsert &_l)
{
  if (_l.light_id == 0 || !this->scene_)
    return;

  this->DestroyLight(_ns, _l.light_id);

  const std::string name = _ns.prefix + "/light_" +
                           std::to_string(_l.light_id) + "_" +
                           std::to_string(this->nextOgreUid_++);
  gz::rendering::LightPtr light;
  const gz::math::Vector3d dir(_l.direction.x, _l.direction.y, _l.direction.z);

  switch (_l.kind)
  {
    case proto::LightKind::Directional:
    {
      auto dl = this->scene_->CreateDirectionalLight(name);
      if (dl)
      {
        dl->SetDirection(dir);
        light = dl;
      }
      break;
    }
    case proto::LightKind::Spot:
    {
      auto sl = this->scene_->CreateSpotLight(name);
      if (sl)
      {
        sl->SetDirection(dir);
        sl->SetInnerAngle(_l.spot_inner_angle);
        sl->SetOuterAngle(_l.spot_outer_angle);
        sl->SetFalloff(_l.spot_falloff);
        light = sl;
      }
      break;
    }
    case proto::LightKind::Point:
    case proto::LightKind::RectArea:
    case proto::LightKind::DiskArea:
    case proto::LightKind::SphereArea:
    default:
      // Ogre2 approximates area lights as point lights
      light = this->scene_->CreatePointLight(name);
      break;
  }

  if (!light)
    return;

  light->SetLocalPose(FromWirePose(_l.local_pose));
  light->SetDiffuseColor(_l.diffuse[0], _l.diffuse[1], _l.diffuse[2]);
  light->SetSpecularColor(_l.specular[0], _l.specular[1], _l.specular[2]);
  light->SetIntensity(_l.intensity);
  light->SetAttenuationRange(_l.range);
  light->SetAttenuationConstant(_l.atten_constant);
  light->SetAttenuationLinear(_l.atten_linear);
  light->SetAttenuationQuadratic(_l.atten_quadratic);
  light->SetCastShadows(this->shadowsEnabled_ && _l.cast_shadows);

  if (auto parent = this->ResolveParentVisual(_ns, _l.parent_id))
    parent->AddChild(light);

  LightRecord rec;
  rec.spec = _l;
  rec.light = light;
  _ns.lights[_l.light_id] = std::move(rec);
}

void RemoteOgre2Server::UpsertSensor(
    NamespaceState &_ns,
    uint64_t _clientId,
    const proto::SensorUpsert &_s)
{
  if (_s.sensor_id == 0 || !this->scene_)
    return;

  // Update pose/config in place if kind & dimensions are unchanged
  if (auto it = _ns.sensors.find(_s.sensor_id);
      it != _ns.sensors.end() && it->second)
  {
    auto &existing = *it->second;
    const bool sameDims =
        (existing.spec.kind == _s.kind) &&
        (existing.spec.width == _s.width) &&
        (existing.spec.height == _s.height) &&
        (existing.spec.h_count == _s.h_count) &&
        (existing.spec.v_count == _s.v_count);
    if (sameDims)
    {
      existing.spec = _s;
      const auto pose = FromWirePose(_s.local_pose);
      if (existing.cam)
      {
        existing.cam->SetLocalPose(pose);
        if (_s.hfov > 0.01) existing.cam->SetHFOV(_s.hfov);
        if (_s.near_clip > 0.0) existing.cam->SetNearClipPlane(_s.near_clip);
        if (_s.far_clip > 0.0) existing.cam->SetFarClipPlane(_s.far_clip);
        existing.cam->SetVisibilityMask(_s.visibility_mask);
        existing.cam->SetProjectionType(
            _s.is_orthographic ? gz::rendering::CPT_ORTHOGRAPHIC
                               : gz::rendering::CPT_PERSPECTIVE);
      }
      if (existing.depthCam) existing.depthCam->SetLocalPose(pose);
      if (existing.gpuRays) existing.gpuRays->SetLocalPose(pose);
      if (existing.thermalCam) existing.thermalCam->SetLocalPose(pose);
      if (existing.segCam) existing.segCam->SetLocalPose(pose);
      return;
    }
    this->DestroySensor(_ns, _s.sensor_id);
  }

  auto rec = std::make_unique<SensorRecord>();
  rec->spec = _s;
  rec->namespacePrefix = _ns.prefix;

  const auto pose = FromWirePose(_s.local_pose);
  const auto parent = this->ResolveParentVisual(_ns, _s.parent_id);
  const std::string name = _ns.prefix + "/sensor_" +
                           std::to_string(_s.sensor_id) + "_" +
                           std::to_string(this->nextOgreUid_++);
  const uint32_t w = std::max(1u, _s.width);
  const uint32_t h = std::max(1u, _s.height);
  const double nearC = (_s.near_clip > 0.0) ? _s.near_clip : 0.05;
  const double farC = (_s.far_clip > nearC) ? _s.far_clip : 100.0;
  const double hfov = (_s.hfov > 0.01 && _s.hfov < 3.13) ? _s.hfov : 1.0472;

  if (_s.kind == proto::SensorKind::Camera)
  {
    // If a viewport camera was already created via ViewportConfig for the same
    // (clientId, sensor_id), share it cleanly.
    const ViewportKey vkey{_clientId, _s.sensor_id};
    if (auto vit = this->viewports_.find(vkey);
        vit != this->viewports_.end() && vit->second && vit->second->cam)
    {
      rec->cam = vit->second->cam;
      vit->second->ownsCam = false;
    }
    else
    {
      rec->cam = this->scene_->CreateCamera(name);
      if (!rec->cam)
        return;
      rec->cam->SetImageWidth(w);
      rec->cam->SetImageHeight(h);
      rec->cam->SetAspectRatio(static_cast<double>(w) / static_cast<double>(h));
      rec->cam->SetHFOV(hfov);
      rec->cam->SetNearClipPlane(nearC);
      rec->cam->SetFarClipPlane(farC);
      rec->cam->SetVisibilityMask(_s.visibility_mask);
      rec->cam->SetProjectionType(
          _s.is_orthographic ? gz::rendering::CPT_ORTHOGRAPHIC
                             : gz::rendering::CPT_PERSPECTIVE);
      if (_s.is_viewport)
      {
        rec->cam->SetImageFormat(gz::rendering::PF_R8G8B8A8);
        rec->cam->SetAntiAliasing(4);
      }
      else if (_s.pixel_format > 0 &&
               _s.pixel_format <
                   static_cast<uint32_t>(gz::rendering::PF_COUNT))
      {
        rec->cam->SetImageFormat(
            static_cast<gz::rendering::PixelFormat>(_s.pixel_format));
      }
      else
      {
        rec->cam->SetImageFormat(
            (_s.output_mask & proto::kSensorOutRgba)
                ? gz::rendering::PF_R8G8B8A8
                : gz::rendering::PF_R8G8B8);
      }
      if (parent)
        parent->AddChild(rec->cam);
    }
    rec->cam->SetLocalPose(pose);
  }
  else if (_s.kind == proto::SensorKind::DepthCamera ||
           _s.kind == proto::SensorKind::RgbdCamera)
  {
    auto cam = this->scene_->CreateDepthCamera(name);
    if (!cam)
      return;
    const double dNear = (_s.depth_near > 0.0) ? _s.depth_near : nearC;
    const double dFar = (_s.depth_far > dNear) ? _s.depth_far : farC;
    cam->SetImageWidth(w);
    cam->SetImageHeight(h);
    cam->SetAspectRatio(static_cast<double>(w) / static_cast<double>(h));
    cam->SetHFOV(hfov);
    cam->SetNearClipPlane(dNear);
    cam->SetFarClipPlane(dFar);
    cam->SetVisibilityMask(_s.visibility_mask);
    cam->CreateDepthTexture();
    cam->SetLocalPose(pose);
    if (parent)
      parent->AddChild(cam);

    SensorRecord *raw = rec.get();
    rec->depthConn = cam->ConnectNewDepthFrame(
        [this, raw](const float *_scan, unsigned int _w, unsigned int _h,
                    unsigned int /*_ch*/, const std::string & /*_fmt*/) {
          const auto t0 = this->prof_.enabled ? Clock::now() : Clock::time_point{};
          const size_t n = static_cast<size_t>(_w) * _h;
          if (raw->directDepthDst && n <= raw->directDepthCap)
          {
            std::memcpy(raw->directDepthDst, _scan, n * sizeof(float));
            raw->directWroteDepth = true;
          }
          else
          {
            raw->depthBuf.resize(n);
            std::memcpy(raw->depthBuf.data(), _scan, n * sizeof(float));
          }
          raw->gotDepth = true;
          if (this->prof_.enabled)
            this->prof_.sumRgbdDepthCbUs +=
                std::chrono::duration<double, std::micro>(Clock::now() - t0).count();
        });

    rec->depthCam = cam;
    const bool wantRgb =
        (_s.kind == proto::SensorKind::RgbdCamera) ||
        ((_s.output_mask & (proto::kSensorOutRgb | proto::kSensorOutRgba)) != 0);
    if (wantRgb)
    {
      this->AttachDepthRgbCallback(*rec);
    }
  }
  else if (_s.kind == proto::SensorKind::GpuRays)
  {
    auto rays = this->scene_->CreateGpuRays(name);
    if (!rays)
      return;
    const uint32_t hc = std::max(1u, _s.h_count > 0 ? _s.h_count : w);
    const uint32_t vc = std::max(1u, _s.v_count > 0 ? _s.v_count : h);
    const double rMin = (_s.range_min > 0.0) ? _s.range_min : nearC;
    const double rMax = (_s.range_max > rMin) ? _s.range_max : farC;

    rays->SetNearClipPlane(rMin);
    rays->SetFarClipPlane(rMax);
    rays->SetClamp(false);
    rays->SetAngleMin(_s.h_angle_min);
    rays->SetAngleMax(_s.h_angle_max);
    rays->SetVerticalAngleMin(_s.v_angle_min);
    rays->SetVerticalAngleMax(_s.v_angle_max);
    rays->SetRayCount(static_cast<int>(hc));
    rays->SetVerticalRayCount(static_cast<int>(vc));
    rays->SetVisibilityMask(_s.visibility_mask);
    rays->SetLocalPose(pose);
    if (parent)
      parent->AddChild(rays);

    SensorRecord *raw = rec.get();
    rec->raysConn = rays->ConnectNewGpuRaysFrame(
        [raw](const float *_scan, unsigned int _w, unsigned int _h,
              unsigned int _ch, const std::string & /*_fmt*/) {
          if (_ch < 2)
            return;
          const size_t n = static_cast<size_t>(_w) * _h;
          if (raw->directDepthDst && raw->directIntensityDst &&
              n <= raw->directDepthCap && n <= raw->directIntensityCap)
          {
            float *dDst = raw->directDepthDst;
            float *iDst = raw->directIntensityDst;
            for (size_t i = 0; i < n; ++i)
            {
              dDst[i] = _scan[i * _ch + 0];
              iDst[i] = _scan[i * _ch + 1];
            }
            raw->directWroteDepth = true;
            raw->directWroteIntensity = true;
          }
          else
          {
            raw->depthBuf.resize(n);
            raw->intensityBuf.resize(n);
            for (size_t i = 0; i < n; ++i)
            {
              raw->depthBuf[i] = _scan[i * _ch + 0];
              raw->intensityBuf[i] = _scan[i * _ch + 1];
            }
          }
          raw->gotRays = true;
        });
    rec->gpuRays = rays;
  }
  else if (_s.kind == proto::SensorKind::ThermalCamera)
  {
    auto cam = this->scene_->CreateThermalCamera(name);
    if (!cam)
      return;
    cam->SetImageWidth(w);
    cam->SetImageHeight(h);
    cam->SetAspectRatio(static_cast<double>(w) / static_cast<double>(h));
    cam->SetHFOV(hfov);
    cam->SetNearClipPlane(nearC);
    cam->SetFarClipPlane(farC);
    cam->SetVisibilityMask(_s.visibility_mask);
    cam->SetAmbientTemperature(_s.ambient_temp > 0.0f ? _s.ambient_temp : 295.0f);
    if (_s.thermal_min_temp > 0.0f)
      cam->SetMinTemperature(_s.thermal_min_temp);
    if (_s.thermal_max_temp > 0.0f)
      cam->SetMaxTemperature(_s.thermal_max_temp);
    if (_s.thermal_resolution > 0.0f)
      cam->SetLinearResolution(_s.thermal_resolution);
    cam->SetLocalPose(pose);
    if (parent)
      parent->AddChild(cam);

    SensorRecord *raw = rec.get();
    rec->thermalConn = cam->ConnectNewThermalFrame(
        [raw](const uint16_t *_scan, unsigned int _w, unsigned int _h,
              unsigned int /*_depth*/, const std::string & /*_fmt*/) {
          const size_t n = static_cast<size_t>(_w) * _h;
          if (raw->directThermalDst && n <= raw->directThermalCap)
          {
            std::memcpy(raw->directThermalDst, _scan, n * sizeof(uint16_t));
            raw->directWroteThermal = true;
          }
          else
          {
            raw->thermalBuf.resize(n);
            std::memcpy(raw->thermalBuf.data(), _scan, n * sizeof(uint16_t));
          }
          raw->gotThermal = true;
        });
    rec->thermalCam = cam;
  }
  else if (_s.kind == proto::SensorKind::SegmentationCamera)
  {
    auto cam = this->scene_->CreateSegmentationCamera(name);
    if (!cam)
      return;
    cam->SetImageWidth(w);
    cam->SetImageHeight(h);
    cam->SetAspectRatio(static_cast<double>(w) / static_cast<double>(h));
    cam->SetHFOV(hfov);
    cam->SetNearClipPlane(nearC);
    cam->SetFarClipPlane(farC);
    cam->SetVisibilityMask(_s.visibility_mask);
    const auto segType = (_s.segmentation_type == 1)
                             ? gz::rendering::SegmentationType::ST_PANOPTIC
                             : gz::rendering::SegmentationType::ST_SEMANTIC;
    cam->SetSegmentationType(segType);
    const bool colored =
        (_s.output_mask & proto::kSensorOutRgb) != 0 &&
        (_s.output_mask & proto::kSensorOutSemanticId) == 0;
    cam->EnableColoredMap(colored);
    cam->CreateSegmentationTexture();
    cam->SetLocalPose(pose);
    if (parent)
      parent->AddChild(cam);

    SensorRecord *raw = rec.get();
    const bool isPanoptic =
        (segType == gz::rendering::SegmentationType::ST_PANOPTIC);
    rec->segConn = cam->ConnectNewSegmentationFrame(
        [raw, isPanoptic](const uint8_t *_buf, unsigned int _w,
                          unsigned int _h, unsigned int _ch,
                          const std::string & /*_fmt*/) {
          if (_ch < 3)
            return;
          const size_t n = static_cast<size_t>(_w) * _h;
          if (raw->directRgbDst && n * 3u <= raw->directRgbCap)
          {
            if (_ch == 3u)
            {
              std::memcpy(raw->directRgbDst, _buf, n * 3u);
            }
            else
            {
              for (size_t i = 0; i < n; ++i)
              {
                raw->directRgbDst[i * 3u + 0u] = _buf[i * _ch + 0u];
                raw->directRgbDst[i * 3u + 1u] = _buf[i * _ch + 1u];
                raw->directRgbDst[i * 3u + 2u] = _buf[i * _ch + 2u];
              }
            }
            raw->directWroteRgb = true;
          }
          else
          {
            raw->segRgbBuf.assign(_buf, _buf + n * 3u);
          }

          uint32_t *semDst = nullptr;
          if (raw->directSemanticDst && n <= raw->directSemanticCap)
          {
            semDst = raw->directSemanticDst;
            raw->directWroteSemantic = true;
          }
          else
          {
            raw->semanticBuf.resize(n);
            semDst = raw->semanticBuf.data();
          }
          for (size_t i = 0; i < n; ++i)
          {
            const uint32_t c0 = _buf[i * _ch + 0];
            const uint32_t c1 = _buf[i * _ch + 1];
            const uint32_t c2 = _buf[i * _ch + 2];
            semDst[i] = isPanoptic ? ((c2 << 16) | (c1 << 8) | c0) : c2;
          }
          raw->gotSeg = true;
        });
    rec->segCam = cam;
  }

  _ns.sensors[_s.sensor_id] = std::move(rec);
}

void RemoteOgre2Server::UpsertDynamicGeom(
    NamespaceState &_ns, const proto::DynamicGeometryUpsert &_g)
{
  if (_g.geom_id == 0 || !this->scene_)
    return;

  auto it = _ns.dynamicGeoms.find(_g.geom_id);
  if (it == _ns.dynamicGeoms.end())
  {
    auto holder = this->scene_->CreateVisual(
        _ns.prefix + "/dyn_" + std::to_string(_g.geom_id) + "_" +
        std::to_string(this->nextOgreUid_++));
    auto marker = this->scene_->CreateMarker();
    if (!holder || !marker)
      return;

    // SetType MUST be called before AddGeometry so Ogre2Marker::OgreObject()
    // returns the underlying Ogre2DynamicRenderable instead of nullptr.
    marker->SetType(ToOgreMarkerType(_g.prim_type));
    holder->AddGeometry(marker);
    if (auto parent = this->ResolveParentVisual(_ns, _g.parent_visual_id))
    {
      parent->AddChild(holder);
      if (_g.parent_visual_id != 0)
      {
        holder->SetVisibilityFlags(parent->VisibilityFlags());
        if (auto pit = _ns.nodes.find(_g.parent_visual_id);
            pit != _ns.nodes.end() && !pit->second.spec.visible)
        {
          holder->SetVisible(false);
        }
      }
    }

    DynamicGeomRecord rec;
    rec.holderVisual = holder;
    rec.marker = marker;
    it = _ns.dynamicGeoms.emplace(_g.geom_id, std::move(rec)).first;
  }
  else
  {
    auto parent = this->ResolveParentVisual(_ns, _g.parent_visual_id);
    if (parent && it->second.holderVisual &&
        it->second.holderVisual->Parent() != parent)
    {
      if (auto oldParent = it->second.holderVisual->Parent())
        oldParent->RemoveChild(it->second.holderVisual);
      parent->AddChild(it->second.holderVisual);
    }
    it->second.marker->SetType(ToOgreMarkerType(_g.prim_type));
  }

  auto &rec = it->second;
  rec.spec = _g;

  rec.marker->SetSize(_g.line_width > 0.0f ? _g.line_width : 1.0);
  rec.marker->ClearPoints();

  const size_t vcount = _g.positions.size() / 3u;
  const bool hasColors = _g.colors.size() >= vcount * 4u;

  auto emitVert = [&](size_t _idx) {
    if (_idx >= vcount)
      return;
    const gz::math::Vector3d pt(_g.positions[_idx * 3 + 0],
                                _g.positions[_idx * 3 + 1],
                                _g.positions[_idx * 3 + 2]);
    gz::math::Color col(1.0f, 1.0f, 1.0f, 1.0f);
    if (hasColors)
    {
      col.Set(_g.colors[_idx * 4 + 0], _g.colors[_idx * 4 + 1],
              _g.colors[_idx * 4 + 2], _g.colors[_idx * 4 + 3]);
    }
    rec.marker->AddPoint(pt, col);
  };

  if (!_g.indices.empty())
  {
    for (uint32_t idx : _g.indices)
      emitVert(idx);
  }
  else
  {
    for (size_t i = 0; i < vcount; ++i)
      emitVert(i);
  }

  if (_g.material_id != 0)
  {
    if (auto mat = this->ResolveMaterial(_ns, _g.material_id))
    {
      rec.marker->SetMaterial(mat, true);
      rec.hasMaterial = true;
    }
  }
  else if (!rec.hasMaterial)
  {
    auto tmpMat = this->scene_->CreateMaterial();
    if (tmpMat)
    {
      tmpMat->SetLightingEnabled(false);
      tmpMat->SetCastShadows(false);
      tmpMat->SetReceiveShadows(false);
      tmpMat->SetAmbient(1.0, 1.0, 1.0, 1.0);
      tmpMat->SetDiffuse(1.0, 1.0, 1.0, 1.0);
      rec.marker->SetMaterial(tmpMat, true);
      this->scene_->DestroyMaterial(tmpMat);
      rec.hasMaterial = true;
    }
  }
}

void RemoteOgre2Server::ApplyMaterialVisualOverrides(
    NodeRecord &_rec,
    bool _setDepthCheck, bool _depthCheck,
    bool _setTransparency, float _transparency,
    bool _setCastShadows, bool _castShadows)
{
  if (!_rec.visual || !this->scene_)
    return;

  auto cloneWithOverrides =
      [&](const gz::rendering::MaterialPtr &_srcMat)
      -> gz::rendering::MaterialPtr {
    gz::rendering::MaterialPtr cloned;
    if (_srcMat)
    {
      cloned = _srcMat->Clone();
    }
    else
    {
      cloned = this->scene_->CreateMaterial();
      if (cloned)
      {
        cloned->SetAmbient(0.5, 0.5, 0.5, 1.0);
        cloned->SetDiffuse(0.7, 0.7, 0.7, 1.0);
      }
    }
    if (!cloned)
      return nullptr;

    if (_setDepthCheck)
    {
      cloned->SetDepthCheckEnabled(_depthCheck);
      cloned->SetDepthWriteEnabled(_depthCheck);
    }
    if (_setTransparency)
    {
      cloned->SetTransparency(
          std::clamp(static_cast<double>(_transparency), 0.0, 1.0));
    }
    if (_setCastShadows)
    {
      cloned->SetCastShadows(_castShadows);
    }
    return cloned;
  };

  auto applyToVisual = [&](const gz::rendering::VisualPtr &_vis,
                           const gz::rendering::MaterialPtr &_fallbackMat,
                           auto &_self) -> void {
    if (!_vis)
      return;

    const auto visMat = _vis->Material();
    const auto baseFallback = visMat ? visMat : _fallbackMat;

    for (unsigned int gIdx = 0; gIdx < _vis->GeometryCount(); ++gIdx)
    {
      auto geom = _vis->GeometryByIndex(gIdx);
      if (!geom)
        continue;

      if (auto mesh = std::dynamic_pointer_cast<gz::rendering::Mesh>(geom))
      {
        // Ogre2 primitive shapes & GLTF/DAE/OBJ meshes store per-SubMesh
        // materials; clone each submesh's material so colors/textures survive.
        const unsigned int subCount = mesh->SubMeshCount();
        for (unsigned int sIdx = 0; sIdx < subCount; ++sIdx)
        {
          auto subMesh = mesh->SubMeshByIndex(sIdx);
          if (!subMesh)
            continue;
          auto srcMat = subMesh->Material();
          if (!srcMat)
            srcMat = geom->Material();
          if (!srcMat)
            srcMat = baseFallback;
          if (auto cloned = cloneWithOverrides(srcMat))
          {
            subMesh->SetMaterial(cloned, true);
            this->scene_->DestroyMaterial(cloned);
          }
        }
      }
      else
      {
        auto srcMat = geom->Material();
        if (!srcMat)
          srcMat = baseFallback;
        if (auto cloned = cloneWithOverrides(srcMat))
        {
          geom->SetMaterial(cloned, true);
          this->scene_->DestroyMaterial(cloned);
        }
      }
    }

    for (unsigned int i = 0; i < _vis->ChildCount(); ++i)
    {
      if (auto childVis =
              std::dynamic_pointer_cast<gz::rendering::Visual>(
                  _vis->ChildByIndex(i)))
      {
        _self(childVis, baseFallback, _self);
      }
    }
  };

  applyToVisual(_rec.visual, _rec.origMaterial, applyToVisual);
}

void RemoteOgre2Server::ApplyVisualFlags(
    NamespaceState &_ns, const proto::VisualFlagsUpdate &_f)
{
  if (_f.mask_bits == 0)
    return;

  std::vector<NodeRecord *> targets;

  // Resolve by entity_id first (allows GUI overlay_client to toggle wireframe /
  // transparency / visibility on world/* entities).
  if (_f.entity_id != 0)
  {
    auto collectByEntity = [&](NamespaceState &_space) {
      if (auto eit = _space.entityToNodes.find(_f.entity_id);
          eit != _space.entityToNodes.end())
      {
        for (uint64_t nid : eit->second)
        {
          if (auto nit = _space.nodes.find(nid); nit != _space.nodes.end())
            targets.push_back(&nit->second);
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

  // Fallback to visual_id in sender's namespace, then "world" namespace.
  if (targets.empty() && _f.visual_id != 0)
  {
    if (auto nit = _ns.nodes.find(_f.visual_id); nit != _ns.nodes.end())
    {
      targets.push_back(&nit->second);
    }
    else if (_ns.prefix != "world")
    {
      if (auto *world = this->FindNamespace("world"))
      {
        if (auto wit = world->nodes.find(_f.visual_id);
            wit != world->nodes.end())
        {
          targets.push_back(&wit->second);
        }
      }
    }
  }

  for (NodeRecord *rec : targets)
  {
    if (!rec || !rec->visual)
      continue;

    if (_f.mask_bits & proto::kVisualFlagVisibilityMask)
    {
      rec->spec.visibility_flags = _f.visibility_mask;
      rec->visual->SetVisibilityFlags(_f.visibility_mask);
    }
    if (_f.mask_bits & proto::kVisualFlagVisible)
    {
      rec->spec.visible = _f.visible;
      rec->visual->SetVisible(_f.visible);
    }
    if (_f.mask_bits & proto::kVisualFlagWireframe)
    {
      rec->spec.wireframe = _f.wireframe;
      rec->visual->SetWireframe(_f.wireframe);
    }
    if ((_f.mask_bits & proto::kVisualFlagMaterial) && _f.material_id != 0)
    {
      if (auto mat = this->ResolveMaterial(_ns, _f.material_id))
      {
        rec->visual->SetMaterial(mat, true);
        rec->origMaterial = mat;
        rec->hasCustomMaterial = true;
        rec->spec.material_id = _f.material_id;
      }
    }

    const bool setDepth = (_f.mask_bits & proto::kVisualFlagDepthCheck) != 0;
    const bool setTransp = (_f.mask_bits & proto::kVisualFlagTransparency) != 0;
    const bool setShadow = (_f.mask_bits & proto::kVisualFlagCastShadows) != 0;
    if (setDepth) rec->spec.depth_check_enabled = _f.depth_check_enabled;
    if (setTransp) rec->spec.transparency = _f.transparency_override;
    if (setShadow) rec->spec.cast_shadows = _f.cast_shadows;

    if (setDepth || setTransp || setShadow)
    {
      this->ApplyMaterialVisualOverrides(
          *rec, setDepth, _f.depth_check_enabled,
          setTransp, _f.transparency_override,
          setShadow, _f.cast_shadows);
    }
  }
}

// ===========================================================================
// Destroys
// ===========================================================================

void RemoteOgre2Server::DestroyNode(NamespaceState &_ns, uint64_t _nodeId)
{
  auto it = _ns.nodes.find(_nodeId);
  if (it == _ns.nodes.end())
    return;

  if (it->second.ogreVisualId != 0)
    this->ogreVisualReverse_.erase(it->second.ogreVisualId);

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

  if (this->scene_ && it->second.visual)
  {
    // Destroy only this visual (detach children so they aren't invalidated if
    // still tracked in _ns.nodes; explicit destroy_nodes will remove them).
    this->scene_->DestroyVisual(it->second.visual, false);
  }
  _ns.nodes.erase(it);
}

void RemoteOgre2Server::DestroyLight(NamespaceState &_ns, uint64_t _lightId)
{
  auto it = _ns.lights.find(_lightId);
  if (it == _ns.lights.end())
    return;
  if (this->scene_ && it->second.light)
    this->scene_->DestroyLight(it->second.light);
  _ns.lights.erase(it);
}

void RemoteOgre2Server::DestroySensor(NamespaceState &_ns, uint64_t _sensorId)
{
  auto it = _ns.sensors.find(_sensorId);
  if (it == _ns.sensors.end())
    return;
  if (auto &s = it->second)
  {
    s->depthConn.reset();
    s->rgbPcConn.reset();
    s->raysConn.reset();
    s->thermalConn.reset();
    s->segConn.reset();
    // Detach any viewport referencing this camera
    for (auto &[key, vp] : this->viewports_)
    {
      if (vp && vp->cam && vp->cam == s->cam)
      {
        vp->cam.reset();
        vp->active = false;
      }
    }
    if (this->scene_)
    {
      if (s->cam) this->scene_->DestroySensor(s->cam);
      if (s->depthCam) this->scene_->DestroySensor(s->depthCam);
      if (s->gpuRays) this->scene_->DestroySensor(s->gpuRays);
      if (s->thermalCam) this->scene_->DestroySensor(s->thermalCam);
      if (s->segCam) this->scene_->DestroySensor(s->segCam);
    }
  }
  _ns.sensors.erase(it);
}

void RemoteOgre2Server::DestroyMaterial(NamespaceState &_ns, uint64_t _matId)
{
  auto it = _ns.materials.find(_matId);
  if (it == _ns.materials.end())
    return;
  if (this->scene_ && it->second.ogreMat)
    this->scene_->DestroyMaterial(it->second.ogreMat);
  _ns.materials.erase(it);
}

void RemoteOgre2Server::DestroyDynamicGeom(NamespaceState &_ns, uint64_t _geomId)
{
  auto it = _ns.dynamicGeoms.find(_geomId);
  if (it == _ns.dynamicGeoms.end())
    return;
  if (this->scene_)
  {
    if (it->second.holderVisual)
      this->scene_->DestroyVisual(it->second.holderVisual, true);
  }
  it->second.marker.reset();
  _ns.dynamicGeoms.erase(it);
}

// ===========================================================================
// Viewport SHM Ring Producer
// ===========================================================================

bool RemoteOgre2Server::EnsureDefaultViewport()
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
    std::cerr << "[gz_remote_ogre2_server] Default viewport error: " << err
              << std::endl;
    return false;
  }
  this->viewports_[key] = std::move(vp);
  return true;
}

bool RemoteOgre2Server::ConfigureOrResizeViewport(
    ViewportState &_vp,
    const proto::ViewportConfig &_cfg,
    std::string &_errOut)
{
  if (!this->scene_)
  {
    _errOut = "Ogre2 scene not initialized";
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

  // Link to an existing SensorRecord camera if one exists in the client's ns
  if (!_vp.cam)
  {
    if (auto *ns = this->FindNamespace(_vp.namespacePrefix))
    {
      if (auto sit = ns->sensors.find(_vp.cameraId);
          sit != ns->sensors.end() && sit->second && sit->second->cam)
      {
        _vp.cam = sit->second->cam;
        _vp.ownsCam = false;
      }
    }
  }

  if (!_vp.cam)
  {
    const std::string camName = "remote_vp_c" + std::to_string(_vp.clientId) +
                                "_k" + std::to_string(_vp.cameraId) + "_" +
                                std::to_string(this->nextOgreUid_++);
    _vp.cam = this->scene_->CreateCamera(camName);
    if (!_vp.cam)
    {
      _errOut = "Failed to create Ogre2 viewport camera";
      return false;
    }
    _vp.ownsCam = true;
    _vp.cam->SetAntiAliasing(4);
    this->scene_->RootVisual()->AddChild(_vp.cam);
  }

  const bool needNewRing = !_vp.shmWriter.IsOpen() ||
                           _vp.shmWriter.Width() != w ||
                           _vp.shmWriter.Height() != h ||
                           _vp.shmWriter.PixelFormat() != pixFmt;

  _vp.cam->SetImageFormat(gz::rendering::PF_R8G8B8A8);
  _vp.cam->SetImageWidth(w);
  _vp.cam->SetImageHeight(h);
  _vp.cam->SetAspectRatio(static_cast<double>(w) / static_cast<double>(h));
  if (_cfg.hfov > 0.01 && _cfg.hfov < 3.13)
    _vp.cam->SetHFOV(_cfg.hfov);
  if (_cfg.near_clip > 0.0)
    _vp.cam->SetNearClipPlane(_cfg.near_clip);
  if (_cfg.far_clip > _cfg.near_clip)
    _vp.cam->SetFarClipPlane(_cfg.far_clip);
  _vp.cam->SetProjectionType(_cfg.is_orthographic
                                 ? gz::rendering::CPT_ORTHOGRAPHIC
                                 : gz::rendering::CPT_PERSPECTIVE);
  _vp.cam->SetVisibilityMask(_cfg.visibility_mask);
  _vp.cam->SetWorldPose(FromWirePose(_cfg.camera_pose));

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
      std::cerr << "[gz_remote_ogre2_server] SHM viewport ring created: '"
                << _vp.shmWriter.ShmName() << "' " << w << "x" << h
                << " stride=" << _vp.shmWriter.StrideBytes()
                << " gen=" << _vp.generation << std::endl;
    }
  }

  if (!_vp.notifyPub)
  {
    // Viewport notifications are drop-tolerant (latest frame wins in SHM ring)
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

void RemoteOgre2Server::RenderDueViewports()
{
  for (auto &[key, vp] : this->viewports_)
  {
    if (!vp || !vp->active || !vp->cam || !vp->shmWriter.IsOpen())
      continue;

    // Abort rendering remaining viewports if a high-priority sensor batch arrived
    {
      std::lock_guard<std::mutex> lk(this->queueMtx_);
      if (!this->sensorBatchQueue_.empty())
        break;
    }

    float renderMs = 0.0f;
    if (this->RenderViewport(*vp, renderMs))
    {
      this->totalViewportFrames_ += 1;
      if (!this->opts_.screenshotPath.empty() && !this->screenshotSaved_ &&
          this->opts_.screenshotAfterFrames > 0 &&
          this->totalViewportFrames_ >= this->opts_.screenshotAfterFrames)
      {
        if (this->SaveViewportPng(*vp, this->opts_.screenshotPath))
        {
          std::cerr << "[gz_remote_ogre2_server] Saved screenshot: "
                    << this->opts_.screenshotPath << " (frame "
                    << this->totalViewportFrames_ << ")" << std::endl;
        }
        this->screenshotSaved_ = true;
      }
    }
  }
}

bool RemoteOgre2Server::RenderViewport(ViewportState &_vp, float &_outRenderMs)
{
  if (!this->scene_ || !_vp.cam || !_vp.shmWriter.IsOpen())
    return false;

  const auto t0 = Clock::now();
  const uint32_t w = _vp.shmWriter.Width();
  const uint32_t h = _vp.shmWriter.Height();

  this->scene_->PreRender();
  this->sceneDirty_ = false;
  _vp.cam->Render();
  _vp.cam->PostRender();
  SafeScenePostRender(this->scene_);

  uint32_t slot = 0;
  uint8_t *dst = _vp.shmWriter.BeginWrite(slot);
  if (!dst)
    return false;

  const uint32_t stride = _vp.shmWriter.StrideBytes();
  const uint32_t packedRowBytes = w * 4u;
  const auto fmt = _vp.shmWriter.PixelFormat();

  bool readOk = false;
  if (stride == packedRowBytes && fmt == proto::ShmPixelFormat::RGBA8_SRGB)
  {
    // Zero-copy direct GPU texture readback straight into SHM ring slot!
    gz::rendering::PixelBuffer pbuf(
        w, h, gz::rendering::PF_R8G8B8A8, dst,
        static_cast<size_t>(packedRowBytes) * h);
    readOk = _vp.cam->CopyTo(pbuf);
  }
  else
  {
    const size_t rawBytes = static_cast<size_t>(packedRowBytes) * h;
    _vp.readbackBuf.resize(rawBytes);
    gz::rendering::PixelBuffer pbuf(
        w, h, gz::rendering::PF_R8G8B8A8, _vp.readbackBuf.data(), rawBytes);
    readOk = _vp.cam->CopyTo(pbuf);
    if (readOk)
    {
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
  }

  if (!readOk)
    return false;

  const auto t1 = Clock::now();
  _outRenderMs = std::chrono::duration<float, std::milli>(t1 - t0).count();

  const double dtMs =
      std::chrono::duration<double, std::milli>(t1 - _vp.lastFrameTime).count();
  _vp.lastFrameTime = t1;
  if (dtMs > 0.1 && dtMs < 2000.0)
    _vp.emaFrameMs = _vp.emaFrameMs * 0.9 + dtMs * 0.1;
  const float fps =
      (_vp.emaFrameMs > 0.05) ? static_cast<float>(1000.0 / _vp.emaFrameMs)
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

bool RemoteOgre2Server::SaveViewportPng(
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
// Lookup & Asset Resolution Helpers
// ===========================================================================

RemoteOgre2Server::NamespaceState &RemoteOgre2Server::GetOrCreateNamespace(
    const std::string &_prefix)
{
  auto &ns = this->namespaces_[_prefix];
  if (ns.prefix.empty())
    ns.prefix = _prefix;
  return ns;
}

RemoteOgre2Server::NamespaceState *RemoteOgre2Server::FindNamespace(
    const std::string &_prefix)
{
  auto it = this->namespaces_.find(_prefix);
  return (it == this->namespaces_.end()) ? nullptr : &it->second;
}

gz::rendering::VisualPtr RemoteOgre2Server::ResolveParentVisual(
    const NamespaceState &_ns, uint64_t _parentId)
{
  if (!this->scene_)
    return nullptr;
  if (_parentId == 0)
    return this->scene_->RootVisual();

  if (auto it = _ns.nodes.find(_parentId);
      it != _ns.nodes.end() && it->second.visual)
  {
    return it->second.visual;
  }
  if (_ns.prefix != "world")
  {
    if (auto *world = this->FindNamespace("world"))
    {
      if (auto wit = world->nodes.find(_parentId);
          wit != world->nodes.end() && wit->second.visual)
      {
        return wit->second.visual;
      }
    }
  }
  return this->scene_->RootVisual();
}

gz::rendering::MaterialPtr RemoteOgre2Server::ResolveMaterial(
    const NamespaceState &_ns, uint64_t _matId)
{
  if (_matId == 0)
    return nullptr;
  if (auto it = _ns.materials.find(_matId);
      it != _ns.materials.end() && it->second.ogreMat)
  {
    return it->second.ogreMat;
  }
  if (_ns.prefix != "world")
  {
    if (auto *world = this->FindNamespace("world"))
    {
      if (auto wit = world->materials.find(_matId);
          wit != world->materials.end() && wit->second.ogreMat)
      {
        return wit->second.ogreMat;
      }
    }
  }
  return nullptr;
}

std::string RemoteOgre2Server::ResolveAssetUri(
    const proto::AssetRef &_ref,
    const std::vector<std::string> &_assetRoots)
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

RemoteOgre2Server::SensorRecord *RemoteOgre2Server::FindSensor(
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

gz::rendering::CameraPtr RemoteOgre2Server::FindCameraForPick(
    uint64_t _clientId, uint64_t _cameraId)
{
  const ViewportKey exact{_clientId, _cameraId};
  if (auto vit = this->viewports_.find(exact);
      vit != this->viewports_.end() && vit->second && vit->second->cam)
  {
    return vit->second->cam;
  }

  if (auto *rec = this->FindSensor(_clientId, _cameraId))
  {
    if (rec->cam) return rec->cam;
    if (rec->depthCam) return rec->depthCam;
  }

  for (const auto &[key, vp] : this->viewports_)
  {
    if (vp && vp->cam && (_cameraId == 0 || key.cameraId == _cameraId))
      return vp->cam;
  }
  for (const auto &[key, vp] : this->viewports_)
  {
    if (vp && vp->cam)
      return vp->cam;
  }
  return nullptr;
}

void RemoteOgre2Server::TouchClient(uint64_t _clientId)
{
  if (_clientId == 0)
    return;
  if (auto it = this->clients_.find(_clientId); it != this->clients_.end())
  {
    it->second.lastActivity = Clock::now();
  }
}

std::vector<std::string> RemoteOgre2Server::AssetRootsForClient(
    uint64_t _clientId) const
{
  if (auto it = this->clients_.find(_clientId); it != this->clients_.end())
  {
    return it->second.assetRootUris;
  }
  return {};
}

}  // namespace gz::ext_render::remote_server
