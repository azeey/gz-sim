#include "Ogre2ExternalRenderer.hh"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <map>

#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>
#include <gz/math/Color.hh>
#include <gz/math/Matrix3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/rendering/Capsule.hh>
#include <gz/rendering/MeshDescriptor.hh>
#include <gz/rendering/RenderEngineManager.hh>
#include <gz/rendering/RenderingIface.hh>

#include "gpu_surface_ipc.hh"

namespace fs = std::filesystem;

namespace gz::ext_render::ogre2
{

namespace
{

gz::math::Pose3d FromPoseWire(const PoseWire &w)
{
  gz::math::Quaterniond q(w.qw, w.qx, w.qy, w.qz);
  const double n2 = q.W() * q.W() + q.X() * q.X() + q.Y() * q.Y() + q.Z() * q.Z();
  if (n2 > 1e-12)
    q.Normalize();
  else
    q = gz::math::Quaterniond::Identity;
  return gz::math::Pose3d(w.px, w.py, w.pz, q.W(), q.X(), q.Y(), q.Z());
}

void DecodeRGBAFromFloat(float rgbaVal, uint8_t &r, uint8_t &g, uint8_t &b)
{
  uint32_t bits = 0;
  std::memcpy(&bits, &rgbaVal, sizeof(uint32_t));
  r = static_cast<uint8_t>((bits >> 24) & 0xFFu);
  g = static_cast<uint8_t>((bits >> 16) & 0xFFu);
  b = static_cast<uint8_t>((bits >> 8) & 0xFFu);
}

constexpr int kChanRgba = 0;
constexpr int kChanRoughnessG = 1;
constexpr int kChanMetalnessB = 2;

}  // namespace

// ---------------------------------------------------------------------------
// OrbitCamera (Native Gazebo Z-up: +X forward, +Y left, +Z up)
// ---------------------------------------------------------------------------

void Ogre2ExternalRenderer::OrbitCamera::SaveInitial()
{
  initFocus = focus;
  initYaw = yaw;
  initPitch = pitch;
  initDistance = distance;
  initHfovRad = hfovRad;
  initUseExactPose = useExactPose;
  initExactPose = exactPose;
}

void Ogre2ExternalRenderer::OrbitCamera::Reset()
{
  focus = initFocus;
  yaw = initYaw;
  pitch = initPitch;
  distance = initDistance;
  hfovRad = initHfovRad;
  useExactPose = initUseExactPose;
  exactPose = initExactPose;
  dirty = true;
}

void Ogre2ExternalRenderer::OrbitCamera::SetFromPose(const gz::math::Pose3d &pose, double hfov)
{
  exactPose = pose;
  useExactPose = true;

  const auto pos = pose.Pos();
  const auto fwd = pose.Rot().RotateVector(gz::math::Vector3d::UnitX).Normalized();
  if (fwd.Length() > 1e-6)
  {
    double dist = 5.0;
    if (fwd.Z() < -0.05 && pos.Z() > 0.05)
      dist = std::clamp(-pos.Z() / fwd.Z(), 1.0, 25.0);
    else
      dist = std::clamp(pos.Length(), 1.5, 15.0);

    focus = pos + fwd * dist;
    const auto offset = pos - focus;
    distance = std::max(offset.Length(), 0.25);
    pitch = std::asin(std::clamp(offset.Z() / distance, -0.999, 0.999));
    yaw = std::atan2(offset.Y(), offset.X());
  }

  double normFov = (hfov > 3.2) ? (hfov * M_PI / 180.0) : hfov;
  if (normFov > 0.05 && normFov < 3.0)
  {
    hfovRad = normFov;
  }
  SaveInitial();
  dirty = true;
}

gz::math::Pose3d Ogre2ExternalRenderer::OrbitCamera::ComputePose() const
{
  if (useExactPose)
  {
    return exactPose;
  }
  const double cp = std::cos(pitch);
  const gz::math::Vector3d offset(
      distance * cp * std::cos(yaw),
      distance * cp * std::sin(yaw),
      distance * std::sin(pitch));
  const gz::math::Vector3d pos = focus + offset;
  gz::math::Vector3d fwd = (focus - pos).Normalized();
  gz::math::Vector3d worldUp = gz::math::Vector3d::UnitZ;
  if (std::abs(fwd.Dot(worldUp)) > 0.999)
  {
    worldUp = gz::math::Vector3d::UnitX;
  }
  gz::math::Vector3d right = fwd.Cross(worldUp).Normalized();
  gz::math::Vector3d up = right.Cross(fwd).Normalized();
  gz::math::Vector3d left = -right;

  // Columns: +X = forward, +Y = left, +Z = up
  gz::math::Matrix3d rotMat(
      fwd.X(), left.X(), up.X(),
      fwd.Y(), left.Y(), up.Y(),
      fwd.Z(), left.Z(), up.Z());
  return gz::math::Pose3d(pos, gz::math::Quaterniond(rotMat));
}

// ---------------------------------------------------------------------------
// Ogre2ExternalRenderer lifecycle
// ---------------------------------------------------------------------------

Ogre2ExternalRenderer::Ogre2ExternalRenderer(RendererOptions opts)
    : opts_(std::move(opts))
{
  if (opts_.hasCameraPose)
  {
    orbit_.SetFromPose(opts_.cameraPose, opts_.cameraHfov);
  }
  else
  {
    orbit_.SaveInitial();
  }
}

Ogre2ExternalRenderer::~Ogre2ExternalRenderer()
{
  Shutdown();
}

bool Ogre2ExternalRenderer::Init()
{
  if (!InitOgre2()) return false;

  if (!opts_.noViewport)
  {
    const std::string serviceName = GpuIpcServiceName(opts_.session);
    if (!swapchain_.Init(serviceName, opts_.width, opts_.height))
    {
      std::cerr << "[gz_ogre2_renderer] Failed to initialize Vulkan->GL swapchain" << std::endl;
      return false;
    }
  }

  if (!InitZenoh()) return false;
  RequestSnapshot();
  return true;
}

bool Ogre2ExternalRenderer::InitOgre2()
{
  std::map<std::string, std::string> params;
  if (opts_.headless)
  {
    params["headless"] = "1";
  }

  engine_ = rendering::engine("ogre2", params);
  if (!engine_)
  {
    std::cerr << "[gz_ogre2_renderer] Failed to load gz-rendering ogre2 engine" << std::endl;
    return false;
  }

  scene_ = engine_->CreateScene("gz_ext_ogre2_scene");
  if (!scene_)
  {
    std::cerr << "[gz_ogre2_renderer] Failed to create Ogre2 scene" << std::endl;
    return false;
  }

  scene_->SetAmbientLight(0.4f, 0.4f, 0.4f);
  scene_->SetBackgroundColor(0.22f, 0.22f, 0.22f);

  if (!opts_.noViewport)
  {
    viewportCam_ = scene_->CreateCamera("gz_ext_viewport_cam");
    if (!viewportCam_)
    {
      std::cerr << "[gz_ogre2_renderer] Failed to create viewport camera" << std::endl;
      return false;
    }
    viewportCam_->SetImageWidth(opts_.width);
    viewportCam_->SetImageHeight(opts_.height);
    viewportCam_->SetAspectRatio(static_cast<double>(opts_.width) / static_cast<double>(opts_.height));
    viewportCam_->SetHFOV(orbit_.hfovRad);
    viewportCam_->SetNearClipPlane(0.05);
    viewportCam_->SetFarClipPlane(500.0);
    viewportCam_->SetAntiAliasing(4);
    scene_->RootVisual()->AddChild(viewportCam_);
    ApplyCameraPose();

    // Perform an initial render so Ogre2 finalizes its GL context & render target textures
    scene_->PreRender();
    viewportCam_->Render();
    viewportCam_->PostRender();
    scene_->PostRender();
  }

  std::cerr << "[gz_ogre2_renderer] Ogre2 engine initialized (headless="
            << (opts_.headless ? "true" : "false") << ", viewport="
            << (opts_.noViewport ? "off" : (std::to_string(opts_.width) + "x" + std::to_string(opts_.height)))
            << ")" << std::endl;
  return true;
}

bool Ogre2ExternalRenderer::InitZenoh()
{
  if (!zenoh_.Open(opts_.endpoint, true, 64 * 1024 * 1024))
  {
    std::cerr << "[gz_ogre2_renderer] Failed to open Zenoh listener on " << opts_.endpoint
              << std::endl;
    return false;
  }

  const std::string prefix = "gz_ext/" + opts_.session;
  snapshotPub_ = zenoh_.DeclarePublisher(prefix + "/scene/snapshot_req");
  framePub_ = zenoh_.DeclarePublisher(prefix + "/gui/frame_ready");
  sensorDataPub_ = zenoh_.DeclarePublisher(prefix + "/sensor/data");

  zenoh_.DeclareSubscriber(
      prefix + "/scene/events",
      [this](const uint8_t *data, size_t len, bool isShm) {
        Packet pkt;
        pkt.data.assign(data, data + len);
        pkt.isShm = isShm;
        {
          std::lock_guard<std::mutex> lk(queueMtx_);
          sceneQueue_.push_back(std::move(pkt));
        }
        wakeCv_.notify_one();
      });

  zenoh_.DeclareSubscriber(
      prefix + "/gui/input",
      [this](const uint8_t *data, size_t len, bool isShm) {
        Packet pkt;
        pkt.data.assign(data, data + len);
        pkt.isShm = isShm;
        {
          std::lock_guard<std::mutex> lk(queueMtx_);
          inputQueue_.push_back(std::move(pkt));
        }
        wakeCv_.notify_one();
      });

  zenoh_.DeclareSubscriber(
      prefix + "/sensor/trigger",
      [this](const uint8_t *data, size_t len, bool isShm) {
        Packet pkt;
        pkt.data.assign(data, data + len);
        pkt.isShm = isShm;
        {
          std::lock_guard<std::mutex> lk(queueMtx_);
          sensorTrigQueue_.push_back(std::move(pkt));
        }
        wakeCv_.notify_one();
      });

  zenoh_.DeclareSubscriber(
      prefix + "/gui/slot_acquired",
      [this](const uint8_t *data, size_t len, bool /*isShm*/) {
        if (len < sizeof(MsgHeader) + sizeof(SlotAcquiredWire)) return;
        MsgHeader hdr{};
        std::memcpy(&hdr, data, sizeof(hdr));
        if (hdr.magic != kProtocolMagic ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::SlotAcquired))
          return;
        SlotAcquiredWire wire{};
        std::memcpy(&wire, data + sizeof(hdr), sizeof(wire));
        qtActiveGen_.store(wire.generation, std::memory_order_release);
        qtActiveSlot_.store(wire.active_slot, std::memory_order_release);
      });

  std::cerr << "[gz_ogre2_renderer] Zenoh listening on '" << opts_.endpoint
            << "' session='" << opts_.session << "' SHM="
            << (zenoh_.HasShm() ? "on" : "off") << std::endl;
  return true;
}

void Ogre2ExternalRenderer::RequestSnapshot()
{
  if (!snapshotPub_) return;
  SnapshotRequestWire req{1};
  pktBuilder_.Reset(MsgType::SnapshotRequest, 1);
  pktBuilder_.AppendPod(req);
  snapshotPub_->Publish(pktBuilder_.Finish(), false);
  lastSnapshotReq_ = std::chrono::steady_clock::now();
}

void Ogre2ExternalRenderer::Shutdown()
{
  zenoh_.Close();
  ClearWorld();
  swapchain_.Shutdown();
  if (scene_ && viewportCam_)
  {
    scene_->DestroySensor(viewportCam_);
    viewportCam_.reset();
  }
  if (engine_ && scene_)
  {
    engine_->DestroyScene(scene_);
    scene_.reset();
  }
  if (engine_)
  {
    rendering::unloadEngine("ogre2");
    engine_ = nullptr;
  }
}

// ---------------------------------------------------------------------------
// Main loop
// ---------------------------------------------------------------------------

int Ogre2ExternalRenderer::Run(std::atomic<bool> &stopFlag)
{
  lastFrameTime_ = std::chrono::steady_clock::now();
  auto nextViewportTick = lastFrameTime_;
  const auto frameInterval = (opts_.targetFps > 0.0)
      ? std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / opts_.targetFps))
      : std::chrono::steady_clock::duration::zero();

  while (!stopFlag.load(std::memory_order_acquire))
  {
    // Periodically re-request initial snapshot until gz-sim server connects
    const auto now = std::chrono::steady_clock::now();
    if (!receivedSnapshot_ &&
        (now - lastSnapshotReq_) > std::chrono::milliseconds(500))
    {
      RequestSnapshot();
    }

    DrainQueues();

    if (!opts_.noViewport && viewportCam_)
    {
      const auto tNow = std::chrono::steady_clock::now();
      if (frameInterval == std::chrono::steady_clock::duration::zero() || tNow >= nextViewportTick)
      {
        if (orbit_.dirty)
        {
          ApplyCameraPose();
        }
        float renderMs = 0.0f;
        if (RenderViewportFrame(renderMs))
        {
          if (!opts_.screenshotPath.empty() && !screenshotSaved_ &&
              opts_.screenshotAfterFrames > 0 && frameId_ >= opts_.screenshotAfterFrames)
          {
            if (swapchain_.SaveSlotPng(lastReadySlot_, opts_.screenshotPath))
            {
              std::cerr << "[gz_ogre2_renderer] Saved screenshot: " << opts_.screenshotPath
                        << " (frame " << frameId_ << ")" << std::endl;
            }
            screenshotSaved_ = true;
          }
          if (opts_.maxFrames > 0 && frameId_ >= opts_.maxFrames)
          {
            break;
          }
        }
        if (frameInterval > std::chrono::steady_clock::duration::zero())
        {
          nextViewportTick += frameInterval;
          const auto afterRender = std::chrono::steady_clock::now();
          if (nextViewportTick < afterRender)
          {
            nextViewportTick = afterRender;
          }
        }
      }
    }

    // Wait for either incoming sensor/scene/input packet or next viewport deadline
    if (opts_.noViewport || frameInterval > std::chrono::steady_clock::duration::zero())
    {
      const auto wakeTarget = opts_.noViewport
          ? (std::chrono::steady_clock::now() + std::chrono::milliseconds(50))
          : nextViewportTick;
      std::unique_lock<std::mutex> lk(queueMtx_);
      wakeCv_.wait_until(lk, wakeTarget, [&]() {
        return stopFlag.load(std::memory_order_acquire) ||
               !sceneQueue_.empty() || !inputQueue_.empty() || !sensorTrigQueue_.empty();
      });
    }
  }
  return 0;
}

void Ogre2ExternalRenderer::DrainQueues()
{
  std::deque<Packet> scenes;
  std::deque<Packet> inputs;
  std::deque<Packet> triggers;
  {
    std::lock_guard<std::mutex> lk(queueMtx_);
    scenes.swap(sceneQueue_);
    inputs.swap(inputQueue_);
    triggers.swap(sensorTrigQueue_);
  }

  for (const auto &pkt : scenes)
  {
    HandleScenePacket(pkt.data.data(), pkt.data.size());
  }
  for (const auto &pkt : inputs)
  {
    HandleInputPacket(pkt.data.data(), pkt.data.size());
  }
  for (const auto &pkt : triggers)
  {
    HandleSensorTrigger(pkt.data.data(), pkt.data.size());
  }
}

// ---------------------------------------------------------------------------
// Scene protocol handling
// ---------------------------------------------------------------------------

void Ogre2ExternalRenderer::HandleScenePacket(const uint8_t *data, size_t len)
{
  if (len < sizeof(MsgHeader)) return;
  MsgHeader hdr{};
  std::memcpy(&hdr, data, sizeof(hdr));
  if (hdr.magic != kProtocolMagic) return;
  const uint8_t *payload = data + sizeof(MsgHeader);
  const size_t avail = len - sizeof(MsgHeader);

  switch (static_cast<MsgType>(hdr.msg_type))
  {
    case MsgType::ClearWorld:
      receivedSnapshot_ = true;
      ClearWorld();
      break;

    case MsgType::WorldConfig:
    {
      if (avail < sizeof(WorldConfigWire)) return;
      receivedSnapshot_ = true;
      WorldConfigWire cfg{};
      std::memcpy(&cfg, payload, sizeof(cfg));
      std::string envMap;
      if (cfg.env_map_len > 0 && avail >= sizeof(cfg) + cfg.env_map_len)
      {
        envMap.assign(reinterpret_cast<const char *>(payload + sizeof(cfg)), cfg.env_map_len);
      }
      HandleWorldConfig(cfg, envMap);
      break;
    }

    case MsgType::TextureData:
    {
      if (avail < sizeof(TextureDataWire)) return;
      TextureDataWire td{};
      std::memcpy(&td, payload, sizeof(td));
      if (avail < sizeof(td) + td.data_len) return;
      HandleTextureData(td, payload + sizeof(td));
      break;
    }

    case MsgType::MeshData:
    {
      if (avail < sizeof(MeshDataWire)) return;
      MeshDataWire md{};
      std::memcpy(&md, payload, sizeof(md));
      HandleMeshData(md, payload + sizeof(md), avail - sizeof(md));
      break;
    }

    case MsgType::SpawnVisual:
    {
      if (avail < sizeof(SpawnVisualWire)) return;
      SpawnVisualWire sv{};
      std::memcpy(&sv, payload, sizeof(sv));
      std::string uri;
      if (sv.uri_len > 0 && avail >= sizeof(sv) + sv.uri_len)
      {
        uri.assign(reinterpret_cast<const char *>(payload + sizeof(sv)), sv.uri_len);
      }
      HandleSpawnVisual(sv, uri);
      break;
    }

    case MsgType::DespawnEntity:
    {
      if (avail < sizeof(DespawnEntityWire)) return;
      DespawnEntityWire de{};
      std::memcpy(&de, payload, sizeof(de));
      HandleDespawnEntity(de.entity_id);
      break;
    }

    case MsgType::LightUpsert:
    {
      if (avail < sizeof(LightUpsertWire)) return;
      LightUpsertWire lw{};
      std::memcpy(&lw, payload, sizeof(lw));
      HandleLightUpsert(lw);
      break;
    }

    case MsgType::TransformBatch:
    {
      if (avail < sizeof(TransformBatchHeaderWire)) return;
      const size_t itemsBytes = avail - sizeof(TransformBatchHeaderWire);
      const uint32_t maxItems = static_cast<uint32_t>(itemsBytes / sizeof(TransformItemWire));
      const uint32_t count = std::min(hdr.count, maxItems);
      HandleTransformBatch(payload + sizeof(TransformBatchHeaderWire), count);
      break;
    }

    case MsgType::SensorUpsert:
    {
      if (avail < sizeof(SensorUpsertWire)) return;
      SensorUpsertWire su{};
      std::memcpy(&su, payload, sizeof(su));
      HandleSensorUpsert(su);
      break;
    }

    default:
      break;
  }
}

void Ogre2ExternalRenderer::ClearWorld()
{
  if (!scene_) return;

  for (auto &[id, s] : sensors_)
  {
    s->depthConn.reset();
    s->rgbPcConn.reset();
    s->raysConn.reset();
    if (s->depthCam) scene_->DestroySensor(s->depthCam);
    if (s->gpuRays) scene_->DestroySensor(s->gpuRays);
  }
  sensors_.clear();

  for (auto &[id, vg] : visuals_)
  {
    if (vg.parentNode) scene_->DestroyVisual(vg.parentNode, true);
  }
  visuals_.clear();

  for (auto &[id, light] : lights_)
  {
    if (light) scene_->DestroyLight(light);
  }
  lights_.clear();
  lightOrigShadows_.clear();

  streamedMeshes_.clear();
  streamedMeshNames_.clear();
  textures_.clear();
}

void Ogre2ExternalRenderer::HandleWorldConfig(
    const WorldConfigWire &cfg, const std::string & /*envMap*/)
{
  if (!scene_) return;
  scene_->SetAmbientLight(cfg.ambient[0], cfg.ambient[1], cfg.ambient[2]);
  scene_->SetBackgroundColor(cfg.background[0], cfg.background[1], cfg.background[2]);
  scene_->SetSkyEnabled(cfg.has_sky != 0);

  if (cfg.has_camera_pose && !opts_.hasCameraPose)
  {
    orbit_.SetFromPose(FromPoseWire(cfg.camera_pose), cfg.camera_hfov);
    ApplyCameraPose();
  }
}

void Ogre2ExternalRenderer::HandleTextureData(const TextureDataWire &td, const uint8_t *pixels)
{
  if (td.texture_id == 0 || td.width == 0 || td.height == 0) return;
  const size_t expected = static_cast<size_t>(td.width) * td.height * 4u;
  if (td.data_len < expected) return;

  CachedTexture ct;
  ct.width = td.width;
  ct.height = td.height;
  ct.format = td.format;
  // Store directly as common::Image to avoid holding two CPU copies of every streamed texture.
  auto img = std::make_shared<common::Image>();
  img->SetFromData(pixels, td.width, td.height, common::Image::RGBA_INT8);
  ct.rgbaImage = std::move(img);
  textures_[td.texture_id] = std::move(ct);
}

std::shared_ptr<common::Image> Ogre2ExternalRenderer::GetTextureImage(
    uint64_t texId, int channelMode)
{
  auto it = textures_.find(texId);
  if (it == textures_.end()) return nullptr;
  auto &ct = it->second;

  if (channelMode == kChanRgba)
  {
    return ct.rgbaImage;
  }

  auto &slot = (channelMode == kChanRoughnessG) ? ct.roughImage : ct.metalImage;
  if (!slot && ct.rgbaImage)
  {
    const auto rgba = ct.rgbaImage->RGBAData();
    const size_t count = static_cast<size_t>(ct.width) * ct.height;
    if (rgba.size() < count * 4u) return nullptr;
    std::vector<uint8_t> buf(count * 4u);
    const size_t srcChan = (channelMode == kChanRoughnessG) ? 1u : 2u;
    for (size_t i = 0; i < count; ++i)
    {
      const uint8_t v = rgba[i * 4u + srcChan];
      buf[i * 4u + 0] = v;
      buf[i * 4u + 1] = v;
      buf[i * 4u + 2] = v;
      buf[i * 4u + 3] = 255u;
    }
    auto img = std::make_shared<common::Image>();
    img->SetFromData(buf.data(), ct.width, ct.height, common::Image::RGBA_INT8);
    slot = std::move(img);
  }
  return slot;
}

void Ogre2ExternalRenderer::HandleMeshData(
    const MeshDataWire &md, const uint8_t *payload, size_t payloadBytes)
{
  if (md.mesh_id == 0 || md.vertex_count == 0 || md.index_count < 3) return;
  if (streamedMeshes_.count(md.mesh_id)) return;

  const size_t posBytes = static_cast<size_t>(md.vertex_count) * 3u * sizeof(float);
  const size_t normBytes = md.has_normals ? posBytes : 0u;
  const size_t uvBytes = md.has_uvs ? (static_cast<size_t>(md.vertex_count) * 2u * sizeof(float)) : 0u;
  const size_t tanBytes = md.has_tangents ? (static_cast<size_t>(md.vertex_count) * 4u * sizeof(float)) : 0u;
  const size_t idxBytes = static_cast<size_t>(md.index_count) * sizeof(uint32_t);
  if (payloadBytes < posBytes + normBytes + uvBytes + tanBytes + idxBytes) return;

  size_t off = 0;
  const auto *posPtr = reinterpret_cast<const float *>(payload + off);
  off += posBytes;
  const auto *normPtr = md.has_normals ? reinterpret_cast<const float *>(payload + off) : nullptr;
  off += normBytes;
  const auto *uvPtr = md.has_uvs ? reinterpret_cast<const float *>(payload + off) : nullptr;
  off += uvBytes;
  off += tanBytes;
  const auto *idxPtr = reinterpret_cast<const uint32_t *>(payload + off);

  const std::string meshName = "ext_mesh_" + std::to_string(md.mesh_id) + "_" + std::to_string(nextUid_++);
  auto mesh = std::make_unique<common::Mesh>();
  mesh->SetName(meshName);

  common::SubMesh sub;
  sub.SetName(meshName + "_sub0");
  sub.SetPrimitiveType(common::SubMesh::TRIANGLES);

  for (uint32_t i = 0; i < md.vertex_count; ++i)
  {
    sub.AddVertex(posPtr[i * 3 + 0], posPtr[i * 3 + 1], posPtr[i * 3 + 2]);
    if (normPtr)
    {
      sub.AddNormal(normPtr[i * 3 + 0], normPtr[i * 3 + 1], normPtr[i * 3 + 2]);
    }
    if (uvPtr)
    {
      sub.AddTexCoord(uvPtr[i * 2 + 0], uvPtr[i * 2 + 1]);
    }
  }
  for (uint32_t i = 0; i < md.index_count; ++i)
  {
    sub.AddIndex(idxPtr[i]);
  }
  if (!normPtr)
  {
    sub.RecalculateNormals();
  }

  mesh->AddSubMesh(sub);
  streamedMeshNames_[md.mesh_id] = meshName;
  streamedMeshes_[md.mesh_id] = std::move(mesh);
}

rendering::MaterialPtr Ogre2ExternalRenderer::BuildMaterial(
    const PbrMaterialWire &m, uint8_t doubleSided, uint8_t alphaMode)
{
  auto mat = scene_->CreateMaterial();
  if (!mat) return nullptr;

  const gz::math::Color baseCol(m.base_color[0], m.base_color[1], m.base_color[2], m.base_color[3]);
  mat->SetDiffuse(baseCol);
  mat->SetAmbient(baseCol);
  mat->SetSpecular(gz::math::Color(0.2f, 0.2f, 0.2f, 1.0f));
  mat->SetEmissive(gz::math::Color(m.emissive[0], m.emissive[1], m.emissive[2], m.emissive[3]));
  mat->SetRoughness(std::clamp(m.roughness, 0.04f, 1.0f));
  mat->SetMetalness(std::clamp(m.metallic, 0.0f, 1.0f));

  if (alphaMode == static_cast<uint8_t>(AlphaMode::Blend) || m.base_color[3] < 0.995f)
  {
    mat->SetTransparency(std::clamp(1.0 - static_cast<double>(m.base_color[3]), 0.0, 1.0));
  }

  if (m.base_color_tex != 0)
  {
    if (auto img = GetTextureImage(m.base_color_tex, kChanRgba))
    {
      const std::string tName = "ext_tex_albedo_" + std::to_string(m.base_color_tex);
      mat->SetTexture(tName, img);
      if (alphaMode == static_cast<uint8_t>(AlphaMode::Mask))
      {
        mat->SetAlphaFromTexture(true, m.alpha_cutoff, doubleSided != 0);
      }
      else if (doubleSided != 0)
      {
        mat->SetAlphaFromTexture(false, 0.5, true);
      }
    }
  }
  else if (doubleSided != 0)
  {
    mat->SetAlphaFromTexture(false, 0.5, true);
  }

  if (m.normal_tex != 0)
  {
    if (auto img = GetTextureImage(m.normal_tex, kChanRgba))
    {
      mat->SetNormalMap("ext_tex_norm_" + std::to_string(m.normal_tex), img);
    }
  }

  if (m.metallic_roughness_tex != 0)
  {
    if (auto rImg = GetTextureImage(m.metallic_roughness_tex, kChanRoughnessG))
    {
      mat->SetRoughnessMap("ext_tex_rough_" + std::to_string(m.metallic_roughness_tex), rImg);
    }
    if (auto mImg = GetTextureImage(m.metallic_roughness_tex, kChanMetalnessB))
    {
      mat->SetMetalnessMap("ext_tex_metal_" + std::to_string(m.metallic_roughness_tex), mImg);
    }
  }

  if (m.emissive_tex != 0)
  {
    if (auto img = GetTextureImage(m.emissive_tex, kChanRgba))
    {
      mat->SetEmissiveMap("ext_tex_emis_" + std::to_string(m.emissive_tex), img);
    }
  }

  return mat;
}

void Ogre2ExternalRenderer::HandleSpawnVisual(const SpawnVisualWire &sv, const std::string &uri)
{
  if (!scene_) return;

  // Ensure parent visual group exists for parent_entity_id
  auto &vg = visuals_[sv.parent_entity_id];
  if (!vg.parentNode)
  {
    vg.parentNode = scene_->CreateVisual(
        "ext_parent_" + std::to_string(sv.parent_entity_id) + "_" + std::to_string(nextUid_++));
    vg.parentNode->SetWorldPose(FromPoseWire(sv.parent_pose));
    scene_->RootVisual()->AddChild(vg.parentNode);
  }
  else
  {
    vg.parentNode->SetWorldPose(FromPoseWire(sv.parent_pose));
  }

  rendering::GeometryPtr geom;
  gz::math::Vector3d scale(1.0, 1.0, 1.0);
  bool applyOverrideMaterial = true;

  switch (static_cast<VisualKind>(sv.kind))
  {
    case VisualKind::Box:
      geom = scene_->CreateBox();
      scale.Set(sv.params[0], sv.params[1], sv.params[2]);
      break;

    case VisualKind::Sphere:
      geom = scene_->CreateSphere();
      scale.Set(sv.params[0] * 2.0, sv.params[0] * 2.0, sv.params[0] * 2.0);
      break;

    case VisualKind::Cylinder:
      geom = scene_->CreateCylinder();
      scale.Set(sv.params[0] * 2.0, sv.params[0] * 2.0, sv.params[1]);
      break;

    case VisualKind::Capsule:
    {
      auto cap = scene_->CreateCapsule();
      cap->SetRadius(sv.params[0]);
      cap->SetLength(sv.params[1]);
      geom = cap;
      break;
    }

    case VisualKind::Plane:
      geom = scene_->CreatePlane();
      scale.Set(sv.params[0], sv.params[1], 1.0);
      break;

    case VisualKind::Cone:
      geom = scene_->CreateCone();
      scale.Set(sv.params[0] * 2.0, sv.params[0] * 2.0, sv.params[1]);
      break;

    case VisualKind::Ellipsoid:
      geom = scene_->CreateSphere();
      scale.Set(sv.params[0] * 2.0, sv.params[1] * 2.0, sv.params[2] * 2.0);
      break;

    case VisualKind::StreamedMesh:
    {
      auto it = streamedMeshes_.find(sv.mesh_id);
      if (it == streamedMeshes_.end() || !it->second) return;
      rendering::MeshDescriptor desc;
      desc.meshName = streamedMeshNames_[sv.mesh_id];
      desc.mesh = it->second.get();
      geom = scene_->CreateMesh(desc);
      scale.Set(sv.params[0], sv.params[1], sv.params[2]);
      break;
    }

    case VisualKind::GltfUri:
    {
      if (uri.empty() || !fs::exists(uri)) return;
      const common::Mesh *mesh = common::MeshManager::Instance()->Load(uri);
      if (!mesh) return;
      rendering::MeshDescriptor desc;
      desc.meshName = uri;
      desc.mesh = mesh;
      geom = scene_->CreateMesh(desc);
      scale.Set(sv.params[0], sv.params[1], sv.params[2]);
      applyOverrideMaterial = false;  // Keep glTF's embedded PBR materials
      break;
    }
  }

  if (!geom) return;

  auto childVis = scene_->CreateVisual(
      "ext_vis_" + std::to_string(sv.visual_id) + "_" + std::to_string(nextUid_++));
  childVis->AddGeometry(geom);
  childVis->SetLocalPose(FromPoseWire(sv.local_pose));
  childVis->SetLocalScale(scale);

  if (applyOverrideMaterial)
  {
    if (auto mat = BuildMaterial(sv.material, sv.double_sided, sv.alpha_mode))
    {
      childVis->SetMaterial(mat, true);
      scene_->DestroyMaterial(mat);
    }
  }

  vg.parentNode->AddChild(childVis);
  vg.children.push_back(childVis);
}

void Ogre2ExternalRenderer::HandleDespawnEntity(uint64_t entityId)
{
  if (!scene_) return;

  if (auto it = visuals_.find(entityId); it != visuals_.end())
  {
    if (it->second.parentNode) scene_->DestroyVisual(it->second.parentNode, true);
    visuals_.erase(it);
  }
  if (auto it = lights_.find(entityId); it != lights_.end())
  {
    if (it->second) scene_->DestroyLight(it->second);
    lights_.erase(it);
    lightOrigShadows_.erase(entityId);
  }
  if (auto it = sensors_.find(entityId); it != sensors_.end())
  {
    it->second->depthConn.reset();
    it->second->rgbPcConn.reset();
    it->second->raysConn.reset();
    if (it->second->depthCam) scene_->DestroySensor(it->second->depthCam);
    if (it->second->gpuRays) scene_->DestroySensor(it->second->gpuRays);
    sensors_.erase(it);
  }
}

void Ogre2ExternalRenderer::HandleLightUpsert(const LightUpsertWire &lw)
{
  if (!scene_) return;

  if (auto it = lights_.find(lw.entity_id); it != lights_.end())
  {
    if (it->second) scene_->DestroyLight(it->second);
    lights_.erase(it);
  }

  const std::string name =
      "ext_light_" + std::to_string(lw.entity_id) + "_" + std::to_string(nextUid_++);
  rendering::LightPtr light;
  const gz::math::Vector3d dir(lw.direction[0], lw.direction[1], lw.direction[2]);

  switch (static_cast<LightType>(lw.light_type))
  {
    case LightType::Directional:
    {
      auto dl = scene_->CreateDirectionalLight(name);
      dl->SetDirection(dir);
      light = dl;
      break;
    }
    case LightType::Point:
    {
      light = scene_->CreatePointLight(name);
      break;
    }
    case LightType::Spot:
    {
      auto sl = scene_->CreateSpotLight(name);
      sl->SetDirection(dir);
      sl->SetInnerAngle(lw.inner_angle);
      sl->SetOuterAngle(lw.outer_angle);
      light = sl;
      break;
    }
    case LightType::Rect:
    {
      // Ogre2 gz-rendering has no native rect area light; approximate with a downward point light
      light = scene_->CreatePointLight(name);
      break;
    }
  }

  if (!light) return;

  light->SetLocalPose(FromPoseWire(lw.pose));
  light->SetDiffuseColor(lw.color[0], lw.color[1], lw.color[2]);
  light->SetSpecularColor(lw.color[0] * 0.5f, lw.color[1] * 0.5f, lw.color[2] * 0.5f);
  if (static_cast<LightType>(lw.light_type) == LightType::Rect)
  {
    light->SetIntensity(std::clamp(lw.intensity / 400.0f, 0.25f, 4.0f));
    light->SetAttenuationRange(lw.range > 0.0f ? lw.range : 25.0f);
    light->SetAttenuationConstant(0.5);
    light->SetAttenuationLinear(0.05);
    light->SetAttenuationQuadratic(0.01);
  }
  else
  {
    light->SetIntensity(lw.intensity);
    light->SetAttenuationRange(lw.range);
    light->SetAttenuationConstant(lw.atten_constant);
    light->SetAttenuationLinear(lw.atten_linear);
    light->SetAttenuationQuadratic(lw.atten_quadratic);
  }

  const bool origShadows = (lw.cast_shadows != 0);
  lightOrigShadows_[lw.entity_id] = origShadows;
  const bool allowShadows = (qualityFlags_ & kOgre2Shadows) != 0;
  light->SetCastShadows(origShadows && allowShadows);

  scene_->RootVisual()->AddChild(light);
  lights_[lw.entity_id] = light;
}

void Ogre2ExternalRenderer::HandleTransformBatch(const uint8_t *items, uint32_t count)
{
  for (uint32_t i = 0; i < count; ++i)
  {
    TransformItemWire item{};
    std::memcpy(&item, items + static_cast<size_t>(i) * sizeof(TransformItemWire), sizeof(item));
    if (auto it = visuals_.find(item.entity_id); it != visuals_.end() && it->second.parentNode)
    {
      it->second.parentNode->SetWorldPose(FromPoseWire(item.pose));
    }
  }
}

void Ogre2ExternalRenderer::HandleSensorUpsert(const SensorUpsertWire &su)
{
  if (!scene_) return;

  // Update pose if sensor already exists with identical geometry
  if (auto it = sensors_.find(su.entity_id); it != sensors_.end())
  {
    auto &existing = *it->second;
    if (existing.config.kind == su.kind &&
        existing.config.width == su.width &&
        existing.config.height == su.height)
    {
      existing.config = su;
      const auto pose = FromPoseWire(su.pose);
      if (existing.depthCam) existing.depthCam->SetWorldPose(pose);
      if (existing.gpuRays) existing.gpuRays->SetWorldPose(pose);
      return;
    }
    // Recreate if dimensions changed
    HandleDespawnEntity(su.entity_id);
  }

  auto state = std::make_unique<SensorState>();
  state->entityId = su.entity_id;
  state->kind = static_cast<SensorKind>(su.kind);
  state->config = su;
  const auto pose = FromPoseWire(su.pose);
  const std::string name =
      "ext_sensor_" + std::to_string(su.entity_id) + "_" + std::to_string(nextUid_++);

  if (state->kind == SensorKind::RgbdCamera)
  {
    auto cam = scene_->CreateDepthCamera(name);
    if (!cam) return;
    const uint32_t w = std::max(1u, su.width);
    const uint32_t h = std::max(1u, su.height);
    cam->SetImageWidth(w);
    cam->SetImageHeight(h);
    cam->SetNearClipPlane(su.near_clip > 0.0f ? su.near_clip : 0.05);
    cam->SetFarClipPlane(su.far_clip > 0.0f ? su.far_clip : 100.0);
    if (su.depth_near > 0.0f) cam->SetDepthNearClipPlane(su.depth_near);
    if (su.depth_far > 0.0f) cam->SetDepthFarClipPlane(su.depth_far);
    cam->SetAspectRatio(static_cast<double>(w) / static_cast<double>(h));
    cam->SetHFOV(su.hfov > 0.01f ? su.hfov : 1.0472);
    cam->SetAntiAliasing(2);
    cam->CreateDepthTexture();
    cam->SetWorldPose(pose);
    scene_->RootVisual()->AddChild(cam);

    SensorState *raw = state.get();
    state->depthConn = cam->ConnectNewDepthFrame(
        [raw](const float *scan, unsigned int width, unsigned int height,
              unsigned int /*channels*/, const std::string & /*fmt*/) {
          const size_t n = static_cast<size_t>(width) * height;
          raw->depthBuf.resize(n);
          std::memcpy(raw->depthBuf.data(), scan, n * sizeof(float));
          raw->gotDepth = true;
        });

    state->rgbPcConn = cam->ConnectNewRgbPointCloud(
        [raw](const float *scan, unsigned int width, unsigned int height,
              unsigned int channels, const std::string & /*fmt*/) {
          if (channels < 4) return;
          const size_t n = static_cast<size_t>(width) * height;
          raw->rgbBuf.resize(n * 3u);
          for (size_t i = 0; i < n; ++i)
          {
            uint8_t r = 0, g = 0, b = 0;
            DecodeRGBAFromFloat(scan[i * channels + 3], r, g, b);
            raw->rgbBuf[i * 3u + 0] = r;
            raw->rgbBuf[i * 3u + 1] = g;
            raw->rgbBuf[i * 3u + 2] = b;
          }
          raw->gotRgb = true;
        });

    state->depthCam = cam;
    std::cerr << "[gz_ogre2_renderer] Created shared-scene Ogre2 DepthCamera "
              << w << "x" << h << " (entity=" << su.entity_id << ")" << std::endl;
  }
  else if (state->kind == SensorKind::GpuLidar)
  {
    auto rays = scene_->CreateGpuRays(name);
    if (!rays) return;
    const uint32_t w = std::max(1u, su.width);
    const uint32_t h = std::max(1u, su.height);
    rays->SetNearClipPlane(su.near_clip > 0.0f ? su.near_clip : 0.08);
    rays->SetFarClipPlane(su.far_clip > 0.0f ? su.far_clip : 30.0);
    rays->SetClamp(false);
    rays->SetAngleMin(su.h_angle_min);
    rays->SetAngleMax(su.h_angle_max);
    rays->SetVerticalAngleMin(su.v_angle_min);
    rays->SetVerticalAngleMax(su.v_angle_max);
    rays->SetRayCount(w);
    rays->SetVerticalRayCount(h);
    rays->SetWorldPose(pose);
    scene_->RootVisual()->AddChild(rays);

    SensorState *raw = state.get();
    state->raysConn = rays->ConnectNewGpuRaysFrame(
        [raw](const float *scan, unsigned int width, unsigned int height,
              unsigned int channels, const std::string & /*fmt*/) {
          if (channels < 2) return;
          const size_t n = static_cast<size_t>(width) * height;
          raw->depthBuf.resize(n);
          raw->intensityBuf.resize(n);
          for (size_t i = 0; i < n; ++i)
          {
            raw->depthBuf[i] = scan[i * channels + 0];
            raw->intensityBuf[i] = scan[i * channels + 1];
          }
          raw->gotRays = true;
        });

    state->gpuRays = rays;
    std::cerr << "[gz_ogre2_renderer] Created shared-scene Ogre2 GpuRays "
              << w << "x" << h << " (entity=" << su.entity_id << ")" << std::endl;
  }

  sensors_[su.entity_id] = std::move(state);
}

// ---------------------------------------------------------------------------
// GUI Input handling
// ---------------------------------------------------------------------------

void Ogre2ExternalRenderer::HandleInputPacket(const uint8_t *data, size_t len)
{
  if (len < sizeof(MsgHeader) + sizeof(GuiInputWire)) return;
  MsgHeader hdr{};
  std::memcpy(&hdr, data, sizeof(hdr));
  if (hdr.magic != kProtocolMagic ||
      hdr.msg_type != static_cast<uint16_t>(MsgType::GuiInput))
    return;

  GuiInputWire ev{};
  std::memcpy(&ev, data + sizeof(hdr), sizeof(ev));

  switch (static_cast<InputKind>(ev.kind))
  {
    case InputKind::MouseDown:
      orbit_.lastX = ev.x;
      orbit_.lastY = ev.y;
      if (ev.button == 1 && (ev.modifiers & 1u) == 0)
        orbit_.draggingOrbit = true;
      else if (ev.button == 2 || ev.button == 4 || (ev.button == 1 && (ev.modifiers & 1u) != 0))
        orbit_.draggingPan = true;
      break;

    case InputKind::MouseUp:
      orbit_.draggingOrbit = false;
      orbit_.draggingPan = false;
      break;

    case InputKind::MouseMove:
    {
      const double dx = ev.dx;
      const double dy = ev.dy;
      if (orbit_.draggingOrbit)
      {
        orbit_.useExactPose = false;
        orbit_.yaw -= dx * 0.006;
        orbit_.pitch = std::clamp(orbit_.pitch + dy * 0.006, -1.52, 1.52);
        orbit_.dirty = true;
      }
      else if (orbit_.draggingPan)
      {
        orbit_.useExactPose = false;
        const auto pose = orbit_.ComputePose();
        const auto left = pose.Rot().RotateVector(gz::math::Vector3d::UnitY);
        const auto up = pose.Rot().RotateVector(gz::math::Vector3d::UnitZ);
        const double scale = orbit_.distance * 0.0018;
        orbit_.focus += (left * dx + up * dy) * scale;
        orbit_.dirty = true;
      }
      orbit_.lastX = ev.x;
      orbit_.lastY = ev.y;
      break;
    }

    case InputKind::Wheel:
      if (std::abs(ev.dy) > 0.01f)
      {
        orbit_.useExactPose = false;
        orbit_.distance = std::clamp(
            orbit_.distance * std::exp(-static_cast<double>(ev.dy) * 0.0012), 0.25, 250.0);
        orbit_.dirty = true;
      }
      break;

    case InputKind::Resize:
    {
      if (opts_.noViewport || !viewportCam_) break;
      const float dpr = (ev.dpr > 0.5f && ev.dpr < 4.0f) ? ev.dpr : 1.0f;
      const uint32_t pw = std::clamp(static_cast<uint32_t>(std::lround(ev.width * dpr)), 64u, 3840u);
      const uint32_t ph = std::clamp(static_cast<uint32_t>(std::lround(ev.height * dpr)), 64u, 2160u);
      if (pw != swapchain_.Width() || ph != swapchain_.Height())
      {
        viewportCam_->SetImageWidth(pw);
        viewportCam_->SetImageHeight(ph);
        viewportCam_->SetAspectRatio(static_cast<double>(pw) / static_cast<double>(ph));
        swapchain_.Resize(pw, ph);
        lastReadySlot_ = kSwapchainSlots;
      }
      break;
    }

    case InputKind::SetCameraPose:
      orbit_.SetFromPose(FromPoseWire(ev.camera_pose), ev.camera_hfov);
      ApplyCameraPose();
      break;

    case InputKind::ResetCamera:
      orbit_.Reset();
      ApplyCameraPose();
      break;

    case InputKind::QualityConfig:
      qualityFlags_ = ev.quality_flags;
      ApplyQualityFlags();
      break;

    case InputKind::SaveScreenshot:
    {
      if (!opts_.noViewport && lastReadySlot_ < kSwapchainSlots)
      {
        std::string outPath = "gz_ogre2_screenshot_" + std::to_string(++screenshotCounter_) + ".png";
        if (ev.path_len > 0 && len >= sizeof(hdr) + sizeof(ev) + ev.path_len)
        {
          outPath.assign(reinterpret_cast<const char *>(data + sizeof(hdr) + sizeof(ev)), ev.path_len);
        }
        if (swapchain_.SaveSlotPng(lastReadySlot_, outPath))
        {
          std::cerr << "[gz_ogre2_renderer] Saved screenshot: " << outPath << std::endl;
        }
      }
      break;
    }

    default:
      break;
  }
}

void Ogre2ExternalRenderer::ApplyCameraPose()
{
  if (!viewportCam_) return;
  viewportCam_->SetWorldPose(orbit_.ComputePose());
  viewportCam_->SetHFOV(orbit_.hfovRad);
  orbit_.dirty = false;
}

void Ogre2ExternalRenderer::ApplyQualityFlags()
{
  const bool allowShadows = (qualityFlags_ & kOgre2Shadows) != 0;
  for (auto &[id, light] : lights_)
  {
    if (!light) continue;
    const bool orig = lightOrigShadows_.count(id) ? lightOrigShadows_[id] : true;
    light->SetCastShadows(orig && allowShadows);
  }
}

// ---------------------------------------------------------------------------
// Sensor rendering (same Ogre2 Scene!)
// ---------------------------------------------------------------------------

void Ogre2ExternalRenderer::HandleSensorTrigger(const uint8_t *data, size_t len)
{
  if (len < sizeof(MsgHeader) + sizeof(SensorTriggerWire)) return;
  MsgHeader hdr{};
  std::memcpy(&hdr, data, sizeof(hdr));
  if (hdr.magic != kProtocolMagic ||
      hdr.msg_type != static_cast<uint16_t>(MsgType::SensorTrigger))
    return;

  SensorTriggerWire trig{};
  std::memcpy(&trig, data + sizeof(hdr), sizeof(trig));
  auto it = sensors_.find(trig.entity_id);
  if (it == sensors_.end() || !it->second) return;
  RenderSensor(*it->second, trig);
}

void Ogre2ExternalRenderer::RenderSensor(SensorState &sensor, const SensorTriggerWire &trig)
{
  if (!scene_ || !sensorDataPub_) return;
  const auto t0 = std::chrono::steady_clock::now();
  const auto pose = FromPoseWire(trig.pose);

  SensorDataWire sd{};
  sd.entity_id = trig.entity_id;
  sd.seq = trig.seq;
  sd.sim_time = trig.sim_time;
  sd.kind = static_cast<uint8_t>(sensor.kind);
  sd.width = sensor.config.width;
  sd.height = sensor.config.height;

  const uint8_t *rgbPtr = nullptr;
  const float *depthPtr = nullptr;
  const float *intPtr = nullptr;

  if (sensor.kind == SensorKind::RgbdCamera && sensor.depthCam)
  {
    sensor.gotDepth = false;
    sensor.gotRgb = false;
    sensor.depthCam->SetWorldPose(pose);

    scene_->PreRender();
    sensor.depthCam->Render();
    sensor.depthCam->PostRender();
    scene_->PostRender();

    const bool wantRgb = (trig.output_mask & kSensorOutRgb) != 0;
    const bool wantDepth = (trig.output_mask & kSensorOutDepth) != 0;
    if (wantRgb && sensor.gotRgb && !sensor.rgbBuf.empty())
    {
      sd.has_rgb = 1;
      sd.rgb_bytes = static_cast<uint32_t>(sensor.rgbBuf.size());
      rgbPtr = sensor.rgbBuf.data();
    }
    if (wantDepth && sensor.gotDepth && !sensor.depthBuf.empty())
    {
      sd.has_depth = 1;
      sd.depth_bytes = static_cast<uint32_t>(sensor.depthBuf.size() * sizeof(float));
      depthPtr = sensor.depthBuf.data();
    }
  }
  else if (sensor.kind == SensorKind::GpuLidar && sensor.gpuRays)
  {
    sensor.gotRays = false;
    sensor.gpuRays->SetWorldPose(pose);

    scene_->PreRender();
    sensor.gpuRays->Render();
    sensor.gpuRays->PostRender();
    scene_->PostRender();

    if (sensor.gotRays && !sensor.depthBuf.empty())
    {
      sd.has_depth = 1;
      sd.depth_bytes = static_cast<uint32_t>(sensor.depthBuf.size() * sizeof(float));
      depthPtr = sensor.depthBuf.data();
      if (!sensor.intensityBuf.empty())
      {
        sd.has_intensity = 1;
        sd.intensity_bytes = static_cast<uint32_t>(sensor.intensityBuf.size() * sizeof(float));
        intPtr = sensor.intensityBuf.data();
      }
    }
  }
  else
  {
    return;
  }

  const auto t1 = std::chrono::steady_clock::now();
  sd.render_ms = std::chrono::duration<float, std::milli>(t1 - t0).count();

  sensorBuilder_.Reset(MsgType::SensorData, 1);
  sensorBuilder_.AppendPod(sd);
  if (rgbPtr && sd.rgb_bytes > 0) sensorBuilder_.AppendBytes(rgbPtr, sd.rgb_bytes);
  if (depthPtr && sd.depth_bytes > 0) sensorBuilder_.AppendBytes(depthPtr, sd.depth_bytes);
  if (intPtr && sd.intensity_bytes > 0) sensorBuilder_.AppendBytes(intPtr, sd.intensity_bytes);
  sensorDataPub_->Publish(sensorBuilder_.Finish(), true);
}

// ---------------------------------------------------------------------------
// Viewport rendering & zero-copy GPU blit
// ---------------------------------------------------------------------------

uint32_t Ogre2ExternalRenderer::PickNextSlot() const
{
  const uint32_t qtGen = qtActiveGen_.load(std::memory_order_acquire);
  const uint32_t qtSlot = (qtGen == swapchain_.Generation())
                              ? qtActiveSlot_.load(std::memory_order_acquire)
                              : kSwapchainSlots;
  for (uint32_t s = 0; s < kSwapchainSlots; ++s)
  {
    if (s != qtSlot && s != lastReadySlot_) return s;
  }
  for (uint32_t s = 0; s < kSwapchainSlots; ++s)
  {
    if (s != qtSlot) return s;
  }
  return 0;
}

bool Ogre2ExternalRenderer::RenderViewportFrame(float &outRenderMs)
{
  if (!scene_ || !viewportCam_ || !swapchain_.IsInitialized()) return false;

  const auto t0 = std::chrono::steady_clock::now();

  scene_->PreRender();
  viewportCam_->Render();
  viewportCam_->PostRender();
  scene_->PostRender();

  const uint32_t srcGlTex = viewportCam_->RenderTextureGLId();
  if (srcGlTex == 0) return false;

  const uint32_t slot = PickNextSlot();
  if (!swapchain_.BlitFromOgreTexture(
          srcGlTex, slot, viewportCam_->ImageWidth(), viewportCam_->ImageHeight()))
  {
    return false;
  }

  const auto t1 = std::chrono::steady_clock::now();
  outRenderMs = std::chrono::duration<float, std::milli>(t1 - t0).count();

  const double dtMs = std::chrono::duration<double, std::milli>(t1 - lastFrameTime_).count();
  lastFrameTime_ = t1;
  if (dtMs > 0.1 && dtMs < 2000.0)
  {
    emaFrameMs_ = emaFrameMs_ * 0.9 + dtMs * 0.1;
  }

  lastReadySlot_ = slot;
  frameId_ += 1;

  if (framePub_)
  {
    FrameReadyWire fw{};
    fw.generation = swapchain_.Generation();
    fw.slot = slot;
    fw.width = swapchain_.Width();
    fw.height = swapchain_.Height();
    fw.frame_id = frameId_;
    fw.render_ms = outRenderMs;
    fw.fps = (emaFrameMs_ > 0.05) ? static_cast<float>(1000.0 / emaFrameMs_) : 0.0f;
    fw.entity_count = static_cast<uint32_t>(visuals_.size());
    fw.quality_flags = qualityFlags_;
    fw.backend = static_cast<uint8_t>(RendererBackend::Ogre2);
    fw.refining = 0;
    fw.sample_count = 0;

    pktBuilder_.Reset(MsgType::FrameReady, 1);
    pktBuilder_.AppendPod(fw);
    framePub_->Publish(pktBuilder_.Finish(), false);
  }

  return true;
}

}  // namespace gz::ext_render::ogre2
