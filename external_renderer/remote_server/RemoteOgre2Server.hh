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
#ifndef GZ_EXTERNAL_RENDERER_REMOTE_SERVER_REMOTE_OGRE2_SERVER_HH_
#define GZ_EXTERNAL_RENDERER_REMOTE_SERVER_REMOTE_OGRE2_SERVER_HH_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <gz/common/Event.hh>
#include <gz/common/Image.hh>
#include <gz/common/Mesh.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/DepthCamera.hh>
#include <gz/rendering/GpuRays.hh>
#include <gz/rendering/Light.hh>
#include <gz/rendering/Marker.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/RayQuery.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/SegmentationCamera.hh>
#include <gz/rendering/ThermalCamera.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/remote/RemoteProtocol.hh>
#include <gz/rendering/remote/RemoteTransport.hh>
#include <gz/rendering/remote/SensorBufferRing.hh>
#include <gz/rendering/remote/ShmViewportRing.hh>

namespace gz::ext_render::remote_server
{

struct ServerOptions
{
  std::string session = gz::rendering::remote::DefaultSessionName();
  std::string endpoint = gz::rendering::remote::DefaultEndpoint();
  uint32_t width = 1280;
  uint32_t height = 720;
  double targetFps = 60.0;  // 0 = unthrottled
#ifdef __APPLE__
  std::string backend = "metal";
#else
  std::string backend = "opengl";
#endif
  bool headless = false;
  bool enableDefaultViewport = false;
  bool hasCameraPose = false;
  gz::math::Pose3d cameraPose{5.0, -5.0, 3.0, 0.0, 0.35, 2.35};
  double cameraHfov = 1.0471975511965976;
  double clientTimeoutSec = 600.0;  // 0 = disable idle timeout GC
  std::string screenshotPath;
  uint64_t screenshotAfterFrames = 0;
  uint64_t maxFrames = 0;
  bool verbose = false;
};

/// \brief Wire Protocol v2 Reference External Renderer Server backed by
/// gz-rendering's in-process Ogre2 engine (Metal on macOS, OpenGL/Vulkan on
/// Linux) and universal Tier 1 CPU SHM Viewport Rings.
class RemoteOgre2Server
{
 public:
  explicit RemoteOgre2Server(ServerOptions _opts);
  ~RemoteOgre2Server();

  RemoteOgre2Server(const RemoteOgre2Server &) = delete;
  RemoteOgre2Server &operator=(const RemoteOgre2Server &) = delete;

  bool Init();
  int Run(std::atomic<bool> &_stopFlag);
  void Shutdown();

 private:
  using Clock = std::chrono::steady_clock;

  struct ClientSession
  {
    uint64_t clientId = 0;
    gz::rendering::remote::ClientRole role =
        gz::rendering::remote::ClientRole::Standalone;
    std::string namespacePrefix;
    std::string clientName;
    std::vector<std::string> assetRootUris;
    uint64_t lastSeq = 0;
    uint64_t lastEpoch = 0;
    Clock::time_point lastActivity{};
    bool active = true;
  };

  struct MaterialRecord
  {
    gz::rendering::remote::MaterialUpsert spec;
    gz::rendering::MaterialPtr ogreMat;
  };

  struct NodeRecord
  {
    gz::rendering::remote::NodeUpsert spec;
    std::string namespacePrefix;
    gz::rendering::VisualPtr visual;
    gz::rendering::MaterialPtr origMaterial;
    bool hasCustomMaterial = false;
    uint32_t ogreVisualId = 0;
  };

  struct DynamicGeomRecord
  {
    gz::rendering::remote::DynamicGeometryUpsert spec;
    gz::rendering::VisualPtr holderVisual;
    gz::rendering::MarkerPtr marker;
    bool hasMaterial = false;
  };

  struct LightRecord
  {
    gz::rendering::remote::LightUpsert spec;
    gz::rendering::LightPtr light;
  };

  struct SensorRecord
  {
    gz::rendering::remote::SensorUpsert spec;
    std::string namespacePrefix;

    gz::rendering::CameraPtr cam;
    gz::rendering::DepthCameraPtr depthCam;
    gz::rendering::GpuRaysPtr gpuRays;
    gz::rendering::ThermalCameraPtr thermalCam;
    gz::rendering::SegmentationCameraPtr segCam;

    gz::common::ConnectionPtr depthConn;
    gz::common::ConnectionPtr rgbPcConn;
    gz::common::ConnectionPtr raysConn;
    gz::common::ConnectionPtr thermalConn;
    gz::common::ConnectionPtr segConn;

    std::vector<uint8_t> rgbBuf;
    std::vector<uint8_t> rgbaTmpBuf;
    std::vector<float> depthBuf;
    std::vector<float> intensityBuf;
    std::vector<uint16_t> thermalBuf;
    std::vector<uint32_t> semanticBuf;
    std::vector<uint8_t> segRgbBuf;

    bool gotDepth = false;
    bool gotRgb = false;
    bool gotRays = false;
    bool gotThermal = false;
    bool gotSeg = false;

    // Persistent 4-slot external sensor buffer pool (macOS IOSurfaceRing or
    // universal PosixShmRing) for zero-copy sensor handoff.
    gz::rendering::remote::SensorBufferPoolWriter bufferWriter;
    uint32_t poolId = 0;
    uint32_t poolGeneration = 0;

    // Transient main-thread direct-write destinations active only during
    // synchronous sensor Render()/PostRender() callbacks.
    float *directDepthDst = nullptr;
    size_t directDepthCap = 0;
    bool directWroteDepth = false;
    float *directIntensityDst = nullptr;
    size_t directIntensityCap = 0;
    bool directWroteIntensity = false;
    uint8_t *directRgbDst = nullptr;
    size_t directRgbCap = 0;
    bool directRgbRgba = false;
    bool directWroteRgb = false;
    uint16_t *directThermalDst = nullptr;
    size_t directThermalCap = 0;
    bool directWroteThermal = false;
    uint32_t *directSemanticDst = nullptr;
    size_t directSemanticCap = 0;
    bool directWroteSemantic = false;
  };

  struct NamespaceState
  {
    std::string prefix;
    std::unordered_map<uint64_t, MaterialRecord> materials;
    std::unordered_map<uint64_t, NodeRecord> nodes;
    std::unordered_map<uint64_t, LightRecord> lights;
    std::unordered_map<uint64_t, std::unique_ptr<SensorRecord>> sensors;
    std::unordered_map<uint64_t, DynamicGeomRecord> dynamicGeoms;
    // entity_id -> list of remote node_ids in this namespace
    std::unordered_map<uint64_t, std::vector<uint64_t>> entityToNodes;
  };

  struct VisualReverseInfo
  {
    std::string namespacePrefix;
    uint64_t nodeId = 0;
    uint64_t entityId = 0;
    std::string name;
  };

  struct ViewportKey
  {
    uint64_t clientId = 0;
    uint64_t cameraId = 0;

    bool operator==(const ViewportKey &_o) const
    {
      return clientId == _o.clientId && cameraId == _o.cameraId;
    }
  };

  struct ViewportKeyHash
  {
    size_t operator()(const ViewportKey &_k) const noexcept
    {
      const size_t h1 = std::hash<uint64_t>{}(_k.clientId);
      const size_t h2 = std::hash<uint64_t>{}(_k.cameraId);
      return h1 ^ (h2 + 0x9e3779b97f4a7c15ull + (h1 << 6) + (h1 >> 2));
    }
  };

  struct ViewportState
  {
    uint64_t clientId = 0;
    uint64_t cameraId = 0;
    std::string namespacePrefix;
    gz::rendering::remote::ViewportConfig config;
    gz::rendering::CameraPtr cam;
    bool ownsCam = true;
    gz::rendering::remote::ShmViewportWriter shmWriter;
    uint32_t generation = 0;
    uint64_t frameId = 0;
    std::shared_ptr<gz::rendering::remote::RemoteTransport::Publisher> notifyPub;
    std::vector<uint8_t> readbackBuf;
    Clock::time_point lastFrameTime{};
    double emaFrameMs = 16.6;
    bool active = true;
  };

  enum class RpcKind
  {
    Handshake,
    Snapshot,
    SceneMeta,
    RayPick,
    SensorBatch,
    ViewportConfig,
    AssetBlob,
    RendererSettings,
  };

  struct PendingRpc
  {
    RpcKind kind = RpcKind::Handshake;
    std::vector<uint8_t> reqPayload;
    // Optional direct-to-SHM reply sink (guarded by sinkMtx/sinkAlive for
    // safe early exit on Shutdown()).
    std::mutex sinkMtx;
    bool sinkAlive = false;
    const gz::rendering::remote::RemoteTransport::DirectReplySink *directSink =
        nullptr;
    std::promise<std::vector<std::vector<uint8_t>>> promise;
    Clock::time_point enqueuedAt{};
  };

  struct SensorProfileStats
  {
    bool enabled = false;
    uint64_t batches = 0;
    uint64_t totalItems = 0;
    uint64_t camCount = 0;
    uint64_t rgbdCount = 0;
    uint64_t lidarCount = 0;
    uint64_t totalReplyBytes = 0;
    double sumQueueWaitUs = 0.0;
    double sumDrainDeltasUs = 0.0;
    double sumDecodeReqUs = 0.0;
    double sumPreRenderUs = 0.0;
    double sumCamRenderUs = 0.0;
    double sumCamCopyUs = 0.0;
    double sumRgbdRenderUs = 0.0;
    double sumRgbdDepthCbUs = 0.0;
    double sumRgbdRgbCbUs = 0.0;
    double sumRgbdCopyUs = 0.0;
    double sumLidarRenderUs = 0.0;
    double sumPostRenderUs = 0.0;
    double sumEncodeUs = 0.0;
    double sumTotalHandleUs = 0.0;
    double sumZenohReplyUs = 0.0;
    void MaybeLogAndReset(bool _force = false);
  };

  // Initialization & teardown
  bool InitOgre2();
  bool InitTransport();
  void AbortPendingRpcs();

  // Main-thread dispatch helpers
  bool EnqueueRpcAndWait(
      RpcKind _kind,
      const uint8_t *_reqData,
      size_t _reqLen,
      std::vector<std::vector<uint8_t>> &_repliesOut,
      bool _highPriority = false);
  bool EnqueueSensorBatchDirectAndWait(
      const uint8_t *_reqData,
      size_t _reqLen,
      const gz::rendering::remote::RemoteTransport::DirectReplySink &_sink);

  void DrainDisconnects();
  void GarbageCollectTimedOutClients();
  void DrainDeltas();
  void ProcessSensorBatches();
  void ProcessControlRpcs();
  void RenderDueViewports();

  // Protocol v2 handlers (always executed on main Ogre2 thread)
  std::vector<uint8_t> HandleHandshake(const uint8_t *_data, size_t _len);
  std::vector<std::vector<uint8_t>> HandleSnapshot(
      const uint8_t *_data, size_t _len);
  std::vector<uint8_t> HandleSceneMeta(const uint8_t *_data, size_t _len);
  std::vector<uint8_t> HandleRayPick(const uint8_t *_data, size_t _len);
  std::vector<uint8_t> HandleSensorBatch(const uint8_t *_data, size_t _len);
  size_t HandleSensorBatchDirect(
      const uint8_t *_data,
      size_t _len,
      const gz::rendering::remote::RemoteTransport::DirectReplySink *_sink,
      std::vector<uint8_t> *_fallbackOut);
  std::vector<uint8_t> HandleViewportConfig(const uint8_t *_data, size_t _len);
  std::vector<uint8_t> HandleAssetBlob(const uint8_t *_data, size_t _len);
  std::vector<uint8_t> HandleRendererSettings(
      const uint8_t *_data, size_t _len);

  gz::rendering::remote::RendererSettings BuildRendererSettings() const;
  void ApplyShadowsEnabled(bool _enabled);

  // Scene delta application
  void ApplyDeltaBatch(const gz::rendering::remote::SceneDeltaBatch &_batch);
  void ClearNamespace(const std::string &_nsPrefix);
  void RemoveClient(uint64_t _clientId, const std::string &_nsPrefix);

  void ApplySceneConfig(const gz::rendering::remote::SceneConfigDelta &_cfg);
  void UpsertMaterial(
      NamespaceState &_ns,
      const gz::rendering::remote::MaterialUpsert &_m,
      const std::vector<std::string> &_assetRoots);
  void UpsertNode(
      NamespaceState &_ns,
      const gz::rendering::remote::NodeUpsert &_n,
      const std::vector<std::string> &_assetRoots);
  void ApplyTransform(
      NamespaceState &_ns,
      const gz::rendering::remote::TransformUpdate &_t);
  void UpsertLight(
      NamespaceState &_ns,
      const gz::rendering::remote::LightUpsert &_l);
  void UpsertSensor(
      NamespaceState &_ns,
      uint64_t _clientId,
      const gz::rendering::remote::SensorUpsert &_s);
  void UpsertDynamicGeom(
      NamespaceState &_ns,
      const gz::rendering::remote::DynamicGeometryUpsert &_g);
  void ApplyVisualFlags(
      NamespaceState &_ns,
      const gz::rendering::remote::VisualFlagsUpdate &_f);

  void DestroyNode(NamespaceState &_ns, uint64_t _nodeId);
  void DestroyLight(NamespaceState &_ns, uint64_t _lightId);
  void DestroySensor(NamespaceState &_ns, uint64_t _sensorId);
  void DestroyMaterial(NamespaceState &_ns, uint64_t _matId);
  void DestroyDynamicGeom(NamespaceState &_ns, uint64_t _geomId);

  // Helpers
  NamespaceState &GetOrCreateNamespace(const std::string &_prefix);
  NamespaceState *FindNamespace(const std::string &_prefix);
  gz::rendering::VisualPtr ResolveParentVisual(
      const NamespaceState &_ns, uint64_t _parentId);
  gz::rendering::MaterialPtr ResolveMaterial(
      const NamespaceState &_ns, uint64_t _matId);
  std::string ResolveAssetUri(
      const gz::rendering::remote::AssetRef &_ref,
      const std::vector<std::string> &_assetRoots);
  gz::rendering::MaterialPtr BuildOgreMaterial(
      const gz::rendering::remote::MaterialUpsert &_m,
      const std::vector<std::string> &_assetRoots);
  void ApplyMaterialVisualOverrides(
      NodeRecord &_rec,
      bool _setDepthCheck, bool _depthCheck,
      bool _setTransparency, float _transparency,
      bool _setCastShadows, bool _castShadows);

  SensorRecord *FindSensor(uint64_t _clientId, uint64_t _sensorId);
  gz::rendering::CameraPtr FindCameraForPick(
      uint64_t _clientId, uint64_t _cameraId);

  bool ConfigureOrResizeViewport(
      ViewportState &_vp,
      const gz::rendering::remote::ViewportConfig &_cfg,
      std::string &_errOut);
  bool RenderViewport(ViewportState &_vp, float &_outRenderMs);
  bool SaveViewportPng(const ViewportState &_vp, const std::string &_path);
  bool EnsureDefaultViewport();

  struct RenderedSensorView
  {
    uint64_t sensorId = 0;
    gz::rendering::remote::SensorKind kind =
        gz::rendering::remote::SensorKind::Camera;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t outputMask = 0;
    uint32_t pixelFormat = 0;
    float renderMs = 0.0f;
    const uint8_t *rgbPtr = nullptr;
    size_t rgbBytes = 0;
    const float *depthPtr = nullptr;
    size_t depthCount = 0;
    const float *intensityPtr = nullptr;
    size_t intensityCount = 0;
    const uint32_t *semanticPtr = nullptr;
    size_t semanticCount = 0;
    const uint16_t *thermalPtr = nullptr;
    size_t thermalCount = 0;
    gz::rendering::remote::ExternalBufferDescriptor rgbBuf;
    gz::rendering::remote::ExternalBufferDescriptor depthBuf;
    gz::rendering::remote::ExternalBufferDescriptor intensityBuf;
    gz::rendering::remote::ExternalBufferDescriptor thermalBuf;
    gz::rendering::remote::ExternalBufferDescriptor semanticBuf;
  };

  bool EnsureSensorPool(SensorRecord &_rec, uint64_t _neededSlotBytes);
  void AttachDepthRgbCallback(SensorRecord &_rec);

  RenderedSensorView ExecuteSensorRenderZeroCopy(
      SensorRecord &_rec,
      const gz::rendering::remote::SensorTriggerItem &_trig);
  gz::rendering::remote::SensorResultItem ExecuteSensorRender(
      SensorRecord &_rec,
      const gz::rendering::remote::SensorTriggerItem &_trig);

  void TouchClient(uint64_t _clientId);
  std::vector<std::string> AssetRootsForClient(uint64_t _clientId) const;
  uint64_t CapabilitiesMask() const;

  ServerOptions opts_;
  std::atomic<bool> stopping_{false};
  bool initialized_ = false;

  gz::rendering::RenderEngine *engine_ = nullptr;
  gz::rendering::ScenePtr scene_;
  gz::rendering::RayQueryPtr rayQuery_;
  bool sceneDirty_ = true;

  gz::rendering::remote::RemoteTransport transport_;

  // Thread-safe inbound queues
  std::mutex queueMtx_;
  std::condition_variable wakeCv_;
  std::deque<gz::rendering::remote::SceneDeltaBatch> deltaQueue_;
  std::deque<gz::rendering::remote::ClientDisconnect> disconnectQueue_;
  std::deque<std::shared_ptr<PendingRpc>> sensorBatchQueue_;
  std::deque<std::shared_ptr<PendingRpc>> rpcQueue_;

  // Main-thread state
  uint64_t nextClientId_ = 1;
  uint64_t nextOgreUid_ = 1;
  uint64_t worldEpoch_ = 1;
  uint64_t worldLatestSeq_ = 0;
  uint64_t authoritativeClientId_ = 0;
  bool authoritativePresent_ = false;
  gz::rendering::remote::SceneConfigDelta lastWorldSceneConfig_;
  bool hasWorldSceneConfig_ = false;

  std::unordered_map<uint64_t, ClientSession> clients_;
  std::unordered_map<std::string, NamespaceState> namespaces_;
  std::unordered_map<uint32_t, VisualReverseInfo> ogreVisualReverse_;
  std::unordered_map<uint64_t, std::unique_ptr<gz::common::Mesh>> inlineMeshes_;
  std::unordered_map<uint64_t, std::string> inlineMeshNames_;
  std::unordered_map<ViewportKey, std::unique_ptr<ViewportState>, ViewportKeyHash>
      viewports_;

  bool screenshotSaved_ = false;
  uint64_t totalViewportFrames_ = 0;
  bool shadowsEnabled_ = true;
  gz::rendering::remote::BufferKind sensorBufferKind_ =
      gz::rendering::remote::BufferKind::InlineCpu;
  uint32_t nextSensorPoolId_ = 1;
  SensorProfileStats prof_;
};

}  // namespace gz::ext_render::remote_server

#endif  // GZ_EXTERNAL_RENDERER_REMOTE_SERVER_REMOTE_OGRE2_SERVER_HH_
