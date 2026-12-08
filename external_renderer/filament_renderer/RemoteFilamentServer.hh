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
#ifndef GZ_EXTERNAL_RENDERER_FILAMENT_REMOTE_FILAMENT_SERVER_HH_
#define GZ_EXTERNAL_RENDERER_FILAMENT_REMOTE_FILAMENT_SERVER_HH_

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

#include <gz/math/Matrix4.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/rendering/remote/RemoteProtocol.hh>
#include <gz/rendering/remote/RemoteTransport.hh>
#include <gz/rendering/remote/SensorBufferRing.hh>
#include <gz/rendering/remote/ShmViewportRing.hh>

#include "BvhRaytracer.hh"
#include "FilamentSceneEngine.hh"

struct gz_inproc_api_t;

namespace gz::ext_render::filament_server
{

struct CliRectLightSpec
{
  gz::math::Pose3d pose;
  float width = 1.0f;
  float height = 1.0f;
  float r = 1.0f;
  float g = 1.0f;
  float b = 1.0f;
  float intensity = 1000.0f;
  float range = 10.0f;
};

struct FilamentServerOptions
{
  std::string session = gz::rendering::remote::DefaultSessionName();
  std::string endpoint = gz::rendering::remote::DefaultEndpoint();
  uint32_t width = 1280;
  uint32_t height = 720;
  double targetFps = 60.0;  // 0 = unthrottled
  bool enableDefaultViewport = false;
  bool hasCameraPose = false;
  gz::math::Pose3d cameraPose{5.0, -5.0, 3.0, 0.0, 0.35, 2.35};
  double cameraHfov = 1.0471975511965976;
  double clientTimeoutSec = 600.0;  // 0 = disable idle timeout GC
  std::string screenshotPath;
  uint64_t screenshotAfterFrames = 0;
  bool exitAfterScreenshot = false;
  uint64_t maxFrames = 0;
  bool verbose = false;
  bool isSensorWorker = false;
  uint32_t workerIndex = 0;
  const gz_inproc_api_t *inprocApi = nullptr;
  FilamentEngineOptions engineOpts;
  std::vector<CliRectLightSpec> rectLights;
};

/// \brief Standalone Native Google Filament Wire Protocol v2 External Renderer
/// Server (Metal on macOS, Vulkan/OpenGL on Linux) with Tier 1 CPU SHM Viewport
/// Rings, Zero-Copy IOSurface/POSIX-SHM Sensor Buffer Rings, Single-Frame
/// Batched GPU Sensor Views, and Multi-Threaded 2-Level SAH BVH Lidar/RayPick.
class RemoteFilamentServer
{
 public:
  explicit RemoteFilamentServer(FilamentServerOptions _opts);
  ~RemoteFilamentServer();

  RemoteFilamentServer(const RemoteFilamentServer &) = delete;
  RemoteFilamentServer &operator=(const RemoteFilamentServer &) = delete;

  bool Init();
  int Run(std::atomic<bool> &_stopFlag);
  void RequestStop();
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
    bool isInProc = false;
    bool active = true;
  };

  struct MaterialRecord
  {
    gz::rendering::remote::MaterialUpsert spec;
    MaterialParamsCache params;
  };

  struct NodeRecord
  {
    gz::rendering::remote::NodeUpsert spec;
    std::string namespacePrefix;
    std::unique_ptr<FilamentVisualHandle> visual;
    gz::math::Vector3d geomScale{1.0, 1.0, 1.0};
    MaterialParamsCache baseMaterial;
    bool hasCustomMaterial = false;
    bool appliedDepthCheck = true;
    float appliedTransparency = 0.0f;
    bool hasVelocity = false;
    gz::math::Vector3d linearVel{0.0, 0.0, 0.0};
    gz::math::Vector3d angularVel{0.0, 0.0, 0.0};
    bool hasLaserRetro = false;
    float laserRetro = 0.0f;
    std::string temperatureMapPath;
    bool hasTempMin = false;
    float tempMin = 0.0f;
    bool hasTempMax = false;
    float tempMax = 0.0f;
    uint64_t topLevelNodeId = 0;
  };

  struct EffectiveNodeState
  {
    bool visible = true;
    uint32_t visFlags = 0xFFFFFFFFu;
    bool isGuiOnly = false;
    bool wireframe = false;
    bool castShadows = true;
    bool depthCheck = true;
    float transparency = 0.0f;
    float renderOrder = 0.0f;
    uint32_t label = 0;
    uint64_t topLevelNodeId = 0;
    bool hasTemperature = false;
    float temperature = 295.0f;
    std::string temperatureMapPath;
    bool hasTempMin = false;
    float tempMin = 0.0f;
    bool hasTempMax = false;
    float tempMax = 0.0f;
    bool hasLaserRetro = false;
    float laserRetro = 0.0f;
  };

  struct DynamicGeomRecord
  {
    gz::rendering::remote::DynamicGeometryUpsert spec;
    std::unique_ptr<FilamentDynamicGeomHandle> handle;
  };

  struct LightRecord
  {
    gz::rendering::remote::LightUpsert spec;
    std::unique_ptr<FilamentLightHandle> handle;
  };

  struct SensorExtConfig
  {
    int antiAliasing = 0;
    double aspectRatio = 0.0;
    bool hasBackgroundColor = false;
    float backgroundColor[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    bool hasProjectionMatrix = false;
    double projectionMatrix[16] = {};
    float thermalAmbientRange = 0.0f;
    float thermalHeatSourceRange = 0.0f;
    uint32_t segBackgroundLabel = 0u;
    bool hasSegBackgroundColor = false;
    float segBackgroundColor[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    bool segColoredMap = true;
    gz::rendering::remote::BoundingBoxKind bboxType =
        gz::rendering::remote::BoundingBoxKind::Visible2D;
    WideAngleLensParams lens;
  };

  struct SensorRecord
  {
    gz::rendering::remote::SensorUpsert spec;
    SensorExtConfig ext;
    std::string namespacePrefix;
    std::unique_ptr<FilamentCameraView> camView;
    gz::math::Pose3d lastWorldPose;

    // Persistent 4-slot external sensor buffer pool (macOS IOSurfaceRing or
    // universal PosixShmRing) for zero-copy sensor handoff.
    gz::rendering::remote::SensorBufferPoolWriter bufferWriter;
    uint32_t poolId = 0;
    uint32_t poolGeneration = 0;

    // Reusable scratch buffers (only used in inline mode or flat decoding)
    std::vector<uint8_t> rgbaTmpBuf;
    std::vector<uint8_t> rgbBuf;
    std::vector<float> depthBuf;
    std::vector<float> intensityBuf;
    std::vector<uint16_t> thermalBuf;
    std::vector<uint32_t> semanticBuf;
    std::vector<uint8_t> segRgbBuf;

    // Cached per-pixel far-depth limit table for SIMD-vectorizable clamping
    uint32_t cachedSlopeW = 0;
    uint32_t cachedSlopeH = 0;
    double cachedSlopeHfov = 0.0;
    double cachedSlopeFar = 0.0;
    double cachedSlopeAspect = 0.0;
    bool cachedSlopeHasProj = false;
    std::array<double, 4> cachedSlopeProjKey{};
    std::vector<float> maxDepthLut;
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
    std::unique_ptr<FilamentCameraView> ownedCamView;
    FilamentCameraView *camView = nullptr;  // points to owned or shared sensor view
    gz::math::Pose3d worldPose;
    gz::rendering::remote::ShmViewportWriter shmWriter;
    uint32_t generation = 0;
    uint64_t frameId = 0;
    std::shared_ptr<gz::rendering::remote::RemoteTransport::Publisher> notifyPub;
    std::vector<uint8_t> readbackBuf;
    Clock::time_point lastFrameTime{};
    bool hasLastFrameTime = false;
    double emaFrameMs = 16.67;
    double emaRenderMs = 0.0;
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
    double sumGpuSubmitUs = 0.0;
    double sumLidarCpuUs = 0.0;
    double sumGpuWaitUs = 0.0;
    double sumPostProcessUs = 0.0;
    double sumEncodeUs = 0.0;
    double sumTotalHandleUs = 0.0;
    void MaybeLogAndReset(bool _force = false);
  };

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
    std::vector<gz::rendering::remote::BoundingBoxResult> boundingBoxes;
  };

  // Initialization & teardown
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

  // Protocol v2 handlers (always executed on main Filament thread)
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

  // Scene delta application
  void ApplyDeltaBatch(const gz::rendering::remote::SceneDeltaBatch &_batch);
  void ClearNamespace(const std::string &_nsPrefix);
  void RemoveClient(uint64_t _clientId, const std::string &_nsPrefix);

  void ApplySceneConfig(
      const gz::rendering::remote::SceneConfigDelta &_cfg,
      const std::vector<std::string> &_assetRoots);
  void UpsertMaterial(
      NamespaceState &_ns,
      const gz::rendering::remote::MaterialUpsert &_m,
      const std::vector<std::string> &_assetRoots);
  void UpsertNode(
      NamespaceState &_ns,
      const gz::rendering::remote::NodeUpsert &_n,
      const std::vector<std::string> &_assetRoots);
  bool ApplyTransform(
      NamespaceState &_ns,
      uint64_t _clientId,
      const gz::rendering::remote::TransformUpdate &_t);
  void SyncViewportsForCamera(
      const NamespaceState &_ns,
      uint64_t _clientId,
      uint64_t _cameraId,
      const gz::math::Pose3d &_worldPose,
      const gz::rendering::remote::SensorUpsert *_specOverride = nullptr);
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

  // Hierarchy, BVH & Asset Helpers
  NamespaceState &GetOrCreateNamespace(const std::string &_prefix);
  NamespaceState *FindNamespace(const std::string &_prefix);
  const NamespaceState *FindNamespace(const std::string &_prefix) const;
  ::utils::Entity ResolveParentEntity(
      const NamespaceState &_ns, uint64_t _parentId) const;
  const NodeRecord *FindNodeInScope(
      const NamespaceState &_ns, uint64_t _nodeId) const;
  const MaterialRecord *ResolveMaterial(
      const NamespaceState &_ns, uint64_t _matId) const;
  MaterialParamsCache BuildMaterialParams(
      const gz::rendering::remote::MaterialUpsert &_m,
      const std::vector<std::string> &_assetRoots);
  std::string ResolveAssetUri(
      const gz::rendering::remote::AssetRef &_ref,
      const std::vector<std::string> &_assetRoots) const;

  gz::math::Matrix4d ComputeNodeWorldMatrix(
      const NamespaceState &_ns,
      uint64_t _nodeId,
      bool _includeLeafGeomScale = true) const;
  gz::math::Pose3d ComputeNodeWorldPose(
      const NamespaceState &_ns, uint64_t _nodeId) const;
  EffectiveNodeState ComputeEffectiveNodeState(
      const NamespaceState &_ns, const NodeRecord &_rec) const;
  void RefreshNodeVisual(
      NamespaceState &_ns, NodeRecord &_rec, bool _forceRebuildMat);
  void RefreshDynamicGeom(
      NamespaceState &_ns, DynamicGeomRecord &_dgRec);
  void RefreshSubtree(
      NamespaceState &_ns, uint64_t _rootNodeId, bool _forceRebuildMat);
  void ReattachChildrenOf(NamespaceState &_ns, uint64_t _parentId);
  struct ActiveVisualRef
  {
    NamespaceState *ns = nullptr;
    uint64_t nodeId = 0;
    NodeRecord *rec = nullptr;
    FilamentVisualHandle *vis = nullptr;
  };

  uint64_t ResolveEffectiveEntityId(
      const NamespaceState &_ns, uint64_t _nodeId) const;
  void CollectAllActiveVisuals(std::vector<FilamentVisualHandle *> &_out);
  void CollectAllActiveVisualRefs(std::vector<ActiveVisualRef> &_out);
  uint16_t GetOrAllocPanopticInstanceId(uint64_t _groupKey);
  static SensorExtConfig ParseSensorExtConfig(
      const gz::rendering::remote::SensorUpsert &_s);
  void EnsureTlasBuilt();

  SensorRecord *FindSensor(uint64_t _clientId, uint64_t _sensorId);
  bool FindCameraForPick(
      uint64_t _clientId,
      uint64_t _cameraId,
      gz::math::Pose3d &_outPose,
      uint32_t &_outW,
      uint32_t &_outH,
      double &_outHfov,
      bool &_outOrtho);

  bool EnsureSensorPool(
      SensorRecord &_rec,
      uint64_t _neededSlotBytes,
      bool _preferInProc = false);
  void ClampDepthPlaneInPlace(
      SensorRecord &_rec,
      float *_depth,
      uint32_t _w,
      uint32_t _h,
      double _hfov,
      double _nearClip,
      double _farClip);

  // Viewport helpers
  bool EnsureDefaultViewport();
  bool ConfigureOrResizeViewport(
      ViewportState &_vp,
      const gz::rendering::remote::ViewportConfig &_cfg,
      std::string &_errOut);
  bool RenderViewport(ViewportState &_vp, float &_outRenderMs);
  bool SaveViewportPng(const ViewportState &_vp, const std::string &_path);

  void TouchClient(uint64_t _clientId);
  std::vector<std::string> AssetRootsForClient(uint64_t _clientId) const;
  uint64_t CapabilitiesMask() const;

  FilamentServerOptions opts_;
  std::atomic<bool> stopping_{false};
  bool initialized_ = false;

  std::unique_ptr<FilamentSceneEngine> engine_;
  SceneTlas tlas_;
  bool tlasDirty_ = true;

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
  uint64_t worldEpoch_ = 1;
  uint64_t worldLatestSeq_ = 0;
  uint64_t authoritativeClientId_ = 0;
  bool authoritativePresent_ = false;
  gz::rendering::remote::SceneConfigDelta lastWorldSceneConfig_;
  bool hasWorldSceneConfig_ = false;

  std::unordered_map<uint64_t, ClientSession> clients_;
  std::unordered_map<std::string, NamespaceState> namespaces_;
  std::unordered_map<ViewportKey, std::unique_ptr<ViewportState>, ViewportKeyHash>
      viewports_;

  bool screenshotSaved_ = false;
  uint64_t totalViewportFrames_ = 0;
  uint64_t sceneViewportFrames_ = 0;
  gz::rendering::remote::BufferKind sensorBufferKind_ =
      gz::rendering::remote::BufferKind::InlineCpu;
  uint32_t serverInstanceId_ = 1;
  uint32_t nextSensorPoolId_ = 1;
  std::unordered_map<uint64_t, uint16_t> panopticGroupToInstId_;
  uint16_t nextPanopticInstId_ = 1u;
  SensorProfileStats prof_;
};

}  // namespace gz::ext_render::filament_server

#endif  // GZ_EXTERNAL_RENDERER_FILAMENT_REMOTE_FILAMENT_SERVER_HH_
