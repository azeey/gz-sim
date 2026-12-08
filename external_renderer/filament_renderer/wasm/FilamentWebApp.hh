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
#ifndef GZ_EXTERNAL_RENDERER_FILAMENT_WASM_FILAMENT_WEB_APP_HH_
#define GZ_EXTERNAL_RENDERER_FILAMENT_WASM_FILAMENT_WEB_APP_HH_

#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <gz/math/Matrix4.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/rendering/remote/RemoteProtocol.hh>

#include "BvhRaytracer.hh"
#include "FilamentSceneEngine.hh"
#include "SabBridge.hh"

namespace gz::ext_render::filament_wasm
{

namespace proto = gz::rendering::remote;
namespace fsrv = gz::ext_render::filament_server;

/// \brief Single-threaded Emscripten WebGL2 Wire Protocol v2 Serverless Renderer.
///
/// Reuses FilamentSceneEngine + BvhRaytracer directly on the browser main thread:
/// - Renders the interactive viewport directly onto the HTML <canvas> WebGL2
///   SwapChain (zero viewport readback).
/// - Polls `sab_control` (`sim_to_ren`) non-blockingly each rAF and replies on
///   `ren_to_sim` + `Atomics.notify` to wake `gz_sim_worker`.
/// - Executes Camera / DepthCamera / RgbdCamera / GpuRays (CPU BVH) / Thermal /
///   Segmentation sensors directly into `sab_sensor_pool` 4-slot Dekker rings
///   (`BufferKind::SharedArrayBuffer = 5`).
/// - Streams `.glb`/`.gltf`, textures, and `.hdr` env maps asynchronously over
///   HTTP `fetch()` anchored to `assetBaseUrl`.
class FilamentWebApp
{
 public:
  static FilamentWebApp &Instance();

  bool StartSab(
      const std::string &_canvasSelector,
      const std::string &_assetBaseUrl,
      const std::string &_envMapUrl,
      const std::string &_qualityStr);

  void TickFrame();

  // Live settings & environment
  void SetEnvMap(const std::string &_url);
  void SetQualityTier(const std::string &_tier);
  void SetFeature(uint32_t _mask, uint32_t _values);
  void SetExposureEv(float _ev100);
  void SetIblIntensity(float _lux);
  void ResetDefaults();

  // Camera & viewport control
  void SetCameraPose(
      double _px, double _py, double _pz,
      double _qx, double _qy, double _qz, double _qw);
  void OrbitPanZoom(uint32_t _mode, float _dx, float _dy);
  void ResetCamera();
  void SetViewportSize(uint32_t _width, uint32_t _height);

  // Interactive picking & overlays
  void SetSelectedEntity(uint64_t _entityId);
  void ClearSelection();
  void SetForceArrow(
      bool _visible,
      float _sx, float _sy, float _sz,
      float _ex, float _ey, float _ez);
  void SetTransformGizmo(
      uint32_t _mode, bool _visible,
      float _px, float _py, float _pz,
      float _qx, float _qy, float _qz, float _qw,
      float _scale, uint32_t _activeAxis);
  std::string GetEntityPoseJson(uint64_t _entityId);
  std::string RayPickJson(float _u, float _v);
  std::string UnprojectDragPointJson(
      float _u, float _v, float _ax, float _ay, float _az);

  // JSON telemetry getters
  std::string GetRendererSettingsJson();
  std::string GetLiveStatsJson();
  std::string GetSensorStatsJson();
  std::string GetSceneEntitiesJson();
  std::string GetCameraPoseJson();

  // Async fetch completion callbacks invoked from JS
  void OnFetchedSingleAsset(
      uint32_t _reqId, bool _ok, const uint8_t *_data, size_t _len);
  void OnFetchedGltfBundle(
      uint32_t _reqId,
      bool _ok,
      const uint8_t *_mainData,
      size_t _mainLen,
      const std::vector<std::pair<std::string, std::vector<uint8_t>>> &_extFiles);

 private:
  FilamentWebApp() = default;
  ~FilamentWebApp() = default;

  using Clock = std::chrono::steady_clock;

  struct MaterialRecord
  {
    proto::MaterialUpsert spec;
    fsrv::MaterialParamsCache params;
  };

  struct NodeRecord
  {
    proto::NodeUpsert spec;
    std::unique_ptr<fsrv::FilamentVisualHandle> visual;
    gz::math::Vector3d geomScale{1.0, 1.0, 1.0};
    fsrv::MaterialParamsCache baseMaterial;
    bool hasCustomMaterial = false;
    bool isGuiOverlay = false;
    bool appliedDepthCheck = true;
    float appliedTransparency = 0.0f;
    bool hasVelocity = false;
    gz::math::Vector3d linearVel{0.0, 0.0, 0.0};
    gz::math::Vector3d angularVel{0.0, 0.0, 0.0};
    std::string pendingMeshUri;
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
  };

  struct LightRecord
  {
    proto::LightUpsert spec;
    std::unique_ptr<fsrv::FilamentLightHandle> handle;
  };

  struct SensorRecord
  {
    proto::SensorUpsert spec;
    std::string namespacePrefix;
    std::unique_ptr<fsrv::FilamentCameraView> camView;
    gz::math::Pose3d lastWorldPose;
    std::vector<uint8_t> rgbaBuf;
    std::vector<float> depthBuf;
    std::vector<float> intensityBuf;
    std::vector<uint16_t> thermalBuf;
    std::vector<uint32_t> semanticBuf;
    std::vector<uint8_t> segRgbBuf;
    uint32_t maxDepthLutW = 0;
    uint32_t maxDepthLutH = 0;
    double maxDepthLutHfov = 0.0;
    double maxDepthLutFar = 0.0;
    std::vector<float> maxDepthLut;
  };

  struct DynamicGeomRecord
  {
    proto::DynamicGeometryUpsert spec;
    std::unique_ptr<fsrv::FilamentDynamicGeomHandle> handle;
  };

  struct NamespaceState
  {
    std::string prefix;
    std::unordered_map<uint64_t, MaterialRecord> materials;
    std::unordered_map<uint64_t, NodeRecord> nodes;
    std::unordered_map<uint64_t, LightRecord> lights;
    std::unordered_map<uint64_t, std::unique_ptr<SensorRecord>> sensors;
    std::unordered_map<uint64_t, DynamicGeomRecord> dynamicGeoms;
    std::unordered_map<uint64_t, std::vector<uint64_t>> entityToNodes;
  };

  struct ClientState
  {
    uint64_t clientId = 0;
    proto::ClientRole role = proto::ClientRole::Standalone;
    std::string namespacePrefix;
    uint64_t lastSeq = 0;
    uint64_t lastEpoch = 0;
  };

  struct OrbitCameraState
  {
    gz::math::Vector3d focus{0.0, 0.0, 0.0};
    double yaw = 0.75;
    double pitch = 0.35;
    double distance = 5.5;
    double hfov = 1.0471975511965976;
    gz::math::Vector3d initialFocus{0.0, 0.0, 0.0};
    double initialYaw = 0.75;
    double initialPitch = 0.35;
    double initialDistance = 5.5;
    double initialHfov = 1.0471975511965976;
    bool userInteracted = false;

    void SaveInitial();
    void Reset();
    void SetFromGzPose(const gz::math::Pose3d &_pose, double _hfovOverride = 0.0);
    void ApplyOrbitPanZoom(uint32_t _mode, float _dx, float _dy);
    gz::math::Pose3d ComputeGzPose() const;
  };

  enum class FetchKind : uint8_t
  {
    Hdr = 0,
    GltfMesh = 1,
    TextureSrgb = 2,
    TextureLinear = 3,
    StlMesh = 4,
  };

  struct FetchRequestMeta
  {
    FetchKind kind = FetchKind::Hdr;
    std::string cacheKey;
  };

  struct CompletedFetch
  {
    FetchKind kind = FetchKind::Hdr;
    std::string cacheKey;
    bool ok = false;
    std::vector<uint8_t> mainBytes;
    std::unordered_map<std::string, std::vector<uint8_t>> extFiles;
  };

  struct QueuedReply
  {
    uint8_t rpcKind = 0;
    uint32_t reqId = 0;
    std::vector<uint8_t> payload;
  };

  // SAB transport & RPC handlers
  void FlushPendingReplies();
  void DrainSabControl();
  void EnqueueReply(uint8_t _rpcKind, uint32_t _reqId, std::vector<uint8_t> &&_payload);

  std::vector<uint8_t> HandleHandshake(const uint8_t *_data, size_t _len);
  std::vector<std::vector<uint8_t>> HandleSnapshot(const uint8_t *_data, size_t _len);
  std::vector<uint8_t> HandleSceneMeta(const uint8_t *_data, size_t _len);
  std::vector<uint8_t> HandleRayPick(const uint8_t *_data, size_t _len);
  std::vector<uint8_t> HandleSensorBatch(const uint8_t *_data, size_t _len);
  std::vector<uint8_t> HandleViewportConfig(const uint8_t *_data, size_t _len);
  std::vector<uint8_t> HandleAssetBlob(const uint8_t *_data, size_t _len);
  std::vector<uint8_t> HandleRendererSettings(const uint8_t *_data, size_t _len);

  // Scene delta application
  void ResetSceneForReattach();
  void ApplyDeltaBatch(const proto::SceneDeltaBatch &_batch);
  void ClearNamespace(const std::string &_nsPrefix);
  void RemoveClient(uint64_t _clientId, const std::string &_nsPrefix);
  void ApplySceneConfig(const proto::SceneConfigDelta &_cfg);
  void UpsertMaterial(NamespaceState &_ns, const proto::MaterialUpsert &_m);
  void UpsertNode(NamespaceState &_ns, const proto::NodeUpsert &_n);
  bool ApplyTransform(
      NamespaceState &_ns,
      const proto::TransformUpdate &_t,
      bool &_outVisualChanged);
  void UpsertLight(NamespaceState &_ns, const proto::LightUpsert &_l);
  void UpsertSensor(NamespaceState &_ns, const proto::SensorUpsert &_s);
  void UpsertDynamicGeom(NamespaceState &_ns, const proto::DynamicGeometryUpsert &_g);
  void ApplyVisualFlags(NamespaceState &_ns, const proto::VisualFlagsUpdate &_f);

  void DestroyNode(NamespaceState &_ns, uint64_t _nodeId);
  void DestroyLight(NamespaceState &_ns, uint64_t _lightId);
  void DestroySensor(NamespaceState &_ns, uint64_t _sensorId);
  void DestroyMaterial(NamespaceState &_ns, uint64_t _matId);
  void DestroyDynamicGeom(NamespaceState &_ns, uint64_t _geomId);

  // Async HTTP asset streaming
  void RequestFetchHdr(const std::string &_uriOrUrl);
  void RequestFetchGltfMesh(const std::string &_uri);
  void RequestFetchStlMesh(const std::string &_uri);
  void RequestFetchTexture(const std::string &_uri, bool _srgb);
  void DrainCompletedFetches();
  std::string BuildAssetResolveUrl(const std::string &_uri, bool _jsonMode = false) const;

  // Hierarchy, BVH, depth & overlays
  NamespaceState &GetOrCreateNamespace(const std::string &_prefix);
  NamespaceState *FindNamespace(const std::string &_prefix);
  const NamespaceState *FindNamespace(const std::string &_prefix) const;
  ::utils::Entity ResolveParentEntity(const NamespaceState &_ns, uint64_t _parentId) const;
  const NodeRecord *FindNodeInScope(const NamespaceState &_ns, uint64_t _nodeId) const;
  const MaterialRecord *ResolveMaterial(const NamespaceState &_ns, uint64_t _matId) const;
  fsrv::MaterialParamsCache BuildMaterialParams(const proto::MaterialUpsert &_m);
  gz::math::Matrix4d ComputeNodeWorldMatrix(
      const NamespaceState &_ns,
      uint64_t _nodeId,
      bool _includeLeafGeomScale = true) const;
  gz::math::Pose3d ComputeNodeWorldPose(const NamespaceState &_ns, uint64_t _nodeId) const;
  EffectiveNodeState ComputeEffectiveNodeState(
      const NamespaceState &_ns, const NodeRecord &_rec) const;
  void RefreshNodeVisual(
      NamespaceState &_ns, NodeRecord &_rec, bool _forceRebuildMat);
  void RefreshDynamicGeom(
      NamespaceState &_ns, DynamicGeomRecord &_dgRec);
  void RefreshSubtree(
      NamespaceState &_ns, uint64_t _rootNodeId, bool _forceRebuildMat);
  void ReattachChildrenOf(NamespaceState &_ns, uint64_t _parentId);
  uint64_t ResolveEffectiveEntityId(const NamespaceState &_ns, uint64_t _nodeId) const;
  SensorRecord *FindSensor(uint64_t _clientId, uint64_t _sensorId);
  void CollectAllActiveVisuals(std::vector<fsrv::FilamentVisualHandle *> &_out);
  void EnsureTlasBuilt();
  void ClampDepthPlaneInPlace(
      SensorRecord &_rec, float *_depth, uint32_t _w, uint32_t _h,
      double _hfov, double _nearClip, double _farClip);
  proto::SceneMetaReply BuildSceneMetaReply();
  void SyncCanvasSize();
  void MarkViewportDirty(int _frames = 2);
  void UpdateSelectionOverlay();
  void UpdateForceArrowOverlay();
  void UpdateTransformGizmoOverlay();
  void RenderMainViewport();

  std::string canvasSelector_ = "#canvas";
  std::string assetBaseUrl_;
  std::string requestedEnvMapUrl_;
  bool initialized_ = false;
  bool mainLoopStarted_ = false;

  std::unique_ptr<fsrv::FilamentSceneEngine> engine_;
  std::unique_ptr<fsrv::FilamentCameraView> mainView_;
  uint32_t viewportWidth_ = 1280;
  uint32_t viewportHeight_ = 720;
  uint32_t explicitWidth_ = 0;
  uint32_t explicitHeight_ = 0;
  OrbitCameraState orbit_;

  SabSensorPoolManager sensorPool_;
  std::deque<QueuedReply> pendingReplies_;

  std::unordered_map<std::string, NamespaceState> namespaces_;
  std::unordered_map<uint64_t, ClientState> clients_;
  uint64_t nextClientId_ = 1;
  uint64_t authoritativeClientId_ = 0;
  bool authoritativePresent_ = false;
  uint64_t worldEpoch_ = 1;
  uint64_t worldLatestSeq_ = 0;
  proto::SceneConfigDelta lastWorldSceneConfig_;
  bool hasWorldSceneConfig_ = false;
  bool sceneHasSkyConfig_ = false;
  bool sceneSkyEnabled_ = true;

  // CPU BVH for 3D Lidar & interactive RayPick
  fsrv::SceneTlas tlas_;
  bool tlasDirty_ = true;

  // Selection wireframe & MouseDrag force arrow overlays
  uint64_t selectedEntityId_ = 0;
  uint64_t lastSelectionEntityId_ = 0;
  fsrv::BvhAabb lastSelectionAabb_;
  bool selectionOverlayDirty_ = false;
  std::unique_ptr<fsrv::FilamentDynamicGeomHandle> selectionOverlay_;
  bool forceArrowVisible_ = false;
  gz::math::Vector3d forceStartGz_{0.0, 0.0, 0.0};
  gz::math::Vector3d forceEndGz_{0.0, 0.0, 0.0};
  std::unique_ptr<fsrv::FilamentDynamicGeomHandle> forceArrowOverlay_;
  bool forceArrowDirty_ = false;

  // Interactive Translate / Rotate 3D gizmo overlay (GUI-only layer, X-ray)
  uint32_t gizmoMode_ = 0;
  bool gizmoVisible_ = false;
  gz::math::Pose3d gizmoPose_{gz::math::Pose3d::Zero};
  float gizmoScale_ = 1.0f;
  uint32_t gizmoActiveAxis_ = 0;
  bool gizmoDirty_ = false;
  std::unique_ptr<fsrv::FilamentDynamicGeomHandle> gizmoOverlay_;

  // Async HTTP fetch state
  uint32_t nextFetchId_ = 1;
  std::unordered_map<uint32_t, FetchRequestMeta> inflightById_;
  std::unordered_set<std::string> inflightKeys_;
  std::unordered_set<std::string> failedKeys_;
  std::deque<CompletedFetch> completedFetches_;

  // Viewport dirty tracking, 60 FPS ProMotion cap & telemetry
  bool viewportDirty_ = true;
  int viewportSettleFrames_ = 3;
  bool hasRenderedViewport_ = false;
  bool prevTickRendered_ = false;
  bool wasDocumentHidden_ = false;
  Clock::time_point lastViewportRenderTime_{};
  double emaFrameMs_ = 16.67;
  uint64_t renderedFrames_ = 0;
  uint64_t deltasReceived_ = 0;
  uint64_t sensorFrames_ = 0;
  uint64_t lastBatchSeq_ = 0;
};

}  // namespace gz::ext_render::filament_wasm

#endif  // GZ_EXTERNAL_RENDERER_FILAMENT_WASM_FILAMENT_WEB_APP_HH_
