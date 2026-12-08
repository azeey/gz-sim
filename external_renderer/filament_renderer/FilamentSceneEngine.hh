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
#ifndef GZ_EXTERNAL_RENDERER_FILAMENT_SCENE_ENGINE_HH_
#define GZ_EXTERNAL_RENDERER_FILAMENT_SCENE_ENGINE_HH_

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <filament/Box.h>
#include <filament/Camera.h>
#include <filament/ColorGrading.h>
#include <filament/Engine.h>
#include <filament/IndexBuffer.h>
#include <filament/IndirectLight.h>
#include <filament/LightManager.h>
#include <filament/Material.h>
#include <filament/MaterialInstance.h>
#include <filament/RenderTarget.h>
#include <filament/Renderer.h>
#include <filament/Scene.h>
#include <filament/Skybox.h>
#include <filament/SwapChain.h>
#include <filament/Texture.h>
#include <filament/TransformManager.h>
#include <filament/VertexBuffer.h>
#include <filament/View.h>
#include <gltfio/AssetLoader.h>
#include <gltfio/FilamentAsset.h>
#include <gltfio/FilamentInstance.h>
#include <gltfio/MaterialProvider.h>
#include <gltfio/ResourceLoader.h>
#include <gltfio/TextureProvider.h>
#include <math/mat4.h>
#include <math/vec3.h>
#include <math/vec4.h>
#include <utils/Entity.h>
#include <utils/NameComponentManager.h>

#include <gz/math/AxisAlignedBox.hh>
#include <gz/math/Matrix4.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/rendering/remote/RemoteProtocol.hh>

#include "BvhRaytracer.hh"

namespace gz::ext_render::filament_server
{

/// \brief True when Gazebo visibility flags belong strictly to GUI-only
/// overlays (GZ_VISIBILITY_GUI == 0x1u, optionally combined with
/// GZ_VISIBILITY_SELECTABLE == 0x2u, with no world/sensor bits set).
inline bool IsGuiOnlyVisibilityFlags(uint32_t _flags) noexcept
{
  return (_flags & 0x1u) != 0u && (_flags & ~0x3u) == 0u;
}

struct FilamentEngineOptions
{
#ifdef __EMSCRIPTEN__
  std::string backend = "webgl2";
#elif defined(__APPLE__)
  std::string backend = "metal";
#else
  std::string backend = "vulkan";
#endif
  std::string canvasSelector = "#canvas";
  std::string materialsDir;
  gz::rendering::remote::QualityTier quality =
      gz::rendering::remote::QualityTier::High;
  std::string envMapPath;
  bool hasIblIntensityOverride = false;
  float iblIntensityLux = 1000.0f;
  bool hasExposureOverride = false;
  float exposureEv = 9.7f;
  bool noDefaultIbl = false;
  bool hasGiOverride = false;
  bool giOverride = true;
  bool hasBloomOverride = false;
  bool bloomOverride = true;
  bool isSensorWorker = false;
  bool verbose = false;
};

struct QualitySettingsState
{
  gz::rendering::remote::QualityTier tier =
      gz::rendering::remote::QualityTier::High;
  uint32_t enabledFeatures = 0;
  uint32_t supportedFeatures = 0;
  float exposureEv = 9.7f;
  float iblIntensityLux = 1000.0f;
};

/// \brief Offscreen render target pair (color + depth attachments).
struct OffscreenTarget
{
  uint32_t width = 0;
  uint32_t height = 0;
  filament::Texture::InternalFormat colorFormat =
      filament::Texture::InternalFormat::RGBA8;
  filament::Texture *colorTex = nullptr;
  filament::Texture *depthTex = nullptr;
  filament::RenderTarget *target = nullptr;
};

/// \brief Shared GPU buffers + CPU BLAS for a single submesh or primitive.
struct SharedSubMeshGpu
{
  filament::VertexBuffer *vb = nullptr;
  filament::IndexBuffer *ib = nullptr;
  filament::VertexBuffer *wireVb = nullptr;
  filament::IndexBuffer *wireIb = nullptr;
  uint32_t indexCount = 0;
  uint32_t wireIndexCount = 0;
  BvhAabb localAabb;
  std::shared_ptr<MeshBlas> blas;
};

struct MaterialParamsCache
{
  float baseColor[4] = {0.8f, 0.8f, 0.8f, 1.0f};
  float emissive[3] = {0.0f, 0.0f, 0.0f};
  float roughness = 0.5f;
  float metallic = 0.0f;
  float clearcoat = 0.0f;
  float clearcoatRoughness = 0.1f;
  float transparency = 0.0f;
  float alphaCutoff = 0.5f;
  gz::rendering::remote::AlphaMode alphaMode =
      gz::rendering::remote::AlphaMode::Opaque;
  bool lightingEnabled = true;
  bool depthCheckEnabled = true;
  bool depthWriteEnabled = true;
  bool doubleSided = false;
  bool castShadows = true;
  bool receiveShadows = true;
  float renderOrder = 0.0f;
  std::string albedoPath;
  std::string normalPath;
  std::string roughnessPath;
  std::string metalnessPath;
  std::string emissivePath;
  std::string lightMapPath;
  std::string aoPath;
};

struct VisualPrimitiveSlot
{
  ::utils::Entity entity;
  size_t primitiveIndex = 0;
  filament::MaterialInstance *originalMat = nullptr;
  filament::MaterialInstance *overrideMat = nullptr;
  filament::MaterialInstance *currentMat = nullptr;
  bool ownsOriginalMat = false;
  bool ownsOverrideMat = false;
  MaterialParamsCache baseParams;
  bool hasBaseParams = false;
  int gltfMatIndex = -1;
};

/// \brief Handle for a Filament visual (primitive, Assimp mesh, inline mesh, or glTF).
struct FilamentVisualHandle
{
  ::utils::Entity rootEntity;  // Transform node in Filament TransformManager (localPose * localScale)
  ::utils::Entity geomEntity;  // Child of rootEntity holding primitive geomScale only
  gz::math::Vector3d geomScale{1.0, 1.0, 1.0};
  std::vector<::utils::Entity> renderableEntities;
  std::vector<VisualPrimitiveSlot> primSlots;

  // Optional wireframe entity (lazily built if wireframe==true)
  ::utils::Entity wireEntity;
  filament::MaterialInstance *wireMat = nullptr;
  bool wireInScene = false;
  bool wireIsXray = false;
  std::shared_ptr<SharedSubMeshGpu> ownedWireGpu;
  std::vector<std::shared_ptr<SharedSubMeshGpu>> subMeshRefs;

  // If backed by gltfio instanced asset:
  std::string gltfCacheKey;
  filament::gltfio::FilamentInstance *gltfInstance = nullptr;

  // Local bounding box in node's local space (before local_scale)
  BvhAabb unscaledLocalAabb;

  // CPU BVH references (one or more BLASes in unscaled local space)
  std::vector<std::shared_ptr<const MeshBlas>> blasList;
  bool gltfBlasPending = false;
  std::string gltfResolvedPath;

  // Visual state
  bool visible = true;
  bool wireframe = false;
  bool castShadows = true;
  bool depthCheckEnabled = true;
  float transparency = 0.0f;
  float renderOrder = 0.0f;
  uint32_t visibilityFlags = 0xFFFFFFFFu;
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
  float albedoGray = 0.5f;
  bool inScene = false;
  bool xrayCounted = false;
};

/// \brief Handle for a Filament DynamicGeometry overlay (points/lines/triangles).
struct FilamentDynamicGeomHandle
{
  ::utils::Entity entity;
  filament::VertexBuffer *vb = nullptr;
  filament::IndexBuffer *ib = nullptr;
  filament::MaterialInstance *mat = nullptr;
  bool isPoints = false;
  bool isXray = false;
  bool visible = true;
  float renderOrder = 0.0f;
  uint32_t visibilityFlags = 0xFFFFFFFFu;
  bool inScene = false;
  std::shared_ptr<MeshBlas> triBlas;  // populated for triangle dynamic geoms
};

/// \brief Handle for a Filament light (directional, point, spot, or rect-area approx).
struct FilamentLightHandle
{
  ::utils::Entity entity;
  filament::LightManager::Type type = filament::LightManager::Type::POINT;
  bool specCastShadows = false;
  float baseIntensity = 1.0f;
  float range = 20.0f;
  float attenC = 1.0f;
  float attenL = 0.0f;
  float attenQ = 0.0f;
  gz::math::Vector3d direction{0, 0, -1};
  float spotInner = 0.5f;
  float spotOuter = 0.8f;
  float diffuse[3] = {1.0f, 1.0f, 1.0f};
  float bulbRadius = 0.1f;
  bool inScene = false;
};

/// \brief Gazebo CameraLens parameters for WideAngleCamera cubemap remap.
struct WideAngleLensParams
{
  int lensType = 0;            // 0=Gnomonic,1=Stereo,2=Equidist,3=Equisolid,4=Ortho,5=Custom
  double c1 = 1.0;
  double c2 = 1.0;
  double c3 = 0.0;
  double f = 1.0;
  int funType = 2;             // 0=Identity, 1=Sin, 2=Tan
  double cutoffAngle = 1.5707963267948966;
  bool scaleToHfov = true;
  uint32_t envTextureSize = 512u;
};

/// \brief Lazy 6-face cubemap + fullscreen lens remap state for WideAngleCamera.
struct WideAngleCameraState
{
  uint32_t envSize = 0u;
  std::array<OffscreenTarget, 6> faceTargets{};
  std::array<::utils::Entity, 6> faceCamEntities{};
  std::array<filament::Camera *, 6> faceCameras{};
  std::array<filament::View *, 6> faceViews{};
  filament::Scene *remapScene = nullptr;
  ::utils::Entity remapQuadEntity;
  filament::View *remapView = nullptr;
  filament::MaterialInstance *remapMatInst = nullptr;
  WideAngleLensParams lens;
};

/// \brief Handle for a Filament Camera + View + OffscreenTargets.
struct FilamentCameraView
{
  ::utils::Entity poseEntity;
  ::utils::Entity camEntity;
  filament::Camera *camera = nullptr;
  filament::View *view = nullptr;
  OffscreenTarget colorTarget;
  OffscreenTarget depthTarget;
  OffscreenTarget flatTarget;
  bool isViewport = false;
  uint32_t width = 0;
  uint32_t height = 0;
  double hfov = 1.0471975511965976;
  double nearClip = 0.05;
  double farClip = 100.0;
  bool isOrthographic = false;
  uint32_t visibilityMask = 0xFFFFFFFFu;
  double customAspectRatio = 0.0;
  bool hasCustomProj = false;
  filament::math::mat4 customProj{};
  bool hasCustomBgColor = false;
  float customBgColor[4] = {0.0f, 0.0f, 0.0f, 1.0f};
  filament::Skybox *customSkybox = nullptr;
  int antiAliasing = 0;
  std::unique_ptr<WideAngleCameraState> wideAngle;
};

/// \brief Native Google Filament rendering engine wrapper (Z-up Gazebo world,
/// Metal/Vulkan/OpenGL headless SwapChain, gltfio, libiblprefilter, GTAO, TAA,
/// PCSS/VSM/PCF shadows, Bloom, AgX ColorGrading, single-frame sensor batching).
class FilamentSceneEngine
{
 public:
  explicit FilamentSceneEngine(FilamentEngineOptions _opts);
  ~FilamentSceneEngine();

  FilamentSceneEngine(const FilamentSceneEngine &) = delete;
  FilamentSceneEngine &operator=(const FilamentSceneEngine &) = delete;

  bool Init();
  void Shutdown();

  filament::Engine *Engine() const { return this->engine_; }
  filament::Renderer *Renderer() const { return this->renderer_; }
  filament::Scene *Scene() const { return this->scene_; }
  filament::SwapChain *SwapChain() const { return this->headlessSwapChain_; }
  bool PackedFloatTargets() const { return this->packedFloatTargets_; }
  const std::string &BackendDisplayName() const { return this->backendDisplayName_; }
  const std::string &BackendShortName() const { return this->backendShortName_; }

  // Frame helpers (allows batching multiple sensor views into ONE frame!)
  bool BeginFrame();
  void EndFrame();
  bool InFrame() const { return this->inFrame_; }
  void FlushAndWait();
  void ExecuteCommands();
  bool BindWebGlContext();

  // Quality tier & live RendererSettings
  const QualitySettingsState &QualityState() const { return this->quality_; }
  const QualitySettingsState &DefaultQualityState() const { return this->defaultQuality_; }
  void SetQualityTier(gz::rendering::remote::QualityTier _tier);
  void ApplyFeatureMask(uint32_t _mask, uint32_t _values);
  void SetExposureEv(float _ev100);
  void SetIblIntensityLux(float _lux);
  void ResetQualityDefaults();

  // Scene environment / sky / ambient / background
  void SetAmbientColor(float _r, float _g, float _b);
  void SetBackgroundColor(float _r, float _g, float _b, float _a = 1.0f);
  void SetSkyEnabled(bool _enabled);
  bool LoadEnvironmentHdr(const std::string &_path, bool _forceReload = false);
  bool LoadEnvironmentHdrFromMemory(
      const std::string &_cacheKey,
      const uint8_t *_bytes,
      size_t _len,
      bool _forceReload = false);
  void ClearEnvironmentHdr();
  const std::string &LoadedHdrPath() const { return this->loadedHdrPath_; }
  bool HasHdrSource() const { return this->hasHdrSource_; }
  const float *BackgroundColor() const { return this->bgColor_; }
  bool SkyEnabled() const { return this->skyEnabled_; }

  // Visibility layer allocation (exact Gazebo 32-bit mask -> Filament 8-bit layer)
  uint8_t AllocVisualLayer(uint32_t _gzFlags);
  uint8_t MaskToColorLayers(uint32_t _gzMask) const;
  uint8_t MaskToSensorLayers(uint32_t _gzMask) const;

  // Material helpers
  filament::Material *GetMaterial(const std::string &_name);
  filament::Texture *LoadTexture2D(const std::string &_path, bool _srgb);
  filament::Texture *LoadTexture2DFromMemory(
      const std::string &_cacheKey,
      const uint8_t *_bytes,
      size_t _len,
      bool _srgb);
  bool HasCachedTexture(const std::string &_cacheKey, bool _srgb) const;
  bool HasCachedGltf(const std::string &_cacheKey) const;
  bool HasCachedCpuMesh(const std::string &_cacheKey) const;
  filament::MaterialInstance *CreatePbrMaterialInstance(
      const MaterialParamsCache &_p,
      bool _forceTransparent = false,
      float _transparencyOverride = -1.0f);
  filament::MaterialInstance *GetDepthMaterialInstance();
  filament::MaterialInstance *GetFlatMaterialInstance(uint32_t _rgb24);
  filament::MaterialInstance *GetThermalTextureMaterialInstance(
      FilamentVisualHandle &_vis,
      float _camMinTemp,
      float _camMaxTemp,
      float _resolution,
      float _maxQuant);

  // Visuals
  std::unique_ptr<FilamentVisualHandle> CreateVisual();
  void DestroyVisual(std::unique_ptr<FilamentVisualHandle> &_vis);
  void AttachPrimitive(
      FilamentVisualHandle &_vis,
      gz::rendering::remote::GeometryKind _kind,
      const float _params[4],
      const MaterialParamsCache *_mat);
  void AttachInlineMesh(
      FilamentVisualHandle &_vis,
      uint64_t _meshId,
      const gz::rendering::remote::InlineMeshData &_mesh,
      const MaterialParamsCache *_mat);
  bool AttachMeshFromFile(
      FilamentVisualHandle &_vis,
      const std::string &_resolvedPath,
      const std::string &_submeshName,
      bool _centerSubmesh,
      const MaterialParamsCache *_matOverride);
  bool AttachMeshFromMemory(
      FilamentVisualHandle &_vis,
      const std::string &_cacheKey,
      const uint8_t *_bytes,
      size_t _len,
      const std::unordered_map<std::string, std::vector<uint8_t>> &_externalFiles,
      const MaterialParamsCache *_matOverride);
  bool AttachStlFromMemory(
      FilamentVisualHandle &_vis,
      const std::string &_cacheKey,
      const uint8_t *_bytes,
      size_t _len,
      const MaterialParamsCache *_matOverride);
  void SetVisualTransform(
      FilamentVisualHandle &_vis,
      ::utils::Entity _parentEntity,
      const gz::math::Pose3d &_localPose,
      const gz::math::Vector3d &_localScale);
  void SetVisualGeomScale(
      FilamentVisualHandle &_vis,
      const gz::math::Vector3d &_geomScale);
  void SetVisualMaterialOverride(
      FilamentVisualHandle &_vis,
      const MaterialParamsCache &_mat);
  void SetVisualTransparencyAndDepth(
      FilamentVisualHandle &_vis,
      float _transparency,
      bool _depthCheck,
      const MaterialParamsCache *_explicitMat = nullptr);
  void ApplyVisualVisualState(
      FilamentVisualHandle &_vis,
      bool _visible,
      uint32_t _visFlags,
      bool _wireframe,
      bool _castShadows,
      bool _depthCheck,
      float _transparency,
      float _renderOrder = 0.0f);

  // Dynamic overlay geometries
  std::unique_ptr<FilamentDynamicGeomHandle> CreateOrUpdateDynamicGeom(
      std::unique_ptr<FilamentDynamicGeomHandle> _existing,
      ::utils::Entity _parentEntity,
      const gz::rendering::remote::DynamicGeometryUpsert &_g,
      const MaterialParamsCache *_mat,
      bool _depthCheckEnabled,
      bool _visible,
      uint32_t _visFlags);
  void SetDynamicGeomParent(
      FilamentDynamicGeomHandle &_dg,
      ::utils::Entity _parentEntity);
  void DestroyDynamicGeom(std::unique_ptr<FilamentDynamicGeomHandle> &_dg);

  // Lights
  std::unique_ptr<FilamentLightHandle> CreateLight(
      const gz::rendering::remote::LightUpsert &_l,
      ::utils::Entity _parentEntity);
  void CreateCliRectLight(
      const gz::math::Pose3d &_pose,
      float _width, float _height,
      float _r, float _g, float _b,
      float _intensity, float _range);
  void SetLightPose(FilamentLightHandle &_l, ::utils::Entity _parentEntity,
                    const gz::math::Pose3d &_pose);
  void DestroyLight(std::unique_ptr<FilamentLightHandle> &_l);

  // Cameras & Views
  std::unique_ptr<FilamentCameraView> CreateCameraView(bool _isViewport);
  void DestroyCameraView(std::unique_ptr<FilamentCameraView> &_cv);
  void ConfigureCameraView(
      FilamentCameraView &_cv,
      uint32_t _width,
      uint32_t _height,
      double _hfov,
      double _nearClip,
      double _farClip,
      bool _isOrthographic,
      uint32_t _visibilityMask,
      bool _needColor,
      bool _needDepth,
      bool _needFlat);
  void SetCameraExtensions(
      FilamentCameraView &_cv,
      double _customAspectRatio,
      bool _hasCustomProj,
      const double *_rowMajorProj16,
      bool _hasCustomBgColor,
      const float _bgColor[4],
      int _antiAliasing);
  void ConfigureWideAngleView(
      FilamentCameraView &_cv,
      uint32_t _width,
      uint32_t _height,
      double _hfov,
      double _nearClip,
      double _farClip,
      uint32_t _visibilityMask,
      const WideAngleLensParams &_lens);
  void SetCameraWorldPose(FilamentCameraView &_cv, const gz::math::Pose3d &_pose);
  void ApplyViewportQualityToView(FilamentCameraView &_cv);

  // Rendering passes (call inside BeginFrame()/EndFrame() or standalone)
  void RenderColorView(FilamentCameraView &_cv);
  void RenderWideAngleView(FilamentCameraView &_cv);
  void RenderColorViewToSwapChain(FilamentCameraView &_cv);
  void RenderDepthView(
      FilamentCameraView &_cv,
      double _nearClip,
      double _farClip,
      const std::vector<FilamentVisualHandle *> &_visuals);
  void RenderFlatPassView(
      FilamentCameraView &_cv,
      const std::vector<std::pair<FilamentVisualHandle *, uint32_t>> &_visualColors,
      const filament::math::float4 &_clearColor,
      const std::unordered_map<FilamentVisualHandle *,
                               filament::MaterialInstance *> *_customMats = nullptr);

  // Lazily load CPU BVH triangles for a glTF asset when RayPick or GpuRays needs it
  void EnsureVisualBlas(FilamentVisualHandle &_vis);

  // Public math helpers
  static filament::math::mat4f ToFilamentMat4(
      const gz::math::Pose3d &_pose, const gz::math::Vector3d &_scale);
  static filament::math::mat4f CameraFix();

 private:
  struct CachedGltfAsset
  {
    filament::gltfio::FilamentAsset *asset = nullptr;
    std::vector<filament::gltfio::FilamentInstance *> freeInstances;
    std::vector<filament::Texture *> matBaseColorTex;
    std::vector<filament::Texture *> matMrTex;
    std::vector<filament::Texture *> matNormalTex;
    std::shared_ptr<SharedSubMeshGpu> wireGpu;
    BvhAabb localAabb;
    std::shared_ptr<MeshBlas> blas;
    bool blasAttempted = false;
  };

  void InitGltfLoader();
  void DestroyGltfLoader();
  void RebuildColorGrading();
  void RebuildIblAndSkybox();
  bool LoadEnvironmentFromEquirect(
      const std::string &_cacheKey,
      uint32_t _eqW,
      uint32_t _eqH,
      const std::vector<float> &_eqRgba);
  bool AttachGltfFromBytes(
      FilamentVisualHandle &_vis,
      const std::string &_cacheKey,
      const uint8_t *_bytes,
      size_t _len,
      const std::unordered_map<std::string, std::vector<uint8_t>> &_externalFiles,
      const std::string &_gltfDir,
      const MaterialParamsCache *_matOverride);
  void UpdateShadowSettingsForAllLights();
  void FitDirectionalShadowsForCamera(const filament::Camera &_cam);
  void ConfigureLightShadows(filament::LightManager::ShadowOptions &_opts,
                             filament::LightManager::Type _type,
                             float _bulbRadius) const;
  void DestroyOffscreenTarget(OffscreenTarget &_rt);
  void EnsureOffscreenTarget(
      OffscreenTarget &_rt,
      uint32_t _w,
      uint32_t _h,
      filament::Texture::InternalFormat _fmt);
  std::shared_ptr<SharedSubMeshGpu> BuildSharedGpuMesh(
      const CpuMeshData &_cpu, bool _buildWire = false);
  bool BuildWireBuffersFromBlas(
      const std::vector<std::shared_ptr<const MeshBlas>> &_blasList,
      SharedSubMeshGpu &_outGpu);
  void DestroySubMeshGpu(SharedSubMeshGpu &_gpu);
  static uint8_t RenderOrderToPriority(
      float _renderOrder, bool _isXray) noexcept;
  std::shared_ptr<SharedSubMeshGpu> GetUnitPrimitive(
      gz::rendering::remote::GeometryKind _kind);
  void EnsureVisualWireframe(FilamentVisualHandle &_vis);
  void ApplyExposureToCamera(filament::Camera *_cam, float _ev100) const;
  void EnsureWideAngleQuadMesh();
  void DestroyWideAngleState(std::unique_ptr<WideAngleCameraState> &_wa);
  void ApplyCameraProjection(
      FilamentCameraView &_cv, double _nearClip, double _farClip) const;
  void ApplySensorAntiAliasing(filament::View *_view, int _aa) const;
  void UpdateXrayChannelCount(int _delta);
  void UpdateHdrSkyboxIntensity();

  FilamentEngineOptions opts_;
  filament::Engine::Backend activeBackend_ = filament::Engine::Backend::METAL;
  bool packedFloatTargets_ = false;
  std::string backendDisplayName_ = "Filament (Metal)";
  std::string backendShortName_ = "metal";

  filament::Engine *engine_ = nullptr;
  filament::Renderer *renderer_ = nullptr;
  filament::Scene *scene_ = nullptr;
  filament::SwapChain *headlessSwapChain_ = nullptr;
  bool inFrame_ = false;
#ifdef __EMSCRIPTEN__
  int webglCtx_ = 0;
#endif

  // gltfio pipeline
  ::utils::NameComponentManager *gltfNames_ = nullptr;
  filament::gltfio::MaterialProvider *gltfMaterials_ = nullptr;
  filament::gltfio::AssetLoader *gltfAssetLoader_ = nullptr;
  filament::gltfio::TextureProvider *gltfStbProvider_ = nullptr;
  filament::gltfio::TextureProvider *gltfKtx2Provider_ = nullptr;
  filament::gltfio::TextureProvider *gltfWebpProvider_ = nullptr;
  filament::gltfio::ResourceLoader *gltfResourceLoader_ = nullptr;
  std::unordered_set<uint64_t> gltfNormalBlobKeys_;
  std::unordered_map<uint64_t, filament::Texture *> gltfCapturedSrgbTex_;
  std::unordered_map<uint64_t, filament::Texture *> gltfCapturedLinearTex_;
  std::unordered_map<std::string, CachedGltfAsset> gltfCache_;

  // Material & texture caches
  std::unordered_map<std::string, filament::Material *> materials_;
  std::unordered_map<std::string, filament::Texture *> textures_;
  filament::Texture *whiteSrgbTex_ = nullptr;
  filament::Texture *whiteLinearTex_ = nullptr;
  filament::Texture *flatNormalTex_ = nullptr;
  filament::Texture *blackCubeTex_ = nullptr;
  filament::MaterialInstance *depthMatInst_ = nullptr;
  std::unordered_map<uint32_t, filament::MaterialInstance *> flatMatCache_;
  std::unordered_map<std::string, filament::MaterialInstance *> thermalMatCache_;
  filament::VertexBuffer *wideAngleQuadVb_ = nullptr;
  filament::IndexBuffer *wideAngleQuadIb_ = nullptr;
  ::utils::Entity wideAngleOrthoCamEntity_;
  filament::Camera *wideAngleOrthoCam_ = nullptr;

  // Unit primitive & Assimp submesh caches
  std::unordered_map<int, std::shared_ptr<SharedSubMeshGpu>> unitPrimitives_;
  std::unordered_map<std::string, std::vector<std::shared_ptr<SharedSubMeshGpu>>>
      assimpMeshCache_;

  // Quality & ColorGrading
  QualitySettingsState quality_;
  QualitySettingsState defaultQuality_;
  bool hasCliIblOverride_ = false;
  filament::ColorGrading *colorGrading_ = nullptr;
  std::vector<FilamentCameraView *> viewportViews_;
  std::vector<FilamentCameraView *> sensorViews_;
  std::vector<FilamentDynamicGeomHandle *> activeDynGeoms_;
  std::vector<FilamentLightHandle *> allLights_;
  std::vector<std::unique_ptr<FilamentLightHandle>> cliLights_;

  // Environment / IBL / Skybox
  float ambientColor_[3] = {0.4f, 0.4f, 0.4f};
  float bgColor_[4] = {0.22f, 0.22f, 0.22f, 1.0f};
  bool skyEnabled_ = false;
  std::string loadedHdrPath_;
  bool hasHdrSource_ = false;
  float hdrDefaultIblLux_ = 1000.0f;
  filament::Texture *envCubeTex_ = nullptr;
  filament::Texture *iblReflectionsTex_ = nullptr;
  filament::Texture *iblIrradianceTex_ = nullptr;
  filament::math::float3 iblSh_[9]{};
  filament::IndirectLight *iblLight_ = nullptr;
  filament::IndirectLight *ambientOnlyLight_ = nullptr;
  filament::Skybox *hdrSkybox_ = nullptr;
  filament::Skybox *colorSkybox_ = nullptr;

  // Dynamic visibility layer mapping:
  //   bits 0..5 = general Gazebo visibility flag groups
  //   bit 6     = kGuiOverlayLayer (exclusively GZ_VISIBILITY_GUI == 0x1u)
  //   bit 7     = kSkyLayer (skybox only)
  static constexpr uint8_t kGuiOverlayLayer = 0x40u;
  static constexpr uint8_t kSkyLayer = 0x80u;
  std::array<uint32_t, 6> layerFlagValues_{};
  int xrayVisualCount_ = 0;
};

}  // namespace gz::ext_render::filament_server

#endif  // GZ_EXTERNAL_RENDERER_FILAMENT_SCENE_ENGINE_HH_
