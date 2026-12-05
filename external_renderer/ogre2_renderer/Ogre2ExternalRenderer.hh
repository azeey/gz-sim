#ifndef GZ_EXTERNAL_RENDERER_OGRE2_EXTERNAL_RENDERER_HH_
#define GZ_EXTERNAL_RENDERER_OGRE2_EXTERNAL_RENDERER_HH_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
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
#include <gz/rendering/Material.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>

#include "VulkanGlSwapchain.hh"
#include "protocol.hh"
#include "zenoh_transport.hh"

namespace gz::ext_render::ogre2
{

struct RendererOptions
{
  std::string session = DefaultSessionName();
  std::string endpoint = DefaultZenohEndpoint();
  uint32_t width = 1280;
  uint32_t height = 720;
  bool headless = false;
  bool noViewport = false;
  double targetFps = 60.0;  // 0 = unthrottled
  bool hasCameraPose = false;
  gz::math::Pose3d cameraPose{5.0, -5.0, 3.0, 0.0, 0.35, 2.35};
  float cameraHfov = 1.0472f;
  std::string screenshotPath;
  uint64_t screenshotAfterFrames = 0;
  uint64_t maxFrames = 0;
};

class Ogre2ExternalRenderer
{
 public:
  explicit Ogre2ExternalRenderer(RendererOptions opts);
  ~Ogre2ExternalRenderer();

  bool Init();
  int Run(std::atomic<bool> &stopFlag);
  void Shutdown();

 private:
  struct Packet
  {
    std::vector<uint8_t> data;
    bool isShm = false;
  };

  struct CachedTexture
  {
    uint32_t width = 0;
    uint32_t height = 0;
    uint8_t format = 0;
    std::vector<uint8_t> rgba;
    std::shared_ptr<common::Image> rgbaImage;
    std::shared_ptr<common::Image> roughImage;
    std::shared_ptr<common::Image> metalImage;
  };

  struct VisualGroup
  {
    rendering::VisualPtr parentNode;
    std::vector<rendering::VisualPtr> children;
  };

  struct SensorState
  {
    uint64_t entityId = 0;
    SensorKind kind = SensorKind::RgbdCamera;
    SensorUpsertWire config{};

    rendering::DepthCameraPtr depthCam;
    rendering::GpuRaysPtr gpuRays;
    common::ConnectionPtr depthConn;
    common::ConnectionPtr rgbPcConn;
    common::ConnectionPtr raysConn;

    std::vector<uint8_t> rgbBuf;
    std::vector<float> depthBuf;
    std::vector<float> intensityBuf;
    bool gotDepth = false;
    bool gotRgb = false;
    bool gotRays = false;
  };

  struct OrbitCamera
  {
    gz::math::Vector3d focus{0.0, 0.0, 0.0};
    double yaw = -0.785398;   // rad around +Z
    double pitch = 0.42;      // elevation rad
    double distance = 7.5;
    double hfovRad = 1.0472;

    gz::math::Vector3d initFocus{0.0, 0.0, 0.0};
    double initYaw = -0.785398;
    double initPitch = 0.42;
    double initDistance = 7.5;
    double initHfovRad = 1.0472;

    bool useExactPose = false;
    gz::math::Pose3d exactPose;
    bool initUseExactPose = false;
    gz::math::Pose3d initExactPose;

    bool draggingOrbit = false;
    bool draggingPan = false;
    double lastX = 0.0;
    double lastY = 0.0;
    bool dirty = true;

    void SaveInitial();
    void Reset();
    void SetFromPose(const gz::math::Pose3d &pose, double hfov);
    gz::math::Pose3d ComputePose() const;
  };

  bool InitOgre2();
  bool InitZenoh();

  void RequestSnapshot();
  void DrainQueues();
  void HandleScenePacket(const uint8_t *data, size_t len);
  void HandleInputPacket(const uint8_t *data, size_t len);
  void HandleSensorTrigger(const uint8_t *data, size_t len);

  void ClearWorld();
  void HandleWorldConfig(const WorldConfigWire &cfg, const std::string &envMap);
  void HandleTextureData(const TextureDataWire &td, const uint8_t *pixels);
  void HandleMeshData(const MeshDataWire &md, const uint8_t *payload, size_t payloadBytes);
  void HandleSpawnVisual(const SpawnVisualWire &sv, const std::string &uri);
  void HandleDespawnEntity(uint64_t entityId);
  void HandleLightUpsert(const LightUpsertWire &lw);
  void HandleTransformBatch(const uint8_t *items, uint32_t count);
  void HandleSensorUpsert(const SensorUpsertWire &su);

  rendering::MaterialPtr BuildMaterial(const PbrMaterialWire &wire,
                                       uint8_t doubleSided,
                                       uint8_t alphaMode);
  std::shared_ptr<common::Image> GetTextureImage(uint64_t texId, int channelMode);

  void ApplyCameraPose();
  void ApplyQualityFlags();
  uint32_t PickNextSlot() const;
  bool RenderViewportFrame(float &outRenderMs);
  void RenderSensor(SensorState &sensor, const SensorTriggerWire &trig);

  RendererOptions opts_;
  rendering::RenderEngine *engine_ = nullptr;
  rendering::ScenePtr scene_;
  rendering::CameraPtr viewportCam_;
  VulkanGlSwapchain swapchain_;

  ZenohNode zenoh_;
  std::shared_ptr<ZenohNode::Publisher> snapshotPub_;
  std::shared_ptr<ZenohNode::Publisher> framePub_;
  std::shared_ptr<ZenohNode::Publisher> sensorDataPub_;
  PacketBuilder pktBuilder_;
  PacketBuilder sensorBuilder_;

  std::mutex queueMtx_;
  std::condition_variable wakeCv_;
  std::deque<Packet> sceneQueue_;
  std::deque<Packet> inputQueue_;
  std::deque<Packet> sensorTrigQueue_;

  std::atomic<uint32_t> qtActiveGen_{0};
  std::atomic<uint32_t> qtActiveSlot_{kSwapchainSlots};
  uint32_t lastReadySlot_ = kSwapchainSlots;

  OrbitCamera orbit_;
  uint32_t qualityFlags_ = kOgre2Default;
  uint64_t nextUid_ = 1;
  uint64_t frameId_ = 0;
  bool receivedSnapshot_ = false;
  bool screenshotSaved_ = false;
  uint32_t screenshotCounter_ = 0;
  std::chrono::steady_clock::time_point lastSnapshotReq_{};

  // Rolling FPS estimator
  std::chrono::steady_clock::time_point lastFrameTime_{};
  double emaFrameMs_ = 16.6;

  // Scene caches
  std::unordered_map<uint64_t, CachedTexture> textures_;
  std::unordered_map<uint64_t, std::unique_ptr<common::Mesh>> streamedMeshes_;
  std::unordered_map<uint64_t, std::string> streamedMeshNames_;
  std::unordered_map<uint64_t, VisualGroup> visuals_;
  std::unordered_map<uint64_t, rendering::LightPtr> lights_;
  std::unordered_map<uint64_t, bool> lightOrigShadows_;
  std::unordered_map<uint64_t, std::unique_ptr<SensorState>> sensors_;
};

}  // namespace gz::ext_render::ogre2

#endif  // GZ_EXTERNAL_RENDERER_OGRE2_EXTERNAL_RENDERER_HH_
