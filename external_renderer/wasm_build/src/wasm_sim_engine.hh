#ifndef GZ_SIM_WASM_SIM_ENGINE_HH_
#define GZ_SIM_WASM_SIM_ENGINE_HH_

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/physics/Entity.hh>
#include <gz/rendering/remote/RemoteProtocol.hh>
#include <gz/rendering/remote/RemoteTransport.hh>
#include <gz/rendering/remote/SensorBufferRing.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

#include "gz_transport_shim/gz_transport_shim.hh"
#include "static_plugin_registry.hh"

namespace gz
{
namespace sim
{
namespace wasm
{

struct LinkRecord
{
  uint64_t entityId = 0;
  uint64_t modelEntityId = 0;
  uint64_t nodeId = 0;
  std::string modelName;
  std::string linkName;
  std::string scopedName;
  bool isStatic = false;
  std::optional<gz::physics::Identity> modelPhysId;
  std::optional<gz::physics::Identity> linkPhysId;
  std::optional<gz::physics::FrameID> linkFrameId;
  gz::math::Pose3d initialWorldPose;
  gz::math::Pose3d lastWorldPose;
  gz::math::Pose3d lastBroadcastPose;
  bool forceEmitTransform = false;
};

struct ModelRecord
{
  uint64_t entityId = 0;
  std::string name;
  bool isStatic = false;
  std::optional<gz::physics::Identity> modelPhysId;
  gz::math::Pose3d initialWorldPose;
  std::vector<size_t> linkIndices;
};

struct JointRecord
{
  gz::sim::Entity entityId = gz::sim::kNullEntity;
  gz::sim::Entity modelEntityId = gz::sim::kNullEntity;
  std::string modelName;
  std::string jointName;
  std::optional<gz::physics::Identity> jointPhysId;
  size_t dofs = 1;
};

struct LoadedSystemRecord
{
  std::string name;
  std::string filename;
  std::string modelName;
  gz::sim::Entity modelEntity = gz::sim::kNullEntity;
  std::shared_ptr<sdf::Element> sdfElem;
  std::vector<std::string> topics;
  std::unique_ptr<gz::sim::System> system;
  gz::sim::ISystemPreUpdate *preUpdate = nullptr;
  gz::sim::ISystemUpdate *update = nullptr;
  gz::sim::ISystemPostUpdate *postUpdate = nullptr;
};

struct NavRobotBridge
{
  std::string modelName;
  size_t canonicalLinkIdx = 0;
  bool hasDiffDrive = false;
  bool hasDriveToPose = false;
  std::string poseTopic;
  std::string cmdPoseTopic;
  std::string cmdVelTopic;
  std::string odomTopic;
  std::string reachedPoseTopic;
  gz::transport::Node::Publisher posePub;
  gz::transport::Node::Publisher cmdPosePub;
  gz::transport::Node::Publisher cmdVelPub;
  double lastCmdVelPortEmitSimTime = -1e9;
  double lastCmdVelLin = 0.0;
  double lastCmdVelAng = 0.0;
  double lastOdomPortEmitSimTime = -1e9;
};

struct PluginTelemetryStats
{
  uint64_t cmdPoseCount = 0;
  uint64_t cmdVelCount = 0;
  uint64_t odomCount = 0;
  uint64_t reachedPoseCount = 0;
};

struct NavGoalBeaconState
{
  bool spawned = false;
  bool active = false;
  bool reached = false;
  gz::math::Pose3d targetPose;
};

struct SensorRecord
{
  uint64_t sensorId = 0;
  uint64_t parentNodeId = 0;
  size_t linkIndex = 0;
  std::string name;
  std::string baseTopic;
  std::string rgbTopic;
  std::string depthTopic;
  std::string lidarTopic;
  std::string lidarPointsTopic;
  gz::rendering::remote::SensorKind kind = gz::rendering::remote::SensorKind::Camera;
  gz::math::Pose3d localPose;
  uint32_t width = 320;
  uint32_t height = 240;
  uint32_t pixelFormat = 12;  // PF_R8G8B8A8
  uint32_t outputMask = gz::rendering::remote::kSensorOutRgba;
  double hfov = 1.0471975511965976;
  double nearClip = 0.05;
  double farClip = 100.0;
  double depthNear = 0.1;
  double depthFar = 10.0;
  uint32_t hCount = 640;
  uint32_t vCount = 16;
  double hAngleMin = -3.141592653589793;
  double hAngleMax = 3.141592653589793;
  double vAngleMin = -0.2617993878;
  double vAngleMax = 0.2617993878;
  double rangeMin = 0.1;
  double rangeMax = 30.0;
  double updateRateHz = 10.0;
  double lastTriggerSimTime = -1e9;
};

struct ActiveWrench
{
  size_t linkIndex = 0;
  gz::math::Vector3d force{0.0, 0.0, 0.0};
  gz::math::Vector3d torque{0.0, 0.0, 0.0};
  bool persistent = false;
  double expiresAtSimTime = 0.0;
};

struct SimStatsSnapshot
{
  double simTime = 0.0;
  double realTime = 0.0;
  uint64_t iterations = 0;
  bool paused = false;
  double realTimeFactor = 0.0;
  double stepSize = 0.002;
  uint64_t deltaBatchesSent = 0;
  uint64_t sensorBatchesSent = 0;
  uint64_t sensorFramesReceived = 0;
};

/// \brief Self-contained serverless Gazebo simulation engine running in a
/// single-threaded Emscripten Web Worker:
///   - Real `sdformat` (SDF 1.4-1.12 DOM + SemanticPose)
///   - Real `gz-physics` MuJoCo plugin + MuJoCo 3.11.0
///   - Unmodified upstream Gazebo C++ system plugins (`DiffDrive`,
///     `DriveToPoseController`) + real `gz::math::{DiffDriveOdometry,SpeedLimiter}`
///   - Real Wire Protocol v2 (`RemoteProtocol.hh`) + `sab_control` (`RemoteTransport.hh`)
///   - Real `sab_sensor_pool` Dekker reader (`BufferKind::SharedArrayBuffer = 5`)
///   - In-browser `MessagePort` + in-process `gz-transport` broker
class WasmSimEngine
{
  public: WasmSimEngine();
  public: ~WasmSimEngine();

  /// \brief Attach `sab_control` transport (must be called after
  /// `globalThis.__gzSabControl` is set, if SAB rendering is active).
  public: bool ConnectSabTransport();

  /// \brief Parse and load an SDF world string, build the MuJoCo physics world,
  /// populate the ECM, load & configure unmodified upstream system plugins,
  /// advertise topics/services on the MessagePort shim, and publish the initial
  /// GZR2 SceneDeltaBatch (`clear_namespace = true`).
  public: bool LoadSdfString(
      const std::string &_sdfXml,
      const std::string &_assetBaseUrl = "",
      bool _startPaused = false);

  /// \brief Advance simulation by `_numSteps` physics steps (even if paused when
  /// `_forceStep` is true), step ECM + unmodified upstream plugins + MuJoCo,
  /// emit GZR2 TransformUpdates, trigger due sensors over SAB, and emit
  /// stats/poses/odometry over MessagePort.
  public: void Step(uint32_t _numSteps, double _realDtSec, bool _forceStep = false);

  /// \brief Reset all models to initial SDF poses, zero velocities, and
  /// re-initialize loaded upstream system plugins cleanly.
  public: void ResetWorld();

  /// \brief Set paused state.
  public: void SetPaused(bool _paused);
  public: bool IsPaused() const { return this->paused; }

  /// \brief Enable/disable GPU/CPU sensor rendering RPCs over sab_control.
  public: void SetSensorsEnabled(bool _enabled);
  public: bool AreSensorsEnabled() const { return this->sensorsEnabled; }

  /// \brief Apply a wrench directly (also called via `/world/<w>/wrench`).
  public: bool ApplyEntityWrench(
      uint64_t _entityId,
      const std::string &_entityName,
      const gz::math::Vector3d &_force,
      const gz::math::Vector3d &_torque,
      bool _persistent,
      bool _clear = false);

  /// \brief Teleport a model to a world pose (also called via `/world/<w>/set_pose`).
  public: bool SetEntityPose(
      uint64_t _entityId,
      const std::string &_entityName,
      const gz::math::Pose3d &_pose);

  /// \brief Publish a manual velocity command (`gz::msgs::Twist`) into the
  /// unmodified upstream `DiffDrive` plugin (cancelling any active nav goal).
  public: void SetCmdVel(double _linearX, double _angularZ, const std::string &_modelName = "");

  /// \brief Publish a world-frame navigation target (`gz::msgs::Pose_V`) into
  /// the unmodified upstream `DriveToPoseController` plugin and show the cyan
  /// Nav Goal visual beacon.
  public: bool SetCmdPose(
      double _x,
      double _y,
      double _z,
      std::optional<double> _yawOpt = std::nullopt,
      std::optional<gz::math::Quaterniond> _quatOpt = std::nullopt,
      const std::string &_modelName = "");

  /// \brief Handle an incoming MessagePort JSON envelope from JS.
  public: void HandlePortMessageJson(const std::string &_json);

  /// \brief Set sensor RPC timeout in ms (default 250ms).
  public: void SetSensorTimeoutMs(uint32_t _timeoutMs)
  {
    this->sensorTimeoutMs = _timeoutMs;
  }

  /// \brief Inspect current simulation statistics as JSON.
  public: std::string GetStatsJson() const;

  /// \brief Inspect current dynamic entity poses as JSON (used by tests & HUD).
  public: std::string GetPosesJson() const;

  /// \brief Inspect loaded upstream system plugins as JSON.
  public: std::string GetPluginsJson() const;

  /// \brief Inspect load warnings (uncompiled plugins, fallback colliders) as JSON.
  public: std::string GetWarningsJson() const;

  /// \brief Inspect parsed SDF `<gui><camera><pose>` as JSON `[x,y,z,r,p,y]` or `null`.
  public: std::string GetCameraPoseJson() const;

  /// \brief Inspect current world name.
  public: const std::string &WorldName() const { return this->worldName; }

  /// \brief Inspect configured physics step size (seconds).
  public: double StepSize() const { return this->stepSize; }

  public: SimStatsSnapshot Stats() const { return this->stats; }

  private: void PerformHandshake(uint64_t _timeoutMs);
  private: void EmitInitialSceneDelta(
      const std::string &_sceneJson, const std::string &_entitiesJson);
  private: void EmitTransformDelta(bool _forceAll = false);
  private: void TriggerDueSensors();
  private: void PublishStats();
  private: void PublishDynamicPoses();
  private: void RegisterTopicsAndServices();
  private: void SyncMujocoToEcm();
  private: void ApplyEcmJointCommandsToMujoco();
  private: void PublishNavRobotPoses();
  private: void CancelActiveNavGoal(const std::string &_modelName = "");
  private: void UpdateNavGoalBeacon(bool _visible, bool _reached);
  private: void ReconfigureLoadedSystems();
  private: void AddLoadWarning(const std::string &_warning);
  private: bool ResolveTargetLink(
      uint64_t _entityId, const std::string &_entityName, size_t &_linkIdxOut) const;
  private: void DispatchSensorResult(
      const SensorRecord &_sensor,
      const gz::rendering::remote::SensorResultItem &_item);

  private: std::unique_ptr<StaticMujocoPhysicsPlugin> physics;
  private: std::optional<gz::physics::Identity> enginePhysId;
  private: std::optional<gz::physics::Identity> worldPhysId;

  // Gazebo ECM + EventManager + unmodified upstream System plugins
  private: gz::sim::EntityComponentManager ecm;
  private: gz::sim::EventManager eventMgr;
  private: gz::transport::Node pluginNode;
  private: std::vector<JointRecord> joints;
  private: std::vector<LoadedSystemRecord> loadedSystems;
  private: std::vector<NavRobotBridge> navRobots;
  private: PluginTelemetryStats pluginStats;
  private: NavGoalBeaconState navBeacon;
  private: bool suppressReachedEvent = false;

  private: gz::rendering::remote::RemoteTransport remoteTransport;
  private: std::shared_ptr<gz::rendering::remote::RemoteTransport::Publisher> deltaPub;
  private: bool sabConnected = false;
  private: bool handshakeDone = false;
  private: uint64_t clientId = 1;
  private: uint64_t worldEpoch = 1;
  private: uint64_t deltaSeq = 0;
  private: uint64_t sensorBatchSeq = 0;

  private: gz::transport::wasm::MessagePortNode transportNode;

  private: std::string worldName = "shapes";
  private: std::string assetBaseUrl;
  private: double stepSize = 0.002;
  private: bool paused = false;
  private: bool sensorsEnabled = true;
  private: uint32_t pendingForceSteps = 0;
  private: uint32_t sensorTimeoutMs = 250;
  private: double sensorBackoffUntilRealTime = 0.0;
  private: size_t sensorRoundRobinCursor = 0;
  private: double lastStatsRealTime = -1.0;
  private: double lastPosePubRealTime = -1.0;
  private: double rtfWindowSim = 0.0;
  private: double rtfWindowReal = 0.0;

  private: SimStatsSnapshot stats;

  private: std::vector<ModelRecord> models;
  private: std::vector<LinkRecord> links;
  private: std::vector<SensorRecord> sensors;
  private: std::vector<std::string> loadWarnings;
  private: std::optional<std::array<double, 6>> cameraPoseOpt;
  private: std::unordered_map<uint64_t, size_t> entityIdToLinkIdx;
  private: std::unordered_map<std::string, size_t> nameToLinkIdx;
  private: std::unordered_map<size_t, ActiveWrench> activeWrenches;

  // Initial batch built from SDF for immediate broadcast & scene info
  private: gz::rendering::remote::SceneDeltaBatch initialBatch;
  private: gz::rendering::remote::SensorBufferPoolCache sensorPoolCache;
};

}  // namespace wasm
}  // namespace sim
}  // namespace gz

#endif
