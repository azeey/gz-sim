#include "wasm_sim_engine.hh"
#include "wasm_mesh_loader.hh"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <set>
#include <sstream>
#include <unordered_set>

#include <gz/common/Console.hh>
#include <gz/common/MeshManager.hh>
#include <gz/math/Color.hh>
#include <gz/math/Inertial.hh>
#include <gz/math/eigen3/Conversions.hh>
#include <gz/msgs/Utility.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/CanonicalLink.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/WorldPose.hh>
#include <sdf/Box.hh>
#include <sdf/Camera.hh>
#include <sdf/Capsule.hh>
#include <sdf/Collision.hh>
#include <sdf/Cone.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Element.hh>
#include <sdf/Ellipsoid.hh>
#include <sdf/Geometry.hh>
#include <sdf/Gui.hh>
#include <sdf/Joint.hh>
#include <sdf/JointAxis.hh>
#include <sdf/Lidar.hh>
#include <sdf/Light.hh>
#include <sdf/Link.hh>
#include <sdf/Material.hh>
#include <sdf/Mesh.hh>
#include <sdf/Model.hh>
#include <sdf/Pbr.hh>
#include <sdf/Physics.hh>
#include <sdf/Plane.hh>
#include <sdf/Plugin.hh>
#include <sdf/Root.hh>
#include <sdf/Scene.hh>
#include <sdf/Sensor.hh>
#include <sdf/Sphere.hh>
#include <sdf/Surface.hh>
#include <sdf/Visual.hh>
#include <sdf/World.hh>

namespace gz
{
namespace sim
{
namespace wasm
{

namespace remote = gz::rendering::remote;

namespace
{

constexpr uint32_t kPfR8G8B8 = 2u;
constexpr uint32_t kPfFloat32R = 8u;
constexpr uint32_t kPfFloat32Rgb = 10u;
constexpr uint32_t kPfR8G8B8A8 = 12u;

// Gazebo visibility bitmasks (GZ_VISIBILITY_GUI = 0x1, GUI-only overlays excluded from sensors)
constexpr uint32_t kVisibilityGui = 0x00000001u;
constexpr uint32_t kSensorVisibilityMask = 0xFFFFFFFEu;  // ~GZ_VISIBILITY_GUI

// Reserved visual-only Wire v2 IDs for the glowing Nav Goal beacon
constexpr uint64_t kNavBeaconRootNodeId = 900001ull;
constexpr uint64_t kNavBeaconOuterDiscNodeId = 900002ull;
constexpr uint64_t kNavBeaconInnerDiscNodeId = 900003ull;
constexpr uint64_t kNavBeaconStemNodeId = 900004ull;
constexpr uint64_t kNavBeaconOrbNodeId = 900005ull;
constexpr uint64_t kNavBeaconCyanOuterMatId = 900010ull;
constexpr uint64_t kNavBeaconCyanCoreMatId = 900011ull;
constexpr uint64_t kNavBeaconGreenOuterMatId = 900012ull;
constexpr uint64_t kNavBeaconGreenCoreMatId = 900013ull;

inline remote::Pose3d ToWirePose(const gz::math::Pose3d &_p)
{
  remote::Pose3d out;
  out.px = _p.Pos().X();
  out.py = _p.Pos().Y();
  out.pz = _p.Pos().Z();
  out.qx = _p.Rot().X();
  out.qy = _p.Rot().Y();
  out.qz = _p.Rot().Z();
  out.qw = _p.Rot().W();
  return out;
}

inline gz::math::Pose3d ResolvePose(
    const sdf::SemanticPose &_sem, const std::string &_resolveTo = "")
{
  gz::math::Pose3d pose;
  auto errs = _sem.Resolve(pose, _resolveTo);
  if (!errs.empty())
    return _sem.RawPose();
  return pose;
}

inline void FillColor4(const gz::math::Color &_c, float _out[4])
{
  _out[0] = _c.R();
  _out[1] = _c.G();
  _out[2] = _c.B();
  _out[3] = _c.A();
}

inline std::string NormalizeTopic(const std::string &_t, const std::string &_fallback)
{
  std::string out = _t.empty() ? _fallback : _t;
  if (!out.empty() && out[0] != '/')
    out = "/" + out;
  return out;
}

inline remote::AssetKind InferMeshAssetKind(const std::string &_uri)
{
  std::string lower = _uri;
  for (char &c : lower)
  {
    if (c >= 'A' && c <= 'Z')
      c = static_cast<char>(c - 'A' + 'a');
  }
  auto endsWith = [&](const char *_suf)
  {
    const size_t n = std::strlen(_suf);
    return lower.size() >= n && lower.compare(lower.size() - n, n, _suf) == 0;
  };
  if (endsWith(".glb") || endsWith(".gltf")) return remote::AssetKind::MeshGltf;
  if (endsWith(".dae")) return remote::AssetKind::MeshCollada;
  if (endsWith(".obj")) return remote::AssetKind::MeshObj;
  if (endsWith(".stl")) return remote::AssetKind::MeshStl;
  if (endsWith(".usd") || endsWith(".usda") || endsWith(".usdc") || endsWith(".usdz"))
    return remote::AssetKind::MeshUsd;
  return remote::AssetKind::Unknown;
}

/// \brief Deterministic non-zero FNV-1a 64-bit hash of an asset URI so repeated
/// instances of the same mesh or texture share one asset_id for GPU instancing.
inline uint64_t HashUri64(const std::string &_uri)
{
  uint64_t h = 14695981039346656037ull;
  for (unsigned char c : _uri)
  {
    h ^= static_cast<uint64_t>(c);
    h *= 1099511628211ull;
  }
  return h == 0ull ? 1ull : h;
}

// ---------------------------------------------------------------------------
// Minimal zero-dependency JSON field extractors (handles nested objects/arrays
// emitted by gzweb Transport / MessagePort without pulling nlohmann_json).
// ---------------------------------------------------------------------------

void SkipWs(const std::string &_s, size_t &_pos)
{
  while (_pos < _s.size() &&
         (_s[_pos] == ' ' || _s[_pos] == '\t' || _s[_pos] == '\n' || _s[_pos] == '\r'))
  {
    ++_pos;
  }
}

bool SkipJsonValue(const std::string &_s, size_t &_pos);

bool ParseJsonStringAt(const std::string &_s, size_t &_pos, std::string &_out)
{
  SkipWs(_s, _pos);
  if (_pos >= _s.size() || _s[_pos] != '"')
    return false;
  ++_pos;
  _out.clear();
  while (_pos < _s.size())
  {
    char c = _s[_pos++];
    if (c == '"')
      return true;
    if (c == '\\' && _pos < _s.size())
    {
      char esc = _s[_pos++];
      switch (esc)
      {
        case '"': _out.push_back('"'); break;
        case '\\': _out.push_back('\\'); break;
        case '/': _out.push_back('/'); break;
        case 'n': _out.push_back('\n'); break;
        case 'r': _out.push_back('\r'); break;
        case 't': _out.push_back('\t'); break;
        default: _out.push_back(esc); break;
      }
    }
    else
    {
      _out.push_back(c);
    }
  }
  return false;
}

bool SkipJsonValue(const std::string &_s, size_t &_pos)
{
  SkipWs(_s, _pos);
  if (_pos >= _s.size())
    return false;
  char c = _s[_pos];
  if (c == '"')
  {
    std::string dummy;
    return ParseJsonStringAt(_s, _pos, dummy);
  }
  if (c == '{' || c == '[')
  {
    const char open = c;
    const char close = (c == '{') ? '}' : ']';
    int depth = 0;
    bool inStr = false;
    while (_pos < _s.size())
    {
      char ch = _s[_pos++];
      if (inStr)
      {
        if (ch == '\\' && _pos < _s.size())
          ++_pos;
        else if (ch == '"')
          inStr = false;
        continue;
      }
      if (ch == '"')
        inStr = true;
      else if (ch == open)
        ++depth;
      else if (ch == close)
      {
        --depth;
        if (depth == 0)
          return true;
      }
    }
    return false;
  }
  while (_pos < _s.size() &&
         _s[_pos] != ',' && _s[_pos] != '}' && _s[_pos] != ']' &&
         _s[_pos] != ' ' && _s[_pos] != '\n' && _s[_pos] != '\r' && _s[_pos] != '\t')
  {
    ++_pos;
  }
  return true;
}

/// \brief Extract raw JSON token slice for top-level key `_key` inside JSON object `_obj`.
bool JsonExtractRaw(const std::string &_obj, const std::string &_key, std::string &_valOut)
{
  size_t pos = 0;
  SkipWs(_obj, pos);
  if (pos >= _obj.size() || _obj[pos] != '{')
    return false;
  ++pos;
  while (pos < _obj.size())
  {
    SkipWs(_obj, pos);
    if (pos >= _obj.size() || _obj[pos] == '}')
      return false;
    std::string k;
    if (!ParseJsonStringAt(_obj, pos, k))
      return false;
    SkipWs(_obj, pos);
    if (pos >= _obj.size() || _obj[pos] != ':')
      return false;
    ++pos;
    SkipWs(_obj, pos);
    const size_t valStart = pos;
    if (!SkipJsonValue(_obj, pos))
      return false;
    if (k == _key)
    {
      _valOut = _obj.substr(valStart, pos - valStart);
      return true;
    }
    SkipWs(_obj, pos);
    if (pos < _obj.size() && _obj[pos] == ',')
      ++pos;
  }
  return false;
}

bool JsonGetString(const std::string &_obj, const std::string &_key, std::string &_out)
{
  std::string raw;
  if (!JsonExtractRaw(_obj, _key, raw))
    return false;
  size_t pos = 0;
  return ParseJsonStringAt(raw, pos, _out);
}

bool JsonGetDouble(const std::string &_obj, const std::string &_key, double &_out)
{
  std::string raw;
  if (!JsonExtractRaw(_obj, _key, raw) || raw.empty() || raw == "null")
    return false;
  char *end = nullptr;
  double v = std::strtod(raw.c_str(), &end);
  if (!end || end == raw.c_str() || !std::isfinite(v))
    return false;
  _out = v;
  return true;
}

bool JsonGetUInt64(const std::string &_obj, const std::string &_key, uint64_t &_out)
{
  double v = 0.0;
  if (!JsonGetDouble(_obj, _key, v) || v < 0.0)
    return false;
  _out = static_cast<uint64_t>(v);
  return true;
}

bool JsonGetBool(const std::string &_obj, const std::string &_key, bool &_out)
{
  std::string raw;
  if (!JsonExtractRaw(_obj, _key, raw))
    return false;
  if (raw == "true")
  {
    _out = true;
    return true;
  }
  if (raw == "false")
  {
    _out = false;
    return true;
  }
  return false;
}

bool JsonGetVec3(const std::string &_obj, const std::string &_key, gz::math::Vector3d &_out)
{
  std::string raw;
  if (!JsonExtractRaw(_obj, _key, raw) || raw.empty())
    return false;
  if (raw[0] == '[')
  {
    double vals[3] = {0.0, 0.0, 0.0};
    int count = 0;
    size_t pos = 1;
    while (pos < raw.size() && count < 3)
    {
      SkipWs(raw, pos);
      if (pos >= raw.size() || raw[pos] == ']')
        break;
      char *end = nullptr;
      double v = std::strtod(raw.c_str() + pos, &end);
      if (!end || end == raw.c_str() + pos)
        break;
      if (std::isfinite(v))
        vals[count] = v;
      ++count;
      pos = static_cast<size_t>(end - raw.c_str());
      SkipWs(raw, pos);
      if (pos < raw.size() && raw[pos] == ',')
        ++pos;
    }
    if (count == 3)
    {
      _out.Set(vals[0], vals[1], vals[2]);
      return true;
    }
    return false;
  }
  if (raw[0] == '{')
  {
    double x = 0.0, y = 0.0, z = 0.0;
    bool gx = JsonGetDouble(raw, "x", x);
    bool gy = JsonGetDouble(raw, "y", y);
    bool gzVal = JsonGetDouble(raw, "z", z);
    if (gx || gy || gzVal)
    {
      _out.Set(x, y, z);
      return true;
    }
  }
  return false;
}

bool JsonGetQuat(const std::string &_obj, const std::string &_key, gz::math::Quaterniond &_out)
{
  std::string raw;
  if (!JsonExtractRaw(_obj, _key, raw) || raw.empty())
    return false;
  if (raw[0] == '{')
  {
    double x = 0.0, y = 0.0, z = 0.0, w = 1.0;
    bool any = false;
    any |= JsonGetDouble(raw, "x", x);
    any |= JsonGetDouble(raw, "y", y);
    any |= JsonGetDouble(raw, "z", z);
    any |= JsonGetDouble(raw, "w", w);
    if (any)
    {
      _out.Set(w, x, y, z);
      _out.Normalize();
      return true;
    }
  }
  return false;
}

bool JsonExtractFirstArrayElem(const std::string &_arr, std::string &_elemOut)
{
  size_t pos = 0;
  SkipWs(_arr, pos);
  if (pos >= _arr.size() || _arr[pos] != '[')
    return false;
  ++pos;
  SkipWs(_arr, pos);
  if (pos >= _arr.size() || _arr[pos] == ']')
    return false;
  const size_t start = pos;
  if (!SkipJsonValue(_arr, pos))
    return false;
  _elemOut = _arr.substr(start, pos - start);
  return true;
}

std::string FormatOdomJson(
    const gz::msgs::Odometry &_msg,
    const gz::math::Pose3d &_worldPose)
{
  const auto &p = _msg.pose().position();
  const auto &q = _msg.pose().orientation();
  const gz::math::Quaterniond qm(q.w(), q.x(), q.y(), q.z());
  const double yaw = qm.Yaw();
  const double linVel = _msg.twist().linear().x();
  const double angVel = _msg.twist().angular().z();
  const double worldYaw = _worldPose.Rot().Yaw();

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(4)
      << "{\"position\":{\"x\":" << p.x()
      << ",\"y\":" << p.y()
      << ",\"z\":" << p.z()
      << "},\"orientation\":{\"x\":" << q.x()
      << ",\"y\":" << q.y()
      << ",\"z\":" << q.z()
      << ",\"w\":" << q.w()
      << "},\"yaw\":" << yaw
      << ",\"linear_vel\":" << linVel
      << ",\"angular_vel\":" << angVel
      << ",\"world_position\":{\"x\":" << _worldPose.Pos().X()
      << ",\"y\":" << _worldPose.Pos().Y()
      << ",\"z\":" << _worldPose.Pos().Z()
      << "},\"world_yaw\":" << worldYaw
      << "}";
  return oss.str();
}

std::string FormatTwistJson(const gz::msgs::Twist &_msg)
{
  const auto &l = _msg.linear();
  const auto &a = _msg.angular();
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(4)
      << "{\"linear\":{\"x\":" << l.x()
      << ",\"y\":" << l.y()
      << ",\"z\":" << l.z()
      << "},\"angular\":{\"x\":" << a.x()
      << ",\"y\":" << a.y()
      << ",\"z\":" << a.z()
      << "},\"linear_vel\":" << l.x()
      << ",\"angular_vel\":" << a.z()
      << "}";
  return oss.str();
}

bool ParsePose6String(const std::string &_str, std::array<double, 6> &_out)
{
  std::istringstream iss(_str);
  std::array<double, 6> vals{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  int count = 0;
  double v = 0.0;
  while (count < 6 && (iss >> v))
  {
    if (!std::isfinite(v))
      return false;
    vals[static_cast<size_t>(count++)] = v;
  }
  if (count < 3)
    return false;
  _out = vals;
  return true;
}

bool IsBuiltinEmulatedWorldPlugin(const std::string &_name, const std::string &_filename)
{
  auto containsCI = [](const std::string &_hay, const char *_needle)
  {
    std::string h = _hay;
    for (char &c : h)
    {
      if (c >= 'A' && c <= 'Z')
        c = static_cast<char>(c - 'A' + 'a');
    }
    return h.find(_needle) != std::string::npos;
  };
  for (const char *tok : {
           "physics", "user-commands", "usercommands",
           "scene-broadcaster", "scenebroadcaster",
           "sensors", "contact", "imu"})
  {
    if (containsCI(_name, tok) || containsCI(_filename, tok))
      return true;
  }
  return false;
}

std::string FormatPluginLabel(const std::string &_name, const std::string &_filename)
{
  if (!_name.empty() && !_filename.empty())
    return _name + " (" + _filename + ")";
  return !_name.empty() ? _name : _filename;
}

std::string FormatPoseJson(const gz::msgs::Pose &_msg)
{
  const auto &p = _msg.position();
  const auto &q = _msg.orientation();
  const gz::math::Quaterniond qm(q.w(), q.x(), q.y(), q.z());
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(4)
      << "{\"position\":{\"x\":" << p.x()
      << ",\"y\":" << p.y()
      << ",\"z\":" << p.z()
      << "},\"orientation\":{\"x\":" << q.x()
      << ",\"y\":" << q.y()
      << ",\"z\":" << q.z()
      << ",\"w\":" << q.w()
      << "},\"yaw\":" << qm.Yaw()
      << "}";
  return oss.str();
}

}  // namespace

//////////////////////////////////////////////////
WasmSimEngine::WasmSimEngine()
{
  gz::common::SetLogCallback(
      [](const char *_level, const char *_message)
      {
        if (_level && _message && _message[0] != '\0')
        {
          gz::transport::wasm::MessagePortNode::PostLog(_level, _message, "sim");
        }
      });
}

//////////////////////////////////////////////////
WasmSimEngine::~WasmSimEngine()
{
  this->loadedSystems.clear();
  this->pluginNode.Reset();
  this->remoteTransport.Close();
}

//////////////////////////////////////////////////
bool WasmSimEngine::ConnectSabTransport()
{
  if (this->sabConnected && this->remoteTransport.IsOpen())
    return true;
  if (!this->remoteTransport.Open("sab://control", false))
  {
    this->sabConnected = false;
    return false;
  }
  this->deltaPub = this->remoteTransport.DeclarePublisher(
      remote::topics::SceneDeltaPub("default"), true);
  this->sabConnected = (this->deltaPub != nullptr);
  return this->sabConnected;
}

//////////////////////////////////////////////////
void WasmSimEngine::PerformHandshake(uint64_t _timeoutMs)
{
  if (!this->sabConnected || !this->remoteTransport.IsOpen())
    return;

  remote::HandshakeRequest req;
  req.protocol_version = remote::kProtocolVersion;
  req.role = remote::ClientRole::Authoritative;
  req.supported_transports = remote::kTransportShm;
  req.client_name = "gz-sim-wasm-mujoco";
  if (!this->assetBaseUrl.empty())
    req.asset_root_uris.push_back(this->assetBaseUrl);

  const auto bytes = remote::Encode(req);
  bool accepted = false;
  this->remoteTransport.QueryDirect(
      remote::topics::HandshakeQuery("default"),
      bytes.data(),
      bytes.size(),
      [&](const uint8_t *_data, size_t _len, bool) -> bool
      {
        remote::HandshakeReply rep;
        if (remote::Decode(_data, _len, rep) && rep.accepted)
        {
          if (rep.client_id != 0)
            this->clientId = rep.client_id;
          this->worldEpoch = std::max<uint64_t>(1, rep.world_epoch);
          accepted = true;
          return true;
        }
        return false;
      },
      _timeoutMs);

  this->handshakeDone = accepted;
}

//////////////////////////////////////////////////
bool WasmSimEngine::LoadSdfString(
    const std::string &_sdfXml,
    const std::string &_assetBaseUrl,
    bool _startPaused)
{
  this->assetBaseUrl = _assetBaseUrl;
  this->paused = _startPaused;
  this->pendingForceSteps = 0;

  // Tear down existing upstream system plugins BEFORE clearing ECM / physics
  // so every plugin's gz::transport::Node destructor cleanly unsubscribes.
  this->loadedSystems.clear();
  this->pluginNode.Reset();
  this->navRobots.clear();
  this->joints.clear();
  this->ecm.Clear();
  this->pluginStats = PluginTelemetryStats{};
  this->navBeacon = NavGoalBeaconState{};
  this->suppressReachedEvent = false;

  this->activeWrenches.clear();
  this->models.clear();
  this->links.clear();
  this->sensors.clear();
  this->sensorPoolCache.Clear();
  this->loadWarnings.clear();
  this->cameraPoseOpt.reset();
  this->entityIdToLinkIdx.clear();
  this->nameToLinkIdx.clear();
  this->transportNode.Reset();

  EnsureVirtualMeshLoaderRegistered();

  sdf::Root root;
  sdf::Errors errors = root.LoadSdfString(_sdfXml);
  if (root.WorldCount() == 0 && root.Model() != nullptr)
  {
    // Standalone <model> SDF fallback: wrap in a clean studio <world>.
    // If the model has legs/links extending below z=0 and no explicit elevation,
    // lift it cleanly above ground_plane so articulated robots (e.g. Spot) don't spawn underground.
    const sdf::Model *standaloneModel = root.Model();
    double liftZ = 0.0;
    const gz::math::Pose3d rawModelPose = ResolvePose(standaloneModel->SemanticPose());
    if (std::abs(rawModelPose.Pos().Z()) < 1e-4)
    {
      double minLinkZ = 0.0;
      for (uint64_t lki = 0; lki < standaloneModel->LinkCount(); ++lki)
      {
        if (const sdf::Link *lk = standaloneModel->LinkByIndex(lki))
        {
          const gz::math::Pose3d lp = ResolvePose(lk->SemanticPose());
          minLinkZ = std::min(minLinkZ, lp.Pos().Z());
        }
      }
      if (minLinkZ < -0.05)
      {
        liftZ = std::clamp(-minLinkZ + 0.04, 0.05, 5.0);
      }
    }

    std::string wrapped = "<sdf version=\"1.11\"><world name=\"uploaded_model\">"
        "<physics name=\"mujoco_wasm\" type=\"mujoco\"><max_step_size>0.004</max_step_size></physics>"
        "<model name=\"ground_plane\"><static>true</static><link name=\"link\">"
        "<collision name=\"collision\"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>"
        "<visual name=\"visual\"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>"
        "<material><ambient>0.36 0.39 0.44 1</ambient><diffuse>0.54 0.57 0.62 1</diffuse></material></visual>"
        "</link></model>";
    if (auto modelElem = standaloneModel->Element())
    {
      auto clonedModel = modelElem->Clone();
      if (liftZ > 0.0 && clonedModel && !clonedModel->HasElement("pose"))
      {
        std::ostringstream poseStr;
        poseStr << std::fixed << std::setprecision(4) << "0 0 " << liftZ << " 0 0 0";
        clonedModel->AddElement("pose")->Set(poseStr.str());
        gzmsg << "Elevated standalone model '" << standaloneModel->Name()
              << "' by z=+" << liftZ << "m above ground_plane." << std::endl;
      }
      wrapped += clonedModel ? clonedModel->ToString("") : modelElem->ToString("");
    }
    wrapped += "</world></sdf>";
    sdf::Root wrappedRoot;
    sdf::Errors wrapErrs = wrappedRoot.LoadSdfString(wrapped);
    if (wrappedRoot.WorldCount() > 0)
    {
      root = std::move(wrappedRoot);
      errors = std::move(wrapErrs);
    }
  }
  if (!errors.empty())
  {
    std::ostringstream oss;
    oss << "SDFormat parse errors:";
    for (const auto &e : errors)
      oss << " " << e.Message();
    if (root.WorldCount() == 0)
    {
      gzerr << oss.str() << std::endl;
      this->transportNode.PostError(oss.str());
      return false;
    }
    gzwarn << oss.str() << std::endl;
  }

  if (root.WorldCount() == 0)
  {
    this->transportNode.PostError("SDF contains no <world> element.");
    return false;
  }

  sdf::World *sdfWorld = root.WorldByIndex(0);
  this->worldName = sdfWorld->Name().empty() ? "default" : sdfWorld->Name();

  // Extract optional <gui><camera><pose> or <gui><plugin><camera_pose> for auto-framing
  if (auto worldElem = sdfWorld->Element())
  {
    if (auto guiElem = worldElem->FindElement("gui"))
    {
      if (auto camElem = guiElem->FindElement("camera"))
      {
        if (camElem->HasElement("pose"))
        {
          std::array<double, 6> p6{};
          const std::string poseStr = camElem->Get<std::string>("pose");
          if (ParsePose6String(poseStr, p6))
            this->cameraPoseOpt = p6;
        }
      }
      if (!this->cameraPoseOpt.has_value())
      {
        for (auto plugElem = guiElem->FindElement("plugin");
             plugElem != nullptr;
             plugElem = plugElem->GetNextElement("plugin"))
        {
          if (plugElem->HasElement("camera_pose"))
          {
            std::array<double, 6> p6{};
            if (ParsePose6String(plugElem->Get<std::string>("camera_pose"), p6))
            {
              this->cameraPoseOpt = p6;
              break;
            }
          }
          if (auto camChild = plugElem->FindElement("camera"))
          {
            if (camChild->HasElement("pose"))
            {
              std::array<double, 6> p6{};
              if (ParsePose6String(camChild->Get<std::string>("pose"), p6))
              {
                this->cameraPoseOpt = p6;
                break;
              }
            }
          }
        }
      }
    }
  }

  // Warn gracefully on uncompiled world-level plugins (excluding built-in emulated ones)
  for (const auto &wplug : sdfWorld->Plugins())
  {
    if (!IsBuiltinEmulatedWorldPlugin(wplug.Name(), wplug.Filename()))
    {
      this->AddLoadWarning(
          "Skipped uncompiled world plugin '" +
          FormatPluginLabel(wplug.Name(), wplug.Filename()) + "'.");
    }
  }

  // Sanitize <collision><geometry><mesh> BEFORE MuJoCo world construction:
  // 1) For large concave/hollow static meshes (e.g. warehouse buildings whose
  //    single MuJoCo convex hull would seal the interior into a solid brick),
  //    decompose occupied surfaces into merged tight <box> colliders.
  // 2) Otherwise load valid .stl/.obj meshes from virtual MEMFS if present, or
  //    substitute a safe primitive <box> collider so world load never aborts on .dae/.glb.
  std::function<void(sdf::Model *)> sanitizeModelCollisions = [&](sdf::Model *_model)
  {
    if (!_model)
      return;
    for (uint64_t lki = 0; lki < _model->LinkCount(); ++lki)
    {
      sdf::Link *lk = _model->LinkByIndex(lki);
      if (!lk)
        continue;
      const uint64_t origColCount = lk->CollisionCount();
      for (uint64_t ci = 0; ci < origColCount; ++ci)
      {
        sdf::Collision *col = lk->CollisionByIndex(ci);
        if (!col || !col->Geom())
          continue;
        const auto gtype = col->Geom()->Type();
        if (gtype == sdf::GeometryType::HEIGHTMAP || gtype == sdf::GeometryType::POLYLINE)
        {
          sdf::Box fallbackBox;
          fallbackBox.SetSize(gz::math::Vector3d(1.0, 1.0, 0.2));
          sdf::Geometry fallbackGeom;
          fallbackGeom.SetType(sdf::GeometryType::BOX);
          fallbackGeom.SetBoxShape(fallbackBox);
          col->SetGeom(fallbackGeom);
          this->AddLoadWarning(
              "Replaced unsupported collision geometry on '" +
              _model->Name() + "::" + lk->Name() + "' with primitive box collider.");
          continue;
        }
        if (gtype != sdf::GeometryType::MESH)
          continue;
        const sdf::Mesh *meshShape = col->Geom()->MeshShape();
        if (!meshShape)
          continue;
        const std::string uri = meshShape->Uri();
        const gz::math::Vector3d sc = meshShape->Scale();

        if (_model->Static())
        {
          std::vector<DecomposedBox> boxes;
          std::string decompSummary;
          if (TryDecomposeConcaveStaticMesh(uri, boxes, &decompSummary) && !boxes.empty())
          {
            const gz::math::Pose3d colPose = ResolvePose(col->SemanticPose());
            const std::string baseColName = col->Name();
            std::optional<sdf::Surface> savedSurface;
            if (col->Surface())
              savedSurface.emplace(*col->Surface());

            auto makeBoxGeom = [&](const DecomposedBox &_b) -> sdf::Geometry
            {
              sdf::Box b;
              b.SetSize(gz::math::Vector3d(
                  std::max(0.02, _b.sx * std::abs(sc.X())),
                  std::max(0.02, _b.sy * std::abs(sc.Y())),
                  std::max(0.02, _b.sz * std::abs(sc.Z()))));
              sdf::Geometry g;
              g.SetType(sdf::GeometryType::BOX);
              g.SetBoxShape(b);
              return g;
            };
            auto makeBoxPose = [&](const DecomposedBox &_b) -> gz::math::Pose3d
            {
              return colPose * gz::math::Pose3d(
                  _b.cx * sc.X(), _b.cy * sc.Y(), _b.cz * sc.Z(), 0.0, 0.0, 0.0);
            };

            col->SetRawPose(makeBoxPose(boxes[0]));
            col->SetPoseRelativeTo("");
            col->SetGeom(makeBoxGeom(boxes[0]));

            for (size_t bi = 1; bi < boxes.size(); ++bi)
            {
              sdf::Collision extraCol;
              extraCol.SetName(baseColName + "_decomp_" + std::to_string(bi));
              extraCol.SetRawPose(makeBoxPose(boxes[bi]));
              extraCol.SetPoseRelativeTo("");
              extraCol.SetGeom(makeBoxGeom(boxes[bi]));
              if (savedSurface)
                extraCol.SetSurface(*savedSurface);
              lk->AddCollision(extraCol);
            }

            gzmsg << "Decomposed concave static collision mesh '" << uri << "' on '"
                  << _model->Name() << "::" << lk->Name() << "' into " << decompSummary
                  << "." << std::endl;
            continue;
          }
        }

        const auto *loadedMesh = gz::common::MeshManager::Instance()->Load(uri);
        if (!loadedMesh)
        {
          const double bx = std::clamp(std::abs(sc.X()) * 0.5, 0.05, 5.0);
          const double by = std::clamp(std::abs(sc.Y()) * 0.5, 0.05, 5.0);
          const double bz = std::clamp(std::abs(sc.Z()) * 0.5, 0.05, 5.0);
          sdf::Box fallbackBox;
          fallbackBox.SetSize(gz::math::Vector3d(bx, by, bz));
          sdf::Geometry fallbackGeom;
          fallbackGeom.SetType(sdf::GeometryType::BOX);
          fallbackGeom.SetBoxShape(fallbackBox);
          col->SetGeom(fallbackGeom);
          this->AddLoadWarning(
              "Replaced unresolvable collision mesh '" + uri + "' on '" +
              _model->Name() + "::" + lk->Name() + "' with primitive box collider.");
        }
      }
    }
    for (uint64_t nmi = 0; nmi < _model->ModelCount(); ++nmi)
    {
      sanitizeModelCollisions(_model->ModelByIndex(nmi));
    }
  };
  for (uint64_t mi = 0; mi < sdfWorld->ModelCount(); ++mi)
  {
    sanitizeModelCollisions(sdfWorld->ModelByIndex(mi));
  }

  // Tune ODE-authored wheeled robot joints for MuJoCo stability & responsiveness:
  // 1) SDF ball joints have no <axis> in ODE/DART (ignored there), but MuJoCo
  //    copies <axis><dynamics><damping> onto 3-DOF ball joints — clamping huge
  //    damping on sphere caster balls prevents locked casters.
  // 2) gz-physics-mujoco computes velocity-servo gain kv = J_wheel / (0.05*dt)
  //    from the wheel's diagonal inertia alone; tiny synthetic wheel inertias
  //    (e.g. 3e-5 kg*m^2 on a 46 kg robot) with high passive joint damping/low
  //    effort limits stall DiffDrive unless wheel inertia & effort are sane.
  std::function<void(sdf::Model *)> tuneMujocoRobotJoints = [&](sdf::Model *_model)
  {
    if (!_model || _model->Static())
      return;

    // 1. Clamp spurious huge <damping> on sphere-caster BALL joints
    bool tunedCasters = false;
    for (uint64_t ji = 0; ji < _model->JointCount(); ++ji)
    {
      sdf::Joint *j = _model->JointByIndex(ji);
      if (!j || j->Type() != sdf::JointType::BALL || !j->Axis(0))
        continue;
      const sdf::Link *childLk = _model->LinkByName(j->ChildName());
      bool isSphereCaster = false;
      if (childLk)
      {
        for (uint64_t ci = 0; ci < childLk->CollisionCount(); ++ci)
        {
          if (const auto *c = childLk->CollisionByIndex(ci);
              c && c->Geom() && c->Geom()->Type() == sdf::GeometryType::SPHERE)
          {
            isSphereCaster = true;
            break;
          }
        }
      }
      if (isSphereCaster && (j->Axis(0)->Damping() > 0.05 || j->Axis(0)->Friction() > 0.05))
      {
        sdf::JointAxis axisCopy = *j->Axis(0);
        axisCopy.SetDamping(std::min(axisCopy.Damping(), 0.01));
        axisCopy.SetFriction(std::min(axisCopy.Friction(), 0.01));
        j->SetAxis(0, axisCopy);
        tunedCasters = true;
      }
    }

    // 2. Inspect DiffDrive plugins for driven wheel joints
    std::unordered_set<std::string> drivenWheelJoints;
    double wheelRadius = 0.15;
    for (const auto &plug : _model->Plugins())
    {
      const bool isDiffDrive =
          plug.Filename().find("diff-drive") != std::string::npos ||
          plug.Name().find("DiffDrive") != std::string::npos;
      if (!isDiffDrive || !plug.Element())
        continue;
      auto elem = plug.Element();
      if (elem->HasElement("wheel_radius"))
      {
        const double r = elem->Get<double>("wheel_radius");
        if (r > 0.01 && r < 2.0)
          wheelRadius = r;
      }
      for (const char *tag : {"left_joint", "right_joint"})
      {
        for (auto je = elem->FindElement(tag); je != nullptr; je = je->GetNextElement(tag))
        {
          const std::string jn = je->Get<std::string>();
          if (!jn.empty())
            drivenWheelJoints.insert(jn);
        }
      }
    }

    bool tunedWheels = false;
    if (!drivenWheelJoints.empty())
    {
      double totalMass = 0.0;
      for (uint64_t lki = 0; lki < _model->LinkCount(); ++lki)
      {
        if (const sdf::Link *lk = _model->LinkByIndex(lki))
          totalMass += std::max(0.0, lk->Inertial().MassMatrix().Mass());
      }
      const double reflectedI = 0.5 * std::max(1.0, totalMass) * wheelRadius * wheelRadius;
      const double minWheelIzz = std::clamp(0.03 * reflectedI, 0.002, 0.06);
      const double minWheelEffort = std::max(15.0, 0.5 * totalMass * 2.0 * wheelRadius + 12.0);

      for (uint64_t ji = 0; ji < _model->JointCount(); ++ji)
      {
        sdf::Joint *j = _model->JointByIndex(ji);
        if (!j || drivenWheelJoints.count(j->Name()) == 0)
          continue;

        if (j->Axis(0))
        {
          sdf::JointAxis axisCopy = *j->Axis(0);
          bool changed = false;
          if (axisCopy.Damping() > 0.15)
          {
            axisCopy.SetDamping(0.15);
            changed = true;
          }
          if (axisCopy.Friction() > 0.05)
          {
            axisCopy.SetFriction(0.05);
            changed = true;
          }
          if (std::isfinite(axisCopy.Effort()) && axisCopy.Effort() >= 0.0 &&
              axisCopy.Effort() < minWheelEffort)
          {
            axisCopy.SetEffort(minWheelEffort);
            changed = true;
          }
          if (changed)
          {
            j->SetAxis(0, axisCopy);
            tunedWheels = true;
          }
        }

        if (sdf::Link *wheelLk = _model->LinkByName(j->ChildName()))
        {
          gz::math::Inertiald iner = wheelLk->Inertial();
          gz::math::MassMatrix3d mm = iner.MassMatrix();
          const double curMin = std::min({mm.Ixx(), mm.Iyy(), mm.Izz()});
          if (curMin < minWheelIzz * 0.5)
          {
            const double newIzz = std::max(mm.Izz(), minWheelIzz);
            const double newIxy = std::max(std::max(mm.Ixx(), mm.Iyy()), 0.65 * newIzz);
            mm.SetDiagonalMoments(gz::math::Vector3d(newIxy, newIxy, newIzz));
            mm.SetOffDiagonalMoments(gz::math::Vector3d::Zero);
            if (iner.SetMassMatrix(mm))
            {
              wheelLk->SetInertial(iner);
              tunedWheels = true;
            }
          }
        }
      }
    }

    if (tunedCasters || tunedWheels)
    {
      gzmsg << "Adapted ODE wheel/caster dynamics on '" << _model->Name()
            << "' for MuJoCo velocity-servo stability." << std::endl;
    }

    for (uint64_t nmi = 0; nmi < _model->ModelCount(); ++nmi)
    {
      tuneMujocoRobotJoints(_model->ModelByIndex(nmi));
    }
  };
  for (uint64_t mi = 0; mi < sdfWorld->ModelCount(); ++mi)
  {
    tuneMujocoRobotJoints(sdfWorld->ModelByIndex(mi));
  }

  // Extract physics step size from SDF (clamped to sane MuJoCo range)
  this->stepSize = 0.002;
  if (sdfWorld->PhysicsCount() > 0)
  {
    const sdf::Physics *phys = sdfWorld->PhysicsByIndex(0);
    if (phys && phys->MaxStepSize() > 1e-5 && phys->MaxStepSize() <= 0.05)
      this->stepSize = phys->MaxStepSize();
  }

  // Instantiate fresh static gz-physics MuJoCo plugin & construct SDF world
  this->enginePhysId.reset();
  this->worldPhysId.reset();
  this->physics = StaticPluginRegistry::CreatePhysicsEngine("mujoco");
  this->enginePhysId.emplace(this->physics->InitiateEngine(0));
  this->worldPhysId.emplace(this->physics->ConstructSdfWorld(*this->enginePhysId, *sdfWorld));
  if (!this->worldPhysId || !(*this->worldPhysId))
  {
    this->transportNode.PostError("Failed to construct MuJoCo physics world from SDF.");
    return false;
  }

  // Reset telemetry
  this->stats = SimStatsSnapshot{};
  this->stats.stepSize = this->stepSize;
  this->stats.paused = this->paused;
  this->lastStatsRealTime = -1.0;
  this->lastPosePubRealTime = -1.0;
  this->rtfWindowSim = 0.0;
  this->rtfWindowReal = 0.0;
  this->sensorBackoffUntilRealTime = 0.0;
  this->sensorRoundRobinCursor = 0;
  ++this->worldEpoch;

  // Connect SAB control ring & attempt handshake if available
  this->ConnectSabTransport();
  if (this->sabConnected && !this->handshakeDone)
    this->PerformHandshake(600);

  // Build GZR2 SceneDeltaBatch (namespace "world", clear_namespace = true)
  remote::SceneDeltaBatch batch;
  batch.client_id = this->clientId;
  batch.namespace_prefix = "world";
  batch.world_epoch = this->worldEpoch;
  batch.seq = ++this->deltaSeq;
  batch.sim_time = 0.0;
  batch.clear_namespace = true;

  // Scene configuration (ambient, background, sky)
  batch.has_scene_config = true;
  if (const sdf::Scene *scene = sdfWorld->Scene())
  {
    batch.scene_config.has_ambient = true;
    FillColor4(scene->Ambient(), batch.scene_config.ambient);
    batch.scene_config.has_background = true;
    FillColor4(scene->Background(), batch.scene_config.background);
    batch.scene_config.has_sky = true;
    batch.scene_config.sky_enabled = (scene->Sky() != nullptr) ? 1u : 0u;
  }
  else
  {
    batch.scene_config.has_ambient = true;
    batch.scene_config.ambient[0] = 0.45f;
    batch.scene_config.ambient[1] = 0.45f;
    batch.scene_config.ambient[2] = 0.48f;
    batch.scene_config.ambient[3] = 1.0f;
    batch.scene_config.has_background = true;
    batch.scene_config.background[0] = 0.18f;
    batch.scene_config.background[1] = 0.20f;
    batch.scene_config.background[2] = 0.24f;
    batch.scene_config.background[3] = 1.0f;
    batch.scene_config.has_sky = true;
    batch.scene_config.sky_enabled = 1u;
  }

  uint64_t nextEntityId = 2;  // 1 reserved for world
  uint64_t nextNodeId = 100;
  uint64_t nextMaterialId = 1000;
  uint64_t nextLightId = 2000;
  uint64_t nextSensorId = 3000;

  // Register world entity in ECM
  const gz::sim::Entity worldEntityId = 1;
  this->ecm.CreateEntityWithId(worldEntityId);
  this->ecm.CreateComponent(worldEntityId, gz::sim::components::Name(this->worldName));

  // Structured hierarchical entity tree JSON for gzweb Entity Tree
  // (excludes GUI-only overlay nodes such as nav_goal_*)
  std::ostringstream entitiesJson;
  entitiesJson << "[{\"id\":" << worldEntityId
               << ",\"name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(this->worldName)
               << "\",\"parent_id\":0,\"kind\":\"world\"}";

  // Lights from SDF world
  for (size_t li = 0; li < sdfWorld->LightCount(); ++li)
  {
    const sdf::Light *light = sdfWorld->LightByIndex(li);
    if (!light)
      continue;
    const uint64_t lightEntityId = nextEntityId++;
    remote::LightUpsert lu;
    lu.light_id = nextLightId++;
    lu.parent_id = 0;
    lu.name = light->Name();
    const auto lightPose = ResolvePose(light->SemanticPose());
    lu.local_pose = ToWirePose(lightPose);
    const char *lightTypeStr = "point";
    switch (light->Type())
    {
      case sdf::LightType::DIRECTIONAL:
        lu.kind = remote::LightKind::Directional;
        lightTypeStr = "directional";
        break;
      case sdf::LightType::SPOT:
        lu.kind = remote::LightKind::Spot;
        lightTypeStr = "spot";
        break;
      default:
        lu.kind = remote::LightKind::Point;
        lightTypeStr = "point";
        break;
    }
    entitiesJson << ",{\"id\":" << lightEntityId
                 << ",\"name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(light->Name())
                 << "\",\"parent_id\":" << worldEntityId
                 << ",\"kind\":\"light\",\"light_type\":\"" << lightTypeStr
                 << "\",\"light_id\":" << lu.light_id << "}";
    gz::math::Vector3d dir = light->Direction();
    if (dir.Length() > 1e-6)
      dir.Normalize();
    else
      dir.Set(0.0, 0.0, -1.0);
    dir = lightPose.Rot().RotateVector(dir);
    lu.direction = {
      static_cast<float>(dir.X()),
      static_cast<float>(dir.Y()),
      static_cast<float>(dir.Z())
    };
    FillColor4(light->Diffuse(), lu.diffuse);
    FillColor4(light->Specular(), lu.specular);
    lu.intensity = static_cast<float>(light->Intensity() > 0.0 ? light->Intensity() : 1.0);
    lu.range = static_cast<float>(light->AttenuationRange() > 0.0 ? light->AttenuationRange() : 25.0);
    lu.atten_constant = static_cast<float>(light->ConstantAttenuationFactor());
    lu.atten_linear = static_cast<float>(light->LinearAttenuationFactor());
    lu.atten_quadratic = static_cast<float>(light->QuadraticAttenuationFactor());
    lu.spot_inner_angle = static_cast<float>(light->SpotInnerAngle().Radian());
    lu.spot_outer_angle = static_cast<float>(light->SpotOuterAngle().Radian());
    lu.spot_falloff = static_cast<float>(light->SpotFalloff());
    lu.cast_shadows = light->CastShadows();
    batch.lights.push_back(std::move(lu));
  }

  // Inject a sensible default directional sun if an uploaded SDF defines zero lights
  if (batch.lights.empty())
  {
    const uint64_t sunEntityId = nextEntityId++;
    remote::LightUpsert sun;
    sun.light_id = nextLightId++;
    sun.parent_id = 0;
    sun.name = "default_sun";
    sun.kind = remote::LightKind::Directional;
    sun.local_pose = ToWirePose(gz::math::Pose3d(6.0, -6.0, 12.0, 0.0, 0.0, 0.0));
    gz::math::Vector3d dir(-0.4, 0.3, -0.85);
    dir.Normalize();
    sun.direction = {
      static_cast<float>(dir.X()),
      static_cast<float>(dir.Y()),
      static_cast<float>(dir.Z())
    };
    sun.diffuse[0] = 1.0f; sun.diffuse[1] = 0.98f; sun.diffuse[2] = 0.94f; sun.diffuse[3] = 1.0f;
    sun.specular[0] = 0.6f; sun.specular[1] = 0.6f; sun.specular[2] = 0.6f; sun.specular[3] = 1.0f;
    sun.intensity = 1.6f;
    sun.range = 50.0f;
    sun.cast_shadows = true;
    entitiesJson << ",{\"id\":" << sunEntityId
                 << ",\"name\":\"default_sun\",\"parent_id\":" << worldEntityId
                 << ",\"kind\":\"light\",\"light_type\":\"directional\",\"light_id\":"
                 << sun.light_id << "}";
    batch.lights.push_back(std::move(sun));
  }

  // Build scene_info JSON for gzweb Entity Tree alongside GZR2 entities
  std::ostringstream sceneJson;
  sceneJson << "{\"name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(this->worldName)
            << "\",\"model\":[";
  bool firstModelJson = true;
  std::unordered_set<std::string> usedSensorTopics;

  // Iterate all models in SDF world and bind each link to gz-physics MuJoCo
  for (size_t mi = 0; mi < sdfWorld->ModelCount(); ++mi)
  {
    const sdf::Model *sdfModel = sdfWorld->ModelByIndex(mi);
    if (!sdfModel)
      continue;

    const auto modelPhysId = this->physics->GetModel(*this->worldPhysId, sdfModel->Name());
    const uint64_t modelEntityId = nextEntityId++;
    const gz::math::Pose3d modelWorldPose = ResolvePose(sdfModel->SemanticPose());

    ModelRecord mrec;
    mrec.entityId = modelEntityId;
    mrec.name = sdfModel->Name();
    mrec.isStatic = sdfModel->Static();
    if (modelPhysId)
      mrec.modelPhysId.emplace(modelPhysId);
    mrec.initialWorldPose = modelWorldPose;

    // Register model entity in ECM
    this->ecm.CreateEntityWithId(modelEntityId);
    this->ecm.SetParentEntity(modelEntityId, worldEntityId);
    this->ecm.CreateComponent(modelEntityId, gz::sim::components::Model());
    this->ecm.CreateComponent(modelEntityId, gz::sim::components::Name(sdfModel->Name()));
    this->ecm.CreateComponent(modelEntityId, gz::sim::components::Pose(modelWorldPose));
    this->ecm.CreateComponent(modelEntityId, gz::sim::components::WorldPose(modelWorldPose));

    const std::string canonicalLinkName = sdfModel->CanonicalLinkName();

    if (!firstModelJson)
      sceneJson << ",";
    firstModelJson = false;
    sceneJson << "{\"id\":" << modelEntityId
              << ",\"name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(sdfModel->Name())
              << "\",\"is_static\":" << (sdfModel->Static() ? "true" : "false")
              << ",\"link\":[";
    bool firstLinkJson = true;

    entitiesJson << ",{\"id\":" << modelEntityId
                 << ",\"name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(sdfModel->Name())
                 << "\",\"parent_id\":" << worldEntityId
                 << ",\"kind\":\"model\",\"is_static\":"
                 << (sdfModel->Static() ? "true" : "false") << "}";

    for (size_t lki = 0; lki < sdfModel->LinkCount(); ++lki)
    {
      const sdf::Link *sdfLink = sdfModel->LinkByIndex(lki);
      if (!sdfLink)
        continue;

      const uint64_t linkEntityId = nextEntityId++;
      const uint64_t linkNodeId = nextNodeId++;

      std::optional<gz::physics::Identity> linkPhysId;
      std::optional<gz::physics::FrameID> linkFrameId;
      gz::math::Pose3d linkWorldPose = modelWorldPose * ResolvePose(sdfLink->SemanticPose());

      if (modelPhysId)
      {
        auto lp = this->physics->GetLink(modelPhysId, sdfLink->Name());
        if (lp)
        {
          linkPhysId.emplace(lp);
          linkFrameId.emplace(this->physics->LinkFrameId(*linkPhysId));
          auto frameData = this->physics->FrameDataRelativeToWorld(*linkFrameId);
          linkWorldPose = gz::math::eigen3::convert(frameData.pose);
        }
      }

      const size_t linkIdx = this->links.size();
      LinkRecord lrec;
      lrec.entityId = linkEntityId;
      lrec.modelEntityId = modelEntityId;
      lrec.nodeId = linkNodeId;
      lrec.modelName = sdfModel->Name();
      lrec.linkName = sdfLink->Name();
      lrec.scopedName = sdfModel->Name() + "::" + sdfLink->Name();
      lrec.isStatic = sdfModel->Static();
      if (modelPhysId)
        lrec.modelPhysId.emplace(modelPhysId);
      if (linkPhysId)
        lrec.linkPhysId.emplace(*linkPhysId);
      if (linkFrameId)
        lrec.linkFrameId.emplace(*linkFrameId);
      lrec.initialWorldPose = linkWorldPose;
      lrec.lastWorldPose = linkWorldPose;
      lrec.lastBroadcastPose = linkWorldPose;
      this->links.push_back(std::move(lrec));
      const auto &lrecRef = this->links.back();
      mrec.linkIndices.push_back(linkIdx);

      // Register link entity in ECM (including CanonicalLink for DiffDrive!)
      this->ecm.CreateEntityWithId(linkEntityId);
      this->ecm.SetParentEntity(linkEntityId, modelEntityId);
      this->ecm.CreateComponent(linkEntityId, gz::sim::components::Link());
      this->ecm.CreateComponent(linkEntityId, gz::sim::components::Name(sdfLink->Name()));
      this->ecm.CreateComponent(linkEntityId, gz::sim::components::WorldPose(linkWorldPose));
      const bool isCanonical =
          (!canonicalLinkName.empty() && sdfLink->Name() == canonicalLinkName) ||
          (canonicalLinkName.empty() && lki == 0);
      if (isCanonical)
      {
        this->ecm.CreateComponent(linkEntityId, gz::sim::components::CanonicalLink());
      }

      // Map model ID/name (canonical = first link) and link ID/name -> linkIdx
      if (lki == 0)
      {
        this->entityIdToLinkIdx[modelEntityId] = linkIdx;
        this->nameToLinkIdx[sdfModel->Name()] = linkIdx;
      }
      this->entityIdToLinkIdx[linkEntityId] = linkIdx;
      this->entityIdToLinkIdx[linkNodeId] = linkIdx;
      this->nameToLinkIdx[lrecRef.scopedName] = linkIdx;

      if (!firstLinkJson)
        sceneJson << ",";
      firstLinkJson = false;
      sceneJson << "{\"id\":" << linkEntityId
                << ",\"name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(sdfLink->Name())
                << "\"}";

      entitiesJson << ",{\"id\":" << linkEntityId
                   << ",\"name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(sdfLink->Name())
                   << "\",\"parent_id\":" << modelEntityId
                   << ",\"kind\":\"link\",\"model_id\":" << modelEntityId
                   << ",\"visual_id\":" << linkNodeId
                   << ",\"scoped_name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(lrecRef.scopedName)
                   << "\"}";

      // Create link parent node in GZR2 (direct child of root so TransformUpdate is pure world pose)
      remote::NodeUpsert linkNode;
      linkNode.node_id = linkNodeId;
      linkNode.parent_id = 0;
      linkNode.entity_id = modelEntityId;
      linkNode.name = lrecRef.scopedName;
      linkNode.is_visual = false;
      linkNode.local_pose = ToWirePose(linkWorldPose);
      linkNode.geom_kind = remote::GeometryKind::None;
      batch.nodes.push_back(std::move(linkNode));

      const std::string linkScopedName = lrecRef.scopedName;

      // Create visual child nodes under this link
      for (size_t vi = 0; vi < sdfLink->VisualCount(); ++vi)
      {
        const sdf::Visual *sdfVis = sdfLink->VisualByIndex(vi);
        if (!sdfVis || !sdfVis->Geom())
          continue;

        const uint64_t visNodeId = nextNodeId++;
        const uint64_t visEntityId = nextEntityId++;
        // Register visual entity/node/name -> linkIdx so picking any visual drags its parent link
        this->entityIdToLinkIdx[visEntityId] = linkIdx;
        this->entityIdToLinkIdx[visNodeId] = linkIdx;
        const std::string visScopedName = linkScopedName + "::" + sdfVis->Name();
        this->nameToLinkIdx[visScopedName] = linkIdx;

        entitiesJson << ",{\"id\":" << visEntityId
                     << ",\"name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(sdfVis->Name())
                     << "\",\"parent_id\":" << linkEntityId
                     << ",\"kind\":\"visual\",\"model_id\":" << modelEntityId
                     << ",\"visual_id\":" << visNodeId
                     << ",\"scoped_name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(visScopedName)
                     << "\"}";

        // Material
        uint64_t matId = 0;
        if (const sdf::Material *sdfMat = sdfVis->Material())
        {
          matId = nextMaterialId++;
          remote::MaterialUpsert mu;
          mu.material_id = matId;
          mu.name = visScopedName + "_mat";
          FillColor4(sdfMat->Ambient(), mu.ambient);
          FillColor4(sdfMat->Diffuse(), mu.diffuse);
          FillColor4(sdfMat->Specular(), mu.specular);
          FillColor4(sdfMat->Emissive(), mu.emissive);
          mu.shininess = static_cast<float>(sdfMat->Shininess());
          mu.double_sided = sdfMat->DoubleSided();
          mu.cast_shadows = sdfVis->CastShadows();
          mu.transparency = static_cast<float>(std::clamp(1.0f - mu.diffuse[3], 0.0f, 1.0f));
          if (mu.transparency > 0.01f)
            mu.alpha_mode = remote::AlphaMode::Blend;
          mu.metallic = 0.05f;
          mu.roughness = 0.52f;
          if (const sdf::Pbr *pbr = sdfMat->PbrMaterial())
          {
            if (const sdf::PbrWorkflow *wf = pbr->Workflow(sdf::PbrWorkflowType::METAL))
            {
              mu.metallic = static_cast<float>(wf->Metalness());
              mu.roughness = static_cast<float>(wf->Roughness());
              if (!wf->AlbedoMap().empty())
              {
                mu.albedo_map.asset_id = HashUri64(wf->AlbedoMap());
                mu.albedo_map.uri = wf->AlbedoMap();
                mu.albedo_map.kind = remote::AssetKind::Texture2D;
              }
              if (!wf->NormalMap().empty())
              {
                mu.normal_map.asset_id = HashUri64(wf->NormalMap());
                mu.normal_map.uri = wf->NormalMap();
                mu.normal_map.kind = remote::AssetKind::Texture2D;
              }
              if (!wf->RoughnessMap().empty())
              {
                mu.roughness_map.asset_id = HashUri64(wf->RoughnessMap());
                mu.roughness_map.uri = wf->RoughnessMap();
                mu.roughness_map.kind = remote::AssetKind::Texture2D;
              }
              if (!wf->MetalnessMap().empty())
              {
                mu.metalness_map.asset_id = HashUri64(wf->MetalnessMap());
                mu.metalness_map.uri = wf->MetalnessMap();
                mu.metalness_map.kind = remote::AssetKind::Texture2D;
              }
              if (!wf->EmissiveMap().empty())
              {
                mu.emissive_map.asset_id = HashUri64(wf->EmissiveMap());
                mu.emissive_map.uri = wf->EmissiveMap();
                mu.emissive_map.kind = remote::AssetKind::Texture2D;
              }
              if (!wf->LightMap().empty())
              {
                mu.light_map.asset_id = HashUri64(wf->LightMap());
                mu.light_map.uri = wf->LightMap();
                mu.light_map.kind = remote::AssetKind::Texture2D;
              }
              if (!wf->AmbientOcclusionMap().empty())
              {
                mu.properties.push_back(
                    remote::PropertyKV::String(remote::props::kAoMap, wf->AmbientOcclusionMap()));
              }
            }
          }
          batch.materials.push_back(std::move(mu));
        }

        remote::NodeUpsert vn;
        vn.node_id = visNodeId;
        vn.parent_id = linkNodeId;
        // Tag visual with modelEntityId so RayPick returns the draggable model entity ID
        vn.entity_id = modelEntityId;
        vn.name = (sdfModel->LinkCount() == 1 && sdfLink->VisualCount() == 1)
            ? sdfModel->Name()
            : visScopedName;
        vn.is_visual = true;
        vn.local_pose = ToWirePose(ResolvePose(sdfVis->SemanticPose()));
        vn.material_id = matId;
        vn.cast_shadows = sdfVis->CastShadows();
        vn.transparency = static_cast<float>(sdfVis->Transparency());
        vn.visibility_flags = sdfVis->VisibilityFlags();

        const sdf::Geometry *geom = sdfVis->Geom();
        switch (geom->Type())
        {
          case sdf::GeometryType::BOX:
            if (const auto *b = geom->BoxShape())
            {
              vn.geom_kind = remote::GeometryKind::Box;
              vn.geom_params[0] = static_cast<float>(b->Size().X());
              vn.geom_params[1] = static_cast<float>(b->Size().Y());
              vn.geom_params[2] = static_cast<float>(b->Size().Z());
            }
            break;
          case sdf::GeometryType::SPHERE:
            if (const auto *s = geom->SphereShape())
            {
              // Bevy unit_sphere has diameter 1.0 (radius 0.5)
              vn.geom_kind = remote::GeometryKind::Sphere;
              vn.geom_params[0] = static_cast<float>(2.0 * s->Radius());
            }
            break;
          case sdf::GeometryType::CYLINDER:
            if (const auto *c = geom->CylinderShape())
            {
              // Bevy unit_cylinder has diameter 1.0, height 1.0
              vn.geom_kind = remote::GeometryKind::Cylinder;
              vn.geom_params[0] = static_cast<float>(2.0 * c->Radius());
              vn.geom_params[1] = static_cast<float>(c->Length());
            }
            break;
          case sdf::GeometryType::CAPSULE:
            if (const auto *c = geom->CapsuleShape())
            {
              // Bevy Capsule takes params[0]=radius, params[1]=length
              vn.geom_kind = remote::GeometryKind::Capsule;
              vn.geom_params[0] = static_cast<float>(c->Radius());
              vn.geom_params[1] = static_cast<float>(c->Length());
            }
            break;
          case sdf::GeometryType::CONE:
            if (const auto *c = geom->ConeShape())
            {
              // Bevy unit_cone has diameter 1.0, height 1.0
              vn.geom_kind = remote::GeometryKind::Cone;
              vn.geom_params[0] = static_cast<float>(2.0 * c->Radius());
              vn.geom_params[1] = static_cast<float>(c->Length());
            }
            break;
          case sdf::GeometryType::PLANE:
            if (const auto *p = geom->PlaneShape())
            {
              vn.geom_kind = remote::GeometryKind::Plane;
              vn.geom_params[0] = static_cast<float>(p->Size().X());
              vn.geom_params[1] = static_cast<float>(p->Size().Y());
            }
            break;
          case sdf::GeometryType::ELLIPSOID:
            if (const auto *e = geom->EllipsoidShape())
            {
              vn.geom_kind = remote::GeometryKind::Sphere;
              vn.geom_params[0] = 1.0f;
              vn.local_scale = {
                2.0 * e->Radii().X(),
                2.0 * e->Radii().Y(),
                2.0 * e->Radii().Z()
              };
            }
            break;
          case sdf::GeometryType::MESH:
            if (const auto *m = geom->MeshShape())
            {
              vn.geom_kind = remote::GeometryKind::MeshUri;
              vn.mesh_asset.asset_id = HashUri64(m->Uri() + "#" + m->Submesh());
              vn.mesh_asset.kind = InferMeshAssetKind(m->Uri());
              vn.mesh_asset.uri = m->Uri();
              vn.mesh_asset.submesh_name = m->Submesh();
              vn.mesh_asset.center_submesh = m->CenterSubmesh();
              vn.local_scale = { m->Scale().X(), m->Scale().Y(), m->Scale().Z() };
            }
            break;
          default:
            break;
        }
        batch.nodes.push_back(std::move(vn));
      }

      // Create sensors attached to this link
      for (size_t si = 0; si < sdfLink->SensorCount(); ++si)
      {
        const sdf::Sensor *sdfSens = sdfLink->SensorByIndex(si);
        if (!sdfSens)
          continue;

        const sdf::SensorType stype = sdfSens->Type();
        if (stype != sdf::SensorType::CAMERA &&
            stype != sdf::SensorType::DEPTH_CAMERA &&
            stype != sdf::SensorType::RGBD_CAMERA &&
            stype != sdf::SensorType::GPU_LIDAR)
        {
          continue;
        }

        SensorRecord srec;
        srec.sensorId = nextSensorId++;
        srec.parentNodeId = linkNodeId;
        srec.linkIndex = linkIdx;
        srec.name = sdfSens->Name();
        srec.localPose = ResolvePose(sdfSens->SemanticPose());
        srec.updateRateHz = (sdfSens->UpdateRate() > 0.1) ? sdfSens->UpdateRate() : 10.0;

        remote::SensorUpsert su;
        su.sensor_id = srec.sensorId;
        su.parent_id = linkNodeId;
        su.name = linkScopedName + "::" + sdfSens->Name();
        su.is_viewport = false;
        su.visibility_mask = kSensorVisibilityMask;  // Exclude GUI-only overlays (GZ_VISIBILITY_GUI)
        su.local_pose = ToWirePose(srec.localPose);

        auto sanitizeTopicPart = [](const std::string &_raw) -> std::string
        {
          std::string out = _raw;
          const size_t sep = out.rfind("::");
          if (sep != std::string::npos)
            out = out.substr(sep + 2);
          for (char &c : out)
          {
            if (c == ' ' || c == ':' || c == '/')
              c = '_';
          }
          return out;
        };

        auto pickUniqueTopic = [&](const std::string &_rawTopic, const std::string &_fallback)
        {
          std::string t = NormalizeTopic(_rawTopic, _fallback);
          if (_rawTopic.empty() && usedSensorTopics.count(t) > 0)
          {
            const std::string linkLeaf = sanitizeTopicPart(sdfLink->Name());
            const std::string sensLeaf = sanitizeTopicPart(sdfSens->Name());
            const bool genericLink =
                linkLeaf.empty() || linkLeaf == "base_link" || linkLeaf == "body" ||
                linkLeaf == "chassis" || linkLeaf == "link";
            if (!genericLink && linkLeaf != sensLeaf)
              t = "/" + linkLeaf + "/" + sensLeaf;
            else
              t = "/" + sensLeaf;
          }
          if (usedSensorTopics.count(t) > 0)
            t += "_" + std::to_string(srec.sensorId);
          usedSensorTopics.insert(t);
          return t;
        };

        if (stype == sdf::SensorType::CAMERA ||
            stype == sdf::SensorType::DEPTH_CAMERA ||
            stype == sdf::SensorType::RGBD_CAMERA)
        {
          const sdf::Camera *cam = sdfSens->CameraSensor();
          srec.width = (cam && cam->ImageWidth() > 0) ? cam->ImageWidth() : 320u;
          srec.height = (cam && cam->ImageHeight() > 0) ? cam->ImageHeight() : 240u;
          srec.hfov = (cam && cam->HorizontalFov().Radian() > 0.05)
              ? cam->HorizontalFov().Radian() : 1.0471975511965976;
          srec.nearClip = (cam && cam->NearClip() > 0.0) ? cam->NearClip() : 0.05;
          srec.farClip = (cam && cam->FarClip() > 0.0) ? cam->FarClip() : 100.0;
          srec.depthNear = (cam && cam->HasDepthNearClip() && cam->DepthNearClip() > 0.0)
              ? cam->DepthNearClip() : srec.nearClip;
          srec.depthFar = (cam && cam->HasDepthFarClip() && cam->DepthFarClip() > 0.0)
              ? cam->DepthFarClip() : std::min(srec.farClip, 20.0);

          if (stype == sdf::SensorType::CAMERA)
          {
            srec.kind = remote::SensorKind::Camera;
            srec.pixelFormat = kPfR8G8B8A8;
            srec.outputMask = remote::kSensorOutRgba;
            srec.baseTopic = pickUniqueTopic(sdfSens->Topic(), "/camera");
            srec.rgbTopic = srec.baseTopic;
          }
          else if (stype == sdf::SensorType::DEPTH_CAMERA)
          {
            srec.kind = remote::SensorKind::DepthCamera;
            srec.pixelFormat = kPfFloat32R;
            srec.outputMask = remote::kSensorOutDepth;
            srec.baseTopic = pickUniqueTopic(sdfSens->Topic(), "/depth_camera");
            srec.depthTopic = srec.baseTopic;
          }
          else
          {
            srec.kind = remote::SensorKind::RgbdCamera;
            srec.pixelFormat = kPfR8G8B8A8;
            srec.outputMask = remote::kSensorOutRgba | remote::kSensorOutDepth;
            srec.baseTopic = pickUniqueTopic(sdfSens->Topic(), "/rgbd_camera");
            srec.rgbTopic = srec.baseTopic + "/image";
            srec.depthTopic = srec.baseTopic + "/depth_image";
          }

          su.kind = srec.kind;
          su.width = srec.width;
          su.height = srec.height;
          su.pixel_format = srec.pixelFormat;
          su.hfov = srec.hfov;
          su.near_clip = srec.nearClip;
          su.far_clip = srec.farClip;
          su.depth_near = srec.depthNear;
          su.depth_far = srec.depthFar;
          su.output_mask = srec.outputMask;
        }
        else  // GPU_LIDAR
        {
          const sdf::Lidar *lidar = sdfSens->LidarSensor();
          srec.kind = remote::SensorKind::GpuRays;
          srec.hCount = (lidar && lidar->HorizontalScanSamples() > 0)
              ? lidar->HorizontalScanSamples() : 640u;
          srec.vCount = (lidar && lidar->VerticalScanSamples() > 0)
              ? lidar->VerticalScanSamples() : 16u;
          srec.width = srec.hCount;
          srec.height = srec.vCount;
          srec.hAngleMin = lidar ? lidar->HorizontalScanMinAngle().Radian() : -3.141592653589793;
          srec.hAngleMax = lidar ? lidar->HorizontalScanMaxAngle().Radian() : 3.141592653589793;
          srec.vAngleMin = lidar ? lidar->VerticalScanMinAngle().Radian() : -0.2617993878;
          srec.vAngleMax = lidar ? lidar->VerticalScanMaxAngle().Radian() : 0.2617993878;
          srec.rangeMin = (lidar && lidar->RangeMin() > 0.0) ? lidar->RangeMin() : 0.1;
          srec.rangeMax = (lidar && lidar->RangeMax() > 0.0) ? lidar->RangeMax() : 30.0;
          srec.pixelFormat = kPfFloat32Rgb;
          srec.outputMask = remote::kSensorOutDepth | remote::kSensorOutIntensity;
          srec.baseTopic = pickUniqueTopic(sdfSens->Topic(), "/lidar");
          srec.lidarTopic = srec.baseTopic;
          srec.lidarPointsTopic = srec.baseTopic + "/points";

          su.kind = remote::SensorKind::GpuRays;
          su.h_count = srec.hCount;
          su.v_count = srec.vCount;
          su.width = srec.hCount;
          su.height = srec.vCount;
          su.h_angle_min = srec.hAngleMin;
          su.h_angle_max = srec.hAngleMax;
          su.v_angle_min = srec.vAngleMin;
          su.v_angle_max = srec.vAngleMax;
          su.range_min = srec.rangeMin;
          su.range_max = srec.rangeMax;
          su.near_clip = srec.rangeMin;
          su.far_clip = srec.rangeMax;
          su.output_mask = srec.outputMask;
          su.pixel_format = srec.pixelFormat;
        }

        const uint64_t sensorEntityId = nextEntityId++;
        const char *sensorTypeStr = "camera";
        if (stype == sdf::SensorType::DEPTH_CAMERA) sensorTypeStr = "depth_camera";
        else if (stype == sdf::SensorType::RGBD_CAMERA) sensorTypeStr = "rgbd_camera";
        else if (stype == sdf::SensorType::GPU_LIDAR) sensorTypeStr = "gpu_lidar";
        entitiesJson << ",{\"id\":" << sensorEntityId
                     << ",\"name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(sdfSens->Name())
                     << "\",\"parent_id\":" << linkEntityId
                     << ",\"kind\":\"sensor\",\"model_id\":" << modelEntityId
                     << ",\"sensor_id\":" << srec.sensorId
                     << ",\"sensor_type\":\"" << sensorTypeStr
                     << "\",\"topic\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(srec.baseTopic)
                     << "\",\"scoped_name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(su.name)
                     << "\"}";

        batch.sensors.push_back(std::move(su));
        this->sensors.push_back(std::move(srec));
      }
    }

    sceneJson << "]}";

    // Register model joints in ECM and bind them to gz-physics MuJoCo
    for (size_t ji = 0; ji < sdfModel->JointCount(); ++ji)
    {
      const sdf::Joint *sdfJoint = sdfModel->JointByIndex(ji);
      if (!sdfJoint)
        continue;
      const gz::sim::Entity jointEntityId = nextEntityId++;
      this->ecm.CreateEntityWithId(jointEntityId);
      this->ecm.SetParentEntity(jointEntityId, modelEntityId);
      this->ecm.CreateComponent(jointEntityId, gz::sim::components::Joint());
      this->ecm.CreateComponent(jointEntityId, gz::sim::components::Name(sdfJoint->Name()));

      if (modelPhysId && sdfJoint->Type() != sdf::JointType::FIXED)
      {
        auto jPhys = this->physics->GetJoint(modelPhysId, sdfJoint->Name());
        if (jPhys)
        {
          const size_t dofs = this->physics->GetJointDegreesOfFreedom(jPhys);
          if (dofs > 0)
          {
            JointRecord jrec;
            jrec.entityId = jointEntityId;
            jrec.modelEntityId = modelEntityId;
            jrec.modelName = sdfModel->Name();
            jrec.jointName = sdfJoint->Name();
            jrec.jointPhysId.emplace(jPhys);
            jrec.dofs = dofs;
            std::vector<double> initPos(jrec.dofs, 0.0);
            for (size_t d = 0; d < jrec.dofs; ++d)
              initPos[d] = this->physics->GetJointPosition(jPhys, d);
            this->ecm.CreateComponent(jointEntityId, gz::sim::components::JointPosition(initPos));
            this->joints.push_back(std::move(jrec));
          }
        }
      }
    }

    // Load and configure unmodified upstream gz::sim::System plugins via static registry
    const auto &modelPlugins = sdfModel->Plugins();
    if (!modelPlugins.empty())
    {
      // Sort plugins so DiffDrive configures BEFORE DriveToPoseController
      std::vector<size_t> plugOrder(modelPlugins.size());
      for (size_t i = 0; i < modelPlugins.size(); ++i)
        plugOrder[i] = i;
      std::stable_sort(plugOrder.begin(), plugOrder.end(),
          [&](size_t _a, size_t _b)
          {
            auto rank = [&](size_t _idx) -> int
            {
              const auto &p = modelPlugins[_idx];
              if (p.Filename().find("diff-drive") != std::string::npos ||
                  p.Name().find("DiffDrive") != std::string::npos)
                return 0;
              if (p.Filename().find("drive-to-pose") != std::string::npos ||
                  p.Name().find("DriveToPoseController") != std::string::npos)
                return 1;
              return 2;
            };
            return rank(_a) < rank(_b);
          });

      NavRobotBridge rb;
      rb.modelName = sdfModel->Name();
      rb.canonicalLinkIdx = mrec.linkIndices.empty() ? 0 : mrec.linkIndices.front();
      rb.poseTopic = "/model/" + sdfModel->Name() + "/pose";
      rb.cmdPoseTopic = "/model/" + sdfModel->Name() + "/cmd_pose";
      rb.cmdVelTopic = "/model/" + sdfModel->Name() + "/cmd_vel";
      rb.odomTopic = "/model/" + sdfModel->Name() + "/odometry";
      rb.reachedPoseTopic = "/model/" + sdfModel->Name() + "/reached_pose";

      bool modelNeedsPosePub = false;
      for (size_t pi : plugOrder)
      {
        const auto &p = modelPlugins[pi];
        if (p.Filename().find("drive-to-pose") != std::string::npos ||
            p.Name().find("DriveToPoseController") != std::string::npos)
        {
          modelNeedsPosePub = true;
          break;
        }
      }
      if (modelNeedsPosePub)
      {
        rb.posePub = this->pluginNode.Advertise<gz::msgs::Pose_V>(rb.poseTopic);
      }

      auto &broker = gz::transport::wasm::InProcessBroker::Instance();

      for (size_t pi : plugOrder)
      {
        const auto &plug = modelPlugins[pi];
        std::string resolvedName;
        auto sys = SystemPluginRegistry::Instance().Create(
            plug.Name(), plug.Filename(), &resolvedName);
        if (!sys)
        {
          this->AddLoadWarning(
              "Skipped uncompiled model plugin '" +
              FormatPluginLabel(plug.Name(), plug.Filename()) +
              "' on '" + sdfModel->Name() + "'.");
          continue;
        }

        // Snapshot broker topics before Configure() to capture exact plugin topics
        std::set<std::string> pubsBefore, subsBefore;
        for (const auto &kv : broker.PublishedTopics())
          pubsBefore.insert(kv.first);
        for (const auto &kv : broker.SubscribedTopics())
          subsBefore.insert(kv.first);

        std::shared_ptr<sdf::Element> clonedSdf;
        if (plug.Element())
          clonedSdf = plug.Element()->Clone();
        else
          clonedSdf = std::make_shared<sdf::Element>();

        if (auto *cfg = dynamic_cast<gz::sim::ISystemConfigure *>(sys.get()))
        {
          cfg->Configure(modelEntityId, clonedSdf, this->ecm, this->eventMgr);
        }

        std::set<std::string> topicSet;
        for (const auto &kv : broker.PublishedTopics())
        {
          if (pubsBefore.find(kv.first) == pubsBefore.end())
          {
            topicSet.insert(kv.first);
            if (kv.second == "gz.msgs.Odometry")
              rb.odomTopic = kv.first;
            else if (kv.second == "gz.msgs.Pose" &&
                     kv.first.find("reached_pose") != std::string::npos)
              rb.reachedPoseTopic = kv.first;
          }
        }
        for (const auto &kv : broker.SubscribedTopics())
        {
          if (subsBefore.find(kv.first) == subsBefore.end())
          {
            topicSet.insert(kv.first);
            if (kv.second == "gz.msgs.Twist")
              rb.cmdVelTopic = kv.first;
            else if (kv.second == "gz.msgs.Pose_V" &&
                     kv.first.find("cmd_pose") != std::string::npos)
              rb.cmdPoseTopic = kv.first;
          }
        }

        if (resolvedName.find("DiffDrive") != std::string::npos)
          rb.hasDiffDrive = true;
        if (resolvedName.find("DriveToPoseController") != std::string::npos)
        {
          rb.hasDriveToPose = true;
          topicSet.insert(rb.poseTopic);
          topicSet.insert(rb.cmdPoseTopic);
          topicSet.insert(rb.cmdVelTopic);
          topicSet.insert(rb.reachedPoseTopic);
        }

        LoadedSystemRecord sysRec;
        sysRec.name = resolvedName.empty() ? plug.Name() : resolvedName;
        sysRec.filename = plug.Filename();
        sysRec.modelName = sdfModel->Name();
        sysRec.modelEntity = modelEntityId;
        sysRec.sdfElem = clonedSdf;
        sysRec.topics.assign(topicSet.begin(), topicSet.end());
        sysRec.preUpdate = dynamic_cast<gz::sim::ISystemPreUpdate *>(sys.get());
        sysRec.update = dynamic_cast<gz::sim::ISystemUpdate *>(sys.get());
        sysRec.postUpdate = dynamic_cast<gz::sim::ISystemPostUpdate *>(sys.get());
        sysRec.system = std::move(sys);
        gzmsg << "Loaded system plugin '" << sysRec.name
              << "' on model '" << sdfModel->Name() << "'." << std::endl;
        this->loadedSystems.push_back(std::move(sysRec));
      }

      if (rb.hasDiffDrive || rb.hasDriveToPose)
      {
        if (!rb.posePub.Valid())
          rb.posePub = this->pluginNode.Advertise<gz::msgs::Pose_V>(rb.poseTopic);
        rb.cmdPosePub = this->pluginNode.Advertise<gz::msgs::Pose_V>(rb.cmdPoseTopic);
        rb.cmdVelPub = this->pluginNode.Advertise<gz::msgs::Twist>(rb.cmdVelTopic);

        const size_t robotIdx = this->navRobots.size();
        const std::string odomTopicCopy = rb.odomTopic;
        const std::string cmdVelTopicCopy = rb.cmdVelTopic;
        const std::string reachedTopicCopy = rb.reachedPoseTopic;
        this->navRobots.push_back(std::move(rb));

        // Mirror genuine upstream DiffDrive /odometry -> MessagePort
        this->pluginNode.Subscribe<gz::msgs::Odometry>(
            odomTopicCopy,
            [this, robotIdx, odomTopicCopy](const gz::msgs::Odometry &_msg)
            {
              ++this->pluginStats.odomCount;
              if (robotIdx >= this->navRobots.size())
                return;
              auto &r = this->navRobots[robotIdx];
              if (this->stats.simTime - r.lastOdomPortEmitSimTime < 0.045)
                return;
              r.lastOdomPortEmitSimTime = this->stats.simTime;
              const gz::math::Pose3d wp =
                  (r.canonicalLinkIdx < this->links.size())
                      ? this->links[r.canonicalLinkIdx].lastWorldPose
                      : gz::math::Pose3d::Zero;
              const std::string json = FormatOdomJson(_msg, wp);
              this->transportNode.PublishJson(odomTopicCopy, "gz.msgs.Odometry", json, true);
              if (odomTopicCopy != "/odom")
                this->transportNode.PublishJson("/odom", "gz.msgs.Odometry", json, true);
            });

        // Mirror genuine upstream DriveToPoseController -> DiffDrive /cmd_vel -> MessagePort
        this->pluginNode.Subscribe<gz::msgs::Twist>(
            cmdVelTopicCopy,
            [this, robotIdx, cmdVelTopicCopy](const gz::msgs::Twist &_msg)
            {
              ++this->pluginStats.cmdVelCount;
              if (robotIdx >= this->navRobots.size())
                return;
              auto &r = this->navRobots[robotIdx];
              const double lin = _msg.linear().x();
              const double ang = _msg.angular().z();
              const bool changed =
                  std::abs(lin - r.lastCmdVelLin) > 0.02 ||
                  std::abs(ang - r.lastCmdVelAng) > 0.02 ||
                  ((std::abs(lin) < 1e-4 && std::abs(r.lastCmdVelLin) >= 1e-4) ||
                   (std::abs(ang) < 1e-4 && std::abs(r.lastCmdVelAng) >= 1e-4));
              if (!changed && (this->stats.simTime - r.lastCmdVelPortEmitSimTime < 0.095))
                return;
              r.lastCmdVelPortEmitSimTime = this->stats.simTime;
              r.lastCmdVelLin = lin;
              r.lastCmdVelAng = ang;
              const std::string json = FormatTwistJson(_msg);
              this->transportNode.PublishJson(cmdVelTopicCopy, "gz.msgs.Twist", json, true);
              if (cmdVelTopicCopy != "/cmd_vel")
                this->transportNode.PublishJson("/cmd_vel", "gz.msgs.Twist", json, true);
            });

        // Mirror genuine upstream DriveToPoseController /reached_pose -> beacon green + MessagePort
        this->pluginNode.Subscribe<gz::msgs::Pose>(
            reachedTopicCopy,
            [this, reachedTopicCopy](const gz::msgs::Pose &_msg)
            {
              if (this->suppressReachedEvent)
                return;
              ++this->pluginStats.reachedPoseCount;
              if (this->navBeacon.active)
              {
                this->navBeacon.reached = true;
                this->UpdateNavGoalBeacon(true, true);
              }
              const std::string json = FormatPoseJson(_msg);
              this->transportNode.PublishJson(reachedTopicCopy, "gz.msgs.Pose", json, true);
              if (reachedTopicCopy != "/reached_pose")
                this->transportNode.PublishJson("/reached_pose", "gz.msgs.Pose", json, true);
            });
      }
    }

    this->models.push_back(std::move(mrec));
  }
  entitiesJson << "]";
  const std::string entitiesJsonStr = entitiesJson.str();
  sceneJson << "],\"entities\":" << entitiesJsonStr << "}";

  // Seed initial robot poses into DriveToPoseController immediately
  this->PublishNavRobotPoses();

  this->initialBatch = std::move(batch);

  // Register topics/services on MessagePort gz-transport shim
  this->RegisterTopicsAndServices();

  // Publish initial GZR2 SceneDeltaBatch over sab_control + announce ready on MessagePort
  this->EmitInitialSceneDelta(sceneJson.str(), entitiesJsonStr);
  this->PublishStats();
  this->PublishDynamicPoses();
  gzmsg << "Loaded world '" << this->worldName << "' ("
        << this->models.size() << " models, "
        << this->links.size() << " links, "
        << this->joints.size() << " active joints, "
        << this->sensors.size() << " sensors, dt="
        << this->stepSize << "s)." << std::endl;
  return true;
}

//////////////////////////////////////////////////
void WasmSimEngine::RegisterTopicsAndServices()
{
  const std::string worldPrefix = "/world/" + this->worldName;

  this->transportNode.Advertise(worldPrefix + "/stats", "gz.msgs.WorldStatistics");
  this->transportNode.Advertise(worldPrefix + "/dynamic_pose/info", "gz.msgs.Pose_V");
  this->transportNode.Advertise(worldPrefix + "/scene/info", "gz.msgs.Scene");
  this->transportNode.Advertise(worldPrefix + "/wrench", "gz.msgs.EntityWrench");

  for (const auto &s : this->sensors)
  {
    if (!s.rgbTopic.empty())
      this->transportNode.Advertise(s.rgbTopic, "gz.msgs.Image");
    if (!s.depthTopic.empty())
      this->transportNode.Advertise(s.depthTopic, "gz.msgs.Image");
    if (!s.lidarTopic.empty())
      this->transportNode.Advertise(s.lidarTopic, "gz.msgs.LaserScan");
    if (!s.lidarPointsTopic.empty())
      this->transportNode.Advertise(s.lidarPointsTopic, "gz.msgs.PointCloudPacked");
  }

  auto makeCmdVelHandler = [this](const std::string &_modelName)
  {
    return [this, _modelName](const std::string &_json)
    {
      gz::math::Vector3d lin(0, 0, 0), ang(0, 0, 0);
      bool gotLin = JsonGetVec3(_json, "linear", lin);
      bool gotAng = JsonGetVec3(_json, "angular", ang);
      if (!gotLin)
      {
        double lv = 0.0;
        if (JsonGetDouble(_json, "linear_vel", lv))
          lin.X(lv);
      }
      if (!gotAng)
      {
        double av = 0.0;
        if (JsonGetDouble(_json, "angular_vel", av))
          ang.Z(av);
      }
      this->SetCmdVel(lin.X(), ang.Z(), _modelName);
    };
  };

  auto makeCmdPoseHandler = [this](const std::string &_modelName)
  {
    return [this, _modelName](const std::string &_json)
    {
      std::string src = _json;
      gz::math::Vector3d pos(0, 0, 0);
      bool gotPos = JsonGetVec3(src, "position", pos);
      if (!gotPos)
      {
        // Support gz.msgs.Pose_V JSON: { "pose": [ { "position": ..., "orientation": ... } ] }
        std::string poseArr, firstPose;
        if (JsonExtractRaw(_json, "pose", poseArr) &&
            JsonExtractFirstArrayElem(poseArr, firstPose))
        {
          src = firstPose;
          gotPos = JsonGetVec3(src, "position", pos);
        }
      }
      if (!gotPos)
      {
        double x = 0.0, y = 0.0, z = 0.0;
        bool gx = JsonGetDouble(src, "x", x);
        bool gy = JsonGetDouble(src, "y", y);
        JsonGetDouble(src, "z", z);
        if (gx || gy)
        {
          pos.Set(x, y, z);
          gotPos = true;
        }
      }
      if (!gotPos)
        return;

      std::optional<double> yawOpt;
      double yawVal = 0.0;
      if (JsonGetDouble(_json, "yaw", yawVal) || JsonGetDouble(src, "yaw", yawVal))
      {
        yawOpt = yawVal;
      }

      std::optional<gz::math::Quaterniond> quatOpt;
      gz::math::Quaterniond q(1, 0, 0, 0);
      if (JsonGetQuat(src, "orientation", q) || JsonGetQuat(_json, "orientation", q))
      {
        quatOpt = q;
      }

      bool autoYaw = false;
      JsonGetBool(_json, "auto_yaw", autoYaw);
      if (autoYaw)
      {
        yawOpt.reset();
        quatOpt.reset();
      }

      this->SetCmdPose(pos.X(), pos.Y(), pos.Z(), yawOpt, quatOpt, _modelName);
    };
  };

  for (const auto &rb : this->navRobots)
  {
    this->transportNode.Advertise(rb.cmdVelTopic, "gz.msgs.Twist");
    this->transportNode.Advertise(rb.odomTopic, "gz.msgs.Odometry");
    this->transportNode.Advertise(rb.poseTopic, "gz.msgs.Pose_V");
    this->transportNode.SubscribeLocal(rb.cmdVelTopic, makeCmdVelHandler(rb.modelName));

    if (rb.hasDriveToPose)
    {
      this->transportNode.Advertise(rb.cmdPoseTopic, "gz.msgs.Pose_V");
      this->transportNode.Advertise(rb.reachedPoseTopic, "gz.msgs.Pose");
      this->transportNode.SubscribeLocal(rb.cmdPoseTopic, makeCmdPoseHandler(rb.modelName));
    }
  }

  // Convenience short aliases so both canonical /model/<robot>/* and short topics work seamlessly
  if (!this->navRobots.empty())
  {
    this->transportNode.Advertise("/cmd_vel", "gz.msgs.Twist");
    this->transportNode.Advertise("/odom", "gz.msgs.Odometry");
    this->transportNode.Advertise("/cmd_pose", "gz.msgs.Pose_V");
    this->transportNode.Advertise("/reached_pose", "gz.msgs.Pose");
  }
  this->transportNode.SubscribeLocal("/cmd_vel", makeCmdVelHandler(""));
  this->transportNode.SubscribeLocal("/cmd_pose", makeCmdPoseHandler(""));

  // UserCommands: /world/<w>/wrench
  auto wrenchHandler = [this](const std::string &_json)
  {
    uint64_t entityId = 0;
    std::string entityName;
    JsonGetUInt64(_json, "entity_id", entityId);
    JsonGetString(_json, "entity_name", entityName);

    std::string entityObj;
    if (JsonExtractRaw(_json, "entity", entityObj))
    {
      if (entityId == 0)
        JsonGetUInt64(entityObj, "id", entityId);
      if (entityName.empty())
        JsonGetString(entityObj, "name", entityName);
    }

    gz::math::Vector3d force(0, 0, 0), torque(0, 0, 0);
    bool gotForce = JsonGetVec3(_json, "force", force);
    bool gotTorque = JsonGetVec3(_json, "torque", torque);
    std::string wrenchObj;
    if (JsonExtractRaw(_json, "wrench", wrenchObj))
    {
      if (!gotForce)
        JsonGetVec3(wrenchObj, "force", force);
      if (!gotTorque)
        JsonGetVec3(wrenchObj, "torque", torque);
    }

    bool persistent = true;
    JsonGetBool(_json, "persistent", persistent);
    bool clear = false;
    JsonGetBool(_json, "clear", clear);

    this->ApplyEntityWrench(entityId, entityName, force, torque, persistent, clear);
  };
  this->transportNode.SubscribeLocal(worldPrefix + "/wrench", wrenchHandler);
  this->transportNode.SubscribeLocal("/world/default/wrench", wrenchHandler);

  // UserCommands: /world/<w>/control service
  auto controlHandler = [this](const std::string &_json) -> std::string
  {
    bool pauseVal = false;
    if (JsonGetBool(_json, "pause", pauseVal))
      this->SetPaused(pauseVal);

    bool stepVal = false;
    if (JsonGetBool(_json, "step", stepVal) && stepVal)
      this->pendingForceSteps += 1;

    uint64_t multiStep = 0;
    if (JsonGetUInt64(_json, "multi_step", multiStep) && multiStep > 0)
      this->pendingForceSteps += static_cast<uint32_t>(std::min<uint64_t>(multiStep, 1000));

    bool resetAll = false;
    JsonGetBool(_json, "reset_all", resetAll);
    std::string resetObj;
    if (!resetAll && JsonExtractRaw(_json, "reset", resetObj))
      JsonGetBool(resetObj, "all", resetAll);
    if (resetAll)
      this->ResetWorld();

    return "{\"data\":true}";
  };
  this->transportNode.AdvertiseService(worldPrefix + "/control", controlHandler);
  this->transportNode.AdvertiseService("/world/default/control", controlHandler);

  // UserCommands: /world/<w>/set_pose (supports both req and pub, plus /world/default/set_pose alias)
  auto handleSetPoseJson = [this](const std::string &_json) -> bool
  {
    uint64_t id = 0;
    std::string name;
    JsonGetUInt64(_json, "id", id);
    JsonGetUInt64(_json, "entity_id", id);
    JsonGetString(_json, "name", name);
    JsonGetString(_json, "entity_name", name);

    std::string entityObj;
    if (JsonExtractRaw(_json, "entity", entityObj))
    {
      if (id == 0)
        JsonGetUInt64(entityObj, "id", id);
      if (name.empty())
        JsonGetString(entityObj, "name", name);
    }

    size_t linkIdx = 0;
    if (!this->ResolveTargetLink(id, name, linkIdx))
      return false;

    const gz::math::Pose3d curPose = this->links[linkIdx].lastWorldPose;
    gz::math::Vector3d pos = curPose.Pos();
    gz::math::Quaterniond quat = curPose.Rot();

    std::string poseSrc = _json;
    std::string nestedPose;
    if (JsonExtractRaw(_json, "pose", nestedPose))
      poseSrc = nestedPose;

    JsonGetVec3(poseSrc, "position", pos);
    if (JsonGetQuat(poseSrc, "orientation", quat))
    {
      const double q2 = quat.W() * quat.W() + quat.X() * quat.X() +
                        quat.Y() * quat.Y() + quat.Z() * quat.Z();
      if (q2 > 1e-12)
        quat.Normalize();
      else
        quat = curPose.Rot();
    }

    return this->SetEntityPose(id, name, gz::math::Pose3d(pos, quat));
  };

  auto setPoseService = [handleSetPoseJson](const std::string &_json) -> std::string
  {
    const bool ok = handleSetPoseJson(_json);
    return ok ? "{\"data\":true}" : "{\"data\":false}";
  };
  auto setPoseTopic = [handleSetPoseJson](const std::string &_json)
  {
    (void)handleSetPoseJson(_json);
  };

  this->transportNode.Advertise(worldPrefix + "/set_pose", "gz.msgs.Pose");
  this->transportNode.AdvertiseService(worldPrefix + "/set_pose", setPoseService);
  this->transportNode.AdvertiseService("/world/default/set_pose", setPoseService);
  this->transportNode.SubscribeLocal(worldPrefix + "/set_pose", setPoseTopic);
  this->transportNode.SubscribeLocal("/world/default/set_pose", setPoseTopic);
}

//////////////////////////////////////////////////
std::string WasmSimEngine::GetPluginsJson() const
{
  std::ostringstream oss;
  oss << "[";
  for (size_t i = 0; i < this->loadedSystems.size(); ++i)
  {
    if (i > 0) oss << ",";
    const auto &s = this->loadedSystems[i];
    oss << "{\"name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(s.name)
        << "\",\"filename\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(s.filename)
        << "\",\"model\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(s.modelName)
        << "\",\"topics\":[";
    for (size_t ti = 0; ti < s.topics.size(); ++ti)
    {
      if (ti > 0) oss << ",";
      oss << "\"" << gz::transport::wasm::MessagePortNode::EscapeJson(s.topics[ti]) << "\"";
    }
    oss << "]}";
  }
  oss << "]";
  return oss.str();
}

//////////////////////////////////////////////////
void WasmSimEngine::AddLoadWarning(const std::string &_warning)
{
  if (_warning.empty())
    return;
  if (std::find(this->loadWarnings.begin(), this->loadWarnings.end(), _warning) ==
      this->loadWarnings.end())
  {
    this->loadWarnings.push_back(_warning);
    gzwarn << _warning << std::endl;
  }
}

//////////////////////////////////////////////////
std::string WasmSimEngine::GetWarningsJson() const
{
  std::ostringstream oss;
  oss << "[";
  for (size_t i = 0; i < this->loadWarnings.size(); ++i)
  {
    if (i > 0) oss << ",";
    oss << "\"" << gz::transport::wasm::MessagePortNode::EscapeJson(this->loadWarnings[i]) << "\"";
  }
  oss << "]";
  return oss.str();
}

//////////////////////////////////////////////////
std::string WasmSimEngine::GetCameraPoseJson() const
{
  if (!this->cameraPoseOpt.has_value())
    return "null";
  const auto &p = *this->cameraPoseOpt;
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(4)
      << "[" << p[0] << "," << p[1] << "," << p[2]
      << "," << p[3] << "," << p[4] << "," << p[5] << "]";
  return oss.str();
}

//////////////////////////////////////////////////
void WasmSimEngine::EmitInitialSceneDelta(
    const std::string &_sceneJson, const std::string &_entitiesJson)
{
  if (this->sabConnected && this->deltaPub)
  {
    const auto payload = remote::Encode(this->initialBatch);
    if (this->deltaPub->Publish(payload))
      ++this->stats.deltaBatchesSent;
  }
  this->transportNode.PostReady(
      this->worldName,
      this->GetPluginsJson(),
      _entitiesJson,
      this->GetWarningsJson(),
      this->GetCameraPoseJson());
  this->transportNode.PostSceneInfo(this->worldName, _sceneJson);
  this->transportNode.PublishJson(
      "/world/" + this->worldName + "/scene/info",
      "gz.msgs.Scene",
      _sceneJson,
      true);
}

//////////////////////////////////////////////////
void WasmSimEngine::SetPaused(bool _paused)
{
  this->paused = _paused;
  this->stats.paused = _paused;
  if (_paused)
  {
    this->stats.realTimeFactor = 0.0;
    this->rtfWindowSim = 0.0;
    this->rtfWindowReal = 0.0;
  }
  this->PublishStats();
}

//////////////////////////////////////////////////
void WasmSimEngine::SetSensorsEnabled(bool _enabled)
{
  if (this->sensorsEnabled == _enabled)
    return;
  this->sensorsEnabled = _enabled;
  if (_enabled)
  {
    this->sensorBackoffUntilRealTime = 0.0;
    for (auto &s : this->sensors)
      s.lastTriggerSimTime = -1e9;
  }
  this->PublishStats();
}

//////////////////////////////////////////////////
void WasmSimEngine::CancelActiveNavGoal(const std::string &_modelName)
{
  if (!this->navBeacon.active)
    return;

  this->suppressReachedEvent = true;
  this->PublishNavRobotPoses();
  for (const auto &rb : this->navRobots)
  {
    if (!_modelName.empty() && rb.modelName != _modelName)
      continue;
    if (!rb.hasDriveToPose || rb.canonicalLinkIdx >= this->links.size())
      continue;
    const auto &curPose = this->links[rb.canonicalLinkIdx].lastWorldPose;
    gz::msgs::Pose_V cancelMsg;
    gz::msgs::Set(cancelMsg.add_pose(), curPose);
    rb.cmdPosePub.Publish(cancelMsg);
  }
  // Tick DriveToPoseController once so it resets targetPose immediately
  gz::sim::UpdateInfo cancelInfo;
  cancelInfo.paused = false;
  cancelInfo.simTime = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(this->stats.simTime));
  cancelInfo.dt = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(this->stepSize));
  for (auto &sys : this->loadedSystems)
  {
    if (sys.postUpdate && sys.name.find("DriveToPoseController") != std::string::npos)
    {
      if (_modelName.empty() || sys.modelName == _modelName)
        sys.postUpdate->PostUpdate(cancelInfo, this->ecm);
    }
  }
  this->suppressReachedEvent = false;
  this->UpdateNavGoalBeacon(false, false);
}

//////////////////////////////////////////////////
void WasmSimEngine::UpdateNavGoalBeacon(bool _visible, bool _reached)
{
  this->navBeacon.active = _visible;
  this->navBeacon.reached = _visible && _reached;

  if (!this->sabConnected || !this->deltaPub)
    return;

  remote::SceneDeltaBatch batch;
  batch.client_id = this->clientId;
  batch.namespace_prefix = "world";
  batch.world_epoch = this->worldEpoch;
  batch.sim_time = this->stats.simTime;

  if (!_visible)
  {
    if (!this->navBeacon.spawned)
      return;
    batch.destroy_nodes = {
      kNavBeaconOrbNodeId,
      kNavBeaconStemNodeId,
      kNavBeaconInnerDiscNodeId,
      kNavBeaconOuterDiscNodeId,
      kNavBeaconRootNodeId,
    };
    this->navBeacon.spawned = false;
  }
  else
  {
    const uint64_t outerMatId = _reached ? kNavBeaconGreenOuterMatId : kNavBeaconCyanOuterMatId;
    const uint64_t coreMatId = _reached ? kNavBeaconGreenCoreMatId : kNavBeaconCyanCoreMatId;

    auto setRgba = [](float _dst[4], float _r, float _g, float _b, float _a)
    {
      _dst[0] = _r;
      _dst[1] = _g;
      _dst[2] = _b;
      _dst[3] = _a;
    };

    remote::MaterialUpsert outerMat;
    outerMat.material_id = outerMatId;
    outerMat.name = _reached ? "nav_goal_green_outer" : "nav_goal_cyan_outer";
    if (_reached)
    {
      setRgba(outerMat.ambient, 0.06f, 0.90f, 0.44f, 0.78f);
      setRgba(outerMat.diffuse, 0.10f, 0.95f, 0.48f, 0.78f);
      setRgba(outerMat.emissive, 0.06f, 0.90f, 0.42f, 1.0f);
    }
    else
    {
      setRgba(outerMat.ambient, 0.04f, 0.84f, 0.98f, 0.76f);
      setRgba(outerMat.diffuse, 0.08f, 0.88f, 1.00f, 0.76f);
      setRgba(outerMat.emissive, 0.04f, 0.85f, 1.00f, 1.0f);
    }
    setRgba(outerMat.specular, 0.6f, 0.9f, 1.0f, 1.0f);
    outerMat.metallic = 0.08f;
    outerMat.roughness = 0.22f;
    outerMat.transparency = 0.24f;
    outerMat.alpha_mode = remote::AlphaMode::Blend;
    outerMat.double_sided = true;
    outerMat.cast_shadows = false;
    batch.materials.push_back(std::move(outerMat));

    remote::MaterialUpsert coreMat;
    coreMat.material_id = coreMatId;
    coreMat.name = _reached ? "nav_goal_green_core" : "nav_goal_cyan_core";
    if (_reached)
    {
      setRgba(coreMat.ambient, 0.42f, 1.00f, 0.68f, 1.0f);
      setRgba(coreMat.diffuse, 0.45f, 1.00f, 0.72f, 1.0f);
      setRgba(coreMat.emissive, 0.20f, 0.98f, 0.56f, 1.0f);
    }
    else
    {
      setRgba(coreMat.ambient, 0.55f, 0.96f, 1.00f, 1.0f);
      setRgba(coreMat.diffuse, 0.65f, 0.98f, 1.00f, 1.0f);
      setRgba(coreMat.emissive, 0.25f, 0.94f, 1.00f, 1.0f);
    }
    setRgba(coreMat.specular, 1.0f, 1.0f, 1.0f, 1.0f);
    coreMat.metallic = 0.05f;
    coreMat.roughness = 0.15f;
    coreMat.transparency = 0.0f;
    coreMat.alpha_mode = remote::AlphaMode::Opaque;
    coreMat.cast_shadows = false;
    batch.materials.push_back(std::move(coreMat));

    const gz::math::Pose3d rootPose(
        this->navBeacon.targetPose.Pos().X(),
        this->navBeacon.targetPose.Pos().Y(),
        std::max(0.0, this->navBeacon.targetPose.Pos().Z()),
        0.0, 0.0, 0.0);

    remote::NodeUpsert rootNode;
    rootNode.node_id = kNavBeaconRootNodeId;
    rootNode.parent_id = 0;
    rootNode.entity_id = 0;
    rootNode.name = "nav_goal_beacon";
    rootNode.is_visual = false;
    rootNode.local_pose = ToWirePose(rootPose);
    rootNode.geom_kind = remote::GeometryKind::None;
    rootNode.visibility_flags = kVisibilityGui;
    rootNode.cast_shadows = false;
    rootNode.properties.push_back(remote::PropertyKV::Bool("gz:gui_overlay", true));
    batch.nodes.push_back(std::move(rootNode));

    remote::NodeUpsert outerDisc;
    outerDisc.node_id = kNavBeaconOuterDiscNodeId;
    outerDisc.parent_id = kNavBeaconRootNodeId;
    outerDisc.entity_id = 0;
    outerDisc.name = "nav_goal_outer_disc";
    outerDisc.is_visual = true;
    outerDisc.local_pose = ToWirePose(gz::math::Pose3d(0.0, 0.0, 0.012, 0.0, 0.0, 0.0));
    outerDisc.geom_kind = remote::GeometryKind::Cylinder;
    outerDisc.geom_params[0] = 0.76f;  // diameter (radius 0.38m)
    outerDisc.geom_params[1] = 0.014f;
    outerDisc.material_id = outerMatId;
    outerDisc.visibility_flags = kVisibilityGui;
    outerDisc.cast_shadows = false;
    outerDisc.transparency = 0.24f;
    outerDisc.properties.push_back(remote::PropertyKV::Bool("gz:gui_overlay", true));
    batch.nodes.push_back(std::move(outerDisc));

    remote::NodeUpsert innerDisc;
    innerDisc.node_id = kNavBeaconInnerDiscNodeId;
    innerDisc.parent_id = kNavBeaconRootNodeId;
    innerDisc.entity_id = 0;
    innerDisc.name = "nav_goal_inner_disc";
    innerDisc.is_visual = true;
    innerDisc.local_pose = ToWirePose(gz::math::Pose3d(0.0, 0.0, 0.018, 0.0, 0.0, 0.0));
    innerDisc.geom_kind = remote::GeometryKind::Cylinder;
    innerDisc.geom_params[0] = 0.30f;  // diameter (radius 0.15m)
    innerDisc.geom_params[1] = 0.022f;
    innerDisc.material_id = coreMatId;
    innerDisc.visibility_flags = kVisibilityGui;
    innerDisc.cast_shadows = false;
    innerDisc.properties.push_back(remote::PropertyKV::Bool("gz:gui_overlay", true));
    batch.nodes.push_back(std::move(innerDisc));

    remote::NodeUpsert stem;
    stem.node_id = kNavBeaconStemNodeId;
    stem.parent_id = kNavBeaconRootNodeId;
    stem.entity_id = 0;
    stem.name = "nav_goal_stem";
    stem.is_visual = true;
    stem.local_pose = ToWirePose(gz::math::Pose3d(0.0, 0.0, 0.19, 0.0, 0.0, 0.0));
    stem.geom_kind = remote::GeometryKind::Cylinder;
    stem.geom_params[0] = 0.044f;
    stem.geom_params[1] = 0.32f;
    stem.material_id = outerMatId;
    stem.visibility_flags = kVisibilityGui;
    stem.cast_shadows = false;
    stem.properties.push_back(remote::PropertyKV::Bool("gz:gui_overlay", true));
    batch.nodes.push_back(std::move(stem));

    remote::NodeUpsert orb;
    orb.node_id = kNavBeaconOrbNodeId;
    orb.parent_id = kNavBeaconRootNodeId;
    orb.entity_id = 0;
    orb.name = "nav_goal_orb";
    orb.is_visual = true;
    orb.local_pose = ToWirePose(gz::math::Pose3d(0.0, 0.0, 0.39, 0.0, 0.0, 0.0));
    orb.geom_kind = remote::GeometryKind::Sphere;
    orb.geom_params[0] = 0.16f;  // diameter (radius 0.08m)
    orb.material_id = coreMatId;
    orb.visibility_flags = kVisibilityGui;
    orb.cast_shadows = false;
    orb.properties.push_back(remote::PropertyKV::Bool("gz:gui_overlay", true));
    batch.nodes.push_back(std::move(orb));

    this->navBeacon.spawned = true;
  }

  batch.seq = ++this->deltaSeq;
  const auto payload = remote::Encode(batch);
  if (this->deltaPub->Publish(payload))
    ++this->stats.deltaBatchesSent;
}

//////////////////////////////////////////////////
void WasmSimEngine::SetCmdVel(
    double _linearX, double _angularZ, const std::string &_modelName)
{
  // Manual velocity override cleanly cancels any active autonomous navigation goal
  if (this->navBeacon.active && !this->navBeacon.reached)
  {
    this->CancelActiveNavGoal(_modelName);
  }

  gz::msgs::Twist twist;
  twist.mutable_linear()->set_x(std::clamp(_linearX, -5.0, 5.0));
  twist.mutable_angular()->set_z(std::clamp(_angularZ, -6.0, 6.0));

  for (const auto &rb : this->navRobots)
  {
    if (!_modelName.empty() && rb.modelName != _modelName)
      continue;
    rb.cmdVelPub.Publish(twist);
  }
}

//////////////////////////////////////////////////
bool WasmSimEngine::SetCmdPose(
    double _x,
    double _y,
    double _z,
    std::optional<double> _yawOpt,
    std::optional<gz::math::Quaterniond> _quatOpt,
    const std::string &_modelName)
{
  bool dispatched = false;
  this->PublishNavRobotPoses();

  for (const auto &rb : this->navRobots)
  {
    if (!_modelName.empty() && rb.modelName != _modelName)
      continue;
    if (!rb.hasDriveToPose)
      continue;

    gz::math::Quaterniond targetRot(1.0, 0.0, 0.0, 0.0);
    if (_yawOpt.has_value())
    {
      targetRot = gz::math::Quaterniond(0.0, 0.0, *_yawOpt);
    }
    else if (_quatOpt.has_value())
    {
      targetRot = *_quatOpt;
      targetRot.Normalize();
    }
    else if (rb.canonicalLinkIdx < this->links.size())
    {
      // Auto-face arrival heading from current robot pose to clicked floor point
      const auto &cur = this->links[rb.canonicalLinkIdx].lastWorldPose;
      const double dx = _x - cur.Pos().X();
      const double dy = _y - cur.Pos().Y();
      const double yaw = (dx * dx + dy * dy > 1e-4) ? std::atan2(dy, dx) : cur.Rot().Yaw();
      targetRot = gz::math::Quaterniond(0.0, 0.0, yaw);
    }

    const gz::math::Pose3d targetPose(gz::math::Vector3d(_x, _y, _z), targetRot);
    gz::msgs::Pose_V cmdMsg;
    gz::msgs::Set(cmdMsg.add_pose(), targetPose);
    rb.cmdPosePub.Publish(cmdMsg);
    ++this->pluginStats.cmdPoseCount;

    this->navBeacon.targetPose = targetPose;
    this->UpdateNavGoalBeacon(true, false);
    dispatched = true;
  }

  return dispatched;
}

//////////////////////////////////////////////////
void WasmSimEngine::SyncMujocoToEcm()
{
  if (!this->physics)
    return;

  for (const auto &jrec : this->joints)
  {
    if (!jrec.jointPhysId)
      continue;
    std::vector<double> pos(jrec.dofs, 0.0);
    for (size_t d = 0; d < jrec.dofs; ++d)
      pos[d] = this->physics->GetJointPosition(*jrec.jointPhysId, d);
    this->ecm.SetComponentData<gz::sim::components::JointPosition>(jrec.entityId, pos);
  }

  for (auto &lk : this->links)
  {
    if (lk.isStatic || !lk.linkPhysId || !lk.linkFrameId)
      continue;
    auto fd = this->physics->FrameDataRelativeToWorld(*lk.linkFrameId);
    lk.lastWorldPose = gz::math::eigen3::convert(fd.pose);
    this->ecm.SetComponentData<gz::sim::components::WorldPose>(lk.entityId, lk.lastWorldPose);
  }
}

//////////////////////////////////////////////////
void WasmSimEngine::ApplyEcmJointCommandsToMujoco()
{
  if (!this->physics)
    return;

  for (const auto &jrec : this->joints)
  {
    if (!jrec.jointPhysId)
      continue;
    const auto *velCmd = this->ecm.Component<gz::sim::components::JointVelocityCmd>(jrec.entityId);
    if (!velCmd || velCmd->Data().empty())
      continue;
    const size_t n = std::min(jrec.dofs, velCmd->Data().size());
    for (size_t d = 0; d < n; ++d)
    {
      this->physics->SetJointVelocityCommand(*jrec.jointPhysId, d, velCmd->Data()[d]);
    }
  }
}

//////////////////////////////////////////////////
void WasmSimEngine::PublishNavRobotPoses()
{
  for (const auto &rb : this->navRobots)
  {
    if (rb.canonicalLinkIdx >= this->links.size() || !rb.posePub.Valid())
      continue;
    const auto &pose = this->links[rb.canonicalLinkIdx].lastWorldPose;
    gz::msgs::Pose_V msg;
    gz::msgs::Pose *p = msg.add_pose();
    p->set_name(rb.modelName);
    gz::msgs::Set(p, pose);
    rb.posePub.Publish(msg);
  }
}

//////////////////////////////////////////////////
void WasmSimEngine::ReconfigureLoadedSystems()
{
  // Destroy all plugin instances first so old internal transport nodes cleanly unregister
  for (auto &sys : this->loadedSystems)
  {
    sys.preUpdate = nullptr;
    sys.update = nullptr;
    sys.postUpdate = nullptr;
    sys.system.reset();
  }

  // Re-instantiate & Configure in saved order (DiffDrive before DriveToPoseController)
  for (auto &sys : this->loadedSystems)
  {
    std::string resolved;
    sys.system = SystemPluginRegistry::Instance().Create(sys.name, sys.filename, &resolved);
    if (!sys.system)
      continue;
    sys.preUpdate = dynamic_cast<gz::sim::ISystemPreUpdate *>(sys.system.get());
    sys.update = dynamic_cast<gz::sim::ISystemUpdate *>(sys.system.get());
    sys.postUpdate = dynamic_cast<gz::sim::ISystemPostUpdate *>(sys.system.get());
    if (auto *cfg = dynamic_cast<gz::sim::ISystemConfigure *>(sys.system.get()))
    {
      cfg->Configure(sys.modelEntity, sys.sdfElem, this->ecm, this->eventMgr);
    }
  }

  for (auto &rb : this->navRobots)
  {
    rb.lastCmdVelPortEmitSimTime = -1e9;
    rb.lastCmdVelLin = 0.0;
    rb.lastCmdVelAng = 0.0;
    rb.lastOdomPortEmitSimTime = -1e9;
  }
}

//////////////////////////////////////////////////
bool WasmSimEngine::ResolveTargetLink(
    uint64_t _entityId, const std::string &_entityName, size_t &_linkIdxOut) const
{
  if (_entityId != 0)
  {
    auto it = this->entityIdToLinkIdx.find(_entityId);
    if (it != this->entityIdToLinkIdx.end())
    {
      _linkIdxOut = it->second;
      return true;
    }
  }
  if (!_entityName.empty())
  {
    auto it = this->nameToLinkIdx.find(_entityName);
    if (it != this->nameToLinkIdx.end())
    {
      _linkIdxOut = it->second;
      return true;
    }
    // Try stripping scoped suffix to match model name
    const size_t sep = _entityName.find("::");
    if (sep != std::string::npos)
    {
      auto it2 = this->nameToLinkIdx.find(_entityName.substr(0, sep));
      if (it2 != this->nameToLinkIdx.end())
      {
        _linkIdxOut = it2->second;
        return true;
      }
    }
  }
  return false;
}

//////////////////////////////////////////////////
bool WasmSimEngine::ApplyEntityWrench(
    uint64_t _entityId,
    const std::string &_entityName,
    const gz::math::Vector3d &_force,
    const gz::math::Vector3d &_torque,
    bool _persistent,
    bool _clear)
{
  size_t linkIdx = 0;
  if (!this->ResolveTargetLink(_entityId, _entityName, linkIdx))
    return false;

  if (this->links[linkIdx].isStatic || !this->links[linkIdx].linkPhysId)
    return false;

  const bool isZero = (_force.SquaredLength() < 1e-12 && _torque.SquaredLength() < 1e-12);
  if (_clear || (_persistent && isZero))
  {
    this->activeWrenches.erase(linkIdx);
    return true;
  }

  // Clamp magnitude for numerical stability under interactive browser drags
  gz::math::Vector3d f = _force;
  if (f.Length() > 2000.0)
    f = f.Normalized() * 2000.0;
  gz::math::Vector3d t = _torque;
  if (t.Length() > 500.0)
    t = t.Normalized() * 500.0;

  ActiveWrench aw;
  aw.linkIndex = linkIdx;
  aw.force = f;
  aw.torque = t;
  aw.persistent = _persistent;
  // Auto-expire persistent wrenches after 0.6s sim-time if no refresh arrives
  aw.expiresAtSimTime = this->stats.simTime + (_persistent ? 0.6 : this->stepSize * 2.0);
  this->activeWrenches[linkIdx] = aw;
  return true;
}

//////////////////////////////////////////////////
bool WasmSimEngine::SetEntityPose(
    uint64_t _entityId,
    const std::string &_entityName,
    const gz::math::Pose3d &_pose)
{
  size_t linkIdx = 0;
  if (!this->ResolveTargetLink(_entityId, _entityName, linkIdx))
    return false;

  auto &lrec = this->links[linkIdx];
  gz::math::Pose3d targetPose = _pose;
  {
    const auto &q = targetPose.Rot();
    const double q2 = q.W() * q.W() + q.X() * q.X() + q.Y() * q.Y() + q.Z() * q.Z();
    if (q2 > 1e-12)
      targetPose.Rot().Normalize();
    else
      targetPose.Rot() = gz::math::Quaterniond::Identity;
  }

  // Locate owning ModelRecord so all child links move coherently
  ModelRecord *targetModel = nullptr;
  for (auto &m : this->models)
  {
    if (m.entityId == lrec.modelEntityId)
    {
      targetModel = &m;
      break;
    }
  }

  const size_t canonicalIdx =
      (targetModel && !targetModel->linkIndices.empty())
          ? targetModel->linkIndices.front()
          : linkIdx;
  const gz::math::Pose3d oldCanonicalPose = this->links[canonicalIdx].lastWorldPose;
  const gz::math::Pose3d delta = targetPose * oldCanonicalPose.Inverse();

  // Clear any active drag wrenches on this model so it doesn't fight the teleport
  if (targetModel)
  {
    for (size_t li : targetModel->linkIndices)
      this->activeWrenches.erase(li);
  }
  else
  {
    this->activeWrenches.erase(linkIdx);
  }

  bool updatedInMujoco = false;
  if (this->physics && lrec.modelPhysId)
  {
    auto fg = this->physics->FindFreeGroup(*lrec.modelPhysId);
    if (fg)
    {
      this->physics->SetFreeGroupPose(fg, gz::math::eigen3::convert(targetPose));
      if (!lrec.isStatic)
      {
        this->physics->SetFreeGroupLinearVel(fg, Eigen::Vector3d::Zero());
        this->physics->SetFreeGroupAngularVel(fg, Eigen::Vector3d::Zero());
      }
      updatedInMujoco = true;
    }
  }

  if (lrec.isStatic || !updatedInMujoco)
  {
    // Update every link in static (or non-physics) model via rigid delta and mark for GZR2 emission
    const std::vector<size_t> singleLink{linkIdx};
    const auto &indices = targetModel ? targetModel->linkIndices : singleLink;
    for (size_t li : indices)
    {
      auto &lk = this->links[li];
      lk.lastWorldPose = delta * lk.lastWorldPose;
      lk.forceEmitTransform = true;
      this->ecm.SetComponentData<gz::sim::components::WorldPose>(lk.entityId, lk.lastWorldPose);
    }
    if (targetModel)
    {
      this->ecm.SetComponentData<gz::sim::components::Pose>(targetModel->entityId, targetPose);
      this->ecm.SetComponentData<gz::sim::components::WorldPose>(targetModel->entityId, targetPose);
    }
  }
  else if (targetModel)
  {
    this->ecm.SetComponentData<gz::sim::components::Pose>(targetModel->entityId, targetPose);
    this->ecm.SetComponentData<gz::sim::components::WorldPose>(targetModel->entityId, targetPose);
  }

  this->SyncMujocoToEcm();
  this->PublishNavRobotPoses();
  this->EmitTransformDelta(true);
  this->PublishDynamicPoses();
  return true;
}

//////////////////////////////////////////////////
void WasmSimEngine::ResetWorld()
{
  if (!this->physics)
    return;

  this->activeWrenches.clear();
  this->UpdateNavGoalBeacon(false, false);

  for (const auto &m : this->models)
  {
    if (m.isStatic)
    {
      bool staticMoved = false;
      for (size_t li : m.linkIndices)
      {
        auto &lk = this->links[li];
        const double dp = (lk.lastWorldPose.Pos() - lk.initialWorldPose.Pos()).SquaredLength();
        const double dq = std::abs(
            lk.lastWorldPose.Rot().W() * lk.initialWorldPose.Rot().W() +
            lk.lastWorldPose.Rot().X() * lk.initialWorldPose.Rot().X() +
            lk.lastWorldPose.Rot().Y() * lk.initialWorldPose.Rot().Y() +
            lk.lastWorldPose.Rot().Z() * lk.initialWorldPose.Rot().Z());
        if (dp > 1e-8 || dq < 0.999999)
        {
          staticMoved = true;
          lk.lastWorldPose = lk.initialWorldPose;
          lk.forceEmitTransform = true;
          this->ecm.SetComponentData<gz::sim::components::WorldPose>(lk.entityId, lk.lastWorldPose);
        }
      }
      if (staticMoved && m.modelPhysId)
      {
        auto fg = this->physics->FindFreeGroup(*m.modelPhysId);
        if (fg)
          this->physics->SetFreeGroupPose(fg, gz::math::eigen3::convert(m.initialWorldPose));
      }
      continue;
    }

    if (!m.modelPhysId)
      continue;
    auto fg = this->physics->FindFreeGroup(*m.modelPhysId);
    if (fg)
    {
      this->physics->SetFreeGroupPose(fg, gz::math::eigen3::convert(m.initialWorldPose));
      this->physics->SetFreeGroupLinearVel(fg, Eigen::Vector3d::Zero());
      this->physics->SetFreeGroupAngularVel(fg, Eigen::Vector3d::Zero());
    }
    const size_t nJoints = this->physics->GetJointCount(*m.modelPhysId);
    for (size_t ji = 0; ji < nJoints; ++ji)
    {
      auto jid = this->physics->GetJoint(*m.modelPhysId, ji);
      if (!jid) continue;
      const size_t dofs = this->physics->GetJointDegreesOfFreedom(jid);
      for (size_t d = 0; d < dofs; ++d)
      {
        this->physics->SetJointPosition(jid, d, 0.0);
        this->physics->SetJointVelocity(jid, d, 0.0);
        this->physics->SetJointVelocityCommand(jid, d, 0.0);
      }
    }
  }

  for (const auto &jrec : this->joints)
  {
    std::vector<double> zeros(jrec.dofs, 0.0);
    this->ecm.SetComponentData<gz::sim::components::JointVelocityCmd>(jrec.entityId, zeros);
  }

  this->stats.simTime = 0.0;
  this->stats.realTime = 0.0;
  this->stats.iterations = 0;
  this->rtfWindowSim = 0.0;
  this->rtfWindowReal = 0.0;
  for (auto &s : this->sensors)
    s.lastTriggerSimTime = -1e9;

  this->SyncMujocoToEcm();
  this->ReconfigureLoadedSystems();
  this->PublishNavRobotPoses();
  this->EmitTransformDelta(true);
  this->PublishStats();
  this->PublishDynamicPoses();
  gzmsg << "Reset world '" << this->worldName << "'." << std::endl;
}

//////////////////////////////////////////////////
void WasmSimEngine::Step(uint32_t _numSteps, double _realDtSec, bool _forceStep)
{
  if (!this->physics || !this->worldPhysId)
    return;

  if (_realDtSec > 0.0 && std::isfinite(_realDtSec))
  {
    this->stats.realTime += _realDtSec;
    this->rtfWindowReal += _realDtSec;
  }

  uint32_t stepsToRun = 0;
  if (_forceStep)
  {
    stepsToRun = _numSteps;
  }
  else if (!this->paused)
  {
    stepsToRun = _numSteps;
  }
  else if (this->pendingForceSteps > 0)
  {
    stepsToRun = std::min<uint32_t>(_numSteps > 0 ? _numSteps : 1u, this->pendingForceSteps);
    this->pendingForceSteps -= stepsToRun;
  }

  if (stepsToRun > 0)
  {
    gz::physics::ForwardStep::Input input;
    const auto dtDur = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(this->stepSize));
    input.Get<std::chrono::steady_clock::duration>() = dtDur;
    gz::physics::ForwardStep::Output output;
    gz::physics::ForwardStep::State state;

    for (uint32_t stepIdx = 0; stepIdx < stepsToRun; ++stepIdx)
    {
      // Build Gazebo UpdateInfo for this step (simTime = time reached after step)
      gz::sim::UpdateInfo updateInfo;
      updateInfo.dt = dtDur;
      updateInfo.simTime = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(this->stats.simTime + this->stepSize));
      updateInfo.realTime = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(this->stats.realTime));
      updateInfo.iterations = this->stats.iterations + 1;
      updateInfo.paused = false;

      // 1. PreUpdate on unmodified upstream systems (e.g. DiffDrive writes JointVelocityCmd)
      for (auto &sys : this->loadedSystems)
      {
        if (sys.preUpdate)
          sys.preUpdate->PreUpdate(updateInfo, this->ecm);
      }

      // 2. Apply ECM JointVelocityCmd to MuJoCo joints
      this->ApplyEcmJointCommandsToMujoco();

      // 3. Apply active EntityWrench forces/torques before mj_step
      for (auto it = this->activeWrenches.begin(); it != this->activeWrenches.end(); )
      {
        const auto &aw = it->second;
        if (this->stats.simTime > aw.expiresAtSimTime)
        {
          it = this->activeWrenches.erase(it);
          continue;
        }
        const auto &lrec = this->links[aw.linkIndex];
        if (lrec.linkPhysId && lrec.linkFrameId)
        {
          auto fd = this->physics->FrameDataRelativeToWorld(*lrec.linkFrameId);
          const Eigen::Vector3d worldPos = fd.pose.translation();
          const Eigen::Vector3d f(aw.force.X(), aw.force.Y(), aw.force.Z());
          const Eigen::Vector3d t(aw.torque.X(), aw.torque.Y(), aw.torque.Z());
          if (f.squaredNorm() > 1e-12)
            this->physics->AddLinkExternalForceInWorld(*lrec.linkPhysId, f, worldPos);
          if (t.squaredNorm() > 1e-12)
            this->physics->AddLinkExternalTorqueInWorld(*lrec.linkPhysId, t);
        }
        if (!aw.persistent)
          it = this->activeWrenches.erase(it);
        else
          ++it;
      }

      // 4. Advance MuJoCo physics
      this->physics->WorldForwardStep(*this->worldPhysId, output, state, input);
      this->stats.simTime += this->stepSize;
      this->rtfWindowSim += this->stepSize;
      ++this->stats.iterations;

      // 5. Sync updated MuJoCo poses & wheel joint positions back into ECM
      this->SyncMujocoToEcm();

      // 6. Publish robot world poses on /model/<robot>/pose (feeds DriveToPoseController)
      this->PublishNavRobotPoses();

      // 7. Update & PostUpdate on unmodified upstream systems.
      //    Run PostUpdate in reverse configure order so DriveToPoseController publishes
      //    /cmd_vel into DiffDrive before DiffDrive::UpdateVelocity & UpdateOdometry!
      for (auto &sys : this->loadedSystems)
      {
        if (sys.update)
          sys.update->Update(updateInfo, this->ecm);
      }
      for (auto it = this->loadedSystems.rbegin(); it != this->loadedSystems.rend(); ++it)
      {
        if (it->postUpdate)
          it->postUpdate->PostUpdate(updateInfo, this->ecm);
      }
    }

    // Emit updated dynamic link transforms into sab_control
    this->EmitTransformDelta(false);
  }

  // Trigger due GPU/CPU sensors over sab_control -> Bevy/Filament -> sab_sensor_pool
  // ONLY when sensorsEnabled is true AND simulation is actively advancing (0% sensor cost when OFF or paused)
  if (this->sensorsEnabled && !this->sensors.empty() && this->sabConnected &&
      (!this->paused || stepsToRun > 0))
  {
    this->TriggerDueSensors();
  }

  // Compute smoothed RTF over 0.25s windows
  if (this->rtfWindowReal >= 0.25)
  {
    this->stats.realTimeFactor = this->paused ? 0.0 : (this->rtfWindowSim / this->rtfWindowReal);
    this->rtfWindowSim = 0.0;
    this->rtfWindowReal = 0.0;
  }

  // Publish stats calmly (~6.7 Hz playing, ~2 Hz paused) and dynamic poses (~6.7 Hz playing)
  const double statsInterval = this->paused ? 0.50 : 0.15;
  if (this->lastStatsRealTime < 0.0 ||
      this->stats.realTime - this->lastStatsRealTime >= statsInterval ||
      _forceStep)
  {
    this->lastStatsRealTime = this->stats.realTime;
    this->PublishStats();
  }

  if ((!this->paused || _forceStep) &&
      (this->lastPosePubRealTime < 0.0 ||
       this->stats.realTime - this->lastPosePubRealTime >= 0.15 ||
       _forceStep))
  {
    this->lastPosePubRealTime = this->stats.realTime;
    this->PublishDynamicPoses();
  }
}

//////////////////////////////////////////////////
void WasmSimEngine::EmitTransformDelta(bool _forceAll)
{
  remote::SceneDeltaBatch batch;
  batch.client_id = this->clientId;
  batch.namespace_prefix = "world";
  batch.world_epoch = this->worldEpoch;
  batch.sim_time = this->stats.simTime;

  for (auto &lk : this->links)
  {
    if (lk.isStatic)
    {
      if (!lk.forceEmitTransform)
        continue;
      lk.forceEmitTransform = false;
      lk.lastBroadcastPose = lk.lastWorldPose;

      remote::TransformUpdate tu;
      tu.node_id = lk.nodeId;
      tu.parent_id = 0;
      tu.reparent = false;
      tu.local_pose = ToWirePose(lk.lastWorldPose);
      tu.linear_velocity = {0.0f, 0.0f, 0.0f};
      tu.angular_velocity = {0.0f, 0.0f, 0.0f};
      batch.transforms.push_back(std::move(tu));
      continue;
    }

    if (!lk.linkPhysId || !lk.linkFrameId)
    {
      if (!lk.forceEmitTransform)
        continue;
      lk.forceEmitTransform = false;
      lk.lastBroadcastPose = lk.lastWorldPose;
      remote::TransformUpdate tu;
      tu.node_id = lk.nodeId;
      tu.parent_id = 0;
      tu.reparent = false;
      tu.local_pose = ToWirePose(lk.lastWorldPose);
      tu.linear_velocity = {0.0f, 0.0f, 0.0f};
      tu.angular_velocity = {0.0f, 0.0f, 0.0f};
      batch.transforms.push_back(std::move(tu));
      continue;
    }

    auto fd = this->physics->FrameDataRelativeToWorld(*lk.linkFrameId);
    const gz::math::Pose3d pose = gz::math::eigen3::convert(fd.pose);
    lk.lastWorldPose = pose;
    const bool forced = lk.forceEmitTransform;
    lk.forceEmitTransform = false;

    const double dp = (pose.Pos() - lk.lastBroadcastPose.Pos()).SquaredLength();
    const double dq = std::abs(
        pose.Rot().W() * lk.lastBroadcastPose.Rot().W() +
        pose.Rot().X() * lk.lastBroadcastPose.Rot().X() +
        pose.Rot().Y() * lk.lastBroadcastPose.Rot().Y() +
        pose.Rot().Z() * lk.lastBroadcastPose.Rot().Z());
    // 0.1 mm / ~0.08 deg deadband suppresses sleeping contact micro-jitter deltas
    if (!_forceAll && !forced && dp < 1e-8 && dq > 0.999999)
      continue;

    lk.lastBroadcastPose = pose;

    remote::TransformUpdate tu;
    tu.node_id = lk.nodeId;
    tu.parent_id = 0;
    tu.reparent = false;
    tu.local_pose = ToWirePose(pose);
    tu.linear_velocity = {
      static_cast<float>(fd.linearVelocity.x()),
      static_cast<float>(fd.linearVelocity.y()),
      static_cast<float>(fd.linearVelocity.z())
    };
    tu.angular_velocity = {
      static_cast<float>(fd.angularVelocity.x()),
      static_cast<float>(fd.angularVelocity.y()),
      static_cast<float>(fd.angularVelocity.z())
    };
    batch.transforms.push_back(std::move(tu));
  }

  if (!batch.transforms.empty() && this->sabConnected && this->deltaPub)
  {
    batch.seq = ++this->deltaSeq;
    const auto payload = remote::Encode(batch);
    if (this->deltaPub->Publish(payload))
      ++this->stats.deltaBatchesSent;
  }
}

//////////////////////////////////////////////////
void WasmSimEngine::TriggerDueSensors()
{
  if (this->stats.realTime < this->sensorBackoffUntilRealTime)
    return;

  remote::SensorBatchTrigger trig;
  trig.client_id = this->clientId;
  trig.world_epoch = this->worldEpoch;
  trig.sim_time = this->stats.simTime;

  std::vector<size_t> triggeredIndices;
  const size_t nSensors = this->sensors.size();
  // Round-robin cap on high-sensor-count robots (e.g. Spot's 15 vision sensors)
  // so turning Sensors ON stays responsive without stalling the browser GPU or timing out.
  const size_t maxBatch = (nSensors > 4u) ? 2u : nSensors;
  const double rateCapHz = (nSensors > 4u) ? 10.0 : 120.0;
  for (size_t step = 0; step < nSensors && triggeredIndices.size() < maxBatch; ++step)
  {
    const size_t i = (this->sensorRoundRobinCursor + step) % nSensors;
    const auto &s = this->sensors[i];
    const double effRate = std::min(std::max(0.5, s.updateRateHz), rateCapHz);
    const double period = 1.0 / effRate;
    if (this->stats.simTime - s.lastTriggerSimTime < period - 1e-6)
      continue;

    const auto &lk = this->links[s.linkIndex];
    const gz::math::Pose3d sensorWorldPose = lk.lastWorldPose * s.localPose;

    remote::SensorTriggerItem item;
    item.sensor_id = s.sensorId;
    item.world_pose = ToWirePose(sensorWorldPose);
    item.output_mask = s.outputMask;
    item.width = s.width;
    item.height = s.height;
    trig.items.push_back(std::move(item));
    triggeredIndices.push_back(i);
  }
  if (!triggeredIndices.empty() && nSensors > 0u)
  {
    this->sensorRoundRobinCursor = (triggeredIndices.back() + 1u) % nSensors;
  }

  if (trig.items.empty())
    return;

  trig.batch_seq = ++this->sensorBatchSeq;
  for (size_t idx : triggeredIndices)
    this->sensors[idx].lastTriggerSimTime = this->stats.simTime;

  const auto reqBytes = remote::Encode(trig);
  ++this->stats.sensorBatchesSent;

  remote::SensorBatchResult batchResult;
  bool gotReply = false;
  this->remoteTransport.QueryDirect(
      remote::topics::SensorBatchQuery("default"),
      reqBytes.data(),
      reqBytes.size(),
      [&](const uint8_t *_data, size_t _len, bool) -> bool
      {
        if (remote::Decode(_data, _len, batchResult))
        {
          gotReply = true;
          return true;
        }
        return false;
      },
      this->sensorTimeoutMs);

  if (!gotReply)
  {
    // Back off briefly if renderer hasn't warmed up yet so physics stays smooth
    this->sensorBackoffUntilRealTime = this->stats.realTime + 0.2;
    return;
  }

  for (const auto &resItem : batchResult.results)
  {
    for (const auto &s : this->sensors)
    {
      if (s.sensorId == resItem.sensor_id)
      {
        this->DispatchSensorResult(s, resItem);
        break;
      }
    }
  }
}

//////////////////////////////////////////////////
void WasmSimEngine::DispatchSensorResult(
    const SensorRecord &_sensor,
    const remote::SensorResultItem &_item)
{
  const uint32_t w = _item.width > 0 ? _item.width : _sensor.width;
  const uint32_t h = _item.height > 0 ? _item.height : _sensor.height;
  const size_t count = static_cast<size_t>(w) * static_cast<size_t>(h);
  if (count == 0)
    return;

  // 1. RGB / RGBA camera plane (Camera or RgbdCamera)
  if (!_sensor.rgbTopic.empty())
  {
    const uint8_t *rgbPtr = nullptr;
    size_t rgbBytes = 0;
    uint32_t stride = 0;
    uint32_t fmt = _item.pixel_format;

    std::shared_ptr<remote::SensorBufferPoolReader> rgbReader;
    remote::SensorBufferView rgbView;
    bool rgbPinned = false;
    if (_item.rgb_buf.IsExternal())
    {
      rgbReader = this->sensorPoolCache.GetOrOpen(_item.rgb_buf);
      if (rgbReader && rgbReader->AcquireSlot(_item.rgb_buf, rgbView) &&
          rgbView.data != nullptr)
      {
        rgbPinned = true;
        rgbPtr = rgbView.data;
        rgbBytes = static_cast<size_t>(rgbView.byte_length);
        stride = rgbView.stride_bytes;
        if (rgbView.pixel_format != 0)
          fmt = rgbView.pixel_format;
      }
    }
    if (!rgbPinned && !_item.rgb_data.empty())
    {
      rgbPtr = _item.rgb_data.data();
      rgbBytes = _item.rgb_data.size();
    }

    if (rgbPtr && rgbBytes > 0)
    {
      const uint32_t bpp = (fmt == kPfR8G8B8A8 || rgbBytes >= count * 4u) ? 4u : 3u;
      const uint32_t tightRow = w * bpp;
      const std::string fmtStr = (bpp == 4u) ? "R8G8B8A8" : "R8G8B8";
      if (stride > tightRow && static_cast<size_t>(stride) * h <= rgbBytes)
      {
        std::vector<uint8_t> tight(static_cast<size_t>(tightRow) * h);
        for (uint32_t y = 0; y < h; ++y)
        {
          std::memcpy(
              tight.data() + static_cast<size_t>(y) * tightRow,
              rgbPtr + static_cast<size_t>(y) * stride,
              tightRow);
        }
        this->transportNode.PublishRgbFrame(
            _sensor.rgbTopic, w, h, fmtStr, tight.data(),
            static_cast<uint32_t>(tight.size()), true);
      }
      else
      {
        this->transportNode.PublishRgbFrame(
            _sensor.rgbTopic, w, h, fmtStr, rgbPtr,
            static_cast<uint32_t>(std::min<size_t>(rgbBytes, static_cast<size_t>(tightRow) * h)),
            true);
      }
      ++this->stats.sensorFramesReceived;
    }
    if (rgbPinned && rgbReader)
      rgbReader->ReleaseSlot(_item.rgb_buf.slot_index);
  }

  // 2. Depth plane (DepthCamera or RgbdCamera)
  if (!_sensor.depthTopic.empty())
  {
    const float *depthPtr = nullptr;
    size_t depthFloats = 0;
    uint32_t stride = 0;

    std::shared_ptr<remote::SensorBufferPoolReader> depthReader;
    remote::SensorBufferView depthView;
    bool depthPinned = false;
    if (_item.depth_buf.IsExternal())
    {
      depthReader = this->sensorPoolCache.GetOrOpen(_item.depth_buf);
      if (depthReader && depthReader->AcquireSlot(_item.depth_buf, depthView) &&
          depthView.data != nullptr)
      {
        depthPinned = true;
        depthPtr = reinterpret_cast<const float *>(depthView.data);
        depthFloats = static_cast<size_t>(depthView.byte_length / sizeof(float));
        stride = depthView.stride_bytes;
      }
    }
    if (!depthPinned && !_item.depth_data.empty())
    {
      depthPtr = _item.depth_data.data();
      depthFloats = _item.depth_data.size();
    }

    if (depthPtr && depthFloats > 0)
    {
      const uint32_t tightRow = w * static_cast<uint32_t>(sizeof(float));
      if (stride > tightRow &&
          static_cast<size_t>(stride) * h <= depthFloats * sizeof(float))
      {
        std::vector<float> tight(count);
        const auto *rawBytes = reinterpret_cast<const uint8_t *>(depthPtr);
        for (uint32_t y = 0; y < h; ++y)
        {
          std::memcpy(
              tight.data() + static_cast<size_t>(y) * w,
              rawBytes + static_cast<size_t>(y) * stride,
              tightRow);
        }
        this->transportNode.PublishDepthFrame(
            _sensor.depthTopic, w, h,
            static_cast<float>(_sensor.depthNear),
            static_cast<float>(_sensor.depthFar),
            tight.data(), static_cast<uint32_t>(tight.size()), true);
      }
      else
      {
        this->transportNode.PublishDepthFrame(
            _sensor.depthTopic, w, h,
            static_cast<float>(_sensor.depthNear),
            static_cast<float>(_sensor.depthFar),
            depthPtr, static_cast<uint32_t>(std::min(depthFloats, count)), true);
      }
      ++this->stats.sensorFramesReceived;
    }
    if (depthPinned && depthReader)
      depthReader->ReleaseSlot(_item.depth_buf.slot_index);
  }

  // 3. 3D Lidar / GpuRays
  if (_sensor.kind == remote::SensorKind::GpuRays)
  {
    const float *rawFloats = nullptr;
    size_t floatCount = 0;
    uint32_t fmt = _item.pixel_format;

    std::shared_ptr<remote::SensorBufferPoolReader> lidarReader;
    remote::SensorBufferView lidarView;
    bool lidarPinned = false;
    if (_item.depth_buf.IsExternal())
    {
      lidarReader = this->sensorPoolCache.GetOrOpen(_item.depth_buf);
      if (lidarReader && lidarReader->AcquireSlot(_item.depth_buf, lidarView) &&
          lidarView.data != nullptr)
      {
        lidarPinned = true;
        rawFloats = reinterpret_cast<const float *>(lidarView.data);
        floatCount = static_cast<size_t>(lidarView.byte_length / sizeof(float));
        if (lidarView.pixel_format != 0)
          fmt = lidarView.pixel_format;
      }
    }
    if (!lidarPinned && !_item.depth_data.empty())
    {
      rawFloats = _item.depth_data.data();
      floatCount = _item.depth_data.size();
    }

    if (rawFloats && floatCount > 0)
    {
      const bool interleavedRgb =
          (fmt == kPfFloat32Rgb && floatCount >= count * 3u);
      std::vector<float> ranges(count, std::numeric_limits<float>::infinity());
      std::vector<float> points;
      points.reserve(count * 3u);

      const double hSpan = _sensor.hAngleMax - _sensor.hAngleMin;
      const double vSpan = _sensor.vAngleMax - _sensor.vAngleMin;
      const double hStep = (w > 1) ? (hSpan / static_cast<double>(w - 1)) : 0.0;
      const double vStep = (h > 1) ? (vSpan / static_cast<double>(h - 1)) : 0.0;

      for (uint32_t row = 0; row < h; ++row)
      {
        const double el = _sensor.vAngleMin + static_cast<double>(row) * vStep;
        const double cosEl = std::cos(el);
        const double sinEl = std::sin(el);
        for (uint32_t col = 0; col < w; ++col)
        {
          const size_t idx = static_cast<size_t>(row) * w + col;
          float r = std::numeric_limits<float>::infinity();
          if (interleavedRgb)
            r = rawFloats[idx * 3u];
          else if (idx < floatCount)
            r = rawFloats[idx];
          ranges[idx] = r;

          if (std::isfinite(r) &&
              r >= static_cast<float>(_sensor.rangeMin) &&
              r <= static_cast<float>(_sensor.rangeMax))
          {
            const double az = _sensor.hAngleMin + static_cast<double>(col) * hStep;
            points.push_back(static_cast<float>(r * cosEl * std::cos(az)));
            points.push_back(static_cast<float>(r * cosEl * std::sin(az)));
            points.push_back(static_cast<float>(r * sinEl));
          }
        }
      }

      const std::string &topic = !_sensor.lidarPointsTopic.empty()
          ? _sensor.lidarPointsTopic : _sensor.lidarTopic;
      this->transportNode.PublishLidarFrame(
          topic, w, h,
          static_cast<float>(_sensor.hAngleMin),
          static_cast<float>(_sensor.hAngleMax),
          static_cast<float>(_sensor.vAngleMin),
          static_cast<float>(_sensor.vAngleMax),
          static_cast<float>(_sensor.rangeMin),
          static_cast<float>(_sensor.rangeMax),
          ranges.data(), static_cast<uint32_t>(ranges.size()),
          points.data(), static_cast<uint32_t>(points.size()),
          true);
      ++this->stats.sensorFramesReceived;
    }
    if (lidarPinned && lidarReader)
      lidarReader->ReleaseSlot(_item.depth_buf.slot_index);
  }
}

//////////////////////////////////////////////////
std::string WasmSimEngine::GetStatsJson() const
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(4)
      << "{\"sim_time\":" << this->stats.simTime
      << ",\"real_time\":" << this->stats.realTime
      << ",\"iterations\":" << this->stats.iterations
      << ",\"paused\":" << (this->stats.paused ? "true" : "false")
      << ",\"sensors_enabled\":" << (this->sensorsEnabled ? "true" : "false")
      << ",\"real_time_factor\":" << this->stats.realTimeFactor
      << ",\"step_size\":" << std::setprecision(6) << this->stats.stepSize
      << ",\"delta_batches_sent\":" << this->stats.deltaBatchesSent
      << ",\"sensor_batches_sent\":" << this->stats.sensorBatchesSent
      << ",\"sensor_frames_received\":" << this->stats.sensorFramesReceived
      << ",\"plugin_stats\":{\"cmd_pose_count\":" << this->pluginStats.cmdPoseCount
      << ",\"cmd_vel_count\":" << this->pluginStats.cmdVelCount
      << ",\"odom_count\":" << this->pluginStats.odomCount
      << ",\"reached_pose_count\":" << this->pluginStats.reachedPoseCount
      << "},\"nav_goal\":{\"active\":" << (this->navBeacon.active ? "true" : "false")
      << ",\"reached\":" << (this->navBeacon.reached ? "true" : "false")
      << std::setprecision(4)
      << ",\"x\":" << this->navBeacon.targetPose.Pos().X()
      << ",\"y\":" << this->navBeacon.targetPose.Pos().Y()
      << "}}";
  return oss.str();
}

//////////////////////////////////////////////////
std::string WasmSimEngine::GetPosesJson() const
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(5) << "{\"pose\":[";
  bool first = true;
  for (const auto &lk : this->links)
  {
    if (!first) oss << ",";
    first = false;
    const auto &p = lk.lastWorldPose;
    oss << "{\"id\":" << lk.modelEntityId
        << ",\"link_id\":" << lk.entityId
        << ",\"name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(lk.modelName)
        << "\",\"scoped_name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(lk.scopedName)
        << "\",\"position\":{\"x\":" << p.Pos().X()
        << ",\"y\":" << p.Pos().Y()
        << ",\"z\":" << p.Pos().Z()
        << "},\"orientation\":{\"x\":" << p.Rot().X()
        << ",\"y\":" << p.Rot().Y()
        << ",\"z\":" << p.Rot().Z()
        << ",\"w\":" << p.Rot().W()
        << "}}";
  }
  oss << "]}";
  return oss.str();
}

//////////////////////////////////////////////////
void WasmSimEngine::PublishStats()
{
  this->transportNode.PublishJson(
      "/world/" + this->worldName + "/stats",
      "gz.msgs.WorldStatistics",
      this->GetStatsJson(),
      true);
}

//////////////////////////////////////////////////
void WasmSimEngine::PublishDynamicPoses()
{
  const std::string topic = "/world/" + this->worldName + "/dynamic_pose/info";
  if (!this->transportNode.HasPortSubscriber(topic))
    return;
  this->transportNode.PublishJson(topic, "gz.msgs.Pose_V", this->GetPosesJson(), false);
}

//////////////////////////////////////////////////
void WasmSimEngine::HandlePortMessageJson(const std::string &_json)
{
  std::string type;
  if (!JsonGetString(_json, "type", type))
    return;

  if (type == "sub")
  {
    std::string topic;
    if (JsonGetString(_json, "topic", topic))
      this->transportNode.OnPortSubscribe(topic);
  }
  else if (type == "unsub")
  {
    std::string topic;
    if (JsonGetString(_json, "topic", topic))
      this->transportNode.OnPortUnsubscribe(topic);
  }
  else if (type == "pub")
  {
    std::string topic, dataRaw;
    if (JsonGetString(_json, "topic", topic) && JsonExtractRaw(_json, "data", dataRaw))
      this->transportNode.OnPortPublish(topic, dataRaw);
  }
  else if (type == "set_sensors_enabled")
  {
    bool enabled = true;
    if (JsonGetBool(_json, "enabled", enabled))
      this->SetSensorsEnabled(enabled);
  }
  else if (type == "req")
  {
    std::string reqId, service, dataRaw;
    JsonGetString(_json, "req_id", reqId);
    JsonGetString(_json, "service", service);
    JsonExtractRaw(_json, "data", dataRaw);
    if (!service.empty())
      this->transportNode.OnPortServiceRequest(reqId, service, dataRaw);
  }
}

}  // namespace wasm
}  // namespace sim
}  // namespace gz
