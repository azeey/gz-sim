#include "wasm_sim_engine.hh"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>

#include <gz/math/Color.hh>
#include <gz/math/eigen3/Conversions.hh>
#include <sdf/Box.hh>
#include <sdf/Camera.hh>
#include <sdf/Capsule.hh>
#include <sdf/Cone.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Element.hh>
#include <sdf/Ellipsoid.hh>
#include <sdf/Geometry.hh>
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

}  // namespace

//////////////////////////////////////////////////
WasmSimEngine::WasmSimEngine() = default;

//////////////////////////////////////////////////
WasmSimEngine::~WasmSimEngine()
{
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
  this->activeWrenches.clear();
  this->models.clear();
  this->links.clear();
  this->sensors.clear();
  this->diffDrives.clear();
  this->entityIdToLinkIdx.clear();
  this->nameToLinkIdx.clear();
  this->transportNode.Reset();

  sdf::Root root;
  sdf::Errors errors = root.LoadSdfString(_sdfXml);
  if (!errors.empty())
  {
    std::ostringstream oss;
    oss << "SDFormat parse errors:";
    for (const auto &e : errors)
      oss << " " << e.Message();
    std::cerr << "[gz-wasm] " << oss.str() << std::endl;
    if (root.WorldCount() == 0)
    {
      this->transportNode.PostError(oss.str());
      return false;
    }
  }

  if (root.WorldCount() == 0)
  {
    this->transportNode.PostError("SDF contains no <world> element.");
    return false;
  }

  const sdf::World *sdfWorld = root.WorldByIndex(0);
  this->worldName = sdfWorld->Name().empty() ? "default" : sdfWorld->Name();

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

  // Lights from SDF world
  for (size_t li = 0; li < sdfWorld->LightCount(); ++li)
  {
    const sdf::Light *light = sdfWorld->LightByIndex(li);
    if (!light)
      continue;
    remote::LightUpsert lu;
    lu.light_id = nextLightId++;
    lu.parent_id = 0;
    lu.name = light->Name();
    const auto lightPose = ResolvePose(light->SemanticPose());
    lu.local_pose = ToWirePose(lightPose);
    switch (light->Type())
    {
      case sdf::LightType::DIRECTIONAL: lu.kind = remote::LightKind::Directional; break;
      case sdf::LightType::SPOT: lu.kind = remote::LightKind::Spot; break;
      default: lu.kind = remote::LightKind::Point; break;
    }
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

  // Build scene_info JSON for gzweb Entity Tree alongside GZR2 entities
  std::ostringstream sceneJson;
  sceneJson << "{\"name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(this->worldName)
            << "\",\"model\":[";
  bool firstModelJson = true;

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

    if (!firstModelJson)
      sceneJson << ",";
    firstModelJson = false;
    sceneJson << "{\"id\":" << modelEntityId
              << ",\"name\":\"" << gz::transport::wasm::MessagePortNode::EscapeJson(sdfModel->Name())
              << "\",\"is_static\":" << (sdfModel->Static() ? "true" : "false")
              << ",\"link\":[";
    bool firstLinkJson = true;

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
      this->links.push_back(std::move(lrec));
      const auto &lrecRef = this->links.back();
      mrec.linkIndices.push_back(linkIdx);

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
        su.local_pose = ToWirePose(srec.localPose);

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
            srec.baseTopic = NormalizeTopic(sdfSens->Topic(), "/camera");
            srec.rgbTopic = srec.baseTopic;
          }
          else if (stype == sdf::SensorType::DEPTH_CAMERA)
          {
            srec.kind = remote::SensorKind::DepthCamera;
            srec.pixelFormat = kPfFloat32R;
            srec.outputMask = remote::kSensorOutDepth;
            srec.baseTopic = NormalizeTopic(sdfSens->Topic(), "/depth_camera");
            srec.depthTopic = srec.baseTopic;
          }
          else
          {
            srec.kind = remote::SensorKind::RgbdCamera;
            srec.pixelFormat = kPfR8G8B8A8;
            srec.outputMask = remote::kSensorOutRgba | remote::kSensorOutDepth;
            srec.baseTopic = NormalizeTopic(sdfSens->Topic(), "/rgbd_camera");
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
          srec.baseTopic = NormalizeTopic(sdfSens->Topic(), "/lidar");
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

        batch.sensors.push_back(std::move(su));
        this->sensors.push_back(std::move(srec));
      }
    }

    sceneJson << "]}";

    // Parse DiffDrive plugin if declared on this model
    for (const auto &plug : sdfModel->Plugins())
    {
      const std::string &fname = plug.Filename();
      const std::string &pname = plug.Name();
      if (fname.find("diff-drive") != std::string::npos ||
          pname.find("DiffDrive") != std::string::npos)
      {
        DiffDriveConfig dd;
        dd.modelName = sdfModel->Name();
        auto elem = plug.Element();
        if (elem)
        {
          if (elem->HasElement("left_joint"))
            dd.leftJointName = elem->Get<std::string>("left_joint");
          if (elem->HasElement("right_joint"))
            dd.rightJointName = elem->Get<std::string>("right_joint");
          if (elem->HasElement("wheel_separation"))
            dd.wheelSeparation = elem->Get<double>("wheel_separation");
          if (elem->HasElement("wheel_radius"))
            dd.wheelRadius = elem->Get<double>("wheel_radius");
          if (elem->HasElement("topic"))
            dd.topic = NormalizeTopic(elem->Get<std::string>("topic"), "/cmd_vel");
        }
        if (modelPhysId && !dd.leftJointName.empty() && !dd.rightJointName.empty())
        {
          auto lj = this->physics->GetJoint(modelPhysId, dd.leftJointName);
          auto rj = this->physics->GetJoint(modelPhysId, dd.rightJointName);
          if (lj && rj)
          {
            dd.leftJointId.emplace(lj);
            dd.rightJointId.emplace(rj);
            dd.enabled = true;
            this->diffDrives.push_back(std::move(dd));
          }
        }
      }
    }

    this->models.push_back(std::move(mrec));
  }
  sceneJson << "]}";

  this->initialBatch = std::move(batch);

  // Register topics/services on MessagePort gz-transport shim
  this->RegisterTopicsAndServices();

  // Publish initial GZR2 SceneDeltaBatch over sab_control + announce ready on MessagePort
  this->EmitInitialSceneDelta(sceneJson.str());
  this->PublishStats();
  this->PublishDynamicPoses();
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

  for (const auto &dd : this->diffDrives)
  {
    this->transportNode.Advertise(dd.topic, "gz.msgs.Twist");
    this->transportNode.SubscribeLocal(dd.topic, [this](const std::string &_json)
    {
      gz::math::Vector3d lin(0, 0, 0), ang(0, 0, 0);
      JsonGetVec3(_json, "linear", lin);
      JsonGetVec3(_json, "angular", ang);
      this->SetCmdVel(lin.X(), ang.Z());
    });
  }
  // Always listen on /cmd_vel as convenience alias
  this->transportNode.SubscribeLocal("/cmd_vel", [this](const std::string &_json)
  {
    gz::math::Vector3d lin(0, 0, 0), ang(0, 0, 0);
    JsonGetVec3(_json, "linear", lin);
    JsonGetVec3(_json, "angular", ang);
    this->SetCmdVel(lin.X(), ang.Z());
  });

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

  // UserCommands: /world/<w>/set_pose service
  auto setPoseHandler = [this](const std::string &_json) -> std::string
  {
    uint64_t id = 0;
    std::string name;
    JsonGetUInt64(_json, "id", id);
    JsonGetString(_json, "name", name);
    gz::math::Vector3d pos(0, 0, 0);
    gz::math::Quaterniond quat(1, 0, 0, 0);
    JsonGetVec3(_json, "position", pos);
    JsonGetQuat(_json, "orientation", quat);
    const bool ok = this->SetEntityPose(id, name, gz::math::Pose3d(pos, quat));
    return ok ? "{\"data\":true}" : "{\"data\":false}";
  };
  this->transportNode.AdvertiseService(worldPrefix + "/set_pose", setPoseHandler);
  this->transportNode.AdvertiseService("/world/default/set_pose", setPoseHandler);
}

//////////////////////////////////////////////////
void WasmSimEngine::EmitInitialSceneDelta(const std::string &_sceneJson)
{
  if (this->sabConnected && this->deltaPub)
  {
    const auto payload = remote::Encode(this->initialBatch);
    if (this->deltaPub->Publish(payload))
      ++this->stats.deltaBatchesSent;
  }
  this->transportNode.PostReady(this->worldName);
  this->transportNode.PostSceneInfo(this->worldName, _sceneJson);
}

//////////////////////////////////////////////////
void WasmSimEngine::SetPaused(bool _paused)
{
  this->paused = _paused;
  this->stats.paused = _paused;
  this->PublishStats();
}

//////////////////////////////////////////////////
void WasmSimEngine::SetCmdVel(double _linearX, double _angularZ)
{
  for (auto &dd : this->diffDrives)
  {
    dd.targetLinearX = std::clamp(_linearX, -5.0, 5.0);
    dd.targetAngularZ = std::clamp(_angularZ, -6.0, 6.0);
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
  if (!this->physics || !lrec.modelPhysId)
    return false;

  auto fg = this->physics->FindFreeGroup(*lrec.modelPhysId);
  if (fg)
  {
    this->physics->SetFreeGroupPose(fg, gz::math::eigen3::convert(_pose));
    this->physics->SetFreeGroupLinearVel(fg, Eigen::Vector3d::Zero());
    this->physics->SetFreeGroupAngularVel(fg, Eigen::Vector3d::Zero());
  }

  // Refresh poses & broadcast immediately
  for (auto &lk : this->links)
  {
    if (lk.linkPhysId && lk.linkFrameId)
    {
      auto fd = this->physics->FrameDataRelativeToWorld(*lk.linkFrameId);
      lk.lastWorldPose = gz::math::eigen3::convert(fd.pose);
    }
  }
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
  for (auto &dd : this->diffDrives)
  {
    dd.targetLinearX = 0.0;
    dd.targetAngularZ = 0.0;
  }

  for (const auto &m : this->models)
  {
    if (m.isStatic || !m.modelPhysId)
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
      }
    }
  }

  this->stats.simTime = 0.0;
  this->stats.realTime = 0.0;
  this->stats.iterations = 0;
  this->rtfWindowSim = 0.0;
  this->rtfWindowReal = 0.0;
  for (auto &s : this->sensors)
    s.lastTriggerSimTime = -1e9;

  for (auto &lk : this->links)
  {
    if (lk.linkPhysId && lk.linkFrameId)
    {
      auto fd = this->physics->FrameDataRelativeToWorld(*lk.linkFrameId);
      lk.lastWorldPose = gz::math::eigen3::convert(fd.pose);
    }
  }
  this->EmitTransformDelta(true);
  this->PublishStats();
  this->PublishDynamicPoses();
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
      // Apply active EntityWrench forces/torques before mj_step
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

      // Apply DiffDrive wheel velocity commands
      for (const auto &dd : this->diffDrives)
      {
        if (!dd.enabled || !dd.leftJointId || !dd.rightJointId || dd.wheelRadius <= 1e-5)
          continue;
        const double vLeft =
            (dd.targetLinearX - 0.5 * dd.targetAngularZ * dd.wheelSeparation) / dd.wheelRadius;
        const double vRight =
            (dd.targetLinearX + 0.5 * dd.targetAngularZ * dd.wheelSeparation) / dd.wheelRadius;
        this->physics->SetJointVelocityCommand(*dd.leftJointId, 0, vLeft);
        this->physics->SetJointVelocityCommand(*dd.rightJointId, 0, vRight);
      }

      this->physics->WorldForwardStep(*this->worldPhysId, output, state, input);
      this->stats.simTime += this->stepSize;
      this->rtfWindowSim += this->stepSize;
      ++this->stats.iterations;
    }

    // Emit updated dynamic link transforms into sab_control
    this->EmitTransformDelta(false);
  }

  // Trigger due GPU sensors over sab_control -> Bevy WebGPU -> sab_sensor_pool
  if (!this->sensors.empty() && this->sabConnected)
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

  // Publish stats & dynamic poses (~15 Hz)
  if (this->lastStatsRealTime < 0.0 ||
      this->stats.realTime - this->lastStatsRealTime >= 0.066 ||
      _forceStep)
  {
    this->lastStatsRealTime = this->stats.realTime;
    this->PublishStats();
  }

  if (this->lastPosePubRealTime < 0.0 ||
      this->stats.realTime - this->lastPosePubRealTime >= 0.1 ||
      _forceStep)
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
    if (lk.isStatic || !lk.linkPhysId || !lk.linkFrameId)
      continue;

    auto fd = this->physics->FrameDataRelativeToWorld(*lk.linkFrameId);
    const gz::math::Pose3d pose = gz::math::eigen3::convert(fd.pose);

    const double dp = (pose.Pos() - lk.lastWorldPose.Pos()).SquaredLength();
    const double dq = std::abs(
        pose.Rot().W() * lk.lastWorldPose.Rot().W() +
        pose.Rot().X() * lk.lastWorldPose.Rot().X() +
        pose.Rot().Y() * lk.lastWorldPose.Rot().Y() +
        pose.Rot().Z() * lk.lastWorldPose.Rot().Z());
    if (!_forceAll && dp < 1e-10 && dq > 0.9999995)
      continue;

    lk.lastWorldPose = pose;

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
  for (size_t i = 0; i < this->sensors.size(); ++i)
  {
    const auto &s = this->sensors[i];
    const double period = 1.0 / std::max(0.5, s.updateRateHz);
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
      << ",\"real_time_factor\":" << this->stats.realTimeFactor
      << ",\"step_size\":" << std::setprecision(6) << this->stats.stepSize
      << ",\"delta_batches_sent\":" << this->stats.deltaBatchesSent
      << ",\"sensor_batches_sent\":" << this->stats.sensorBatchesSent
      << ",\"sensor_frames_received\":" << this->stats.sensorFramesReceived
      << "}";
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
