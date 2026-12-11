#define GZ_REAL_BRIDGE_EXPORTS 1

#include "gz_real_bridge_abi.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <tinyxml2.h>

#include <gz/common/Console.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>

#include "bevy_bridge_system.hh"

namespace
{

thread_local std::string g_tls_last_error;

struct RealBridgeImpl
{
  std::unique_ptr<gz::sim::Server> server;
  std::shared_ptr<gz_real_bridge::BevyBridgeSystem> bridgeSystem;
  std::string lastError;
};

}  // namespace

struct RealBridgeHandle
{
  RealBridgeImpl impl;
};

namespace
{

GzStatus MakeOk() noexcept
{
  return GzStatus{0, nullptr};
}

GzStatus MakeError(
    RealBridgeHandle *_handle, int32_t _code, std::string _message) noexcept
{
  const int32_t errCode = (_code == 0) ? -1 : _code;
  if (_handle != nullptr)
  {
    try
    {
      _handle->impl.lastError = std::move(_message);
      return GzStatus{errCode, _handle->impl.lastError.c_str()};
    }
    catch (...)
    {
      return GzStatus{errCode, "RealBridge error (failed to store message)"};
    }
  }
  try
  {
    g_tls_last_error = std::move(_message);
    return GzStatus{errCode, g_tls_last_error.c_str()};
  }
  catch (...)
  {
    return GzStatus{errCode, "RealBridge error (null handle)"};
  }
}

void AppendResourcePathIfExists(const std::filesystem::path &_dir)
{
  std::error_code ec;
  if (_dir.empty() || !std::filesystem::exists(_dir, ec))
    return;

  const std::string dirStr = _dir.string();
  const char *cur = std::getenv("GZ_SIM_RESOURCE_PATH");
  std::string current = (cur != nullptr) ? std::string(cur) : std::string();

  // Check if dirStr is already an entry in the colon-separated list.
  std::size_t pos = 0;
  while (pos <= current.size())
  {
    std::size_t next = current.find(':', pos);
    if (next == std::string::npos)
      next = current.size();
    if (current.substr(pos, next - pos) == dirStr)
      return;
    if (next == current.size())
      break;
    pos = next + 1;
  }

  std::string updated = current.empty() ? dirStr : (current + ":" + dirStr);
  ::setenv("GZ_SIM_RESOURCE_PATH", updated.c_str(), 1);
}

std::string ToLowerAscii(std::string _s)
{
  std::transform(_s.begin(), _s.end(), _s.begin(), [](unsigned char _c)
  {
    return static_cast<char>(std::tolower(_c));
  });
  return _s;
}

std::string TrimAscii(const std::string &_s)
{
  std::size_t start = 0;
  while (start < _s.size() &&
         std::isspace(static_cast<unsigned char>(_s[start])))
  {
    ++start;
  }
  std::size_t end = _s.size();
  while (end > start &&
         std::isspace(static_cast<unsigned char>(_s[end - 1])))
  {
    --end;
  }
  return _s.substr(start, end - start);
}

std::vector<std::string> ParseStripSubstrs(const std::string &_csv)
{
  std::vector<std::string> out;
  std::size_t pos = 0;
  while (pos < _csv.size())
  {
    std::size_t next = _csv.find(',', pos);
    if (next == std::string::npos)
      next = _csv.size();
    std::string tok = ToLowerAscii(TrimAscii(_csv.substr(pos, next - pos)));
    if (!tok.empty())
      out.push_back(std::move(tok));
    if (next == _csv.size())
      break;
    pos = next + 1;
  }
  return out;
}

void PreprocessXmlElementRecursive(
    tinyxml2::XMLDocument &_doc,
    tinyxml2::XMLElement *_parent,
    const std::string &_renderEngine,
    bool _stripPhysics,
    const std::vector<std::string> &_stripSubstrs)
{
  std::vector<tinyxml2::XMLElement *> toDelete;
  for (tinyxml2::XMLElement *child = _parent->FirstChildElement();
       child != nullptr;
       child = child->NextSiblingElement())
  {
    if (std::string(child->Name()) == "plugin")
    {
      const char *fnameAttr = child->Attribute("filename");
      const char *nameAttr = child->Attribute("name");
      const std::string fname = fnameAttr ? fnameAttr : "";
      const std::string pname = nameAttr ? nameAttr : "";
      const std::string fnameLower = ToLowerAscii(fname);
      const std::string pnameLower = ToLowerAscii(pname);

      bool shouldStrip = false;
      if (_stripPhysics &&
          (fnameLower.find("physics-system") != std::string::npos ||
           pnameLower.find("systems::physics") != std::string::npos))
      {
        shouldStrip = true;
      }
      if (!shouldStrip)
      {
        for (const auto &sub : _stripSubstrs)
        {
          if (fnameLower.find(sub) != std::string::npos ||
              pnameLower.find(sub) != std::string::npos)
          {
            shouldStrip = true;
            break;
          }
        }
      }

      if (shouldStrip)
      {
        toDelete.push_back(child);
        continue;
      }

      if (!_renderEngine.empty() &&
          (fnameLower.find("sensors-system") != std::string::npos ||
           pnameLower.find("systems::sensors") != std::string::npos))
      {
        tinyxml2::XMLElement *reElem =
            child->FirstChildElement("render_engine");
        if (reElem == nullptr)
        {
          reElem = _doc.NewElement("render_engine");
          child->InsertEndChild(reElem);
        }
        reElem->SetText(_renderEngine.c_str());
      }
    }
    else
    {
      PreprocessXmlElementRecursive(
          _doc, child, _renderEngine, _stripPhysics, _stripSubstrs);
    }
  }

  for (auto *elem : toDelete)
  {
    _parent->DeleteChild(elem);
  }
}

bool PreprocessSdfInMemory(
    const std::string &_sdfPath,
    const std::string &_renderEngine,
    bool _stripPhysics,
    const std::string &_stripPluginSubstr,
    std::string &_outXml,
    std::string &_errOut)
{
  tinyxml2::XMLDocument doc;
  const tinyxml2::XMLError loadErr = doc.LoadFile(_sdfPath.c_str());
  if (loadErr != tinyxml2::XML_SUCCESS)
  {
    _errOut = "Failed to parse SDF XML [" + _sdfPath + "]: " +
        std::string(doc.ErrorStr() ? doc.ErrorStr() : "unknown error");
    return false;
  }

  tinyxml2::XMLElement *sdfElem = doc.FirstChildElement("sdf");
  if (sdfElem == nullptr)
  {
    _errOut = "Missing <sdf> root element in [" + _sdfPath + "]";
    return false;
  }

  const auto stripSubstrs = ParseStripSubstrs(_stripPluginSubstr);

  for (tinyxml2::XMLElement *world = sdfElem->FirstChildElement("world");
       world != nullptr;
       world = world->NextSiblingElement("world"))
  {
    PreprocessXmlElementRecursive(
        doc, world, _renderEngine, _stripPhysics, stripSubstrs);

    if (_stripPhysics)
    {
      // Prevent SimulationRunner from auto-loading gz-sim-physics-system from
      // ~/.gz/sim/11/server.config when physics is intentionally stripped.
      tinyxml2::XMLElement *policies =
          world->FirstChildElement("gz:policies");
      if (policies == nullptr)
      {
        policies = doc.NewElement("gz:policies");
        world->InsertFirstChild(policies);
      }
      tinyxml2::XMLElement *inc =
          policies->FirstChildElement("include_server_config_plugins");
      if (inc == nullptr)
      {
        inc = doc.NewElement("include_server_config_plugins");
        policies->InsertEndChild(inc);
      }
      inc->SetText("false");
    }
  }

  tinyxml2::XMLPrinter printer;
  doc.Print(&printer);
  _outXml.assign(printer.CStr());
  return true;
}

}  // namespace

extern "C"
{

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_create(
    const char *_sdfPath,
    const char *_renderEngine,
    uint8_t _stripPhysics,
    RealBridgeHandle **_outHandle)
{
  RealBridgeOptions opts{};
  opts.struct_size = static_cast<uint32_t>(sizeof(RealBridgeOptions));
  opts.strip_physics = _stripPhysics;
  opts.apply_commands_with_physics = 0;
  opts.start_paused = 0;
  opts._pad = 0;
  opts.sdf_path = _sdfPath;
  opts.render_engine = _renderEngine;
  opts.strip_plugin_substr = nullptr;
  return gz_real_bridge_create_ex(&opts, _outHandle);
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_create_ex(
    const RealBridgeOptions *_opts,
    RealBridgeHandle **_outHandle)
{
  try
  {
    if (_outHandle == nullptr)
    {
      return MakeError(
          nullptr, 1, "gz_real_bridge_create_ex: null out_handle");
    }
    *_outHandle = nullptr;

    if (_opts == nullptr)
    {
      return MakeError(nullptr, 2, "gz_real_bridge_create_ex: null opts");
    }
    if (_opts->struct_size != sizeof(RealBridgeOptions))
    {
      return MakeError(
          nullptr, 2,
          "gz_real_bridge_create_ex: invalid struct_size (expected " +
              std::to_string(sizeof(RealBridgeOptions)) + ", got " +
              std::to_string(_opts->struct_size) + ")");
    }
    if (_opts->sdf_path == nullptr || _opts->sdf_path[0] == '\0')
    {
      return MakeError(nullptr, 2, "gz_real_bridge_create_ex: empty sdf_path");
    }

    const std::string sdfPath(_opts->sdf_path);
    const std::string renderEngine =
        (_opts->render_engine != nullptr) ? std::string(_opts->render_engine)
                                          : std::string();
    const std::string stripPluginSubstr =
        (_opts->strip_plugin_substr != nullptr)
            ? std::string(_opts->strip_plugin_substr)
            : std::string();
    const bool stripPhysics = (_opts->strip_physics != 0);
    const bool applyCommandsWithPhysics =
        (_opts->apply_commands_with_physics != 0);
    const bool startPaused = (_opts->start_paused != 0);

    std::error_code ec;
    if (!std::filesystem::exists(sdfPath, ec))
    {
      return MakeError(
          nullptr, 3,
          "gz_real_bridge_create_ex: SDF file does not exist: " + sdfPath);
    }

    // Ensure sibling models/ directory (e.g. /Users/.../rotary/models for
    // panda_sanding_demo.sdf) is discoverable via model:// URIs even when
    // loading preprocessed XML via SetSdfString().
    const auto sdfDir = std::filesystem::absolute(sdfPath).parent_path();
    AppendResourcePathIfExists(sdfDir);
    AppendResourcePathIfExists(sdfDir / "models");

    gz::sim::ServerConfig config;
    if (!renderEngine.empty())
    {
      config.SetRenderEngineServer(renderEngine);
    }

    if (stripPhysics || !renderEngine.empty() || !stripPluginSubstr.empty())
    {
      std::string processedXml;
      std::string parseErr;
      if (!PreprocessSdfInMemory(
              sdfPath, renderEngine, stripPhysics, stripPluginSubstr,
              processedXml, parseErr))
      {
        return MakeError(nullptr, 4, parseErr);
      }
      config.SetSdfFile(sdfPath);
      config.SetSdfString(processedXml);
    }
    else
    {
      config.SetSdfFile(sdfPath);
    }

    auto handle = std::make_unique<RealBridgeHandle>();
    handle->impl.server = std::make_unique<gz::sim::Server>(config);
    handle->impl.bridgeSystem =
        std::make_shared<gz_real_bridge::BevyBridgeSystem>(
            stripPhysics, applyCommandsWithPhysics);

    auto added = handle->impl.server->AddSystem(handle->impl.bridgeSystem);
    if (!added.has_value() || !*added)
    {
      return MakeError(
          nullptr, 5,
          "gz_real_bridge_create_ex: Server::AddSystem(BevyBridgeSystem) failed");
    }

    // Run a single paused bootstrap step so SimulationRunner processes the
    // system queue, invokes BevyBridgeSystem::Configure(), initializes
    // opt-in components/joint feedback, and captures initial poses &
    // subscriptions at simTime = 0 without stepping physics.
    if (!handle->impl.server->RunOnce(/*_paused=*/true))
    {
      return MakeError(
          nullptr, 6,
          "gz_real_bridge_create_ex: bootstrap RunOnce(paused=true) failed");
    }

    // Set requested initial pause state so gz_real_bridge_run_once() honors
    // both start_paused and live WorldControl Play/Pause/Step from gz sim -g.
    handle->impl.server->SetPaused(startPaused, 0);

    *_outHandle = handle.release();
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(
        nullptr, 100,
        std::string("Exception in gz_real_bridge_create_ex: ") + e.what());
  }
  catch (...)
  {
    return MakeError(
        nullptr, 101,
        "Unknown non-standard C++ exception in gz_real_bridge_create_ex");
  }
}

GZ_REAL_BRIDGE_API void gz_real_bridge_destroy(RealBridgeHandle *_handle)
{
  try
  {
    delete _handle;
  }
  catch (const std::exception &e)
  {
    g_tls_last_error = e.what();
  }
  catch (...)
  {
    g_tls_last_error =
        "Unknown non-standard C++ exception in gz_real_bridge_destroy";
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_is_paused(
    RealBridgeHandle *_handle,
    uint8_t *_outPaused)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.server)
      return MakeError(_handle, 1, "gz_real_bridge_is_paused: null handle");
    if (_outPaused == nullptr)
      return MakeError(_handle, 2, "gz_real_bridge_is_paused: null out ptr");

    *_outPaused = _handle->impl.server->Paused(0).value_or(false) ? 1u : 0u;
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in is_paused");
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_get_entities(
    RealBridgeHandle *_handle,
    const EntityDesc **_outPtr,
    size_t *_outCount)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.bridgeSystem)
      return MakeError(_handle, 1, "gz_real_bridge_get_entities: null handle");
    if (_outPtr == nullptr || _outCount == nullptr)
      return MakeError(_handle, 2, "gz_real_bridge_get_entities: null out ptr");

    const auto &vec = _handle->impl.bridgeSystem->Entities();
    *_outPtr = vec.empty() ? nullptr : vec.data();
    *_outCount = vec.size();
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in get_entities");
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_get_subscriptions(
    RealBridgeHandle *_handle,
    const SensorSubDesc **_outPtr,
    size_t *_outCount)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.bridgeSystem)
    {
      return MakeError(
          _handle, 1, "gz_real_bridge_get_subscriptions: null handle");
    }
    if (_outPtr == nullptr || _outCount == nullptr)
    {
      return MakeError(
          _handle, 2, "gz_real_bridge_get_subscriptions: null out ptr");
    }

    const auto &vec = _handle->impl.bridgeSystem->Subscriptions();
    *_outPtr = vec.empty() ? nullptr : vec.data();
    *_outCount = vec.size();
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in get_subscriptions");
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_stage_poses(
    RealBridgeHandle *_handle,
    const PoseDelta *_deltas,
    size_t _count)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.bridgeSystem)
      return MakeError(_handle, 1, "gz_real_bridge_stage_poses: null handle");
    if (_count > 0 && _deltas == nullptr)
      return MakeError(_handle, 2, "gz_real_bridge_stage_poses: null deltas");

    _handle->impl.bridgeSystem->StagePoses(_deltas, _count);
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in stage_poses");
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_stage_velocities(
    RealBridgeHandle *_handle,
    const VelocityDelta *_deltas,
    size_t _count)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.bridgeSystem)
    {
      return MakeError(
          _handle, 1, "gz_real_bridge_stage_velocities: null handle");
    }
    if (_count > 0 && _deltas == nullptr)
    {
      return MakeError(
          _handle, 2, "gz_real_bridge_stage_velocities: null deltas");
    }

    _handle->impl.bridgeSystem->StageVelocities(_deltas, _count);
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in stage_velocities");
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_stage_joint_cmds(
    RealBridgeHandle *_handle,
    const JointCmdDelta *_deltas,
    size_t _count)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.bridgeSystem)
    {
      return MakeError(
          _handle, 1, "gz_real_bridge_stage_joint_cmds: null handle");
    }
    if (_count > 0 && _deltas == nullptr)
    {
      return MakeError(
          _handle, 2, "gz_real_bridge_stage_joint_cmds: null deltas");
    }

    _handle->impl.bridgeSystem->StageJointCmds(_deltas, _count);
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in stage_joint_cmds");
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_stage_wrenches(
    RealBridgeHandle *_handle,
    const WrenchDelta *_deltas,
    size_t _count)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.bridgeSystem)
    {
      return MakeError(
          _handle, 1, "gz_real_bridge_stage_wrenches: null handle");
    }
    if (_count > 0 && _deltas == nullptr)
    {
      return MakeError(
          _handle, 2, "gz_real_bridge_stage_wrenches: null deltas");
    }

    _handle->impl.bridgeSystem->StageWrenches(_deltas, _count);
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in stage_wrenches");
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_stage_contacts(
    RealBridgeHandle *_handle,
    const ContactHeader *_headers,
    size_t _headerCount,
    const ContactPoint *_points,
    size_t _pointCount)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.bridgeSystem)
    {
      return MakeError(
          _handle, 1, "gz_real_bridge_stage_contacts: null handle");
    }
    if (_headerCount > 0 && _headers == nullptr)
    {
      return MakeError(
          _handle, 2, "gz_real_bridge_stage_contacts: null headers");
    }
    if (_pointCount > 0 && _points == nullptr)
    {
      return MakeError(
          _handle, 3, "gz_real_bridge_stage_contacts: null points");
    }

    _handle->impl.bridgeSystem->StageContacts(
        _headers, _headerCount, _points, _pointCount);
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in stage_contacts");
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_run_once(
    RealBridgeHandle *_handle,
    StepStats *_outStats)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.server ||
        !_handle->impl.bridgeSystem)
    {
      return MakeError(_handle, 1, "gz_real_bridge_run_once: null handle");
    }

    // Preserve the runner's live pause state (including WorldControl
    // Play / Pause / Step / Multi-Step requests from stock gz sim -g) rather
    // than forcing unpaused on every tick.
    const bool pausedBefore =
        _handle->impl.server->Paused(0).value_or(false);

    const auto t0 = std::chrono::steady_clock::now();
    const bool ok = _handle->impl.server->RunOnce(pausedBefore);
    const auto t1 = std::chrono::steady_clock::now();
    const uint64_t runOnceNs = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());

    if (!ok)
    {
      return MakeError(
          _handle, 2, "gz_real_bridge_run_once: Server::RunOnce failed");
    }

    // While paused and still paused after processing WorldControl messages,
    // yield briefly so interactive paused mode doesn't spin 100% CPU while
    // staying responsive (<10 ms) to GUI Play / Step clicks.
    if (pausedBefore && _handle->impl.server->Paused(0).value_or(true))
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    if (_outStats != nullptr)
    {
      const auto &sys = *_handle->impl.bridgeSystem;
      _outStats->sim_time = sys.LastSimTime();
      _outStats->dt = sys.LastDt();
      _outStats->iterations = sys.LastIterations();
      _outStats->cpp_extract_ns = sys.LastExtractNs();
      _outStats->cpp_inject_ns = sys.LastInjectNs();
      _outStats->run_once_ns = runOnceNs;
    }

    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in run_once");
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_pull_poses(
    RealBridgeHandle *_handle,
    const PoseDelta **_outPtr,
    size_t *_outCount)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.bridgeSystem)
      return MakeError(_handle, 1, "gz_real_bridge_pull_poses: null handle");
    if (_outPtr == nullptr || _outCount == nullptr)
      return MakeError(_handle, 2, "gz_real_bridge_pull_poses: null out ptr");

    const auto &vec = _handle->impl.bridgeSystem->PulledPoses();
    *_outPtr = vec.empty() ? nullptr : vec.data();
    *_outCount = vec.size();
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in pull_poses");
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_pull_velocities(
    RealBridgeHandle *_handle,
    const VelocityDelta **_outPtr,
    size_t *_outCount)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.bridgeSystem)
    {
      return MakeError(
          _handle, 1, "gz_real_bridge_pull_velocities: null handle");
    }
    if (_outPtr == nullptr || _outCount == nullptr)
    {
      return MakeError(
          _handle, 2, "gz_real_bridge_pull_velocities: null out ptr");
    }

    const auto &vec = _handle->impl.bridgeSystem->PulledVelocities();
    *_outPtr = vec.empty() ? nullptr : vec.data();
    *_outCount = vec.size();
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in pull_velocities");
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_pull_joints(
    RealBridgeHandle *_handle,
    const JointSlabHeader **_outHeaders,
    size_t *_outHeaderCount,
    const double **_outValues,
    size_t *_outValueCount)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.bridgeSystem)
      return MakeError(_handle, 1, "gz_real_bridge_pull_joints: null handle");
    if (_outHeaders == nullptr || _outHeaderCount == nullptr ||
        _outValues == nullptr || _outValueCount == nullptr)
    {
      return MakeError(_handle, 2, "gz_real_bridge_pull_joints: null out ptr");
    }

    const auto &hdrs = _handle->impl.bridgeSystem->PulledJointHeaders();
    const auto &vals = _handle->impl.bridgeSystem->PulledJointValues();
    *_outHeaders = hdrs.empty() ? nullptr : hdrs.data();
    *_outHeaderCount = hdrs.size();
    *_outValues = vals.empty() ? nullptr : vals.data();
    *_outValueCount = vals.size();
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in pull_joints");
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_pull_wrenches(
    RealBridgeHandle *_handle,
    const WrenchDelta **_outPtr,
    size_t *_outCount)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.bridgeSystem)
    {
      return MakeError(
          _handle, 1, "gz_real_bridge_pull_wrenches: null handle");
    }
    if (_outPtr == nullptr || _outCount == nullptr)
    {
      return MakeError(
          _handle, 2, "gz_real_bridge_pull_wrenches: null out ptr");
    }

    const auto &vec = _handle->impl.bridgeSystem->PulledWrenches();
    *_outPtr = vec.empty() ? nullptr : vec.data();
    *_outCount = vec.size();
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in pull_wrenches");
  }
}

GZ_REAL_BRIDGE_API GzStatus gz_real_bridge_pull_contacts(
    RealBridgeHandle *_handle,
    const ContactHeader **_outHeaders,
    size_t *_outHeaderCount,
    const ContactPoint **_outPoints,
    size_t *_outPointCount)
{
  try
  {
    if (_handle == nullptr || !_handle->impl.bridgeSystem)
    {
      return MakeError(
          _handle, 1, "gz_real_bridge_pull_contacts: null handle");
    }
    if (_outHeaders == nullptr || _outHeaderCount == nullptr ||
        _outPoints == nullptr || _outPointCount == nullptr)
    {
      return MakeError(
          _handle, 2, "gz_real_bridge_pull_contacts: null out ptr");
    }

    const auto &hdrs = _handle->impl.bridgeSystem->PulledContactHeaders();
    const auto &pts = _handle->impl.bridgeSystem->PulledContactPoints();
    *_outHeaders = hdrs.empty() ? nullptr : hdrs.data();
    *_outHeaderCount = hdrs.size();
    *_outPoints = pts.empty() ? nullptr : pts.data();
    *_outPointCount = pts.size();
    return MakeOk();
  }
  catch (const std::exception &e)
  {
    return MakeError(_handle, 100, e.what());
  }
  catch (...)
  {
    return MakeError(_handle, 101, "Unknown exception in pull_contacts");
  }
}

}  // extern "C"
