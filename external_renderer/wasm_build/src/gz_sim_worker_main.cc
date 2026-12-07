#include <cstdint>
#include <cstring>
#include <memory>
#include <string>

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#else
#define EMSCRIPTEN_KEEPALIVE
#endif

#include "wasm_mesh_loader.hh"
#include "wasm_sim_engine.hh"

namespace
{
std::unique_ptr<gz::sim::wasm::WasmSimEngine> gEngine;
std::string gLastJsonBuf;

gz::sim::wasm::WasmSimEngine &EnsureEngine()
{
  if (!gEngine)
    gEngine = std::make_unique<gz::sim::wasm::WasmSimEngine>();
  return *gEngine;
}
}  // namespace

extern "C"
{

EMSCRIPTEN_KEEPALIVE
int gz_wasm_init()
{
  auto &eng = EnsureEngine();
  return eng.ConnectSabTransport() ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE
void gz_wasm_clear_virtual_files()
{
  gz::sim::wasm::ClearVirtualFiles();
}

EMSCRIPTEN_KEEPALIVE
int gz_wasm_add_virtual_file(
    const char *_path,
    const uint8_t *_data,
    uint32_t _byteLen)
{
  if (!_path)
    return 0;
  return gz::sim::wasm::AddVirtualFile(
      std::string(_path), _data, static_cast<size_t>(_byteLen)) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE
int gz_wasm_load_sdf(
    const char *_sdfXml,
    const char *_assetBaseUrl,
    int _startPaused)
{
  if (!_sdfXml)
    return 0;
  auto &eng = EnsureEngine();
  return eng.LoadSdfString(
      std::string(_sdfXml),
      _assetBaseUrl ? std::string(_assetBaseUrl) : std::string(),
      _startPaused != 0) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE
void gz_wasm_step(uint32_t _numSteps, double _realDtSec, int _forceStep)
{
  if (!gEngine)
    return;
  gEngine->Step(_numSteps, _realDtSec, _forceStep != 0);
}

EMSCRIPTEN_KEEPALIVE
void gz_wasm_set_paused(int _paused)
{
  if (!gEngine)
    return;
  gEngine->SetPaused(_paused != 0);
}

EMSCRIPTEN_KEEPALIVE
int gz_wasm_is_paused()
{
  return (gEngine && gEngine->IsPaused()) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE
void gz_wasm_set_sensors_enabled(int _enabled)
{
  EnsureEngine().SetSensorsEnabled(_enabled != 0);
}

EMSCRIPTEN_KEEPALIVE
void gz_wasm_reset()
{
  if (!gEngine)
    return;
  gEngine->ResetWorld();
}

EMSCRIPTEN_KEEPALIVE
void gz_wasm_handle_port_message(const char *_json)
{
  if (!gEngine || !_json)
    return;
  gEngine->HandlePortMessageJson(std::string(_json));
}

EMSCRIPTEN_KEEPALIVE
int gz_wasm_apply_wrench(
    uint32_t _entityIdLo,
    uint32_t _entityIdHi,
    const char *_entityName,
    double _fx, double _fy, double _fz,
    double _tx, double _ty, double _tz,
    int _persistent,
    int _clear)
{
  if (!gEngine)
    return 0;
  const uint64_t eid = (static_cast<uint64_t>(_entityIdHi) << 32) |
      static_cast<uint64_t>(_entityIdLo);
  return gEngine->ApplyEntityWrench(
      eid,
      _entityName ? std::string(_entityName) : std::string(),
      gz::math::Vector3d(_fx, _fy, _fz),
      gz::math::Vector3d(_tx, _ty, _tz),
      _persistent != 0,
      _clear != 0) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE
void gz_wasm_set_cmd_vel(double _linearX, double _angularZ)
{
  if (!gEngine)
    return;
  gEngine->SetCmdVel(_linearX, _angularZ);
}

EMSCRIPTEN_KEEPALIVE
void gz_wasm_set_sensor_timeout_ms(uint32_t _timeoutMs)
{
  EnsureEngine().SetSensorTimeoutMs(_timeoutMs);
}

EMSCRIPTEN_KEEPALIVE
double gz_wasm_get_step_size()
{
  return gEngine ? gEngine->StepSize() : 0.002;
}

EMSCRIPTEN_KEEPALIVE
const char *gz_wasm_get_stats_json()
{
  gLastJsonBuf = gEngine ? gEngine->GetStatsJson() : "{}";
  return gLastJsonBuf.c_str();
}

EMSCRIPTEN_KEEPALIVE
const char *gz_wasm_get_poses_json()
{
  gLastJsonBuf = gEngine ? gEngine->GetPosesJson() : "{\"pose\":[]}";
  return gLastJsonBuf.c_str();
}

EMSCRIPTEN_KEEPALIVE
void gz_wasm_destroy()
{
  gEngine.reset();
}

}  // extern "C"
