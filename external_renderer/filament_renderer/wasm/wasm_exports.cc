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
#include "FilamentWebApp.hh"

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include <emscripten.h>

using gz::ext_render::filament_wasm::FilamentWebApp;

namespace
{

char *AllocCString(const std::string &_s)
{
  char *out = static_cast<char *>(std::malloc(_s.size() + 1u));
  if (!out)
    return nullptr;
  std::memcpy(out, _s.data(), _s.size());
  out[_s.size()] = '\0';
  return out;
}

uint32_t ReadU32LE(const uint8_t *_p)
{
  return static_cast<uint32_t>(_p[0]) |
         (static_cast<uint32_t>(_p[1]) << 8u) |
         (static_cast<uint32_t>(_p[2]) << 16u) |
         (static_cast<uint32_t>(_p[3]) << 24u);
}

}  // namespace

extern "C"
{

EMSCRIPTEN_KEEPALIVE
int gz_filament_start_sab(
    const char *_canvasSelector,
    const char *_assetBaseUrl,
    const char *_envMapUrl,
    const char *_quality)
{
  return FilamentWebApp::Instance().StartSab(
             _canvasSelector ? _canvasSelector : "#canvas",
             _assetBaseUrl ? _assetBaseUrl : "",
             _envMapUrl ? _envMapUrl : "",
             _quality ? _quality : "medium")
             ? 1
             : 0;
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_set_env_map(const char *_url)
{
  FilamentWebApp::Instance().SetEnvMap(_url ? _url : "");
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_set_quality_tier(const char *_tier)
{
  FilamentWebApp::Instance().SetQualityTier(_tier ? _tier : "medium");
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_set_feature(uint32_t _mask, uint32_t _values)
{
  FilamentWebApp::Instance().SetFeature(_mask, _values);
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_set_exposure_ev(float _ev)
{
  FilamentWebApp::Instance().SetExposureEv(_ev);
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_set_ibl_intensity(float _lux)
{
  FilamentWebApp::Instance().SetIblIntensity(_lux);
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_reset_defaults()
{
  FilamentWebApp::Instance().ResetDefaults();
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_set_camera_pose(
    double _px, double _py, double _pz,
    double _qx, double _qy, double _qz, double _qw)
{
  FilamentWebApp::Instance().SetCameraPose(_px, _py, _pz, _qx, _qy, _qz, _qw);
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_orbit_pan_zoom(uint32_t _mode, float _dx, float _dy)
{
  FilamentWebApp::Instance().OrbitPanZoom(_mode, _dx, _dy);
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_reset_camera()
{
  FilamentWebApp::Instance().ResetCamera();
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_set_viewport_size(uint32_t _width, uint32_t _height)
{
  FilamentWebApp::Instance().SetViewportSize(_width, _height);
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_set_selected_entity(double _entityId)
{
  const uint64_t id = (_entityId > 0.0) ? static_cast<uint64_t>(_entityId) : 0ull;
  FilamentWebApp::Instance().SetSelectedEntity(id);
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_clear_selection()
{
  FilamentWebApp::Instance().ClearSelection();
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_set_force_arrow(
    int _visible,
    float _sx, float _sy, float _sz,
    float _ex, float _ey, float _ez)
{
  FilamentWebApp::Instance().SetForceArrow(
      _visible != 0, _sx, _sy, _sz, _ex, _ey, _ez);
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_set_transform_gizmo(
    uint32_t _mode, int _visible,
    float _px, float _py, float _pz,
    float _qx, float _qy, float _qz, float _qw,
    float _scale, uint32_t _activeAxis)
{
  FilamentWebApp::Instance().SetTransformGizmo(
      _mode, _visible != 0, _px, _py, _pz, _qx, _qy, _qz, _qw, _scale,
      _activeAxis);
}

EMSCRIPTEN_KEEPALIVE
char *gz_filament_get_entity_pose_json(double _entityId)
{
  const uint64_t id = (_entityId > 0.0) ? static_cast<uint64_t>(_entityId) : 0ull;
  return AllocCString(FilamentWebApp::Instance().GetEntityPoseJson(id));
}

EMSCRIPTEN_KEEPALIVE
char *gz_filament_ray_pick(float _u, float _v)
{
  return AllocCString(FilamentWebApp::Instance().RayPickJson(_u, _v));
}

EMSCRIPTEN_KEEPALIVE
char *gz_filament_unproject_drag_point(
    float _u, float _v, float _ax, float _ay, float _az)
{
  return AllocCString(
      FilamentWebApp::Instance().UnprojectDragPointJson(_u, _v, _ax, _ay, _az));
}

EMSCRIPTEN_KEEPALIVE
char *gz_filament_get_renderer_settings_json()
{
  return AllocCString(FilamentWebApp::Instance().GetRendererSettingsJson());
}

EMSCRIPTEN_KEEPALIVE
char *gz_filament_get_live_stats_json()
{
  return AllocCString(FilamentWebApp::Instance().GetLiveStatsJson());
}

EMSCRIPTEN_KEEPALIVE
char *gz_filament_get_sensor_stats_json()
{
  return AllocCString(FilamentWebApp::Instance().GetSensorStatsJson());
}

EMSCRIPTEN_KEEPALIVE
char *gz_filament_get_scene_entities_json()
{
  return AllocCString(FilamentWebApp::Instance().GetSceneEntitiesJson());
}

EMSCRIPTEN_KEEPALIVE
char *gz_filament_get_camera_pose_json()
{
  return AllocCString(FilamentWebApp::Instance().GetCameraPoseJson());
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_on_fetch_single(
    uint32_t _reqId, int _ok, const uint8_t *_data, uint32_t _len)
{
  FilamentWebApp::Instance().OnFetchedSingleAsset(
      _reqId, _ok != 0, _data, static_cast<size_t>(_len));
}

EMSCRIPTEN_KEEPALIVE
void gz_filament_on_fetch_gltf(
    uint32_t _reqId, int _ok, const uint8_t *_buf, uint32_t _bufLen)
{
  if (!_ok || !_buf || _bufLen < 8u)
  {
    FilamentWebApp::Instance().OnFetchedGltfBundle(_reqId, false, nullptr, 0, {});
    return;
  }
  size_t off = 0;
  const uint32_t mainLen = ReadU32LE(_buf + off);
  off += 4u;
  if (off + mainLen + 4u > _bufLen)
  {
    FilamentWebApp::Instance().OnFetchedGltfBundle(_reqId, false, nullptr, 0, {});
    return;
  }
  const uint8_t *mainPtr = _buf + off;
  off += mainLen;
  const uint32_t extCount = ReadU32LE(_buf + off);
  off += 4u;

  std::vector<std::pair<std::string, std::vector<uint8_t>>> extFiles;
  extFiles.reserve(extCount);
  for (uint32_t i = 0; i < extCount; ++i)
  {
    if (off + 4u > _bufLen)
      break;
    const uint32_t uriLen = ReadU32LE(_buf + off);
    off += 4u;
    if (off + uriLen + 4u > _bufLen)
      break;
    std::string uri(reinterpret_cast<const char *>(_buf + off), uriLen);
    off += uriLen;
    const uint32_t dataLen = ReadU32LE(_buf + off);
    off += 4u;
    if (off + dataLen > _bufLen)
      break;
    std::vector<uint8_t> data(_buf + off, _buf + off + dataLen);
    off += dataLen;
    extFiles.emplace_back(std::move(uri), std::move(data));
  }

  FilamentWebApp::Instance().OnFetchedGltfBundle(
      _reqId, true, mainPtr, mainLen, extFiles);
}

}  // extern "C"
