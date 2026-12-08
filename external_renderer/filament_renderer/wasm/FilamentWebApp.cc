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

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <sstream>

#include <backend/PixelBufferDescriptor.h>
#include <emscripten.h>
#include <emscripten/html5.h>

namespace gz::ext_render::filament_wasm
{

namespace
{

constexpr uint32_t kPfR8G8B8 = 2u;
constexpr uint32_t kPfFloat32R = 8u;
constexpr uint32_t kPfL16 = 11u;
constexpr uint32_t kPfR8G8B8A8 = 12u;

inline double CleanNum(double _v)
{
  return std::isfinite(_v) ? _v : 0.0;
}

std::string JsonEscape(const std::string &_s)
{
  std::string out;
  out.reserve(_s.size() + 2u);
  out.push_back('"');
  for (unsigned char c : _s)
  {
    switch (c)
    {
      case '"':  out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20u)
        {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(c));
          out += buf;
        }
        else
        {
          out.push_back(static_cast<char>(c));
        }
        break;
    }
  }
  out.push_back('"');
  return out;
}

std::string ToLowerStr(std::string _s)
{
  std::transform(_s.begin(), _s.end(), _s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return _s;
}

std::string PercentEncodeUri(const std::string &_s)
{
  static constexpr char kHex[] = "0123456789ABCDEF";
  std::string out;
  out.reserve(_s.size() + 16u);
  for (unsigned char b : _s)
  {
    if ((b >= 'A' && b <= 'Z') || (b >= 'a' && b <= 'z') ||
        (b >= '0' && b <= '9') || b == '-' || b == '_' || b == '.' || b == '~')
    {
      out.push_back(static_cast<char>(b));
    }
    else
    {
      out.push_back('%');
      out.push_back(kHex[(b >> 4) & 0xFu]);
      out.push_back(kHex[b & 0xFu]);
    }
  }
  return out;
}

proto::QualityTier ParseQualityTier(const std::string &_s)
{
  const std::string low = ToLowerStr(_s);
  if (low == "0" || low == "low")
    return proto::QualityTier::Low;
  if (low == "1" || low == "medium" || low == "med")
    return proto::QualityTier::Medium;
  if (low == "3" || low == "ultra")
    return proto::QualityTier::Ultra;
  return proto::QualityTier::High;
}

const char *QualityTierName(proto::QualityTier _t)
{
  switch (_t)
  {
    case proto::QualityTier::Low:    return "low";
    case proto::QualityTier::Medium: return "medium";
    case proto::QualityTier::High:   return "high";
    case proto::QualityTier::Ultra:  return "ultra";
    default:                         return "high";
  }
}

gz::math::Pose3d FromWirePose(const proto::Pose3d &_p)
{
  gz::math::Quaterniond q(_p.qw, _p.qx, _p.qy, _p.qz);
  const double n2 =
      q.W() * q.W() + q.X() * q.X() + q.Y() * q.Y() + q.Z() * q.Z();
  if (n2 > 1e-12)
    q.Normalize();
  else
    q = gz::math::Quaterniond::Identity;
  return gz::math::Pose3d(_p.px, _p.py, _p.pz, q.W(), q.X(), q.Y(), q.Z());
}

bool PoseNearlyEqual(const gz::math::Pose3d &_a, const gz::math::Pose3d &_b)
{
  if ((_a.Pos() - _b.Pos()).SquaredLength() > 1e-10)
    return false;
  return std::abs(_a.Rot().Dot(_b.Rot())) > (1.0 - 1e-9);
}

bool ScaleNearlyEqual(
    const gz::math::Vector3d &_a, const gz::math::Vector3d &_b)
{
  return std::abs(_a.X() - _b.X()) <= 1e-5 &&
         std::abs(_a.Y() - _b.Y()) <= 1e-5 &&
         std::abs(_a.Z() - _b.Z()) <= 1e-5;
}

proto::Pose3d ToWirePose(const gz::math::Pose3d &_p)
{
  proto::Pose3d out;
  out.px = _p.Pos().X();
  out.py = _p.Pos().Y();
  out.pz = _p.Pos().Z();
  out.qx = _p.Rot().X();
  out.qy = _p.Rot().Y();
  out.qz = _p.Rot().Z();
  out.qw = _p.Rot().W();
  return out;
}

gz::math::Matrix4d MakeTrsMatrix(
    const gz::math::Pose3d &_pose, const gz::math::Vector3d &_scale)
{
  gz::math::Matrix4d m(_pose);
  m(0, 0) *= _scale.X(); m(1, 0) *= _scale.X(); m(2, 0) *= _scale.X();
  m(0, 1) *= _scale.Y(); m(1, 1) *= _scale.Y(); m(2, 1) *= _scale.Y();
  m(0, 2) *= _scale.Z(); m(1, 2) *= _scale.Z(); m(2, 2) *= _scale.Z();
  return m;
}

gz::math::Vector3d ComputeGeomScale(
    proto::GeometryKind _kind, const float _params[4])
{
  switch (_kind)
  {
    case proto::GeometryKind::Box:
      if (_params[0] > 0.0f && _params[1] > 0.0f && _params[2] > 0.0f)
        return {_params[0], _params[1], _params[2]};
      return gz::math::Vector3d::One;
    case proto::GeometryKind::Sphere:
      if (_params[0] > 0.0f)
        return {_params[0], _params[0], _params[0]};
      return gz::math::Vector3d::One;
    case proto::GeometryKind::Cylinder:
    case proto::GeometryKind::Cone:
      if (_params[0] > 0.0f && _params[1] > 0.0f)
        return {_params[0], _params[0], _params[1]};
      return gz::math::Vector3d::One;
    case proto::GeometryKind::Plane:
      if (_params[0] > 0.0f && _params[1] > 0.0f)
        return {_params[0], _params[1], 1.0};
      return gz::math::Vector3d::One;
    default:
      return gz::math::Vector3d::One;
  }
}

void SegmentationPaletteColor(
    uint32_t _id, uint8_t &_r, uint8_t &_g, uint8_t &_b)
{
  if (_id == 0u)
  {
    _r = _g = _b = 0u;
    return;
  }
  uint32_t h = _id * 2654435761u;
  _r = static_cast<uint8_t>(64u + ((h >> 0u) & 0xBFu));
  _g = static_cast<uint8_t>(64u + ((h >> 8u) & 0xBFu));
  _b = static_cast<uint8_t>(64u + ((h >> 16u) & 0xBFu));
}

void CameraUvToGzRay(
    const gz::math::Pose3d &_camPose,
    double _hfovRad,
    uint32_t _w,
    uint32_t _h,
    float _u,
    float _v,
    fsrv::BvhVec3 &_outOrigin,
    fsrv::BvhVec3 &_outDir)
{
  const double w = static_cast<double>(std::max(1u, _w));
  const double h = static_cast<double>(std::max(1u, _h));
  const double aspect = w / h;
  const double tanHalfH = std::tan(std::clamp(_hfovRad, 0.05, 3.0) * 0.5);
  const double tanHalfV = tanHalfH / aspect;

  // Gazebo camera convention: +X forward, +Y left, +Z up
  const double ndcX = (2.0 * static_cast<double>(_u) - 1.0);
  const double ndcY = (1.0 - 2.0 * static_cast<double>(_v));
  const gz::math::Vector3d localDir =
      gz::math::Vector3d(1.0, -ndcX * tanHalfH, ndcY * tanHalfV).Normalized();
  const gz::math::Vector3d worldDir = _camPose.Rot().RotateVector(localDir);

  _outOrigin = {
      static_cast<float>(_camPose.Pos().X()),
      static_cast<float>(_camPose.Pos().Y()),
      static_cast<float>(_camPose.Pos().Z())};
  _outDir = fsrv::Normalize({
      static_cast<float>(worldDir.X()),
      static_cast<float>(worldDir.Y()),
      static_cast<float>(worldDir.Z())});
}

// ============================================================================
// JS Canvas & Async HTTP Fetch Helpers
// ============================================================================

EM_JS(int, js_is_document_hidden, (), {
  return (typeof document !== 'undefined' && document.hidden) ? 1 : 0;
});

EM_JS(int, js_get_canvas_backing_size, (const char *selectorPtr, uint32_t *outW, uint32_t *outH), {
  const sel = UTF8ToString(selectorPtr);
  let el = null;
  if (sel && sel.startsWith('#')) {
    el = document.getElementById(sel.slice(1));
  } else if (sel) {
    el = document.querySelector(sel);
  }
  if (!el) el = document.querySelector('canvas');
  if (!el) return 0;
  let w = el.width | 0;
  let h = el.height | 0;
  if (w <= 0 || h <= 0) {
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const rect = el.getBoundingClientRect ? el.getBoundingClientRect() : { width: 1280, height: 720 };
    w = Math.max(1, Math.round((rect.width || 1280) * dpr));
    h = Math.max(1, Math.round((rect.height || 720) * dpr));
    el.width = w;
    el.height = h;
  }
  HEAPU32[outW >>> 2] = w >>> 0;
  HEAPU32[outH >>> 2] = h >>> 0;
  return 1;
});

EM_JS(void, js_set_canvas_backing_size, (const char *selectorPtr, uint32_t w, uint32_t h), {
  const sel = UTF8ToString(selectorPtr);
  let el = null;
  if (sel && sel.startsWith('#')) {
    el = document.getElementById(sel.slice(1));
  } else if (sel) {
    el = document.querySelector(sel);
  }
  if (!el) el = document.querySelector('canvas');
  if (!el || w === 0 || h === 0) return;
  if (el.width !== (w | 0)) el.width = w | 0;
  if (el.height !== (h | 0)) el.height = h | 0;
});

bool IsGuiOnlyNodeSpec(const proto::NodeUpsert &_n)
{
  if (fsrv::IsGuiOnlyVisibilityFlags(_n.visibility_flags))
    return true;
  if (_n.name.rfind("nav_goal_", 0) == 0)
    return true;
  for (const auto &kv : _n.properties)
  {
    if (kv.key == "gz:gui_overlay" &&
        kv.type == proto::PropertyValueType::Bool && kv.bool_val)
    {
      return true;
    }
  }
  return false;
}

EM_JS(int, js_resolve_static_asset_url, (const char *uriPtr, char *outBuf, int outCap), {
  const raw = UTF8ToString(uriPtr);
  const fn = (typeof globalThis !== 'undefined' &&
              typeof globalThis.__gzResolveAssetUrl === 'function')
      ? globalThis.__gzResolveAssetUrl
      : null;
  if (!fn || !raw) return 0;
  let resolved = null;
  try {
    resolved = fn(raw);
    if ((!resolved || typeof resolved !== 'string' || resolved.length === 0) &&
        raw.includes('/assets/resolve') && raw.includes('uri=')) {
      const q = raw.slice(raw.indexOf('?') + 1);
      const params = new URLSearchParams(q);
      const inner = params.get('uri');
      if (inner) resolved = fn(inner);
    }
  } catch (_e) {
    return 0;
  }
  if (typeof resolved !== 'string' || resolved.length === 0) return 0;
  const len = lengthBytesUTF8(resolved);
  if (len + 1 > outCap) return 0;
  stringToUTF8(resolved, outBuf, outCap);
  return len;
});

EM_JS(void, js_fetch_single_asset, (uint32_t reqId, const char *urlPtr), {
  const url = UTF8ToString(urlPtr);
  (async () => {
    try {
      const resp = await fetch(url, { mode: 'cors', credentials: 'same-origin' });
      if (!resp.ok) {
        _gz_filament_on_fetch_single(reqId, 0, 0, 0);
        return;
      }
      const ab = await resp.arrayBuffer();
      const u8 = new Uint8Array(ab);
      const len = u8.byteLength >>> 0;
      const ptr = len > 0 ? _malloc(len) : 0;
      if (len > 0 && ptr) {
        HEAPU8.set(u8, ptr);
      }
      _gz_filament_on_fetch_single(reqId, len > 0 && ptr ? 1 : 0, ptr, len);
      if (ptr) _free(ptr);
    } catch (e) {
      console.warn('[gz_filament_wasm] Asset fetch error:', url, e);
      _gz_filament_on_fetch_single(reqId, 0, 0, 0);
    }
  })();
});

EM_JS(void, js_fetch_gltf_bundle, (uint32_t reqId, const char *resolveUrlPtr, const char *resolveJsonUrlPtr), {
  const resolveUrl = UTF8ToString(resolveUrlPtr);
  const resolveJsonUrl = UTF8ToString(resolveJsonUrlPtr);
  (async () => {
    try {
      let canonicalUrl = resolveUrl;
      const lower = resolveUrl.toLowerCase();
      const likelyGlb = lower.endsWith('.glb');

      if (!likelyGlb && resolveJsonUrl && resolveJsonUrl.includes('mode=json')) {
        try {
          const jr = await fetch(resolveJsonUrl, { mode: 'cors', credentials: 'same-origin' });
          if (jr.ok) {
            const meta = await jr.json();
            if (meta && typeof meta.url === 'string' && meta.url.length > 0) {
              canonicalUrl = new URL(meta.url, window.location.href).href;
            }
          }
        } catch (_ignored) {}
      }

      const mainResp = await fetch(canonicalUrl, { mode: 'cors', credentials: 'same-origin' });
      if (!mainResp.ok) {
        _gz_filament_on_fetch_gltf(reqId, 0, 0, 0);
        return;
      }
      const finalUrl = mainResp.url || canonicalUrl;
      const mainAb = await mainResp.arrayBuffer();
      const mainU8 = new Uint8Array(mainAb);
      const isGlb =
          mainU8.byteLength >= 12 &&
          mainU8[0] === 0x67 && mainU8[1] === 0x6C &&
          mainU8[2] === 0x54 && mainU8[3] === 0x46;

      const extItems = [];
      if (!isGlb && mainU8.byteLength > 2) {
        try {
          const text = new TextDecoder('utf-8').decode(mainU8);
          const gltf = JSON.parse(text);
          const uris = new Set();
          if (Array.isArray(gltf.buffers)) {
            for (const b of gltf.buffers) {
              if (b && typeof b.uri === 'string' && b.uri.length > 0 && !b.uri.startsWith('data:')) {
                uris.add(b.uri);
              }
            }
          }
          if (Array.isArray(gltf.images)) {
            for (const im of gltf.images) {
              if (im && typeof im.uri === 'string' && im.uri.length > 0 && !im.uri.startsWith('data:')) {
                uris.add(im.uri);
              }
            }
          }
          const baseHref = new URL(finalUrl, window.location.href).href;
          const fetched = await Promise.all(
            Array.from(uris).map(async (relUri) => {
              const targetUrl = new URL(relUri, baseHref).href;
              const r = await fetch(targetUrl, { mode: 'cors', credentials: 'same-origin' });
              if (!r.ok) return null;
              const ab = await r.arrayBuffer();
              return { uri: relUri, bytes: new Uint8Array(ab) };
            })
          );
          for (const item of fetched) {
            if (item) extItems.push(item);
          }
        } catch (e) {
          console.warn('[gz_filament_wasm] glTF JSON external fetch warning:', e);
        }
      }

      const enc = new TextEncoder();
      let totalLen = 4 + mainU8.byteLength + 4;
      const encodedExt = [];
      for (const item of extItems) {
        const uriBytes = enc.encode(item.uri);
        encodedExt.push({ uriBytes, data: item.bytes });
        totalLen += 4 + uriBytes.byteLength + 4 + item.bytes.byteLength;
      }

      const ptr = _malloc(totalLen);
      if (!ptr) {
        _gz_filament_on_fetch_gltf(reqId, 0, 0, 0);
        return;
      }
      const dv = new DataView(HEAPU8.buffer, ptr, totalLen);
      let off = 0;
      dv.setUint32(off, mainU8.byteLength >>> 0, true); off += 4;
      HEAPU8.set(mainU8, ptr + off); off += mainU8.byteLength;
      dv.setUint32(off, encodedExt.length >>> 0, true); off += 4;
      for (const item of encodedExt) {
        dv.setUint32(off, item.uriBytes.byteLength >>> 0, true); off += 4;
        HEAPU8.set(item.uriBytes, ptr + off); off += item.uriBytes.byteLength;
        dv.setUint32(off, item.data.byteLength >>> 0, true); off += 4;
        HEAPU8.set(item.data, ptr + off); off += item.data.byteLength;
      }
      _gz_filament_on_fetch_gltf(reqId, 1, ptr, totalLen);
      _free(ptr);
    } catch (e) {
      console.warn('[gz_filament_wasm] glTF bundle fetch error:', resolveUrl, e);
      _gz_filament_on_fetch_gltf(reqId, 0, 0, 0);
    }
  })();
});

void MainLoopTrampoline()
{
  FilamentWebApp::Instance().TickFrame();
}

}  // namespace

// ============================================================================
// OrbitCameraState (Gazebo Z-up, exact parity with Bevy OrbitCameraState)
// ============================================================================

void FilamentWebApp::OrbitCameraState::SaveInitial()
{
  this->initialFocus = this->focus;
  this->initialYaw = this->yaw;
  this->initialPitch = this->pitch;
  this->initialDistance = this->distance;
  this->initialHfov = this->hfov;
}

void FilamentWebApp::OrbitCameraState::Reset()
{
  this->focus = this->initialFocus;
  this->yaw = this->initialYaw;
  this->pitch = this->initialPitch;
  this->distance = this->initialDistance;
  this->hfov = this->initialHfov;
}

void FilamentWebApp::OrbitCameraState::SetFromGzPose(
    const gz::math::Pose3d &_pose, double _hfovOverride)
{
  const gz::math::Vector3d pos = _pose.Pos();
  gz::math::Vector3d fwd = _pose.Rot().RotateVector(gz::math::Vector3d::UnitX);
  if (fwd.SquaredLength() < 1e-10)
    return;
  fwd.Normalize();

  double dist = 0.0;
  if (fwd.Z() < -0.05 && pos.Z() > 0.05)
    dist = std::clamp(-pos.Z() / fwd.Z(), 1.0, 25.0);
  else
    dist = std::clamp(pos.Length(), 1.5, 15.0);

  this->focus = pos + fwd * dist;
  const gz::math::Vector3d offset = pos - this->focus;
  this->distance = std::max(offset.Length(), 0.15);
  const gz::math::Vector3d dir = offset / this->distance;
  this->pitch = std::asin(std::clamp(dir.Z(), -0.999, 0.999));
  this->yaw = std::atan2(dir.X(), -dir.Y());

  if (_hfovOverride > 0.01)
  {
    const double norm = (_hfovOverride > 3.2) ? (_hfovOverride * GZ_PI / 180.0) : _hfovOverride;
    if (norm > 0.05 && norm < 3.0)
      this->hfov = norm;
  }
  if (!this->userInteracted)
    this->SaveInitial();
}

void FilamentWebApp::OrbitCameraState::ApplyOrbitPanZoom(
    uint32_t _mode, float _dx, float _dy)
{
  this->userInteracted = true;
  if (_mode == 0u)
  {
    // Orbit: horizontal drag rotates yaw, vertical drag adjusts pitch
    this->yaw -= static_cast<double>(_dx) * 0.0065;
    this->pitch = std::clamp(
        this->pitch + static_cast<double>(_dy) * 0.0065, -1.52, 1.52);
  }
  else if (_mode == 1u)
  {
    // Pan in camera right/up plane scaled by orbit distance
    const gz::math::Pose3d p = this->ComputeGzPose();
    const gz::math::Vector3d left = p.Rot().RotateVector(gz::math::Vector3d::UnitY);
    const gz::math::Vector3d right = -left;
    const gz::math::Vector3d up = p.Rot().RotateVector(gz::math::Vector3d::UnitZ);
    const double scale = this->distance * 0.0018;
    this->focus += (-right * static_cast<double>(_dx) +
                    up * static_cast<double>(_dy)) * scale;
  }
  else
  {
    // Zoom (dy > 0 zooms out, matching browser wheel deltaY)
    const double factor = std::clamp(1.0 + static_cast<double>(_dy) * 0.0015, 0.5, 2.0);
    this->distance = std::clamp(this->distance * factor, 0.15, 250.0);
  }
}

gz::math::Pose3d FilamentWebApp::OrbitCameraState::ComputeGzPose() const
{
  const double cosP = std::cos(this->pitch);
  const gz::math::Vector3d offset(
      this->distance * cosP * std::sin(this->yaw),
      -this->distance * cosP * std::cos(this->yaw),
      this->distance * std::sin(this->pitch));
  const gz::math::Vector3d pos = this->focus + offset;
  gz::math::Vector3d fwd = this->focus - pos;
  if (fwd.SquaredLength() < 1e-12)
    fwd = gz::math::Vector3d::UnitX;
  else
    fwd.Normalize();

  gz::math::Vector3d left = gz::math::Vector3d::UnitZ.Cross(fwd);
  if (left.SquaredLength() < 1e-8)
    left = gz::math::Vector3d::UnitY;
  else
    left.Normalize();
  const gz::math::Vector3d up = fwd.Cross(left).Normalized();

  // Columns [fwd (+X), left (+Y), up (+Z)] -> Gazebo camera quaternion
  gz::math::Matrix3d rotM(
      fwd.X(), left.X(), up.X(),
      fwd.Y(), left.Y(), up.Y(),
      fwd.Z(), left.Z(), up.Z());
  gz::math::Quaterniond q(rotM);
  q.Normalize();
  return gz::math::Pose3d(pos, q);
}

// ============================================================================
// FilamentWebApp Singleton & Lifecycle
// ============================================================================

FilamentWebApp &FilamentWebApp::Instance()
{
  static FilamentWebApp app;
  return app;
}

bool FilamentWebApp::StartSab(
    const std::string &_canvasSelector,
    const std::string &_assetBaseUrl,
    const std::string &_envMapUrl,
    const std::string &_qualityStr)
{
  this->assetBaseUrl_ = _assetBaseUrl;
  while (!this->assetBaseUrl_.empty() && this->assetBaseUrl_.back() == '/')
    this->assetBaseUrl_.pop_back();

  if (this->initialized_)
  {
    this->ResetSceneForReattach();
    if (!_qualityStr.empty())
      this->SetQualityTier(_qualityStr);
    this->SetEnvMap(_envMapUrl);
    return true;
  }

  this->canvasSelector_ = _canvasSelector.empty() ? "#canvas" : _canvasSelector;
  this->orbit_.SaveInitial();

  fsrv::FilamentEngineOptions opts;
  opts.backend = "webgl2";
  opts.canvasSelector = this->canvasSelector_;
  opts.quality = ParseQualityTier(_qualityStr.empty() ? "medium" : _qualityStr);
  opts.exposureEv = 9.7f;
  opts.iblIntensityLux = 450.0f;
  opts.noDefaultIbl = false;
  opts.verbose = false;

  this->engine_ = std::make_unique<fsrv::FilamentSceneEngine>(opts);
  if (!this->engine_->Init())
  {
    std::cerr << "[gz_filament_wasm] FilamentSceneEngine::Init failed" << std::endl;
    this->engine_.reset();
    return false;
  }

  this->mainView_ = this->engine_->CreateCameraView(true);
  if (!this->mainView_)
  {
    std::cerr << "[gz_filament_wasm] Failed to create main FilamentCameraView"
              << std::endl;
    this->engine_.reset();
    return false;
  }

  this->SyncCanvasSize();
  this->engine_->ConfigureCameraView(
      *this->mainView_, this->viewportWidth_, this->viewportHeight_,
      this->orbit_.hfov, 0.05, 1000.0, false, 0xFFFFFFFFu,
      /*needColor=*/false, /*needDepth=*/false, /*needFlat=*/false);
  this->engine_->SetCameraWorldPose(*this->mainView_, this->orbit_.ComputeGzPose());

  this->GetOrCreateNamespace("world");
  this->initialized_ = true;
  this->hasRenderedViewport_ = false;
  this->prevTickRendered_ = false;
  this->MarkViewportDirty(3);

  if (!_envMapUrl.empty())
    this->SetEnvMap(_envMapUrl);

  if (!this->mainLoopStarted_)
  {
    this->mainLoopStarted_ = true;
    emscripten_set_main_loop(&MainLoopTrampoline, 0, /*simulate_infinite_loop=*/0);
  }
  return true;
}

void FilamentWebApp::ResetSceneForReattach()
{
  this->pendingReplies_.clear();
  this->sensorPool_.ResetArenaKeepPoolIds();

  std::vector<std::string> nsNames;
  nsNames.reserve(this->namespaces_.size());
  for (const auto &kv : this->namespaces_)
    nsNames.push_back(kv.first);
  for (const auto &name : nsNames)
    this->ClearNamespace(name);
  this->namespaces_.clear();
  this->GetOrCreateNamespace("world");

  this->clients_.clear();
  this->authoritativeClientId_ = 0;
  this->authoritativePresent_ = false;
  this->worldEpoch_ += 1;
  this->worldLatestSeq_ = 0;
  this->hasWorldSceneConfig_ = false;
  this->selectedEntityId_ = 0;
  this->lastSelectionEntityId_ = 0;
  this->lastSelectionAabb_ = fsrv::BvhAabb{};
  this->selectionOverlayDirty_ = false;
  this->forceArrowVisible_ = false;
  this->forceArrowDirty_ = true;
  this->gizmoMode_ = 0;
  this->gizmoVisible_ = false;
  this->gizmoActiveAxis_ = 0;
  this->gizmoDirty_ = false;
  if (this->engine_ && this->selectionOverlay_)
    this->engine_->DestroyDynamicGeom(this->selectionOverlay_);
  if (this->engine_ && this->forceArrowOverlay_)
    this->engine_->DestroyDynamicGeom(this->forceArrowOverlay_);
  if (this->engine_ && this->gizmoOverlay_)
    this->engine_->DestroyDynamicGeom(this->gizmoOverlay_);
  this->tlas_.Clear();
  this->tlasDirty_ = true;
  this->sensorFrames_ = 0;
  this->lastBatchSeq_ = 0;
  this->deltasReceived_ = 0;
  this->MarkViewportDirty(3);
}

void FilamentWebApp::MarkViewportDirty(int _frames)
{
  this->viewportDirty_ = true;
  if (_frames > this->viewportSettleFrames_)
    this->viewportSettleFrames_ = _frames;
}

void FilamentWebApp::TickFrame()
{
  if (!this->initialized_ || !this->engine_ || !this->mainView_)
    return;

  const auto now = Clock::now();
  const bool docHidden = (js_is_document_hidden() != 0);

  this->engine_->BindWebGlContext();

  // 1. Always drain queued replies, incoming SAB deltas/RPCs, and completed
  //    async asset fetches so gz_sim_worker never blocks even when idle/hidden.
  const bool hadAssetWork =
      !this->inflightById_.empty() || !this->completedFetches_.empty();
  this->FlushPendingReplies();
  this->DrainSabControl();
  this->DrainCompletedFetches();
  this->FlushPendingReplies();

  // 2. Pause main viewport rendering completely while the browser tab is hidden.
  if (docHidden)
  {
    this->wasDocumentHidden_ = true;
    this->prevTickRendered_ = false;
    return;
  }
  if (this->wasDocumentHidden_)
  {
    this->wasDocumentHidden_ = false;
    this->MarkViewportDirty(2);
  }

  // 3. Sync canvas size and update dirty X-ray overlays.
  this->SyncCanvasSize();
  this->UpdateSelectionOverlay();
  this->UpdateForceArrowOverlay();
  this->UpdateTransformGizmoOverlay();

  // 4. Skip redundant viewport redraws when the scene & camera are completely
  //    idle (preserveDrawingBuffer=true retains the last frame on <canvas>).
  const bool needRender =
      !this->hasRenderedViewport_ || this->viewportDirty_ ||
      this->viewportSettleFrames_ > 0;
  if (!needRender)
  {
    this->prevTickRendered_ = false;
    return;
  }

  // 5. Cap interactive viewport rendering to ~60 FPS on 120 Hz ProMotion /
  //    high-refresh displays (13.5 ms skips every other 8.33 ms tick on 120 Hz
  //    without ever dropping 14-17 ms ticks on 60 Hz displays).
  constexpr double kMinViewportIntervalMs = 13.5;
  if (this->hasRenderedViewport_)
  {
    const double sinceLastMs =
        std::chrono::duration<double, std::milli>(
            now - this->lastViewportRenderTime_).count();
    if (sinceLastMs < kMinViewportIntervalMs)
      return;
  }

  // 6. Render main viewport directly to HTML <canvas> WebGL2 SwapChain.
  this->engine_->SetCameraWorldPose(*this->mainView_, this->orbit_.ComputeGzPose());
  this->RenderMainViewport();

  if (!hadAssetWork && this->hasRenderedViewport_ && this->prevTickRendered_)
  {
    const double dtMs =
        std::chrono::duration<double, std::milli>(
            now - this->lastViewportRenderTime_).count();
    if (dtMs > 0.1 && dtMs < 200.0)
      this->emaFrameMs_ = this->emaFrameMs_ * 0.9 + dtMs * 0.1;
  }
  this->lastViewportRenderTime_ = now;
  this->hasRenderedViewport_ = true;
  this->prevTickRendered_ = true;
  this->renderedFrames_ += 1;
  this->viewportDirty_ = false;
  if (this->viewportSettleFrames_ > 0)
    this->viewportSettleFrames_ -= 1;
}

void FilamentWebApp::SyncCanvasSize()
{
  uint32_t cw = 0, ch = 0;
  if (js_get_canvas_backing_size(this->canvasSelector_.c_str(), &cw, &ch) &&
      cw > 0 && ch > 0)
  {
    // Respect live canvas backing store dimensions (DPR-scaled by FilamentWasmScene)
  }
  else if (this->explicitWidth_ > 0 && this->explicitHeight_ > 0)
  {
    cw = this->explicitWidth_;
    ch = this->explicitHeight_;
  }
  else
  {
    cw = this->viewportWidth_;
    ch = this->viewportHeight_;
  }

  cw = std::clamp(cw, 16u, 4096u);
  ch = std::clamp(ch, 16u, 4096u);
  if (cw != this->viewportWidth_ || ch != this->viewportHeight_)
  {
    this->viewportWidth_ = cw;
    this->viewportHeight_ = ch;
    if (this->engine_ && this->mainView_)
    {
      this->engine_->ConfigureCameraView(
          *this->mainView_, this->viewportWidth_, this->viewportHeight_,
          this->orbit_.hfov, 0.05, 1000.0, false, 0xFFFFFFFFu,
          false, false, false);
    }
    this->MarkViewportDirty(3);
  }
}

void FilamentWebApp::RenderMainViewport()
{
  if (!this->engine_ || !this->mainView_)
    return;
  if (!this->engine_->BeginFrame())
    return;
  this->engine_->RenderColorViewToSwapChain(*this->mainView_);
  this->engine_->EndFrame();
}

// ============================================================================
// Live Settings, Camera & Interactive JS API
// ============================================================================

void FilamentWebApp::SetEnvMap(const std::string &_url)
{
  std::string trimmed = _url;
  while (!trimmed.empty() && std::isspace(static_cast<unsigned char>(trimmed.front())))
    trimmed.erase(trimmed.begin());
  while (!trimmed.empty() && std::isspace(static_cast<unsigned char>(trimmed.back())))
    trimmed.pop_back();

  const std::string low = ToLowerStr(trimmed);
  if (trimmed.empty() || low == "none" || low == "off")
  {
    this->requestedEnvMapUrl_.clear();
    if (this->engine_)
    {
      this->engine_->ClearEnvironmentHdr();
      this->engine_->SetSkyEnabled(false);
    }
    this->MarkViewportDirty(3);
    return;
  }

  this->requestedEnvMapUrl_ = trimmed;
  if (this->engine_ && this->engine_->HasHdrSource() &&
      this->engine_->LoadedHdrPath() == trimmed)
  {
    this->engine_->SetSkyEnabled(!this->sceneHasSkyConfig_ || this->sceneSkyEnabled_);
    this->MarkViewportDirty(3);
    return;
  }
  this->RequestFetchHdr(trimmed);
}

void FilamentWebApp::SetQualityTier(const std::string &_tier)
{
  if (!this->engine_)
    return;
  this->engine_->SetQualityTier(ParseQualityTier(_tier));
  this->MarkViewportDirty(3);
}

void FilamentWebApp::SetFeature(uint32_t _mask, uint32_t _values)
{
  if (!this->engine_)
    return;
  this->engine_->ApplyFeatureMask(_mask, _values);
  this->MarkViewportDirty(3);
}

void FilamentWebApp::SetExposureEv(float _ev100)
{
  if (!this->engine_)
    return;
  this->engine_->SetExposureEv(_ev100);
  this->MarkViewportDirty(2);
}

void FilamentWebApp::SetIblIntensity(float _lux)
{
  if (!this->engine_)
    return;
  this->engine_->SetIblIntensityLux(_lux);
  this->MarkViewportDirty(2);
}

void FilamentWebApp::ResetDefaults()
{
  if (!this->engine_)
    return;
  this->engine_->ResetQualityDefaults();
  this->MarkViewportDirty(3);
}

void FilamentWebApp::SetCameraPose(
    double _px, double _py, double _pz,
    double _qx, double _qy, double _qz, double _qw)
{
  gz::math::Quaterniond q(_qw, _qx, _qy, _qz);
  const double n2 =
      q.W() * q.W() + q.X() * q.X() + q.Y() * q.Y() + q.Z() * q.Z();
  if (n2 > 1e-12)
    q.Normalize();
  else
    q = gz::math::Quaterniond::Identity;
  this->orbit_.SetFromGzPose(gz::math::Pose3d(_px, _py, _pz, q.W(), q.X(), q.Y(), q.Z()));
  if (this->engine_ && this->mainView_)
    this->engine_->SetCameraWorldPose(*this->mainView_, this->orbit_.ComputeGzPose());
  this->MarkViewportDirty(2);
}

void FilamentWebApp::OrbitPanZoom(uint32_t _mode, float _dx, float _dy)
{
  this->orbit_.ApplyOrbitPanZoom(_mode, _dx, _dy);
  if (this->engine_ && this->mainView_)
    this->engine_->SetCameraWorldPose(*this->mainView_, this->orbit_.ComputeGzPose());
  this->MarkViewportDirty(2);
}

void FilamentWebApp::ResetCamera()
{
  this->orbit_.Reset();
  if (this->engine_ && this->mainView_)
    this->engine_->SetCameraWorldPose(*this->mainView_, this->orbit_.ComputeGzPose());
  this->MarkViewportDirty(2);
}

void FilamentWebApp::SetViewportSize(uint32_t _width, uint32_t _height)
{
  if (_width == 0 || _height == 0)
    return;
  this->explicitWidth_ = std::clamp(_width, 16u, 4096u);
  this->explicitHeight_ = std::clamp(_height, 16u, 4096u);
  js_set_canvas_backing_size(
      this->canvasSelector_.c_str(), this->explicitWidth_, this->explicitHeight_);
  this->SyncCanvasSize();
  this->MarkViewportDirty(3);
}

void FilamentWebApp::SetSelectedEntity(uint64_t _entityId)
{
  if (this->selectedEntityId_ == _entityId)
    return;
  this->selectedEntityId_ = _entityId;
  this->selectionOverlayDirty_ = true;
  if (_entityId == 0 && this->engine_ && this->selectionOverlay_)
  {
    this->engine_->DestroyDynamicGeom(this->selectionOverlay_);
    this->lastSelectionEntityId_ = 0;
    this->lastSelectionAabb_ = fsrv::BvhAabb{};
  }
  this->MarkViewportDirty(2);
}

void FilamentWebApp::ClearSelection()
{
  this->SetSelectedEntity(0);
}

void FilamentWebApp::SetForceArrow(
    bool _visible,
    float _sx, float _sy, float _sz,
    float _ex, float _ey, float _ez)
{
  this->forceArrowVisible_ = _visible;
  this->forceStartGz_.Set(_sx, _sy, _sz);
  this->forceEndGz_.Set(_ex, _ey, _ez);
  this->forceArrowDirty_ = true;
  this->MarkViewportDirty(2);
}

void FilamentWebApp::SetTransformGizmo(
    uint32_t _mode, bool _visible,
    float _px, float _py, float _pz,
    float _qx, float _qy, float _qz, float _qw,
    float _scale, uint32_t _activeAxis)
{
  const bool effVis = _visible && (_mode == 1u || _mode == 2u);
  const float effScale =
      (std::isfinite(_scale) && _scale > 0.0f)
          ? std::clamp(_scale, 0.05f, 500.0f)
          : 1.0f;

  gz::math::Quaterniond q(
      std::isfinite(_qw) ? _qw : 1.0,
      std::isfinite(_qx) ? _qx : 0.0,
      std::isfinite(_qy) ? _qy : 0.0,
      std::isfinite(_qz) ? _qz : 0.0);
  const double qn2 =
      q.W() * q.W() + q.X() * q.X() + q.Y() * q.Y() + q.Z() * q.Z();
  if (qn2 > 1e-12)
    q.Normalize();
  else
    q = gz::math::Quaterniond::Identity;

  const gz::math::Pose3d pose(
      std::isfinite(_px) ? static_cast<double>(_px) : 0.0,
      std::isfinite(_py) ? static_cast<double>(_py) : 0.0,
      std::isfinite(_pz) ? static_cast<double>(_pz) : 0.0,
      q.W(), q.X(), q.Y(), q.Z());

  if (!effVis && !this->gizmoVisible_)
    return;

  if (effVis == this->gizmoVisible_ &&
      _mode == this->gizmoMode_ &&
      _activeAxis == this->gizmoActiveAxis_ &&
      std::abs(effScale - this->gizmoScale_) < 1e-4f &&
      PoseNearlyEqual(pose, this->gizmoPose_))
  {
    return;
  }

  this->gizmoMode_ = effVis ? _mode : 0u;
  this->gizmoVisible_ = effVis;
  this->gizmoPose_ = pose;
  this->gizmoScale_ = effScale;
  this->gizmoActiveAxis_ = _activeAxis;
  this->gizmoDirty_ = true;
  this->MarkViewportDirty(2);
}

std::string FilamentWebApp::GetEntityPoseJson(uint64_t _entityId)
{
  char buf[512];
  auto notFound = [&]() -> std::string {
    std::snprintf(
        buf, sizeof(buf),
        "{\"found\":false,\"entity_id\":%llu,\"name\":\"\","
        "\"pos\":[0,0,0],\"quat\":[0,0,0,1],"
        "\"aabb_min\":[0,0,0],\"aabb_max\":[0,0,0],\"radius\":0.5}",
        static_cast<unsigned long long>(_entityId));
    return std::string(buf);
  };

  auto *world = this->FindNamespace("world");
  if (!world || _entityId == 0)
    return notFound();

  std::unordered_set<uint64_t> matchedRoots;
  for (const auto &[nid, rec] : world->nodes)
  {
    if (this->ComputeEffectiveNodeState(*world, rec).isGuiOnly)
      continue;
    if (rec.spec.entity_id == _entityId)
      matchedRoots.insert(nid);
  }
  if (matchedRoots.empty())
  {
    if (auto nit = world->nodes.find(_entityId);
        nit != world->nodes.end() &&
        !this->ComputeEffectiveNodeState(*world, nit->second).isGuiOnly)
    {
      matchedRoots.insert(_entityId);
    }
  }
  if (matchedRoots.empty())
    return notFound();

  // Pick the topmost non-visual (model/link) node in the matched set, falling
  // back to the lowest node_id if only visual nodes match.
  uint64_t rootNodeId = 0;
  bool rootIsTopmost = false;
  bool rootIsNonVisual = false;
  for (uint64_t nid : matchedRoots)
  {
    const auto &rec = world->nodes.at(nid);
    const bool topmost = (matchedRoots.count(rec.spec.parent_id) == 0);
    const bool nonVis = !rec.spec.is_visual;
    const bool better =
        (rootNodeId == 0) ||
        (topmost != rootIsTopmost ? topmost :
         (nonVis != rootIsNonVisual ? nonVis : (nid < rootNodeId)));
    if (better)
    {
      rootNodeId = nid;
      rootIsTopmost = topmost;
      rootIsNonVisual = nonVis;
    }
  }

  const auto &rootRec = world->nodes.at(rootNodeId);
  const gz::math::Pose3d wp = this->ComputeNodeWorldPose(*world, rootNodeId);

  fsrv::BvhAabb agg;
  for (const auto &[nid, rec] : world->nodes)
  {
    if (this->ComputeEffectiveNodeState(*world, rec).isGuiOnly)
      continue;
    if (!rec.visual || !rec.visual->unscaledLocalAabb.Valid())
      continue;
    bool belong = (matchedRoots.count(nid) > 0);
    if (!belong)
    {
      uint64_t cur = rec.spec.parent_id;
      int guard = 0;
      while (cur != 0 && guard++ < 64)
      {
        if (matchedRoots.count(cur) > 0)
        {
          belong = true;
          break;
        }
        auto pit = world->nodes.find(cur);
        if (pit == world->nodes.end())
          break;
        cur = pit->second.spec.parent_id;
      }
    }
    if (!belong)
      continue;

    const fsrv::BvhAabb &ub = rec.visual->unscaledLocalAabb;
    const auto wm = this->ComputeNodeWorldMatrix(*world, nid);
    const double xs[2] = {ub.bmin.x, ub.bmax.x};
    const double ys[2] = {ub.bmin.y, ub.bmax.y};
    const double zs[2] = {ub.bmin.z, ub.bmax.z};
    for (int ix = 0; ix < 2; ++ix)
      for (int iy = 0; iy < 2; ++iy)
        for (int iz = 0; iz < 2; ++iz)
        {
          const gz::math::Vector3d wc = wm * gz::math::Vector3d(xs[ix], ys[iy], zs[iz]);
          agg.Expand({static_cast<float>(wc.X()), static_cast<float>(wc.Y()),
                      static_cast<float>(wc.Z())});
        }
  }

  double aMin[3] = {wp.Pos().X() - 0.5, wp.Pos().Y() - 0.5, wp.Pos().Z() - 0.5};
  double aMax[3] = {wp.Pos().X() + 0.5, wp.Pos().Y() + 0.5, wp.Pos().Z() + 0.5};
  double radius = 0.5;
  if (agg.Valid())
  {
    aMin[0] = agg.bmin.x; aMin[1] = agg.bmin.y; aMin[2] = agg.bmin.z;
    aMax[0] = agg.bmax.x; aMax[1] = agg.bmax.y; aMax[2] = agg.bmax.z;
    const double hx = 0.5 * (aMax[0] - aMin[0]);
    const double hy = 0.5 * (aMax[1] - aMin[1]);
    const double hz = 0.5 * (aMax[2] - aMin[2]);
    radius = std::max(0.15, std::sqrt(hx * hx + hy * hy + hz * hz));
  }

  std::snprintf(
      buf, sizeof(buf),
      "{\"found\":true,\"entity_id\":%llu,\"name\":%s,"
      "\"pos\":[%.6f,%.6f,%.6f],\"quat\":[%.6f,%.6f,%.6f,%.6f],"
      "\"aabb_min\":[%.6f,%.6f,%.6f],\"aabb_max\":[%.6f,%.6f,%.6f],"
      "\"radius\":%.6f}",
      static_cast<unsigned long long>(_entityId),
      JsonEscape(rootRec.spec.name).c_str(),
      CleanNum(wp.Pos().X()), CleanNum(wp.Pos().Y()), CleanNum(wp.Pos().Z()),
      CleanNum(wp.Rot().X()), CleanNum(wp.Rot().Y()), CleanNum(wp.Rot().Z()),
      CleanNum(wp.Rot().W()),
      CleanNum(aMin[0]), CleanNum(aMin[1]), CleanNum(aMin[2]),
      CleanNum(aMax[0]), CleanNum(aMax[1]), CleanNum(aMax[2]),
      CleanNum(radius));
  return std::string(buf);
}

std::string FilamentWebApp::RayPickJson(float _u, float _v)
{
  this->EnsureTlasBuilt();

  const gz::math::Pose3d camPose = this->orbit_.ComputeGzPose();
  fsrv::BvhVec3 rayO, rayD;
  CameraUvToGzRay(
      camPose, this->orbit_.hfov, this->viewportWidth_, this->viewportHeight_,
      std::clamp(_u, 0.0f, 1.0f), std::clamp(_v, 0.0f, 1.0f), rayO, rayD);

  // Exclude GUI-only bit 0 overlays (matching Bevy wasm_api.rs)
  constexpr uint32_t kSelectableMask = 0xFFFFFFFEu;
  const fsrv::RayHit hit = this->tlas_.TraceRay(
      rayO, rayD, 1e-3f, 10000.0f, kSelectableMask);

  bool didHit = hit.hit;
  uint64_t entityId = hit.entityId;
  uint64_t visualId = hit.nodeId;
  std::string name = hit.visualName;
  double hp[3] = {hit.position.x, hit.position.y, hit.position.z};
  double hn[3] = {hit.normal.x, hit.normal.y, hit.normal.z};
  double dist = hit.t;

  // Fallback to SceneMeta AABB test if BVH missed (e.g. glTF still streaming)
  if (!didHit)
  {
    const auto meta = this->BuildSceneMetaReply();
    const fsrv::BvhVec3 invDir{
        std::abs(rayD.x) < 1e-12f ? 1e12f : 1.0f / rayD.x,
        std::abs(rayD.y) < 1e-12f ? 1e12f : 1.0f / rayD.y,
        std::abs(rayD.z) < 1e-12f ? 1e12f : 1.0f / rayD.z};
    float bestT = std::numeric_limits<float>::infinity();
    for (const auto &e : meta.entries)
    {
      if (!e.is_visual || e.is_light)
        continue;
      fsrv::BvhAabb box{
          {static_cast<float>(e.aabb_min.x), static_cast<float>(e.aabb_min.y),
           static_cast<float>(e.aabb_min.z)},
          {static_cast<float>(e.aabb_max.x), static_cast<float>(e.aabb_max.y),
           static_cast<float>(e.aabb_max.z)}};
      if (!box.Valid())
        continue;
      const fsrv::BvhVec3 ext = box.bmax - box.bmin;
      if (fsrv::Dot(ext, ext) < 1e-8f)
        continue;
      const float t = box.Intersect(rayO, invDir, 1e-3f, bestT);
      if (t < bestT)
      {
        bestT = t;
        didHit = true;
        entityId = e.entity_id;
        visualId = e.visual_id;
        name = e.name;
        hp[0] = rayO.x + rayD.x * t;
        hp[1] = rayO.y + rayD.y * t;
        hp[2] = rayO.z + rayD.z * t;
        const fsrv::BvhVec3 n = fsrv::Normalize(-rayD);
        hn[0] = n.x; hn[1] = n.y; hn[2] = n.z;
        dist = t;
      }
    }
  }

  if (!didHit)
  {
    return "{\"hit\":false,\"entity_id\":0,\"visual_id\":0,\"name\":\"\","
           "\"hit_pos\":[0,0,0],\"hit_normal\":[0,0,1],\"distance\":0}";
  }

  char buf[512];
  std::snprintf(
      buf, sizeof(buf),
      "{\"hit\":true,\"entity_id\":%llu,\"visual_id\":%llu,\"name\":%s,"
      "\"hit_pos\":[%.6f,%.6f,%.6f],\"hit_normal\":[%.6f,%.6f,%.6f],\"distance\":%.6f}",
      static_cast<unsigned long long>(entityId),
      static_cast<unsigned long long>(visualId),
      JsonEscape(name).c_str(),
      CleanNum(hp[0]), CleanNum(hp[1]), CleanNum(hp[2]),
      CleanNum(hn[0]), CleanNum(hn[1]), CleanNum(hn[2]),
      CleanNum(dist));
  return std::string(buf);
}

std::string FilamentWebApp::UnprojectDragPointJson(
    float _u, float _v, float _ax, float _ay, float _az)
{
  const gz::math::Pose3d camPose = this->orbit_.ComputeGzPose();
  fsrv::BvhVec3 rayO, rayD;
  CameraUvToGzRay(
      camPose, this->orbit_.hfov, this->viewportWidth_, this->viewportHeight_,
      std::clamp(_u, 0.0f, 1.0f), std::clamp(_v, 0.0f, 1.0f), rayO, rayD);

  const gz::math::Vector3d fwd =
      camPose.Rot().RotateVector(gz::math::Vector3d::UnitX).Normalized();
  const fsrv::BvhVec3 planeN{
      static_cast<float>(fwd.X()),
      static_cast<float>(fwd.Y()),
      static_cast<float>(fwd.Z())};
  const fsrv::BvhVec3 anchor{_ax, _ay, _az};
  const float denom = fsrv::Dot(rayD, planeN);
  char buf[256];
  if (std::abs(denom) < 1e-6f)
  {
    std::snprintf(
        buf, sizeof(buf), "{\"ok\":false,\"pos\":[%.6f,%.6f,%.6f]}",
        CleanNum(_ax), CleanNum(_ay), CleanNum(_az));
    return std::string(buf);
  }
  const float t = fsrv::Dot(anchor - rayO, planeN) / denom;
  if (!std::isfinite(t) || t <= 0.0f || t > 10000.0f)
  {
    std::snprintf(
        buf, sizeof(buf), "{\"ok\":false,\"pos\":[%.6f,%.6f,%.6f]}",
        CleanNum(_ax), CleanNum(_ay), CleanNum(_az));
    return std::string(buf);
  }
  const fsrv::BvhVec3 p = rayO + rayD * t;
  std::snprintf(
      buf, sizeof(buf), "{\"ok\":true,\"pos\":[%.6f,%.6f,%.6f]}",
      CleanNum(p.x), CleanNum(p.y), CleanNum(p.z));
  return std::string(buf);
}

std::string FilamentWebApp::GetRendererSettingsJson()
{
  if (!this->engine_)
  {
    return "{\"backend\":\"Filament (WebGL2)\",\"tier\":\"medium\",\"tier_code\":1,"
           "\"feature_flags\":0,\"supported_features\":0,\"exposure_ev\":9.7,"
           "\"ibl_intensity\":450.0,\"env_map_url\":\"\",\"gi_enabled\":false}";
  }
  const auto &qs = this->engine_->QualityState();
  const std::string envUrl =
      this->engine_->HasHdrSource() ? this->engine_->LoadedHdrPath()
                                    : this->requestedEnvMapUrl_;
  char buf[512];
  std::snprintf(
      buf, sizeof(buf),
      "{\"backend\":%s,\"tier\":%s,\"tier_code\":%u,\"feature_flags\":%u,"
      "\"supported_features\":%u,\"exposure_ev\":%.3f,\"ibl_intensity\":%.1f,"
      "\"env_map_url\":%s,\"gi_enabled\":false}",
      JsonEscape(this->engine_->BackendDisplayName()).c_str(),
      JsonEscape(QualityTierName(qs.tier)).c_str(),
      static_cast<unsigned>(qs.tier),
      static_cast<unsigned>(qs.enabledFeatures),
      static_cast<unsigned>(qs.supportedFeatures),
      CleanNum(qs.exposureEv),
      CleanNum(qs.iblIntensityLux),
      JsonEscape(envUrl).c_str());
  return std::string(buf);
}

std::string FilamentWebApp::GetLiveStatsJson()
{
  size_t visualCount = 0;
  size_t meshCount = 0;
  size_t lightCount = 0;
  size_t nodeCount = 0;
  for (const auto &[name, ns] : this->namespaces_)
  {
    nodeCount += ns.nodes.size();
    lightCount += ns.lights.size();
    for (const auto &[nid, rec] : ns.nodes)
    {
      if (rec.isGuiOverlay)
        continue;
      if (rec.spec.is_visual)
        ++visualCount;
      if (rec.visual && !rec.visual->renderableEntities.empty())
        ++meshCount;
    }
  }
  const double fps =
      (this->emaFrameMs_ > 0.05) ? (1000.0 / this->emaFrameMs_) : 60.0;
  const bool sabReady = (js_sab_control_is_ready() != 0);
  const std::string backend =
      this->engine_ ? this->engine_->BackendDisplayName() : "Filament (WebGL2)";
  const char *tier =
      this->engine_ ? QualityTierName(this->engine_->QualityState().tier) : "medium";

  const size_t pendingAssets =
      this->inflightById_.size() + this->completedFetches_.size();
  const bool viewportIdle =
      this->hasRenderedViewport_ && !this->viewportDirty_ &&
      this->viewportSettleFrames_ <= 0;
  char buf[576];
  std::snprintf(
      buf, sizeof(buf),
      "{\"fps\":%.1f,\"frame_ms\":%.2f,\"visual_count\":%zu,\"mesh_count\":%zu,"
      "\"light_count\":%zu,\"node_count\":%zu,\"ws_connected\":%s,\"backend\":%s,"
      "\"tier\":%s,\"width\":%u,\"height\":%u,\"deltas_received\":%llu,"
      "\"pending_assets\":%zu,\"rendered_frames\":%llu,\"viewport_idle\":%s}",
      CleanNum(fps),
      CleanNum(this->emaFrameMs_),
      visualCount,
      meshCount,
      lightCount,
      nodeCount,
      sabReady ? "true" : "false",
      JsonEscape(backend).c_str(),
      JsonEscape(tier).c_str(),
      static_cast<unsigned>(this->viewportWidth_),
      static_cast<unsigned>(this->viewportHeight_),
      static_cast<unsigned long long>(this->deltasReceived_),
      pendingAssets,
      static_cast<unsigned long long>(this->renderedFrames_),
      viewportIdle ? "true" : "false");
  return std::string(buf);
}

std::string FilamentWebApp::GetSensorStatsJson()
{
  size_t sensorCount = 0;
  for (const auto &[name, ns] : this->namespaces_)
  {
    for (const auto &[sid, srec] : ns.sensors)
    {
      if (srec && !srec->spec.is_viewport)
        ++sensorCount;
    }
  }
  char buf[256];
  std::snprintf(
      buf, sizeof(buf),
      "{\"sensor_count\":%zu,\"sensor_frames\":%llu,\"last_batch_seq\":%llu,"
      "\"sab_mode\":%s,\"sab_sensor_pool_ready\":%s}",
      sensorCount,
      static_cast<unsigned long long>(this->sensorFrames_),
      static_cast<unsigned long long>(this->lastBatchSeq_),
      js_sab_control_is_ready() ? "true" : "false",
      this->sensorPool_.IsReady() ? "true" : "false");
  return std::string(buf);
}

std::string FilamentWebApp::GetSceneEntitiesJson()
{
  const auto meta = this->BuildSceneMetaReply();
  std::string out;
  out.reserve(meta.entries.size() * 192u + 2u);
  out.push_back('[');
  bool first = true;
  char buf[512];
  for (const auto &e : meta.entries)
  {
    if (e.is_light)
      continue;
    if (!first)
      out.push_back(',');
    first = false;
    std::snprintf(
        buf, sizeof(buf),
        "{\"entity_id\":%llu,\"visual_id\":%llu,\"node_id\":%llu,\"parent_id\":%llu,"
        "\"name\":%s,\"is_visual\":%s,"
        "\"world_pose\":[%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f],"
        "\"aabb_min\":[%.6f,%.6f,%.6f],\"aabb_max\":[%.6f,%.6f,%.6f]}",
        static_cast<unsigned long long>(e.entity_id),
        static_cast<unsigned long long>(e.visual_id),
        static_cast<unsigned long long>(e.visual_id),
        static_cast<unsigned long long>(e.parent_id),
        JsonEscape(e.name).c_str(),
        e.is_visual ? "true" : "false",
        CleanNum(e.world_pose.px), CleanNum(e.world_pose.py), CleanNum(e.world_pose.pz),
        CleanNum(e.world_pose.qx), CleanNum(e.world_pose.qy), CleanNum(e.world_pose.qz),
        CleanNum(e.world_pose.qw),
        CleanNum(e.aabb_min.x), CleanNum(e.aabb_min.y), CleanNum(e.aabb_min.z),
        CleanNum(e.aabb_max.x), CleanNum(e.aabb_max.y), CleanNum(e.aabb_max.z));
    out += buf;
  }
  out.push_back(']');
  return out;
}

std::string FilamentWebApp::GetCameraPoseJson()
{
  const gz::math::Pose3d p = this->orbit_.ComputeGzPose();
  const uint32_t w = std::max(1u, this->viewportWidth_);
  const uint32_t h = std::max(1u, this->viewportHeight_);
  const double aspect = static_cast<double>(w) / static_cast<double>(h);
  char buf[256];
  std::snprintf(
      buf, sizeof(buf),
      "{\"pos\":[%.6f,%.6f,%.6f],\"quat\":[%.6f,%.6f,%.6f,%.6f],"
      "\"hfov_rad\":%.6f,\"aspect\":%.6f,\"width\":%u,\"height\":%u}",
      CleanNum(p.Pos().X()), CleanNum(p.Pos().Y()), CleanNum(p.Pos().Z()),
      CleanNum(p.Rot().X()), CleanNum(p.Rot().Y()), CleanNum(p.Rot().Z()),
      CleanNum(p.Rot().W()),
      CleanNum(this->orbit_.hfov),
      CleanNum(aspect),
      static_cast<unsigned>(w),
      static_cast<unsigned>(h));
  return std::string(buf);
}

// ============================================================================
// Selection Wireframe & Force Arrow Overlays
// ============================================================================

void FilamentWebApp::UpdateSelectionOverlay()
{
  if (!this->engine_)
    return;
  if (this->selectedEntityId_ == 0)
  {
    this->selectionOverlayDirty_ = false;
    if (this->selectionOverlay_)
    {
      this->engine_->DestroyDynamicGeom(this->selectionOverlay_);
      this->lastSelectionEntityId_ = 0;
      this->lastSelectionAabb_ = fsrv::BvhAabb{};
      this->MarkViewportDirty(2);
    }
    return;
  }

  if (!this->selectionOverlayDirty_ && this->selectionOverlay_ &&
      this->lastSelectionEntityId_ == this->selectedEntityId_)
  {
    return;
  }
  this->selectionOverlayDirty_ = false;

  auto *world = this->FindNamespace("world");
  if (!world)
    return;

  fsrv::BvhAabb agg;
  std::unordered_set<uint64_t> matchedRoots;
  for (const auto &[nid, rec] : world->nodes)
  {
    if (rec.spec.entity_id == this->selectedEntityId_ ||
        nid == this->selectedEntityId_ ||
        this->ResolveEffectiveEntityId(*world, nid) == this->selectedEntityId_)
    {
      matchedRoots.insert(nid);
    }
  }
  for (const auto &[nid, rec] : world->nodes)
  {
    if (this->ComputeEffectiveNodeState(*world, rec).isGuiOnly)
      continue;
    if (!rec.visual || !rec.visual->unscaledLocalAabb.Valid())
      continue;
    bool belong = (matchedRoots.count(nid) > 0);
    if (!belong)
    {
      uint64_t cur = rec.spec.parent_id;
      int guard = 0;
      while (cur != 0 && guard++ < 64)
      {
        if (matchedRoots.count(cur) > 0)
        {
          belong = true;
          break;
        }
        auto pit = world->nodes.find(cur);
        if (pit == world->nodes.end())
          break;
        cur = pit->second.spec.parent_id;
      }
    }
    if (!belong)
      continue;
    const fsrv::BvhAabb &ub = rec.visual->unscaledLocalAabb;
    const auto wm = this->ComputeNodeWorldMatrix(*world, nid);
    const double xs[2] = {ub.bmin.x, ub.bmax.x};
    const double ys[2] = {ub.bmin.y, ub.bmax.y};
    const double zs[2] = {ub.bmin.z, ub.bmax.z};
    for (int ix = 0; ix < 2; ++ix)
      for (int iy = 0; iy < 2; ++iy)
        for (int iz = 0; iz < 2; ++iz)
        {
          const gz::math::Vector3d wc = wm * gz::math::Vector3d(xs[ix], ys[iy], zs[iz]);
          agg.Expand({static_cast<float>(wc.X()), static_cast<float>(wc.Y()),
                      static_cast<float>(wc.Z())});
        }
  }

  if (!agg.Valid())
  {
    if (this->selectionOverlay_)
    {
      this->engine_->DestroyDynamicGeom(this->selectionOverlay_);
      this->lastSelectionEntityId_ = 0;
      this->lastSelectionAabb_ = fsrv::BvhAabb{};
      this->MarkViewportDirty(2);
    }
    return;
  }

  if (this->selectionOverlay_ &&
      this->lastSelectionEntityId_ == this->selectedEntityId_ &&
      this->lastSelectionAabb_.Valid() &&
      std::abs(agg.bmin.x - this->lastSelectionAabb_.bmin.x) < 1e-4f &&
      std::abs(agg.bmin.y - this->lastSelectionAabb_.bmin.y) < 1e-4f &&
      std::abs(agg.bmin.z - this->lastSelectionAabb_.bmin.z) < 1e-4f &&
      std::abs(agg.bmax.x - this->lastSelectionAabb_.bmax.x) < 1e-4f &&
      std::abs(agg.bmax.y - this->lastSelectionAabb_.bmax.y) < 1e-4f &&
      std::abs(agg.bmax.z - this->lastSelectionAabb_.bmax.z) < 1e-4f)
  {
    return;
  }

  const fsrv::BvhVec3 pad{0.008f, 0.008f, 0.008f};
  const fsrv::BvhVec3 mn = agg.bmin - pad;
  const fsrv::BvhVec3 mx = agg.bmax + pad;
  const fsrv::BvhVec3 c[8] = {
      {mn.x, mn.y, mn.z}, {mx.x, mn.y, mn.z}, {mx.x, mx.y, mn.z}, {mn.x, mx.y, mn.z},
      {mn.x, mn.y, mx.z}, {mx.x, mn.y, mx.z}, {mx.x, mx.y, mx.z}, {mn.x, mx.y, mx.z}};
  static constexpr int kEdges[12][2] = {
      {0, 1}, {1, 2}, {2, 3}, {3, 0},
      {4, 5}, {5, 6}, {6, 7}, {7, 4},
      {0, 4}, {1, 5}, {2, 6}, {3, 7}};

  const fsrv::BvhVec3 ext = mx - mn;
  const float diag = std::sqrt(fsrv::Dot(ext, ext));
  const float halfW = std::clamp(diag * 0.0045f, 0.004f, 0.02f);

  proto::DynamicGeometryUpsert dg;
  dg.geom_id = 0xFFFFFF01ull;
  dg.prim_type = proto::DynamicPrimType::Triangles;
  dg.positions.reserve(12u * 24u * 3u);
  dg.colors.reserve(12u * 24u * 4u);

  auto pushTri = [&](const fsrv::BvhVec3 &p0, const fsrv::BvhVec3 &p1,
                     const fsrv::BvhVec3 &p2) {
    const fsrv::BvhVec3 pts[3] = {p0, p1, p2};
    for (int k = 0; k < 3; ++k)
    {
      dg.positions.push_back(pts[k].x);
      dg.positions.push_back(pts[k].y);
      dg.positions.push_back(pts[k].z);
      dg.colors.push_back(0.22f);
      dg.colors.push_back(0.92f);
      dg.colors.push_back(1.0f);
      dg.colors.push_back(0.95f);
    }
  };

  for (int e = 0; e < 12; ++e)
  {
    const fsrv::BvhVec3 a = c[kEdges[e][0]];
    const fsrv::BvhVec3 b = c[kEdges[e][1]];
    const fsrv::BvhVec3 d = b - a;
    const float len = std::sqrt(fsrv::Dot(d, d));
    if (len < 1e-6f)
      continue;
    const fsrv::BvhVec3 dir = d * (1.0f / len);
    const fsrv::BvhVec3 refUp =
        (std::abs(dir.z) < 0.9f) ? fsrv::BvhVec3{0, 0, 1} : fsrv::BvhVec3{1, 0, 0};
    const fsrv::BvhVec3 u = fsrv::Normalize(fsrv::Cross(dir, refUp)) * halfW;
    const fsrv::BvhVec3 v = fsrv::Normalize(fsrv::Cross(dir, u)) * halfW;
    const fsrv::BvhVec3 a0 = a - dir * halfW;
    const fsrv::BvhVec3 b0 = b + dir * halfW;
    const fsrv::BvhVec3 ra[4] = {a0 - u - v, a0 + u - v, a0 + u + v, a0 - u + v};
    const fsrv::BvhVec3 rb[4] = {b0 - u - v, b0 + u - v, b0 + u + v, b0 - u + v};
    for (int s = 0; s < 4; ++s)
    {
      const int n = (s + 1) % 4;
      pushTri(ra[s], ra[n], rb[n]);
      pushTri(ra[s], rb[n], rb[s]);
    }
  }

  this->selectionOverlay_ = this->engine_->CreateOrUpdateDynamicGeom(
      std::move(this->selectionOverlay_), ::utils::Entity{}, dg, nullptr,
      /*depthCheckEnabled=*/false, /*visible=*/true, /*visFlags=*/0x1u);
  this->lastSelectionEntityId_ = this->selectedEntityId_;
  this->lastSelectionAabb_ = agg;
  this->MarkViewportDirty(2);
}

void FilamentWebApp::UpdateForceArrowOverlay()
{
  if (!this->engine_ || !this->forceArrowDirty_)
    return;
  this->forceArrowDirty_ = false;

  const gz::math::Vector3d delta = this->forceEndGz_ - this->forceStartGz_;
  const double len = delta.Length();
  if (!this->forceArrowVisible_ || !std::isfinite(len) || len < 1e-4)
  {
    if (this->forceArrowOverlay_)
    {
      this->engine_->DestroyDynamicGeom(this->forceArrowOverlay_);
      this->MarkViewportDirty(2);
    }
    return;
  }

  const fsrv::BvhVec3 start{
      static_cast<float>(this->forceStartGz_.X()),
      static_cast<float>(this->forceStartGz_.Y()),
      static_cast<float>(this->forceStartGz_.Z())};
  const fsrv::BvhVec3 end{
      static_cast<float>(this->forceEndGz_.X()),
      static_cast<float>(this->forceEndGz_.Y()),
      static_cast<float>(this->forceEndGz_.Z())};
  const float fLen = static_cast<float>(len);
  const fsrv::BvhVec3 dir = (end - start) * (1.0f / fLen);
  const fsrv::BvhVec3 refUp =
      (std::abs(dir.z) < 0.9f) ? fsrv::BvhVec3{0, 0, 1} : fsrv::BvhVec3{1, 0, 0};
  const fsrv::BvhVec3 u = fsrv::Normalize(fsrv::Cross(dir, refUp));
  const fsrv::BvhVec3 v = fsrv::Normalize(fsrv::Cross(dir, u));

  const float headLen = std::min(fLen * 0.6f, std::clamp(fLen * 0.25f, 0.06f, 0.35f));
  const float shaftLen = std::max(0.001f, fLen - headLen);
  const float shaftR = std::clamp(fLen * 0.024f, 0.012f, 0.05f);
  const float headR = shaftR * 2.4f;
  const fsrv::BvhVec3 neck = start + dir * shaftLen;

  proto::DynamicGeometryUpsert dg;
  dg.geom_id = 0xFFFFFF02ull;
  dg.prim_type = proto::DynamicPrimType::Triangles;

  auto pushTri = [&](const fsrv::BvhVec3 &p0, const fsrv::BvhVec3 &p1,
                     const fsrv::BvhVec3 &p2) {
    const fsrv::BvhVec3 pts[3] = {p0, p1, p2};
    for (int k = 0; k < 3; ++k)
    {
      dg.positions.push_back(pts[k].x);
      dg.positions.push_back(pts[k].y);
      dg.positions.push_back(pts[k].z);
      dg.colors.push_back(1.0f);
      dg.colors.push_back(0.14f);
      dg.colors.push_back(0.14f);
      dg.colors.push_back(0.75f);
    }
  };

  constexpr int kSegs = 12;
  for (int i = 0; i < kSegs; ++i)
  {
    const float a0 = (2.0f * static_cast<float>(GZ_PI) * i) / kSegs;
    const float a1 = (2.0f * static_cast<float>(GZ_PI) * (i + 1)) / kSegs;
    const fsrv::BvhVec3 r0 = u * std::cos(a0) + v * std::sin(a0);
    const fsrv::BvhVec3 r1 = u * std::cos(a1) + v * std::sin(a1);

    // Shaft cylinder
    const fsrv::BvhVec3 s0 = start + r0 * shaftR;
    const fsrv::BvhVec3 s1 = start + r1 * shaftR;
    const fsrv::BvhVec3 n0 = neck + r0 * shaftR;
    const fsrv::BvhVec3 n1 = neck + r1 * shaftR;
    pushTri(s0, s1, n1);
    pushTri(s0, n1, n0);

    // Arrowhead cone + base cap
    const fsrv::BvhVec3 h0 = neck + r0 * headR;
    const fsrv::BvhVec3 h1 = neck + r1 * headR;
    pushTri(h0, h1, end);
    pushTri(neck, h1, h0);
  }

  this->forceArrowOverlay_ = this->engine_->CreateOrUpdateDynamicGeom(
      std::move(this->forceArrowOverlay_), ::utils::Entity{}, dg, nullptr,
      /*depthCheckEnabled=*/false, /*visible=*/true, /*visFlags=*/0x1u);
  this->MarkViewportDirty(2);
}

void FilamentWebApp::UpdateTransformGizmoOverlay()
{
  if (!this->engine_ || !this->gizmoDirty_)
    return;
  this->gizmoDirty_ = false;

  if (!this->gizmoVisible_ || (this->gizmoMode_ != 1u && this->gizmoMode_ != 2u))
  {
    if (this->gizmoOverlay_)
    {
      this->engine_->DestroyDynamicGeom(this->gizmoOverlay_);
      this->MarkViewportDirty(2);
    }
    return;
  }

  const float scale = std::clamp(this->gizmoScale_, 0.05f, 500.0f);
  const gz::math::Vector3d origin = this->gizmoPose_.Pos();
  const gz::math::Quaterniond rot = this->gizmoPose_.Rot();

  proto::DynamicGeometryUpsert dg;
  dg.geom_id = 0xFFFFFF03ull;
  dg.prim_type = proto::DynamicPrimType::Triangles;

  auto toWorld = [&](const fsrv::BvhVec3 &_local) -> fsrv::BvhVec3 {
    const gz::math::Vector3d w =
        origin + rot.RotateVector(gz::math::Vector3d(_local.x, _local.y, _local.z));
    return {static_cast<float>(w.X()), static_cast<float>(w.Y()),
            static_cast<float>(w.Z())};
  };

  auto pushTri = [&](const fsrv::BvhVec3 &_lp0,
                     const fsrv::BvhVec3 &_lp1,
                     const fsrv::BvhVec3 &_lp2,
                     const float _rgba[4]) {
    const fsrv::BvhVec3 w0 = toWorld(_lp0);
    const fsrv::BvhVec3 w1 = toWorld(_lp1);
    const fsrv::BvhVec3 w2 = toWorld(_lp2);
    const fsrv::BvhVec3 n = fsrv::Normalize(fsrv::Cross(w1 - w0, w2 - w0));
    const float ndl = std::clamp(n.z * 0.65f + n.x * 0.25f + n.y * 0.15f, -1.0f, 1.0f);
    const float shade = 0.80f + 0.20f * ndl;
    const fsrv::BvhVec3 pts[3] = {w0, w1, w2};
    for (int k = 0; k < 3; ++k)
    {
      dg.positions.push_back(pts[k].x);
      dg.positions.push_back(pts[k].y);
      dg.positions.push_back(pts[k].z);
      dg.colors.push_back(std::clamp(_rgba[0] * shade, 0.0f, 1.0f));
      dg.colors.push_back(std::clamp(_rgba[1] * shade, 0.0f, 1.0f));
      dg.colors.push_back(std::clamp(_rgba[2] * shade, 0.0f, 1.0f));
      dg.colors.push_back(_rgba[3]);
    }
  };

  auto pushOctahedron = [&](float _r, const float _rgba[4]) {
    const fsrv::BvhVec3 px{_r, 0, 0}, nx{-_r, 0, 0};
    const fsrv::BvhVec3 py{0, _r, 0}, ny{0, -_r, 0};
    const fsrv::BvhVec3 pz{0, 0, _r}, nz{0, 0, -_r};
    pushTri(px, py, pz, _rgba);
    pushTri(py, nx, pz, _rgba);
    pushTri(nx, ny, pz, _rgba);
    pushTri(ny, px, pz, _rgba);
    pushTri(py, px, nz, _rgba);
    pushTri(nx, py, nz, _rgba);
    pushTri(ny, nx, nz, _rgba);
    pushTri(px, ny, nz, _rgba);
  };

  // Linear-space RGBA (decoded from vivid sRGB #F03E3E, #2FBF4B, #1C7ED6, #FFD43B)
  // so Filament's linear HDR + AgX output renders rich, saturated gizmo colors.
  static constexpr float kRed[4] = {0.870f, 0.048f, 0.048f, 0.98f};
  static constexpr float kGreen[4] = {0.030f, 0.540f, 0.072f, 0.98f};
  static constexpr float kBlue[4] = {0.015f, 0.220f, 0.720f, 0.98f};
  static constexpr float kYellow[4] = {1.000f, 0.660f, 0.044f, 1.00f};
  static constexpr float kCenter[4] = {0.800f, 0.820f, 0.860f, 0.95f};

  // Draw inactive axes first and highlighted active axis last so painter's
  // order keeps the active yellow handle crisp on top in X-ray mode.
  uint32_t axisOrder[3] = {1u, 2u, 3u};
  if (this->gizmoActiveAxis_ == 1u)
  {
    axisOrder[0] = 2u; axisOrder[1] = 3u; axisOrder[2] = 1u;
  }
  else if (this->gizmoActiveAxis_ == 2u)
  {
    axisOrder[0] = 1u; axisOrder[1] = 3u; axisOrder[2] = 2u;
  }

  auto axisColor = [&](uint32_t _ax) -> const float * {
    if (this->gizmoActiveAxis_ == _ax || this->gizmoActiveAxis_ == 4u)
      return kYellow;
    if (_ax == 1u) return kRed;
    if (_ax == 2u) return kGreen;
    return kBlue;
  };

  if (this->gizmoMode_ == 1u)
  {
    // Translate mode: center handle + 3 RGB X-ray arrows of length `scale`
    const float *centerCol = (this->gizmoActiveAxis_ == 4u) ? kYellow : kCenter;
    pushOctahedron(scale * 0.09f, centerCol);

    constexpr int kSegs = 10;
    for (uint32_t ax : axisOrder)
    {
      const bool active =
          (this->gizmoActiveAxis_ == ax || this->gizmoActiveAxis_ == 4u);
      const float *col = axisColor(ax);
      fsrv::BvhVec3 dir{1, 0, 0}, u{0, 1, 0}, v{0, 0, 1};
      if (ax == 2u)
      {
        dir = {0, 1, 0}; u = {0, 0, 1}; v = {1, 0, 0};
      }
      else if (ax == 3u)
      {
        dir = {0, 0, 1}; u = {1, 0, 0}; v = {0, 1, 0};
      }

      const float rShaft = scale * (active ? 0.036f : 0.026f);
      const float rHead = scale * (active ? 0.092f : 0.072f);
      const fsrv::BvhVec3 start = dir * (scale * 0.07f);
      const fsrv::BvhVec3 neck = dir * (scale * 0.78f);
      const fsrv::BvhVec3 tip = dir * scale;

      for (int i = 0; i < kSegs; ++i)
      {
        const float a0 = (2.0f * static_cast<float>(GZ_PI) * i) / kSegs;
        const float a1 = (2.0f * static_cast<float>(GZ_PI) * (i + 1)) / kSegs;
        const fsrv::BvhVec3 r0 = u * std::cos(a0) + v * std::sin(a0);
        const fsrv::BvhVec3 r1 = u * std::cos(a1) + v * std::sin(a1);

        const fsrv::BvhVec3 s0 = start + r0 * rShaft;
        const fsrv::BvhVec3 s1 = start + r1 * rShaft;
        const fsrv::BvhVec3 n0 = neck + r0 * rShaft;
        const fsrv::BvhVec3 n1 = neck + r1 * rShaft;
        pushTri(s0, s1, n1, col);
        pushTri(s0, n1, n0, col);

        const fsrv::BvhVec3 h0 = neck + r0 * rHead;
        const fsrv::BvhVec3 h1 = neck + r1 * rHead;
        pushTri(h0, h1, tip, col);
        pushTri(neck, h1, h0, col);
      }
    }
  }
  else
  {
    // Rotate mode: center pivot dot + 3 RGB orthogonal torus rings of radius `scale`
    const float *centerCol = (this->gizmoActiveAxis_ == 4u) ? kYellow : kCenter;
    pushOctahedron(scale * 0.055f, centerCol);

    constexpr int kMajor = 36;
    constexpr int kMinor = 8;
    for (uint32_t ax : axisOrder)
    {
      const bool active =
          (this->gizmoActiveAxis_ == ax || this->gizmoActiveAxis_ == 4u);
      const float *col = axisColor(ax);
      // X-ring in YZ plane (normal +X), Y-ring in XZ (normal +Y), Z-ring in XY (normal +Z)
      fsrv::BvhVec3 n{1, 0, 0}, u{0, 1, 0}, v{0, 0, 1};
      if (ax == 2u)
      {
        n = {0, 1, 0}; u = {0, 0, 1}; v = {1, 0, 0};
      }
      else if (ax == 3u)
      {
        n = {0, 0, 1}; u = {1, 0, 0}; v = {0, 1, 0};
      }

      const float R = scale;
      const float rTube = scale * (active ? 0.034f : 0.024f);
      auto ringPt = [&](int _i, int _j) -> fsrv::BvhVec3 {
        const float th = (2.0f * static_cast<float>(GZ_PI) * _i) / kMajor;
        const float ph = (2.0f * static_cast<float>(GZ_PI) * _j) / kMinor;
        const fsrv::BvhVec3 rad = u * std::cos(th) + v * std::sin(th);
        return rad * (R + rTube * std::cos(ph)) + n * (rTube * std::sin(ph));
      };

      for (int i = 0; i < kMajor; ++i)
      {
        const int i1 = (i + 1) % kMajor;
        for (int j = 0; j < kMinor; ++j)
        {
          const int j1 = (j + 1) % kMinor;
          const fsrv::BvhVec3 p00 = ringPt(i, j);
          const fsrv::BvhVec3 p10 = ringPt(i1, j);
          const fsrv::BvhVec3 p11 = ringPt(i1, j1);
          const fsrv::BvhVec3 p01 = ringPt(i, j1);
          pushTri(p00, p10, p11, col);
          pushTri(p00, p11, p01, col);
        }
      }
    }
  }

  // Render strictly on GUI-only X-ray overlay layer (visFlags=0x1 -> kGuiOverlayLayer,
  // castShadows=false, excluded from BVH & all RGB/Depth/Lidar/Thermal/Seg sensors).
  this->gizmoOverlay_ = this->engine_->CreateOrUpdateDynamicGeom(
      std::move(this->gizmoOverlay_), ::utils::Entity{}, dg, nullptr,
      /*depthCheckEnabled=*/false, /*visible=*/true, /*visFlags=*/0x1u);
  this->MarkViewportDirty(2);
}

// ============================================================================
// SAB Control Ring Polling & RPC Dispatch
// ============================================================================

void FilamentWebApp::EnqueueReply(
    uint8_t _rpcKind, uint32_t _reqId, std::vector<uint8_t> &&_payload)
{
  if (this->pendingReplies_.empty())
  {
    if (js_sab_control_push_reply(
            static_cast<int>(sab::WsMsgType::RpcReply),
            static_cast<int>(_rpcKind), _reqId,
            _payload.data(), static_cast<uint32_t>(_payload.size())) != 0)
    {
      return;
    }
  }
  this->pendingReplies_.push_back({_rpcKind, _reqId, std::move(_payload)});
}

void FilamentWebApp::FlushPendingReplies()
{
  while (!this->pendingReplies_.empty())
  {
    const auto &front = this->pendingReplies_.front();
    if (js_sab_control_push_reply(
            static_cast<int>(sab::WsMsgType::RpcReply),
            static_cast<int>(front.rpcKind), front.reqId,
            front.payload.data(), static_cast<uint32_t>(front.payload.size())) == 0)
    {
      break;
    }
    this->pendingReplies_.pop_front();
  }
}

void FilamentWebApp::DrainSabControl()
{
  if (!js_sab_control_is_ready())
    return;

  for (int iter = 0; iter < 4096; ++iter)
  {
    uint32_t recPtr = 0;
    const int recLen = js_sab_control_pop_record(&recPtr);
    if (recLen == 0)
      break;
    if (recLen < 0 || recPtr == 0)
      continue;

    auto *raw = reinterpret_cast<uint8_t *>(static_cast<uintptr_t>(recPtr));
    if (recLen >= 6)
    {
      const uint8_t msgType = raw[0];
      const uint8_t rpcKind = raw[1];
      const uint32_t reqId =
          static_cast<uint32_t>(raw[2]) |
          (static_cast<uint32_t>(raw[3]) << 8u) |
          (static_cast<uint32_t>(raw[4]) << 16u) |
          (static_cast<uint32_t>(raw[5]) << 24u);
      const uint8_t *payload = raw + 6;
      const size_t payloadLen = static_cast<size_t>(recLen - 6);

      if (msgType == static_cast<uint8_t>(sab::WsMsgType::SceneDelta))
      {
        proto::SceneDeltaBatch batch;
        if (proto::Decode(payload, payloadLen, batch))
        {
          this->deltasReceived_ += 1;
          this->ApplyDeltaBatch(batch);
        }
      }
      else if (msgType == static_cast<uint8_t>(sab::WsMsgType::ClientDisconnect))
      {
        proto::ClientDisconnect disc;
        if (proto::Decode(payload, payloadLen, disc))
          this->RemoveClient(disc.client_id, disc.namespace_prefix);
      }
      else if (msgType == static_cast<uint8_t>(sab::WsMsgType::RpcRequest))
      {
        switch (static_cast<sab::WsRpcKind>(rpcKind))
        {
          case sab::WsRpcKind::Handshake:
            this->EnqueueReply(rpcKind, reqId,
                               this->HandleHandshake(payload, payloadLen));
            break;
          case sab::WsRpcKind::Snapshot:
          {
            auto chunks = this->HandleSnapshot(payload, payloadLen);
            for (auto &c : chunks)
              this->EnqueueReply(rpcKind, reqId, std::move(c));
            break;
          }
          case sab::WsRpcKind::SceneMeta:
            this->EnqueueReply(rpcKind, reqId,
                               this->HandleSceneMeta(payload, payloadLen));
            break;
          case sab::WsRpcKind::RayPick:
            this->EnqueueReply(rpcKind, reqId,
                               this->HandleRayPick(payload, payloadLen));
            break;
          case sab::WsRpcKind::SensorBatch:
            this->EnqueueReply(rpcKind, reqId,
                               this->HandleSensorBatch(payload, payloadLen));
            break;
          case sab::WsRpcKind::ViewportConfig:
            this->EnqueueReply(rpcKind, reqId,
                               this->HandleViewportConfig(payload, payloadLen));
            break;
          case sab::WsRpcKind::AssetBlob:
            this->EnqueueReply(rpcKind, reqId,
                               this->HandleAssetBlob(payload, payloadLen));
            break;
          case sab::WsRpcKind::RendererSettings:
            this->EnqueueReply(rpcKind, reqId,
                               this->HandleRendererSettings(payload, payloadLen));
            break;
          default:
            break;
        }
      }
    }
    std::free(raw);
  }
}

// ============================================================================
// Wire Protocol v2 RPC Handlers
// ============================================================================

std::vector<uint8_t> FilamentWebApp::HandleHandshake(
    const uint8_t *_data, size_t _len)
{
  proto::HandshakeRequest req;
  proto::HandshakeReply rep;
  rep.protocol_version = proto::kProtocolVersion;
  rep.backend_name = "gz_filament_wasm(webgl2)";
  rep.capabilities_mask =
      proto::kCapRayTracing | proto::kCapRayTable | proto::kCapAreaLights |
      proto::kCapHdriSky | proto::kCapSegmentation | proto::kCapThermal;
  rep.supported_transports = proto::kTransportShm;

  if (!proto::Decode(_data, _len, req))
  {
    rep.accepted = 0;
    rep.error_message = "Malformed HandshakeRequest";
    return proto::Encode(rep);
  }
  if (req.protocol_version != proto::kProtocolVersion)
  {
    rep.accepted = 0;
    rep.error_message = "Protocol version mismatch";
    return proto::Encode(rep);
  }

  const uint64_t cid = this->nextClientId_++;
  ClientState cs;
  cs.clientId = cid;
  cs.role = req.role;

  if (req.role == proto::ClientRole::Authoritative)
  {
    if (this->authoritativePresent_)
    {
      this->ClearNamespace("world");
      this->worldEpoch_ += 1;
      this->worldLatestSeq_ = 0;
    }
    cs.namespacePrefix = "world";
    this->authoritativeClientId_ = cid;
    this->authoritativePresent_ = true;
  }
  else if (req.role == proto::ClientRole::OverlayClient)
  {
    cs.namespacePrefix = "gui/" + std::to_string(cid);
  }
  else
  {
    cs.namespacePrefix =
        this->authoritativePresent_ ? ("gui/" + std::to_string(cid)) : "world";
  }

  cs.lastEpoch = this->worldEpoch_;
  this->clients_[cid] = cs;
  this->GetOrCreateNamespace(cs.namespacePrefix);

  rep.accepted = 1;
  rep.authoritative_present = this->authoritativePresent_ ? 1 : 0;
  rep.client_id = cid;
  rep.world_epoch = this->worldEpoch_;
  return proto::Encode(rep);
}

std::vector<std::vector<uint8_t>> FilamentWebApp::HandleSnapshot(
    const uint8_t *_data, size_t _len)
{
  (void)_data; (void)_len;
  constexpr size_t kMaxItemsPerChunk = 64u;
  std::vector<proto::SnapshotChunk> chunks;
  auto nextChunk = [&]() -> proto::SnapshotChunk & {
    proto::SnapshotChunk c;
    c.world_epoch = this->worldEpoch_;
    c.batch.namespace_prefix = "world";
    c.batch.world_epoch = this->worldEpoch_;
    c.batch.seq = this->worldLatestSeq_;
    c.batch.clear_namespace = chunks.empty();
    chunks.push_back(std::move(c));
    return chunks.back();
  };
  auto itemCount = [](const proto::SceneDeltaBatch &_b) -> size_t {
    return _b.materials.size() + _b.nodes.size() + _b.lights.size() +
           _b.sensors.size() + _b.dynamic_geoms.size();
  };

  auto &first = nextChunk();
  if (this->hasWorldSceneConfig_)
  {
    first.batch.has_scene_config = true;
    first.batch.scene_config = this->lastWorldSceneConfig_;
  }
  if (auto *world = this->FindNamespace("world"))
  {
    for (const auto &[id, rec] : world->materials)
    {
      if (itemCount(chunks.back().batch) >= kMaxItemsPerChunk) nextChunk();
      chunks.back().batch.materials.push_back(rec.spec);
    }
    for (const auto &[id, rec] : world->nodes)
    {
      if (itemCount(chunks.back().batch) >= kMaxItemsPerChunk) nextChunk();
      chunks.back().batch.nodes.push_back(rec.spec);
    }
    for (const auto &[id, rec] : world->lights)
    {
      if (itemCount(chunks.back().batch) >= kMaxItemsPerChunk) nextChunk();
      chunks.back().batch.lights.push_back(rec.spec);
    }
    for (const auto &[id, rec] : world->sensors)
    {
      if (!rec) continue;
      if (itemCount(chunks.back().batch) >= kMaxItemsPerChunk) nextChunk();
      chunks.back().batch.sensors.push_back(rec->spec);
    }
  }

  const uint32_t total = static_cast<uint32_t>(chunks.size());
  std::vector<std::vector<uint8_t>> encoded;
  encoded.reserve(total);
  for (uint32_t i = 0; i < total; ++i)
  {
    chunks[i].chunk_index = i;
    chunks[i].total_chunks = total;
    encoded.push_back(proto::Encode(chunks[i]));
  }
  return encoded;
}

proto::SceneMetaReply FilamentWebApp::BuildSceneMetaReply()
{
  proto::SceneMetaReply rep;
  rep.world_epoch = this->worldEpoch_;
  rep.latest_seq = this->worldLatestSeq_;
  rep.authoritative_present = this->authoritativePresent_ ? 1 : 0;

  auto *world = this->FindNamespace("world");
  if (!world)
    return rep;

  std::unordered_map<uint64_t, gz::math::Matrix4d> worldMats;
  std::unordered_map<uint64_t, gz::math::Pose3d> worldPoses;
  std::unordered_map<uint64_t, bool> isGuiOnlyMap;
  std::unordered_map<uint64_t, std::vector<uint64_t>> childrenOf;
  worldMats.reserve(world->nodes.size());
  worldPoses.reserve(world->nodes.size());
  isGuiOnlyMap.reserve(world->nodes.size());

  for (const auto &[nid, rec] : world->nodes)
  {
    isGuiOnlyMap[nid] = this->ComputeEffectiveNodeState(*world, rec).isGuiOnly;
    worldMats[nid] = this->ComputeNodeWorldMatrix(*world, nid, true);
    worldPoses[nid] = this->ComputeNodeWorldPose(*world, nid);
    if (rec.spec.parent_id != 0)
      childrenOf[rec.spec.parent_id].push_back(nid);
  }

  auto accumulateBounds = [&](uint64_t _rootId,
                              const gz::math::Pose3d &_rootWorldPose,
                              gz::math::Vector3d &_wMin,
                              gz::math::Vector3d &_wMax,
                              gz::math::Vector3d &_lMin,
                              gz::math::Vector3d &_lMax) -> bool {
    const gz::math::Pose3d invRoot = _rootWorldPose.Inverse();
    bool any = false;
    std::vector<uint64_t> stack;
    std::unordered_set<uint64_t> visited;
    stack.push_back(_rootId);
    while (!stack.empty())
    {
      const uint64_t cur = stack.back();
      stack.pop_back();
      if (!visited.insert(cur).second)
        continue;
      if (auto git = isGuiOnlyMap.find(cur);
          git != isGuiOnlyMap.end() && git->second)
      {
        continue;
      }
      if (auto nit = world->nodes.find(cur);
          nit != world->nodes.end() && nit->second.visual &&
          nit->second.visual->unscaledLocalAabb.Valid())
      {
        const fsrv::BvhAabb &ub = nit->second.visual->unscaledLocalAabb;
        const auto &wm = worldMats[cur];
        const double xs[2] = {ub.bmin.x, ub.bmax.x};
        const double ys[2] = {ub.bmin.y, ub.bmax.y};
        const double zs[2] = {ub.bmin.z, ub.bmax.z};
        for (int ix = 0; ix < 2; ++ix)
          for (int iy = 0; iy < 2; ++iy)
            for (int iz = 0; iz < 2; ++iz)
            {
              const gz::math::Vector3d wc =
                  wm * gz::math::Vector3d(xs[ix], ys[iy], zs[iz]);
              const gz::math::Vector3d lc = invRoot.CoordPositionAdd(wc);
              if (!any)
              {
                _wMin = _wMax = wc;
                _lMin = _lMax = lc;
                any = true;
              }
              else
              {
                _wMin.Min(wc); _wMax.Max(wc);
                _lMin.Min(lc); _lMax.Max(lc);
              }
            }
      }
      if (auto cit = childrenOf.find(cur); cit != childrenOf.end())
      {
        for (uint64_t ch : cit->second)
          stack.push_back(ch);
      }
    }
    return any;
  };

  rep.entries.reserve(world->nodes.size() + world->lights.size());
  for (const auto &[nodeId, rec] : world->nodes)
  {
    if (isGuiOnlyMap[nodeId])
      continue;
    proto::SceneMetaEntry entry;
    entry.entity_id = rec.spec.entity_id;
    entry.visual_id = rec.spec.node_id;
    entry.parent_id = rec.spec.parent_id;
    entry.name = rec.spec.name;
    entry.is_visual = rec.spec.is_visual;
    entry.is_light = false;

    const gz::math::Pose3d &wp = worldPoses[nodeId];
    entry.world_pose = ToWirePose(wp);
    gz::math::Vector3d wMin, wMax, lMin, lMax;
    if (accumulateBounds(nodeId, wp, wMin, wMax, lMin, lMax))
    {
      entry.aabb_min = {wMin.X(), wMin.Y(), wMin.Z()};
      entry.aabb_max = {wMax.X(), wMax.Y(), wMax.Z()};
      entry.has_local_aabb = true;
      entry.local_aabb_min = {lMin.X(), lMin.Y(), lMin.Z()};
      entry.local_aabb_max = {lMax.X(), lMax.Y(), lMax.Z()};
    }
    rep.entries.push_back(std::move(entry));
  }
  for (const auto &[lightId, rec] : world->lights)
  {
    proto::SceneMetaEntry entry;
    entry.entity_id = 0;
    entry.visual_id = lightId;
    entry.parent_id = rec.spec.parent_id;
    entry.name = rec.spec.name;
    entry.is_visual = false;
    entry.is_light = true;
    gz::math::Pose3d wp = FromWirePose(rec.spec.local_pose);
    if (rec.spec.parent_id != 0)
      wp = this->ComputeNodeWorldPose(*world, rec.spec.parent_id) * wp;
    entry.world_pose = ToWirePose(wp);
    rep.entries.push_back(std::move(entry));
  }
  std::sort(
      rep.entries.begin(), rep.entries.end(),
      [](const proto::SceneMetaEntry &_a, const proto::SceneMetaEntry &_b) {
        if (_a.is_light != _b.is_light)
          return !_a.is_light;
        if (_a.is_visual != _b.is_visual)
          return !_a.is_visual;
        return _a.visual_id < _b.visual_id;
      });
  return rep;
}

std::vector<uint8_t> FilamentWebApp::HandleSceneMeta(
    const uint8_t *_data, size_t _len)
{
  (void)_data; (void)_len;
  return proto::Encode(this->BuildSceneMetaReply());
}

std::vector<uint8_t> FilamentWebApp::HandleRayPick(
    const uint8_t *_data, size_t _len)
{
  proto::RayPickRequest req;
  proto::RayPickReply rep;
  if (!proto::Decode(_data, _len, req))
    return proto::Encode(rep);

  this->EnsureTlasBuilt();

  fsrv::BvhVec3 rayO, rayD;
  if (req.use_explicit_ray)
  {
    rayO = {static_cast<float>(req.ray_origin.x),
            static_cast<float>(req.ray_origin.y),
            static_cast<float>(req.ray_origin.z)};
    rayD = fsrv::Normalize({static_cast<float>(req.ray_dir.x),
                            static_cast<float>(req.ray_dir.y),
                            static_cast<float>(req.ray_dir.z)});
  }
  else
  {
    CameraUvToGzRay(
        this->orbit_.ComputeGzPose(), this->orbit_.hfov,
        this->viewportWidth_, this->viewportHeight_,
        req.u, req.v, rayO, rayD);
  }

  const uint32_t visMask = (req.visibility_mask != 0u) ? req.visibility_mask : 0xFFFFFFFFu;
  const fsrv::RayHit hit = this->tlas_.TraceRay(rayO, rayD, 1e-3f, 10000.0f, visMask);
  if (hit.hit)
  {
    rep.hit = 1;
    rep.entity_id = hit.entityId;
    rep.visual_id = hit.nodeId;
    rep.distance = hit.t;
    rep.hit_pos[0] = hit.position.x;
    rep.hit_pos[1] = hit.position.y;
    rep.hit_pos[2] = hit.position.z;
    rep.hit_normal[0] = hit.normal.x;
    rep.hit_normal[1] = hit.normal.y;
    rep.hit_normal[2] = hit.normal.z;
    rep.visual_name = hit.visualName;
  }
  return proto::Encode(rep);
}

void FilamentWebApp::ClampDepthPlaneInPlace(
    SensorRecord &_rec,
    float *_depth,
    uint32_t _w,
    uint32_t _h,
    double _hfov,
    double _nearClip,
    double _farClip)
{
  const size_t total = static_cast<size_t>(_w) * _h;
  if (!_depth || total == 0)
    return;

  if (_rec.maxDepthLutW != _w || _rec.maxDepthLutH != _h ||
      std::abs(_rec.maxDepthLutHfov - _hfov) > 1e-9 ||
      std::abs(_rec.maxDepthLutFar - _farClip) > 1e-6)
  {
    _rec.maxDepthLutW = _w;
    _rec.maxDepthLutH = _h;
    _rec.maxDepthLutHfov = _hfov;
    _rec.maxDepthLutFar = _farClip;
    _rec.maxDepthLut.resize(total);

    const double fx = 0.5 * static_cast<double>(_w) /
                      std::tan(std::clamp(_hfov, 0.05, 3.0) * 0.5);
    const double fy = fx;
    const double cx = 0.5 * static_cast<double>(_w);
    const double cy = 0.5 * static_cast<double>(_h);
    const double farLim = _farClip + 1e-4;

    std::vector<double> colK2(_w);
    for (uint32_t u = 0; u < _w; ++u)
    {
      const double ku = -(u + 0.5 - cx) / fx;
      colK2[u] = ku * ku;
    }
    for (uint32_t v = 0; v < _h; ++v)
    {
      const double kv = -(v + 0.5 - cy) / fy;
      const double onePlusKv2 = 1.0 + kv * kv;
      float *dst = _rec.maxDepthLut.data() + static_cast<size_t>(v) * _w;
      for (uint32_t u = 0; u < _w; ++u)
        dst[u] = static_cast<float>(farLim / std::sqrt(onePlusKv2 + colK2[u]));
    }
  }

  const float minVal = -std::numeric_limits<float>::infinity();
  const float maxVal = std::numeric_limits<float>::infinity();
  const float nearF = static_cast<float>(_nearClip + 1e-6);
  const float *maxD = _rec.maxDepthLut.data();

  for (size_t i = 0; i < total; ++i)
  {
    const float d = _depth[i];
    if (!(d <= maxD[i]))
      _depth[i] = maxVal;
    else if (d < nearF)
      _depth[i] = minVal;
  }
}

std::vector<uint8_t> FilamentWebApp::HandleSensorBatch(
    const uint8_t *_data, size_t _len)
{
  proto::SensorBatchTrigger trig;
  proto::SensorBatchResult res;
  res.world_epoch = this->worldEpoch_;

  if (!proto::Decode(_data, _len, trig) || !this->engine_)
    return proto::Encode(res);

  res.batch_seq = trig.batch_seq;
  res.sim_time = trig.sim_time;
  this->lastBatchSeq_ = trig.batch_seq;

  struct BatchPlan
  {
    SensorRecord *rec = nullptr;
    const proto::SensorTriggerItem *trigItem = nullptr;
    gz::math::Pose3d pose;
    uint32_t w = 0;
    uint32_t h = 0;
    uint32_t outMask = 0;
    bool wantColor = false;
    bool wantDepth = false;
    bool wantFlat = false;
    bool isLidar = false;
    double nearClip = 0.05;
    double farClip = 100.0;
    double hfov = 1.0471975511965976;
    std::vector<std::pair<fsrv::FilamentVisualHandle *, uint32_t>> flatVisualColors;
    filament::math::float4 flatClearColor{0.0f, 0.0f, 0.0f, 1.0f};
    float renderMs = 0.0f;
  };

  std::vector<BatchPlan> plans;
  plans.reserve(trig.items.size());
  bool needGpuFrame = false;
  bool needVisualList = false;
  bool needTlas = false;

  for (const auto &item : trig.items)
  {
    SensorRecord *rec = this->FindSensor(trig.client_id, item.sensor_id);
    if (!rec)
      continue;

    BatchPlan bp;
    bp.rec = rec;
    bp.trigItem = &item;
    bp.pose = FromWirePose(item.world_pose);
    rec->lastWorldPose = bp.pose;
    bp.outMask = (item.output_mask != 0) ? item.output_mask : rec->spec.output_mask;
    bp.hfov = (rec->spec.hfov > 0.01 && rec->spec.hfov < 3.13)
                  ? rec->spec.hfov : 1.0471975511965976;

    const auto kind = rec->spec.kind;
    if (kind == proto::SensorKind::GpuRays)
    {
      bp.isLidar = true;
      needTlas = true;
      const uint32_t hc =
          std::max(1u, rec->spec.h_count > 0 ? rec->spec.h_count : rec->spec.width);
      const uint32_t vc =
          std::max(1u, rec->spec.v_count > 0 ? rec->spec.v_count : rec->spec.height);
      const uint32_t rayN =
          (rec->spec.has_ray_table && rec->spec.ray_table.ray_count > 0)
              ? rec->spec.ray_table.ray_count
              : (hc * vc);
      bp.w = (rec->spec.has_ray_table && rec->spec.ray_table.ray_count > 0) ? rayN : hc;
      bp.h = (rec->spec.has_ray_table && rec->spec.ray_table.ray_count > 0) ? 1u : vc;
      rec->depthBuf.resize(rayN);
      rec->intensityBuf.resize(rayN);
    }
    else
    {
      bp.w = (item.width > 0) ? item.width : std::max(1u, rec->spec.width);
      bp.h = (item.height > 0) ? item.height : std::max(1u, rec->spec.height);
      const size_t n = static_cast<size_t>(bp.w) * bp.h;
      const double baseNear = (rec->spec.near_clip > 0.0) ? rec->spec.near_clip : 0.05;
      const double baseFar = (rec->spec.far_clip > baseNear) ? rec->spec.far_clip : 100.0;
      bp.nearClip = (rec->spec.depth_near > 0.0) ? rec->spec.depth_near : baseNear;
      bp.farClip = (rec->spec.depth_far > bp.nearClip) ? rec->spec.depth_far : baseFar;

      if (kind == proto::SensorKind::Camera ||
          kind == proto::SensorKind::WideAngleCamera)
      {
        bp.wantColor = true;
        needGpuFrame = true;
        rec->rgbaBuf.resize(n * 4u);
      }
      else if (kind == proto::SensorKind::DepthCamera ||
               kind == proto::SensorKind::RgbdCamera)
      {
        bp.wantDepth =
            (bp.outMask == 0) || ((bp.outMask & proto::kSensorOutDepth) != 0);
        bp.wantColor =
            (kind == proto::SensorKind::RgbdCamera && bp.outMask == 0) ||
            ((bp.outMask & (proto::kSensorOutRgb | proto::kSensorOutRgba)) != 0);
        needGpuFrame = needGpuFrame || bp.wantColor || bp.wantDepth;
        needVisualList = needVisualList || bp.wantDepth;
        if (bp.wantColor) rec->rgbaBuf.resize(n * 4u);
        if (bp.wantDepth) rec->depthBuf.resize(n);
      }
      else if (kind == proto::SensorKind::ThermalCamera ||
               kind == proto::SensorKind::SegmentationCamera)
      {
        bp.wantFlat = true;
        needGpuFrame = true;
        needVisualList = true;
        rec->rgbaBuf.resize(n * 4u);
      }

      if (!rec->camView)
        rec->camView = this->engine_->CreateCameraView(false);
      if (rec->camView)
      {
        const uint32_t sensorMask =
            ((rec->spec.visibility_mask != 0u) ? rec->spec.visibility_mask : 0xFFFFFFFFu) &
            ~0x1u;
        this->engine_->ConfigureCameraView(
            *rec->camView, bp.w, bp.h, bp.hfov, baseNear, baseFar,
            rec->spec.is_orthographic, sensorMask,
            bp.wantColor, bp.wantDepth, bp.wantFlat);
        this->engine_->SetCameraWorldPose(*rec->camView, bp.pose);
      }
    }
    plans.push_back(std::move(bp));
  }

  std::vector<fsrv::FilamentVisualHandle *> allVisuals;
  if (needVisualList)
    this->CollectAllActiveVisuals(allVisuals);

  // Build flat visual color mappings for Thermal/Segmentation if needed
  for (auto &bp : plans)
  {
    if (!bp.wantFlat)
      continue;
    if (bp.rec->spec.kind == proto::SensorKind::ThermalCamera)
    {
      const double resK =
          (bp.rec->spec.thermal_resolution > 0.0f) ? bp.rec->spec.thermal_resolution : 0.01;
      const double ambK =
          (bp.rec->spec.ambient_temp > 0.0f) ? bp.rec->spec.ambient_temp : 295.0;
      const double minT = (bp.rec->spec.thermal_min_temp > 0.0f) ? bp.rec->spec.thermal_min_temp : 0.0;
      const double maxT = (bp.rec->spec.thermal_max_temp > minT) ? bp.rec->spec.thermal_max_temp : 10000.0;
      auto encTemp = [&](double _temp) -> uint32_t {
        const double clamped = std::clamp(_temp, minT, maxT);
        return static_cast<uint32_t>(std::clamp(std::round(clamped / resK), 0.0, 65535.0));
      };
      const uint32_t bg16 = encTemp(ambK);
      bp.flatClearColor = {
          static_cast<float>(bg16 & 0xFFu) / 255.0f,
          static_cast<float>((bg16 >> 8u) & 0xFFu) / 255.0f,
          0.0f, 1.0f};
      bp.flatVisualColors.reserve(allVisuals.size());
      for (auto *vis : allVisuals)
      {
        const double t = vis->hasTemperature ? static_cast<double>(vis->temperature) : ambK;
        const uint32_t c = encTemp(t);
        (void)this->engine_->GetFlatMaterialInstance(c);
        bp.flatVisualColors.emplace_back(vis, c);
      }
    }
    else
    {
      bp.flatClearColor = {0.0f, 0.0f, 0.0f, 1.0f};
      bp.flatVisualColors.reserve(allVisuals.size());
      for (auto *vis : allVisuals)
      {
        const uint32_t c = vis->label & 0xFFFFFFu;
        (void)this->engine_->GetFlatMaterialInstance(c);
        bp.flatVisualColors.emplace_back(vis, c);
      }
    }
  }

  // Phase 2: Submit ALL GPU sensor views inside ONE WebGL2 beginFrame/endFrame
  const auto tGpu0 = Clock::now();
  if (needGpuFrame && this->engine_->BeginFrame())
  {
    auto *renderer = this->engine_->Renderer();
    for (auto &bp : plans)
    {
      if (bp.isLidar || !bp.rec->camView)
        continue;
      if (bp.wantColor && bp.rec->camView->colorTarget.target)
      {
        this->engine_->RenderColorView(*bp.rec->camView);
        renderer->readPixels(
            bp.rec->camView->colorTarget.target, 0, 0, bp.w, bp.h,
            filament::backend::PixelBufferDescriptor(
                bp.rec->rgbaBuf.data(), bp.rec->rgbaBuf.size(),
                filament::backend::PixelDataFormat::RGBA,
                filament::backend::PixelDataType::UBYTE));
      }
      if (bp.wantDepth && bp.rec->camView->depthTarget.target)
      {
        this->engine_->RenderDepthView(
            *bp.rec->camView, bp.nearClip, bp.farClip, allVisuals);
        // Packed IEEE-754 float32 bits in RGBA8 (4 bytes per pixel = sizeof(float)!)
        renderer->readPixels(
            bp.rec->camView->depthTarget.target, 0, 0, bp.w, bp.h,
            filament::backend::PixelBufferDescriptor(
                bp.rec->depthBuf.data(),
                bp.rec->depthBuf.size() * sizeof(float),
                filament::backend::PixelDataFormat::RGBA,
                filament::backend::PixelDataType::UBYTE));
      }
      if (bp.wantFlat && bp.rec->camView->flatTarget.target)
      {
        this->engine_->RenderFlatPassView(
            *bp.rec->camView, bp.flatVisualColors, bp.flatClearColor);
        renderer->readPixels(
            bp.rec->camView->flatTarget.target, 0, 0, bp.w, bp.h,
            filament::backend::PixelBufferDescriptor(
                bp.rec->rgbaBuf.data(), bp.rec->rgbaBuf.size(),
                filament::backend::PixelDataFormat::RGBA,
                filament::backend::PixelDataType::UBYTE));
      }
    }
    this->engine_->EndFrame();
    this->engine_->FlushAndWait();
  }
  const float gpuMs =
      std::chrono::duration<float, std::milli>(Clock::now() - tGpu0).count();

  // Phase 3: CPU SAH BVH Lidar
  if (needTlas)
    this->EnsureTlasBuilt();

  for (auto &bp : plans)
  {
    if (!bp.isLidar)
    {
      bp.renderMs = gpuMs;
      continue;
    }
    const auto tl0 = Clock::now();
    const auto &s = bp.rec->spec;
    const float rMin = static_cast<float>((s.range_min > 0.0) ? s.range_min : 0.05);
    const float rMax = static_cast<float>((s.range_max > rMin) ? s.range_max : 100.0);
    const uint32_t visMask =
        ((s.visibility_mask != 0u) ? s.visibility_mask : 0xFFFFFFFFu) & ~0x1u;
    if (s.has_ray_table && s.ray_table.ray_count > 0 &&
        s.ray_table.ray_dirs.size() >= static_cast<size_t>(s.ray_table.ray_count) * 3u)
    {
      const float *origins =
          (s.ray_table.ray_origins.size() >= static_cast<size_t>(s.ray_table.ray_count) * 3u)
              ? s.ray_table.ray_origins.data() : nullptr;
      const int64_t *tOffs =
          (s.ray_table.ray_time_offsets_ns.size() >= s.ray_table.ray_count)
              ? s.ray_table.ray_time_offsets_ns.data() : nullptr;
      this->tlas_.TraceRayTable(
          bp.pose, s.ray_table.ray_count, s.ray_table.ray_dirs.data(),
          origins, tOffs, rMin, rMax, visMask,
          bp.rec->depthBuf.data(), bp.rec->intensityBuf.data());
    }
    else
    {
      const double hMin = s.h_angle_min;
      const double hMax = (s.h_angle_max != s.h_angle_min) ? s.h_angle_max : hMin;
      const double vMin = s.v_angle_min;
      const double vMax = (s.v_angle_max != s.v_angle_min) ? s.v_angle_max : vMin;
      this->tlas_.TraceSphericalLidar(
          bp.pose, bp.w, bp.h, hMin, hMax, vMin, vMax, rMin, rMax, visMask,
          bp.rec->depthBuf.data(), bp.rec->intensityBuf.data());
    }
    bp.renderMs =
        std::chrono::duration<float, std::milli>(Clock::now() - tl0).count();
  }

  // Phase 4: Publish planes into `sab_sensor_pool` (BufferKind::SharedArrayBuffer=5)
  // with clean inline fallback if SAB sensor pool is absent or full.
  res.results.reserve(plans.size());
  for (auto &bp : plans)
  {
    proto::SensorResultItem out;
    out.sensor_id = bp.rec->spec.sensor_id;
    out.kind = bp.rec->spec.kind;
    out.width = bp.w;
    out.height = bp.h;
    out.render_ms = bp.renderMs;
    const size_t n = static_cast<size_t>(bp.w) * bp.h;

    if (bp.isLidar)
    {
      const uint64_t dBytes = static_cast<uint64_t>(n) * sizeof(float);
      const uint64_t intenOff = AlignSensorPlane(dBytes);
      const uint64_t totalSlot = intenOff + dBytes;
      SabSensorSlotMeta meta;
      const std::vector<std::pair<uint64_t, std::pair<const uint8_t *, size_t>>> planes = {
          {0u, {reinterpret_cast<const uint8_t *>(bp.rec->depthBuf.data()), dBytes}},
          {intenOff, {reinterpret_cast<const uint8_t *>(bp.rec->intensityBuf.data()), dBytes}}};
      if (this->sensorPool_.WritePlanes(out.sensor_id, totalSlot, planes, meta))
      {
        out.depth_buf = meta.MakeDescriptor(
            0u, dBytes, bp.w, bp.h, bp.w * sizeof(float), kPfFloat32R);
        out.intensity_buf = meta.MakeDescriptor(
            intenOff, dBytes, bp.w, bp.h, bp.w * sizeof(float), kPfFloat32R);
        out.output_mask = proto::kSensorOutDepth | proto::kSensorOutIntensity;
      }
      else
      {
        out.depth_data = bp.rec->depthBuf;
        out.intensity_data = bp.rec->intensityBuf;
        out.output_mask = proto::kSensorOutDepth | proto::kSensorOutIntensity;
      }
    }
    else if (bp.rec->spec.kind == proto::SensorKind::Camera ||
             bp.rec->spec.kind == proto::SensorKind::WideAngleCamera)
    {
      const uint64_t rgbaBytes = static_cast<uint64_t>(n) * 4u;
      SabSensorSlotMeta meta;
      const std::vector<std::pair<uint64_t, std::pair<const uint8_t *, size_t>>> planes = {
          {0u, {bp.rec->rgbaBuf.data(), rgbaBytes}}};
      if (this->sensorPool_.WritePlanes(out.sensor_id, rgbaBytes, planes, meta))
      {
        out.pixel_format = kPfR8G8B8A8;
        out.output_mask = proto::kSensorOutRgba;
        out.rgb_buf = meta.MakeDescriptor(
            0u, rgbaBytes, bp.w, bp.h, bp.w * 4u, kPfR8G8B8A8);
      }
      else
      {
        out.pixel_format = kPfR8G8B8A8;
        out.output_mask = proto::kSensorOutRgba;
        out.rgb_data = bp.rec->rgbaBuf;
      }
    }
    else if (bp.rec->spec.kind == proto::SensorKind::DepthCamera ||
             bp.rec->spec.kind == proto::SensorKind::RgbdCamera)
    {
      if (bp.wantDepth)
      {
        this->ClampDepthPlaneInPlace(
            *bp.rec, bp.rec->depthBuf.data(), bp.w, bp.h, bp.hfov,
            bp.nearClip, bp.farClip);
      }
      const uint64_t dBytes = bp.wantDepth ? (static_cast<uint64_t>(n) * sizeof(float)) : 0u;
      const uint64_t rgbOff = bp.wantDepth ? AlignSensorPlane(dBytes) : 0u;
      const uint64_t rgbaBytes = bp.wantColor ? (static_cast<uint64_t>(n) * 4u) : 0u;
      const uint64_t totalSlot = rgbOff + rgbaBytes;

      std::vector<std::pair<uint64_t, std::pair<const uint8_t *, size_t>>> planes;
      if (bp.wantDepth)
        planes.push_back({0u, {reinterpret_cast<const uint8_t *>(bp.rec->depthBuf.data()), dBytes}});
      if (bp.wantColor)
        planes.push_back({rgbOff, {bp.rec->rgbaBuf.data(), rgbaBytes}});

      SabSensorSlotMeta meta;
      if (totalSlot > 0 &&
          this->sensorPool_.WritePlanes(out.sensor_id, totalSlot, planes, meta))
      {
        if (bp.wantDepth)
        {
          out.depth_buf = meta.MakeDescriptor(
              0u, dBytes, bp.w, bp.h, bp.w * sizeof(float), kPfFloat32R);
          out.output_mask |= proto::kSensorOutDepth;
        }
        if (bp.wantColor)
        {
          out.pixel_format = kPfR8G8B8A8;
          out.output_mask |= proto::kSensorOutRgba;
          out.rgb_buf = meta.MakeDescriptor(
              rgbOff, rgbaBytes, bp.w, bp.h, bp.w * 4u, kPfR8G8B8A8);
        }
      }
      else
      {
        if (bp.wantDepth)
        {
          out.depth_data = bp.rec->depthBuf;
          out.output_mask |= proto::kSensorOutDepth;
        }
        if (bp.wantColor)
        {
          out.pixel_format = kPfR8G8B8A8;
          out.output_mask |= proto::kSensorOutRgba;
          out.rgb_data = bp.rec->rgbaBuf;
        }
      }
    }
    else if (bp.rec->spec.kind == proto::SensorKind::ThermalCamera)
    {
      bp.rec->thermalBuf.resize(n);
      const uint8_t *src = bp.rec->rgbaBuf.data();
      for (size_t i = 0; i < n; ++i)
      {
        bp.rec->thermalBuf[i] = static_cast<uint16_t>(src[i * 4u + 0u]) |
                                (static_cast<uint16_t>(src[i * 4u + 1u]) << 8u);
      }
      const uint64_t tBytes = static_cast<uint64_t>(n) * sizeof(uint16_t);
      SabSensorSlotMeta meta;
      const std::vector<std::pair<uint64_t, std::pair<const uint8_t *, size_t>>> planes = {
          {0u, {reinterpret_cast<const uint8_t *>(bp.rec->thermalBuf.data()), tBytes}}};
      out.pixel_format = kPfL16;
      out.output_mask = proto::kSensorOutThermal;
      if (this->sensorPool_.WritePlanes(out.sensor_id, tBytes, planes, meta))
      {
        out.thermal_buf = meta.MakeDescriptor(
            0u, tBytes, bp.w, bp.h, bp.w * sizeof(uint16_t), kPfL16);
      }
      else
      {
        out.thermal_data = bp.rec->thermalBuf;
      }
    }
    else if (bp.rec->spec.kind == proto::SensorKind::SegmentationCamera)
    {
      bp.rec->semanticBuf.resize(n);
      bp.rec->segRgbBuf.resize(n * 3u);
      const uint8_t *src = bp.rec->rgbaBuf.data();
      for (size_t i = 0; i < n; ++i)
      {
        const uint32_t id =
            static_cast<uint32_t>(src[i * 4u + 0u]) |
            (static_cast<uint32_t>(src[i * 4u + 1u]) << 8u) |
            (static_cast<uint32_t>(src[i * 4u + 2u]) << 16u);
        bp.rec->semanticBuf[i] = id;
        uint8_t cr = 0, cg = 0, cb = 0;
        SegmentationPaletteColor(id, cr, cg, cb);
        bp.rec->segRgbBuf[i * 3u + 0u] = cr;
        bp.rec->segRgbBuf[i * 3u + 1u] = cg;
        bp.rec->segRgbBuf[i * 3u + 2u] = cb;
      }
      const uint64_t semBytes = static_cast<uint64_t>(n) * sizeof(uint32_t);
      const uint64_t rgbOff = AlignSensorPlane(semBytes);
      const uint64_t rgbBytes = static_cast<uint64_t>(n) * 3u;
      SabSensorSlotMeta meta;
      const std::vector<std::pair<uint64_t, std::pair<const uint8_t *, size_t>>> planes = {
          {0u, {reinterpret_cast<const uint8_t *>(bp.rec->semanticBuf.data()), semBytes}},
          {rgbOff, {bp.rec->segRgbBuf.data(), rgbBytes}}};
      out.pixel_format = kPfR8G8B8;
      out.output_mask = proto::kSensorOutSemanticId | proto::kSensorOutRgb;
      if (this->sensorPool_.WritePlanes(out.sensor_id, rgbOff + rgbBytes, planes, meta))
      {
        out.semantic_buf = meta.MakeDescriptor(
            0u, semBytes, bp.w, bp.h, bp.w * sizeof(uint32_t), 0u);
        out.rgb_buf = meta.MakeDescriptor(
            rgbOff, rgbBytes, bp.w, bp.h, bp.w * 3u, kPfR8G8B8);
      }
      else
      {
        out.semantic_id_data = bp.rec->semanticBuf;
        out.rgb_data = bp.rec->segRgbBuf;
      }
    }

    this->sensorFrames_ += 1;
    res.results.push_back(std::move(out));
  }

  return proto::Encode(res);
}

std::vector<uint8_t> FilamentWebApp::HandleViewportConfig(
    const uint8_t *_data, size_t _len)
{
  proto::ViewportConfig req;
  proto::ViewportConfigReply rep;
  if (proto::Decode(_data, _len, req))
  {
    rep.ok = 1;
    rep.camera_id = req.camera_id;
    rep.generation = 1;
    rep.width = this->viewportWidth_;
    rep.height = this->viewportHeight_;
    rep.pixel_format = kPfR8G8B8A8;
    rep.active_transport = proto::kTransportShm;
  }
  return proto::Encode(rep);
}

std::vector<uint8_t> FilamentWebApp::HandleAssetBlob(
    const uint8_t *_data, size_t _len)
{
  proto::AssetBlobRequest req;
  proto::AssetBlobReply rep;
  if (proto::Decode(_data, _len, req))
    rep.asset_id = req.asset_id;
  rep.found = 0;
  return proto::Encode(rep);
}

std::vector<uint8_t> FilamentWebApp::HandleRendererSettings(
    const uint8_t *_data, size_t _len)
{
  proto::RendererSettingsRequest req;
  proto::RendererSettingsReply rep;
  rep.ok = 0;
  if (!proto::Decode(_data, _len, req) || !this->engine_)
    return proto::Encode(rep);

  const auto op = static_cast<proto::RendererSettingsOp>(req.op);
  switch (op)
  {
    case proto::RendererSettingsOp::Get:
      rep.ok = 1;
      break;
    case proto::RendererSettingsOp::SetTier:
    {
      const uint8_t clampedTier = std::min<uint8_t>(
          req.quality_tier, static_cast<uint8_t>(proto::QualityTier::Ultra));
      this->engine_->SetQualityTier(
          static_cast<proto::QualityTier>(clampedTier));
      this->MarkViewportDirty(3);
      rep.ok = 1;
      break;
    }
    case proto::RendererSettingsOp::SetFeatures:
      if (req.feature_mask != 0u)
        this->engine_->ApplyFeatureMask(req.feature_mask, req.feature_values);
      if (req.has_exposure_ev != 0u)
        this->engine_->SetExposureEv(req.exposure_ev);
      if (req.has_ibl_intensity != 0u)
        this->engine_->SetIblIntensityLux(req.ibl_intensity);
      this->MarkViewportDirty(3);
      rep.ok = 1;
      break;
    case proto::RendererSettingsOp::ResetDefaults:
      this->engine_->ResetQualityDefaults();
      this->MarkViewportDirty(3);
      rep.ok = 1;
      break;
    default:
      rep.ok = 0;
      break;
  }

  const auto &qs = this->engine_->QualityState();
  rep.current.quality_tier = static_cast<uint8_t>(qs.tier);
  rep.current.enabled_features = qs.enabledFeatures;
  rep.current.supported_features = qs.supportedFeatures;
  rep.current.exposure_ev = qs.exposureEv;
  rep.current.ibl_intensity = qs.iblIntensityLux;
  rep.current.backend_name = this->engine_->BackendDisplayName();
  return proto::Encode(rep);
}

// ============================================================================
// Scene Delta Application
// ============================================================================

void FilamentWebApp::ApplyDeltaBatch(const proto::SceneDeltaBatch &_batch)
{
  if (!this->engine_)
    return;

  std::string clientNs;
  if (auto cit = this->clients_.find(_batch.client_id); cit != this->clients_.end())
  {
    auto &cs = cit->second;
    if (_batch.seq > cs.lastSeq)
      cs.lastSeq = _batch.seq;
    cs.lastEpoch = _batch.world_epoch;
    clientNs = cs.namespacePrefix;
  }

  std::string nsPrefix = _batch.namespace_prefix;
  if (nsPrefix.empty())
    nsPrefix = clientNs.empty() ? "world" : clientNs;
  if (nsPrefix == "world" && this->authoritativePresent_ &&
      this->authoritativeClientId_ != 0 && _batch.client_id != 0 &&
      _batch.client_id != this->authoritativeClientId_)
  {
    nsPrefix = clientNs.empty() ? ("gui/" + std::to_string(_batch.client_id)) : clientNs;
  }

  const bool isWorld = (nsPrefix == "world");
  if (isWorld && _batch.seq > this->worldLatestSeq_)
    this->worldLatestSeq_ = _batch.seq;

  if (_batch.clear_namespace)
  {
    this->ClearNamespace(nsPrefix);
    if (isWorld)
    {
      this->worldEpoch_ += 1;
      this->worldLatestSeq_ = _batch.seq;
    }
  }

  NamespaceState &ns = this->GetOrCreateNamespace(nsPrefix);

  if (_batch.has_scene_config && (isWorld || !this->authoritativePresent_))
  {
    this->ApplySceneConfig(_batch.scene_config);
    if (isWorld)
    {
      this->lastWorldSceneConfig_ = _batch.scene_config;
      this->hasWorldSceneConfig_ = true;
    }
  }

  for (uint64_t gid : _batch.destroy_dynamic_geoms)
    this->DestroyDynamicGeom(ns, gid);
  for (uint64_t sid : _batch.destroy_sensors)
    this->DestroySensor(ns, sid);
  for (uint64_t lid : _batch.destroy_lights)
    this->DestroyLight(ns, lid);
  for (uint64_t nid : _batch.destroy_nodes)
    this->DestroyNode(ns, nid);
  for (uint64_t mid : _batch.destroy_materials)
    this->DestroyMaterial(ns, mid);

  for (const auto &mat : _batch.materials)
    this->UpsertMaterial(ns, mat);

  for (const auto &node : _batch.nodes)
    this->UpsertNode(ns, node);
  for (const auto &node : _batch.nodes)
  {
    auto it = ns.nodes.find(node.node_id);
    if (it == ns.nodes.end() || !it->second.visual)
      continue;
    const auto parentEnt = this->ResolveParentEntity(ns, node.parent_id);
    const gz::math::Vector3d localScale(
        node.local_scale.x, node.local_scale.y, node.local_scale.z);
    this->engine_->SetVisualTransform(
        *it->second.visual, parentEnt, FromWirePose(node.local_pose), localScale);
    this->RefreshNodeVisual(ns, it->second, false);
  }

  bool anyNodeTransform = false;
  bool anyTransformVisualChange = false;
  for (const auto &tf : _batch.transforms)
  {
    if (this->ApplyTransform(ns, tf, anyTransformVisualChange))
      anyNodeTransform = true;
  }

  for (const auto &light : _batch.lights)
    this->UpsertLight(ns, light);
  for (const auto &sensor : _batch.sensors)
    this->UpsertSensor(ns, sensor);
  for (const auto &dg : _batch.dynamic_geoms)
    this->UpsertDynamicGeom(ns, dg);
  for (const auto &vf : _batch.visual_flags)
    this->ApplyVisualFlags(ns, vf);

  if (!_batch.nodes.empty() || anyNodeTransform ||
      !_batch.destroy_nodes.empty() || !_batch.visual_flags.empty() ||
      !_batch.dynamic_geoms.empty() || !_batch.destroy_dynamic_geoms.empty() ||
      _batch.clear_namespace)
  {
    this->tlasDirty_ = true;
    if (isWorld && this->selectedEntityId_ != 0)
      this->selectionOverlayDirty_ = true;
  }

  const bool anyVisualChange =
      _batch.clear_namespace ||
      (_batch.has_scene_config && (isWorld || !this->authoritativePresent_)) ||
      !_batch.destroy_dynamic_geoms.empty() || !_batch.destroy_lights.empty() ||
      !_batch.destroy_nodes.empty() || !_batch.materials.empty() ||
      !_batch.nodes.empty() || !_batch.lights.empty() ||
      !_batch.dynamic_geoms.empty() || !_batch.visual_flags.empty() ||
      anyTransformVisualChange;
  if (anyVisualChange)
    this->MarkViewportDirty(_batch.nodes.empty() ? 2 : 3);
}

void FilamentWebApp::ClearNamespace(const std::string &_nsPrefix)
{
  auto it = this->namespaces_.find(_nsPrefix);
  if (it == this->namespaces_.end())
    return;
  auto &ns = it->second;

  std::vector<uint64_t> ids;
  for (const auto &kv : ns.dynamicGeoms) ids.push_back(kv.first);
  for (uint64_t id : ids) this->DestroyDynamicGeom(ns, id);

  ids.clear();
  for (const auto &kv : ns.sensors) ids.push_back(kv.first);
  for (uint64_t id : ids) this->DestroySensor(ns, id);

  ids.clear();
  for (const auto &kv : ns.lights) ids.push_back(kv.first);
  for (uint64_t id : ids) this->DestroyLight(ns, id);

  ids.clear();
  for (const auto &kv : ns.nodes) ids.push_back(kv.first);
  for (uint64_t id : ids) this->DestroyNode(ns, id);

  ns.materials.clear();
  ns.entityToNodes.clear();
  if (_nsPrefix == "world")
  {
    this->ClearSelection();
    this->SetForceArrow(false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    this->SetTransformGizmo(0u, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0u);
    this->sceneHasSkyConfig_ = false;
    this->sceneSkyEnabled_ = true;
    this->failedKeys_.clear();
  }
  this->tlasDirty_ = true;
  this->MarkViewportDirty(3);
}

void FilamentWebApp::RemoveClient(
    uint64_t _clientId, const std::string &_nsPrefix)
{
  std::string nsToClear = _nsPrefix;
  bool wasAuth = false;
  if (auto it = this->clients_.find(_clientId); it != this->clients_.end())
  {
    if (nsToClear.empty())
      nsToClear = it->second.namespacePrefix;
    wasAuth = (it->second.role == proto::ClientRole::Authoritative) ||
              (_clientId == this->authoritativeClientId_);
    this->clients_.erase(it);
  }
  if (wasAuth)
  {
    this->authoritativePresent_ = false;
    this->authoritativeClientId_ = 0;
    this->ClearNamespace("world");
    this->worldEpoch_ += 1;
    this->worldLatestSeq_ = 0;
    return;
  }
  if (!nsToClear.empty() && nsToClear != "world")
  {
    this->ClearNamespace(nsToClear);
    this->namespaces_.erase(nsToClear);
  }
}

void FilamentWebApp::ApplySceneConfig(const proto::SceneConfigDelta &_cfg)
{
  if (!this->engine_)
    return;
  if (_cfg.has_ambient)
    this->engine_->SetAmbientColor(_cfg.ambient[0], _cfg.ambient[1], _cfg.ambient[2]);
  if (_cfg.has_background)
  {
    this->engine_->SetBackgroundColor(
        _cfg.background[0], _cfg.background[1], _cfg.background[2], _cfg.background[3]);
  }
  if (_cfg.has_sky)
  {
    this->sceneHasSkyConfig_ = true;
    this->sceneSkyEnabled_ = _cfg.sky_enabled;
    this->engine_->SetSkyEnabled(_cfg.sky_enabled);
  }

  for (const auto &kv : _cfg.properties)
  {
    if ((kv.key == "hdri_uri" || kv.key == "env_map") &&
        kv.type == proto::PropertyValueType::String && !kv.str_val.empty())
    {
      this->SetEnvMap(kv.str_val);
    }
  }
}

fsrv::MaterialParamsCache FilamentWebApp::BuildMaterialParams(
    const proto::MaterialUpsert &_m)
{
  fsrv::MaterialParamsCache p;
  for (int i = 0; i < 4; ++i)
    p.baseColor[i] = _m.diffuse[i];
  for (int i = 0; i < 3; ++i)
    p.emissive[i] = _m.emissive[i];
  p.roughness = std::clamp(_m.roughness, 0.04f, 1.0f);
  p.metallic = std::clamp(_m.metallic, 0.0f, 1.0f);
  p.transparency = std::clamp(_m.transparency, 0.0f, 1.0f);
  if (_m.alpha_mode == proto::AlphaMode::Blend && _m.diffuse[3] < 0.995f)
  {
    p.transparency =
        std::max(p.transparency, std::clamp(1.0f - _m.diffuse[3], 0.0f, 1.0f));
  }
  p.alphaCutoff = _m.alpha_cutoff;
  p.alphaMode = _m.alpha_mode;
  p.lightingEnabled = _m.lighting_enabled;
  p.depthCheckEnabled = _m.depth_check_enabled;
  p.depthWriteEnabled = _m.depth_write_enabled;
  p.doubleSided = _m.double_sided;
  p.castShadows = _m.cast_shadows;
  p.receiveShadows = _m.receive_shadows;
  p.renderOrder = _m.render_order;

  auto queueTex = [&](const proto::AssetRef &_ref, bool _srgb) -> std::string {
    if (_ref.uri.empty())
      return {};
    if (this->engine_ && !this->engine_->HasCachedTexture(_ref.uri, _srgb))
      this->RequestFetchTexture(_ref.uri, _srgb);
    return _ref.uri;
  };
  p.albedoPath = queueTex(_m.albedo_map, true);
  p.normalPath = queueTex(_m.normal_map, false);
  p.roughnessPath = queueTex(_m.roughness_map, false);
  p.metalnessPath = queueTex(_m.metalness_map, false);
  p.emissivePath = queueTex(_m.emissive_map, true);
  p.lightMapPath = queueTex(_m.light_map, true);

  for (const auto &kv : _m.properties)
  {
    float fv = 0.0f;
    bool hasF = false;
    if (kv.type == proto::PropertyValueType::Float32)
    {
      fv = kv.vec_val[0];
      hasF = true;
    }
    else if (kv.type == proto::PropertyValueType::Float64)
    {
      fv = static_cast<float>(kv.double_val);
      hasF = true;
    }
    else if (kv.type == proto::PropertyValueType::Int64)
    {
      fv = static_cast<float>(kv.int_val);
      hasF = true;
    }
    else if (kv.type == proto::PropertyValueType::String && !kv.str_val.empty())
    {
      char *endp = nullptr;
      fv = std::strtof(kv.str_val.c_str(), &endp);
      hasF = (endp != kv.str_val.c_str());
    }
    if (hasF && kv.key == proto::props::kClearcoat)
      p.clearcoat = std::clamp(fv, 0.0f, 1.0f);
    else if (hasF && kv.key == proto::props::kClearcoatRoughness)
      p.clearcoatRoughness = std::clamp(fv, 0.04f, 1.0f);
    else if (kv.key == proto::props::kAoMap &&
             kv.type == proto::PropertyValueType::String && !kv.str_val.empty())
    {
      proto::AssetRef aoRef;
      aoRef.uri = kv.str_val;
      p.aoPath = queueTex(aoRef, false);
    }
  }
  return p;
}

void FilamentWebApp::UpsertMaterial(
    NamespaceState &_ns, const proto::MaterialUpsert &_m)
{
  if (_m.material_id == 0)
    return;
  const bool existed = (_ns.materials.find(_m.material_id) != _ns.materials.end());
  MaterialRecord rec;
  rec.spec = _m;
  rec.params = this->BuildMaterialParams(_m);
  const fsrv::MaterialParamsCache updatedParams = rec.params;
  _ns.materials[_m.material_id] = std::move(rec);

  if (!this->engine_)
    return;

  auto refreshInSpace = [&](NamespaceState &_space) {
    bool anyUpdated = false;
    for (auto &[nid, nrec] : _space.nodes)
    {
      if (nrec.spec.material_id == _m.material_id)
      {
        nrec.baseMaterial = updatedParams;
        nrec.hasCustomMaterial = true;
        this->RefreshNodeVisual(_space, nrec, true);
        anyUpdated = true;
      }
    }
    for (auto &[gid, dgRec] : _space.dynamicGeoms)
    {
      bool matches = (dgRec.spec.material_id == _m.material_id);
      if (!matches && dgRec.spec.material_id == 0 &&
          dgRec.spec.parent_visual_id != 0)
      {
        if (const auto *pNode =
                this->FindNodeInScope(_space, dgRec.spec.parent_visual_id))
        {
          matches = (pNode->spec.material_id == _m.material_id);
        }
      }
      if (matches)
      {
        this->RefreshDynamicGeom(_space, dgRec);
        anyUpdated = true;
      }
    }
    if (anyUpdated)
      this->tlasDirty_ = true;
  };

  if (existed || !_ns.nodes.empty() || !_ns.dynamicGeoms.empty() ||
      _ns.prefix == "world")
  {
    refreshInSpace(_ns);
    if (_ns.prefix == "world")
    {
      for (auto &[name, space] : this->namespaces_)
      {
        if (name != "world")
          refreshInSpace(space);
      }
    }
  }
}

void FilamentWebApp::UpsertNode(
    NamespaceState &_ns, const proto::NodeUpsert &_n)
{
  if (_n.node_id == 0 || !this->engine_)
    return;

  this->DestroyNode(_ns, _n.node_id);

  NodeRecord rec;
  rec.spec = _n;
  rec.visual = this->engine_->CreateVisual();
  if (!rec.visual)
    return;

  rec.isGuiOverlay = IsGuiOnlyNodeSpec(_n);

  const MaterialRecord *matRec =
      (_n.material_id != 0) ? this->ResolveMaterial(_ns, _n.material_id) : nullptr;
  if (matRec)
  {
    rec.baseMaterial = matRec->params;
    rec.hasCustomMaterial = true;
  }

  rec.geomScale = ComputeGeomScale(_n.geom_kind, _n.geom_params);

  const EffectiveNodeState eff = this->ComputeEffectiveNodeState(_ns, rec);
  rec.isGuiOverlay = rec.isGuiOverlay || eff.isGuiOnly;
  rec.visual->visible = eff.visible;
  rec.visual->wireframe = eff.wireframe;
  rec.visual->castShadows = eff.castShadows;
  rec.visual->depthCheckEnabled = eff.depthCheck;
  rec.visual->transparency = eff.transparency;
  rec.visual->renderOrder = eff.renderOrder;
  rec.visual->visibilityFlags = eff.visFlags;
  rec.visual->label = _n.label;
  rec.visual->hasTemperature = _n.has_temperature;
  rec.visual->temperature = _n.has_temperature ? _n.temperature : 295.0f;
  rec.visual->laserRetro = 0.0f;
  for (const auto &kv : _n.properties)
  {
    if (kv.key == proto::props::kLaserRetro)
    {
      if (kv.type == proto::PropertyValueType::Float32)
        rec.visual->laserRetro = std::clamp(kv.vec_val[0], 0.0f, 2000.0f);
      else if (kv.type == proto::PropertyValueType::Float64)
        rec.visual->laserRetro =
            std::clamp(static_cast<float>(kv.double_val), 0.0f, 2000.0f);
      else if (kv.type == proto::PropertyValueType::Int64)
        rec.visual->laserRetro =
            std::clamp(static_cast<float>(kv.int_val), 0.0f, 2000.0f);
    }
  }

  fsrv::MaterialParamsCache attachMat;
  if (rec.hasCustomMaterial)
  {
    attachMat = rec.baseMaterial;
  }
  else
  {
    attachMat.baseColor[0] = attachMat.baseColor[1] = attachMat.baseColor[2] = 0.72f;
    attachMat.baseColor[3] = 1.0f;
    attachMat.roughness = 0.5f;
    attachMat.metallic = 0.0f;
  }
  if (eff.transparency > 0.001f)
    attachMat.transparency = std::max(attachMat.transparency, eff.transparency);
  if (!eff.depthCheck)
  {
    attachMat.depthCheckEnabled = false;
    attachMat.depthWriteEnabled = false;
  }
  const fsrv::MaterialParamsCache *customPtr =
      rec.hasCustomMaterial ? &attachMat : nullptr;

  switch (_n.geom_kind)
  {
    case proto::GeometryKind::Box:
    case proto::GeometryKind::Sphere:
    case proto::GeometryKind::Cylinder:
    case proto::GeometryKind::Capsule:
    case proto::GeometryKind::Cone:
    case proto::GeometryKind::Plane:
      this->engine_->AttachPrimitive(
          *rec.visual, _n.geom_kind, _n.geom_params, &attachMat);
      break;
    case proto::GeometryKind::MeshInline:
      if (_n.has_inline_mesh && !_n.inline_mesh.positions.empty())
      {
        this->engine_->AttachInlineMesh(
            *rec.visual, _n.inline_mesh.mesh_id, _n.inline_mesh, &attachMat);
      }
      break;
    case proto::GeometryKind::MeshUri:
      if (!_n.mesh_asset.uri.empty())
      {
        const std::string &uri = _n.mesh_asset.uri;
        std::string low = uri;
        for (char &c : low)
          c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        const bool isStl = (low.size() >= 4u && low.compare(low.size() - 4u, 4u, ".stl") == 0);
        if (isStl)
        {
          if (this->engine_->HasCachedCpuMesh(uri))
          {
            this->engine_->AttachStlFromMemory(
                *rec.visual, uri, nullptr, 0, &attachMat);
          }
          else
          {
            rec.pendingMeshUri = uri;
            this->RequestFetchStlMesh(uri);
          }
        }
        else if (this->engine_->HasCachedGltf(uri))
        {
          const std::unordered_map<std::string, std::vector<uint8_t>> noExt;
          this->engine_->AttachMeshFromMemory(
              *rec.visual, uri, nullptr, 0, noExt, customPtr);
        }
        else
        {
          rec.pendingMeshUri = uri;
          this->RequestFetchGltfMesh(uri);
        }
      }
      break;
    default:
      break;
  }

  // Keep primitive geomScale on geomEntity so child visuals/DynamicGeoms
  // parented to rootEntity are never distorted!
  this->engine_->SetVisualGeomScale(*rec.visual, rec.geomScale);
  const auto parentEnt = this->ResolveParentEntity(_ns, _n.parent_id);
  const gz::math::Vector3d localScale(
      _n.local_scale.x, _n.local_scale.y, _n.local_scale.z);
  this->engine_->SetVisualTransform(
      *rec.visual, parentEnt, FromWirePose(_n.local_pose), localScale);

  if (!rec.visual->primSlots.empty() && !rec.hasCustomMaterial &&
      (eff.transparency > 0.001f || !eff.depthCheck))
  {
    this->engine_->SetVisualTransparencyAndDepth(
        *rec.visual, eff.transparency, eff.depthCheck, nullptr);
  }
  rec.appliedDepthCheck = eff.depthCheck;
  rec.appliedTransparency = eff.transparency;

  this->engine_->ApplyVisualVisualState(
      *rec.visual, eff.visible, eff.visFlags, eff.wireframe,
      eff.castShadows, eff.depthCheck, eff.transparency, eff.renderOrder);

  if (_n.entity_id != 0)
  {
    auto &vec = _ns.entityToNodes[_n.entity_id];
    if (std::find(vec.begin(), vec.end(), _n.node_id) == vec.end())
      vec.push_back(_n.node_id);
  }
  _ns.nodes[_n.node_id] = std::move(rec);

  this->ReattachChildrenOf(_ns, _n.node_id);
}

bool FilamentWebApp::ApplyTransform(
    NamespaceState &_ns,
    const proto::TransformUpdate &_t,
    bool &_outVisualChanged)
{
  const auto pose = FromWirePose(_t.local_pose);
  const gz::math::Vector3d scale(_t.local_scale.x, _t.local_scale.y, _t.local_scale.z);

  if (auto it = _ns.nodes.find(_t.node_id); it != _ns.nodes.end())
  {
    auto &rec = it->second;
    const auto oldPose = FromWirePose(rec.spec.local_pose);
    const gz::math::Vector3d oldScale(
        rec.spec.local_scale.x, rec.spec.local_scale.y, rec.spec.local_scale.z);
    const bool reparentChanged = (_t.reparent && _t.parent_id != rec.spec.parent_id);
    const bool poseChanged = !PoseNearlyEqual(pose, oldPose);
    const bool scaleChanged = !ScaleNearlyEqual(scale, oldScale);

    const float linMag2 =
        _t.linear_velocity.x * _t.linear_velocity.x +
        _t.linear_velocity.y * _t.linear_velocity.y +
        _t.linear_velocity.z * _t.linear_velocity.z;
    const float angMag2 =
        _t.angular_velocity.x * _t.angular_velocity.x +
        _t.angular_velocity.y * _t.angular_velocity.y +
        _t.angular_velocity.z * _t.angular_velocity.z;
    rec.hasVelocity = (linMag2 > 1e-8f || angMag2 > 1e-8f);
    rec.linearVel.Set(_t.linear_velocity.x, _t.linear_velocity.y, _t.linear_velocity.z);
    rec.angularVel.Set(_t.angular_velocity.x, _t.angular_velocity.y, _t.angular_velocity.z);

    if (!poseChanged && !scaleChanged && !reparentChanged)
      return false;

    rec.spec.local_pose = _t.local_pose;
    rec.spec.local_scale = _t.local_scale;
    if (_t.reparent)
      rec.spec.parent_id = _t.parent_id;

    if (rec.visual)
    {
      const auto parentEnt = this->ResolveParentEntity(_ns, rec.spec.parent_id);
      this->engine_->SetVisualTransform(*rec.visual, parentEnt, pose, scale);
    }
    if (reparentChanged)
      this->RefreshSubtree(_ns, _t.node_id, false);

    // Only recompute poses for sensors whose ancestor chain contains _t.node_id.
    for (auto &[sid, srec] : _ns.sensors)
    {
      if (!srec || srec->spec.parent_id == 0)
        continue;
      bool isAncestor = false;
      uint64_t cur = srec->spec.parent_id;
      int guard = 0;
      while (cur != 0 && guard++ < 64)
      {
        if (cur == _t.node_id)
        {
          isAncestor = true;
          break;
        }
        const auto *pNode = this->FindNodeInScope(_ns, cur);
        if (!pNode)
          break;
        cur = pNode->spec.parent_id;
      }
      if (!isAncestor)
        continue;
      const gz::math::Pose3d swp =
          this->ComputeNodeWorldPose(_ns, srec->spec.parent_id) *
          FromWirePose(srec->spec.local_pose);
      srec->lastWorldPose = swp;
      if (srec->camView)
        this->engine_->SetCameraWorldPose(*srec->camView, swp);
    }
    _outVisualChanged = true;
    return true;
  }

  if (auto lit = _ns.lights.find(_t.node_id); lit != _ns.lights.end())
  {
    const auto oldPose = FromWirePose(lit->second.spec.local_pose);
    const bool reparentChanged =
        (_t.reparent && _t.parent_id != lit->second.spec.parent_id);
    if (!reparentChanged && PoseNearlyEqual(pose, oldPose))
      return false;

    lit->second.spec.local_pose = _t.local_pose;
    if (_t.reparent)
      lit->second.spec.parent_id = _t.parent_id;
    if (lit->second.handle)
    {
      const auto parentEnt = this->ResolveParentEntity(_ns, lit->second.spec.parent_id);
      this->engine_->SetLightPose(*lit->second.handle, parentEnt, pose);
    }
    _outVisualChanged = true;
    return false;
  }

  if (auto sit = _ns.sensors.find(_t.node_id); sit != _ns.sensors.end() && sit->second)
  {
    auto &rec = *sit->second;
    const auto oldPose = FromWirePose(rec.spec.local_pose);
    const bool reparentChanged = (_t.reparent && _t.parent_id != rec.spec.parent_id);
    if (!reparentChanged && PoseNearlyEqual(pose, oldPose))
      return false;

    rec.spec.local_pose = _t.local_pose;
    if (_t.reparent)
      rec.spec.parent_id = _t.parent_id;
    gz::math::Pose3d wp = pose;
    if (rec.spec.parent_id != 0)
      wp = this->ComputeNodeWorldPose(_ns, rec.spec.parent_id) * pose;
    rec.lastWorldPose = wp;
    if (rec.camView)
      this->engine_->SetCameraWorldPose(*rec.camView, wp);
    return false;
  }

  return false;
}

void FilamentWebApp::UpsertLight(
    NamespaceState &_ns, const proto::LightUpsert &_l)
{
  if (_l.light_id == 0 || !this->engine_)
    return;
  this->DestroyLight(_ns, _l.light_id);
  const auto parentEnt = this->ResolveParentEntity(_ns, _l.parent_id);
  auto handle = this->engine_->CreateLight(_l, parentEnt);
  if (!handle)
    return;
  LightRecord rec;
  rec.spec = _l;
  rec.handle = std::move(handle);
  _ns.lights[_l.light_id] = std::move(rec);
}

void FilamentWebApp::UpsertSensor(
    NamespaceState &_ns, const proto::SensorUpsert &_s)
{
  if (_s.sensor_id == 0 || !this->engine_)
    return;
  gz::math::Pose3d wp = FromWirePose(_s.local_pose);
  if (_s.parent_id != 0)
    wp = this->ComputeNodeWorldPose(_ns, _s.parent_id) * wp;

  if (auto it = _ns.sensors.find(_s.sensor_id); it != _ns.sensors.end() && it->second)
  {
    auto &existing = *it->second;
    if (existing.spec.kind == _s.kind)
    {
      existing.spec = _s;
      existing.lastWorldPose = wp;
      if (existing.camView)
        this->engine_->SetCameraWorldPose(*existing.camView, wp);
      return;
    }
    this->DestroySensor(_ns, _s.sensor_id);
  }

  auto rec = std::make_unique<SensorRecord>();
  rec->spec = _s;
  rec->namespacePrefix = _ns.prefix;
  rec->lastWorldPose = wp;
  _ns.sensors[_s.sensor_id] = std::move(rec);
}

void FilamentWebApp::UpsertDynamicGeom(
    NamespaceState &_ns, const proto::DynamicGeometryUpsert &_g)
{
  if (_g.geom_id == 0 || !this->engine_)
    return;
  auto &rec = _ns.dynamicGeoms[_g.geom_id];
  rec.spec = _g;
  this->RefreshDynamicGeom(_ns, rec);
}

void FilamentWebApp::ApplyVisualFlags(
    NamespaceState &_ns, const proto::VisualFlagsUpdate &_f)
{
  if (_f.mask_bits == 0 || !this->engine_)
    return;

  struct TargetRef
  {
    NamespaceState *space = nullptr;
    NodeRecord *rec = nullptr;
  };
  std::vector<TargetRef> targets;
  std::unordered_set<NodeRecord *> seen;
  auto addTarget = [&](NamespaceState &_space, NodeRecord *_rec) {
    if (_rec && seen.insert(_rec).second)
      targets.push_back({&_space, _rec});
  };

  // Prefer visual_id over entity_id so per-visual flag updates do not collide
  // with sibling visuals sharing an entity_id.
  if (_f.visual_id != 0)
  {
    if (auto nit = _ns.nodes.find(_f.visual_id); nit != _ns.nodes.end())
    {
      addTarget(_ns, &nit->second);
    }
    else if (_ns.prefix != "world")
    {
      if (auto *world = this->FindNamespace("world"))
      {
        if (auto wit = world->nodes.find(_f.visual_id); wit != world->nodes.end())
          addTarget(*world, &wit->second);
      }
    }
  }

  if (targets.empty() && _f.entity_id != 0)
  {
    auto collectByEntity = [&](NamespaceState &_space) {
      if (auto eit = _space.entityToNodes.find(_f.entity_id);
          eit != _space.entityToNodes.end())
      {
        for (uint64_t nid : eit->second)
        {
          if (auto nit = _space.nodes.find(nid); nit != _space.nodes.end())
            addTarget(_space, &nit->second);
        }
      }
    };
    collectByEntity(_ns);
    if (targets.empty() && _ns.prefix != "world")
    {
      if (auto *world = this->FindNamespace("world"))
        collectByEntity(*world);
    }
  }

  for (auto &[sp, rec] : targets)
  {
    if (!sp || !rec || !rec->visual)
      continue;
    if (_f.mask_bits & proto::kVisualFlagVisibilityMask)
    {
      rec->spec.visibility_flags = _f.visibility_mask;
      if (fsrv::IsGuiOnlyVisibilityFlags(_f.visibility_mask))
        rec->isGuiOverlay = true;
    }
    if (_f.mask_bits & proto::kVisualFlagVisible)
      rec->spec.visible = _f.visible;
    if (_f.mask_bits & proto::kVisualFlagWireframe)
      rec->spec.wireframe = _f.wireframe;

    bool forceMatRebuild = false;
    if ((_f.mask_bits & proto::kVisualFlagMaterial) && _f.material_id != 0)
    {
      const MaterialRecord *matRec = this->ResolveMaterial(_ns, _f.material_id);
      if (!matRec && sp != &_ns)
        matRec = this->ResolveMaterial(*sp, _f.material_id);
      if (matRec)
      {
        rec->baseMaterial = matRec->params;
        rec->hasCustomMaterial = true;
        rec->spec.material_id = _f.material_id;
        forceMatRebuild = true;

        if (rec->visual->renderableEntities.empty())
        {
          std::vector<uint64_t> stack{rec->spec.node_id};
          std::unordered_set<uint64_t> visited{rec->spec.node_id};
          while (!stack.empty())
          {
            const uint64_t pid = stack.back();
            stack.pop_back();
            for (auto &[cid, crec] : sp->nodes)
            {
              if (crec.spec.parent_id != pid || !visited.insert(cid).second)
                continue;
              if (!crec.isGuiOverlay &&
                  !fsrv::IsGuiOnlyVisibilityFlags(crec.spec.visibility_flags))
              {
                crec.baseMaterial = matRec->params;
                crec.hasCustomMaterial = true;
                crec.spec.material_id = _f.material_id;
                stack.push_back(cid);
              }
            }
          }
        }
      }
    }

    if (_f.mask_bits & proto::kVisualFlagDepthCheck)
      rec->spec.depth_check_enabled = _f.depth_check_enabled;
    if (_f.mask_bits & proto::kVisualFlagTransparency)
      rec->spec.transparency = std::clamp(_f.transparency_override, 0.0f, 1.0f);
    if (_f.mask_bits & proto::kVisualFlagCastShadows)
      rec->spec.cast_shadows = _f.cast_shadows;

    this->RefreshSubtree(*sp, rec->spec.node_id, forceMatRebuild);
  }
}

void FilamentWebApp::DestroyNode(NamespaceState &_ns, uint64_t _nodeId)
{
  auto it = _ns.nodes.find(_nodeId);
  if (it == _ns.nodes.end())
    return;
  if (it->second.spec.entity_id != 0)
  {
    if (auto eit = _ns.entityToNodes.find(it->second.spec.entity_id);
        eit != _ns.entityToNodes.end())
    {
      auto &vec = eit->second;
      vec.erase(std::remove(vec.begin(), vec.end(), _nodeId), vec.end());
      if (vec.empty())
        _ns.entityToNodes.erase(eit);
    }
  }
  if (this->engine_ && it->second.visual)
    this->engine_->DestroyVisual(it->second.visual);
  _ns.nodes.erase(it);
}

void FilamentWebApp::DestroyLight(NamespaceState &_ns, uint64_t _lightId)
{
  auto it = _ns.lights.find(_lightId);
  if (it == _ns.lights.end())
    return;
  if (this->engine_ && it->second.handle)
    this->engine_->DestroyLight(it->second.handle);
  _ns.lights.erase(it);
}

void FilamentWebApp::DestroySensor(NamespaceState &_ns, uint64_t _sensorId)
{
  auto it = _ns.sensors.find(_sensorId);
  if (it == _ns.sensors.end())
    return;
  if (this->engine_ && it->second && it->second->camView)
    this->engine_->DestroyCameraView(it->second->camView);
  this->sensorPool_.RemoveSensor(_sensorId);
  _ns.sensors.erase(it);
}

void FilamentWebApp::DestroyMaterial(NamespaceState &_ns, uint64_t _matId)
{
  _ns.materials.erase(_matId);
}

void FilamentWebApp::DestroyDynamicGeom(NamespaceState &_ns, uint64_t _geomId)
{
  auto it = _ns.dynamicGeoms.find(_geomId);
  if (it == _ns.dynamicGeoms.end())
    return;
  if (this->engine_ && it->second.handle)
    this->engine_->DestroyDynamicGeom(it->second.handle);
  _ns.dynamicGeoms.erase(it);
}

// ============================================================================
// Async HTTP Asset Fetching
// ============================================================================

std::string FilamentWebApp::BuildAssetResolveUrl(
    const std::string &_uri, bool _jsonMode) const
{
  char resolvedBuf[2048];
  const int rlen =
      js_resolve_static_asset_url(_uri.c_str(), resolvedBuf, sizeof(resolvedBuf));
  if (rlen > 0)
    return std::string(resolvedBuf, static_cast<size_t>(rlen));

  if (_uri.rfind("http://", 0) == 0 || _uri.rfind("https://", 0) == 0 ||
      _uri.rfind("blob:", 0) == 0 || _uri.rfind("data:", 0) == 0)
  {
    return _uri;
  }
  if (!_uri.empty() && _uri[0] == '/')
  {
    std::string url = this->assetBaseUrl_.empty() ? _uri : (this->assetBaseUrl_ + _uri);
    if (_jsonMode && url.find("/assets/resolve") != std::string::npos &&
        url.find("mode=json") == std::string::npos)
    {
      url += (url.find('?') != std::string::npos) ? "&mode=json" : "?mode=json";
    }
    return url;
  }
  const std::string root = this->assetBaseUrl_.empty()
                               ? "/assets/resolve"
                               : (this->assetBaseUrl_ + "/assets/resolve");
  std::string url = root + "?uri=" + PercentEncodeUri(_uri);
  if (_jsonMode)
    url += "&mode=json";
  return url;
}

void FilamentWebApp::RequestFetchHdr(const std::string &_uriOrUrl)
{
  const std::string key = "hdr:" + _uriOrUrl;
  if (this->inflightKeys_.count(key) > 0)
    return;
  this->inflightKeys_.insert(key);
  const uint32_t id = this->nextFetchId_++;
  this->inflightById_[id] = {FetchKind::Hdr, _uriOrUrl};
  const std::string url = this->BuildAssetResolveUrl(_uriOrUrl, false);
  js_fetch_single_asset(id, url.c_str());
}

void FilamentWebApp::RequestFetchGltfMesh(const std::string &_uri)
{
  const std::string key = "gltf:" + _uri;
  if (this->inflightKeys_.count(key) > 0 || this->failedKeys_.count(key) > 0)
    return;
  this->inflightKeys_.insert(key);
  const uint32_t id = this->nextFetchId_++;
  this->inflightById_[id] = {FetchKind::GltfMesh, _uri};
  const std::string url = this->BuildAssetResolveUrl(_uri, false);
  const std::string jsonUrl = this->BuildAssetResolveUrl(_uri, true);
  js_fetch_gltf_bundle(id, url.c_str(), jsonUrl.c_str());
}

void FilamentWebApp::RequestFetchStlMesh(const std::string &_uri)
{
  const std::string key = "stl:" + _uri;
  if (this->inflightKeys_.count(key) > 0 || this->failedKeys_.count(key) > 0)
    return;
  this->inflightKeys_.insert(key);
  const uint32_t id = this->nextFetchId_++;
  this->inflightById_[id] = {FetchKind::StlMesh, _uri};
  const std::string url = this->BuildAssetResolveUrl(_uri, false);
  js_fetch_single_asset(id, url.c_str());
}

void FilamentWebApp::RequestFetchTexture(const std::string &_uri, bool _srgb)
{
  const std::string key = (_srgb ? "texs:" : "texl:") + _uri;
  if (this->inflightKeys_.count(key) > 0 || this->failedKeys_.count(key) > 0)
    return;
  this->inflightKeys_.insert(key);
  const uint32_t id = this->nextFetchId_++;
  this->inflightById_[id] = {
      _srgb ? FetchKind::TextureSrgb : FetchKind::TextureLinear, _uri};
  const std::string url = this->BuildAssetResolveUrl(_uri, false);
  js_fetch_single_asset(id, url.c_str());
}

void FilamentWebApp::OnFetchedSingleAsset(
    uint32_t _reqId, bool _ok, const uint8_t *_data, size_t _len)
{
  auto it = this->inflightById_.find(_reqId);
  if (it == this->inflightById_.end())
    return;
  const FetchRequestMeta meta = it->second;
  this->inflightById_.erase(it);

  const char *pfx =
      (meta.kind == FetchKind::Hdr) ? "hdr:"
      : (meta.kind == FetchKind::StlMesh ? "stl:"
         : (meta.kind == FetchKind::TextureSrgb ? "texs:" : "texl:"));
  this->inflightKeys_.erase(std::string(pfx) + meta.cacheKey);

  CompletedFetch cf;
  cf.kind = meta.kind;
  cf.cacheKey = meta.cacheKey;
  cf.ok = _ok && _data && _len > 0;
  if (cf.ok)
    cf.mainBytes.assign(_data, _data + _len);
  else
    this->failedKeys_.insert(std::string(pfx) + meta.cacheKey);
  this->completedFetches_.push_back(std::move(cf));
}

void FilamentWebApp::OnFetchedGltfBundle(
    uint32_t _reqId,
    bool _ok,
    const uint8_t *_mainData,
    size_t _mainLen,
    const std::vector<std::pair<std::string, std::vector<uint8_t>>> &_extFiles)
{
  auto it = this->inflightById_.find(_reqId);
  if (it == this->inflightById_.end())
    return;
  const FetchRequestMeta meta = it->second;
  this->inflightById_.erase(it);
  this->inflightKeys_.erase("gltf:" + meta.cacheKey);

  CompletedFetch cf;
  cf.kind = FetchKind::GltfMesh;
  cf.cacheKey = meta.cacheKey;
  cf.ok = _ok && _mainData && _mainLen > 0;
  if (cf.ok)
  {
    cf.mainBytes.assign(_mainData, _mainData + _mainLen);
    for (const auto &kv : _extFiles)
      cf.extFiles.emplace(kv.first, kv.second);
  }
  else
  {
    this->failedKeys_.insert("gltf:" + meta.cacheKey);
  }
  this->completedFetches_.push_back(std::move(cf));
}

void FilamentWebApp::DrainCompletedFetches()
{
  if (!this->engine_ || this->completedFetches_.empty())
    return;

  // Upload at most 1 heavy glTF/GLB per rAF tick so large multi-asset scenes
  // (e.g., 487k-tri Warehouse) stream in progressively without stalling rAF.
  bool processedHeavyGltf = false;
  bool anyApplied = false;
  while (!this->completedFetches_.empty())
  {
    if (processedHeavyGltf &&
        this->completedFetches_.front().kind == FetchKind::GltfMesh)
    {
      break;
    }
    CompletedFetch cf = std::move(this->completedFetches_.front());
    this->completedFetches_.pop_front();
    if (!cf.ok || cf.mainBytes.empty())
      continue;

    if (cf.kind == FetchKind::Hdr)
    {
      if (cf.cacheKey == this->requestedEnvMapUrl_ || this->requestedEnvMapUrl_.empty())
      {
        if (this->engine_->LoadEnvironmentHdrFromMemory(
                cf.cacheKey, cf.mainBytes.data(), cf.mainBytes.size(), true))
        {
          this->engine_->SetSkyEnabled(
              !this->sceneHasSkyConfig_ || this->sceneSkyEnabled_);
          anyApplied = true;
        }
      }
    }
    else if (cf.kind == FetchKind::TextureSrgb || cf.kind == FetchKind::TextureLinear)
    {
      const bool srgb = (cf.kind == FetchKind::TextureSrgb);
      this->engine_->LoadTexture2DFromMemory(
          cf.cacheKey, cf.mainBytes.data(), cf.mainBytes.size(), srgb);
      anyApplied = true;
      // Re-apply material override to any node referencing this texture
      for (auto &[nsName, ns] : this->namespaces_)
      {
        for (auto &[nid, rec] : ns.nodes)
        {
          if (!rec.visual || !rec.hasCustomMaterial)
            continue;
          const auto &m = rec.baseMaterial;
          if (m.albedoPath == cf.cacheKey || m.normalPath == cf.cacheKey ||
              m.roughnessPath == cf.cacheKey || m.metalnessPath == cf.cacheKey ||
              m.emissivePath == cf.cacheKey || m.lightMapPath == cf.cacheKey ||
              m.aoPath == cf.cacheKey)
          {
            this->RefreshNodeVisual(ns, rec, true);
          }
        }
      }
    }
    else if (cf.kind == FetchKind::StlMesh)
    {
      bool attachedAny = false;
      for (auto &[nsName, ns] : this->namespaces_)
      {
        for (auto &[nid, rec] : ns.nodes)
        {
          if (rec.pendingMeshUri != cf.cacheKey || !rec.visual)
            continue;
          const fsrv::MaterialParamsCache *matPtr =
              rec.hasCustomMaterial ? &rec.baseMaterial : nullptr;
          if (this->engine_->AttachStlFromMemory(
                  *rec.visual, cf.cacheKey, cf.mainBytes.data(),
                  cf.mainBytes.size(), matPtr))
          {
            rec.pendingMeshUri.clear();
            this->engine_->SetVisualGeomScale(*rec.visual, rec.geomScale);
            const auto parentEnt = this->ResolveParentEntity(ns, rec.spec.parent_id);
            const gz::math::Vector3d localScale(
                rec.spec.local_scale.x, rec.spec.local_scale.y,
                rec.spec.local_scale.z);
            this->engine_->SetVisualTransform(
                *rec.visual, parentEnt, FromWirePose(rec.spec.local_pose),
                localScale);
            this->RefreshNodeVisual(ns, rec, true);
            attachedAny = true;
          }
        }
      }
      if (attachedAny)
      {
        this->tlasDirty_ = true;
        if (this->selectedEntityId_ != 0)
          this->selectionOverlayDirty_ = true;
        anyApplied = true;
      }
    }
    else if (cf.kind == FetchKind::GltfMesh)
    {
      processedHeavyGltf = true;
      bool attachedAny = false;
      for (auto &[nsName, ns] : this->namespaces_)
      {
        for (auto &[nid, rec] : ns.nodes)
        {
          if (rec.pendingMeshUri != cf.cacheKey || !rec.visual)
            continue;
          const fsrv::MaterialParamsCache *matPtr =
              rec.hasCustomMaterial ? &rec.baseMaterial : nullptr;
          if (this->engine_->AttachMeshFromMemory(
                  *rec.visual, cf.cacheKey, cf.mainBytes.data(),
                  cf.mainBytes.size(), cf.extFiles, matPtr))
          {
            rec.pendingMeshUri.clear();
            this->engine_->SetVisualGeomScale(*rec.visual, rec.geomScale);
            const auto parentEnt = this->ResolveParentEntity(ns, rec.spec.parent_id);
            const gz::math::Vector3d localScale(
                rec.spec.local_scale.x, rec.spec.local_scale.y,
                rec.spec.local_scale.z);
            this->engine_->SetVisualTransform(
                *rec.visual, parentEnt, FromWirePose(rec.spec.local_pose),
                localScale);
            const auto eff = this->ComputeEffectiveNodeState(ns, rec);
            const bool needMat =
                rec.hasCustomMaterial || (eff.transparency > 0.001f) || !eff.depthCheck;
            this->RefreshNodeVisual(ns, rec, needMat);
            attachedAny = true;
          }
        }
      }
      if (attachedAny)
      {
        this->tlasDirty_ = true;
        if (this->selectedEntityId_ != 0)
          this->selectionOverlayDirty_ = true;
        anyApplied = true;
      }
    }
    cf.mainBytes.clear();
    cf.mainBytes.shrink_to_fit();
    cf.extFiles.clear();
  }
  if (anyApplied)
    this->MarkViewportDirty(3);
}

// ============================================================================
// Hierarchy & BVH Helpers
// ============================================================================

FilamentWebApp::NamespaceState &FilamentWebApp::GetOrCreateNamespace(
    const std::string &_prefix)
{
  auto &ns = this->namespaces_[_prefix];
  if (ns.prefix.empty())
    ns.prefix = _prefix;
  return ns;
}

FilamentWebApp::NamespaceState *FilamentWebApp::FindNamespace(
    const std::string &_prefix)
{
  auto it = this->namespaces_.find(_prefix);
  return (it == this->namespaces_.end()) ? nullptr : &it->second;
}

const FilamentWebApp::NamespaceState *FilamentWebApp::FindNamespace(
    const std::string &_prefix) const
{
  auto it = this->namespaces_.find(_prefix);
  return (it == this->namespaces_.end()) ? nullptr : &it->second;
}

const FilamentWebApp::NodeRecord *FilamentWebApp::FindNodeInScope(
    const NamespaceState &_ns, uint64_t _nodeId) const
{
  if (_nodeId == 0)
    return nullptr;
  if (auto it = _ns.nodes.find(_nodeId); it != _ns.nodes.end())
    return &it->second;
  if (_ns.prefix != "world")
  {
    if (const auto *world = this->FindNamespace("world"))
    {
      if (auto it = world->nodes.find(_nodeId); it != world->nodes.end())
        return &it->second;
    }
  }
  return nullptr;
}

::utils::Entity FilamentWebApp::ResolveParentEntity(
    const NamespaceState &_ns, uint64_t _parentId) const
{
  if (const auto *rec = this->FindNodeInScope(_ns, _parentId); rec && rec->visual)
    return rec->visual->rootEntity;
  return {};
}

const FilamentWebApp::MaterialRecord *FilamentWebApp::ResolveMaterial(
    const NamespaceState &_ns, uint64_t _matId) const
{
  if (_matId == 0)
    return nullptr;
  if (auto it = _ns.materials.find(_matId); it != _ns.materials.end())
    return &it->second;
  if (_ns.prefix != "world")
  {
    if (const auto *world = this->FindNamespace("world"))
    {
      if (auto it = world->materials.find(_matId); it != world->materials.end())
        return &it->second;
    }
  }
  return nullptr;
}

gz::math::Matrix4d FilamentWebApp::ComputeNodeWorldMatrix(
    const NamespaceState &_ns,
    uint64_t _nodeId,
    bool _includeLeafGeomScale) const
{
  std::vector<const NodeRecord *> chain;
  uint64_t cur = _nodeId;
  int guard = 0;
  while (cur != 0 && guard++ < 64)
  {
    const auto *rec = this->FindNodeInScope(_ns, cur);
    if (!rec)
      break;
    chain.push_back(rec);
    cur = rec->spec.parent_id;
  }
  gz::math::Matrix4d m = gz::math::Matrix4d::Identity;
  for (size_t i = chain.size(); i-- > 0;)
  {
    const auto &rec = *chain[i];
    gz::math::Vector3d s(
        rec.spec.local_scale.x, rec.spec.local_scale.y, rec.spec.local_scale.z);
    if (_includeLeafGeomScale && i == 0u)
    {
      s.X() *= rec.geomScale.X();
      s.Y() *= rec.geomScale.Y();
      s.Z() *= rec.geomScale.Z();
    }
    m = m * MakeTrsMatrix(FromWirePose(rec.spec.local_pose), s);
  }
  return m;
}

FilamentWebApp::EffectiveNodeState
FilamentWebApp::ComputeEffectiveNodeState(
    const NamespaceState &_ns, const NodeRecord &_rec) const
{
  std::vector<const NodeRecord *> chain;
  chain.push_back(&_rec);
  uint64_t cur = _rec.spec.parent_id;
  for (int depth = 0; depth < 64 && cur != 0; ++depth)
  {
    const NodeRecord *parent = this->FindNodeInScope(_ns, cur);
    if (!parent || parent == &_rec)
      break;
    chain.push_back(parent);
    cur = parent->spec.parent_id;
  }

  EffectiveNodeState eff;
  for (size_t i = chain.size(); i-- > 0;)
  {
    const NodeRecord *node = chain[i];
    const uint32_t rawVf = node->spec.visibility_flags;
    const uint32_t vf =
        (node->isGuiOverlay && !fsrv::IsGuiOnlyVisibilityFlags(rawVf))
            ? 0x1u
            : ((rawVf != 0u) ? rawVf : 0xFFFFFFFFu);
    if (fsrv::IsGuiOnlyVisibilityFlags(eff.visFlags))
    {
      if (fsrv::IsGuiOnlyVisibilityFlags(vf))
        eff.visFlags = ((eff.visFlags & vf) != 0u) ? (eff.visFlags & vf) : vf;
    }
    else if (fsrv::IsGuiOnlyVisibilityFlags(vf))
    {
      eff.visFlags = vf;
    }
    else
    {
      const uint32_t next = eff.visFlags & vf;
      eff.visFlags = (next != 0u) ? next : vf;
    }
  }
  const bool leafGuiOnly = fsrv::IsGuiOnlyVisibilityFlags(eff.visFlags);
  eff.isGuiOnly = leafGuiOnly;

  bool ancestorGuiOnly = false;
  for (size_t i = chain.size(); i-- > 0;)
  {
    const NodeRecord *node = chain[i];
    const bool isLeaf = (i == 0u);
    if (node->isGuiOverlay ||
        fsrv::IsGuiOnlyVisibilityFlags(node->spec.visibility_flags))
    {
      ancestorGuiOnly = true;
    }

    eff.visible = eff.visible && node->spec.visible;

    const bool bleedProtected = (!isLeaf && leafGuiOnly && !ancestorGuiOnly);
    if (!bleedProtected)
    {
      eff.wireframe = eff.wireframe || node->spec.wireframe;
      eff.transparency = std::max(
          eff.transparency, std::clamp(node->spec.transparency, 0.0f, 1.0f));
      eff.depthCheck = eff.depthCheck && node->spec.depth_check_enabled;
      eff.castShadows = eff.castShadows && node->spec.cast_shadows;
    }
  }

  const MaterialRecord *matRec =
      (_rec.spec.material_id != 0)
          ? this->ResolveMaterial(_ns, _rec.spec.material_id)
          : nullptr;
  const fsrv::MaterialParamsCache *effMat =
      matRec ? &matRec->params
             : (_rec.hasCustomMaterial ? &_rec.baseMaterial : nullptr);
  if (effMat)
  {
    eff.depthCheck = eff.depthCheck && effMat->depthCheckEnabled;
    eff.castShadows = eff.castShadows && effMat->castShadows;
    eff.transparency =
        std::max(eff.transparency, std::clamp(effMat->transparency, 0.0f, 1.0f));
    eff.renderOrder = effMat->renderOrder;
  }
  if (eff.isGuiOnly)
    eff.castShadows = false;
  return eff;
}

void FilamentWebApp::RefreshNodeVisual(
    NamespaceState &_ns, NodeRecord &_rec, bool _forceRebuildMat)
{
  if (!this->engine_ || !_rec.visual)
    return;

  const EffectiveNodeState eff = this->ComputeEffectiveNodeState(_ns, _rec);
  const bool matChanged =
      _forceRebuildMat ||
      (eff.depthCheck != _rec.appliedDepthCheck) ||
      (std::abs(eff.transparency - _rec.appliedTransparency) > 1e-4f);

  if (matChanged && !_rec.visual->primSlots.empty())
  {
    const MaterialRecord *matRec =
        (_rec.spec.material_id != 0)
            ? this->ResolveMaterial(_ns, _rec.spec.material_id)
            : nullptr;
    const fsrv::MaterialParamsCache *explicitMat =
        matRec ? &matRec->params
               : (_rec.hasCustomMaterial ? &_rec.baseMaterial : nullptr);
    this->engine_->SetVisualTransparencyAndDepth(
        *_rec.visual, eff.transparency, eff.depthCheck, explicitMat);
  }
  _rec.appliedDepthCheck = eff.depthCheck;
  _rec.appliedTransparency = eff.transparency;

  this->engine_->ApplyVisualVisualState(
      *_rec.visual, eff.visible, eff.visFlags, eff.wireframe, eff.castShadows,
      eff.depthCheck, eff.transparency, eff.renderOrder);
}

void FilamentWebApp::RefreshDynamicGeom(
    NamespaceState &_ns, DynamicGeomRecord &_dgRec)
{
  if (!this->engine_ || _dgRec.spec.geom_id == 0)
    return;

  const auto &g = _dgRec.spec;
  const auto parentEnt = this->ResolveParentEntity(_ns, g.parent_visual_id);
  const MaterialRecord *matRec =
      (g.material_id != 0) ? this->ResolveMaterial(_ns, g.material_id)
                           : nullptr;
  bool depthCheck = true;
  bool visible = true;
  uint32_t visFlags = 0xFFFFFFFFu;
  if (g.parent_visual_id != 0)
  {
    if (const auto *pNode = this->FindNodeInScope(_ns, g.parent_visual_id))
    {
      const EffectiveNodeState peff =
          this->ComputeEffectiveNodeState(_ns, *pNode);
      depthCheck = peff.depthCheck;
      visible = peff.visible;
      visFlags = peff.visFlags;
      if (!matRec && pNode->spec.material_id != 0)
        matRec = this->ResolveMaterial(_ns, pNode->spec.material_id);
    }
  }

  _dgRec.handle = this->engine_->CreateOrUpdateDynamicGeom(
      std::move(_dgRec.handle), parentEnt, g,
      matRec ? &matRec->params : nullptr, depthCheck, visible, visFlags);
}

void FilamentWebApp::RefreshSubtree(
    NamespaceState &_ns, uint64_t _rootNodeId, bool _forceRebuildMat)
{
  if (!this->engine_ || _rootNodeId == 0)
    return;

  auto refreshInSpace = [&](NamespaceState &_space,
                            const std::vector<uint64_t> &_seeds,
                            bool _includeSelf) {
    std::vector<uint64_t> stack;
    std::unordered_set<uint64_t> visited;
    for (uint64_t s : _seeds)
    {
      if (visited.insert(s).second)
        stack.push_back(s);
    }

    while (!stack.empty())
    {
      const uint64_t nid = stack.back();
      stack.pop_back();

      if (_includeSelf || nid != _rootNodeId)
      {
        if (auto nit = _space.nodes.find(nid); nit != _space.nodes.end())
          this->RefreshNodeVisual(_space, nit->second, _forceRebuildMat);
      }

      for (auto &[gid, dgRec] : _space.dynamicGeoms)
      {
        if (dgRec.spec.parent_visual_id == nid)
          this->RefreshDynamicGeom(_space, dgRec);
      }

      for (auto &[cid, crec] : _space.nodes)
      {
        if (crec.spec.parent_id == nid && visited.insert(cid).second)
          stack.push_back(cid);
      }
    }
  };

  refreshInSpace(_ns, {_rootNodeId}, true);

  if (_ns.prefix == "world")
  {
    std::vector<uint64_t> worldIds{_rootNodeId};
    std::unordered_set<uint64_t> wSeen{_rootNodeId};
    for (size_t idx = 0; idx < worldIds.size(); ++idx)
    {
      const uint64_t pid = worldIds[idx];
      for (const auto &[cid, crec] : _ns.nodes)
      {
        if (crec.spec.parent_id == pid && wSeen.insert(cid).second)
          worldIds.push_back(cid);
      }
    }
    for (auto &[name, space] : this->namespaces_)
    {
      if (name != "world")
        refreshInSpace(space, worldIds, false);
    }
  }
}

void FilamentWebApp::ReattachChildrenOf(
    NamespaceState &_ns, uint64_t _parentId)
{
  if (!this->engine_ || _parentId == 0)
    return;

  auto reattachInSpace = [&](NamespaceState &_space) {
    const auto parentEnt = this->ResolveParentEntity(_space, _parentId);
    if (parentEnt.isNull())
      return;

    for (auto &[cid, crec] : _space.nodes)
    {
      if (crec.spec.parent_id == _parentId && crec.visual)
      {
        const gz::math::Vector3d localScale(
            crec.spec.local_scale.x, crec.spec.local_scale.y,
            crec.spec.local_scale.z);
        this->engine_->SetVisualTransform(
            *crec.visual, parentEnt, FromWirePose(crec.spec.local_pose),
            localScale);
        this->RefreshSubtree(_space, cid, false);
      }
    }

    for (auto &[lid, lrec] : _space.lights)
    {
      if (lrec.spec.parent_id == _parentId && lrec.handle)
      {
        this->engine_->SetLightPose(
            *lrec.handle, parentEnt, FromWirePose(lrec.spec.local_pose));
      }
    }

    for (auto &[gid, dgRec] : _space.dynamicGeoms)
    {
      if (dgRec.spec.parent_visual_id == _parentId)
      {
        if (dgRec.handle)
          this->engine_->SetDynamicGeomParent(*dgRec.handle, parentEnt);
        this->RefreshDynamicGeom(_space, dgRec);
      }
    }

    for (auto &[sid, srec] : _space.sensors)
    {
      if (srec && srec->spec.parent_id == _parentId)
      {
        const gz::math::Pose3d swp =
            this->ComputeNodeWorldPose(_space, _parentId) *
            FromWirePose(srec->spec.local_pose);
        srec->lastWorldPose = swp;
        if (srec->camView)
          this->engine_->SetCameraWorldPose(*srec->camView, swp);
      }
    }
  };

  reattachInSpace(_ns);
  if (_ns.prefix == "world")
  {
    for (auto &[name, space] : this->namespaces_)
    {
      if (name != "world")
        reattachInSpace(space);
    }
  }
}

gz::math::Pose3d FilamentWebApp::ComputeNodeWorldPose(
    const NamespaceState &_ns, uint64_t _nodeId) const
{
  std::vector<const NodeRecord *> chain;
  uint64_t cur = _nodeId;
  int guard = 0;
  while (cur != 0 && guard++ < 64)
  {
    const auto *rec = this->FindNodeInScope(_ns, cur);
    if (!rec)
      break;
    chain.push_back(rec);
    cur = rec->spec.parent_id;
  }
  gz::math::Pose3d p = gz::math::Pose3d::Zero;
  for (auto it = chain.rbegin(); it != chain.rend(); ++it)
    p = p * FromWirePose((*it)->spec.local_pose);
  return p;
}

uint64_t FilamentWebApp::ResolveEffectiveEntityId(
    const NamespaceState &_ns, uint64_t _nodeId) const
{
  uint64_t cur = _nodeId;
  int guard = 0;
  while (cur != 0 && guard++ < 64)
  {
    const auto *rec = this->FindNodeInScope(_ns, cur);
    if (!rec)
      break;
    if (rec->spec.entity_id != 0)
      return rec->spec.entity_id;
    cur = rec->spec.parent_id;
  }
  return 0;
}

FilamentWebApp::SensorRecord *FilamentWebApp::FindSensor(
    uint64_t _clientId, uint64_t _sensorId)
{
  if (auto cit = this->clients_.find(_clientId); cit != this->clients_.end())
  {
    if (auto *ns = this->FindNamespace(cit->second.namespacePrefix))
    {
      if (auto sit = ns->sensors.find(_sensorId); sit != ns->sensors.end() && sit->second)
        return sit->second.get();
    }
  }
  if (auto *world = this->FindNamespace("world"))
  {
    if (auto sit = world->sensors.find(_sensorId); sit != world->sensors.end() && sit->second)
      return sit->second.get();
  }
  for (auto &[name, ns] : this->namespaces_)
  {
    if (auto sit = ns.sensors.find(_sensorId); sit != ns.sensors.end() && sit->second)
      return sit->second.get();
  }
  return nullptr;
}

void FilamentWebApp::CollectAllActiveVisuals(
    std::vector<fsrv::FilamentVisualHandle *> &_out)
{
  _out.clear();
  for (auto &[name, ns] : this->namespaces_)
  {
    for (auto &[nid, rec] : ns.nodes)
    {
      if (!rec.visual || !rec.visual->inScene || rec.visual->primSlots.empty())
        continue;
      if (rec.isGuiOverlay ||
          fsrv::IsGuiOnlyVisibilityFlags(rec.visual->visibilityFlags))
      {
        continue;
      }
      _out.push_back(rec.visual.get());
    }
  }
}

void FilamentWebApp::EnsureTlasBuilt()
{
  if (!this->tlasDirty_ || !this->engine_)
    return;

  std::vector<fsrv::TlasInstance> instances;
  for (auto &[nsName, ns] : this->namespaces_)
  {
    for (auto &[nid, rec] : ns.nodes)
    {
      if (!rec.visual)
        continue;
      const EffectiveNodeState eff = this->ComputeEffectiveNodeState(ns, rec);
      if (!eff.visible)
        continue;
      if (eff.isGuiOnly && (eff.visFlags & 0x2u) == 0u)
        continue;
      if (rec.visual->blasList.empty())
        continue;

      const gz::math::Matrix4d wm = this->ComputeNodeWorldMatrix(ns, nid, true);
      const fsrv::BvhMat4 bvhWm = fsrv::BvhMat4::FromGz(wm);
      const fsrv::BvhMat4 bvhInv = fsrv::BvhMat4::FromGz(wm.Inverse());
      const uint64_t effEntityId = this->ResolveEffectiveEntityId(ns, nid);

      for (const auto &blas : rec.visual->blasList)
      {
        if (!blas || blas->Empty())
          continue;
        fsrv::TlasInstance inst;
        inst.localFromWorld = bvhInv;
        inst.worldFromLocal = bvhWm;
        inst.entityId = effEntityId;
        inst.nodeId = nid;
        inst.visibilityFlags = eff.visFlags;
        inst.isGuiOnly = eff.isGuiOnly;
        inst.label = rec.visual->label;
        inst.reflectance = rec.visual->laserRetro;
        inst.hasVelocity = rec.hasVelocity;
        inst.linVel = {
            static_cast<float>(rec.linearVel.X()),
            static_cast<float>(rec.linearVel.Y()),
            static_cast<float>(rec.linearVel.Z())};
        inst.angVel = {
            static_cast<float>(rec.angularVel.X()),
            static_cast<float>(rec.angularVel.Y()),
            static_cast<float>(rec.angularVel.Z())};
        inst.blas = blas;
        inst.name = rec.spec.name;

        const fsrv::BvhAabb &lb = blas->LocalAabb();
        const float xs[2] = {lb.bmin.x, lb.bmax.x};
        const float ys[2] = {lb.bmin.y, lb.bmax.y};
        const float zs[2] = {lb.bmin.z, lb.bmax.z};
        for (int ix = 0; ix < 2; ++ix)
          for (int iy = 0; iy < 2; ++iy)
            for (int iz = 0; iz < 2; ++iz)
              inst.worldAabb.Expand(bvhWm.TransformPoint({xs[ix], ys[iy], zs[iz]}));

        instances.push_back(std::move(inst));
      }
    }

    for (auto &[gid, dgRec] : ns.dynamicGeoms)
    {
      if (!dgRec.handle || !dgRec.handle->visible || !dgRec.handle->triBlas ||
          dgRec.handle->triBlas->Empty())
      {
        continue;
      }
      const bool dgGuiOnly =
          fsrv::IsGuiOnlyVisibilityFlags(dgRec.handle->visibilityFlags);
      if (dgGuiOnly && (dgRec.handle->visibilityFlags & 0x2u) == 0u)
        continue;
      const gz::math::Matrix4d wm =
          (dgRec.spec.parent_visual_id != 0)
              ? this->ComputeNodeWorldMatrix(ns, dgRec.spec.parent_visual_id, false)
              : gz::math::Matrix4d::Identity;
      const fsrv::BvhMat4 bvhWm = fsrv::BvhMat4::FromGz(wm);
      const fsrv::BvhMat4 bvhInv = fsrv::BvhMat4::FromGz(wm.Inverse());

      fsrv::TlasInstance inst;
      inst.nodeId = dgRec.spec.parent_visual_id != 0
                        ? dgRec.spec.parent_visual_id : gid;
      inst.entityId = (dgRec.spec.parent_visual_id != 0)
                          ? this->ResolveEffectiveEntityId(
                                ns, dgRec.spec.parent_visual_id)
                          : 0u;
      inst.visibilityFlags = dgRec.handle->visibilityFlags;
      inst.isGuiOnly = dgGuiOnly;
      inst.worldFromLocal = bvhWm;
      inst.localFromWorld = bvhInv;
      inst.blas = dgRec.handle->triBlas;
      inst.name = "dynamic_geom_" + std::to_string(gid);

      const fsrv::BvhAabb &lb = inst.blas->LocalAabb();
      const float xs[2] = {lb.bmin.x, lb.bmax.x};
      const float ys[2] = {lb.bmin.y, lb.bmax.y};
      const float zs[2] = {lb.bmin.z, lb.bmax.z};
      for (int ix = 0; ix < 2; ++ix)
        for (int iy = 0; iy < 2; ++iy)
          for (int iz = 0; iz < 2; ++iz)
            inst.worldAabb.Expand(bvhWm.TransformPoint({xs[ix], ys[iy], zs[iz]}));

      instances.push_back(std::move(inst));
    }
  }

  this->tlas_.Build(std::move(instances));
  this->tlasDirty_ = false;
}

}  // namespace gz::ext_render::filament_wasm
