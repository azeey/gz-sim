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
#include "FilamentSceneEngine.hh"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <mutex>
#include <set>

#ifndef GZ_FILAMENT_HAS_IBLPREFILTER
#  if defined(__has_include)
#    if __has_include(<filament-iblprefilter/IBLPrefilterContext.h>)
#      define GZ_FILAMENT_HAS_IBLPREFILTER 1
#    else
#      define GZ_FILAMENT_HAS_IBLPREFILTER 0
#    endif
#  else
#    define GZ_FILAMENT_HAS_IBLPREFILTER 1
#  endif
#endif

#ifndef GZ_FILAMENT_HAS_JIT_SHADERS
#  ifdef __EMSCRIPTEN__
#    define GZ_FILAMENT_HAS_JIT_SHADERS 0
#  else
#    define GZ_FILAMENT_HAS_JIT_SHADERS 1
#  endif
#endif

#ifndef GZ_FILAMENT_HAS_STB
#  define GZ_FILAMENT_HAS_STB 1
#endif

#include <backend/PixelBufferDescriptor.h>
#if GZ_FILAMENT_HAS_IBLPREFILTER
#include <filament-iblprefilter/IBLPrefilterContext.h>
#endif
#include <filament/Exposure.h>
#include <filament/RenderableManager.h>
#include <filament/TextureSampler.h>
#include <filament/ToneMapper.h>
#include <filament/Viewport.h>
#include <geometry/SurfaceOrientation.h>
#include <gltfio/materials/uberarchive.h>
#include <math/quat.h>
#include <math/vec2.h>
#include <utils/EntityManager.h>

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#include <emscripten/html5.h>
#include "rf_wasm_materials.h"
#else
#include <gz/common/Image.hh>
#include <gz/common/Material.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>
#endif

namespace fs = std::filesystem;
namespace proto = gz::rendering::remote;

namespace gz::ext_render::filament_server
{

namespace
{

// Serialize Filament Engine create/destroy, gltfio/BasisU KTX2 transcoder
// init (basist::basisu_transcoder_init writes global ASTC/ETC tables without
// internal locking), libfilamat JIT compiler calls, and gz::common::MeshManager
// loads across concurrent in-process Filament workers (steady-state rendering
// and GPU frame submission remain 100% lock-free).
std::mutex gFilamentLifecycleMtx;
std::mutex gGltfLifecycleMtx;
std::mutex gFilamatJitMtx;
std::mutex gMeshManagerMtx;

constexpr float kPi = 3.14159265358979323846f;
// Reference illuminance at EV100 = 9.7 (1.2 * 2^9.7 = 998.095 lux,
// matching Bevy Exposure::BLENDER and RemoteRenderSettings default).
constexpr float kRefLux = 998.095f;

#ifdef __EMSCRIPTEN__
constexpr uint32_t kAllSupportedFeatures =
    proto::kFeatureIbl | proto::kFeatureSsao | proto::kFeatureBloom |
    proto::kFeatureAgx | proto::kFeatureShadows | proto::kFeatureMsaa |
    proto::kFeatureExposure | proto::kFeatureIblIntensity |
    proto::kFeatureQualityTiers;
#else
constexpr uint32_t kAllSupportedFeatures =
    proto::kFeatureIbl | proto::kFeatureSsao | proto::kFeatureBloom |
    proto::kFeatureAgx | proto::kFeatureShadows | proto::kFeatureMsaa |
    proto::kFeatureGi | proto::kFeatureExposure |
    proto::kFeatureIblIntensity | proto::kFeatureQualityTiers;
#endif

uint32_t FeaturesForTier(proto::QualityTier _tier)
{
  uint32_t flags = 0u;
  switch (_tier)
  {
    case proto::QualityTier::Low:
      flags = proto::kFeatureIbl | proto::kFeatureShadows | proto::kFeatureAgx;
      break;
    case proto::QualityTier::Medium:
      flags = proto::kFeatureIbl | proto::kFeatureSsao | proto::kFeatureShadows |
              proto::kFeatureAgx;
      break;
    case proto::QualityTier::High:
      flags = proto::kFeatureIbl | proto::kFeatureSsao | proto::kFeatureBloom |
              proto::kFeatureAgx | proto::kFeatureShadows | proto::kFeatureGi;
      break;
    case proto::QualityTier::Ultra:
    default:
      flags = proto::kFeatureIbl | proto::kFeatureSsao | proto::kFeatureBloom |
              proto::kFeatureAgx | proto::kFeatureShadows | proto::kFeatureGi |
              proto::kFeatureMsaa;
      break;
  }
  return flags & kAllSupportedFeatures;
}

template <typename T>
void FreeArrayBuffer(void *_ptr, size_t, void *)
{
  delete[] static_cast<T *>(_ptr);
}

void FreeMallocBuffer(void *_ptr, size_t, void *)
{
  std::free(_ptr);
}

std::vector<uint8_t> ReadWholeFile(const std::string &_path)
{
  std::ifstream ifs(_path, std::ios::binary | std::ios::ate);
  if (!ifs)
    return {};
  const std::streamsize sz = ifs.tellg();
  if (sz <= 0)
    return {};
  ifs.seekg(0, std::ios::beg);
  std::vector<uint8_t> out(static_cast<size_t>(sz));
  if (!ifs.read(reinterpret_cast<char *>(out.data()), sz))
    return {};
  return out;
}

std::string ToLowerStr(std::string _s)
{
  std::transform(_s.begin(), _s.end(), _s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return _s;
}

bool IsGltfFile(const std::string &_path)
{
  const std::string low = ToLowerStr(_path);
  return (low.size() >= 4 && low.compare(low.size() - 4, 4, ".glb") == 0) ||
         (low.size() >= 5 && low.compare(low.size() - 5, 5, ".gltf") == 0);
}

bool IsHdrFile(const std::string &_path)
{
  const std::string low = ToLowerStr(_path);
  return (low.size() >= 4 && low.compare(low.size() - 4, 4, ".hdr") == 0);
}

std::string DecodeUriPercent(const char *_uri)
{
  if (!_uri)
    return {};
  auto hex = [](char c) -> int {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
  };
  std::string out;
  for (size_t i = 0; _uri[i] != '\0'; ++i)
  {
    if (_uri[i] == '%' && _uri[i + 1] != '\0' && _uri[i + 2] != '\0')
    {
      const int hi = hex(_uri[i + 1]);
      const int lo = hex(_uri[i + 2]);
      if (hi >= 0 && lo >= 0)
      {
        out.push_back(static_cast<char>((hi << 4) | lo));
        i += 2;
        continue;
      }
    }
    out.push_back(_uri[i]);
  }
  return out;
}

/// \brief Load Radiance RGBE (.hdr) buffer in memory into linear float RGBA pixels.
bool LoadRadianceHdrFromMemory(
    const uint8_t *_data,
    size_t _len,
    uint32_t &_width,
    uint32_t &_height,
    std::vector<float> &_rgba)
{
  if (!_data || _len < 16u)
    return false;
  size_t pos = 0;
  auto readLine = [&](std::string &_out) -> bool {
    if (pos >= _len)
      return false;
    const size_t start = pos;
    while (pos < _len && _data[pos] != '\n')
      ++pos;
    size_t end = pos;
    if (pos < _len && _data[pos] == '\n')
      ++pos;
    if (end > start && _data[end - 1] == '\r')
      --end;
    _out.assign(reinterpret_cast<const char *>(_data + start), end - start);
    return true;
  };
  auto readBytes = [&](uint8_t *_dst, size_t _n) -> bool {
    if (pos + _n > _len)
      return false;
    std::memcpy(_dst, _data + pos, _n);
    pos += _n;
    return true;
  };

  std::string line;
  if (!readLine(line) ||
      (line.rfind("#?RADIANCE", 0) != 0 && line.rfind("#?RGBE", 0) != 0))
  {
    return false;
  }
  while (readLine(line))
  {
    if (line.empty())
      break;
  }
  if (!readLine(line))
    return false;
  int h = 0, w = 0;
  if (std::sscanf(line.c_str(), "-Y %d +X %d", &h, &w) != 2 || w <= 0 || h <= 0)
    return false;

  _width = static_cast<uint32_t>(w);
  _height = static_cast<uint32_t>(h);
  _rgba.assign(static_cast<size_t>(_width) * _height * 4u, 1.0f);

  std::vector<uint8_t> scanline(static_cast<size_t>(_width) * 4u);
  auto rgbeToFloat = [](uint8_t _r, uint8_t _g, uint8_t _b, uint8_t _e,
                        float *_out) {
    if (_e == 0u)
    {
      _out[0] = _out[1] = _out[2] = 0.0f;
    }
    else
    {
      const float f = std::ldexp(1.0f, static_cast<int>(_e) - 136);
      // Clamp to RGBA16F safe finite max
      _out[0] = std::min(65000.0f, (_r + 0.5f) * f);
      _out[1] = std::min(65000.0f, (_g + 0.5f) * f);
      _out[2] = std::min(65000.0f, (_b + 0.5f) * f);
    }
    _out[3] = 1.0f;
  };

  for (uint32_t y = 0; y < _height; ++y)
  {
    uint8_t hdr[4];
    if (!readBytes(hdr, 4))
      return false;
    const bool newRle =
        hdr[0] == 2u && hdr[1] == 2u &&
        ((static_cast<uint32_t>(hdr[2]) << 8u) | hdr[3]) == _width;
    if (newRle)
    {
      for (int c = 0; c < 4; ++c)
      {
        uint32_t x = 0;
        while (x < _width)
        {
          uint8_t code = 0;
          if (!readBytes(&code, 1))
            return false;
          if (code > 128u)
          {
            const uint32_t count = code - 128u;
            uint8_t val = 0;
            if (!readBytes(&val, 1) || x + count > _width)
              return false;
            for (uint32_t k = 0; k < count; ++k)
              scanline[(x++) * 4u + c] = val;
          }
          else
          {
            const uint32_t count = code;
            if (count == 0u || x + count > _width)
              return false;
            for (uint32_t k = 0; k < count; ++k)
            {
              uint8_t val = 0;
              if (!readBytes(&val, 1))
                return false;
              scanline[(x++) * 4u + c] = val;
            }
          }
        }
      }
      for (uint32_t x = 0; x < _width; ++x)
      {
        rgbeToFloat(scanline[x * 4u], scanline[x * 4u + 1u],
                    scanline[x * 4u + 2u], scanline[x * 4u + 3u],
                    _rgba.data() + (static_cast<size_t>(y) * _width + x) * 4u);
      }
    }
    else
    {
      rgbeToFloat(hdr[0], hdr[1], hdr[2], hdr[3],
                  _rgba.data() + (static_cast<size_t>(y) * _width) * 4u);
      for (uint32_t x = 1; x < _width; ++x)
      {
        if (!readBytes(hdr, 4))
          return false;
        rgbeToFloat(hdr[0], hdr[1], hdr[2], hdr[3],
                    _rgba.data() + (static_cast<size_t>(y) * _width + x) * 4u);
      }
    }
  }
  return true;
}

/// \brief Load Radiance RGBE (.hdr) file into linear float RGBA pixels.
bool LoadRadianceHdr(
    const std::string &_path,
    uint32_t &_width,
    uint32_t &_height,
    std::vector<float> &_rgba)
{
  const auto bytes = ReadWholeFile(_path);
  return LoadRadianceHdrFromMemory(bytes.data(), bytes.size(), _width, _height, _rgba);
}

/// \brief Resample equirectangular HDR image into 6 Gazebo Z-up cubemap faces.
void EquirectToZUpCube(
    const std::vector<float> &_eq,
    uint32_t _w,
    uint32_t _h,
    uint32_t _size,
    std::vector<float> &_faces)
{
  _faces.resize(6u * _size * _size * 4u);
  for (int f = 0; f < 6; ++f)
  {
    for (uint32_t y = 0; y < _size; ++y)
    {
      const double cy = 1.0 - (y + 0.5) * 2.0 / _size;
      for (uint32_t x = 0; x < _size; ++x)
      {
        const double cx = (x + 0.5) * 2.0 / _size - 1.0;
        const double d[6][3] = {
            {1, cy, -cx}, {-1, cy, cx}, {cx, 1, -cy},
            {cx, -1, cy}, {cx, cy, 1},  {-cx, cy, -1}};
        const double l = std::sqrt(cx * cx + cy * cy + 1.0);
        const double nx = d[f][0] / l;
        const double ny = d[f][1] / l;
        const double nz = std::clamp(d[f][2] / l, -1.0, 1.0);
        const double u =
            std::fmod(0.5 - std::atan2(ny, nx) / (2.0 * GZ_PI) + 1.0, 1.0);
        const double v = std::acos(nz) / GZ_PI;
        const double fx = u * _w - 0.5;
        const double fy =
            std::clamp(v * _h - 0.5, 0.0, static_cast<double>(_h - 1u));
        const int x0 = ((static_cast<int>(std::floor(fx)) % static_cast<int>(_w)) +
                        static_cast<int>(_w)) %
                       static_cast<int>(_w);
        const int x1 = (x0 + 1) % static_cast<int>(_w);
        const int y0 = static_cast<int>(std::floor(fy));
        const int y1 = std::min(y0 + 1, static_cast<int>(_h - 1u));
        const float tx = static_cast<float>(fx - std::floor(fx));
        const float ty = static_cast<float>(fy - y0);
        const float *p00 = _eq.data() + (static_cast<size_t>(y0) * _w + x0) * 4u;
        const float *p10 = _eq.data() + (static_cast<size_t>(y0) * _w + x1) * 4u;
        const float *p01 = _eq.data() + (static_cast<size_t>(y1) * _w + x0) * 4u;
        const float *p11 = _eq.data() + (static_cast<size_t>(y1) * _w + x1) * 4u;
        float *dst = _faces.data() +
                     ((static_cast<size_t>(f) * _size + y) * _size + x) * 4u;
        for (int c = 0; c < 3; ++c)
        {
          const float a = p00[c] * (1.0f - tx) + p10[c] * tx;
          const float b = p01[c] * (1.0f - tx) + p11[c] * tx;
          dst[c] = a * (1.0f - ty) + b * ty;
        }
        dst[3] = 1.0f;
      }
    }
  }
}

/// \brief Compute 3-band pre-scaled SH irradiance in Filament's shader form.
void ComputeIrradianceShFloat(
    const std::vector<float> &_faces,
    uint32_t _size,
    filament::math::float3 _sh[9])
{
  const double k[9] = {0.282095, 0.488603, 0.488603, 0.488603, 1.092548,
                       1.092548, 0.315392, 1.092548, 0.546274};
  const double a[9] = {1.0, 2.0 / 3.0, 2.0 / 3.0, 2.0 / 3.0, 0.25,
                       0.25, 0.25, 0.25, 0.25};
  double acc[9][3] = {};
  double wsum = 0.0;
  const uint32_t step = std::max(1u, _size / 128u);
  for (int f = 0; f < 6; ++f)
  {
    for (uint32_t y = 0; y < _size; y += step)
    {
      const double cy = 1.0 - (y + 0.5) * 2.0 / _size;
      for (uint32_t x = 0; x < _size; x += step)
      {
        const float *t = _faces.data() +
                         ((static_cast<size_t>(f) * _size + y) * _size + x) * 4u;
        const double cx = (x + 0.5) * 2.0 / _size - 1.0;
        const double d[6][3] = {
            {1, cy, -cx}, {-1, cy, cx}, {cx, 1, -cy},
            {cx, -1, cy}, {cx, cy, 1},  {-cx, cy, -1}};
        const double l2 = cx * cx + cy * cy + 1.0;
        const double l = std::sqrt(l2);
        const double nx = d[f][0] / l;
        const double ny = d[f][1] / l;
        const double nz = d[f][2] / l;
        const double w = 1.0 / (l2 * l);
        const double p[9] = {1.0, ny, nz, nx, ny * nx, ny * nz,
                             3.0 * nz * nz - 1.0, nz * nx, nx * nx - ny * ny};
        for (int i = 0; i < 9; ++i)
        {
          const double wk = w * k[i] * p[i];
          acc[i][0] += wk * t[0];
          acc[i][1] += wk * t[1];
          acc[i][2] += wk * t[2];
        }
        wsum += w;
      }
    }
  }
  const double s = 4.0 * GZ_PI / std::max(1e-9, wsum);
  for (int i = 0; i < 9; ++i)
  {
    const double scale = s * a[i] * k[i];
    _sh[i] = {static_cast<float>(acc[i][0] * scale),
              static_cast<float>(acc[i][1] * scale),
              static_cast<float>(acc[i][2] * scale)};
  }
}

/// \brief Clean procedural Z-up studio dome fallback so metals never reflect black.
void SynthesizeStudioCube(
    uint32_t _size,
    const float _ambient[3],
    std::vector<float> &_faces)
{
  _faces.resize(6u * _size * _size * 4u);
  const float ar = std::max(0.22f, _ambient[0]);
  const float ag = std::max(0.22f, _ambient[1]);
  const float ab = std::max(0.22f, _ambient[2]);
  for (int f = 0; f < 6; ++f)
  {
    for (uint32_t y = 0; y < _size; ++y)
    {
      const double cy = 1.0 - (y + 0.5) * 2.0 / _size;
      for (uint32_t x = 0; x < _size; ++x)
      {
        const double cx = (x + 0.5) * 2.0 / _size - 1.0;
        const double d[6][3] = {
            {1, cy, -cx}, {-1, cy, cx}, {cx, 1, -cy},
            {cx, -1, cy}, {cx, cy, 1},  {-cx, cy, -1}};
        const double l = std::sqrt(cx * cx + cy * cy + 1.0);
        const float nx = static_cast<float>(d[f][0] / l);
        const float ny = static_cast<float>(d[f][1] / l);
        const float nz = static_cast<float>(d[f][2] / l);

        // Smooth neutral-cool studio dome + soft key/rim studio softboxes
        const float gain = (nz >= 0.0f) ? (0.32f + 0.58f * nz) : (0.32f + 0.16f * nz);
        const float overhead = std::max(0.0f, nz - 0.65f) / 0.35f;
        const float keyBox =
            std::pow(std::max(0.0f, 0.55f * nx - 0.55f * ny + 0.63f * nz), 10.0f);
        const float rimBox =
            std::pow(std::max(0.0f, -0.65f * nx + 0.50f * ny + 0.57f * nz), 12.0f);
        const float hi = overhead * overhead * 1.1f + keyBox * 2.4f + rimBox * 1.4f;

        float *dst = _faces.data() +
                     ((static_cast<size_t>(f) * _size + y) * _size + x) * 4u;
        dst[0] = ar * gain + 1.00f * hi;
        dst[1] = ag * gain + 0.99f * hi;
        dst[2] = ab * gain + 0.97f * hi;
        dst[3] = 1.0f;
      }
    }
  }
}

/// \brief Calibrate SDF local light (point/spot) intensity into physical candela
/// for EV100 = 9.7 (kRefLux = 998.1), handling both pure inverse-square lights
/// (e.g. Warehouse) and classic SDF polynomial attenuation (e.g. Blender 4.1 Splash).
float ComputeLocalLightCandela(
    float _intensity, float _range, float _c, float _l, float _q)
{
  const float c = std::max(0.0f, _c);
  const float l = std::max(0.0f, _l);
  const float q = std::max(0.0f, _q);
  const bool pureInvSq = (c < 1e-4f && l < 1e-4f && std::abs(q - 1.0f) < 0.05f);
  const bool uninit = (c < 1e-6f && l < 1e-6f && q < 1e-6f);
  if (pureInvSq || uninit)
  {
    return kPi * std::max(0.05f, _intensity) * kRefLux;
  }
  const float dRef = std::clamp(_range * 0.30f, 0.5f, 12.0f);
  const float denom = std::max(1e-4f, c + l * dRef + q * dRef * dRef);
  const float irradAtRef = std::max(0.05f, _intensity) / denom;
  return std::clamp(kPi * kRefLux * (dRef * dRef) * irradAtRef,
                    50.0f, 500000.0f);
}

filament::TextureSampler DefaultColorSampler(bool _mipmapped)
{
  using S = filament::TextureSampler;
  S sampler(_mipmapped ? S::MinFilter::LINEAR_MIPMAP_LINEAR : S::MinFilter::LINEAR,
            S::MagFilter::LINEAR, S::WrapMode::REPEAT);
  sampler.setAnisotropy(8.0f);
  return sampler;
}

}  // namespace

// ===========================================================================
// Static Math Conversions
// ===========================================================================

filament::math::mat4f FilamentSceneEngine::ToFilamentMat4(
    const gz::math::Pose3d &_pose, const gz::math::Vector3d &_scale)
{
  using namespace filament::math;
  const float3 t{static_cast<float>(_pose.Pos().X()),
                 static_cast<float>(_pose.Pos().Y()),
                 static_cast<float>(_pose.Pos().Z())};
  const quatf q{static_cast<float>(_pose.Rot().W()),
                static_cast<float>(_pose.Rot().X()),
                static_cast<float>(_pose.Rot().Y()),
                static_cast<float>(_pose.Rot().Z())};
  const float3 s{static_cast<float>(_scale.X()),
                 static_cast<float>(_scale.Y()),
                 static_cast<float>(_scale.Z())};
  return mat4f::translation(t) * mat4f(q) * mat4f::scaling(s);
}

filament::math::mat4f FilamentSceneEngine::CameraFix()
{
  using namespace filament::math;
  // Gazebo camera (+X forward, +Y left, +Z up) -> Filament camera (-Z forward, +X right, +Y up)
  return mat4f(
      float4{0.0f, -1.0f, 0.0f, 0.0f},
      float4{0.0f, 0.0f, 1.0f, 0.0f},
      float4{-1.0f, 0.0f, 0.0f, 0.0f},
      float4{0.0f, 0.0f, 0.0f, 1.0f});
}

// ===========================================================================
// Lifecycle
// ===========================================================================

FilamentSceneEngine::FilamentSceneEngine(FilamentEngineOptions _opts)
    : opts_(std::move(_opts))
{
  this->quality_.tier = this->opts_.quality;
  this->quality_.supportedFeatures = kAllSupportedFeatures;
  this->quality_.enabledFeatures = FeaturesForTier(this->opts_.quality);
  if (this->opts_.noDefaultIbl && this->opts_.envMapPath.empty())
    this->quality_.enabledFeatures &= ~proto::kFeatureIbl;
  if (this->opts_.hasGiOverride)
  {
    if (this->opts_.giOverride)
      this->quality_.enabledFeatures |= proto::kFeatureGi;
    else
      this->quality_.enabledFeatures &= ~proto::kFeatureGi;
  }
  if (this->opts_.hasBloomOverride)
  {
    if (this->opts_.bloomOverride)
      this->quality_.enabledFeatures |= proto::kFeatureBloom;
    else
      this->quality_.enabledFeatures &= ~proto::kFeatureBloom;
  }
  this->quality_.exposureEv = this->opts_.exposureEv;
  this->quality_.iblIntensityLux = this->opts_.iblIntensityLux;
  this->defaultQuality_ = this->quality_;
  this->hasCliIblOverride_ = this->opts_.hasIblIntensityOverride;
}

FilamentSceneEngine::~FilamentSceneEngine()
{
  this->Shutdown();
}

bool FilamentSceneEngine::Init()
{
  if (this->engine_)
    return true;

#ifdef __EMSCRIPTEN__
  const std::string selector =
      this->opts_.canvasSelector.empty() ? "#canvas" : this->opts_.canvasSelector;
  EmscriptenWebGLContextAttributes attrs;
  emscripten_webgl_init_context_attributes(&attrs);
  attrs.alpha = EM_FALSE;
  attrs.depth = EM_TRUE;
  attrs.stencil = EM_FALSE;
  attrs.antialias = EM_FALSE;
  attrs.premultipliedAlpha = EM_FALSE;
  attrs.preserveDrawingBuffer = EM_TRUE;
  attrs.powerPreference = EM_WEBGL_POWER_PREFERENCE_HIGH_PERFORMANCE;
  attrs.majorVersion = 2;
  attrs.minorVersion = 0;
  attrs.enableExtensionsByDefault = EM_TRUE;

  this->webglCtx_ = emscripten_webgl_create_context(selector.c_str(), &attrs);
  if (this->webglCtx_ <= 0)
  {
    std::cerr << "[gz_filament_wasm] Failed to create WebGL2 context on '"
              << selector << "' (err=" << this->webglCtx_ << ")" << std::endl;
    return false;
  }
  emscripten_webgl_make_context_current(this->webglCtx_);
  emscripten_webgl_enable_extension(this->webglCtx_, "EXT_color_buffer_float");
  emscripten_webgl_enable_extension(this->webglCtx_, "EXT_color_buffer_half_float");
  emscripten_webgl_enable_extension(this->webglCtx_, "OES_texture_float_linear");
  emscripten_webgl_enable_extension(this->webglCtx_, "EXT_texture_filter_anisotropic");
  emscripten_webgl_enable_extension(this->webglCtx_, "WEBGL_compressed_texture_s3tc");
  emscripten_webgl_enable_extension(this->webglCtx_, "WEBGL_compressed_texture_s3tc_srgb");
  emscripten_webgl_enable_extension(this->webglCtx_, "WEBGL_compressed_texture_astc");
  emscripten_webgl_enable_extension(this->webglCtx_, "WEBGL_compressed_texture_etc");

  this->activeBackend_ = filament::Engine::Backend::OPENGL;
  filament::Engine::Config cfg;
  cfg.driverHandleArenaSizeMB = 32;
  cfg.perRenderPassArenaSizeMB = 16;
  cfg.perFrameCommandsSizeMB = 12;
  cfg.minCommandBufferSizeMB = 4;
  cfg.commandBufferSizeMB = 12;
  cfg.enableMultipleDirectionalLights = true;

  this->engine_ = filament::Engine::Builder()
                      .backend(this->activeBackend_)
                      .config(&cfg)
                      .build();
  if (!this->engine_)
  {
    std::cerr << "[gz_filament_wasm] Failed to initialize Filament WebGL2 Engine"
              << std::endl;
    emscripten_webgl_destroy_context(this->webglCtx_);
    this->webglCtx_ = 0;
    return false;
  }

  const auto maxFl = this->engine_->getSupportedFeatureLevel();
  if (maxFl > filament::Engine::FeatureLevel::FEATURE_LEVEL_1)
    this->engine_->setActiveFeatureLevel(maxFl);

  this->backendDisplayName_ = "Filament (WebGL2)";
  this->backendShortName_ = "webgl2";
  // Pack IEEE-754 float32 linear depth into RGBA8 so WebGL2 glReadPixels works
  // universally without float-readback driver quirks.
  this->packedFloatTargets_ = true;

  this->renderer_ = this->engine_->createRenderer();
  this->scene_ = this->engine_->createScene();
  // In Filament's PlatformWebGL, createSwapChain(nullptr) binds directly to
  // the canvas default framebuffer (zero viewport readback).
  this->headlessSwapChain_ = this->engine_->createSwapChain(nullptr);
#else
  const std::string reqBackend = ToLowerStr(this->opts_.backend);
#ifdef __APPLE__
  if (reqBackend == "opengl")
    this->activeBackend_ = filament::Engine::Backend::OPENGL;
  else if (reqBackend == "vulkan")
    this->activeBackend_ = filament::Engine::Backend::VULKAN;
  else
    this->activeBackend_ = filament::Engine::Backend::METAL;
#else
  if (reqBackend == "opengl")
    this->activeBackend_ = filament::Engine::Backend::OPENGL;
  else
    this->activeBackend_ = filament::Engine::Backend::VULKAN;
#endif

  filament::Engine::Config cfg;
  if (this->opts_.isSensorWorker)
  {
    cfg.driverHandleArenaSizeMB = 16;
    cfg.perRenderPassArenaSizeMB = 8;
    cfg.perFrameCommandsSizeMB = 6;
    cfg.minCommandBufferSizeMB = 2;
    cfg.commandBufferSizeMB = 8;
  }
  else
  {
    cfg.driverHandleArenaSizeMB = 32;
    cfg.perRenderPassArenaSizeMB = 16;
    cfg.perFrameCommandsSizeMB = 12;
    cfg.minCommandBufferSizeMB = 4;
    cfg.commandBufferSizeMB = 12;
  }
  cfg.enableMultipleDirectionalLights = true;

  {
    std::lock_guard<std::mutex> lk(gFilamentLifecycleMtx);
    this->engine_ = filament::Engine::Builder()
                        .backend(this->activeBackend_)
                        .config(&cfg)
                        .build();
    if (!this->engine_ && this->activeBackend_ == filament::Engine::Backend::VULKAN)
    {
      std::cerr << "[gz_remote_filament_server] Vulkan unavailable, falling back "
                   "to OpenGL"
                << std::endl;
      this->activeBackend_ = filament::Engine::Backend::OPENGL;
      this->engine_ = filament::Engine::Builder()
                          .backend(this->activeBackend_)
                          .config(&cfg)
                          .build();
    }
  }
  if (!this->engine_)
  {
    std::cerr << "[gz_remote_filament_server] Failed to initialize Filament "
                 "Engine (backend="
              << this->opts_.backend << ")" << std::endl;
    return false;
  }

  const auto maxFl = this->engine_->getSupportedFeatureLevel();
  if (maxFl > filament::Engine::FeatureLevel::FEATURE_LEVEL_1)
    this->engine_->setActiveFeatureLevel(maxFl);

  switch (this->activeBackend_)
  {
    case filament::Engine::Backend::METAL:
      this->backendDisplayName_ = "Filament (Metal)";
      this->backendShortName_ = "metal";
      this->packedFloatTargets_ = false;
      break;
    case filament::Engine::Backend::VULKAN:
      this->backendDisplayName_ = "Filament (Vulkan)";
      this->backendShortName_ = "vulkan";
      this->packedFloatTargets_ = true;
      break;
    default:
      this->backendDisplayName_ = "Filament (OpenGL)";
      this->backendShortName_ = "opengl";
      this->packedFloatTargets_ = false;
      break;
  }

  this->renderer_ = this->engine_->createRenderer();
  this->scene_ = this->engine_->createScene();
  this->headlessSwapChain_ = this->engine_->createSwapChain(1, 1, 0);
#endif

  if (!this->renderer_ || !this->scene_ || !this->headlessSwapChain_)
  {
    std::cerr << "[gz_remote_filament_server] Failed to create Filament core "
                 "objects"
              << std::endl;
    this->Shutdown();
    return false;
  }

  // Resolve materials directory
  if (this->opts_.materialsDir.empty())
  {
    if (const char *env = std::getenv("GZ_FILAMENT_MATERIALS_DIR");
        env && env[0] != '\0')
    {
      this->opts_.materialsDir = env;
    }
#ifdef FILAMENT_MATERIALS_DIR
    else
    {
      this->opts_.materialsDir = FILAMENT_MATERIALS_DIR;
    }
#endif
  }

  // Create fallback 1x1 textures (white sRGB, white linear, flat normal, black cube)
  auto makeSolidTex = [this](uint8_t r, uint8_t g, uint8_t b, uint8_t a,
                             bool srgb) -> filament::Texture * {
    auto *tex = filament::Texture::Builder()
                    .width(1)
                    .height(1)
                    .levels(1)
                    .sampler(filament::Texture::Sampler::SAMPLER_2D)
                    .format(srgb ? filament::Texture::InternalFormat::SRGB8_A8
                                 : filament::Texture::InternalFormat::RGBA8)
                    .build(*this->engine_);
    auto *buf = new uint8_t[4]{r, g, b, a};
    tex->setImage(*this->engine_, 0,
                  filament::Texture::PixelBufferDescriptor(
                      buf, 4, filament::Texture::Format::RGBA,
                      filament::Texture::Type::UBYTE, &FreeArrayBuffer<uint8_t>));
    return tex;
  };
  this->whiteSrgbTex_ = makeSolidTex(255, 255, 255, 255, true);
  this->whiteLinearTex_ = makeSolidTex(255, 255, 255, 255, false);
  this->flatNormalTex_ = makeSolidTex(128, 128, 255, 255, false);

  this->blackCubeTex_ = filament::Texture::Builder()
                            .width(1)
                            .height(1)
                            .levels(1)
                            .sampler(filament::Texture::Sampler::SAMPLER_CUBEMAP)
                            .format(filament::Texture::InternalFormat::RGBA8)
                            .build(*this->engine_);
  {
    auto *buf = new uint8_t[24]{};
    this->blackCubeTex_->setImage(
        *this->engine_, 0, 0, 0, 0, 1, 1, 6,
        filament::Texture::PixelBufferDescriptor(
            buf, 24, filament::Texture::Format::RGBA,
            filament::Texture::Type::UBYTE, &FreeArrayBuffer<uint8_t>));
  }

  // Verify required custom materials load cleanly
  if (!this->GetMaterial("rf_lit") || !this->GetMaterial("rf_overlay") ||
      !this->GetMaterial(this->packedFloatTargets_ ? "rf_depth_packed" : "rf_depth") ||
      !this->GetMaterial("rf_flat"))
  {
    std::cerr << "[gz_remote_filament_server] Failed to load Filament "
                 "materials from '"
              << this->opts_.materialsDir << "'" << std::endl;
    this->Shutdown();
    return false;
  }
  // Pre-create shared sensor depth material instance before any BeginFrame()
  // so FEngine::prepare() allocates its descriptor set outside a render pass.
  (void)this->GetDepthMaterialInstance();

  // Constant-color skybox fallback when sky_enabled == false
  this->colorSkybox_ = filament::Skybox::Builder()
                           .color({this->bgColor_[0], this->bgColor_[1],
                                   this->bgColor_[2], 1.0f})
                           .build(*this->engine_);
  this->colorSkybox_->setLayerMask(0xff, kSkyLayer);
  this->scene_->setSkybox(this->colorSkybox_);

  this->RebuildColorGrading();

  // Initialize environment / IBL (either user HDRI or procedural studio dome)
  if (!this->opts_.envMapPath.empty() &&
      ToLowerStr(this->opts_.envMapPath) != "none" &&
      ToLowerStr(this->opts_.envMapPath) != "auto")
  {
    if (!this->LoadEnvironmentHdr(this->opts_.envMapPath, true))
    {
      std::cerr << "[gz_remote_filament_server] Warning: failed to load env "
                   "map '"
                << this->opts_.envMapPath << "', falling back to studio IBL"
                << std::endl;
      this->RebuildIblAndSkybox();
    }
  }
  else
  {
    this->RebuildIblAndSkybox();
  }

  if (this->opts_.verbose)
  {
    std::cerr << "[gz_remote_filament_server] Filament initialized: "
              << this->backendDisplayName_
              << " FL=" << static_cast<int>(this->engine_->getActiveFeatureLevel())
              << " materials='" << this->opts_.materialsDir << "'" << std::endl;
  }
  return true;
}

void FilamentSceneEngine::Shutdown()
{
  if (!this->engine_)
    return;

  if (this->inFrame_)
    this->EndFrame();
  this->engine_->flushAndWait();

  for (auto &l : this->cliLights_)
    this->DestroyLight(l);
  this->cliLights_.clear();
  this->allLights_.clear();
  this->viewportViews_.clear();
  this->sensorViews_.clear();
  this->activeDynGeoms_.clear();

  // Clear unit primitive and Assimp GPU buffers
  for (auto &[k, g] : this->unitPrimitives_)
  {
    if (g) this->DestroySubMeshGpu(*g);
  }
  this->unitPrimitives_.clear();
  for (auto &[k, vec] : this->assimpMeshCache_)
  {
    for (auto &g : vec)
    {
      if (g) this->DestroySubMeshGpu(*g);
    }
  }
  this->assimpMeshCache_.clear();

  this->DestroyGltfLoader();

  if (this->depthMatInst_)
  {
    this->engine_->destroy(this->depthMatInst_);
    this->depthMatInst_ = nullptr;
  }
  for (auto &[rgb, mi] : this->flatMatCache_)
    this->engine_->destroy(mi);
  this->flatMatCache_.clear();
  for (auto &[k, mi] : this->thermalMatCache_)
    this->engine_->destroy(mi);
  this->thermalMatCache_.clear();

  if (this->wideAngleQuadVb_)
  {
    this->engine_->destroy(this->wideAngleQuadVb_);
    this->wideAngleQuadVb_ = nullptr;
  }
  if (this->wideAngleQuadIb_)
  {
    this->engine_->destroy(this->wideAngleQuadIb_);
    this->wideAngleQuadIb_ = nullptr;
  }
  if (!this->wideAngleOrthoCamEntity_.isNull())
  {
    this->engine_->destroyCameraComponent(this->wideAngleOrthoCamEntity_);
    this->engine_->getTransformManager().destroy(this->wideAngleOrthoCamEntity_);
    ::utils::EntityManager::get().destroy(this->wideAngleOrthoCamEntity_);
    this->wideAngleOrthoCamEntity_ = {};
    this->wideAngleOrthoCam_ = nullptr;
  }

  if (this->scene_)
  {
    this->scene_->setIndirectLight(nullptr);
    this->scene_->setSkybox(nullptr);
  }
  if (this->iblLight_) { this->engine_->destroy(this->iblLight_); this->iblLight_ = nullptr; }
  if (this->ambientOnlyLight_) { this->engine_->destroy(this->ambientOnlyLight_); this->ambientOnlyLight_ = nullptr; }
  if (this->hdrSkybox_) { this->engine_->destroy(this->hdrSkybox_); this->hdrSkybox_ = nullptr; }
  if (this->colorSkybox_) { this->engine_->destroy(this->colorSkybox_); this->colorSkybox_ = nullptr; }
  if (this->iblReflectionsTex_) { this->engine_->destroy(this->iblReflectionsTex_); this->iblReflectionsTex_ = nullptr; }
  if (this->iblIrradianceTex_) { this->engine_->destroy(this->iblIrradianceTex_); this->iblIrradianceTex_ = nullptr; }
  if (this->envCubeTex_) { this->engine_->destroy(this->envCubeTex_); this->envCubeTex_ = nullptr; }
  if (this->colorGrading_) { this->engine_->destroy(this->colorGrading_); this->colorGrading_ = nullptr; }

  for (auto &[k, t] : this->textures_)
    this->engine_->destroy(t);
  this->textures_.clear();

  if (this->whiteSrgbTex_) { this->engine_->destroy(this->whiteSrgbTex_); this->whiteSrgbTex_ = nullptr; }
  if (this->whiteLinearTex_) { this->engine_->destroy(this->whiteLinearTex_); this->whiteLinearTex_ = nullptr; }
  if (this->flatNormalTex_) { this->engine_->destroy(this->flatNormalTex_); this->flatNormalTex_ = nullptr; }
  if (this->blackCubeTex_) { this->engine_->destroy(this->blackCubeTex_); this->blackCubeTex_ = nullptr; }

  for (auto &[k, m] : this->materials_)
    this->engine_->destroy(m);
  this->materials_.clear();

  if (this->scene_) { this->engine_->destroy(this->scene_); this->scene_ = nullptr; }
  if (this->renderer_) { this->engine_->destroy(this->renderer_); this->renderer_ = nullptr; }
  if (this->headlessSwapChain_) { this->engine_->destroy(this->headlessSwapChain_); this->headlessSwapChain_ = nullptr; }

  {
    std::lock_guard<std::mutex> lk(gFilamentLifecycleMtx);
    filament::Engine::destroy(&this->engine_);
    this->engine_ = nullptr;
  }
#ifdef __EMSCRIPTEN__
  if (this->webglCtx_ > 0)
  {
    emscripten_webgl_destroy_context(this->webglCtx_);
    this->webglCtx_ = 0;
  }
#endif
}

bool FilamentSceneEngine::BindWebGlContext()
{
#ifdef __EMSCRIPTEN__
  if (this->webglCtx_ <= 0)
    return false;
  return emscripten_webgl_make_context_current(this->webglCtx_) ==
         EMSCRIPTEN_RESULT_SUCCESS;
#else
  return true;
#endif
}

bool FilamentSceneEngine::BeginFrame()
{
  if (this->inFrame_)
    return true;
  if (!this->renderer_ || !this->headlessSwapChain_)
    return false;
#ifdef __EMSCRIPTEN__
  this->BindWebGlContext();
#endif
  // Calling beginFrame() even if frame skipper returns false is allowed by
  // Filament when rendering offscreen targets; we always balance with EndFrame().
  this->renderer_->beginFrame(this->headlessSwapChain_);
  this->inFrame_ = true;
  return true;
}

void FilamentSceneEngine::EndFrame()
{
  if (!this->inFrame_)
    return;
  if (this->renderer_)
    this->renderer_->endFrame();
  this->inFrame_ = false;
#ifdef __EMSCRIPTEN__
  if (this->engine_)
    this->engine_->execute();
#endif
}

void FilamentSceneEngine::FlushAndWait()
{
  if (this->engine_)
  {
    this->engine_->flushAndWait();
#ifdef __EMSCRIPTEN__
    this->engine_->execute();
#endif
  }
}

void FilamentSceneEngine::ExecuteCommands()
{
#ifdef __EMSCRIPTEN__
  if (this->engine_)
  {
    this->BindWebGlContext();
    this->engine_->execute();
  }
#endif
}

// ===========================================================================
// gltfio Pipeline
// ===========================================================================

namespace
{
/// \brief Fast ubershader provider with lazy JIT fallback for glTF material
/// feature combinations unsupported by Filament's ubershader archive (e.g.,
/// clearcoat + transmission/volume/sheen/IOR such as refractive glass doors).
class HybridMaterialProvider final : public filament::gltfio::MaterialProvider
{
public:
  explicit HybridMaterialProvider(filament::Engine *_engine)
    : engine_(_engine),
      uber_(filament::gltfio::createUbershaderProvider(
          _engine, UBERARCHIVE_DEFAULT_DATA, UBERARCHIVE_DEFAULT_SIZE))
  {
  }

  ~HybridMaterialProvider() override
  {
    {
      std::lock_guard<std::mutex> lk(gFilamatJitMtx);
      delete this->jit_;
    }
    delete this->uber_;
  }

  filament::MaterialInstance *createMaterialInstance(
      filament::gltfio::MaterialKey *_config,
      filament::gltfio::UvMap *_uvmap,
      const char *_label,
      const char *_extras) override
  {
    if (NeedsJit(_config))
    {
      std::lock_guard<std::mutex> lk(gFilamatJitMtx);
      if (auto *j = this->EnsureJit())
        return j->createMaterialInstance(_config, _uvmap, _label, _extras);
    }
    return this->uber_->createMaterialInstance(_config, _uvmap, _label, _extras);
  }

  filament::Material *getMaterial(
      filament::gltfio::MaterialKey *_config,
      filament::gltfio::UvMap *_uvmap,
      const char *_label) override
  {
    if (NeedsJit(_config))
    {
      std::lock_guard<std::mutex> lk(gFilamatJitMtx);
      if (auto *j = this->EnsureJit())
        return j->getMaterial(_config, _uvmap, _label);
    }
    return this->uber_->getMaterial(_config, _uvmap, _label);
  }

  const filament::Material *const *getMaterials() const noexcept override
  {
    this->combined_.clear();
    if (this->uber_)
    {
      const auto *m = this->uber_->getMaterials();
      const size_t n = this->uber_->getMaterialsCount();
      this->combined_.insert(this->combined_.end(), m, m + n);
    }
    if (this->jit_)
    {
      const auto *m = this->jit_->getMaterials();
      const size_t n = this->jit_->getMaterialsCount();
      this->combined_.insert(this->combined_.end(), m, m + n);
    }
    return this->combined_.data();
  }

  size_t getMaterialsCount() const noexcept override
  {
    return (this->uber_ ? this->uber_->getMaterialsCount() : 0u) +
           (this->jit_ ? this->jit_->getMaterialsCount() : 0u);
  }

  void destroyMaterials() override
  {
    if (this->jit_)
      this->jit_->destroyMaterials();
    if (this->uber_)
      this->uber_->destroyMaterials();
    this->combined_.clear();
  }

  bool needsDummyData(filament::VertexAttribute _attrib) const noexcept override
  {
    return this->uber_ ? this->uber_->needsDummyData(_attrib) : false;
  }

private:
  static bool NeedsJit(const filament::gltfio::MaterialKey *_k) noexcept
  {
#if defined(__EMSCRIPTEN__) || !GZ_FILAMENT_HAS_JIT_SHADERS
    (void)_k;
    return false;
#else
    if (!_k)
      return false;
    if (_k->hasClearCoat &&
        (_k->hasTransmission || _k->hasVolume || _k->hasSheen || _k->hasIOR ||
         _k->hasDispersion))
    {
      return true;
    }
    if (_k->hasSheen && (_k->hasVolume || _k->hasTransmission))
      return true;
    return false;
#endif
  }

  filament::gltfio::MaterialProvider *EnsureJit()
  {
#if defined(__EMSCRIPTEN__) || !GZ_FILAMENT_HAS_JIT_SHADERS
    (void)this->engine_;
    return nullptr;
#else
    if (!this->jit_ && this->engine_)
    {
      this->jit_ = filament::gltfio::createJitShaderProvider(
          this->engine_, /*optimizeShaders=*/false);
    }
    return this->jit_;
#endif
  }

  filament::Engine *engine_{nullptr};
  filament::gltfio::MaterialProvider *uber_{nullptr};
  filament::gltfio::MaterialProvider *jit_{nullptr};
  mutable std::vector<const filament::Material *> combined_;
};

#if GZ_FILAMENT_HAS_STB
extern "C"
{
unsigned char *stbi_load_from_memory(
    const unsigned char *_buffer, int _len, int *_x, int *_y,
    int *_channelsInFile, int _desiredChannels);
void stbi_image_free(void *_retvalFromStbiLoad);
}
#endif

bool DecodeRgba8FromMemory(
    const uint8_t *_bytes, size_t _len,
    int &_outW, int &_outH, std::vector<unsigned char> &_outRgba)
{
  _outW = 0;
  _outH = 0;
  _outRgba.clear();
  if (!_bytes || _len == 0u)
    return false;
#if GZ_FILAMENT_HAS_STB
  if (_len > static_cast<size_t>(std::numeric_limits<int>::max()))
    return false;
  int w = 0, h = 0, comp = 0;
  unsigned char *px = stbi_load_from_memory(
      _bytes, static_cast<int>(_len), &w, &h, &comp, 4);
  if (!px || w <= 0 || h <= 0)
  {
    if (px)
      stbi_image_free(px);
    return false;
  }
  const size_t n = static_cast<size_t>(w) * static_cast<size_t>(h) * 4u;
  _outRgba.assign(px, px + n);
  stbi_image_free(px);
  _outW = w;
  _outH = h;
  return true;
#elif !defined(__EMSCRIPTEN__)
  if (_len > static_cast<size_t>(std::numeric_limits<unsigned int>::max()))
    return false;
  gz::common::Image img;
  img.SetFromCompressedData(
      _bytes, static_cast<unsigned int>(_len),
      gz::common::Image::COMPRESSED_PNG,
      gz::common::Image::RGBA_INT8);
  if (!img.Valid() || img.Width() == 0u || img.Height() == 0u)
    return false;
  auto data = img.Data();
  const size_t expected =
      static_cast<size_t>(img.Width()) * static_cast<size_t>(img.Height()) * 4u;
  if (data.size() != expected)
    return false;
  _outW = static_cast<int>(img.Width());
  _outH = static_cast<int>(img.Height());
  _outRgba = std::move(data);
  return true;
#else
  (void)_bytes;
  (void)_len;
  return false;
#endif
}

uint64_t HashImageBlob(const uint8_t *_data, size_t _size) noexcept
{
  uint64_t h = 14695981039346656037ULL;
  auto mix = [&h](uint64_t _v) {
    h ^= _v;
    h *= 1099511628211ULL;
  };
  mix(static_cast<uint64_t>(_size));
  const size_t head = std::min<size_t>(_size, 256u);
  for (size_t i = 0; i < head; ++i)
    mix(_data[i]);
  if (_size > 512u)
  {
    for (size_t i = _size - 256u; i < _size; ++i)
      mix(_data[i]);
  }
  return h;
}

struct MiniJson
{
  enum class Kind { Null, Bool, Num, Str, Arr, Obj };
  Kind kind = Kind::Null;
  double num = 0.0;
  std::string str;
  std::vector<MiniJson> arr;
  std::unordered_map<std::string, MiniJson> obj;

  const MiniJson *Get(const std::string &_k) const
  {
    if (kind != Kind::Obj)
      return nullptr;
    auto it = obj.find(_k);
    return it == obj.end() ? nullptr : &it->second;
  }
  int AsInt(int _def = -1) const
  {
    return kind == Kind::Num ? static_cast<int>(num) : _def;
  }
};

struct MiniJsonParser
{
  const char *p = nullptr;
  const char *end = nullptr;

  void SkipWs()
  {
    while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n'))
      ++p;
  }

  bool ParseStr(std::string &_out)
  {
    if (p >= end || *p != '"')
      return false;
    ++p;
    _out.clear();
    while (p < end && *p != '"')
    {
      if (*p == '\\' && p + 1 < end)
      {
        ++p;
        if (*p == 'u' && p + 4 < end)
        {
          _out.push_back('?');
          p += 5;
          continue;
        }
        _out.push_back(*p++);
      }
      else
      {
        _out.push_back(*p++);
      }
    }
    if (p >= end || *p != '"')
      return false;
    ++p;
    return true;
  }

  bool ParseVal(MiniJson &_out, int _depth = 0)
  {
    if (_depth > 64)
      return false;
    SkipWs();
    if (p >= end)
      return false;
    const char c = *p;
    if (c == '{')
    {
      ++p;
      _out.kind = MiniJson::Kind::Obj;
      SkipWs();
      if (p < end && *p == '}')
      {
        ++p;
        return true;
      }
      while (p < end)
      {
        SkipWs();
        std::string key;
        if (!ParseStr(key))
          return false;
        SkipWs();
        if (p >= end || *p != ':')
          return false;
        ++p;
        MiniJson val;
        if (!ParseVal(val, _depth + 1))
          return false;
        _out.obj.emplace(std::move(key), std::move(val));
        SkipWs();
        if (p < end && *p == ',')
        {
          ++p;
          continue;
        }
        if (p < end && *p == '}')
        {
          ++p;
          return true;
        }
        return false;
      }
      return false;
    }
    if (c == '[')
    {
      ++p;
      _out.kind = MiniJson::Kind::Arr;
      SkipWs();
      if (p < end && *p == ']')
      {
        ++p;
        return true;
      }
      while (p < end)
      {
        MiniJson val;
        if (!ParseVal(val, _depth + 1))
          return false;
        _out.arr.push_back(std::move(val));
        SkipWs();
        if (p < end && *p == ',')
        {
          ++p;
          continue;
        }
        if (p < end && *p == ']')
        {
          ++p;
          return true;
        }
        return false;
      }
      return false;
    }
    if (c == '"')
    {
      _out.kind = MiniJson::Kind::Str;
      return ParseStr(_out.str);
    }
    if (c == 't' && end - p >= 4 && std::memcmp(p, "true", 4) == 0)
    {
      p += 4;
      _out.kind = MiniJson::Kind::Bool;
      return true;
    }
    if (c == 'f' && end - p >= 5 && std::memcmp(p, "false", 5) == 0)
    {
      p += 5;
      _out.kind = MiniJson::Kind::Bool;
      return true;
    }
    if (c == 'n' && end - p >= 4 && std::memcmp(p, "null", 4) == 0)
    {
      p += 4;
      _out.kind = MiniJson::Kind::Null;
      return true;
    }
    if (c == '-' || (c >= '0' && c <= '9'))
    {
      char *np = nullptr;
      _out.num = std::strtod(p, &np);
      if (np == p)
        return false;
      p = np;
      _out.kind = MiniJson::Kind::Num;
      return true;
    }
    return false;
  }
};

struct GltfMatTexHashes
{
  uint64_t baseColor = 0u;
  uint64_t metallicRoughness = 0u;
  uint64_t normal = 0u;
};

void CollectGltfNormalOnlyBlobKeys(
    const uint8_t *_gltfBytes,
    size_t _gltfLen,
    const std::unordered_map<std::string, std::vector<uint8_t>> &_externalFiles,
    std::unordered_set<uint64_t> &_outKeys,
    std::vector<GltfMatTexHashes> *_outMatTexHashes = nullptr)
{
  _outKeys.clear();
  if (_outMatTexHashes)
    _outMatTexHashes->clear();
  if (!_gltfBytes || _gltfLen < 4u)
    return;

  const char *jsonPtr = nullptr;
  size_t jsonLen = 0u;
  const uint8_t *binPtr = nullptr;
  size_t binLen = 0u;

  if (_gltfLen >= 20u &&
      std::memcmp(_gltfBytes, "glTF", 4) == 0)
  {
    auto rd32 = [&](size_t off) -> uint32_t {
      uint32_t v = 0;
      std::memcpy(&v, _gltfBytes + off, 4);
      return v;
    };
    const uint32_t jLen = rd32(12);
    const uint32_t jType = rd32(16);
    if (jType != 0x4E4F534Au || 20u + jLen > _gltfLen)
      return;
    jsonPtr = reinterpret_cast<const char *>(_gltfBytes + 20u);
    jsonLen = jLen;
    const size_t binOff = 20u + jLen;
    if (binOff + 8u <= _gltfLen)
    {
      const uint32_t bLen = rd32(binOff);
      const uint32_t bType = rd32(binOff + 4u);
      if (bType == 0x004E4942u && binOff + 8u + bLen <= _gltfLen)
      {
        binPtr = _gltfBytes + binOff + 8u;
        binLen = bLen;
      }
    }
  }
  else
  {
    jsonPtr = reinterpret_cast<const char *>(_gltfBytes);
    jsonLen = _gltfLen;
  }

  MiniJson root;
  MiniJsonParser parser{jsonPtr, jsonPtr + jsonLen};
  if (!parser.ParseVal(root) || root.kind != MiniJson::Kind::Obj)
    return;

  const auto *mats = root.Get("materials");
  const auto *texs = root.Get("textures");
  const auto *imgs = root.Get("images");
  if (!mats || !texs || !imgs || mats->kind != MiniJson::Kind::Arr ||
      texs->kind != MiniJson::Kind::Arr || imgs->kind != MiniJson::Kind::Arr)
  {
    return;
  }
  const auto *bvs = root.Get("bufferViews");

  auto texToImg = [&](int _tIdx) -> int {
    if (_tIdx < 0 || static_cast<size_t>(_tIdx) >= texs->arr.size())
      return -1;
    const auto *src = texs->arr[static_cast<size_t>(_tIdx)].Get("source");
    return src ? src->AsInt(-1) : -1;
  };

  auto imageBlobHash = [&](int _imgIdx) -> uint64_t {
    if (_imgIdx < 0 || static_cast<size_t>(_imgIdx) >= imgs->arr.size())
      return 0u;
    const auto &im = imgs->arr[static_cast<size_t>(_imgIdx)];
    if (const auto *bvVal = im.Get("bufferView");
        bvVal && binPtr && bvs && bvs->kind == MiniJson::Kind::Arr)
    {
      const int bvIdx = bvVal->AsInt(-1);
      if (bvIdx >= 0 && static_cast<size_t>(bvIdx) < bvs->arr.size())
      {
        const auto &bv = bvs->arr[static_cast<size_t>(bvIdx)];
        const size_t off =
            bv.Get("byteOffset")
                ? static_cast<size_t>(std::max(0, bv.Get("byteOffset")->AsInt(0)))
                : 0u;
        const size_t len =
            bv.Get("byteLength")
                ? static_cast<size_t>(std::max(0, bv.Get("byteLength")->AsInt(0)))
                : 0u;
        if (len > 0u && off + len <= binLen)
          return HashImageBlob(binPtr + off, len);
      }
    }
    else if (const auto *uriVal = im.Get("uri");
             uriVal && uriVal->kind == MiniJson::Kind::Str)
    {
      auto it = _externalFiles.find(uriVal->str);
      if (it != _externalFiles.end() && !it->second.empty())
        return HashImageBlob(it->second.data(), it->second.size());
    }
    return 0u;
  };

  if (_outMatTexHashes)
    _outMatTexHashes->assign(mats->arr.size(), GltfMatTexHashes{});

  std::unordered_set<int> normalImgs;
  std::unordered_set<int> otherLinearImgs;
  for (size_t mIdx = 0; mIdx < mats->arr.size(); ++mIdx)
  {
    const auto &m = mats->arr[mIdx];
    if (const auto *nt = m.Get("normalTexture"))
    {
      if (const auto *idx = nt->Get("index"))
      {
        const int s = texToImg(idx->AsInt(-1));
        if (s >= 0)
        {
          normalImgs.insert(s);
          if (_outMatTexHashes)
            (*_outMatTexHashes)[mIdx].normal = imageBlobHash(s);
        }
      }
    }
    if (const auto *pbr = m.Get("pbrMetallicRoughness"))
    {
      if (_outMatTexHashes)
      {
        if (const auto *bct = pbr->Get("baseColorTexture"))
        {
          if (const auto *idx = bct->Get("index"))
          {
            const int s = texToImg(idx->AsInt(-1));
            if (s >= 0)
              (*_outMatTexHashes)[mIdx].baseColor = imageBlobHash(s);
          }
        }
      }
      if (const auto *mr = pbr->Get("metallicRoughnessTexture"))
      {
        if (const auto *idx = mr->Get("index"))
        {
          const int s = texToImg(idx->AsInt(-1));
          if (s >= 0)
          {
            otherLinearImgs.insert(s);
            if (_outMatTexHashes)
              (*_outMatTexHashes)[mIdx].metallicRoughness = imageBlobHash(s);
          }
        }
      }
    }
    if (const auto *occ = m.Get("occlusionTexture"))
    {
      if (const auto *idx = occ->Get("index"))
      {
        const int s = texToImg(idx->AsInt(-1));
        if (s >= 0)
          otherLinearImgs.insert(s);
      }
    }
    if (const auto *exts = m.Get("extensions");
        exts && exts->kind == MiniJson::Kind::Obj)
    {
      if (_outMatTexHashes && (*_outMatTexHashes)[mIdx].baseColor == 0u)
      {
        if (const auto *sg = exts->Get("KHR_materials_pbrSpecularGlossiness"))
        {
          if (const auto *dt = sg->Get("diffuseTexture"))
          {
            if (const auto *idx = dt->Get("index"))
            {
              const int s = texToImg(idx->AsInt(-1));
              if (s >= 0)
                (*_outMatTexHashes)[mIdx].baseColor = imageBlobHash(s);
            }
          }
        }
      }
      for (const auto &[ek, ev] : exts->obj)
      {
        if (ev.kind != MiniJson::Kind::Obj)
          continue;
        for (const auto &[fk, fv] : ev.obj)
        {
          if (const auto *idx = fv.Get("index"))
          {
            const int s = texToImg(idx->AsInt(-1));
            if (s >= 0)
              otherLinearImgs.insert(s);
          }
        }
      }
    }
  }

  for (const int imgIdx : normalImgs)
  {
    if (otherLinearImgs.count(imgIdx) > 0)
      continue;
    const uint64_t h = imageBlobHash(imgIdx);
    if (h != 0u)
      _outKeys.insert(h);
  }
}

/// \brief Wraps Filament's STB TextureProvider to sanitize malformed glTF
/// normalTexture images (e.g. grayscale diffuse/bump photos exported directly
/// as normalTexture by Blender, where blue < 128 flips tangent-space normals
/// inside-out and causes pure-black patches in Filament's PBR shader) and
/// capture decoded sRGB/linear textures for texture-preserving transparency.
class NormalSanitizingTextureProvider final
    : public filament::gltfio::TextureProvider
{
public:
  NormalSanitizingTextureProvider(
      filament::Engine *_engine,
      filament::gltfio::TextureProvider *_inner,
      const std::unordered_set<uint64_t> *_normalKeys,
      std::unordered_map<uint64_t, filament::Texture *> *_capturedSrgb = nullptr,
      std::unordered_map<uint64_t, filament::Texture *> *_capturedLinear = nullptr)
    : engine_(_engine),
      inner_(_inner),
      normalKeys_(_normalKeys),
      capturedSrgb_(_capturedSrgb),
      capturedLinear_(_capturedLinear)
  {
  }

  ~NormalSanitizingTextureProvider() override
  {
    delete this->inner_;
  }

  Texture *pushTexture(
      const uint8_t *_data, size_t _byteCount, const char *_mimeType,
      TextureFlags _flags) override
  {
    const bool isLinear =
        (static_cast<uint64_t>(_flags) &
         static_cast<uint64_t>(TextureFlags::sRGB)) == 0u;
    if (isLinear && _data && _byteCount > 16u && this->normalKeys_ &&
        !this->normalKeys_->empty() &&
        this->normalKeys_->count(HashImageBlob(_data, _byteCount)) > 0u)
    {
      int w = 0, h = 0;
      std::vector<unsigned char> px;
      if (DecodeRgba8FromMemory(_data, _byteCount, w, h, px))
      {
        const size_t total = static_cast<size_t>(w) * static_cast<size_t>(h);
        const size_t stride = std::max<size_t>(1u, total / 2048u);
        size_t samples = 0u;
        size_t badBlue = 0u;
        for (size_t i = 0; i < total; i += stride)
        {
          if (px[i * 4u + 2u] < 128u)
            ++badBlue;
          ++samples;
        }

        if (samples > 0u && badBlue * 100u >= samples * 15u)
        {
          // Convert height/albedo luminance into a valid Sobel tangent-space
          // normal map (guaranteed +Z outward normal, B >= 191 everywhere).
          auto *normRgba = new uint8_t[total * 4u];
          auto lumAt = [&](int _x, int _y) -> float {
            const int cx = (_x + w) % w;
            const int cy = (_y + h) % h;
            const size_t idx =
                (static_cast<size_t>(cy) * static_cast<size_t>(w) +
                 static_cast<size_t>(cx)) *
                4u;
            return (0.299f * px[idx] + 0.587f * px[idx + 1u] +
                    0.114f * px[idx + 2u]) /
                   255.0f;
          };
          constexpr float kBumpStrength = 1.4f;
          for (int y = 0; y < h; ++y)
          {
            for (int x = 0; x < w; ++x)
            {
              const float dx = (lumAt(x + 1, y) - lumAt(x - 1, y)) * kBumpStrength;
              const float dy = (lumAt(x, y + 1) - lumAt(x, y - 1)) * kBumpStrength;
              const float nx = -dx;
              const float ny = -dy;
              const float nz = 1.0f;
              const float invL = 1.0f / std::sqrt(nx * nx + ny * ny + nz * nz);
              const size_t idx =
                  (static_cast<size_t>(y) * static_cast<size_t>(w) +
                   static_cast<size_t>(x)) *
                  4u;
              normRgba[idx + 0u] = static_cast<uint8_t>(
                  std::clamp((nx * invL * 0.5f + 0.5f) * 255.0f, 0.0f, 255.0f));
              normRgba[idx + 1u] = static_cast<uint8_t>(
                  std::clamp((ny * invL * 0.5f + 0.5f) * 255.0f, 0.0f, 255.0f));
              normRgba[idx + 2u] = static_cast<uint8_t>(
                  std::clamp((nz * invL * 0.5f + 0.5f) * 255.0f, 191.0f, 255.0f));
              normRgba[idx + 3u] = 255u;
            }
          }
          px.clear();
          px.shrink_to_fit();

          filament::Texture *tex =
              filament::Texture::Builder()
                  .width(static_cast<uint32_t>(w))
                  .height(static_cast<uint32_t>(h))
                  .levels(0xff)
                  .sampler(filament::Texture::Sampler::SAMPLER_2D)
                  .format(filament::Texture::InternalFormat::RGBA8)
                  .usage(filament::Texture::Usage::DEFAULT |
                         filament::Texture::Usage::GEN_MIPMAPPABLE)
                  .build(*this->engine_);
          tex->setImage(
              *this->engine_, 0,
              filament::Texture::PixelBufferDescriptor(
                  normRgba, total * 4u, filament::Texture::Format::RGBA,
                  filament::Texture::Type::UBYTE, &FreeArrayBuffer<uint8_t>));
          tex->generateMipmaps(*this->engine_);

          this->localReady_.push_back(tex);
          ++this->localPushed_;
          ++this->localDecoded_;
          this->lastPushLocal_ = true;
          if (this->capturedLinear_)
            (*this->capturedLinear_)[HashImageBlob(_data, _byteCount)] = tex;
          return tex;
        }
      }
    }

    this->lastPushLocal_ = false;
    Texture *tex = this->inner_->pushTexture(_data, _byteCount, _mimeType, _flags);
    if (tex && _data && _byteCount > 0u)
    {
      if (!isLinear && this->capturedSrgb_)
        (*this->capturedSrgb_)[HashImageBlob(_data, _byteCount)] = tex;
      else if (isLinear && this->capturedLinear_)
        (*this->capturedLinear_)[HashImageBlob(_data, _byteCount)] = tex;
    }
    return tex;
  }

  Texture *popTexture() override
  {
    if (!this->localReady_.empty())
    {
      Texture *t = this->localReady_.front();
      this->localReady_.pop_front();
      ++this->localPopped_;
      this->lastPopLocal_ = true;
      return t;
    }
    this->lastPopLocal_ = false;
    return this->inner_->popTexture();
  }

  void updateQueue() override { this->inner_->updateQueue(); }

  const char *getPushMessage() const override
  {
    return this->lastPushLocal_ ? nullptr : this->inner_->getPushMessage();
  }

  const char *getPopMessage() const override
  {
    return this->lastPopLocal_ ? nullptr : this->inner_->getPopMessage();
  }

  void waitForCompletion() override { this->inner_->waitForCompletion(); }
  void cancelDecoding() override { this->inner_->cancelDecoding(); }

  size_t getPushedCount() const override
  {
    return this->inner_->getPushedCount() + this->localPushed_;
  }
  size_t getPoppedCount() const override
  {
    return this->inner_->getPoppedCount() + this->localPopped_;
  }
  size_t getDecodedCount() const override
  {
    return this->inner_->getDecodedCount() + this->localDecoded_;
  }

private:
  filament::Engine *engine_{nullptr};
  filament::gltfio::TextureProvider *inner_{nullptr};
  const std::unordered_set<uint64_t> *normalKeys_{nullptr};
  std::unordered_map<uint64_t, filament::Texture *> *capturedSrgb_{nullptr};
  std::unordered_map<uint64_t, filament::Texture *> *capturedLinear_{nullptr};
  std::deque<Texture *> localReady_;
  size_t localPushed_{0u};
  size_t localPopped_{0u};
  size_t localDecoded_{0u};
  bool lastPushLocal_{false};
  bool lastPopLocal_{false};
};
}  // namespace

void FilamentSceneEngine::InitGltfLoader()
{
  if (this->gltfAssetLoader_ || !this->engine_)
    return;

  // Serialize gltfio loader/provider creation across concurrent embedded
  // Filament engines: createKtx2Provider() calls basist::basisu_transcoder_init()
  // which initializes global ASTC/ETC lookup tables without internal locking.
  std::lock_guard<std::mutex> lk(gGltfLifecycleMtx);
  if (this->gltfAssetLoader_)
    return;

  this->gltfMaterials_ = new HybridMaterialProvider(this->engine_);
  this->gltfNames_ =
      new ::utils::NameComponentManager(::utils::EntityManager::get());

  filament::gltfio::AssetConfiguration cfg{};
  cfg.engine = this->engine_;
  cfg.materials = this->gltfMaterials_;
  cfg.names = this->gltfNames_;
  this->gltfAssetLoader_ = filament::gltfio::AssetLoader::create(cfg);

  if (auto *rawStb = filament::gltfio::createStbProvider(this->engine_))
  {
    this->gltfStbProvider_ = new NormalSanitizingTextureProvider(
        this->engine_, rawStb, &this->gltfNormalBlobKeys_,
        &this->gltfCapturedSrgbTex_, &this->gltfCapturedLinearTex_);
  }
  this->gltfKtx2Provider_ = filament::gltfio::createKtx2Provider(this->engine_);
  if (filament::gltfio::isWebpSupported())
    this->gltfWebpProvider_ = filament::gltfio::createWebpProvider(this->engine_);

  filament::gltfio::ResourceConfiguration rcfg{};
  rcfg.engine = this->engine_;
  rcfg.normalizeSkinningWeights = true;
  this->gltfResourceLoader_ = new filament::gltfio::ResourceLoader(rcfg);
  if (this->gltfStbProvider_)
  {
    this->gltfResourceLoader_->addTextureProvider("image/png", this->gltfStbProvider_);
    this->gltfResourceLoader_->addTextureProvider("image/jpeg", this->gltfStbProvider_);
  }
  if (this->gltfKtx2Provider_)
    this->gltfResourceLoader_->addTextureProvider("image/ktx2", this->gltfKtx2Provider_);
  if (this->gltfWebpProvider_)
    this->gltfResourceLoader_->addTextureProvider("image/webp", this->gltfWebpProvider_);
}

void FilamentSceneEngine::DestroyGltfLoader()
{
  if (!this->engine_)
    return;
  std::lock_guard<std::mutex> lk(gGltfLifecycleMtx);
  if (this->gltfAssetLoader_)
  {
    for (auto &[path, entry] : this->gltfCache_)
    {
      if (entry.wireGpu)
        this->DestroySubMeshGpu(*entry.wireGpu);
      if (entry.asset)
      {
        if (this->scene_)
        {
          this->scene_->removeEntities(
              entry.asset->getRenderableEntities(),
              entry.asset->getRenderableEntityCount());
        }
        this->gltfAssetLoader_->destroyAsset(entry.asset);
      }
    }
  }
  this->gltfCache_.clear();
  this->gltfCapturedSrgbTex_.clear();
  this->gltfCapturedLinearTex_.clear();

  delete this->gltfResourceLoader_;
  this->gltfResourceLoader_ = nullptr;
  delete this->gltfStbProvider_;
  this->gltfStbProvider_ = nullptr;
  delete this->gltfKtx2Provider_;
  this->gltfKtx2Provider_ = nullptr;
  delete this->gltfWebpProvider_;
  this->gltfWebpProvider_ = nullptr;
  if (this->gltfAssetLoader_)
    filament::gltfio::AssetLoader::destroy(&this->gltfAssetLoader_);
  if (this->gltfMaterials_)
  {
    this->gltfMaterials_->destroyMaterials();
    delete this->gltfMaterials_;
    this->gltfMaterials_ = nullptr;
  }
  delete this->gltfNames_;
  this->gltfNames_ = nullptr;
}

// ===========================================================================
// Quality Tiers, ColorGrading & Live Settings
// ===========================================================================

void FilamentSceneEngine::RebuildColorGrading()
{
  if (!this->engine_)
    return;
  filament::ColorGrading *old = this->colorGrading_;

  const bool useAgx = (this->quality_.enabledFeatures & proto::kFeatureAgx) != 0u;
  std::unique_ptr<filament::ToneMapper> tm;
  if (useAgx)
  {
    const auto look = (this->quality_.tier >= proto::QualityTier::High)
                          ? filament::AgxToneMapper::AgxLook::PUNCHY
                          : filament::AgxToneMapper::AgxLook::NONE;
    tm = std::make_unique<filament::AgxToneMapper>(look);
  }
  else
  {
    tm = std::make_unique<filament::PBRNeutralToneMapper>();
  }

  filament::ColorGrading::Builder b;
  b.toneMapper(tm.get());
  if (this->quality_.tier == proto::QualityTier::Ultra)
  {
    b.quality(filament::ColorGrading::QualityLevel::ULTRA);
    b.gamutMapping(true);
  }
  else if (this->quality_.tier == proto::QualityTier::High)
  {
    b.quality(filament::ColorGrading::QualityLevel::HIGH);
    b.gamutMapping(true);
  }
  else
  {
    b.quality(filament::ColorGrading::QualityLevel::MEDIUM);
  }

  this->colorGrading_ = b.build(*this->engine_);
  for (auto *cv : this->viewportViews_)
  {
    if (cv && cv->view)
      cv->view->setColorGrading(this->colorGrading_);
  }
  for (auto *cv : this->sensorViews_)
  {
    if (cv && cv->view)
      cv->view->setColorGrading(this->colorGrading_);
  }
  if (old)
    this->engine_->destroy(old);
}

void FilamentSceneEngine::SetQualityTier(proto::QualityTier _tier)
{
  this->quality_.tier = _tier;
  this->quality_.enabledFeatures = FeaturesForTier(_tier);
  this->RebuildColorGrading();
  this->UpdateShadowSettingsForAllLights();
  this->RebuildIblAndSkybox();
  for (auto *cv : this->viewportViews_)
  {
    if (cv)
      this->ApplyViewportQualityToView(*cv);
  }
}

void FilamentSceneEngine::ApplyFeatureMask(uint32_t _mask, uint32_t _values)
{
  const uint32_t validMask = _mask & this->quality_.supportedFeatures;
  const uint32_t prev = this->quality_.enabledFeatures;
  this->quality_.enabledFeatures = (prev & ~validMask) | (_values & validMask);

  if ((validMask & proto::kFeatureAgx) != 0u)
    this->RebuildColorGrading();
  if ((validMask & proto::kFeatureIbl) != 0u)
    this->RebuildIblAndSkybox();
  if ((validMask & proto::kFeatureShadows) != 0u)
    this->UpdateShadowSettingsForAllLights();

  for (auto *cv : this->viewportViews_)
  {
    if (cv)
      this->ApplyViewportQualityToView(*cv);
  }
}

void FilamentSceneEngine::SetExposureEv(float _ev100)
{
  this->quality_.exposureEv = std::clamp(_ev100, 0.0f, 20.0f);
  for (auto *cv : this->viewportViews_)
  {
    if (cv && cv->camera)
      this->ApplyExposureToCamera(cv->camera, this->quality_.exposureEv);
  }
}

void FilamentSceneEngine::UpdateHdrSkyboxIntensity()
{
  if (!this->engine_ || !this->envCubeTex_)
    return;
  filament::Skybox *oldSky = this->hdrSkybox_;
  this->hdrSkybox_ = filament::Skybox::Builder()
                         .environment(this->envCubeTex_)
                         .intensity(this->quality_.iblIntensityLux)
                         .build(*this->engine_);
  this->hdrSkybox_->setLayerMask(0xff, kSkyLayer);
  if (this->scene_)
  {
    const bool iblOn =
        (this->quality_.enabledFeatures & proto::kFeatureIbl) != 0u;
    if (this->skyEnabled_ && iblOn)
      this->scene_->setSkybox(this->hdrSkybox_);
    else if (oldSky && this->scene_->getSkybox() == oldSky)
      this->scene_->setSkybox(this->colorSkybox_);
  }
  if (oldSky)
    this->engine_->destroy(oldSky);
}

void FilamentSceneEngine::SetIblIntensityLux(float _lux)
{
  this->quality_.iblIntensityLux = std::max(0.0f, _lux);
  this->opts_.hasIblIntensityOverride = true;
  if (this->iblLight_)
    this->iblLight_->setIntensity(this->quality_.iblIntensityLux);
  this->UpdateHdrSkyboxIntensity();
}

void FilamentSceneEngine::ResetQualityDefaults()
{
  this->quality_ = this->defaultQuality_;
  // Match Bevy (remote_v2.rs): preserve the loaded HDRI default intensity
  // (e.g. 1000 lux on DamagedHelmet, 450 lux on Warehouse) unless an explicit
  // CLI override was provided at startup.
  if (this->hasHdrSource_)
  {
    this->quality_.iblIntensityLux = this->hasCliIblOverride_
                                         ? this->opts_.iblIntensityLux
                                         : this->hdrDefaultIblLux_;
  }
  this->opts_.hasIblIntensityOverride = true;
  this->RebuildColorGrading();
  this->UpdateShadowSettingsForAllLights();
  this->RebuildIblAndSkybox();
  this->UpdateHdrSkyboxIntensity();
  for (auto *cv : this->viewportViews_)
  {
    if (cv)
    {
      this->ApplyViewportQualityToView(*cv);
      if (cv->camera)
        this->ApplyExposureToCamera(cv->camera, this->quality_.exposureEv);
    }
  }
  for (auto *cv : this->sensorViews_)
  {
    if (cv && cv->camera)
      this->ApplyExposureToCamera(cv->camera, this->quality_.exposureEv);
  }
}

void FilamentSceneEngine::ApplyExposureToCamera(
    filament::Camera *_cam, float _ev100) const
{
  if (!_cam)
    return;
  // EV100 = log2((N^2 / t) * 100 / S). With N=4.0, S=100.0 -> t = 16 / 2^EV100.
  const float clampedEv = std::clamp(_ev100, 0.0f, 20.0f);
  const float shutter = 16.0f / std::pow(2.0f, clampedEv);
  _cam->setExposure(4.0f, std::clamp(shutter, 1.0f / 25000.0f, 60.0f), 100.0f);
}

void FilamentSceneEngine::ApplyViewportQualityToView(FilamentCameraView &_cv)
{
  if (!_cv.view || !_cv.isViewport)
    return;

  using namespace filament;
  const auto tier = this->quality_.tier;
  const uint32_t feat = this->quality_.enabledFeatures;

  View::RenderQuality rq;
#ifdef __EMSCRIPTEN__
  rq.hdrColorBuffer = View::QualityLevel::MEDIUM;
#else
  rq.hdrColorBuffer = (tier >= proto::QualityTier::Medium)
                          ? View::QualityLevel::HIGH
                          : View::QualityLevel::MEDIUM;
#endif
  _cv.view->setRenderQuality(rq);
  _cv.view->setColorGrading(this->colorGrading_);
  _cv.view->setPostProcessingEnabled(true);
  _cv.view->setDithering(View::Dithering::TEMPORAL);

  const bool shadowsOn = (feat & proto::kFeatureShadows) != 0u;
  _cv.view->setShadowingEnabled(shadowsOn);
  if (shadowsOn)
  {
    if (tier >= proto::QualityTier::High)
    {
#ifdef __EMSCRIPTEN__
      _cv.view->setShadowType(View::ShadowType::DPCF);
#else
      _cv.view->setShadowType(View::ShadowType::PCSS);
      View::VsmShadowOptions vsm;
      vsm.highPrecision = (tier == proto::QualityTier::Ultra);
      vsm.msaaSamples = (tier == proto::QualityTier::Ultra) ? 4u : 2u;
      vsm.anisotropy = (tier == proto::QualityTier::Ultra) ? 2u : 1u;
      vsm.mipmapping = (tier == proto::QualityTier::Ultra);
      vsm.lightBleedReduction = 0.28f;
      _cv.view->setVsmShadowOptions(vsm);
#endif

      View::SoftShadowOptions soft;
      soft.penumbraScale = 1.15f;
      soft.penumbraRatioScale = 1.0f;
      soft.maxPenumbraRatio = (tier == proto::QualityTier::Ultra) ? 5.0f : 4.0f;
      soft.maxSearchRadius = (tier == proto::QualityTier::Ultra) ? 0.30f : 0.25f;
      _cv.view->setSoftShadowOptions(soft);
    }
    else
    {
      _cv.view->setShadowType(View::ShadowType::PCF);
    }
  }

  // Guard band adds +256 px on every edge (>2.3x pixel count); keep disabled
  // for crisp 60+ FPS viewport throughput without edge-bleed penalty.
  View::GuardBandOptions gb;
  gb.enabled = false;
  _cv.view->setGuardBandOptions(gb);

  // GTAO + SSCT (half-res GTAO + HIGH bilateral upsampling + TAA matches
  // Filament's recommended desktop quality at 4x lower AO fill-rate)
  View::AmbientOcclusionOptions ao;
  const bool ssaoOn = (feat & proto::kFeatureSsao) != 0u;
  const bool giOn = (feat & proto::kFeatureGi) != 0u;
  ao.enabled = ssaoOn;
  ao.aoType = View::AmbientOcclusionOptions::AmbientOcclusionType::GTAO;
  if (ssaoOn)
  {
    if (tier == proto::QualityTier::Ultra)
    {
      ao.resolution = 0.5f;
      ao.radius = 1.05f;
      ao.intensity = 1.15f;
      ao.power = 1.15f;
      ao.quality = View::QualityLevel::HIGH;
      ao.lowPassFilter = View::QualityLevel::HIGH;
      ao.upsampling = View::QualityLevel::HIGH;
      ao.bentNormals = false;
      ao.gtao.sampleSliceCount = 6u;
      ao.gtao.sampleStepsPerSlice = 4u;
      ao.ssct.enabled = giOn;
      ao.ssct.intensity = 0.40f;
      ao.ssct.shadowDistance = 0.45f;
      ao.ssct.contactDistanceMax = 0.9f;
      // SSCT lightDirection is in Filament view space (-Y = downward)
      ao.ssct.lightDirection = {0.0f, -1.0f, 0.0f};
      ao.ssct.sampleCount = 6u;
      ao.ssct.rayCount = 1u;
    }
    else if (tier == proto::QualityTier::High)
    {
      ao.resolution = 0.5f;
      ao.radius = 0.95f;
      ao.intensity = 1.1f;
      ao.power = 1.15f;
      ao.quality = View::QualityLevel::HIGH;
      ao.lowPassFilter = View::QualityLevel::HIGH;
      ao.upsampling = View::QualityLevel::HIGH;
      ao.bentNormals = false;
      ao.gtao.sampleSliceCount = 4u;
      ao.gtao.sampleStepsPerSlice = 3u;
      ao.ssct.enabled = giOn;
      ao.ssct.intensity = 0.35f;
      ao.ssct.shadowDistance = 0.40f;
      ao.ssct.contactDistanceMax = 0.85f;
      ao.ssct.lightDirection = {0.0f, -1.0f, 0.0f};
      ao.ssct.sampleCount = 4u;
      ao.ssct.rayCount = 1u;
    }
    else
    {
      ao.resolution = 0.5f;
      ao.radius = 0.75f;
      ao.intensity = 1.0f;
      ao.power = 1.0f;
      ao.quality = View::QualityLevel::MEDIUM;
#ifdef __EMSCRIPTEN__
      ao.lowPassFilter = View::QualityLevel::MEDIUM;
#else
      ao.lowPassFilter = View::QualityLevel::HIGH;
#endif
      ao.upsampling = View::QualityLevel::MEDIUM;
      ao.bentNormals = false;
    }
  }
  _cv.view->setAmbientOcclusionOptions(ao);

  // SSR disabled by default to avoid glossy floor grazing dithering (matches
  // robotics_render_comparison/run_scene.py GZ_FILAMENT_SSR=0).
  View::ScreenSpaceReflectionsOptions ssr;
  ssr.enabled = false;
  _cv.view->setScreenSpaceReflectionsOptions(ssr);

  // Bloom
  View::BloomOptions bloom;
  const bool bloomOn = (feat & proto::kFeatureBloom) != 0u;
  if (bloomOn)
  {
    bloom.enabled = true;
    bloom.threshold = true;
    bloom.blendMode = View::BloomOptions::BlendMode::ADD;
    bloom.strength = (tier == proto::QualityTier::Ultra) ? 0.10f : 0.07f;
    bloom.levels = (tier == proto::QualityTier::Ultra) ? 6u : 5u;
    bloom.resolution = (tier >= proto::QualityTier::High) ? 384u : 256u;
    bloom.quality = (tier == proto::QualityTier::Ultra)
                        ? View::QualityLevel::HIGH
                        : View::QualityLevel::MEDIUM;
  }
  _cv.view->setBloomOptions(bloom);

  // MSAA + TAA + FXAA: when TAA is active (High/Ultra), cap hardware MSAA at
  // 2x without customResolve to avoid paying 4x MSAA bandwidth on top of Halton
  // TAA while still keeping the live MSAA toggle functional.
#ifdef __EMSCRIPTEN__
  const bool taaOn = false;
#else
  const bool taaOn = ssaoOn && (tier >= proto::QualityTier::High);
#endif
  const bool msaaOn = (feat & proto::kFeatureMsaa) != 0u;
  View::MultiSampleAntiAliasingOptions msaa;
  msaa.enabled = msaaOn;
  msaa.sampleCount = msaaOn ? (taaOn ? 2u : 4u) : 1u;
  msaa.customResolve = false;
  _cv.view->setMultiSampleAntiAliasingOptions(msaa);
  View::TemporalAntiAliasingOptions taa;
  if (taaOn)
  {
    taa.enabled = true;
    taa.feedback = 0.12f;
    taa.lodBias = -0.5f;
    taa.sharpness = (tier == proto::QualityTier::Ultra) ? 0.14f : 0.08f;
    taa.useYCoCg = true;
    taa.hdr = true;
    taa.boxType = View::TemporalAntiAliasingOptions::BoxType::AABB_VARIANCE;
    taa.boxClipping = View::TemporalAntiAliasingOptions::BoxClipping::ACCURATE;
    taa.jitterPattern =
        (tier == proto::QualityTier::Ultra)
            ? View::TemporalAntiAliasingOptions::JitterPattern::HALTON_23_X16
            : View::TemporalAntiAliasingOptions::JitterPattern::HALTON_23_X8;
    taa.preventFlickering = true;
    taa.depthDisocclusion = true;
    taa.motionAdaptiveHistory = true;
  }
  _cv.view->setTemporalAntiAliasingOptions(taa);

  _cv.view->setAntiAliasing((msaaOn || taaOn) ? View::AntiAliasing::NONE
                                              : View::AntiAliasing::FXAA);

  // X-ray overlay channel depth clear (channel 6 renders depth_check_enabled=false)
  _cv.view->setChannelDepthClearEnabled(6u, this->xrayVisualCount_ > 0);
}

// ===========================================================================
// Environment, IBL & Skybox
// ===========================================================================

void FilamentSceneEngine::SetAmbientColor(float _r, float _g, float _b)
{
  const bool changed =
      std::abs(this->ambientColor_[0] - _r) > 1e-4f ||
      std::abs(this->ambientColor_[1] - _g) > 1e-4f ||
      std::abs(this->ambientColor_[2] - _b) > 1e-4f;
  this->ambientColor_[0] = _r;
  this->ambientColor_[1] = _g;
  this->ambientColor_[2] = _b;
  if (changed)
    this->RebuildIblAndSkybox();
}

void FilamentSceneEngine::SetBackgroundColor(
    float _r, float _g, float _b, float _a)
{
  this->bgColor_[0] = _r;
  this->bgColor_[1] = _g;
  this->bgColor_[2] = _b;
  this->bgColor_[3] = _a;
  if (this->colorSkybox_)
  {
    this->colorSkybox_->setColor({_r, _g, _b, 1.0f});
  }
}

void FilamentSceneEngine::SetSkyEnabled(bool _enabled)
{
  this->skyEnabled_ = _enabled;
  if (!this->scene_)
    return;
  if (this->skyEnabled_ && this->hdrSkybox_ &&
      (this->quality_.enabledFeatures & proto::kFeatureIbl) != 0u)
  {
    this->scene_->setSkybox(this->hdrSkybox_);
  }
  else
  {
    this->scene_->setSkybox(this->colorSkybox_);
  }
}

bool FilamentSceneEngine::LoadEnvironmentFromEquirect(
    const std::string &_cacheKey,
    uint32_t _eqW,
    uint32_t _eqH,
    const std::vector<float> &_eqRgba)
{
  if (!this->engine_ || _eqW == 0 || _eqH == 0 ||
      _eqRgba.size() < static_cast<size_t>(_eqW) * _eqH * 4u)
  {
    return false;
  }

#ifdef __EMSCRIPTEN__
  const uint32_t cubeSize = 256u;
#else
  const uint32_t cubeSize =
      (this->quality_.tier >= proto::QualityTier::High) ? 512u : 256u;
#endif
  std::vector<float> faces;
  EquirectToZUpCube(_eqRgba, _eqW, _eqH, cubeSize, faces);
  ComputeIrradianceShFloat(faces, cubeSize, this->iblSh_);

  if (this->scene_)
  {
    this->scene_->setIndirectLight(nullptr);
    this->scene_->setSkybox(this->colorSkybox_);
  }
  if (this->iblLight_) { this->engine_->destroy(this->iblLight_); this->iblLight_ = nullptr; }
  if (this->hdrSkybox_) { this->engine_->destroy(this->hdrSkybox_); this->hdrSkybox_ = nullptr; }
  if (this->iblReflectionsTex_) { this->engine_->destroy(this->iblReflectionsTex_); this->iblReflectionsTex_ = nullptr; }
  if (this->iblIrradianceTex_) { this->engine_->destroy(this->iblIrradianceTex_); this->iblIrradianceTex_ = nullptr; }
  if (this->envCubeTex_) { this->engine_->destroy(this->envCubeTex_); this->envCubeTex_ = nullptr; }

  const auto cubeFmt = filament::Texture::InternalFormat::RGBA16F;
  const bool canMips =
      filament::Texture::isTextureFormatMipmappable(*this->engine_, cubeFmt);
  uint8_t levels = 1u;
  if (canMips)
  {
    while ((cubeSize >> levels) > 0u)
      ++levels;
  }
  this->envCubeTex_ = filament::Texture::Builder()
                          .width(cubeSize)
                          .height(cubeSize)
                          .levels(levels)
                          .sampler(filament::Texture::Sampler::SAMPLER_CUBEMAP)
                          .format(cubeFmt)
                          .usage(filament::Texture::Usage::DEFAULT |
                                 (levels > 1u ? filament::Texture::Usage::GEN_MIPMAPPABLE
                                              : filament::Texture::Usage::NONE))
                          .build(*this->engine_);
  auto *buf = new float[faces.size()];
  std::memcpy(buf, faces.data(), faces.size() * sizeof(float));
  this->envCubeTex_->setImage(
      *this->engine_, 0, 0, 0, 0, cubeSize, cubeSize, 6,
      filament::Texture::PixelBufferDescriptor(
          buf, faces.size() * sizeof(float), filament::Texture::Format::RGBA,
          filament::Texture::Type::FLOAT, &FreeArrayBuffer<float>));
  if (levels > 1u)
    this->envCubeTex_->generateMipmaps(*this->engine_);

#if GZ_FILAMENT_HAS_IBLPREFILTER
  const bool canPrefilter =
      filament::Texture::isTextureFormatMipmappable(
          *this->engine_, filament::Texture::InternalFormat::R11F_G11F_B10F);
  if (canPrefilter)
  {
    std::lock_guard<std::mutex> lk(gFilamentLifecycleMtx);
    IBLPrefilterContext ctx(*this->engine_);
    IBLPrefilterContext::SpecularFilter::Config cfg;
#ifdef __EMSCRIPTEN__
    cfg.sampleCount = 256u;
#else
    cfg.sampleCount =
        (this->quality_.tier >= proto::QualityTier::High) ? 1024u : 512u;
#endif
    cfg.levelCount = 6u;
    IBLPrefilterContext::SpecularFilter filter(ctx, cfg);
    IBLPrefilterContext::SpecularFilter::Options opt;
    opt.generateMipmap = false;
    this->iblReflectionsTex_ = filter(opt, this->envCubeTex_);

    IBLPrefilterContext::IrradianceFilter::Config irrCfg;
#ifdef __EMSCRIPTEN__
    irrCfg.sampleCount = 256u;
#else
    irrCfg.sampleCount = 1024u;
#endif
    IBLPrefilterContext::IrradianceFilter irrFilter(ctx, irrCfg);
    IBLPrefilterContext::IrradianceFilter::Options irrOpt;
    irrOpt.generateMipmap = false;
    this->iblIrradianceTex_ = irrFilter(irrOpt, this->envCubeTex_);
  }
#endif
  this->FlushAndWait();

  this->loadedHdrPath_ = _cacheKey;
  this->hasHdrSource_ = true;
  this->hdrDefaultIblLux_ =
      (this->quality_.iblIntensityLux > 1.0f) ? this->quality_.iblIntensityLux : 1000.0f;

  this->hdrSkybox_ = filament::Skybox::Builder()
                         .environment(this->envCubeTex_)
                         .intensity(this->quality_.iblIntensityLux)
                         .build(*this->engine_);
  this->hdrSkybox_->setLayerMask(0xff, kSkyLayer);

  this->RebuildIblAndSkybox();

  if (this->opts_.verbose)
  {
    std::cerr << "[gz_remote_filament_server] Prefiltered HDRI IBL+Skybox: '"
              << _cacheKey << "' (" << _eqW << "x" << _eqH << " -> cube "
              << cubeSize << ", intensity=" << this->quality_.iblIntensityLux
              << " lux)" << std::endl;
  }
  return true;
}

bool FilamentSceneEngine::LoadEnvironmentHdrFromMemory(
    const std::string &_cacheKey,
    const uint8_t *_bytes,
    size_t _len,
    bool _forceReload)
{
  if (!this->engine_ || !_bytes || _len == 0)
    return false;
  if (!_forceReload && this->hasHdrSource_ && this->loadedHdrPath_ == _cacheKey)
    return true;

  uint32_t eqW = 0, eqH = 0;
  std::vector<float> eqRgba;
  bool loaded = LoadRadianceHdrFromMemory(_bytes, _len, eqW, eqH, eqRgba);
  if (!loaded)
  {
    int w = 0, h = 0;
    std::vector<unsigned char> px;
    if (DecodeRgba8FromMemory(_bytes, _len, w, h, px))
    {
      eqW = static_cast<uint32_t>(w);
      eqH = static_cast<uint32_t>(h);
      const size_t n = static_cast<size_t>(eqW) * eqH * 4u;
      eqRgba.resize(n);
      for (size_t i = 0; i < n; i += 4u)
      {
        eqRgba[i + 0] = std::pow(px[i + 0] / 255.0f, 2.2f);
        eqRgba[i + 1] = std::pow(px[i + 1] / 255.0f, 2.2f);
        eqRgba[i + 2] = std::pow(px[i + 2] / 255.0f, 2.2f);
        eqRgba[i + 3] = 1.0f;
      }
      loaded = true;
    }
  }
  if (!loaded)
    return false;
  return this->LoadEnvironmentFromEquirect(_cacheKey, eqW, eqH, eqRgba);
}

void FilamentSceneEngine::ClearEnvironmentHdr()
{
  if (!this->hasHdrSource_ && this->loadedHdrPath_.empty())
    return;
  this->hasHdrSource_ = false;
  this->loadedHdrPath_.clear();
  this->RebuildIblAndSkybox();
}

bool FilamentSceneEngine::LoadEnvironmentHdr(
    const std::string &_path, bool _forceReload)
{
  if (!this->engine_ || _path.empty())
    return false;
  if (!_forceReload && this->hasHdrSource_ && this->loadedHdrPath_ == _path)
    return true;

  uint32_t eqW = 0, eqH = 0;
  std::vector<float> eqRgba;
  bool loaded = false;

  if (IsHdrFile(_path))
  {
    loaded = LoadRadianceHdr(_path, eqW, eqH, eqRgba);
  }
  else
  {
#ifdef __EMSCRIPTEN__
    const auto bytes = ReadWholeFile(_path);
    return this->LoadEnvironmentHdrFromMemory(
        _path, bytes.data(), bytes.size(), _forceReload);
#else
    // Fallback for LDR equirectangular images (.png / .jpg)
    gz::common::Image img;
    if (img.Load(_path) == 0 && img.Width() > 0 && img.Height() > 0)
    {
      eqW = img.Width();
      eqH = img.Height();
      const auto rgba = img.RGBAData();
      if (rgba.size() == static_cast<size_t>(eqW) * eqH * 4u)
      {
        eqRgba.resize(rgba.size());
        for (size_t i = 0; i < rgba.size(); i += 4u)
        {
          // sRGB -> linear approximation
          eqRgba[i + 0] = std::pow(rgba[i + 0] / 255.0f, 2.2f);
          eqRgba[i + 1] = std::pow(rgba[i + 1] / 255.0f, 2.2f);
          eqRgba[i + 2] = std::pow(rgba[i + 2] / 255.0f, 2.2f);
          eqRgba[i + 3] = 1.0f;
        }
        loaded = true;
      }
    }
#endif
  }

  if (!loaded)
    return false;

  return this->LoadEnvironmentFromEquirect(_path, eqW, eqH, eqRgba);
}

void FilamentSceneEngine::RebuildIblAndSkybox()
{
  if (!this->engine_ || !this->scene_)
    return;

  // Always maintain a pure constant-ambient fallback for when IBL is disabled.
  if (this->ambientOnlyLight_)
  {
    if (this->scene_->getIndirectLight() == this->ambientOnlyLight_)
      this->scene_->setIndirectLight(nullptr);
    this->engine_->destroy(this->ambientOnlyLight_);
    this->ambientOnlyLight_ = nullptr;
  }
  {
    // Constant 1-band ambient SH calibrated to kRefLux (1/3 matches Ogre2 ambient)
    filament::math::float3 sh1[1] = {{
        this->ambientColor_[0] * (1.0f / 3.0f),
        this->ambientColor_[1] * (1.0f / 3.0f),
        this->ambientColor_[2] * (1.0f / 3.0f)}};
    this->ambientOnlyLight_ = filament::IndirectLight::Builder()
                                  .irradiance(1, sh1)
                                  .reflections(this->blackCubeTex_)
                                  .intensity(kRefLux)
                                  .build(*this->engine_);
  }

  const bool iblOn = (this->quality_.enabledFeatures & proto::kFeatureIbl) != 0u;
  if (!iblOn)
  {
    this->scene_->setIndirectLight(this->ambientOnlyLight_);
    this->scene_->setSkybox(this->colorSkybox_);
    return;
  }

  // If no explicit HDRI was loaded, synthesize procedural studio IBL dome
  if (!this->hasHdrSource_)
  {
    if (this->iblLight_)
    {
      if (this->scene_->getIndirectLight() == this->iblLight_)
        this->scene_->setIndirectLight(nullptr);
      this->engine_->destroy(this->iblLight_);
      this->iblLight_ = nullptr;
    }
    if (this->iblReflectionsTex_)
    {
      this->engine_->destroy(this->iblReflectionsTex_);
      this->iblReflectionsTex_ = nullptr;
    }
    if (this->iblIrradianceTex_)
    {
      this->engine_->destroy(this->iblIrradianceTex_);
      this->iblIrradianceTex_ = nullptr;
    }
    if (this->hdrSkybox_)
    {
      if (this->scene_->getSkybox() == this->hdrSkybox_)
        this->scene_->setSkybox(this->colorSkybox_);
      this->engine_->destroy(this->hdrSkybox_);
      this->hdrSkybox_ = nullptr;
    }
    if (this->envCubeTex_)
    {
      this->engine_->destroy(this->envCubeTex_);
      this->envCubeTex_ = nullptr;
    }

    constexpr uint32_t kStudioSize = 64u;
    std::vector<float> faces;
    SynthesizeStudioCube(kStudioSize, this->ambientColor_, faces);
    ComputeIrradianceShFloat(faces, kStudioSize, this->iblSh_);

    const auto cubeFmt = filament::Texture::InternalFormat::RGBA16F;
    const bool canMips =
        filament::Texture::isTextureFormatMipmappable(*this->engine_, cubeFmt);
    uint8_t levels = 1u;
    if (canMips)
    {
      while ((kStudioSize >> levels) > 0u)
        ++levels;
    }
    this->envCubeTex_ = filament::Texture::Builder()
                            .width(kStudioSize)
                            .height(kStudioSize)
                            .levels(levels)
                            .sampler(filament::Texture::Sampler::SAMPLER_CUBEMAP)
                            .format(cubeFmt)
                            .usage(filament::Texture::Usage::DEFAULT |
                                   (levels > 1u ? filament::Texture::Usage::GEN_MIPMAPPABLE
                                                : filament::Texture::Usage::NONE))
                            .build(*this->engine_);
    auto *buf = new float[faces.size()];
    std::memcpy(buf, faces.data(), faces.size() * sizeof(float));
    this->envCubeTex_->setImage(
        *this->engine_, 0, 0, 0, 0, kStudioSize, kStudioSize, 6,
        filament::Texture::PixelBufferDescriptor(
            buf, faces.size() * sizeof(float), filament::Texture::Format::RGBA,
            filament::Texture::Type::FLOAT, &FreeArrayBuffer<float>));
    if (levels > 1u)
      this->envCubeTex_->generateMipmaps(*this->engine_);

#if GZ_FILAMENT_HAS_IBLPREFILTER
    const bool canPrefilter =
        filament::Texture::isTextureFormatMipmappable(
            *this->engine_, filament::Texture::InternalFormat::R11F_G11F_B10F);
    if (canPrefilter)
    {
      std::lock_guard<std::mutex> lk(gFilamentLifecycleMtx);
      IBLPrefilterContext ctx(*this->engine_);
      IBLPrefilterContext::SpecularFilter::Config cfg;
      cfg.sampleCount = 256u;
      cfg.levelCount = 6u;
      IBLPrefilterContext::SpecularFilter filter(ctx, cfg);
      IBLPrefilterContext::SpecularFilter::Options opt;
      opt.generateMipmap = false;
      this->iblReflectionsTex_ = filter(opt, this->envCubeTex_);

      IBLPrefilterContext::IrradianceFilter::Config irrCfg;
      irrCfg.sampleCount = 256u;
      IBLPrefilterContext::IrradianceFilter irrFilter(ctx, irrCfg);
      IBLPrefilterContext::IrradianceFilter::Options irrOpt;
      irrOpt.generateMipmap = false;
      this->iblIrradianceTex_ = irrFilter(irrOpt, this->envCubeTex_);
    }
#endif
    this->FlushAndWait();

    // Scale studio IBL intensity cleanly from ambient unless user set explicit lux
    if (!this->opts_.hasIblIntensityOverride)
    {
      const float avgAmb =
          (this->ambientColor_[0] + this->ambientColor_[1] + this->ambientColor_[2]) /
          3.0f;
      this->quality_.iblIntensityLux = std::clamp(avgAmb * 1100.0f, 180.0f, 650.0f);
    }

    this->hdrSkybox_ = filament::Skybox::Builder()
                           .environment(this->envCubeTex_)
                           .intensity(this->quality_.iblIntensityLux)
                           .build(*this->engine_);
    this->hdrSkybox_->setLayerMask(0xff, kSkyLayer);
  }

  if (!this->iblLight_ && (this->iblReflectionsTex_ || this->envCubeTex_))
  {
    auto builder = filament::IndirectLight::Builder()
                       .reflections(this->iblReflectionsTex_ ? this->iblReflectionsTex_
                                                             : this->envCubeTex_)
                       .intensity(this->quality_.iblIntensityLux);
    if (this->iblIrradianceTex_)
      builder.irradiance(this->iblIrradianceTex_);
    else
      builder.irradiance(3, this->iblSh_);
    this->iblLight_ = builder.build(*this->engine_);
  }
  else if (this->iblLight_)
  {
    this->iblLight_->setIntensity(this->quality_.iblIntensityLux);
  }

  this->scene_->setIndirectLight(this->iblLight_ ? this->iblLight_
                                                 : this->ambientOnlyLight_);
  this->scene_->setSkybox((this->skyEnabled_ && this->hdrSkybox_)
                              ? this->hdrSkybox_
                              : this->colorSkybox_);
}

// ===========================================================================
// Visibility Layer Allocation
// ===========================================================================

uint8_t FilamentSceneEngine::AllocVisualLayer(uint32_t _gzFlags)
{
  if (_gzFlags == 0u)
    return 0u;
  // Reserve kGuiOverlayLayer exclusively for GUI-only overlays (0x1u and
  // 0x1u|0x2u = GZ_VISIBILITY_GUI | GZ_VISIBILITY_SELECTABLE) so debug visuals
  // (COM, inertia, joints, collisions, frames, light icons, selection boxes,
  // grid) can never collide with world visibility masks or leak into sensors.
  if (IsGuiOnlyVisibilityFlags(_gzFlags))
    return kGuiOverlayLayer;
  for (int i = 0; i < 6; ++i)
  {
    if (this->layerFlagValues_[i] == _gzFlags)
      return static_cast<uint8_t>(1u << i);
    if (this->layerFlagValues_[i] == 0u)
    {
      this->layerFlagValues_[i] = _gzFlags;
      return static_cast<uint8_t>(1u << i);
    }
  }
  this->layerFlagValues_[5] |= _gzFlags;
  return static_cast<uint8_t>(1u << 5);
}

uint8_t FilamentSceneEngine::MaskToColorLayers(uint32_t _gzMask) const
{
  return static_cast<uint8_t>(this->MaskToSensorLayers(_gzMask) | kSkyLayer);
}

uint8_t FilamentSceneEngine::MaskToSensorLayers(uint32_t _gzMask) const
{
  uint8_t layers = 0u;
  for (int i = 0; i < 6; ++i)
  {
    if ((this->layerFlagValues_[i] & _gzMask) != 0u)
      layers |= static_cast<uint8_t>(1u << i);
  }
  if ((_gzMask & 0x1u) != 0u)
    layers |= kGuiOverlayLayer;
  return layers;
}

// ===========================================================================
// Materials & Textures
// ===========================================================================

filament::Material *FilamentSceneEngine::GetMaterial(const std::string &_name)
{
  if (!this->engine_)
    return nullptr;
  if (auto it = this->materials_.find(_name); it != this->materials_.end())
    return it->second;

  filament::Material *mat = nullptr;
#ifdef __EMSCRIPTEN__
  const uint8_t *pkgData = nullptr;
  size_t pkgSize = 0;
  if (_name == "rf_lit") { pkgData = RF_WASM_MATERIALS_RF_LIT_DATA; pkgSize = RF_WASM_MATERIALS_RF_LIT_SIZE; }
  else if (_name == "rf_lit_masked") { pkgData = RF_WASM_MATERIALS_RF_LIT_MASKED_DATA; pkgSize = RF_WASM_MATERIALS_RF_LIT_MASKED_SIZE; }
  else if (_name == "rf_lit_transparent") { pkgData = RF_WASM_MATERIALS_RF_LIT_TRANSPARENT_DATA; pkgSize = RF_WASM_MATERIALS_RF_LIT_TRANSPARENT_SIZE; }
  else if (_name == "rf_unlit") { pkgData = RF_WASM_MATERIALS_RF_UNLIT_DATA; pkgSize = RF_WASM_MATERIALS_RF_UNLIT_SIZE; }
  else if (_name == "rf_unlit_transparent") { pkgData = RF_WASM_MATERIALS_RF_UNLIT_TRANSPARENT_DATA; pkgSize = RF_WASM_MATERIALS_RF_UNLIT_TRANSPARENT_SIZE; }
  else if (_name == "rf_overlay") { pkgData = RF_WASM_MATERIALS_RF_OVERLAY_DATA; pkgSize = RF_WASM_MATERIALS_RF_OVERLAY_SIZE; }
  else if (_name == "rf_overlay_xray") { pkgData = RF_WASM_MATERIALS_RF_OVERLAY_XRAY_DATA; pkgSize = RF_WASM_MATERIALS_RF_OVERLAY_XRAY_SIZE; }
  else if (_name == "rf_overlay_points") { pkgData = RF_WASM_MATERIALS_RF_OVERLAY_POINTS_DATA; pkgSize = RF_WASM_MATERIALS_RF_OVERLAY_POINTS_SIZE; }
  else if (_name == "rf_depth_packed") { pkgData = RF_WASM_MATERIALS_RF_DEPTH_PACKED_DATA; pkgSize = RF_WASM_MATERIALS_RF_DEPTH_PACKED_SIZE; }
  else if (_name == "rf_depth") { pkgData = RF_WASM_MATERIALS_RF_DEPTH_DATA; pkgSize = RF_WASM_MATERIALS_RF_DEPTH_SIZE; }
  else if (_name == "rf_flat") { pkgData = RF_WASM_MATERIALS_RF_FLAT_DATA; pkgSize = RF_WASM_MATERIALS_RF_FLAT_SIZE; }
  else if (_name == "rf_thermal") { pkgData = RF_WASM_MATERIALS_RF_THERMAL_DATA; pkgSize = RF_WASM_MATERIALS_RF_THERMAL_SIZE; }
  else if (_name == "rf_wide_angle") { pkgData = RF_WASM_MATERIALS_RF_WIDE_ANGLE_DATA; pkgSize = RF_WASM_MATERIALS_RF_WIDE_ANGLE_SIZE; }
  if (!pkgData || pkgSize == 0)
  {
    std::cerr << "[gz_filament_wasm] Unknown embedded material '" << _name
              << "'" << std::endl;
    return nullptr;
  }
  mat = filament::Material::Builder()
            .package(pkgData, pkgSize)
            .build(*this->engine_);
#else
  std::vector<fs::path> candidates;
  if (!this->opts_.materialsDir.empty())
    candidates.push_back(fs::path(this->opts_.materialsDir) / (_name + ".filamat"));
  candidates.push_back(fs::path("filament_materials") / (_name + ".filamat"));

  std::vector<uint8_t> bytes;
  for (const auto &p : candidates)
  {
    bytes = ReadWholeFile(p.string());
    if (!bytes.empty())
      break;
  }
  if (bytes.empty())
  {
    std::cerr << "[gz_remote_filament_server] Could not load material '"
              << _name << ".filamat' from '" << this->opts_.materialsDir << "'"
              << std::endl;
    return nullptr;
  }

  mat = filament::Material::Builder()
            .package(bytes.data(), bytes.size())
            .build(*this->engine_);
#endif
  if (!mat)
  {
    std::cerr << "[gz_remote_filament_server] Material::Builder failed for '"
              << _name << "'" << std::endl;
    return nullptr;
  }

  // Bind safe 1x1 default samplers so strict Metal validation never faults
  const auto linSamp = DefaultColorSampler(false);
  if (mat->hasParameter("baseColorMap") && mat->isSampler("baseColorMap"))
    mat->setDefaultParameter("baseColorMap", this->whiteSrgbTex_, linSamp);
  if (mat->hasParameter("normalMap") && mat->isSampler("normalMap"))
    mat->setDefaultParameter("normalMap", this->flatNormalTex_, linSamp);
  if (mat->hasParameter("roughnessMap") && mat->isSampler("roughnessMap"))
    mat->setDefaultParameter("roughnessMap", this->whiteLinearTex_, linSamp);
  if (mat->hasParameter("metalnessMap") && mat->isSampler("metalnessMap"))
    mat->setDefaultParameter("metalnessMap", this->whiteLinearTex_, linSamp);
  if (mat->hasParameter("emissiveMap") && mat->isSampler("emissiveMap"))
    mat->setDefaultParameter("emissiveMap", this->whiteSrgbTex_, linSamp);
  if (mat->hasParameter("lightMap") && mat->isSampler("lightMap"))
    mat->setDefaultParameter("lightMap", this->whiteSrgbTex_, linSamp);
  if (mat->hasParameter("aoMap") && mat->isSampler("aoMap"))
    mat->setDefaultParameter("aoMap", this->whiteLinearTex_, linSamp);

  this->materials_[_name] = mat;
  return mat;
}

bool FilamentSceneEngine::HasCachedTexture(
    const std::string &_cacheKey, bool _srgb) const
{
  const std::string key = (_srgb ? "S:" : "L:") + _cacheKey;
  return this->textures_.find(key) != this->textures_.end();
}

bool FilamentSceneEngine::HasCachedGltf(const std::string &_cacheKey) const
{
  return this->gltfCache_.find(_cacheKey) != this->gltfCache_.end();
}

bool FilamentSceneEngine::HasCachedCpuMesh(const std::string &_cacheKey) const
{
  auto it = this->assimpMeshCache_.find(_cacheKey);
  return it != this->assimpMeshCache_.end() && !it->second.empty();
}

filament::Texture *FilamentSceneEngine::LoadTexture2DFromMemory(
    const std::string &_cacheKey,
    const uint8_t *_bytes,
    size_t _len,
    bool _srgb)
{
  if (!this->engine_ || _cacheKey.empty() || !_bytes || _len == 0)
    return nullptr;
  const std::string key = (_srgb ? "S:" : "L:") + _cacheKey;
  if (auto it = this->textures_.find(key); it != this->textures_.end())
    return it->second;

  int iw = 0, ih = 0;
  std::vector<unsigned char> rgba;
  if (!DecodeRgba8FromMemory(_bytes, _len, iw, ih, rgba))
    return nullptr;

  const uint32_t w = static_cast<uint32_t>(iw);
  const uint32_t h = static_cast<uint32_t>(ih);
  const size_t expected = static_cast<size_t>(w) * h * 4u;
  auto *buf = new uint8_t[expected];
  const size_t rowBytes = static_cast<size_t>(w) * 4u;
  for (uint32_t y = 0; y < h; ++y)
  {
    std::memcpy(buf + static_cast<size_t>(y) * rowBytes,
                rgba.data() + static_cast<size_t>(h - 1u - y) * rowBytes,
                rowBytes);
  }

  const auto fmt = _srgb ? filament::Texture::InternalFormat::SRGB8_A8
                         : filament::Texture::InternalFormat::RGBA8;
  const bool mips = filament::Texture::isTextureFormatMipmappable(*this->engine_, fmt);
  uint8_t levels = 1u;
  while (mips && (std::max(w, h) >> levels) > 0u)
    ++levels;

  filament::Texture *tex =
      filament::Texture::Builder()
          .width(w)
          .height(h)
          .levels(levels)
          .sampler(filament::Texture::Sampler::SAMPLER_2D)
          .format(fmt)
          .usage(filament::Texture::Usage::DEFAULT |
                 (levels > 1u ? filament::Texture::Usage::GEN_MIPMAPPABLE
                              : filament::Texture::Usage::NONE))
          .build(*this->engine_);
  tex->setImage(*this->engine_, 0,
                filament::Texture::PixelBufferDescriptor(
                    buf, expected, filament::Texture::Format::RGBA,
                    filament::Texture::Type::UBYTE, &FreeArrayBuffer<uint8_t>));
  if (levels > 1u)
    tex->generateMipmaps(*this->engine_);
#ifdef __EMSCRIPTEN__
  // Upload immediately and release CPU RGBA buffer from Wasm linear memory.
  this->engine_->flush();
  this->engine_->execute();
#endif

  this->textures_[key] = tex;
  return tex;
}

filament::Texture *FilamentSceneEngine::LoadTexture2D(
    const std::string &_path, bool _srgb)
{
  if (!this->engine_ || _path.empty())
    return nullptr;
  const std::string key = (_srgb ? "S:" : "L:") + _path;
  if (auto it = this->textures_.find(key); it != this->textures_.end())
    return it->second;

#ifdef __EMSCRIPTEN__
  const auto bytes = ReadWholeFile(_path);
  return this->LoadTexture2DFromMemory(_path, bytes.data(), bytes.size(), _srgb);
#else
  gz::common::Image img;
  if (img.Load(_path) != 0 || img.Width() == 0 || img.Height() == 0)
    return nullptr;

  const uint32_t w = img.Width();
  const uint32_t h = img.Height();
  const auto rgba = img.RGBAData();
  const size_t expected = static_cast<size_t>(w) * h * 4u;
  if (rgba.size() != expected)
    return nullptr;

  // Flip vertically (gz::common::Image is top-down; Filament expects bottom-up with flipUV=true)
  auto *buf = new uint8_t[expected];
  const size_t rowBytes = static_cast<size_t>(w) * 4u;
  for (uint32_t y = 0; y < h; ++y)
  {
    std::memcpy(buf + static_cast<size_t>(y) * rowBytes,
                rgba.data() + static_cast<size_t>(h - 1u - y) * rowBytes,
                rowBytes);
  }

  const auto fmt = _srgb ? filament::Texture::InternalFormat::SRGB8_A8
                         : filament::Texture::InternalFormat::RGBA8;
  const bool mips = filament::Texture::isTextureFormatMipmappable(*this->engine_, fmt);
  uint8_t levels = 1u;
  while (mips && (std::max(w, h) >> levels) > 0u)
    ++levels;

  filament::Texture *tex =
      filament::Texture::Builder()
          .width(w)
          .height(h)
          .levels(levels)
          .sampler(filament::Texture::Sampler::SAMPLER_2D)
          .format(fmt)
          .usage(filament::Texture::Usage::DEFAULT |
                 (levels > 1u ? filament::Texture::Usage::GEN_MIPMAPPABLE
                              : filament::Texture::Usage::NONE))
          .build(*this->engine_);
  tex->setImage(*this->engine_, 0,
                filament::Texture::PixelBufferDescriptor(
                    buf, expected, filament::Texture::Format::RGBA,
                    filament::Texture::Type::UBYTE, &FreeArrayBuffer<uint8_t>));
  if (levels > 1u)
    tex->generateMipmaps(*this->engine_);
#ifdef __EMSCRIPTEN__
  // Upload immediately and release CPU RGBA buffer from Wasm linear memory.
  this->engine_->flush();
  this->engine_->execute();
#endif

  this->textures_[key] = tex;
  return tex;
#endif
}

filament::MaterialInstance *FilamentSceneEngine::CreatePbrMaterialInstance(
    const MaterialParamsCache &_p,
    bool _forceTransparent,
    float _transparencyOverride)
{
  const float transp = (_transparencyOverride >= 0.0f)
                           ? std::clamp(_transparencyOverride, 0.0f, 1.0f)
                           : std::clamp(_p.transparency, 0.0f, 1.0f);
  const float alpha = std::clamp(
      (_transparencyOverride >= 0.0f)
          ? (1.0f - transp)
          : std::min(_p.baseColor[3], 1.0f - transp),
      0.0f, 1.0f);
  const bool wantTransparent =
      _forceTransparent || (alpha < 0.995f) ||
      (_p.alphaMode == proto::AlphaMode::Blend && alpha < 0.999f);
  const bool wantMasked =
      !wantTransparent && (_p.alphaMode == proto::AlphaMode::Mask);

  std::string matName;
  if (!_p.lightingEnabled)
  {
    matName = wantTransparent ? "rf_unlit_transparent" : "rf_unlit";
  }
  else if (wantTransparent)
  {
    matName = "rf_lit_transparent";
  }
  else if (wantMasked)
  {
    matName = "rf_lit_masked";
  }
  else
  {
    matName = "rf_lit";
  }

  filament::Material *baseMat = this->GetMaterial(matName);
  if (!baseMat)
    return nullptr;

  filament::MaterialInstance *mi = baseMat->createInstance();
  mi->setParameter("baseColor", filament::math::float4{
                                    _p.baseColor[0], _p.baseColor[1],
                                    _p.baseColor[2], alpha});
  if (wantTransparent)
  {
    mi->setDoubleSided(_p.doubleSided);
    mi->setTransparencyMode(
        (_p.depthCheckEnabled && _p.doubleSided)
            ? filament::MaterialInstance::TransparencyMode::TWO_PASSES_TWO_SIDES
            : filament::MaterialInstance::TransparencyMode::DEFAULT);
  }
  else if (_p.doubleSided)
  {
    mi->setDoubleSided(true);
  }
  if (!_p.depthCheckEnabled)
  {
    mi->setDepthCulling(false);
    mi->setDepthWrite(false);
  }
  else if (!_p.depthWriteEnabled || wantTransparent)
  {
    mi->setDepthWrite(false);
  }
  if (wantMasked)
    mi->setMaskThreshold(_p.alphaCutoff);

  filament::Texture *albedoTex = this->LoadTexture2D(_p.albedoPath, true);
  mi->setParameter("hasTexture", albedoTex ? 1 : 0);
  if (albedoTex)
    mi->setParameter("baseColorMap", albedoTex, DefaultColorSampler(true));

  if (_p.lightingEnabled)
  {
    mi->setParameter("roughness", std::clamp(_p.roughness, 0.04f, 1.0f));
    mi->setParameter("metallic", std::clamp(_p.metallic, 0.0f, 1.0f));
    mi->setParameter("clearcoat", std::clamp(_p.clearcoat, 0.0f, 1.0f));
    mi->setParameter("clearcoatRoughness",
                     std::clamp(_p.clearcoatRoughness, 0.04f, 1.0f));

    int flags = 0;
    if (auto *t = this->LoadTexture2D(_p.normalPath, false))
    {
      flags |= 1;
      mi->setParameter("normalMap", t, DefaultColorSampler(true));
    }
    if (auto *t = this->LoadTexture2D(_p.roughnessPath, false))
    {
      flags |= 2;
      mi->setParameter("roughnessMap", t, DefaultColorSampler(true));
    }
    if (auto *t = this->LoadTexture2D(_p.metalnessPath, false))
    {
      flags |= 4;
      mi->setParameter("metalnessMap", t, DefaultColorSampler(true));
    }
    const filament::math::float3 em{_p.emissive[0], _p.emissive[1], _p.emissive[2]};
    const bool hasEmConst = (em.x > 0.0f || em.y > 0.0f || em.z > 0.0f);
    if (auto *t = this->LoadTexture2D(_p.emissivePath, true))
    {
      flags |= 8;
      mi->setParameter("emissiveMap", t, DefaultColorSampler(true));
    }
    if (auto *t = this->LoadTexture2D(_p.lightMapPath, true))
    {
      flags |= 16;
      mi->setParameter("lightMap", t, DefaultColorSampler(true));
    }
    if (auto *t = this->LoadTexture2D(_p.aoPath, false))
    {
      flags |= 32;
      mi->setParameter("aoMap", t, DefaultColorSampler(true));
    }
    mi->setParameter("mapFlags", flags);
    mi->setParameter("emissive", em);
    mi->setParameter("emissiveMapTint",
                     hasEmConst ? em : filament::math::float3{1.0f, 1.0f, 1.0f});
  }
  return mi;
}

filament::MaterialInstance *FilamentSceneEngine::GetDepthMaterialInstance()
{
  if (!this->depthMatInst_)
  {
    auto *mat = this->GetMaterial(
        this->packedFloatTargets_ ? "rf_depth_packed" : "rf_depth");
    if (mat)
    {
      this->depthMatInst_ = mat->createInstance();
      if (this->depthMatInst_)
        this->depthMatInst_->commit(*this->engine_);
    }
  }
  return this->depthMatInst_;
}

filament::MaterialInstance *FilamentSceneEngine::GetFlatMaterialInstance(
    uint32_t _rgb24)
{
  const uint32_t key = _rgb24 & 0xFFFFFFu;
  if (auto it = this->flatMatCache_.find(key); it != this->flatMatCache_.end())
    return it->second;
  auto *mat = this->GetMaterial("rf_flat");
  if (!mat)
    return nullptr;
  auto *mi = mat->createInstance();
  mi->setParameter("color", filament::math::float3{
                                ((key >> 0) & 0xFFu) / 255.0f,
                                ((key >> 8) & 0xFFu) / 255.0f,
                                ((key >> 16) & 0xFFu) / 255.0f});
  mi->commit(*this->engine_);
  this->flatMatCache_[key] = mi;
  return mi;
}

filament::MaterialInstance *
FilamentSceneEngine::GetThermalTextureMaterialInstance(
    FilamentVisualHandle &_vis,
    float _camMinTemp,
    float _camMaxTemp,
    float _resolution,
    float _maxQuant)
{
  if (!this->engine_ || _vis.temperatureMapPath.empty())
    return nullptr;
  filament::Texture *tex =
      this->LoadTexture2D(_vis.temperatureMapPath, /*_srgb=*/false);
  if (!tex)
    return nullptr;
  const float texMin = _vis.hasTempMin ? _vis.tempMin : _camMinTemp;
  const float texMax =
      (_vis.hasTempMax && _vis.tempMax > texMin) ? _vis.tempMax : _camMaxTemp;
  const float safeRes = std::max(_resolution, 1e-6f);

  // Key cache by full thermal parameter tuple so multiple ThermalCameras with
  // different formats/resolutions in the same BeginFrame() never clobber UBOs.
  char keyBuf[256];
  std::snprintf(
      keyBuf, sizeof(keyBuf), "|%.4f|%.4f|%.4f|%.4f|%.6f|%.1f",
      texMin, texMax, _camMinTemp, _camMaxTemp, safeRes, _maxQuant);
  const std::string key = _vis.temperatureMapPath + keyBuf;
  if (auto it = this->thermalMatCache_.find(key);
      it != this->thermalMatCache_.end())
  {
    return it->second;
  }

  auto *mat = this->GetMaterial("rf_thermal");
  if (!mat)
    return nullptr;
  auto *mi = mat->createInstance();
  if (!mi)
    return nullptr;

  filament::TextureSampler sampler(
      filament::TextureSampler::MinFilter::LINEAR,
      filament::TextureSampler::MagFilter::LINEAR,
      filament::TextureSampler::WrapMode::CLAMP_TO_EDGE);
  mi->setParameter("tempMap", tex, sampler);
  mi->setParameter("texMinTemp", texMin);
  mi->setParameter("texMaxTemp", texMax);
  mi->setParameter("camMinTemp", _camMinTemp);
  mi->setParameter("camMaxTemp", _camMaxTemp);
  mi->setParameter("resolution", safeRes);
  mi->setParameter("maxQuant", _maxQuant);
  mi->commit(*this->engine_);
  this->thermalMatCache_[key] = mi;
  return mi;
}

// ===========================================================================
// Shared GPU Meshes & Unit Primitives
// ===========================================================================

void FilamentSceneEngine::DestroySubMeshGpu(SharedSubMeshGpu &_gpu)
{
  if (!this->engine_)
    return;
  if (_gpu.vb) { this->engine_->destroy(_gpu.vb); _gpu.vb = nullptr; }
  if (_gpu.ib) { this->engine_->destroy(_gpu.ib); _gpu.ib = nullptr; }
  if (_gpu.wireVb) { this->engine_->destroy(_gpu.wireVb); _gpu.wireVb = nullptr; }
  if (_gpu.wireIb) { this->engine_->destroy(_gpu.wireIb); _gpu.wireIb = nullptr; }
  _gpu.indexCount = 0u;
  _gpu.wireIndexCount = 0u;
}

uint8_t FilamentSceneEngine::RenderOrderToPriority(
    float _renderOrder, bool _isXray) noexcept
{
  if (_isXray)
    return 7u;
  if (!std::isfinite(_renderOrder) || std::abs(_renderOrder) < 1e-4f)
    return 4u;
  const int p =
      4 + static_cast<int>(std::lround(std::clamp(_renderOrder, -4.0f, 3.0f)));
  return static_cast<uint8_t>(std::clamp(p, 0, 7));
}

bool FilamentSceneEngine::BuildWireBuffersFromBlas(
    const std::vector<std::shared_ptr<const MeshBlas>> &_blasList,
    SharedSubMeshGpu &_outGpu)
{
  if (!this->engine_ || _blasList.empty())
    return false;
  if (_outGpu.wireVb && _outGpu.wireIb && _outGpu.wireIndexCount > 0u)
    return true;

  struct QuantizedPos
  {
    int32_t x = 0;
    int32_t y = 0;
    int32_t z = 0;
    bool operator==(const QuantizedPos &_o) const noexcept
    {
      return x == _o.x && y == _o.y && z == _o.z;
    }
  };
  struct QuantizedPosHash
  {
    size_t operator()(const QuantizedPos &_p) const noexcept
    {
      uint64_t h = static_cast<uint32_t>(_p.x) * 73856093u;
      h ^= static_cast<uint32_t>(_p.y) * 19349663u;
      h ^= static_cast<uint32_t>(_p.z) * 83492791u;
      return static_cast<size_t>(h);
    }
  };

  size_t totalTris = 0u;
  for (const auto &b : _blasList)
  {
    if (b)
      totalTris += b->TriangleCount();
  }
  if (totalTris == 0u)
    return false;

  constexpr size_t kMaxWireEdges = 120000u;
  std::unordered_map<QuantizedPos, uint32_t, QuantizedPosHash> vertMap;
  vertMap.reserve(std::min<size_t>(totalTris * 2u, kMaxWireEdges));
  std::vector<filament::math::float3> verts;
  verts.reserve(std::min<size_t>(totalTris * 2u, kMaxWireEdges));
  std::unordered_set<uint64_t> edgeSet;
  edgeSet.reserve(std::min<size_t>(totalTris * 2u, kMaxWireEdges));
  std::vector<uint32_t> edges;
  edges.reserve(std::min<size_t>(totalTris * 4u, kMaxWireEdges * 2u));

  auto internVert = [&](const BvhVec3 &_v) -> uint32_t {
    const QuantizedPos qp{
        static_cast<int32_t>(std::lround(_v.x * 1e4f)),
        static_cast<int32_t>(std::lround(_v.y * 1e4f)),
        static_cast<int32_t>(std::lround(_v.z * 1e4f))};
    auto [it, inserted] =
        vertMap.emplace(qp, static_cast<uint32_t>(verts.size()));
    if (inserted)
      verts.push_back({_v.x, _v.y, _v.z});
    return it->second;
  };

  auto addEdge = [&](uint32_t _a, uint32_t _b) {
    if (_a == _b || edgeSet.size() >= kMaxWireEdges)
      return;
    const uint32_t lo = std::min(_a, _b);
    const uint32_t hi = std::max(_a, _b);
    const uint64_t k = (static_cast<uint64_t>(lo) << 32) | hi;
    if (edgeSet.insert(k).second)
    {
      edges.push_back(lo);
      edges.push_back(hi);
    }
  };

  for (const auto &b : _blasList)
  {
    if (!b)
      continue;
    for (const auto &tri : b->Triangles())
    {
      if (edgeSet.size() >= kMaxWireEdges)
        break;
      const uint32_t i0 = internVert(tri.v0);
      const uint32_t i1 = internVert(tri.v0 + tri.e1);
      const uint32_t i2 = internVert(tri.v0 + tri.e2);
      addEdge(i0, i1);
      addEdge(i1, i2);
      addEdge(i2, i0);
    }
    if (edgeSet.size() >= kMaxWireEdges)
      break;
  }

  if (verts.empty() || edges.empty())
    return false;

  using namespace filament::math;
  using AT = filament::VertexBuffer::AttributeType;
  using VA = filament::VertexAttribute;
  const uint32_t nv = static_cast<uint32_t>(verts.size());
  const uint32_t ni = static_cast<uint32_t>(edges.size());
  auto *wpos = new float3[nv];
  std::memcpy(wpos, verts.data(), sizeof(float3) * nv);
  auto *wcol = new float4[nv];
  for (uint32_t i = 0u; i < nv; ++i)
    wcol[i] = {1.0f, 1.0f, 1.0f, 1.0f};
  auto *widx = new uint32_t[ni];
  std::memcpy(widx, edges.data(), sizeof(uint32_t) * ni);

  _outGpu.wireVb = filament::VertexBuffer::Builder()
                       .vertexCount(nv)
                       .bufferCount(2)
                       .attribute(VA::POSITION, 0, AT::FLOAT3)
                       .attribute(VA::COLOR, 1, AT::FLOAT4)
                       .build(*this->engine_);
  _outGpu.wireVb->setBufferAt(
      *this->engine_, 0,
      filament::VertexBuffer::BufferDescriptor(
          wpos, sizeof(float3) * nv, &FreeArrayBuffer<float3>));
  _outGpu.wireVb->setBufferAt(
      *this->engine_, 1,
      filament::VertexBuffer::BufferDescriptor(
          wcol, sizeof(float4) * nv, &FreeArrayBuffer<float4>));
  _outGpu.wireIb = filament::IndexBuffer::Builder()
                       .indexCount(ni)
                       .bufferType(filament::IndexBuffer::IndexType::UINT)
                       .build(*this->engine_);
  _outGpu.wireIb->setBuffer(
      *this->engine_,
      filament::IndexBuffer::BufferDescriptor(
          widx, sizeof(uint32_t) * ni, &FreeArrayBuffer<uint32_t>));
  _outGpu.wireIndexCount = ni;
  return true;
}

std::shared_ptr<SharedSubMeshGpu> FilamentSceneEngine::BuildSharedGpuMesh(
    const CpuMeshData &_cpu, bool _buildWire)
{
  if (!this->engine_ || _cpu.positions.empty() || _cpu.indices.empty())
    return nullptr;

  using namespace filament::math;
  const uint32_t nv = static_cast<uint32_t>(_cpu.positions.size());
  const uint32_t ni = static_cast<uint32_t>(_cpu.indices.size());

  auto gpu = std::make_shared<SharedSubMeshGpu>();
  gpu->indexCount = ni;

  auto *pos = new float3[nv];
  for (uint32_t i = 0; i < nv; ++i)
  {
    pos[i] = {_cpu.positions[i].x, _cpu.positions[i].y, _cpu.positions[i].z};
    gpu->localAabb.Expand(_cpu.positions[i]);
  }

  auto *idx = new uint32_t[ni];
  std::memcpy(idx, _cpu.indices.data(), sizeof(uint32_t) * ni);

  auto *uv = new float4[nv];
  const bool hasUv = (_cpu.uvs.size() >= static_cast<size_t>(nv) * 2u);
  for (uint32_t i = 0; i < nv; ++i)
  {
    const float u = hasUv ? _cpu.uvs[i * 2u + 0u] : 0.0f;
    const float v = hasUv ? _cpu.uvs[i * 2u + 1u] : 0.0f;
    uv[i] = {u, v, u, v};
  }

  auto *tangents = new float4[nv];
  {
    filament::geometry::SurfaceOrientation::Builder ob;
    ob.vertexCount(nv);
    std::vector<float3> norms;
    std::vector<float2> uv0;
    if (_cpu.normals.size() == nv)
    {
      norms.resize(nv);
      for (uint32_t i = 0; i < nv; ++i)
        norms[i] = {_cpu.normals[i].x, _cpu.normals[i].y, _cpu.normals[i].z};
      ob.normals(norms.data());
      if (hasUv && ni >= 3u)
      {
        uv0.resize(nv);
        for (uint32_t i = 0; i < nv; ++i)
          uv0[i] = {uv[i].x, uv[i].y};
        ob.uvs(uv0.data());
        ob.positions(pos);
        ob.triangleCount(ni / 3u);
        ob.triangles(reinterpret_cast<const uint3 *>(idx));
      }
    }
    else if (ni >= 3u)
    {
      ob.positions(pos);
      ob.triangleCount(ni / 3u);
      ob.triangles(reinterpret_cast<const uint3 *>(idx));
    }
    else
    {
      norms.assign(nv, float3{0.0f, 0.0f, 1.0f});
      ob.normals(norms.data());
    }
    auto *orient = ob.build();
    std::vector<quatf> quats(nv);
    orient->getQuats(quats.data(), nv);
    delete orient;
    for (uint32_t i = 0; i < nv; ++i)
      tangents[i] = {quats[i].x, quats[i].y, quats[i].z, quats[i].w};
  }

  using AT = filament::VertexBuffer::AttributeType;
  using VA = filament::VertexAttribute;
  gpu->vb = filament::VertexBuffer::Builder()
                .vertexCount(nv)
                .bufferCount(3)
                .attribute(VA::POSITION, 0, AT::FLOAT3)
                .attribute(VA::TANGENTS, 1, AT::FLOAT4)
                .attribute(VA::UV0, 2, AT::FLOAT2, 0, sizeof(float4))
                .attribute(VA::UV1, 2, AT::FLOAT2, sizeof(float2), sizeof(float4))
                .build(*this->engine_);
  gpu->vb->setBufferAt(*this->engine_, 0,
                       filament::VertexBuffer::BufferDescriptor(
                           pos, sizeof(float3) * nv, &FreeArrayBuffer<float3>));
  gpu->vb->setBufferAt(*this->engine_, 1,
                       filament::VertexBuffer::BufferDescriptor(
                           tangents, sizeof(float4) * nv, &FreeArrayBuffer<float4>));
  gpu->vb->setBufferAt(*this->engine_, 2,
                       filament::VertexBuffer::BufferDescriptor(
                           uv, sizeof(float4) * nv, &FreeArrayBuffer<float4>));

  gpu->ib = filament::IndexBuffer::Builder()
                .indexCount(ni)
                .bufferType(filament::IndexBuffer::IndexType::UINT)
                .build(*this->engine_);
  gpu->ib->setBuffer(*this->engine_,
                     filament::IndexBuffer::BufferDescriptor(
                         idx, sizeof(uint32_t) * ni, &FreeArrayBuffer<uint32_t>));

  // Build CPU SAH BLAS directly from the same positions & indices
  gpu->blas = std::make_shared<MeshBlas>();
  gpu->blas->Build(_cpu.positions, _cpu.indices);

  if (_buildWire)
  {
    // Extract unique triangle edges for wireframe display
    std::vector<uint32_t> edges;
    edges.reserve(ni * 2u);
    std::set<uint64_t> seen;
    auto addEdge = [&](uint32_t a, uint32_t b) {
      const uint32_t lo = std::min(a, b);
      const uint32_t hi = std::max(a, b);
      const uint64_t k = (static_cast<uint64_t>(lo) << 32) | hi;
      if (seen.insert(k).second)
      {
        edges.push_back(lo);
        edges.push_back(hi);
      }
    };
    for (uint32_t i = 0; i + 2u < ni; i += 3u)
    {
      addEdge(_cpu.indices[i], _cpu.indices[i + 1]);
      addEdge(_cpu.indices[i + 1], _cpu.indices[i + 2]);
      addEdge(_cpu.indices[i + 2], _cpu.indices[i]);
    }
    if (!edges.empty())
    {
      auto *wpos = new float3[nv];
      auto *wcol = new float4[nv];
      for (uint32_t i = 0; i < nv; ++i)
      {
        wpos[i] = {_cpu.positions[i].x, _cpu.positions[i].y, _cpu.positions[i].z};
        wcol[i] = {1.0f, 1.0f, 1.0f, 1.0f};
      }
      auto *widx = new uint32_t[edges.size()];
      std::memcpy(widx, edges.data(), sizeof(uint32_t) * edges.size());
      gpu->wireIndexCount = static_cast<uint32_t>(edges.size());
      gpu->wireVb = filament::VertexBuffer::Builder()
                        .vertexCount(nv)
                        .bufferCount(2)
                        .attribute(VA::POSITION, 0, AT::FLOAT3)
                        .attribute(VA::COLOR, 1, AT::FLOAT4)
                        .build(*this->engine_);
      gpu->wireVb->setBufferAt(
          *this->engine_, 0,
          filament::VertexBuffer::BufferDescriptor(
              wpos, sizeof(float3) * nv, &FreeArrayBuffer<float3>));
      gpu->wireVb->setBufferAt(
          *this->engine_, 1,
          filament::VertexBuffer::BufferDescriptor(
              wcol, sizeof(float4) * nv, &FreeArrayBuffer<float4>));
      gpu->wireIb = filament::IndexBuffer::Builder()
                        .indexCount(gpu->wireIndexCount)
                        .bufferType(filament::IndexBuffer::IndexType::UINT)
                        .build(*this->engine_);
      gpu->wireIb->setBuffer(
          *this->engine_,
          filament::IndexBuffer::BufferDescriptor(
              widx, sizeof(uint32_t) * gpu->wireIndexCount,
              &FreeArrayBuffer<uint32_t>));
    }
  }

  return gpu;
}

std::shared_ptr<SharedSubMeshGpu> FilamentSceneEngine::GetUnitPrimitive(
    proto::GeometryKind _kind)
{
  const int key = static_cast<int>(_kind);
  if (auto it = this->unitPrimitives_.find(key); it != this->unitPrimitives_.end())
    return it->second;

  CpuMeshData cpu;
  switch (_kind)
  {
    case proto::GeometryKind::Box: cpu = MakeUnitBoxMesh(); break;
    case proto::GeometryKind::Sphere: cpu = MakeUnitSphereMesh(); break;
    case proto::GeometryKind::Cylinder: cpu = MakeUnitCylinderMesh(); break;
    case proto::GeometryKind::Cone: cpu = MakeUnitConeMesh(); break;
    case proto::GeometryKind::Plane: cpu = MakeUnitPlaneMesh(); break;
    default: return nullptr;
  }
  auto gpu = this->BuildSharedGpuMesh(cpu, true);
  if (gpu)
    this->unitPrimitives_[key] = gpu;
  return gpu;
}

// ===========================================================================
// Visual Lifecycle & Geometry Attachment
// ===========================================================================

std::unique_ptr<FilamentVisualHandle> FilamentSceneEngine::CreateVisual()
{
  if (!this->engine_)
    return nullptr;
  auto vis = std::make_unique<FilamentVisualHandle>();
  auto &tm = this->engine_->getTransformManager();
  vis->rootEntity = ::utils::EntityManager::get().create();
  tm.create(vis->rootEntity);
  vis->geomEntity = ::utils::EntityManager::get().create();
  tm.create(vis->geomEntity, tm.getInstance(vis->rootEntity));
  return vis;
}

void FilamentSceneEngine::UpdateXrayChannelCount(int _delta)
{
  const bool wasActive = (this->xrayVisualCount_ > 0);
  this->xrayVisualCount_ = std::max(0, this->xrayVisualCount_ + _delta);
  const bool isActive = (this->xrayVisualCount_ > 0);
  if (wasActive != isActive)
  {
    for (auto *cv : this->viewportViews_)
    {
      if (cv && cv->view)
        cv->view->setChannelDepthClearEnabled(6u, isActive);
    }
  }
}

void FilamentSceneEngine::DestroyVisual(std::unique_ptr<FilamentVisualHandle> &_vis)
{
  if (!_vis || !this->engine_)
  {
    _vis.reset();
    return;
  }

  if (_vis->xrayCounted)
  {
    _vis->xrayCounted = false;
    this->UpdateXrayChannelCount(-1);
  }

  auto &tm = this->engine_->getTransformManager();
  auto &rm = this->engine_->getRenderableManager();

  if (_vis->gltfInstance)
  {
    if (_vis->inScene && this->scene_ && !_vis->renderableEntities.empty())
    {
      this->scene_->removeEntities(
          _vis->renderableEntities.data(), _vis->renderableEntities.size());
    }
    // Pass 1: Restore original gltfio material instances on EVERY primitive
    // before destroying any shared custom override MaterialInstance (Filament
    // panics if a MaterialInstance is destroyed while still bound to a sibling
    // primitive on the same gltfInstance).
    std::vector<filament::MaterialInstance *> overridesToDestroy;
    for (auto &slot : _vis->primSlots)
    {
      if (rm.hasComponent(slot.entity))
      {
        if (slot.originalMat)
        {
          rm.setMaterialInstanceAt(
              rm.getInstance(slot.entity), slot.primitiveIndex, slot.originalMat);
          slot.originalMat->setDepthCulling(true);
          const auto bm = slot.originalMat->getMaterial()->getBlendingMode();
          slot.originalMat->setDepthWrite(
              bm == filament::BlendingMode::OPAQUE ||
              bm == filament::BlendingMode::MASKED);
        }
        else if (slot.overrideMat)
        {
          rm.clearMaterialInstanceAt(
              rm.getInstance(slot.entity), slot.primitiveIndex);
        }
      }
      slot.currentMat = slot.originalMat;
      if (slot.ownsOverrideMat && slot.overrideMat)
      {
        if (std::find(overridesToDestroy.begin(), overridesToDestroy.end(),
                      slot.overrideMat) == overridesToDestroy.end())
        {
          overridesToDestroy.push_back(slot.overrideMat);
        }
      }
      slot.overrideMat = nullptr;
      slot.ownsOverrideMat = false;
    }
    // Pass 2: Safe to destroy owned override MaterialInstances now that all
    // primitives have been rebound.
    for (auto *mi : overridesToDestroy)
      this->engine_->destroy(mi);
    const ::utils::Entity instRoot = _vis->gltfInstance->getRoot();
    if (tm.hasComponent(instRoot))
      tm.setParent(tm.getInstance(instRoot), {});

    if (auto it = this->gltfCache_.find(_vis->gltfCacheKey);
        it != this->gltfCache_.end())
    {
      it->second.freeInstances.push_back(_vis->gltfInstance);
    }
    _vis->gltfInstance = nullptr;
  }
  else
  {
    if (_vis->inScene && this->scene_ && !_vis->renderableEntities.empty())
    {
      this->scene_->removeEntities(
          _vis->renderableEntities.data(), _vis->renderableEntities.size());
    }
    for (const ::utils::Entity e : _vis->renderableEntities)
    {
      if (rm.hasComponent(e))
        rm.destroy(e);
      if (tm.hasComponent(e))
        tm.destroy(e);
      ::utils::EntityManager::get().destroy(e);
    }
    std::vector<filament::MaterialInstance *> toDestroy;
    for (auto &slot : _vis->primSlots)
    {
      if (slot.ownsOriginalMat && slot.originalMat &&
          std::find(toDestroy.begin(), toDestroy.end(), slot.originalMat) ==
              toDestroy.end())
      {
        toDestroy.push_back(slot.originalMat);
      }
      if (slot.ownsOverrideMat && slot.overrideMat &&
          std::find(toDestroy.begin(), toDestroy.end(), slot.overrideMat) ==
              toDestroy.end())
      {
        toDestroy.push_back(slot.overrideMat);
      }
    }
    for (auto *mi : toDestroy)
      this->engine_->destroy(mi);
  }

  if (!_vis->wireEntity.isNull())
  {
    if (_vis->wireInScene && this->scene_)
      this->scene_->remove(_vis->wireEntity);
    _vis->wireInScene = false;
    if (rm.hasComponent(_vis->wireEntity))
      rm.destroy(_vis->wireEntity);
    if (tm.hasComponent(_vis->wireEntity))
      tm.destroy(_vis->wireEntity);
    ::utils::EntityManager::get().destroy(_vis->wireEntity);
    _vis->wireEntity = ::utils::Entity();
  }
  if (_vis->wireMat)
  {
    this->engine_->destroy(_vis->wireMat);
    _vis->wireMat = nullptr;
  }
  if (_vis->ownedWireGpu)
  {
    this->DestroySubMeshGpu(*_vis->ownedWireGpu);
    _vis->ownedWireGpu.reset();
  }

  if (!_vis->geomEntity.isNull())
  {
    if (tm.hasComponent(_vis->geomEntity))
      tm.destroy(_vis->geomEntity);
    ::utils::EntityManager::get().destroy(_vis->geomEntity);
    _vis->geomEntity = ::utils::Entity();
  }
  if (!_vis->rootEntity.isNull())
  {
    if (tm.hasComponent(_vis->rootEntity))
      tm.destroy(_vis->rootEntity);
    ::utils::EntityManager::get().destroy(_vis->rootEntity);
    _vis->rootEntity = ::utils::Entity();
  }

  _vis.reset();
}

void FilamentSceneEngine::AttachPrimitive(
    FilamentVisualHandle &_vis,
    proto::GeometryKind _kind,
    const float _params[4],
    const MaterialParamsCache *_mat)
{
  if (!this->engine_)
    return;

  std::shared_ptr<SharedSubMeshGpu> gpu;
  if (_kind == proto::GeometryKind::Capsule)
  {
    const float r = (_params[0] > 0.0f) ? _params[0] : 0.5f;
    const float l = (_params[1] > 0.0f) ? _params[1] : 1.0f;
    gpu = this->BuildSharedGpuMesh(MakeCapsuleMesh(r, l), true);
  }
  else
  {
    gpu = this->GetUnitPrimitive(_kind);
  }
  if (!gpu)
    return;

  MaterialParamsCache defMat;
  defMat.baseColor[0] = defMat.baseColor[1] = defMat.baseColor[2] = 0.72f;
  defMat.baseColor[3] = 1.0f;
  defMat.roughness = 0.5f;
  defMat.metallic = 0.0f;
  const MaterialParamsCache &useMat = _mat ? *_mat : defMat;
  filament::MaterialInstance *mi = this->CreatePbrMaterialInstance(useMat);
  if (!mi)
    return;

  const ::utils::Entity ent = ::utils::EntityManager::get().create();
  auto &tm = this->engine_->getTransformManager();
  tm.create(ent, tm.getInstance(_vis.geomEntity));

  const uint8_t layer = this->AllocVisualLayer(_vis.visibilityFlags);
  const filament::Box fbox = filament::Box().set(
      {gpu->localAabb.bmin.x, gpu->localAabb.bmin.y, gpu->localAabb.bmin.z},
      {gpu->localAabb.bmax.x, gpu->localAabb.bmax.y, gpu->localAabb.bmax.z});

  const bool guiOnly = IsGuiOnlyVisibilityFlags(_vis.visibilityFlags);
  filament::RenderableManager::Builder(1)
      .boundingBox(fbox)
      .geometry(0, filament::RenderableManager::PrimitiveType::TRIANGLES,
                gpu->vb, gpu->ib, 0, gpu->indexCount)
      .material(0, mi)
      .culling(true)
      .receiveShadows(useMat.receiveShadows)
      .castShadows(!guiOnly && _vis.castShadows && useMat.castShadows)
      .layerMask(0xff, layer)
      .build(*this->engine_, ent);

  _vis.renderableEntities.push_back(ent);
  _vis.primSlots.push_back({ent, 0, mi, nullptr, mi, true, false, useMat, true, -1});
  _vis.subMeshRefs.push_back(gpu);
  _vis.unscaledLocalAabb.Expand(gpu->localAabb);
  if (gpu->blas)
    _vis.blasList.push_back(gpu->blas);

  if (_vis.visible && this->scene_)
  {
    this->scene_->addEntity(ent);
    _vis.inScene = true;
  }
}

void FilamentSceneEngine::AttachInlineMesh(
    FilamentVisualHandle &_vis,
    uint64_t /*_meshId*/,
    const proto::InlineMeshData &_mesh,
    const MaterialParamsCache *_mat)
{
  if (!this->engine_ || _mesh.positions.size() < 9u)
    return;

  CpuMeshData cpu;
  const size_t nv = _mesh.positions.size() / 3u;
  cpu.positions.resize(nv);
  for (size_t i = 0; i < nv; ++i)
  {
    cpu.positions[i] = {_mesh.positions[i * 3 + 0], _mesh.positions[i * 3 + 1],
                        _mesh.positions[i * 3 + 2]};
  }
  if (_mesh.normals.size() >= nv * 3u)
  {
    cpu.normals.resize(nv);
    for (size_t i = 0; i < nv; ++i)
    {
      cpu.normals[i] = {_mesh.normals[i * 3 + 0], _mesh.normals[i * 3 + 1],
                        _mesh.normals[i * 3 + 2]};
    }
  }
  if (_mesh.uvs.size() >= nv * 2u)
    cpu.uvs = _mesh.uvs;
  if (!_mesh.indices.empty())
  {
    cpu.indices = _mesh.indices;
  }
  else
  {
    cpu.indices.resize(nv);
    for (size_t i = 0; i < nv; ++i)
      cpu.indices[i] = static_cast<uint32_t>(i);
  }

  auto gpu = this->BuildSharedGpuMesh(cpu, false);
  if (!gpu)
    return;

  MaterialParamsCache defMat;
  const MaterialParamsCache &useMat = _mat ? *_mat : defMat;
  filament::MaterialInstance *mi = this->CreatePbrMaterialInstance(useMat);
  if (!mi)
    return;

  const ::utils::Entity ent = ::utils::EntityManager::get().create();
  auto &tm = this->engine_->getTransformManager();
  tm.create(ent, tm.getInstance(_vis.geomEntity));

  const uint8_t layer = this->AllocVisualLayer(_vis.visibilityFlags);
  const filament::Box fbox = filament::Box().set(
      {gpu->localAabb.bmin.x, gpu->localAabb.bmin.y, gpu->localAabb.bmin.z},
      {gpu->localAabb.bmax.x, gpu->localAabb.bmax.y, gpu->localAabb.bmax.z});

  const bool guiOnly = IsGuiOnlyVisibilityFlags(_vis.visibilityFlags);
  filament::RenderableManager::Builder(1)
      .boundingBox(fbox)
      .geometry(0, filament::RenderableManager::PrimitiveType::TRIANGLES,
                gpu->vb, gpu->ib, 0, gpu->indexCount)
      .material(0, mi)
      .culling(true)
      .receiveShadows(useMat.receiveShadows)
      .castShadows(!guiOnly && _vis.castShadows && useMat.castShadows)
      .layerMask(0xff, layer)
      .build(*this->engine_, ent);

  _vis.renderableEntities.push_back(ent);
  _vis.primSlots.push_back({ent, 0, mi, nullptr, mi, true, false, useMat, true, -1});
  _vis.subMeshRefs.push_back(gpu);
  _vis.unscaledLocalAabb.Expand(gpu->localAabb);
  if (gpu->blas)
    _vis.blasList.push_back(gpu->blas);

  if (_vis.visible && this->scene_)
  {
    this->scene_->addEntity(ent);
    _vis.inScene = true;
  }
}

bool FilamentSceneEngine::AttachGltfFromBytes(
    FilamentVisualHandle &_vis,
    const std::string &_cacheKey,
    const uint8_t *_bytes,
    size_t _len,
    const std::unordered_map<std::string, std::vector<uint8_t>> &_externalFiles,
    const std::string &_gltfDir,
    const MaterialParamsCache *_matOverride)
{
  if (!this->engine_ || _cacheKey.empty())
    return false;

  this->InitGltfLoader();
  if (!this->gltfAssetLoader_)
    return false;

  auto it = this->gltfCache_.find(_cacheKey);
  filament::gltfio::FilamentInstance *inst = nullptr;

  if (it == this->gltfCache_.end())
  {
    if (!_bytes || _len == 0)
      return false;

    filament::gltfio::FilamentInstance *firstInst = nullptr;
    filament::gltfio::FilamentAsset *asset =
        this->gltfAssetLoader_->createInstancedAsset(
            _bytes, static_cast<uint32_t>(_len), &firstInst, 1);
    if (!asset || !firstInst || asset->getRenderableEntityCount() == 0u)
    {
      if (asset)
        this->gltfAssetLoader_->destroyAsset(asset);
      return false;
    }

    const size_t uriCount = asset->getResourceUriCount();
    const char *const *uris = asset->getResourceUris();
    const fs::path baseDir = _gltfDir.empty() ? fs::path{} : fs::path(_gltfDir);
    std::unordered_map<std::string, std::vector<uint8_t>> loadedExt;
    bool addedExternal = false;
    bool extOk = true;
    for (size_t i = 0; i < uriCount; ++i)
    {
      const char *uri = uris[i];
      if (!uri || uri[0] == '\0' || std::strncmp(uri, "data:", 5) == 0)
        continue;
      const std::string decoded = DecodeUriPercent(uri);
      std::vector<uint8_t> extBytes;
      auto extIt = _externalFiles.find(uri);
      if (extIt == _externalFiles.end())
        extIt = _externalFiles.find(decoded);
      if (extIt != _externalFiles.end() && !extIt->second.empty())
      {
        extBytes = extIt->second;
      }
      else if (!_gltfDir.empty())
      {
        extBytes = ReadWholeFile((baseDir / decoded).string());
      }
      if (extBytes.empty())
      {
        extOk = false;
        break;
      }
      void *copy = std::malloc(extBytes.size());
      if (!copy)
      {
        extOk = false;
        break;
      }
      std::memcpy(copy, extBytes.data(), extBytes.size());
      this->gltfResourceLoader_->addResourceData(
          uri, filament::gltfio::ResourceLoader::BufferDescriptor(
                   copy, extBytes.size(), &FreeMallocBuffer));
      loadedExt.emplace(uri, std::move(extBytes));
      addedExternal = true;
    }

    bool loadedOk = false;
    std::vector<GltfMatTexHashes> matTexHashes;
    std::vector<filament::Texture *> matBaseColorTex;
    std::vector<filament::Texture *> matMrTex;
    std::vector<filament::Texture *> matNormalTex;
    if (extOk)
    {
      this->gltfCapturedSrgbTex_.clear();
      this->gltfCapturedLinearTex_.clear();
      CollectGltfNormalOnlyBlobKeys(
          _bytes, _len, loadedExt, this->gltfNormalBlobKeys_,
          &matTexHashes);
      filament::gltfio::ResourceConfiguration rcfg{};
      rcfg.engine = this->engine_;
#if defined(__clang__) || defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
      rcfg.gltfPath = _gltfDir.empty() ? nullptr : _cacheKey.c_str();
#if defined(__clang__) || defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
      rcfg.normalizeSkinningWeights = true;
      this->gltfResourceLoader_->setConfiguration(rcfg);
#ifdef __EMSCRIPTEN__
      // On single-threaded Emscripten builds (!UTILS_HAS_THREADING), Filament's
      // StbProvider decodes only ONE texture per updateQueue() call and
      // ResourceLoader requires the async API so all textures finish decoding.
      // Flush + execute after each texture upload so stbi_image_free() frees
      // each decoded RGBA buffer before the next one is allocated (preventing
      // >1 GB heap spikes on 70+ texture GLBs like simple_warehouse.glb).
      loadedOk = this->gltfResourceLoader_->asyncBeginLoad(asset);
      if (loadedOk)
      {
        for (int iter = 0;
             iter < 4096 &&
             this->gltfResourceLoader_->asyncGetLoadProgress() < 1.0f;
             ++iter)
        {
          this->gltfResourceLoader_->asyncUpdateLoad();
          this->engine_->flush();
          this->engine_->execute();
        }
        // Final drain pass so the last decoded texture is popped and bound.
        this->gltfResourceLoader_->asyncUpdateLoad();
        this->engine_->flush();
        this->engine_->execute();
      }
#else
      loadedOk = this->gltfResourceLoader_->loadResources(asset);
#endif
      this->gltfNormalBlobKeys_.clear();
      if (loadedOk && !matTexHashes.empty())
      {
        const size_t nM = matTexHashes.size();
        matBaseColorTex.resize(nM, nullptr);
        matMrTex.resize(nM, nullptr);
        matNormalTex.resize(nM, nullptr);
        for (size_t i = 0; i < nM; ++i)
        {
          if (matTexHashes[i].baseColor != 0u)
          {
            if (auto tit = this->gltfCapturedSrgbTex_.find(matTexHashes[i].baseColor);
                tit != this->gltfCapturedSrgbTex_.end())
            {
              matBaseColorTex[i] = tit->second;
            }
          }
          if (matTexHashes[i].metallicRoughness != 0u)
          {
            if (auto tit = this->gltfCapturedLinearTex_.find(matTexHashes[i].metallicRoughness);
                tit != this->gltfCapturedLinearTex_.end())
            {
              matMrTex[i] = tit->second;
            }
          }
          if (matTexHashes[i].normal != 0u)
          {
            if (auto tit = this->gltfCapturedLinearTex_.find(matTexHashes[i].normal);
                tit != this->gltfCapturedLinearTex_.end())
            {
              matNormalTex[i] = tit->second;
            }
          }
        }
      }
      this->gltfCapturedSrgbTex_.clear();
      this->gltfCapturedLinearTex_.clear();
    }
    if (addedExternal)
    {
      this->FlushAndWait();
      this->gltfResourceLoader_->evictResourceData();
    }
    if (!loadedOk)
    {
      this->gltfAssetLoader_->destroyAsset(asset);
      return false;
    }

    CachedGltfAsset entry;
    entry.asset = asset;
    entry.matBaseColorTex = std::move(matBaseColorTex);
    entry.matMrTex = std::move(matMrTex);
    entry.matNormalTex = std::move(matNormalTex);
    const filament::Aabb ab = asset->getBoundingBox();
    if (!ab.isEmpty())
    {
      entry.localAabb.bmin = {ab.min.x, ab.min.y, ab.min.z};
      entry.localAabb.bmax = {ab.max.x, ab.max.y, ab.max.z};
    }
#ifdef __EMSCRIPTEN__
    // Extract CPU BVH triangles directly from in-memory glTF bytes so RayPick
    // and 3D Lidar hit exact glTF triangles immediately in Wasm.
    entry.blasAttempted = true;
    std::vector<BvhVec3> pos;
    std::vector<uint32_t> idx;
    if (ExtractGltfTrianglesFromMemory(
            _bytes, _len, loadedExt.empty() ? nullptr : &loadedExt, _gltfDir,
            pos, idx) &&
        !idx.empty())
    {
      auto blas = std::make_shared<MeshBlas>();
      blas->Build(pos, idx);
      if (!blas->Empty())
        entry.blas = std::move(blas);
    }
#endif
    it = this->gltfCache_.emplace(_cacheKey, std::move(entry)).first;
    inst = firstInst;
  }
  else
  {
    if (!it->second.freeInstances.empty())
    {
      inst = it->second.freeInstances.back();
      it->second.freeInstances.pop_back();
    }
    else if (it->second.asset)
    {
      inst = this->gltfAssetLoader_->createInstance(it->second.asset);
    }
  }

  if (!inst || it == this->gltfCache_.end())
    return false;

  // Fix Filament upstream gltfio bug: emissiveStrength gets squared when
  // KHR_materials_emissive_strength is present, and build mat->index map
  // so texture-preserving transparency overrides can bind each material's
  // captured baseColorMap texture directly.
  std::unordered_map<filament::MaterialInstance *, int> matPtrToIdx;
  {
    filament::MaterialInstance *const *mats = inst->getMaterialInstances();
    const size_t mc = inst->getMaterialInstanceCount();
    for (size_t i = 0; i < mc; ++i)
    {
      if (mats[i])
      {
        matPtrToIdx.emplace(mats[i], static_cast<int>(i));
        if (mats[i]->getMaterial()->hasParameter("emissiveStrength"))
          mats[i]->setParameter("emissiveStrength", 1.0f);
      }
    }
  }

  auto &tm = this->engine_->getTransformManager();
  auto &rm = this->engine_->getRenderableManager();

  const ::utils::Entity instRoot = inst->getRoot();
  if (tm.hasComponent(instRoot) && tm.hasComponent(_vis.geomEntity))
    tm.setParent(tm.getInstance(instRoot), tm.getInstance(_vis.geomEntity));

  const uint8_t layer = this->AllocVisualLayer(_vis.visibilityFlags);
  const bool guiOnly = IsGuiOnlyVisibilityFlags(_vis.visibilityFlags);
  const ::utils::Entity *ents = inst->getEntities();
  const size_t ecount = inst->getEntityCount();

  filament::MaterialInstance *customOverride = nullptr;
  if (_matOverride)
    customOverride = this->CreatePbrMaterialInstance(*_matOverride);

  for (size_t i = 0; i < ecount; ++i)
  {
    const ::utils::Entity e = ents[i];
    if (!rm.hasComponent(e))
      continue;
    const auto ri = rm.getInstance(e);
    rm.setCastShadows(ri, !guiOnly && _vis.castShadows);
    rm.setReceiveShadows(ri, true);
    rm.setLayerMask(ri, 0xff, layer);
    _vis.renderableEntities.push_back(e);

    const size_t pcount = rm.getPrimitiveCount(ri);
    for (size_t p = 0; p < pcount; ++p)
    {
      filament::MaterialInstance *orig = rm.getMaterialInstanceAt(ri, p);
      filament::MaterialInstance *bound = orig;
      if (customOverride)
      {
        rm.setMaterialInstanceAt(ri, p, customOverride);
        bound = customOverride;
      }
      int gltfMatIdx = -1;
      if (auto mit = matPtrToIdx.find(orig); mit != matPtrToIdx.end())
        gltfMatIdx = mit->second;
      VisualPrimitiveSlot slot;
      slot.entity = e;
      slot.primitiveIndex = p;
      slot.originalMat = orig;
      slot.overrideMat = customOverride;
      slot.currentMat = bound;
      slot.ownsOriginalMat = false;
      slot.ownsOverrideMat = (customOverride && _vis.primSlots.empty());
      if (_matOverride)
      {
        slot.baseParams = *_matOverride;
        slot.hasBaseParams = true;
      }
      slot.gltfMatIndex = gltfMatIdx;
      _vis.primSlots.push_back(std::move(slot));
    }
  }
  if (customOverride && _vis.primSlots.empty())
    this->engine_->destroy(customOverride);

  _vis.gltfCacheKey = _cacheKey;
  _vis.gltfInstance = inst;
  _vis.unscaledLocalAabb = it->second.localAabb;
  _vis.gltfResolvedPath = _cacheKey;
  if (it->second.blas)
  {
    _vis.blasList.push_back(it->second.blas);
    _vis.gltfBlasPending = false;
  }
  else
  {
    _vis.gltfBlasPending = !it->second.blasAttempted;
  }

  if (_vis.visible && this->scene_ && !_vis.renderableEntities.empty())
  {
    this->scene_->addEntities(
        _vis.renderableEntities.data(), _vis.renderableEntities.size());
    _vis.inScene = true;
  }
  return true;
}

bool FilamentSceneEngine::AttachMeshFromMemory(
    FilamentVisualHandle &_vis,
    const std::string &_cacheKey,
    const uint8_t *_bytes,
    size_t _len,
    const std::unordered_map<std::string, std::vector<uint8_t>> &_externalFiles,
    const MaterialParamsCache *_matOverride)
{
  return this->AttachGltfFromBytes(
      _vis, _cacheKey, _bytes, _len, _externalFiles, {}, _matOverride);
}

bool FilamentSceneEngine::AttachStlFromMemory(
    FilamentVisualHandle &_vis,
    const std::string &_cacheKey,
    const uint8_t *_bytes,
    size_t _len,
    const MaterialParamsCache *_matOverride)
{
  if (!this->engine_ || _cacheKey.empty())
    return false;

  std::shared_ptr<SharedSubMeshGpu> gpu;
  if (auto it = this->assimpMeshCache_.find(_cacheKey);
      it != this->assimpMeshCache_.end() && !it->second.empty())
  {
    gpu = it->second.front();
  }
  else
  {
    if (!_bytes || _len < 16u)
      return false;

    CpuMeshData cpu;
    bool isBinary = false;
    if (_len >= 84u)
    {
      uint32_t triCount = 0u;
      std::memcpy(&triCount, _bytes + 80u, 4u);
      const uint64_t expectedLen = 84ull + static_cast<uint64_t>(triCount) * 50ull;
      if (triCount > 0u && triCount <= 5000000u && expectedLen == _len)
      {
        isBinary = true;
        cpu.positions.reserve(static_cast<size_t>(triCount) * 3u);
        cpu.normals.reserve(static_cast<size_t>(triCount) * 3u);
        cpu.uvs.reserve(static_cast<size_t>(triCount) * 6u);
        cpu.indices.reserve(static_cast<size_t>(triCount) * 3u);

        for (uint32_t t = 0u; t < triCount; ++t)
        {
          const uint8_t *rec = _bytes + 84u + static_cast<size_t>(t) * 50u;
          float nf[3], v0[3], v1[3], v2[3];
          std::memcpy(nf, rec + 0u, 12u);
          std::memcpy(v0, rec + 12u, 12u);
          std::memcpy(v1, rec + 24u, 12u);
          std::memcpy(v2, rec + 36u, 12u);

          BvhVec3 p0{v0[0], v0[1], v0[2]};
          BvhVec3 p1{v1[0], v1[1], v1[2]};
          BvhVec3 p2{v2[0], v2[1], v2[2]};
          BvhVec3 fn{nf[0], nf[1], nf[2]};
          const float fnLen2 = fn.x * fn.x + fn.y * fn.y + fn.z * fn.z;
          if (!std::isfinite(fnLen2) || fnLen2 < 1e-8f)
          {
            fn = Cross(p1 - p0, p2 - p0);
          }
          const float fl = std::sqrt(fn.x * fn.x + fn.y * fn.y + fn.z * fn.z);
          fn = (fl > 1e-8f) ? BvhVec3{fn.x / fl, fn.y / fl, fn.z / fl}
                            : BvhVec3{0.0f, 0.0f, 1.0f};

          const uint32_t base = static_cast<uint32_t>(cpu.positions.size());
          cpu.positions.push_back(p0);
          cpu.positions.push_back(p1);
          cpu.positions.push_back(p2);
          cpu.normals.push_back(fn);
          cpu.normals.push_back(fn);
          cpu.normals.push_back(fn);
          cpu.uvs.push_back(p0.x); cpu.uvs.push_back(p0.y);
          cpu.uvs.push_back(p1.x); cpu.uvs.push_back(p1.y);
          cpu.uvs.push_back(p2.x); cpu.uvs.push_back(p2.y);
          cpu.indices.push_back(base + 0u);
          cpu.indices.push_back(base + 1u);
          cpu.indices.push_back(base + 2u);
        }
      }
    }

    if (!isBinary)
    {
      // ASCII STL fallback
      const char *p = reinterpret_cast<const char *>(_bytes);
      const char *end = p + _len;
      std::vector<BvhVec3> verts;
      BvhVec3 curN{0.0f, 0.0f, 1.0f};
      while (p < end)
      {
        while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n'))
          ++p;
        const char *lineEnd = p;
        while (lineEnd < end && *lineEnd != '\n' && *lineEnd != '\r')
          ++lineEnd;
        const size_t lineLen = static_cast<size_t>(lineEnd - p);
        if (lineLen >= 12u && std::strncmp(p, "facet normal", 12u) == 0)
        {
          float nx = 0.0f, ny = 0.0f, nz = 1.0f;
          if (std::sscanf(p + 12u, "%f %f %f", &nx, &ny, &nz) == 3)
            curN = {nx, ny, nz};
        }
        else if (lineLen >= 6u && std::strncmp(p, "vertex", 6u) == 0)
        {
          float x = 0.0f, y = 0.0f, z = 0.0f;
          if (std::sscanf(p + 6u, "%f %f %f", &x, &y, &z) == 3)
          {
            verts.push_back({x, y, z});
            if (verts.size() == 3u)
            {
              BvhVec3 fn = curN;
              float fl = std::sqrt(fn.x * fn.x + fn.y * fn.y + fn.z * fn.z);
              if (fl < 1e-8f)
              {
                fn = Cross(verts[1] - verts[0], verts[2] - verts[0]);
                fl = std::sqrt(fn.x * fn.x + fn.y * fn.y + fn.z * fn.z);
              }
              fn = (fl > 1e-8f) ? BvhVec3{fn.x / fl, fn.y / fl, fn.z / fl}
                                : BvhVec3{0.0f, 0.0f, 1.0f};
              const uint32_t base = static_cast<uint32_t>(cpu.positions.size());
              for (int k = 0; k < 3; ++k)
              {
                cpu.positions.push_back(verts[k]);
                cpu.normals.push_back(fn);
                cpu.uvs.push_back(verts[k].x);
                cpu.uvs.push_back(verts[k].y);
                cpu.indices.push_back(base + static_cast<uint32_t>(k));
              }
              verts.clear();
            }
          }
        }
        p = lineEnd;
      }
    }

    if (cpu.positions.empty() || cpu.indices.empty())
      return false;

    gpu = this->BuildSharedGpuMesh(cpu, false);
    if (!gpu)
      return false;
    this->assimpMeshCache_[_cacheKey] = {gpu};
  }

  MaterialParamsCache defMat;
  const MaterialParamsCache &useMat = _matOverride ? *_matOverride : defMat;
  filament::MaterialInstance *mi = this->CreatePbrMaterialInstance(useMat);
  if (!mi)
    return false;

  const ::utils::Entity ent = ::utils::EntityManager::get().create();
  auto &tm = this->engine_->getTransformManager();
  tm.create(ent, tm.getInstance(_vis.geomEntity));

  const uint8_t layer = this->AllocVisualLayer(_vis.visibilityFlags);
  const filament::Box fbox = filament::Box().set(
      {gpu->localAabb.bmin.x, gpu->localAabb.bmin.y, gpu->localAabb.bmin.z},
      {gpu->localAabb.bmax.x, gpu->localAabb.bmax.y, gpu->localAabb.bmax.z});

  const bool guiOnly = IsGuiOnlyVisibilityFlags(_vis.visibilityFlags);
  filament::RenderableManager::Builder(1)
      .boundingBox(fbox)
      .geometry(0, filament::RenderableManager::PrimitiveType::TRIANGLES,
                gpu->vb, gpu->ib, 0, gpu->indexCount)
      .material(0, mi)
      .culling(true)
      .receiveShadows(useMat.receiveShadows)
      .castShadows(!guiOnly && _vis.castShadows && useMat.castShadows)
      .layerMask(0xff, layer)
      .build(*this->engine_, ent);

  _vis.renderableEntities.push_back(ent);
  _vis.primSlots.push_back({ent, 0, mi, nullptr, mi, true, false, useMat, true, -1});
  _vis.subMeshRefs.push_back(gpu);
  _vis.unscaledLocalAabb.Expand(gpu->localAabb);
  if (gpu->blas)
    _vis.blasList.push_back(gpu->blas);

  if (_vis.visible && this->scene_)
  {
    this->scene_->addEntity(ent);
    _vis.inScene = true;
  }
  return true;
}

bool FilamentSceneEngine::AttachMeshFromFile(
    FilamentVisualHandle &_vis,
    const std::string &_resolvedPath,
    const std::string &_submeshName,
    bool _centerSubmesh,
    const MaterialParamsCache *_matOverride)
{
  if (!this->engine_ || _resolvedPath.empty())
    return false;

  // Fast path: Native glTF 2.0 via gltfio (instanced across shared URIs!)
  if (IsGltfFile(_resolvedPath) && _submeshName.empty() && !_centerSubmesh)
  {
    std::vector<uint8_t> bytes;
    if (this->gltfCache_.find(_resolvedPath) == this->gltfCache_.end())
      bytes = ReadWholeFile(_resolvedPath);
    const std::unordered_map<std::string, std::vector<uint8_t>> noExt;
    if (this->AttachGltfFromBytes(
            _vis, _resolvedPath, bytes.data(), bytes.size(), noExt,
            fs::path(_resolvedPath).parent_path().string(), _matOverride))
    {
      return true;
    }
    if (this->opts_.verbose)
    {
      std::cerr << "[gz_remote_filament_server] gltfio loadResources failed for '"
                << _resolvedPath << "'; falling back to Assimp" << std::endl;
    }
  }

#ifdef __EMSCRIPTEN__
  return false;
#else
  // Fallback path: Assimp / gz::common::MeshManager (.dae, .obj, .stl, submeshes)
  // Guard MeshManager singleton loads across concurrent embedded workers.
  std::unique_lock<std::mutex> meshMgrLock(gMeshManagerMtx);
  const gz::common::Mesh *cmesh =
      gz::common::MeshManager::Instance()->Load(_resolvedPath);
  if (!cmesh)
    return false;

  const std::string cacheKey =
      _resolvedPath + "|" + _submeshName + "|" + (_centerSubmesh ? "1" : "0");
  auto cit = this->assimpMeshCache_.find(cacheKey);
  std::vector<std::shared_ptr<SharedSubMeshGpu>> subGpus;
  std::vector<MaterialParamsCache> subMats;
  const fs::path meshDir = fs::path(_resolvedPath).parent_path();

  auto extractSubMat = [&](const gz::common::SubMesh &_sub) -> MaterialParamsCache {
    MaterialParamsCache mp;
    const auto matIdx = _sub.GetMaterialIndex();
    if (matIdx.has_value())
    {
      if (const auto gm = cmesh->MaterialByIndex(matIdx.value()))
      {
        const auto diff = gm->Diffuse();
        const auto em = gm->Emissive();
        mp.baseColor[0] = diff.R();
        mp.baseColor[1] = diff.G();
        mp.baseColor[2] = diff.B();
        mp.baseColor[3] = diff.A();
        mp.emissive[0] = em.R();
        mp.emissive[1] = em.G();
        mp.emissive[2] = em.B();
        mp.transparency = static_cast<float>(gm->Transparency());
        mp.lightingEnabled = gm->Lighting();

        auto resolveTex = [&](const std::string &_t) -> std::string {
          if (_t.empty())
            return {};
          if (fs::exists(_t))
            return _t;
          const fs::path cand = meshDir / _t;
          if (fs::exists(cand))
            return cand.string();
          return {};
        };

        if (const auto *pbr = gm->PbrMaterial())
        {
          mp.roughness = static_cast<float>(pbr->Roughness());
          mp.metallic = static_cast<float>(pbr->Metalness());
          mp.albedoPath = resolveTex(pbr->AlbedoMap());
          mp.normalPath = resolveTex(pbr->NormalMap());
          mp.roughnessPath = resolveTex(pbr->RoughnessMap());
          mp.metalnessPath = resolveTex(pbr->MetalnessMap());
          mp.emissivePath = resolveTex(pbr->EmissiveMap());
          mp.lightMapPath = resolveTex(pbr->LightMap());
        }
        if (mp.albedoPath.empty() && !gm->TextureImage().empty())
          mp.albedoPath = resolveTex(gm->TextureImage());
      }
    }
    return mp;
  };

  for (unsigned int i = 0; i < cmesh->SubMeshCount(); ++i)
  {
    auto sub = cmesh->SubMeshByIndex(i).lock();
    if (!sub)
      continue;
    if (!_submeshName.empty() && sub->Name() != _submeshName)
      continue;
    if (sub->SubMeshPrimitiveType() != gz::common::SubMesh::TRIANGLES)
      continue;
    subMats.push_back(_matOverride ? *_matOverride : extractSubMat(*sub));
  }

  if (cit != this->assimpMeshCache_.end())
  {
    subGpus = cit->second;
  }
  else
  {
    for (unsigned int i = 0; i < cmesh->SubMeshCount(); ++i)
    {
      auto sub = cmesh->SubMeshByIndex(i).lock();
      if (!sub)
        continue;
      if (!_submeshName.empty() && sub->Name() != _submeshName)
        continue;
      if (sub->SubMeshPrimitiveType() != gz::common::SubMesh::TRIANGLES)
        continue;
      const unsigned int nv = sub->VertexCount();
      const unsigned int ni = sub->IndexCount();
      if (nv == 0 || ni == 0)
        continue;

      gz::math::Vector3d center(0, 0, 0);
      if (_centerSubmesh)
        center = (sub->Min() + sub->Max()) * 0.5;

      CpuMeshData cpu;
      cpu.positions.resize(nv);
      for (unsigned int j = 0; j < nv; ++j)
      {
        const auto v = sub->Vertex(j) - center;
        cpu.positions[j] = {static_cast<float>(v.X()), static_cast<float>(v.Y()),
                            static_cast<float>(v.Z())};
      }
      if (sub->NormalCount() == nv)
      {
        cpu.normals.resize(nv);
        for (unsigned int j = 0; j < nv; ++j)
        {
          const auto n = sub->Normal(j);
          cpu.normals[j] = {static_cast<float>(n.X()), static_cast<float>(n.Y()),
                            static_cast<float>(n.Z())};
        }
      }
      if (sub->TexCoordCountBySet(0u) == nv)
      {
        cpu.uvs.resize(nv * 2u);
        for (unsigned int j = 0; j < nv; ++j)
        {
          const auto uv = sub->TexCoordBySet(j, 0u);
          cpu.uvs[j * 2u + 0u] = static_cast<float>(uv.X());
          cpu.uvs[j * 2u + 1u] = static_cast<float>(uv.Y());
        }
      }
      cpu.indices.resize(ni);
      for (unsigned int j = 0; j < ni; ++j)
        cpu.indices[j] = static_cast<uint32_t>(sub->Index(j));

      if (auto gpu = this->BuildSharedGpuMesh(cpu, false))
        subGpus.push_back(std::move(gpu));
    }
    this->assimpMeshCache_[cacheKey] = subGpus;
  }
  meshMgrLock.unlock();

  if (subGpus.empty())
    return false;

  auto &tm = this->engine_->getTransformManager();
  const uint8_t layer = this->AllocVisualLayer(_vis.visibilityFlags);
  const bool guiOnly = IsGuiOnlyVisibilityFlags(_vis.visibilityFlags);

  for (size_t i = 0; i < subGpus.size(); ++i)
  {
    const auto &gpu = subGpus[i];
    const MaterialParamsCache &mp =
        (i < subMats.size()) ? subMats[i] : MaterialParamsCache{};
    filament::MaterialInstance *mi = this->CreatePbrMaterialInstance(mp);
    if (!mi)
      continue;

    const ::utils::Entity ent = ::utils::EntityManager::get().create();
    tm.create(ent, tm.getInstance(_vis.geomEntity));

    const filament::Box fbox = filament::Box().set(
        {gpu->localAabb.bmin.x, gpu->localAabb.bmin.y, gpu->localAabb.bmin.z},
        {gpu->localAabb.bmax.x, gpu->localAabb.bmax.y, gpu->localAabb.bmax.z});

    filament::RenderableManager::Builder(1)
        .boundingBox(fbox)
        .geometry(0, filament::RenderableManager::PrimitiveType::TRIANGLES,
                  gpu->vb, gpu->ib, 0, gpu->indexCount)
        .material(0, mi)
        .culling(true)
        .receiveShadows(mp.receiveShadows)
        .castShadows(!guiOnly && _vis.castShadows && mp.castShadows)
        .layerMask(0xff, layer)
        .build(*this->engine_, ent);

    _vis.renderableEntities.push_back(ent);
    _vis.primSlots.push_back({ent, 0, mi, nullptr, mi, true, false, mp, true, -1});
    _vis.subMeshRefs.push_back(gpu);
    _vis.unscaledLocalAabb.Expand(gpu->localAabb);
    if (gpu->blas)
      _vis.blasList.push_back(gpu->blas);
  }

  if (_vis.visible && this->scene_ && !_vis.renderableEntities.empty())
  {
    this->scene_->addEntities(
        _vis.renderableEntities.data(), _vis.renderableEntities.size());
    _vis.inScene = true;
  }
  return !_vis.renderableEntities.empty();
#endif
}

void FilamentSceneEngine::SetVisualTransform(
    FilamentVisualHandle &_vis,
    ::utils::Entity _parentEntity,
    const gz::math::Pose3d &_localPose,
    const gz::math::Vector3d &_localScale)
{
  if (!this->engine_ || _vis.rootEntity.isNull())
    return;
  auto &tm = this->engine_->getTransformManager();
  const auto inst = tm.getInstance(_vis.rootEntity);
  if (!_parentEntity.isNull() && tm.hasComponent(_parentEntity))
    tm.setParent(inst, tm.getInstance(_parentEntity));
  else
    tm.setParent(inst, {});
  tm.setTransform(inst, ToFilamentMat4(_localPose, _localScale));
}

void FilamentSceneEngine::SetVisualGeomScale(
    FilamentVisualHandle &_vis,
    const gz::math::Vector3d &_geomScale)
{
  _vis.geomScale = _geomScale;
  if (!this->engine_ || _vis.geomEntity.isNull())
    return;
  auto &tm = this->engine_->getTransformManager();
  if (tm.hasComponent(_vis.geomEntity))
  {
    tm.setTransform(tm.getInstance(_vis.geomEntity),
                    ToFilamentMat4(gz::math::Pose3d::Zero, _geomScale));
  }
}

void FilamentSceneEngine::SetVisualMaterialOverride(
    FilamentVisualHandle &_vis, const MaterialParamsCache &_mat)
{
  this->SetVisualTransparencyAndDepth(
      _vis, _vis.transparency, _vis.depthCheckEnabled, &_mat);
}

void FilamentSceneEngine::SetVisualTransparencyAndDepth(
    FilamentVisualHandle &_vis,
    float _transparency,
    bool _depthCheck,
    const MaterialParamsCache *_explicitMat)
{
  if (!this->engine_ || _vis.primSlots.empty())
    return;

  const float transp = std::clamp(_transparency, 0.0f, 1.0f);
  auto &rm = this->engine_->getRenderableManager();

  std::vector<filament::MaterialInstance *> oldToDestroy;
  auto queueDestroy = [&](filament::MaterialInstance *_mi) {
    if (_mi && std::find(oldToDestroy.begin(), oldToDestroy.end(), _mi) ==
                   oldToDestroy.end())
    {
      oldToDestroy.push_back(_mi);
    }
  };

  // Branch 1: Explicit SDF/user material override bound on visual
  if (_explicitMat != nullptr)
  {
    MaterialParamsCache eff = *_explicitMat;
    const float effTransp =
        std::max(std::clamp(eff.transparency, 0.0f, 1.0f), transp);
    const bool wantTransp =
        (effTransp > 0.001f) || (eff.baseColor[3] < 0.995f) ||
        (eff.alphaMode == proto::AlphaMode::Blend && eff.baseColor[3] < 0.999f);
    eff.transparency = effTransp;
    eff.depthCheckEnabled = eff.depthCheckEnabled && _depthCheck;
    eff.depthWriteEnabled =
        eff.depthCheckEnabled && eff.depthWriteEnabled && !wantTransp;

    filament::MaterialInstance *mi = this->CreatePbrMaterialInstance(
        eff, wantTransp, wantTransp ? effTransp : -1.0f);
    if (!mi)
      return;

    // Pass 1: Bind new material on all slots before destroying old overrides
    for (size_t i = 0; i < _vis.primSlots.size(); ++i)
    {
      auto &slot = _vis.primSlots[i];
      if (slot.ownsOverrideMat && slot.overrideMat)
        queueDestroy(slot.overrideMat);
      slot.overrideMat = mi;
      slot.ownsOverrideMat = (i == 0);
      slot.currentMat = mi;
      slot.baseParams = *_explicitMat;
      slot.hasBaseParams = true;
      if (rm.hasComponent(slot.entity))
        rm.setMaterialInstanceAt(rm.getInstance(slot.entity), slot.primitiveIndex, mi);
    }
    // Pass 2: Destroy old overrides safely
    for (auto *oldMi : oldToDestroy)
      this->engine_->destroy(oldMi);
    return;
  }

  // Branch 2: Native glTF visual without custom SDF material override
  if (_vis.gltfInstance != nullptr)
  {
    if (transp <= 0.001f)
    {
      // Restore original gltfio materials (keeping all textures/normal/PBR)
      for (auto &slot : _vis.primSlots)
      {
        if (slot.ownsOverrideMat && slot.overrideMat)
          queueDestroy(slot.overrideMat);
        slot.overrideMat = nullptr;
        slot.ownsOverrideMat = false;
        slot.currentMat = slot.originalMat;
        if (slot.originalMat)
        {
          slot.originalMat->setDepthCulling(_depthCheck);
          const auto bm = slot.originalMat->getMaterial()->getBlendingMode();
          slot.originalMat->setDepthWrite(
              _depthCheck && (bm == filament::BlendingMode::OPAQUE ||
                              bm == filament::BlendingMode::MASKED));
          if (rm.hasComponent(slot.entity))
          {
            rm.setMaterialInstanceAt(
                rm.getInstance(slot.entity), slot.primitiveIndex, slot.originalMat);
          }
        }
      }
      for (auto *oldMi : oldToDestroy)
        this->engine_->destroy(oldMi);
      return;
    }

    // Transparent glTF override via native gltfio lit_fade/unlit_fade ubershader
    // (flipUV=false matches gltfio textures 1:1 and fades both diffuse & specular!)
    const CachedGltfAsset *cached = nullptr;
    if (auto cit = this->gltfCache_.find(_vis.gltfCacheKey);
        cit != this->gltfCache_.end())
    {
      cached = &cit->second;
    }

    std::unordered_map<filament::MaterialInstance *, filament::MaterialInstance *>
        origToBlend;
    std::unordered_set<filament::MaterialInstance *> ownershipClaimed;

    for (auto &slot : _vis.primSlots)
    {
      filament::MaterialInstance *blendMi = nullptr;
      if (auto oit = origToBlend.find(slot.originalMat); oit != origToBlend.end())
      {
        blendMi = oit->second;
      }
      else
      {
        const filament::Material *origMat =
            slot.originalMat ? slot.originalMat->getMaterial() : nullptr;
        const bool isUnlit =
            origMat && (origMat->getShading() == filament::Shading::UNLIT);
        const bool isDoubleSided =
            slot.originalMat ? slot.originalMat->isDoubleSided() : false;

        int32_t bcIdx = -1;
        if (origMat && origMat->hasParameter("baseColorIndex"))
          bcIdx = slot.originalMat->getParameter<int32_t>("baseColorIndex");
        int32_t mrIdx = -1;
        if (origMat && origMat->hasParameter("metallicRoughnessIndex"))
          mrIdx = slot.originalMat->getParameter<int32_t>("metallicRoughnessIndex");
        int32_t normIdx = -1;
        if (origMat && origMat->hasParameter("normalIndex"))
          normIdx = slot.originalMat->getParameter<int32_t>("normalIndex");

        filament::Texture *bcTex = nullptr;
        filament::Texture *mrTex = nullptr;
        filament::Texture *normTex = nullptr;
        if (cached && slot.gltfMatIndex >= 0)
        {
          const size_t miIdx = static_cast<size_t>(slot.gltfMatIndex);
          if (miIdx < cached->matBaseColorTex.size())
            bcTex = cached->matBaseColorTex[miIdx];
          if (miIdx < cached->matMrTex.size())
            mrTex = cached->matMrTex[miIdx];
          if (miIdx < cached->matNormalTex.size())
            normTex = cached->matNormalTex[miIdx];
        }

        if (this->gltfMaterials_)
        {
          filament::gltfio::MaterialKey bk{};
          bk.doubleSided = isDoubleSided;
          bk.unlit = isUnlit;
          bk.alphaMode = filament::gltfio::AlphaMode::BLEND;
          bk.hasBaseColorTexture = (bcTex != nullptr && bcIdx >= 0);
          bk.baseColorUV =
              (bcIdx >= 0) ? static_cast<uint8_t>(std::min<int32_t>(bcIdx, 7)) : 0u;
          bk.hasMetallicRoughnessTexture = (!isUnlit && mrTex != nullptr && mrIdx >= 0);
          bk.metallicRoughnessUV =
              (mrIdx >= 0) ? static_cast<uint8_t>(std::min<int32_t>(mrIdx, 7)) : 0u;
          bk.hasNormalTexture = (!isUnlit && normTex != nullptr && normIdx >= 0);
          bk.normalUV =
              (normIdx >= 0) ? static_cast<uint8_t>(std::min<int32_t>(normIdx, 7)) : 0u;
          bk.hasTextureTransforms =
              (origMat && origMat->hasParameter("baseColorUvMatrix"));

          filament::gltfio::UvMap uvmap{};
          blendMi = this->gltfMaterials_->createMaterialInstance(
              &bk, &uvmap, "rf_gltf_blend");
          if (blendMi)
          {
            const filament::Material *bm = blendMi->getMaterial();
            filament::math::float4 bc{1.0f, 1.0f, 1.0f, 1.0f};
            if (origMat && origMat->hasParameter("baseColorFactor"))
              bc = slot.originalMat->getParameter<filament::math::float4>("baseColorFactor");
            bc.w = std::clamp(bc.w * (1.0f - transp), 0.0f, 1.0f);
            if (bm->hasParameter("baseColorFactor"))
              blendMi->setParameter("baseColorFactor", bc);

            if (!isUnlit)
            {
              // If the original material used a metallicRoughnessMap we could not
              // capture (e.g. KTX2), avoid copying the glTF default metallicFactor=1.0
              // which would turn painted dielectrics into dark chrome.
              const bool hadUnboundMr = (mrIdx >= 0 && mrTex == nullptr);
              if (bm->hasParameter("roughnessFactor"))
              {
                float rf = 0.55f;
                if (!hadUnboundMr && origMat && origMat->hasParameter("roughnessFactor"))
                  rf = slot.originalMat->getParameter<float>("roughnessFactor");
                blendMi->setParameter("roughnessFactor", rf);
              }
              if (bm->hasParameter("metallicFactor"))
              {
                float mf = 0.0f;
                if (!hadUnboundMr && origMat && origMat->hasParameter("metallicFactor"))
                  mf = slot.originalMat->getParameter<float>("metallicFactor");
                blendMi->setParameter("metallicFactor", mf);
              }
              if (mrTex != nullptr && mrIdx >= 0 &&
                  bm->hasParameter("metallicRoughnessMap") &&
                  bm->isSampler("metallicRoughnessMap"))
              {
                blendMi->setParameter(
                    "metallicRoughnessMap", mrTex, DefaultColorSampler(true));
                if (bm->hasParameter("metallicRoughnessIndex"))
                  blendMi->setParameter("metallicRoughnessIndex", mrIdx);
              }
              else if (bm->hasParameter("metallicRoughnessIndex"))
              {
                blendMi->setParameter("metallicRoughnessIndex", -1);
              }
              if (normTex != nullptr && normIdx >= 0 &&
                  bm->hasParameter("normalMap") && bm->isSampler("normalMap"))
              {
                blendMi->setParameter("normalMap", normTex, DefaultColorSampler(true));
                if (bm->hasParameter("normalIndex"))
                  blendMi->setParameter("normalIndex", normIdx);
                if (origMat && origMat->hasParameter("normalScale") &&
                    bm->hasParameter("normalScale"))
                {
                  blendMi->setParameter(
                      "normalScale", slot.originalMat->getParameter<float>("normalScale"));
                }
              }
              else if (bm->hasParameter("normalIndex"))
              {
                blendMi->setParameter("normalIndex", -1);
              }
              if (origMat && origMat->hasParameter("emissiveFactor") &&
                  bm->hasParameter("emissiveFactor"))
              {
                blendMi->setParameter(
                    "emissiveFactor",
                    slot.originalMat->getParameter<filament::math::float3>(
                        "emissiveFactor"));
              }
              if (bm->hasParameter("emissiveStrength"))
                blendMi->setParameter("emissiveStrength", 1.0f);
            }

            if (bcTex != nullptr && bcIdx >= 0 &&
                bm->hasParameter("baseColorMap") && bm->isSampler("baseColorMap"))
            {
              blendMi->setParameter("baseColorMap", bcTex, DefaultColorSampler(true));
              if (bm->hasParameter("baseColorIndex"))
                blendMi->setParameter("baseColorIndex", bcIdx);
            }
            else if (bm->hasParameter("baseColorIndex"))
            {
              blendMi->setParameter("baseColorIndex", -1);
            }

            if (origMat && origMat->hasParameter("baseColorUvMatrix") &&
                bm->hasParameter("baseColorUvMatrix"))
            {
              blendMi->setParameter(
                  "baseColorUvMatrix",
                  slot.originalMat->getParameter<filament::math::mat3f>(
                      "baseColorUvMatrix"));
            }

            blendMi->setDoubleSided(isDoubleSided);
            blendMi->setCullingMode(
                isDoubleSided ? filament::MaterialInstance::CullingMode::NONE
                              : filament::MaterialInstance::CullingMode::BACK);
            blendMi->setTransparencyMode(
                filament::MaterialInstance::TransparencyMode::DEFAULT);
            blendMi->setDepthCulling(_depthCheck);
            blendMi->setDepthWrite(false);
          }
        }

        if (!blendMi)
        {
          MaterialParamsCache fallback;
          if (origMat && origMat->hasParameter("baseColorFactor"))
          {
            const auto bc =
                slot.originalMat->getParameter<filament::math::float4>("baseColorFactor");
            fallback.baseColor[0] = bc.x;
            fallback.baseColor[1] = bc.y;
            fallback.baseColor[2] = bc.z;
            fallback.baseColor[3] = std::clamp(bc.w * (1.0f - transp), 0.0f, 1.0f);
          }
          fallback.lightingEnabled = !isUnlit;
          fallback.doubleSided = isDoubleSided;
          fallback.transparency = transp;
          fallback.depthCheckEnabled = _depthCheck;
          fallback.depthWriteEnabled = false;
          blendMi = this->CreatePbrMaterialInstance(fallback, true, transp);
        }

        origToBlend.emplace(slot.originalMat, blendMi);
      }

      if (!blendMi)
        continue;
      if (slot.ownsOverrideMat && slot.overrideMat)
        queueDestroy(slot.overrideMat);
      slot.overrideMat = blendMi;
      slot.ownsOverrideMat = ownershipClaimed.insert(blendMi).second;
      slot.currentMat = blendMi;
      if (rm.hasComponent(slot.entity))
        rm.setMaterialInstanceAt(rm.getInstance(slot.entity), slot.primitiveIndex, blendMi);
    }

    for (auto *oldMi : oldToDestroy)
      this->engine_->destroy(oldMi);
    return;
  }

  // Branch 3: Non-glTF visual without explicit material override (primitives,
  // inline meshes, STL, multi-submesh OBJ/DAE — preserve per-submesh materials!)
  if (transp <= 0.001f && _depthCheck)
  {
    for (auto &slot : _vis.primSlots)
    {
      if (slot.ownsOverrideMat && slot.overrideMat)
        queueDestroy(slot.overrideMat);
      slot.overrideMat = nullptr;
      slot.ownsOverrideMat = false;
      slot.currentMat = slot.originalMat;
      if (slot.originalMat && rm.hasComponent(slot.entity))
      {
        rm.setMaterialInstanceAt(
            rm.getInstance(slot.entity), slot.primitiveIndex, slot.originalMat);
      }
    }
    for (auto *oldMi : oldToDestroy)
      this->engine_->destroy(oldMi);
    return;
  }

  for (auto &slot : _vis.primSlots)
  {
    MaterialParamsCache eff =
        slot.hasBaseParams ? slot.baseParams : MaterialParamsCache{};
    const float effTransp =
        std::max(std::clamp(eff.transparency, 0.0f, 1.0f), transp);
    const bool wantTransp =
        (effTransp > 0.001f) || (eff.baseColor[3] < 0.995f) ||
        (eff.alphaMode == proto::AlphaMode::Blend && eff.baseColor[3] < 0.999f);
    eff.transparency = effTransp;
    eff.depthCheckEnabled = eff.depthCheckEnabled && _depthCheck;
    eff.depthWriteEnabled =
        eff.depthCheckEnabled && eff.depthWriteEnabled && !wantTransp;

    filament::MaterialInstance *mi = this->CreatePbrMaterialInstance(
        eff, wantTransp, wantTransp ? effTransp : -1.0f);
    if (!mi)
      continue;
    if (slot.ownsOverrideMat && slot.overrideMat)
      queueDestroy(slot.overrideMat);
    slot.overrideMat = mi;
    slot.ownsOverrideMat = true;
    slot.currentMat = mi;
    if (rm.hasComponent(slot.entity))
      rm.setMaterialInstanceAt(rm.getInstance(slot.entity), slot.primitiveIndex, mi);
  }
  for (auto *oldMi : oldToDestroy)
    this->engine_->destroy(oldMi);
}

void FilamentSceneEngine::EnsureVisualWireframe(FilamentVisualHandle &_vis)
{
  if (!this->engine_)
    return;

  const bool wantXray = !_vis.depthCheckEnabled;
  const char *matName = wantXray ? "rf_overlay_xray" : "rf_overlay";

  if (!_vis.wireEntity.isNull())
  {
    if (_vis.wireIsXray != wantXray)
    {
      if (auto *overlayMat = this->GetMaterial(matName))
      {
        filament::MaterialInstance *newMat = overlayMat->createInstance();
        newMat->setParameter(
            "tint", filament::math::float4{0.88f, 0.94f, 1.0f, 0.96f});
        auto &rm = this->engine_->getRenderableManager();
        if (rm.hasComponent(_vis.wireEntity))
          rm.setMaterialInstanceAt(rm.getInstance(_vis.wireEntity), 0, newMat);
        if (_vis.wireMat)
          this->engine_->destroy(_vis.wireMat);
        _vis.wireMat = newMat;
        _vis.wireIsXray = wantXray;
      }
    }
    return;
  }

  auto *overlayMat = this->GetMaterial(matName);
  if (!overlayMat)
    return;
  _vis.wireMat = overlayMat->createInstance();
  _vis.wireMat->setParameter(
      "tint", filament::math::float4{0.88f, 0.94f, 1.0f, 0.96f});
  _vis.wireIsXray = wantXray;

  // Prefer true triangle-edge wireframe buffers (unit primitives, cached glTF,
  // cached STL/OBJ/DAE submeshes, or inline meshes); only fall back to a
  // 12-edge AABB box when no CPU triangle geometry exists.
  filament::VertexBuffer *vb = nullptr;
  filament::IndexBuffer *ib = nullptr;
  uint32_t idxCount = 0;

  if (_vis.subMeshRefs.size() == 1u && _vis.subMeshRefs[0] &&
      _vis.subMeshRefs[0]->wireVb && _vis.subMeshRefs[0]->wireIb &&
      _vis.subMeshRefs[0]->wireIndexCount > 0u)
  {
    vb = _vis.subMeshRefs[0]->wireVb;
    ib = _vis.subMeshRefs[0]->wireIb;
    idxCount = _vis.subMeshRefs[0]->wireIndexCount;
  }
  else if (_vis.gltfInstance != nullptr)
  {
    auto cit = this->gltfCache_.find(_vis.gltfCacheKey);
    if (cit != this->gltfCache_.end())
    {
      if (!cit->second.wireGpu)
      {
        if (_vis.gltfBlasPending)
          this->EnsureVisualBlas(_vis);
        if (!_vis.blasList.empty())
        {
          auto wireGpu = std::make_shared<SharedSubMeshGpu>();
          if (this->BuildWireBuffersFromBlas(_vis.blasList, *wireGpu))
            cit->second.wireGpu = std::move(wireGpu);
        }
      }
      if (cit->second.wireGpu && cit->second.wireGpu->wireVb &&
          cit->second.wireGpu->wireIb && cit->second.wireGpu->wireIndexCount > 0u)
      {
        vb = cit->second.wireGpu->wireVb;
        ib = cit->second.wireGpu->wireIb;
        idxCount = cit->second.wireGpu->wireIndexCount;
      }
    }
  }
  else if (_vis.subMeshRefs.size() == 1u && _vis.subMeshRefs[0] &&
           _vis.subMeshRefs[0]->blas)
  {
    std::vector<std::shared_ptr<const MeshBlas>> single{_vis.subMeshRefs[0]->blas};
    if (this->BuildWireBuffersFromBlas(single, *_vis.subMeshRefs[0]))
    {
      vb = _vis.subMeshRefs[0]->wireVb;
      ib = _vis.subMeshRefs[0]->wireIb;
      idxCount = _vis.subMeshRefs[0]->wireIndexCount;
    }
  }
  else if (!_vis.blasList.empty())
  {
    auto wireGpu = std::make_shared<SharedSubMeshGpu>();
    if (this->BuildWireBuffersFromBlas(_vis.blasList, *wireGpu))
    {
      vb = wireGpu->wireVb;
      ib = wireGpu->wireIb;
      idxCount = wireGpu->wireIndexCount;
      _vis.ownedWireGpu = std::move(wireGpu);
    }
  }

  if (!vb || !ib || idxCount == 0u)
  {
    BvhAabb b = _vis.unscaledLocalAabb;
    if (!b.Valid())
    {
      b.bmin = {-0.5f, -0.5f, -0.5f};
      b.bmax = {0.5f, 0.5f, 0.5f};
    }
    using namespace filament::math;
    auto *p = new float3[8]{
        {b.bmin.x, b.bmin.y, b.bmin.z}, {b.bmax.x, b.bmin.y, b.bmin.z},
        {b.bmax.x, b.bmax.y, b.bmin.z}, {b.bmin.x, b.bmax.y, b.bmin.z},
        {b.bmin.x, b.bmin.y, b.bmax.z}, {b.bmax.x, b.bmin.y, b.bmax.z},
        {b.bmax.x, b.bmax.y, b.bmax.z}, {b.bmin.x, b.bmax.y, b.bmax.z}};
    auto *c = new float4[8];
    for (int i = 0; i < 8; ++i)
      c[i] = {1.0f, 1.0f, 1.0f, 1.0f};
    auto *idx = new uint32_t[24]{
        0, 1, 1, 2, 2, 3, 3, 0,
        4, 5, 5, 6, 6, 7, 7, 4,
        0, 4, 1, 5, 2, 6, 3, 7};
    auto wireGpu = std::make_shared<SharedSubMeshGpu>();
    wireGpu->wireVb = filament::VertexBuffer::Builder()
                          .vertexCount(8)
                          .bufferCount(2)
                          .attribute(filament::VertexAttribute::POSITION, 0,
                                     filament::VertexBuffer::AttributeType::FLOAT3)
                          .attribute(filament::VertexAttribute::COLOR, 1,
                                     filament::VertexBuffer::AttributeType::FLOAT4)
                          .build(*this->engine_);
    wireGpu->wireVb->setBufferAt(
        *this->engine_, 0,
        filament::VertexBuffer::BufferDescriptor(
            p, sizeof(float3) * 8, &FreeArrayBuffer<float3>));
    wireGpu->wireVb->setBufferAt(
        *this->engine_, 1,
        filament::VertexBuffer::BufferDescriptor(
            c, sizeof(float4) * 8, &FreeArrayBuffer<float4>));
    wireGpu->wireIb = filament::IndexBuffer::Builder()
                          .indexCount(24)
                          .bufferType(filament::IndexBuffer::IndexType::UINT)
                          .build(*this->engine_);
    wireGpu->wireIb->setBuffer(
        *this->engine_,
        filament::IndexBuffer::BufferDescriptor(
            idx, sizeof(uint32_t) * 24, &FreeArrayBuffer<uint32_t>));
    wireGpu->wireIndexCount = 24;
    vb = wireGpu->wireVb;
    ib = wireGpu->wireIb;
    idxCount = 24;
    _vis.ownedWireGpu = std::move(wireGpu);
  }

  _vis.wireEntity = ::utils::EntityManager::get().create();
  auto &tm = this->engine_->getTransformManager();
  tm.create(_vis.wireEntity, tm.getInstance(_vis.geomEntity));
  BvhAabb fb = _vis.unscaledLocalAabb;
  if (!fb.Valid())
  {
    fb.bmin = {-0.5f, -0.5f, -0.5f};
    fb.bmax = {0.5f, 0.5f, 0.5f};
  }
  const filament::Box fbox = filament::Box().set(
      {fb.bmin.x, fb.bmin.y, fb.bmin.z},
      {fb.bmax.x, fb.bmax.y, fb.bmax.z});
  filament::RenderableManager::Builder(1)
      .boundingBox(fbox)
      .geometry(0, filament::RenderableManager::PrimitiveType::LINES,
                vb, ib, 0, idxCount)
      .material(0, _vis.wireMat)
      .culling(false)
      .castShadows(false)
      .receiveShadows(false)
      .layerMask(0xff, this->AllocVisualLayer(_vis.visibilityFlags))
      .channel(wantXray ? 6u : 2u)
      .priority(RenderOrderToPriority(_vis.renderOrder, wantXray))
      .build(*this->engine_, _vis.wireEntity);
}

void FilamentSceneEngine::ApplyVisualVisualState(
    FilamentVisualHandle &_vis,
    bool _visible,
    uint32_t _visFlags,
    bool _wireframe,
    bool _castShadows,
    bool _depthCheck,
    float _transparency,
    float _renderOrder)
{
  if (!this->engine_ || !this->scene_)
    return;

  _vis.visible = _visible;
  _vis.visibilityFlags = _visFlags;
  _vis.wireframe = _wireframe;
  _vis.castShadows = _castShadows;
  _vis.depthCheckEnabled = _depthCheck;
  _vis.transparency = std::clamp(_transparency, 0.0f, 1.0f);
  _vis.renderOrder = _renderOrder;

  auto &rm = this->engine_->getRenderableManager();
  const uint8_t layer = this->AllocVisualLayer(_visFlags);
  const bool isXray = !_depthCheck;
  const uint8_t channel = isXray ? 6u : 2u;
  const uint8_t priority = RenderOrderToPriority(_renderOrder, isXray);
  const bool guiOnly = IsGuiOnlyVisibilityFlags(_visFlags);
  const bool globalShadows =
      (this->quality_.enabledFeatures & proto::kFeatureShadows) != 0u;

  for (const ::utils::Entity e : _vis.renderableEntities)
  {
    if (!rm.hasComponent(e))
      continue;
    const auto ri = rm.getInstance(e);
    rm.setLayerMask(ri, 0xff, layer);
    rm.setCastShadows(
        ri, !guiOnly && globalShadows && _castShadows && _vis.transparency < 0.5f);
    rm.setChannel(ri, channel);
    rm.setPriority(ri, priority);
  }

  // Handle wireframe vs solid visibility in scene
  if (_wireframe && _visible && !_vis.renderableEntities.empty())
  {
    this->EnsureVisualWireframe(_vis);
    if (_vis.inScene)
    {
      this->scene_->removeEntities(
          _vis.renderableEntities.data(), _vis.renderableEntities.size());
      _vis.inScene = false;
    }
    if (!_vis.wireEntity.isNull())
    {
      if (rm.hasComponent(_vis.wireEntity))
      {
        const auto wi = rm.getInstance(_vis.wireEntity);
        rm.setLayerMask(wi, 0xff, layer);
        rm.setChannel(wi, channel);
        rm.setPriority(wi, priority);
      }
      if (!_vis.wireInScene)
      {
        this->scene_->addEntity(_vis.wireEntity);
        _vis.wireInScene = true;
      }
    }
  }
  else
  {
    if (_vis.wireInScene && !_vis.wireEntity.isNull())
    {
      this->scene_->remove(_vis.wireEntity);
      _vis.wireInScene = false;
    }
    if (_visible && !_vis.inScene && !_vis.renderableEntities.empty())
    {
      this->scene_->addEntities(
          _vis.renderableEntities.data(), _vis.renderableEntities.size());
      _vis.inScene = true;
    }
    else if (!_visible && _vis.inScene && !_vis.renderableEntities.empty())
    {
      this->scene_->removeEntities(
          _vis.renderableEntities.data(), _vis.renderableEntities.size());
      _vis.inScene = false;
    }
  }

  const bool hasActiveDraw = _vis.inScene || _vis.wireInScene;
  const bool wantXray = (isXray && _vis.visible && hasActiveDraw);
  if (wantXray != _vis.xrayCounted)
  {
    _vis.xrayCounted = wantXray;
    this->UpdateXrayChannelCount(wantXray ? +1 : -1);
  }
}

void FilamentSceneEngine::EnsureVisualBlas(FilamentVisualHandle &_vis)
{
  if (!_vis.gltfBlasPending || _vis.gltfResolvedPath.empty())
    return;
  _vis.gltfBlasPending = false;

  auto it = this->gltfCache_.find(_vis.gltfResolvedPath);
  if (it == this->gltfCache_.end())
    return;

  if (!it->second.blasAttempted)
  {
    it->second.blasAttempted = true;
    std::vector<BvhVec3> pos;
    std::vector<uint32_t> idx;
    if (ExtractGltfTriangles(_vis.gltfResolvedPath, pos, idx) && !idx.empty())
    {
      auto blas = std::make_shared<MeshBlas>();
      blas->Build(pos, idx);
      if (!blas->Empty())
        it->second.blas = std::move(blas);
    }
    else
    {
#ifndef __EMSCRIPTEN__
      // Draco or complex glTF fallback: load via gz::common::MeshManager
      std::lock_guard<std::mutex> meshMgrLock(gMeshManagerMtx);
      if (const gz::common::Mesh *cm =
              gz::common::MeshManager::Instance()->Load(_vis.gltfResolvedPath))
      {
        for (unsigned int s = 0; s < cm->SubMeshCount(); ++s)
        {
          auto sub = cm->SubMeshByIndex(s).lock();
          if (!sub || sub->SubMeshPrimitiveType() != gz::common::SubMesh::TRIANGLES)
            continue;
          const uint32_t base = static_cast<uint32_t>(pos.size());
          for (unsigned int v = 0; v < sub->VertexCount(); ++v)
          {
            const auto p = sub->Vertex(v);
            pos.push_back({static_cast<float>(p.X()), static_cast<float>(p.Y()),
                           static_cast<float>(p.Z())});
          }
          for (unsigned int ii = 0; ii < sub->IndexCount(); ++ii)
            idx.push_back(base + static_cast<uint32_t>(sub->Index(ii)));
        }
        if (!idx.empty())
        {
          auto blas = std::make_shared<MeshBlas>();
          blas->Build(pos, idx);
          if (!blas->Empty())
            it->second.blas = std::move(blas);
        }
      }
#endif
    }
  }

  if (it->second.blas)
  {
    _vis.blasList.clear();
    _vis.blasList.push_back(it->second.blas);
  }
}

// ===========================================================================
// Dynamic Overlay Geometry
// ===========================================================================

void FilamentSceneEngine::SetDynamicGeomParent(
    FilamentDynamicGeomHandle &_dg,
    ::utils::Entity _parentEntity)
{
  if (!this->engine_ || _dg.entity.isNull())
    return;
  auto &tm = this->engine_->getTransformManager();
  if (!tm.hasComponent(_dg.entity))
    return;
  const auto inst = tm.getInstance(_dg.entity);
  if (!_parentEntity.isNull() && tm.hasComponent(_parentEntity))
    tm.setParent(inst, tm.getInstance(_parentEntity));
  else
    tm.setParent(inst, {});
}

void FilamentSceneEngine::DestroyDynamicGeom(
    std::unique_ptr<FilamentDynamicGeomHandle> &_dg)
{
  if (!_dg || !this->engine_)
  {
    _dg.reset();
    return;
  }
  this->activeDynGeoms_.erase(
      std::remove(this->activeDynGeoms_.begin(), this->activeDynGeoms_.end(),
                  _dg.get()),
      this->activeDynGeoms_.end());
  if (_dg->isXray && _dg->inScene)
    this->UpdateXrayChannelCount(-1);
  if (_dg->inScene && this->scene_ && !_dg->entity.isNull())
    this->scene_->remove(_dg->entity);
  if (!_dg->entity.isNull())
  {
    this->engine_->getRenderableManager().destroy(_dg->entity);
    this->engine_->getTransformManager().destroy(_dg->entity);
    ::utils::EntityManager::get().destroy(_dg->entity);
  }
  if (_dg->mat) this->engine_->destroy(_dg->mat);
  if (_dg->vb) this->engine_->destroy(_dg->vb);
  if (_dg->ib) this->engine_->destroy(_dg->ib);
  _dg.reset();
}

std::unique_ptr<FilamentDynamicGeomHandle>
FilamentSceneEngine::CreateOrUpdateDynamicGeom(
    std::unique_ptr<FilamentDynamicGeomHandle> _existing,
    ::utils::Entity _parentEntity,
    const proto::DynamicGeometryUpsert &_g,
    const MaterialParamsCache *_mat,
    bool _depthCheckEnabled,
    bool _visible,
    uint32_t _visFlags)
{
  if (_existing)
    this->DestroyDynamicGeom(_existing);
  if (!this->engine_ || _g.positions.size() < 3u)
    return nullptr;

  using namespace filament::math;
  const size_t vcount = _g.positions.size() / 3u;
  const bool hasColors = (_g.colors.size() >= vcount * 4u);
  const bool isXray = !_depthCheckEnabled || (_mat && !_mat->depthCheckEnabled);
  const float renderOrder = _mat ? _mat->renderOrder : 0.0f;
  const uint8_t priority =
      (isXray || std::abs(renderOrder) < 1e-4f)
          ? 7u
          : RenderOrderToPriority(renderOrder, false);

  float tint[4] = {1.0f, 1.0f, 1.0f, 1.0f};
  if (_mat)
  {
    tint[0] = _mat->baseColor[0];
    tint[1] = _mat->baseColor[1];
    tint[2] = _mat->baseColor[2];
    tint[3] = std::min(_mat->baseColor[3], 1.0f - _mat->transparency);
  }

  auto dg = std::make_unique<FilamentDynamicGeomHandle>();
  dg->isXray = isXray;
  dg->visible = _visible;
  dg->renderOrder = renderOrder;
  dg->visibilityFlags = _visFlags;

  std::vector<uint32_t> rawIdx;
  if (!_g.indices.empty())
  {
    rawIdx = _g.indices;
  }
  else
  {
    rawIdx.resize(vcount);
    for (size_t i = 0; i < vcount; ++i)
      rawIdx[i] = static_cast<uint32_t>(i);
  }

  BvhAabb bounds;
  for (size_t i = 0; i < vcount; ++i)
  {
    bounds.Expand({_g.positions[i * 3 + 0], _g.positions[i * 3 + 1],
                   _g.positions[i * 3 + 2]});
  }
  if (!bounds.Valid())
    return nullptr;

  auto &tm = this->engine_->getTransformManager();
  dg->entity = ::utils::EntityManager::get().create();
  if (!_parentEntity.isNull() && tm.hasComponent(_parentEntity))
    tm.create(dg->entity, tm.getInstance(_parentEntity));
  else
    tm.create(dg->entity);

  const uint8_t layer = this->AllocVisualLayer(_visFlags);
  const filament::Box fbox = filament::Box().set(
      {bounds.bmin.x - 0.1f, bounds.bmin.y - 0.1f, bounds.bmin.z - 0.1f},
      {bounds.bmax.x + 0.1f, bounds.bmax.y + 0.1f, bounds.bmax.z + 0.1f});

  if (_g.prim_type == proto::DynamicPrimType::Points)
  {
    // Expand each point into a camera-facing quad (4 verts, 6 indices)
    dg->isPoints = true;
    auto *mat = this->GetMaterial("rf_overlay_points");
    if (!mat)
      return nullptr;
    dg->mat = mat->createInstance();
    dg->mat->setParameter("pointSize", std::max(2.0f, _g.line_width * 2.0f));
    dg->mat->setParameter("tint", float4{tint[0], tint[1], tint[2], tint[3]});
    if (isXray)
    {
      dg->mat->setDepthCulling(false);
      dg->mat->setDepthWrite(false);
    }

    const size_t np = rawIdx.size();
    const uint32_t qv = static_cast<uint32_t>(np * 4u);
    const uint32_t qi = static_cast<uint32_t>(np * 6u);
    auto *pos = new float3[qv];
    auto *col = new float4[qv];
    auto *corners = new float2[qv];
    auto *idx = new uint32_t[qi];
    const float2 ctab[4] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
    for (size_t i = 0; i < np; ++i)
    {
      const uint32_t vi = std::min<uint32_t>(rawIdx[i], static_cast<uint32_t>(vcount - 1));
      const float3 p{_g.positions[vi * 3], _g.positions[vi * 3 + 1],
                     _g.positions[vi * 3 + 2]};
      const float4 c = hasColors
                           ? float4{_g.colors[vi * 4], _g.colors[vi * 4 + 1],
                                    _g.colors[vi * 4 + 2], _g.colors[vi * 4 + 3]}
                           : float4{1, 1, 1, 1};
      const uint32_t b = static_cast<uint32_t>(i * 4u);
      for (int k = 0; k < 4; ++k)
      {
        pos[b + k] = p;
        col[b + k] = c;
        corners[b + k] = ctab[k];
      }
      idx[i * 6 + 0] = b + 0;
      idx[i * 6 + 1] = b + 1;
      idx[i * 6 + 2] = b + 2;
      idx[i * 6 + 3] = b + 0;
      idx[i * 6 + 4] = b + 2;
      idx[i * 6 + 5] = b + 3;
    }
    using AT = filament::VertexBuffer::AttributeType;
    using VA = filament::VertexAttribute;
    dg->vb = filament::VertexBuffer::Builder()
                 .vertexCount(qv)
                 .bufferCount(3)
                 .attribute(VA::POSITION, 0, AT::FLOAT3)
                 .attribute(VA::COLOR, 1, AT::FLOAT4)
                 .attribute(VA::CUSTOM0, 2, AT::FLOAT2)
                 .build(*this->engine_);
    dg->vb->setBufferAt(*this->engine_, 0,
                        filament::VertexBuffer::BufferDescriptor(
                            pos, sizeof(float3) * qv, &FreeArrayBuffer<float3>));
    dg->vb->setBufferAt(*this->engine_, 1,
                        filament::VertexBuffer::BufferDescriptor(
                            col, sizeof(float4) * qv, &FreeArrayBuffer<float4>));
    dg->vb->setBufferAt(*this->engine_, 2,
                        filament::VertexBuffer::BufferDescriptor(
                            corners, sizeof(float2) * qv, &FreeArrayBuffer<float2>));
    dg->ib = filament::IndexBuffer::Builder()
                 .indexCount(qi)
                 .bufferType(filament::IndexBuffer::IndexType::UINT)
                 .build(*this->engine_);
    dg->ib->setBuffer(*this->engine_,
                      filament::IndexBuffer::BufferDescriptor(
                          idx, sizeof(uint32_t) * qi, &FreeArrayBuffer<uint32_t>));

    filament::RenderableManager::Builder(1)
        .boundingBox(fbox)
        .geometry(0, filament::RenderableManager::PrimitiveType::TRIANGLES,
                  dg->vb, dg->ib, 0, qi)
        .material(0, dg->mat)
        .culling(false)
        .castShadows(false)
        .receiveShadows(false)
        .layerMask(0xff, layer)
        .channel(isXray ? 6u : 2u)
        .priority(priority)
        .build(*this->engine_, dg->entity);
  }
  else
  {
    // Convert LineStrip / TriangleStrip / TriangleFan into explicit LINES or TRIANGLES
    filament::RenderableManager::PrimitiveType fpt =
        filament::RenderableManager::PrimitiveType::LINES;
    std::vector<uint32_t> expanded;

    if (_g.prim_type == proto::DynamicPrimType::Lines)
    {
      fpt = filament::RenderableManager::PrimitiveType::LINES;
      const size_t pairs = rawIdx.size() / 2u;
      expanded.assign(rawIdx.begin(), rawIdx.begin() + pairs * 2u);
    }
    else if (_g.prim_type == proto::DynamicPrimType::LineStrip)
    {
      fpt = filament::RenderableManager::PrimitiveType::LINES;
      for (size_t i = 0; i + 1 < rawIdx.size(); ++i)
      {
        expanded.push_back(rawIdx[i]);
        expanded.push_back(rawIdx[i + 1]);
      }
    }
    else if (_g.prim_type == proto::DynamicPrimType::Triangles)
    {
      fpt = filament::RenderableManager::PrimitiveType::TRIANGLES;
      const size_t tris = rawIdx.size() / 3u;
      expanded.assign(rawIdx.begin(), rawIdx.begin() + tris * 3u);
    }
    else if (_g.prim_type == proto::DynamicPrimType::TriangleStrip)
    {
      fpt = filament::RenderableManager::PrimitiveType::TRIANGLES;
      for (size_t i = 0; i + 2 < rawIdx.size(); ++i)
      {
        expanded.push_back(rawIdx[i]);
        expanded.push_back(rawIdx[(i & 1u) ? (i + 2) : (i + 1)]);
        expanded.push_back(rawIdx[(i & 1u) ? (i + 1) : (i + 2)]);
      }
    }
    else if (_g.prim_type == proto::DynamicPrimType::TriangleFan)
    {
      fpt = filament::RenderableManager::PrimitiveType::TRIANGLES;
      for (size_t i = 1; i + 1 < rawIdx.size(); ++i)
      {
        expanded.push_back(rawIdx[0]);
        expanded.push_back(rawIdx[i]);
        expanded.push_back(rawIdx[i + 1]);
      }
    }

    if (expanded.empty())
    {
      this->DestroyDynamicGeom(dg);
      return nullptr;
    }

    auto *mat = this->GetMaterial(isXray ? "rf_overlay_xray" : "rf_overlay");
    if (!mat)
    {
      this->DestroyDynamicGeom(dg);
      return nullptr;
    }
    dg->mat = mat->createInstance();
    dg->mat->setParameter("tint", float4{tint[0], tint[1], tint[2], tint[3]});

    const uint32_t nv = static_cast<uint32_t>(vcount);
    const uint32_t ni = static_cast<uint32_t>(expanded.size());
    auto *pos = new float3[nv];
    auto *col = new float4[nv];
    for (uint32_t i = 0; i < nv; ++i)
    {
      pos[i] = {_g.positions[i * 3], _g.positions[i * 3 + 1],
                _g.positions[i * 3 + 2]};
      col[i] = hasColors
                   ? float4{_g.colors[i * 4], _g.colors[i * 4 + 1],
                            _g.colors[i * 4 + 2], _g.colors[i * 4 + 3]}
                   : float4{1, 1, 1, 1};
    }
    auto *idx = new uint32_t[ni];
    std::memcpy(idx, expanded.data(), sizeof(uint32_t) * ni);

    using AT = filament::VertexBuffer::AttributeType;
    using VA = filament::VertexAttribute;
    dg->vb = filament::VertexBuffer::Builder()
                 .vertexCount(nv)
                 .bufferCount(2)
                 .attribute(VA::POSITION, 0, AT::FLOAT3)
                 .attribute(VA::COLOR, 1, AT::FLOAT4)
                 .build(*this->engine_);
    dg->vb->setBufferAt(*this->engine_, 0,
                        filament::VertexBuffer::BufferDescriptor(
                            pos, sizeof(float3) * nv, &FreeArrayBuffer<float3>));
    dg->vb->setBufferAt(*this->engine_, 1,
                        filament::VertexBuffer::BufferDescriptor(
                            col, sizeof(float4) * nv, &FreeArrayBuffer<float4>));
    dg->ib = filament::IndexBuffer::Builder()
                 .indexCount(ni)
                 .bufferType(filament::IndexBuffer::IndexType::UINT)
                 .build(*this->engine_);
    dg->ib->setBuffer(*this->engine_,
                      filament::IndexBuffer::BufferDescriptor(
                          idx, sizeof(uint32_t) * ni, &FreeArrayBuffer<uint32_t>));

    filament::RenderableManager::Builder(1)
        .boundingBox(fbox)
        .geometry(0, fpt, dg->vb, dg->ib, 0, ni)
        .material(0, dg->mat)
        .culling(false)
        .castShadows(false)
        .receiveShadows(false)
        .layerMask(0xff, layer)
        .channel(isXray ? 6u : 2u)
        .priority(priority)
        .build(*this->engine_, dg->entity);

    if (fpt == filament::RenderableManager::PrimitiveType::TRIANGLES)
    {
      dg->triBlas = std::make_shared<MeshBlas>();
      dg->triBlas->Build(_g.positions.data(), vcount, expanded.data(), ni);
    }
  }

  if (_visible && this->scene_)
  {
    this->scene_->addEntity(dg->entity);
    dg->inScene = true;
    if (isXray)
      this->UpdateXrayChannelCount(+1);
  }
  this->activeDynGeoms_.push_back(dg.get());
  return dg;
}

// ===========================================================================
// Lights & Shadow Configuration
// ===========================================================================

void FilamentSceneEngine::ConfigureLightShadows(
    filament::LightManager::ShadowOptions &_opts,
    filament::LightManager::Type _type,
    float _bulbRadius) const
{
  const auto tier = this->quality_.tier;
  const bool pcss = (tier >= proto::QualityTier::High);

  size_t localShadowCasters = 0u;
  for (const auto *l : this->allLights_)
  {
    if (l && l->specCastShadows &&
        l->type != filament::LightManager::Type::DIRECTIONAL &&
        l->type != filament::LightManager::Type::SUN)
    {
      ++localShadowCasters;
    }
  }
  const bool manyLocalShadows = (localShadowCasters > 4u);

  const bool isDir = (_type == filament::LightManager::Type::DIRECTIONAL ||
                      _type == filament::LightManager::Type::SUN);
  if (isDir)
  {
#ifdef __EMSCRIPTEN__
    _opts.mapSize = (tier >= proto::QualityTier::High) ? 2048u : 1024u;
    _opts.shadowCascades = (tier == proto::QualityTier::Ultra)
                               ? 4u
                               : ((tier == proto::QualityTier::High) ? 3u : 2u);
#else
    _opts.mapSize = (tier >= proto::QualityTier::Medium) ? 2048u : 1024u;
    _opts.shadowCascades = (tier >= proto::QualityTier::High)
                               ? 4u
                               : ((tier == proto::QualityTier::Medium) ? 3u : 2u);
#endif
    filament::LightManager::ShadowCascades::computePracticalSplits(
        _opts.cascadeSplitPositions, _opts.shadowCascades, 0.1f, 120.0f, 0.92f);
    _opts.shadowFar = 120.0f;
    _opts.shadowBulbRadius = std::max(0.02f, _bulbRadius);
  }
  else if (_type == filament::LightManager::Type::SPOT ||
           _type == filament::LightManager::Type::FOCUSED_SPOT)
  {
#ifdef __EMSCRIPTEN__
    if (tier <= proto::QualityTier::Medium)
      _opts.mapSize = 512u;
    else if (manyLocalShadows && tier < proto::QualityTier::Ultra)
      _opts.mapSize = 512u;
    else
      _opts.mapSize = 1024u;
#else
    if (tier == proto::QualityTier::Low)
      _opts.mapSize = 512u;
    else if (manyLocalShadows && tier < proto::QualityTier::Ultra)
      _opts.mapSize = 512u;
    else
      _opts.mapSize = 1024u;
#endif
    _opts.shadowBulbRadius = std::max(0.25f, _bulbRadius);
  }
  else
  {
    if (tier >= proto::QualityTier::High && !manyLocalShadows)
      _opts.mapSize = 1024u;
    else
      _opts.mapSize = 512u;
    _opts.shadowBulbRadius = std::max(0.12f, _bulbRadius);
  }

  if (tier >= proto::QualityTier::Medium)
  {
    // Contact shadows only on directional/sun light so multi-spot interiors
    // (e.g. 8-bay warehouse) don't run 80-160 depth ray-marches per pixel.
    _opts.screenSpaceContactShadows = isDir;
    _opts.stepCount = 8u;
    _opts.maxShadowDistance = (tier == proto::QualityTier::Ultra) ? 0.55f : 0.45f;
    _opts.lispsm = !pcss;
    _opts.vsm.elvsm = true;
    _opts.vsm.blurWidth = 0.0f;
    _opts.penumbraScale = 1.15f;
    _opts.maxPenumbraRatio = (tier == proto::QualityTier::Ultra) ? 5.0f : 4.0f;
    _opts.maxSearchRadius = (tier == proto::QualityTier::Ultra) ? 0.30f : 0.25f;
  }
  else
  {
    _opts.screenSpaceContactShadows = false;
  }
}

void FilamentSceneEngine::UpdateShadowSettingsForAllLights()
{
  if (!this->engine_)
    return;
  auto &lm = this->engine_->getLightManager();
  const bool globalShadows =
      (this->quality_.enabledFeatures & proto::kFeatureShadows) != 0u;
  for (auto *l : this->allLights_)
  {
    if (!l || l->entity.isNull() || !lm.hasComponent(l->entity))
      continue;
    const auto inst = lm.getInstance(l->entity);
    lm.setShadowCaster(inst, globalShadows && l->specCastShadows);
    filament::LightManager::ShadowOptions so;
    this->ConfigureLightShadows(so, l->type, l->bulbRadius);
    lm.setShadowOptions(inst, so);
  }
}

std::unique_ptr<FilamentLightHandle> FilamentSceneEngine::CreateLight(
    const proto::LightUpsert &_l, ::utils::Entity _parentEntity)
{
  if (!this->engine_ || !this->scene_)
    return nullptr;

  auto rec = std::make_unique<FilamentLightHandle>();
  rec->entity = ::utils::EntityManager::get().create();
  rec->specCastShadows = _l.cast_shadows;
  rec->baseIntensity = _l.intensity;
  rec->range = std::max(0.1f, _l.range);
  rec->attenC = _l.atten_constant;
  rec->attenL = _l.atten_linear;
  rec->attenQ = _l.atten_quadratic;
  rec->direction = gz::math::Vector3d(_l.direction.x, _l.direction.y, _l.direction.z);
  if (rec->direction.SquaredLength() < 1e-9)
    rec->direction.Set(0, 0, -1);
  rec->direction.Normalize();
  rec->spotInner = _l.spot_inner_angle;
  rec->spotOuter = _l.spot_outer_angle;
  rec->diffuse[0] = _l.diffuse[0];
  rec->diffuse[1] = _l.diffuse[1];
  rec->diffuse[2] = _l.diffuse[2];

  switch (_l.kind)
  {
    case proto::LightKind::Directional:
      rec->type = filament::LightManager::Type::DIRECTIONAL;
      rec->bulbRadius = 0.02f;
      break;
    case proto::LightKind::Spot:
      rec->type = filament::LightManager::Type::SPOT;
      rec->bulbRadius = 0.35f;
      break;
    case proto::LightKind::RectArea:
    case proto::LightKind::DiskArea:
      rec->type = filament::LightManager::Type::SPOT;
      rec->spotInner = 2.0f;
      rec->spotOuter = 2.95f;
      rec->bulbRadius = 0.45f;
      break;
    case proto::LightKind::Point:
    case proto::LightKind::SphereArea:
    default:
      rec->type = filament::LightManager::Type::POINT;
      rec->bulbRadius = 0.15f;
      break;
  }

  auto &tm = this->engine_->getTransformManager();
  if (!_parentEntity.isNull() && tm.hasComponent(_parentEntity))
    tm.create(rec->entity, tm.getInstance(_parentEntity));
  else
    tm.create(rec->entity);
  const gz::math::Pose3d pose(
      _l.local_pose.px, _l.local_pose.py, _l.local_pose.pz,
      _l.local_pose.qw, _l.local_pose.qx, _l.local_pose.qy, _l.local_pose.qz);
  tm.setTransform(tm.getInstance(rec->entity),
                  ToFilamentMat4(pose, gz::math::Vector3d::One));

  const bool globalShadows =
      (this->quality_.enabledFeatures & proto::kFeatureShadows) != 0u;
  filament::LightManager::ShadowOptions so;
  this->ConfigureLightShadows(so, rec->type, rec->bulbRadius);

  auto lb = filament::LightManager::Builder(rec->type)
                .color({rec->diffuse[0], rec->diffuse[1], rec->diffuse[2]})
                .castShadows(globalShadows && rec->specCastShadows)
                .shadowOptions(so);

  if (rec->type == filament::LightManager::Type::DIRECTIONAL)
  {
    const float lux = kPi * std::max(0.0f, rec->baseIntensity) * kRefLux;
    lb.intensity(lux);
    lb.direction({static_cast<float>(rec->direction.X()),
                  static_cast<float>(rec->direction.Y()),
                  static_cast<float>(rec->direction.Z())});
  }
  else
  {
    const float candela = ComputeLocalLightCandela(
        rec->baseIntensity, rec->range, rec->attenC, rec->attenL, rec->attenQ);
    lb.intensityCandela(candela);
    lb.falloff(rec->range);
    if (rec->type == filament::LightManager::Type::SPOT)
    {
      lb.direction({static_cast<float>(rec->direction.X()),
                    static_cast<float>(rec->direction.Y()),
                    static_cast<float>(rec->direction.Z())});
      const float outerHalf = std::clamp(rec->spotOuter * 0.5f, 0.05f, 1.55f);
      const float innerHalf = std::clamp(rec->spotInner * 0.5f, 0.01f, outerHalf);
      lb.spotLightCone(innerHalf, outerHalf);
    }
  }

  lb.build(*this->engine_, rec->entity);
  this->scene_->addEntity(rec->entity);
  rec->inScene = true;
  this->allLights_.push_back(rec.get());
  if (rec->specCastShadows &&
      rec->type != filament::LightManager::Type::DIRECTIONAL &&
      rec->type != filament::LightManager::Type::SUN)
  {
    size_t localCasters = 0u;
    for (const auto *l : this->allLights_)
    {
      if (l && l->specCastShadows &&
          l->type != filament::LightManager::Type::DIRECTIONAL &&
          l->type != filament::LightManager::Type::SUN)
      {
        ++localCasters;
      }
    }
    if (localCasters == 5u)
      this->UpdateShadowSettingsForAllLights();
  }
  return rec;
}

void FilamentSceneEngine::CreateCliRectLight(
    const gz::math::Pose3d &_pose,
    float _width, float _height,
    float _r, float _g, float _b,
    float _intensity, float _range)
{
  proto::LightUpsert l;
  l.kind = proto::LightKind::RectArea;
  l.local_pose.px = _pose.Pos().X();
  l.local_pose.py = _pose.Pos().Y();
  l.local_pose.pz = _pose.Pos().Z();
  l.local_pose.qx = _pose.Rot().X();
  l.local_pose.qy = _pose.Rot().Y();
  l.local_pose.qz = _pose.Rot().Z();
  l.local_pose.qw = _pose.Rot().W();
  l.direction = {0.0f, 0.0f, -1.0f};
  l.diffuse[0] = _r;
  l.diffuse[1] = _g;
  l.diffuse[2] = _b;
  // Convert Bevy/Blender rect-light intensity (lumens-ish) to candela-scaled SDF intensity
  l.intensity = std::max(0.5f, _intensity / 300.0f);
  l.range = std::max(1.0f, _range);
  l.atten_constant = 0.0f;
  l.atten_linear = 0.0f;
  l.atten_quadratic = 1.0f;
  l.cast_shadows = true;
  auto h = this->CreateLight(l, {});
  if (h)
  {
    h->bulbRadius = std::clamp(std::min(_width, _height) * 0.35f, 0.15f, 1.5f);
    this->cliLights_.push_back(std::move(h));
  }
}

void FilamentSceneEngine::SetLightPose(
    FilamentLightHandle &_l,
    ::utils::Entity _parentEntity,
    const gz::math::Pose3d &_pose)
{
  if (!this->engine_ || _l.entity.isNull())
    return;
  auto &tm = this->engine_->getTransformManager();
  const auto inst = tm.getInstance(_l.entity);
  if (!_parentEntity.isNull() && tm.hasComponent(_parentEntity))
    tm.setParent(inst, tm.getInstance(_parentEntity));
  else
    tm.setParent(inst, {});
  tm.setTransform(inst, ToFilamentMat4(_pose, gz::math::Vector3d::One));
}

void FilamentSceneEngine::DestroyLight(std::unique_ptr<FilamentLightHandle> &_l)
{
  if (!_l || !this->engine_)
  {
    _l.reset();
    return;
  }
  this->allLights_.erase(
      std::remove(this->allLights_.begin(), this->allLights_.end(), _l.get()),
      this->allLights_.end());
  if (!_l->entity.isNull())
  {
    if (_l->inScene && this->scene_)
      this->scene_->remove(_l->entity);
    this->engine_->getLightManager().destroy(_l->entity);
    this->engine_->getTransformManager().destroy(_l->entity);
    ::utils::EntityManager::get().destroy(_l->entity);
  }
  _l.reset();
}

// ===========================================================================
// Offscreen Targets, Cameras & Views
// ===========================================================================

void FilamentSceneEngine::DestroyOffscreenTarget(OffscreenTarget &_rt)
{
  if (!this->engine_)
    return;
  if (_rt.target) { this->engine_->destroy(_rt.target); _rt.target = nullptr; }
  if (_rt.colorTex) { this->engine_->destroy(_rt.colorTex); _rt.colorTex = nullptr; }
  if (_rt.depthTex) { this->engine_->destroy(_rt.depthTex); _rt.depthTex = nullptr; }
  _rt.width = 0;
  _rt.height = 0;
}

void FilamentSceneEngine::EnsureOffscreenTarget(
    OffscreenTarget &_rt,
    uint32_t _w,
    uint32_t _h,
    filament::Texture::InternalFormat _fmt)
{
  if (!this->engine_ || _w == 0 || _h == 0)
    return;
  if (_rt.target && _rt.width == _w && _rt.height == _h && _rt.colorFormat == _fmt)
    return;

  this->DestroyOffscreenTarget(_rt);
  _rt.width = _w;
  _rt.height = _h;
  _rt.colorFormat = _fmt;
  _rt.colorTex =
      filament::Texture::Builder()
          .width(_w)
          .height(_h)
          .levels(1)
          .format(_fmt)
          .usage(filament::Texture::Usage::COLOR_ATTACHMENT |
                 filament::Texture::Usage::SAMPLEABLE |
                 filament::Texture::Usage::BLIT_SRC)
          .build(*this->engine_);
  _rt.depthTex =
      filament::Texture::Builder()
          .width(_w)
          .height(_h)
          .levels(1)
          .format(filament::Texture::InternalFormat::DEPTH32F)
          .usage(filament::Texture::Usage::DEPTH_ATTACHMENT |
                 filament::Texture::Usage::SAMPLEABLE)
          .build(*this->engine_);
  _rt.target = filament::RenderTarget::Builder()
                   .texture(filament::RenderTarget::AttachmentPoint::COLOR,
                            _rt.colorTex)
                   .texture(filament::RenderTarget::AttachmentPoint::DEPTH,
                            _rt.depthTex)
                   .build(*this->engine_);
}

std::unique_ptr<FilamentCameraView> FilamentSceneEngine::CreateCameraView(
    bool _isViewport)
{
  if (!this->engine_ || !this->scene_)
    return nullptr;

  auto cv = std::make_unique<FilamentCameraView>();
  cv->isViewport = _isViewport;

  auto &tm = this->engine_->getTransformManager();
  cv->poseEntity = ::utils::EntityManager::get().create();
  tm.create(cv->poseEntity);
  cv->camEntity = ::utils::EntityManager::get().create();
  tm.create(cv->camEntity, tm.getInstance(cv->poseEntity), CameraFix());
  cv->camera = this->engine_->createCamera(cv->camEntity);
  this->ApplyExposureToCamera(cv->camera, this->quality_.exposureEv);

  cv->view = this->engine_->createView();
  cv->view->setScene(this->scene_);
  cv->view->setCamera(cv->camera);

  if (_isViewport)
  {
    this->viewportViews_.push_back(cv.get());
    this->ApplyViewportQualityToView(*cv);
  }
  else
  {
    // Lightweight tonemapped sensor view: keep AgX/PBRNeutral ColorGrading on
    // so sunlit surfaces (>1.0 linear radiance) never hard-clip to #FFFFFF,
    // while disabling heavy viewport effects (SSAO, TAA, Bloom, MSAA, SSR).
    this->sensorViews_.push_back(cv.get());
    cv->view->setPostProcessingEnabled(true);
    cv->view->setColorGrading(this->colorGrading_);
    cv->view->setAntiAliasing(filament::View::AntiAliasing::NONE);
    cv->view->setDithering(filament::View::Dithering::NONE);
    cv->view->setScreenSpaceRefractionEnabled(false);
    {
      filament::View::RenderQuality rq;
      rq.hdrColorBuffer = filament::View::QualityLevel::MEDIUM;
      cv->view->setRenderQuality(rq);
      filament::View::AmbientOcclusionOptions ao{};
      ao.enabled = false;
      cv->view->setAmbientOcclusionOptions(ao);
      filament::View::BloomOptions bloom{};
      bloom.enabled = false;
      cv->view->setBloomOptions(bloom);
      filament::View::TemporalAntiAliasingOptions taa{};
      taa.enabled = false;
      cv->view->setTemporalAntiAliasingOptions(taa);
      filament::View::MultiSampleAntiAliasingOptions msaa{};
      msaa.enabled = false;
      cv->view->setMultiSampleAntiAliasingOptions(msaa);
    }
#ifdef __EMSCRIPTEN__
    // Offscreen WebGL2 RGB sensors run inside their own BeginFrame/EndFrame;
    // disabling shadows avoids re-rasterizing full-scene shadow maps per sensor frame.
    cv->view->setShadowingEnabled(false);
#else
    cv->view->setShadowingEnabled(
        (this->quality_.enabledFeatures & proto::kFeatureShadows) != 0u);
#endif
    cv->view->setShadowType(filament::View::ShadowType::PCF);
  }
  return cv;
}

void FilamentSceneEngine::EnsureWideAngleQuadMesh()
{
  if (!this->engine_ || this->wideAngleQuadVb_)
    return;

  // Fullscreen clip-space quad [-1,1]^2 with uv0 in [0,1]^2 (bottom-left (0,0), top-right (1,1))
  auto *pos = new float[4 * 3]{
      -1.0f, -1.0f, 0.0f,
       1.0f, -1.0f, 0.0f,
       1.0f,  1.0f, 0.0f,
      -1.0f,  1.0f, 0.0f};
  auto *uvs = new float[4 * 2]{
      0.0f, 0.0f,
      1.0f, 0.0f,
      1.0f, 1.0f,
      0.0f, 1.0f};
  auto *idx = new uint16_t[6]{0, 1, 2, 0, 2, 3};

  this->wideAngleQuadVb_ =
      filament::VertexBuffer::Builder()
          .vertexCount(4)
          .bufferCount(2)
          .attribute(filament::VertexAttribute::POSITION, 0,
                     filament::VertexBuffer::AttributeType::FLOAT3)
          .attribute(filament::VertexAttribute::UV0, 1,
                     filament::VertexBuffer::AttributeType::FLOAT2)
          .build(*this->engine_);
  this->wideAngleQuadVb_->setBufferAt(
      *this->engine_, 0,
      filament::VertexBuffer::BufferDescriptor(
          pos, 4 * 3 * sizeof(float), &FreeArrayBuffer<float>));
  this->wideAngleQuadVb_->setBufferAt(
      *this->engine_, 1,
      filament::VertexBuffer::BufferDescriptor(
          uvs, 4 * 2 * sizeof(float), &FreeArrayBuffer<float>));

  this->wideAngleQuadIb_ =
      filament::IndexBuffer::Builder()
          .indexCount(6)
          .bufferType(filament::IndexBuffer::IndexType::USHORT)
          .build(*this->engine_);
  this->wideAngleQuadIb_->setBuffer(
      *this->engine_,
      filament::IndexBuffer::BufferDescriptor(
          idx, 6 * sizeof(uint16_t), &FreeArrayBuffer<uint16_t>));

  this->wideAngleOrthoCamEntity_ = ::utils::EntityManager::get().create();
  this->engine_->getTransformManager().create(this->wideAngleOrthoCamEntity_);
  this->wideAngleOrthoCam_ =
      this->engine_->createCamera(this->wideAngleOrthoCamEntity_);
  this->wideAngleOrthoCam_->setProjection(
      filament::Camera::Projection::ORTHO, -1.0, 1.0, -1.0, 1.0, -1.0, 1.0);
}

void FilamentSceneEngine::DestroyWideAngleState(
    std::unique_ptr<WideAngleCameraState> &_wa)
{
  if (!_wa || !this->engine_)
  {
    _wa.reset();
    return;
  }
  auto &tm = this->engine_->getTransformManager();
  auto &rm = this->engine_->getRenderableManager();
  for (int i = 0; i < 6; ++i)
  {
    this->DestroyOffscreenTarget(_wa->faceTargets[i]);
    if (_wa->faceViews[i])
    {
      this->engine_->destroy(_wa->faceViews[i]);
      _wa->faceViews[i] = nullptr;
    }
    if (!_wa->faceCamEntities[i].isNull())
    {
      this->engine_->destroyCameraComponent(_wa->faceCamEntities[i]);
      if (tm.hasComponent(_wa->faceCamEntities[i]))
        tm.destroy(_wa->faceCamEntities[i]);
      ::utils::EntityManager::get().destroy(_wa->faceCamEntities[i]);
      _wa->faceCamEntities[i] = {};
      _wa->faceCameras[i] = nullptr;
    }
  }
  if (_wa->remapView)
  {
    this->engine_->destroy(_wa->remapView);
    _wa->remapView = nullptr;
  }
  if (!_wa->remapQuadEntity.isNull())
  {
    if (_wa->remapScene)
      _wa->remapScene->remove(_wa->remapQuadEntity);
    if (rm.hasComponent(_wa->remapQuadEntity))
      rm.destroy(_wa->remapQuadEntity);
    if (tm.hasComponent(_wa->remapQuadEntity))
      tm.destroy(_wa->remapQuadEntity);
    ::utils::EntityManager::get().destroy(_wa->remapQuadEntity);
    _wa->remapQuadEntity = {};
  }
  if (_wa->remapMatInst)
  {
    this->engine_->destroy(_wa->remapMatInst);
    _wa->remapMatInst = nullptr;
  }
  if (_wa->remapScene)
  {
    this->engine_->destroy(_wa->remapScene);
    _wa->remapScene = nullptr;
  }
  _wa.reset();
}

void FilamentSceneEngine::ApplyCameraProjection(
    FilamentCameraView &_cv, double _nearClip, double _farClip) const
{
  if (!_cv.camera)
    return;
  const double nearC = std::max(1e-4, _nearClip);
  const double farC = std::max(nearC + 1e-3, _farClip);
  const double aspect =
      (_cv.customAspectRatio > 1e-4)
          ? _cv.customAspectRatio
          : (static_cast<double>(std::max(1u, _cv.width)) /
             static_cast<double>(std::max(1u, _cv.height)));
  if (_cv.hasCustomProj)
  {
    filament::math::mat4 p = _cv.customProj;
    if (std::abs(nearC - _cv.nearClip) > 1e-9 ||
        std::abs(farC - _cv.farClip) > 1e-9)
    {
      // Adjust Z depth row for widened depth-pass clip planes while keeping fx/fy/cx/cy.
      if (std::abs(p[2][3] + 1.0) < 1e-3)
      {
        p[2][2] = -(farC + nearC) / (farC - nearC);
        p[3][2] = -(2.0 * farC * nearC) / (farC - nearC);
      }
      else if (std::abs(p[3][3] - 1.0) < 1e-3)
      {
        p[2][2] = -2.0 / (farC - nearC);
        p[3][2] = -(farC + nearC) / (farC - nearC);
      }
    }
    _cv.camera->setCustomProjection(p, nearC, farC);
  }
  else if (_cv.isOrthographic)
  {
    const double halfH = 10.0;
    const double halfW = halfH * aspect;
    _cv.camera->setProjection(
        filament::Camera::Projection::ORTHO,
        -halfW, halfW, -halfH, halfH, nearC, farC);
  }
  else
  {
    const double hfovDeg = _cv.hfov * (180.0 / GZ_PI);
    _cv.camera->setProjection(
        hfovDeg, aspect, nearC, farC,
        filament::Camera::Fov::HORIZONTAL);
  }
}

void FilamentSceneEngine::ApplySensorAntiAliasing(
    filament::View *_view, int _aa) const
{
  if (!_view)
    return;
  filament::View::MultiSampleAntiAliasingOptions msaa{};
  if (_aa >= 2)
  {
    _view->setAntiAliasing(filament::View::AntiAliasing::FXAA);
#ifndef __EMSCRIPTEN__
    msaa.enabled = true;
    msaa.sampleCount = static_cast<uint8_t>(std::clamp(_aa, 2, 4));
#else
    msaa.enabled = false;
#endif
  }
  else
  {
    _view->setAntiAliasing(filament::View::AntiAliasing::NONE);
    msaa.enabled = false;
  }
  _view->setMultiSampleAntiAliasingOptions(msaa);
}

void FilamentSceneEngine::DestroyCameraView(
    std::unique_ptr<FilamentCameraView> &_cv)
{
  if (!_cv || !this->engine_)
  {
    _cv.reset();
    return;
  }
  this->viewportViews_.erase(
      std::remove(this->viewportViews_.begin(), this->viewportViews_.end(),
                  _cv.get()),
      this->viewportViews_.end());
  this->sensorViews_.erase(
      std::remove(this->sensorViews_.begin(), this->sensorViews_.end(),
                  _cv.get()),
      this->sensorViews_.end());
  this->DestroyWideAngleState(_cv->wideAngle);
  if (_cv->customSkybox)
  {
    if (this->scene_ && this->scene_->getSkybox() == _cv->customSkybox)
      this->scene_->setSkybox(this->colorSkybox_);
    this->engine_->destroy(_cv->customSkybox);
    _cv->customSkybox = nullptr;
  }
  this->DestroyOffscreenTarget(_cv->colorTarget);
  this->DestroyOffscreenTarget(_cv->depthTarget);
  this->DestroyOffscreenTarget(_cv->flatTarget);
  if (_cv->view)
    this->engine_->destroy(_cv->view);
  if (!_cv->camEntity.isNull())
  {
    this->engine_->destroyCameraComponent(_cv->camEntity);
    this->engine_->getTransformManager().destroy(_cv->camEntity);
    ::utils::EntityManager::get().destroy(_cv->camEntity);
  }
  if (!_cv->poseEntity.isNull())
  {
    this->engine_->getTransformManager().destroy(_cv->poseEntity);
    ::utils::EntityManager::get().destroy(_cv->poseEntity);
  }
  _cv.reset();
}

void FilamentSceneEngine::SetCameraExtensions(
    FilamentCameraView &_cv,
    double _customAspectRatio,
    bool _hasCustomProj,
    const double *_rowMajorProj16,
    bool _hasCustomBgColor,
    const float _bgColor[4],
    int _antiAliasing)
{
  _cv.customAspectRatio = (_customAspectRatio > 1e-4) ? _customAspectRatio : 0.0;
  _cv.hasCustomProj = (_hasCustomProj && _rowMajorProj16 != nullptr);
  if (_cv.hasCustomProj)
  {
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c)
        _cv.customProj[c][r] = _rowMajorProj16[r * 4 + c];
  }
  _cv.hasCustomBgColor = _hasCustomBgColor;
  if (_hasCustomBgColor && _bgColor)
  {
    _cv.customBgColor[0] = _bgColor[0];
    _cv.customBgColor[1] = _bgColor[1];
    _cv.customBgColor[2] = _bgColor[2];
    _cv.customBgColor[3] = _bgColor[3];
    if (this->engine_)
    {
      if (!_cv.customSkybox)
      {
        _cv.customSkybox =
            filament::Skybox::Builder()
                .color({_bgColor[0], _bgColor[1], _bgColor[2], 1.0f})
                .build(*this->engine_);
        _cv.customSkybox->setLayerMask(0xff, kSkyLayer);
      }
      else
      {
        _cv.customSkybox->setColor({_bgColor[0], _bgColor[1], _bgColor[2], 1.0f});
      }
    }
  }
  _cv.antiAliasing = _antiAliasing;
  if (_cv.camera && _cv.width > 0 && _cv.height > 0)
    this->ApplyCameraProjection(_cv, _cv.nearClip, _cv.farClip);
  if (!_cv.isViewport && _cv.view)
    this->ApplySensorAntiAliasing(_cv.view, _cv.antiAliasing);
}

void FilamentSceneEngine::ConfigureCameraView(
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
    bool _needFlat)
{
  _cv.width = std::max(1u, _width);
  _cv.height = std::max(1u, _height);
  _cv.hfov = (_hfov > 0.01 && _hfov < 3.13) ? _hfov : 1.0471975511965976;
  _cv.nearClip = std::max(1e-3, _nearClip);
  _cv.farClip = std::max(_cv.nearClip + 0.1, _farClip);
  _cv.isOrthographic = _isOrthographic;
  _cv.visibilityMask = _visibilityMask;

  if (_cv.camera)
  {
    this->ApplyCameraProjection(_cv, _cv.nearClip, _cv.farClip);
    this->ApplyExposureToCamera(_cv.camera, this->quality_.exposureEv);
  }
  if (!_cv.isViewport && _cv.view)
    this->ApplySensorAntiAliasing(_cv.view, _cv.antiAliasing);

  if (_needColor)
  {
    // Post-processing (AgX/PBRNeutral tonemapping) outputs sRGB directly into
    // RGBA8 for both viewport and sensor RGB views.
    this->EnsureOffscreenTarget(
        _cv.colorTarget, _cv.width, _cv.height,
        filament::Texture::InternalFormat::RGBA8);
  }
  if (_needDepth)
  {
    const auto depthFmt = this->packedFloatTargets_
                              ? filament::Texture::InternalFormat::RGBA8
                              : filament::Texture::InternalFormat::R32F;
    this->EnsureOffscreenTarget(_cv.depthTarget, _cv.width, _cv.height, depthFmt);
  }
  if (_needFlat)
  {
    this->EnsureOffscreenTarget(
        _cv.flatTarget, _cv.width, _cv.height,
        filament::Texture::InternalFormat::RGBA8);
  }
}

void FilamentSceneEngine::ConfigureWideAngleView(
    FilamentCameraView &_cv,
    uint32_t _width,
    uint32_t _height,
    double _hfov,
    double _nearClip,
    double _farClip,
    uint32_t _visibilityMask,
    const WideAngleLensParams &_lens)
{
  if (!this->engine_ || !this->scene_)
    return;

  _cv.width = std::max(1u, _width);
  _cv.height = std::max(1u, _height);
  _cv.hfov = (_hfov > 0.01 && _hfov <= 2.0 * GZ_PI + 1e-3)
                 ? _hfov : 1.0471975511965976;
  _cv.nearClip = std::max(1e-3, _nearClip);
  _cv.farClip = std::max(_cv.nearClip + 0.1, _farClip);
  _cv.isOrthographic = false;
  _cv.visibilityMask = _visibilityMask;

  this->EnsureOffscreenTarget(
      _cv.colorTarget, _cv.width, _cv.height,
      filament::Texture::InternalFormat::RGBA8);

  if (!_cv.wideAngle)
  {
    this->EnsureWideAngleQuadMesh();
    auto wa = std::make_unique<WideAngleCameraState>();
    auto &tm = this->engine_->getTransformManager();
    const auto poseInst = tm.getInstance(_cv.poseEntity);

    using namespace filament::math;
    // Six right-handed 90-deg cube-face rotations in OpenGL camera frame (+X right,+Y up,-Z fwd)
    const mat4f kFaceRots[6] = {
        // 0: Front (-Z)
        mat4f(float4{ 1, 0, 0, 0}, float4{0, 1, 0, 0}, float4{ 0,  0,  1, 0}, float4{0, 0, 0, 1}),
        // 1: Back (+Z)
        mat4f(float4{-1, 0, 0, 0}, float4{0, 1, 0, 0}, float4{ 0,  0, -1, 0}, float4{0, 0, 0, 1}),
        // 2: Right (+X)
        mat4f(float4{ 0, 0, 1, 0}, float4{0, 1, 0, 0}, float4{-1,  0,  0, 0}, float4{0, 0, 0, 1}),
        // 3: Left (-X)
        mat4f(float4{ 0, 0,-1, 0}, float4{0, 1, 0, 0}, float4{ 1,  0,  0, 0}, float4{0, 0, 0, 1}),
        // 4: Up (+Y)
        mat4f(float4{ 1, 0, 0, 0}, float4{0, 0, 1, 0}, float4{ 0, -1,  0, 0}, float4{0, 0, 0, 1}),
        // 5: Down (-Y)
        mat4f(float4{ 1, 0, 0, 0}, float4{0, 0,-1, 0}, float4{ 0,  1,  0, 0}, float4{0, 0, 0, 1}),
    };
    const mat4f camFix = CameraFix();
    for (int i = 0; i < 6; ++i)
    {
      wa->faceCamEntities[i] = ::utils::EntityManager::get().create();
      tm.create(wa->faceCamEntities[i], poseInst, camFix * kFaceRots[i]);
      wa->faceCameras[i] = this->engine_->createCamera(wa->faceCamEntities[i]);
      wa->faceViews[i] = this->engine_->createView();
      wa->faceViews[i]->setScene(this->scene_);
      wa->faceViews[i]->setCamera(wa->faceCameras[i]);
      wa->faceViews[i]->setPostProcessingEnabled(true);
      wa->faceViews[i]->setColorGrading(this->colorGrading_);
      wa->faceViews[i]->setDithering(filament::View::Dithering::NONE);
      wa->faceViews[i]->setScreenSpaceRefractionEnabled(false);
      filament::View::RenderQuality rq;
      rq.hdrColorBuffer = filament::View::QualityLevel::MEDIUM;
      wa->faceViews[i]->setRenderQuality(rq);
      filament::View::AmbientOcclusionOptions ao{};
      ao.enabled = false;
      wa->faceViews[i]->setAmbientOcclusionOptions(ao);
      filament::View::BloomOptions bloom{};
      bloom.enabled = false;
      wa->faceViews[i]->setBloomOptions(bloom);
      filament::View::TemporalAntiAliasingOptions taa{};
      taa.enabled = false;
      wa->faceViews[i]->setTemporalAntiAliasingOptions(taa);
      wa->faceViews[i]->setShadowType(filament::View::ShadowType::PCF);
    }

    auto *mat = this->GetMaterial("rf_wide_angle");
    if (mat && this->wideAngleQuadVb_ && this->wideAngleQuadIb_)
    {
      wa->remapMatInst = mat->createInstance();
      wa->remapScene = this->engine_->createScene();
      wa->remapQuadEntity = ::utils::EntityManager::get().create();
      tm.create(wa->remapQuadEntity);
      filament::RenderableManager::Builder(1)
          .boundingBox({{-1.0f, -1.0f, -1.0f}, {1.0f, 1.0f, 1.0f}})
          .geometry(0, filament::RenderableManager::PrimitiveType::TRIANGLES,
                    this->wideAngleQuadVb_, this->wideAngleQuadIb_, 0, 6)
          .material(0, wa->remapMatInst)
          .culling(false)
          .castShadows(false)
          .receiveShadows(false)
          .layerMask(0xff, 0x01)
          .build(*this->engine_, wa->remapQuadEntity);
      wa->remapScene->addEntity(wa->remapQuadEntity);

      wa->remapView = this->engine_->createView();
      wa->remapView->setScene(wa->remapScene);
      wa->remapView->setCamera(this->wideAngleOrthoCam_);
      wa->remapView->setPostProcessingEnabled(false);
      wa->remapView->setAntiAliasing(filament::View::AntiAliasing::NONE);
      wa->remapView->setDithering(filament::View::Dithering::NONE);
      wa->remapView->setShadowingEnabled(false);
      wa->remapView->setVisibleLayers(0xff, 0x01);
    }
    _cv.wideAngle = std::move(wa);
  }

  auto &wa = *_cv.wideAngle;
  wa.lens = _lens;
  const uint32_t envSize = std::clamp(_lens.envTextureSize, 64u, 2048u);
  wa.envSize = envSize;

  for (int i = 0; i < 6; ++i)
  {
    this->EnsureOffscreenTarget(
        wa.faceTargets[i], envSize, envSize,
        filament::Texture::InternalFormat::RGBA8);
    if (wa.faceCameras[i])
    {
      wa.faceCameras[i]->setProjection(
          90.0, 1.0, _cv.nearClip, _cv.farClip,
          filament::Camera::Fov::HORIZONTAL);
      this->ApplyExposureToCamera(wa.faceCameras[i], this->quality_.exposureEv);
    }
    if (wa.faceViews[i])
      this->ApplySensorAntiAliasing(wa.faceViews[i], _cv.antiAliasing);
  }

  if (wa.remapMatInst)
  {
    auto applyFun = [](int _ft, double _a) -> double {
      if (_ft == 1)
        return std::sin(_a);
      if (_ft == 2)
        return std::tan(_a);
      return _a;
    };
    const double c1 = (std::abs(_lens.c1) > 1e-9) ? _lens.c1 : 1.0;
    const double c2 = (std::abs(_lens.c2) > 1e-9) ? _lens.c2 : 1.0;
    const double c3 = _lens.c3;
    double fEff = (std::abs(_lens.f) > 1e-9) ? _lens.f : 1.0;
    if (_lens.scaleToHfov)
    {
      const double arg = (_cv.hfov * 0.5) / c2 + c3;
      const double fv = applyFun(_lens.funType, arg);
      if (std::abs(c1 * fv) > 1e-6)
        fEff = 1.0 / (c1 * fv);
    }
    double cutRadius = 1e6;
    const double cutArg = _lens.cutoffAngle / c2 + c3;
    if (_lens.funType == 2 && cutArg >= GZ_PI * 0.5 - 1e-4)
    {
      cutRadius = 1e6;
    }
    else if (_lens.funType == 1 && cutArg >= GZ_PI * 0.5)
    {
      cutRadius = std::abs(c1 * fEff);
    }
    else
    {
      cutRadius = std::abs(c1 * fEff * applyFun(_lens.funType, cutArg));
    }

    const double ratio =
        (_cv.customAspectRatio > 1e-4)
            ? _cv.customAspectRatio
            : (static_cast<double>(_cv.width) / static_cast<double>(_cv.height));
    const float flipFaceY =
        (this->activeBackend_ == filament::Engine::Backend::OPENGL) ? 0.0f : 1.0f;

    filament::TextureSampler sampler(
        filament::TextureSampler::MinFilter::LINEAR,
        filament::TextureSampler::MagFilter::LINEAR,
        filament::TextureSampler::WrapMode::CLAMP_TO_EDGE);
    const char *kFaceParamNames[6] = {
        "faceFront", "faceBack", "faceRight", "faceLeft", "faceUp", "faceDown"};
    for (int i = 0; i < 6; ++i)
    {
      if (wa.faceTargets[i].colorTex)
      {
        wa.remapMatInst->setParameter(
            kFaceParamNames[i], wa.faceTargets[i].colorTex, sampler);
      }
    }
    wa.remapMatInst->setParameter("ratio", static_cast<float>(ratio));
    wa.remapMatInst->setParameter("c1", static_cast<float>(c1));
    wa.remapMatInst->setParameter("c2", static_cast<float>(c2));
    wa.remapMatInst->setParameter("c3", static_cast<float>(c3));
    wa.remapMatInst->setParameter("fEff", static_cast<float>(fEff));
    wa.remapMatInst->setParameter("funType", static_cast<float>(_lens.funType));
    wa.remapMatInst->setParameter("cutRadius", static_cast<float>(cutRadius));
    wa.remapMatInst->setParameter("flipFaceY", flipFaceY);
    wa.remapMatInst->commit(*this->engine_);
  }
}

void FilamentSceneEngine::SetCameraWorldPose(
    FilamentCameraView &_cv, const gz::math::Pose3d &_pose)
{
  if (!this->engine_ || _cv.poseEntity.isNull())
    return;
  auto &tm = this->engine_->getTransformManager();
  tm.setTransform(tm.getInstance(_cv.poseEntity),
                  ToFilamentMat4(_pose, gz::math::Vector3d::One));
}

void FilamentSceneEngine::FitDirectionalShadowsForCamera(
    const filament::Camera &_cam)
{
  if (!this->engine_)
    return;
  const float kMaxShadowFar =
      (this->quality_.tier == proto::QualityTier::Ultra) ? 200.0f : 120.0f;
  const float camFar = static_cast<float>(_cam.getCullingFar());
  const float camNear = std::max(0.05f, static_cast<float>(_cam.getNear()));
  const float effFar = std::min(camFar, kMaxShadowFar);

  auto &lm = this->engine_->getLightManager();
  for (auto *l : this->allLights_)
  {
    if (!l || l->type != filament::LightManager::Type::DIRECTIONAL ||
        l->entity.isNull() || !lm.hasComponent(l->entity))
    {
      continue;
    }
    const auto inst = lm.getInstance(l->entity);
    auto so = lm.getShadowOptions(inst);
    if (std::abs(so.shadowFar - effFar) > 0.5f)
    {
      so.shadowFar = effFar;
      filament::LightManager::ShadowCascades::computePracticalSplits(
          so.cascadeSplitPositions, so.shadowCascades, camNear, effFar, 0.92f);
      lm.setShadowOptions(inst, so);
    }
  }
}

// ===========================================================================
// Rendering Passes
// ===========================================================================

void FilamentSceneEngine::RenderColorView(FilamentCameraView &_cv)
{
  if (!this->renderer_ || !_cv.view || !_cv.colorTarget.target)
    return;

  if (!_cv.isViewport)
  {
    _cv.view->setPostProcessingEnabled(true);
    _cv.view->setColorGrading(this->colorGrading_);
    this->ApplySensorAntiAliasing(_cv.view, _cv.antiAliasing);
#ifdef __EMSCRIPTEN__
    _cv.view->setShadowingEnabled(false);
#else
    _cv.view->setShadowingEnabled(
        (this->quality_.enabledFeatures & proto::kFeatureShadows) != 0u);
#endif
    if (_cv.camera)
      this->ApplyExposureToCamera(_cv.camera, this->quality_.exposureEv);
  }
  if (_cv.isViewport && _cv.view->isShadowingEnabled() && _cv.camera)
    this->FitDirectionalShadowsForCamera(*_cv.camera);

  _cv.view->setRenderTarget(_cv.colorTarget.target);
  _cv.view->setViewport({0, 0, _cv.width, _cv.height});
  const uint32_t effMask =
      _cv.isViewport ? _cv.visibilityMask : (_cv.visibilityMask & ~0x1u);
  _cv.view->setVisibleLayers(0xff, this->MaskToColorLayers(effMask));

  filament::Skybox *prevSky = nullptr;
  const bool swappedSky =
      (_cv.hasCustomBgColor && _cv.customSkybox && this->scene_);
  if (swappedSky)
  {
    prevSky = this->scene_->getSkybox();
    this->scene_->setSkybox(_cv.customSkybox);
  }

  filament::Renderer::ClearOptions clear;
  if (_cv.hasCustomBgColor)
  {
    clear.clearColor = {_cv.customBgColor[0], _cv.customBgColor[1],
                        _cv.customBgColor[2], 1.0};
  }
  else
  {
    clear.clearColor = {this->bgColor_[0], this->bgColor_[1],
                        this->bgColor_[2], 1.0};
  }
  clear.clear = true;
  clear.discard = true;
  this->renderer_->setClearOptions(clear);

  if (this->inFrame_)
    this->renderer_->render(_cv.view);
  else
    this->renderer_->renderStandaloneView(_cv.view);

  if (swappedSky)
    this->scene_->setSkybox(prevSky);
}

void FilamentSceneEngine::RenderWideAngleView(FilamentCameraView &_cv)
{
  if (!this->renderer_ || !_cv.wideAngle || !_cv.colorTarget.target)
    return;
  auto &wa = *_cv.wideAngle;
  if (!wa.remapView || !wa.remapMatInst)
    return;

  const uint32_t effMask = _cv.visibilityMask & ~0x1u;
  const uint8_t layers = this->MaskToColorLayers(effMask);
  filament::Skybox *prevSky = nullptr;
  const bool swappedSky =
      (_cv.hasCustomBgColor && _cv.customSkybox && this->scene_);
  if (swappedSky)
  {
    prevSky = this->scene_->getSkybox();
    this->scene_->setSkybox(_cv.customSkybox);
  }

  filament::Renderer::ClearOptions faceClear;
  if (_cv.hasCustomBgColor)
  {
    faceClear.clearColor = {_cv.customBgColor[0], _cv.customBgColor[1],
                            _cv.customBgColor[2], 1.0};
  }
  else
  {
    faceClear.clearColor = {this->bgColor_[0], this->bgColor_[1],
                            this->bgColor_[2], 1.0};
  }
  faceClear.clear = true;
  faceClear.discard = true;

  // Skip the back face (+Z) when cutoff angle cannot reach beyond ~129 deg.
  const bool needBackFace = (wa.lens.cutoffAngle > 2.25) || (_cv.hfov > 4.5);
  const bool needSideFaces = (wa.lens.cutoffAngle > 0.78) || (_cv.hfov > 1.56);

  for (int i = 0; i < 6; ++i)
  {
    if (i == 1 && !needBackFace)
      continue;
    if (i >= 2 && !needSideFaces)
      continue;
    if (!wa.faceViews[i] || !wa.faceTargets[i].target)
      continue;
    wa.faceViews[i]->setPostProcessingEnabled(true);
    wa.faceViews[i]->setColorGrading(this->colorGrading_);
    this->ApplySensorAntiAliasing(wa.faceViews[i], _cv.antiAliasing);
#ifdef __EMSCRIPTEN__
    wa.faceViews[i]->setShadowingEnabled(false);
#else
    wa.faceViews[i]->setShadowingEnabled(
        (this->quality_.enabledFeatures & proto::kFeatureShadows) != 0u);
#endif
    if (wa.faceCameras[i])
      this->ApplyExposureToCamera(wa.faceCameras[i], this->quality_.exposureEv);

    wa.faceViews[i]->setRenderTarget(wa.faceTargets[i].target);
    wa.faceViews[i]->setViewport({0, 0, wa.envSize, wa.envSize});
    wa.faceViews[i]->setVisibleLayers(0xff, layers);
    this->renderer_->setClearOptions(faceClear);

    if (this->inFrame_)
      this->renderer_->render(wa.faceViews[i]);
    else
      this->renderer_->renderStandaloneView(wa.faceViews[i]);
  }

  if (swappedSky)
    this->scene_->setSkybox(prevSky);

  // Fullscreen lens projection remap pass into _cv.colorTarget
  wa.remapView->setRenderTarget(_cv.colorTarget.target);
  wa.remapView->setViewport({0, 0, _cv.width, _cv.height});
  filament::Renderer::ClearOptions remapClear;
  remapClear.clearColor = {0.0, 0.0, 0.0, 1.0};
  remapClear.clear = true;
  remapClear.discard = true;
  this->renderer_->setClearOptions(remapClear);
  if (this->inFrame_)
    this->renderer_->render(wa.remapView);
  else
    this->renderer_->renderStandaloneView(wa.remapView);
}

void FilamentSceneEngine::RenderColorViewToSwapChain(FilamentCameraView &_cv)
{
  if (!this->renderer_ || !_cv.view)
    return;

  if (_cv.isViewport && _cv.view->isShadowingEnabled() && _cv.camera)
    this->FitDirectionalShadowsForCamera(*_cv.camera);

  _cv.view->setRenderTarget(nullptr);
  _cv.view->setViewport({0, 0, _cv.width, _cv.height});
  _cv.view->setVisibleLayers(0xff, this->MaskToColorLayers(_cv.visibilityMask));

  filament::Renderer::ClearOptions clear;
  clear.clearColor = {this->bgColor_[0], this->bgColor_[1],
                      this->bgColor_[2], 1.0};
  clear.clear = true;
  clear.discard = true;
  this->renderer_->setClearOptions(clear);

  if (this->inFrame_)
    this->renderer_->render(_cv.view);
  else
    this->renderer_->renderStandaloneView(_cv.view);
}

void FilamentSceneEngine::RenderDepthView(
    FilamentCameraView &_cv,
    double _nearClip,
    double _farClip,
    const std::vector<FilamentVisualHandle *> &_visuals)
{
  if (!this->renderer_ || !_cv.view || !_cv.depthTarget.target || !_cv.camera)
    return;

  auto *depthMat = this->GetDepthMaterialInstance();
  if (!depthMat)
    return;

  // Render AND cull with slightly widened near/far so objects strictly inside
  // [0.1*near, near) rasterize cleanly and clamp to -inf (matching Gazebo),
  // while preserving ortho and custom projection matrices.
  const double renderNear = std::max(1e-3, _nearClip * 0.1);
  const double renderFar = std::max(renderNear + 0.1, _farClip * 1.1);
  this->ApplyCameraProjection(_cv, renderNear, renderFar);

  auto &rm = this->engine_->getRenderableManager();
  for (auto *vis : _visuals)
  {
    if (!vis || !vis->inScene)
      continue;
    for (auto &slot : vis->primSlots)
    {
      if (rm.hasComponent(slot.entity))
        rm.setMaterialInstanceAt(rm.getInstance(slot.entity), slot.primitiveIndex,
                                 depthMat);
    }
  }

  const bool prevShadow = _cv.view->isShadowingEnabled();
  const bool prevPost = _cv.view->isPostProcessingEnabled();
  const auto prevAa = _cv.view->getAntiAliasing();
  const auto prevMsaa = _cv.view->getMultiSampleAntiAliasingOptions();
  _cv.view->setShadowingEnabled(false);
  _cv.view->setPostProcessingEnabled(false);
  _cv.view->setAntiAliasing(filament::View::AntiAliasing::NONE);
  {
    filament::View::MultiSampleAntiAliasingOptions noMsaa{};
    noMsaa.enabled = false;
    _cv.view->setMultiSampleAntiAliasingOptions(noMsaa);
  }
  _cv.view->setRenderTarget(_cv.depthTarget.target);
  _cv.view->setViewport({0, 0, _cv.width, _cv.height});
  const uint32_t effMask =
      _cv.isViewport ? _cv.visibilityMask : (_cv.visibilityMask & ~0x1u);
  _cv.view->setVisibleLayers(0xff, this->MaskToSensorLayers(effMask));

  filament::Renderer::ClearOptions clear;
  if (this->packedFloatTargets_)
  {
    // IEEE-754 +inf = 0x7f800000 (little-endian bytes: 0, 0, 128, 127)
    clear.clearColor = {0.0, 0.0, 128.0 / 255.0, 127.0 / 255.0};
  }
  else
  {
    const double inf = std::numeric_limits<double>::infinity();
    clear.clearColor = {inf, inf, inf, 1.0};
  }
  clear.clear = true;
  clear.discard = true;
  this->renderer_->setClearOptions(clear);

  // Temporarily hide GUI-only or masked-out DynamicGeoms (e.g., grids, gizmos,
  // debug markers) so they never contaminate DepthCamera linear depth maps.
  std::vector<::utils::Entity> hiddenDyn;
  for (auto *dg : this->activeDynGeoms_)
  {
    if (dg && dg->inScene && !dg->entity.isNull() &&
        (IsGuiOnlyVisibilityFlags(dg->visibilityFlags) ||
         (dg->visibilityFlags & effMask) == 0u))
    {
      this->scene_->remove(dg->entity);
      hiddenDyn.push_back(dg->entity);
    }
  }

  if (this->inFrame_)
    this->renderer_->render(_cv.view);
  else
    this->renderer_->renderStandaloneView(_cv.view);

  for (const auto e : hiddenDyn)
    this->scene_->addEntity(e);

  _cv.view->setShadowingEnabled(prevShadow);
  _cv.view->setPostProcessingEnabled(prevPost);
  _cv.view->setAntiAliasing(prevAa);
  _cv.view->setMultiSampleAntiAliasingOptions(prevMsaa);
  // Restore original camera projection and materials
  this->ApplyCameraProjection(_cv, _cv.nearClip, _cv.farClip);
  for (auto *vis : _visuals)
  {
    if (!vis || !vis->inScene)
      continue;
    for (auto &slot : vis->primSlots)
    {
      if (slot.currentMat && rm.hasComponent(slot.entity))
        rm.setMaterialInstanceAt(rm.getInstance(slot.entity), slot.primitiveIndex,
                                 slot.currentMat);
    }
  }
}

void FilamentSceneEngine::RenderFlatPassView(
    FilamentCameraView &_cv,
    const std::vector<std::pair<FilamentVisualHandle *, uint32_t>> &_visualColors,
    const filament::math::float4 &_clearColor,
    const std::unordered_map<FilamentVisualHandle *,
                             filament::MaterialInstance *> *_customMats)
{
  if (!this->renderer_ || !_cv.view || !_cv.flatTarget.target)
    return;

  auto &rm = this->engine_->getRenderableManager();
  for (const auto &[vis, rgb24] : _visualColors)
  {
    if (!vis || !vis->inScene)
      continue;
    filament::MaterialInstance *mi = nullptr;
    if (_customMats)
    {
      if (auto it = _customMats->find(vis); it != _customMats->end())
        mi = it->second;
    }
    if (!mi)
      mi = this->GetFlatMaterialInstance(rgb24);
    if (!mi)
      continue;
    for (auto &slot : vis->primSlots)
    {
      if (rm.hasComponent(slot.entity))
        rm.setMaterialInstanceAt(rm.getInstance(slot.entity), slot.primitiveIndex,
                                 mi);
    }
  }

  const bool prevShadow = _cv.view->isShadowingEnabled();
  const bool prevPost = _cv.view->isPostProcessingEnabled();
  const auto prevAa = _cv.view->getAntiAliasing();
  const auto prevMsaa = _cv.view->getMultiSampleAntiAliasingOptions();
  _cv.view->setShadowingEnabled(false);
  _cv.view->setPostProcessingEnabled(false);
  _cv.view->setAntiAliasing(filament::View::AntiAliasing::NONE);
  {
    filament::View::MultiSampleAntiAliasingOptions noMsaa{};
    noMsaa.enabled = false;
    _cv.view->setMultiSampleAntiAliasingOptions(noMsaa);
  }
  _cv.view->setRenderTarget(_cv.flatTarget.target);
  _cv.view->setViewport({0, 0, _cv.width, _cv.height});
  const uint32_t effMask =
      _cv.isViewport ? _cv.visibilityMask : (_cv.visibilityMask & ~0x1u);
  _cv.view->setVisibleLayers(0xff, this->MaskToSensorLayers(effMask));

  filament::Renderer::ClearOptions clear;
  clear.clearColor = {_clearColor.x, _clearColor.y, _clearColor.z, _clearColor.w};
  clear.clear = true;
  clear.discard = true;
  this->renderer_->setClearOptions(clear);

  // Temporarily hide GUI-only or masked-out DynamicGeoms so overlays never
  // contaminate Thermal/Segmentation/BoundingBox ID passes.
  std::vector<::utils::Entity> hiddenDyn;
  for (auto *dg : this->activeDynGeoms_)
  {
    if (dg && dg->inScene && !dg->entity.isNull() &&
        (IsGuiOnlyVisibilityFlags(dg->visibilityFlags) ||
         (dg->visibilityFlags & effMask) == 0u))
    {
      this->scene_->remove(dg->entity);
      hiddenDyn.push_back(dg->entity);
    }
  }

  if (this->inFrame_)
    this->renderer_->render(_cv.view);
  else
    this->renderer_->renderStandaloneView(_cv.view);

  for (const auto e : hiddenDyn)
    this->scene_->addEntity(e);

  _cv.view->setShadowingEnabled(prevShadow);
  _cv.view->setPostProcessingEnabled(prevPost);
  _cv.view->setAntiAliasing(prevAa);
  _cv.view->setMultiSampleAntiAliasingOptions(prevMsaa);
  for (const auto &[vis, rgb24] : _visualColors)
  {
    if (!vis || !vis->inScene)
      continue;
    for (auto &slot : vis->primSlots)
    {
      if (slot.currentMat && rm.hasComponent(slot.entity))
        rm.setMaterialInstanceAt(rm.getInstance(slot.entity), slot.primitiveIndex,
                                 slot.currentMat);
    }
  }
}

}  // namespace gz::ext_render::filament_server
