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
#include "BvhRaytracer.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <unordered_map>

namespace fs = std::filesystem;

namespace gz::ext_render::filament_server
{

namespace
{

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 6.28318530717958647692f;
constexpr uint32_t kSahBins = 8u;
constexpr uint32_t kMaxLeafPrims = 4u;

inline BvhVec3 SafeInvDir(const BvhVec3 &_d)
{
  constexpr float kEps = 1e-12f;
  return {
      (std::abs(_d.x) > kEps) ? (1.0f / _d.x) : ((_d.x >= 0.0f) ? 1e12f : -1e12f),
      (std::abs(_d.y) > kEps) ? (1.0f / _d.y) : ((_d.y >= 0.0f) ? 1e12f : -1e12f),
      (std::abs(_d.z) > kEps) ? (1.0f / _d.z) : ((_d.z >= 0.0f) ? 1e12f : -1e12f)};
}

struct SahBin
{
  BvhAabb bounds;
  uint32_t count = 0;
};

// Generic 8-bin SAH BVH builder over an indexed array of items with bounds+centroid.
template <typename ItemT, typename BoundsFn, typename CentroidFn>
void BuildSahBvh(
    std::vector<ItemT> &_items,
    std::vector<BvhNode> &_nodes,
    const BoundsFn &_getBounds,
    const CentroidFn &_getCentroid)
{
  _nodes.clear();
  if (_items.empty())
    return;

  const uint32_t n = static_cast<uint32_t>(_items.size());
  std::vector<BvhAabb> itemBounds(n);
  std::vector<BvhVec3> itemCentroids(n);
  for (uint32_t i = 0; i < n; ++i)
  {
    itemBounds[i] = _getBounds(_items[i]);
    itemCentroids[i] = _getCentroid(itemBounds[i]);
  }

  _nodes.reserve(n * 2u);
  BvhNode root;
  root.leftFirst = 0u;
  root.count = n;
  _nodes.push_back(root);

  auto computeNodeBounds = [&](uint32_t _nodeIdx) {
    auto &node = _nodes[_nodeIdx];
    BvhAabb box;
    for (uint32_t i = 0; i < node.count; ++i)
      box.Expand(itemBounds[node.leftFirst + i]);
    node.bmin = box.bmin;
    node.bmax = box.bmax;
  };

  computeNodeBounds(0u);

  std::vector<uint32_t> workStack;
  workStack.reserve(64);
  workStack.push_back(0u);

  while (!workStack.empty())
  {
    const uint32_t nodeIdx = workStack.back();
    workStack.pop_back();

    const uint32_t first = _nodes[nodeIdx].leftFirst;
    const uint32_t count = _nodes[nodeIdx].count;
    if (count <= kMaxLeafPrims)
      continue;

    BvhAabb centroidBox;
    for (uint32_t i = 0; i < count; ++i)
      centroidBox.Expand(itemCentroids[first + i]);

    const BvhAabb parentBox{_nodes[nodeIdx].bmin, _nodes[nodeIdx].bmax};
    const float parentArea = parentBox.SurfaceArea();
    float bestCost = static_cast<float>(count) * parentArea;
    int bestAxis = -1;
    float bestSplitPos = 0.0f;

    for (int axis = 0; axis < 3; ++axis)
    {
      const float cMin = centroidBox.bmin[axis];
      const float cMax = centroidBox.bmax[axis];
      const float extent = cMax - cMin;
      if (extent <= 1e-6f)
        continue;

      SahBin bins[kSahBins];
      const float scale = static_cast<float>(kSahBins) / extent;
      for (uint32_t i = 0; i < count; ++i)
      {
        const uint32_t idx = first + i;
        int b = static_cast<int>((itemCentroids[idx][axis] - cMin) * scale);
        b = std::clamp(b, 0, static_cast<int>(kSahBins) - 1);
        bins[b].count += 1;
        bins[b].bounds.Expand(itemBounds[idx]);
      }

      float leftArea[kSahBins - 1];
      uint32_t leftCount[kSahBins - 1];
      BvhAabb runBox;
      uint32_t runCount = 0;
      for (uint32_t i = 0; i < kSahBins - 1; ++i)
      {
        runCount += bins[i].count;
        runBox.Expand(bins[i].bounds);
        leftCount[i] = runCount;
        leftArea[i] = runBox.SurfaceArea();
      }

      runBox = BvhAabb{};
      runCount = 0;
      for (int i = static_cast<int>(kSahBins) - 2; i >= 0; --i)
      {
        runCount += bins[i + 1].count;
        runBox.Expand(bins[i + 1].bounds);
        if (leftCount[i] == 0 || runCount == 0)
          continue;
        const float cost =
            0.25f * parentArea +
            static_cast<float>(leftCount[i]) * leftArea[i] +
            static_cast<float>(runCount) * runBox.SurfaceArea();
        if (cost < bestCost)
        {
          bestCost = cost;
          bestAxis = axis;
          bestSplitPos =
              cMin + (static_cast<float>(i + 1) / static_cast<float>(kSahBins)) * extent;
        }
      }
    }

    uint32_t mid = first;
    if (bestAxis < 0)
    {
      // Fallback: median split on longest centroid axis if leaf is still large
      if (count <= 8u)
        continue;
      const BvhVec3 ext = centroidBox.bmax - centroidBox.bmin;
      bestAxis = (ext.y > ext.x) ? ((ext.z > ext.y) ? 2 : 1)
                                 : ((ext.z > ext.x) ? 2 : 0);
      if (ext[bestAxis] <= 1e-6f)
        continue;
      mid = first + count / 2u;
      std::vector<uint32_t> order(count);
      std::iota(order.begin(), order.end(), first);
      std::nth_element(
          order.begin(), order.begin() + (count / 2u), order.end(),
          [&](uint32_t _a, uint32_t _b) {
            return itemCentroids[_a][bestAxis] < itemCentroids[_b][bestAxis];
          });
      std::vector<ItemT> tmpItems(count);
      std::vector<BvhAabb> tmpBounds(count);
      std::vector<BvhVec3> tmpCents(count);
      for (uint32_t i = 0; i < count; ++i)
      {
        tmpItems[i] = std::move(_items[order[i]]);
        tmpBounds[i] = itemBounds[order[i]];
        tmpCents[i] = itemCentroids[order[i]];
      }
      for (uint32_t i = 0; i < count; ++i)
      {
        _items[first + i] = std::move(tmpItems[i]);
        itemBounds[first + i] = tmpBounds[i];
        itemCentroids[first + i] = tmpCents[i];
      }
    }
    else
    {
      uint32_t i = first;
      uint32_t j = first + count - 1u;
      while (i <= j)
      {
        if (itemCentroids[i][bestAxis] < bestSplitPos)
        {
          ++i;
        }
        else
        {
          std::swap(_items[i], _items[j]);
          std::swap(itemBounds[i], itemBounds[j]);
          std::swap(itemCentroids[i], itemCentroids[j]);
          if (j == 0)
            break;
          --j;
        }
      }
      mid = i;
      if (mid == first || mid == first + count)
        mid = first + count / 2u;
    }

    const uint32_t leftCount = mid - first;
    const uint32_t rightCount = count - leftCount;
    if (leftCount == 0 || rightCount == 0)
      continue;

    const uint32_t leftIdx = static_cast<uint32_t>(_nodes.size());
    const uint32_t rightIdx = leftIdx + 1u;
    _nodes.emplace_back();
    _nodes.emplace_back();

    _nodes[leftIdx].leftFirst = first;
    _nodes[leftIdx].count = leftCount;
    _nodes[rightIdx].leftFirst = mid;
    _nodes[rightIdx].count = rightCount;

    _nodes[nodeIdx].leftFirst = leftIdx;
    _nodes[nodeIdx].count = 0u;

    computeNodeBounds(leftIdx);
    computeNodeBounds(rightIdx);

    workStack.push_back(rightIdx);
    workStack.push_back(leftIdx);
  }
}

// ===========================================================================
// Minimal self-contained JSON parser + glTF 2.0 triangle extractor
// ===========================================================================

struct JsonVal
{
  enum Type { Null, Bool, Num, Str, Arr, Obj } type = Null;
  double num = 0.0;
  std::string str;
  std::vector<JsonVal> arr;
  std::unordered_map<std::string, JsonVal> obj;

  const JsonVal *Get(const std::string &_k) const
  {
    if (type != Obj)
      return nullptr;
    auto it = obj.find(_k);
    return (it == obj.end()) ? nullptr : &it->second;
  }

  int AsInt(int _def = -1) const
  {
    return (type == Num) ? static_cast<int>(std::llround(num)) : _def;
  }

  double AsDouble(double _def = 0.0) const
  {
    return (type == Num) ? num : _def;
  }
};

class MiniJsonParser
{
 public:
  MiniJsonParser(const char *_s, size_t _len) : s_(_s), len_(_len) {}

  bool Parse(JsonVal &_out)
  {
    this->SkipWs();
    return this->ParseValue(_out);
  }

 private:
  void SkipWs()
  {
    while (pos_ < len_)
    {
      const char c = s_[pos_];
      if (c == ' ' || c == '\t' || c == '\r' || c == '\n')
        ++pos_;
      else
        break;
    }
  }

  bool ParseValue(JsonVal &_out)
  {
    this->SkipWs();
    if (pos_ >= len_)
      return false;
    const char c = s_[pos_];
    if (c == '{')
      return this->ParseObject(_out);
    if (c == '[')
      return this->ParseArray(_out);
    if (c == '"')
    {
      _out.type = JsonVal::Str;
      return this->ParseString(_out.str);
    }
    if (c == 't' && pos_ + 4 <= len_ && std::memcmp(s_ + pos_, "true", 4) == 0)
    {
      pos_ += 4;
      _out.type = JsonVal::Bool;
      _out.num = 1.0;
      return true;
    }
    if (c == 'f' && pos_ + 5 <= len_ && std::memcmp(s_ + pos_, "false", 5) == 0)
    {
      pos_ += 5;
      _out.type = JsonVal::Bool;
      _out.num = 0.0;
      return true;
    }
    if (c == 'n' && pos_ + 4 <= len_ && std::memcmp(s_ + pos_, "null", 4) == 0)
    {
      pos_ += 4;
      _out.type = JsonVal::Null;
      return true;
    }
    if (c == '-' || (c >= '0' && c <= '9'))
      return this->ParseNumber(_out);
    return false;
  }

  bool ParseString(std::string &_out)
  {
    if (pos_ >= len_ || s_[pos_] != '"')
      return false;
    ++pos_;
    _out.clear();
    while (pos_ < len_)
    {
      const char c = s_[pos_++];
      if (c == '"')
        return true;
      if (c == '\\' && pos_ < len_)
      {
        const char e = s_[pos_++];
        switch (e)
        {
          case '"': case '\\': case '/': _out.push_back(e); break;
          case 'b': _out.push_back('\b'); break;
          case 'f': _out.push_back('\f'); break;
          case 'n': _out.push_back('\n'); break;
          case 'r': _out.push_back('\r'); break;
          case 't': _out.push_back('\t'); break;
          case 'u':
            if (pos_ + 4 <= len_)
              pos_ += 4;
            _out.push_back('?');
            break;
          default: _out.push_back(e); break;
        }
      }
      else
      {
        _out.push_back(c);
      }
    }
    return false;
  }

  bool ParseNumber(JsonVal &_out)
  {
    const size_t start = pos_;
    if (s_[pos_] == '-')
      ++pos_;
    while (pos_ < len_ && s_[pos_] >= '0' && s_[pos_] <= '9')
      ++pos_;
    if (pos_ < len_ && s_[pos_] == '.')
    {
      ++pos_;
      while (pos_ < len_ && s_[pos_] >= '0' && s_[pos_] <= '9')
        ++pos_;
    }
    if (pos_ < len_ && (s_[pos_] == 'e' || s_[pos_] == 'E'))
    {
      ++pos_;
      if (pos_ < len_ && (s_[pos_] == '+' || s_[pos_] == '-'))
        ++pos_;
      while (pos_ < len_ && s_[pos_] >= '0' && s_[pos_] <= '9')
        ++pos_;
    }
    std::string tok(s_ + start, pos_ - start);
    char *endp = nullptr;
    _out.type = JsonVal::Num;
    _out.num = std::strtod(tok.c_str(), &endp);
    return endp && endp != tok.c_str();
  }

  bool ParseArray(JsonVal &_out)
  {
    ++pos_;  // '['
    _out.type = JsonVal::Arr;
    this->SkipWs();
    if (pos_ < len_ && s_[pos_] == ']')
    {
      ++pos_;
      return true;
    }
    while (pos_ < len_)
    {
      JsonVal v;
      if (!this->ParseValue(v))
        return false;
      _out.arr.push_back(std::move(v));
      this->SkipWs();
      if (pos_ < len_ && s_[pos_] == ',')
      {
        ++pos_;
        continue;
      }
      if (pos_ < len_ && s_[pos_] == ']')
      {
        ++pos_;
        return true;
      }
      return false;
    }
    return false;
  }

  bool ParseObject(JsonVal &_out)
  {
    ++pos_;  // '{'
    _out.type = JsonVal::Obj;
    this->SkipWs();
    if (pos_ < len_ && s_[pos_] == '}')
    {
      ++pos_;
      return true;
    }
    while (pos_ < len_)
    {
      this->SkipWs();
      std::string k;
      if (!this->ParseString(k))
        return false;
      this->SkipWs();
      if (pos_ >= len_ || s_[pos_] != ':')
        return false;
      ++pos_;
      JsonVal v;
      if (!this->ParseValue(v))
        return false;
      _out.obj[std::move(k)] = std::move(v);
      this->SkipWs();
      if (pos_ < len_ && s_[pos_] == ',')
      {
        ++pos_;
        continue;
      }
      if (pos_ < len_ && s_[pos_] == '}')
      {
        ++pos_;
        return true;
      }
      return false;
    }
    return false;
  }

  const char *s_ = nullptr;
  size_t len_ = 0;
  size_t pos_ = 0;
};

bool DecodeBase64(const std::string &_in, std::vector<uint8_t> &_out)
{
  static const std::array<int8_t, 256> kTable = [] {
    std::array<int8_t, 256> t;
    t.fill(-1);
    const char *chars =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for (int i = 0; i < 64; ++i)
      t[static_cast<uint8_t>(chars[i])] = static_cast<int8_t>(i);
    return t;
  }();

  _out.clear();
  _out.reserve((_in.size() * 3u) / 4u);
  uint32_t val = 0;
  int valb = -8;
  for (unsigned char c : _in)
  {
    if (c == '=')
      break;
    const int8_t d = kTable[c];
    if (d < 0)
      continue;
    val = (val << 6) + static_cast<uint32_t>(d);
    valb += 6;
    if (valb >= 0)
    {
      _out.push_back(static_cast<uint8_t>((val >> valb) & 0xFFu));
      valb -= 8;
    }
  }
  return !_out.empty();
}

std::string DecodePercentUri(const std::string &_uri)
{
  auto hex = [](char _c) -> int {
    if (_c >= '0' && _c <= '9') return _c - '0';
    if (_c >= 'a' && _c <= 'f') return _c - 'a' + 10;
    if (_c >= 'A' && _c <= 'F') return _c - 'A' + 10;
    return -1;
  };
  std::string out;
  out.reserve(_uri.size());
  for (size_t i = 0; i < _uri.size(); ++i)
  {
    if (_uri[i] == '%' && i + 2 < _uri.size())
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

gz::math::Matrix4d NodeLocalMatrix(const JsonVal &_node)
{
  if (const auto *mat = _node.Get("matrix");
      mat && mat->type == JsonVal::Arr && mat->arr.size() == 16)
  {
    // glTF matrix is column-major; gz::math::Matrix4d is row-major (r, c)
    gz::math::Matrix4d m = gz::math::Matrix4d::Identity;
    for (int c = 0; c < 4; ++c)
      for (int r = 0; r < 4; ++r)
        m(r, c) = mat->arr[c * 4 + r].AsDouble(r == c ? 1.0 : 0.0);
    return m;
  }

  gz::math::Vector3d t(0, 0, 0);
  gz::math::Quaterniond q = gz::math::Quaterniond::Identity;
  gz::math::Vector3d s(1, 1, 1);

  if (const auto *tv = _node.Get("translation");
      tv && tv->type == JsonVal::Arr && tv->arr.size() >= 3)
  {
    t.Set(tv->arr[0].AsDouble(), tv->arr[1].AsDouble(), tv->arr[2].AsDouble());
  }
  if (const auto *rv = _node.Get("rotation");
      rv && rv->type == JsonVal::Arr && rv->arr.size() >= 4)
  {
    // glTF quaternion is [x, y, z, w]
    q.Set(rv->arr[3].AsDouble(1.0), rv->arr[0].AsDouble(),
          rv->arr[1].AsDouble(), rv->arr[2].AsDouble());
    q.Normalize();
  }
  if (const auto *sv = _node.Get("scale");
      sv && sv->type == JsonVal::Arr && sv->arr.size() >= 3)
  {
    s.Set(sv->arr[0].AsDouble(1.0), sv->arr[1].AsDouble(1.0),
          sv->arr[2].AsDouble(1.0));
  }

  gz::math::Matrix4d m(q);
  for (int r = 0; r < 3; ++r)
  {
    m(r, 0) *= s.X();
    m(r, 1) *= s.Y();
    m(r, 2) *= s.Z();
  }
  m(0, 3) = t.X();
  m(1, 3) = t.Y();
  m(2, 3) = t.Z();
  return m;
}

}  // namespace

// ===========================================================================
// Procedural Gazebo Unit Primitive Meshes
// ===========================================================================

CpuMeshData MakeUnitBoxMesh()
{
  CpuMeshData m;
  struct Face
  {
    BvhVec3 n;
    BvhVec3 v[4];
  };
  constexpr float h = 0.5f;
  const Face faces[6] = {
      {{1, 0, 0}, {{h, -h, -h}, {h, h, -h}, {h, h, h}, {h, -h, h}}},
      {{-1, 0, 0}, {{-h, h, -h}, {-h, -h, -h}, {-h, -h, h}, {-h, h, h}}},
      {{0, 1, 0}, {{h, h, -h}, {-h, h, -h}, {-h, h, h}, {h, h, h}}},
      {{0, -1, 0}, {{-h, -h, -h}, {h, -h, -h}, {h, -h, h}, {-h, -h, h}}},
      {{0, 0, 1}, {{-h, -h, h}, {h, -h, h}, {h, h, h}, {-h, h, h}}},
      {{0, 0, -1}, {{-h, h, -h}, {h, h, -h}, {h, -h, -h}, {-h, -h, -h}}},
  };
  const float uvs[4][2] = {{0, 1}, {1, 1}, {1, 0}, {0, 0}};
  for (const auto &f : faces)
  {
    const uint32_t base = static_cast<uint32_t>(m.positions.size());
    for (int i = 0; i < 4; ++i)
    {
      m.positions.push_back(f.v[i]);
      m.normals.push_back(f.n);
      m.uvs.push_back(uvs[i][0]);
      m.uvs.push_back(uvs[i][1]);
    }
    m.indices.push_back(base + 0);
    m.indices.push_back(base + 1);
    m.indices.push_back(base + 2);
    m.indices.push_back(base + 0);
    m.indices.push_back(base + 2);
    m.indices.push_back(base + 3);
  }
  return m;
}

CpuMeshData MakeUnitSphereMesh(uint32_t _rings, uint32_t _sectors)
{
  CpuMeshData m;
  constexpr float r = 0.5f;
  for (uint32_t i = 0; i <= _rings; ++i)
  {
    const float v = static_cast<float>(i) / static_cast<float>(_rings);
    const float phi = v * kPi;  // 0 (+Z) to pi (-Z)
    const float sp = std::sin(phi);
    const float cp = std::cos(phi);
    for (uint32_t j = 0; j <= _sectors; ++j)
    {
      const float u = static_cast<float>(j) / static_cast<float>(_sectors);
      const float theta = u * kTwoPi;
      const BvhVec3 n{sp * std::cos(theta), sp * std::sin(theta), cp};
      m.positions.push_back(n * r);
      m.normals.push_back(n);
      m.uvs.push_back(u);
      m.uvs.push_back(v);
    }
  }
  const uint32_t stride = _sectors + 1u;
  for (uint32_t i = 0; i < _rings; ++i)
  {
    for (uint32_t j = 0; j < _sectors; ++j)
    {
      const uint32_t a = i * stride + j;
      const uint32_t b = a + stride;
      m.indices.push_back(a);
      m.indices.push_back(b);
      m.indices.push_back(a + 1u);
      m.indices.push_back(a + 1u);
      m.indices.push_back(b);
      m.indices.push_back(b + 1u);
    }
  }
  return m;
}

CpuMeshData MakeUnitCylinderMesh(uint32_t _sectors)
{
  CpuMeshData m;
  constexpr float r = 0.5f;
  constexpr float hz = 0.5f;

  // Side wall
  const uint32_t sideBase = 0;
  for (uint32_t i = 0; i <= _sectors; ++i)
  {
    const float u = static_cast<float>(i) / static_cast<float>(_sectors);
    const float a = u * kTwoPi;
    const float ca = std::cos(a);
    const float sa = std::sin(a);
    m.positions.push_back({r * ca, r * sa, -hz});
    m.normals.push_back({ca, sa, 0.0f});
    m.uvs.push_back(u);
    m.uvs.push_back(1.0f);

    m.positions.push_back({r * ca, r * sa, hz});
    m.normals.push_back({ca, sa, 0.0f});
    m.uvs.push_back(u);
    m.uvs.push_back(0.0f);
  }
  for (uint32_t i = 0; i < _sectors; ++i)
  {
    const uint32_t k = sideBase + i * 2u;
    m.indices.push_back(k);
    m.indices.push_back(k + 2u);
    m.indices.push_back(k + 1u);
    m.indices.push_back(k + 1u);
    m.indices.push_back(k + 2u);
    m.indices.push_back(k + 3u);
  }

  // Top cap (+Z)
  const uint32_t topCenter = static_cast<uint32_t>(m.positions.size());
  m.positions.push_back({0, 0, hz});
  m.normals.push_back({0, 0, 1});
  m.uvs.push_back(0.5f);
  m.uvs.push_back(0.5f);
  for (uint32_t i = 0; i <= _sectors; ++i)
  {
    const float a = (static_cast<float>(i) / static_cast<float>(_sectors)) * kTwoPi;
    const float ca = std::cos(a);
    const float sa = std::sin(a);
    m.positions.push_back({r * ca, r * sa, hz});
    m.normals.push_back({0, 0, 1});
    m.uvs.push_back(0.5f + 0.5f * ca);
    m.uvs.push_back(0.5f - 0.5f * sa);
  }
  for (uint32_t i = 0; i < _sectors; ++i)
  {
    m.indices.push_back(topCenter);
    m.indices.push_back(topCenter + 1u + i);
    m.indices.push_back(topCenter + 2u + i);
  }

  // Bottom cap (-Z)
  const uint32_t botCenter = static_cast<uint32_t>(m.positions.size());
  m.positions.push_back({0, 0, -hz});
  m.normals.push_back({0, 0, -1});
  m.uvs.push_back(0.5f);
  m.uvs.push_back(0.5f);
  for (uint32_t i = 0; i <= _sectors; ++i)
  {
    const float a = (static_cast<float>(i) / static_cast<float>(_sectors)) * kTwoPi;
    const float ca = std::cos(a);
    const float sa = std::sin(a);
    m.positions.push_back({r * ca, r * sa, -hz});
    m.normals.push_back({0, 0, -1});
    m.uvs.push_back(0.5f + 0.5f * ca);
    m.uvs.push_back(0.5f + 0.5f * sa);
  }
  for (uint32_t i = 0; i < _sectors; ++i)
  {
    m.indices.push_back(botCenter);
    m.indices.push_back(botCenter + 2u + i);
    m.indices.push_back(botCenter + 1u + i);
  }

  return m;
}

CpuMeshData MakeUnitConeMesh(uint32_t _sectors)
{
  CpuMeshData m;
  constexpr float r = 0.5f;
  constexpr float hz = 0.5f;
  const float slopeZ = r / (2.0f * hz);

  for (uint32_t i = 0; i <= _sectors; ++i)
  {
    const float u = static_cast<float>(i) / static_cast<float>(_sectors);
    const float a = u * kTwoPi;
    const float ca = std::cos(a);
    const float sa = std::sin(a);
    const BvhVec3 n = Normalize({ca, sa, slopeZ});

    m.positions.push_back({r * ca, r * sa, -hz});
    m.normals.push_back(n);
    m.uvs.push_back(u);
    m.uvs.push_back(1.0f);

    m.positions.push_back({0.0f, 0.0f, hz});
    m.normals.push_back(n);
    m.uvs.push_back(u);
    m.uvs.push_back(0.0f);
  }
  for (uint32_t i = 0; i < _sectors; ++i)
  {
    const uint32_t k = i * 2u;
    m.indices.push_back(k);
    m.indices.push_back(k + 2u);
    m.indices.push_back(k + 1u);
  }

  // Base cap (-Z)
  const uint32_t botCenter = static_cast<uint32_t>(m.positions.size());
  m.positions.push_back({0, 0, -hz});
  m.normals.push_back({0, 0, -1});
  m.uvs.push_back(0.5f);
  m.uvs.push_back(0.5f);
  for (uint32_t i = 0; i <= _sectors; ++i)
  {
    const float a = (static_cast<float>(i) / static_cast<float>(_sectors)) * kTwoPi;
    const float ca = std::cos(a);
    const float sa = std::sin(a);
    m.positions.push_back({r * ca, r * sa, -hz});
    m.normals.push_back({0, 0, -1});
    m.uvs.push_back(0.5f + 0.5f * ca);
    m.uvs.push_back(0.5f + 0.5f * sa);
  }
  for (uint32_t i = 0; i < _sectors; ++i)
  {
    m.indices.push_back(botCenter);
    m.indices.push_back(botCenter + 2u + i);
    m.indices.push_back(botCenter + 1u + i);
  }
  return m;
}

CpuMeshData MakeCapsuleMesh(
    float _radius, float _length, uint32_t _rings, uint32_t _sectors)
{
  CpuMeshData m;
  const float r = std::max(0.001f, _radius);
  const float hl = std::max(0.0f, _length) * 0.5f;
  const uint32_t halfRings = std::max(4u, _rings / 2u);

  // Build latitude rings from +Z pole -> +hl equator -> -hl equator -> -Z pole
  struct RingSpec { float z; float rad; float nz; float nr; float v; };
  std::vector<RingSpec> rings;
  for (uint32_t i = 0; i <= halfRings; ++i)
  {
    const float t = static_cast<float>(i) / static_cast<float>(halfRings);
    const float phi = t * (kPi * 0.5f);
    rings.push_back({hl + r * std::cos(phi), r * std::sin(phi),
                     std::cos(phi), std::sin(phi), t * 0.35f});
  }
  for (uint32_t i = 0; i <= halfRings; ++i)
  {
    const float t = static_cast<float>(i) / static_cast<float>(halfRings);
    const float phi = (kPi * 0.5f) + t * (kPi * 0.5f);
    rings.push_back({-hl + r * std::cos(phi), r * std::sin(phi),
                     std::cos(phi), std::sin(phi), 0.65f + t * 0.35f});
  }

  for (const auto &rg : rings)
  {
    for (uint32_t j = 0; j <= _sectors; ++j)
    {
      const float u = static_cast<float>(j) / static_cast<float>(_sectors);
      const float theta = u * kTwoPi;
      const float ct = std::cos(theta);
      const float st = std::sin(theta);
      m.positions.push_back({rg.rad * ct, rg.rad * st, rg.z});
      m.normals.push_back(Normalize({rg.nr * ct, rg.nr * st, rg.nz}));
      m.uvs.push_back(u);
      m.uvs.push_back(rg.v);
    }
  }
  const uint32_t stride = _sectors + 1u;
  for (size_t i = 0; i + 1 < rings.size(); ++i)
  {
    for (uint32_t j = 0; j < _sectors; ++j)
    {
      const uint32_t a = static_cast<uint32_t>(i) * stride + j;
      const uint32_t b = a + stride;
      m.indices.push_back(a);
      m.indices.push_back(b);
      m.indices.push_back(a + 1u);
      m.indices.push_back(a + 1u);
      m.indices.push_back(b);
      m.indices.push_back(b + 1u);
    }
  }
  return m;
}

CpuMeshData MakeUnitPlaneMesh()
{
  CpuMeshData m;
  constexpr float h = 0.5f;
  m.positions = {{-h, -h, 0}, {h, -h, 0}, {h, h, 0}, {-h, h, 0}};
  m.normals = {{0, 0, 1}, {0, 0, 1}, {0, 0, 1}, {0, 0, 1}};
  m.uvs = {0, 1, 1, 1, 1, 0, 0, 0};
  m.indices = {0, 1, 2, 0, 2, 3};
  return m;
}

// ===========================================================================
// Fast glTF 2.0 (.glb / .gltf) Triangle Extractor
// ===========================================================================

bool ExtractGltfTriangles(
    const std::string &_path,
    std::vector<BvhVec3> &_outPositions,
    std::vector<uint32_t> &_outIndices)
{
  _outPositions.clear();
  _outIndices.clear();

  std::ifstream ifs(_path, std::ios::binary | std::ios::ate);
  if (!ifs)
    return false;
  const std::streamsize fileSize = ifs.tellg();
  if (fileSize <= 0)
    return false;
  ifs.seekg(0, std::ios::beg);
  std::vector<uint8_t> raw(static_cast<size_t>(fileSize));
  if (!ifs.read(reinterpret_cast<char *>(raw.data()), fileSize))
    return false;

  const std::string baseDir = fs::path(_path).parent_path().string();
  return ExtractGltfTrianglesFromMemory(
      raw.data(), raw.size(), nullptr, baseDir, _outPositions, _outIndices);
}

bool ExtractGltfTrianglesFromMemory(
    const uint8_t *_bytes,
    size_t _len,
    const std::unordered_map<std::string, std::vector<uint8_t>> *_externalBuffers,
    const std::string &_baseDir,
    std::vector<BvhVec3> &_outPositions,
    std::vector<uint32_t> &_outIndices)
{
  _outPositions.clear();
  _outIndices.clear();
  if (!_bytes || _len == 0)
    return false;

  const char *jsonPtr = nullptr;
  size_t jsonLen = 0;
  std::vector<uint8_t> glbBin;

  if (_len >= 20u &&
      _bytes[0] == 'g' && _bytes[1] == 'l' && _bytes[2] == 'T' && _bytes[3] == 'F')
  {
    // Binary GLB container
    size_t off = 12u;
    while (off + 8u <= _len)
    {
      uint32_t chunkLen = 0;
      uint32_t chunkType = 0;
      std::memcpy(&chunkLen, _bytes + off, 4);
      std::memcpy(&chunkType, _bytes + off + 4, 4);
      off += 8u;
      if (off + chunkLen > _len)
        break;
      if (chunkType == 0x4E4F534Au && !jsonPtr)  // "JSON"
      {
        jsonPtr = reinterpret_cast<const char *>(_bytes + off);
        jsonLen = chunkLen;
      }
      else if (chunkType == 0x004E4942u && glbBin.empty())  // "BIN\0"
      {
        glbBin.assign(_bytes + off, _bytes + off + chunkLen);
      }
      off += chunkLen;
    }
  }
  else
  {
    jsonPtr = reinterpret_cast<const char *>(_bytes);
    jsonLen = _len;
  }

  if (!jsonPtr || jsonLen == 0)
    return false;

  JsonVal root;
  MiniJsonParser parser(jsonPtr, jsonLen);
  if (!parser.Parse(root) || root.type != JsonVal::Obj)
    return false;

  // Reject Draco-compressed glTF so caller falls back to gz::common::MeshManager
  if (const auto *extReq = root.Get("extensionsRequired");
      extReq && extReq->type == JsonVal::Arr)
  {
    for (const auto &e : extReq->arr)
    {
      if (e.type == JsonVal::Str && e.str == "KHR_draco_mesh_compression")
        return false;
    }
  }

  const auto *buffersVal = root.Get("buffers");
  const auto *viewsVal = root.Get("bufferViews");
  const auto *accessorsVal = root.Get("accessors");
  const auto *meshesVal = root.Get("meshes");
  if (!buffersVal || !viewsVal || !accessorsVal || !meshesVal ||
      buffersVal->type != JsonVal::Arr || viewsVal->type != JsonVal::Arr ||
      accessorsVal->type != JsonVal::Arr || meshesVal->type != JsonVal::Arr)
  {
    return false;
  }

  const fs::path baseDir = _baseDir.empty() ? fs::path{} : fs::path(_baseDir);
  std::vector<std::vector<uint8_t>> buffers(buffersVal->arr.size());
  for (size_t i = 0; i < buffersVal->arr.size(); ++i)
  {
    const auto &b = buffersVal->arr[i];
    const auto *uriVal = b.Get("uri");
    if (!uriVal || uriVal->type != JsonVal::Str || uriVal->str.empty())
    {
      if (i == 0 && !glbBin.empty())
        buffers[i] = glbBin;
    }
    else if (uriVal->str.rfind("data:", 0) == 0)
    {
      const size_t comma = uriVal->str.find(',');
      if (comma != std::string::npos)
        DecodeBase64(uriVal->str.substr(comma + 1), buffers[i]);
    }
    else if (_externalBuffers)
    {
      auto eit = _externalBuffers->find(uriVal->str);
      if (eit == _externalBuffers->end())
        eit = _externalBuffers->find(DecodePercentUri(uriVal->str));
      if (eit != _externalBuffers->end())
        buffers[i] = eit->second;
    }
    else if (!_baseDir.empty())
    {
      const fs::path bp = baseDir / DecodePercentUri(uriVal->str);
      std::ifstream bfs(bp, std::ios::binary | std::ios::ate);
      if (bfs)
      {
        const std::streamsize bsz = bfs.tellg();
        if (bsz > 0)
        {
          bfs.seekg(0, std::ios::beg);
          buffers[i].resize(static_cast<size_t>(bsz));
          bfs.read(reinterpret_cast<char *>(buffers[i].data()), bsz);
        }
      }
    }
  }

  auto emitMesh = [&](int _meshIdx, const gz::math::Matrix4d &_worldTf) {
    if (_meshIdx < 0 || static_cast<size_t>(_meshIdx) >= meshesVal->arr.size())
      return;
    const auto &meshObj = meshesVal->arr[static_cast<size_t>(_meshIdx)];
    const auto *prims = meshObj.Get("primitives");
    if (!prims || prims->type != JsonVal::Arr)
      return;

    const BvhMat4 tf = BvhMat4::FromGz(_worldTf);
    for (const auto &prim : prims->arr)
    {
      const int mode = prim.Get("mode") ? prim.Get("mode")->AsInt(4) : 4;
      if (mode != 4 && mode != 5 && mode != 6)
        continue;  // Only TRIANGLES / TRIANGLE_STRIP / TRIANGLE_FAN
      if (const auto *exts = prim.Get("extensions");
          exts && exts->Get("KHR_draco_mesh_compression"))
      {
        continue;
      }

      const auto *attrs = prim.Get("attributes");
      if (!attrs)
        continue;
      const auto *posAccVal = attrs->Get("POSITION");
      if (!posAccVal)
        continue;
      const int posAccIdx = posAccVal->AsInt(-1);
      if (posAccIdx < 0 ||
          static_cast<size_t>(posAccIdx) >= accessorsVal->arr.size())
        continue;

      const auto &posAcc = accessorsVal->arr[static_cast<size_t>(posAccIdx)];
      const int bvIdx = posAcc.Get("bufferView") ? posAcc.Get("bufferView")->AsInt(-1) : -1;
      const int vCount = posAcc.Get("count") ? posAcc.Get("count")->AsInt(0) : 0;
      const int compType = posAcc.Get("componentType") ? posAcc.Get("componentType")->AsInt(0) : 0;
      if (bvIdx < 0 || static_cast<size_t>(bvIdx) >= viewsVal->arr.size() ||
          vCount <= 0 || compType != 5126)  // GL_FLOAT
        continue;

      const auto &bv = viewsVal->arr[static_cast<size_t>(bvIdx)];
      const int bufIdx = bv.Get("buffer") ? bv.Get("buffer")->AsInt(-1) : -1;
      if (bufIdx < 0 || static_cast<size_t>(bufIdx) >= buffers.size())
        continue;
      const auto &buf = buffers[static_cast<size_t>(bufIdx)];
      const size_t bvOff = static_cast<size_t>(std::max(0, bv.Get("byteOffset") ? bv.Get("byteOffset")->AsInt(0) : 0));
      const size_t accOff = static_cast<size_t>(std::max(0, posAcc.Get("byteOffset") ? posAcc.Get("byteOffset")->AsInt(0) : 0));
      const size_t stride = static_cast<size_t>(std::max(12, bv.Get("byteStride") ? bv.Get("byteStride")->AsInt(12) : 12));
      const size_t baseOff = bvOff + accOff;
      if (baseOff + static_cast<size_t>(vCount - 1) * stride + 12u > buf.size())
        continue;

      const uint32_t vertBase = static_cast<uint32_t>(_outPositions.size());
      _outPositions.reserve(vertBase + static_cast<size_t>(vCount));
      for (int vi = 0; vi < vCount; ++vi)
      {
        float p[3];
        std::memcpy(p, buf.data() + baseOff + static_cast<size_t>(vi) * stride, 12);
        _outPositions.push_back(tf.TransformPoint({p[0], p[1], p[2]}));
      }

      std::vector<uint32_t> rawIdx;
      if (const auto *idxAccVal = prim.Get("indices"))
      {
        const int idxAccIdx = idxAccVal->AsInt(-1);
        if (idxAccIdx >= 0 &&
            static_cast<size_t>(idxAccIdx) < accessorsVal->arr.size())
        {
          const auto &idxAcc = accessorsVal->arr[static_cast<size_t>(idxAccIdx)];
          const int ibvIdx = idxAcc.Get("bufferView") ? idxAcc.Get("bufferView")->AsInt(-1) : -1;
          const int iCount = idxAcc.Get("count") ? idxAcc.Get("count")->AsInt(0) : 0;
          const int iType = idxAcc.Get("componentType") ? idxAcc.Get("componentType")->AsInt(0) : 0;
          if (ibvIdx >= 0 && static_cast<size_t>(ibvIdx) < viewsVal->arr.size() && iCount > 0)
          {
            const auto &ibv = viewsVal->arr[static_cast<size_t>(ibvIdx)];
            const int ibufIdx = ibv.Get("buffer") ? ibv.Get("buffer")->AsInt(-1) : -1;
            if (ibufIdx >= 0 && static_cast<size_t>(ibufIdx) < buffers.size())
            {
              const auto &ibuf = buffers[static_cast<size_t>(ibufIdx)];
              const size_t ibvOff = static_cast<size_t>(std::max(0, ibv.Get("byteOffset") ? ibv.Get("byteOffset")->AsInt(0) : 0));
              const size_t iaccOff = static_cast<size_t>(std::max(0, idxAcc.Get("byteOffset") ? idxAcc.Get("byteOffset")->AsInt(0) : 0));
              const size_t elemSz = (iType == 5121) ? 1u : ((iType == 5123) ? 2u : ((iType == 5125) ? 4u : 0u));
              const size_t istride = static_cast<size_t>(std::max<int>(static_cast<int>(elemSz), ibv.Get("byteStride") ? ibv.Get("byteStride")->AsInt(static_cast<int>(elemSz)) : static_cast<int>(elemSz)));
              const size_t ibase = ibvOff + iaccOff;
              if (elemSz > 0 && ibase + static_cast<size_t>(iCount - 1) * istride + elemSz <= ibuf.size())
              {
                rawIdx.resize(static_cast<size_t>(iCount));
                for (int ii = 0; ii < iCount; ++ii)
                {
                  const uint8_t *ptr = ibuf.data() + ibase + static_cast<size_t>(ii) * istride;
                  uint32_t v = 0;
                  if (iType == 5121) v = ptr[0];
                  else if (iType == 5123) { uint16_t u16 = 0; std::memcpy(&u16, ptr, 2); v = u16; }
                  else if (iType == 5125) { std::memcpy(&v, ptr, 4); }
                  rawIdx[static_cast<size_t>(ii)] = v;
                }
              }
            }
          }
        }
      }
      else
      {
        rawIdx.resize(static_cast<size_t>(vCount));
        std::iota(rawIdx.begin(), rawIdx.end(), 0u);
      }

      if (mode == 4)
      {
        for (size_t k = 0; k + 2 < rawIdx.size(); k += 3)
        {
          if (rawIdx[k] < static_cast<uint32_t>(vCount) &&
              rawIdx[k + 1] < static_cast<uint32_t>(vCount) &&
              rawIdx[k + 2] < static_cast<uint32_t>(vCount))
          {
            _outIndices.push_back(vertBase + rawIdx[k]);
            _outIndices.push_back(vertBase + rawIdx[k + 1]);
            _outIndices.push_back(vertBase + rawIdx[k + 2]);
          }
        }
      }
      else if (mode == 5)
      {
        for (size_t k = 0; k + 2 < rawIdx.size(); ++k)
        {
          const uint32_t i0 = rawIdx[k];
          const uint32_t i1 = rawIdx[(k & 1u) ? (k + 2) : (k + 1)];
          const uint32_t i2 = rawIdx[(k & 1u) ? (k + 1) : (k + 2)];
          if (i0 < static_cast<uint32_t>(vCount) &&
              i1 < static_cast<uint32_t>(vCount) &&
              i2 < static_cast<uint32_t>(vCount))
          {
            _outIndices.push_back(vertBase + i0);
            _outIndices.push_back(vertBase + i1);
            _outIndices.push_back(vertBase + i2);
          }
        }
      }
      else if (mode == 6)
      {
        for (size_t k = 1; k + 1 < rawIdx.size(); ++k)
        {
          if (rawIdx[0] < static_cast<uint32_t>(vCount) &&
              rawIdx[k] < static_cast<uint32_t>(vCount) &&
              rawIdx[k + 1] < static_cast<uint32_t>(vCount))
          {
            _outIndices.push_back(vertBase + rawIdx[0]);
            _outIndices.push_back(vertBase + rawIdx[k]);
            _outIndices.push_back(vertBase + rawIdx[k + 1]);
          }
        }
      }
    }
  };

  const auto *nodesVal = root.Get("nodes");
  if (nodesVal && nodesVal->type == JsonVal::Arr && !nodesVal->arr.empty())
  {
    std::function<void(int, const gz::math::Matrix4d &)> walk =
        [&](int _nid, const gz::math::Matrix4d &_parentTf) {
          if (_nid < 0 || static_cast<size_t>(_nid) >= nodesVal->arr.size())
            return;
          const auto &node = nodesVal->arr[static_cast<size_t>(_nid)];
          const gz::math::Matrix4d world = _parentTf * NodeLocalMatrix(node);
          if (const auto *mi = node.Get("mesh"))
            emitMesh(mi->AsInt(-1), world);
          if (const auto *ch = node.Get("children"); ch && ch->type == JsonVal::Arr)
          {
            for (const auto &c : ch->arr)
              walk(c.AsInt(-1), world);
          }
        };

    const int defaultScene = root.Get("scene") ? root.Get("scene")->AsInt(0) : 0;
    const auto *scenesVal = root.Get("scenes");
    if (scenesVal && scenesVal->type == JsonVal::Arr &&
        defaultScene >= 0 &&
        static_cast<size_t>(defaultScene) < scenesVal->arr.size())
    {
      const auto &sc = scenesVal->arr[static_cast<size_t>(defaultScene)];
      if (const auto *rnodes = sc.Get("nodes"); rnodes && rnodes->type == JsonVal::Arr)
      {
        for (const auto &rn : rnodes->arr)
          walk(rn.AsInt(-1), gz::math::Matrix4d::Identity);
      }
    }
    else
    {
      for (size_t i = 0; i < nodesVal->arr.size(); ++i)
        walk(static_cast<int>(i), gz::math::Matrix4d::Identity);
    }
  }
  else
  {
    for (size_t i = 0; i < meshesVal->arr.size(); ++i)
      emitMesh(static_cast<int>(i), gz::math::Matrix4d::Identity);
  }

  return !_outIndices.empty();
}

// ===========================================================================
// MeshBlas
// ===========================================================================

void MeshBlas::Build(
    const std::vector<BvhVec3> &_positions,
    const std::vector<uint32_t> &_indices)
{
  std::vector<BvhTriangle> raw;
  raw.reserve(_indices.size() / 3u);
  const size_t nv = _positions.size();
  for (size_t i = 0; i + 2 < _indices.size(); i += 3)
  {
    const uint32_t i0 = _indices[i];
    const uint32_t i1 = _indices[i + 1];
    const uint32_t i2 = _indices[i + 2];
    if (i0 >= nv || i1 >= nv || i2 >= nv)
      continue;
    BvhTriangle t;
    t.v0 = _positions[i0];
    t.e1 = _positions[i1] - t.v0;
    t.e2 = _positions[i2] - t.v0;
    const BvhVec3 n = Cross(t.e1, t.e2);
    if (Dot(n, n) <= 1e-20f)
      continue;
    t.normal = Normalize(n);
    raw.push_back(t);
  }
  this->BuildFromTriangles(std::move(raw));
}

void MeshBlas::Build(
    const float *_pos3, size_t _vertCount,
    const uint32_t *_indices, size_t _indexCount)
{
  std::vector<BvhVec3> pts(_vertCount);
  for (size_t i = 0; i < _vertCount; ++i)
    pts[i] = {_pos3[i * 3 + 0], _pos3[i * 3 + 1], _pos3[i * 3 + 2]};
  std::vector<uint32_t> idx;
  if (_indices && _indexCount > 0)
  {
    idx.assign(_indices, _indices + _indexCount);
  }
  else
  {
    idx.resize(_vertCount);
    std::iota(idx.begin(), idx.end(), 0u);
  }
  this->Build(pts, idx);
}

void MeshBlas::BuildFromTriangles(std::vector<BvhTriangle> &&_rawTris)
{
  this->tris_ = std::move(_rawTris);
  this->nodes_.clear();
  this->localAabb_ = BvhAabb{};
  if (this->tris_.empty())
    return;

  BuildSahBvh(
      this->tris_, this->nodes_,
      [](const BvhTriangle &_t) -> BvhAabb {
        BvhAabb b;
        b.Expand(_t.v0);
        b.Expand(_t.v0 + _t.e1);
        b.Expand(_t.v0 + _t.e2);
        return b;
      },
      [](const BvhAabb &_b) -> BvhVec3 { return _b.Centroid(); });

  if (!this->nodes_.empty())
  {
    this->localAabb_.bmin = this->nodes_[0].bmin;
    this->localAabb_.bmax = this->nodes_[0].bmax;
  }
}

bool MeshBlas::Intersect(
    const BvhVec3 &_origin,
    const BvhVec3 &_dir,
    float _tMin,
    float _tMax,
    float &_outT,
    BvhVec3 &_outNormal) const
{
  if (this->nodes_.empty())
    return false;

  const BvhVec3 invDir = SafeInvDir(_dir);
  const BvhAabb rootBox{this->nodes_[0].bmin, this->nodes_[0].bmax};
  if (rootBox.Intersect(_origin, invDir, _tMin, _tMax) ==
      std::numeric_limits<float>::infinity())
  {
    return false;
  }

  bool hit = false;
  float bestT = _tMax;
  BvhVec3 bestN{0.0f, 0.0f, 1.0f};

  uint32_t stack[64];
  int sp = 0;
  stack[sp++] = 0u;

  while (sp > 0)
  {
    const BvhNode &node = this->nodes_[stack[--sp]];
    if (node.count > 0u)
    {
      for (uint32_t i = 0; i < node.count; ++i)
      {
        const BvhTriangle &tri = this->tris_[node.leftFirst + i];
        // Double-sided Möller–Trumbore intersection
        const BvhVec3 h = Cross(_dir, tri.e2);
        const float a = Dot(tri.e1, h);
        if (std::abs(a) < 1e-10f)
          continue;
        const float f = 1.0f / a;
        const BvhVec3 s = _origin - tri.v0;
        const float u = f * Dot(s, h);
        if (u < 0.0f || u > 1.0f)
          continue;
        const BvhVec3 q = Cross(s, tri.e1);
        const float v = f * Dot(_dir, q);
        if (v < 0.0f || u + v > 1.0f)
          continue;
        const float t = f * Dot(tri.e2, q);
        if (t >= _tMin && t < bestT)
        {
          bestT = t;
          bestN = (a > 0.0f) ? tri.normal : -tri.normal;
          hit = true;
        }
      }
    }
    else
    {
      const uint32_t lIdx = node.leftFirst;
      const uint32_t rIdx = lIdx + 1u;
      const BvhAabb lBox{this->nodes_[lIdx].bmin, this->nodes_[lIdx].bmax};
      const BvhAabb rBox{this->nodes_[rIdx].bmin, this->nodes_[rIdx].bmax};
      const float tl = lBox.Intersect(_origin, invDir, _tMin, bestT);
      const float tr = rBox.Intersect(_origin, invDir, _tMin, bestT);
      const bool hitL = (tl < bestT);
      const bool hitR = (tr < bestT);
      if (hitL && hitR)
      {
        if (tl <= tr)
        {
          if (sp + 2 <= 64)
          {
            stack[sp++] = rIdx;
            stack[sp++] = lIdx;
          }
        }
        else
        {
          if (sp + 2 <= 64)
          {
            stack[sp++] = lIdx;
            stack[sp++] = rIdx;
          }
        }
      }
      else if (hitL)
      {
        if (sp < 64)
          stack[sp++] = lIdx;
      }
      else if (hitR)
      {
        if (sp < 64)
          stack[sp++] = rIdx;
      }
    }
  }

  if (hit)
  {
    _outT = bestT;
    _outNormal = bestN;
  }
  return hit;
}

// ===========================================================================
// BvhMat4
// ===========================================================================

BvhMat4 BvhMat4::FromGz(const gz::math::Matrix4d &_gm)
{
  BvhMat4 out;
  for (int r = 0; r < 4; ++r)
    for (int c = 0; c < 4; ++c)
      out.m[r * 4 + c] = static_cast<float>(_gm(r, c));
  return out;
}

// ===========================================================================
// RayThreadPool
// ===========================================================================

RayThreadPool::RayThreadPool(size_t _numThreads)
{
#ifdef __EMSCRIPTEN__
  (void)_numThreads;
  this->desiredThreads_ = 0;
#else
  const size_t hw = std::thread::hardware_concurrency();
  this->desiredThreads_ = (_numThreads > 0)
                              ? _numThreads
                              : std::clamp<size_t>(hw / 2u, 2u, 6u);
#endif
}

void RayThreadPool::EnsureStarted()
{
  if (!this->workers_.empty() || this->desiredThreads_ == 0 || this->stop_)
    return;
  this->workers_.reserve(this->desiredThreads_);
  for (size_t i = 0; i < this->desiredThreads_; ++i)
    this->workers_.emplace_back(&RayThreadPool::WorkerLoop, this);
}

RayThreadPool::~RayThreadPool()
{
  {
    std::lock_guard<std::mutex> lk(this->mtx_);
    this->stop_ = true;
    this->epoch_ += 1;
  }
  this->cv_.notify_all();
  for (auto &w : this->workers_)
  {
    if (w.joinable())
      w.join();
  }
}

void RayThreadPool::ParallelFor(
    size_t _total,
    size_t _chunkSize,
    const std::function<void(size_t, size_t)> &_fn)
{
  if (_total == 0)
    return;
  if (_total <= _chunkSize)
  {
    _fn(0, _total);
    return;
  }
  this->EnsureStarted();
  if (this->workers_.empty())
  {
    _fn(0, _total);
    return;
  }

  {
    std::lock_guard<std::mutex> lk(this->mtx_);
    this->total_ = _total;
    this->chunkSize_ = std::max<size_t>(1, _chunkSize);
    this->nextIndex_.store(0, std::memory_order_relaxed);
    this->currentFn_ = &_fn;
    this->activeWorkers_.store(this->workers_.size(), std::memory_order_release);
    this->epoch_ += 1;
  }
  this->cv_.notify_all();

  // Calling thread also participates in stealing chunks for zero wasted wait.
  while (true)
  {
    const size_t begin =
        this->nextIndex_.fetch_add(this->chunkSize_, std::memory_order_relaxed);
    if (begin >= _total)
      break;
    const size_t end = std::min(begin + this->chunkSize_, _total);
    _fn(begin, end);
  }

  std::unique_lock<std::mutex> lk(this->mtx_);
  this->doneCv_.wait(lk, [this]() {
    return this->activeWorkers_.load(std::memory_order_acquire) == 0;
  });
  this->currentFn_ = nullptr;
}

void RayThreadPool::WorkerLoop()
{
  uint64_t seenEpoch = 0;
  while (true)
  {
    std::unique_lock<std::mutex> lk(this->mtx_);
    this->cv_.wait(lk, [this, seenEpoch]() {
      return this->stop_ || this->epoch_ != seenEpoch;
    });
    if (this->stop_)
      return;
    seenEpoch = this->epoch_;
    const size_t total = this->total_;
    const size_t chunk = this->chunkSize_;
    const auto *fn = this->currentFn_;
    lk.unlock();

    if (fn)
    {
      while (true)
      {
        const size_t begin =
            this->nextIndex_.fetch_add(chunk, std::memory_order_relaxed);
        if (begin >= total)
          break;
        const size_t end = std::min(begin + chunk, total);
        (*fn)(begin, end);
      }
    }

    if (this->activeWorkers_.fetch_sub(1, std::memory_order_acq_rel) == 1)
    {
      std::lock_guard<std::mutex> dlk(this->mtx_);
      this->doneCv_.notify_one();
    }
  }
}

// ===========================================================================
// SceneTlas
// ===========================================================================

SceneTlas::SceneTlas() = default;

void SceneTlas::Clear()
{
  this->instances_.clear();
  this->nodes_.clear();
}

void SceneTlas::Build(std::vector<TlasInstance> &&_instances)
{
  this->instances_.clear();
  this->nodes_.clear();
  this->instances_.reserve(_instances.size());
  for (auto &inst : _instances)
  {
    if (inst.blas && !inst.blas->Empty() && inst.worldAabb.Valid())
      this->instances_.push_back(std::move(inst));
  }
  if (this->instances_.empty())
    return;

  BuildSahBvh(
      this->instances_, this->nodes_,
      [](const TlasInstance &_inst) -> BvhAabb { return _inst.worldAabb; },
      [](const BvhAabb &_b) -> BvhVec3 { return _b.Centroid(); });
}

RayHit SceneTlas::TraceRay(
    const BvhVec3 &_origin,
    const BvhVec3 &_dir,
    float _tMin,
    float _tMax,
    uint32_t _visibilityMask,
    float _timeOffsetSec,
    bool _excludeGuiOnly) const
{
  RayHit best;
  if (this->nodes_.empty())
    return best;

  const BvhVec3 invDir = SafeInvDir(_dir);
  const BvhAabb rootBox{this->nodes_[0].bmin, this->nodes_[0].bmax};
  if (rootBox.Intersect(_origin, invDir, _tMin, _tMax) ==
      std::numeric_limits<float>::infinity())
  {
    return best;
  }

  float bestT = _tMax;
  uint32_t stack[64];
  int sp = 0;
  stack[sp++] = 0u;

  while (sp > 0)
  {
    const BvhNode &node = this->nodes_[stack[--sp]];
    if (node.count > 0u)
    {
      for (uint32_t i = 0; i < node.count; ++i)
      {
        const TlasInstance &inst = this->instances_[node.leftFirst + i];
        if (_excludeGuiOnly && inst.isGuiOnly)
          continue;
        if ((inst.visibilityFlags & _visibilityMask) == 0u)
          continue;

        BvhVec3 rayO = _origin;
        if (_timeOffsetSec != 0.0f && inst.hasVelocity)
        {
          // Rolling-shutter linear velocity compensation (move ray backwards)
          rayO = rayO - inst.linVel * _timeOffsetSec;
        }

        if (inst.worldAabb.Intersect(rayO, invDir, _tMin, bestT) >= bestT)
          continue;

        const BvhVec3 localO = inst.localFromWorld.TransformPoint(rayO);
        const BvhVec3 localD = inst.localFromWorld.TransformVector(_dir);
        float hitT = bestT;
        BvhVec3 localN;
        if (inst.blas->Intersect(localO, localD, _tMin, bestT, hitT, localN))
        {
          bestT = hitT;
          best.hit = true;
          best.t = hitT;
          best.position = _origin + _dir * hitT;
          best.normal =
              Normalize(inst.localFromWorld.TransformNormalTranspose(localN));
          best.nodeId = inst.nodeId;
          best.entityId = inst.entityId;
          best.label = inst.label;
          best.reflectance = inst.reflectance;
          best.visualName = inst.name;
        }
      }
    }
    else
    {
      const uint32_t lIdx = node.leftFirst;
      const uint32_t rIdx = lIdx + 1u;
      const BvhAabb lBox{this->nodes_[lIdx].bmin, this->nodes_[lIdx].bmax};
      const BvhAabb rBox{this->nodes_[rIdx].bmin, this->nodes_[rIdx].bmax};
      const float tl = lBox.Intersect(_origin, invDir, _tMin, bestT);
      const float tr = rBox.Intersect(_origin, invDir, _tMin, bestT);
      const bool hitL = (tl < bestT);
      const bool hitR = (tr < bestT);
      if (hitL && hitR)
      {
        if (tl <= tr)
        {
          if (sp + 2 <= 64)
          {
            stack[sp++] = rIdx;
            stack[sp++] = lIdx;
          }
        }
        else
        {
          if (sp + 2 <= 64)
          {
            stack[sp++] = lIdx;
            stack[sp++] = rIdx;
          }
        }
      }
      else if (hitL)
      {
        if (sp < 64)
          stack[sp++] = lIdx;
      }
      else if (hitR)
      {
        if (sp < 64)
          stack[sp++] = rIdx;
      }
    }
  }

  return best;
}

void SceneTlas::TraceSphericalLidar(
    const gz::math::Pose3d &_sensorPose,
    uint32_t _hCount,
    uint32_t _vCount,
    double _hAngleMin,
    double _hAngleMax,
    double _vAngleMin,
    double _vAngleMax,
    float _rangeMin,
    float _rangeMax,
    uint32_t _visibilityMask,
    float *_outRanges,
    float *_outIntensities) const
{
  const uint32_t hc = std::max(1u, _hCount);
  const uint32_t vc = std::max(1u, _vCount);
  const size_t total = static_cast<size_t>(hc) * vc;
  if (!_outRanges || total == 0)
    return;

  const double hStep = (hc > 1u) ? ((_hAngleMax - _hAngleMin) / (hc - 1u)) : 0.0;
  const double vStep = (vc > 1u) ? ((_vAngleMax - _vAngleMin) / (vc - 1u)) : 0.0;

  // Precompute sin/cos tables (tiny: hc + vc entries)
  std::vector<float> cosH(hc), sinH(hc), cosV(vc), sinV(vc);
  for (uint32_t i = 0; i < hc; ++i)
  {
    const double a = _hAngleMin + i * hStep;
    cosH[i] = static_cast<float>(std::cos(a));
    sinH[i] = static_cast<float>(std::sin(a));
  }
  for (uint32_t i = 0; i < vc; ++i)
  {
    const double a = _vAngleMin + i * vStep;
    cosV[i] = static_cast<float>(std::cos(a));
    sinV[i] = static_cast<float>(std::sin(a));
  }

  const auto &p = _sensorPose.Pos();
  const auto &rot = _sensorPose.Rot();
  const auto bxD = rot.XAxis();
  const auto byD = rot.YAxis();
  const auto bzD = rot.ZAxis();
  const BvhVec3 origin{static_cast<float>(p.X()), static_cast<float>(p.Y()),
                       static_cast<float>(p.Z())};
  const BvhVec3 bx{static_cast<float>(bxD.X()), static_cast<float>(bxD.Y()),
                   static_cast<float>(bxD.Z())};
  const BvhVec3 by{static_cast<float>(byD.X()), static_cast<float>(byD.Y()),
                   static_cast<float>(byD.Z())};
  const BvhVec3 bz{static_cast<float>(bzD.X()), static_cast<float>(bzD.Y()),
                   static_cast<float>(bzD.Z())};

  const float inf = std::numeric_limits<float>::infinity();
  const float traceMin = std::min(_rangeMin * 0.1f, 1e-4f);

  this->pool_.ParallelFor(total, 256u, [&](size_t _begin, size_t _end) {
    for (size_t idx = _begin; idx < _end; ++idx)
    {
      const uint32_t iv = static_cast<uint32_t>(idx / hc);
      const uint32_t ih = static_cast<uint32_t>(idx % hc);
      const float lx = cosV[iv] * cosH[ih];
      const float ly = cosV[iv] * sinH[ih];
      const float lz = sinV[iv];
      const BvhVec3 dir{
          bx.x * lx + by.x * ly + bz.x * lz,
          bx.y * lx + by.y * ly + bz.y * lz,
          bx.z * lx + by.z * ly + bz.z * lz};

      const RayHit hit = this->TraceRay(
          origin, dir, traceMin, _rangeMax, (_visibilityMask & ~0x1u), 0.0f,
          true);
      if (!hit.hit || hit.t > _rangeMax)
      {
        _outRanges[idx] = inf;
        if (_outIntensities)
          _outIntensities[idx] = 0.0f;
      }
      else if (hit.t < _rangeMin)
      {
        _outRanges[idx] = -inf;
        if (_outIntensities)
          _outIntensities[idx] = 0.0f;
      }
      else
      {
        _outRanges[idx] = hit.t;
        if (_outIntensities)
        {
          const float ndotl = std::max(0.0f, Dot(-dir, hit.normal));
          _outIntensities[idx] = ndotl * hit.reflectance;
        }
      }
    }
  });
}

void SceneTlas::TraceRayTable(
    const gz::math::Pose3d &_sensorPose,
    uint32_t _rayCount,
    const float *_localDirs,
    const float *_localOrigins,
    const int64_t *_timeOffsetsNs,
    float _rangeMin,
    float _rangeMax,
    uint32_t _visibilityMask,
    float *_outRanges,
    float *_outIntensities) const
{
  if (!_outRanges || !_localDirs || _rayCount == 0)
    return;

  const auto &p = _sensorPose.Pos();
  const auto &rot = _sensorPose.Rot();
  const auto bxD = rot.XAxis();
  const auto byD = rot.YAxis();
  const auto bzD = rot.ZAxis();
  const BvhVec3 baseO{static_cast<float>(p.X()), static_cast<float>(p.Y()),
                      static_cast<float>(p.Z())};
  const BvhVec3 bx{static_cast<float>(bxD.X()), static_cast<float>(bxD.Y()),
                   static_cast<float>(bxD.Z())};
  const BvhVec3 by{static_cast<float>(byD.X()), static_cast<float>(byD.Y()),
                   static_cast<float>(byD.Z())};
  const BvhVec3 bz{static_cast<float>(bzD.X()), static_cast<float>(bzD.Y()),
                   static_cast<float>(bzD.Z())};

  const float inf = std::numeric_limits<float>::infinity();
  const float traceMin = std::min(_rangeMin * 0.1f, 1e-4f);

  this->pool_.ParallelFor(_rayCount, 256u, [&](size_t _begin, size_t _end) {
    for (size_t i = _begin; i < _end; ++i)
    {
      const float lx = _localDirs[i * 3 + 0];
      const float ly = _localDirs[i * 3 + 1];
      const float lz = _localDirs[i * 3 + 2];
      const BvhVec3 dir = Normalize({
          bx.x * lx + by.x * ly + bz.x * lz,
          bx.y * lx + by.y * ly + bz.y * lz,
          bx.z * lx + by.z * ly + bz.z * lz});

      BvhVec3 origin = baseO;
      if (_localOrigins)
      {
        const float ox = _localOrigins[i * 3 + 0];
        const float oy = _localOrigins[i * 3 + 1];
        const float oz = _localOrigins[i * 3 + 2];
        origin = {
            baseO.x + bx.x * ox + by.x * oy + bz.x * oz,
            baseO.y + bx.y * ox + by.y * oy + bz.y * oz,
            baseO.z + bx.z * ox + by.z * oy + bz.z * oz};
      }

      const float dt =
          _timeOffsetsNs ? static_cast<float>(_timeOffsetsNs[i]) * 1e-9f : 0.0f;
      const RayHit hit = this->TraceRay(
          origin, dir, traceMin, _rangeMax, (_visibilityMask & ~0x1u), dt,
          true);
      if (!hit.hit || hit.t > _rangeMax)
      {
        _outRanges[i] = inf;
        if (_outIntensities)
          _outIntensities[i] = 0.0f;
      }
      else if (hit.t < _rangeMin)
      {
        _outRanges[i] = -inf;
        if (_outIntensities)
          _outIntensities[i] = 0.0f;
      }
      else
      {
        _outRanges[i] = hit.t;
        if (_outIntensities)
        {
          const float ndotl = std::max(0.0f, Dot(-dir, hit.normal));
          _outIntensities[i] = ndotl * hit.reflectance;
        }
      }
    }
  });
}

}  // namespace gz::ext_render::filament_server
