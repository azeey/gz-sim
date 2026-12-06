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

// Cross-platform (macOS & Linux) native Wire Protocol v2 bridge for Blender 5.x.
// Exposes C-ABI functions (`gz_blender_v2_*`) consumed via Python ctypes,
// implementing:
//  - Zenoh v2 Queryables (Handshake, Snapshot [multi-reply], SceneMeta,
//    RayPick, SensorBatch [high-priority], ViewportConfig, AssetBlob,
//    RendererSettings) + blocking SceneDeltaBatch & ClientDisconnect subs.
//  - Universal Tier 1 CPU SHM triple-buffer viewport producer
//    (ShmViewportWriter) with multi-GUI naming, dynamic resize (generation++),
//    fast TARGA_RAW / RGBA8 ingestion + bilinear scaling, EMA fps/render_ms,
//    and ViewportFrameNotify publishing.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gz/rendering/remote/RemoteProtocol.hh>
#include <gz/rendering/remote/RemoteTransport.hh>
#include <gz/rendering/remote/ShmViewportRing.hh>

namespace
{

namespace proto = gz::rendering::remote;
using Clock = std::chrono::steady_clock;

enum RpcKindV2 : uint32_t
{
  kRpcHandshake        = 1,
  kRpcSnapshot         = 2,
  kRpcSceneMeta        = 3,
  kRpcRayPick          = 4,
  kRpcSensorBatch      = 5,
  kRpcViewportConfig   = 6,
  kRpcAssetBlob        = 7,
  kRpcRendererSettings = 8,
};

struct PendingRpcV2
{
  uint64_t request_id = 0;
  uint32_t kind = 0;
  std::vector<uint8_t> req_payload;

  std::mutex mtx;
  std::condition_variable cv;
  std::vector<std::vector<uint8_t>> replies;
  bool done = false;
};

struct ViewportKeyV2
{
  uint64_t client_id = 0;
  uint64_t camera_id = 0;

  bool operator<(const ViewportKeyV2 &_o) const
  {
    if (client_id != _o.client_id)
      return client_id < _o.client_id;
    return camera_id < _o.camera_id;
  }
};

struct ViewportProducerV2
{
  uint64_t client_id = 0;
  uint64_t camera_id = 0;
  uint32_t generation = 0;
  uint64_t frame_id = 0;
  proto::ShmViewportWriter shm_writer;
  std::shared_ptr<proto::RemoteTransport::Publisher> notify_pub;
  Clock::time_point last_frame_time = Clock::now();
  bool has_prev_frame = false;
  double ema_frame_ms = 0.0;
};

struct GzBlenderV2Bridge
{
  std::string session;
  std::string endpoint;

  std::atomic<bool> stopping{false};
  proto::RemoteTransport transport;

  std::mutex queue_mtx;
  std::condition_variable wake_cv;
  uint64_t next_req_id = 1;

  std::deque<std::vector<uint8_t>> disconnect_queue;
  std::deque<std::vector<uint8_t>> delta_queue;
  std::deque<std::shared_ptr<PendingRpcV2>> sensor_rpc_queue;
  std::deque<std::shared_ptr<PendingRpcV2>> control_rpc_queue;
  std::unordered_map<uint64_t, std::shared_ptr<PendingRpcV2>> active_rpcs;

  // Scratch buffers kept valid until next pop of the corresponding queue
  std::vector<uint8_t> last_disconnect_buf;
  std::vector<uint8_t> last_delta_buf;
  std::vector<uint8_t> last_sensor_rpc_buf;
  std::vector<uint8_t> last_control_rpc_buf;

  // Multi-GUI SHM viewport rings (accessed from main thread)
  std::map<ViewportKeyV2, std::unique_ptr<ViewportProducerV2>> viewports;

  // Reusable TGA file read buffer
  std::vector<uint8_t> tga_scratch;
};

void AbortAllPendingRpcs(GzBlenderV2Bridge *_b)
{
  std::vector<std::shared_ptr<PendingRpcV2>> pending;
  {
    std::lock_guard<std::mutex> lk(_b->queue_mtx);
    for (auto &kv : _b->active_rpcs)
      pending.push_back(kv.second);
    _b->active_rpcs.clear();
    _b->sensor_rpc_queue.clear();
    _b->control_rpc_queue.clear();
  }
  for (auto &req : pending)
  {
    if (!req)
      continue;
    {
      std::lock_guard<std::mutex> rlk(req->mtx);
      req->done = true;
    }
    req->cv.notify_all();
  }
}

bool EnqueueRpcAndWait(
    GzBlenderV2Bridge *_b,
    uint32_t _kind,
    const uint8_t *_reqData,
    size_t _reqLen,
    bool _highPriority,
    std::vector<std::vector<uint8_t>> &_repliesOut)
{
  _repliesOut.clear();
  if (!_b || _b->stopping.load(std::memory_order_acquire))
    return false;

  auto req = std::make_shared<PendingRpcV2>();
  req->kind = _kind;
  if (_reqData && _reqLen > 0)
    req->req_payload.assign(_reqData, _reqData + _reqLen);

  {
    std::lock_guard<std::mutex> lk(_b->queue_mtx);
    if (_b->stopping.load(std::memory_order_acquire))
      return false;
    req->request_id = _b->next_req_id++;
    _b->active_rpcs[req->request_id] = req;
    if (_highPriority)
      _b->sensor_rpc_queue.push_back(req);
    else
      _b->control_rpc_queue.push_back(req);
  }
  _b->wake_cv.notify_one();

  // Wait cleanly in short slices so Zenoh worker threads never hang on shutdown
  std::unique_lock<std::mutex> rlk(req->mtx);
  while (!req->done)
  {
    if (_b->stopping.load(std::memory_order_acquire))
      return false;
    req->cv.wait_for(rlk, std::chrono::milliseconds(50), [&]() {
      return req->done || _b->stopping.load(std::memory_order_acquire);
    });
  }

  _repliesOut = std::move(req->replies);
  return !_repliesOut.empty();
}

// Blit 3- or 4-channel pixels into an SHM RGBA8/BGRA8 slot with optional
// vertical flip, RGB<->BGR channel swap, and bilinear upscale/downscale.
void BlitPixelsToShm(
    uint8_t *_dstBase,
    uint32_t _dstW,
    uint32_t _dstH,
    uint32_t _dstStride,
    bool _dstIsBgra,
    const uint8_t *_srcPixels,
    uint32_t _srcW,
    uint32_t _srcH,
    uint32_t _srcBpp,
    bool _srcIsBgr,
    bool _srcTopDown)
{
  const bool swapRB = (_srcIsBgr != _dstIsBgra);
  const size_t srcRowBytes = static_cast<size_t>(_srcW) * _srcBpp;

  if (_srcW == _dstW && _srcH == _dstH)
  {
    for (uint32_t y = 0; y < _dstH; ++y)
    {
      const uint32_t sy = _srcTopDown ? y : (_srcH - 1u - y);
      const uint8_t *srcRow = _srcPixels + static_cast<size_t>(sy) * srcRowBytes;
      uint8_t *dstRow = _dstBase + static_cast<size_t>(y) * _dstStride;

      if (_srcBpp == 4u && !swapRB)
      {
        std::memcpy(dstRow, srcRow, static_cast<size_t>(_dstW) * 4u);
        for (uint32_t x = 0; x < _dstW; ++x)
          dstRow[x * 4u + 3u] = 255u;
      }
      else if (_srcBpp == 4u && swapRB)
      {
        for (uint32_t x = 0; x < _dstW; ++x)
        {
          dstRow[x * 4u + 0u] = srcRow[x * 4u + 2u];
          dstRow[x * 4u + 1u] = srcRow[x * 4u + 1u];
          dstRow[x * 4u + 2u] = srcRow[x * 4u + 0u];
          dstRow[x * 4u + 3u] = 255u;
        }
      }
      else if (!swapRB)
      {
        for (uint32_t x = 0; x < _dstW; ++x)
        {
          dstRow[x * 4u + 0u] = srcRow[x * 3u + 0u];
          dstRow[x * 4u + 1u] = srcRow[x * 3u + 1u];
          dstRow[x * 4u + 2u] = srcRow[x * 3u + 2u];
          dstRow[x * 4u + 3u] = 255u;
        }
      }
      else
      {
        for (uint32_t x = 0; x < _dstW; ++x)
        {
          dstRow[x * 4u + 0u] = srcRow[x * 3u + 2u];
          dstRow[x * 4u + 1u] = srcRow[x * 3u + 1u];
          dstRow[x * 4u + 2u] = srcRow[x * 3u + 0u];
          dstRow[x * 4u + 3u] = 255u;
        }
      }
    }
    return;
  }

  // Bilinear resize (supports interactive sub-resolution rendering cleanly)
  const float scaleX =
      (_dstW > 1u) ? static_cast<float>(_srcW - 1u) / static_cast<float>(_dstW - 1u)
                   : 0.0f;
  const float scaleY =
      (_dstH > 1u) ? static_cast<float>(_srcH - 1u) / static_cast<float>(_dstH - 1u)
                   : 0.0f;

  std::vector<uint32_t> x0Arr(_dstW), x1Arr(_dstW), wxArr(_dstW);
  for (uint32_t x = 0; x < _dstW; ++x)
  {
    const float fx = static_cast<float>(x) * scaleX;
    const uint32_t x0 = std::min(static_cast<uint32_t>(fx), _srcW - 1u);
    const uint32_t x1 = std::min(x0 + 1u, _srcW - 1u);
    x0Arr[x] = x0 * _srcBpp;
    x1Arr[x] = x1 * _srcBpp;
    wxArr[x] = static_cast<uint32_t>((fx - static_cast<float>(x0)) * 256.0f + 0.5f);
  }

  const uint32_t c0 = swapRB ? 2u : 0u;
  const uint32_t c1 = 1u;
  const uint32_t c2 = swapRB ? 0u : 2u;

  for (uint32_t y = 0; y < _dstH; ++y)
  {
    const float fy = static_cast<float>(y) * scaleY;
    const uint32_t y0Raw = std::min(static_cast<uint32_t>(fy), _srcH - 1u);
    const uint32_t y1Raw = std::min(y0Raw + 1u, _srcH - 1u);
    const uint32_t wy =
        static_cast<uint32_t>((fy - static_cast<float>(y0Raw)) * 256.0f + 0.5f);
    const uint32_t wyInv = 256u - wy;

    const uint32_t sy0 = _srcTopDown ? y0Raw : (_srcH - 1u - y0Raw);
    const uint32_t sy1 = _srcTopDown ? y1Raw : (_srcH - 1u - y1Raw);
    const uint8_t *row0 = _srcPixels + static_cast<size_t>(sy0) * srcRowBytes;
    const uint8_t *row1 = _srcPixels + static_cast<size_t>(sy1) * srcRowBytes;
    uint8_t *dstRow = _dstBase + static_cast<size_t>(y) * _dstStride;

    for (uint32_t x = 0; x < _dstW; ++x)
    {
      const uint32_t o0 = x0Arr[x];
      const uint32_t o1 = x1Arr[x];
      const uint32_t wx = wxArr[x];
      const uint32_t wxInv = 256u - wx;

      const uint32_t w00 = wxInv * wyInv;
      const uint32_t w10 = wx * wyInv;
      const uint32_t w01 = wxInv * wy;
      const uint32_t w11 = wx * wy;

      const uint8_t *p00 = row0 + o0;
      const uint8_t *p10 = row0 + o1;
      const uint8_t *p01 = row1 + o0;
      const uint8_t *p11 = row1 + o1;

      uint8_t *d = dstRow + static_cast<size_t>(x) * 4u;
      d[0] = static_cast<uint8_t>(
          (p00[c0] * w00 + p10[c0] * w10 + p01[c0] * w01 + p11[c0] * w11) >> 16);
      d[1] = static_cast<uint8_t>(
          (p00[c1] * w00 + p10[c1] * w10 + p01[c1] * w01 + p11[c1] * w11) >> 16);
      d[2] = static_cast<uint8_t>(
          (p00[c2] * w00 + p10[c2] * w10 + p01[c2] * w01 + p11[c2] * w11) >> 16);
      d[3] = 255u;
    }
  }
}

void FinalizeViewportPublish(
    ViewportProducerV2 &_vp,
    uint32_t _slot,
    float _renderMs)
{
  const auto now = Clock::now();
  const double clampedRenderMs = std::max<double>(_renderMs, 1.0);
  if (_vp.has_prev_frame)
  {
    const double dtMs =
        std::chrono::duration<double, std::milli>(now - _vp.last_frame_time).count();
    if (dtMs > 0.1 && dtMs < 400.0)
    {
      // Continuous stream: track true wall-clock frame cadence
      const double sampleMs = std::max(dtMs, clampedRenderMs);
      _vp.ema_frame_ms = (_vp.ema_frame_ms > 0.0)
                             ? (_vp.ema_frame_ms * 0.75 + sampleMs * 0.25)
                             : sampleMs;
    }
    else
    {
      // Waking from idle STAGE_DONE sleep or long one-shot refinement:
      // never poison FPS with idle sleep duration; blend with actual render time.
      _vp.ema_frame_ms = (_vp.ema_frame_ms > 0.0)
                             ? (_vp.ema_frame_ms * 0.5 + clampedRenderMs * 0.5)
                             : clampedRenderMs;
    }
  }
  else
  {
    _vp.has_prev_frame = true;
    _vp.ema_frame_ms = clampedRenderMs;
  }
  _vp.last_frame_time = now;

  const float fps =
      (_vp.ema_frame_ms > 0.05) ? static_cast<float>(1000.0 / _vp.ema_frame_ms) : 0.0f;

  _vp.frame_id += 1;
  _vp.shm_writer.EndWrite(_slot, _vp.frame_id, _renderMs, fps);

  if (_vp.notify_pub)
  {
    proto::ViewportFrameNotify notify;
    notify.camera_id = _vp.camera_id;
    notify.generation = _vp.generation;
    notify.latest_slot = _slot;
    notify.frame_id = _vp.frame_id;
    notify.width = _vp.shm_writer.Width();
    notify.height = _vp.shm_writer.Height();
    notify.pixel_format = static_cast<uint32_t>(_vp.shm_writer.PixelFormat());
    notify.render_ms = _renderMs;
    notify.fps = fps;
    notify.shm_name = _vp.shm_writer.ShmName();
    _vp.notify_pub->Publish(proto::Encode(notify), false);
  }
}

}  // namespace

extern "C" {

GzBlenderV2Bridge *gz_blender_v2_create(const char *session, const char *endpoint)
{
  auto b = std::make_unique<GzBlenderV2Bridge>();
  b->session = (session && session[0]) ? session : "default";
  b->endpoint = (endpoint && endpoint[0]) ? endpoint : "tcp/127.0.0.1:17447";

  if (!b->transport.Open(b->endpoint, true, 64u * 1024u * 1024u))
  {
    std::cerr << "[gz_blender_v2_bridge] Failed to open Zenoh listener on "
              << b->endpoint << std::endl;
    return nullptr;
  }

  GzBlenderV2Bridge *raw = b.get();
  const std::string &s = b->session;

  auto regSingle = [raw](const std::string &_key, uint32_t _kind, bool _highPrio) -> bool {
    return raw->transport.DeclareQueryable(
        _key,
        [raw, _kind, _highPrio](const uint8_t *_reqData, size_t _reqLen,
                                std::vector<uint8_t> &_replyOut) -> bool {
          std::vector<std::vector<uint8_t>> replies;
          if (!EnqueueRpcAndWait(raw, _kind, _reqData, _reqLen, _highPrio, replies) ||
              replies.empty())
          {
            return false;
          }
          _replyOut = std::move(replies.front());
          return true;
        });
  };

  bool ok = true;
  ok = ok && regSingle(proto::topics::HandshakeQuery(s), kRpcHandshake, false);
  ok = ok && regSingle(proto::topics::SceneMetaQuery(s), kRpcSceneMeta, false);
  ok = ok && regSingle(proto::topics::RayPickQuery(s), kRpcRayPick, false);
  ok = ok && regSingle(proto::topics::SensorBatchQuery(s), kRpcSensorBatch, true);
  ok = ok && regSingle(proto::topics::ViewportConfigQuery(s), kRpcViewportConfig, false);
  ok = ok && regSingle(proto::topics::AssetBlobQuery(s), kRpcAssetBlob, false);
  ok = ok && regSingle(proto::topics::RendererSettingsQuery(s), kRpcRendererSettings, false);

  ok = ok && b->transport.DeclareMultiReplyQueryable(
      proto::topics::SnapshotQuery(s),
      [raw](const uint8_t *_reqData, size_t _reqLen,
            const proto::RemoteTransport::ReplySender &_sendReply) {
        std::vector<std::vector<uint8_t>> replies;
        if (EnqueueRpcAndWait(raw, kRpcSnapshot, _reqData, _reqLen, false, replies))
        {
          for (const auto &chunk : replies)
            _sendReply(chunk);
        }
      });

  ok = ok && b->transport.DeclareSubscriber(
      proto::topics::SceneDeltaPub(s),
      [raw](const uint8_t *_data, size_t _len, bool /*_isShm*/) {
        if (!_data || _len == 0)
          return;
        std::vector<uint8_t> buf(_data, _data + _len);
        {
          std::lock_guard<std::mutex> lk(raw->queue_mtx);
          raw->delta_queue.push_back(std::move(buf));
        }
        raw->wake_cv.notify_one();
      });

  ok = ok && b->transport.DeclareSubscriber(
      proto::topics::ClientDisconnectPub(s),
      [raw](const uint8_t *_data, size_t _len, bool /*_isShm*/) {
        if (!_data || _len == 0)
          return;
        std::vector<uint8_t> buf(_data, _data + _len);
        {
          std::lock_guard<std::mutex> lk(raw->queue_mtx);
          raw->disconnect_queue.push_back(std::move(buf));
        }
        raw->wake_cv.notify_one();
      });

  if (!ok)
  {
    std::cerr << "[gz_blender_v2_bridge] Failed to register one or more Zenoh v2 endpoints"
              << std::endl;
    b->stopping.store(true, std::memory_order_release);
    AbortAllPendingRpcs(b.get());
    b->transport.Close();
    return nullptr;
  }

  std::cerr << "[gz_blender_v2_bridge] Ready: session='" << b->session
            << "' endpoint='" << b->endpoint << "' zenoh_shm="
            << (b->transport.HasShm() ? "on" : "off") << std::endl;
  return b.release();
}

void gz_blender_v2_destroy(GzBlenderV2Bridge *b)
{
  if (!b)
    return;
  b->stopping.store(true, std::memory_order_release);
  b->wake_cv.notify_all();
  AbortAllPendingRpcs(b);
  b->transport.Close();
  AbortAllPendingRpcs(b);

  for (auto &[key, vp] : b->viewports)
  {
    if (vp)
      vp->shm_writer.Close(true);
  }
  b->viewports.clear();
  delete b;
}

bool gz_blender_v2_wait_events(GzBlenderV2Bridge *b, uint32_t timeout_ms)
{
  if (!b)
    return false;
  std::unique_lock<std::mutex> lk(b->queue_mtx);
  auto hasWork = [&]() {
    return b->stopping.load(std::memory_order_acquire) ||
           !b->disconnect_queue.empty() || !b->delta_queue.empty() ||
           !b->sensor_rpc_queue.empty() || !b->control_rpc_queue.empty();
  };
  if (hasWork())
    return true;
  if (timeout_ms == 0)
    return false;
  return b->wake_cv.wait_for(lk, std::chrono::milliseconds(timeout_ms), hasWork);
}

bool gz_blender_v2_has_sensor_batch(GzBlenderV2Bridge *b)
{
  if (!b)
    return false;
  std::lock_guard<std::mutex> lk(b->queue_mtx);
  return !b->sensor_rpc_queue.empty();
}

bool gz_blender_v2_has_pending_work(GzBlenderV2Bridge *b)
{
  if (!b)
    return false;
  std::lock_guard<std::mutex> lk(b->queue_mtx);
  return !b->disconnect_queue.empty() || !b->delta_queue.empty() ||
         !b->sensor_rpc_queue.empty() || !b->control_rpc_queue.empty();
}

bool gz_blender_v2_pop_disconnect(
    GzBlenderV2Bridge *b,
    const uint8_t **out_data,
    uint32_t *out_len)
{
  if (!b || !out_data || !out_len)
    return false;
  std::lock_guard<std::mutex> lk(b->queue_mtx);
  if (b->disconnect_queue.empty())
    return false;
  b->last_disconnect_buf = std::move(b->disconnect_queue.front());
  b->disconnect_queue.pop_front();
  *out_data = b->last_disconnect_buf.data();
  *out_len = static_cast<uint32_t>(b->last_disconnect_buf.size());
  return true;
}

bool gz_blender_v2_pop_delta(
    GzBlenderV2Bridge *b,
    const uint8_t **out_data,
    uint32_t *out_len)
{
  if (!b || !out_data || !out_len)
    return false;
  std::lock_guard<std::mutex> lk(b->queue_mtx);
  if (b->delta_queue.empty())
    return false;
  b->last_delta_buf = std::move(b->delta_queue.front());
  b->delta_queue.pop_front();
  *out_data = b->last_delta_buf.data();
  *out_len = static_cast<uint32_t>(b->last_delta_buf.size());
  return true;
}

bool gz_blender_v2_pop_sensor_rpc(
    GzBlenderV2Bridge *b,
    uint64_t *out_req_id,
    const uint8_t **out_data,
    uint32_t *out_len)
{
  if (!b || !out_req_id || !out_data || !out_len)
    return false;
  std::lock_guard<std::mutex> lk(b->queue_mtx);
  if (b->sensor_rpc_queue.empty())
    return false;
  auto req = std::move(b->sensor_rpc_queue.front());
  b->sensor_rpc_queue.pop_front();
  *out_req_id = req->request_id;
  b->last_sensor_rpc_buf = std::move(req->req_payload);
  *out_data = b->last_sensor_rpc_buf.data();
  *out_len = static_cast<uint32_t>(b->last_sensor_rpc_buf.size());
  return true;
}

bool gz_blender_v2_pop_control_rpc(
    GzBlenderV2Bridge *b,
    uint64_t *out_req_id,
    uint32_t *out_kind,
    const uint8_t **out_data,
    uint32_t *out_len)
{
  if (!b || !out_req_id || !out_kind || !out_data || !out_len)
    return false;
  std::lock_guard<std::mutex> lk(b->queue_mtx);
  if (b->control_rpc_queue.empty())
    return false;
  auto req = std::move(b->control_rpc_queue.front());
  b->control_rpc_queue.pop_front();
  *out_req_id = req->request_id;
  *out_kind = req->kind;
  b->last_control_rpc_buf = std::move(req->req_payload);
  *out_data = b->last_control_rpc_buf.data();
  *out_len = static_cast<uint32_t>(b->last_control_rpc_buf.size());
  return true;
}

bool gz_blender_v2_rpc_reply(
    GzBlenderV2Bridge *b,
    uint64_t req_id,
    const uint8_t *data,
    uint32_t len,
    uint8_t is_final)
{
  if (!b || req_id == 0)
    return false;

  std::shared_ptr<PendingRpcV2> req;
  {
    std::lock_guard<std::mutex> lk(b->queue_mtx);
    auto it = b->active_rpcs.find(req_id);
    if (it == b->active_rpcs.end())
      return false;
    req = it->second;
    if (is_final != 0)
      b->active_rpcs.erase(it);
  }
  if (!req)
    return false;

  {
    std::lock_guard<std::mutex> rlk(req->mtx);
    if (data && len > 0)
      req->replies.emplace_back(data, data + len);
    if (is_final != 0)
      req->done = true;
  }
  if (is_final != 0)
    req->cv.notify_all();
  return true;
}

bool gz_blender_v2_viewport_configure(
    GzBlenderV2Bridge *b,
    uint64_t client_id,
    uint64_t camera_id,
    uint32_t width,
    uint32_t height,
    uint32_t pixel_format,
    uint32_t *out_generation,
    uint32_t *out_width,
    uint32_t *out_height,
    uint32_t *out_pixel_format,
    char *out_shm_name,
    uint32_t shm_name_cap)
{
  if (!b)
    return false;

  const uint32_t w = std::clamp(width, 16u, 4096u);
  const uint32_t h = std::clamp(height, 16u, 4096u);
  auto fmt = static_cast<proto::ShmPixelFormat>(pixel_format);
  if (fmt != proto::ShmPixelFormat::RGBA8_SRGB &&
      fmt != proto::ShmPixelFormat::BGRA8_SRGB)
  {
    fmt = proto::ShmPixelFormat::RGBA8_SRGB;
  }

  const ViewportKeyV2 key{client_id, camera_id};
  auto &vpPtr = b->viewports[key];
  if (!vpPtr)
  {
    vpPtr = std::make_unique<ViewportProducerV2>();
    vpPtr->client_id = client_id;
    vpPtr->camera_id = camera_id;
    vpPtr->last_frame_time = Clock::now();
  }

  const bool needNewRing = !vpPtr->shm_writer.IsOpen() ||
                           vpPtr->shm_writer.Width() != w ||
                           vpPtr->shm_writer.Height() != h ||
                           vpPtr->shm_writer.PixelFormat() != fmt;
  if (needNewRing)
  {
    vpPtr->generation += 1;
    const std::string shmSessionKey =
        (client_id > 0) ? (b->session + "_c" + std::to_string(client_id))
                        : b->session;
    const std::string shmName =
        proto::MakeShmViewportName(shmSessionKey, camera_id, vpPtr->generation);
    if (!vpPtr->shm_writer.Create(shmName, w, h, fmt, vpPtr->generation))
    {
      std::cerr << "[gz_blender_v2_bridge] Failed to create SHM ring '"
                << shmName << "' (" << w << "x" << h << ")" << std::endl;
      return false;
    }
  }

  if (!vpPtr->notify_pub)
  {
    vpPtr->notify_pub = b->transport.DeclarePublisher(
        proto::topics::ViewportNotifyPub(b->session, camera_id), false);
  }

  if (out_generation)
    *out_generation = vpPtr->generation;
  if (out_width)
    *out_width = vpPtr->shm_writer.Width();
  if (out_height)
    *out_height = vpPtr->shm_writer.Height();
  if (out_pixel_format)
    *out_pixel_format = static_cast<uint32_t>(vpPtr->shm_writer.PixelFormat());
  if (out_shm_name && shm_name_cap > 0)
  {
    const std::string &name = vpPtr->shm_writer.ShmName();
    const size_t copyLen = std::min<size_t>(name.size(), shm_name_cap - 1u);
    std::memcpy(out_shm_name, name.data(), copyLen);
    out_shm_name[copyLen] = '\0';
  }
  return true;
}

bool gz_blender_v2_viewport_destroy(
    GzBlenderV2Bridge *b,
    uint64_t client_id,
    uint64_t camera_id)
{
  if (!b)
    return false;
  auto it = b->viewports.find(ViewportKeyV2{client_id, camera_id});
  if (it == b->viewports.end())
    return false;
  if (it->second)
    it->second->shm_writer.Close(true);
  b->viewports.erase(it);
  return true;
}

void gz_blender_v2_viewport_destroy_client(
    GzBlenderV2Bridge *b,
    uint64_t client_id)
{
  if (!b)
    return;
  for (auto it = b->viewports.begin(); it != b->viewports.end();)
  {
    if (it->first.client_id == client_id)
    {
      if (it->second)
        it->second->shm_writer.Close(true);
      it = b->viewports.erase(it);
    }
    else
    {
      ++it;
    }
  }
}

bool gz_blender_v2_viewport_publish_rgba(
    GzBlenderV2Bridge *b,
    uint64_t client_id,
    uint64_t camera_id,
    const uint8_t *rgba_top_down,
    uint32_t src_width,
    uint32_t src_height,
    float render_ms)
{
  if (!b || !rgba_top_down || src_width == 0 || src_height == 0)
    return false;

  auto it = b->viewports.find(ViewportKeyV2{client_id, camera_id});
  if (it == b->viewports.end() || !it->second || !it->second->shm_writer.IsOpen())
    return false;

  auto &vp = *it->second;
  uint32_t slot = 0;
  uint8_t *dst = vp.shm_writer.BeginWrite(slot);
  if (!dst)
    return false;

  const bool dstIsBgra =
      (vp.shm_writer.PixelFormat() == proto::ShmPixelFormat::BGRA8_SRGB);
  BlitPixelsToShm(
      dst, vp.shm_writer.Width(), vp.shm_writer.Height(),
      vp.shm_writer.StrideBytes(), dstIsBgra,
      rgba_top_down, src_width, src_height, 4u,
      /*_srcIsBgr=*/false, /*_srcTopDown=*/true);

  FinalizeViewportPublish(vp, slot, render_ms);
  return true;
}

bool gz_blender_v2_viewport_publish_tga_file(
    GzBlenderV2Bridge *b,
    uint64_t client_id,
    uint64_t camera_id,
    const char *tga_path,
    float render_ms)
{
  if (!b || !tga_path || !tga_path[0])
    return false;

  auto it = b->viewports.find(ViewportKeyV2{client_id, camera_id});
  if (it == b->viewports.end() || !it->second || !it->second->shm_writer.IsOpen())
    return false;

  std::ifstream ifs(tga_path, std::ios::binary | std::ios::ate);
  if (!ifs)
    return false;
  const std::streamsize sz = ifs.tellg();
  if (sz < 18)
    return false;
  ifs.seekg(0, std::ios::beg);
  b->tga_scratch.resize(static_cast<size_t>(sz));
  if (!ifs.read(reinterpret_cast<char *>(b->tga_scratch.data()), sz))
    return false;

  const uint8_t *hdr = b->tga_scratch.data();
  const uint8_t idLen = hdr[0];
  const uint8_t imgType = hdr[2];
  const uint32_t srcW =
      static_cast<uint32_t>(hdr[12]) | (static_cast<uint32_t>(hdr[13]) << 8);
  const uint32_t srcH =
      static_cast<uint32_t>(hdr[14]) | (static_cast<uint32_t>(hdr[15]) << 8);
  const uint8_t bpp = hdr[16];
  const bool topDown = (hdr[17] & 0x20u) != 0;

  if (imgType != 2 || srcW == 0 || srcH == 0 || (bpp != 32 && bpp != 24))
  {
    std::cerr << "[gz_blender_v2_bridge] Unsupported TGA format: type="
              << int(imgType) << " bpp=" << int(bpp) << " size=" << srcW
              << "x" << srcH << std::endl;
    return false;
  }

  const uint32_t bppBytes = bpp / 8u;
  const size_t dataOffset = 18u + idLen;
  const size_t needed = dataOffset + static_cast<size_t>(srcW) * srcH * bppBytes;
  if (b->tga_scratch.size() < needed)
    return false;

  auto &vp = *it->second;
  uint32_t slot = 0;
  uint8_t *dst = vp.shm_writer.BeginWrite(slot);
  if (!dst)
    return false;

  const bool dstIsBgra =
      (vp.shm_writer.PixelFormat() == proto::ShmPixelFormat::BGRA8_SRGB);
  BlitPixelsToShm(
      dst, vp.shm_writer.Width(), vp.shm_writer.Height(),
      vp.shm_writer.StrideBytes(), dstIsBgra,
      b->tga_scratch.data() + dataOffset, srcW, srcH, bppBytes,
      /*_srcIsBgr=*/true, topDown);

  FinalizeViewportPublish(vp, slot, render_ms);
  return true;
}

bool gz_blender_v2_read_tga_rgb(
    GzBlenderV2Bridge *b,
    const char *tga_path,
    uint8_t want_rgba,
    uint8_t *out_buf,
    uint32_t out_cap,
    uint32_t *out_width,
    uint32_t *out_height,
    uint32_t *out_bytes)
{
  if (!b || !tga_path || !out_buf || !out_width || !out_height || !out_bytes)
    return false;

  std::ifstream ifs(tga_path, std::ios::binary | std::ios::ate);
  if (!ifs)
    return false;
  const std::streamsize sz = ifs.tellg();
  if (sz < 18)
    return false;
  ifs.seekg(0, std::ios::beg);
  b->tga_scratch.resize(static_cast<size_t>(sz));
  if (!ifs.read(reinterpret_cast<char *>(b->tga_scratch.data()), sz))
    return false;

  const uint8_t *hdr = b->tga_scratch.data();
  const uint8_t idLen = hdr[0];
  const uint8_t imgType = hdr[2];
  const uint32_t srcW =
      static_cast<uint32_t>(hdr[12]) | (static_cast<uint32_t>(hdr[13]) << 8);
  const uint32_t srcH =
      static_cast<uint32_t>(hdr[14]) | (static_cast<uint32_t>(hdr[15]) << 8);
  const uint8_t bpp = hdr[16];
  const bool topDown = (hdr[17] & 0x20u) != 0;
  if (imgType != 2 || srcW == 0 || srcH == 0 || (bpp != 32 && bpp != 24))
    return false;

  const uint32_t srcBpp = bpp / 8u;
  const size_t dataOffset = 18u + idLen;
  const size_t srcNeeded = dataOffset + static_cast<size_t>(srcW) * srcH * srcBpp;
  if (b->tga_scratch.size() < srcNeeded)
    return false;

  const uint32_t dstBpp = want_rgba ? 4u : 3u;
  const size_t dstBytes = static_cast<size_t>(srcW) * srcH * dstBpp;
  if (dstBytes > out_cap)
    return false;

  const uint8_t *srcBase = b->tga_scratch.data() + dataOffset;
  const size_t srcRowBytes = static_cast<size_t>(srcW) * srcBpp;
  const size_t dstRowBytes = static_cast<size_t>(srcW) * dstBpp;

  for (uint32_t y = 0; y < srcH; ++y)
  {
    const uint32_t sy = topDown ? y : (srcH - 1u - y);
    const uint8_t *srow = srcBase + static_cast<size_t>(sy) * srcRowBytes;
    uint8_t *drow = out_buf + static_cast<size_t>(y) * dstRowBytes;
    if (want_rgba)
    {
      for (uint32_t x = 0; x < srcW; ++x)
      {
        drow[x * 4u + 0u] = srow[x * srcBpp + 2u];
        drow[x * 4u + 1u] = srow[x * srcBpp + 1u];
        drow[x * 4u + 2u] = srow[x * srcBpp + 0u];
        drow[x * 4u + 3u] = (srcBpp == 4u) ? srow[x * 4u + 3u] : 255u;
      }
    }
    else
    {
      for (uint32_t x = 0; x < srcW; ++x)
      {
        drow[x * 3u + 0u] = srow[x * srcBpp + 2u];
        drow[x * 3u + 1u] = srow[x * srcBpp + 1u];
        drow[x * 3u + 2u] = srow[x * srcBpp + 0u];
      }
    }
  }

  *out_width = srcW;
  *out_height = srcH;
  *out_bytes = static_cast<uint32_t>(dstBytes);
  return true;
}

}  // extern "C"
