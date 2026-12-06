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
#ifndef GZ_EXTERNAL_RENDERER_FILAMENT_WASM_SAB_BRIDGE_HH_
#define GZ_EXTERNAL_RENDERER_FILAMENT_WASM_SAB_BRIDGE_HH_

#include <cstdint>
#include <cstring>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <emscripten.h>

#include <gz/rendering/remote/RemoteProtocol.hh>
#include <gz/rendering/remote/SabControlRing.hh>

namespace gz::ext_render::filament_wasm
{

namespace proto = gz::rendering::remote;
namespace sab = gz::rendering::remote::sab;

constexpr uint32_t kSabMagic = 0x475A5342u;
constexpr uint32_t kSabVersion = 1u;
constexpr uint64_t kSabSensorHeaderBytes = 256u;
constexpr uint32_t kSabSensorSlots = 4u;
constexpr uint32_t kSabSensorSlotNone = 4u;
constexpr uint64_t kSabSensorPoolAlign = 256u;
constexpr uint64_t kSabSensorPlaneAlign = 64u;

inline constexpr uint64_t AlignUp64(uint64_t _n, uint64_t _align)
{
  return (_n + (_align - 1u)) & ~(_align - 1u);
}

inline constexpr uint64_t AlignSensorPlane(uint64_t _n)
{
  return AlignUp64(_n, kSabSensorPlaneAlign);
}

// ============================================================================
// JS SharedArrayBuffer + Atomics Bridge (defined in SabBridge.cc)
// ============================================================================
}  // namespace gz::ext_render::filament_wasm

extern "C"
{
int js_sab_control_is_ready();
int js_sab_sensor_pool_is_ready();
double js_sab_sensor_pool_byte_length();
int js_sab_control_pop_record(uint32_t *outPtrPtr);
int js_sab_control_push_reply(
    int msgType, int rpcKind, uint32_t reqId,
    const uint8_t *payloadPtr, uint32_t payloadLen);
void js_sab_sensor_init_header(
    uint32_t baseOff, uint32_t poolId, uint32_t generation,
    uint32_t slotSize, uint32_t totalBytes);
uint32_t js_sab_sensor_begin_write(uint32_t baseOff, uint32_t lastSlot);
void js_sab_sensor_copy_bytes(
    uint32_t absDstOff, const uint8_t *srcPtr, uint32_t len);
void js_sab_sensor_end_write(
    uint32_t baseOff, uint32_t slot, uint32_t seqLo, uint32_t seqHi);
void js_sab_sensor_abort_write(uint32_t baseOff, uint32_t slot);
}  // extern "C"

namespace gz::ext_render::filament_wasm
{

struct SabSensorSlotMeta
{
  uint64_t poolByteOffset = 0;
  uint64_t poolByteSize = 0;
  uint32_t poolId = 0;
  uint32_t generation = 0;
  uint32_t slotIndex = 0;
  uint64_t slotOffsetInPool = 0;
  uint64_t frameSeq = 0;

  proto::ExternalBufferDescriptor MakeDescriptor(
      uint64_t _planeOffsetInSlot,
      uint64_t _planeBytes,
      uint32_t _width,
      uint32_t _height,
      uint32_t _strideBytes,
      uint32_t _pixelFormat) const
  {
    proto::ExternalBufferDescriptor d;
    d.kind = proto::BufferKind::SharedArrayBuffer;
    d.pool_id = this->poolId;
    d.generation = this->generation;
    d.slot_index = this->slotIndex;
    d.frame_seq = this->frameSeq;
    d.byte_offset = this->slotOffsetInPool + _planeOffsetInSlot;
    d.byte_length = _planeBytes;
    d.width = _width;
    d.height = _height;
    d.stride_bytes = _strideBytes;
    d.pixel_format = _pixelFormat;
    d.iosurface_id = 0;
    d.dma_buf_fd = -1;
    d.sync_timeline_val = 0;
    d.pool_name = "sab:" + std::to_string(this->poolByteOffset) + ":" +
                  std::to_string(this->poolByteSize);
    return d;
  }
};

class SabSensorPoolManager
{
 public:
  void ResetArenaKeepPoolIds()
  {
    this->rings_.clear();
    this->nextAllocOff_ = 0;
  }

  void RemoveSensor(uint64_t _sensorId)
  {
    this->rings_.erase(_sensorId);
    if (this->rings_.empty())
      this->nextAllocOff_ = 0;
  }

  bool IsReady() const
  {
    return js_sab_sensor_pool_is_ready() != 0;
  }

  bool WritePlanes(
      uint64_t _sensorId,
      uint64_t _totalSlotBytesNeeded,
      const std::vector<std::pair<uint64_t, std::pair<const uint8_t *, size_t>>> &_planes,
      SabSensorSlotMeta &_outMeta)
  {
    if (_totalSlotBytesNeeded == 0 || !this->IsReady())
      return false;

    const uint64_t totalCap =
        static_cast<uint64_t>(js_sab_sensor_pool_byte_length());
    if (totalCap < kSabSensorHeaderBytes + kSabSensorPoolAlign)
      return false;

    auto it = this->rings_.find(_sensorId);
    const bool needAlloc =
        (it == this->rings_.end()) ||
        (it->second.slotSizeBytes < _totalSlotBytesNeeded);
    if (needAlloc)
    {
      const uint32_t prevGen = (it != this->rings_.end()) ? it->second.generation : 0u;
      const uint64_t slotSize = AlignUp64(_totalSlotBytesNeeded, kSabSensorPoolAlign);
      const uint64_t totalBytes = kSabSensorHeaderBytes + kSabSensorSlots * slotSize;
      const uint64_t baseOff = AlignUp64(this->nextAllocOff_, kSabSensorPoolAlign);
      if (baseOff + totalBytes > totalCap)
        return false;

      this->nextAllocOff_ = baseOff + totalBytes;
      const uint32_t poolId = this->nextPoolId_;
      this->nextPoolId_ = (this->nextPoolId_ + 1u == 0u) ? 1u : (this->nextPoolId_ + 1u);
      const uint32_t generation = prevGen + 1u;

      SubRing ring;
      ring.sensorId = _sensorId;
      ring.poolId = poolId;
      ring.generation = generation;
      ring.baseOff = baseOff;
      ring.slotSizeBytes = slotSize;
      ring.totalBytes = totalBytes;
      for (uint32_t i = 0; i < kSabSensorSlots; ++i)
        ring.slotOffsets[i] = kSabSensorHeaderBytes + i * slotSize;
      ring.lastSlot = kSabSensorSlots - 1u;
      ring.nextSeq = 0u;

      js_sab_sensor_init_header(
          static_cast<uint32_t>(baseOff), poolId, generation,
          static_cast<uint32_t>(slotSize), static_cast<uint32_t>(totalBytes));

      this->rings_[_sensorId] = ring;
      it = this->rings_.find(_sensorId);
    }

    auto &ring = it->second;
    const uint32_t slot = js_sab_sensor_begin_write(
        static_cast<uint32_t>(ring.baseOff), ring.lastSlot);
    if (slot >= kSabSensorSlots)
      return false;

    const uint64_t slotAbs = ring.baseOff + ring.slotOffsets[slot];
    for (const auto &p : _planes)
    {
      const uint64_t planeOff = p.first;
      const uint8_t *src = p.second.first;
      const size_t len = p.second.second;
      if (!src || len == 0)
        continue;
      if (slotAbs + planeOff + len > ring.baseOff + ring.totalBytes)
      {
        js_sab_sensor_abort_write(static_cast<uint32_t>(ring.baseOff), slot);
        return false;
      }
      js_sab_sensor_copy_bytes(
          static_cast<uint32_t>(slotAbs + planeOff), src,
          static_cast<uint32_t>(len));
    }

    ring.nextSeq += 1u;
    const uint32_t seqLo = static_cast<uint32_t>(ring.nextSeq & 0xFFFFFFFFull);
    const uint32_t seqHi = static_cast<uint32_t>(ring.nextSeq >> 32u);
    js_sab_sensor_end_write(static_cast<uint32_t>(ring.baseOff), slot, seqLo, seqHi);
    ring.lastSlot = slot;

    _outMeta.poolByteOffset = ring.baseOff;
    _outMeta.poolByteSize = ring.totalBytes;
    _outMeta.poolId = ring.poolId;
    _outMeta.generation = ring.generation;
    _outMeta.slotIndex = slot;
    _outMeta.slotOffsetInPool = ring.slotOffsets[slot];
    _outMeta.frameSeq = ring.nextSeq;
    return true;
  }

 private:
  struct SubRing
  {
    uint64_t sensorId = 0;
    uint32_t poolId = 0;
    uint32_t generation = 0;
    uint64_t baseOff = 0;
    uint64_t slotSizeBytes = 0;
    uint64_t totalBytes = 0;
    uint64_t slotOffsets[kSabSensorSlots]{};
    uint32_t lastSlot = kSabSensorSlots - 1u;
    uint64_t nextSeq = 0;
  };

  uint64_t nextAllocOff_ = 0;
  uint32_t nextPoolId_ = 1;
  std::unordered_map<uint64_t, SubRing> rings_;
};

}  // namespace gz::ext_render::filament_wasm

#endif  // GZ_EXTERNAL_RENDERER_FILAMENT_WASM_SAB_BRIDGE_HH_
