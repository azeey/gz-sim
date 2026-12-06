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
#include "SabBridge.hh"

#include <emscripten.h>

extern "C"
{

EM_JS(int, js_sab_control_is_ready, (), {
  const s = globalThis.__gzFilamentSab;
  return (s && s.ctrl && s.ctrl.sab) ? 1 : 0;
});

EM_JS(int, js_sab_sensor_pool_is_ready, (), {
  const s = globalThis.__gzFilamentSab;
  return (s && s.pool && s.pool.sab) ? 1 : 0;
});

EM_JS(double, js_sab_sensor_pool_byte_length, (), {
  const s = globalThis.__gzFilamentSab;
  return (s && s.pool && s.pool.sab) ? s.pool.sab.byteLength : 0;
});

EM_JS(int, js_sab_control_pop_record, (uint32_t *outPtrPtr), {
  const s = globalThis.__gzFilamentSab;
  if (!s || !s.ctrl) return 0;
  const c = s.ctrl;
  const i32 = c.i32;
  const u8 = c.u8;
  const cap = c.s2rCap;
  const base = c.s2rOff;

  for (let guard = 0; guard < 8; ++guard) {
    const head = Atomics.load(i32, 16) >>> 0;
    const tail = Atomics.load(i32, 32) >>> 0;
    if (tail === head) return 0;
    if (tail >= cap || (tail & 3) !== 0) {
      Atomics.store(i32, 32, head | 0);
      return -1;
    }
    const p = base + tail;
    const rawLen = (u8[p] | (u8[p + 1] << 8) | (u8[p + 2] << 16) | (u8[p + 3] << 24)) >>> 0;
    if (rawLen === 0xFFFFFFFF) {
      Atomics.store(i32, 32, 0);
      continue;
    }
    const total = ((4 + rawLen + 3) & ~3) >>> 0;
    if (rawLen === 0 || total > cap - tail) {
      Atomics.store(i32, 32, head | 0);
      return -1;
    }
    const dst = _malloc(rawLen);
    if (!dst) return -1;
    HEAPU8.set(u8.subarray(p + 4, p + 4 + rawLen), dst);
    const nextRaw = (tail + total) >>> 0;
    const nextTail = (nextRaw === cap) ? 0 : nextRaw;
    Atomics.store(i32, 32, nextTail | 0);
    HEAPU32[outPtrPtr >>> 2] = dst >>> 0;
    return rawLen | 0;
  }
  return 0;
});

EM_JS(int, js_sab_control_push_reply, (int msgType, int rpcKind, uint32_t reqId, const uint8_t *payloadPtr, uint32_t payloadLen), {
  const s = globalThis.__gzFilamentSab;
  if (!s || !s.ctrl) return 0;
  const c = s.ctrl;
  const i32 = c.i32;
  const u8 = c.u8;
  const cap = c.r2sCap;
  const base = c.r2sOff;

  const recLen = (6 + payloadLen) >>> 0;
  const total = ((4 + recLen + 3) & ~3) >>> 0;
  if (total >= cap) return 0;

  const head = Atomics.load(i32, 48) >>> 0;
  const tail = Atomics.load(i32, 64) >>> 0;
  if (head >= cap || tail >= cap || (head & 3) !== 0 || (tail & 3) !== 0) return 0;

  let wrapAt = -1;
  let writePos = 0;
  let newHead = 0;

  if (head >= tail) {
    const rem = (cap - head) >>> 0;
    if (total < rem) {
      writePos = head;
      newHead = (head + total) >>> 0;
    } else if (total === rem && tail > 0) {
      writePos = head;
      newHead = 0;
    } else if (total < tail) {
      wrapAt = head;
      writePos = 0;
      newHead = total;
    } else {
      return 0;
    }
  } else {
    if (total < ((tail - head) >>> 0)) {
      writePos = head;
      newHead = (head + total) >>> 0;
    } else {
      return 0;
    }
  }

  if (wrapAt >= 0) {
    const wp = base + wrapAt;
    u8[wp] = 0xFF; u8[wp + 1] = 0xFF; u8[wp + 2] = 0xFF; u8[wp + 3] = 0xFF;
  }

  const dst = base + writePos;
  u8[dst + 0] = recLen & 0xFF;
  u8[dst + 1] = (recLen >>> 8) & 0xFF;
  u8[dst + 2] = (recLen >>> 16) & 0xFF;
  u8[dst + 3] = (recLen >>> 24) & 0xFF;
  u8[dst + 4] = msgType & 0xFF;
  u8[dst + 5] = rpcKind & 0xFF;
  u8[dst + 6] = reqId & 0xFF;
  u8[dst + 7] = (reqId >>> 8) & 0xFF;
  u8[dst + 8] = (reqId >>> 16) & 0xFF;
  u8[dst + 9] = (reqId >>> 24) & 0xFF;
  if (payloadLen > 0 && payloadPtr) {
    u8.set(HEAPU8.subarray(payloadPtr, payloadPtr + payloadLen), dst + 10);
  }

  Atomics.store(i32, 48, newHead | 0);
  Atomics.add(i32, 65, 1);
  Atomics.notify(i32, 65, 1);
  return 1;
});

EM_JS(void, js_sab_sensor_init_header, (uint32_t baseOff, uint32_t poolId, uint32_t generation, uint32_t slotSize, uint32_t totalBytes), {
  const s = globalThis.__gzFilamentSab;
  if (!s || !s.pool) return;
  const i32 = s.pool.i32;
  const u8 = s.pool.u8;
  u8.fill(0, baseOff, baseOff + 256);

  const h = (baseOff >>> 2) >>> 0;
  const writeU64 = (byteOff, val) => {
    const idx = (byteOff >>> 2) >>> 0;
    const lo = (val >>> 0) | 0;
    const hi = Math.floor(val / 4294967296) | 0;
    Atomics.store(i32, idx, lo);
    Atomics.store(i32, idx + 1, hi);
  };

  Atomics.store(i32, h + 1, 1);
  Atomics.store(i32, h + 2, poolId | 0);
  Atomics.store(i32, h + 3, generation | 0);
  Atomics.store(i32, h + 4, 5);
  Atomics.store(i32, h + 5, 4);
  writeU64(baseOff + 24, slotSize);
  writeU64(baseOff + 32, totalBytes);
  Atomics.store(i32, h + 10, 4);
  Atomics.store(i32, h + 11, 0);
  for (let i = 0; i < 4; ++i) {
    writeU64(baseOff + 128 + i * 8, 256 + i * slotSize);
  }
  Atomics.store(i32, h, 0x475A5342 | 0);
});

EM_JS(uint32_t, js_sab_sensor_begin_write, (uint32_t baseOff, uint32_t lastSlot), {
  const s = globalThis.__gzFilamentSab;
  if (!s || !s.pool) return 4;
  const i32 = s.pool.i32;
  const h = (baseOff >>> 2) >>> 0;
  const latest = Atomics.load(i32, h + 10) >>> 0;

  for (let pass = 0; pass < 2; ++pass) {
    for (let step = 1; step <= 4; ++step) {
      const cand = ((lastSlot + step) & 3) >>> 0;
      if (pass === 0 && cand === latest) continue;
      if (Atomics.load(i32, h + 16 + cand) !== 0 ||
          Atomics.load(i32, h + 20 + cand) !== 0) {
        continue;
      }
      Atomics.store(i32, h + 20 + cand, 1);
      if (Atomics.load(i32, h + 16 + cand) === 0) {
        return cand;
      }
      Atomics.store(i32, h + 20 + cand, 0);
    }
  }
  const fallback = ((lastSlot + 1) & 3) >>> 0;
  Atomics.add(i32, h + 11, 1);
  Atomics.store(i32, h + 20 + fallback, 1);
  return fallback;
});

EM_JS(void, js_sab_sensor_copy_bytes, (uint32_t absDstOff, const uint8_t *srcPtr, uint32_t len), {
  const s = globalThis.__gzFilamentSab;
  if (!s || !s.pool || !srcPtr || len === 0) return;
  s.pool.u8.set(HEAPU8.subarray(srcPtr, srcPtr + len), absDstOff >>> 0);
});

EM_JS(void, js_sab_sensor_end_write, (uint32_t baseOff, uint32_t slot, uint32_t seqLo, uint32_t seqHi), {
  const s = globalThis.__gzFilamentSab;
  if (!s || !s.pool) return;
  const i32 = s.pool.i32;
  const h = (baseOff >>> 2) >>> 0;
  const seqIdx = ((baseOff + 96 + slot * 8) >>> 2) >>> 0;
  Atomics.store(i32, seqIdx, seqLo | 0);
  Atomics.store(i32, seqIdx + 1, seqHi | 0);
  Atomics.store(i32, h + 20 + slot, 0);
  Atomics.store(i32, h + 10, slot | 0);
});

EM_JS(void, js_sab_sensor_abort_write, (uint32_t baseOff, uint32_t slot), {
  const s = globalThis.__gzFilamentSab;
  if (!s || !s.pool) return;
  const i32 = s.pool.i32;
  const h = (baseOff >>> 2) >>> 0;
  Atomics.store(i32, h + 20 + slot, 0);
});

}  // extern "C"
