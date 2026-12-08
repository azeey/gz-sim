/**
 * SharedArrayBuffer (SAB) ring layout matching Phase W2/W3 locked binary contract
 * across `gz-rendering-remote`, `bevy_renderer`, `gz_sim_worker`, and `gzweb`.
 */

export const SAB_MAGIC = 0x475a5342; // "GZSB"
export const SAB_VERSION = 1;
export const SAB_HEADER_BYTES = 512;
export const SAB_WRAP_SENTINEL = 0xffffffff;
export const SAB_BUFFER_KIND = 5; // BufferKind::SharedArrayBuffer

export const SAB_CONTROL_DEFAULT_BYTES = 16 * 1024 * 1024; // 16 MiB
export const SAB_SENSOR_POOL_DEFAULT_BYTES = 64 * 1024 * 1024; // 64 MiB

// Int32Array / Uint32Array word indices into the 512-byte sab_control header
export const SAB_HDR_IDX = {
  MAGIC: 0, // byte 0
  VERSION: 1, // byte 4
  SIM_TO_REN_OFF: 2, // byte 8
  SIM_TO_REN_CAP: 3, // byte 12
  REN_TO_SIM_OFF: 4, // byte 16
  REN_TO_SIM_CAP: 5, // byte 20
  FLAGS: 6, // byte 24
  RESERVED: 7, // byte 28
  SIM_TO_REN_WRITE_HEAD: 16, // byte 64
  SIM_TO_REN_READ_TAIL: 32, // byte 128
  SIM_TO_REN_NOTIFY_SEQ: 33, // byte 132
  REN_TO_SIM_WRITE_HEAD: 48, // byte 192
  REN_TO_SIM_READ_TAIL: 64, // byte 256
  REN_TO_SIM_NOTIFY_SEQ: 65, // byte 260
} as const;

export const SAB_MSG_TYPE = {
  SCENE_DELTA: 1,
  CLIENT_DISCONNECT: 2,
  RPC_REQUEST: 3,
  RPC_REPLY: 4,
} as const;

export const SAB_RPC_KIND = {
  NONE: 0,
  HANDSHAKE: 1,
  SNAPSHOT: 2,
  SCENE_META: 3,
  RAY_PICK: 4,
  SENSOR_BATCH: 5,
  VIEWPORT_CONFIG: 6,
  ASSET_BLOB: 7,
  RENDERER_SETTINGS: 8,
} as const;

export type SabRingDirection = "sim_to_ren" | "ren_to_sim";

export interface SabControlHeaderInfo {
  magic: number;
  version: number;
  simToRenOff: number;
  simToRenCap: number;
  renToSimOff: number;
  renToSimCap: number;
  flags: number;
  simToRenWriteHead: number;
  simToRenReadTail: number;
  simToRenNotifySeq: number;
  renToSimWriteHead: number;
  renToSimReadTail: number;
  renToSimNotifySeq: number;
}

export interface SabRingRecord {
  msgType: number;
  rpcKind: number;
  reqId: number;
  payload: Uint8Array;
}

export interface SensorPoolHeaderInfo {
  magic: number;
  version: number;
  poolId: number;
  generation: number;
  bufferKind: number;
  slotCount: number;
  slotSizeBytes: number;
  totalBytes: number;
  latestSlot: number;
  overwriteCount: number;
  slotOffsets: [number, number, number, number];
}

function align4(n: number): number {
  return (n + 3) & ~3;
}

/**
 * Checks whether SharedArrayBuffer is available in the current runtime.
 */
export function isSharedArrayBufferAvailable(): boolean {
  return typeof SharedArrayBuffer !== "undefined";
}

/**
 * Allocates and initializes a standalone `sab_control` SharedArrayBuffer
 * (default 16 MiB) with the locked 512-byte cache-line-aligned GZSB v1 header.
 */
export function createSabControl(
  byteLength: number = SAB_CONTROL_DEFAULT_BYTES,
): SharedArrayBuffer {
  if (!isSharedArrayBufferAvailable()) {
    throw new Error(
      "SharedArrayBuffer is unavailable. Serve with COOP: same-origin and COEP: require-corp.",
    );
  }
  const alignedLen = Math.max(SAB_HEADER_BYTES + 1024, byteLength & ~3);
  const sab = new SharedArrayBuffer(alignedLen);
  initSabControlHeader(sab);
  return sab;
}

/**
 * Writes/resets the locked 512-byte GZSB v1 header on an existing `sab_control`.
 */
export function initSabControlHeader(sab: SharedArrayBuffer): void {
  const totalAligned = sab.byteLength & ~3;
  const half = (totalAligned >>> 1) & ~3;
  const simToRenOff = SAB_HEADER_BYTES;
  const simToRenCap = half - SAB_HEADER_BYTES;
  const renToSimOff = half;
  const renToSimCap = totalAligned - half;

  const u32 = new Uint32Array(sab, 0, SAB_HEADER_BYTES / 4);
  u32.fill(0);

  const i32 = new Int32Array(sab, 0, SAB_HEADER_BYTES / 4);
  u32[SAB_HDR_IDX.VERSION] = SAB_VERSION;
  u32[SAB_HDR_IDX.SIM_TO_REN_OFF] = simToRenOff;
  u32[SAB_HDR_IDX.SIM_TO_REN_CAP] = simToRenCap;
  u32[SAB_HDR_IDX.REN_TO_SIM_OFF] = renToSimOff;
  u32[SAB_HDR_IDX.REN_TO_SIM_CAP] = renToSimCap;
  u32[SAB_HDR_IDX.FLAGS] = 0;
  u32[SAB_HDR_IDX.RESERVED] = 0;

  Atomics.store(i32, SAB_HDR_IDX.SIM_TO_REN_WRITE_HEAD, 0);
  Atomics.store(i32, SAB_HDR_IDX.SIM_TO_REN_READ_TAIL, 0);
  Atomics.store(i32, SAB_HDR_IDX.SIM_TO_REN_NOTIFY_SEQ, 0);
  Atomics.store(i32, SAB_HDR_IDX.REN_TO_SIM_WRITE_HEAD, 0);
  Atomics.store(i32, SAB_HDR_IDX.REN_TO_SIM_READ_TAIL, 0);
  Atomics.store(i32, SAB_HDR_IDX.REN_TO_SIM_NOTIFY_SEQ, 0);

  // Publish magic last with release semantics so readers see initialized layout.
  Atomics.store(i32, SAB_HDR_IDX.MAGIC, SAB_MAGIC | 0);
}

/**
 * Allocates a zero-initialized standalone `sab_sensor_pool` SharedArrayBuffer
 * (default 64 MiB).
 */
export function createSabSensorPool(
  byteLength: number = SAB_SENSOR_POOL_DEFAULT_BYTES,
): SharedArrayBuffer {
  if (!isSharedArrayBufferAvailable()) {
    throw new Error(
      "SharedArrayBuffer is unavailable. Serve with COOP: same-origin and COEP: require-corp.",
    );
  }
  return new SharedArrayBuffer(byteLength);
}

/**
 * Reads the current `sab_control` header and ring indices atomically.
 */
export function readSabControlHeader(
  sab: SharedArrayBuffer,
): SabControlHeaderInfo {
  const i32 = new Int32Array(sab, 0, SAB_HEADER_BYTES / 4);
  const u32 = new Uint32Array(sab, 0, SAB_HEADER_BYTES / 4);
  return {
    magic: Atomics.load(i32, SAB_HDR_IDX.MAGIC) >>> 0,
    version: u32[SAB_HDR_IDX.VERSION],
    simToRenOff: u32[SAB_HDR_IDX.SIM_TO_REN_OFF],
    simToRenCap: u32[SAB_HDR_IDX.SIM_TO_REN_CAP],
    renToSimOff: u32[SAB_HDR_IDX.REN_TO_SIM_OFF],
    renToSimCap: u32[SAB_HDR_IDX.REN_TO_SIM_CAP],
    flags: u32[SAB_HDR_IDX.FLAGS],
    simToRenWriteHead: Atomics.load(i32, SAB_HDR_IDX.SIM_TO_REN_WRITE_HEAD) >>> 0,
    simToRenReadTail: Atomics.load(i32, SAB_HDR_IDX.SIM_TO_REN_READ_TAIL) >>> 0,
    simToRenNotifySeq: Atomics.load(i32, SAB_HDR_IDX.SIM_TO_REN_NOTIFY_SEQ),
    renToSimWriteHead: Atomics.load(i32, SAB_HDR_IDX.REN_TO_SIM_WRITE_HEAD) >>> 0,
    renToSimReadTail: Atomics.load(i32, SAB_HDR_IDX.REN_TO_SIM_READ_TAIL) >>> 0,
    renToSimNotifySeq: Atomics.load(i32, SAB_HDR_IDX.REN_TO_SIM_NOTIFY_SEQ),
  };
}

/**
 * Non-blocking SPSC record write into either direction of `sab_control`.
 * Matches the locked 4-byte-aligned `[record_len: u32 LE][6-byte WS header][payload]`
 * format with `0xFFFFFFFF` wrap-to-0 sentinel.
 */
export function writeSabRingRecord(
  sab: SharedArrayBuffer,
  dir: SabRingDirection,
  msgType: number,
  rpcKind: number,
  reqId: number,
  payload: Uint8Array,
): boolean {
  const i32 = new Int32Array(sab, 0, SAB_HEADER_BYTES / 4);
  const u32 = new Uint32Array(sab, 0, SAB_HEADER_BYTES / 4);
  const off =
    dir === "sim_to_ren"
      ? u32[SAB_HDR_IDX.SIM_TO_REN_OFF]
      : u32[SAB_HDR_IDX.REN_TO_SIM_OFF];
  const cap =
    dir === "sim_to_ren"
      ? u32[SAB_HDR_IDX.SIM_TO_REN_CAP]
      : u32[SAB_HDR_IDX.REN_TO_SIM_CAP];
  const headIdx =
    dir === "sim_to_ren"
      ? SAB_HDR_IDX.SIM_TO_REN_WRITE_HEAD
      : SAB_HDR_IDX.REN_TO_SIM_WRITE_HEAD;
  const tailIdx =
    dir === "sim_to_ren"
      ? SAB_HDR_IDX.SIM_TO_REN_READ_TAIL
      : SAB_HDR_IDX.REN_TO_SIM_READ_TAIL;
  const notifyIdx =
    dir === "sim_to_ren"
      ? SAB_HDR_IDX.SIM_TO_REN_NOTIFY_SEQ
      : SAB_HDR_IDX.REN_TO_SIM_NOTIFY_SEQ;

  const recordLen = 6 + payload.byteLength;
  const slotBytes = align4(4 + recordLen);
  if (slotBytes + 4 > cap) {
    return false;
  }

  let head = Atomics.load(i32, headIdx) >>> 0;
  const tail = Atomics.load(i32, tailIdx) >>> 0;
  const dv = new DataView(sab, off, cap);
  const bytes = new Uint8Array(sab, off, cap);

  // Check if record fits before end of buffer; otherwise emit wrap sentinel.
  if (head + slotBytes > cap) {
    // Need room at [0..slotBytes + 4) before tail, and need tail > 0 so head != tail.
    if (tail === 0 || slotBytes + 4 > tail) {
      return false;
    }
    if (head + 4 <= cap) {
      dv.setUint32(head, SAB_WRAP_SENTINEL, true);
    }
    head = 0;
  } else if (head < tail && head + slotBytes + 4 > tail) {
    return false;
  } else if (head >= tail && head + slotBytes === cap && tail === 0) {
    return false;
  }

  dv.setUint32(head, recordLen, true);
  bytes[head + 4] = msgType & 0xff;
  bytes[head + 5] = rpcKind & 0xff;
  dv.setUint32(head + 6, reqId >>> 0, true);
  bytes.set(payload, head + 10);

  let nextHead = head + slotBytes;
  if (nextHead >= cap) {
    nextHead = 0;
  }

  Atomics.store(i32, headIdx, nextHead | 0);
  Atomics.add(i32, notifyIdx, 1);
  Atomics.notify(i32, notifyIdx, 1);
  return true;
}

/**
 * Non-blocking SPSC record read from either direction of `sab_control`.
 */
export function readSabRingRecord(
  sab: SharedArrayBuffer,
  dir: SabRingDirection,
): SabRingRecord | null {
  const i32 = new Int32Array(sab, 0, SAB_HEADER_BYTES / 4);
  const u32 = new Uint32Array(sab, 0, SAB_HEADER_BYTES / 4);
  const off =
    dir === "sim_to_ren"
      ? u32[SAB_HDR_IDX.SIM_TO_REN_OFF]
      : u32[SAB_HDR_IDX.REN_TO_SIM_OFF];
  const cap =
    dir === "sim_to_ren"
      ? u32[SAB_HDR_IDX.SIM_TO_REN_CAP]
      : u32[SAB_HDR_IDX.REN_TO_SIM_CAP];
  const headIdx =
    dir === "sim_to_ren"
      ? SAB_HDR_IDX.SIM_TO_REN_WRITE_HEAD
      : SAB_HDR_IDX.REN_TO_SIM_WRITE_HEAD;
  const tailIdx =
    dir === "sim_to_ren"
      ? SAB_HDR_IDX.SIM_TO_REN_READ_TAIL
      : SAB_HDR_IDX.REN_TO_SIM_READ_TAIL;

  const head = Atomics.load(i32, headIdx) >>> 0;
  let tail = Atomics.load(i32, tailIdx) >>> 0;
  if (head === tail) {
    return null;
  }

  const dv = new DataView(sab, off, cap);
  const bytes = new Uint8Array(sab, off, cap);

  if (tail + 4 > cap) {
    tail = 0;
    if (head === tail) {
      Atomics.store(i32, tailIdx, 0);
      return null;
    }
  }

  let recordLen = dv.getUint32(tail, true);
  if (recordLen === SAB_WRAP_SENTINEL) {
    tail = 0;
    if (head === tail) {
      Atomics.store(i32, tailIdx, 0);
      return null;
    }
    recordLen = dv.getUint32(tail, true);
  }

  if (recordLen < 6 || tail + 4 + recordLen > cap) {
    return null;
  }

  const msgType = bytes[tail + 4];
  const rpcKind = bytes[tail + 5];
  const reqId = dv.getUint32(tail + 6, true);
  const payload = new Uint8Array(recordLen - 6);
  payload.set(bytes.subarray(tail + 10, tail + 4 + recordLen));

  let nextTail = tail + align4(4 + recordLen);
  if (nextTail >= cap) {
    nextTail = 0;
  }
  Atomics.store(i32, tailIdx, nextTail | 0);

  return { msgType, rpcKind, reqId, payload };
}

/**
 * Reads a 256-byte `SensorBufferPoolHeader` at `byteOffset` in `sab_sensor_pool`.
 */
export function readSensorPoolHeader(
  sabSensorPool: SharedArrayBuffer,
  byteOffset: number,
): SensorPoolHeaderInfo | null {
  if (byteOffset < 0 || byteOffset + 256 > sabSensorPool.byteLength) {
    return null;
  }
  const dv = new DataView(sabSensorPool, byteOffset, 256);
  const i32 = new Int32Array(sabSensorPool, byteOffset, 64);
  const magic = dv.getUint32(0, true);
  if (magic !== SAB_MAGIC) {
    return null;
  }
  const readU64 = (off: number) =>
    dv.getUint32(off, true) + dv.getUint32(off + 4, true) * 0x100000000;

  return {
    magic,
    version: dv.getUint32(4, true),
    poolId: dv.getUint32(8, true),
    generation: dv.getUint32(12, true),
    bufferKind: dv.getUint32(16, true),
    slotCount: dv.getUint32(20, true),
    slotSizeBytes: readU64(24),
    totalBytes: readU64(32),
    latestSlot: Atomics.load(i32, 10) >>> 0, // byte 40
    overwriteCount: Atomics.load(i32, 11) >>> 0, // byte 44
    slotOffsets: [
      readU64(128),
      readU64(136),
      readU64(144),
      readU64(152),
    ],
  };
}
