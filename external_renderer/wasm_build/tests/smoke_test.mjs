#!/usr/bin/env node
/**
 * Phase W3 Automated Worker Smoke Test:
 * Spawns a real Node.js `worker_threads.Worker` hosting our Emscripten
 * `dist/gz_sim_worker.{js,wasm}` (real MuJoCo 3.11.0 + real gz-physics-mujoco
 * + real sdformat + real gz-rendering-remote SAB rings + MessagePort shim),
 * paired concurrently with a main-thread mock Bevy renderer communicating ONLY
 * via standalone `sab_control` (16 MiB) + `sab_sensor_pool` (64 MiB) + `MessagePort`.
 *
 * Verifies:
 *  1. `shapes.sdf`: Handshake + GZR2 SceneDeltaBatch + MuJoCo gravity dropping
 *     sphere to z ~= 0.50m + >100% RTF benchmark + EntityWrench moving dynamic
 *     box along +X + Pause/Step/Reset over MessagePort.
 *  2. `damaged_helmet.sdf`: Hot world switch emitting MeshUri (`DamagedHelmet.glb`)
 *     GZR2 SceneDeltaBatch.
 *  3. `mobile_robot_sensors.sdf`: Articulated DiffDrive `/cmd_vel` driving robot
 *     forward + SensorBatchTrigger over `sab_control` -> concurrent mock Bevy
 *     writing RGB (320x240 RGBA), Depth (320x240 f32), and 3D Lidar (640x16
 *     PF_FLOAT32_RGB) into `sab_sensor_pool` 4-slot Dekker rings (`BufferKind=5`)
 *     -> Worker `Atomics.wait()` waking, pinning & reading exact sensor frames
 *     with 0 leaked pins, and publishing all 3 streams over `MessagePort`.
 */

import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { Worker, MessageChannel } from "node:worker_threads";

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const WASM_BUILD_DIR = path.resolve(__dirname, "..");
const DIST_JS = path.join(WASM_BUILD_DIR, "dist/gz_sim_worker.js");
const WORLDS_DIR = path.join(WASM_BUILD_DIR, "worlds");

// Constants matching locked #204 / #206 contract
const SAB_MAGIC = 0x475a5342; // "GZSB"
const GZR2_MAGIC = 0x475a5232; // "GZR2"
const WRAP_SENTINEL = 0xffffffff;
const BUFFER_KIND_SAB = 5;
const PF_FLOAT32_R = 8;
const PF_FLOAT32_RGB = 10;
const PF_R8G8B8A8 = 12;

const IDX_S2R_WRITE = 16;  // byte 64
const IDX_S2R_READ = 32;   // byte 128
const IDX_S2R_SEQ = 33;    // byte 132
const IDX_R2S_WRITE = 48;  // byte 192
const IDX_R2S_READ = 64;   // byte 256
const IDX_R2S_SEQ = 65;    // byte 260

function align4(n) {
  return (n + 3) & ~3;
}
function align64(n) {
  return (n + 63) & ~63;
}
function align256(n) {
  return (n + 255) & ~255;
}

function createSabControl(bytes = 16 * 1024 * 1024) {
  const sab = new SharedArrayBuffer(bytes);
  const u32 = new Uint32Array(sab);
  const half = (bytes >>> 1) & ~3;
  u32[0] = SAB_MAGIC;
  u32[1] = 1; // version
  u32[2] = 512; // sim_to_ren_off
  u32[3] = half - 512; // sim_to_ren_cap
  u32[4] = half; // ren_to_sim_off
  u32[5] = (bytes & ~3) - half; // ren_to_sim_cap
  u32[6] = 0; // flags
  u32[7] = 0; // reserved
  return sab;
}

function popSimToRen(sab) {
  const u32 = new Uint32Array(sab);
  const i32 = new Int32Array(sab);
  const u8 = new Uint8Array(sab);
  const off = u32[2];
  const cap = u32[3];
  const wh = Atomics.load(i32, IDX_S2R_WRITE) >>> 0;
  let rt = Atomics.load(i32, IDX_S2R_READ) >>> 0;
  if (rt === wh) return null;
  if (cap - rt < 4) rt = 0;
  const dv = new DataView(sab);
  let recLen = dv.getUint32(off + rt, true);
  if (recLen === WRAP_SENTINEL) {
    rt = 0;
    if (rt === wh) return null;
    recLen = dv.getUint32(off + rt, true);
  }
  const frame = new Uint8Array(recLen);
  frame.set(u8.subarray(off + rt + 4, off + rt + 4 + recLen));
  let nextRt = rt + align4(4 + recLen);
  if (nextRt >= cap) nextRt = 0;
  Atomics.store(i32, IDX_S2R_READ, nextRt | 0);
  Atomics.notify(i32, IDX_S2R_READ, 1);

  return {
    msgType: frame[0],
    rpcKind: frame[1],
    reqId: new DataView(frame.buffer).getUint32(2, true),
    payload: frame.subarray(6),
  };
}

function pushRenToSim(sab, msgType, rpcKind, reqId, payload) {
  const u32 = new Uint32Array(sab);
  const i32 = new Int32Array(sab);
  const u8 = new Uint8Array(sab);
  const dv = new DataView(sab);
  const off = u32[4];
  const cap = u32[5];
  const recLen = 6 + payload.byteLength;
  const need = align4(4 + recLen);

  let wh = Atomics.load(i32, IDX_R2S_WRITE) >>> 0;
  const rt = Atomics.load(i32, IDX_R2S_READ) >>> 0;
  if (wh + need > cap) {
    if (cap - wh >= 4) dv.setUint32(off + wh, WRAP_SENTINEL, true);
    wh = 0;
  }
  if (wh < rt && rt - wh <= need) {
    throw new Error("ren_to_sim ring full");
  }
  dv.setUint32(off + wh, recLen, true);
  u8[off + wh + 4] = msgType;
  u8[off + wh + 5] = rpcKind;
  dv.setUint32(off + wh + 6, reqId >>> 0, true);
  u8.set(payload, off + wh + 10);

  let nextWh = wh + need;
  if (nextWh >= cap) nextWh = 0;
  Atomics.store(i32, IDX_R2S_WRITE, nextWh | 0);
  Atomics.add(i32, IDX_R2S_SEQ, 1);
  Atomics.notify(i32, IDX_R2S_SEQ, 1);
}

// ---------------------------------------------------------------------------
// Minimal GZR2 Wire Protocol v2 encoder/decoder for Mock Bevy Renderer
// ---------------------------------------------------------------------------
class Gzr2Writer {
  constructor(cap = 4096) {
    this.buf = new Uint8Array(cap);
    this.dv = new DataView(this.buf.buffer);
    this.pos = 0;
  }
  ensure(n) {
    if (this.pos + n <= this.buf.byteLength) return;
    let next = this.buf.byteLength * 2;
    while (next < this.pos + n) next *= 2;
    const grown = new Uint8Array(next);
    grown.set(this.buf);
    this.buf = grown;
    this.dv = new DataView(this.buf.buffer);
  }
  u8(v) { this.ensure(1); this.buf[this.pos++] = v & 0xff; }
  u16(v) { this.ensure(2); this.dv.setUint16(this.pos, v, true); this.pos += 2; }
  u32(v) { this.ensure(4); this.dv.setUint32(this.pos, v >>> 0, true); this.pos += 4; }
  i32(v) { this.ensure(4); this.dv.setInt32(this.pos, v | 0, true); this.pos += 4; }
  u64(v) { this.ensure(8); this.dv.setBigUint64(this.pos, BigInt(v), true); this.pos += 8; }
  f32(v) { this.ensure(4); this.dv.setFloat32(this.pos, v, true); this.pos += 4; }
  f64(v) { this.ensure(8); this.dv.setFloat64(this.pos, v, true); this.pos += 8; }
  bytes(arr) { this.ensure(arr.byteLength); this.buf.set(arr, this.pos); this.pos += arr.byteLength; }
  str(s) {
    const enc = new TextEncoder().encode(s);
    this.u32(enc.byteLength);
    this.bytes(enc);
  }
  beginMsg(msgType) {
    this.u32(GZR2_MAGIC);
    this.u16(2);
    this.u16(msgType);
    this.u32(0);
    this.u32(0); // patched in finish()
  }
  finish() {
    this.dv.setUint32(12, this.pos - 16, true);
    return this.buf.slice(0, this.pos);
  }
}

function encodeHandshakeReply(clientId, worldEpoch) {
  const w = new Gzr2Writer(256);
  w.beginMsg(2); // HandshakeReply
  w.u16(2); // protocol_version
  w.u8(1); // accepted
  w.u8(1); // authoritative_present
  w.u64(clientId);
  w.u64(worldEpoch);
  w.u64(0); // capabilities_mask
  w.u32(1); // supported_transports (SHM)
  w.bytes(new Uint8Array(16)); // gpu_uuid
  w.str("mock-bevy-webgpu-sab");
  w.str("");
  return w.finish();
}

function decodeSensorBatchTrigger(payload) {
  const dv = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
  const magic = dv.getUint32(0, true);
  const msgType = dv.getUint16(6, true);
  assert.equal(magic, GZR2_MAGIC, "SensorBatchTrigger magic");
  assert.equal(msgType, 12, "SensorBatchTrigger MsgType == 12");
  let p = 16;
  const clientId = dv.getBigUint64(p, true); p += 8;
  const worldEpoch = dv.getBigUint64(p, true); p += 8;
  const batchSeq = dv.getBigUint64(p, true); p += 8;
  const simTime = dv.getFloat64(p, true); p += 8;
  const count = dv.getUint32(p, true); p += 4;
  const items = [];
  for (let i = 0; i < count; i++) {
    const sensorId = dv.getBigUint64(p, true); p += 8;
    p += 7 * 8; // Pose3d
    const outputMask = dv.getUint32(p, true); p += 4;
    const width = dv.getUint32(p, true); p += 4;
    const height = dv.getUint32(p, true); p += 4;
    items.push({ sensorId, outputMask, width, height });
  }
  return { clientId, worldEpoch, batchSeq, simTime, items };
}

function writeExtBufDesc(w, d) {
  if (!d) {
    w.u8(0); // InlineCpu
    return;
  }
  w.u8(d.kind);
  w.u32(d.poolId);
  w.u32(d.slotIndex);
  w.u32(d.generation);
  w.u64(d.frameSeq);
  w.u64(d.byteOffset);
  w.u64(d.byteLength);
  w.u32(d.width);
  w.u32(d.height);
  w.u32(d.strideBytes);
  w.u32(d.pixelFormat);
  w.u32(0); // iosurface_id
  w.i32(-1); // dma_buf_fd
  w.u64(0); // sync_timeline_val
  w.str(d.poolName);
}

function encodeSensorBatchResult(worldEpoch, batchSeq, simTime, results) {
  const w = new Gzr2Writer(1024);
  w.beginMsg(13); // SensorBatchResult
  w.u64(worldEpoch);
  w.u64(batchSeq);
  w.f64(simTime);
  w.u32(results.length);
  for (const r of results) {
    w.u64(r.sensorId);
    w.u8(r.kind);
    w.u32(r.width);
    w.u32(r.height);
    w.u32(r.outputMask);
    w.u32(r.pixelFormat);
    w.f32(1.5); // render_ms
    // Empty inline vectors (all data zero-copy in sab_sensor_pool!)
    w.u32(0); // rgb_data
    w.u32(0); // depth_data
    w.u32(0); // intensity_data
    w.u32(0); // return_index_data
    w.u32(0); // semantic_id_data
    w.u32(0); // thermal_data
    writeExtBufDesc(w, r.rgbBuf || null);
    writeExtBufDesc(w, r.depthBuf || null);
    writeExtBufDesc(w, null); // intensity_buf
    writeExtBufDesc(w, null); // thermal_buf
    writeExtBufDesc(w, null); // semantic_buf
  }
  return w.finish();
}

// ---------------------------------------------------------------------------
// 4-Slot SensorBufferPool Writer inside `sab_sensor_pool` (exact #204/#206 ABI)
// ---------------------------------------------------------------------------
class SabSensorPoolSubRing {
  constructor(sab, poolOffset, poolId, slotBytes) {
    this.sab = sab;
    this.poolOffset = align256(poolOffset);
    this.poolId = poolId;
    this.generation = 1;
    this.slotBytes = align64(slotBytes);
    this.totalBytes = 256 + this.slotBytes * 4;
    this.poolName = `sab:${this.poolOffset}:${this.totalBytes}`;
    this.frameSeq = 0;
    this.nextSlot = 0;

    const dv = new DataView(sab, this.poolOffset, 256);
    dv.setUint32(0, SAB_MAGIC, true);
    dv.setUint32(4, 1, true);
    dv.setUint32(8, this.poolId, true);
    dv.setUint32(12, this.generation, true);
    dv.setUint32(16, BUFFER_KIND_SAB, true);
    dv.setUint32(20, 4, true);
    dv.setBigUint64(24, BigInt(this.slotBytes), true);
    dv.setBigUint64(32, BigInt(this.totalBytes), true);
    dv.setUint32(40, 4, true); // latest_slot = none
    dv.setUint32(44, 0, true); // overwrite_count
    for (let s = 0; s < 4; s++) {
      dv.setBigUint64(128 + s * 8, BigInt(256 + s * this.slotBytes), true);
    }
  }

  writeSlot(fillFn) {
    const i32 = new Int32Array(this.sab);
    const baseIdx = this.poolOffset >>> 2;
    const slot = this.nextSlot % 4;
    this.nextSlot++;
    const writingIdx = baseIdx + 20 + slot;
    const seqLoIdx = baseIdx + 24 + slot * 2;
    const seqHiIdx = seqLoIdx + 1;

    Atomics.store(i32, writingIdx, 1);
    const slotRelOff = 256 + slot * this.slotBytes;
    const result = fillFn(slot, slotRelOff, this.poolOffset + slotRelOff);
    this.frameSeq++;
    Atomics.store(i32, seqLoIdx, this.frameSeq >>> 0);
    Atomics.store(i32, seqHiIdx, 0);
    Atomics.store(i32, writingIdx, 0);
    Atomics.store(i32, baseIdx + 10, slot); // latest_slot
    return { slot, slotRelOff, frameSeq: this.frameSeq, ...result };
  }

  totalPinCount() {
    const i32 = new Int32Array(this.sab);
    const baseIdx = this.poolOffset >>> 2;
    let sum = 0;
    for (let s = 0; s < 4; s++) {
      sum += Atomics.load(i32, baseIdx + 16 + s);
    }
    return sum;
  }
}

// ---------------------------------------------------------------------------
// Inline Node Worker harness executing our real `dist/gz_sim_worker.js`
// ---------------------------------------------------------------------------
const WORKER_HARNESS_CODE = `
const { parentPort, workerData } = require('node:worker_threads');
const createGzSimWasm = require(workerData.distJs);

let mod = null;
let port = null;

function postPort(msg, transfer) {
  if (!port) return;
  if (transfer && transfer.length) port.postMessage(msg, transfer);
  else port.postMessage(msg);
}

globalThis.__gzPostPortJson = (jsonStr) => {
  postPort(JSON.parse(jsonStr));
};
globalThis.__gzPostRgbFrame = (topic, msgType, width, height, pixelFmt, bytes) => {
  postPort({ type: 'pub', topic, msg_type: msgType, data: { width, height, pixel_format: pixelFmt, data: bytes } }, [bytes.buffer]);
};
globalThis.__gzPostDepthFrame = (topic, msgType, width, height, minDepth, maxDepth, floats) => {
  postPort({ type: 'pub', topic, msg_type: msgType, data: { width, height, min_depth: minDepth, max_depth: maxDepth, data: floats } }, [floats.buffer]);
};
globalThis.__gzPostLidarFrame = (topic, msgType, width, height, hMin, hMax, vMin, vMax, rangeMin, rangeMax, ranges, points) => {
  const transfer = [];
  if (ranges) transfer.push(ranges.buffer);
  if (points) transfer.push(points.buffer);
  postPort({
    type: 'pub', topic, msg_type: msgType,
    data: { width, height, h_min: hMin, h_max: hMax, v_min: vMin, v_max: vMax, range_min: rangeMin, range_max: rangeMax, ranges, points }
  }, transfer);
};

async function init(msg) {
  globalThis.__gzSabControl = msg.sabControl;
  globalThis.__gzSabSensorPool = msg.sabSensorPool;
  port = msg.port;
  mod = await createGzSimWasm();
  mod._gz_wasm_set_sensor_timeout_ms(2000);
  port.on('message', (pmsg) => {
    if (pmsg && pmsg.type === 'load_world') {
      if (typeof mod._gz_wasm_clear_virtual_files === 'function') {
        mod._gz_wasm_clear_virtual_files();
      }
      if (Array.isArray(pmsg.virtualFiles) && typeof mod._gz_wasm_add_virtual_file === 'function') {
        for (const vf of pmsg.virtualFiles) {
          if (!vf || !vf.path || !vf.bytes) continue;
          const u8 = vf.bytes instanceof Uint8Array ? vf.bytes : new Uint8Array(vf.bytes);
          const ptr = mod._malloc(Math.max(1, u8.byteLength));
          if (u8.byteLength > 0) mod.HEAPU8.set(u8, ptr);
          mod.ccall('gz_wasm_add_virtual_file', 'number', ['string', 'number', 'number'], [String(vf.path), ptr, u8.byteLength >>> 0]);
          mod._free(ptr);
        }
      }
      const ok = mod.ccall('gz_wasm_load_sdf', 'number', ['string', 'string', 'number'], [pmsg.sdfXml, pmsg.assetBaseUrl || '', pmsg.paused ? 1 : 0]);
      parentPort.postMessage({ type: 'cmd_done', cmd: 'load_world', ok });
    } else if (pmsg && pmsg.type === '__step') {
      const t0 = performance.now();
      mod._gz_wasm_step(pmsg.steps >>> 0, pmsg.realDt || 0.016, pmsg.force ? 1 : 0);
      const elapsedMs = performance.now() - t0;
      const stats = JSON.parse(mod.UTF8ToString(mod._gz_wasm_get_stats_json()));
      const poses = JSON.parse(mod.UTF8ToString(mod._gz_wasm_get_poses_json()));
      parentPort.postMessage({ type: 'step_done', id: pmsg.id, elapsedMs, stats, poses });
    } else {
      mod.ccall('gz_wasm_handle_port_message', null, ['string'], [JSON.stringify(pmsg)]);
    }
  });
  const ok = mod.ccall('gz_wasm_load_sdf', 'number', ['string', 'string', 'number'], [msg.sdfXml, msg.assetBaseUrl || '', msg.paused ? 1 : 0]);
  parentPort.postMessage({ type: 'init_done', ok });
}

parentPort.on('message', (msg) => {
  if (msg && msg.type === 'init') {
    init(msg).catch((err) => parentPort.postMessage({ type: 'fatal', error: String(err && err.stack || err) }));
  }
});
`;

async function main() {
  assert.ok(fs.existsSync(DIST_JS), `Missing built worker: ${DIST_JS}`);
  const shapesXml = fs.readFileSync(path.join(WORLDS_DIR, "shapes.sdf"), "utf8");
  const helmetXml = fs.readFileSync(path.join(WORLDS_DIR, "damaged_helmet.sdf"), "utf8");
  const robotXml = fs.readFileSync(path.join(WORLDS_DIR, "mobile_robot_sensors.sdf"), "utf8");
  const warehouseXml = fs.readFileSync(path.join(WORLDS_DIR, "warehouse_intralogistics.sdf"), "utf8");

  const sabControl = createSabControl(16 * 1024 * 1024);
  const sabSensorPool = new SharedArrayBuffer(64 * 1024 * 1024);

  // Allocate two 4-slot sensor sub-rings inside sab_sensor_pool
  const rgbdSlotBytes = align64(320 * 240 * 4) + align64(320 * 240 * 4); // RGBA + Float32 Depth
  const rgbdRing = new SabSensorPoolSubRing(sabSensorPool, 0, 1, rgbdSlotBytes);
  const lidarSlotBytes = align64(640 * 16 * 3 * 4); // PF_FLOAT32_RGB
  const lidarRing = new SabSensorPoolSubRing(sabSensorPool, align256(rgbdRing.totalBytes), 2, lidarSlotBytes);

  // Telemetry & counters on main-thread Mock Bevy Renderer
  const rendererStats = {
    handshakes: 0,
    deltaBatches: 0,
    sensorTriggers: 0,
    sensorReplies: 0,
    sawDamagedHelmetUri: false,
    sawNavBeaconCyan: false,
    sawNavBeaconGreen: false,
    sawNavBeaconGuiOverlayTag: false,
    sawSensorVisibilityMask: false,
    warehouseUrisSeen: new Set(),
    warehouseLightsSeen: new Set(),
  };

  // Start non-blocking main-thread SAB poller (simulating Bevy WebGPU main thread)
  const poller = setInterval(() => {
    while (true) {
      const rec = popSimToRen(sabControl);
      if (!rec) break;
      const dv = new DataView(rec.payload.buffer, rec.payload.byteOffset, rec.payload.byteLength);
      assert.equal(dv.getUint32(0, true), GZR2_MAGIC, "GZR2 magic mismatch");

      if (rec.msgType === 1) {
        // SceneDeltaBatch
        rendererStats.deltaBatches++;
        const ascii = Buffer.from(rec.payload).toString("latin1");
        if (ascii.includes("DamagedHelmet.glb")) {
          rendererStats.sawDamagedHelmetUri = true;
        }
        if (ascii.includes("nav_goal_cyan_outer")) {
          rendererStats.sawNavBeaconCyan = true;
        }
        if (ascii.includes("nav_goal_green_outer")) {
          rendererStats.sawNavBeaconGreen = true;
        }
        if (ascii.includes("gz:gui_overlay")) {
          rendererStats.sawNavBeaconGuiOverlayTag = true;
        }
        // Check for ~GZ_VISIBILITY_GUI (0xFFFFFFFE LE: fe ff ff ff) on SensorUpsert batches
        if (ascii.includes("rgbd_camera") && Buffer.from(rec.payload).includes(Buffer.from([0xfe, 0xff, 0xff, 0xff]))) {
          rendererStats.sawSensorVisibilityMask = true;
        }
        for (const u of [
          "model://warehouse/simple_warehouse.glb",
          "model://thor_table/thor_table.glb",
          "model://cardboard_box/cardboard_box.glb",
          "model://ur10/meshes/base.glb",
          "model://ur10/meshes/wrist3.glb",
          "model://dingo_d/meshes/diff_chassis.glb",
          "model://dingo_d/meshes/wheel.stl",
          "model://dingo_d/meshes/hokuyo_ust10.stl",
          "model://blue_block/materials/textures/basic_block_blue1_BaseColor.png",
          "model://red_block/materials/textures/basic_block_red1_BaseColor.png",
        ]) {
          if (ascii.includes(u)) rendererStats.warehouseUrisSeen.add(u);
        }
        for (const l of [
          "hall_w0", "hall_e0", "hall_w1", "hall_e1", "hall_w2", "hall_e2",
          "zone_workcell", "zone_forklift", "zone_racks_sw", "zone_pushcart",
        ]) {
          if (ascii.includes(l)) rendererStats.warehouseLightsSeen.add(l);
        }
      } else if (rec.msgType === 3 && rec.rpcKind === 1) {
        // HandshakeRequest
        rendererStats.handshakes++;
        const rep = encodeHandshakeReply(1, 1);
        pushRenToSim(sabControl, 4, 1, rec.reqId, rep);
      } else if (rec.msgType === 3 && rec.rpcKind === 5) {
        // SensorBatchTrigger -> write deterministic RGB/Depth/Lidar frames into sab_sensor_pool!
        rendererStats.sensorTriggers++;
        const trig = decodeSensorBatchTrigger(rec.payload);
        const results = [];
        for (const item of trig.items) {
          if (item.width === 320 && item.height === 240) {
            const rgbLen = 320 * 240 * 4;
            const depthOffInSlot = align64(rgbLen);
            const depthLen = 320 * 240 * 4;
            const wr = rgbdRing.writeSlot((_slot, _slotRelOff, slotAbsOff) => {
              const rgbU8 = new Uint8Array(sabSensorPool, slotAbsOff, rgbLen);
              for (let i = 0; i < 320 * 240; i++) {
                rgbU8[i * 4 + 0] = 42;
                rgbU8[i * 4 + 1] = 180;
                rgbU8[i * 4 + 2] = 240;
                rgbU8[i * 4 + 3] = 255;
              }
              const depthF32 = new Float32Array(sabSensorPool, slotAbsOff + depthOffInSlot, 320 * 240);
              depthF32.fill(3.25);
              return {};
            });
            results.push({
              sensorId: item.sensorId,
              kind: 2, // RgbdCamera
              width: 320,
              height: 240,
              outputMask: item.outputMask,
              pixelFormat: PF_R8G8B8A8,
              rgbBuf: {
                kind: BUFFER_KIND_SAB,
                poolId: rgbdRing.poolId,
                slotIndex: wr.slot,
                generation: rgbdRing.generation,
                frameSeq: wr.frameSeq,
                byteOffset: wr.slotRelOff,
                byteLength: rgbLen,
                width: 320,
                height: 240,
                strideBytes: 320 * 4,
                pixelFormat: PF_R8G8B8A8,
                poolName: rgbdRing.poolName,
              },
              depthBuf: {
                kind: BUFFER_KIND_SAB,
                poolId: rgbdRing.poolId,
                slotIndex: wr.slot,
                generation: rgbdRing.generation,
                frameSeq: wr.frameSeq,
                byteOffset: wr.slotRelOff + depthOffInSlot,
                byteLength: depthLen,
                width: 320,
                height: 240,
                strideBytes: 320 * 4,
                pixelFormat: PF_FLOAT32_R,
                poolName: rgbdRing.poolName,
              },
            });
          } else if (item.width === 640 && item.height === 16) {
            const count = 640 * 16;
            const lidarBytes = count * 3 * 4;
            const wr = lidarRing.writeSlot((_slot, _slotRelOff, slotAbsOff) => {
              const f32 = new Float32Array(sabSensorPool, slotAbsOff, count * 3);
              for (let i = 0; i < count; i++) {
                f32[i * 3 + 0] = 4.5; // range (m)
                f32[i * 3 + 1] = 0.8; // intensity
                f32[i * 3 + 2] = 0.0;
              }
              return {};
            });
            results.push({
              sensorId: item.sensorId,
              kind: 3, // GpuRays
              width: 640,
              height: 16,
              outputMask: item.outputMask,
              pixelFormat: PF_FLOAT32_RGB,
              depthBuf: {
                kind: BUFFER_KIND_SAB,
                poolId: lidarRing.poolId,
                slotIndex: wr.slot,
                generation: lidarRing.generation,
                frameSeq: wr.frameSeq,
                byteOffset: wr.slotRelOff,
                byteLength: lidarBytes,
                width: 640,
                height: 16,
                strideBytes: 640 * 3 * 4,
                pixelFormat: PF_FLOAT32_RGB,
                poolName: lidarRing.poolName,
              },
            });
          }
        }
        const rep = encodeSensorBatchResult(trig.worldEpoch, trig.batchSeq, trig.simTime, results);
        pushRenToSim(sabControl, 4, 5, rec.reqId, rep);
        rendererStats.sensorReplies++;
      }
    }
  }, 2);

  const worker = new Worker(WORKER_HARNESS_CODE, {
    eval: true,
    workerData: { distJs: DIST_JS },
  });

  const channel = new MessageChannel();
  const portEvents = {
    readyWorlds: [],
    sceneInfos: [],
    statsMsgs: [],
    rgbFrames: [],
    depthFrames: [],
    lidarFrames: [],
    odomMsgs: [],
    cmdVelMsgs: [],
    reachedPoseMsgs: [],
    replies: [],
    logs: [],
    errors: [],
  };

  channel.port1.on("message", (msg) => {
    if (!msg) return;
    if (msg.type === "ready") portEvents.readyWorlds.push(msg);
    else if (msg.type === "scene_info") portEvents.sceneInfos.push(msg);
    else if (msg.type === "rep") portEvents.replies.push(msg);
    else if (msg.type === "log") portEvents.logs.push(msg);
    else if (msg.type === "error") portEvents.errors.push(msg);
    else if (msg.type === "pub") {
      if (msg.topic.endsWith("/stats")) portEvents.statsMsgs.push(msg);
      else if (msg.topic.includes("depth")) portEvents.depthFrames.push(msg);
      else if (msg.topic.includes("image") || msg.topic === "/camera") portEvents.rgbFrames.push(msg);
      else if (msg.topic.includes("lidar")) portEvents.lidarFrames.push(msg);
      else if (msg.topic === "/odom" || msg.topic.endsWith("/odometry")) portEvents.odomMsgs.push(msg);
      else if (msg.topic === "/cmd_vel" || msg.topic.endsWith("/cmd_vel")) portEvents.cmdVelMsgs.push(msg);
      else if (msg.topic === "/reached_pose" || msg.topic.endsWith("/reached_pose")) portEvents.reachedPoseMsgs.push(msg);
    }
  });

  const waitWorkerMsg = (pred) =>
    new Promise((resolve, reject) => {
      const timer = setTimeout(() => reject(new Error("Timed out waiting for worker message")), 10000);
      const handler = (m) => {
        if (m && m.type === "fatal") {
          clearTimeout(timer);
          worker.off("message", handler);
          reject(new Error(m.error));
          return;
        }
        if (pred(m)) {
          clearTimeout(timer);
          worker.off("message", handler);
          resolve(m);
        }
      };
      worker.on("message", handler);
    });

  let stepSeq = 1;
  async function stepWorker(steps, realDt = 0.016, force = false) {
    const id = stepSeq++;
    const p = waitWorkerMsg((m) => m && m.type === "step_done" && m.id === id);
    channel.port1.postMessage({ type: "__step", id, steps, realDt, force });
    return p;
  }

  try {
    // -----------------------------------------------------------------------
    // TEST 1: shapes.sdf (MuJoCo gravity, RTF, EntityWrench, Pause/Step/Reset)
    // -----------------------------------------------------------------------
    const initDoneP = waitWorkerMsg((m) => m && m.type === "init_done");
    worker.postMessage(
      { type: "init", sabControl, sabSensorPool, port: channel.port2, sdfXml: shapesXml, paused: false },
      [channel.port2]
    );
    const initRes = await initDoneP;
    assert.equal(initRes.ok, 1, "shapes.sdf failed to load");
    await new Promise((r) => setTimeout(r, 20));

    assert.equal(portEvents.errors.length, 0, `Unexpected worker errors: ${JSON.stringify(portEvents.errors)}`);
    assert.equal(rendererStats.handshakes, 1, "Expected 1 Handshake over sab_control");
    assert.ok(rendererStats.deltaBatches >= 1, "Expected initial SceneDeltaBatch in sab_control");
    assert.equal(portEvents.readyWorlds[0].world, "shapes", "Expected ready world 'shapes'");

    // Step 250 steps (1.0s sim time at dt=0.004) and measure RTF + sphere gravity fall
    const s1 = await stepWorker(250, 0.25);
    const spherePose1 = s1.poses.pose.find((p) => p.name === "sphere");
    const boxPose1 = s1.poses.pose.find((p) => p.name === "box");
    const benchRtf = (250 * 0.004) / (s1.elapsedMs / 1000);
    console.log(
      `[TEST 1a] shapes.sdf: 250 MuJoCo steps (1.0s sim) in ${s1.elapsedMs.toFixed(1)} ms ` +
      `(compute RTF = ${(benchRtf * 100).toFixed(0)}%), sphere.z=${spherePose1.position.z.toFixed(3)}m`
    );
    assert.ok(benchRtf > 1.0, `Expected compute RTF > 100%, got ${(benchRtf * 100).toFixed(1)}%`);
    assert.ok(
      spherePose1.position.z > 0.42 && spherePose1.position.z < 0.62,
      `Sphere should fall from 1.8m and settle at ~0.50m, got z=${spherePose1.position.z}`
    );

    // Apply EntityWrench via MessagePort to dynamic `box`
    const boxXBefore = boxPose1.position.x;
    channel.port1.postMessage({
      type: "pub",
      topic: "/world/shapes/wrench",
      msg_type: "gz.msgs.EntityWrench",
      data: { entity_name: "box", force: [120, 0, 0], torque: [0, 0, 0], persistent: true },
    });
    const s2 = await stepWorker(100, 0.4);
    const boxPose2 = s2.poses.pose.find((p) => p.name === "box");
    const boxDx = boxPose2.position.x - boxXBefore;
    console.log(`[TEST 1b] EntityWrench on box: dx = +${boxDx.toFixed(3)} m`);
    assert.ok(boxDx > 0.5, `Expected box to move >0.5m along +X under 120N wrench, got dx=${boxDx}`);

    // Pause, verify frozen, single-step, then Reset
    channel.port1.postMessage({
      type: "req",
      req_id: "ctrl-pause",
      service: "/world/shapes/control",
      msg_type: "gz.msgs.WorldControl",
      data: { pause: true },
    });
    const sPaused = await stepWorker(20, 0.08);
    assert.equal(sPaused.stats.iterations, s2.stats.iterations, "Paused sim must not advance iterations");

    channel.port1.postMessage({
      type: "req",
      req_id: "ctrl-step",
      service: "/world/shapes/control",
      msg_type: "gz.msgs.WorldControl",
      data: { step: true },
    });
    const sStepped = await stepWorker(1, 0.01);
    assert.equal(sStepped.stats.iterations, s2.stats.iterations + 1, "Single-step must advance by 1 iteration");

    channel.port1.postMessage({
      type: "req",
      req_id: "ctrl-reset",
      service: "/world/shapes/control",
      msg_type: "gz.msgs.WorldControl",
      data: { pause: false, reset: { all: true } },
    });
    const sReset = await stepWorker(1, 0.01);
    const boxReset = sReset.poses.pose.find((p) => p.name === "box");
    console.log(`[TEST 1c] Reset world: box.x=${boxReset.position.x.toFixed(4)}m (iterations=${sReset.stats.iterations})`);
    assert.ok(Math.abs(boxReset.position.x) < 0.05, `Reset box should return near x=0, got ${boxReset.position.x}`);

    // -----------------------------------------------------------------------
    // TEST 2: damaged_helmet.sdf (Hot load_world + MeshUri GZR2 SceneDeltaBatch)
    // -----------------------------------------------------------------------
    const loadHelmetP = waitWorkerMsg((m) => m && m.type === "cmd_done" && m.cmd === "load_world");
    channel.port1.postMessage({ type: "load_world", worldName: "damaged_helmet", sdfXml: helmetXml, paused: false });
    const lh = await loadHelmetP;
    assert.equal(lh.ok, 1, "damaged_helmet.sdf failed to load");
    await new Promise((r) => setTimeout(r, 25));
    assert.ok(rendererStats.sawDamagedHelmetUri, "Expected DamagedHelmet.glb MeshUri in GZR2 SceneDeltaBatch");
    console.log("[TEST 2] damaged_helmet.sdf hot-loaded cleanly with DamagedHelmet.glb MeshUri in GZR2");

    // -----------------------------------------------------------------------
    // TEST 3: mobile_robot_sensors.sdf (DiffDrive /cmd_vel + RGB-D + 3D Lidar over SAB!)
    // -----------------------------------------------------------------------
    const loadRobotP = waitWorkerMsg((m) => m && m.type === "cmd_done" && m.cmd === "load_world");
    channel.port1.postMessage({ type: "load_world", worldName: "mobile_robot_sensors", sdfXml: robotXml, paused: false });
    const lr = await loadRobotP;
    assert.equal(lr.ok, 1, "mobile_robot_sensors.sdf failed to load");

    // Drive mobile robot forward via /cmd_vel
    channel.port1.postMessage({
      type: "pub",
      topic: "/cmd_vel",
      msg_type: "gz.msgs.Twist",
      data: { linear: { x: 1.0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } },
    });

    // Step 200 steps (0.8s sim time) in chunks so sensor triggers fire multiple times
    let lastRobotRes = null;
    for (let c = 0; c < 4; c++) {
      lastRobotRes = await stepWorker(50, 0.2);
    }
    await new Promise((r) => setTimeout(r, 30));

    const chassisPose = lastRobotRes.poses.pose.find((p) => p.scoped_name === "mobile_robot::chassis");
    console.log(
      `[TEST 3a] mobile_robot_sensors.sdf DiffDrive: chassis.x=+${chassisPose.position.x.toFixed(3)}m ` +
      `(triggers=${rendererStats.sensorTriggers}, replies=${rendererStats.sensorReplies})`
    );
    assert.ok(chassisPose.position.x > 0.2, `Expected DiffDrive robot to move >0.2m along +X, got x=${chassisPose.position.x}`);

    // Verify RGB, Depth, and 3D Lidar frames received from sab_sensor_pool -> MessagePort!
    assert.ok(rendererStats.sensorTriggers >= 2, `Expected >=2 SensorBatchTrigger RPCs, got ${rendererStats.sensorTriggers}`);
    assert.ok(portEvents.rgbFrames.length >= 2, `Expected >=2 RGB frames over MessagePort, got ${portEvents.rgbFrames.length}`);
    assert.ok(portEvents.depthFrames.length >= 2, `Expected >=2 Depth frames over MessagePort, got ${portEvents.depthFrames.length}`);
    assert.ok(portEvents.lidarFrames.length >= 2, `Expected >=2 Lidar frames over MessagePort, got ${portEvents.lidarFrames.length}`);

    const rgb = portEvents.rgbFrames[0].data;
    assert.equal(rgb.width, 320);
    assert.equal(rgb.height, 240);
    assert.equal(rgb.pixel_format, "R8G8B8A8");
    assert.equal(rgb.data.byteLength, 320 * 240 * 4);
    assert.equal(rgb.data[0], 42);
    assert.equal(rgb.data[1], 180);
    assert.equal(rgb.data[2], 240);
    assert.equal(rgb.data[3], 255);

    const depth = portEvents.depthFrames[0].data;
    assert.equal(depth.width, 320);
    assert.equal(depth.height, 240);
    assert.equal(depth.data.length, 320 * 240);
    assert.ok(Math.abs(depth.data[0] - 3.25) < 1e-4, `Expected depth 3.25m, got ${depth.data[0]}`);

    const lidar = portEvents.lidarFrames[0].data;
    assert.equal(lidar.width, 640);
    assert.equal(lidar.height, 16);
    assert.equal(lidar.ranges.length, 640 * 16);
    assert.ok(Math.abs(lidar.ranges[0] - 4.5) < 1e-4, `Expected lidar range 4.5m, got ${lidar.ranges[0]}`);
    assert.equal(lidar.points.length, 640 * 16 * 3, "Expected all 10,240 lidar hits projected to XYZ points");

    // Verify 0 leaked Dekker pins on both sab_sensor_pool sub-rings!
    assert.equal(rgbdRing.totalPinCount(), 0, "Leaked pin count on RGB-D sab_sensor_pool ring");
    assert.equal(lidarRing.totalPinCount(), 0, "Leaked pin count on Lidar sab_sensor_pool ring");
    assert.equal(portEvents.errors.length, 0, `Worker errors: ${JSON.stringify(portEvents.errors)}`);

    console.log(
      `[TEST 3b] Zero-copy sab_sensor_pool readback verified: ` +
      `RGB=${rgb.width}x${rgb.height} (${rgb.pixel_format}), ` +
      `Depth=${depth.width}x${depth.height} (d=${depth.data[0]}m), ` +
      `3D Lidar=${lidar.width}x${lidar.height} (${lidar.points.length / 3} XYZ pts), ` +
      `leaked_pins=0, total_GZR2_deltas=${rendererStats.deltaBatches}`
    );

    // -----------------------------------------------------------------------
    // TEST 4: Verify Browser WorkerGlobalScope bootstrap in dist/gz_sim_worker.js
    // -----------------------------------------------------------------------
    const { default: vm } = await import("node:vm");
    const distSource = fs.readFileSync(DIST_JS, "utf8");
    const distWasmBytes = fs.readFileSync(path.join(WASM_BUILD_DIR, "dist/gz_sim_worker.wasm"));
    const sabCtrl4 = createSabControl(2 * 1024 * 1024);
    const sabPool4 = new SharedArrayBuffer(4 * 1024 * 1024);
    const received4 = [];
    const fakePort = {
      onmessage: null,
      start() {},
      postMessage(m) { received4.push(m); },
    };
    const activeTimers = new Set();
    class FakeWorkerGlobalScope {}
    const fakeSelf = {
      location: { href: "http://127.0.0.1:8080/wasm_sim/gz_sim_worker.js", origin: "http://127.0.0.1:8080" },
      onmessage: null,
      importScripts() {},
      fetch: async () => ({
        ok: true,
        status: 200,
        arrayBuffer: async () => distWasmBytes.buffer.slice(distWasmBytes.byteOffset, distWasmBytes.byteOffset + distWasmBytes.byteLength),
        text: async () => shapesXml,
      }),
      WebAssembly: {
        ...WebAssembly,
        instantiateStreaming: async (_respPromise, imports) => WebAssembly.instantiate(distWasmBytes, imports),
      },
      URL,
      Uint8Array,
      Int8Array,
      Uint16Array,
      Int16Array,
      Uint32Array,
      Int32Array,
      Float32Array,
      Float64Array,
      BigInt64Array,
      BigUint64Array,
      DataView,
      ArrayBuffer,
      SharedArrayBuffer,
      Atomics,
      TextDecoder,
      TextEncoder,
      Promise,
      Object,
      Array,
      Error,
      TypeError,
      RangeError,
      Math,
      Number,
      String,
      Boolean,
      JSON,
      BigInt,
      Map,
      Set,
      console,
      performance,
      setTimeout(fn, ms) {
        const id = setTimeout(() => { activeTimers.delete(id); fn(); }, ms);
        activeTimers.add(id);
        return id;
      },
      clearTimeout(id) {
        activeTimers.delete(id);
        clearTimeout(id);
      },
      WorkerGlobalScope: FakeWorkerGlobalScope,
    };
    fakeSelf.self = fakeSelf;
    fakeSelf.globalThis = fakeSelf;

    // Pre-seed HandshakeReply (reqId=1) into ren_to_sim so single-thread vm sandbox
    // doesn't block its own event loop during Atomics.wait()
    pushRenToSim(sabCtrl4, 4, 1, 1, encodeHandshakeReply(1, 1));

    try {
      vm.runInNewContext(distSource, fakeSelf, { filename: "gz_sim_worker.js" });
      assert.equal(typeof fakeSelf.onmessage, "function", "worker_bootstrap.js must register self.onmessage outside MODULARIZE");
      fakeSelf.onmessage({
        data: {
          type: "init",
          sabControl: sabCtrl4,
          sabSensorPool: sabPool4,
          port: fakePort,
          sdfXml: shapesXml,
          assetBaseUrl: "http://127.0.0.1:8080",
          paused: false,
        },
      });
      await new Promise((r) => setTimeout(r, 300));
      const ready4 = received4.find((m) => m && m.type === "ready");
      const stats4 = received4.filter((m) => m && m.type === "pub" && m.topic === "/world/shapes/stats");
      assert.ok(ready4 && ready4.world === "shapes", "Browser Worker bootstrap must emit ready(shapes)");
      assert.ok(stats4.length >= 2, `Expected live ticked /world/shapes/stats messages, got ${stats4.length}`);
      const lastSimTime = stats4[stats4.length - 1].data.sim_time;
      assert.ok(lastSimTime > 0.05, `Expected live Worker tick loop to advance sim_time > 0.05s, got ${lastSimTime}`);

      // Verify GZR2 HandshakeRequest + SceneDeltaBatch records landed in sabCtrl4
      let deltas4 = 0;
      while (true) {
        const rec = popSimToRen(sabCtrl4);
        if (!rec) break;
        if (rec.msgType === 1) deltas4++;
      }
      assert.ok(deltas4 >= 2, `Expected >=2 live GZR2 SceneDeltaBatch records in sabCtrl4, got ${deltas4}`);
      console.log(`[TEST 4] Browser WorkerGlobalScope bootstrap verified: live tick sim_time=${lastSimTime.toFixed(3)}s (${stats4.length} stats, ${deltas4} GZR2 deltas)`);
    } finally {
      for (const id of activeTimers) clearTimeout(id);
      activeTimers.clear();
    }

    // -----------------------------------------------------------------------
    // TEST 5: warehouse_intralogistics.sdf (487k-tri scene, 10 lights, 42
    //         colliders, 7 cubes on ThorLabs table, 2 cardboard boxes, Dingo
    //         DiffDrive + RGB-D + 3D Lidar)
    // -----------------------------------------------------------------------
    const rgbBeforeWh = portEvents.rgbFrames.length;
    const depthBeforeWh = portEvents.depthFrames.length;
    const lidarBeforeWh = portEvents.lidarFrames.length;
    const loadWhP = waitWorkerMsg((m) => m && m.type === "cmd_done" && m.cmd === "load_world");
    channel.port1.postMessage({
      type: "load_world",
      worldName: "warehouse_intralogistics",
      sdfXml: warehouseXml,
      paused: false,
    });
    const lwh = await loadWhP;
    assert.equal(lwh.ok, 1, "warehouse_intralogistics.sdf failed to load");
    await new Promise((r) => setTimeout(r, 30));

    assert.equal(
      rendererStats.warehouseLightsSeen.size,
      10,
      `Expected all 10 warehouse spot lights in GZR2, got ${rendererStats.warehouseLightsSeen.size}`
    );
    assert.equal(
      rendererStats.warehouseUrisSeen.size,
      10,
      `Expected all 10 key warehouse mesh/texture URIs in GZR2, got ${[...rendererStats.warehouseUrisSeen]}`
    );

    // Step 125 MuJoCo steps (0.5s sim time) and verify cubes stay on ThorLabs table & cardboard boxes on floor
    const whStep1 = await stepWorker(125, 0.5);
    const whRtf = (125 * 0.004) / (whStep1.elapsedMs / 1000);
    const cube0 = whStep1.poses.pose.find((p) => p.name === "blue_cube_0");
    const box0 = whStep1.poses.pose.find((p) => p.name === "obstacle_box_0");
    const dingo0 = whStep1.poses.pose.find((p) => p.scoped_name === "dingo_robot::chassis_link");
    assert.ok(cube0 && cube0.position.z > 1.19 && cube0.position.z < 1.24, `blue_cube_0 should rest on ThorLabs table (~1.2135m), got z=${cube0?.position.z}`);
    assert.ok(box0 && box0.position.z > -0.02 && box0.position.z < 0.05, `obstacle_box_0 should rest on floor (~0.0m), got z=${box0?.position.z}`);
    assert.ok(dingo0 && dingo0.position.z > -0.02 && dingo0.position.z < 0.08, `dingo_robot should rest on floor (~0.015m), got z=${dingo0?.position.z}`);

    // Drag blue_cube_0 + obstacle_box_0 via EntityWrench & drive Dingo via /cmd_vel
    const cubeX0 = cube0.position.x;
    const boxX0 = box0.position.x;
    const dingoX0 = dingo0.position.x;
    const dingoY0 = dingo0.position.y;
    channel.port1.postMessage({
      type: "pub",
      topic: "/world/warehouse_intralogistics/wrench",
      msg_type: "gz.msgs.EntityWrench",
      data: { entity_name: "blue_cube_0", force: [12, 0, 0], torque: [0, 0, 0], persistent: true },
    });
    channel.port1.postMessage({
      type: "pub",
      topic: "/world/warehouse_intralogistics/wrench",
      msg_type: "gz.msgs.EntityWrench",
      data: { entity_name: "obstacle_box_0", force: [80, 0, 0], torque: [0, 0, 0], persistent: true },
    });
    channel.port1.postMessage({
      type: "pub",
      topic: "/cmd_vel",
      msg_type: "gz.msgs.Twist",
      data: { linear: { x: 0.9, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } },
    });

    let whStep2 = null;
    for (let c = 0; c < 3; c++) {
      whStep2 = await stepWorker(50, 0.2);
    }
    await new Promise((r) => setTimeout(r, 30));

    const cube1 = whStep2.poses.pose.find((p) => p.name === "blue_cube_0");
    const box1 = whStep2.poses.pose.find((p) => p.name === "obstacle_box_0");
    const dingo1 = whStep2.poses.pose.find((p) => p.scoped_name === "dingo_robot::chassis_link");
    const cubeDx = cube1.position.x - cubeX0;
    const whBoxDx = box1.position.x - boxX0;
    const dingoDisp = Math.hypot(dingo1.position.x - dingoX0, dingo1.position.y - dingoY0);

    assert.ok(cubeDx > 0.1, `Expected wrench to slide blue_cube_0 on table, got dx=${cubeDx}`);
    assert.ok(whBoxDx > 0.2, `Expected wrench to move obstacle_box_0, got dx=${whBoxDx}`);
    assert.ok(dingoDisp > 0.15, `Expected DiffDrive to drive dingo_robot >0.15m, got disp=${dingoDisp}`);
    assert.ok(portEvents.rgbFrames.length > rgbBeforeWh, "Expected Dingo RGB frames in warehouse");
    assert.ok(portEvents.depthFrames.length > depthBeforeWh, "Expected Dingo Depth frames in warehouse");
    assert.ok(portEvents.lidarFrames.length > lidarBeforeWh, "Expected Dingo 3D Lidar frames in warehouse");
    assert.equal(rgbdRing.totalPinCount(), 0, "Leaked pin count on RGB-D ring after warehouse");
    assert.equal(lidarRing.totalPinCount(), 0, "Leaked pin count on Lidar ring after warehouse");
    assert.equal(portEvents.errors.length, 0, `Worker errors during warehouse: ${JSON.stringify(portEvents.errors)}`);

    // Verify set_sensors_enabled: false drops SensorBatchTrigger RPCs to 0, and true resumes cleanly
    channel.port1.postMessage({ type: "set_sensors_enabled", enabled: false });
    const trigBeforeOff = rendererStats.sensorTriggers;
    const offRes = await stepWorker(100, 0.4); // 0.4s sim time (would fire >=3 triggers if enabled)
    assert.equal(offRes.stats.sensors_enabled, false, "Expected stats.sensors_enabled === false");
    assert.equal(rendererStats.sensorTriggers, trigBeforeOff, "Expected 0 SensorBatchTrigger RPCs when sensors disabled");
    channel.port1.postMessage({ type: "set_sensors_enabled", enabled: true });
    const onRes = await stepWorker(50, 0.2);
    assert.equal(onRes.stats.sensors_enabled, true, "Expected stats.sensors_enabled === true after re-enable");
    assert.ok(rendererStats.sensorTriggers > trigBeforeOff, "Expected SensorBatchTrigger RPCs to resume immediately on re-enable");

    console.log(
      `[TEST 5] warehouse_intralogistics.sdf verified: 10 lights, all GLB/STL/PNG URIs, ` +
      `compute RTF=${(whRtf * 100).toFixed(0)}%, cube_dx=+${cubeDx.toFixed(3)}m, ` +
      `box_dx=+${whBoxDx.toFixed(3)}m, dingo_disp=${dingoDisp.toFixed(3)}m, ` +
      `RGB/Depth/Lidar active, leaked_pins=0`
    );

    // -----------------------------------------------------------------------
    // TEST 6: Unmodified Upstream DriveToPoseController -> DiffDrive -> MuJoCo
    //         Autonomous Click-to-Drive Navigation + /odom + /reached_pose +
    //         Nav Goal Cyan->Green Beacon + ResetWorld + Manual WASD Override
    // -----------------------------------------------------------------------
    const readyWh = portEvents.readyWorlds.find((r) => r.world === "warehouse_intralogistics");
    assert.ok(readyWh && Array.isArray(readyWh.plugins), "ready(warehouse_intralogistics) must include plugins array");
    assert.ok(Array.isArray(readyWh.entities) && readyWh.entities.length > 20, "ready(warehouse_intralogistics) must include hierarchical entities array");
    const whSceneInfo = portEvents.sceneInfos.find((s) => s.world === "warehouse_intralogistics");
    assert.ok(whSceneInfo && Array.isArray(whSceneInfo.scene.entities), "scene_info(warehouse_intralogistics) must include hierarchical entities array");
    assert.equal(whSceneInfo.scene.entities.length, readyWh.entities.length, "ready.entities and scene_info.scene.entities must match");
    const entById = new Map();
    for (const ent of readyWh.entities) {
      assert.ok(!entById.has(ent.id), `Duplicate entity id ${ent.id} in hierarchical tree`);
      assert.ok(!String(ent.name).startsWith("nav_goal_"), `GUI overlay ${ent.name} must NOT appear in entity tree`);
      entById.set(ent.id, ent);
    }
    for (const ent of readyWh.entities) {
      if (ent.kind === "world") assert.equal(ent.parent_id, 0);
      else assert.ok(entById.has(ent.parent_id), `Orphan entity ${ent.name} parent_id=${ent.parent_id}`);
    }
    assert.equal(readyWh.entities.filter((e) => e.kind === "light").length, 10, "Expected 10 lights in warehouse tree");
    assert.ok(readyWh.entities.filter((e) => e.kind === "model").length >= 12, "Expected >=12 models in warehouse tree");
    assert.ok(readyWh.entities.filter((e) => e.kind === "visual" && e.visual_id > 0).length >= 20, "Expected >=20 visuals with visual_id in warehouse tree");
    const whSensors = readyWh.entities.filter((e) => e.kind === "sensor");
    assert.equal(whSensors.length, 2, `Expected 2 sensors in warehouse tree, got ${whSensors.length}`);
    assert.ok(rendererStats.sawSensorVisibilityMask, "Expected SensorUpsert visibility_mask=0xFFFFFFFE (~GZ_VISIBILITY_GUI)");

    const plugNames = readyWh.plugins.map((p) => p.name);
    assert.ok(plugNames.includes("gz::sim::systems::DiffDrive"), `Missing DiffDrive in ready.plugins: ${JSON.stringify(plugNames)}`);
    assert.ok(
      plugNames.includes("gz::sim::systems::DriveToPoseController"),
      `Missing DriveToPoseController in ready.plugins: ${JSON.stringify(plugNames)}`
    );

    // Reset warehouse cleanly so Dingo starts at spawn (-3.3, -2.5, yaw=0.35)
    channel.port1.postMessage({
      type: "req",
      req_id: "wh-reset-nav1",
      service: "/world/warehouse_intralogistics/control",
      msg_type: "gz.msgs.WorldControl",
      data: { pause: false, reset: { all: true } },
    });
    const navStartStep = await stepWorker(10, 0.04);
    const dingoSpawn = navStartStep.poses.pose.find((p) => p.scoped_name === "dingo_robot::chassis_link");
    assert.ok(
      Math.hypot(dingoSpawn.position.x - (-3.3), dingoSpawn.position.y - (-2.5)) < 0.15,
      `Expected Dingo at spawn (-3.3, -2.5), got (${dingoSpawn.position.x}, ${dingoSpawn.position.y})`
    );

    // Goal 1 (Demo Goal south of ThorLabs table): (-0.6, -3.6) -> ~2.91m clear path
    rendererStats.sawNavBeaconCyan = false;
    rendererStats.sawNavBeaconGreen = false;
    const odomBeforeNav1 = portEvents.odomMsgs.length;
    const cmdVelBeforeNav1 = portEvents.cmdVelMsgs.length;
    const reachedBeforeNav1 = portEvents.reachedPoseMsgs.length;

    const goal1 = { x: -0.6, y: -3.6 };
    channel.port1.postMessage({
      type: "pub",
      topic: "/model/dingo_robot/cmd_pose",
      msg_type: "gz.msgs.Pose_V",
      data: { position: { x: goal1.x, y: goal1.y, z: 0.0 } },
    });

    let nav1Res = navStartStep;
    let nav1Arrived = false;
    for (let c = 0; c < 60; c++) {
      nav1Res = await stepWorker(50, 0.2); // 0.2s sim per chunk (up to 12s sim)
      if (portEvents.reachedPoseMsgs.length > reachedBeforeNav1) {
        nav1Arrived = true;
        break;
      }
    }
    await new Promise((r) => setTimeout(r, 30));

    const dingoNav1 = nav1Res.poses.pose.find((p) => p.scoped_name === "dingo_robot::chassis_link");
    const err1 = Math.hypot(dingoNav1.position.x - goal1.x, dingoNav1.position.y - goal1.y);
    const disp1 = Math.hypot(dingoNav1.position.x - dingoSpawn.position.x, dingoNav1.position.y - dingoSpawn.position.y);
    const odomNew1 = portEvents.odomMsgs.slice(odomBeforeNav1);
    const lastOdom1 = odomNew1[odomNew1.length - 1]?.data;

    console.log(
      `[TEST 6a] Upstream DriveToPoseController -> DiffDrive Goal 1 (-0.6, -3.6): ` +
      `arrived=${nav1Arrived}, final=(${dingoNav1.position.x.toFixed(3)}, ${dingoNav1.position.y.toFixed(3)}), ` +
      `disp=${disp1.toFixed(3)}m, err=${err1.toFixed(3)}m, sim_t=${nav1Res.stats.sim_time.toFixed(2)}s, ` +
      `odom_msgs=${odomNew1.length}, cmd_vel_msgs=${portEvents.cmdVelMsgs.length - cmdVelBeforeNav1}, ` +
      `odom_dist=${lastOdom1 ? Math.hypot(lastOdom1.position.x, lastOdom1.position.y).toFixed(3) : "n/a"}m`
    );
    assert.ok(nav1Arrived, "Expected upstream DriveToPoseController to emit /reached_pose for Goal 1");
    assert.ok(disp1 > 2.4, `Expected Dingo displacement > 2.4m, got ${disp1.toFixed(3)}m`);
    assert.ok(err1 < 0.20, `Expected Dingo Goal 1 distance error < 0.20m, got ${err1.toFixed(3)}m`);
    assert.ok(rendererStats.sawNavBeaconCyan, "Expected cyan Nav Goal beacon in GZR2 SceneDeltaBatch");
    assert.ok(rendererStats.sawNavBeaconGreen, "Expected emerald green Nav Goal beacon on arrival");
    assert.ok(rendererStats.sawNavBeaconGuiOverlayTag, "Expected gz:gui_overlay + GZ_VISIBILITY_GUI on Nav Goal beacon");
    assert.ok(odomNew1.length >= 10, `Expected >=10 real DiffDrive /odom messages, got ${odomNew1.length}`);
    assert.ok(portEvents.cmdVelMsgs.length > cmdVelBeforeNav1, "Expected live /cmd_vel messages from DriveToPoseController");
    assert.ok(
      lastOdom1 && Math.hypot(lastOdom1.position.x, lastOdom1.position.y) > 1.8,
      `Expected DiffDriveOdometry wheel-integrated distance > 1.8m, got ${JSON.stringify(lastOdom1)}`
    );

    // ResetWorld -> verify plugins & DiffDriveOdometry reset cleanly, then drive Goal 2 into open aisle (-3.8, 1.0)
    channel.port1.postMessage({
      type: "req",
      req_id: "wh-reset-nav2",
      service: "/world/warehouse_intralogistics/control",
      msg_type: "gz.msgs.WorldControl",
      data: { pause: false, reset: { all: true } },
    });
    const nav2Start = await stepWorker(10, 0.04);
    const reachedBeforeNav2 = portEvents.reachedPoseMsgs.length;
    const goal2 = { x: -3.8, y: 1.0 };
    channel.port1.postMessage({
      type: "pub",
      topic: "/cmd_pose", // short alias!
      msg_type: "gz.msgs.Pose_V",
      data: { position: { x: goal2.x, y: goal2.y, z: 0.0 } },
    });
    let nav2Res = nav2Start;
    let nav2Arrived = false;
    for (let c = 0; c < 70; c++) {
      nav2Res = await stepWorker(50, 0.2);
      if (portEvents.reachedPoseMsgs.length > reachedBeforeNav2) {
        nav2Arrived = true;
        break;
      }
    }
    const dingoNav2 = nav2Res.poses.pose.find((p) => p.scoped_name === "dingo_robot::chassis_link");
    const err2 = Math.hypot(dingoNav2.position.x - goal2.x, dingoNav2.position.y - goal2.y);
    console.log(
      `[TEST 6b] Post-Reset Goal 2 (-3.8, 1.0) via /cmd_pose alias: ` +
      `arrived=${nav2Arrived}, final=(${dingoNav2.position.x.toFixed(3)}, ${dingoNav2.position.y.toFixed(3)}), ` +
      `err=${err2.toFixed(3)}m, sim_t=${nav2Res.stats.sim_time.toFixed(2)}s`
    );
    assert.ok(nav2Arrived, "Expected upstream DriveToPoseController to reach Goal 2 after ResetWorld");
    assert.ok(err2 < 0.20, `Expected Goal 2 distance error < 0.20m, got ${err2.toFixed(3)}m`);

    // Manual WASD override test: start a distant goal, then send manual /cmd_vel -> must cancel nav goal
    channel.port1.postMessage({
      type: "pub",
      topic: "/cmd_pose",
      msg_type: "gz.msgs.Pose_V",
      data: { position: { x: -3.8, y: 6.0, z: 0.0 } },
    });
    const midNav = await stepWorker(25, 0.1);
    assert.equal(midNav.stats.nav_goal.active, true, "Nav goal should be active mid-transit");
    channel.port1.postMessage({
      type: "pub",
      topic: "/cmd_vel",
      msg_type: "gz.msgs.Twist",
      data: { linear: { x: 0.0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0.0 } },
    });
    const afterCancel = await stepWorker(25, 0.1);
    assert.equal(afterCancel.stats.nav_goal.active, false, "Manual /cmd_vel must cancel active nav goal");
    assert.equal(portEvents.errors.length, 0, `Worker errors during TEST 6: ${JSON.stringify(portEvents.errors)}`);
    console.log(
      `[TEST 6c] Manual /cmd_vel override cancelled active nav goal cleanly ` +
      `(plugin_stats=${JSON.stringify(afterCancel.stats.plugin_stats)})`
    );

    // TEST 6d: mobile_robot_sensors.sdf upstream DriveToPoseController -> DiffDrive Demo Goal (1.8, 1.8)
    const loadMobNavP = waitWorkerMsg((m) => m && m.type === "cmd_done" && m.cmd === "load_world");
    channel.port1.postMessage({
      type: "load_world",
      worldName: "mobile_robot_sensors",
      sdfXml: robotXml,
      paused: false,
    });
    const lmn = await loadMobNavP;
    assert.equal(lmn.ok, 1, "mobile_robot_sensors.sdf reload failed");
    const reachedBeforeMob = portEvents.reachedPoseMsgs.length;
    const mobGoal = { x: 1.8, y: 1.8 };
    channel.port1.postMessage({
      type: "pub",
      topic: "/model/mobile_robot/cmd_pose",
      msg_type: "gz.msgs.Pose_V",
      data: { position: { x: mobGoal.x, y: mobGoal.y, z: 0.0 } },
    });
    let mobRes = null;
    let mobArrived = false;
    for (let c = 0; c < 60; c++) {
      mobRes = await stepWorker(50, 0.2);
      if (portEvents.reachedPoseMsgs.length > reachedBeforeMob) {
        mobArrived = true;
        break;
      }
    }
    const mobPose = mobRes.poses.pose.find((p) => p.scoped_name === "mobile_robot::chassis");
    const mobErr = Math.hypot(mobPose.position.x - mobGoal.x, mobPose.position.y - mobGoal.y);
    console.log(
      `[TEST 6d] mobile_robot_sensors.sdf Demo Goal (1.8, 1.8): ` +
      `arrived=${mobArrived}, final=(${mobPose.position.x.toFixed(3)}, ${mobPose.position.y.toFixed(3)}), ` +
      `err=${mobErr.toFixed(3)}m, sim_t=${mobRes.stats.sim_time.toFixed(2)}s`
    );
    assert.ok(mobArrived, "Expected mobile_robot to reach (1.8, 1.8)");
    assert.ok(mobErr < 0.20, `Expected mobile_robot Goal error < 0.20m, got ${mobErr.toFixed(3)}m`);
    assert.equal(portEvents.errors.length, 0, `Worker errors during TEST 6d: ${JSON.stringify(portEvents.errors)}`);

    // -----------------------------------------------------------------------
    // TEST 7: Uploaded Custom SDF Hardening (MEMFS virtualFiles .stl + .obj,
    //         unresolvable .dae collision fallback to <box>, unknown <plugin>
    //         warnings, <gui><camera><pose>, and default directional sun)
    // -----------------------------------------------------------------------
    function buildBinaryStlCube(half = 0.5) {
      const s = half;
      const faces = [
        [[-s,-s, s], [ s,-s, s], [ s, s, s]], [[-s,-s, s], [ s, s, s], [-s, s, s]],
        [[-s,-s,-s], [-s, s,-s], [ s, s,-s]], [[-s,-s,-s], [ s, s,-s], [ s,-s,-s]],
        [[ s,-s,-s], [ s, s,-s], [ s, s, s]], [[ s,-s,-s], [ s, s, s], [ s,-s, s]],
        [[-s,-s,-s], [-s,-s, s], [-s, s, s]], [[-s,-s,-s], [-s, s, s], [-s, s,-s]],
        [[-s, s,-s], [-s, s, s], [ s, s, s]], [[-s, s,-s], [ s, s, s], [ s, s,-s]],
        [[-s,-s,-s], [ s,-s,-s], [ s,-s, s]], [[-s,-s,-s], [ s,-s, s], [-s,-s, s]],
      ];
      const buf = new ArrayBuffer(84 + faces.length * 50);
      const dv = new DataView(buf);
      dv.setUint32(80, faces.length, true);
      for (let i = 0; i < faces.length; i++) {
        let off = 84 + i * 50 + 12; // skip normal
        for (const v of faces[i]) {
          dv.setFloat32(off + 0, v[0], true);
          dv.setFloat32(off + 4, v[1], true);
          dv.setFloat32(off + 8, v[2], true);
          off += 12;
        }
      }
      return new Uint8Array(buf);
    }

    const objCubeStr = [
      "v -0.3 -0.3 -0.3", "v 0.3 -0.3 -0.3", "v 0.3 0.3 -0.3", "v -0.3 0.3 -0.3",
      "v -0.3 -0.3 0.3",  "v 0.3 -0.3 0.3",  "v 0.3 0.3 0.3",  "v -0.3 0.3 0.3",
      "f 5 6 7 8", "f 1 4 3 2", "f 2 3 7 6", "f 1 5 8 4", "f 4 8 7 3", "f 1 2 6 5",
    ].join("\n");
    const stlBytes = buildBinaryStlCube(0.5);
    const objBytes = new TextEncoder().encode(objCubeStr);

    const customUploadSdf = `<?xml version="1.0" ?>
<sdf version="1.11">
  <world name="uploaded_custom_world">
    <physics name="mujoco" type="mujoco"><max_step_size>0.004</max_step_size></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="libcustom_weather.so" name="custom::WeatherPlugin"/>
    <gui>
      <camera name="user_camera">
        <pose>4.5 -3.5 2.8 0 0.45 2.4</pose>
      </camera>
    </gui>
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="col"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry></collision>
        <visual name="vis"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry></visual>
      </link>
    </model>
    <model name="stl_crate">
      <pose>0 0 1.4 0 0 0</pose>
      <link name="link">
        <inertial><mass>2.0</mass><inertia><ixx>0.33</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.33</iyy><iyz>0</iyz><izz>0.33</izz></inertia></inertial>
        <collision name="col"><geometry><mesh><uri>model://my_pack/meshes/crate.stl</uri></mesh></geometry></collision>
        <visual name="vis"><geometry><mesh><uri>model://my_pack/meshes/crate.stl</uri></mesh></geometry></visual>
      </link>
    </model>
    <model name="obj_block">
      <pose>2.0 0 1.2 0 0 0</pose>
      <link name="link">
        <inertial><mass>1.5</mass><inertia><ixx>0.1</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.1</iyy><iyz>0</iyz><izz>0.1</izz></inertia></inertial>
        <collision name="col"><geometry><mesh><uri>model://my_pack/meshes/block.obj</uri></mesh></geometry></collision>
        <visual name="vis"><geometry><mesh><uri>model://my_pack/meshes/block.obj</uri></mesh></geometry></visual>
      </link>
    </model>
    <model name="dae_prop">
      <pose>-2.0 0 1.2 0 0 0</pose>
      <link name="link">
        <inertial><mass>1.0</mass><inertia><ixx>0.08</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.08</iyy><iyz>0</iyz><izz>0.08</izz></inertia></inertial>
        <collision name="col"><geometry><mesh><uri>model://my_pack/meshes/fancy.dae</uri></mesh></geometry></collision>
        <visual name="vis"><geometry><mesh><uri>model://my_pack/meshes/fancy.glb</uri></mesh></geometry></visual>
      </link>
      <plugin filename="libcustom_arm.so" name="custom::ArmPlugin"/>
    </model>
  </world>
</sdf>`;

    const loadUploadP = waitWorkerMsg((m) => m && m.type === "cmd_done" && m.cmd === "load_world");
    channel.port1.postMessage({
      type: "load_world",
      worldName: "uploaded_custom_world",
      sdfXml: customUploadSdf,
      paused: false,
      virtualFiles: [
        { path: "zip_root/my_pack/meshes/crate.stl", bytes: stlBytes },
        { path: "zip_root/my_pack/meshes/block.obj", bytes: objBytes },
      ],
    });
    const luRes = await loadUploadP;
    assert.equal(luRes.ok, 1, "Uploaded custom SDF with .stl/.obj/.dae + unknown plugins failed to load");
    await new Promise((r) => setTimeout(r, 30));

    const readyUp = portEvents.readyWorlds.find((r) => r.world === "uploaded_custom_world");
    assert.ok(readyUp, "Expected ready message for uploaded_custom_world");
    assert.ok(Array.isArray(readyUp.camera_pose) && readyUp.camera_pose.length === 6, `Expected 6-element ready.camera_pose, got ${JSON.stringify(readyUp.camera_pose)}`);
    assert.ok(Math.abs(readyUp.camera_pose[0] - 4.5) < 1e-3 && Math.abs(readyUp.camera_pose[2] - 2.8) < 1e-3, `Unexpected camera_pose: ${JSON.stringify(readyUp.camera_pose)}`);
    assert.ok(Array.isArray(readyUp.warnings), "Expected ready.warnings array");
    assert.ok(readyUp.warnings.some((w) => w.includes("WeatherPlugin")), `Missing world plugin warning: ${JSON.stringify(readyUp.warnings)}`);
    assert.ok(readyUp.warnings.some((w) => w.includes("ArmPlugin")), `Missing model plugin warning: ${JSON.stringify(readyUp.warnings)}`);
    assert.ok(readyUp.warnings.some((w) => w.includes("fancy.dae")), `Missing .dae collision fallback warning: ${JSON.stringify(readyUp.warnings)}`);
    assert.ok(!readyUp.warnings.some((w) => w.includes("crate.stl")), `Valid virtual .stl should load without fallback warning: ${JSON.stringify(readyUp.warnings)}`);
    assert.ok(!readyUp.warnings.some((w) => w.includes("block.obj")), `Valid virtual .obj should load without fallback warning: ${JSON.stringify(readyUp.warnings)}`);
    assert.ok(!readyUp.warnings.some((w) => w.includes("Physics")), `Emulated core Physics plugin should not emit warning: ${JSON.stringify(readyUp.warnings)}`);
    assert.ok(readyUp.entities.some((e) => e.kind === "light" && e.name === "default_sun"), "Expected injected default_sun light when SDF has 0 lights");

    // Step 250 steps (1.0s sim time): all 3 dynamic bodies fall under gravity and rest solidly on ground!
    const upStep = await stepWorker(250, 0.25);
    const stlPose = upStep.poses.pose.find((p) => p.name === "stl_crate");
    const objPose = upStep.poses.pose.find((p) => p.name === "obj_block");
    const daePose = upStep.poses.pose.find((p) => p.name === "dae_prop");
    assert.ok(stlPose && stlPose.position.z > 0.42 && stlPose.position.z < 0.60, `STL 1m cube should settle at z~0.50m, got z=${stlPose?.position.z}`);
    assert.ok(objPose && objPose.position.z > 0.22 && objPose.position.z < 0.38, `OBJ 0.6m cube should settle at z~0.30m, got z=${objPose?.position.z}`);
    assert.ok(daePose && daePose.position.z > 0.18 && daePose.position.z < 0.35, `DAE fallback 0.5m box should settle at z~0.25m, got z=${daePose?.position.z}`);
    assert.equal(portEvents.errors.length, 0, `Worker errors during TEST 7: ${JSON.stringify(portEvents.errors)}`);
    console.log(
      `[TEST 7] Uploaded custom SDF verified: virtual .stl (z=${stlPose.position.z.toFixed(3)}m) + ` +
      `virtual .obj (z=${objPose.position.z.toFixed(3)}m) + .dae box fallback (z=${daePose.position.z.toFixed(3)}m), ` +
      `camera_pose=[${readyUp.camera_pose.map((v) => v.toFixed(2)).join(",")}], ` +
      `default_sun injected, ${readyUp.warnings.length} clean warnings, 0 errors`
    );

    // -----------------------------------------------------------------------
    // TEST 8: /world/<w>/set_pose (dynamic + static, paused, req + pub, reset)
    //         AND Worker { type: "log", level, source: "sim", message } forwarding
    // -----------------------------------------------------------------------
    assert.ok(
      portEvents.logs.some((l) => l.level === "info" && l.source === "sim" && l.message.includes("Loaded world 'shapes'")),
      `Expected info sim log for shapes load, got ${portEvents.logs.length} logs`
    );
    assert.ok(
      portEvents.logs.some((l) => l.level === "warn" && l.source === "sim" && l.message.includes("fancy.dae")),
      "Expected warn sim log for .dae fallback collider"
    );

    const loadShapesPausedP = waitWorkerMsg((m) => m && m.type === "cmd_done" && m.cmd === "load_world");
    channel.port1.postMessage({
      type: "load_world",
      worldName: "shapes",
      sdfXml: fs.readFileSync(path.join(WORLDS_DIR, "shapes.sdf"), "utf8"),
      paused: true,
    });
    const lspRes = await loadShapesPausedP;
    assert.equal(lspRes.ok, 1, "Reloading shapes paused failed");
    await new Promise((r) => setTimeout(r, 30));

    // 8a. Dynamic model set_pose via req while PAUSED -> immediate GZR2 TransformUpdate + pose update
    const deltasBeforeDyn = rendererStats.deltaBatches;
    channel.port1.postMessage({
      type: "req",
      req_id: "sp_dyn_1",
      service: "/world/shapes/set_pose",
      data: {
        name: "box",
        position: { x: 2.5, y: -1.5, z: 1.75 },
        orientation: { x: 0, y: 0, z: 0.7071068, w: 0.7071068 },
      },
    });
    await new Promise((r) => setTimeout(r, 40));
    const dynRep = portEvents.replies.find((r) => r.req_id === "sp_dyn_1");
    assert.ok(dynRep && dynRep.ok && dynRep.data && dynRep.data.data === true, `Expected set_pose dynamic req reply, got ${JSON.stringify(dynRep)}`);
    assert.ok(rendererStats.deltaBatches > deltasBeforeDyn, "Expected immediate GZR2 TransformUpdate for dynamic set_pose while paused");
    const afterDyn = await stepWorker(0, 0.016);
    const boxMoved = afterDyn.poses.pose.find((p) => p.name === "box");
    assert.ok(
      boxMoved &&
      Math.abs(boxMoved.position.x - 2.5) < 1e-3 &&
      Math.abs(boxMoved.position.y - (-1.5)) < 1e-3 &&
      Math.abs(boxMoved.position.z - 1.75) < 1e-3 &&
      Math.abs(Math.abs(boxMoved.orientation.z) - 0.7071068) < 1e-3,
      `Unexpected dynamic box pose after paused set_pose: ${JSON.stringify(boxMoved)}`
    );
    // Single forced step verifies velocity was zeroed (no fly-away)
    const afterOneStep = await stepWorker(1, 0.004, true);
    const boxAfterStep = afterOneStep.poses.pose.find((p) => p.name === "box");
    assert.ok(Math.abs(boxAfterStep.position.x - 2.5) < 0.01 && Math.abs(boxAfterStep.position.y - (-1.5)) < 0.01,
      `Dynamic box should not fly away after set_pose: ${JSON.stringify(boxAfterStep)}`);

    // 8b. Static model set_pose via pub (omitting orientation) while PAUSED -> immediate GZR2 TransformUpdate
    const deltasBeforeStat = rendererStats.deltaBatches;
    channel.port1.postMessage({
      type: "pub",
      topic: "/world/shapes/set_pose",
      data: {
        name: "ground_plane",
        position: { x: 0.5, y: -0.25, z: -0.1 },
      },
    });
    await new Promise((r) => setTimeout(r, 40));
    assert.ok(rendererStats.deltaBatches > deltasBeforeStat, "Expected immediate GZR2 TransformUpdate for static set_pose while paused");
    const afterStat = await stepWorker(0, 0.016);
    const groundMoved = afterStat.poses.pose.find((p) => p.name === "ground_plane");
    assert.ok(
      groundMoved &&
      Math.abs(groundMoved.position.x - 0.5) < 1e-3 &&
      Math.abs(groundMoved.position.y - (-0.25)) < 1e-3 &&
      Math.abs(groundMoved.position.z - (-0.1)) < 1e-3 &&
      Math.abs(Math.abs(groundMoved.orientation.w) - 1.0) < 1e-3,
      `Unexpected static ground_plane pose after paused pub set_pose: ${JSON.stringify(groundMoved)}`
    );

    // 8c. Reset restores both moved dynamic AND moved static models cleanly
    channel.port1.postMessage({
      type: "req",
      req_id: "reset_after_set_pose",
      service: "/world/shapes/control",
      data: { reset_all: true },
    });
    await new Promise((r) => setTimeout(r, 40));
    const afterReset8 = await stepWorker(0, 0.016);
    const groundReset = afterReset8.poses.pose.find((p) => p.name === "ground_plane");
    const boxReset8 = afterReset8.poses.pose.find((p) => p.name === "box");
    assert.ok(Math.abs(groundReset.position.x) < 1e-3 && Math.abs(groundReset.position.z) < 1e-3, `Static model did not reset: ${JSON.stringify(groundReset)}`);
    assert.ok(Math.abs(boxReset8.position.x) < 1e-3, `Dynamic model did not reset: ${JSON.stringify(boxReset8)}`);
    console.log(
      `[TEST 8] set_pose (paused dynamic req + paused static pub + reset) & Worker log forwarding verified ` +
      `(total sim logs=${portEvents.logs.length})`
    );

    // -----------------------------------------------------------------------
    // TEST 9: High-poly STL AABB hull (>8k tris), standalone articulated robot
    //         auto-lift, fixed-joint 0-spam stepping, & multi-sensor unique topics
    // -----------------------------------------------------------------------
    function buildHighPolyStlBox(triCount = 10000) {
      const buf = new ArrayBuffer(84 + triCount * 50);
      const dv = new DataView(buf);
      dv.setUint32(80, triCount, true);
      for (let i = 0; i < triCount; i++) {
        const t = i / triCount;
        const x = -0.4 + 0.8 * ((i * 7) % 100) / 99;
        const y = -0.3 + 0.6 * ((i * 13) % 100) / 99;
        const z = -0.2 + 0.4 * t;
        const off = 84 + i * 50 + 12;
        dv.setFloat32(off + 0, x, true); dv.setFloat32(off + 4, y, true); dv.setFloat32(off + 8, z, true);
        dv.setFloat32(off + 12, x + 0.01, true); dv.setFloat32(off + 16, y, true); dv.setFloat32(off + 20, z, true);
        dv.setFloat32(off + 24, x, true); dv.setFloat32(off + 28, y + 0.01, true); dv.setFloat32(off + 32, z + 0.01, true);
      }
      return new Uint8Array(buf);
    }

    const spotLikeModelSdf = `<?xml version="1.0" ?>
<sdf version="1.6">
  <model name="spot_like_bot">
    <link name="base_link">
      <inertial><mass>10.0</mass><inertia><ixx>0.5</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.5</iyy><iyz>0</iyz><izz>0.5</izz></inertia></inertial>
      <collision name="body_col"><geometry><box><size>0.7 0.3 0.2</size></box></geometry></collision>
      <visual name="body_vis"><geometry><box><size>0.7 0.3 0.2</size></box></geometry></visual>
      <sensor name="front_camera" type="rgbd_camera"><update_rate>15</update_rate><camera><image><width>320</width><height>240</height></image></camera></sensor>
      <sensor name="left_camera" type="rgbd_camera"><update_rate>15</update_rate><camera><image><width>320</width><height>240</height></image></camera></sensor>
      <sensor name="front_laser" type="gpu_lidar"><update_rate>10</update_rate><lidar><scan><horizontal><samples>640</samples></horizontal><vertical><samples>16</samples></vertical></scan></lidar></sensor>
    </link>
    <link name="payload">
      <pose>0 0 0.2 0 0 0</pose>
      <inertial><mass>2.0</mass><inertia><ixx>0.1</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.1</iyy><iyz>0</iyz><izz>0.1</izz></inertia></inertial>
      <collision name="payload_col"><geometry><mesh><uri>meshes/heavy_payload.stl</uri></mesh></geometry></collision>
    </link>
    <joint name="payload_fixed_joint" type="fixed">
      <parent>base_link</parent>
      <child>payload</child>
    </joint>
    <link name="foot_leg">
      <pose>0 0 -0.60 0 0 0</pose>
      <inertial><mass>1.0</mass><inertia><ixx>0.05</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.05</iyy><iyz>0</iyz><izz>0.05</izz></inertia></inertial>
      <collision name="foot_col"><geometry><sphere><radius>0.05</radius></sphere></geometry></collision>
    </link>
    <joint name="leg_fixed_joint" type="fixed">
      <parent>base_link</parent>
      <child>foot_leg</child>
    </joint>
  </model>
</sdf>`;

    const readyCountBefore9 = portEvents.readyWorlds.length;
    const loadSpotLikeP = waitWorkerMsg((m) => m && m.type === "cmd_done" && m.cmd === "load_world");
    channel.port1.postMessage({
      type: "load_world",
      worldName: "spot_like_bot",
      sdfXml: spotLikeModelSdf,
      paused: false,
      virtualFiles: [
        { path: "meshes/heavy_payload.stl", bytes: buildHighPolyStlBox(10000) },
      ],
    });
    const lslRes = await loadSpotLikeP;
    assert.equal(lslRes.ok, 1, "Spot-like standalone model with 10k-tri STL failed to load");
    await new Promise((r) => setTimeout(r, 30));
    const ready9 = portEvents.readyWorlds[readyCountBefore9];
    assert.ok(ready9, "Expected ready message for spot-like standalone model");
    const sensorTopics9 = ready9.topics.map((t) => t.topic);
    assert.ok(sensorTopics9.includes("/rgbd_camera/image"), `Missing primary RGBD topic: ${JSON.stringify(sensorTopics9)}`);
    assert.ok(sensorTopics9.includes("/left_camera/image"), `Missing disambiguated second RGBD topic: ${JSON.stringify(sensorTopics9)}`);
    assert.ok(portEvents.logs.some((l) => l.message.includes("Simplified high-poly STL collision mesh")), "Expected AABB simplification warning log");
    assert.ok(portEvents.logs.some((l) => l.message.includes("Elevated standalone model 'spot_like_bot'")), "Expected standalone auto-lift log");

    const logsBeforeSpotStep = portEvents.logs.length;
    const spotStep = await stepWorker(60, 0.24);
    const logsDuringSpotStep = portEvents.logs.slice(logsBeforeSpotStep);
    assert.equal(
      logsDuringSpotStep.filter((l) => l.message.includes("fixed joint")).length,
      0,
      `Unexpected fixed-joint log flood during stepping: ${JSON.stringify(logsDuringSpotStep)}`
    );
    const spotBase = spotStep.poses.pose.find((p) => p.scoped_name === "spot_like_bot::base_link");
    assert.ok(spotBase && spotBase.position.z > 0.25, `Standalone lifted robot should stay above ground_plane, got z=${spotBase?.position.z}`);
    assert.equal(portEvents.errors.length, 0, `Worker errors during TEST 8/9: ${JSON.stringify(portEvents.errors)}`);
    console.log(
      `[TEST 9] High-poly 10k-tri STL AABB hull + standalone auto-lift (z=${spotBase.position.z.toFixed(3)}m) + ` +
      `0 fixed-joint step logs + unique multi-sensor topics verified!`
    );

    // -----------------------------------------------------------------------
    // TEST 10: Concave Static Building STL -> Greedy Box Decomposition +
    //          ODE Heavy DiffDrive / High-Damping Ball Caster MuJoCo Stability
    //          (regression test for Fuel "Tugbot in Warehouse")
    // -----------------------------------------------------------------------
    function buildHollowRoomStl() {
      // 12m x 12m x 4m hollow building (X=[-6,6], Y=[-6,6], Z=[0,4]):
      // flat floor at z=0, roof at z=4, 4 vertical exterior walls (0.2m thick).
      const tris = [];
      const addQuad = (a, b, c, d) => {
        tris.push([a, b, c], [a, c, d]);
      };
      const addBoxTris = (x0, y0, z0, x1, y1, z1) => {
        addQuad([x0,y0,z1], [x1,y0,z1], [x1,y1,z1], [x0,y1,z1]); // +Z
        addQuad([x0,y0,z0], [x0,y1,z0], [x1,y1,z0], [x1,y0,z0]); // -Z
        addQuad([x1,y0,z0], [x1,y1,z0], [x1,y1,z1], [x1,y0,z1]); // +X
        addQuad([x0,y0,z0], [x0,y0,z1], [x0,y1,z1], [x0,y1,z0]); // -X
        addQuad([x0,y1,z0], [x0,y1,z1], [x1,y1,z1], [x1,y1,z0]); // +Y
        addQuad([x0,y0,z0], [x1,y0,z0], [x1,y0,z1], [x0,y0,z1]); // -Y
      };
      // Floor at z=0.0, Roof at z=4.0
      addQuad([-6,-6,0], [6,-6,0], [6,6,0], [-6,6,0]);
      addQuad([-6,-6,4], [-6,6,4], [6,6,4], [6,-6,4]);
      // 4 exterior walls
      addBoxTris(5.8, -6, 0, 6.0, 6, 4);   // +X wall
      addBoxTris(-6.0, -6, 0, -5.8, 6, 4); // -X wall
      addBoxTris(-6, 5.8, 0, 6, 6.0, 4);   // +Y wall
      addBoxTris(-6, -6.0, 0, 6, -5.8, 4); // -Y wall

      const buf = new ArrayBuffer(84 + tris.length * 50);
      const dv = new DataView(buf);
      dv.setUint32(80, tris.length, true);
      for (let i = 0; i < tris.length; i++) {
        let off = 84 + i * 50 + 12;
        for (const v of tris[i]) {
          dv.setFloat32(off + 0, v[0], true);
          dv.setFloat32(off + 4, v[1], true);
          dv.setFloat32(off + 8, v[2], true);
          off += 12;
        }
      }
      return new Uint8Array(buf);
    }

    const tugRoomSdf = `<?xml version="1.0" ?>
<sdf version="1.7">
  <world name="tugbot_room_test">
    <gravity>0 0 -9.8</gravity>
    <physics type="ode"><max_step_size>0.01</max_step_size></physics>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
      </link>
    </model>
    <model name="hollow_warehouse">
      <static>true</static>
      <link name="base">
        <collision name="wh_col"><geometry><mesh><uri>Warehouse/meshes/hollow_room.stl</uri></mesh></geometry></collision>
      </link>
    </model>
    <model name="heavy_tug">
      <pose>0 0 0.05 0 0 0</pose>
      <self_collide>false</self_collide>
      <link name="base_link">
        <inertial><mass>46.2</mass><inertia><ixx>1.55</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1.55</iyy><iyz>0</iyz><izz>1.55</izz></inertia></inertial>
        <collision name="body_col"><pose>0 0 0.25 0 0 0</pose><geometry><box><size>0.6 0.45 0.35</size></box></geometry></collision>
      </link>
      <link name="wheel_left">
        <pose>0 0.257 0.195 -1.570796327 0 0</pose>
        <inertial><mass>0.1</mass><inertia><ixx>0.0000175</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.0000175</iyy><iyz>0</iyz><izz>0.00003125</izz></inertia></inertial>
        <collision name="wl_col"><geometry><cylinder><radius>0.195</radius><length>0.05</length></cylinder></geometry></collision>
      </link>
      <link name="wheel_right">
        <pose>0 -0.257 0.195 1.570796327 0 0</pose>
        <inertial><mass>0.1</mass><inertia><ixx>0.0000175</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.0000175</iyy><iyz>0</iyz><izz>0.00003125</izz></inertia></inertial>
        <collision name="wr_col"><geometry><cylinder><radius>0.195</radius><length>0.05</length></cylinder></geometry></collision>
      </link>
      <link name="wheel_front">
        <pose>0.18 0 0.035 0 0 0</pose>
        <inertial><mass>0.1</mass><inertia><ixx>0.0001</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.0001</iyy><iyz>0</iyz><izz>0.0001</izz></inertia></inertial>
        <collision name="wf_col"><geometry><sphere><radius>0.035</radius></sphere></geometry></collision>
      </link>
      <link name="wheel_back">
        <pose>-0.20 0 0.035 0 0 0</pose>
        <inertial><mass>0.1</mass><inertia><ixx>0.0001</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.0001</iyy><iyz>0</iyz><izz>0.0001</izz></inertia></inertial>
        <collision name="wb_col"><geometry><sphere><radius>0.035</radius></sphere></geometry></collision>
      </link>
      <joint name="wheel_left_joint" type="revolute">
        <parent>base_link</parent><child>wheel_left</child>
        <axis><xyz>0 0 1</xyz><limit><effort>9.6</effort></limit><dynamics><damping>3.0</damping><friction>0.5</friction></dynamics></axis>
      </joint>
      <joint name="wheel_right_joint" type="revolute">
        <parent>base_link</parent><child>wheel_right</child>
        <axis><xyz>0 0 -1</xyz><limit><effort>9.6</effort></limit><dynamics><damping>3.0</damping><friction>0.5</friction></dynamics></axis>
      </joint>
      <joint name="wheel_front_joint" type="ball">
        <parent>base_link</parent><child>wheel_front</child>
        <axis><dynamics><damping>10</damping></dynamics></axis>
      </joint>
      <joint name="wheel_back_joint" type="ball">
        <parent>base_link</parent><child>wheel_back</child>
        <axis><dynamics><damping>10</damping></dynamics></axis>
      </joint>
      <plugin filename="ignition-gazebo-diff-drive-system" name="ignition::gazebo::systems::DiffDrive">
        <left_joint>wheel_left_joint</left_joint>
        <right_joint>wheel_right_joint</right_joint>
        <wheel_separation>0.5605</wheel_separation>
        <wheel_radius>0.195</wheel_radius>
      </plugin>
    </model>
  </world>
</sdf>`;

    const loadTugRoomP = waitWorkerMsg((m) => m && m.type === "cmd_done" && m.cmd === "load_world");
    channel.port1.postMessage({
      type: "load_world",
      worldName: "tugbot_room_test",
      sdfXml: tugRoomSdf,
      paused: false,
      virtualFiles: [
        { path: "Warehouse/meshes/hollow_room.stl", bytes: buildHollowRoomStl() },
      ],
    });
    const ltrRes = await loadTugRoomP;
    assert.equal(ltrRes.ok, 1, "Hollow warehouse + heavy tugbot world failed to load");
    await new Promise((r) => setTimeout(r, 30));
    assert.ok(
      portEvents.logs.some((l) => l.message.includes("Decomposed concave static collision mesh") && l.message.includes("hollow_room.stl")),
      "Expected concave static mesh decomposition log for hollow_room.stl"
    );
    assert.ok(
      portEvents.logs.some((l) => l.message.includes("Adapted ODE wheel/caster dynamics on 'heavy_tug'")),
      "Expected ODE wheel/caster adaptation log for heavy_tug"
    );

    // 10a. At-rest stability inside hollow room (zero jitter / zero hull ejection!)
    const restZs10 = [];
    let restPose10 = null;
    for (let i = 0; i < 5; i++) {
      const r = await stepWorker(20, 0.2);
      restPose10 = r.poses.pose.find((p) => p.scoped_name === "heavy_tug::base_link");
      restZs10.push(restPose10.position.z);
    }
    const zJitter10 = Math.max(...restZs10.slice(1)) - Math.min(...restZs10.slice(1));
    assert.ok(Math.abs(restPose10.position.x) < 0.05 && Math.abs(restPose10.position.y) < 0.05,
      `heavy_tug should rest steadily inside decomposed hollow room, got (${restPose10.position.x}, ${restPose10.position.y})`);
    assert.ok(zJitter10 < 0.005, `heavy_tug at-rest Z jitter should be <5mm, got ${(zJitter10 * 1000).toFixed(2)}mm`);

    // 10b. Drive forward (+X) smoothly via /model/heavy_tug/cmd_vel
    channel.port1.postMessage({
      type: "pub",
      topic: "/model/heavy_tug/cmd_vel",
      data: { linear: { x: 1.0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } },
    });
    await new Promise((r) => setTimeout(r, 20));
    const fwd10 = await stepWorker(200, 2.0);
    const fwdPose10 = fwd10.poses.pose.find((p) => p.scoped_name === "heavy_tug::base_link");
    assert.ok(fwdPose10.position.x > 1.3, `Expected heavy_tug to drive >1.3m in 2s, got x=${fwdPose10.position.x.toFixed(3)}m`);

    // 10c. Keep driving forward into +X exterior wall (x=5.8) — must collide cleanly and NOT tunnel outside!
    const wall10 = await stepWorker(600, 6.0);
    const wallPose10 = wall10.poses.pose.find((p) => p.scoped_name === "heavy_tug::base_link");
    assert.ok(wallPose10.position.x > 4.0 && wallPose10.position.x < 5.75,
      `Expected heavy_tug to stop cleanly against decomposed +X wall (x=5.8), got x=${wallPose10.position.x.toFixed(3)}m`);

    // 10d. Turn smoothly in place via /model/heavy_tug/cmd_vel
    channel.port1.postMessage({
      type: "pub",
      topic: "/model/heavy_tug/cmd_vel",
      data: { linear: { x: -0.5, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } },
    });
    await new Promise((r) => setTimeout(r, 15));
    await stepWorker(100, 1.0); // back slightly off the wall
    channel.port1.postMessage({
      type: "pub",
      topic: "/model/heavy_tug/cmd_vel",
      data: { linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 1.0 } },
    });
    await new Promise((r) => setTimeout(r, 15));
    const turn10 = await stepWorker(200, 2.0);
    const turnPose10 = turn10.poses.pose.find((p) => p.scoped_name === "heavy_tug::base_link");
    const tq = turnPose10.orientation;
    const turnYawDeg = Math.atan2(2 * (tq.w * tq.z + tq.x * tq.y), 1 - 2 * (tq.y * tq.y + tq.z * tq.z)) * 180 / Math.PI;
    assert.ok(Math.abs(turnYawDeg) > 35.0, `Expected heavy_tug to turn >35deg in 2s, got ${turnYawDeg.toFixed(1)}deg`);
    assert.equal(portEvents.errors.length, 0, `Worker errors during TEST 10: ${JSON.stringify(portEvents.errors)}`);
    console.log(
      `[TEST 10] Concave hollow room + heavy Tugbot verified: at-rest zJitter=${(zJitter10 * 1000).toFixed(2)}mm, ` +
      `drive2s x=+${fwdPose10.position.x.toFixed(3)}m, wall-stop x=${wallPose10.position.x.toFixed(3)}m (<5.8m), ` +
      `turn2s yaw=${turnYawDeg.toFixed(1)}deg`
    );

    // -----------------------------------------------------------------------
    // TEST 11: Hot-switch multi-sensor robot world -> standalone 0-sensor model
    //          (Forklift-style CRLF SDF with .glb visual + box/cyl colliders) -> back
    // -----------------------------------------------------------------------
    const forkliftLikeSdf = [
      '<?xml version="1.0" ?>',
      '<sdf version="1.6">',
      '  <model name="Forklift">',
      '    <link name="base_link">',
      '      <visual name="base_visual">',
      '        <geometry><mesh><uri>base_visual.glb</uri></mesh></geometry>',
      '      </visual>',
      '      <collision name="wheel_fl"><pose>-0.45 0.68 0.28 0 1.570796 0</pose><geometry><cylinder><radius>0.28</radius><length>0.22</length></cylinder></geometry></collision>',
      '      <collision name="wheel_fr"><pose>0.45 0.68 0.28 0 1.570796 0</pose><geometry><cylinder><radius>0.28</radius><length>0.22</length></cylinder></geometry></collision>',
      '      <collision name="wheel_rl"><pose>-0.46 -0.55 0.22 0 1.570796 0</pose><geometry><cylinder><radius>0.22</radius><length>0.16</length></cylinder></geometry></collision>',
      '      <collision name="wheel_rr"><pose>0.46 -0.55 0.22 0 1.570796 0</pose><geometry><cylinder><radius>0.22</radius><length>0.16</length></cylinder></geometry></collision>',
      '      <collision name="body_box"><pose>0 0 0.8 0 0 0</pose><geometry><box><size>1.1 1.6 1.0</size></box></geometry></collision>',
      '    </link>',
      '  </model>',
      '</sdf>',
    ].join('\r\n');

    // First load multi-sensor world (spot_like_bot), step, then hot-switch to Forklift
    const readyBefore11 = portEvents.readyWorlds.length;
    const loadForkliftP = waitWorkerMsg((m) => m && m.type === "cmd_done" && m.cmd === "load_world");
    channel.port1.postMessage({
      type: "load_world",
      worldName: "Forklift",
      sdfXml: forkliftLikeSdf,
      paused: false,
      virtualFiles: [],
    });
    const lfRes = await loadForkliftP;
    assert.equal(lfRes.ok, 1, "Hot-switch to standalone Forklift model failed");
    await new Promise((r) => setTimeout(r, 30));
    const ready11 = portEvents.readyWorlds[readyBefore11];
    assert.ok(ready11 && ready11.entities.some((e) => e.name === "Forklift" && e.kind === "model"),
      `Expected Forklift model in ready.entities: ${JSON.stringify(ready11?.entities)}`);
    assert.equal(ready11.entities.filter((e) => e.kind === "sensor").length, 0, "Forklift should have 0 sensors");
    const lfStep = await stepWorker(60, 0.24);
    const lfPose = lfStep.poses.pose.find((p) => p.scoped_name === "Forklift::base_link");
    assert.ok(lfPose && Math.abs(lfPose.position.z) < 0.05, `Forklift should rest cleanly on ground, got z=${lfPose?.position.z}`);
    assert.equal(portEvents.errors.length, 0, `Worker errors during TEST 11: ${JSON.stringify(portEvents.errors)}`);
    console.log(`[TEST 11] Hot-switch to standalone CRLF Forklift verified: z=${lfPose.position.z.toFixed(4)}m, entities=${ready11.entities.length}, 0 errors`);

    console.log("ALL PHASE W3 + UPSTREAM PLUGIN + UPLOAD + SET_POSE + LOG + CONCAVE ROOM + HOT-SWITCH WORKER SMOKE TESTS PASSED!");
  } finally {
    clearInterval(poller);
    channel.port1.close();
    await worker.terminate();
  }
}

main().catch((err) => {
  console.error("SMOKE TEST FAILED:", err);
  process.exit(1);
});
