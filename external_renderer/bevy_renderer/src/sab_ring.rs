//! Lock-free `SharedArrayBuffer` bidirectional Wire Protocol v2 control ring
//! (`sab_control`) and 4-slot sensor buffer pool (`sab_sensor_pool`) matching
//! `SensorBufferRing.hh` (`magic = 0x475A5342`, `BufferKind::SharedArrayBuffer = 5`).
//!
//! Pure-Rust SPSC ring planning & binary header layout helpers compile and run
//! unit tests natively; browser `js_sys::SharedArrayBuffer` + `js_sys::Atomics`
//! I/O lives under `#[cfg(target_arch = "wasm32")]`.

#![allow(dead_code)]

use crate::protocol_v2::{BufferKind, ExternalBufferDescriptor};

/// Magic identifier for both `sab_control` and `SensorBufferPoolHeader` ("GZSB").
pub const SAB_MAGIC: u32 = 0x475A_5342;
pub const SAB_VERSION: u32 = 1;

/// 512-byte cache-line-aligned `sab_control` header offsets (in bytes).
pub const SAB_CTRL_HEADER_BYTES: u32 = 512;
pub const SAB_CTRL_OFF_MAGIC: u32 = 0;
pub const SAB_CTRL_OFF_VERSION: u32 = 4;
pub const SAB_CTRL_OFF_S2R_OFF: u32 = 8;
pub const SAB_CTRL_OFF_S2R_CAP: u32 = 12;
pub const SAB_CTRL_OFF_R2S_OFF: u32 = 16;
pub const SAB_CTRL_OFF_R2S_CAP: u32 = 20;
pub const SAB_CTRL_OFF_FLAGS: u32 = 24;
pub const SAB_CTRL_OFF_RESERVED: u32 = 28;

// Int32Array indices (byte_offset / 4) for atomic ring cursors
pub const SAB_I32_S2R_WRITE_HEAD: u32 = 64 / 4; // 16
pub const SAB_I32_S2R_READ_TAIL: u32 = 128 / 4; // 32
pub const SAB_I32_S2R_NOTIFY_SEQ: u32 = 132 / 4; // 33
pub const SAB_I32_R2S_WRITE_HEAD: u32 = 192 / 4; // 48
pub const SAB_I32_R2S_READ_TAIL: u32 = 256 / 4; // 64
pub const SAB_I32_R2S_NOTIFY_SEQ: u32 = 260 / 4; // 65

/// Record wrap-to-0 sentinel stored in `[record_len: u32 LE]`.
pub const SAB_WRAP_SENTINEL: u32 = 0xFFFF_FFFF;

/// 256-byte `SensorBufferPoolHeader` constants (byte-exact with `SensorBufferRing.hh`).
pub const SAB_SENSOR_HEADER_BYTES: u64 = 256;
pub const SAB_SENSOR_SLOTS: usize = 4;
pub const SAB_SENSOR_SLOT_NONE: u32 = 4;
pub const SAB_SENSOR_POOL_ALIGN: u64 = 256;
pub const SAB_SENSOR_PLANE_ALIGN: u64 = 64;

#[inline]
pub const fn align4_u32(n: u32) -> u32 {
    (n + 3) & !3
}

#[inline]
pub const fn align_u64(n: u64, align: u64) -> u64 {
    (n + (align - 1)) & !(align - 1)
}

#[inline]
pub const fn align_sensor_plane(n: u64) -> u64 {
    align_u64(n, SAB_SENSOR_PLANE_ALIGN)
}

/// Compute default 50/50 split of a `sab_control` buffer of `byte_length` bytes.
#[inline]
pub const fn default_sab_control_layout(byte_length: u32) -> Option<(u32, u32, u32, u32)> {
    let aligned_total = byte_length & !3;
    if aligned_total < SAB_CTRL_HEADER_BYTES + 128 {
        return None;
    }
    let half = (aligned_total / 2) & !3;
    if half <= SAB_CTRL_HEADER_BYTES + 32 || aligned_total <= half + 32 {
        return None;
    }
    let s2r_off = SAB_CTRL_HEADER_BYTES;
    let s2r_cap = half - SAB_CTRL_HEADER_BYTES;
    let r2s_off = half;
    let r2s_cap = aligned_total - half;
    Some((s2r_off, s2r_cap, r2s_off, r2s_cap))
}

/// Write plan returned by [`sab_ring_plan_write`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SabWritePlan {
    /// If `Some(pos)`, write `SAB_WRAP_SENTINEL` (`0xFFFFFFFF`) at ring offset `pos` first.
    pub wrap_sentinel_at: Option<u32>,
    /// Ring-relative byte offset where `[record_len: u32 LE][record_bytes...]` should be written.
    pub write_pos: u32,
    /// Next `write_head` value to publish with Release ordering after copying data.
    pub new_head: u32,
}

/// Plan a single SPSC record write into a byte ring of capacity `cap` (4-byte aligned).
///
/// Invariants:
/// - `head < cap`, `tail < cap`, `head % 4 == 0`, `tail % 4 == 0`, `cap % 4 == 0`.
/// - `record_len > 0` and `record_len != SAB_WRAP_SENTINEL`.
/// - Never lets `new_head == tail`, so `head == tail` ALWAYS unambiguously means empty.
pub fn sab_ring_plan_write(
    head: u32,
    tail: u32,
    cap: u32,
    record_len: u32,
) -> Option<SabWritePlan> {
    if cap < 16
        || (cap & 3) != 0
        || head >= cap
        || tail >= cap
        || (head & 3) != 0
        || (tail & 3) != 0
        || record_len == 0
        || record_len == SAB_WRAP_SENTINEL
    {
        return None;
    }
    let total = align4_u32(4u32.checked_add(record_len)?);
    if total >= cap {
        return None;
    }

    if head >= tail {
        let rem = cap - head;
        // Can we fit contiguously at `head`?
        if total < rem {
            return Some(SabWritePlan {
                wrap_sentinel_at: None,
                write_pos: head,
                new_head: head + total,
            });
        }
        if total == rem && tail > 0 {
            // Exact fit to end of buffer, wrapping `new_head` cleanly to 0 (safe because tail > 0).
            return Some(SabWritePlan {
                wrap_sentinel_at: None,
                write_pos: head,
                new_head: 0,
            });
        }
        // Otherwise wrap to offset 0 by placing `SAB_WRAP_SENTINEL` at `head` (rem >= 4 always).
        if total < tail {
            return Some(SabWritePlan {
                wrap_sentinel_at: Some(head),
                write_pos: 0,
                new_head: total,
            });
        }
        None
    } else {
        // head < tail: contiguous free space is `tail - head`, must leave >= 4 bytes free.
        if total < (tail - head) {
            Some(SabWritePlan {
                wrap_sentinel_at: None,
                write_pos: head,
                new_head: head + total,
            })
        } else {
            None
        }
    }
}

/// Next step returned by [`sab_ring_plan_read`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SabReadPlan {
    Empty,
    /// Reader saw `SAB_WRAP_SENTINEL` at `tail`: publish `read_tail = 0` and re-read.
    WrapToZero,
    /// Valid record starting at `data_pos` (`tail + 4`) of `len` bytes; publish `next_tail` after reading.
    Record {
        data_pos: u32,
        len: u32,
        next_tail: u32,
    },
    /// Malformed length (corrupted ring).
    Invalid,
}

/// Plan a single SPSC record read given `head`, `tail`, `cap`, and the `u32` at `tail`.
pub fn sab_ring_plan_read(head: u32, tail: u32, cap: u32, raw_len: u32) -> SabReadPlan {
    if head == tail {
        return SabReadPlan::Empty;
    }
    if tail >= cap || (tail & 3) != 0 || (cap & 3) != 0 {
        return SabReadPlan::Invalid;
    }
    if raw_len == SAB_WRAP_SENTINEL {
        return SabReadPlan::WrapToZero;
    }
    if raw_len == 0 {
        return SabReadPlan::Invalid;
    }
    let Some(sum) = 4u32.checked_add(raw_len) else {
        return SabReadPlan::Invalid;
    };
    let total = align4_u32(sum);
    if total > cap - tail {
        return SabReadPlan::Invalid;
    }
    let next_raw = tail + total;
    let next_tail = if next_raw == cap { 0 } else { next_raw };
    SabReadPlan::Record {
        data_pos: tail + 4,
        len: raw_len,
        next_tail,
    }
}

/// Format `ExternalBufferDescriptor.shm_name` for a `SharedArrayBuffer` sub-ring.
pub fn format_sab_shm_name(pool_byte_offset: u64, pool_byte_size: u64) -> String {
    format!("sab:{pool_byte_offset}:{pool_byte_size}")
}

/// Parse `sab:<pool_byte_offset>:<pool_byte_size>` back into `(offset, size)`.
pub fn parse_sab_shm_name(name: &str) -> Option<(u64, u64)> {
    let rest = name.strip_prefix("sab:")?;
    let (off_s, sz_s) = rest.split_once(':')?;
    Some((off_s.parse::<u64>().ok()?, sz_s.parse::<u64>().ok()?))
}

/// Build an `ExternalBufferDescriptor` pointing into `sab_sensor_pool`.
///
/// `byte_offset` follows `SensorBufferRing.hh` (`hdr.slot_offsets[slot_index] + plane_offset_in_slot`),
/// i.e. relative to `pool_byte_offset` (so absolute byte offset inside `sab_sensor_pool`
/// is `pool_byte_offset + desc.byte_offset`).
#[allow(clippy::too_many_arguments)]
pub fn make_sab_buffer_descriptor(
    pool_byte_offset: u64,
    pool_byte_size: u64,
    pool_id: u32,
    generation: u32,
    slot_index: u32,
    frame_seq: u64,
    slot_offset_in_pool: u64,
    plane_offset_in_slot: u64,
    plane_byte_length: u64,
    width: u32,
    height: u32,
    stride_bytes: u32,
    pixel_format: u32,
) -> ExternalBufferDescriptor {
    ExternalBufferDescriptor {
        kind: BufferKind::SharedArrayBuffer,
        pool_id,
        generation,
        slot_index,
        frame_seq,
        byte_offset: slot_offset_in_pool + plane_offset_in_slot,
        byte_length: plane_byte_length,
        width,
        height,
        stride_bytes,
        pixel_format,
        iosurface_id: 0,
        dma_buf_fd: -1,
        sync_timeline_val: 0,
        pool_name: format_sab_shm_name(pool_byte_offset, pool_byte_size),
    }
}

// ============================================================================
// Wasm32 Browser SharedArrayBuffer + Atomics Implementation
// ============================================================================

#[cfg(target_arch = "wasm32")]
mod wasm_sab {
    use super::*;
    use std::cell::RefCell;
    use std::collections::HashMap;
    use bevy::log::{info, warn};
    use js_sys::{Atomics, Int32Array, SharedArrayBuffer, Uint8Array};

    struct SabControlHandles {
        sab: SharedArrayBuffer,
        i32_view: Int32Array,
        u8_view: Uint8Array,
        s2r_off: u32,
        s2r_cap: u32,
        r2s_off: u32,
        r2s_cap: u32,
    }

    struct SabSensorSubRing {
        sensor_id: u64,
        pool_id: u32,
        generation: u32,
        base_off: u64,
        slot_size_bytes: u64,
        total_bytes: u64,
        slot_offsets: [u64; SAB_SENSOR_SLOTS],
        last_slot: u32,
        next_seq: u64,
    }

    struct SabSensorPoolState {
        sab: SharedArrayBuffer,
        i32_view: Int32Array,
        total_cap: u64,
        next_alloc_off: u64,
        next_pool_id: u32,
        rings: HashMap<u64, SabSensorSubRing>,
    }

    thread_local! {
        static ACTIVE_SAB_CONTROL: RefCell<Option<SabControlHandles>> = const { RefCell::new(None) };
        static ACTIVE_SAB_SENSOR_POOL: RefCell<Option<SabSensorPoolState>> = const { RefCell::new(None) };
    }

    #[inline]
    fn atomic_load_i32(view: &Int32Array, idx: u32) -> i32 {
        Atomics::load(view, idx).unwrap_or(0)
    }

    #[inline]
    fn atomic_store_i32(view: &Int32Array, idx: u32, val: i32) {
        let _ = Atomics::store(view, idx, val);
    }

    #[inline]
    fn write_u32_le(u8_view: &Uint8Array, off: u32, val: u32) {
        let b = val.to_le_bytes();
        u8_view.set_index(off, b[0]);
        u8_view.set_index(off + 1, b[1]);
        u8_view.set_index(off + 2, b[2]);
        u8_view.set_index(off + 3, b[3]);
    }

    #[inline]
    fn read_u32_le(u8_view: &Uint8Array, off: u32) -> u32 {
        u32::from_le_bytes([
            u8_view.get_index(off),
            u8_view.get_index(off + 1),
            u8_view.get_index(off + 2),
            u8_view.get_index(off + 3),
        ])
    }

    #[inline]
    fn write_u64_le_i32_atomic(i32_view: &Int32Array, byte_off: u64, val: u64) {
        let lo = (val & 0xFFFF_FFFF) as u32 as i32;
        let hi = (val >> 32) as u32 as i32;
        let idx = (byte_off / 4) as u32;
        atomic_store_i32(i32_view, idx, lo);
        atomic_store_i32(i32_view, idx + 1, hi);
    }

    /// Install (or replace) the active `sab_control` `SharedArrayBuffer`.
    /// Initializes the 512-byte header if `magic != 0x475A5342`.
    pub fn install_sab_control(sab: SharedArrayBuffer) -> bool {
        let byte_len = sab.byte_length();
        let Some((def_s2r_off, def_s2r_cap, def_r2s_off, def_r2s_cap)) =
            default_sab_control_layout(byte_len)
        else {
            warn!("[bevy-v2-sab] sab_control too small ({byte_len} bytes)");
            return false;
        };

        let i32_view = Int32Array::new(&sab);
        let u8_view = Uint8Array::new(&sab);
        let existing_magic = atomic_load_i32(&i32_view, 0) as u32;

        let (s2r_off, s2r_cap, r2s_off, r2s_cap) = if existing_magic == SAB_MAGIC {
            let so = atomic_load_i32(&i32_view, SAB_CTRL_OFF_S2R_OFF / 4) as u32;
            let sc = atomic_load_i32(&i32_view, SAB_CTRL_OFF_S2R_CAP / 4) as u32;
            let ro = atomic_load_i32(&i32_view, SAB_CTRL_OFF_R2S_OFF / 4) as u32;
            let rc = atomic_load_i32(&i32_view, SAB_CTRL_OFF_R2S_CAP / 4) as u32;
            if so >= SAB_CTRL_HEADER_BYTES
                && sc >= 64
                && ro >= SAB_CTRL_HEADER_BYTES
                && rc >= 64
                && (so as u64 + sc as u64) <= byte_len as u64
                && (ro as u64 + rc as u64) <= byte_len as u64
            {
                (so, sc, ro, rc)
            } else {
                warn!("[bevy-v2-sab] Invalid existing sab_control header bounds; re-initializing");
                init_control_header(&i32_view, def_s2r_off, def_s2r_cap, def_r2s_off, def_r2s_cap);
                (def_s2r_off, def_s2r_cap, def_r2s_off, def_r2s_cap)
            }
        } else {
            init_control_header(&i32_view, def_s2r_off, def_s2r_cap, def_r2s_off, def_r2s_cap);
            (def_s2r_off, def_s2r_cap, def_r2s_off, def_r2s_cap)
        };

        info!(
            "[bevy-v2-sab] Attached sab_control ({} MiB: s2r={}..+{}, r2s={}..+{})",
            byte_len / (1024 * 1024),
            s2r_off,
            s2r_cap,
            r2s_off,
            r2s_cap
        );

        ACTIVE_SAB_CONTROL.with(|cell| {
            *cell.borrow_mut() = Some(SabControlHandles {
                sab,
                i32_view,
                u8_view,
                s2r_off,
                s2r_cap,
                r2s_off,
                r2s_cap,
            });
        });
        true
    }

    fn init_control_header(
        i32_view: &Int32Array,
        s2r_off: u32,
        s2r_cap: u32,
        r2s_off: u32,
        r2s_cap: u32,
    ) {
        atomic_store_i32(i32_view, SAB_CTRL_OFF_VERSION / 4, SAB_VERSION as i32);
        atomic_store_i32(i32_view, SAB_CTRL_OFF_S2R_OFF / 4, s2r_off as i32);
        atomic_store_i32(i32_view, SAB_CTRL_OFF_S2R_CAP / 4, s2r_cap as i32);
        atomic_store_i32(i32_view, SAB_CTRL_OFF_R2S_OFF / 4, r2s_off as i32);
        atomic_store_i32(i32_view, SAB_CTRL_OFF_R2S_CAP / 4, r2s_cap as i32);
        atomic_store_i32(i32_view, SAB_CTRL_OFF_FLAGS / 4, 0);
        atomic_store_i32(i32_view, SAB_CTRL_OFF_RESERVED / 4, 0);
        atomic_store_i32(i32_view, SAB_I32_S2R_WRITE_HEAD, 0);
        atomic_store_i32(i32_view, SAB_I32_S2R_READ_TAIL, 0);
        atomic_store_i32(i32_view, SAB_I32_S2R_NOTIFY_SEQ, 0);
        atomic_store_i32(i32_view, SAB_I32_R2S_WRITE_HEAD, 0);
        atomic_store_i32(i32_view, SAB_I32_R2S_READ_TAIL, 0);
        atomic_store_i32(i32_view, SAB_I32_R2S_NOTIFY_SEQ, 0);
        // Publish magic last (Release)
        atomic_store_i32(i32_view, SAB_CTRL_OFF_MAGIC / 4, SAB_MAGIC as i32);
    }

    /// Install (or replace) the active `sab_sensor_pool` `SharedArrayBuffer`.
    pub fn install_sab_sensor_pool(sab: SharedArrayBuffer) {
        let total_cap = sab.byte_length() as u64;
        let i32_view = Int32Array::new(&sab);
        info!(
            "[bevy-v2-sab] Attached sab_sensor_pool ({} MiB)",
            total_cap / (1024 * 1024)
        );
        ACTIVE_SAB_SENSOR_POOL.with(|cell| {
            *cell.borrow_mut() = Some(SabSensorPoolState {
                sab,
                i32_view,
                total_cap,
                next_alloc_off: 0,
                next_pool_id: 1,
                rings: HashMap::new(),
            });
        });
    }

    pub fn is_sab_control_installed() -> bool {
        ACTIVE_SAB_CONTROL.with(|cell| cell.borrow().is_some())
    }

    pub fn is_sab_sensor_pool_installed() -> bool {
        ACTIVE_SAB_SENSOR_POOL.with(|cell| cell.borrow().is_some())
    }

    /// Drain all available framed records from `sab_control`'s `sim_to_ren` ring
    /// non-blockingly (main thread NEVER calls `Atomics.wait`).
    /// Each returned `Vec<u8>` is the raw 6-byte-framed record `[msg_type][rpc_kind][req_id][GZR2]`.
    pub fn sab_control_drain_incoming() -> Vec<Vec<u8>> {
        let mut out = Vec::new();
        ACTIVE_SAB_CONTROL.with(|cell| {
            let borrow = cell.borrow();
            let Some(ref ctrl) = *borrow else {
                return;
            };
            let cap = ctrl.s2r_cap;
            let base = ctrl.s2r_off;
            let mut tail = atomic_load_i32(&ctrl.i32_view, SAB_I32_S2R_READ_TAIL) as u32;

            // Cap iterations per tick to guard against pathological bursts
            for _ in 0..4096 {
                let head = atomic_load_i32(&ctrl.i32_view, SAB_I32_S2R_WRITE_HEAD) as u32;
                if tail == head {
                    break;
                }
                let raw_len = read_u32_le(&ctrl.u8_view, base + tail);
                match sab_ring_plan_read(head, tail, cap, raw_len) {
                    SabReadPlan::Empty => break,
                    SabReadPlan::WrapToZero => {
                        tail = 0;
                        atomic_store_i32(&ctrl.i32_view, SAB_I32_S2R_READ_TAIL, 0);
                    }
                    SabReadPlan::Record {
                        data_pos,
                        len,
                        next_tail,
                    } => {
                        let mut buf = vec![0u8; len as usize];
                        let slice_view =
                            Uint8Array::new_with_byte_offset_and_length(&ctrl.sab, base + data_pos, len);
                        slice_view.copy_to(&mut buf);
                        tail = next_tail;
                        atomic_store_i32(&ctrl.i32_view, SAB_I32_S2R_READ_TAIL, tail as i32);
                        out.push(buf);
                    }
                    SabReadPlan::Invalid => {
                        warn!(
                            "[bevy-v2-sab] Invalid record len={raw_len} at tail={tail} (head={head}, cap={cap}); resyncing tail=head"
                        );
                        tail = head;
                        atomic_store_i32(&ctrl.i32_view, SAB_I32_S2R_READ_TAIL, tail as i32);
                        break;
                    }
                }
            }
        });
        out
    }

    /// Write a single 6-byte-framed record into `sab_control`'s `ren_to_sim` ring
    /// and wake the waiting Worker via `Atomics.add` + `Atomics.notify`.
    /// Returns `false` if `ren_to_sim` currently lacks free space (caller retries next tick).
    pub fn sab_control_try_write_frame(framed_record: &[u8]) -> bool {
        let len = framed_record.len() as u32;
        if len == 0 || len == SAB_WRAP_SENTINEL {
            return true;
        }
        ACTIVE_SAB_CONTROL.with(|cell| {
            let borrow = cell.borrow();
            let Some(ref ctrl) = *borrow else {
                return false;
            };
            let head = atomic_load_i32(&ctrl.i32_view, SAB_I32_R2S_WRITE_HEAD) as u32;
            let tail = atomic_load_i32(&ctrl.i32_view, SAB_I32_R2S_READ_TAIL) as u32;
            let Some(plan) = sab_ring_plan_write(head, tail, ctrl.r2s_cap, len) else {
                return false;
            };
            let base = ctrl.r2s_off;
            if let Some(wrap_at) = plan.wrap_sentinel_at {
                write_u32_le(&ctrl.u8_view, base + wrap_at, SAB_WRAP_SENTINEL);
            }
            write_u32_le(&ctrl.u8_view, base + plan.write_pos, len);
            let dst = Uint8Array::new_with_byte_offset_and_length(
                &ctrl.sab,
                base + plan.write_pos + 4,
                len,
            );
            dst.copy_from(framed_record);
            // Publish updated write_head (Release) then bump & notify ren_to_sim.notify_seq
            atomic_store_i32(&ctrl.i32_view, SAB_I32_R2S_WRITE_HEAD, plan.new_head as i32);
            let _ = Atomics::add(&ctrl.i32_view, SAB_I32_R2S_NOTIFY_SEQ, 1);
            let _ = Atomics::notify(&ctrl.i32_view, SAB_I32_R2S_NOTIFY_SEQ);
            true
        })
    }

    /// Acquired slot handle returned by [`sab_sensor_write_planes`] callback.
    pub struct SabSensorSlotMeta {
        pub pool_byte_offset: u64,
        pub pool_byte_size: u64,
        pub pool_id: u32,
        pub generation: u32,
        pub slot_index: u32,
        pub slot_offset_in_pool: u64,
        pub frame_seq: u64,
    }

    impl SabSensorSlotMeta {
        #[allow(clippy::too_many_arguments)]
        pub fn make_descriptor(
            &self,
            plane_offset_in_slot: u64,
            plane_bytes: u64,
            width: u32,
            height: u32,
            stride_bytes: u32,
            pixel_format: u32,
        ) -> ExternalBufferDescriptor {
            make_sab_buffer_descriptor(
                self.pool_byte_offset,
                self.pool_byte_size,
                self.pool_id,
                self.generation,
                self.slot_index,
                self.frame_seq,
                self.slot_offset_in_pool,
                plane_offset_in_slot,
                plane_bytes,
                width,
                height,
                stride_bytes,
                pixel_format,
            )
        }
    }

    /// Write one or more 64-byte-aligned planes into a sensor's 4-slot sub-ring inside
    /// `sab_sensor_pool` using the exact `SensorBufferPoolHeader` lock-free protocol.
    ///
    /// `planes` is a slice of `(plane_offset_in_slot, bytes)` pairs.
    /// Returns `Some(SabSensorSlotMeta)` on success, or `None` if no `sab_sensor_pool`
    /// is installed or the pool lacks space (caller gracefully falls back to inline CPU).
    pub fn sab_sensor_write_planes(
        sensor_id: u64,
        total_slot_bytes_needed: u64,
        planes: &[(u64, &[u8])],
    ) -> Option<SabSensorSlotMeta> {
        if total_slot_bytes_needed == 0 {
            return None;
        }
        ACTIVE_SAB_SENSOR_POOL.with(|cell| {
            let mut borrow = cell.borrow_mut();
            let pool = borrow.as_mut()?;

            // Ensure a sub-ring with sufficient slot_size_bytes exists for `sensor_id`
            let need_alloc = match pool.rings.get(&sensor_id) {
                Some(r) => r.slot_size_bytes < total_slot_bytes_needed,
                None => true,
            };
            if need_alloc {
                let prev_gen = pool.rings.get(&sensor_id).map(|r| r.generation).unwrap_or(0);
                let slot_size = align_u64(total_slot_bytes_needed, SAB_SENSOR_POOL_ALIGN);
                let total_bytes = SAB_SENSOR_HEADER_BYTES + (SAB_SENSOR_SLOTS as u64) * slot_size;
                let base_off = align_u64(pool.next_alloc_off, SAB_SENSOR_POOL_ALIGN);
                if base_off + total_bytes > pool.total_cap {
                    warn!(
                        "[bevy-v2-sab] sab_sensor_pool exhausted for sensor {sensor_id} (need {total_bytes}B at {base_off}, cap={})",
                        pool.total_cap
                    );
                    return None;
                }
                pool.next_alloc_off = base_off + total_bytes;
                let pool_id = pool.next_pool_id;
                pool.next_pool_id = pool.next_pool_id.wrapping_add(1).max(1);
                let generation = prev_gen + 1;

                let mut slot_offsets = [0u64; SAB_SENSOR_SLOTS];
                for (i, off) in slot_offsets.iter_mut().enumerate() {
                    *off = SAB_SENSOR_HEADER_BYTES + (i as u64) * slot_size;
                }

                // Zero 256-byte header then populate exact SensorBufferPoolHeader fields
                let hdr_u8 = Uint8Array::new_with_byte_offset_and_length(
                    &pool.sab,
                    base_off as u32,
                    SAB_SENSOR_HEADER_BYTES as u32,
                );
                let zeros = [0u8; SAB_SENSOR_HEADER_BYTES as usize];
                hdr_u8.copy_from(&zeros);

                let h = (base_off / 4) as u32;
                atomic_store_i32(&pool.i32_view, h + 1, SAB_VERSION as i32); // offset 4
                atomic_store_i32(&pool.i32_view, h + 2, pool_id as i32); // offset 8
                atomic_store_i32(&pool.i32_view, h + 3, generation as i32); // offset 12
                atomic_store_i32(
                    &pool.i32_view,
                    h + 4,
                    (BufferKind::SharedArrayBuffer as u32) as i32,
                ); // offset 16
                atomic_store_i32(&pool.i32_view, h + 5, SAB_SENSOR_SLOTS as i32); // offset 20
                write_u64_le_i32_atomic(&pool.i32_view, base_off + 24, slot_size);
                write_u64_le_i32_atomic(&pool.i32_view, base_off + 32, total_bytes);
                atomic_store_i32(&pool.i32_view, h + 10, SAB_SENSOR_SLOT_NONE as i32); // latest_slot@40
                atomic_store_i32(&pool.i32_view, h + 11, 0); // overwrite_count@44
                for i in 0..SAB_SENSOR_SLOTS {
                    write_u64_le_i32_atomic(
                        &pool.i32_view,
                        base_off + 128 + (i as u64) * 8,
                        slot_offsets[i],
                    );
                }
                // Publish magic last (Release)
                atomic_store_i32(&pool.i32_view, h, SAB_MAGIC as i32);

                info!(
                    "[bevy-v2-sab] Allocated 4-slot SAB sensor ring sensor_id={sensor_id} pool_id={pool_id} gen={generation} base={base_off} slot={slot_size}B total={total_bytes}B"
                );
                pool.rings.insert(
                    sensor_id,
                    SabSensorSubRing {
                        sensor_id,
                        pool_id,
                        generation,
                        base_off,
                        slot_size_bytes: slot_size,
                        total_bytes,
                        slot_offsets,
                        last_slot: SAB_SENSOR_SLOTS as u32 - 1,
                        next_seq: 0,
                    },
                );
            }

            let ring = pool.rings.get_mut(&sensor_id)?;
            let h = (ring.base_off / 4) as u32;
            let latest = atomic_load_i32(&pool.i32_view, h + 10) as u32;

            // Dekker W1/W2: claim `slot_writing[cand] = 1` FIRST (SeqCst), THEN re-check
            // `slot_pin_count[cand] == 0`, matching `SensorBufferRing.hh`'s Dekker R1/R2
            // reader pinning so concurrent writes and reads can NEVER overlap on a slot.
            let mut chosen: Option<u32> = None;
            for pass in 0..2 {
                for step in 1..=SAB_SENSOR_SLOTS {
                    let cand = ((ring.last_slot as usize + step) % SAB_SENSOR_SLOTS) as u32;
                    if pass == 0 && cand == latest {
                        continue;
                    }
                    let pins_before = atomic_load_i32(&pool.i32_view, h + 16 + cand);
                    let writing_before = atomic_load_i32(&pool.i32_view, h + 20 + cand);
                    if pins_before != 0 || writing_before != 0 {
                        continue;
                    }
                    // W1: publish slot_writing[cand] = 1 (SeqCst via Atomics.store)
                    atomic_store_i32(&pool.i32_view, h + 20 + cand, 1);
                    // W2: re-check slot_pin_count[cand] == 0 after W1
                    if atomic_load_i32(&pool.i32_view, h + 16 + cand) == 0 {
                        chosen = Some(cand);
                        break;
                    }
                    // Reader raced in and pinned this slot; release and try next candidate
                    atomic_store_i32(&pool.i32_view, h + 20 + cand, 0);
                }
                if chosen.is_some() {
                    break;
                }
            }
            let slot = match chosen {
                Some(s) => s,
                None => {
                    let s = ((ring.last_slot as usize + 1) % SAB_SENSOR_SLOTS) as u32;
                    let _ = Atomics::add(&pool.i32_view, h + 11, 1); // overwrite_count@44
                    atomic_store_i32(&pool.i32_view, h + 20 + s, 1);
                    s
                }
            };

            let slot_abs = ring.base_off + ring.slot_offsets[slot as usize];
            for &(plane_off, data) in planes {
                if data.is_empty() {
                    continue;
                }
                let abs_off = slot_abs + plane_off;
                if abs_off + (data.len() as u64) > ring.base_off + ring.total_bytes {
                    atomic_store_i32(&pool.i32_view, h + 20 + slot, 0);
                    return None;
                }
                let dst = Uint8Array::new_with_byte_offset_and_length(
                    &pool.sab,
                    abs_off as u32,
                    data.len() as u32,
                );
                dst.copy_from(data);
            }

            ring.next_seq += 1;
            let seq = ring.next_seq;
            write_u64_le_i32_atomic(
                &pool.i32_view,
                ring.base_off + 96 + (slot as u64) * 8,
                seq,
            );
            // Release slot_writing[slot] = 0 and publish latest_slot = slot
            atomic_store_i32(&pool.i32_view, h + 20 + slot, 0);
            atomic_store_i32(&pool.i32_view, h + 10, slot as i32);
            ring.last_slot = slot;

            Some(SabSensorSlotMeta {
                pool_byte_offset: ring.base_off,
                pool_byte_size: ring.total_bytes,
                pool_id: ring.pool_id,
                generation: ring.generation,
                slot_index: slot,
                slot_offset_in_pool: ring.slot_offsets[slot as usize],
                frame_seq: seq,
            })
        })
    }

    pub fn sab_sensor_remove(sensor_id: u64) {
        ACTIVE_SAB_SENSOR_POOL.with(|cell| {
            if let Some(ref mut pool) = *cell.borrow_mut() {
                pool.rings.remove(&sensor_id);
                if pool.rings.is_empty() {
                    // Reclaim bump arena cleanly after world switch while keeping
                    // `next_pool_id` monotonic so reader caches always detect new sub-rings.
                    pool.next_alloc_off = 0;
                }
            }
        });
    }
}

#[cfg(target_arch = "wasm32")]
pub use wasm_sab::*;

// ============================================================================
// Unit Tests (SPSC Control Ring Wrap-Around, Backpressure & SAB Descriptor Math)
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_sab_control_ring_wrap_and_stress_10k_records() {
        let cap: u32 = 1024;
        let mut mem = vec![0u8; cap as usize];
        let mut head: u32 = 0;
        let mut tail: u32 = 0;

        let write_one = |mem: &mut [u8], head: &mut u32, tail: u32, payload: &[u8]| -> bool {
            let Some(plan) = sab_ring_plan_write(*head, tail, cap, payload.len() as u32) else {
                return false;
            };
            if let Some(w) = plan.wrap_sentinel_at {
                mem[w as usize..w as usize + 4].copy_from_slice(&SAB_WRAP_SENTINEL.to_le_bytes());
            }
            let p = plan.write_pos as usize;
            mem[p..p + 4].copy_from_slice(&(payload.len() as u32).to_le_bytes());
            mem[p + 4..p + 4 + payload.len()].copy_from_slice(payload);
            *head = plan.new_head;
            true
        };

        let read_one = |mem: &[u8], head: u32, tail: &mut u32| -> Option<Vec<u8>> {
            loop {
                if *tail == head {
                    return None;
                }
                let t = *tail as usize;
                let raw_len = u32::from_le_bytes(mem[t..t + 4].try_into().unwrap());
                match sab_ring_plan_read(head, *tail, cap, raw_len) {
                    SabReadPlan::Empty => return None,
                    SabReadPlan::WrapToZero => *tail = 0,
                    SabReadPlan::Record {
                        data_pos,
                        len,
                        next_tail,
                    } => {
                        let data = mem[data_pos as usize..data_pos as usize + len as usize].to_vec();
                        *tail = next_tail;
                        return Some(data);
                    }
                    SabReadPlan::Invalid => panic!("Invalid SAB ring read at tail={}", *tail),
                }
            }
        };

        let mut expected: std::collections::VecDeque<Vec<u8>> = std::collections::VecDeque::new();
        for seq in 0u32..10_000 {
            // Vary record length across 1..220 bytes (including non-multiple-of-4 lengths!)
            let len = ((seq * 37 + 13) % 219 + 1) as usize;
            let mut rec = vec![0u8; len];
            for (i, b) in rec.iter_mut().enumerate() {
                *b = ((seq as usize + i * 7) & 0xFF) as u8;
            }
            // Write until full, draining when full
            while !write_one(&mut mem, &mut head, tail, &rec) {
                let got = read_one(&mem, head, &mut tail).expect("full ring must have readable item");
                assert_eq!(got, expected.pop_front().unwrap());
            }
            expected.push_back(rec);
            // Interleave partial drains every 3 messages
            if seq % 3 == 0 {
                if let Some(got) = read_one(&mem, head, &mut tail) {
                    assert_eq!(got, expected.pop_front().unwrap());
                }
            }
        }
        // Drain remaining
        while let Some(exp) = expected.pop_front() {
            let got = read_one(&mem, head, &mut tail).expect("expected remaining record");
            assert_eq!(got, exp);
        }
        assert_eq!(head, tail);
        assert!(read_one(&mem, head, &mut tail).is_none());
    }

    #[test]
    fn test_sab_shm_name_and_default_layout() {
        let (s2r_off, s2r_cap, r2s_off, r2s_cap) =
            default_sab_control_layout(16 * 1024 * 1024).unwrap();
        assert_eq!(s2r_off, 512);
        assert_eq!(s2r_cap, 8 * 1024 * 1024 - 512);
        assert_eq!(r2s_off, 8 * 1024 * 1024);
        assert_eq!(r2s_cap, 8 * 1024 * 1024);

        let desc = make_sab_buffer_descriptor(
            4096,
            1048832,
            7,
            2,
            3,
            42,
            256 + 3 * 262144,
            64,
            12288,
            64,
            48,
            256,
            crate::protocol_v2::PF_R8G8B8A8,
        );
        assert_eq!(desc.kind, BufferKind::SharedArrayBuffer);
        assert_eq!(desc.byte_offset, 256 + 3 * 262144 + 64);
        assert_eq!(desc.pool_name, "sab:4096:1048832");
        assert_eq!(parse_sab_shm_name(&desc.pool_name), Some((4096, 1048832)));
    }
}
