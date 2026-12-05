//! Universal Tier 1 lock-free triple-buffered CPU shared-memory viewport ring.
//!
//! Binary-compatible byte-for-byte with
//! `src/gz-rendering/remote/include/gz/rendering/remote/ShmViewportRing.hh`.

#![allow(dead_code)]

use std::ffi::CString;
use std::ptr::NonNull;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering, fence};

pub const SHM_VIEWPORT_MAGIC: u32 = 0x475A_5650; // "GZVP"
pub const SHM_VIEWPORT_VERSION: u32 = 1;
pub const SHM_VIEWPORT_SLOTS: u32 = 3;
pub const SHM_READER_NONE: u32 = 3;
pub const SHM_SLOT_ALIGNMENT: u32 = 64;

#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ShmPixelFormat {
    #[default]
    Rgba8Srgb = 0,
    Bgra8Srgb = 1,
    Nv12 = 2,
}

impl ShmPixelFormat {
    pub fn from_u32(v: u32) -> Self {
        match v {
            1 => Self::Bgra8Srgb,
            2 => Self::Nv12,
            _ => Self::Rgba8Srgb,
        }
    }
}

/// Lock-free shared-memory header at byte offset 0 of the ring.
/// Exact memory layout match for C++ `alignas(64) struct ShmViewportHeader` (128 bytes).
#[repr(C, align(64))]
pub struct ShmViewportHeader {
    pub magic: u32,
    pub version: u32,
    pub generation: AtomicU32,
    pub latest_slot: AtomicU32,
    pub reader_slot: AtomicU32,
    pub _pad0: u32,
    pub frame_id: AtomicU64,
    pub width: u32,
    pub height: u32,
    pub stride_bytes: u32,
    pub pixel_format: u32,
    /// `f32::to_bits()` stored atomically (layout-identical to `std::atomic<float>`).
    pub render_ms: AtomicU32,
    /// `f32::to_bits()` stored atomically (layout-identical to `std::atomic<float>`).
    pub fps: AtomicU32,
    pub slot_offsets: [u32; 3],
    pub slot_size_bytes: u32,
    pub slot_frame_ids: [u64; 3],
    pub slot_render_ms: [f32; 3],
    pub slot_fps: [f32; 3],
}

#[inline]
pub const fn align_up(value: u32, align: u32) -> u32 {
    (value + (align - 1)) & !(align - 1)
}

#[inline]
pub fn compute_stride(width: u32, format: ShmPixelFormat) -> u32 {
    match format {
        ShmPixelFormat::Nv12 => align_up(width, SHM_SLOT_ALIGNMENT),
        ShmPixelFormat::Rgba8Srgb | ShmPixelFormat::Bgra8Srgb => {
            align_up(width.saturating_mul(4), SHM_SLOT_ALIGNMENT)
        }
    }
}

#[inline]
pub fn compute_slot_bytes(width: u32, height: u32, format: ShmPixelFormat) -> u32 {
    let stride = compute_stride(width, format);
    let raw = match format {
        ShmPixelFormat::Nv12 => stride.saturating_mul(height + height.div_ceil(2)),
        ShmPixelFormat::Rgba8Srgb | ShmPixelFormat::Bgra8Srgb => stride.saturating_mul(height),
    };
    align_up(raw, SHM_SLOT_ALIGNMENT)
}

/// 32-bit FNV-1a hash matching `gz::rendering::remote::detail::HashFnv1a32`.
#[inline]
pub fn hash_fnv1a_32(s: &str) -> u32 {
    let mut h: u32 = 2166136261;
    for b in s.as_bytes() {
        h ^= *b as u32;
        h = h.wrapping_mul(16777619);
    }
    h
}

/// Exact match for `gz::rendering::remote::detail::NormalizePosixShmName`.
pub fn normalize_posix_shm_name(name: &str) -> String {
    let mut out = String::with_capacity(name.len() + 1);
    out.push('/');
    for c in name.chars() {
        if c == '/' {
            continue;
        }
        if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
            out.push(c);
        } else {
            out.push('_');
        }
    }
    if out.len() > 30 {
        return format!("/gz_vp_{:08x}", hash_fnv1a_32(name));
    }
    out
}

/// Construct a macOS/Linux/Windows safe SHM viewport name (<= 30 bytes including '/'),
/// matching `gz::rendering::remote::MakeShmViewportName` verbatim.
pub fn make_shm_viewport_name(session: &str, camera_id: u64, generation: u32) -> String {
    let mut sanitized = String::with_capacity(session.len());
    for c in session.chars() {
        if c.is_ascii_alphanumeric() || c == '_' {
            sanitized.push(c);
        } else {
            sanitized.push('_');
        }
    }
    if sanitized.is_empty() {
        sanitized.push_str("default");
    }

    let full = format!("/gz_ext_vp_{sanitized}_{camera_id}_{generation}");
    if full.len() <= 30 {
        return full;
    }

    format!(
        "/gz_vp_{:08x}_{}_{}",
        hash_fnv1a_32(&sanitized),
        camera_id % 10_000,
        generation % 10_000
    )
}

/// Construct the session key matching `RemoteOgre2Server` multi-GUI isolation:
/// `session + "_c" + client_id` when `client_id > 0`, else `session`.
pub fn make_client_shm_viewport_name(
    session: &str,
    client_id: u64,
    camera_id: u64,
    generation: u32,
) -> String {
    let session_key = if client_id > 0 {
        format!("{session}_c{client_id}")
    } else {
        session.to_string()
    };
    make_shm_viewport_name(&session_key, camera_id, generation)
}

/// Producer side of the triple-buffered CPU SHM viewport ring.
pub struct ShmViewportWriter {
    base: Option<NonNull<u8>>,
    mapped_bytes: usize,
    shm_name: String,
    last_written_slot: u32,
    #[cfg(unix)]
    fd: i32,
}

unsafe impl Send for ShmViewportWriter {}
unsafe impl Sync for ShmViewportWriter {}

impl Default for ShmViewportWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl ShmViewportWriter {
    pub fn new() -> Self {
        Self {
            base: None,
            mapped_bytes: 0,
            shm_name: String::new(),
            last_written_slot: SHM_READER_NONE,
            #[cfg(unix)]
            fd: -1,
        }
    }

    #[cfg(unix)]
    pub fn create(
        &mut self,
        shm_name: &str,
        width: u32,
        height: u32,
        format: ShmPixelFormat,
        generation: u32,
    ) -> bool {
        self.close(true);
        if width == 0 || height == 0 || shm_name.is_empty() {
            return false;
        }

        let stride = compute_stride(width, format);
        let slot_bytes = compute_slot_bytes(width, height, format);
        let header_bytes = align_up(
            std::mem::size_of::<ShmViewportHeader>() as u32,
            SHM_SLOT_ALIGNMENT,
        );
        let total_bytes =
            (header_bytes as usize) + (slot_bytes as usize) * (SHM_VIEWPORT_SLOTS as usize);

        let posix_name = normalize_posix_shm_name(shm_name);
        let Ok(c_name) = CString::new(posix_name.as_str()) else {
            return false;
        };

        unsafe {
            // Unlink any stale segment first so macOS ftruncate succeeds cleanly.
            libc::shm_unlink(c_name.as_ptr());
            let mut fd = libc::shm_open(
                c_name.as_ptr(),
                libc::O_CREAT | libc::O_EXCL | libc::O_RDWR,
                0o600 as libc::c_uint,
            );
            if fd < 0 {
                libc::shm_unlink(c_name.as_ptr());
                fd = libc::shm_open(
                    c_name.as_ptr(),
                    libc::O_CREAT | libc::O_RDWR,
                    0o600 as libc::c_uint,
                );
            }
            if fd < 0 {
                return false;
            }

            if libc::ftruncate(fd, total_bytes as libc::off_t) != 0 {
                libc::close(fd);
                libc::shm_unlink(c_name.as_ptr());
                return false;
            }

            let ptr = libc::mmap(
                std::ptr::null_mut(),
                total_bytes,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd,
                0,
            );
            if ptr == libc::MAP_FAILED || ptr.is_null() {
                libc::close(fd);
                libc::shm_unlink(c_name.as_ptr());
                return false;
            }

            let base_ptr = ptr as *mut u8;
            std::ptr::write_bytes(base_ptr, 0, header_bytes as usize);
            let hdr = &mut *(base_ptr as *mut ShmViewportHeader);
            hdr.magic = SHM_VIEWPORT_MAGIC;
            hdr.version = SHM_VIEWPORT_VERSION;
            hdr.generation.store(generation, Ordering::Relaxed);
            hdr.latest_slot.store(SHM_READER_NONE, Ordering::Relaxed);
            hdr.reader_slot.store(SHM_READER_NONE, Ordering::Relaxed);
            hdr._pad0 = 0;
            hdr.frame_id.store(0, Ordering::Relaxed);
            hdr.width = width;
            hdr.height = height;
            hdr.stride_bytes = stride;
            hdr.pixel_format = format as u32;
            hdr.render_ms.store(0.0f32.to_bits(), Ordering::Relaxed);
            hdr.fps.store(0.0f32.to_bits(), Ordering::Relaxed);
            for i in 0..(SHM_VIEWPORT_SLOTS as usize) {
                hdr.slot_offsets[i] = header_bytes + (i as u32) * slot_bytes;
                hdr.slot_frame_ids[i] = 0;
                hdr.slot_render_ms[i] = 0.0;
                hdr.slot_fps[i] = 0.0;
            }
            hdr.slot_size_bytes = slot_bytes;
            fence(Ordering::Release);

            self.base = NonNull::new(base_ptr);
            self.mapped_bytes = total_bytes;
            self.shm_name = posix_name;
            self.fd = fd;
            self.last_written_slot = SHM_READER_NONE;
            true
        }
    }

    pub fn close(&mut self, unlink: bool) {
        #[cfg(unix)]
        unsafe {
            if let Some(base) = self.base.take() {
                libc::munmap(base.as_ptr() as *mut libc::c_void, self.mapped_bytes);
                self.mapped_bytes = 0;
            }
            if self.fd >= 0 {
                libc::close(self.fd);
                self.fd = -1;
            }
            if unlink && !self.shm_name.is_empty() {
                if let Ok(c_name) = CString::new(self.shm_name.as_str()) {
                    libc::shm_unlink(c_name.as_ptr());
                }
            }
        }
        #[cfg(not(unix))]
        let _ = unlink;
        self.shm_name.clear();
        self.last_written_slot = SHM_READER_NONE;
    }

    pub fn is_open(&self) -> bool {
        self.base.is_some()
    }

    pub fn shm_name(&self) -> &str {
        &self.shm_name
    }

    fn header(&self) -> Option<&ShmViewportHeader> {
        self.base
            .map(|p| unsafe { &*(p.as_ptr() as *const ShmViewportHeader) })
    }

    fn header_mut(&mut self) -> Option<&mut ShmViewportHeader> {
        self.base
            .map(|p| unsafe { &mut *(p.as_ptr() as *mut ShmViewportHeader) })
    }

    pub fn width(&self) -> u32 {
        self.header().map(|h| h.width).unwrap_or(0)
    }

    pub fn height(&self) -> u32 {
        self.header().map(|h| h.height).unwrap_or(0)
    }

    pub fn stride_bytes(&self) -> u32 {
        self.header().map(|h| h.stride_bytes).unwrap_or(0)
    }

    pub fn slot_size_bytes(&self) -> u32 {
        self.header().map(|h| h.slot_size_bytes).unwrap_or(0)
    }

    pub fn generation(&self) -> u32 {
        self.header()
            .map(|h| h.generation.load(Ordering::Relaxed))
            .unwrap_or(0)
    }

    pub fn pixel_format(&self) -> ShmPixelFormat {
        self.header()
            .map(|h| ShmPixelFormat::from_u32(h.pixel_format))
            .unwrap_or(ShmPixelFormat::Rgba8Srgb)
    }

    /// Lock-free acquire of a free write slot (neither `latest_slot` nor `reader_slot`).
    pub fn begin_write(&mut self) -> Option<(u32, &mut [u8])> {
        let base_ptr = self.base?.as_ptr();
        let (chosen, offset, slot_size) = unsafe {
            let hdr = &*(base_ptr as *const ShmViewportHeader);
            let latest = hdr.latest_slot.load(Ordering::SeqCst);
            let reader = hdr.reader_slot.load(Ordering::SeqCst);
            let mut chosen = 0u32;
            for s in 0..SHM_VIEWPORT_SLOTS {
                if s != latest && s != reader {
                    chosen = s;
                    break;
                }
            }
            (
                chosen,
                hdr.slot_offsets[chosen as usize] as usize,
                hdr.slot_size_bytes as usize,
            )
        };
        let slice = unsafe { std::slice::from_raw_parts_mut(base_ptr.add(offset), slot_size) };
        Some((chosen, slice))
    }

    /// Publish a finished frame slot with release/seq_cst semantics matching C++ `EndWrite`.
    pub fn end_write(&mut self, slot: u32, frame_id: u64, render_ms: f32, fps: f32) {
        if slot >= SHM_VIEWPORT_SLOTS {
            return;
        }
        let Some(hdr) = self.header_mut() else {
            return;
        };
        let idx = slot as usize;
        hdr.slot_frame_ids[idx] = frame_id;
        hdr.slot_render_ms[idx] = render_ms;
        hdr.slot_fps[idx] = fps;
        hdr.render_ms.store(render_ms.to_bits(), Ordering::Relaxed);
        hdr.fps.store(fps.to_bits(), Ordering::Relaxed);
        hdr.frame_id.store(frame_id, Ordering::Release);
        hdr.latest_slot.store(slot, Ordering::SeqCst);
        self.last_written_slot = slot;
    }

    /// Copy RGBA8 (or BGRA8) rows from a strided GPU staging readback buffer into a free SHM slot
    /// and publish it, returning the published slot index. Forces alpha = 255.
    pub fn write_frame_strided_rgba(
        &mut self,
        src: &[u8],
        src_stride: usize,
        src_is_bgra: bool,
        frame_id: u64,
        render_ms: f32,
        fps: f32,
    ) -> Option<u32> {
        let width = self.width() as usize;
        let height = self.height() as usize;
        let dst_stride = self.stride_bytes() as usize;
        let dst_fmt = self.pixel_format();
        if width == 0 || height == 0 || src.len() < height.saturating_sub(1) * src_stride + width * 4
        {
            return None;
        }
        let need_swizzle = src_is_bgra != (dst_fmt == ShmPixelFormat::Bgra8Srgb);
        let packed_row = width * 4;

        let (slot, dst) = self.begin_write()?;
        for y in 0..height {
            let src_row = &src[y * src_stride..y * src_stride + packed_row];
            let dst_row = &mut dst[y * dst_stride..y * dst_stride + packed_row];
            if need_swizzle {
                for (s, d) in src_row.chunks_exact(4).zip(dst_row.chunks_exact_mut(4)) {
                    d[0] = s[2];
                    d[1] = s[1];
                    d[2] = s[0];
                    d[3] = 255;
                }
            } else {
                dst_row.copy_from_slice(src_row);
                for d in dst_row.chunks_exact_mut(4) {
                    d[3] = 255;
                }
            }
        }
        self.end_write(slot, frame_id, render_ms, fps);
        Some(slot)
    }
}

impl Drop for ShmViewportWriter {
    fn drop(&mut self) {
        self.close(true);
    }
}

/// Borrowed view of an acquired SHM frame (used by unit tests & screenshot helpers).
pub struct ShmFrameSnapshot {
    pub slot: u32,
    pub generation: u32,
    pub frame_id: u64,
    pub width: u32,
    pub height: u32,
    pub stride_bytes: u32,
    pub pixel_format: ShmPixelFormat,
    pub render_ms: f32,
    pub fps: f32,
    pub data: Vec<u8>,
}

/// Consumer side of the SHM ring (matching C++ `ShmViewportReader` Dekker protocol).
pub struct ShmViewportReader {
    base: Option<NonNull<u8>>,
    mapped_bytes: usize,
    shm_name: String,
    #[cfg(unix)]
    fd: i32,
}

impl Default for ShmViewportReader {
    fn default() -> Self {
        Self::new()
    }
}

impl ShmViewportReader {
    pub fn new() -> Self {
        Self {
            base: None,
            mapped_bytes: 0,
            shm_name: String::new(),
            #[cfg(unix)]
            fd: -1,
        }
    }

    #[cfg(unix)]
    pub fn open(&mut self, shm_name: &str) -> bool {
        self.close();
        if shm_name.is_empty() {
            return false;
        }
        let posix_name = normalize_posix_shm_name(shm_name);
        let Ok(c_name) = CString::new(posix_name.as_str()) else {
            return false;
        };
        unsafe {
            let fd = libc::shm_open(c_name.as_ptr(), libc::O_RDWR, 0o600 as libc::c_uint);
            if fd < 0 {
                return false;
            }
            let mut st: libc::stat = std::mem::zeroed();
            if libc::fstat(fd, &mut st) != 0
                || (st.st_size as usize) < std::mem::size_of::<ShmViewportHeader>()
            {
                libc::close(fd);
                return false;
            }
            let total_bytes = st.st_size as usize;
            let ptr = libc::mmap(
                std::ptr::null_mut(),
                total_bytes,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd,
                0,
            );
            if ptr == libc::MAP_FAILED || ptr.is_null() {
                libc::close(fd);
                return false;
            }
            fence(Ordering::Acquire);
            let hdr = &*(ptr as *const ShmViewportHeader);
            if hdr.magic != SHM_VIEWPORT_MAGIC
                || hdr.version != SHM_VIEWPORT_VERSION
                || hdr.width == 0
                || hdr.height == 0
                || hdr.slot_size_bytes == 0
            {
                libc::munmap(ptr, total_bytes);
                libc::close(fd);
                return false;
            }
            self.base = NonNull::new(ptr as *mut u8);
            self.mapped_bytes = total_bytes;
            self.shm_name = posix_name;
            self.fd = fd;
            true
        }
    }

    pub fn acquire_copy(&mut self, min_frame_id: u64) -> Option<ShmFrameSnapshot> {
        let base_ptr = self.base?.as_ptr();
        unsafe {
            let hdr = &*(base_ptr as *const ShmViewportHeader);
            let mut slot = hdr.latest_slot.load(Ordering::Acquire);
            if slot >= SHM_VIEWPORT_SLOTS {
                return None;
            }
            let mut pinned = false;
            for _ in 0..4 {
                hdr.reader_slot.store(slot, Ordering::SeqCst);
                let confirm = hdr.latest_slot.load(Ordering::SeqCst);
                if confirm == slot {
                    pinned = true;
                    break;
                }
                slot = confirm;
                if slot >= SHM_VIEWPORT_SLOTS {
                    hdr.reader_slot.store(SHM_READER_NONE, Ordering::Release);
                    return None;
                }
            }
            if !pinned {
                hdr.reader_slot.store(SHM_READER_NONE, Ordering::Release);
                return None;
            }
            let fid = hdr.slot_frame_ids[slot as usize];
            if min_frame_id > 0 && fid <= min_frame_id {
                hdr.reader_slot.store(SHM_READER_NONE, Ordering::Release);
                return None;
            }
            let offset = hdr.slot_offsets[slot as usize] as usize;
            let sz = hdr.slot_size_bytes as usize;
            let data = std::slice::from_raw_parts(base_ptr.add(offset), sz).to_vec();
            let snap = ShmFrameSnapshot {
                slot,
                generation: hdr.generation.load(Ordering::Acquire),
                frame_id: fid,
                width: hdr.width,
                height: hdr.height,
                stride_bytes: hdr.stride_bytes,
                pixel_format: ShmPixelFormat::from_u32(hdr.pixel_format),
                render_ms: hdr.slot_render_ms[slot as usize],
                fps: hdr.slot_fps[slot as usize],
                data,
            };
            hdr.reader_slot.store(SHM_READER_NONE, Ordering::Release);
            Some(snap)
        }
    }

    pub fn close(&mut self) {
        #[cfg(unix)]
        unsafe {
            if let Some(base) = self.base.take() {
                libc::munmap(base.as_ptr() as *mut libc::c_void, self.mapped_bytes);
                self.mapped_bytes = 0;
            }
            if self.fd >= 0 {
                libc::close(self.fd);
                self.fd = -1;
            }
        }
        self.shm_name.clear();
    }
}

impl Drop for ShmViewportReader {
    fn drop(&mut self) {
        self.close();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::{align_of, offset_of, size_of};

    #[test]
    fn test_shm_header_layout_parity_with_cpp() {
        // Exact field offsets matching C++ `alignas(64) struct ShmViewportHeader`
        assert_eq!(align_of::<ShmViewportHeader>(), 64);
        assert_eq!(size_of::<ShmViewportHeader>(), 128);
        assert_eq!(offset_of!(ShmViewportHeader, magic), 0);
        assert_eq!(offset_of!(ShmViewportHeader, version), 4);
        assert_eq!(offset_of!(ShmViewportHeader, generation), 8);
        assert_eq!(offset_of!(ShmViewportHeader, latest_slot), 12);
        assert_eq!(offset_of!(ShmViewportHeader, reader_slot), 16);
        assert_eq!(offset_of!(ShmViewportHeader, _pad0), 20);
        assert_eq!(offset_of!(ShmViewportHeader, frame_id), 24);
        assert_eq!(offset_of!(ShmViewportHeader, width), 32);
        assert_eq!(offset_of!(ShmViewportHeader, height), 36);
        assert_eq!(offset_of!(ShmViewportHeader, stride_bytes), 40);
        assert_eq!(offset_of!(ShmViewportHeader, pixel_format), 44);
        assert_eq!(offset_of!(ShmViewportHeader, render_ms), 48);
        assert_eq!(offset_of!(ShmViewportHeader, fps), 52);
        assert_eq!(offset_of!(ShmViewportHeader, slot_offsets), 56);
        assert_eq!(offset_of!(ShmViewportHeader, slot_size_bytes), 68);
        assert_eq!(offset_of!(ShmViewportHeader, slot_frame_ids), 72);
        assert_eq!(offset_of!(ShmViewportHeader, slot_render_ms), 96);
        assert_eq!(offset_of!(ShmViewportHeader, slot_fps), 108);
    }

    #[test]
    fn test_make_shm_viewport_name_parity() {
        let short = make_shm_viewport_name("default", 1, 1);
        assert_eq!(short, "/gz_ext_vp_default_1_1");
        assert!(short.len() <= 30);

        let long = make_shm_viewport_name("very_long_gazebo_session_name_c12", 77, 2);
        assert!(long.starts_with("/gz_vp_"));
        assert!(long.ends_with("_77_2"));
        assert!(long.len() <= 30);

        // Multi-GUI distinctness
        let c1 = make_client_shm_viewport_name("smoke_v2", 1, 77, 1);
        let c2 = make_client_shm_viewport_name("smoke_v2", 2, 77, 1);
        assert_ne!(c1, c2);
        assert!(c1.len() <= 30);
        assert!(c2.len() <= 30);
    }

    #[cfg(unix)]
    #[test]
    fn test_shm_writer_reader_roundtrip_strided() {
        let pid = std::process::id();
        let name = make_shm_viewport_name(&format!("ut_{pid}"), 9, 1);
        let mut writer = ShmViewportWriter::new();
        // Odd width 500x360 to verify 64-byte SHM stride vs 256-byte wgpu stride
        assert!(writer.create(&name, 500, 360, ShmPixelFormat::Rgba8Srgb, 1));
        assert_eq!(writer.width(), 500);
        assert_eq!(writer.height(), 360);
        assert_eq!(writer.stride_bytes(), compute_stride(500, ShmPixelFormat::Rgba8Srgb));

        let src_stride = 2048usize; // wgpu 256B aligned
        let mut src = vec![0u8; src_stride * 360];
        // Pixel (0, 0) = (10, 20, 30, 0) -> alpha forced to 255
        src[0] = 10;
        src[1] = 20;
        src[2] = 30;
        src[3] = 0;
        // Pixel (499, 359) = (200, 150, 100, 128)
        let last_off = 359 * src_stride + 499 * 4;
        src[last_off] = 200;
        src[last_off + 1] = 150;
        src[last_off + 2] = 100;
        src[last_off + 3] = 128;

        let slot = writer
            .write_frame_strided_rgba(&src, src_stride, false, 7, 3.25, 59.5)
            .expect("write succeeded");
        assert!(slot < SHM_VIEWPORT_SLOTS);

        let mut reader = ShmViewportReader::new();
        assert!(reader.open(writer.shm_name()));
        let snap = reader.acquire_copy(0).expect("frame acquired");
        assert_eq!(snap.generation, 1);
        assert_eq!(snap.frame_id, 7);
        assert_eq!(snap.width, 500);
        assert_eq!(snap.height, 360);
        assert!((snap.render_ms - 3.25).abs() < 1e-4);
        assert!((snap.fps - 59.5).abs() < 1e-4);
        assert_eq!(&snap.data[0..4], &[10, 20, 30, 255]);
        let dst_last = 359 * (snap.stride_bytes as usize) + 499 * 4;
        assert_eq!(&snap.data[dst_last..dst_last + 4], &[200, 150, 100, 255]);
        // min_frame_id filtering
        assert!(reader.acquire_copy(7).is_none());
    }
}
