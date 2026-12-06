//! Pre-allocated 4-slot external sensor buffer pool (macOS unified GPU+CPU
//! `IOSurface` ring & universal POSIX SHM ring), binary-compatible byte-for-byte
//! with `src/gz-rendering/remote/include/gz/rendering/remote/SensorBufferRing.hh`.

#![allow(dead_code)]

use std::collections::HashMap;
use std::ffi::CString;
use std::ptr::NonNull;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering, fence};

use crate::protocol_v2::{BufferKind, ExternalBufferDescriptor};

pub const SENSOR_RING_MAGIC: u32 = 0x475A_5342; // "GZSB"
pub const SENSOR_RING_VERSION: u32 = 1;
pub const SENSOR_RING_SLOTS: usize = 4;
pub const SENSOR_RING_SLOT_NONE: u32 = SENSOR_RING_SLOTS as u32;
pub const SENSOR_RING_SLOT_ALIGN: u64 = 16384;
pub const SENSOR_RING_PLANE_ALIGN: u64 = 64;

/// Lock-free shared pool header at byte offset 0 of every `PosixShmRing` and
/// `IosurfaceRing` sensor pool (exact 256-byte C ABI matching `SensorBufferRing.hh`).
#[repr(C, align(64))]
pub struct SensorBufferPoolHeader {
    pub magic: u32,                               // offset   0
    pub version: u32,                             // offset   4
    pub pool_id: u32,                             // offset   8
    pub generation: u32,                          // offset  12
    pub buffer_kind: u32,                         // offset  16
    pub slot_count: u32,                          // offset  20 (== 4)
    pub slot_size_bytes: u64,                     // offset  24 (16KiB-aligned)
    pub total_bytes: u64,                         // offset  32
    pub latest_slot: AtomicU32,                   // offset  40 (0..3 or 4=none)
    pub overwrite_count: AtomicU32,               // offset  44
    pub iosurface_id: u32,                        // offset  48
    pub reserved0: u32,                           // offset  52
    pub reserved1: u64,                           // offset  56
    // --- Cache line 1 (offset 64) ---
    pub slot_pin_count: [AtomicU32; SENSOR_RING_SLOTS], // offset  64..79
    pub slot_writing: [AtomicU32; SENSOR_RING_SLOTS],   // offset  80..95
    pub slot_frame_seq: [AtomicU64; SENSOR_RING_SLOTS], // offset  96..127
    // --- Cache line 2 (offset 128) ---
    pub slot_offsets: [u64; SENSOR_RING_SLOTS],   // offset 128..159
    pub reserved2: [u8; 96],                      // offset 160..255
}

#[inline]
pub const fn align_sensor_bytes(val: u64, align: u64) -> u64 {
    (val + (align - 1)) & !(align - 1)
}

#[inline]
pub const fn align_sensor_plane_offset(offset: u64) -> u64 {
    align_sensor_bytes(offset, SENSOR_RING_PLANE_ALIGN)
}

#[inline]
pub fn sensor_ring_hash32(s: &str) -> u32 {
    let mut h: u32 = 2166136261;
    for b in s.as_bytes() {
        h ^= *b as u32;
        h = h.wrapping_mul(16777619);
    }
    h
}

/// Exact match for `gz::rendering::remote::detail::NormalizeSensorShmName`.
pub fn normalize_sensor_shm_name(name: &str) -> String {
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
        return format!("/gz_sb_{:08x}", sensor_ring_hash32(name));
    }
    out
}

/// Exact match for `gz::rendering::remote::MakeShmSensorName` (<= 30 bytes macOS-safe).
pub fn make_shm_sensor_name(session: &str, sensor_id: u64, generation: u32) -> String {
    let key = if session.is_empty() { "default" } else { session };
    format!(
        "/gz_sb_{:08x}_{}_{}",
        sensor_ring_hash32(key),
        sensor_id % 100_000,
        generation % 10_000
    )
}

/// Format `ExternalBufferDescriptor::pool_name` for `BufferKind::InProcHeap` (6):
/// `"inproc:<pool_id>:<byte_size>"`.
pub fn format_inproc_pool_name(pool_id: u64, total_bytes: u64) -> String {
    format!("inproc:{pool_id}:{total_bytes}")
}

/// Parse `"inproc:<pool_id>:<byte_size>"` back into `(pool_id, byte_size)`.
pub fn parse_inproc_pool_name(name: &str) -> Option<(u64, u64)> {
    let rest = name.strip_prefix("inproc:")?;
    let (id_s, sz_s) = rest.split_once(':')?;
    Some((id_s.parse::<u64>().ok()?, sz_s.parse::<u64>().ok()?))
}

/// Process-wide ref-counted 16 KiB-aligned in-process heap pool allocator
/// (backed by `gz_inproc_api_t` when embedded inside `gz-sim`, or by a pure-Rust
/// allocator in unit tests).
pub trait InProcPoolAllocator: Send + Sync {
    /// Allocate a 16 KiB-aligned pool of `bytes`, returning `(pool_id, ptr)` with refcount=1.
    fn alloc_pool(&self, bytes: usize) -> Option<(u64, NonNull<u8>)>;
    /// Retain an existing pool by `pool_id` (refcount++), returning `(ptr, bytes)`.
    fn retain_pool(&self, pool_id: u64) -> Option<(NonNull<u8>, usize)>;
    /// Release a reference to `pool_id` (frees underlying memory when refcount hits 0).
    fn release_pool(&self, pool_id: u64);
}

/// Ref-counted ownership of a 16 KiB-aligned `InProcHeap` pool so both the
/// producer `SensorBufferPoolWriter` and macOS Metal `newBufferWithBytesNoCopy`
/// wrappers keep the heap allocation alive until every GPU command & buffer finishes.
pub struct InProcHeapBacking {
    allocator: Arc<dyn InProcPoolAllocator>,
    pool_id: u64,
    base: NonNull<u8>,
    alloc_bytes: usize,
}

unsafe impl Send for InProcHeapBacking {}
unsafe impl Sync for InProcHeapBacking {}

impl InProcHeapBacking {
    #[inline]
    pub fn base_ptr(&self) -> *mut u8 {
        self.base.as_ptr()
    }

    #[inline]
    pub fn alloc_bytes(&self) -> usize {
        self.alloc_bytes
    }

    #[inline]
    pub fn pool_id(&self) -> u64 {
        self.pool_id
    }
}

impl Drop for InProcHeapBacking {
    fn drop(&mut self) {
        self.allocator.release_pool(self.pool_id);
    }
}

/// Unified ref-counted GPU-mappable backing supporting BOTH macOS global `IOSurface`
/// pools and 16 KiB page-aligned `InProcHeap` pools for zero-copy Metal `newBufferWithBytesNoCopy`.
pub enum GpuMappedBacking {
    #[cfg(target_os = "macos")]
    Iosurface(IosurfaceBacking),
    InProcHeap(InProcHeapBacking),
}

unsafe impl Send for GpuMappedBacking {}
unsafe impl Sync for GpuMappedBacking {}

impl GpuMappedBacking {
    #[inline]
    pub fn base_ptr(&self) -> *mut u8 {
        match self {
            #[cfg(target_os = "macos")]
            Self::Iosurface(b) => b.base_ptr(),
            Self::InProcHeap(b) => b.base_ptr(),
        }
    }

    #[inline]
    pub fn alloc_bytes(&self) -> usize {
        match self {
            #[cfg(target_os = "macos")]
            Self::Iosurface(b) => b.alloc_bytes(),
            Self::InProcHeap(b) => b.alloc_bytes(),
        }
    }
}

/// Resolve preferred external sensor buffer kind from
/// `GZ_RENDERING_REMOTE_SENSOR_BUFFER` (`auto` | `iosurface` | `shm` | `inline`).
pub fn preferred_sensor_buffer_kind() -> BufferKind {
    if let Ok(raw) = std::env::var("GZ_RENDERING_REMOTE_SENSOR_BUFFER") {
        let v = raw.trim().to_ascii_lowercase();
        match v.as_str() {
            "inline" | "off" | "0" => return BufferKind::InlineCpu,
            "shm" | "posix" | "posix_shm" => return BufferKind::PosixShmRing,
            "iosurface" | "metal" => {
                #[cfg(target_os = "macos")]
                {
                    return BufferKind::IosurfaceRing;
                }
                #[cfg(not(target_os = "macos"))]
                {
                    return BufferKind::PosixShmRing;
                }
            }
            _ => {}
        }
    }
    #[cfg(target_os = "macos")]
    {
        BufferKind::IosurfaceRing
    }
    #[cfg(not(target_os = "macos"))]
    {
        BufferKind::PosixShmRing
    }
}

#[cfg(target_os = "macos")]
mod mac_iosurface {
    use std::ffi::c_void;

    pub const K_CF_NUMBER_SINT64_TYPE: i32 = 4;
    pub const K_IOSURFACE_LOCK_AVOID_SYNC: u32 = 0x0000_0002;

    unsafe extern "C" {
        static kCFTypeDictionaryKeyCallBacks: c_void;
        static kCFTypeDictionaryValueCallBacks: c_void;
        static kCFBooleanTrue: *const c_void;

        fn CFDictionaryCreateMutable(
            allocator: *const c_void,
            capacity: isize,
            key_callbacks: *const c_void,
            value_callbacks: *const c_void,
        ) -> *mut c_void;
        fn CFDictionarySetValue(dict: *mut c_void, key: *const c_void, value: *const c_void);
        fn CFNumberCreate(
            allocator: *const c_void,
            the_type: i32,
            value_ptr: *const c_void,
        ) -> *const c_void;
        pub fn CFRelease(cf: *const c_void);

        static kIOSurfaceWidth: *const c_void;
        static kIOSurfaceHeight: *const c_void;
        static kIOSurfaceBytesPerElement: *const c_void;
        static kIOSurfaceBytesPerRow: *const c_void;
        static kIOSurfaceAllocSize: *const c_void;
        static kIOSurfaceIsGlobal: *const c_void;

        fn IOSurfaceCreate(properties: *const c_void) -> *mut c_void;
        pub fn IOSurfaceLookup(csid: u32) -> *mut c_void;
        pub fn IOSurfaceGetID(buffer: *mut c_void) -> u32;
        pub fn IOSurfaceGetBaseAddress(buffer: *mut c_void) -> *mut c_void;
        pub fn IOSurfaceGetAllocSize(buffer: *mut c_void) -> usize;
        pub fn IOSurfaceLock(buffer: *mut c_void, options: u32, seed: *mut u32) -> i32;
        pub fn IOSurfaceUnlock(buffer: *mut c_void, options: u32, seed: *mut u32) -> i32;
    }

    pub unsafe fn create_linear_global_surface(total_bytes: u64) -> Option<(*mut c_void, usize)> {
        if total_bytes == 0 {
            return None;
        }
        // Hardware max dimension is 16384; tile as 4096 B rows (<= 64 MiB) or 16384 B rows (<= 256 MiB)
        let width: u64 = if total_bytes <= 64 * 1024 * 1024 {
            4096
        } else {
            16384
        };
        let height: u64 = total_bytes.div_ceil(width);
        if height == 0 || height > 16384 {
            return None;
        }
        let alloc_bytes: u64 = width * height;

        unsafe {
            let dict = CFDictionaryCreateMutable(
                std::ptr::null(),
                8,
                &raw const kCFTypeDictionaryKeyCallBacks,
                &raw const kCFTypeDictionaryValueCallBacks,
            );
            if dict.is_null() {
                return None;
            }
            let put_i64 = |key: *const c_void, val: i64| {
                let num = CFNumberCreate(
                    std::ptr::null(),
                    K_CF_NUMBER_SINT64_TYPE,
                    &val as *const i64 as *const c_void,
                );
                if !num.is_null() {
                    CFDictionarySetValue(dict, key, num);
                    CFRelease(num);
                }
            };
            put_i64(kIOSurfaceWidth, width as i64);
            put_i64(kIOSurfaceHeight, height as i64);
            put_i64(kIOSurfaceBytesPerElement, 1);
            put_i64(kIOSurfaceBytesPerRow, width as i64);
            put_i64(kIOSurfaceAllocSize, alloc_bytes as i64);
            CFDictionarySetValue(dict, kIOSurfaceIsGlobal, kCFBooleanTrue);

            let surf = IOSurfaceCreate(dict);
            CFRelease(dict);
            if surf.is_null() {
                return None;
            }
            let actual = IOSurfaceGetAllocSize(surf);
            if (actual as u64) < total_bytes {
                CFRelease(surf);
                return None;
            }
            Some((surf, actual))
        }
    }
}

/// Ref-counted ownership of a macOS global `IOSurface` so GPU-direct `MTLBuffer`
/// wrappers (`newBufferWithBytesNoCopy`) keep the backing VM pages alive until all
/// GPU buffers are dropped, even across live pool resizes or shutdown.
#[cfg(target_os = "macos")]
pub struct IosurfaceBacking {
    surf: *mut std::ffi::c_void,
    base: NonNull<u8>,
    alloc_bytes: usize,
}

#[cfg(target_os = "macos")]
unsafe impl Send for IosurfaceBacking {}
#[cfg(target_os = "macos")]
unsafe impl Sync for IosurfaceBacking {}

#[cfg(target_os = "macos")]
impl IosurfaceBacking {
    #[inline]
    pub fn base_ptr(&self) -> *mut u8 {
        self.base.as_ptr()
    }

    #[inline]
    pub fn alloc_bytes(&self) -> usize {
        self.alloc_bytes
    }
}

#[cfg(target_os = "macos")]
impl Drop for IosurfaceBacking {
    fn drop(&mut self) {
        if !self.surf.is_null() {
            unsafe {
                mac_iosurface::CFRelease(self.surf);
            }
            self.surf = std::ptr::null_mut();
        }
    }
}

/// Producer side of a pre-allocated 4-slot external sensor buffer pool.
pub struct SensorBufferPoolWriter {
    base: Option<NonNull<u8>>,
    mapped_bytes: usize,
    kind: BufferKind,
    pool_id: u32,
    generation: u32,
    iosurface_id: u32,
    slot_size_bytes: u64,
    pool_name: String,
    last_written_slot: u32,
    next_frame_seq: u64,
    gpu_backing: Option<Arc<GpuMappedBacking>>,
    #[cfg(target_os = "macos")]
    surface_locked: bool,
    #[cfg(unix)]
    fd: i32,
}

unsafe impl Send for SensorBufferPoolWriter {}
unsafe impl Sync for SensorBufferPoolWriter {}

impl Default for SensorBufferPoolWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl SensorBufferPoolWriter {
    pub fn new() -> Self {
        Self {
            base: None,
            mapped_bytes: 0,
            kind: BufferKind::InlineCpu,
            pool_id: 0,
            generation: 0,
            iosurface_id: 0,
            slot_size_bytes: 0,
            pool_name: String::new(),
            last_written_slot: SENSOR_RING_SLOT_NONE,
            next_frame_seq: 0,
            gpu_backing: None,
            #[cfg(target_os = "macos")]
            surface_locked: false,
            #[cfg(unix)]
            fd: -1,
        }
    }

    /// Create a zero-syscall 4-slot `BufferKind::InProcHeap` (6) sensor pool
    /// backed by a ref-counted 16 KiB-aligned allocation from `InProcPoolAllocator`.
    pub fn create_inproc(
        &mut self,
        min_slot_bytes: u64,
        generation: u32,
        allocator: Arc<dyn InProcPoolAllocator>,
    ) -> bool {
        self.close(true);
        if min_slot_bytes == 0 {
            return false;
        }
        let header_region = SENSOR_RING_SLOT_ALIGN;
        let slot_bytes = align_sensor_bytes(min_slot_bytes, SENSOR_RING_SLOT_ALIGN);
        let total_bytes = header_region + slot_bytes * (SENSOR_RING_SLOTS as u64);
        let Some((pool_id, nn)) = allocator.alloc_pool(total_bytes as usize) else {
            return false;
        };
        let backing = Arc::new(GpuMappedBacking::InProcHeap(InProcHeapBacking {
            allocator,
            pool_id,
            base: nn,
            alloc_bytes: total_bytes as usize,
        }));
        self.gpu_backing = Some(backing);
        self.iosurface_id = 0;
        self.base = Some(nn);
        self.mapped_bytes = total_bytes as usize;
        self.kind = BufferKind::InProcHeap;
        self.pool_name = format_inproc_pool_name(pool_id, total_bytes);
        self.init_header(
            pool_id as u32,
            generation,
            BufferKind::InProcHeap,
            slot_bytes,
            total_bytes,
            0,
        );
        true
    }

    pub fn create(
        &mut self,
        pool_id: u32,
        min_slot_bytes: u64,
        shm_name: &str,
        generation: u32,
        preferred_kind: BufferKind,
    ) -> bool {
        self.close(true);
        if min_slot_bytes == 0 || preferred_kind == BufferKind::InlineCpu {
            return false;
        }

        let header_region = SENSOR_RING_SLOT_ALIGN;
        let slot_bytes = align_sensor_bytes(min_slot_bytes, SENSOR_RING_SLOT_ALIGN);
        let total_bytes = header_region + slot_bytes * (SENSOR_RING_SLOTS as u64);

        let mut actual_kind = preferred_kind;
        if actual_kind == BufferKind::DmaBufRing || actual_kind == BufferKind::CudaIpcRing {
            actual_kind = BufferKind::PosixShmRing;
        }

        #[cfg(target_os = "macos")]
        if actual_kind == BufferKind::IosurfaceRing {
            unsafe {
                if let Some((surf, alloc_bytes)) =
                    mac_iosurface::create_linear_global_surface(total_bytes)
                {
                    // Initial lock/unlock guarantees virtual address mapping is resident.
                    mac_iosurface::IOSurfaceLock(surf, 0, std::ptr::null_mut());
                    let base_ptr = mac_iosurface::IOSurfaceGetBaseAddress(surf) as *mut u8;
                    let sid = mac_iosurface::IOSurfaceGetID(surf);
                    mac_iosurface::IOSurfaceUnlock(surf, 0, std::ptr::null_mut());
                    if let Some(nn) = NonNull::new(base_ptr) {
                        if sid != 0 {
                            self.gpu_backing = Some(Arc::new(GpuMappedBacking::Iosurface(
                                IosurfaceBacking {
                                    surf,
                                    base: nn,
                                    alloc_bytes,
                                },
                            )));
                            self.iosurface_id = sid;
                            self.base = Some(nn);
                            self.mapped_bytes = alloc_bytes;
                            self.kind = BufferKind::IosurfaceRing;
                            self.pool_name.clear();
                            self.init_header(
                                pool_id,
                                generation,
                                BufferKind::IosurfaceRing,
                                slot_bytes,
                                total_bytes,
                                sid,
                            );
                            return true;
                        }
                    }
                    mac_iosurface::CFRelease(surf);
                }
            }
        }

        #[cfg(unix)]
        {
            let _ = actual_kind;
            if shm_name.is_empty() {
                return false;
            }
            let posix_name = normalize_sensor_shm_name(shm_name);
            let Ok(c_name) = CString::new(posix_name.as_str()) else {
                return false;
            };
            unsafe {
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
                    total_bytes as usize,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    fd,
                    0,
                );
                if ptr == libc::MAP_FAILED {
                    libc::close(fd);
                    libc::shm_unlink(c_name.as_ptr());
                    return false;
                }
                let Some(nn) = NonNull::new(ptr as *mut u8) else {
                    libc::munmap(ptr, total_bytes as usize);
                    libc::close(fd);
                    libc::shm_unlink(c_name.as_ptr());
                    return false;
                };
                self.fd = fd;
                self.pool_name = posix_name;
                self.base = Some(nn);
                self.mapped_bytes = total_bytes as usize;
                self.kind = BufferKind::PosixShmRing;
                self.iosurface_id = 0;
                self.init_header(
                    pool_id,
                    generation,
                    BufferKind::PosixShmRing,
                    slot_bytes,
                    total_bytes,
                    0,
                );
                true
            }
        }

        #[cfg(not(unix))]
        {
            let _ = (pool_id, generation, shm_name, total_bytes);
            false
        }
    }

    pub fn close(&mut self, unlink: bool) {
        if let Some(backing) = self.gpu_backing.take() {
            #[cfg(target_os = "macos")]
            if let GpuMappedBacking::Iosurface(ref ios) = *backing {
                unsafe {
                    if self.surface_locked {
                        mac_iosurface::IOSurfaceUnlock(
                            ios.surf,
                            mac_iosurface::K_IOSURFACE_LOCK_AVOID_SYNC,
                            std::ptr::null_mut(),
                        );
                        self.surface_locked = false;
                    }
                }
            }
            drop(backing);
            self.iosurface_id = 0;
            self.base = None;
            self.mapped_bytes = 0;
            self.pool_name.clear();
            self.kind = BufferKind::InlineCpu;
            self.pool_id = 0;
            self.generation = 0;
            self.slot_size_bytes = 0;
            self.last_written_slot = SENSOR_RING_SLOT_NONE;
            self.next_frame_seq = 0;
            return;
        }

        #[cfg(unix)]
        {
            if let Some(base) = self.base.take() {
                unsafe {
                    libc::munmap(base.as_ptr() as *mut libc::c_void, self.mapped_bytes);
                }
                self.mapped_bytes = 0;
            }
            if self.fd >= 0 {
                unsafe {
                    libc::close(self.fd);
                }
                self.fd = -1;
            }
            if unlink && !self.pool_name.is_empty() {
                if let Ok(c_name) = CString::new(self.pool_name.as_str()) {
                    unsafe {
                        libc::shm_unlink(c_name.as_ptr());
                    }
                }
            }
        }
        #[cfg(not(unix))]
        let _ = unlink;

        self.pool_name.clear();
        self.kind = BufferKind::InlineCpu;
        self.pool_id = 0;
        self.generation = 0;
        self.slot_size_bytes = 0;
        self.last_written_slot = SENSOR_RING_SLOT_NONE;
        self.next_frame_seq = 0;
    }

    #[inline]
    pub fn is_open(&self) -> bool {
        self.base.is_some()
    }

    #[inline]
    pub fn kind(&self) -> BufferKind {
        self.kind
    }

    #[inline]
    pub fn pool_id(&self) -> u32 {
        self.pool_id
    }

    #[inline]
    pub fn generation(&self) -> u32 {
        self.generation
    }

    #[inline]
    pub fn iosurface_id(&self) -> u32 {
        self.iosurface_id
    }

    #[inline]
    pub fn pool_name(&self) -> &str {
        &self.pool_name
    }

    #[inline]
    pub fn slot_size_bytes(&self) -> u64 {
        self.slot_size_bytes
    }

    #[inline]
    fn header(&self) -> Option<&SensorBufferPoolHeader> {
        self.base
            .map(|p| unsafe { &*(p.as_ptr() as *const SensorBufferPoolHeader) })
    }

    fn init_header(
        &mut self,
        pool_id: u32,
        generation: u32,
        kind: BufferKind,
        slot_bytes: u64,
        total_bytes: u64,
        iosurface_id: u32,
    ) {
        self.pool_id = pool_id;
        self.generation = generation;
        self.slot_size_bytes = slot_bytes;
        self.last_written_slot = SENSOR_RING_SLOT_NONE;
        self.next_frame_seq = 0;

        let Some(base) = self.base else {
            return;
        };
        unsafe {
            let hdr_ptr = base.as_ptr() as *mut SensorBufferPoolHeader;
            std::ptr::write_bytes(hdr_ptr, 0, 1);
            let hdr = &mut *hdr_ptr;
            hdr.magic = SENSOR_RING_MAGIC;
            hdr.version = SENSOR_RING_VERSION;
            hdr.pool_id = pool_id;
            hdr.generation = generation;
            hdr.buffer_kind = kind as u32;
            hdr.slot_count = SENSOR_RING_SLOTS as u32;
            hdr.slot_size_bytes = slot_bytes;
            hdr.total_bytes = total_bytes;
            hdr.latest_slot.store(SENSOR_RING_SLOT_NONE, Ordering::Relaxed);
            hdr.overwrite_count.store(0, Ordering::Relaxed);
            hdr.iosurface_id = iosurface_id;
            hdr.reserved0 = 0;
            hdr.reserved1 = 0;
            for i in 0..SENSOR_RING_SLOTS {
                hdr.slot_pin_count[i].store(0, Ordering::Relaxed);
                hdr.slot_writing[i].store(0, Ordering::Relaxed);
                hdr.slot_frame_seq[i].store(0, Ordering::Relaxed);
                hdr.slot_offsets[i] = SENSOR_RING_SLOT_ALIGN + (i as u64) * slot_bytes;
            }
            fence(Ordering::Release);
        }
    }

    /// Returns a ref-counted GPU-mappable backing (`IOSurface` OR 16 KiB-aligned `InProcHeap`)
    /// + 16 KiB-aligned slot offsets for zero-copy Metal `newBufferWithBytesNoCopy` writes.
    #[cfg(target_os = "macos")]
    pub fn iosurface_gpu_mapping(
        &self,
    ) -> Option<(Arc<GpuMappedBacking>, u32, u32, u64, [u64; SENSOR_RING_SLOTS])> {
        if !matches!(self.kind, BufferKind::IosurfaceRing | BufferKind::InProcHeap) {
            return None;
        }
        let backing = self.gpu_backing.as_ref()?.clone();
        let hdr = self.header()?;
        Some((
            backing,
            self.pool_id,
            self.generation,
            self.slot_size_bytes,
            hdr.slot_offsets,
        ))
    }

    fn acquire_write_slot_index(&mut self) -> Option<u32> {
        let base = self.base?;
        let hdr = unsafe { &*(base.as_ptr() as *const SensorBufferPoolHeader) };
        let latest = hdr.latest_slot.load(Ordering::SeqCst);
        let start = if (self.last_written_slot as usize) < SENSOR_RING_SLOTS {
            (self.last_written_slot + 1) % (SENSOR_RING_SLOTS as u32)
        } else {
            0
        };

        let mut chosen = SENSOR_RING_SLOT_NONE;
        for step in 0..(SENSOR_RING_SLOTS as u32) {
            let s = (start + step) % (SENSOR_RING_SLOTS as u32);
            if s == latest {
                continue;
            }
            if hdr.slot_pin_count[s as usize].load(Ordering::Acquire) != 0 {
                continue;
            }
            // Dekker W1/W2: advertise writing, then re-verify pin count.
            hdr.slot_writing[s as usize].store(1, Ordering::SeqCst);
            if hdr.slot_pin_count[s as usize].load(Ordering::SeqCst) == 0 {
                chosen = s;
                break;
            }
            hdr.slot_writing[s as usize].store(0, Ordering::Release);
        }

        if chosen == SENSOR_RING_SLOT_NONE {
            chosen = if (latest as usize) < SENSOR_RING_SLOTS {
                (latest + 1) % (SENSOR_RING_SLOTS as u32)
            } else {
                0
            };
            hdr.slot_writing[chosen as usize].store(1, Ordering::SeqCst);
            hdr.overwrite_count.fetch_add(1, Ordering::Relaxed);
        }
        Some(chosen)
    }

    /// Lock-free acquire of an unpinned, non-latest write slot for GPU-direct writes
    /// (skips CPU `IOSurfaceLock` since Metal writes directly to unified memory).
    pub fn begin_write_gpu_slot(&mut self) -> Option<u32> {
        self.acquire_write_slot_index()
    }

    /// Abort an in-progress slot write without advancing `latest_slot`.
    pub fn cancel_write_slot(&mut self, slot: u32) {
        if let Some(base) = self.base {
            if (slot as usize) < SENSOR_RING_SLOTS {
                let hdr = unsafe { &*(base.as_ptr() as *const SensorBufferPoolHeader) };
                hdr.slot_writing[slot as usize].store(0, Ordering::Release);
            }
        }
    }

    /// Lock-free acquire of an unpinned, non-latest write slot.
    /// Returns `(slot_index, &mut [u8])` covering the entire 16 KiB-aligned slot.
    pub fn begin_write(&mut self) -> Option<(u32, &mut [u8])> {
        let chosen = self.acquire_write_slot_index()?;
        let base = self.base?;
        let hdr = unsafe { &*(base.as_ptr() as *const SensorBufferPoolHeader) };

        #[cfg(target_os = "macos")]
        if self.kind == BufferKind::IosurfaceRing {
            if let Some(ref backing) = self.gpu_backing {
                if let GpuMappedBacking::Iosurface(ref ios) = **backing {
                    unsafe {
                        mac_iosurface::IOSurfaceLock(
                            ios.surf,
                            mac_iosurface::K_IOSURFACE_LOCK_AVOID_SYNC,
                            std::ptr::null_mut(),
                        );
                    }
                    self.surface_locked = true;
                }
            }
        }

        let off = hdr.slot_offsets[chosen as usize] as usize;
        let len = self.slot_size_bytes as usize;
        let slice = unsafe { std::slice::from_raw_parts_mut(base.as_ptr().add(off), len) };
        Some((chosen, slice))
    }

    /// Publish a completed slot and return its monotonic `frame_seq`.
    pub fn end_write(&mut self, slot: u32, frame_seq: u64) -> u64 {
        let Some(base) = self.base else {
            return 0;
        };
        if (slot as usize) >= SENSOR_RING_SLOTS {
            return 0;
        }
        let seq = if frame_seq > 0 {
            frame_seq
        } else {
            self.next_frame_seq += 1;
            self.next_frame_seq
        };
        if seq > self.next_frame_seq {
            self.next_frame_seq = seq;
        }

        #[cfg(target_os = "macos")]
        if self.kind == BufferKind::IosurfaceRing && self.surface_locked {
            if let Some(ref backing) = self.gpu_backing {
                if let GpuMappedBacking::Iosurface(ref ios) = **backing {
                    unsafe {
                        mac_iosurface::IOSurfaceUnlock(
                            ios.surf,
                            mac_iosurface::K_IOSURFACE_LOCK_AVOID_SYNC,
                            std::ptr::null_mut(),
                        );
                    }
                }
            }
            self.surface_locked = false;
        }

        let hdr = unsafe { &*(base.as_ptr() as *const SensorBufferPoolHeader) };
        hdr.slot_frame_seq[slot as usize].store(seq, Ordering::Release);
        hdr.slot_writing[slot as usize].store(0, Ordering::Release);
        hdr.latest_slot.store(slot, Ordering::SeqCst);
        self.last_written_slot = slot;
        seq
    }

    /// Build an `ExternalBufferDescriptor` for a plane written at `plane_offset_in_slot`.
    pub fn make_descriptor(
        &self,
        slot: u32,
        frame_seq: u64,
        plane_offset_in_slot: u64,
        byte_length: u64,
        width: u32,
        height: u32,
        stride_bytes: u32,
        pixel_format: u32,
    ) -> ExternalBufferDescriptor {
        let Some(hdr) = self.header() else {
            return ExternalBufferDescriptor::default();
        };
        if (slot as usize) >= SENSOR_RING_SLOTS || byte_length == 0 {
            return ExternalBufferDescriptor::default();
        }
        ExternalBufferDescriptor {
            kind: self.kind,
            pool_id: self.pool_id,
            slot_index: slot,
            generation: self.generation,
            frame_seq,
            byte_offset: hdr.slot_offsets[slot as usize] + plane_offset_in_slot,
            byte_length,
            width,
            height,
            stride_bytes,
            pixel_format,
            iosurface_id: self.iosurface_id,
            dma_buf_fd: -1,
            sync_timeline_val: frame_seq,
            pool_name: self.pool_name.clone(),
        }
    }
}

impl Drop for SensorBufferPoolWriter {
    fn drop(&mut self) {
        self.close(true);
    }
}

static NEXT_POOL_MGR_INSTANCE: AtomicU32 = AtomicU32::new(1);

/// Persistent per-sensor pool manager shared between MainWorld (compute-only fast path)
/// and RenderWorld (`v2_render_finish_system`).
pub struct SensorPoolManager {
    session: String,
    pid_tag: String,
    pool_id_prefix: u32,
    preferred_kind: BufferKind,
    inproc_alloc: Option<Arc<dyn InProcPoolAllocator>>,
    next_pool_seq: u32,
    pools: HashMap<u64, SensorBufferPoolWriter>,
}

impl SensorPoolManager {
    pub fn new(session: String) -> Self {
        let pid = std::process::id();
        let inst = NEXT_POOL_MGR_INSTANCE.fetch_add(1, Ordering::Relaxed);
        let pid_tag = format!("{session}_p{pid}_i{inst}");
        // Embed a 16-bit per-process/per-instance tag in the upper half of pool_id so
        // multiple concurrent worker processes OR intra-process embedded Bevy Apps sharing
        // the same `--session` never collide on `pool_id` or POSIX SHM segment names.
        let prefix_hi = (sensor_ring_hash32(&pid_tag) & 0xFFFF).max(1) << 16;
        Self {
            session,
            pid_tag,
            pool_id_prefix: prefix_hi,
            preferred_kind: preferred_sensor_buffer_kind(),
            inproc_alloc: None,
            next_pool_seq: 1,
            pools: HashMap::new(),
        }
    }

    /// Create a pool manager backed by `BufferKind::InProcHeap` (6) using the host's
    /// process-wide 16 KiB-aligned ref-counted `InProcPoolAllocator`.
    /// Respects `GZ_RENDERING_REMOTE_SENSOR_BUFFER=inline` if explicitly forced off.
    pub fn new_inproc(session: String, allocator: Arc<dyn InProcPoolAllocator>) -> Self {
        let mut mgr = Self::new(session);
        if mgr.preferred_kind != BufferKind::InlineCpu {
            mgr.preferred_kind = BufferKind::InProcHeap;
        }
        mgr.inproc_alloc = Some(allocator);
        mgr
    }

    #[inline]
    pub fn is_enabled(&self) -> bool {
        self.preferred_kind != BufferKind::InlineCpu
    }

    pub fn remove_sensor(&mut self, sensor_id: u64) {
        self.pools.remove(&sensor_id);
    }

    pub fn get_mut(&mut self, sensor_id: u64) -> Option<&mut SensorBufferPoolWriter> {
        self.pools.get_mut(&sensor_id)
    }

    pub fn clear(&mut self) {
        self.pools.clear();
    }

    /// Return a persistent `SensorBufferPoolWriter` for `sensor_id` with at least
    /// `min_slot_bytes` per slot, lazily allocating or growing (`generation++`) on demand.
    pub fn get_or_create(
        &mut self,
        sensor_id: u64,
        min_slot_bytes: u64,
    ) -> Option<&mut SensorBufferPoolWriter> {
        if !self.is_enabled() || min_slot_bytes == 0 {
            return None;
        }
        let need_create = match self.pools.get(&sensor_id) {
            Some(w) if w.is_open() && w.slot_size_bytes() >= min_slot_bytes => false,
            _ => true,
        };
        if need_create {
            let (pool_id, next_gen) = match self.pools.get(&sensor_id) {
                Some(existing) if existing.pool_id() != 0 => {
                    (existing.pool_id(), existing.generation().saturating_add(1).max(1))
                }
                _ => {
                    let seq = self.next_pool_seq & 0xFFFF;
                    self.next_pool_seq = (self.next_pool_seq + 1).max(1);
                    let pid = self.pool_id_prefix | seq.max(1);
                    (pid, 1)
                }
            };
            let mut writer = SensorBufferPoolWriter::new();
            let ok = if self.preferred_kind == BufferKind::InProcHeap {
                if let Some(ref alloc) = self.inproc_alloc {
                    writer.create_inproc(min_slot_bytes, next_gen, alloc.clone())
                } else {
                    false
                }
            } else {
                let shm_name = make_shm_sensor_name(&self.pid_tag, sensor_id, next_gen);
                writer.create(
                    pool_id,
                    min_slot_bytes,
                    &shm_name,
                    next_gen,
                    self.preferred_kind,
                )
            };
            if !ok {
                return None;
            }
            self.pools.insert(sensor_id, writer);
        }
        self.pools.get_mut(&sensor_id)
    }
}

/// Consumer-side reader used by unit tests to verify binary/Dekker parity on both
/// macOS `IosurfaceRing` and universal `PosixShmRing`.
#[cfg(test)]
struct SensorBufferPoolReader {
    base: Option<NonNull<u8>>,
    mapped_bytes: usize,
    kind: BufferKind,
    pool_id: u32,
    generation: u32,
    iosurface_id: u32,
    pool_name: String,
    #[cfg(target_os = "macos")]
    iosurface: *mut std::ffi::c_void,
    #[cfg(unix)]
    fd: i32,
}

#[cfg(test)]
impl SensorBufferPoolReader {
    fn new() -> Self {
        Self {
            base: None,
            mapped_bytes: 0,
            kind: BufferKind::InlineCpu,
            pool_id: 0,
            generation: 0,
            iosurface_id: 0,
            pool_name: String::new(),
            #[cfg(target_os = "macos")]
            iosurface: std::ptr::null_mut(),
            #[cfg(unix)]
            fd: -1,
        }
    }

    fn open(&mut self, desc: &ExternalBufferDescriptor) -> bool {
        self.close();
        if !desc.is_external() {
            return false;
        }
        #[cfg(target_os = "macos")]
        if desc.kind == BufferKind::IosurfaceRing {
            if desc.iosurface_id == 0 {
                return false;
            }
            unsafe {
                let surf = mac_iosurface::IOSurfaceLookup(desc.iosurface_id);
                if surf.is_null() {
                    return false;
                }
                let alloc_size = mac_iosurface::IOSurfaceGetAllocSize(surf);
                if alloc_size < std::mem::size_of::<SensorBufferPoolHeader>() {
                    mac_iosurface::CFRelease(surf);
                    return false;
                }
                mac_iosurface::IOSurfaceLock(
                    surf,
                    mac_iosurface::K_IOSURFACE_LOCK_AVOID_SYNC,
                    std::ptr::null_mut(),
                );
                let ptr = mac_iosurface::IOSurfaceGetBaseAddress(surf) as *mut u8;
                mac_iosurface::IOSurfaceUnlock(
                    surf,
                    mac_iosurface::K_IOSURFACE_LOCK_AVOID_SYNC,
                    std::ptr::null_mut(),
                );
                let Some(nn) = NonNull::new(ptr) else {
                    mac_iosurface::CFRelease(surf);
                    return false;
                };
                if !Self::validate_header(nn.as_ptr(), alloc_size) {
                    mac_iosurface::CFRelease(surf);
                    return false;
                }
                self.iosurface = surf;
                self.iosurface_id = desc.iosurface_id;
                self.base = Some(nn);
                self.mapped_bytes = alloc_size;
                self.kind = BufferKind::IosurfaceRing;
                self.pool_id = desc.pool_id;
                self.generation = desc.generation;
                return true;
            }
        }
        #[cfg(unix)]
        if desc.kind == BufferKind::PosixShmRing {
            if desc.pool_name.is_empty() {
                return false;
            }
            let posix_name = normalize_sensor_shm_name(&desc.pool_name);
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
                    || (st.st_size as usize) < std::mem::size_of::<SensorBufferPoolHeader>()
                {
                    libc::close(fd);
                    return false;
                }
                let total = st.st_size as usize;
                let ptr = libc::mmap(
                    std::ptr::null_mut(),
                    total,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    fd,
                    0,
                );
                if ptr == libc::MAP_FAILED {
                    libc::close(fd);
                    return false;
                }
                let Some(nn) = NonNull::new(ptr as *mut u8) else {
                    libc::munmap(ptr, total);
                    libc::close(fd);
                    return false;
                };
                if !Self::validate_header(nn.as_ptr(), total) {
                    libc::munmap(ptr, total);
                    libc::close(fd);
                    return false;
                }
                self.fd = fd;
                self.base = Some(nn);
                self.mapped_bytes = total;
                self.kind = BufferKind::PosixShmRing;
                self.pool_id = desc.pool_id;
                self.generation = desc.generation;
                self.pool_name = posix_name;
                return true;
            }
        }
        false
    }

    fn validate_header(ptr: *const u8, mapped_len: usize) -> bool {
        if mapped_len < std::mem::size_of::<SensorBufferPoolHeader>() {
            return false;
        }
        fence(Ordering::Acquire);
        let hdr = unsafe { &*(ptr as *const SensorBufferPoolHeader) };
        if hdr.magic != SENSOR_RING_MAGIC
            || hdr.version != SENSOR_RING_VERSION
            || hdr.slot_count != SENSOR_RING_SLOTS as u32
            || hdr.slot_size_bytes == 0
            || hdr.total_bytes as usize > mapped_len
        {
            return false;
        }
        for i in 0..SENSOR_RING_SLOTS {
            let off = hdr.slot_offsets[i] as usize;
            if off < std::mem::size_of::<SensorBufferPoolHeader>()
                || off > mapped_len
                || (hdr.slot_size_bytes as usize) > mapped_len - off
            {
                return false;
            }
        }
        true
    }

    fn acquire_slot<'a>(&'a self, desc: &ExternalBufferDescriptor) -> Option<&'a [u8]> {
        let base = self.base?;
        let s = desc.slot_index as usize;
        if s >= SENSOR_RING_SLOTS {
            return None;
        }
        let hdr = unsafe { &*(base.as_ptr() as *const SensorBufferPoolHeader) };
        let slot_start = hdr.slot_offsets[s];
        let slot_size = hdr.slot_size_bytes;
        if desc.byte_offset < slot_start
            || desc.byte_offset > slot_start + slot_size
            || desc.byte_length > (slot_start + slot_size) - desc.byte_offset
        {
            return None;
        }
        hdr.slot_pin_count[s].fetch_add(1, Ordering::SeqCst);
        if hdr.slot_writing[s].load(Ordering::SeqCst) != 0
            || hdr.slot_frame_seq[s].load(Ordering::Acquire) != desc.frame_seq
        {
            self.release_slot(desc.slot_index);
            return None;
        }
        unsafe {
            Some(std::slice::from_raw_parts(
                base.as_ptr().add(desc.byte_offset as usize),
                desc.byte_length as usize,
            ))
        }
    }

    fn release_slot(&self, slot: u32) {
        let Some(base) = self.base else {
            return;
        };
        let s = slot as usize;
        if s >= SENSOR_RING_SLOTS {
            return;
        }
        let hdr = unsafe { &*(base.as_ptr() as *const SensorBufferPoolHeader) };
        let mut cur = hdr.slot_pin_count[s].load(Ordering::Relaxed);
        while cur > 0 {
            match hdr.slot_pin_count[s].compare_exchange_weak(
                cur,
                cur - 1,
                Ordering::Release,
                Ordering::Relaxed,
            ) {
                Ok(_) => break,
                Err(v) => cur = v,
            }
        }
    }

    fn close(&mut self) {
        #[cfg(target_os = "macos")]
        if !self.iosurface.is_null() {
            unsafe {
                mac_iosurface::CFRelease(self.iosurface);
            }
            self.iosurface = std::ptr::null_mut();
            self.iosurface_id = 0;
            self.base = None;
            self.mapped_bytes = 0;
        }
        #[cfg(unix)]
        {
            if let Some(base) = self.base.take() {
                unsafe {
                    libc::munmap(base.as_ptr() as *mut libc::c_void, self.mapped_bytes);
                }
                self.mapped_bytes = 0;
            }
            if self.fd >= 0 {
                unsafe {
                    libc::close(self.fd);
                }
                self.fd = -1;
            }
        }
    }
}

#[cfg(test)]
impl Drop for SensorBufferPoolReader {
    fn drop(&mut self) {
        self.close();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol_v2::{PF_FLOAT32_R, PF_R8G8B8};
    use std::mem::{align_of, offset_of, size_of};

    #[test]
    fn test_sensor_pool_header_layout_parity_with_cpp() {
        assert_eq!(size_of::<SensorBufferPoolHeader>(), 256);
        assert_eq!(align_of::<SensorBufferPoolHeader>(), 64);
        assert_eq!(offset_of!(SensorBufferPoolHeader, magic), 0);
        assert_eq!(offset_of!(SensorBufferPoolHeader, version), 4);
        assert_eq!(offset_of!(SensorBufferPoolHeader, pool_id), 8);
        assert_eq!(offset_of!(SensorBufferPoolHeader, generation), 12);
        assert_eq!(offset_of!(SensorBufferPoolHeader, buffer_kind), 16);
        assert_eq!(offset_of!(SensorBufferPoolHeader, slot_count), 20);
        assert_eq!(offset_of!(SensorBufferPoolHeader, slot_size_bytes), 24);
        assert_eq!(offset_of!(SensorBufferPoolHeader, total_bytes), 32);
        assert_eq!(offset_of!(SensorBufferPoolHeader, latest_slot), 40);
        assert_eq!(offset_of!(SensorBufferPoolHeader, overwrite_count), 44);
        assert_eq!(offset_of!(SensorBufferPoolHeader, iosurface_id), 48);
        assert_eq!(offset_of!(SensorBufferPoolHeader, slot_pin_count), 64);
        assert_eq!(offset_of!(SensorBufferPoolHeader, slot_writing), 80);
        assert_eq!(offset_of!(SensorBufferPoolHeader, slot_frame_seq), 96);
        assert_eq!(offset_of!(SensorBufferPoolHeader, slot_offsets), 128);
    }

    #[test]
    fn test_make_shm_sensor_name_parity_and_macos_limit() {
        let name = make_shm_sensor_name("very_long_gazebo_session_name_12345", 987654, 12);
        assert!(name.starts_with("/gz_sb_"));
        assert!(name.len() <= 30, "name too long for macOS shm_open: {name}");
        assert!(name.ends_with("_87654_12"));
    }

    fn verify_ring_roundtrip_and_pinning(kind: BufferKind) {
        let mut writer = SensorBufferPoolWriter::new();
        let shm_name = make_shm_sensor_name(
            &format!("ut_sring_{:?}_{}", kind, std::process::id()),
            77,
            1,
        );
        let rgb_bytes = 64 * 48 * 3;
        let depth_off = align_sensor_plane_offset(rgb_bytes as u64);
        let depth_bytes = 64 * 48 * 4;
        let min_slot = depth_off + depth_bytes as u64;
        assert!(writer.create(9, min_slot, &shm_name, 1, kind));
        assert_eq!(writer.kind(), kind);
        assert_eq!(writer.slot_size_bytes() % SENSOR_RING_SLOT_ALIGN, 0);

        let (slot0, buf0) = writer.begin_write().expect("begin_write 0");
        for i in 0..rgb_bytes {
            buf0[i] = ((i * 7) & 0xFF) as u8;
        }
        let depth_slice = &mut buf0[depth_off as usize..depth_off as usize + depth_bytes];
        for (i, chunk) in depth_slice.chunks_exact_mut(4).enumerate() {
            let v: f32 = 1.5 + (i as f32) * 0.01;
            chunk.copy_from_slice(&v.to_le_bytes());
        }
        let seq0 = writer.end_write(slot0, 0);
        assert_eq!(seq0, 1);

        let rgb_desc = writer.make_descriptor(
            slot0,
            seq0,
            0,
            rgb_bytes as u64,
            64,
            48,
            64 * 3,
            PF_R8G8B8,
        );
        let depth_desc = writer.make_descriptor(
            slot0,
            seq0,
            depth_off,
            depth_bytes as u64,
            64,
            48,
            64 * 4,
            PF_FLOAT32_R,
        );

        let mut reader = SensorBufferPoolReader::new();
        assert!(reader.open(&rgb_desc));
        let pinned_rgb = reader.acquire_slot(&rgb_desc).expect("acquire rgb");
        let pinned_depth = reader.acquire_slot(&depth_desc).expect("acquire depth");
        assert_eq!(pinned_rgb.len(), rgb_bytes);
        assert_eq!(pinned_rgb[123], ((123 * 7) & 0xFF) as u8);
        let d10 = f32::from_le_bytes(pinned_depth[40..44].try_into().unwrap());
        assert!((d10 - 1.60).abs() < 1e-5);

        // Writer must skip the pinned slot0 across multiple subsequent writes!
        for frame in 0..6 {
            let (s, b) = writer.begin_write().expect("subsequent begin_write");
            assert_ne!(s, slot0, "writer overwrote pinned slot on frame {frame}");
            b[0] = (frame as u8).wrapping_add(1);
            writer.end_write(s, 0);
        }
        // Pinned bytes remain untouched
        assert_eq!(pinned_rgb[123], ((123 * 7) & 0xFF) as u8);
        reader.release_slot(slot0);
        reader.release_slot(slot0);
    }

    #[test]
    fn test_posix_shm_sensor_ring_roundtrip_and_pinning() {
        verify_ring_roundtrip_and_pinning(BufferKind::PosixShmRing);
    }

    #[cfg(target_os = "macos")]
    #[test]
    fn test_macos_iosurface_sensor_ring_roundtrip_and_pinning() {
        verify_ring_roundtrip_and_pinning(BufferKind::IosurfaceRing);
    }

    #[test]
    fn test_sensor_pool_manager_pid_disambiguation() {
        let mut mgr = SensorPoolManager::new("shared_multi_worker_session".into());
        let w1 = mgr.get_or_create(10, 4096).expect("pool 10");
        let id1 = w1.pool_id();
        let name1 = make_shm_sensor_name(&format!("shared_multi_worker_session_p{}", std::process::id()), 10, 1);
        assert!(name1.len() <= 30, "SHM name exceeds macOS limit: {name1}");
        assert_ne!(id1 >> 16, 0, "upper 16 bits must carry per-process tag");
        let w2 = mgr.get_or_create(11, 4096).expect("pool 11");
        assert_ne!(w2.pool_id(), id1);
        // Different PID tags produce disjoint SHM names even for identical (session, sensor_id, gen)
        let other_pid_name = make_shm_sensor_name(
            &format!("shared_multi_worker_session_p{}", std::process::id().wrapping_add(1)),
            10,
            1,
        );
        assert_ne!(name1, other_pid_name);
        assert!(other_pid_name.len() <= 30);
    }

    #[cfg(target_os = "macos")]
    #[test]
    fn test_macos_iosurface_gpu_mapping_alignment_and_slot_lifecycle() {
        let mut writer = SensorBufferPoolWriter::new();
        assert!(writer.create(99, 640 * 480 * 4 + 640 * 480 * 4 + 256, "", 1, BufferKind::IosurfaceRing));
        let (backing, pool_id, gen_id, slot_size, offsets) = writer
            .iosurface_gpu_mapping()
            .expect("macOS IOSurface GPU mapping");
        assert_eq!(pool_id, 99);
        assert_eq!(gen_id, 1);
        let page_sz = unsafe { libc::sysconf(libc::_SC_PAGESIZE) as usize };
        assert!(page_sz > 0);
        assert_eq!((slot_size as usize) % page_sz, 0, "slot_size must be page-aligned");
        for &off in &offsets {
            let ptr = unsafe { backing.base_ptr().add(off as usize) } as usize;
            assert_eq!(ptr % page_sz, 0, "slot pointer must be page-aligned for Metal noCopy");
            assert!(off as usize + slot_size as usize <= backing.alloc_bytes());
        }
        // Verify begin_write_gpu_slot + cancel_write_slot + end_write lifecycle
        let s0 = writer.begin_write_gpu_slot().expect("gpu slot");
        writer.cancel_write_slot(s0);
        let s1 = writer.begin_write_gpu_slot().expect("gpu slot after cancel");
        let seq = writer.end_write(s1, 0);
        assert_eq!(seq, 1);
        // Dropping writer while `backing` Arc is still held keeps backing alive safely
        drop(writer);
        assert!(!backing.base_ptr().is_null());
        drop(backing);
    }

    struct TestInProcAllocator {
        next_id: AtomicU64,
        pools: std::sync::Mutex<HashMap<u64, (*mut u8, usize, u32)>>,
    }

    unsafe impl Send for TestInProcAllocator {}
    unsafe impl Sync for TestInProcAllocator {}

    impl TestInProcAllocator {
        fn new() -> Self {
            Self {
                next_id: AtomicU64::new(1),
                pools: std::sync::Mutex::new(HashMap::new()),
            }
        }
        fn live_count(&self) -> usize {
            self.pools.lock().unwrap().len()
        }
    }

    impl InProcPoolAllocator for TestInProcAllocator {
        fn alloc_pool(&self, bytes: usize) -> Option<(u64, NonNull<u8>)> {
            let layout = std::alloc::Layout::from_size_align(bytes, SENSOR_RING_SLOT_ALIGN as usize).ok()?;
            let ptr = unsafe { std::alloc::alloc_zeroed(layout) };
            let nn = NonNull::new(ptr)?;
            let id = self.next_id.fetch_add(1, Ordering::Relaxed);
            self.pools.lock().unwrap().insert(id, (ptr, bytes, 1));
            Some((id, nn))
        }
        fn retain_pool(&self, pool_id: u64) -> Option<(NonNull<u8>, usize)> {
            let mut g = self.pools.lock().unwrap();
            let entry = g.get_mut(&pool_id)?;
            entry.2 += 1;
            Some((NonNull::new(entry.0)?, entry.1))
        }
        fn release_pool(&self, pool_id: u64) {
            let mut g = self.pools.lock().unwrap();
            let remove = if let Some(entry) = g.get_mut(&pool_id) {
                entry.2 = entry.2.saturating_sub(1);
                entry.2 == 0
            } else {
                false
            };
            if remove {
                if let Some((ptr, bytes, _)) = g.remove(&pool_id) {
                    let layout =
                        std::alloc::Layout::from_size_align(bytes, SENSOR_RING_SLOT_ALIGN as usize)
                            .unwrap();
                    unsafe { std::alloc::dealloc(ptr, layout) };
                }
            }
        }
    }

    #[test]
    fn test_inproc_heap_sensor_ring_roundtrip_refcount_and_alignment() {
        let alloc = Arc::new(TestInProcAllocator::new());
        let mut mgr = SensorPoolManager::new_inproc("inproc_ut".into(), alloc.clone());
        let rgb_bytes = 64 * 48 * 4;
        let writer = mgr.get_or_create(77, rgb_bytes as u64).expect("inproc writer");
        assert_eq!(writer.kind(), BufferKind::InProcHeap);
        assert_eq!(alloc.live_count(), 1);
        let (parsed_id, parsed_sz) =
            parse_inproc_pool_name(writer.pool_name()).expect("parse inproc pool_name");
        assert_eq!(parsed_id, writer.pool_id() as u64);
        assert!(parsed_sz >= SENSOR_RING_SLOT_ALIGN * 5);

        let (slot0, buf0) = writer.begin_write().expect("begin_write");
        for i in 0..rgb_bytes {
            buf0[i] = ((i * 13) & 0xFF) as u8;
        }
        let seq0 = writer.end_write(slot0, 0);
        let desc = writer.make_descriptor(
            slot0,
            seq0,
            0,
            rgb_bytes as u64,
            64,
            48,
            64 * 4,
            PF_R8G8B8,
        );
        assert_eq!(desc.kind, BufferKind::InProcHeap);
        assert_eq!(desc.pool_name, format_inproc_pool_name(parsed_id, parsed_sz));

        // Verify reader retains pool, validates header, and reads exact bytes via Dekker pin
        let (rptr, rlen) = alloc.retain_pool(parsed_id).expect("retain pool");
        assert!(SensorBufferPoolReader::validate_header(rptr.as_ptr(), rlen));
        let hdr = unsafe { &*(rptr.as_ptr() as *const SensorBufferPoolHeader) };
        assert_eq!(hdr.buffer_kind, BufferKind::InProcHeap as u32);
        let byte_123 = unsafe { *rptr.as_ptr().add(desc.byte_offset as usize + 123) };
        assert_eq!(byte_123, ((123 * 13) & 0xFF) as u8);

        #[cfg(target_os = "macos")]
        {
            let (backing, pid, _, slot_sz, offsets) = writer
                .iosurface_gpu_mapping()
                .expect("InProcHeap macOS GPU noCopy mapping");
            assert_eq!(pid as u64, parsed_id);
            let page_sz = unsafe { libc::sysconf(libc::_SC_PAGESIZE) as usize };
            assert_eq!((slot_sz as usize) % page_sz, 0);
            for &off in &offsets {
                let p = unsafe { backing.base_ptr().add(off as usize) } as usize;
                assert_eq!(p % page_sz, 0);
            }
            // Even after manager drops writer, Metal backing + reader keep pool alive safely!
            drop(mgr);
            assert_eq!(alloc.live_count(), 1);
            drop(backing);
            assert_eq!(alloc.live_count(), 1);
            alloc.release_pool(parsed_id);
            assert_eq!(alloc.live_count(), 0);
        }
        #[cfg(not(target_os = "macos"))]
        {
            drop(mgr);
            assert_eq!(alloc.live_count(), 1);
            alloc.release_pool(parsed_id);
            assert_eq!(alloc.live_count(), 0);
        }
    }
}
