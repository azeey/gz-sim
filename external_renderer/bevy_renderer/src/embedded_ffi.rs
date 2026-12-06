//! Cross-language C-ABI plugin entrypoint (`gz_embedded_renderer_get_api`) and
//! safe Rust wrapper around `libgz-rendering-remote`'s process-wide `InProcBus`
//! + ref-counted 16 KiB-aligned `InProcPoolRegistry` (`EmbeddedBackendApi.h`).
//!
//! Enables `gz-sim` to host `1` primary headless Bevy 0.20 `App` (in pure
//! `inproc://` OR dual-homed `inproc://...+tcp/...` mode for external GUIs) plus
//! `N` independent headless Bevy sensor workers concurrently on background
//! threads inside a single `gz-sim` process — zero `winit`/macOS main-thread
//! usage, zero socket overhead for in-process physics/sensors, and zero-copy
//! `BufferKind::InProcHeap` (`MTLDevice::newBufferWithBytesNoCopy` on macOS).

#![cfg(not(target_arch = "wasm32"))]

use std::ffi::{CStr, CString, c_char, c_int, c_void};
use std::ptr::NonNull;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;

use bevy::asset::{AssetEventSystems, UnapprovedPathMode};
use bevy::gltf::GltfPlugin;
use bevy::image::ImageSamplerDescriptor;
use bevy::light::{DirectionalLightShadowMap, PointLightShadowMap};
use bevy::log::LogPlugin;
use bevy::prelude::*;
use bevy::render::pipelined_rendering::PipelinedRenderingPlugin;
use bevy::window::{ExitCondition, WindowPlugin};
use bevy::winit::WinitPlugin;

use crate::camera_control::ViewportEnabled;
use crate::gi_bake::GiBakeState;
use crate::mipmap::{self, MipmapConfig};
use crate::quality::{
    EnvMapOneShotPlugin, EnvMapOverride, QualityState, QualityTier, apply_quality_settings_system,
};
use crate::remote_v2::{RemoteV2Plugin, V2ServerConfig, V2Transport, WakeSignal};
use crate::scene_sync::{SceneSyncState, spawn_world_root_system};
use crate::sensor_ring::InProcPoolAllocator;
use crate::sun_shadows::{SunShadowSettings, sun_shadow_system};
use crate::tonemap_lut::{TonemapLutConfig, install_tonemap_lut_system};

// ============================================================================
// C-ABI Definitions Matching `gz/rendering/remote/EmbeddedBackendApi.h` (v1)
// ============================================================================

pub const GZ_EMBEDDED_RENDERER_ABI_VERSION: u32 = 1;
pub const GZ_INPROC_API_VERSION: u32 = 1;
pub const GZ_INPROC_POOL_ALIGNMENT: usize = 16384;

pub type GzInProcSubCb = extern "C" fn(data: *const u8, len: usize, user_data: *mut c_void);

pub type GzInProcReplyFn =
    extern "C" fn(reply_ctx: *mut c_void, data: *const u8, len: usize) -> c_int;

pub type GzInProcQueryableCb = extern "C" fn(
    req_data: *const u8,
    req_len: usize,
    timeout_ms: u64,
    reply_ctx: *mut c_void,
    reply_fn: GzInProcReplyFn,
    user_data: *mut c_void,
);

pub type GzInProcQueryReplyCb =
    extern "C" fn(reply_data: *const u8, reply_len: usize, user_data: *mut c_void) -> c_int;

#[repr(C)]
pub struct GzInProcApi {
    pub api_version: u32,
    pub struct_size: u32,
    pub publish: extern "C" fn(
        bus: *const c_char,
        topic: *const c_char,
        data: *const u8,
        len: usize,
    ) -> c_int,
    pub subscribe: extern "C" fn(
        bus: *const c_char,
        topic: *const c_char,
        cb: GzInProcSubCb,
        user_data: *mut c_void,
    ) -> u64,
    pub unsubscribe: extern "C" fn(sub_id: u64),
    pub declare_queryable: extern "C" fn(
        bus: *const c_char,
        topic: *const c_char,
        cb: GzInProcQueryableCb,
        user_data: *mut c_void,
    ) -> u64,
    pub undeclare_queryable: extern "C" fn(queryable_id: u64),
    pub query: extern "C" fn(
        bus: *const c_char,
        topic: *const c_char,
        req_data: *const u8,
        req_len: usize,
        timeout_ms: u64,
        reply_cb: GzInProcQueryReplyCb,
        user_data: *mut c_void,
    ) -> c_int,
    pub alloc_inproc_pool: extern "C" fn(
        bytes: usize,
        out_pool_id: *mut u64,
        out_ptr: *mut *mut c_void,
    ) -> c_int,
    pub retain_inproc_pool: extern "C" fn(
        pool_id: u64,
        out_ptr: *mut *mut c_void,
        out_bytes: *mut usize,
    ) -> c_int,
    pub release_inproc_pool: extern "C" fn(pool_id: u64),
}

#[repr(C)]
pub struct GzEmbeddedRendererV1 {
    pub abi_version: u32,
    pub struct_size: u32,
    pub backend_name: *const c_char,
    pub start: extern "C" fn(
        config_json: *const c_char,
        inproc_api: *const GzInProcApi,
    ) -> *mut c_void,
    pub stop: extern "C" fn(handle: *mut c_void),
}

unsafe impl Sync for GzEmbeddedRendererV1 {}

// ============================================================================
// Safe Rust Wrapper Around `gz_inproc_api_t`
// ============================================================================

/// Process-lifetime handle to `libgz-rendering-remote`'s `gz_inproc_api_t` vtable.
#[derive(Clone, Copy)]
pub struct InProcApiHandle {
    raw: *const GzInProcApi,
}

unsafe impl Send for InProcApiHandle {}
unsafe impl Sync for InProcApiHandle {}

impl InProcApiHandle {
    /// Validate and wrap a raw `const gz_inproc_api_t *`.
    ///
    /// # Safety
    /// `raw` must point to a valid `GzInProcApi` table that outlives every
    /// `InProcSubscription`, `InProcQueryable`, and `InProcHeapBacking` created from it.
    pub unsafe fn from_raw(raw: *const GzInProcApi) -> Option<Self> {
        if raw.is_null() {
            return None;
        }
        let api = unsafe { &*raw };
        if api.api_version != GZ_INPROC_API_VERSION
            || (api.struct_size as usize) < std::mem::size_of::<GzInProcApi>()
        {
            return None;
        }
        Some(Self { raw })
    }

    #[inline]
    fn vtable(&self) -> &GzInProcApi {
        unsafe { &*self.raw }
    }

    pub fn publish(&self, bus: &str, topic: &str, data: &[u8]) -> bool {
        let Ok(c_bus) = CString::new(bus) else {
            return false;
        };
        let Ok(c_topic) = CString::new(topic) else {
            return false;
        };
        (self.vtable().publish)(c_bus.as_ptr(), c_topic.as_ptr(), data.as_ptr(), data.len()) != 0
    }

    pub fn subscribe<F>(&self, bus: &str, topic: &str, handler: F) -> Option<InProcSubscription>
    where
        F: Fn(&[u8]) + Send + Sync + 'static,
    {
        let c_bus = CString::new(bus).ok()?;
        let c_topic = CString::new(topic).ok()?;
        let boxed: Box<SubHandlerFn> = Box::new(Box::new(handler));
        let ctx = Box::into_raw(boxed);
        let sub_id = (self.vtable().subscribe)(
            c_bus.as_ptr(),
            c_topic.as_ptr(),
            inproc_sub_trampoline,
            ctx as *mut c_void,
        );
        if sub_id == 0 {
            unsafe { drop(Box::from_raw(ctx)) };
            return None;
        }
        Some(InProcSubscription {
            api: *self,
            sub_id,
            ctx,
        })
    }

    pub fn declare_queryable<F>(
        &self,
        bus: &str,
        topic: &str,
        handler: F,
    ) -> Option<InProcQueryable>
    where
        F: Fn(&[u8], u64, &dyn Fn(&[u8]) -> bool) + Send + Sync + 'static,
    {
        let c_bus = CString::new(bus).ok()?;
        let c_topic = CString::new(topic).ok()?;
        let boxed: Box<QueryableHandlerFn> = Box::new(Box::new(handler));
        let ctx = Box::into_raw(boxed);
        let q_id = (self.vtable().declare_queryable)(
            c_bus.as_ptr(),
            c_topic.as_ptr(),
            inproc_queryable_trampoline,
            ctx as *mut c_void,
        );
        if q_id == 0 {
            unsafe { drop(Box::from_raw(ctx)) };
            return None;
        }
        Some(InProcQueryable {
            api: *self,
            q_id,
            ctx,
        })
    }

    #[allow(dead_code)]
    pub fn query(
        &self,
        bus: &str,
        topic: &str,
        req_data: &[u8],
        timeout_ms: u64,
    ) -> Option<Vec<Vec<u8>>> {
        let c_bus = CString::new(bus).ok()?;
        let c_topic = CString::new(topic).ok()?;
        let mut replies: Vec<Vec<u8>> = Vec::new();
        let ok = (self.vtable().query)(
            c_bus.as_ptr(),
            c_topic.as_ptr(),
            req_data.as_ptr(),
            req_data.len(),
            timeout_ms,
            inproc_query_reply_trampoline,
            (&mut replies as *mut Vec<Vec<u8>>) as *mut c_void,
        );
        if ok != 0 { Some(replies) } else { None }
    }
}

impl InProcPoolAllocator for InProcApiHandle {
    fn alloc_pool(&self, bytes: usize) -> Option<(u64, NonNull<u8>)> {
        let mut pool_id: u64 = 0;
        let mut ptr: *mut c_void = std::ptr::null_mut();
        let ok = (self.vtable().alloc_inproc_pool)(bytes, &mut pool_id, &mut ptr);
        if ok == 0 || pool_id == 0 {
            return None;
        }
        NonNull::new(ptr as *mut u8).map(|nn| (pool_id, nn))
    }

    fn retain_pool(&self, pool_id: u64) -> Option<(NonNull<u8>, usize)> {
        let mut ptr: *mut c_void = std::ptr::null_mut();
        let mut bytes: usize = 0;
        let ok = (self.vtable().retain_inproc_pool)(pool_id, &mut ptr, &mut bytes);
        if ok == 0 {
            return None;
        }
        NonNull::new(ptr as *mut u8).map(|nn| (nn, bytes))
    }

    fn release_pool(&self, pool_id: u64) {
        (self.vtable().release_inproc_pool)(pool_id);
    }
}

type SubHandlerFn = Box<dyn Fn(&[u8]) + Send + Sync>;
type QueryableHandlerFn = Box<dyn Fn(&[u8], u64, &dyn Fn(&[u8]) -> bool) + Send + Sync>;

extern "C" fn inproc_sub_trampoline(data: *const u8, len: usize, user_data: *mut c_void) {
    if user_data.is_null() {
        return;
    }
    let slice = if data.is_null() || len == 0 {
        &[]
    } else {
        unsafe { std::slice::from_raw_parts(data, len) }
    };
    let handler = unsafe { &*(user_data as *const SubHandlerFn) };
    let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        handler(slice);
    }));
}

extern "C" fn inproc_queryable_trampoline(
    req_data: *const u8,
    req_len: usize,
    timeout_ms: u64,
    reply_ctx: *mut c_void,
    reply_fn: GzInProcReplyFn,
    user_data: *mut c_void,
) {
    if user_data.is_null() {
        return;
    }
    let slice = if req_data.is_null() || req_len == 0 {
        &[]
    } else {
        unsafe { std::slice::from_raw_parts(req_data, req_len) }
    };
    let handler = unsafe { &*(user_data as *const QueryableHandlerFn) };
    let send_reply = |bytes: &[u8]| -> bool {
        reply_fn(reply_ctx, bytes.as_ptr(), bytes.len()) != 0
    };
    let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        handler(slice, timeout_ms, &send_reply);
    }));
}

extern "C" fn inproc_query_reply_trampoline(
    reply_data: *const u8,
    reply_len: usize,
    user_data: *mut c_void,
) -> c_int {
    if user_data.is_null() {
        return 0;
    }
    let out = unsafe { &mut *(user_data as *mut Vec<Vec<u8>>) };
    let slice = if reply_data.is_null() || reply_len == 0 {
        &[]
    } else {
        unsafe { std::slice::from_raw_parts(reply_data, reply_len) }
    };
    out.push(slice.to_vec());
    1
}

/// RAII handle for an `InProcBus` subscription.
/// `Drop` calls `unsubscribe(sub_id)` (which waits for any in-flight callbacks on
/// other threads to complete) BEFORE freeing the Rust handler closure.
pub struct InProcSubscription {
    api: InProcApiHandle,
    sub_id: u64,
    ctx: *mut SubHandlerFn,
}

unsafe impl Send for InProcSubscription {}
unsafe impl Sync for InProcSubscription {}

impl Drop for InProcSubscription {
    fn drop(&mut self) {
        if self.sub_id != 0 {
            (self.api.vtable().unsubscribe)(self.sub_id);
            self.sub_id = 0;
        }
        if !self.ctx.is_null() {
            unsafe { drop(Box::from_raw(self.ctx)) };
            self.ctx = std::ptr::null_mut();
        }
    }
}

/// RAII handle for an `InProcBus` queryable.
/// `Drop` calls `undeclare_queryable(q_id)` (which drains in-flight queries on
/// other threads) BEFORE freeing the Rust handler closure.
pub struct InProcQueryable {
    api: InProcApiHandle,
    q_id: u64,
    ctx: *mut QueryableHandlerFn,
}

unsafe impl Send for InProcQueryable {}
unsafe impl Sync for InProcQueryable {}

impl Drop for InProcQueryable {
    fn drop(&mut self) {
        if self.q_id != 0 {
            (self.api.vtable().undeclare_queryable)(self.q_id);
            self.q_id = 0;
        }
        if !self.ctx.is_null() {
            unsafe { drop(Box::from_raw(self.ctx)) };
            self.ctx = std::ptr::null_mut();
        }
    }
}

// ============================================================================
// Endpoint & Config JSON Parsing (Zero External Serde Dependency)
// ============================================================================

/// Parse a Wire Protocol v2 endpoint into `(inproc_bus, zenoh_endpoint)`.
///
/// Supported forms:
/// - `"inproc://default"` -> `(Some("default"), None)`
/// - `"inproc://default+tcp/127.0.0.1:17447"` -> `(Some("default"), Some("tcp/127.0.0.1:17447"))`
/// - `"tcp/127.0.0.1:17447"` -> `(None, Some("tcp/127.0.0.1:17447"))`
/// - `""` -> `(None, Some(""))` (Zenoh default scouting)
pub fn parse_v2_endpoint(endpoint: &str) -> (Option<String>, Option<String>) {
    let ep = endpoint.trim();
    if let Some(rest) = ep.strip_prefix("inproc://") {
        if let Some((bus_part, zenoh_part)) = rest.split_once('+') {
            let bus = bus_part.trim();
            let zenoh = zenoh_part.trim();
            let bus_opt = if bus.is_empty() {
                Some("default".to_string())
            } else {
                Some(bus.to_string())
            };
            let zenoh_opt = if zenoh.is_empty() {
                None
            } else {
                Some(zenoh.to_string())
            };
            (bus_opt, zenoh_opt)
        } else {
            let bus = rest.trim();
            let bus_opt = if bus.is_empty() {
                Some("default".to_string())
            } else {
                Some(bus.to_string())
            };
            (bus_opt, None)
        }
    } else {
        (None, Some(ep.to_string()))
    }
}

#[derive(Clone, Debug)]
pub struct EmbeddedConfig {
    pub session: String,
    pub endpoint: String,
    pub quality: QualityTier,
    pub is_sensor_worker: bool,
    pub worker_index: u32,
    pub env_map: String,
    pub ibl_intensity: Option<f32>,
    pub exposure_ev: Option<f32>,
    pub gi: Option<bool>,
    pub bloom: Option<bool>,
    pub tonemap_lut: Option<String>,
    pub no_default_ibl: bool,
    pub target_fps: f64,
    pub verbose: bool,
}

impl Default for EmbeddedConfig {
    fn default() -> Self {
        Self {
            session: "default".to_string(),
            endpoint: "inproc://default".to_string(),
            quality: QualityTier::High,
            is_sensor_worker: false,
            worker_index: 0,
            env_map: String::new(),
            ibl_intensity: None,
            exposure_ev: None,
            gi: None,
            bloom: None,
            tonemap_lut: None,
            no_default_ibl: false,
            target_fps: 60.0,
            verbose: false,
        }
    }
}

fn find_json_value_slice<'a>(json: &'a str, key: &str) -> Option<&'a str> {
    let needle = format!("\"{key}\"");
    let mut search_from = 0usize;
    while let Some(rel) = json[search_from..].find(&needle) {
        let key_start = search_from + rel;
        let after_key = key_start + needle.len();
        let rest = json[after_key..].trim_start();
        if let Some(after_colon) = rest.strip_prefix(':') {
            return Some(after_colon.trim_start());
        }
        search_from = after_key;
    }
    None
}

fn json_get_string(json: &str, key: &str) -> Option<String> {
    let v = find_json_value_slice(json, key)?;
    let rest = v.strip_prefix('"')?;
    let mut out = String::new();
    let mut chars = rest.chars();
    while let Some(c) = chars.next() {
        match c {
            '"' => return Some(out),
            '\\' => {
                if let Some(esc) = chars.next() {
                    match esc {
                        '"' => out.push('"'),
                        '\\' => out.push('\\'),
                        '/' => out.push('/'),
                        'n' => out.push('\n'),
                        'r' => out.push('\r'),
                        't' => out.push('\t'),
                        other => out.push(other),
                    }
                }
            }
            other => out.push(other),
        }
    }
    None
}

fn json_get_bool(json: &str, key: &str) -> Option<bool> {
    let v = find_json_value_slice(json, key)?;
    if v.starts_with("true") {
        Some(true)
    } else if v.starts_with("false") {
        Some(false)
    } else {
        None
    }
}

fn json_get_f64(json: &str, key: &str) -> Option<f64> {
    let v = find_json_value_slice(json, key)?;
    let end = v
        .find(|c: char| !matches!(c, '0'..='9' | '-' | '+' | '.' | 'e' | 'E'))
        .unwrap_or(v.len());
    if end == 0 {
        return None;
    }
    v[..end].parse::<f64>().ok().filter(|n| n.is_finite())
}

pub fn parse_embedded_config(json: &str) -> EmbeddedConfig {
    let mut cfg = EmbeddedConfig::default();
    if let Some(s) = json_get_string(json, "session") {
        if !s.trim().is_empty() {
            cfg.session = s.trim().to_string();
        }
    }
    if let Some(ep) = json_get_string(json, "endpoint") {
        if !ep.trim().is_empty() {
            cfg.endpoint = ep.trim().to_string();
        }
    } else {
        cfg.endpoint = format!("inproc://{}", cfg.session);
    }
    if let Some(q) = json_get_string(json, "quality") {
        if let Some(tier) = QualityTier::parse(&q) {
            cfg.quality = tier;
        }
    }
    if let Some(b) = json_get_bool(json, "is_sensor_worker") {
        cfg.is_sensor_worker = b;
    }
    if let Some(idx) = json_get_f64(json, "worker_index") {
        if idx >= 0.0 {
            cfg.worker_index = idx as u32;
        }
    }
    if let Some(em) = json_get_string(json, "env_map") {
        cfg.env_map = em;
    }
    if let Some(v) = json_get_f64(json, "ibl_intensity") {
        cfg.ibl_intensity = Some(v as f32);
    }
    if let Some(v) = json_get_f64(json, "exposure_ev") {
        cfg.exposure_ev = Some(v as f32);
    }
    if let Some(b) = json_get_bool(json, "gi") {
        cfg.gi = Some(b);
    }
    if let Some(b) = json_get_bool(json, "bloom") {
        cfg.bloom = Some(b);
    }
    if let Some(lut) = json_get_string(json, "tonemap_lut") {
        let trimmed = lut.trim();
        if !trimmed.is_empty() {
            cfg.tonemap_lut = Some(trimmed.to_string());
        }
    }
    if let Some(b) = json_get_bool(json, "no_default_ibl") {
        cfg.no_default_ibl = b;
    }
    if let Some(v) = json_get_f64(json, "target_fps") {
        if v >= 0.0 {
            cfg.target_fps = v;
        }
    }
    if let Some(b) = json_get_bool(json, "verbose") {
        cfg.verbose = b;
    }
    cfg
}

// ============================================================================
// Multi-App Headless Embedded Bevy Lifecycle (`start` / `stop`)
// ============================================================================

/// Serializes one-time `App` / `wgpu` initialization and teardown across `1 + N`
/// concurrent embedded Bevy workers in the same process; once initialized, all
/// worker render loops run 100% in parallel with zero cross-App lock contention.
static EMBEDDED_APP_LIFECYCLE_LOCK: Mutex<()> = Mutex::new(());

/// Guards Bevy's global `tracing` subscriber (`LogPlugin`) so at most ONE
/// embedded `App` initializes tracing — preventing panics when spawning 2..N
/// concurrent Bevy `App`s or restarting after `stop()`.
static EMBEDDED_LOG_INITIALIZED: AtomicBool = AtomicBool::new(false);

struct EmbeddedBevyHandle {
    stop_flag: Arc<AtomicBool>,
    wake: Arc<WakeSignal>,
    thread: Option<JoinHandle<()>>,
}

#[cfg(target_os = "macos")]
#[inline]
fn run_app_update_autorelease(app: &mut App) {
    objc2::rc::autoreleasepool(|_| {
        app.update();
    });
}

#[cfg(not(target_os = "macos"))]
#[inline]
fn run_app_update_autorelease(app: &mut App) {
    app.update();
}

fn build_embedded_bevy_app(
    cfg: &EmbeddedConfig,
    preopened_transport: V2Transport,
    inproc_alloc: Option<Arc<dyn InProcPoolAllocator>>,
    stop_flag: Arc<AtomicBool>,
) -> App {
    let mut quality = QualityState::default();
    quality.tier = cfg.quality;
    quality.flags = cfg.quality.default_flags();
    if let Some(bloom) = cfg.bloom {
        if bloom {
            quality.flags |= crate::protocol::QUALITY_BLOOM;
        } else {
            quality.flags &= !crate::protocol::QUALITY_BLOOM;
        }
    }
    let env_trim = cfg.env_map.trim();
    if cfg.no_default_ibl
        || env_trim.eq_ignore_ascii_case("none")
        || env_trim.eq_ignore_ascii_case("off")
    {
        quality.env_map_override = EnvMapOverride::Disabled;
    } else if !env_trim.is_empty() {
        quality.env_map_override = EnvMapOverride::Path(env_trim.to_string());
    }
    quality.ibl_intensity_override = cfg.ibl_intensity;
    if let Some(inten) = cfg.ibl_intensity {
        quality.env_map_intensity = inten;
    }
    if let Some(ev) = cfg.exposure_ev {
        quality.exposure_ev = ev;
    }

    let gi_enabled = if cfg.is_sensor_worker {
        cfg.gi.unwrap_or(false)
    } else {
        cfg.gi.unwrap_or_else(|| cfg.quality.default_gi())
    };
    let aniso = cfg.quality.anisotropy();
    let mut default_sampler = ImageSamplerDescriptor::linear();
    default_sampler.set_anisotropic_filter(aniso);

    let want_log = cfg.verbose
        || std::env::var("GZ_BEVY_EMBEDDED_LOG")
            .ok()
            .is_some_and(|v| v == "1" || v.eq_ignore_ascii_case("true"));
    let init_log_now = want_log && !EMBEDDED_LOG_INITIALIZED.swap(true, Ordering::AcqRel);

    let base_plugins = DefaultPlugins
        .set(ImagePlugin {
            default_sampler: default_sampler.clone(),
        })
        .set(GltfPlugin {
            default_sampler,
            ..default()
        })
        .set(AssetPlugin {
            unapproved_path_mode: UnapprovedPathMode::Allow,
            ..default()
        })
        .set(WindowPlugin {
            primary_window: None,
            exit_condition: ExitCondition::DontExit,
            ..default()
        })
        .set(bevy::pbr::PbrPlugin {
            add_default_deferred_lighting_plugin: false,
            use_gpu_instance_buffer_builder: false,
            ..default()
        })
        .disable::<WinitPlugin>()
        .disable::<PipelinedRenderingPlugin>()
        .disable::<bevy::gilrs::GilrsPlugin>()
        .disable::<bevy::picking::input::PointerInputPlugin>()
        .disable::<bevy::picking::PickingPlugin>()
        .disable::<bevy::picking::InteractionPlugin>()
        .disable::<bevy::a11y::AccessibilityPlugin>()
        .disable::<bevy::clipboard::ClipboardPlugin>()
        .disable::<bevy::state::app::StatesPlugin>()
        .disable::<bevy::diagnostic::DiagnosticsPlugin>();

    let v2_cfg = V2ServerConfig {
        session: cfg.session.clone(),
        endpoint: cfg.endpoint.clone(),
        width: 1280,
        height: 720,
        target_fps: if cfg.is_sensor_worker {
            0.0
        } else {
            cfg.target_fps
        },
        client_timeout_sec: 0.0,
        enable_default_viewport: false,
        screenshot_out: None,
        screenshot_after_frames: 0,
        exit_after_screenshot: false,
        camera_pose_override: None,
        camera_hfov: 1.0472,
        max_frames: 0,
        verbose: cfg.verbose,
        rect_lights: Vec::new(),
        preopened_transport: Some(Arc::new(Mutex::new(Some(preopened_transport)))),
        inproc_pool_allocator: inproc_alloc,
        external_stop: Some(stop_flag),
    };

    let mut app = App::new();
    if init_log_now {
        let log_filter = if cfg.verbose {
            "info,gz_bevy_renderer=debug,bevy_gltf::loader=error,wgpu=error".to_string()
        } else {
            "info,bevy_gltf::loader=error,wgpu=error".to_string()
        };
        app.add_plugins(base_plugins.set(LogPlugin {
            filter: log_filter,
            ..default()
        }));
    } else {
        app.add_plugins(base_plugins.disable::<LogPlugin>());
    }

    app.add_plugins(EnvMapOneShotPlugin)
        .add_plugins(bevy::pbr::wireframe::WireframePlugin::default())
        .add_plugins(RemoteV2Plugin { config: v2_cfg })
        .insert_resource(DirectionalLightShadowMap {
            size: cfg.quality.dir_shadow_map_size(),
        })
        .insert_resource(PointLightShadowMap {
            size: cfg.quality.local_shadow_map_size(),
        })
        .insert_resource(MipmapConfig { anisotropy: aniso })
        .insert_resource(ViewportEnabled(false))
        .insert_resource(quality)
        .insert_resource(GiBakeState::new(gi_enabled))
        .insert_resource(TonemapLutConfig {
            path: cfg.tonemap_lut.as_ref().map(std::path::PathBuf::from),
        })
        .insert_resource(SunShadowSettings {
            angular_diameter: 0.53_f32.to_radians(),
            samples: 1,
        })
        .insert_resource(SceneSyncState::new(None, None, None))
        .add_systems(Startup, (spawn_world_root_system, install_tonemap_lut_system))
        .add_systems(
            Update,
            (
                apply_quality_settings_system,
                sun_shadow_system,
                crate::gi_bake::gi_bake_system,
                crate::gi_bake::sync_ambient_occlusion_radius_system,
            )
                .chain()
                .after(crate::remote_v2::v2_server_update_system)
                .before(crate::remote_v2::sync_v2_visual_overrides_system),
        )
        .add_systems(
            PostUpdate,
            mipmap::generate_texture_mipmaps_system.after(AssetEventSystems),
        );

    // SingleThreadedExecutor per App eliminates cross-worker TaskPool lock churn
    // when 1 primary + N sensor workers run concurrently on background threads!
    app.edit_schedule(First, |s| {
        s.set_executor(bevy::ecs::schedule::SingleThreadedExecutor::new());
    });
    app.edit_schedule(PreUpdate, |s| {
        s.set_executor(bevy::ecs::schedule::SingleThreadedExecutor::new());
    });
    app.edit_schedule(Update, |s| {
        s.set_executor(bevy::ecs::schedule::SingleThreadedExecutor::new());
    });
    app.edit_schedule(PostUpdate, |s| {
        s.set_executor(bevy::ecs::schedule::SingleThreadedExecutor::new());
    });
    app.edit_schedule(Last, |s| {
        s.set_executor(bevy::ecs::schedule::SingleThreadedExecutor::new());
    });
    if let Some(render_app) = app.get_sub_app_mut(bevy::render::RenderApp) {
        render_app.edit_schedule(bevy::render::ExtractSchedule, |s| {
            s.set_executor(bevy::ecs::schedule::SingleThreadedExecutor::new());
        });
        render_app.edit_schedule(bevy::render::Render, |s| {
            s.set_executor(bevy::ecs::schedule::SingleThreadedExecutor::new());
        });
        render_app.edit_schedule(bevy::render::renderer::RenderGraph, |s| {
            s.set_executor(bevy::ecs::schedule::SingleThreadedExecutor::new());
        });
    }

    app
}

extern "C" fn embedded_bevy_start(
    config_json: *const c_char,
    inproc_api_raw: *const GzInProcApi,
) -> *mut c_void {
    let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let json_str = if config_json.is_null() {
            "{}"
        } else {
            unsafe { CStr::from_ptr(config_json) }
                .to_str()
                .unwrap_or("{}")
        };
        let cfg = parse_embedded_config(json_str);
        let inproc_handle = unsafe { InProcApiHandle::from_raw(inproc_api_raw) };

        let (inproc_bus, _) = parse_v2_endpoint(&cfg.endpoint);
        if inproc_bus.is_some() && inproc_handle.is_none() {
            eprintln!(
                "[bevy-embedded] Endpoint '{}' requires a valid gz_inproc_api_t v1 table",
                cfg.endpoint
            );
            return std::ptr::null_mut();
        }

        let stop_flag = Arc::new(AtomicBool::new(false));
        let wake = Arc::new(WakeSignal::default());

        // Register ALL InProcBus (and optional dual-homed Zenoh) queryables + subscribers
        // SYNCHRONOUSLY before returning so immediate Handshake RPCs succeed without retry!
        let Some(transport) = V2Transport::open_with_inproc(
            &cfg.session,
            &cfg.endpoint,
            inproc_handle,
            Some(stop_flag.clone()),
            Some(wake.clone()),
        ) else {
            eprintln!(
                "[bevy-embedded] Failed to open V2Transport for session='{}' endpoint='{}'",
                cfg.session, cfg.endpoint
            );
            return std::ptr::null_mut();
        };

        let inproc_alloc: Option<Arc<dyn InProcPoolAllocator>> =
            inproc_handle.map(|h| Arc::new(h) as Arc<dyn InProcPoolAllocator>);

        let thread_name = if cfg.is_sensor_worker {
            format!("gz-bevy-sw{}", cfg.worker_index)
        } else {
            format!("gz-bevy-{}", cfg.session)
        };

        let stop_bg = stop_flag.clone();
        let cfg_bg = cfg.clone();
        let (ready_tx, ready_rx) = crossbeam_channel::bounded::<Result<(), String>>(1);
        let spawn_res = std::thread::Builder::new()
            .name(thread_name)
            // Generous 8 MiB stack avoids macOS 512 KiB pthread stack limits inside Naga/wgpu.
            .stack_size(8 * 1024 * 1024)
            .spawn(move || {
                let ready_tx_err = ready_tx.clone();
                let run_inner = move || {
                    let mut app = {
                        let _init_guard = EMBEDDED_APP_LIFECYCLE_LOCK
                            .lock()
                            .unwrap_or_else(|e| e.into_inner());
                        let mut app = build_embedded_bevy_app(
                            &cfg_bg,
                            transport,
                            inproc_alloc,
                            stop_bg.clone(),
                        );
                        #[cfg(target_os = "macos")]
                        objc2::rc::autoreleasepool(|_| {
                            app.finish();
                            app.cleanup();
                        });
                        #[cfg(not(target_os = "macos"))]
                        {
                            app.finish();
                            app.cleanup();
                        }
                        // Execute 1 warmup tick while serialized so primary warms the OS/Metal
                        // shader cache cleanly without N-way concurrent compiler pileups, and so
                        // immediate Handshake RPCs after start() return in <1 ms even on cold boots.
                        if !stop_bg.load(Ordering::Acquire) && app.should_exit().is_none() {
                            run_app_update_autorelease(&mut app);
                        }
                        app
                    };

                    let _ = ready_tx.send(Ok(()));

                    while !stop_bg.load(Ordering::Acquire) && app.should_exit().is_none() {
                        run_app_update_autorelease(&mut app);
                    }

                    // Serialize wgpu/Metal device teardown cleanly across workers
                    let _drop_guard = EMBEDDED_APP_LIFECYCLE_LOCK
                        .lock()
                        .unwrap_or_else(|e| e.into_inner());
                    #[cfg(target_os = "macos")]
                    objc2::rc::autoreleasepool(|_| {
                        drop(app);
                    });
                    #[cfg(not(target_os = "macos"))]
                    drop(app);
                };

                if let Err(panic_err) =
                    std::panic::catch_unwind(std::panic::AssertUnwindSafe(run_inner))
                {
                    let msg = format!("{panic_err:?}");
                    eprintln!("[bevy-embedded] Render thread panicked: {msg}");
                    let _ = ready_tx_err.send(Err(msg));
                }
            });

        match spawn_res {
            Ok(thread) => {
                match ready_rx.recv_timeout(std::time::Duration::from_secs(30)) {
                    Ok(Ok(())) => {
                        let handle = Box::new(EmbeddedBevyHandle {
                            stop_flag,
                            wake,
                            thread: Some(thread),
                        });
                        Box::into_raw(handle) as *mut c_void
                    }
                    other => {
                        eprintln!(
                            "[bevy-embedded] Render thread '{}' failed to initialize: {:?}",
                            cfg.session, other
                        );
                        stop_flag.store(true, Ordering::Release);
                        wake.notify();
                        let _ = thread.join();
                        std::ptr::null_mut()
                    }
                }
            }
            Err(e) => {
                eprintln!("[bevy-embedded] Failed to spawn render thread: {e}");
                std::ptr::null_mut()
            }
        }
    }));

    res.unwrap_or(std::ptr::null_mut())
}

extern "C" fn embedded_bevy_stop(handle: *mut c_void) {
    if handle.is_null() {
        return;
    }
    let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let mut boxed = unsafe { Box::from_raw(handle as *mut EmbeddedBevyHandle) };
        boxed.stop_flag.store(true, Ordering::Release);
        boxed.wake.notify();
        if let Some(th) = boxed.thread.take() {
            let _ = th.join();
        }
    }));
}

static GZ_BEVY_RENDERER_API: GzEmbeddedRendererV1 = GzEmbeddedRendererV1 {
    abi_version: GZ_EMBEDDED_RENDERER_ABI_VERSION,
    struct_size: std::mem::size_of::<GzEmbeddedRendererV1>() as u32,
    backend_name: c"bevy".as_ptr(),
    start: embedded_bevy_start,
    stop: embedded_bevy_stop,
};

/// Single exported C-ABI symbol loaded by `libgz-rendering-remote`'s `EmbeddedBackendLoader`.
#[unsafe(no_mangle)]
pub extern "C" fn gz_embedded_renderer_get_api() -> *const GzEmbeddedRendererV1 {
    &GZ_BEVY_RENDERER_API
}

// ============================================================================
// Unit Tests (Endpoint Parsing, Config JSON, ABI Parity & Multi-App InProc E2E)
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;
    use std::sync::atomic::AtomicU64;
    use std::sync::OnceLock;
    use crate::protocol_v2::*;

    #[test]
    fn test_parse_v2_endpoint_variants() {
        assert_eq!(
            parse_v2_endpoint("inproc://default"),
            (Some("default".into()), None)
        );
        assert_eq!(
            parse_v2_endpoint("inproc://default-sw0"),
            (Some("default-sw0".into()), None)
        );
        assert_eq!(
            parse_v2_endpoint("inproc://default+tcp/127.0.0.1:17447"),
            (Some("default".into()), Some("tcp/127.0.0.1:17447".into()))
        );
        assert_eq!(
            parse_v2_endpoint("tcp/127.0.0.1:17447"),
            (None, Some("tcp/127.0.0.1:17447".into()))
        );
        assert_eq!(parse_v2_endpoint(""), (None, Some("".into())));
    }

    #[test]
    fn test_parse_embedded_config_json_all_fields() {
        let json = r#"{
            "session": "sim_main",
            "endpoint": "inproc://sim_main+tcp/127.0.0.1:17447",
            "quality": "low",
            "is_sensor_worker": true,
            "worker_index": 2,
            "env_map": "/tmp/studio.hdr",
            "ibl_intensity": 850.5,
            "exposure_ev": 10.25,
            "gi": false,
            "bloom": true,
            "no_default_ibl": false,
            "target_fps": 30,
            "verbose": true
        }"#;
        let cfg = parse_embedded_config(json);
        assert_eq!(cfg.session, "sim_main");
        assert_eq!(cfg.endpoint, "inproc://sim_main+tcp/127.0.0.1:17447");
        assert_eq!(cfg.quality, QualityTier::Low);
        assert!(cfg.is_sensor_worker);
        assert_eq!(cfg.worker_index, 2);
        assert_eq!(cfg.env_map, "/tmp/studio.hdr");
        assert!((cfg.ibl_intensity.unwrap() - 850.5).abs() < 1e-4);
        assert!((cfg.exposure_ev.unwrap() - 10.25).abs() < 1e-4);
        assert_eq!(cfg.gi, Some(false));
        assert_eq!(cfg.bloom, Some(true));
        assert!(!cfg.no_default_ibl);
        assert!((cfg.target_fps - 30.0).abs() < 1e-6);
        assert!(cfg.verbose);
    }

    #[test]
    fn test_embedded_api_descriptor_abi_v1() {
        let ptr = gz_embedded_renderer_get_api();
        assert!(!ptr.is_null());
        let api = unsafe { &*ptr };
        assert_eq!(api.abi_version, GZ_EMBEDDED_RENDERER_ABI_VERSION);
        assert_eq!(
            api.struct_size as usize,
            std::mem::size_of::<GzEmbeddedRendererV1>()
        );
        let name = unsafe { CStr::from_ptr(api.backend_name) }.to_str().unwrap();
        assert_eq!(name, "bevy");
        // stop(NULL) must be a safe no-op
        (api.stop)(std::ptr::null_mut());
    }

    // Minimal thread-safe mock InProcBus + 16 KiB PoolRegistry exercising the real
    // C-ABI `gz_inproc_api_t` vtable with 2 concurrent headless Bevy Apps in one process!
    struct MockBusState {
        next_id: AtomicU64,
        subs: Mutex<HashMap<u64, (String, String, GzInProcSubCb, usize)>>,
        queryables: Mutex<HashMap<u64, (String, String, GzInProcQueryableCb, usize)>>,
        pools: Mutex<HashMap<u64, (usize, usize, u32)>>,
    }

    impl MockBusState {
        fn new() -> Self {
            Self {
                next_id: AtomicU64::new(1),
                subs: Mutex::new(HashMap::new()),
                queryables: Mutex::new(HashMap::new()),
                pools: Mutex::new(HashMap::new()),
            }
        }
    }

    static MOCK_BUS: OnceLock<MockBusState> = OnceLock::new();
    fn mock_bus() -> &'static MockBusState {
        MOCK_BUS.get_or_init(MockBusState::new)
    }

    extern "C" fn mock_publish(
        bus: *const c_char,
        topic: *const c_char,
        data: *const u8,
        len: usize,
    ) -> c_int {
        let bus = unsafe { CStr::from_ptr(bus) }.to_str().unwrap_or("");
        let topic = unsafe { CStr::from_ptr(topic) }.to_str().unwrap_or("");
        let targets: Vec<(GzInProcSubCb, usize)> = {
            let g = mock_bus().subs.lock().unwrap();
            g.values()
                .filter(|(b, t, _, _)| b == bus && t == topic)
                .map(|(_, _, cb, ud)| (*cb, *ud))
                .collect()
        };
        for (cb, ud) in targets {
            cb(data, len, ud as *mut c_void);
        }
        1
    }

    extern "C" fn mock_subscribe(
        bus: *const c_char,
        topic: *const c_char,
        cb: GzInProcSubCb,
        user_data: *mut c_void,
    ) -> u64 {
        let bus = unsafe { CStr::from_ptr(bus) }.to_str().unwrap_or("").to_string();
        let topic = unsafe { CStr::from_ptr(topic) }.to_str().unwrap_or("").to_string();
        let id = mock_bus().next_id.fetch_add(1, Ordering::Relaxed);
        mock_bus()
            .subs
            .lock()
            .unwrap()
            .insert(id, (bus, topic, cb, user_data as usize));
        id
    }

    extern "C" fn mock_unsubscribe(sub_id: u64) {
        mock_bus().subs.lock().unwrap().remove(&sub_id);
    }

    extern "C" fn mock_declare_queryable(
        bus: *const c_char,
        topic: *const c_char,
        cb: GzInProcQueryableCb,
        user_data: *mut c_void,
    ) -> u64 {
        let bus = unsafe { CStr::from_ptr(bus) }.to_str().unwrap_or("").to_string();
        let topic = unsafe { CStr::from_ptr(topic) }.to_str().unwrap_or("").to_string();
        let id = mock_bus().next_id.fetch_add(1, Ordering::Relaxed);
        mock_bus()
            .queryables
            .lock()
            .unwrap()
            .insert(id, (bus, topic, cb, user_data as usize));
        id
    }

    extern "C" fn mock_undeclare_queryable(q_id: u64) {
        mock_bus().queryables.lock().unwrap().remove(&q_id);
    }

    struct MockReplyCtx {
        cb: GzInProcQueryReplyCb,
        ud: *mut c_void,
        accepted: usize,
    }

    extern "C" fn mock_reply_trampoline(
        reply_ctx: *mut c_void,
        data: *const u8,
        len: usize,
    ) -> c_int {
        let ctx = unsafe { &mut *(reply_ctx as *mut MockReplyCtx) };
        let ok = (ctx.cb)(data, len, ctx.ud);
        if ok != 0 {
            ctx.accepted += 1;
        }
        ok
    }

    extern "C" fn mock_query(
        bus: *const c_char,
        topic: *const c_char,
        req_data: *const u8,
        req_len: usize,
        timeout_ms: u64,
        reply_cb: GzInProcQueryReplyCb,
        user_data: *mut c_void,
    ) -> c_int {
        let bus = unsafe { CStr::from_ptr(bus) }.to_str().unwrap_or("");
        let topic = unsafe { CStr::from_ptr(topic) }.to_str().unwrap_or("");
        let target: Option<(GzInProcQueryableCb, usize)> = {
            let g = mock_bus().queryables.lock().unwrap();
            g.values()
                .find(|(b, t, _, _)| b == bus && t == topic)
                .map(|(_, _, cb, ud)| (*cb, *ud))
        };
        let Some((qcb, qud)) = target else {
            return 0;
        };
        let mut rctx = MockReplyCtx {
            cb: reply_cb,
            ud: user_data,
            accepted: 0,
        };
        qcb(
            req_data,
            req_len,
            timeout_ms,
            (&mut rctx as *mut MockReplyCtx) as *mut c_void,
            mock_reply_trampoline,
            qud as *mut c_void,
        );
        if rctx.accepted > 0 { 1 } else { 0 }
    }

    extern "C" fn mock_alloc_pool(
        bytes: usize,
        out_pool_id: *mut u64,
        out_ptr: *mut *mut c_void,
    ) -> c_int {
        let aligned = (bytes + GZ_INPROC_POOL_ALIGNMENT - 1) & !(GZ_INPROC_POOL_ALIGNMENT - 1);
        let Ok(layout) = std::alloc::Layout::from_size_align(aligned, GZ_INPROC_POOL_ALIGNMENT)
        else {
            return 0;
        };
        let ptr = unsafe { std::alloc::alloc_zeroed(layout) };
        if ptr.is_null() {
            return 0;
        }
        let id = mock_bus().next_id.fetch_add(1, Ordering::Relaxed);
        mock_bus()
            .pools
            .lock()
            .unwrap()
            .insert(id, (ptr as usize, aligned, 1));
        unsafe {
            *out_pool_id = id;
            *out_ptr = ptr as *mut c_void;
        }
        1
    }

    extern "C" fn mock_retain_pool(
        pool_id: u64,
        out_ptr: *mut *mut c_void,
        out_bytes: *mut usize,
    ) -> c_int {
        let mut g = mock_bus().pools.lock().unwrap();
        let Some(entry) = g.get_mut(&pool_id) else {
            return 0;
        };
        entry.2 += 1;
        unsafe {
            *out_ptr = entry.0 as *mut c_void;
            *out_bytes = entry.1;
        }
        1
    }

    extern "C" fn mock_release_pool(pool_id: u64) {
        let mut g = mock_bus().pools.lock().unwrap();
        let remove = if let Some(entry) = g.get_mut(&pool_id) {
            entry.2 = entry.2.saturating_sub(1);
            entry.2 == 0
        } else {
            false
        };
        if remove {
            if let Some((ptr, aligned, _)) = g.remove(&pool_id) {
                let layout =
                    std::alloc::Layout::from_size_align(aligned, GZ_INPROC_POOL_ALIGNMENT).unwrap();
                unsafe { std::alloc::dealloc(ptr as *mut u8, layout) };
            }
        }
    }

    static MOCK_INPROC_API: GzInProcApi = GzInProcApi {
        api_version: GZ_INPROC_API_VERSION,
        struct_size: std::mem::size_of::<GzInProcApi>() as u32,
        publish: mock_publish,
        subscribe: mock_subscribe,
        unsubscribe: mock_unsubscribe,
        declare_queryable: mock_declare_queryable,
        undeclare_queryable: mock_undeclare_queryable,
        query: mock_query,
        alloc_inproc_pool: mock_alloc_pool,
        retain_inproc_pool: mock_retain_pool,
        release_inproc_pool: mock_release_pool,
    };

    #[test]
    fn test_multi_app_concurrent_inproc_bevy_lifecycle_and_sensors() {
        let api = unsafe { &*gz_embedded_renderer_get_api() };
        let inproc = unsafe { InProcApiHandle::from_raw(&MOCK_INPROC_API) }.unwrap();

        let cfg0 = CString::new(
            r#"{"session":"ut_emb_0","endpoint":"inproc://ut_emb_0","quality":"low","is_sensor_worker":true,"worker_index":0,"no_default_ibl":true}"#,
        )
        .unwrap();
        let cfg1 = CString::new(
            r#"{"session":"ut_emb_1","endpoint":"inproc://ut_emb_1","quality":"low","is_sensor_worker":true,"worker_index":1,"no_default_ibl":true}"#,
        )
        .unwrap();

        let h0 = (api.start)(cfg0.as_ptr(), &MOCK_INPROC_API);
        let h1 = (api.start)(cfg1.as_ptr(), &MOCK_INPROC_API);
        assert!(!h0.is_null(), "embedded Bevy worker 0 failed to start");
        assert!(!h1.is_null(), "embedded Bevy worker 1 failed to start");

        // Exercise BOTH concurrent headless Bevy Apps in parallel from 2 threads!
        let run_worker_check = move |sess: &'static str| {
            let hs_req = encode_handshake_request(&HandshakeRequest {
                protocol_version: PROTOCOL_VERSION_V2,
                role: ClientRole::Authoritative,
                supported_transports: TRANSPORT_SHM | TRANSPORT_INPROC,
                client_name: format!("test_{sess}"),
                ..Default::default()
            });
            let hs_replies = inproc
                .query(sess, &topics::handshake_query(sess), &hs_req, 15_000)
                .expect("handshake query succeeded");
            let hs = decode_handshake_reply(&hs_replies[0]).expect("decode HandshakeReply");
            assert_eq!(hs.accepted, 1);
            assert_ne!(hs.supported_transports & TRANSPORT_INPROC, 0);

            // Spawn red box at (0, 0, 0.5) + Camera(101) + GpuRays(102) at (4, 0, 0.5) looking -X
            let look_neg_x = Pose3d {
                px: 4.0,
                py: 0.0,
                pz: 0.5,
                qx: 0.0,
                qy: 0.0,
                qz: 1.0,
                qw: 0.0,
            };
            let delta = encode_scene_delta_batch(&SceneDeltaBatch {
                client_id: hs.client_id,
                namespace_prefix: "world".into(),
                world_epoch: hs.world_epoch,
                seq: 1,
                clear_namespace: true,
                materials: vec![MaterialUpsert {
                    material_id: 10,
                    name: "red".into(),
                    diffuse: [0.95, 0.1, 0.1, 1.0],
                    emissive: [0.2, 0.0, 0.0, 1.0],
                    ..Default::default()
                }],
                nodes: vec![NodeUpsert {
                    node_id: 11,
                    entity_id: 100,
                    name: "box".into(),
                    is_visual: true,
                    local_pose: Pose3d {
                        px: 0.0,
                        py: 0.0,
                        pz: 0.5,
                        qx: 0.0,
                        qy: 0.0,
                        qz: 0.0,
                        qw: 1.0,
                    },
                    local_scale: Vec3d {
                        x: 1.0,
                        y: 1.0,
                        z: 1.0,
                    },
                    geom_kind: GeometryKind::Box,
                    geom_params: [1.0, 1.0, 1.0, 0.0],
                    material_id: 10,
                    visibility_flags: GZ_VISIBILITY_ALL,
                    visible: true,
                    ..Default::default()
                }],
                lights: vec![LightUpsert {
                    light_id: 20,
                    name: "sun".into(),
                    kind: LightKind::Directional,
                    direction: Vec3f {
                        x: -0.4,
                        y: -0.2,
                        z: -0.9,
                    },
                    diffuse: [1.0, 1.0, 1.0, 1.0],
                    intensity: 2.0,
                    ..Default::default()
                }],
                sensors: vec![
                    SensorUpsert {
                        sensor_id: 101,
                        name: "cam".into(),
                        kind: SensorKind::Camera,
                        local_pose: look_neg_x,
                        width: 64,
                        height: 48,
                        pixel_format: PF_R8G8B8,
                        output_mask: SENSOR_OUT_RGB,
                        ..Default::default()
                    },
                    SensorUpsert {
                        sensor_id: 102,
                        name: "lidar".into(),
                        kind: SensorKind::GpuRays,
                        local_pose: look_neg_x,
                        h_count: 33,
                        v_count: 1,
                        h_angle_min: -0.5,
                        h_angle_max: 0.5,
                        range_min: 0.1,
                        range_max: 25.0,
                        output_mask: SENSOR_OUT_DEPTH,
                        ..Default::default()
                    },
                ],
                ..Default::default()
            });
            assert!(inproc.publish(sess, &topics::scene_delta_pub(sess), &delta));

            let trig = encode_sensor_batch_trigger(&SensorBatchTrigger {
                client_id: hs.client_id,
                world_epoch: hs.world_epoch,
                batch_seq: 1,
                sim_time: 0.1,
                items: vec![
                    SensorTriggerItem {
                        sensor_id: 101,
                        world_pose: look_neg_x,
                        ..Default::default()
                    },
                    SensorTriggerItem {
                        sensor_id: 102,
                        world_pose: look_neg_x,
                        ..Default::default()
                    },
                ],
            });
            let sb_replies = inproc
                .query(sess, &topics::sensor_batch_query(sess), &trig, 15_000)
                .expect("sensor batch query succeeded");
            let sb = decode_sensor_batch_result(&sb_replies[0]).expect("decode SensorBatchResult");
            assert_eq!(sb.results.len(), 2);

            // Verify Camera(101) emitted BufferKind::InProcHeap (6) with valid RGBA pixels
            let cam_res = &sb.results[0];
            assert_eq!(cam_res.rgb_buf.kind, BufferKind::InProcHeap);
            let (cam_pid, _) =
                crate::sensor_ring::parse_inproc_pool_name(&cam_res.rgb_buf.pool_name)
                    .expect("parse cam inproc pool");
            let (cam_ptr, cam_len) = inproc.retain_pool(cam_pid).expect("retain cam pool");
            assert!(cam_res.rgb_buf.byte_offset as usize + cam_res.rgb_buf.byte_length as usize <= cam_len);
            let center_off = cam_res.rgb_buf.byte_offset as usize
                + 24 * (cam_res.rgb_buf.stride_bytes as usize)
                + 32 * 4;
            let r_px = unsafe { *cam_ptr.as_ptr().add(center_off) };
            let g_px = unsafe { *cam_ptr.as_ptr().add(center_off + 1) };
            assert!(r_px > 25 && r_px > g_px, "{sess} expected red center pixel, got r={r_px} g={g_px}");
            inproc.release_pool(cam_pid);

            // Verify GpuRays(102) emitted BufferKind::InProcHeap (6) with exact 3.5m center hit
            let lid_res = &sb.results[1];
            assert_eq!(lid_res.depth_buf.kind, BufferKind::InProcHeap);
            let (lid_pid, _) =
                crate::sensor_ring::parse_inproc_pool_name(&lid_res.depth_buf.pool_name)
                    .expect("parse lidar inproc pool");
            let (lid_ptr, _) = inproc.retain_pool(lid_pid).expect("retain lidar pool");
            let d16 = unsafe {
                let b = std::slice::from_raw_parts(
                    lid_ptr.as_ptr().add(lid_res.depth_buf.byte_offset as usize + 16 * 4),
                    4,
                );
                f32::from_le_bytes(b.try_into().unwrap())
            };
            assert!((d16 - 3.5).abs() < 0.05, "{sess} expected 3.5m lidar hit, got {d16}");
            inproc.release_pool(lid_pid);
        };

        let t0 = std::thread::spawn(move || run_worker_check("ut_emb_0"));
        let t1 = std::thread::spawn(move || run_worker_check("ut_emb_1"));
        t0.join().expect("worker 0 check thread");
        t1.join().expect("worker 1 check thread");

        // Clean stop must unregister all handlers, release ALL InProcHeap pools, and join cleanly!
        (api.stop)(h0);
        (api.stop)(h1);

        assert!(
            mock_bus().queryables.lock().unwrap().is_empty(),
            "leaked queryables after stop()"
        );
        assert!(
            mock_bus().subs.lock().unwrap().is_empty(),
            "leaked subscriptions after stop()"
        );
        assert!(
            mock_bus().pools.lock().unwrap().is_empty(),
            "leaked InProcHeap pools after stop()"
        );
    }
}
