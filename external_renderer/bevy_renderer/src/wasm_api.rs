//! WebAssembly (`wasm32-unknown-unknown`) JavaScript/TypeScript bindings for the
//! Bevy 0.20 WebGPU Wire Protocol v2 External Renderer.
//!
//! Exports the exact `#[wasm_bindgen]` API locked with `gzweb`'s `BevyWasmScene.ts`:
//! - Direct HTML `<canvas>` WebGPU rendering (zero SHM / staging readback)
//! - Runtime quality tier, feature toggles, exposure EV, IBL intensity, reset defaults
//! - Camera pose control, orbit/pan/zoom, reset camera, camera pose readout
//! - Local zero-latency CPU two-level SAH BVH ray picking & 3D drag-plane unprojection
//! - Real-time selected entity AABB wireframe & translucent red X-ray force arrow overlays

#![cfg(target_arch = "wasm32")]

use std::cell::RefCell;
use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Duration;

use bevy::anti_alias::taa::TemporalAntiAliasing;
use bevy::asset::io::memory::{Dir as MemoryAssetDir, MemoryAssetReader};
use bevy::asset::io::web::WebAssetPlugin;
use bevy::asset::io::AssetSourceBuilder;
use bevy::asset::{AssetEventSystems, AssetMetaCheck};
use bevy::camera::{CameraOutputMode, Exposure, Hdr, ShadowLodOrigin};
use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::gltf::GltfPlugin;
use bevy::image::ImageSamplerDescriptor;
use bevy::light::{
    DirectionalLightShadowMap, NotShadowCaster, NotShadowReceiver, PointLightShadowMap,
};
use bevy::log::LogPlugin;
use bevy::mesh::PrimitiveTopology;
use bevy::pbr::PbrPlugin;
use bevy::platform::time::Instant;
use bevy::prelude::*;
use bevy::render::render_resource::BlendState;
use bevy::render::view::Msaa;
use bevy::transform::TransformSystems;
use bevy::window::{PrimaryWindow, Window, WindowPlugin, WindowResized};
use bevy::winit::{EventLoopProxy, EventLoopProxyWrapper, UpdateMode, WinitSettings, WinitUserEvent};
use wasm_bindgen::JsCast;
use wasm_bindgen::prelude::*;

use crate::camera_control::{MainViewportCamera, OrbitCameraState, ViewportEnabled};
use crate::env_map::{gz_to_bevy_dir, synthesize_studio_environment};
use crate::gi_bake::{GiBakeState, sync_ambient_occlusion_radius_system, wasm_gi_bake_system};
use crate::gi_bake_gpu::{WebGiPlugin, WebGiVolumeState, sync_web_gi_materials_system};
use crate::mipmap::{self, MipmapConfig, TextureMeanCache};
use crate::protocol_v2::{
    FEATURE_ALL_BEVY, Pose3d, RENDERER_OP_RESET_DEFAULTS, RENDERER_OP_SET_FEATURES,
    RENDERER_OP_SET_TIER, RayPickReply, RendererSettingsRequest, SceneMetaEntry,
};
use crate::quality::{
    EnvMapOverride, EnvMapOneShotPlugin, QualityState, QualityTier, apply_quality_settings_system,
};
use crate::remote_v2::{
    RemoteV2Plugin, V2BvhCache, V2MeshOverrideState, V2ServerConfig, V2ServerState, V2VisualMeta,
    XRAY_GUI_OVERLAY_LAYER, XRAY_WORLD_OVERLAY_LAYER, all_render_layers,
    bevy_camera_transform_to_gz_pose, camera_uv_to_gz_ray, collect_v2_mesh_snaps, cpu_hit_aabb,
    pose3d_to_gz_pos_rot,
};
use crate::sab_ring;
use crate::scene_sync::{SceneSyncState, spawn_world_root_system};
use crate::sun_shadows::{SunShadowSettings, sun_shadow_system};
use crate::web_transport::WebAssetQueue;

// ============================================================================
// Shared JS <-> Bevy ECS Bridge
// ============================================================================

#[derive(Clone, Debug)]
enum WebCmd {
    SetQualityTier(String),
    SetFeature { mask: u32, values: u32 },
    SetExposureEv(f32),
    SetIblIntensity(f32),
    SetEnvMap(String),
    ResetDefaults,
    SetCameraPose {
        pos_gz: Vec3,
        quat_gz: Quat,
    },
    OrbitPanZoom {
        mode: u32,
        dx: f32,
        dy: f32,
    },
    ResetCamera,
    SetSelectedEntity(Option<u64>),
    SetForceArrow {
        visible: bool,
        start_gz: Vec3,
        end_gz: Vec3,
    },
    SetTransformGizmo {
        mode: u32,
        visible: bool,
        pos_gz: Vec3,
        quat_gz: Quat,
        scale: f32,
        active_axis: u32,
    },
    ReattachSab,
}

#[derive(Clone)]
struct WebPickSnapshot {
    cam_pose: Pose3d,
    hfov_rad: f64,
    width: u32,
    height: u32,
    bvh: Arc<V2BvhCache>,
    entries: Vec<SceneMetaEntry>,
    visual_to_entity: HashMap<u64, u64>,
}

impl Default for WebPickSnapshot {
    fn default() -> Self {
        Self {
            cam_pose: Pose3d::default(),
            hfov_rad: 1.0472,
            width: 1280,
            height: 720,
            bvh: Arc::new(V2BvhCache::default()),
            entries: Vec::new(),
            visual_to_entity: HashMap::new(),
        }
    }
}

struct WebSharedBridge {
    cmds: Vec<WebCmd>,
    settings_json: String,
    stats_json: String,
    sensor_stats_json: String,
    entities_json: String,
    camera_pose_json: String,
    pick: WebPickSnapshot,
}

impl Default for WebSharedBridge {
    fn default() -> Self {
        let supported = FEATURE_ALL_BEVY;
        Self {
            cmds: Vec::new(),
            settings_json: format!(
                "{{\"backend\":\"Bevy 0.20 WebGPU\",\"tier\":\"high\",\"tier_code\":2,\"feature_flags\":0,\"supported_features\":{supported},\"exposure_ev\":11.0,\"ibl_intensity\":350.0,\"env_map_url\":\"\",\"gi_enabled\":false,\"gi_bake_ms\":0.0}}"
            ),
            stats_json: "{\"fps\":0.0,\"frame_ms\":0.0,\"visual_count\":0,\"mesh_count\":0,\"light_count\":0,\"node_count\":0,\"ws_connected\":false,\"backend\":\"Bevy 0.20 WebGPU\",\"tier\":\"high\",\"width\":1280,\"height\":720,\"deltas_received\":0}".to_string(),
            sensor_stats_json: "{\"sensor_count\":0,\"sensor_frames\":0,\"last_batch_seq\":0,\"sab_mode\":false,\"sab_sensor_pool_ready\":false}".to_string(),
            entities_json: "[]".to_string(),
            camera_pose_json: "{\"pos\":[3.5,-3.8,2.4],\"quat\":[0.0,0.0,0.0,1.0],\"hfov_rad\":1.0472,\"aspect\":1.7778,\"width\":1280,\"height\":720}".to_string(),
            pick: WebPickSnapshot::default(),
        }
    }
}

static WEB_BRIDGE: OnceLock<Arc<Mutex<WebSharedBridge>>> = OnceLock::new();
static APP_STARTED: OnceLock<()> = OnceLock::new();

thread_local! {
    static WINIT_WAKE_PROXY: RefCell<Option<EventLoopProxy<WinitUserEvent>>> = const { RefCell::new(None) };
}

fn wake_event_loop() {
    WINIT_WAKE_PROXY.with(|cell| {
        if let Some(proxy) = cell.borrow().as_ref() {
            let _ = proxy.send_event(WinitUserEvent::WakeUp);
        }
    });
}

fn bridge() -> Arc<Mutex<WebSharedBridge>> {
    WEB_BRIDGE
        .get_or_init(|| Arc::new(Mutex::new(WebSharedBridge::default())))
        .clone()
}

fn push_cmd(cmd: WebCmd) {
    if let Ok(mut g) = bridge().lock() {
        g.cmds.push(cmd);
    }
    wake_event_loop();
}

// ============================================================================
// JSON Formatting Helpers (zero serde bloat in Wasm binary!)
// ============================================================================

fn json_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                use std::fmt::Write;
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

#[inline]
fn clean_f32(v: f32) -> f32 {
    if v.is_finite() { v } else { 0.0 }
}

#[inline]
fn clean_f64(v: f64) -> f64 {
    if v.is_finite() { v } else { 0.0 }
}

fn format_ray_pick_json(rep: Option<&RayPickReply>) -> String {
    match rep {
        Some(r) if r.hit != 0 => format!(
            "{{\"hit\":true,\"entity_id\":{},\"visual_id\":{},\"name\":{},\"hit_pos\":[{:.6},{:.6},{:.6}],\"hit_normal\":[{:.6},{:.6},{:.6}],\"distance\":{:.6}}}",
            r.entity_id,
            r.visual_id,
            json_escape(&r.visual_name),
            clean_f64(r.hit_pos[0]),
            clean_f64(r.hit_pos[1]),
            clean_f64(r.hit_pos[2]),
            clean_f64(r.hit_normal[0]),
            clean_f64(r.hit_normal[1]),
            clean_f64(r.hit_normal[2]),
            clean_f64(r.distance),
        ),
        _ => "{\"hit\":false,\"entity_id\":0,\"visual_id\":0,\"name\":\"\",\"hit_pos\":[0,0,0],\"hit_normal\":[0,0,1],\"distance\":0}".to_string(),
    }
}

fn format_camera_pose_json(pose: &Pose3d, hfov_rad: f64, width: u32, height: u32) -> String {
    let w = width.max(1);
    let h = height.max(1);
    let aspect = (w as f64) / (h as f64);
    format!(
        "{{\"pos\":[{:.6},{:.6},{:.6}],\"quat\":[{:.6},{:.6},{:.6},{:.6}],\"hfov_rad\":{:.6},\"aspect\":{:.6},\"width\":{},\"height\":{}}}",
        clean_f64(pose.px),
        clean_f64(pose.py),
        clean_f64(pose.pz),
        clean_f64(pose.qx),
        clean_f64(pose.qy),
        clean_f64(pose.qz),
        clean_f64(pose.qw),
        clean_f64(hfov_rad),
        clean_f64(aspect),
        w,
        h,
    )
}

fn format_scene_entities_json(entries: &[SceneMetaEntry]) -> String {
    use std::fmt::Write;
    let mut out = String::with_capacity(entries.len() * 160 + 2);
    out.push('[');
    let mut first = true;
    for e in entries {
        if e.is_light {
            continue;
        }
        if !first {
            out.push(',');
        }
        first = false;
        let _ = write!(
            out,
            "{{\"entity_id\":{},\"visual_id\":{},\"node_id\":{},\"parent_id\":{},\"name\":{},\"is_visual\":{},\"world_pose\":[{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6}],\"aabb_min\":[{:.6},{:.6},{:.6}],\"aabb_max\":[{:.6},{:.6},{:.6}]}}",
            e.entity_id,
            e.visual_id,
            e.visual_id,
            e.parent_id,
            json_escape(&e.name),
            e.is_visual,
            clean_f64(e.world_pose.px),
            clean_f64(e.world_pose.py),
            clean_f64(e.world_pose.pz),
            clean_f64(e.world_pose.qx),
            clean_f64(e.world_pose.qy),
            clean_f64(e.world_pose.qz),
            clean_f64(e.world_pose.qw),
            clean_f64(e.aabb_min.x),
            clean_f64(e.aabb_min.y),
            clean_f64(e.aabb_min.z),
            clean_f64(e.aabb_max.x),
            clean_f64(e.aabb_max.y),
            clean_f64(e.aabb_max.z),
        );
    }
    out.push(']');
    out
}

// ============================================================================
// ECS Resources & Overlay Components
// ============================================================================

#[derive(Resource)]
struct WebStartupConfig {
    env_map_url: String,
}

/// Dedicated Bevy `RenderLayers` index (`32`, strictly outside Gazebo's 32-bit visibility
/// mask `0..31`) used exclusively for X-ray browser overlays (transform gizmo, selection AABB,
/// force arrow). Invisible to every RGB/Depth/RGB-D sensor camera and `MainViewportCamera`,
/// rendered on top of the main pass by `WebOverlayCamera`.
const WEB_XRAY_OVERLAY_LAYER: usize = 32;

/// Dedicated non-HDR X-ray overlay camera (`order = 1`, `ClearColorConfig::None`) that
/// renders X-ray transform gizmos, selection AABBs, and force arrows cleanly on top of all
/// 3D world geometry with fresh depth sorting and exact vibrant sRGB UI colors.
#[derive(Component)]
struct WebOverlayCamera;

/// Adaptive 60 FPS ProMotion cap + `document.hidden` / paused-scene power saver.
///
/// - Active (playing, camera motion, GI baking, loading, or TAA convergence): caps at
///   ~60 FPS (`16.667 ms` reactive interval), halving 120 Hz ProMotion GPU/CPU power.
/// - Paused & TAA converged: disables `MainViewportCamera` (`0` WebGPU draw passes; browser
///   preserves the last presented WebGPU canvas frame) and polls SAB/commands at ~15 Hz
///   (`66 ms`), waking in 0 ms on any JS command via `EventLoopProxy::WakeUp`.
/// - Tab hidden (`document.hidden == true`): disables `MainViewportCamera` and drops to 4 Hz
///   (`250 ms`), waking immediately on `visibilitychange`.
#[derive(Resource)]
struct WasmFramePacer {
    keep_awake_frames: u32,
    sensor_awake_ticks: u32,
    cmd_this_frame: bool,
    last_deltas: u64,
    last_sensor_frames: u64,
    last_gi_gen: u64,
    last_selected: Option<u64>,
    last_mode: u8, // 0 = active 60Hz, 1 = sensor-only 50Hz, 2 = idle paused 15Hz, 3 = tab hidden 4Hz
    was_hidden: bool,
}

impl Default for WasmFramePacer {
    fn default() -> Self {
        Self {
            keep_awake_frames: 90,
            sensor_awake_ticks: 0,
            cmd_this_frame: true,
            last_deltas: 0,
            last_sensor_frames: 0,
            last_gi_gen: 0,
            last_selected: None,
            last_mode: 0,
            was_hidden: false,
        }
    }
}

fn capture_winit_wake_proxy_system(proxy: Res<EventLoopProxyWrapper>) {
    let cloned = (**proxy).clone();
    WINIT_WAKE_PROXY.with(|cell| {
        *cell.borrow_mut() = Some(cloned);
    });
    if let Some(doc) = web_sys::window().and_then(|w| w.document()) {
        let cb = wasm_bindgen::closure::Closure::<dyn FnMut()>::new(move || {
            wake_event_loop();
        });
        let _ = doc.add_event_listener_with_callback(
            "visibilitychange",
            cb.as_ref().unchecked_ref(),
        );
        cb.forget();
    }
}

#[derive(Resource)]
struct WebOverlayState {
    selected_entity_id: Option<u64>,
    selection_entity: Option<Entity>,
    selection_mesh: Option<Handle<Mesh>>,
    force_visible: bool,
    force_start_gz: Vec3,
    force_end_gz: Vec3,
    force_shaft_entity: Option<Entity>,
    force_head_entity: Option<Entity>,
    gizmo_mode: u32,
    gizmo_visible: bool,
    gizmo_pos_gz: Vec3,
    gizmo_quat_gz: Quat,
    gizmo_scale: f32,
    gizmo_active_axis: u32,
    gizmo_shaft_entities: [Option<Entity>; 3],
    gizmo_head_entities: [Option<Entity>; 3],
    gizmo_ring_entities: [Option<Entity>; 3],
    gizmo_center_entity: Option<Entity>,
    gizmo_axis_mats: [Option<Handle<StandardMaterial>>; 3],
    gizmo_center_mat: Option<Handle<StandardMaterial>>,
    gizmo_active_mat: Option<Handle<StandardMaterial>>,
    cached_entries: Vec<SceneMetaEntry>,
    cached_bvh_ver: u64,
    cached_meta_geom_ver: u64,
    cached_meta_mesh_count: usize,
    meta_refresh_countdown: u32,
    geom_refresh_cooldown: u32,
    last_frame_at: Instant,
    ema_frame_ms: f32,
}

impl Default for WebOverlayState {
    fn default() -> Self {
        Self {
            selected_entity_id: None,
            selection_entity: None,
            selection_mesh: None,
            force_visible: false,
            force_start_gz: Vec3::ZERO,
            force_end_gz: Vec3::ZERO,
            force_shaft_entity: None,
            force_head_entity: None,
            gizmo_mode: 0,
            gizmo_visible: false,
            gizmo_pos_gz: Vec3::ZERO,
            gizmo_quat_gz: Quat::IDENTITY,
            gizmo_scale: 1.0,
            gizmo_active_axis: 0,
            gizmo_shaft_entities: [None; 3],
            gizmo_head_entities: [None; 3],
            gizmo_ring_entities: [None; 3],
            gizmo_center_entity: None,
            gizmo_axis_mats: [None, None, None],
            gizmo_center_mat: None,
            gizmo_active_mat: None,
            cached_entries: Vec::new(),
            cached_bvh_ver: 0,
            cached_meta_geom_ver: u64::MAX,
            cached_meta_mesh_count: usize::MAX,
            meta_refresh_countdown: 0,
            geom_refresh_cooldown: 0,
            last_frame_at: Instant::now(),
            ema_frame_ms: 16.6,
        }
    }
}

fn build_aabb_wireframe_mesh(min_gz: Vec3, max_gz: Vec3) -> Mesh {
    let pad = Vec3::splat(0.008);
    let mn = min_gz - pad;
    let mx = max_gz + pad;
    let c = [
        gz_to_bevy_dir(Vec3::new(mn.x, mn.y, mn.z)),
        gz_to_bevy_dir(Vec3::new(mx.x, mn.y, mn.z)),
        gz_to_bevy_dir(Vec3::new(mx.x, mx.y, mn.z)),
        gz_to_bevy_dir(Vec3::new(mn.x, mx.y, mn.z)),
        gz_to_bevy_dir(Vec3::new(mn.x, mn.y, mx.z)),
        gz_to_bevy_dir(Vec3::new(mx.x, mn.y, mx.z)),
        gz_to_bevy_dir(Vec3::new(mx.x, mx.y, mx.z)),
        gz_to_bevy_dir(Vec3::new(mn.x, mx.y, mx.z)),
    ];
    let edges: [(usize, usize); 12] = [
        (0, 1), (1, 2), (2, 3), (3, 0),
        (4, 5), (5, 6), (6, 7), (7, 4),
        (0, 4), (1, 5), (2, 6), (3, 7),
    ];
    // WebGPU requires `depthBias == 0` on LineList/LineStrip topologies; render the
    // 12 wireframe edges as thin 4-sided TriangleList prisms so crisp X-ray depth_bias
    // is 100% WebGPU-legal and clearly visible on HiDPI displays.
    let diag = (mx - mn).length();
    let half_w = (diag * 0.0045).clamp(0.004, 0.02);
    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(12 * 24);
    let mut normals: Vec<[f32; 3]> = Vec::with_capacity(12 * 24);

    for (ia, ib) in edges {
        let a = c[ia];
        let b = c[ib];
        let d = b - a;
        let len = d.length();
        if len < 1e-6 {
            continue;
        }
        let dir = d / len;
        let ref_up = if dir.y.abs() < 0.9 { Vec3::Y } else { Vec3::X };
        let u = dir.cross(ref_up).normalize() * half_w;
        let v = dir.cross(u).normalize() * half_w;
        // Extend ends slightly by half_w so corners join cleanly
        let a0 = a - dir * half_w;
        let b0 = b + dir * half_w;

        let ring_a = [a0 - u - v, a0 + u - v, a0 + u + v, a0 - u + v];
        let ring_b = [b0 - u - v, b0 + u - v, b0 + u + v, b0 - u + v];
        let face_n = [
            (-v).normalize_or(Vec3::Y),
            u.normalize_or(Vec3::X),
            v.normalize_or(Vec3::Y),
            (-u).normalize_or(Vec3::X),
        ];

        for side in 0..4 {
            let next = (side + 1) % 4;
            let p0 = ring_a[side].to_array();
            let p1 = ring_a[next].to_array();
            let p2 = ring_b[next].to_array();
            let p3 = ring_b[side].to_array();
            let n = face_n[side].to_array();
            positions.extend_from_slice(&[p0, p1, p2, p0, p2, p3]);
            normals.extend_from_slice(&[n, n, n, n, n, n]);
        }
    }

    if positions.is_empty() {
        positions.extend_from_slice(&[[0.0, 0.0, 0.0]; 3]);
        normals.extend_from_slice(&[[0.0, 1.0, 0.0]; 3]);
    }
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        bevy::asset::RenderAssetUsages::default(),
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh
}

/// Build a smooth unit-radius TriangleList torus ring lying in the local XZ plane
/// (normal axis `+Y`) so X-ray `depth_bias` is 100% WebGPU-legal on all adapters.
fn build_gizmo_ring_mesh(major_r: f32, tube_r: f32, major_segs: usize, tube_segs: usize) -> Mesh {
    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(major_segs * tube_segs);
    let mut normals: Vec<[f32; 3]> = Vec::with_capacity(major_segs * tube_segs);
    let mut indices: Vec<u32> = Vec::with_capacity(major_segs * tube_segs * 6);

    for i in 0..major_segs {
        let theta = std::f32::consts::TAU * (i as f32) / (major_segs as f32);
        let (st, ct) = theta.sin_cos();
        let rad = Vec3::new(ct, 0.0, st);
        let center = rad * major_r;
        for j in 0..tube_segs {
            let phi = std::f32::consts::TAU * (j as f32) / (tube_segs as f32);
            let (sp, cp) = phi.sin_cos();
            let n = (rad * cp + Vec3::Y * sp).normalize();
            let p = center + n * tube_r;
            positions.push(p.to_array());
            normals.push(n.to_array());
        }
    }

    for i in 0..major_segs {
        let i_next = (i + 1) % major_segs;
        for j in 0..tube_segs {
            let j_next = (j + 1) % tube_segs;
            let a = (i * tube_segs + j) as u32;
            let b = (i_next * tube_segs + j) as u32;
            let c = (i_next * tube_segs + j_next) as u32;
            let d = (i * tube_segs + j_next) as u32;
            indices.extend_from_slice(&[a, b, c, a, c, d]);
        }
    }

    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        bevy::asset::RenderAssetUsages::default(),
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_indices(bevy::mesh::Indices::U32(indices));
    mesh
}

fn spawn_web_viewport_camera_system(
    mut commands: Commands,
    orbit: Res<OrbitCameraState>,
    startup_cfg: Res<WebStartupConfig>,
    mut quality: ResMut<QualityState>,
    mut images: ResMut<Assets<Image>>,
    mut web_assets: ResMut<WebAssetQueue>,
) {
    // Provide immediate studio IBL on frame 1 so PBR surfaces look great even before any HDRI finishes fetching.
    if quality.env_map_cubemap.is_none() && quality.env_map_override != EnvMapOverride::Disabled {
        let studio = synthesize_studio_environment([0.4, 0.4, 0.4, 1.0], [0.2, 0.2, 0.2, 1.0], 128);
        quality.env_map_cubemap = Some(images.add(studio));
        quality.env_map_is_default = true;
        quality.env_map_dirty = true;
    }

    let env_url = startup_cfg.env_map_url.trim();
    if !env_url.is_empty()
        && !env_url.eq_ignore_ascii_case("none")
        && !env_url.eq_ignore_ascii_case("off")
    {
        quality.env_map_override = EnvMapOverride::Path(env_url.to_string());
        web_assets.request_hdr_bytes(env_url, true);
    } else if env_url.eq_ignore_ascii_case("none") || env_url.eq_ignore_ascii_case("off") {
        quality.env_map_override = EnvMapOverride::Disabled;
    }
    quality.dirty = true;

    let tf = orbit.compute_transform();
    let aspect = 16.0f32 / 9.0f32;
    let vfov = 2.0 * ((orbit.hfov_rad * 0.5).tan() / aspect).atan();

    let proj = Projection::Perspective(PerspectiveProjection {
        fov: vfov.clamp(0.05, 3.0),
        aspect_ratio: aspect,
        near: 0.05,
        far: 1000.0,
        ..default()
    });

    // Main viewport renders Gazebo layers 0..31 (world + depth-tested Layer 1 markers/beacons).
    commands.spawn((
        MainViewportCamera,
        ShadowLodOrigin,
        Camera3d::default(),
        bevy::light::cluster::ClusterConfig::Single,
        Camera {
            order: 0,
            is_active: true,
            ..default()
        },
        Hdr,
        Exposure {
            ev100: quality.exposure_ev,
        },
        Tonemapping::AgX,
        Msaa::Off,
        proj.clone(),
        tf,
        all_render_layers(),
    ));

    // Dedicated Layer-32 X-ray overlay camera (activated only when overlays are visible).
    // Clears its own main_texture to transparent (Color::NONE) every frame so prior frames
    // never accumulate, and alpha-blends onto the swapchain over MainViewportCamera's output.
    commands.spawn((
        WebOverlayCamera,
        Camera3d::default(),
        bevy::light::cluster::ClusterConfig::Single,
        Camera {
            order: 1,
            is_active: false,
            clear_color: ClearColorConfig::Custom(Color::NONE),
            output_mode: CameraOutputMode::Write {
                blend_state: Some(BlendState::ALPHA_BLENDING),
                clear_color: ClearColorConfig::None,
            },
            ..default()
        },
        Tonemapping::None,
        Msaa::Off,
        proj,
        tf,
        bevy::camera::visibility::RenderLayers::layer(XRAY_GUI_OVERLAY_LAYER)
            .with(XRAY_WORLD_OVERLAY_LAYER),
    ));
}

fn spawn_web_overlays_system(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut overlay: ResMut<WebOverlayState>,
) {
    // Isolate all browser X-ray UI overlays (selection AABB, force arrow, transform gizmo)
    // onto dedicated Layer 32 (`WEB_XRAY_OVERLAY_LAYER`), rendered X-ray on top of the viewport
    // by `WebOverlayCamera` and 100% invisible to every RGB/Depth/RGB-D/Lidar sensor camera.
    let layers = bevy::camera::visibility::RenderLayers::layer(WEB_XRAY_OVERLAY_LAYER);

    // 1. Selection AABB wireframe (bright cyan X-ray thin TriangleList edge prisms)
    let sel_mesh = meshes.add(build_aabb_wireframe_mesh(Vec3::ZERO, Vec3::ZERO));
    let sel_mat = materials.add(StandardMaterial {
        base_color: Color::srgba(0.22, 0.92, 1.0, 0.95),
        unlit: true,
        alpha_mode: AlphaMode::Blend,
        double_sided: true,
        cull_mode: None,
        ..default()
    });
    let sel_ent = commands
        .spawn((
            Mesh3d(sel_mesh.clone()),
            MeshMaterial3d(sel_mat),
            Transform::IDENTITY,
            Visibility::Hidden,
            NotShadowCaster,
            NotShadowReceiver,
            layers.clone(),
        ))
        .id();
    overlay.selection_entity = Some(sel_ent);
    overlay.selection_mesh = Some(sel_mesh);

    // 2. Translucent red X-ray force arrow (shaft cylinder + arrowhead cone)
    let arrow_mat = materials.add(StandardMaterial {
        base_color: Color::srgba(1.0, 0.14, 0.14, 0.72),
        unlit: true,
        alpha_mode: AlphaMode::Blend,
        double_sided: true,
        cull_mode: None,
        ..default()
    });
    let shaft_mesh = meshes.add(Cylinder::new(1.0, 1.0));
    let head_mesh = meshes.add(Cone::new(1.0, 1.0));
    let shaft_ent = commands
        .spawn((
            Mesh3d(shaft_mesh.clone()),
            MeshMaterial3d(arrow_mat.clone()),
            Transform::IDENTITY,
            Visibility::Hidden,
            NotShadowCaster,
            NotShadowReceiver,
            layers.clone(),
        ))
        .id();
    let head_ent = commands
        .spawn((
            Mesh3d(head_mesh.clone()),
            MeshMaterial3d(arrow_mat),
            Transform::IDENTITY,
            Visibility::Hidden,
            NotShadowCaster,
            NotShadowReceiver,
            layers.clone(),
        ))
        .id();
    overlay.force_shaft_entity = Some(shaft_ent);
    overlay.force_head_entity = Some(head_ent);

    // 3. 3D X-Ray Transform Gizmo (Translate RGB arrows + Rotate RGB rings + center handle)
    // Strictly on Layer 32 (`WEB_XRAY_OVERLAY_LAYER`), NotShadowCaster/Receiver, no V2VisualMeta
    // -> 100% excluded from RGB, Depth, and 3D Lidar sensors and BVH picking!
    let make_gizmo_mat = |mats: &mut ResMut<Assets<StandardMaterial>>, r: f32, g: f32, b: f32, bias: f32| {
        mats.add(StandardMaterial {
            base_color: Color::srgb(r, g, b),
            unlit: true,
            alpha_mode: AlphaMode::Opaque,
            depth_bias: bias,
            double_sided: true,
            cull_mode: None,
            ..default()
        })
    };
    let mat_x = make_gizmo_mat(&mut materials, 0.96, 0.26, 0.26, 0.0);
    let mat_y = make_gizmo_mat(&mut materials, 0.22, 0.85, 0.34, 0.0);
    let mat_z = make_gizmo_mat(&mut materials, 0.20, 0.56, 1.0, 0.0);
    let mat_center = make_gizmo_mat(&mut materials, 0.96, 0.97, 1.0, 10.0);
    // Bright yellow #FFD43B active-axis highlight (small depth bias so active axis wins intersections)
    let mat_active = make_gizmo_mat(&mut materials, 1.0, 0.831, 0.231, 50.0);
    let axis_mats = [mat_x, mat_y, mat_z];

    let ring_mesh = meshes.add(build_gizmo_ring_mesh(1.0, 0.032, 64, 10));
    let center_mesh = meshes.add(Sphere::new(1.0));

    for k in 0..3 {
        let s_ent = commands
            .spawn((
                Mesh3d(shaft_mesh.clone()),
                MeshMaterial3d(axis_mats[k].clone()),
                Transform::IDENTITY,
                Visibility::Hidden,
                NotShadowCaster,
                NotShadowReceiver,
                layers.clone(),
            ))
            .id();
        let h_ent = commands
            .spawn((
                Mesh3d(head_mesh.clone()),
                MeshMaterial3d(axis_mats[k].clone()),
                Transform::IDENTITY,
                Visibility::Hidden,
                NotShadowCaster,
                NotShadowReceiver,
                layers.clone(),
            ))
            .id();
        let r_ent = commands
            .spawn((
                Mesh3d(ring_mesh.clone()),
                MeshMaterial3d(axis_mats[k].clone()),
                Transform::IDENTITY,
                Visibility::Hidden,
                NotShadowCaster,
                NotShadowReceiver,
                layers.clone(),
            ))
            .id();
        overlay.gizmo_shaft_entities[k] = Some(s_ent);
        overlay.gizmo_head_entities[k] = Some(h_ent);
        overlay.gizmo_ring_entities[k] = Some(r_ent);
        overlay.gizmo_axis_mats[k] = Some(axis_mats[k].clone());
    }
    let center_ent = commands
        .spawn((
            Mesh3d(center_mesh),
            MeshMaterial3d(mat_center.clone()),
            Transform::IDENTITY,
            Visibility::Hidden,
            NotShadowCaster,
            NotShadowReceiver,
            layers,
        ))
        .id();
    overlay.gizmo_center_entity = Some(center_ent);
    overlay.gizmo_center_mat = Some(mat_center);
    overlay.gizmo_active_mat = Some(mat_active);
}

#[allow(clippy::too_many_arguments)]
fn web_bridge_input_system(
    mut commands: Commands,
    mut state: ResMut<V2ServerState>,
    mut sync: ResMut<SceneSyncState>,
    mut quality: ResMut<QualityState>,
    mut gi: ResMut<GiBakeState>,
    mut web_gi: ResMut<WebGiVolumeState>,
    mut pacer: ResMut<WasmFramePacer>,
    mut images: ResMut<Assets<Image>>,
    mut web_assets: ResMut<WebAssetQueue>,
    mut orbit: ResMut<OrbitCameraState>,
    mut overlay: ResMut<WebOverlayState>,
    mut cam_q: Query<
        (&mut Transform, &mut Projection, Option<&mut TemporalAntiAliasing>),
        (With<MainViewportCamera>, Without<WebOverlayCamera>),
    >,
    mut overlay_cam_q: Query<
        (&mut Transform, &mut Projection),
        (With<WebOverlayCamera>, Without<MainViewportCamera>),
    >,
    win_q: Query<&Window, With<PrimaryWindow>>,
) {
    let cmds: Vec<WebCmd> = if let Ok(mut g) = bridge().lock() {
        std::mem::take(&mut g.cmds)
    } else {
        Vec::new()
    };

    pacer.cmd_this_frame = !cmds.is_empty() || orbit.dirty;
    let mut reset_taa_history = false;
    for cmd in cmds {
        match cmd {
            WebCmd::SetQualityTier(tier_str) => {
                if let Some(tier) = QualityTier::parse(&tier_str) {
                    let req = RendererSettingsRequest {
                        op: RENDERER_OP_SET_TIER,
                        quality_tier: tier.to_wire_code() as u8,
                        ..Default::default()
                    };
                    let _ = state.apply_renderer_settings_req(&req, &mut quality, &mut gi, &mut images);
                    if !gi.enabled {
                        web_gi.clear();
                    }
                }
            }
            WebCmd::SetFeature { mask, values } => {
                let req = RendererSettingsRequest {
                    op: RENDERER_OP_SET_FEATURES,
                    feature_mask: mask,
                    feature_values: values,
                    ..Default::default()
                };
                let _ = state.apply_renderer_settings_req(&req, &mut quality, &mut gi, &mut images);
                if !gi.enabled {
                    web_gi.clear();
                }
            }
            WebCmd::SetExposureEv(ev) => {
                let req = RendererSettingsRequest {
                    op: RENDERER_OP_SET_FEATURES,
                    has_exposure_ev: 1,
                    exposure_ev: ev,
                    ..Default::default()
                };
                let _ = state.apply_renderer_settings_req(&req, &mut quality, &mut gi, &mut images);
            }
            WebCmd::SetIblIntensity(lux) => {
                let req = RendererSettingsRequest {
                    op: RENDERER_OP_SET_FEATURES,
                    has_ibl_intensity: 1,
                    ibl_intensity: lux,
                    ..Default::default()
                };
                let _ = state.apply_renderer_settings_req(&req, &mut quality, &mut gi, &mut images);
            }
            WebCmd::SetEnvMap(url) => {
                state.set_web_env_map(&url, &mut quality, &mut images, &mut web_assets);
                gi.invalidate();
                web_gi.clear();
            }
            WebCmd::ResetDefaults => {
                let req = RendererSettingsRequest {
                    op: RENDERER_OP_RESET_DEFAULTS,
                    ..Default::default()
                };
                let _ = state.apply_renderer_settings_req(&req, &mut quality, &mut gi, &mut images);
                if !gi.enabled {
                    web_gi.clear();
                }
            }
            WebCmd::SetCameraPose { pos_gz, quat_gz } => {
                orbit.set_from_gz_pose(pos_gz, quat_gz, None);
                reset_taa_history = true;
            }
            WebCmd::OrbitPanZoom { mode, dx, dy } => {
                orbit.apply_orbit_pan_zoom(mode, dx, dy);
            }
            WebCmd::ResetCamera => {
                orbit.reset();
                reset_taa_history = true;
            }
            WebCmd::SetSelectedEntity(ent_opt) => {
                overlay.selected_entity_id = ent_opt;
            }
            WebCmd::SetForceArrow {
                visible,
                start_gz,
                end_gz,
            } => {
                overlay.force_visible = visible;
                overlay.force_start_gz = start_gz;
                overlay.force_end_gz = end_gz;
            }
            WebCmd::SetTransformGizmo {
                mode,
                visible,
                pos_gz,
                quat_gz,
                scale,
                active_axis,
            } => {
                overlay.gizmo_mode = mode;
                overlay.gizmo_visible = visible && mode != 0;
                overlay.gizmo_pos_gz = pos_gz;
                overlay.gizmo_quat_gz = quat_gz;
                overlay.gizmo_scale = scale.clamp(0.05, 500.0);
                overlay.gizmo_active_axis = active_axis;
            }
            WebCmd::ReattachSab => {
                state.reattach_sab_transport(&mut commands, &mut sync, &mut quality, &mut web_assets);
                gi.invalidate();
                web_gi.clear();
                overlay.selected_entity_id = None;
                overlay.gizmo_visible = false;
                overlay.gizmo_mode = 0;
                overlay.gizmo_active_axis = 0;
                overlay.cached_entries.clear();
                overlay.cached_meta_geom_ver = u64::MAX;
                pacer.keep_awake_frames = 90;
                reset_taa_history = true;
            }
        }
    }

    // Apply OrbitCameraState + live canvas aspect ratio to the primary WebGPU camera
    let (w, h) = win_q
        .single()
        .map(|win| (win.width().max(1.0), win.height().max(1.0)))
        .unwrap_or((1280.0, 720.0));
    let aspect = (w / h).max(0.05);
    if let Ok((mut tf, mut proj, taa_opt)) = cam_q.single_mut() {
        if orbit.dirty {
            *tf = orbit.compute_transform();
            orbit.dirty = false;
        }
        if reset_taa_history {
            if let Some(mut taa) = taa_opt {
                taa.reset = true;
            }
        }
        let vfov = (2.0 * ((orbit.hfov_rad * 0.5).tan() / aspect).atan()).clamp(0.05, 3.0);
        if let Projection::Perspective(ref mut p) = *proj {
            if (p.aspect_ratio - aspect).abs() > 1e-4 || (p.fov - vfov).abs() > 1e-4 {
                p.aspect_ratio = aspect;
                p.fov = vfov;
            }
        }
        if let Ok((mut otf, mut oproj)) = overlay_cam_q.single_mut() {
            if *otf != *tf {
                *otf = *tf;
            }
            if let (Projection::Perspective(mp), Projection::Perspective(op)) = (&*proj, &mut *oproj) {
                if (op.aspect_ratio - mp.aspect_ratio).abs() > 1e-4 || (op.fov - mp.fov).abs() > 1e-4 {
                    op.aspect_ratio = mp.aspect_ratio;
                    op.fov = mp.fov;
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn update_web_overlays_system(
    overlay: Res<WebOverlayState>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut overlay_xform_q: Query<
        (
            &mut Transform,
            &mut Visibility,
            Option<&mut MeshMaterial3d<StandardMaterial>>,
        ),
        (Without<MainViewportCamera>, Without<WebOverlayCamera>),
    >,
) {
    // 1. Update Selection AABB Wireframe overlay
    if let (Some(sel_ent), Some(sel_mesh_h)) = (overlay.selection_entity, overlay.selection_mesh.clone()) {
        let mut bounds: Option<(Vec3, Vec3)> = None;
        if let Some(sel_id) = overlay.selected_entity_id {
            let mut mn = Vec3::splat(f32::INFINITY);
            let mut mx = Vec3::splat(f32::NEG_INFINITY);
            let mut found = false;
            for e in &overlay.cached_entries {
                if e.entity_id == sel_id || (sel_id != 0 && e.visual_id == sel_id) {
                    let bmin = Vec3::new(e.aabb_min.x as f32, e.aabb_min.y as f32, e.aabb_min.z as f32);
                    let bmax = Vec3::new(e.aabb_max.x as f32, e.aabb_max.y as f32, e.aabb_max.z as f32);
                    if (bmax - bmin).length_squared() > 1e-8 && bmin.is_finite() && bmax.is_finite() {
                        mn = mn.min(bmin);
                        mx = mx.max(bmax);
                        found = true;
                    }
                }
            }
            if found {
                bounds = Some((mn, mx));
            }
        }
        if let Some((bmin, bmax)) = bounds {
            if let Some(mut mesh_asset) = meshes.get_mut(&sel_mesh_h) {
                *mesh_asset = build_aabb_wireframe_mesh(bmin, bmax);
            }
            if let Ok((_, mut vis, _)) = overlay_xform_q.get_mut(sel_ent) {
                *vis = Visibility::Visible;
            }
        } else if let Ok((_, mut vis, _)) = overlay_xform_q.get_mut(sel_ent) {
            *vis = Visibility::Hidden;
        }
    }

    // 2. Update Translucent Red X-Ray Force Arrow overlay
    if let (Some(shaft_ent), Some(head_ent)) = (overlay.force_shaft_entity, overlay.force_head_entity) {
        let start_b = gz_to_bevy_dir(overlay.force_start_gz);
        let end_b = gz_to_bevy_dir(overlay.force_end_gz);
        let delta = end_b - start_b;
        let len = delta.length();
        if overlay.force_visible && len > 1e-4 && len.is_finite() {
            let dir = delta / len;
            let rot = Quat::from_rotation_arc(Vec3::Y, dir);
            let head_len = (len * 0.25).clamp(0.06, 0.35).min(len * 0.6);
            let shaft_len = (len - head_len).max(0.001);
            let shaft_r = (len * 0.024).clamp(0.012, 0.05);
            let head_r = shaft_r * 2.4;

            if let Ok((mut stf, mut svis, _)) = overlay_xform_q.get_mut(shaft_ent) {
                stf.translation = start_b + dir * (shaft_len * 0.5);
                stf.rotation = rot;
                stf.scale = Vec3::new(shaft_r, shaft_len, shaft_r);
                *svis = Visibility::Visible;
            }
            if let Ok((mut htf, mut hvis, _)) = overlay_xform_q.get_mut(head_ent) {
                htf.translation = start_b + dir * (shaft_len + head_len * 0.5);
                htf.rotation = rot;
                htf.scale = Vec3::new(head_r, head_len, head_r);
                *hvis = Visibility::Visible;
            }
        } else {
            if let Ok((_, mut svis, _)) = overlay_xform_q.get_mut(shaft_ent) {
                *svis = Visibility::Hidden;
            }
            if let Ok((_, mut hvis, _)) = overlay_xform_q.get_mut(head_ent) {
                *hvis = Visibility::Hidden;
            }
        }
    }

    // 3. Update 3D X-Ray Transform Gizmo (mode 1 = Translate RGB arrows, mode 2 = Rotate RGB rings)
    {
        let show_translate = overlay.gizmo_visible && overlay.gizmo_mode == 1;
        let show_rotate = overlay.gizmo_visible && overlay.gizmo_mode == 2;
        let show_any = show_translate || show_rotate;
        let r_gz_to_bevy = Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2);
        let origin_b = r_gz_to_bevy * overlay.gizmo_pos_gz;
        let q_gz = if overlay.gizmo_quat_gz.length_squared() > 1e-8 && overlay.gizmo_quat_gz.is_finite() {
            overlay.gizmo_quat_gz.normalize()
        } else {
            Quat::IDENTITY
        };
        let rot_b = (r_gz_to_bevy * q_gz).normalize();
        let sc = overlay.gizmo_scale.clamp(0.05, 500.0);
        let local_axes = [Vec3::X, Vec3::Y, Vec3::Z];

        let shaft_len = sc * 0.78;
        let head_len = sc * 0.22;
        let shaft_r = sc * 0.028;
        let head_r = sc * 0.072;

        for k in 0..3 {
            let axis_num = (k as u32) + 1;
            let axis_highlighted = overlay.gizmo_active_axis == axis_num
                || (overlay.gizmo_active_axis == 4 && (show_rotate || k < 2));
            let target_mat = if axis_highlighted {
                overlay.gizmo_active_mat.as_ref()
            } else {
                overlay.gizmo_axis_mats[k].as_ref()
            };
            let dir_b = (rot_b * local_axes[k]).normalize_or(Vec3::Y);
            let q_axis = Quat::from_rotation_arc(Vec3::Y, dir_b);

            if let Some(s_ent) = overlay.gizmo_shaft_entities[k] {
                if let Ok((mut tf, mut vis, mat_opt)) = overlay_xform_q.get_mut(s_ent) {
                    if show_translate {
                        tf.translation = origin_b + dir_b * (shaft_len * 0.5);
                        tf.rotation = q_axis;
                        tf.scale = Vec3::new(shaft_r, shaft_len, shaft_r);
                        *vis = Visibility::Visible;
                        if let (Some(mut m), Some(tm)) = (mat_opt, target_mat) {
                            if m.0.id() != tm.id() {
                                m.0 = tm.clone();
                            }
                        }
                    } else if *vis != Visibility::Hidden {
                        *vis = Visibility::Hidden;
                    }
                }
            }
            if let Some(h_ent) = overlay.gizmo_head_entities[k] {
                if let Ok((mut tf, mut vis, mat_opt)) = overlay_xform_q.get_mut(h_ent) {
                    if show_translate {
                        tf.translation = origin_b + dir_b * (shaft_len + head_len * 0.5);
                        tf.rotation = q_axis;
                        tf.scale = Vec3::new(head_r, head_len, head_r);
                        *vis = Visibility::Visible;
                        if let (Some(mut m), Some(tm)) = (mat_opt, target_mat) {
                            if m.0.id() != tm.id() {
                                m.0 = tm.clone();
                            }
                        }
                    } else if *vis != Visibility::Hidden {
                        *vis = Visibility::Hidden;
                    }
                }
            }
            if let Some(r_ent) = overlay.gizmo_ring_entities[k] {
                if let Ok((mut tf, mut vis, mat_opt)) = overlay_xform_q.get_mut(r_ent) {
                    if show_rotate {
                        tf.translation = origin_b;
                        tf.rotation = q_axis;
                        tf.scale = Vec3::splat(sc);
                        *vis = Visibility::Visible;
                        if let (Some(mut m), Some(tm)) = (mat_opt, target_mat) {
                            if m.0.id() != tm.id() {
                                m.0 = tm.clone();
                            }
                        }
                    } else if *vis != Visibility::Hidden {
                        *vis = Visibility::Hidden;
                    }
                }
            }
        }

        if let Some(c_ent) = overlay.gizmo_center_entity {
            if let Ok((mut tf, mut vis, mat_opt)) = overlay_xform_q.get_mut(c_ent) {
                if show_any {
                    tf.translation = origin_b;
                    tf.rotation = Quat::IDENTITY;
                    tf.scale = Vec3::splat(sc * if show_translate { 0.085 } else { 0.055 });
                    *vis = Visibility::Visible;
                    let target_mat = if overlay.gizmo_active_axis == 4 {
                        overlay.gizmo_active_mat.as_ref()
                    } else {
                        overlay.gizmo_center_mat.as_ref()
                    };
                    if let (Some(mut m), Some(tm)) = (mat_opt, target_mat) {
                        if m.0.id() != tm.id() {
                            m.0 = tm.clone();
                        }
                    }
                } else if *vis != Visibility::Hidden {
                    *vis = Visibility::Hidden;
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn web_bridge_publish_and_overlay_system(
    mut state: ResMut<V2ServerState>,
    sync: Res<SceneSyncState>,
    quality: Res<QualityState>,
    gi: Res<GiBakeState>,
    web_gi: Res<WebGiVolumeState>,
    orbit: Res<OrbitCameraState>,
    mut overlay: ResMut<WebOverlayState>,
    meshes: Res<Assets<Mesh>>,
    win_q: Query<&Window, With<PrimaryWindow>>,
    cam_q: Query<(&Transform, &Camera), With<MainViewportCamera>>,
    mesh_inst_q: Query<(
        &GlobalTransform,
        &Mesh3d,
        Option<&V2VisualMeta>,
        Option<&InheritedVisibility>,
        Option<&V2MeshOverrideState>,
    )>,
) {
    // 1. Frame timing EMA (only accumulate while viewport camera is actively rendering)
    let now = Instant::now();
    let dt_ms = now.duration_since(overlay.last_frame_at).as_secs_f32() * 1000.0;
    overlay.last_frame_at = now;
    let cam_is_active = cam_q.single().map(|(_, c)| c.is_active).unwrap_or(true);
    if cam_is_active && dt_ms > 0.1 && dt_ms < 200.0 {
        overlay.ema_frame_ms = overlay.ema_frame_ms * 0.9 + dt_ms * 0.1;
    }
    let fps = if overlay.ema_frame_ms > 0.05 {
        1000.0 / overlay.ema_frame_ms
    } else {
        60.0
    };

    let (width, height) = win_q
        .single()
        .map(|w| (w.physical_width().max(1), w.physical_height().max(1)))
        .unwrap_or((1280, 720));

    let cam_pose = cam_q
        .single()
        .map(|(tf, _)| bevy_camera_transform_to_gz_pose(tf))
        .unwrap_or_else(|_| bevy_camera_transform_to_gz_pose(&orbit.compute_transform()));
    let cam_pose_json = format_camera_pose_json(&cam_pose, orbit.hfov_rad as f64, width, height);

    // 2. Refresh SceneMeta + two-level SAH BVH when geometry changes or meshes finish streaming.
    // Immediate when mesh count changes, selection wireframe is active, or cache is empty;
    // gently throttled to ~12 Hz during steady-state dynamic motion and ~0.3 Hz while idle.
    let mesh_count = mesh_inst_q.iter().count();
    let geom_changed = overlay.cached_meta_geom_ver != sync.geometry_version;
    let urgent_refresh = overlay.cached_meta_mesh_count != mesh_count
        || overlay.cached_entries.is_empty()
        || (geom_changed && (overlay.selected_entity_id.is_some() || overlay.gizmo_visible));
    let throttled_geom_refresh = geom_changed && overlay.geom_refresh_cooldown == 0;
    let need_meta_refresh = urgent_refresh
        || throttled_geom_refresh
        || overlay.meta_refresh_countdown == 0;

    let mut new_entities_json: Option<String> = None;
    let mut new_bvh_arc: Option<Arc<V2BvhCache>> = None;
    let mut new_visual_to_entity: Option<HashMap<u64, u64>> = None;

    if need_meta_refresh {
        let empty_deltas: HashMap<(String, u64), Mat4> = HashMap::new();
        let meta_reply = state.build_scene_meta_reply(&meshes, &mesh_inst_q, &empty_deltas);
        new_entities_json = Some(format_scene_entities_json(&meta_reply.entries));

        let mut v2e = HashMap::with_capacity(meta_reply.entries.len());
        for e in &meta_reply.entries {
            if e.visual_id != 0 {
                let eid = if e.entity_id != 0 {
                    e.entity_id
                } else {
                    state.resolve_entity_id_for_visual(e.visual_id)
                };
                if eid != 0 {
                    v2e.insert(e.visual_id, eid);
                }
            }
        }
        new_visual_to_entity = Some(v2e);
        overlay.cached_entries = meta_reply.entries;

        let snaps = collect_v2_mesh_snaps(&mesh_inst_q, &empty_deltas);
        let (tlas_ver, maybe_bvh) =
            state.rebuild_and_clone_bvh(sync.geometry_version, &meshes, &snaps);
        if maybe_bvh.is_some() || overlay.cached_bvh_ver != tlas_ver {
            overlay.cached_bvh_ver = tlas_ver;
            new_bvh_arc = maybe_bvh.or_else(|| Some(state.bvh_snapshot()));
        }
        overlay.cached_meta_geom_ver = sync.geometry_version;
        overlay.cached_meta_mesh_count = mesh_count;
        overlay.meta_refresh_countdown = 180;
        overlay.geom_refresh_cooldown = 5;
    } else {
        overlay.meta_refresh_countdown = overlay.meta_refresh_countdown.saturating_sub(1);
        overlay.geom_refresh_cooldown = overlay.geom_refresh_cooldown.saturating_sub(1);
    }

    // 3. Publish JSON snapshots + pick state for synchronous JS getters
    let settings = state.snapshot_renderer_settings(&quality, &gi);
    let env_url = quality
        .env_map_path
        .as_deref()
        .filter(|p| !p.starts_with("__default_studio__"))
        .unwrap_or("");
    let settings_json = format!(
        "{{\"backend\":{},\"tier\":{},\"tier_code\":{},\"feature_flags\":{},\"supported_features\":{},\"exposure_ev\":{:.3},\"ibl_intensity\":{:.1},\"env_map_url\":{},\"gi_enabled\":{},\"gi_bake_ms\":{:.1}}}",
        json_escape(&settings.backend_name),
        json_escape(quality.tier.name()),
        settings.quality_tier,
        settings.enabled_features,
        settings.supported_features,
        clean_f32(settings.exposure_ev),
        clean_f32(settings.ibl_intensity),
        json_escape(env_url),
        gi.enabled,
        clean_f32(web_gi.last_bake_ms),
    );

    let (node_count, light_count, ws_connected, deltas_received) = state.stats_counts();
    let (sensor_count, sensor_frames, last_batch_seq, sab_mode) = state.sensor_stats();
    let visual_count = overlay
        .cached_entries
        .iter()
        .filter(|e| e.is_visual)
        .count();
    let stats_json = format!(
        "{{\"fps\":{:.1},\"frame_ms\":{:.2},\"visual_count\":{},\"mesh_count\":{},\"light_count\":{},\"node_count\":{},\"ws_connected\":{},\"backend\":{},\"tier\":{},\"width\":{},\"height\":{},\"deltas_received\":{}}}",
        clean_f32(fps),
        clean_f32(overlay.ema_frame_ms),
        visual_count,
        mesh_count,
        light_count,
        node_count,
        ws_connected,
        json_escape(&settings.backend_name),
        json_escape(quality.tier.name()),
        width,
        height,
        deltas_received,
    );
    let sensor_stats_json = format!(
        "{{\"sensor_count\":{},\"sensor_frames\":{},\"last_batch_seq\":{},\"sab_mode\":{},\"sab_sensor_pool_ready\":{}}}",
        sensor_count,
        sensor_frames,
        last_batch_seq,
        sab_mode,
        sab_ring::is_sab_sensor_pool_installed(),
    );

    if let Ok(mut g) = bridge().lock() {
        g.settings_json = settings_json;
        g.stats_json = stats_json;
        g.sensor_stats_json = sensor_stats_json;
        g.camera_pose_json = cam_pose_json;
        g.pick.cam_pose = cam_pose;
        g.pick.hfov_rad = orbit.hfov_rad as f64;
        g.pick.width = width;
        g.pick.height = height;
        if let Some(ej) = new_entities_json {
            g.entities_json = ej;
            g.pick.entries = overlay.cached_entries.clone();
        }
        if let Some(v2e) = new_visual_to_entity {
            g.pick.visual_to_entity = v2e;
        }
        if let Some(bvh_arc) = new_bvh_arc {
            g.pick.bvh = bvh_arc;
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn wasm_frame_pacer_system(
    mut pacer: ResMut<WasmFramePacer>,
    mut winit_settings: ResMut<WinitSettings>,
    state: Res<V2ServerState>,
    sync: Res<SceneSyncState>,
    quality: Res<QualityState>,
    gi: Res<GiBakeState>,
    web_gi: Res<WebGiVolumeState>,
    overlay: Res<WebOverlayState>,
    mut win_resized: MessageReader<WindowResized>,
    mut cam_q: Query<&mut Camera, (With<MainViewportCamera>, Without<WebOverlayCamera>)>,
    mut overlay_cam_q: Query<&mut Camera, (With<WebOverlayCamera>, Without<MainViewportCamera>)>,
) {
    let hidden = web_sys::window()
        .and_then(|w| w.document())
        .is_some_and(|d| d.hidden());

    let (_, _, _, deltas_received) = state.stats_counts();
    let (_, sensor_frames, _, _) = state.sensor_stats();
    let resized = win_resized.read().next().is_some();

    let resumed_from_hidden = pacer.was_hidden && !hidden;
    pacer.was_hidden = hidden;

    let viewport_activity = pacer.cmd_this_frame
        || resumed_from_hidden
        || resized
        || deltas_received != pacer.last_deltas
        || web_gi.generation != pacer.last_gi_gen
        || overlay.selected_entity_id != pacer.last_selected
        || overlay.force_visible
        || (overlay.gizmo_visible && overlay.gizmo_active_axis != 0)
        || state.has_pending_viewport_work()
        || gi.is_busy()
        || quality.is_changed()
        || sync.is_changed();

    let sensor_activity = sensor_frames != pacer.last_sensor_frames || state.has_pending_sensors();

    pacer.cmd_this_frame = false;
    pacer.last_deltas = deltas_received;
    pacer.last_sensor_frames = sensor_frames;
    pacer.last_gi_gen = web_gi.generation;
    pacer.last_selected = overlay.selected_entity_id;

    if viewport_activity {
        pacer.keep_awake_frames = pacer.keep_awake_frames.max(36);
    }
    if sensor_activity {
        // Keep SAB polling brisk for ~300 ms without waking fullscreen MainViewportCamera!
        pacer.sensor_awake_ticks = pacer.sensor_awake_ticks.max(15);
    }

    let desired_mode: u8 = if hidden {
        3
    } else if pacer.keep_awake_frames > 0 {
        pacer.keep_awake_frames -= 1;
        0
    } else if pacer.sensor_awake_ticks > 0 {
        pacer.sensor_awake_ticks -= 1;
        1
    } else {
        2
    };

    let want_cam_active = desired_mode == 0;
    if let Ok(mut cam) = cam_q.single_mut() {
        if cam.is_active != want_cam_active {
            cam.is_active = want_cam_active;
        }
    }
    let want_overlay_active = want_cam_active
        && (overlay.selected_entity_id.is_some()
            || overlay.force_visible
            || overlay.gizmo_visible
            || state.has_any_xray_visuals());
    if let Ok(mut ocam) = overlay_cam_q.single_mut() {
        if ocam.is_active != want_overlay_active {
            ocam.is_active = want_overlay_active;
        }
    }

    if pacer.last_mode != desired_mode {
        let wait = match desired_mode {
            0 => Duration::from_micros(16_667), // ~60 FPS cap (eliminates 120 Hz ProMotion waste)
            1 => Duration::from_millis(20),     // 50 Hz sensor-only SAB pump (0 fullscreen passes!)
            2 => Duration::from_millis(66),     // ~15 Hz paused/static poll (0 GPU passes!)
            _ => Duration::from_millis(250),    // 4 Hz hidden tab sleep (0 GPU passes!)
        };
        let mode = UpdateMode::Reactive {
            wait,
            react_to_device_events: false,
            react_to_user_events: true,
            react_to_window_events: false,
        };
        winit_settings.focused_mode = mode;
        winit_settings.unfocused_mode = mode;
        pacer.last_mode = desired_mode;
    }
}

// ============================================================================
// Exported #[wasm_bindgen] Public API (18 W1 functions + Phase W2 SAB exports)
// ============================================================================

fn launch_bevy_v2_app(
    canvas_selector: &str,
    endpoint: &str,
    asset_base_url: &str,
    env_map_url: &str,
    quality_str: &str,
) {
    let initial_tier = QualityTier::parse(quality_str).unwrap_or(QualityTier::High);
    let mut quality = QualityState::default();
    quality.tier = initial_tier;
    quality.flags = initial_tier.default_flags();
    // Driven authoritatively by SDF `<sky>` (`SceneConfigDelta::sky_enabled`) so interior
    // worlds like `warehouse_intralogistics` keep `world_has_sky = false` while outdoor/studio
    // worlds like `damaged_helmet` render the visible HDRI Skybox.
    quality.world_has_sky = false;

    let aniso = initial_tier.anisotropy();
    let mut default_sampler = ImageSamplerDescriptor::linear();
    default_sampler.set_anisotropic_filter(aniso);

    let v2_cfg = V2ServerConfig {
        session: "web".to_string(),
        endpoint: endpoint.to_string(),
        width: 1280,
        height: 720,
        target_fps: 60.0,
        client_timeout_sec: 0.0,
        enable_default_viewport: false,
        screenshot_out: None,
        screenshot_after_frames: 0,
        exit_after_screenshot: false,
        camera_pose_override: None,
        camera_hfov: 1.0472,
        max_frames: 0,
        verbose: false,
        rect_lights: Vec::new(),
    };

    let canvas = if canvas_selector.trim().is_empty() {
        "#bevy-canvas".to_string()
    } else {
        canvas_selector.trim().to_string()
    };

    let default_plugins = DefaultPlugins
        .set(LogPlugin {
            filter: "info,bevy_gltf::loader=warn,wgpu=warn".into(),
            ..default()
        })
        .set(WebAssetPlugin {
            silence_startup_warning: true,
        })
        .set(AssetPlugin {
            meta_check: AssetMetaCheck::Never,
            ..default()
        })
        .set(ImagePlugin {
            default_sampler: default_sampler.clone(),
        })
        .set(GltfPlugin {
            default_sampler,
            ..default()
        })
        .set(WindowPlugin {
            primary_window: Some(Window {
                title: "Gazebo Bevy WebGPU".to_string(),
                canvas: Some(canvas),
                fit_canvas_to_parent: true,
                prevent_default_event_handling: false,
                ..default()
            }),
            ..default()
        })
        .set(PbrPlugin {
            add_default_deferred_lighting_plugin: false,
            use_gpu_instance_buffer_builder: false,
            ..default()
        });

    let mem_dir = MemoryAssetDir::default();
    let mem_reader_dir = mem_dir.clone();

    let cap_60hz = UpdateMode::Reactive {
        wait: Duration::from_micros(16_667),
        react_to_device_events: false,
        react_to_user_events: true,
        react_to_window_events: false,
    };

    let mut app = App::new();
    // Register in-memory "mem://" asset source BEFORE DefaultPlugins/AssetPlugin so
    // uploaded .zip blob: assets (GLB / converted Collada .dae & .obj) load natively via GltfLoader.
    app.register_asset_source(
        "mem",
        AssetSourceBuilder::new(move || {
            Box::new(MemoryAssetReader {
                root: mem_reader_dir.clone(),
            })
        }),
    )
        .add_plugins(default_plugins)
        .add_plugins(EnvMapOneShotPlugin)
        .add_plugins(WebGiPlugin)
        .add_plugins(RemoteV2Plugin { config: v2_cfg })
        .insert_resource(WinitSettings {
            focused_mode: cap_60hz,
            unfocused_mode: cap_60hz,
        })
        .insert_resource(WebStartupConfig {
            env_map_url: env_map_url.to_string(),
        })
        .insert_resource(WebAssetQueue::new(asset_base_url.to_string(), mem_dir))
        .insert_resource(WebOverlayState::default())
        .insert_resource(WasmFramePacer::default())
        .insert_resource(OrbitCameraState::default())
        .insert_resource(ViewportEnabled(true))
        .insert_resource(DirectionalLightShadowMap {
            size: initial_tier.dir_shadow_map_size(),
        })
        .insert_resource(PointLightShadowMap {
            size: initial_tier.local_shadow_map_size(),
        })
        .insert_resource(MipmapConfig { anisotropy: aniso })
        .insert_resource(TextureMeanCache::default())
        .insert_resource(quality)
        .insert_resource(GiBakeState::new(initial_tier.default_gi()))
        .insert_resource(SunShadowSettings::default())
        .insert_resource(SceneSyncState::default())
        .add_systems(
            Startup,
            (
                capture_winit_wake_proxy_system,
                spawn_world_root_system,
                spawn_web_viewport_camera_system,
                spawn_web_overlays_system,
            )
                .chain(),
        )
        .add_systems(
            Update,
            (
                web_bridge_input_system.before(crate::remote_v2::v2_server_update_system),
                (apply_quality_settings_system, sun_shadow_system)
                    .chain()
                    .after(crate::remote_v2::drain_web_assets_system)
                    .before(crate::remote_v2::sync_v2_visual_overrides_system),
                (
                    wasm_gi_bake_system,
                    sync_ambient_occlusion_radius_system,
                    sync_web_gi_materials_system,
                    wasm_frame_pacer_system,
                )
                    .chain()
                    .after(crate::remote_v2::sync_v2_visual_overrides_system),
            ),
        )
        .add_systems(
            PostUpdate,
            (
                update_web_overlays_system.before(TransformSystems::Propagate),
                web_bridge_publish_and_overlay_system.after(TransformSystems::Propagate),
                mipmap::generate_texture_mipmaps_system.after(AssetEventSystems),
            ),
        );

    app.run();
}

#[wasm_bindgen]
pub fn start_bevy_v2(
    canvas_selector: &str,
    ws_url: &str,
    asset_base_url: &str,
    env_map_url: &str,
    quality_str: &str,
) {
    console_error_panic_hook::set_once();

    if APP_STARTED.set(()).is_err() {
        warn!("[bevy-v2-web] start_bevy_v2 called more than once; ignoring duplicate start");
        return;
    }

    launch_bevy_v2_app(
        canvas_selector,
        ws_url,
        asset_base_url,
        env_map_url,
        quality_str,
    );
}

/// Start (or re-attach) Bevy 0.20 WebGPU in zero-copy in-browser `SharedArrayBuffer`
/// mode for serverless `gz-sim` Wasm Worker simulation + async WebGPU sensors.
#[wasm_bindgen]
pub fn start_bevy_v2_sab(
    canvas_selector: &str,
    sab_control: js_sys::SharedArrayBuffer,
    sab_sensor_pool: js_sys::SharedArrayBuffer,
    asset_base_url: &str,
    env_map_url: &str,
    quality_str: &str,
) {
    console_error_panic_hook::set_once();

    let _ = sab_ring::install_sab_control(sab_control);
    sab_ring::install_sab_sensor_pool(sab_sensor_pool);

    if APP_STARTED.set(()).is_err() {
        info!("[bevy-v2-sab] Re-attaching SharedArrayBuffer transport to running Bevy app");
        push_cmd(WebCmd::ReattachSab);
        push_cmd(WebCmd::SetEnvMap(env_map_url.to_string()));
        return;
    }

    launch_bevy_v2_app(
        canvas_selector,
        "sab://local",
        asset_base_url,
        env_map_url,
        quality_str,
    );
}

#[wasm_bindgen]
pub fn set_env_map(url: &str) {
    push_cmd(WebCmd::SetEnvMap(url.to_string()));
}

#[wasm_bindgen]
pub fn set_quality_tier(tier: &str) {
    push_cmd(WebCmd::SetQualityTier(tier.to_string()));
}

#[wasm_bindgen]
pub fn set_feature(mask: u32, values: u32) {
    push_cmd(WebCmd::SetFeature { mask, values });
}

#[wasm_bindgen]
pub fn set_exposure_ev(ev: f32) {
    push_cmd(WebCmd::SetExposureEv(ev));
}

#[wasm_bindgen]
pub fn set_ibl_intensity(lux: f32) {
    push_cmd(WebCmd::SetIblIntensity(lux));
}

#[wasm_bindgen]
pub fn reset_defaults() {
    push_cmd(WebCmd::ResetDefaults);
}

#[wasm_bindgen]
pub fn set_camera_pose(px: f32, py: f32, pz: f32, qx: f32, qy: f32, qz: f32, qw: f32) {
    push_cmd(WebCmd::SetCameraPose {
        pos_gz: Vec3::new(px, py, pz),
        quat_gz: Quat::from_xyzw(qx, qy, qz, qw).normalize(),
    });
}

#[wasm_bindgen]
pub fn orbit_pan_zoom(mode: u32, dx: f32, dy: f32) {
    push_cmd(WebCmd::OrbitPanZoom { mode, dx, dy });
}

#[wasm_bindgen]
pub fn reset_camera() {
    push_cmd(WebCmd::ResetCamera);
}

#[wasm_bindgen]
pub fn set_selected_entity(entity_id: f64) {
    if entity_id.is_finite() && entity_id > 0.0 {
        push_cmd(WebCmd::SetSelectedEntity(Some(entity_id as u64)));
    } else {
        push_cmd(WebCmd::SetSelectedEntity(None));
    }
}

#[wasm_bindgen]
pub fn clear_selection() {
    push_cmd(WebCmd::SetSelectedEntity(None));
}

#[wasm_bindgen]
pub fn set_force_arrow(
    visible: bool,
    sx: f32,
    sy: f32,
    sz: f32,
    ex: f32,
    ey: f32,
    ez: f32,
) {
    push_cmd(WebCmd::SetForceArrow {
        visible,
        start_gz: Vec3::new(sx, sy, sz),
        end_gz: Vec3::new(ex, ey, ez),
    });
}

#[wasm_bindgen]
#[allow(clippy::too_many_arguments)]
pub fn set_transform_gizmo(
    mode: u32,
    visible: bool,
    px: f32,
    py: f32,
    pz: f32,
    qx: f32,
    qy: f32,
    qz: f32,
    qw: f32,
    scale: f32,
    active_axis: u32,
) {
    let q = Quat::from_xyzw(qx, qy, qz, qw);
    let quat_gz = if q.length_squared() > 1e-8 && q.is_finite() {
        q.normalize()
    } else {
        Quat::IDENTITY
    };
    let pos_gz = Vec3::new(clean_f32(px), clean_f32(py), clean_f32(pz));
    let safe_scale = if scale.is_finite() && scale > 0.0 {
        scale.clamp(0.05, 500.0)
    } else {
        1.0
    };
    push_cmd(WebCmd::SetTransformGizmo {
        mode,
        visible,
        pos_gz,
        quat_gz,
        scale: safe_scale,
        active_axis,
    });
}

#[wasm_bindgen]
pub fn get_entity_pose_json(entity_id: u32) -> String {
    let target_id = entity_id as u64;
    if target_id == 0 {
        return "{\"found\":false,\"entity_id\":0,\"name\":\"\",\"pos\":[0,0,0],\"quat\":[0,0,0,1],\"aabb_min\":[0,0,0],\"aabb_max\":[0,0,0],\"radius\":0.5}".to_string();
    }
    let entries = match bridge().lock() {
        Ok(g) => g.pick.entries.clone(),
        Err(_) => Vec::new(),
    };

    // Prefer top-level model root (`parent_id == 0`, `!is_visual`) matching `entity_id`,
    // then any non-visual node, then any visual node or `visual_id` match.
    let primary = entries
        .iter()
        .find(|e| !e.is_light && !e.is_visual && e.entity_id == target_id && e.parent_id == 0)
        .or_else(|| entries.iter().find(|e| !e.is_light && !e.is_visual && e.entity_id == target_id))
        .or_else(|| entries.iter().find(|e| !e.is_light && e.entity_id == target_id))
        .or_else(|| entries.iter().find(|e| !e.is_light && e.visual_id == target_id));

    let Some(p) = primary else {
        return format!(
            "{{\"found\":false,\"entity_id\":{},\"name\":\"\",\"pos\":[0,0,0],\"quat\":[0,0,0,1],\"aabb_min\":[0,0,0],\"aabb_max\":[0,0,0],\"radius\":0.5}}",
            entity_id
        );
    };

    let pos = Vec3::new(
        clean_f64(p.world_pose.px) as f32,
        clean_f64(p.world_pose.py) as f32,
        clean_f64(p.world_pose.pz) as f32,
    );
    let raw_q = Quat::from_xyzw(
        clean_f64(p.world_pose.qx) as f32,
        clean_f64(p.world_pose.qy) as f32,
        clean_f64(p.world_pose.qz) as f32,
        clean_f64(p.world_pose.qw) as f32,
    );
    let quat = if raw_q.length_squared() > 1e-8 && raw_q.is_finite() {
        raw_q.normalize()
    } else {
        Quat::IDENTITY
    };

    // Merge tight visual world AABBs for this entity and its direct child nodes.
    let mut mn = Vec3::splat(f32::INFINITY);
    let mut mx = Vec3::splat(f32::NEG_INFINITY);
    let mut has_aabb = false;
    for e in &entries {
        if e.is_light {
            continue;
        }
        let matches = e.entity_id == target_id
            || e.visual_id == target_id
            || (p.visual_id != 0 && e.parent_id == p.visual_id);
        if !matches {
            continue;
        }
        let bmin = Vec3::new(e.aabb_min.x as f32, e.aabb_min.y as f32, e.aabb_min.z as f32);
        let bmax = Vec3::new(e.aabb_max.x as f32, e.aabb_max.y as f32, e.aabb_max.z as f32);
        if bmin.is_finite() && bmax.is_finite() && (bmax - bmin).length_squared() > 1e-8 {
            mn = mn.min(bmin);
            mx = mx.max(bmax);
            has_aabb = true;
        }
    }
    if !has_aabb {
        mn = pos - Vec3::splat(0.25);
        mx = pos + Vec3::splat(0.25);
    }
    let radius = (0.5 * (mx - mn).length()).max(0.15);

    format!(
        "{{\"found\":true,\"entity_id\":{},\"name\":{},\"pos\":[{:.6},{:.6},{:.6}],\"quat\":[{:.6},{:.6},{:.6},{:.6}],\"aabb_min\":[{:.6},{:.6},{:.6}],\"aabb_max\":[{:.6},{:.6},{:.6}],\"radius\":{:.6}}}",
        entity_id,
        json_escape(&p.name),
        clean_f32(pos.x),
        clean_f32(pos.y),
        clean_f32(pos.z),
        clean_f32(quat.x),
        clean_f32(quat.y),
        clean_f32(quat.z),
        clean_f32(quat.w),
        clean_f32(mn.x),
        clean_f32(mn.y),
        clean_f32(mn.z),
        clean_f32(mx.x),
        clean_f32(mx.y),
        clean_f32(mx.z),
        clean_f32(radius),
    )
}

#[wasm_bindgen]
pub fn ray_pick(u: f32, v: f32) -> String {
    let snap = match bridge().lock() {
        Ok(g) => g.pick.clone(),
        Err(_) => return format_ray_pick_json(None),
    };
    let (origin_gz, dir_gz) = camera_uv_to_gz_ray(
        &snap.cam_pose,
        snap.hfov_rad,
        snap.width,
        snap.height,
        u.clamp(0.0, 1.0),
        v.clamp(0.0, 1.0),
        false,
    );

    // Pick selectable world geometry (exclude GUI-only bit 0 overlays)
    const SELECTABLE_MASK: u32 = 0xFFFF_FFFE;
    let mut best = snap.bvh.raycast_pick_gz(origin_gz, dir_gz, SELECTABLE_MASK);

    // Fallback to AABB test against SceneMeta entries if BVH missed (e.g. mesh still streaming)
    if best.is_none() {
        let inv_dir = Vec3::new(
            if dir_gz.x.abs() < 1e-12 { 1e12 } else { 1.0 / dir_gz.x },
            if dir_gz.y.abs() < 1e-12 { 1e12 } else { 1.0 / dir_gz.y },
            if dir_gz.z.abs() < 1e-12 { 1e12 } else { 1.0 / dir_gz.z },
        );
        let mut best_t = f32::INFINITY;
        for e in &snap.entries {
            if !e.is_visual || e.is_light {
                continue;
            }
            let bmin = Vec3::new(e.aabb_min.x as f32, e.aabb_min.y as f32, e.aabb_min.z as f32);
            let bmax = Vec3::new(e.aabb_max.x as f32, e.aabb_max.y as f32, e.aabb_max.z as f32);
            if (bmax - bmin).length_squared() < 1e-8 {
                continue;
            }
            let t = cpu_hit_aabb(origin_gz, inv_dir, bmin, bmax, best_t);
            if t < best_t {
                best_t = t;
                let hp = origin_gz + dir_gz * t;
                let n = (-dir_gz).normalize_or(Vec3::Z);
                best = Some(RayPickReply {
                    hit: 1,
                    entity_id: e.entity_id,
                    visual_id: e.visual_id,
                    hit_pos: [hp.x as f64, hp.y as f64, hp.z as f64],
                    hit_normal: [n.x as f64, n.y as f64, n.z as f64],
                    distance: t as f64,
                    visual_name: e.name.clone(),
                });
            }
        }
    }

    if let Some(ref mut rep) = best {
        if rep.entity_id == 0 && rep.visual_id != 0 {
            if let Some(&eid) = snap.visual_to_entity.get(&rep.visual_id) {
                rep.entity_id = eid;
            }
        }
    }

    format_ray_pick_json(best.as_ref())
}

#[wasm_bindgen]
pub fn get_camera_pose_json() -> String {
    bridge()
        .lock()
        .map(|g| g.camera_pose_json.clone())
        .unwrap_or_else(|_| "{}".to_string())
}

#[wasm_bindgen]
pub fn unproject_drag_point(u: f32, v: f32, ax: f32, ay: f32, az: f32) -> String {
    let snap = match bridge().lock() {
        Ok(g) => g.pick.clone(),
        Err(_) => {
            return format!(
                "{{\"ok\":false,\"pos\":[{:.6},{:.6},{:.6}]}}",
                clean_f32(ax),
                clean_f32(ay),
                clean_f32(az)
            );
        }
    };
    let (origin_gz, dir_gz) = camera_uv_to_gz_ray(
        &snap.cam_pose,
        snap.hfov_rad,
        snap.width,
        snap.height,
        u.clamp(0.0, 1.0),
        v.clamp(0.0, 1.0),
        false,
    );
    let (_, cam_q_gz) = pose3d_to_gz_pos_rot(&snap.cam_pose);
    let plane_n = (cam_q_gz * Vec3::X).normalize_or(Vec3::X);
    let anchor = Vec3::new(ax, ay, az);
    let denom = dir_gz.dot(plane_n);
    if denom.abs() < 1e-6 {
        return format!(
            "{{\"ok\":false,\"pos\":[{:.6},{:.6},{:.6}]}}",
            clean_f32(ax),
            clean_f32(ay),
            clean_f32(az)
        );
    }
    let t = (anchor - origin_gz).dot(plane_n) / denom;
    if !t.is_finite() || t <= 0.0 || t > 10_000.0 {
        return format!(
            "{{\"ok\":false,\"pos\":[{:.6},{:.6},{:.6}]}}",
            clean_f32(ax),
            clean_f32(ay),
            clean_f32(az)
        );
    }
    let p = origin_gz + dir_gz * t;
    format!(
        "{{\"ok\":true,\"pos\":[{:.6},{:.6},{:.6}]}}",
        clean_f32(p.x),
        clean_f32(p.y),
        clean_f32(p.z)
    )
}

#[wasm_bindgen]
pub fn get_renderer_settings_json() -> String {
    bridge()
        .lock()
        .map(|g| g.settings_json.clone())
        .unwrap_or_else(|_| "{}".to_string())
}

#[wasm_bindgen]
pub fn get_live_stats_json() -> String {
    bridge()
        .lock()
        .map(|g| g.stats_json.clone())
        .unwrap_or_else(|_| "{}".to_string())
}

#[wasm_bindgen]
pub fn get_sensor_stats_json() -> String {
    bridge()
        .lock()
        .map(|g| g.sensor_stats_json.clone())
        .unwrap_or_else(|_| "{}".to_string())
}

#[wasm_bindgen]
pub fn get_scene_entities_json() -> String {
    bridge()
        .lock()
        .map(|g| g.entities_json.clone())
        .unwrap_or_else(|_| "[]".to_string())
}
