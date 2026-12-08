//! Bevy 0.20 Wire Protocol v2 (`gz-rendering-remote`) External Renderer Backend.
//!
//! Activated with `--protocol v2` (leaving Protocol v1 untouched as default).
//! Implements:
//! - Zenoh v2 Queryables (`Handshake`, `Snapshot`, `SceneMeta`, `RayPick`,
//!   `SensorBatch`, `ViewportConfig`, `AssetBlob`) and reliable Pub/Sub
//!   (`SceneDeltaBatch`, `ClientDisconnect`, `ViewportFrameNotify`).
//! - Dual namespaces (`world` vs `gui/<client_id>`) with `scene_config` guard
//!   and automatic overlay client garbage collection.
//! - Universal Tier 1 lock-free triple-buffered CPU SHM viewport ring fed by a
//!   2-slot async `wgpu` staging readback ring (zero main-loop stalls in steady
//!   state; immediate first-frame guarantee on `ViewportConfig` / resize).
//! - URI-first assets (native Bevy `.glb`/`.gltf`, `.obj`, `.stl`, `.dae`,
//!   primitives with unit-mesh + `local_scale` semantics, `InlineMeshData`, and
//!   `AssetBlob` serving) + `PropertyKV` photorealism extensions (clearcoat,
//!   transmission, IOR, subsurface, anisotropy, sheen, AO map, HDRI, exposure EV,
//!   LTC `RectArea` lights).
//! - All 5 GUI overlay & pick primitives (`DynamicGeometryUpsert`,
//!   `VisualFlagsUpdate` preserving PBR colors/textures, `RayPickQueryable`
//!   supporting both explicit rays & camera-UV picks with `visibility_mask`).
//! - Strict-priority `SensorBatchQueryable` supporting `Camera`, `DepthCamera`,
//!   `RgbdCamera`, `GpuRays` (uniform spherical AND explicit rolling-shutter
//!   `RayTable` + intensity + multi-return + semantic ID), `ThermalCamera`, and
//!   `SegmentationCamera`.

use std::borrow::Cow;
use std::collections::{HashMap, HashSet, VecDeque};
use std::f32::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI};
#[cfg(not(target_arch = "wasm32"))]
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
#[cfg(not(target_arch = "wasm32"))]
use std::sync::atomic::AtomicBool;
#[cfg(not(target_arch = "wasm32"))]
use std::sync::{Arc, Condvar, Mutex, OnceLock};
#[cfg(target_arch = "wasm32")]
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Duration;

use bevy::anti_alias::taa::TemporalAntiAliasing;
use bevy::asset::RenderAssetUsages;
#[cfg(not(target_arch = "wasm32"))]
use bevy::diagnostic::FrameCount;
use bevy::ecs::system::SystemParam;
use bevy::camera::visibility::RenderLayers;
use bevy::camera::{
    CameraProjection, ClearColorConfig, Exposure, Hdr, ImageRenderTarget, OrthographicProjection,
    RenderTarget, ScalingMode, SubCameraView,
};
use bevy::math::Vec3A;
#[cfg(not(target_arch = "wasm32"))]
use bevy::camera::{CameraOutputMode, ShadowLodOrigin};
use bevy::core_pipeline::prepass::{
    DepthPrepass, MotionVectorPrepass, NormalPrepass, ViewPrepassTextures,
};
use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::gltf::GltfAssetLabel;
use bevy::image::{ImageAddressMode, ImageFilterMode, ImageSampler, ImageSamplerDescriptor};
use bevy::light::{
    AtmosphereEnvironmentMapLight, DirectionalLight, EnvironmentMapLight,
    GeneratedEnvironmentMapLight, LightProbe, NotShadowCaster, NotShadowReceiver, PointLight,
    RectLight, ShadowFilteringMethod, Skybox, SpotLight,
};
use bevy::mesh::{Indices, PrimitiveTopology, VertexAttributeValues};
#[cfg(not(target_arch = "wasm32"))]
use bevy::pbr::{
    AtmosphereSettings, ScreenSpaceAmbientOcclusion, ScreenSpaceTransmission,
    ScreenSpaceTransmissionQuality,
};
#[cfg(target_arch = "wasm32")]
use bevy::pbr::{AtmosphereSettings, ScreenSpaceAmbientOcclusion};
use bevy::platform::time::Instant;
use bevy::post_process::bloom::Bloom;
use bevy::prelude::*;
use bevy::render::camera::{MipBias, TemporalJitter};
use bevy::render::extract_resource::{ExtractResource, ExtractResourcePlugin};
use bevy::render::render_asset::RenderAssets;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat, TextureUsages};
#[cfg(not(target_arch = "wasm32"))]
use bevy::render::render_resource::BlendState;
use bevy::render::renderer::{RenderDevice, RenderGraph, RenderGraphSystems, RenderQueue};
use bevy::render::sync_world::MainEntity;
use bevy::render::texture::GpuImage;
use bevy::render::view::{ExtractedView, Msaa, ViewDepthStencilTexture};
use bevy::render::{Render, RenderApp};
#[cfg(not(target_arch = "wasm32"))]
use bevy::render::RenderSystems;
use bytemuck::{Pod, Zeroable};
use crossbeam_channel::Sender;
#[cfg(not(target_arch = "wasm32"))]
use crossbeam_channel::{Receiver, bounded, unbounded};

use crate::camera_control::{MainViewportCamera, ViewportEnabled};
#[cfg(not(target_arch = "wasm32"))]
use crate::embedded_ffi::{InProcApiHandle, InProcQueryable, InProcSubscription, parse_v2_endpoint};
use crate::env_map::{bevy_to_gz_dir, gz_to_bevy_dir};
use crate::gi_bake::GiBakeState;
use crate::protocol::{
    QUALITY_AGX, QUALITY_BLOOM, QUALITY_IBL, QUALITY_MSAA, QUALITY_SHADOWS, QUALITY_SSAO,
};
use crate::protocol_v2::*;
use crate::quality::{
    EnvMapOverride, EnvironmentSunLight, QualityState, QualityTier, SSAO_RADIUS,
};
use crate::scene_sync::{SceneSyncState, SdfLightMeta};
#[cfg(not(target_arch = "wasm32"))]
use crate::sensor_ring::{
    GpuMappedBacking, InProcPoolAllocator, SENSOR_RING_SLOTS, SensorPoolManager,
    align_sensor_bytes, align_sensor_plane_offset,
};
#[cfg(not(target_arch = "wasm32"))]
use crate::shm_ring::{
    ShmPixelFormat, ShmViewportReader, ShmViewportWriter, make_client_shm_viewport_name,
};
use crate::sun_shadows::{SunDisc, SunSample};
#[cfg(not(target_arch = "wasm32"))]
use crate::zenoh_ffi::{
    ReceivedSample, ZenohPublisher, ZenohQueryable, ZenohSession, ZenohWakeSubscriber,
};
#[cfg(target_arch = "wasm32")]
use crate::sab_ring;
#[cfg(target_arch = "wasm32")]
use crate::web_transport::{WebAssetEvent, WebAssetQueue, WebSocketTransport};
#[cfg(target_arch = "wasm32")]
type V2Transport = WebSocketTransport;

// ============================================================================
// WGSL Compute Shaders (Unified Two-Level SAH BVH Raytracer + RGB-D Depth)
// ============================================================================

const V2_RGBD_DEPTH_WGSL: &str = r#"
struct RgbdDepthParams {
    width: u32,
    height: u32,
    near_plane: f32,
    depth_near: f32,
    depth_far_sq: f32,
    fx: f32,
    fy: f32,
    cx: f32,
    cy: f32,
    _p0: f32,
    _p1: f32,
    _p2: f32,
};

@group(0) @binding(0) var depth_tex: texture_depth_2d;
@group(0) @binding(1) var<uniform> params: RgbdDepthParams;
@group(0) @binding(2) var<storage, read_write> out_depth: array<f32>;

@compute @workgroup_size(8, 8, 1)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    if (gid.x >= params.width || gid.y >= params.height) {
        return;
    }
    let d = textureLoad(depth_tex, vec2<i32>(i32(gid.x), i32(gid.y)), 0);
    var pos_inf_bits: u32 = 0x7f800000u;
    var neg_inf_bits: u32 = 0xff800000u;
    let pos_inf = bitcast<f32>(pos_inf_bits);
    let neg_inf = bitcast<f32>(neg_inf_bits);
    var res = pos_inf;
    if (d > 1e-12) {
        let z = params.near_plane / d;
        if (z < params.depth_near) {
            res = neg_inf;
        } else {
            let kx = (f32(gid.x) + 0.5 - params.cx) / params.fx;
            let ky = (f32(gid.y) + 0.5 - params.cy) / params.fy;
            let r2 = z * z * (1.0 + kx * kx + ky * ky);
            if (r2 > params.depth_far_sq) {
                res = pos_inf;
            } else {
                res = z;
            }
        }
    }
    out_depth[gid.y * params.width + gid.x] = res;
}
"#;

const V2_WIDE_ANGLE_WGSL: &str = r#"
struct WideAngleParams {
    width: u32,
    height: u32,
    row_stride_u32: u32,
    lens_fun: u32,      // 0=Identity, 1=Sin, 2=Tan
    c1: f32,
    c2: f32,
    c3: f32,
    f_eff: f32,
    cut_radius: f32,
    bg_r: f32,
    bg_g: f32,
    bg_b: f32,
};

@group(0) @binding(0) var face_px: texture_2d<f32>; // +X right
@group(0) @binding(1) var face_nx: texture_2d<f32>; // -X left
@group(0) @binding(2) var face_py: texture_2d<f32>; // +Y up
@group(0) @binding(3) var face_ny: texture_2d<f32>; // -Y down
@group(0) @binding(4) var face_nz: texture_2d<f32>; // -Z forward (center)
@group(0) @binding(5) var face_pz: texture_2d<f32>; // +Z back
@group(0) @binding(6) var face_samp: sampler;
@group(0) @binding(7) var<uniform> p: WideAngleParams;
@group(0) @binding(8) var<storage, read_write> out_rgba: array<u32>;

fn lin_to_srgb_ch(c: f32) -> u32 {
    let cl = clamp(c, 0.0, 1.0);
    let s = select(1.055 * pow(cl, 1.0 / 2.4) - 0.055, cl * 12.92, cl <= 0.0031308);
    return u32(clamp(round(s * 255.0), 0.0, 255.0));
}

fn pack_rgba8(rgb_lin: vec3<f32>) -> u32 {
    let r = lin_to_srgb_ch(rgb_lin.x);
    let g = lin_to_srgb_ch(rgb_lin.y);
    let b = lin_to_srgb_ch(rgb_lin.z);
    return r | (g << 8u) | (b << 16u) | (255u << 24u);
}

fn sample_cubemap(d: vec3<f32>) -> vec3<f32> {
    let ad = abs(d);
    if (ad.z >= ad.x && ad.z >= ad.y) {
        if (d.z <= 0.0) {
            // -Z forward: right=+X, up=+Y
            let inv = 1.0 / max(1e-6, -d.z);
            let uv = vec2<f32>(0.5 * (d.x * inv + 1.0), 0.5 * (1.0 - d.y * inv));
            return textureSampleLevel(face_nz, face_samp, clamp(uv, vec2<f32>(0.0), vec2<f32>(1.0)), 0.0).xyz;
        } else {
            // +Z back: right=-X, up=+Y
            let inv = 1.0 / max(1e-6, d.z);
            let uv = vec2<f32>(0.5 * (-d.x * inv + 1.0), 0.5 * (1.0 - d.y * inv));
            return textureSampleLevel(face_pz, face_samp, clamp(uv, vec2<f32>(0.0), vec2<f32>(1.0)), 0.0).xyz;
        }
    } else if (ad.x >= ad.y) {
        if (d.x >= 0.0) {
            // +X right: right=+Z, up=+Y
            let inv = 1.0 / max(1e-6, d.x);
            let uv = vec2<f32>(0.5 * (d.z * inv + 1.0), 0.5 * (1.0 - d.y * inv));
            return textureSampleLevel(face_px, face_samp, clamp(uv, vec2<f32>(0.0), vec2<f32>(1.0)), 0.0).xyz;
        } else {
            // -X left: right=-Z, up=+Y
            let inv = 1.0 / max(1e-6, -d.x);
            let uv = vec2<f32>(0.5 * (-d.z * inv + 1.0), 0.5 * (1.0 - d.y * inv));
            return textureSampleLevel(face_nx, face_samp, clamp(uv, vec2<f32>(0.0), vec2<f32>(1.0)), 0.0).xyz;
        }
    } else {
        if (d.y >= 0.0) {
            // +Y up: right=+X, up=+Z
            let inv = 1.0 / max(1e-6, d.y);
            let uv = vec2<f32>(0.5 * (d.x * inv + 1.0), 0.5 * (1.0 - d.z * inv));
            return textureSampleLevel(face_py, face_samp, clamp(uv, vec2<f32>(0.0), vec2<f32>(1.0)), 0.0).xyz;
        } else {
            // -Y down: right=+X, up=-Z
            let inv = 1.0 / max(1e-6, -d.y);
            let uv = vec2<f32>(0.5 * (d.x * inv + 1.0), 0.5 * (1.0 + d.z * inv));
            return textureSampleLevel(face_ny, face_samp, clamp(uv, vec2<f32>(0.0), vec2<f32>(1.0)), 0.0).xyz;
        }
    }
}

@compute @workgroup_size(8, 8, 1)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    if (gid.x >= p.width || gid.y >= p.height) {
        return;
    }
    let ratio = f32(p.width) / f32(max(1u, p.height));
    let dx = 2.0 * (f32(gid.x) + 0.5) / f32(p.width) - 1.0;
    let dy = (1.0 - 2.0 * (f32(gid.y) + 0.5) / f32(p.height)) / ratio;
    let r = sqrt(dx * dx + dy * dy);
    let denom = p.c1 * p.f_eff;
    var valid = abs(denom) > 1e-8;
    var theta = 0.0;
    if (valid) {
        let param = r / denom;
        if (p.lens_fun == 0u) {
            theta = (param - p.c3) * p.c2;
        } else if (p.lens_fun == 1u) {
            if (abs(param) > 1.0) {
                valid = false;
            } else {
                theta = (asin(clamp(param, -1.0, 1.0)) - p.c3) * p.c2;
            }
        } else {
            theta = (atan(param) - p.c3) * p.c2;
        }
    }
    var att = 0.0;
    if (valid && p.cut_radius > 1e-4 && r <= p.cut_radius) {
        let edge0 = max(0.0, p.cut_radius - 0.02);
        if (p.cut_radius > edge0 + 1e-5) {
            att = 1.0 - smoothstep(edge0, p.cut_radius, r);
        } else {
            att = 1.0;
        }
    }
    var rgb_lin = vec3<f32>(0.0, 0.0, 0.0);
    if (att > 1e-5) {
        var dir_gl = vec3<f32>(0.0, 0.0, -1.0);
        if (r > 1e-6) {
            let st = sin(theta);
            let ct = cos(theta);
            dir_gl = normalize(vec3<f32>(st * dx / r, st * dy / r, -ct));
        }
        rgb_lin = sample_cubemap(dir_gl) * att;
    }
    out_rgba[gid.y * p.row_stride_u32 + gid.x] = pack_rgba8(rgb_lin);
}
"#;

const V2_RAYTRACE_WGSL: &str = r#"
struct BvhNode {
    bmin: vec3<f32>,
    left_or_first: u32,
    bmax: vec3<f32>,
    count: u32,
};

struct Tri {
    v0: vec3<f32>,
    _p0: f32,
    e1: vec3<f32>,
    _p1: f32,
    e2: vec3<f32>,
    _p2: f32,
};

struct Instance {
    inv_world: mat4x4<f32>,
    blas_node_offset: u32,
    blas_tri_offset: u32,
    visibility_mask: u32,
    semantic_label: u32,
    temperature: f32,
    reflectivity: f32,
    instance_id: u32,
    has_temperature: u32,
    lin_vel_bevy: vec3<f32>,
    has_laser_retro: u32,
    ang_vel_bevy: vec3<f32>,
    _p1: f32,
    pivot_bevy: vec3<f32>,
    _p2: f32,
};

struct RayTableEntry {
    origin_local: vec3<f32>,
    time_offset_s: f32,
    dir_local: vec3<f32>,
    _pad: f32,
};

struct TraceParams {
    origin: vec3<f32>,
    range_min: f32,
    basis_x: vec3<f32>,
    range_max: f32,
    basis_y: vec3<f32>,
    h_min: f32,
    basis_z: vec3<f32>,
    h_step: f32,
    width: u32,
    height: u32,
    v_min: f32,
    v_step: f32,
    tlas_node_count: u32,
    ray_count: u32,
    mode: u32,              // 0=uniform spherical, 1=ray table, 2=pinhole camera
    visibility_mask: u32,
    tan_half_h: f32,
    tan_half_v: f32,
    ambient_temp: f32,
    seg_type: u32,          // 0=semantic, 1=panoptic
    seg_bg_label: u32,
    ambient_temp_range: f32,
    heat_source_temp_range: f32,
    _pad_extra: u32,
};

struct RayHitOut {
    distance: f32,
    aux: f32,               // intensity (mode 0/1) or temperature K (mode 2)
    semantic_id: u32,
    return_index: u32,
};

@group(0) @binding(0) var<storage, read> blas_nodes: array<BvhNode>;
@group(0) @binding(1) var<storage, read> blas_tris: array<Tri>;
@group(0) @binding(2) var<storage, read> tlas_nodes: array<BvhNode>;
@group(0) @binding(3) var<storage, read> tlas_instances: array<Instance>;
@group(0) @binding(4) var<storage, read> ray_table: array<RayTableEntry>;
@group(0) @binding(5) var<uniform> params: TraceParams;
@group(0) @binding(6) var<storage, read_write> out_hits: array<RayHitOut>;

fn safe_inv_dir(d: vec3<f32>) -> vec3<f32> {
    let eps = 1e-12;
    let ix = select(1.0 / d.x, select(1e12, -1e12, d.x < 0.0), abs(d.x) < eps);
    let iy = select(1.0 / d.y, select(1e12, -1e12, d.y < 0.0), abs(d.y) < eps);
    let iz = select(1.0 / d.z, select(1e12, -1e12, d.z < 0.0), abs(d.z) < eps);
    return vec3<f32>(ix, iy, iz);
}

fn hit_aabb(orig: vec3<f32>, inv_dir: vec3<f32>, bmin: vec3<f32>, bmax: vec3<f32>, t_min_in: f32, t_max: f32) -> f32 {
    let t0 = (bmin - orig) * inv_dir;
    let t1 = (bmax - orig) * inv_dir;
    let tmin = max(max(min(t0.x, t1.x), min(t0.y, t1.y)), max(min(t0.z, t1.z), t_min_in));
    let tmax = min(min(max(t0.x, t1.x), max(t0.y, t1.y)), min(max(t0.z, t1.z), t_max));
    if (tmax >= tmin) {
        return tmin;
    }
    return 1e30;
}

struct BlasHit {
    t: f32,
    normal_local: vec3<f32>,
    hit: u32,
};

fn trace_blas(orig: vec3<f32>, dir: vec3<f32>, node_off: u32, tri_off: u32, t_min_in: f32, best_t_in: f32) -> BlasHit {
    let inv_dir = safe_inv_dir(dir);
    var res = BlasHit(best_t_in, vec3<f32>(0.0, 1.0, 0.0), 0u);
    var stack: array<u32, 32>;
    var sp: u32 = 1u;
    stack[0] = 0u;

    while (sp > 0u) {
        sp -= 1u;
        let idx = stack[sp];
        let node = blas_nodes[node_off + idx];
        if (hit_aabb(orig, inv_dir, node.bmin, node.bmax, t_min_in, res.t) >= res.t) {
            continue;
        }
        if (node.count > 0u) {
            let first = tri_off + node.left_or_first;
            for (var k: u32 = 0u; k < node.count; k += 1u) {
                let tri = blas_tris[first + k];
                let pvec = cross(dir, tri.e2);
                let det = dot(tri.e1, pvec);
                if (abs(det) < 1e-8) {
                    continue;
                }
                let inv_det = 1.0 / det;
                let tvec = orig - tri.v0;
                let u = dot(tvec, pvec) * inv_det;
                if (u < 0.0 || u > 1.0) {
                    continue;
                }
                let qvec = cross(tvec, tri.e1);
                let v = dot(dir, qvec) * inv_det;
                if (v < 0.0 || u + v > 1.0) {
                    continue;
                }
                let t = dot(tri.e2, qvec) * inv_det;
                if (t > t_min_in && t < res.t) {
                    res.t = t;
                    res.normal_local = normalize(cross(tri.e1, tri.e2));
                    res.hit = 1u;
                }
            }
        } else {
            let left = node.left_or_first;
            let right = left + 1u;
            let dl = hit_aabb(orig, inv_dir, blas_nodes[node_off + left].bmin, blas_nodes[node_off + left].bmax, t_min_in, res.t);
            let dr = hit_aabb(orig, inv_dir, blas_nodes[node_off + right].bmin, blas_nodes[node_off + right].bmax, t_min_in, res.t);
            if (dl < dr) {
                if (dr < res.t && sp < 32u) { stack[sp] = right; sp += 1u; }
                if (dl < res.t && sp < 32u) { stack[sp] = left; sp += 1u; }
            } else {
                if (dl < res.t && sp < 32u) { stack[sp] = left; sp += 1u; }
                if (dr < res.t && sp < 32u) { stack[sp] = right; sp += 1u; }
            }
        }
    }
    return res;
}

@compute @workgroup_size(64, 1, 1)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let ray_idx = gid.x;
    if (ray_idx >= params.ray_count) {
        return;
    }

    var pos_inf_bits: u32 = 0x7f800000u;
    var neg_inf_bits: u32 = 0xff800000u;
    let pos_inf = bitcast<f32>(pos_inf_bits);
    let neg_inf = bitcast<f32>(neg_inf_bits);
    let bg_sem = select(params.seg_bg_label & 0xFFu, (params.seg_bg_label & 0xFFu) << 16u, params.seg_type == 1u);

    if (params.tlas_node_count == 0u) {
        let miss_aux = select(0.0, params.ambient_temp, params.mode == 2u);
        out_hits[ray_idx] = RayHitOut(pos_inf, miss_aux, bg_sem, 0u);
        return;
    }

    var ray_origin = params.origin;
    var dir_world = vec3<f32>(1.0, 0.0, 0.0);
    var dt_s = 0.0;

    if (params.mode == 0u) {
        let j = ray_idx / params.width;
        let i = ray_idx - j * params.width;
        let az = params.h_min + f32(i) * params.h_step;
        let inc = params.v_min + f32(j) * params.v_step;
        let cos_inc = cos(inc);
        let dir_local = vec3<f32>(cos_inc * cos(az), cos_inc * sin(az), sin(inc));
        dir_world = normalize(
            params.basis_x * dir_local.x +
            params.basis_y * dir_local.y +
            params.basis_z * dir_local.z
        );
    } else if (params.mode == 1u) {
        let rt = ray_table[ray_idx];
        ray_origin = params.origin +
            params.basis_x * rt.origin_local.x +
            params.basis_y * rt.origin_local.y +
            params.basis_z * rt.origin_local.z;
        dir_world = normalize(
            params.basis_x * rt.dir_local.x +
            params.basis_y * rt.dir_local.y +
            params.basis_z * rt.dir_local.z
        );
        dt_s = rt.time_offset_s;
    } else {
        // Pinhole camera rays (top-down row order)
        let py = ray_idx / params.width;
        let px = ray_idx - py * params.width;
        let ndc_x = ((f32(px) + 0.5) / f32(params.width)) * 2.0 - 1.0;
        let ndc_y = 1.0 - ((f32(py) + 0.5) / f32(params.height)) * 2.0;
        let dir_local = normalize(vec3<f32>(1.0, -ndc_x * params.tan_half_h, ndc_y * params.tan_half_v));
        dir_world = normalize(
            params.basis_x * dir_local.x +
            params.basis_y * dir_local.y +
            params.basis_z * dir_local.z
        );
    }

    // For pinhole camera sensors (mode 2: Thermal/Segmentation/BBox), skip triangles closer than
    // near_clip so foreground clipped geometry does not block the camera. For Lidar (mode 0/1),
    // trace from 1e-4 and report -inf when best_t < range_min matching Ogre2 GpuRays.
    let t_min_trace = select(1e-4, max(1e-4, params.range_min), params.mode == 2u);
    let inv_world_dir = safe_inv_dir(dir_world);
    var best_t = params.range_max * 1.001 + 0.01;
    var hit_any = false;
    var best_aux = select(0.0, params.ambient_temp, params.mode == 2u);
    var best_sem: u32 = bg_sem;

    var stack: array<u32, 32>;
    var sp: u32 = 1u;
    stack[0] = 0u;

    while (sp > 0u) {
        sp -= 1u;
        let idx = stack[sp];
        let node = tlas_nodes[idx];
        if (hit_aabb(ray_origin, inv_world_dir, node.bmin, node.bmax, t_min_trace, best_t) >= best_t) {
            continue;
        }
        if (node.count > 0u) {
            for (var k: u32 = 0u; k < node.count; k += 1u) {
                let inst = tlas_instances[node.left_or_first + k];
                if ((inst.visibility_mask & params.visibility_mask) == 0u) {
                    continue;
                }
                var eff_orig = ray_origin;
                var eff_dir = dir_world;
                if (abs(dt_s) > 1e-9) {
                    // Rigid-body rolling-shutter compensation: transform ray by inverse motion over dt_s
                    eff_orig = eff_orig - inst.lin_vel_bevy * dt_s;
                    let w_vec = inst.ang_vel_bevy * (-dt_s);
                    let angle = length(w_vec);
                    if (angle > 1e-7) {
                        let axis = w_vec / angle;
                        let c = cos(angle);
                        let s = sin(angle);
                        let rel = eff_orig - inst.pivot_bevy;
                        eff_orig = inst.pivot_bevy + rel * c + cross(axis, rel) * s + axis * dot(axis, rel) * (1.0 - c);
                        eff_dir = eff_dir * c + cross(axis, eff_dir) * s + axis * dot(axis, eff_dir) * (1.0 - c);
                    }
                }
                let o_l = (inst.inv_world * vec4<f32>(eff_orig, 1.0)).xyz;
                let d_l = (inst.inv_world * vec4<f32>(eff_dir, 0.0)).xyz;
                let bh = trace_blas(o_l, d_l, inst.blas_node_offset, inst.blas_tri_offset, t_min_trace, best_t);
                if (bh.hit != 0u && bh.t < best_t) {
                    best_t = bh.t;
                    hit_any = true;
                    let ndotl = abs(dot(normalize(bh.normal_local), normalize(d_l)));
                    if (params.mode == 2u) {
                        if (inst.has_temperature != 0u) {
                            best_aux = inst.temperature + params.heat_source_temp_range * (ndotl - 0.5);
                        } else {
                            best_aux = params.ambient_temp + params.ambient_temp_range * (ndotl - 0.5);
                        }
                    } else if (inst.has_laser_retro != 0u) {
                        best_aux = inst.reflectivity;
                    } else {
                        best_aux = inst.reflectivity * max(0.15, ndotl);
                    }
                    if (inst.semantic_label == 0u) {
                        best_sem = bg_sem;
                    } else if (params.seg_type == 1u) {
                        best_sem = ((inst.semantic_label & 0xFFu) << 16u) | (inst.instance_id & 0xFFFFu);
                    } else {
                        best_sem = inst.semantic_label & 0xFFu;
                    }
                }
            }
        } else {
            let left = node.left_or_first;
            let right = left + 1u;
            let dl = hit_aabb(ray_origin, inv_world_dir, tlas_nodes[left].bmin, tlas_nodes[left].bmax, t_min_trace, best_t);
            let dr = hit_aabb(ray_origin, inv_world_dir, tlas_nodes[right].bmin, tlas_nodes[right].bmax, t_min_trace, best_t);
            if (dl < dr) {
                if (dr < best_t && sp < 32u) { stack[sp] = right; sp += 1u; }
                if (dl < best_t && sp < 32u) { stack[sp] = left; sp += 1u; }
            } else {
                if (dl < best_t && sp < 32u) { stack[sp] = left; sp += 1u; }
                if (dr < best_t && sp < 32u) { stack[sp] = right; sp += 1u; }
            }
        }
    }

    if (!hit_any || best_t > params.range_max) {
        let miss_aux = select(0.0, params.ambient_temp, params.mode == 2u);
        out_hits[ray_idx] = RayHitOut(pos_inf, miss_aux, bg_sem, 0u);
    } else if (best_t < params.range_min) {
        let near_aux = select(0.0, best_aux, params.mode == 2u);
        out_hits[ray_idx] = RayHitOut(neg_inf, near_aux, best_sem, 0u);
    } else {
        out_hits[ray_idx] = RayHitOut(best_t, best_aux, best_sem, 0u);
    }
}
"#;

// ============================================================================
// GPU POD Structs
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
struct V2RgbdDepthParams {
    width: u32,
    height: u32,
    near_plane: f32,
    depth_near: f32,
    depth_far_sq: f32,
    fx: f32,
    fy: f32,
    cx: f32,
    cy: f32,
    _p0: f32,
    _p1: f32,
    _p2: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct V2BvhNode {
    pub bmin: [f32; 3],
    pub left_or_first: u32,
    pub bmax: [f32; 3],
    pub count: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct V2Tri {
    pub v0: [f32; 3],
    pub _p0: f32,
    pub e1: [f32; 3],
    pub _p1: f32,
    pub e2: [f32; 3],
    pub _p2: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct V2WideAngleParams {
    width: u32,
    height: u32,
    row_stride_u32: u32,
    lens_fun: u32,
    c1: f32,
    c2: f32,
    c3: f32,
    f_eff: f32,
    cut_radius: f32,
    bg_r: f32,
    bg_g: f32,
    bg_b: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct V2GpuInstance {
    pub inv_world: [[f32; 4]; 4],
    pub blas_node_offset: u32,
    pub blas_tri_offset: u32,
    pub visibility_mask: u32,
    pub semantic_label: u32,
    pub temperature: f32,
    pub reflectivity: f32,
    pub instance_id: u32,
    pub has_temperature: u32,
    pub lin_vel_bevy: [f32; 3],
    pub has_laser_retro: u32,
    pub ang_vel_bevy: [f32; 3],
    pub _p1: f32,
    pub pivot_bevy: [f32; 3],
    pub _p2: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct V2RayTableEntry {
    origin_local: [f32; 3],
    time_offset_s: f32,
    dir_local: [f32; 3],
    _pad: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct V2TraceParams {
    origin: [f32; 3],
    range_min: f32,
    basis_x: [f32; 3],
    range_max: f32,
    basis_y: [f32; 3],
    h_min: f32,
    basis_z: [f32; 3],
    h_step: f32,
    width: u32,
    height: u32,
    v_min: f32,
    v_step: f32,
    tlas_node_count: u32,
    ray_count: u32,
    mode: u32,
    visibility_mask: u32,
    tan_half_h: f32,
    tan_half_v: f32,
    ambient_temp: f32,
    seg_type: u32,
    seg_bg_label: u32,
    ambient_temp_range: f32,
    heat_source_temp_range: f32,
    _pad_extra: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
struct V2RayHitOut {
    distance: f32,
    aux: f32,
    semantic_id: u32,
    return_index: u32,
}

// ============================================================================
// Configuration & Transport
// ============================================================================

/// Static rectangular LTC area light passed on CLI (e.g. extracted from legacy
/// `warehouse_bevy.sdf` `<rect_light>` blocks by `run_with_remote_bevy.sh`).
#[derive(Clone, Debug)]
pub struct V2RectLightSpec {
    pub pose: [f32; 6], // x, y, z, roll, pitch, yaw (Gazebo Z-up)
    pub width: f32,
    pub height: f32,
    pub color: [f32; 3],
    pub intensity: f32,
    pub range: f32,
}

#[derive(Clone, Default)]
pub struct V2ServerConfig {
    pub session: String,
    pub endpoint: String,
    pub width: u32,
    pub height: u32,
    pub target_fps: f64,
    pub client_timeout_sec: f64,
    pub enable_default_viewport: bool,
    pub screenshot_out: Option<PathBuf>,
    pub screenshot_after_frames: u64,
    pub exit_after_screenshot: bool,
    pub camera_pose_override: Option<[f32; 6]>,
    pub camera_hfov: f32,
    pub max_frames: u64,
    pub verbose: bool,
    pub rect_lights: Vec<V2RectLightSpec>,
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) preopened_transport: Option<Arc<Mutex<Option<V2Transport>>>>,
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) inproc_pool_allocator: Option<Arc<dyn InProcPoolAllocator>>,
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) external_stop: Option<Arc<AtomicBool>>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum RpcKind {
    Handshake,
    Snapshot,
    SceneMeta,
    RayPick,
    SensorBatch,
    ViewportConfig,
    AssetBlob,
    RendererSettings,
}

pub(crate) struct PendingRpc {
    pub(crate) kind: RpcKind,
    pub(crate) payload: Vec<u8>,
    pub(crate) reply_tx: Sender<Vec<Vec<u8>>>,
    #[allow(dead_code)]
    pub(crate) rx_at: Instant,
    #[allow(dead_code)]
    pub(crate) is_inproc: bool,
}

#[cfg(not(target_arch = "wasm32"))]
static SENSOR_PROF_ENABLED: OnceLock<bool> = OnceLock::new();
#[cfg(not(target_arch = "wasm32"))]
fn sensor_prof_enabled() -> bool {
    *SENSOR_PROF_ENABLED.get_or_init(|| {
        std::env::var("GZ_BEVY_PROFILE_SENSORS")
            .ok()
            .is_some_and(|v| v == "1" || v.eq_ignore_ascii_case("true"))
    })
}

#[cfg(not(target_arch = "wasm32"))]
static LAST_SYNC_OVERRIDES_US: AtomicU64 = AtomicU64::new(0);

// Fine-grained Bevy stage timestamps (nanoseconds since PROF_EPOCH, active only when GZ_BEVY_PROFILE_SENSORS=1)
#[cfg(not(target_arch = "wasm32"))]
static PROF_EPOCH: OnceLock<Instant> = OnceLock::new();
#[cfg(not(target_arch = "wasm32"))]
static PROF_T_UPDATE_END: AtomicU64 = AtomicU64::new(0);
#[cfg(not(target_arch = "wasm32"))]
static PROF_T_MAIN_LAST: AtomicU64 = AtomicU64::new(0);
#[cfg(not(target_arch = "wasm32"))]
static PROF_T_PREPARE_START: AtomicU64 = AtomicU64::new(0);
#[cfg(not(target_arch = "wasm32"))]
static PROF_T_QUEUE_START: AtomicU64 = AtomicU64::new(0);
#[cfg(not(target_arch = "wasm32"))]
static PROF_T_GRAPH_BEGIN: AtomicU64 = AtomicU64::new(0);
#[cfg(not(target_arch = "wasm32"))]
static PROF_T_GRAPH_SUBMIT: AtomicU64 = AtomicU64::new(0);
#[cfg(not(target_arch = "wasm32"))]
static PROF_STAGE_PRINTED: AtomicBool = AtomicBool::new(false);

#[cfg(not(target_arch = "wasm32"))]
#[inline]
fn prof_now_ns() -> u64 {
    PROF_EPOCH.get_or_init(Instant::now).elapsed().as_nanos() as u64
}

#[cfg(not(target_arch = "wasm32"))]
fn prof_mark_main_last_system() {
    if sensor_prof_enabled() {
        PROF_T_MAIN_LAST.store(prof_now_ns(), Ordering::Relaxed);
    }
}
#[cfg(not(target_arch = "wasm32"))]
fn prof_mark_prepare_start_system() {
    if sensor_prof_enabled() {
        PROF_T_PREPARE_START.store(prof_now_ns(), Ordering::Relaxed);
    }
}
#[cfg(not(target_arch = "wasm32"))]
fn prof_mark_queue_start_system() {
    if sensor_prof_enabled() {
        PROF_T_QUEUE_START.store(prof_now_ns(), Ordering::Relaxed);
    }
}
#[cfg(not(target_arch = "wasm32"))]
fn prof_mark_graph_begin_system() {
    if sensor_prof_enabled() {
        PROF_T_GRAPH_BEGIN.store(prof_now_ns(), Ordering::Relaxed);
    }
}
#[cfg(not(target_arch = "wasm32"))]
fn prof_mark_graph_submit_system() {
    if sensor_prof_enabled() {
        PROF_T_GRAPH_SUBMIT.store(prof_now_ns(), Ordering::Relaxed);
    }
}

#[cfg(not(target_arch = "wasm32"))]
#[derive(Clone, Default)]
pub struct SensorBatchProfSample {
    pub update_done_at: Option<Instant>,
    pub wake_us: u64,
    pub deltas_us: u64,
    pub bvh_us: u64,
    pub compute_us: u64,
    pub raster_setup_us: u64,
    pub sync_overrides_us: u64,
    pub render_graph_us: u64,
    pub gpu_submit_us: u64,
    pub gpu_wait_us: u64,
    pub cpu_unpack_us: u64,
    pub proto_encode_us: u64,
    pub payload_bytes: usize,
    pub n_raster: usize,
    pub n_compute: usize,
    pub vp_active: usize,
    pub flush_waited: bool,
    pub tlas_rebuilt: bool,
}

#[cfg(not(target_arch = "wasm32"))]
#[derive(Default)]
struct SensorProfAgg {
    count: u64,
    last_reply_done: Option<Instant>,
    inter_batch_us: u64,
    wake_us: u64,
    deltas_us: u64,
    bvh_us: u64,
    compute_us: u64,
    raster_setup_us: u64,
    sync_overrides_us: u64,
    render_graph_us: u64,
    gpu_submit_us: u64,
    gpu_wait_us: u64,
    cpu_unpack_us: u64,
    proto_encode_us: u64,
    zshim_reply_us: u64,
    server_e2e_us: u64,
    payload_bytes: u64,
    n_raster: u64,
    n_compute: u64,
    vp_active_batches: u64,
    flush_batches: u64,
    tlas_rebuilds: u64,
}

#[cfg(not(target_arch = "wasm32"))]
static SENSOR_PROF_STATE: OnceLock<Mutex<(Option<SensorBatchProfSample>, SensorProfAgg)>> =
    OnceLock::new();

#[cfg(not(target_arch = "wasm32"))]
fn sensor_prof_record_stage(sample: SensorBatchProfSample) {
    if !sensor_prof_enabled() {
        return;
    }
    let m = SENSOR_PROF_STATE.get_or_init(|| Mutex::new((None, SensorProfAgg::default())));
    if let Ok(mut g) = m.lock() {
        g.0 = Some(sample);
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn sensor_prof_finish_reply(rx_at: Instant, zshim_reply_us: u64) {
    if !sensor_prof_enabled() {
        return;
    }
    let now = Instant::now();
    let e2e_us = rx_at.elapsed().as_micros() as u64;
    let m = SENSOR_PROF_STATE.get_or_init(|| Mutex::new((None, SensorProfAgg::default())));
    if let Ok(mut g) = m.lock() {
        let sample = g.0.take().unwrap_or_default();
        let agg = &mut g.1;
        if let Some(prev) = agg.last_reply_done {
            agg.inter_batch_us += rx_at.saturating_duration_since(prev).as_micros() as u64;
        }
        agg.last_reply_done = Some(now);
        agg.count += 1;
        agg.wake_us += sample.wake_us;
        agg.deltas_us += sample.deltas_us;
        agg.bvh_us += sample.bvh_us;
        agg.compute_us += sample.compute_us;
        agg.raster_setup_us += sample.raster_setup_us;
        agg.sync_overrides_us += sample.sync_overrides_us;
        agg.render_graph_us += sample.render_graph_us;
        agg.gpu_submit_us += sample.gpu_submit_us;
        agg.gpu_wait_us += sample.gpu_wait_us;
        agg.cpu_unpack_us += sample.cpu_unpack_us;
        agg.proto_encode_us += sample.proto_encode_us;
        agg.zshim_reply_us += zshim_reply_us;
        agg.server_e2e_us += e2e_us;
        agg.payload_bytes += sample.payload_bytes as u64;
        agg.n_raster += sample.n_raster as u64;
        agg.n_compute += sample.n_compute as u64;
        if sample.vp_active > 0 {
            agg.vp_active_batches += 1;
        }
        if sample.flush_waited {
            agg.flush_batches += 1;
        }
        if sample.tlas_rebuilt {
            agg.tlas_rebuilds += 1;
        }
        if agg.count >= 60 {
            let n = agg.count as f64;
            let ms = |u: u64| (u as f64) / (n * 1000.0);
            let sensors = (agg.n_raster + agg.n_compute) as f64;
            let e2e_per_sensor = if sensors > 0.0 {
                (agg.server_e2e_us as f64) / (sensors * 1000.0)
            } else {
                0.0
            };
            let total_cycle_ms = ms(agg.server_e2e_us + agg.inter_batch_us);
            eprintln!(
                "[bevy-v2-prof] n={} (raster={} compute={} vp_active={} flush={} tlas={}) | cycle={:.2}ms (srv={:.2}ms [{:.2}ms/s] + client_gap={:.2}ms) | wake={:.2} deltas={:.2} bvh={:.2} compute={:.2} rsetup={:.2} sync_ov={:.2} rgraph={:.2} gsubmit={:.2} gwait={:.2} unpack={:.2} enc={:.2} zreply={:.2} | payload={:.0}KB",
                agg.count,
                agg.n_raster,
                agg.n_compute,
                agg.vp_active_batches,
                agg.flush_batches,
                agg.tlas_rebuilds,
                total_cycle_ms,
                ms(agg.server_e2e_us),
                e2e_per_sensor,
                ms(agg.inter_batch_us),
                ms(agg.wake_us),
                ms(agg.deltas_us),
                ms(agg.bvh_us),
                ms(agg.compute_us),
                ms(agg.raster_setup_us),
                ms(agg.sync_overrides_us),
                ms(agg.render_graph_us),
                ms(agg.gpu_submit_us),
                ms(agg.gpu_wait_us),
                ms(agg.cpu_unpack_us),
                ms(agg.proto_encode_us),
                ms(agg.zshim_reply_us),
                (agg.payload_bytes as f64) / (n * 1024.0),
            );
            let last = agg.last_reply_done;
            *agg = SensorProfAgg::default();
            agg.last_reply_done = last;
        }
    }
}

/// Condvar wake signal triggered whenever ANY Zenoh subscriber or queryable receives work.
#[cfg(not(target_arch = "wasm32"))]
#[derive(Default)]
pub(crate) struct WakeSignal {
    mtx: Mutex<bool>,
    cv: Condvar,
}

#[cfg(not(target_arch = "wasm32"))]
impl WakeSignal {
    pub(crate) fn notify(&self) {
        if let Ok(mut guard) = self.mtx.lock() {
            *guard = true;
            self.cv.notify_one();
        }
    }

    fn wait_timeout(&self, dur: Duration) {
        if let Ok(mut guard) = self.mtx.lock() {
            if !*guard {
                let (mut g, _) = self.cv.wait_timeout(guard, dur).unwrap_or_else(|e| e.into_inner());
                *g = false;
            } else {
                *guard = false;
            }
        }
    }
}

/// Dual-homed publisher supporting `InProcBus`, `Zenoh`, or BOTH simultaneously.
#[cfg(not(target_arch = "wasm32"))]
pub(crate) struct V2Publisher {
    zenoh: Option<ZenohPublisher>,
    inproc: Option<(InProcApiHandle, String, String)>,
}

#[cfg(not(target_arch = "wasm32"))]
impl V2Publisher {
    pub(crate) fn publish(&self, data: &[u8], prefer_shm: bool) {
        if let Some((ref api, ref bus, ref topic)) = self.inproc {
            let _ = api.publish(bus, topic, data);
        }
        if let Some(ref z) = self.zenoh {
            z.publish(data, prefer_shm);
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
pub(crate) struct V2Transport {
    session: Option<ZenohSession>,
    inproc: Option<(InProcApiHandle, String)>,
    wake: Arc<WakeSignal>,
    stopping: Arc<AtomicBool>,
    reply_buf_pool: Arc<Mutex<Vec<Vec<u8>>>>,
    _inproc_queryables: Vec<InProcQueryable>,
    _inproc_delta_sub: Option<InProcSubscription>,
    _inproc_disconnect_sub: Option<InProcSubscription>,
    _queryables: Vec<ZenohQueryable>,
    _delta_sub: Option<ZenohWakeSubscriber>,
    _disconnect_sub: Option<ZenohWakeSubscriber>,
    sensor_batch_rx: Receiver<PendingRpc>,
    handshake_rx: Receiver<PendingRpc>,
    ctrl_rpc_rx: Receiver<PendingRpc>,
    delta_rx: Receiver<ReceivedSample>,
    disconnect_rx: Receiver<ReceivedSample>,
}

#[cfg(not(target_arch = "wasm32"))]
fn take_pooled_reply_buf(pool: &Arc<Mutex<Vec<Vec<u8>>>>, min_cap: usize) -> Vec<u8> {
    if let Ok(mut g) = pool.lock() {
        if let Some(mut v) = g.pop() {
            v.clear();
            if v.capacity() < min_cap {
                v.reserve(min_cap - v.capacity());
            }
            return v;
        }
    }
    Vec::with_capacity(min_cap)
}

#[cfg(not(target_arch = "wasm32"))]
fn return_pooled_reply_buf(pool: &Arc<Mutex<Vec<Vec<u8>>>>, mut buf: Vec<u8>) {
    if buf.capacity() < 65536 {
        return;
    }
    buf.clear();
    if let Ok(mut g) = pool.lock() {
        if g.len() < 4 {
            g.push(buf);
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl V2Transport {
    fn open(session_name: &str, endpoint: &str) -> Option<Self> {
        Self::open_with_inproc(session_name, endpoint, None, None, None)
    }

    pub(crate) fn open_with_inproc(
        session_name: &str,
        endpoint: &str,
        inproc_api: Option<InProcApiHandle>,
        external_stop: Option<Arc<AtomicBool>>,
        external_wake: Option<Arc<WakeSignal>>,
    ) -> Option<Self> {
        let (inproc_bus_opt, zenoh_ep_opt) = parse_v2_endpoint(endpoint);
        if inproc_bus_opt.is_some() && inproc_api.is_none() {
            error!(
                "[bevy-v2] Endpoint '{}' requires gz_inproc_api_t (embedded mode)",
                endpoint
            );
            return None;
        }

        let session = if let Some(ref z_ep) = zenoh_ep_opt {
            Some(ZenohSession::open(z_ep, true, 64 * 1024 * 1024)?)
        } else {
            None
        };

        let wake = external_wake.unwrap_or_else(|| Arc::new(WakeSignal::default()));
        let stopping = external_stop.unwrap_or_else(|| Arc::new(AtomicBool::new(false)));
        let reply_buf_pool: Arc<Mutex<Vec<Vec<u8>>>> = Arc::new(Mutex::new(Vec::new()));

        let (sensor_tx, sensor_batch_rx) = unbounded::<PendingRpc>();
        let (handshake_tx, handshake_rx) = unbounded::<PendingRpc>();
        let (ctrl_tx, ctrl_rpc_rx) = unbounded::<PendingRpc>();
        let (delta_tx, delta_rx) = unbounded::<ReceivedSample>();
        let (disconnect_tx, disconnect_rx) = unbounded::<ReceivedSample>();

        let rpc_specs: [(String, RpcKind, Sender<PendingRpc>); 8] = [
            (topics::handshake_query(session_name), RpcKind::Handshake, handshake_tx),
            (topics::snapshot_query(session_name), RpcKind::Snapshot, ctrl_tx.clone()),
            (topics::scene_meta_query(session_name), RpcKind::SceneMeta, ctrl_tx.clone()),
            (topics::ray_pick_query(session_name), RpcKind::RayPick, ctrl_tx.clone()),
            (topics::sensor_batch_query(session_name), RpcKind::SensorBatch, sensor_tx),
            (topics::viewport_config_query(session_name), RpcKind::ViewportConfig, ctrl_tx.clone()),
            (topics::asset_blob_query(session_name), RpcKind::AssetBlob, ctrl_tx.clone()),
            (topics::renderer_settings_query(session_name), RpcKind::RendererSettings, ctrl_tx),
        ];

        // 1. Register InProcBus queryables & subscribers if `inproc://<bus>` is enabled
        let mut inproc_queryables = Vec::new();
        let mut inproc_delta_sub = None;
        let mut inproc_disconnect_sub = None;
        let inproc_state = if let (Some(api), Some(bus)) = (inproc_api, inproc_bus_opt) {
            for (key, kind, tx) in &rpc_specs {
                let wake_c = wake.clone();
                let stop_c = stopping.clone();
                let pool_c = reply_buf_pool.clone();
                let tx_c = tx.clone();
                let kind_c = *kind;
                let Some(q) = api.declare_queryable(&bus, key, move |req_data, timeout_ms, send_reply| {
                    if stop_c.load(Ordering::Acquire) {
                        return;
                    }
                    let rx_at = Instant::now();
                    let (rtx, rrx) = bounded::<Vec<Vec<u8>>>(1);
                    let rpc = PendingRpc {
                        kind: kind_c,
                        payload: req_data.to_vec(),
                        reply_tx: rtx,
                        rx_at,
                        is_inproc: true,
                    };
                    if tx_c.send(rpc).is_err() {
                        return;
                    }
                    wake_c.notify();
                    let wait_ms = if timeout_ms == 0 {
                        30_000
                    } else {
                        timeout_ms.clamp(50, 60_000)
                    };
                    let deadline = Instant::now() + Duration::from_millis(wait_ms);
                    while Instant::now() < deadline {
                        if stop_c.load(Ordering::Acquire) {
                            return;
                        }
                        let rem = deadline
                            .saturating_duration_since(Instant::now())
                            .min(Duration::from_millis(20));
                        match rrx.recv_timeout(rem) {
                            Ok(chunks) => {
                                let t_rep = Instant::now();
                                for chunk in chunks {
                                    let _ = send_reply(&chunk);
                                    if kind_c == RpcKind::SensorBatch {
                                        return_pooled_reply_buf(&pool_c, chunk);
                                    }
                                }
                                if kind_c == RpcKind::SensorBatch {
                                    sensor_prof_finish_reply(rx_at, t_rep.elapsed().as_micros() as u64);
                                }
                                return;
                            }
                            Err(crossbeam_channel::RecvTimeoutError::Timeout) => continue,
                            Err(crossbeam_channel::RecvTimeoutError::Disconnected) => return,
                        }
                    }
                }) else {
                    error!("[bevy-v2] Failed to register InProcBus queryable '{key}' on bus '{bus}'");
                    return None;
                };
                inproc_queryables.push(q);
            }

            let d_tx = delta_tx.clone();
            let wake_d = wake.clone();
            inproc_delta_sub = api.subscribe(&bus, &topics::scene_delta_pub(session_name), move |data| {
                let _ = d_tx.send(ReceivedSample {
                    data: data.to_vec(),
                    is_shm: false,
                });
                wake_d.notify();
            });
            if inproc_delta_sub.is_none() {
                error!("[bevy-v2] Failed to subscribe to InProcBus scene_delta on bus '{bus}'");
                return None;
            }

            let dc_tx = disconnect_tx.clone();
            let wake_dc = wake.clone();
            inproc_disconnect_sub =
                api.subscribe(&bus, &topics::client_disconnect_pub(session_name), move |data| {
                    let _ = dc_tx.send(ReceivedSample {
                        data: data.to_vec(),
                        is_shm: false,
                    });
                    wake_dc.notify();
                });
            if inproc_disconnect_sub.is_none() {
                error!("[bevy-v2] Failed to subscribe to InProcBus client_disconnect on bus '{bus}'");
                return None;
            }

            Some((api, bus))
        } else {
            None
        };

        // 2. Register Zenoh queryables & subscribers if external Zenoh endpoint is enabled
        let mut queryables = Vec::new();
        let mut delta_sub = None;
        let mut disconnect_sub = None;
        if let Some(ref z_sess) = session {
            for (key, kind, tx) in &rpc_specs {
                let wake_c = wake.clone();
                let stop_c = stopping.clone();
                let pool_c = reply_buf_pool.clone();
                let tx_c = tx.clone();
                let kind_c = *kind;
                let Some(q) = z_sess.declare_queryable(key, move |req_data, send_reply| {
                    if stop_c.load(Ordering::Acquire) {
                        return;
                    }
                    let rx_at = Instant::now();
                    let (rtx, rrx) = bounded::<Vec<Vec<u8>>>(1);
                    let rpc = PendingRpc {
                        kind: kind_c,
                        payload: req_data.to_vec(),
                        reply_tx: rtx,
                        rx_at,
                        is_inproc: false,
                    };
                    if tx_c.send(rpc).is_err() {
                        return;
                    }
                    wake_c.notify();
                    let deadline = Instant::now() + Duration::from_secs(30);
                    while Instant::now() < deadline {
                        if stop_c.load(Ordering::Acquire) {
                            return;
                        }
                        match rrx.recv_timeout(Duration::from_millis(50)) {
                            Ok(chunks) => {
                                let t_rep = Instant::now();
                                for chunk in chunks {
                                    send_reply(&chunk, chunk.len() >= 4096);
                                    if kind_c == RpcKind::SensorBatch {
                                        return_pooled_reply_buf(&pool_c, chunk);
                                    }
                                }
                                if kind_c == RpcKind::SensorBatch {
                                    sensor_prof_finish_reply(rx_at, t_rep.elapsed().as_micros() as u64);
                                }
                                return;
                            }
                            Err(crossbeam_channel::RecvTimeoutError::Timeout) => continue,
                            Err(crossbeam_channel::RecvTimeoutError::Disconnected) => return,
                        }
                    }
                }) else {
                    error!("[bevy-v2] Failed to register Zenoh v2 queryable '{key}'");
                    return None;
                };
                queryables.push(q);
            }

            let wake_d = wake.clone();
            let (z_dsub, z_drx) = z_sess.declare_subscriber_with_wake(
                &topics::scene_delta_pub(session_name),
                move || wake_d.notify(),
            )?;
            // Forward Zenoh subscriber samples into the unified delta channel cleanly via a tiny
            // helper only when dual-homed; in pure Zenoh mode we avoid any extra thread!
            if inproc_state.is_some() {
                let d_tx = delta_tx;
                let wake_f = wake.clone();
                std::thread::Builder::new()
                    .name(format!("gz-bevy-zdelta-{session_name}"))
                    .spawn(move || {
                        while let Ok(s) = z_drx.recv() {
                            if d_tx.send(s).is_err() {
                                break;
                            }
                            wake_f.notify();
                        }
                    })
                    .ok()?;
                let wake_dc = wake.clone();
                let (z_dcsub, z_dcrx) = z_sess.declare_subscriber_with_wake(
                    &topics::client_disconnect_pub(session_name),
                    move || wake_dc.notify(),
                )?;
                let dc_tx = disconnect_tx;
                let wake_dcf = wake.clone();
                std::thread::Builder::new()
                    .name(format!("gz-bevy-zdc-{session_name}"))
                    .spawn(move || {
                        while let Ok(s) = z_dcrx.recv() {
                            if dc_tx.send(s).is_err() {
                                break;
                            }
                            wake_dcf.notify();
                        }
                    })
                    .ok()?;
                delta_sub = Some(z_dsub);
                disconnect_sub = Some(z_dcsub);
            } else {
                let wake_dc = wake.clone();
                let (z_dcsub, z_dcrx) = z_sess.declare_subscriber_with_wake(
                    &topics::client_disconnect_pub(session_name),
                    move || wake_dc.notify(),
                )?;
                info!(
                    "[bevy-v2] Ready: session='{}' endpoint='{}' (Wire Protocol v2 + Tier 1 CPU SHM Ring)",
                    session_name, endpoint
                );
                return Some(Self {
                    session,
                    inproc: None,
                    wake,
                    stopping,
                    reply_buf_pool,
                    _inproc_queryables: Vec::new(),
                    _inproc_delta_sub: None,
                    _inproc_disconnect_sub: None,
                    _queryables: queryables,
                    _delta_sub: Some(z_dsub),
                    _disconnect_sub: Some(z_dcsub),
                    sensor_batch_rx,
                    handshake_rx,
                    ctrl_rpc_rx,
                    delta_rx: z_drx,
                    disconnect_rx: z_dcrx,
                });
            }
        }

        info!(
            "[bevy-v2] Ready: session='{}' endpoint='{}' (inproc={}, zenoh={})",
            session_name,
            endpoint,
            inproc_state.is_some(),
            session.is_some(),
        );

        Some(Self {
            session,
            inproc: inproc_state,
            wake,
            stopping,
            reply_buf_pool,
            _inproc_queryables: inproc_queryables,
            _inproc_delta_sub: inproc_delta_sub,
            _inproc_disconnect_sub: inproc_disconnect_sub,
            _queryables: queryables,
            _delta_sub: delta_sub,
            _disconnect_sub: disconnect_sub,
            sensor_batch_rx,
            handshake_rx,
            ctrl_rpc_rx,
            delta_rx,
            disconnect_rx,
        })
    }

    fn has_inproc(&self) -> bool {
        self.inproc.is_some()
    }

    fn declare_publisher_ex(&self, key_expr: &str, block_on_congestion: bool) -> Option<V2Publisher> {
        let zenoh = self
            .session
            .as_ref()
            .and_then(|s| s.declare_publisher_ex(key_expr, block_on_congestion));
        let inproc = self
            .inproc
            .as_ref()
            .map(|(api, bus)| (*api, bus.clone(), key_expr.to_string()));
        if zenoh.is_none() && inproc.is_none() {
            None
        } else {
            Some(V2Publisher { zenoh, inproc })
        }
    }

    fn has_pending_work(&self) -> bool {
        !self.sensor_batch_rx.is_empty()
            || !self.handshake_rx.is_empty()
            || !self.ctrl_rpc_rx.is_empty()
            || !self.delta_rx.is_empty()
            || !self.disconnect_rx.is_empty()
    }

    /// Work that requires an immediate wakeup even between paced viewport frames
    /// (RPCs waiting on a synchronous reply or client disconnects). Async
    /// `SceneDeltaBatch` packets coalesce and apply right at the next viewport
    /// frame so they never cause spurious `Camera::is_active = false` ticks that
    /// disrupt Bevy's TAA history ping-pong.
    fn has_urgent_work(&self) -> bool {
        !self.sensor_batch_rx.is_empty()
            || !self.handshake_rx.is_empty()
            || !self.ctrl_rpc_rx.is_empty()
            || !self.disconnect_rx.is_empty()
    }
}

/// Returns true when a `SceneDeltaBatch` mutates entity/component structure and
/// needs a deferred flush tick before subsequent RPCs or renders inspect it.
/// Pure `TransformUpdate`s and `is_viewport` camera sync batches update existing
/// components in-place before `PostUpdate::TransformPropagate` on the same tick.
#[cfg(test)]
fn delta_needs_structural_flush(b: &SceneDeltaBatch) -> bool {
    b.clear_namespace
        || !b.nodes.is_empty()
        || !b.destroy_nodes.is_empty()
        || !b.dynamic_geoms.is_empty()
        || !b.destroy_dynamic_geoms.is_empty()
        || !b.lights.is_empty()
        || !b.destroy_lights.is_empty()
        || !b.destroy_sensors.is_empty()
        || b.sensors.iter().any(|s| !s.is_viewport)
}

/// Returns true when a viewport camera must reset Bevy's TAA history on `cur_fc`.
/// Bevy's TAA selects read/write ping-pong buffers via `FrameCount % 2` and evicts
/// unused `TextureCache` entries after 3 inactive ticks, so any non-consecutive
/// render (first frame, resize, or after an inactive pause) must reset history.
#[cfg(not(target_arch = "wasm32"))]
#[inline]
fn taa_needs_reset_for_frame(last_rendered_frame_count: Option<u32>, cur_fc: u32) -> bool {
    !last_rendered_frame_count.is_some_and(|prev| cur_fc.wrapping_sub(prev) == 1)
}

#[cfg(not(target_arch = "wasm32"))]
impl Drop for V2Transport {
    fn drop(&mut self) {
        self.stopping.store(true, Ordering::Release);
        self.wake.notify();
    }
}

// ============================================================================
// Coordinate, Visibility, Material, Light & Asset Helpers
// ============================================================================

/// Map Gazebo 32-bit `visibility_mask` onto Bevy `RenderLayers` (single inline `u64`),
/// swapping bit 0 (`GZ_VISIBILITY_GUI`) and bit 1 (`GZ_VISIBILITY_SELECTABLE`) so that
/// normal world objects + Bevy default lights + unloaded glTF children naturally inhabit Layer 0,
/// while GUI-only overlays (`0x0000_0001`) inhabit Layer 1 (invisible to sensor cameras `0x0FFF_FFFE`).
pub fn visibility_mask_to_render_layers(mask: u32) -> RenderLayers {
    if mask == 0 {
        return RenderLayers::none();
    }
    let mut layers = RenderLayers::none();
    if (mask & (1u32 << 1)) != 0 {
        layers = layers.with(0);
    }
    if (mask & (1u32 << 0)) != 0 {
        layers = layers.with(1);
    }
    for bit in 2..32usize {
        if (mask & (1u32 << bit)) != 0 {
            layers = layers.with(bit);
        }
    }
    layers
}

pub(crate) fn all_render_layers() -> RenderLayers {
    visibility_mask_to_render_layers(0xFFFF_FFFF)
}

/// True when a Gazebo `visibility_mask` targets GUI-only overlays (`GZ_VISIBILITY_GUI == 0x1`)
/// with no world/sensor visibility bits set.
#[inline]
pub(crate) fn is_gui_only_visibility(mask: u32) -> bool {
    mask != 0 && (mask & !GZ_VISIBILITY_GUI) == 0
}

/// Dedicated Bevy `RenderLayers` indices strictly outside Gazebo's 32-bit visibility
/// mask (`0..31`) used exclusively for true X-ray (`depth_check_enabled == false`) overlays:
/// - Layer 32 (`XRAY_GUI_OVERLAY_LAYER`): GUI-only X-ray helpers (COM, inertia, joints,
///   axes, transform gizmos, selection wireframes, force arrows).
/// - Layer 33 (`XRAY_WORLD_OVERLAY_LAYER`): non-GUI X-ray overlays.
///
/// Rendered cleanly on top of all 3D geometry by each viewport's paired X-ray overlay camera
/// (`ClearColorConfig::Custom(Color::NONE)` + `ALPHA_BLENDING`), and 100% invisible to every
/// RGB/Depth/RGB-D/Thermal/Segmentation/Lidar sensor camera!
pub(crate) const XRAY_GUI_OVERLAY_LAYER: usize = 32;
pub(crate) const XRAY_WORLD_OVERLAY_LAYER: usize = 33;

/// Compute the effective Bevy `RenderLayers` for a visual or dynamic geometry, routing
/// `depth_check_enabled == false` objects onto the dedicated X-ray overlay pass (Layer 32/33)
/// while keeping normal depth-tested objects on Gazebo layers `0..31`.
pub(crate) fn compute_effective_render_layers(
    visibility_mask: u32,
    depth_check_enabled: bool,
) -> RenderLayers {
    if visibility_mask == 0 {
        return RenderLayers::none();
    }
    if !depth_check_enabled {
        if is_gui_only_visibility(visibility_mask) {
            RenderLayers::layer(XRAY_GUI_OVERLAY_LAYER)
        } else {
            RenderLayers::layer(XRAY_WORLD_OVERLAY_LAYER)
        }
    } else {
        visibility_mask_to_render_layers(visibility_mask)
    }
}

/// Overlay camera `RenderLayers` matching a viewport's Gazebo `visibility_mask`.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) fn viewport_overlay_render_layers(visibility_mask: u32) -> RenderLayers {
    if (visibility_mask & GZ_VISIBILITY_GUI) != 0 {
        RenderLayers::layer(XRAY_GUI_OVERLAY_LAYER).with(XRAY_WORLD_OVERLAY_LAYER)
    } else {
        RenderLayers::layer(XRAY_WORLD_OVERLAY_LAYER)
    }
}

/// Effective visibility mask for non-viewport sensors: guarantees `GZ_VISIBILITY_GUI` (bit 0 /
/// Bevy layer 1) is always masked OFF so UI overlays never leak into RGB/Depth/Lidar/Thermal/Seg.
#[inline]
pub(crate) fn effective_sensor_visibility_mask(mask: u32) -> u32 {
    let base = if mask == 0 { GZ_VISIBILITY_ALL } else { mask };
    base & !GZ_VISIBILITY_GUI
}

#[inline]
pub fn pose3d_to_gz_pos_rot(p: &Pose3d) -> (Vec3, Quat) {
    let q = Quat::from_xyzw(p.qx as f32, p.qy as f32, p.qz as f32, p.qw as f32);
    let rot = if q.length_squared() > 1e-10 {
        q.normalize()
    } else {
        Quat::IDENTITY
    };
    (Vec3::new(p.px as f32, p.py as f32, p.pz as f32), rot)
}

#[inline]
fn pose3d_approx_eq(a: &Pose3d, b: &Pose3d) -> bool {
    const EPS: f64 = 1e-7;
    if (a.px - b.px).abs() > EPS || (a.py - b.py).abs() > EPS || (a.pz - b.pz).abs() > EPS {
        return false;
    }
    let same_sign = (a.qx - b.qx).abs() <= EPS
        && (a.qy - b.qy).abs() <= EPS
        && (a.qz - b.qz).abs() <= EPS
        && (a.qw - b.qw).abs() <= EPS;
    if same_sign {
        return true;
    }
    (a.qx + b.qx).abs() <= EPS
        && (a.qy + b.qy).abs() <= EPS
        && (a.qz + b.qz).abs() <= EPS
        && (a.qw + b.qw).abs() <= EPS
}

#[inline]
fn vec3d_approx_eq(a: &Vec3d, b: &Vec3d) -> bool {
    const EPS: f64 = 1e-7;
    (a.x - b.x).abs() <= EPS && (a.y - b.y).abs() <= EPS && (a.z - b.z).abs() <= EPS
}

#[inline]
pub fn gz_pose_to_bevy_camera_transform(pose: &Pose3d) -> Transform {
    let (p_gz, q_gz) = pose3d_to_gz_pos_rot(pose);
    let pos_bevy = gz_to_bevy_dir(p_gz);
    let fwd_bevy = gz_to_bevy_dir(q_gz * Vec3::X).normalize_or_zero();
    let up_bevy = gz_to_bevy_dir(q_gz * Vec3::Z).normalize_or_zero();
    if fwd_bevy.length_squared() < 1e-6 || up_bevy.length_squared() < 1e-6 {
        return Transform::from_translation(pos_bevy);
    }
    Transform::from_translation(pos_bevy).looking_to(fwd_bevy, up_bevy)
}

/// Exact inverse of [`gz_pose_to_bevy_camera_transform`]: convert a Bevy camera `Transform`
/// (`-Z` forward, `+Y` up) into a Gazebo Z-up camera `Pose3d` (`+X` forward, `+Y` left, `+Z` up).
#[inline]
pub fn bevy_camera_transform_to_gz_pose(tf: &Transform) -> Pose3d {
    let p_gz = bevy_to_gz_dir(tf.translation);
    let fwd_gz = bevy_to_gz_dir(tf.forward().as_vec3()).normalize_or(Vec3::X);
    let left_gz = bevy_to_gz_dir(-tf.right().as_vec3()).normalize_or(Vec3::Y);
    let up_gz = bevy_to_gz_dir(tf.up().as_vec3()).normalize_or(Vec3::Z);
    let q_gz = Quat::from_mat3(&Mat3::from_cols(fwd_gz, left_gz, up_gz)).normalize();
    Pose3d {
        px: p_gz.x as f64,
        py: p_gz.y as f64,
        pz: p_gz.z as f64,
        qx: q_gz.x as f64,
        qy: q_gz.y as f64,
        qz: q_gz.z as f64,
        qw: q_gz.w as f64,
    }
}

#[inline]
pub fn gz_pose_to_bevy_basis(pose: &Pose3d) -> (Vec3, Vec3, Vec3, Vec3) {
    let (p_gz, q_gz) = pose3d_to_gz_pos_rot(pose);
    let origin = gz_to_bevy_dir(p_gz);
    let bx = gz_to_bevy_dir(q_gz * Vec3::X).normalize_or(Vec3::X);
    let by = gz_to_bevy_dir(q_gz * Vec3::Y).normalize_or(Vec3::NEG_Z);
    let bz = gz_to_bevy_dir(q_gz * Vec3::Z).normalize_or(Vec3::Y);
    (origin, bx, by, bz)
}

/// Compute a world-space Gazebo camera pick ray `(origin_gz, dir_gz)` from camera pose + `(u, v)`.
/// Matches `RemoteOgre2Server::HandleRayPick` (`u ∈ [0,1]` left-to-right, `v ∈ [0,1]` top-to-bottom).
pub fn camera_uv_to_gz_ray(
    cam_pose: &Pose3d,
    hfov_rad: f64,
    width: u32,
    height: u32,
    u: f32,
    v: f32,
    is_orthographic: bool,
) -> (Vec3, Vec3) {
    let (pos_gz, q_gz) = pose3d_to_gz_pos_rot(cam_pose);
    let ndc_x = u * 2.0 - 1.0;
    let ndc_y = 1.0 - v * 2.0;
    let aspect = (width.max(1) as f32) / (height.max(1) as f32);
    if is_orthographic {
        let half_h = 5.0f32;
        let half_w = half_h * aspect;
        let local_off = Vec3::new(0.0, -ndc_x * half_w, ndc_y * half_h);
        let origin = pos_gz + q_gz * local_off;
        let dir = (q_gz * Vec3::X).normalize_or(Vec3::X);
        (origin, dir)
    } else {
        let hfov = (hfov_rad as f32).clamp(0.05, 3.10);
        let tan_half_h = (hfov * 0.5).tan();
        let tan_half_v = tan_half_h / aspect.max(1e-4);
        let local_dir = Vec3::new(1.0, -ndc_x * tan_half_h, ndc_y * tan_half_v).normalize();
        let dir = (q_gz * local_dir).normalize_or(Vec3::X);
        (pos_gz, dir)
    }
}

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
fn euler_rpy_to_pose3d(pose6: [f32; 6]) -> Pose3d {
    let q = Quat::from_rotation_z(pose6[5])
        * Quat::from_rotation_y(pose6[4])
        * Quat::from_rotation_x(pose6[3]);
    Pose3d {
        px: pose6[0] as f64,
        py: pose6[1] as f64,
        pz: pose6[2] as f64,
        qx: q.x as f64,
        qy: q.y as f64,
        qz: q.z as f64,
        qw: q.w as f64,
    }
}

fn spot_inner_angle_for_linear_falloff(inner: f32, outer: f32) -> f32 {
    let (cos_inner, cos_outer) = (inner.cos(), outer.cos());
    (cos_outer + FRAC_1_SQRT_2 * (cos_inner - cos_outer))
        .clamp(-1.0, 1.0)
        .acos()
        .clamp(0.0, outer)
}

fn sdf_local_light_lumens(
    is_point: bool,
    intensity: f32,
    range: f32,
    atten_c: f32,
    atten_l: f32,
    atten_q: f32,
) -> f32 {
    const BLENDER_EV_LUX: f32 = 998.1;
    let c = atten_c.max(0.0);
    let l = atten_l.max(0.0);
    let q = atten_q.max(0.0);
    let is_pure_inv_sq = c < 1e-4 && l < 1e-4 && (q - 1.0).abs() < 0.05;
    let is_uninitialized = c < 1e-6 && l < 1e-6 && q < 1e-6;
    if is_pure_inv_sq || is_uninitialized {
        let base = if is_point { 60_000.0 } else { 30_000.0 };
        return intensity.max(0.1) * base;
    }
    let d_ref = (range * 0.30).clamp(0.5, 12.0);
    let denom = (c + l * d_ref + q * d_ref * d_ref).max(1e-4);
    let ogre_irrad_at_ref = intensity.max(0.05) / denom;
    let lumens = 4.0 * PI * BLENDER_EV_LUX * (d_ref * d_ref) * ogre_irrad_at_ref;
    lumens.clamp(200.0, 5_000_000.0)
}

/// Convert blackbody color temperature in Kelvin (1000..40000 K) to linear RGB multiplier.
fn color_temp_k_to_rgb(kelvin: f32) -> [f32; 3] {
    let temp = (kelvin.clamp(1000.0, 40_000.0)) / 100.0;
    let r = if temp <= 66.0 {
        1.0
    } else {
        (329.69873 * (temp - 60.0).powf(-0.13320476) / 255.0).clamp(0.0, 1.0)
    };
    let g = if temp <= 66.0 {
        ((99.4708 * temp.ln() - 161.11957) / 255.0).clamp(0.0, 1.0)
    } else {
        (288.12216 * (temp - 60.0).powf(-0.07551485) / 255.0).clamp(0.0, 1.0)
    };
    let b = if temp >= 66.0 {
        1.0
    } else if temp <= 19.0 {
        0.0
    } else {
        ((138.51773 * (temp - 10.0).ln() - 305.0448) / 255.0).clamp(0.0, 1.0)
    };
    [r, g, b]
}

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
fn strip_uri_prefix(uri: &str) -> &str {
    uri.strip_prefix("file://").unwrap_or(uri)
}

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
fn strip_model_prefix(uri: &str) -> &str {
    if let Some(s) = uri.strip_prefix("model://") {
        return s;
    }
    if let Some(s) = uri.strip_prefix("package://") {
        return s;
    }
    uri
}

fn guess_asset_kind(path: &str) -> AssetKind {
    let ext = Path::new(path)
        .extension()
        .and_then(|e| e.to_str())
        .map(|s| s.to_ascii_lowercase())
        .unwrap_or_default();
    match ext.as_str() {
        "glb" | "gltf" => AssetKind::MeshGltf,
        "usd" | "usda" | "usdc" => AssetKind::MeshUsd,
        "dae" => AssetKind::MeshCollada,
        "obj" => AssetKind::MeshObj,
        "stl" => AssetKind::MeshStl,
        "png" | "jpg" | "jpeg" | "ktx2" | "tga" | "bmp" => AssetKind::Texture2D,
        "hdr" | "exr" => AssetKind::EnvironmentHdr,
        "mtlx" => AssetKind::MaterialX,
        "ies" => AssetKind::IesProfile,
        _ => AssetKind::Unknown,
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn resolve_asset_uri(uri: &str, asset_roots: &[String]) -> Option<String> {
    if uri.is_empty() {
        return None;
    }
    let cleaned = strip_uri_prefix(uri);
    let p = Path::new(cleaned);
    if p.is_file() {
        return Some(cleaned.to_string());
    }

    let rel = strip_model_prefix(cleaned);
    for root in asset_roots {
        let cand = Path::new(strip_uri_prefix(root)).join(rel);
        if cand.is_file() {
            return Some(cand.to_string_lossy().into_owned());
        }
    }

    for env_name in ["GZ_SIM_RESOURCE_PATH", "IGN_GAZEBO_RESOURCE_PATH", "SDF_PATH"] {
        if let Ok(val) = std::env::var(env_name) {
            for dir in val.split(':').filter(|d| !d.is_empty()) {
                let cand = Path::new(dir).join(rel);
                if cand.is_file() {
                    return Some(cand.to_string_lossy().into_owned());
                }
            }
        }
    }
    None
}

#[cfg(target_arch = "wasm32")]
fn resolve_asset_uri(_uri: &str, _asset_roots: &[String]) -> Option<String> {
    None
}

#[cfg(target_arch = "wasm32")]
fn decode_texture_image_from_bytes(
    bytes: &[u8],
    srgb: bool,
    images: &mut Assets<Image>,
) -> Option<Handle<Image>> {
    let dyn_img = image::load_from_memory(bytes).ok()?;
    let rgba = dyn_img.to_rgba8();
    let (w, h) = rgba.dimensions();
    if w == 0 || h == 0 {
        return None;
    }
    let format = if srgb {
        TextureFormat::Rgba8UnormSrgb
    } else {
        TextureFormat::Rgba8Unorm
    };
    let mut img = Image::new(
        Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        rgba.into_raw(),
        format,
        RenderAssetUsages::default(),
    );
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::Repeat,
        address_mode_v: ImageAddressMode::Repeat,
        address_mode_w: ImageAddressMode::Repeat,
        mag_filter: ImageFilterMode::Linear,
        min_filter: ImageFilterMode::Linear,
        mipmap_filter: ImageFilterMode::Linear,
        anisotropy_clamp: 16,
        ..default()
    });
    Some(images.add(img))
}

#[cfg(not(target_arch = "wasm32"))]
fn load_texture_image(
    path: &str,
    srgb: bool,
    cache: &mut HashMap<(String, bool), Handle<Image>>,
    images: &mut Assets<Image>,
) -> Option<Handle<Image>> {
    let key = (path.to_string(), srgb);
    if let Some(h) = cache.get(&key) {
        return Some(h.clone());
    }
    let dyn_img = image::open(path).ok()?;
    let rgba = dyn_img.to_rgba8();
    let (w, h) = rgba.dimensions();
    if w == 0 || h == 0 {
        return None;
    }
    let format = if srgb {
        TextureFormat::Rgba8UnormSrgb
    } else {
        TextureFormat::Rgba8Unorm
    };
    let mut img = Image::new(
        Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        rgba.into_raw(),
        format,
        RenderAssetUsages::default(),
    );
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::Repeat,
        address_mode_v: ImageAddressMode::Repeat,
        address_mode_w: ImageAddressMode::Repeat,
        mag_filter: ImageFilterMode::Linear,
        min_filter: ImageFilterMode::Linear,
        mipmap_filter: ImageFilterMode::Linear,
        anisotropy_clamp: 16,
        ..default()
    });
    let handle = images.add(img);
    cache.insert(key, handle.clone());
    Some(handle)
}

/// Pack separate Gazebo `roughness_map` (G) and `metalness_map` (B) into Bevy's glTF-convention
/// `metallic_roughness_texture`.
#[cfg(not(target_arch = "wasm32"))]
fn load_metallic_roughness_image(
    rough_path: Option<&str>,
    metal_path: Option<&str>,
    cache: &mut HashMap<(String, bool), Handle<Image>>,
    images: &mut Assets<Image>,
) -> Option<Handle<Image>> {
    if rough_path.is_none() && metal_path.is_none() {
        return None;
    }
    let cache_key = (
        format!(
            "__mr__:{}:{}",
            rough_path.unwrap_or(""),
            metal_path.unwrap_or("")
        ),
        false,
    );
    if let Some(h) = cache.get(&cache_key) {
        return Some(h.clone());
    }
    let r_img = rough_path.and_then(|p| image::open(p).ok()).map(|i| i.to_rgba8());
    let m_img = metal_path.and_then(|p| image::open(p).ok()).map(|i| i.to_rgba8());
    if r_img.is_none() && m_img.is_none() {
        return None;
    }
    let (w, h) = match (&r_img, &m_img) {
        (Some(r), _) => r.dimensions(),
        (None, Some(m)) => m.dimensions(),
        _ => return None,
    };
    let mut packed = vec![255u8; (w as usize) * (h as usize) * 4];
    for y in 0..h {
        for x in 0..w {
            let idx = ((y as usize) * (w as usize) + (x as usize)) * 4;
            let g = if let Some(ref ri) = r_img {
                let px = ri.get_pixel(x.min(ri.width() - 1), y.min(ri.height() - 1));
                px[1]
            } else {
                255u8
            };
            let b = if let Some(ref mi) = m_img {
                let px = mi.get_pixel(x.min(mi.width() - 1), y.min(mi.height() - 1));
                px[2]
            } else {
                255u8
            };
            packed[idx] = 255;
            packed[idx + 1] = g;
            packed[idx + 2] = b;
            packed[idx + 3] = 255;
        }
    }
    let mut img = Image::new(
        Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        packed,
        TextureFormat::Rgba8Unorm,
        RenderAssetUsages::default(),
    );
    img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::Repeat,
        address_mode_v: ImageAddressMode::Repeat,
        address_mode_w: ImageAddressMode::Repeat,
        mag_filter: ImageFilterMode::Linear,
        min_filter: ImageFilterMode::Linear,
        mipmap_filter: ImageFilterMode::Linear,
        anisotropy_clamp: 16,
        ..default()
    });
    let handle = images.add(img);
    cache.insert(cache_key, handle.clone());
    Some(handle)
}

fn build_v2_standard_material(
    m: &MaterialUpsert,
    asset_roots: &[String],
    tex_cache: &mut HashMap<(String, bool), Handle<Image>>,
    images: &mut Assets<Image>,
) -> StandardMaterial {
    let transp = m.transparency.clamp(0.0, 1.0);
    let base_alpha = (m.diffuse[3] * (1.0 - transp)).clamp(0.0, 1.0);
    let base_color = Color::srgba(m.diffuse[0], m.diffuse[1], m.diffuse[2], base_alpha);
    let emissive = LinearRgba::rgb(m.emissive[0], m.emissive[1], m.emissive[2]);

    let alpha_mode = match m.alpha_mode {
        AlphaModeV2::Mask => AlphaMode::Mask(m.alpha_cutoff),
        AlphaModeV2::Blend => AlphaMode::Blend,
        AlphaModeV2::Opaque => {
            if base_alpha < 0.995 || transp > 0.001 || !m.depth_write_enabled {
                AlphaMode::Blend
            } else {
                AlphaMode::Opaque
            }
        }
    };

    #[cfg(not(target_arch = "wasm32"))]
    let (
        base_color_texture,
        normal_map_texture,
        metallic_roughness_texture,
        emissive_texture,
        occlusion_texture,
    ) = {
        let base_color_texture = (!m.albedo_map.is_empty())
            .then(|| resolve_asset_uri(&m.albedo_map.uri, asset_roots))
            .flatten()
            .and_then(|p| load_texture_image(&p, true, tex_cache, images));

        let normal_map_texture = (!m.normal_map.is_empty())
            .then(|| resolve_asset_uri(&m.normal_map.uri, asset_roots))
            .flatten()
            .and_then(|p| load_texture_image(&p, false, tex_cache, images));

        let rough_path = (!m.roughness_map.is_empty())
            .then(|| resolve_asset_uri(&m.roughness_map.uri, asset_roots))
            .flatten();
        let metal_path = (!m.metalness_map.is_empty())
            .then(|| resolve_asset_uri(&m.metalness_map.uri, asset_roots))
            .flatten();
        let metallic_roughness_texture = load_metallic_roughness_image(
            rough_path.as_deref(),
            metal_path.as_deref(),
            tex_cache,
            images,
        );

        let emissive_texture = (!m.emissive_map.is_empty())
            .then(|| resolve_asset_uri(&m.emissive_map.uri, asset_roots))
            .flatten()
            .and_then(|p| load_texture_image(&p, true, tex_cache, images));

        let ao_uri = find_prop(&m.properties, props::AO_MAP)
            .and_then(|kv| kv.as_str())
            .filter(|s| !s.is_empty())
            .map(|s| s.to_string())
            .or_else(|| (!m.light_map.is_empty()).then(|| m.light_map.uri.clone()));
        let occlusion_texture = ao_uri
            .and_then(|u| resolve_asset_uri(&u, asset_roots))
            .and_then(|p| load_texture_image(&p, false, tex_cache, images));

        (
            base_color_texture,
            normal_map_texture,
            metallic_roughness_texture,
            emissive_texture,
            occlusion_texture,
        )
    };
    #[cfg(target_arch = "wasm32")]
    let (
        base_color_texture,
        normal_map_texture,
        metallic_roughness_texture,
        emissive_texture,
        occlusion_texture,
    ) = {
        let _ = (asset_roots, images);
        let lookup = |uri: &str, srgb: bool| -> Option<Handle<Image>> {
            (!uri.is_empty())
                .then(|| tex_cache.get(&(uri.to_string(), srgb)).cloned())
                .flatten()
        };
        let ao_uri = find_prop(&m.properties, props::AO_MAP)
            .and_then(|kv| kv.as_str())
            .filter(|s| !s.is_empty())
            .map(|s| s.to_string())
            .or_else(|| (!m.light_map.is_empty()).then(|| m.light_map.uri.clone()));
        (
            lookup(&m.albedo_map.uri, true),
            lookup(&m.normal_map.uri, false),
            lookup(&m.roughness_map.uri, false).or_else(|| lookup(&m.metalness_map.uri, false)),
            lookup(&m.emissive_map.uri, true),
            ao_uri.and_then(|u| lookup(&u, false)),
        )
    };

    let mut std_mat = StandardMaterial {
        base_color,
        base_color_texture,
        emissive,
        emissive_texture,
        metallic: m.metallic.clamp(0.0, 1.0),
        perceptual_roughness: if metallic_roughness_texture.is_some() {
            m.roughness.max(0.05)
        } else {
            m.roughness.clamp(0.04, 1.0)
        },
        metallic_roughness_texture,
        normal_map_texture,
        occlusion_texture,
        double_sided: m.double_sided,
        cull_mode: if m.double_sided {
            None
        } else {
            Some(wgpu::Face::Back)
        },
        unlit: !m.lighting_enabled,
        alpha_mode,
        // True X-ray (`depth_check_enabled == false`) is handled via dedicated Layer-32/33
        // overlay camera rather than ULP depth_bias (which fails in Reverse-Z and is illegal on LineList).
        depth_bias: 0.0,
        ..default()
    };

    // Photorealism PBR PropertyKV extensions
    if let Some(v) = find_prop(&m.properties, props::CLEARCOAT).and_then(|kv| kv.as_f32()) {
        std_mat.clearcoat = v.clamp(0.0, 1.0);
    }
    if let Some(v) = find_prop(&m.properties, props::CLEARCOAT_ROUGHNESS).and_then(|kv| kv.as_f32())
    {
        std_mat.clearcoat_perceptual_roughness = v.clamp(0.04, 1.0);
    }
    if let Some(v) = find_prop(&m.properties, props::TRANSMISSION).and_then(|kv| kv.as_f32()) {
        std_mat.specular_transmission = v.clamp(0.0, 1.0);
    }
    if let Some(v) = find_prop(&m.properties, props::IOR).and_then(|kv| kv.as_f32()) {
        std_mat.ior = v.clamp(1.0, 3.0);
    }
    if let Some(v) = find_prop(&m.properties, props::SUBSURFACE).and_then(|kv| kv.as_f32()) {
        std_mat.diffuse_transmission = v.clamp(0.0, 1.0);
    }
    if let Some(v) = find_prop(&m.properties, props::ANISOTROPY).and_then(|kv| kv.as_f32()) {
        std_mat.anisotropy_strength = v.clamp(0.0, 1.0);
    }
    if let Some(v) = find_prop(&m.properties, props::SHEEN).and_then(|kv| kv.as_f32()) {
        // Approximate fabric sheen gently via grazing reflectance + subtle soft clearcoat
        let s = v.clamp(0.0, 1.0);
        if s > 0.01 && std_mat.clearcoat < 0.01 {
            std_mat.clearcoat = s * 0.25;
            std_mat.clearcoat_perceptual_roughness = 0.75;
        }
    }

    std_mat
}

fn build_inline_mesh(im: &InlineMeshData) -> Option<Mesh> {
    let vcount = im.positions.len() / 3;
    if vcount == 0 {
        return None;
    }
    let positions: Vec<[f32; 3]> = im.positions[..vcount * 3]
        .chunks_exact(3)
        .map(|c| [c[0], c[1], c[2]])
        .collect();
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);

    let has_norm = im.normals.len() >= vcount * 3;
    if has_norm {
        let normals: Vec<[f32; 3]> = im.normals[..vcount * 3]
            .chunks_exact(3)
            .map(|c| [c[0], c[1], c[2]])
            .collect();
        mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    }
    let has_uv = im.uvs.len() >= vcount * 2;
    if has_uv {
        let uvs: Vec<[f32; 2]> = im.uvs[..vcount * 2]
            .chunks_exact(2)
            .map(|c| [c[0], c[1]])
            .collect();
        mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uvs);
    }
    if !im.indices.is_empty() {
        mesh.insert_indices(Indices::U32(im.indices.clone()));
    }
    if !has_norm {
        mesh.compute_smooth_normals();
    }
    if has_uv {
        let _ = mesh.generate_tangents();
    }
    Some(mesh)
}

/// Lightweight pure-Rust Wavefront `.obj` loader (supports v/vt/vn, quads/n-gon fan, negative indices).
#[cfg(not(target_arch = "wasm32"))]
fn load_obj_mesh(path: &str) -> Option<Mesh> {
    let text = fs::read_to_string(path).ok()?;
    parse_obj_mesh_str(&text)
}

fn parse_obj_mesh_str(text: &str) -> Option<Mesh> {
    let mut raw_pos: Vec<[f32; 3]> = Vec::new();
    let mut raw_uv: Vec<[f32; 2]> = Vec::new();
    let mut raw_norm: Vec<[f32; 3]> = Vec::new();

    let mut out_pos: Vec<[f32; 3]> = Vec::new();
    let mut out_uv: Vec<[f32; 2]> = Vec::new();
    let mut out_norm: Vec<[f32; 3]> = Vec::new();
    let mut has_any_norm = false;
    let mut has_any_uv = false;

    let resolve_idx = |raw: i64, len: usize| -> Option<usize> {
        if raw > 0 {
            let idx = (raw - 1) as usize;
            (idx < len).then_some(idx)
        } else if raw < 0 {
            let back = (-raw) as usize;
            (back <= len).then_some(len - back)
        } else {
            None
        }
    };

    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let mut parts = line.split_whitespace();
        let Some(tag) = parts.next() else { continue };
        match tag {
            "v" => {
                if let (Some(x), Some(y), Some(z)) = (
                    parts.next().and_then(|s| s.parse::<f32>().ok()),
                    parts.next().and_then(|s| s.parse::<f32>().ok()),
                    parts.next().and_then(|s| s.parse::<f32>().ok()),
                ) {
                    raw_pos.push([x, y, z]);
                }
            }
            "vt" => {
                if let (Some(u), Some(v)) = (
                    parts.next().and_then(|s| s.parse::<f32>().ok()),
                    parts.next().and_then(|s| s.parse::<f32>().ok()),
                ) {
                    raw_uv.push([u, 1.0 - v]);
                }
            }
            "vn" => {
                if let (Some(x), Some(y), Some(z)) = (
                    parts.next().and_then(|s| s.parse::<f32>().ok()),
                    parts.next().and_then(|s| s.parse::<f32>().ok()),
                    parts.next().and_then(|s| s.parse::<f32>().ok()),
                ) {
                    raw_norm.push([x, y, z]);
                }
            }
            "f" => {
                let mut verts: Vec<([f32; 3], [f32; 2], [f32; 3])> = Vec::new();
                for tok in parts {
                    let mut segs = tok.split('/');
                    let pi = segs
                        .next()
                        .and_then(|s| s.parse::<i64>().ok())
                        .and_then(|i| resolve_idx(i, raw_pos.len()));
                    let Some(pi) = pi else { continue };
                    let ti = segs
                        .next()
                        .and_then(|s| (!s.is_empty()).then_some(s))
                        .and_then(|s| s.parse::<i64>().ok())
                        .and_then(|i| resolve_idx(i, raw_uv.len()));
                    let ni = segs
                        .next()
                        .and_then(|s| (!s.is_empty()).then_some(s))
                        .and_then(|s| s.parse::<i64>().ok())
                        .and_then(|i| resolve_idx(i, raw_norm.len()));
                    if ti.is_some() {
                        has_any_uv = true;
                    }
                    if ni.is_some() {
                        has_any_norm = true;
                    }
                    verts.push((
                        raw_pos[pi],
                        ti.map(|i| raw_uv[i]).unwrap_or([0.0, 0.0]),
                        ni.map(|i| raw_norm[i]).unwrap_or([0.0, 0.0, 1.0]),
                    ));
                }
                for k in 1..verts.len().saturating_sub(1) {
                    for &v in &[verts[0], verts[k], verts[k + 1]] {
                        out_pos.push(v.0);
                        out_uv.push(v.1);
                        out_norm.push(v.2);
                    }
                }
            }
            _ => {}
        }
    }

    if out_pos.is_empty() {
        return None;
    }
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, out_pos);
    if has_any_norm {
        mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, out_norm);
    } else {
        mesh.compute_flat_normals();
    }
    if has_any_uv {
        mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, out_uv);
        let _ = mesh.generate_tangents();
    }
    Some(mesh)
}

/// Lightweight pure-Rust binary + ASCII `.stl` loader.
#[cfg(not(target_arch = "wasm32"))]
fn load_stl_mesh(path: &str) -> Option<Mesh> {
    let data = fs::read(path).ok()?;
    parse_stl_mesh_bytes(&data)
}

fn parse_stl_mesh_bytes(data: &[u8]) -> Option<Mesh> {
    if data.len() < 84 {
        return None;
    }
    let tri_count = u32::from_le_bytes(data[80..84].try_into().ok()?) as usize;
    let expected_bin_len = 84usize.saturating_add(tri_count.saturating_mul(50));
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut normals: Vec<[f32; 3]> = Vec::new();

    let is_binary_stl = tri_count > 0
        && (data.len() == expected_bin_len
            || (data.len() > expected_bin_len && !data.starts_with(b"solid ")));
    if is_binary_stl {
        positions.reserve(tri_count * 3);
        normals.reserve(tri_count * 3);
        let mut off = 84usize;
        for _ in 0..tri_count {
            let nx = f32::from_le_bytes(data[off..off + 4].try_into().ok()?);
            let ny = f32::from_le_bytes(data[off + 4..off + 8].try_into().ok()?);
            let nz = f32::from_le_bytes(data[off + 8..off + 12].try_into().ok()?);
            off += 12;
            let mut n = Vec3::new(nx, ny, nz);
            let mut vs = [[0.0f32; 3]; 3];
            for v in &mut vs {
                v[0] = f32::from_le_bytes(data[off..off + 4].try_into().ok()?);
                v[1] = f32::from_le_bytes(data[off + 4..off + 8].try_into().ok()?);
                v[2] = f32::from_le_bytes(data[off + 8..off + 12].try_into().ok()?);
                off += 12;
            }
            off += 2; // attr byte count
            if n.length_squared() < 1e-8 {
                let e1 = Vec3::from_array(vs[1]) - Vec3::from_array(vs[0]);
                let e2 = Vec3::from_array(vs[2]) - Vec3::from_array(vs[0]);
                n = e1.cross(e2).normalize_or(Vec3::Z);
            } else {
                n = n.normalize();
            }
            for v in vs {
                positions.push(v);
                normals.push(n.to_array());
            }
        }
    } else {
        // ASCII STL fallback
        let text = std::str::from_utf8(&data).ok()?;
        let mut cur_n = [0.0f32, 0.0, 1.0];
        for line in text.lines() {
            let line = line.trim();
            if let Some(rest) = line.strip_prefix("facet normal") {
                let nums: Vec<f32> = rest
                    .split_whitespace()
                    .filter_map(|s| s.parse::<f32>().ok())
                    .collect();
                if nums.len() >= 3 {
                    cur_n = Vec3::new(nums[0], nums[1], nums[2])
                        .normalize_or(Vec3::Z)
                        .to_array();
                }
            } else if let Some(rest) = line.strip_prefix("vertex") {
                let nums: Vec<f32> = rest
                    .split_whitespace()
                    .filter_map(|s| s.parse::<f32>().ok())
                    .collect();
                if nums.len() >= 3 {
                    positions.push([nums[0], nums[1], nums[2]]);
                    normals.push(cur_n);
                }
            }
        }
    }

    if positions.len() < 3 {
        return None;
    }
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    Some(mesh)
}

/// Lightweight pure-Rust COLLADA (`.dae`) mesh loader supporting standard Gazebo assets
/// (`<source>/<float_array>`, `<triangles>`/`<polylist>`, `<unit meter=...>`, and `<up_axis>`).
#[cfg(not(target_arch = "wasm32"))]
fn load_dae_mesh(path: &str) -> Option<Mesh> {
    let text = fs::read_to_string(path).ok()?;
    parse_dae_mesh_str(&text)
}

fn parse_dae_mesh_str(text: &str) -> Option<Mesh> {

    fn extract_attr<'a>(tag: &'a str, name: &str) -> Option<&'a str> {
        let pat = format!("{name}=\"");
        if let Some(i) = tag.find(&pat) {
            let rest = &tag[i + pat.len()..];
            if let Some(end) = rest.find('"') {
                return Some(&rest[..end]);
            }
        }
        let pat2 = format!("{name}='");
        if let Some(i) = tag.find(&pat2) {
            let rest = &tag[i + pat2.len()..];
            if let Some(end) = rest.find('\'') {
                return Some(&rest[..end]);
            }
        }
        None
    }

    fn tag_blocks<'a>(hay: &'a str, tag: &str) -> Vec<(&'a str, &'a str)> {
        let open_pat = format!("<{tag}");
        let close_pat = format!("</{tag}>");
        let mut out = Vec::new();
        let mut pos = 0;
        while let Some(rel) = hay[pos..].find(&open_pat) {
            let start = pos + rel;
            let after_name = start + open_pat.len();
            if let Some(ch) = hay[after_name..].chars().next() {
                if !ch.is_whitespace() && ch != '>' && ch != '/' {
                    pos = after_name;
                    continue;
                }
            }
            let Some(gt) = hay[start..].find('>') else { break };
            let open_tag = &hay[start..start + gt + 1];
            if open_tag.ends_with("/>") {
                pos = start + gt + 1;
                continue;
            }
            let body_start = start + gt + 1;
            let Some(cend) = hay[body_start..].find(&close_pat) else {
                break;
            };
            out.push((open_tag, &hay[body_start..body_start + cend]));
            pos = body_start + cend + close_pat.len();
        }
        out
    }

    // Parse unit meter scale & up_axis
    let mut unit_scale = 1.0f32;
    if let Some(ui) = text.find("<unit") {
        if let Some(gt) = text[ui..].find('>') {
            if let Some(m) = extract_attr(&text[ui..ui + gt + 1], "meter") {
                if let Ok(v) = m.parse::<f32>() {
                    if v > 1e-6 {
                        unit_scale = v;
                    }
                }
            }
        }
    }
    let y_up = tag_blocks(&text, "up_axis")
        .first()
        .is_some_and(|(_, b)| b.trim().eq_ignore_ascii_case("Y_UP"));
    let xform_pt = |p: [f32; 3]| -> [f32; 3] {
        let s = [p[0] * unit_scale, p[1] * unit_scale, p[2] * unit_scale];
        if y_up {
            // COLLADA Y_UP -> Gazebo Z_UP (+90 deg around X)
            [s[0], -s[2], s[1]]
        } else {
            s
        }
    };
    let xform_n = |n: [f32; 3]| -> [f32; 3] {
        let v = if y_up {
            Vec3::new(n[0], -n[2], n[1])
        } else {
            Vec3::from_array(n)
        };
        v.normalize_or(Vec3::Z).to_array()
    };

    let mut out_pos: Vec<[f32; 3]> = Vec::new();
    let mut out_norm: Vec<[f32; 3]> = Vec::new();
    let mut out_uv: Vec<[f32; 2]> = Vec::new();
    let mut has_any_norm = false;
    let mut has_any_uv = false;

    for (_, mesh_body) in tag_blocks(&text, "mesh") {
        let mut sources: HashMap<String, Vec<f32>> = HashMap::new();
        for (src_tag, src_body) in tag_blocks(mesh_body, "source") {
            let Some(id) = extract_attr(src_tag, "id") else {
                continue;
            };
            if let Some((_, fa_body)) = tag_blocks(src_body, "float_array").first() {
                let vals: Vec<f32> = fa_body
                    .split_whitespace()
                    .filter_map(|s| s.parse::<f32>().ok())
                    .collect();
                sources.insert(id.to_string(), vals);
            }
        }
        let mut vertices_map: HashMap<String, String> = HashMap::new();
        for (v_tag, v_body) in tag_blocks(mesh_body, "vertices") {
            let Some(vid) = extract_attr(v_tag, "id") else {
                continue;
            };
            let mut cursor = 0usize;
            while let Some(rel) = v_body[cursor..].find("<input") {
                let s = cursor + rel;
                let Some(gt) = v_body[s..].find('>') else { break };
                let tag = &v_body[s..s + gt + 1];
                if extract_attr(tag, "semantic") == Some("POSITION") {
                    if let Some(src) = extract_attr(tag, "source") {
                        vertices_map.insert(vid.to_string(), src.trim_start_matches('#').to_string());
                    }
                }
                cursor = s + gt + 1;
            }
        }

        for prim_tag_name in ["triangles", "polylist"] {
            for (_, prim_body) in tag_blocks(mesh_body, prim_tag_name) {
                let mut pos_src: Option<(usize, String)> = None;
                let mut norm_src: Option<(usize, String)> = None;
                let mut uv_src: Option<(usize, String)> = None;
                let mut max_off = 0usize;

                let mut cursor = 0usize;
                while let Some(rel) = prim_body[cursor..].find("<input") {
                    let s = cursor + rel;
                    let Some(gt) = prim_body[s..].find('>') else { break };
                    let tag = &prim_body[s..s + gt + 1];
                    let sem = extract_attr(tag, "semantic").unwrap_or("");
                    let off = extract_attr(tag, "offset")
                        .and_then(|o| o.parse::<usize>().ok())
                        .unwrap_or(0);
                    let src = extract_attr(tag, "source")
                        .unwrap_or("")
                        .trim_start_matches('#')
                        .to_string();
                    max_off = max_off.max(off);
                    match sem {
                        "VERTEX" => {
                            let resolved = vertices_map.get(&src).cloned().unwrap_or(src);
                            pos_src = Some((off, resolved));
                        }
                        "POSITION" if pos_src.is_none() => {
                            pos_src = Some((off, src));
                        }
                        "NORMAL" if norm_src.is_none() => {
                            norm_src = Some((off, src));
                        }
                        "TEXCOORD" if uv_src.is_none() => {
                            uv_src = Some((off, src));
                        }
                        _ => {}
                    }
                    cursor = s + gt + 1;
                }
                let Some((p_off, p_id)) = pos_src else {
                    continue;
                };
                let Some(p_vals) = sources.get(&p_id) else {
                    continue;
                };
                let n_vals = norm_src
                    .as_ref()
                    .and_then(|(o, id)| sources.get(id).map(|v| (*o, v)));
                let u_vals = uv_src
                    .as_ref()
                    .and_then(|(o, id)| sources.get(id).map(|v| (*o, v)));
                let stride = max_off + 1;

                let p_blocks = tag_blocks(prim_body, "p");
                let Some(&(_, p_body)) = p_blocks.first() else {
                    continue;
                };
                let indices: Vec<usize> = p_body
                    .split_whitespace()
                    .filter_map(|s| s.parse::<usize>().ok())
                    .collect();

                let vcounts: Vec<usize> = if prim_tag_name == "polylist" {
                    tag_blocks(prim_body, "vcount")
                        .first()
                        .map(|(_, vc)| {
                            vc.split_whitespace()
                                .filter_map(|s| s.parse::<usize>().ok())
                                .collect()
                        })
                        .unwrap_or_default()
                } else {
                    Vec::new()
                };

                let fetch_v = |base: usize| -> ([f32; 3], [f32; 3], [f32; 2], bool, bool) {
                    let pi = *indices.get(base + p_off).unwrap_or(&0);
                    let pos = if pi * 3 + 2 < p_vals.len() {
                        xform_pt([p_vals[pi * 3], p_vals[pi * 3 + 1], p_vals[pi * 3 + 2]])
                    } else {
                        [0.0, 0.0, 0.0]
                    };
                    let (norm, hn) = if let Some((no, nv)) = n_vals {
                        let ni = *indices.get(base + no).unwrap_or(&0);
                        if ni * 3 + 2 < nv.len() {
                            (xform_n([nv[ni * 3], nv[ni * 3 + 1], nv[ni * 3 + 2]]), true)
                        } else {
                            ([0.0, 0.0, 1.0], false)
                        }
                    } else {
                        ([0.0, 0.0, 1.0], false)
                    };
                    let (uv, hu) = if let Some((uo, uv_v)) = u_vals {
                        let ui = *indices.get(base + uo).unwrap_or(&0);
                        if ui * 2 + 1 < uv_v.len() {
                            ([uv_v[ui * 2], 1.0 - uv_v[ui * 2 + 1]], true)
                        } else {
                            ([0.0, 0.0], false)
                        }
                    } else {
                        ([0.0, 0.0], false)
                    };
                    (pos, norm, uv, hn, hu)
                };

                if vcounts.is_empty() {
                    let mut idx = 0usize;
                    while idx + stride * 3 <= indices.len() {
                        for k in 0..3 {
                            let (p, n, u, hn, hu) = fetch_v(idx + k * stride);
                            out_pos.push(p);
                            out_norm.push(n);
                            out_uv.push(u);
                            has_any_norm |= hn;
                            has_any_uv |= hu;
                        }
                        idx += stride * 3;
                    }
                } else {
                    let mut idx = 0usize;
                    for vc in vcounts {
                        if vc < 3 || idx + vc * stride > indices.len() {
                            idx += vc * stride;
                            continue;
                        }
                        let v0 = fetch_v(idx);
                        for k in 1..(vc - 1) {
                            let v1 = fetch_v(idx + k * stride);
                            let v2 = fetch_v(idx + (k + 1) * stride);
                            for (p, n, u, hn, hu) in [v0, v1, v2] {
                                out_pos.push(p);
                                out_norm.push(n);
                                out_uv.push(u);
                                has_any_norm |= hn;
                                has_any_uv |= hu;
                            }
                        }
                        idx += vc * stride;
                    }
                }
            }
        }
    }

    if out_pos.len() < 3 {
        return None;
    }
    let mut mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    );
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, out_pos);
    if has_any_norm {
        mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, out_norm);
    } else {
        mesh.compute_flat_normals();
    }
    if has_any_uv {
        mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, out_uv);
        let _ = mesh.generate_tangents();
    }
    Some(mesh)
}

/// Build a Bevy Mesh for `DynamicGeometryUpsert` (`Points`, `Lines`, `LineStrip`,
/// `Triangles`, `TriangleStrip`, `TriangleFan`) with vertex colors in linear RGBA.
fn build_dynamic_geom_mesh(g: &DynamicGeometryUpsert) -> Option<Mesh> {
    let vcount = g.positions.len() / 3;
    if vcount == 0 {
        return None;
    }
    let has_colors = g.colors.len() >= vcount * 4;
    let get_pos = |idx: usize| -> [f32; 3] {
        if idx < vcount {
            [
                g.positions[idx * 3],
                g.positions[idx * 3 + 1],
                g.positions[idx * 3 + 2],
            ]
        } else {
            [0.0, 0.0, 0.0]
        }
    };
    let get_col = |idx: usize| -> [f32; 4] {
        if has_colors && idx < vcount {
            let c = Color::srgba(
                g.colors[idx * 4],
                g.colors[idx * 4 + 1],
                g.colors[idx * 4 + 2],
                g.colors[idx * 4 + 3],
            );
            c.to_linear().to_f32_array()
        } else {
            [1.0, 1.0, 1.0, 1.0]
        }
    };

    let seq: Vec<usize> = if !g.indices.is_empty() {
        g.indices.iter().map(|&i| i as usize).collect()
    } else {
        (0..vcount).collect()
    };

    match g.prim_type {
        DynamicPrimType::Points => {
            // Render each point as a tiny 3D octahedron (TriangleList) so Metal/Vulkan
            // always display points crisply without needing MSL `[[point_size]]`.
            let r = (g.line_width.max(1.0) * 0.015).clamp(0.01, 0.15);
            let mut pos = Vec::with_capacity(seq.len() * 24);
            let mut col = Vec::with_capacity(seq.len() * 24);
            let mut norm = Vec::with_capacity(seq.len() * 24);
            let faces: [[Vec3; 3]; 8] = [
                [Vec3::X, Vec3::Y, Vec3::Z],
                [Vec3::Y, Vec3::NEG_X, Vec3::Z],
                [Vec3::NEG_X, Vec3::NEG_Y, Vec3::Z],
                [Vec3::NEG_Y, Vec3::X, Vec3::Z],
                [Vec3::Y, Vec3::X, Vec3::NEG_Z],
                [Vec3::NEG_X, Vec3::Y, Vec3::NEG_Z],
                [Vec3::NEG_Y, Vec3::NEG_X, Vec3::NEG_Z],
                [Vec3::X, Vec3::NEG_Y, Vec3::NEG_Z],
            ];
            for idx in seq {
                let c = Vec3::from_array(get_pos(idx));
                let cc = get_col(idx);
                for tri in faces {
                    let n = (tri[1] - tri[0]).cross(tri[2] - tri[0]).normalize_or(Vec3::Z);
                    for v in tri {
                        pos.push((c + v * r).to_array());
                        col.push(cc);
                        norm.push(n.to_array());
                    }
                }
            }
            if pos.is_empty() {
                return None;
            }
            let mut mesh = Mesh::new(
                PrimitiveTopology::TriangleList,
                RenderAssetUsages::default(),
            );
            mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, pos);
            mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, norm);
            mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, col);
            Some(mesh)
        }
        DynamicPrimType::Lines | DynamicPrimType::LineStrip => {
            let mut pos = Vec::new();
            let mut col = Vec::new();
            let mut norm = Vec::new();
            if g.prim_type == DynamicPrimType::Lines {
                for pair in seq.chunks_exact(2) {
                    pos.push(get_pos(pair[0]));
                    col.push(get_col(pair[0]));
                    norm.push([0.0, 0.0, 1.0]);
                    pos.push(get_pos(pair[1]));
                    col.push(get_col(pair[1]));
                    norm.push([0.0, 0.0, 1.0]);
                }
            } else {
                for pair in seq.windows(2) {
                    pos.push(get_pos(pair[0]));
                    col.push(get_col(pair[0]));
                    norm.push([0.0, 0.0, 1.0]);
                    pos.push(get_pos(pair[1]));
                    col.push(get_col(pair[1]));
                    norm.push([0.0, 0.0, 1.0]);
                }
            }
            if pos.is_empty() {
                return None;
            }
            let mut mesh = Mesh::new(PrimitiveTopology::LineList, RenderAssetUsages::default());
            mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, pos);
            mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, norm);
            mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, col);
            Some(mesh)
        }
        DynamicPrimType::Triangles
        | DynamicPrimType::TriangleStrip
        | DynamicPrimType::TriangleFan => {
            let mut pos = Vec::new();
            let mut col = Vec::new();
            let mut norm = Vec::new();
            let mut push_tri = |i0: usize, i1: usize, i2: usize| {
                let p0 = Vec3::from_array(get_pos(i0));
                let p1 = Vec3::from_array(get_pos(i1));
                let p2 = Vec3::from_array(get_pos(i2));
                let n = (p1 - p0).cross(p2 - p0).normalize_or(Vec3::Z).to_array();
                pos.push(p0.to_array());
                pos.push(p1.to_array());
                pos.push(p2.to_array());
                col.push(get_col(i0));
                col.push(get_col(i1));
                col.push(get_col(i2));
                norm.push(n);
                norm.push(n);
                norm.push(n);
            };
            match g.prim_type {
                DynamicPrimType::Triangles => {
                    for tri in seq.chunks_exact(3) {
                        push_tri(tri[0], tri[1], tri[2]);
                    }
                }
                DynamicPrimType::TriangleStrip => {
                    for w in seq.windows(3).enumerate() {
                        if w.0 % 2 == 0 {
                            push_tri(w.1[0], w.1[1], w.1[2]);
                        } else {
                            push_tri(w.1[1], w.1[0], w.1[2]);
                        }
                    }
                }
                DynamicPrimType::TriangleFan => {
                    if seq.len() >= 3 {
                        for k in 1..(seq.len() - 1) {
                            push_tri(seq[0], seq[k], seq[k + 1]);
                        }
                    }
                }
                _ => {}
            }
            if pos.is_empty() {
                return None;
            }
            let mut mesh = Mesh::new(
                PrimitiveTopology::TriangleList,
                RenderAssetUsages::default(),
            );
            mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, pos);
            mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, norm);
            mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, col);
            Some(mesh)
        }
    }
}

fn primitive_geom_scale(kind: GeometryKind, params: [f32; 4]) -> Vec3 {
    match kind {
        GeometryKind::Box if params[0] > 0.0 && params[1] > 0.0 && params[2] > 0.0 => {
            Vec3::new(params[0], params[1], params[2])
        }
        GeometryKind::Sphere if params[0] > 0.0 => Vec3::splat(params[0]),
        GeometryKind::Cylinder | GeometryKind::Cone if params[0] > 0.0 && params[1] > 0.0 => {
            Vec3::new(params[0], params[0], params[1])
        }
        GeometryKind::Plane if params[0] > 0.0 && params[1] > 0.0 => {
            Vec3::new(params[0], params[1], 1.0)
        }
        _ => Vec3::ONE,
    }
}

/// Convert a Gazebo Z-up `primitive_geom_scale` into the pre-rotation local scale of the
/// Bevy primitive `mesh_child` (where `Cylinder`/`Cone`/`Plane` carry `RotX(+90°)` mapping
/// local `+Y` -> Gazebo `+Z` and local `+Z` -> Gazebo `-Y`).
fn primitive_mesh_local_scale(kind: GeometryKind, geom_scale: Vec3) -> Vec3 {
    match kind {
        GeometryKind::Cylinder | GeometryKind::Cone => {
            Vec3::new(geom_scale.x, geom_scale.z, geom_scale.y)
        }
        GeometryKind::Plane => Vec3::new(geom_scale.x, 1.0, geom_scale.y),
        _ => geom_scale,
    }
}

/// Build a true hollow deduplicated triangle-edge `PrimitiveTopology::LineList` mesh from any
/// triangle mesh (`TriangleList` or `TriangleStrip`), working identically on Metal, Vulkan,
/// and WebGPU/Wasm (which lacks `POLYGON_MODE_LINE`) and letting internal COM/inertia/joint
/// visuals show cleanly through wireframe bodies!
pub(crate) fn build_wireframe_edge_mesh(src: &Mesh) -> Option<Mesh> {
    let topo = src.primitive_topology();
    if !matches!(
        topo,
        PrimitiveTopology::TriangleList | PrimitiveTopology::TriangleStrip
    ) {
        return None;
    }
    let Some(VertexAttributeValues::Float32x3(positions)) = src.attribute(Mesh::ATTRIBUTE_POSITION)
    else {
        return None;
    };
    if positions.is_empty() {
        return None;
    }

    let raw_indices: Vec<u32> = match src.indices() {
        Some(Indices::U32(idx)) => idx.clone(),
        Some(Indices::U16(idx)) => idx.iter().map(|&i| i as u32).collect(),
        None => (0..positions.len() as u32).collect(),
    };
    let vlen = positions.len() as u32;
    let mut edge_set: HashSet<(u32, u32)> = HashSet::with_capacity(raw_indices.len());
    let mut edge_indices: Vec<u32> = Vec::with_capacity(raw_indices.len() * 2);

    let mut push_edge = |a: u32, b: u32| {
        if a < vlen && b < vlen && a != b {
            let key = if a < b { (a, b) } else { (b, a) };
            if edge_set.insert(key) {
                edge_indices.push(a);
                edge_indices.push(b);
            }
        }
    };

    match topo {
        PrimitiveTopology::TriangleList => {
            for tri in raw_indices.chunks_exact(3) {
                push_edge(tri[0], tri[1]);
                push_edge(tri[1], tri[2]);
                push_edge(tri[2], tri[0]);
            }
        }
        PrimitiveTopology::TriangleStrip => {
            for tri in raw_indices.windows(3) {
                push_edge(tri[0], tri[1]);
                push_edge(tri[1], tri[2]);
                push_edge(tri[2], tri[0]);
            }
        }
        _ => {}
    }
    if edge_indices.is_empty() {
        return None;
    }

    let normals = vec![[0.0f32, 1.0, 0.0]; positions.len()];
    let mut mesh = Mesh::new(PrimitiveTopology::LineList, RenderAssetUsages::default());
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions.clone());
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    if let Some(uv0) = src.attribute(Mesh::ATTRIBUTE_UV_0) {
        mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uv0.clone());
    }
    if let Some(uv1) = src.attribute(Mesh::ATTRIBUTE_UV_1) {
        mesh.insert_attribute(Mesh::ATTRIBUTE_UV_1, uv1.clone());
    }
    if let Some(col) = src.attribute(Mesh::ATTRIBUTE_COLOR) {
        mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, col.clone());
    }
    mesh.insert_indices(Indices::U32(edge_indices));
    Some(mesh)
}

/// Build an unlit, high-contrast, WebGPU-legal (`depth_bias = 0`) wireframe material derived
/// from the visual's base material color and albedo texture (so textured glTF models show
/// crisp colored wireframe edges instead of flat white blobs).
fn build_wireframe_material(
    orig: &StandardMaterial,
    alpha: f32,
    mesh_has_uv0: bool,
) -> StandardMaterial {
    let use_tex = mesh_has_uv0 && orig.base_color_texture.is_some();
    let s = orig.base_color.to_srgba();
    let lum = 0.2126 * s.red + 0.7152 * s.green + 0.0722 * s.blue;
    let color = if use_tex {
        // Textured glTF/OBJ material: preserve base_color tint so base_color_texture supplies exact colors!
        Color::srgba(s.red, s.green, s.blue, alpha)
    } else if lum < 0.14 {
        // Lift near-black tires/parts so edges stay visible in wireframe mode
        Color::srgba(
            (s.red + 0.32).min(1.0),
            (s.green + 0.34).min(1.0),
            (s.blue + 0.38).min(1.0),
            alpha,
        )
    } else if lum > 0.90 && (s.red - s.green).abs() < 0.05 && (s.green - s.blue).abs() < 0.05 {
        // Untextured pure-white material: use a crisp slate tint so edges read cleanly over light backgrounds
        Color::srgba(0.32, 0.44, 0.58, alpha)
    } else {
        Color::srgba(s.red, s.green, s.blue, alpha)
    };
    StandardMaterial {
        base_color: color,
        base_color_texture: if use_tex {
            orig.base_color_texture.clone()
        } else {
            None
        },
        base_color_channel: orig.base_color_channel.clone(),
        uv_transform: orig.uv_transform,
        unlit: true,
        alpha_mode: if alpha < 0.995 {
            AlphaMode::Blend
        } else {
            AlphaMode::Opaque
        },
        double_sided: true,
        cull_mode: None,
        depth_bias: 0.0,
        ..default()
    }
}

/// Build the unlit `StandardMaterial` for a `DynamicGeometryUpsert`, cleanly reconciling
/// per-vertex RGBA colors with material diffuse/transparency/depth_write settings so
/// material-colored `DynamicLines` (e.g. `Default/TransGreen` crosshairs) and vertex-colored
/// `Marker` / `LidarVisual` streams both render accurately without double-multiplying alpha.
fn build_dynamic_geom_material(
    g: &DynamicGeometryUpsert,
    base_mat_spec: Option<&MaterialUpsert>,
    base_mat: Option<&StandardMaterial>,
    parent_transparency: f32,
) -> (StandardMaterial, bool) {
    let vcount = g.positions.len() / 3;
    let has_vertex_colors = vcount > 0 && g.colors.len() >= vcount * 4;
    let mut any_non_white_rgb = false;
    let mut any_translucent_vc = false;
    if has_vertex_colors {
        for i in 0..vcount {
            let r = g.colors[i * 4];
            let gr = g.colors[i * 4 + 1];
            let b = g.colors[i * 4 + 2];
            let a = g.colors[i * 4 + 3];
            if (r - 1.0).abs() > 1e-3 || (gr - 1.0).abs() > 1e-3 || (b - 1.0).abs() > 1e-3 {
                any_non_white_rgb = true;
            }
            if a < 0.995 {
                any_translucent_vc = true;
            }
        }
    }

    let mut m = if let Some(bm) = base_mat {
        bm.clone()
    } else {
        StandardMaterial {
            base_color: Color::WHITE,
            unlit: true,
            double_sided: true,
            cull_mode: None,
            alpha_mode: AlphaMode::Opaque,
            ..default()
        }
    };
    m.unlit = true;
    m.double_sided = true;
    m.cull_mode = None;
    m.depth_bias = 0.0;

    let mat_diffuse_alpha = base_mat_spec
        .map(|s| s.diffuse[3].clamp(0.0, 1.0))
        .unwrap_or_else(|| m.base_color.alpha());
    let mat_transp = base_mat_spec
        .map(|s| s.transparency.clamp(0.0, 1.0))
        .unwrap_or(0.0);
    let eff_transp = if parent_transparency > 0.001 {
        parent_transparency.clamp(0.0, 1.0)
    } else {
        mat_transp
    };
    let target_alpha = (mat_diffuse_alpha * (1.0 - eff_transp)).clamp(0.0, 1.0);

    if has_vertex_colors && any_non_white_rgb {
        // Explicit per-vertex RGB colors drive hue; preserve material alpha if vertex alphas are opaque.
        let a = if any_translucent_vc { 1.0 } else { target_alpha };
        m.base_color = Color::srgba(1.0, 1.0, 1.0, a);
    } else {
        // No vertex colors (or all-white default vertex colors) -> keep material RGB + computed alpha!
        m.base_color.set_alpha(target_alpha);
    }

    let mat_depth_write = base_mat_spec.map(|s| s.depth_write_enabled).unwrap_or(true);
    let mat_depth_check = base_mat_spec.map(|s| s.depth_check_enabled).unwrap_or(true);
    m.alpha_mode = if any_translucent_vc || m.base_color.alpha() < 0.995 || !mat_depth_write {
        AlphaMode::Blend
    } else {
        AlphaMode::Opaque
    };
    (m, mat_depth_check)
}

fn primitive_local_bounds_gz(kind: GeometryKind, params: [f32; 4]) -> Option<(Vec3, Vec3)> {
    match kind {
        GeometryKind::Box | GeometryKind::Sphere | GeometryKind::Cylinder | GeometryKind::Cone => {
            Some((Vec3::splat(-0.5), Vec3::splat(0.5)))
        }
        GeometryKind::Plane => Some((Vec3::new(-0.5, -0.5, -0.001), Vec3::new(0.5, 0.5, 0.001))),
        GeometryKind::Capsule => {
            let r = if params[0] > 0.0 { params[0] } else { 0.5 };
            let l = if params[1] > 0.0 { params[1] } else { 1.0 };
            let hz = 0.5 * l + r;
            Some((Vec3::new(-r, -r, -hz), Vec3::new(r, r, hz)))
        }
        _ => None,
    }
}

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
fn deterministic_seg_color(semantic_id: u32) -> [u8; 3] {
    if semantic_id == 0 {
        return [0, 0, 0];
    }
    // Golden-ratio color hash for clean visually distinct semantic palette
    let h = semantic_id.wrapping_mul(2654435761u32);
    let r = (((h >> 16) & 0xFF) as u8).max(40);
    let g = (((h >> 8) & 0xFF) as u8).max(40);
    let b = ((h & 0xFF) as u8).max(40);
    [r, g, b]
}

// ============================================================================
// Compact Two-Level SAH BVH (Shared for GPU Raytracing + CPU RayPick)
// ============================================================================

#[derive(Clone, Copy)]
pub(crate) struct PrimBounds {
    pub(crate) bmin: Vec3,
    pub(crate) bmax: Vec3,
    pub(crate) centroid: Vec3,
    pub(crate) orig_idx: usize,
}

#[inline]
fn aabb_half_area(bmin: Vec3, bmax: Vec3) -> f32 {
    let e = (bmax - bmin).max(Vec3::ZERO);
    e.x * e.y + e.y * e.z + e.z * e.x
}

fn partition_sah(prims: &mut [PrimBounds], cmin: Vec3, cmax: Vec3) -> usize {
    const BINS: usize = 8;
    let extent = cmax - cmin;
    let mut best_cost = f32::INFINITY;
    let mut best_axis = usize::MAX;
    let mut best_plane = 0usize;

    for axis in 0..3 {
        let ext = extent[axis];
        if ext < 1e-6 {
            continue;
        }
        let inv_ext = (BINS as f32) / ext;
        let min_a = cmin[axis];

        let mut bin_min = [Vec3::splat(f32::INFINITY); BINS];
        let mut bin_max = [Vec3::splat(f32::NEG_INFINITY); BINS];
        let mut bin_cnt = [0u32; BINS];

        for p in prims.iter() {
            let b = (((p.centroid[axis] - min_a) * inv_ext) as usize).min(BINS - 1);
            bin_cnt[b] += 1;
            bin_min[b] = bin_min[b].min(p.bmin);
            bin_max[b] = bin_max[b].max(p.bmax);
        }

        let mut left_area = [0.0f32; BINS - 1];
        let mut left_cnt = [0u32; BINS - 1];
        let mut cur_min = Vec3::splat(f32::INFINITY);
        let mut cur_max = Vec3::splat(f32::NEG_INFINITY);
        let mut cur_cnt = 0u32;
        for i in 0..(BINS - 1) {
            cur_cnt += bin_cnt[i];
            if bin_cnt[i] > 0 {
                cur_min = cur_min.min(bin_min[i]);
                cur_max = cur_max.max(bin_max[i]);
            }
            left_cnt[i] = cur_cnt;
            left_area[i] = if cur_cnt > 0 {
                aabb_half_area(cur_min, cur_max)
            } else {
                0.0
            };
        }

        cur_min = Vec3::splat(f32::INFINITY);
        cur_max = Vec3::splat(f32::NEG_INFINITY);
        cur_cnt = 0;
        for i in (0..(BINS - 1)).rev() {
            let ri = i + 1;
            cur_cnt += bin_cnt[ri];
            if bin_cnt[ri] > 0 {
                cur_min = cur_min.min(bin_min[ri]);
                cur_max = cur_max.max(bin_max[ri]);
            }
            if left_cnt[i] > 0 && cur_cnt > 0 {
                let cost = left_area[i] * (left_cnt[i] as f32)
                    + aabb_half_area(cur_min, cur_max) * (cur_cnt as f32);
                if cost < best_cost {
                    best_cost = cost;
                    best_axis = axis;
                    best_plane = i;
                }
            }
        }
    }

    if best_axis < 3 {
        let min_a = cmin[best_axis];
        let inv_ext = (BINS as f32) / extent[best_axis];
        let mut i = 0usize;
        let mut j = prims.len();
        while i < j {
            let b = (((prims[i].centroid[best_axis] - min_a) * inv_ext) as usize).min(BINS - 1);
            if b <= best_plane {
                i += 1;
            } else {
                j -= 1;
                prims.swap(i, j);
            }
        }
        if i > 0 && i < prims.len() {
            return i;
        }
    }

    let axis = if extent.x >= extent.y && extent.x >= extent.z {
        0
    } else if extent.y >= extent.z {
        1
    } else {
        2
    };
    let mid = prims.len() / 2;
    prims.select_nth_unstable_by(mid, |a, b| {
        a.centroid[axis]
            .partial_cmp(&b.centroid[axis])
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    mid
}

pub(crate) fn build_flat_bvh(prims: &mut [PrimBounds], leaf_max: usize) -> (Vec<V2BvhNode>, Vec<usize>) {
    if prims.is_empty() {
        return (Vec::new(), Vec::new());
    }
    let mut nodes: Vec<V2BvhNode> = Vec::with_capacity(prims.len() * 2);
    let mut ordered: Vec<usize> = Vec::with_capacity(prims.len());

    fn fill_slot(
        slot: u32,
        prims: &mut [PrimBounds],
        nodes: &mut Vec<V2BvhNode>,
        ordered: &mut Vec<usize>,
        leaf_max: usize,
        depth: u32,
    ) {
        let mut bmin = Vec3::splat(f32::INFINITY);
        let mut bmax = Vec3::splat(f32::NEG_INFINITY);
        let mut cmin = Vec3::splat(f32::INFINITY);
        let mut cmax = Vec3::splat(f32::NEG_INFINITY);
        for p in prims.iter() {
            bmin = bmin.min(p.bmin);
            bmax = bmax.max(p.bmax);
            cmin = cmin.min(p.centroid);
            cmax = cmax.max(p.centroid);
        }
        nodes[slot as usize].bmin = bmin.to_array();
        nodes[slot as usize].bmax = bmax.to_array();

        let max_ext = (cmax - cmin).max_element();
        if prims.len() <= leaf_max || depth >= 28 || max_ext < 1e-6 {
            let first = ordered.len() as u32;
            for p in prims.iter() {
                ordered.push(p.orig_idx);
            }
            nodes[slot as usize].left_or_first = first;
            nodes[slot as usize].count = prims.len() as u32;
            return;
        }

        let mid = partition_sah(prims, cmin, cmax);
        let (l, r) = prims.split_at_mut(mid);
        let child_left = nodes.len() as u32;
        nodes.push(V2BvhNode::zeroed());
        nodes.push(V2BvhNode::zeroed());
        nodes[slot as usize].left_or_first = child_left;
        nodes[slot as usize].count = 0;

        fill_slot(child_left, l, nodes, ordered, leaf_max, depth + 1);
        fill_slot(child_left + 1, r, nodes, ordered, leaf_max, depth + 1);
    }

    nodes.push(V2BvhNode::zeroed());
    fill_slot(0, prims, &mut nodes, &mut ordered, leaf_max, 0);
    (nodes, ordered)
}

/// Grayscale `[0.0, 1.0]` heat-signature texture used by `ThermalCamera` when a visual
/// specifies `props::TEMPERATURE_MAP_URI` (`temperature_min`..`temperature_max` Kelvin).
#[derive(Clone, Debug)]
pub struct ThermalTex2D {
    pub width: u32,
    pub height: u32,
    pub data: Vec<f32>,
}

impl ThermalTex2D {
    pub fn sample(&self, u: f32, v: f32) -> f32 {
        if self.width == 0 || self.height == 0 || self.data.is_empty() {
            return 0.5;
        }
        let uu = u.rem_euclid(1.0);
        let vv = v.rem_euclid(1.0);
        let fx = uu * (self.width as f32) - 0.5;
        let fy = vv * (self.height as f32) - 0.5;
        let x0 = fx.floor() as i32;
        let y0 = fy.floor() as i32;
        let tx = fx - x0 as f32;
        let ty = fy - y0 as f32;
        let w = self.width as i32;
        let h = self.height as i32;
        let ix0 = x0.rem_euclid(w) as usize;
        let ix1 = (x0 + 1).rem_euclid(w) as usize;
        let iy0 = y0.rem_euclid(h) as usize;
        let iy1 = (y0 + 1).rem_euclid(h) as usize;
        let wu = self.width as usize;
        let c00 = self.data[iy0 * wu + ix0];
        let c10 = self.data[iy0 * wu + ix1];
        let c01 = self.data[iy1 * wu + ix0];
        let c11 = self.data[iy1 * wu + ix1];
        let a = c00 * (1.0 - tx) + c10 * tx;
        let b = c01 * (1.0 - tx) + c11 * tx;
        a * (1.0 - ty) + b * ty
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn load_thermal_texture_image(
    path: &str,
    cache: &mut HashMap<String, Arc<ThermalTex2D>>,
) -> Option<Arc<ThermalTex2D>> {
    if let Some(t) = cache.get(path) {
        return Some(t.clone());
    }
    let dyn_img = image::open(path).ok()?;
    let luma16 = dyn_img.to_luma16();
    let (w, h) = luma16.dimensions();
    if w == 0 || h == 0 {
        return None;
    }
    let inv = 1.0 / 65535.0f32;
    let data: Vec<f32> = luma16.as_raw().iter().map(|&v| (v as f32) * inv).collect();
    let arc = Arc::new(ThermalTex2D {
        width: w,
        height: h,
        data,
    });
    cache.insert(path.to_string(), arc.clone());
    Some(arc)
}

#[cfg(target_arch = "wasm32")]
fn load_thermal_texture_image(
    path: &str,
    cache: &mut HashMap<String, Arc<ThermalTex2D>>,
) -> Option<Arc<ThermalTex2D>> {
    cache.get(path).cloned()
}

fn extract_mesh_tris(mesh: &Mesh) -> (Vec<V2Tri>, Vec<[[f32; 2]; 3]>) {
    if mesh.primitive_topology() != PrimitiveTopology::TriangleList {
        return (Vec::new(), Vec::new());
    }
    let Some(VertexAttributeValues::Float32x3(positions)) =
        mesh.attribute(Mesh::ATTRIBUTE_POSITION)
    else {
        return (Vec::new(), Vec::new());
    };
    let uvs_opt: Option<&[[f32; 2]]> = match mesh.attribute(Mesh::ATTRIBUTE_UV_0) {
        Some(VertexAttributeValues::Float32x2(uvs)) => Some(uvs.as_slice()),
        _ => None,
    };
    let mut tris = Vec::new();
    let mut tri_uvs = Vec::new();
    let push_tri = |tris: &mut Vec<V2Tri>,
                    tri_uvs: &mut Vec<[[f32; 2]; 3]>,
                    i0: usize,
                    i1: usize,
                    i2: usize| {
        if i0 >= positions.len() || i1 >= positions.len() || i2 >= positions.len() {
            return;
        }
        let v0 = Vec3::from_array(positions[i0]);
        let v1 = Vec3::from_array(positions[i1]);
        let v2 = Vec3::from_array(positions[i2]);
        let e1 = v1 - v0;
        let e2 = v2 - v0;
        if e1.cross(e2).length_squared() < 1e-14 {
            return;
        }
        tris.push(V2Tri {
            v0: v0.to_array(),
            _p0: 0.0,
            e1: e1.to_array(),
            _p1: 0.0,
            e2: e2.to_array(),
            _p2: 0.0,
        });
        let uv = if let Some(uvs) = uvs_opt {
            if i0 < uvs.len() && i1 < uvs.len() && i2 < uvs.len() {
                [uvs[i0], uvs[i1], uvs[i2]]
            } else {
                [[0.0, 0.0]; 3]
            }
        } else {
            [[0.0, 0.0]; 3]
        };
        tri_uvs.push(uv);
    };

    match mesh.indices() {
        Some(Indices::U32(idx)) => {
            for c in idx.chunks_exact(3) {
                push_tri(
                    &mut tris,
                    &mut tri_uvs,
                    c[0] as usize,
                    c[1] as usize,
                    c[2] as usize,
                );
            }
        }
        Some(Indices::U16(idx)) => {
            for c in idx.chunks_exact(3) {
                push_tri(
                    &mut tris,
                    &mut tri_uvs,
                    c[0] as usize,
                    c[1] as usize,
                    c[2] as usize,
                );
            }
        }
        None => {
            for i in (0..positions.len()).step_by(3) {
                if i + 2 < positions.len() {
                    push_tri(&mut tris, &mut tri_uvs, i, i + 1, i + 2);
                }
            }
        }
    }
    (tris, tri_uvs)
}

#[derive(Clone, Copy)]
pub(crate) struct BlasEntry {
    pub(crate) node_offset: u32,
    pub(crate) tri_offset: u32,
    pub(crate) local_min: Vec3,
    pub(crate) local_max: Vec3,
}

#[derive(Clone)]
#[allow(dead_code)]
struct CpuPickInstance {
    world_mat: Mat4,
    inv_world: Mat4,
    local_min: Vec3,
    local_max: Vec3,
    blas_node_offset: u32,
    blas_tri_offset: u32,
    visibility_mask: u32,
    entity_id: u64,
    visual_id: u64,
    top_level_node_id: u64,
    visual_name: String,
    semantic_label: u32,
    instance_id: u32,
    has_temperature: bool,
    temperature: f32,
    thermal_map: Option<Arc<ThermalTex2D>>,
    thermal_map_min: f32,
    thermal_map_max: f32,
    has_laser_retro: bool,
    reflectivity: f32,
    lin_vel_bevy: Vec3,
    ang_vel_bevy: Vec3,
    pivot_bevy: Vec3,
}

#[inline]
fn cpu_safe_inv_dir(d: Vec3) -> Vec3 {
    let f = |c: f32| {
        if c.abs() < 1e-12 {
            if c < 0.0 { -1e12 } else { 1e12 }
        } else {
            1.0 / c
        }
    };
    Vec3::new(f(d.x), f(d.y), f(d.z))
}

#[inline]
fn cpu_hit_aabb_range(
    orig: Vec3,
    inv_dir: Vec3,
    bmin: Vec3,
    bmax: Vec3,
    t_min_in: f32,
    t_max: f32,
) -> f32 {
    let t0 = (bmin - orig) * inv_dir;
    let t1 = (bmax - orig) * inv_dir;
    let tmin = t0.min(t1).max_element().max(t_min_in);
    let tmax = t0.max(t1).min_element().min(t_max);
    if tmax >= tmin { tmin } else { f32::INFINITY }
}

#[inline]
pub fn cpu_hit_aabb(orig: Vec3, inv_dir: Vec3, bmin: Vec3, bmax: Vec3, t_max: f32) -> f32 {
    cpu_hit_aabb_range(orig, inv_dir, bmin, bmax, 1e-4, t_max)
}

/// CPU BLAS triangle raycast returning `(t, local_normal, bary_u, bary_v, tri_abs_idx)` for closest hit in `(t_min_in, best_t_in)`.
#[allow(clippy::too_many_arguments)]
fn cpu_trace_blas(
    nodes: &[V2BvhNode],
    tris: &[V2Tri],
    node_off: u32,
    tri_off: u32,
    orig: Vec3,
    dir: Vec3,
    t_min_in: f32,
    best_t_in: f32,
) -> Option<(f32, Vec3, f32, f32, usize)> {
    let inv_dir = cpu_safe_inv_dir(dir);
    let mut best_t = best_t_in;
    let mut best_n = Vec3::Y;
    let mut best_u = 0.0f32;
    let mut best_v = 0.0f32;
    let mut best_tri = 0usize;
    let mut hit = false;
    let mut stack = [0u32; 64];
    let mut sp = 1usize;
    stack[0] = 0;

    while sp > 0 {
        sp -= 1;
        let idx = stack[sp];
        let node = nodes[(node_off + idx) as usize];
        if cpu_hit_aabb_range(
            orig,
            inv_dir,
            Vec3::from_array(node.bmin),
            Vec3::from_array(node.bmax),
            t_min_in,
            best_t,
        ) >= best_t
        {
            continue;
        }
        if node.count > 0 {
            let first = (tri_off + node.left_or_first) as usize;
            for k in 0..(node.count as usize) {
                let tri = tris[first + k];
                let v0 = Vec3::from_array(tri.v0);
                let e1 = Vec3::from_array(tri.e1);
                let e2 = Vec3::from_array(tri.e2);
                let pvec = dir.cross(e2);
                let det = e1.dot(pvec);
                if det.abs() < 1e-8 {
                    continue;
                }
                let inv_det = 1.0 / det;
                let tvec = orig - v0;
                let u = tvec.dot(pvec) * inv_det;
                if !(0.0..=1.0).contains(&u) {
                    continue;
                }
                let qvec = tvec.cross(e1);
                let v = dir.dot(qvec) * inv_det;
                if v < 0.0 || u + v > 1.0 {
                    continue;
                }
                let t = e2.dot(qvec) * inv_det;
                if t > t_min_in && t < best_t {
                    best_t = t;
                    best_n = e1.cross(e2).normalize_or(Vec3::Y);
                    best_u = u;
                    best_v = v;
                    best_tri = first + k;
                    hit = true;
                }
            }
        } else {
            let left = node.left_or_first;
            let right = left + 1;
            let ln = nodes[(node_off + left) as usize];
            let rn = nodes[(node_off + right) as usize];
            let dl = cpu_hit_aabb_range(
                orig,
                inv_dir,
                Vec3::from_array(ln.bmin),
                Vec3::from_array(ln.bmax),
                t_min_in,
                best_t,
            );
            let dr = cpu_hit_aabb_range(
                orig,
                inv_dir,
                Vec3::from_array(rn.bmin),
                Vec3::from_array(rn.bmax),
                t_min_in,
                best_t,
            );
            if dl < dr {
                if dr < best_t && sp < 64 { stack[sp] = right; sp += 1; }
                if dl < best_t && sp < 64 { stack[sp] = left; sp += 1; }
            } else {
                if dl < best_t && sp < 64 { stack[sp] = left; sp += 1; }
                if dr < best_t && sp < 64 { stack[sp] = right; sp += 1; }
            }
        }
    }
    hit.then_some((best_t, best_n, best_u, best_v, best_tri))
}

/// Apply rigid-body rolling-shutter inverse motion compensation to a ray `(orig, dir)` in Bevy space.
#[inline]
pub fn apply_rolling_shutter_compensation(
    orig: Vec3,
    dir: Vec3,
    lin_vel: Vec3,
    ang_vel: Vec3,
    pivot: Vec3,
    dt_s: f32,
) -> (Vec3, Vec3) {
    if dt_s.abs() <= 1e-9 {
        return (orig, dir);
    }
    let mut eff_orig = orig - lin_vel * dt_s;
    let mut eff_dir = dir;
    let w_vec = ang_vel * (-dt_s);
    let angle = w_vec.length();
    if angle > 1e-7 {
        let axis = w_vec / angle;
        let (s, c) = angle.sin_cos();
        let rel = eff_orig - pivot;
        eff_orig = pivot + rel * c + axis.cross(rel) * s + axis * axis.dot(rel) * (1.0 - c);
        eff_dir = eff_dir * c + axis.cross(eff_dir) * s + axis * axis.dot(eff_dir) * (1.0 - c);
    }
    (eff_orig, eff_dir)
}

#[derive(Clone, Default)]
pub(crate) struct V2BvhCache {
    blas_cache: HashMap<AssetId<Mesh>, BlasEntry>,
    blas_empty: HashSet<AssetId<Mesh>>,
    /// Arc-wrapped so cloning `V2BvhCache` snapshots for Wasm picking / async WebGPU
    /// sensor batches is O(1) (0 bytes copied on 487k-tri BLAS arrays!).
    blas_nodes: Arc<Vec<V2BvhNode>>,
    blas_tris: Arc<Vec<V2Tri>>,
    blas_tri_uvs: Arc<Vec<[[f32; 2]; 3]>>,
    blas_version: u64,
    tlas_nodes: Vec<V2BvhNode>,
    #[allow(dead_code)]
    tlas_gpu_instances: Vec<V2GpuInstance>,
    tlas_cpu_instances: Vec<CpuPickInstance>,
    pub(crate) tlas_version: u64,
    tlas_cache_key: Option<(u64, usize, u64)>,
}

impl V2BvhCache {
    /// Free all BLAS/TLAS arrays on full world reset while strictly advancing
    /// `blas_version` and `tlas_version` so cached GPU buffers never alias stale versions.
    pub(crate) fn reset_preserving_versions(&mut self) {
        self.blas_cache.clear();
        self.blas_empty.clear();
        self.blas_nodes = Arc::new(Vec::new());
        self.blas_tris = Arc::new(Vec::new());
        self.blas_tri_uvs = Arc::new(Vec::new());
        self.blas_version = self.blas_version.wrapping_add(1).max(1);
        self.tlas_nodes.clear();
        self.tlas_gpu_instances.clear();
        self.tlas_cpu_instances.clear();
        self.tlas_version = self.tlas_version.wrapping_add(1).max(1);
        self.tlas_cache_key = None;
    }

    pub(crate) fn has_thermal_map_for_mask(&self, visibility_mask: u32) -> bool {
        self.tlas_cpu_instances
            .iter()
            .any(|inst| (inst.visibility_mask & visibility_mask) != 0 && inst.thermal_map.is_some())
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn blas_nodes(&self) -> Arc<Vec<V2BvhNode>> {
        self.blas_nodes.clone()
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn blas_tris(&self) -> Arc<Vec<V2Tri>> {
        self.blas_tris.clone()
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn blas_version(&self) -> u64 {
        self.blas_version
    }

    pub(crate) fn ensure_blas(&mut self, mesh_id: AssetId<Mesh>, meshes: &Assets<Mesh>) -> Option<BlasEntry> {
        if let Some(&entry) = self.blas_cache.get(&mesh_id) {
            return Some(entry);
        }
        if self.blas_empty.contains(&mesh_id) {
            return None;
        }
        let mesh = meshes.get(mesh_id)?;
        let (raw_tris, raw_uvs) = extract_mesh_tris(mesh);
        if raw_tris.is_empty() {
            self.blas_empty.insert(mesh_id);
            return None;
        }
        let mut local_min = Vec3::splat(f32::INFINITY);
        let mut local_max = Vec3::splat(f32::NEG_INFINITY);
        let mut prims = Vec::with_capacity(raw_tris.len());
        for (idx, t) in raw_tris.iter().enumerate() {
            let v0 = Vec3::from_array(t.v0);
            let v1 = v0 + Vec3::from_array(t.e1);
            let v2 = v0 + Vec3::from_array(t.e2);
            let bmin = v0.min(v1).min(v2);
            let bmax = v0.max(v1).max(v2);
            local_min = local_min.min(bmin);
            local_max = local_max.max(bmax);
            prims.push(PrimBounds {
                bmin,
                bmax,
                centroid: (v0 + v1 + v2) * (1.0 / 3.0),
                orig_idx: idx,
            });
        }
        let (nodes, ordered) = build_flat_bvh(&mut prims, 4);
        let blas_nodes_mut = Arc::make_mut(&mut self.blas_nodes);
        let blas_tris_mut = Arc::make_mut(&mut self.blas_tris);
        let blas_uvs_mut = Arc::make_mut(&mut self.blas_tri_uvs);
        let node_offset = blas_nodes_mut.len() as u32;
        let tri_offset = blas_tris_mut.len() as u32;
        blas_nodes_mut.extend(nodes);
        blas_tris_mut.reserve(ordered.len());
        blas_uvs_mut.reserve(ordered.len());
        for orig_idx in ordered {
            blas_tris_mut.push(raw_tris[orig_idx]);
            blas_uvs_mut.push(raw_uvs[orig_idx]);
        }
        let entry = BlasEntry {
            node_offset,
            tri_offset,
            local_min,
            local_max,
        };
        self.blas_cache.insert(mesh_id, entry);
        self.blas_version = self.blas_version.wrapping_add(1);
        Some(entry)
    }

    pub(crate) fn rebuild_tlas_if_needed(
        &mut self,
        geometry_version: u64,
        meshes: &Assets<Mesh>,
        mesh_instances: &[MeshInstanceSnap],
    ) {
        let count = mesh_instances.len();
        if let Some((gv, mc, bv)) = self.tlas_cache_key {
            if gv == geometry_version && mc == count && bv == self.blas_version {
                return;
            }
        }
        let mut gpu_insts = Vec::with_capacity(count);
        let mut cpu_insts = Vec::with_capacity(count);
        let mut prims = Vec::with_capacity(count);

        for snap in mesh_instances {
            // Never insert GUI-only overlays (nav_goal_beacon, gizmos, markers) into BVH
            // so they cannot produce Lidar/Thermal/Seg hits or intercept world RayPick.
            if is_gui_only_visibility(snap.visibility_mask) {
                continue;
            }
            let Some(blas) = self.ensure_blas(snap.mesh_id, meshes) else {
                continue;
            };
            if snap.world_mat.determinant().abs() < 1e-12 {
                continue;
            }
            let inv_world = snap.world_mat.inverse();
            let mut wmin = Vec3::splat(f32::INFINITY);
            let mut wmax = Vec3::splat(f32::NEG_INFINITY);
            for cx in [blas.local_min.x, blas.local_max.x] {
                for cy in [blas.local_min.y, blas.local_max.y] {
                    for cz in [blas.local_min.z, blas.local_max.z] {
                        let wp = snap.world_mat.transform_point3(Vec3::new(cx, cy, cz));
                        wmin = wmin.min(wp);
                        wmax = wmax.max(wp);
                    }
                }
            }
            // Slightly pad moving instances so rolling-shutter rays hit cleanly
            let vel_pad = snap.lin_vel_bevy.abs() * 0.15;
            wmin -= vel_pad;
            wmax += vel_pad;

            let idx = gpu_insts.len();
            let pivot_bevy = snap.world_mat.w_axis.truncate();
            gpu_insts.push(V2GpuInstance {
                inv_world: inv_world.to_cols_array_2d(),
                blas_node_offset: blas.node_offset,
                blas_tri_offset: blas.tri_offset,
                visibility_mask: snap.visibility_mask,
                semantic_label: snap.label,
                temperature: snap.temperature,
                reflectivity: snap.reflectivity,
                instance_id: snap.instance_id,
                has_temperature: if snap.has_temperature { 1 } else { 0 },
                lin_vel_bevy: snap.lin_vel_bevy.to_array(),
                has_laser_retro: if snap.has_laser_retro { 1 } else { 0 },
                ang_vel_bevy: snap.ang_vel_bevy.to_array(),
                _p1: 0.0,
                pivot_bevy: pivot_bevy.to_array(),
                _p2: 0.0,
            });
            cpu_insts.push(CpuPickInstance {
                world_mat: snap.world_mat,
                inv_world,
                local_min: blas.local_min,
                local_max: blas.local_max,
                blas_node_offset: blas.node_offset,
                blas_tri_offset: blas.tri_offset,
                visibility_mask: snap.visibility_mask,
                entity_id: snap.entity_id,
                visual_id: snap.visual_id,
                top_level_node_id: snap.top_level_node_id,
                visual_name: snap.visual_name.clone(),
                semantic_label: snap.label,
                instance_id: snap.instance_id,
                has_temperature: snap.has_temperature,
                temperature: snap.temperature,
                thermal_map: snap.thermal_map.clone(),
                thermal_map_min: snap.thermal_map_min,
                thermal_map_max: snap.thermal_map_max,
                has_laser_retro: snap.has_laser_retro,
                reflectivity: snap.reflectivity,
                lin_vel_bevy: snap.lin_vel_bevy,
                ang_vel_bevy: snap.ang_vel_bevy,
                pivot_bevy,
            });
            prims.push(PrimBounds {
                bmin: wmin,
                bmax: wmax,
                centroid: (wmin + wmax) * 0.5,
                orig_idx: idx,
            });
        }

        let (nodes, ordered) = build_flat_bvh(&mut prims, 2);
        let ordered_gpu: Vec<V2GpuInstance> = ordered.iter().map(|&i| gpu_insts[i]).collect();
        let ordered_cpu: Vec<CpuPickInstance> =
            ordered.iter().map(|&i| cpu_insts[i].clone()).collect();

        self.tlas_nodes = nodes;
        self.tlas_gpu_instances = ordered_gpu;
        self.tlas_cpu_instances = ordered_cpu;
        self.tlas_version = self.tlas_version.wrapping_add(1);
        self.tlas_cache_key = Some((geometry_version, count, self.blas_version));
    }

    /// CPU raycast against the two-level BVH in Bevy Y-up space, returning closest hit in Gazebo Z-up.
    pub(crate) fn raycast_pick_gz(
        &self,
        origin_gz: Vec3,
        dir_gz: Vec3,
        visibility_mask: u32,
    ) -> Option<RayPickReply> {
        if self.tlas_nodes.is_empty() {
            return None;
        }
        let orig_b = gz_to_bevy_dir(origin_gz);
        let dir_b = gz_to_bevy_dir(dir_gz).normalize_or(Vec3::X);
        let inv_dir = cpu_safe_inv_dir(dir_b);

        let mut best_t = f32::INFINITY;
        let mut best_normal_b = -dir_b;
        let mut best_inst: Option<&CpuPickInstance> = None;

        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let idx = stack[sp];
            let node = self.tlas_nodes[idx as usize];
            if cpu_hit_aabb(orig_b, inv_dir, Vec3::from_array(node.bmin), Vec3::from_array(node.bmax), best_t) >= best_t {
                continue;
            }
            if node.count > 0 {
                let first = node.left_or_first as usize;
                for k in 0..(node.count as usize) {
                    let inst = &self.tlas_cpu_instances[first + k];
                    if (inst.visibility_mask & visibility_mask) == 0 {
                        continue;
                    }
                    let o_l = inst.inv_world.transform_point3(orig_b);
                    let d_l = inst.inv_world.transform_vector3(dir_b);
                    if let Some((t, n_local, _, _, _)) = cpu_trace_blas(
                        &self.blas_nodes,
                        &self.blas_tris,
                        inst.blas_node_offset,
                        inst.blas_tri_offset,
                        o_l,
                        d_l,
                        1e-4,
                        best_t,
                    ) {
                        if t < best_t {
                            best_t = t;
                            // Normal transform = transpose(inv_world)
                            let mut n_world = inst
                                .inv_world
                                .transpose()
                                .transform_vector3(n_local)
                                .normalize_or(-dir_b);
                            if n_world.dot(dir_b) > 0.0 {
                                n_world = -n_world;
                            }
                            best_normal_b = n_world;
                            best_inst = Some(inst);
                        }
                    }
                }
            } else {
                let left = node.left_or_first;
                let right = left + 1;
                let ln = self.tlas_nodes[left as usize];
                let rn = self.tlas_nodes[right as usize];
                let dl = cpu_hit_aabb(orig_b, inv_dir, Vec3::from_array(ln.bmin), Vec3::from_array(ln.bmax), best_t);
                let dr = cpu_hit_aabb(orig_b, inv_dir, Vec3::from_array(rn.bmin), Vec3::from_array(rn.bmax), best_t);
                if dl < dr {
                    if dr < best_t && sp < 64 { stack[sp] = right; sp += 1; }
                    if dl < best_t && sp < 64 { stack[sp] = left; sp += 1; }
                } else {
                    if dl < best_t && sp < 64 { stack[sp] = left; sp += 1; }
                    if dr < best_t && sp < 64 { stack[sp] = right; sp += 1; }
                }
            }
        }

        let inst = best_inst?;
        let hit_pos_gz = bevy_to_gz_dir(orig_b + dir_b * best_t);
        let hit_norm_gz = bevy_to_gz_dir(best_normal_b).normalize_or(Vec3::Z);
        Some(RayPickReply {
            hit: 1,
            entity_id: inst.entity_id,
            visual_id: inst.visual_id,
            hit_pos: [hit_pos_gz.x as f64, hit_pos_gz.y as f64, hit_pos_gz.z as f64],
            hit_normal: [hit_norm_gz.x as f64, hit_norm_gz.y as f64, hit_norm_gz.z as f64],
            distance: best_t as f64,
            visual_name: inst.visual_name.clone(),
        })
    }

    /// Trace a single ray index against the two-level BVH (exact 1:1 mirror of `V2_RAYTRACE_WGSL`
    /// plus UV-sampled `ThermalTex2D` heat-signature textures for `ThermalCamera`).
    fn trace_one_ray_cpu(
        &self,
        params: &V2TraceParams,
        ray_table: &[V2RayTableEntry],
        ray_idx: usize,
    ) -> V2RayHitOut {
        let miss_aux = if params.mode == 2 { params.ambient_temp } else { 0.0 };
        let bg_sem = if params.seg_type == 1 {
            (params.seg_bg_label & 0xFF) << 16
        } else {
            params.seg_bg_label & 0xFF
        };
        if self.tlas_nodes.is_empty() {
            return V2RayHitOut {
                distance: f32::INFINITY,
                aux: miss_aux,
                semantic_id: bg_sem,
                return_index: 0,
            };
        }
        let origin = Vec3::from_array(params.origin);
        let bx = Vec3::from_array(params.basis_x);
        let by = Vec3::from_array(params.basis_y);
        let bz = Vec3::from_array(params.basis_z);

        let (ray_orig, dir_world, dt_s) = if params.mode == 0 {
            let j = (ray_idx as u32) / params.width.max(1);
            let i = (ray_idx as u32) - j * params.width.max(1);
            let az = params.h_min + (i as f32) * params.h_step;
            let inc = params.v_min + (j as f32) * params.v_step;
            let (sin_inc, cos_inc) = inc.sin_cos();
            let (sin_az, cos_az) = az.sin_cos();
            let dl = Vec3::new(cos_inc * cos_az, cos_inc * sin_az, sin_inc);
            (origin, (bx * dl.x + by * dl.y + bz * dl.z).normalize_or(Vec3::X), 0.0f32)
        } else if params.mode == 1 {
            let rt = ray_table[ray_idx];
            let ro = origin
                + bx * rt.origin_local[0]
                + by * rt.origin_local[1]
                + bz * rt.origin_local[2];
            let rd = (bx * rt.dir_local[0] + by * rt.dir_local[1] + bz * rt.dir_local[2])
                .normalize_or(Vec3::X);
            (ro, rd, rt.time_offset_s)
        } else {
            let py = (ray_idx as u32) / params.width.max(1);
            let px = (ray_idx as u32) - py * params.width.max(1);
            let ndc_x = ((px as f32 + 0.5) / params.width.max(1) as f32) * 2.0 - 1.0;
            let ndc_y = 1.0 - ((py as f32 + 0.5) / params.height.max(1) as f32) * 2.0;
            let dl = Vec3::new(1.0, -ndc_x * params.tan_half_h, ndc_y * params.tan_half_v)
                .normalize();
            (origin, (bx * dl.x + by * dl.y + bz * dl.z).normalize_or(Vec3::X), 0.0f32)
        };

        let t_min_trace = if params.mode == 2 {
            params.range_min.max(1e-4)
        } else {
            1e-4
        };
        let inv_dir = cpu_safe_inv_dir(dir_world);
        let mut best_t = params.range_max * 1.001 + 0.01;
        let mut hit_any = false;
        let mut best_aux = miss_aux;
        let mut best_sem = bg_sem;

        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let idx = stack[sp];
            let node = self.tlas_nodes[idx as usize];
            if cpu_hit_aabb_range(
                ray_orig,
                inv_dir,
                Vec3::from_array(node.bmin),
                Vec3::from_array(node.bmax),
                t_min_trace,
                best_t,
            ) >= best_t
            {
                continue;
            }
            if node.count > 0 {
                let first = node.left_or_first as usize;
                for k in 0..(node.count as usize) {
                    let inst = &self.tlas_cpu_instances[first + k];
                    if (inst.visibility_mask & params.visibility_mask) == 0 {
                        continue;
                    }
                    let (eff_o, eff_d) = apply_rolling_shutter_compensation(
                        ray_orig,
                        dir_world,
                        inst.lin_vel_bevy,
                        inst.ang_vel_bevy,
                        inst.pivot_bevy,
                        dt_s,
                    );
                    let o_l = inst.inv_world.transform_point3(eff_o);
                    let d_l = inst.inv_world.transform_vector3(eff_d);
                    if let Some((t, n_local, bu, bv, tri_abs_idx)) = cpu_trace_blas(
                        &self.blas_nodes,
                        &self.blas_tris,
                        inst.blas_node_offset,
                        inst.blas_tri_offset,
                        o_l,
                        d_l,
                        t_min_trace,
                        best_t,
                    ) {
                        if t < best_t {
                            best_t = t;
                            hit_any = true;
                            let ndotl = n_local
                                .normalize_or(Vec3::Y)
                                .dot(d_l.normalize_or(Vec3::X))
                                .abs();
                            best_aux = if params.mode == 2 {
                                if let Some(ref tex) = inst.thermal_map {
                                    let uvs = self
                                        .blas_tri_uvs
                                        .get(tri_abs_idx)
                                        .copied()
                                        .unwrap_or([[0.0, 0.0]; 3]);
                                    let w0 = 1.0 - bu - bv;
                                    let u = w0 * uvs[0][0] + bu * uvs[1][0] + bv * uvs[2][0];
                                    let v = w0 * uvs[0][1] + bu * uvs[1][1] + bv * uvs[2][1];
                                    let s = tex.sample(u, v);
                                    if inst.thermal_map_max > inst.thermal_map_min {
                                        inst.thermal_map_min
                                            + s * (inst.thermal_map_max - inst.thermal_map_min)
                                    } else if inst.has_temperature {
                                        params.ambient_temp
                                            + s * (inst.temperature - params.ambient_temp)
                                    } else {
                                        params.ambient_temp + s * 100.0
                                    }
                                } else if inst.has_temperature {
                                    inst.temperature
                                        + params.heat_source_temp_range * (ndotl - 0.5)
                                } else {
                                    params.ambient_temp
                                        + params.ambient_temp_range * (ndotl - 0.5)
                                }
                            } else if inst.has_laser_retro {
                                inst.reflectivity
                            } else {
                                inst.reflectivity * ndotl.max(0.15)
                            };
                            best_sem = if inst.semantic_label == 0 {
                                bg_sem
                            } else if params.seg_type == 1 {
                                ((inst.semantic_label & 0xFF) << 16) | (inst.instance_id & 0xFFFF)
                            } else {
                                inst.semantic_label & 0xFF
                            };
                        }
                    }
                }
            } else {
                let left = node.left_or_first;
                let right = left + 1;
                let ln = self.tlas_nodes[left as usize];
                let rn = self.tlas_nodes[right as usize];
                let dl = cpu_hit_aabb_range(
                    ray_orig,
                    inv_dir,
                    Vec3::from_array(ln.bmin),
                    Vec3::from_array(ln.bmax),
                    t_min_trace,
                    best_t,
                );
                let dr = cpu_hit_aabb_range(
                    ray_orig,
                    inv_dir,
                    Vec3::from_array(rn.bmin),
                    Vec3::from_array(rn.bmax),
                    t_min_trace,
                    best_t,
                );
                if dl < dr {
                    if dr < best_t && sp < 64 { stack[sp] = right; sp += 1; }
                    if dl < best_t && sp < 64 { stack[sp] = left; sp += 1; }
                } else {
                    if dl < best_t && sp < 64 { stack[sp] = left; sp += 1; }
                    if dr < best_t && sp < 64 { stack[sp] = right; sp += 1; }
                }
            }
        }

        if !hit_any || best_t > params.range_max {
            V2RayHitOut {
                distance: f32::INFINITY,
                aux: miss_aux,
                semantic_id: bg_sem,
                return_index: 0,
            }
        } else if best_t < params.range_min {
            V2RayHitOut {
                distance: f32::NEG_INFINITY,
                aux: if params.mode == 2 { best_aux } else { 0.0 },
                semantic_id: best_sem,
                return_index: 0,
            }
        } else {
            V2RayHitOut {
                distance: best_t,
                aux: best_aux,
                semantic_id: best_sem,
                return_index: 0,
            }
        }
    }

    /// CPU raytracer (used on frame-0 fallback AND for `ThermalCamera` heat-signature textures
    /// where per-triangle UV bilinear sampling is required). Parallelized on native for >= 4096 rays.
    fn trace_rays_cpu(
        &self,
        params: &V2TraceParams,
        ray_table: &[V2RayTableEntry],
    ) -> Vec<V2RayHitOut> {
        let count = params.ray_count as usize;
        if count == 0 {
            return Vec::new();
        }
        #[cfg(not(target_arch = "wasm32"))]
        if count >= 4096 {
            let n_threads = std::thread::available_parallelism()
                .map(|n| n.get())
                .unwrap_or(1)
                .clamp(1, 8);
            if n_threads > 1 {
                let mut out = vec![V2RayHitOut::zeroed(); count];
                let chunk_sz = count.div_ceil(n_threads);
                std::thread::scope(|s| {
                    for (ci, chunk) in out.chunks_mut(chunk_sz).enumerate() {
                        let base = ci * chunk_sz;
                        s.spawn(move || {
                            for (i, dst) in chunk.iter_mut().enumerate() {
                                *dst = self.trace_one_ray_cpu(params, ray_table, base + i);
                            }
                        });
                    }
                });
                return out;
            }
        }
        let mut out = Vec::with_capacity(count);
        for ray_idx in 0..count {
            out.push(self.trace_one_ray_cpu(params, ray_table, ray_idx));
        }
        out
    }
}

pub(crate) struct MeshInstanceSnap {
    pub(crate) mesh_id: AssetId<Mesh>,
    pub(crate) world_mat: Mat4,
    pub(crate) visibility_mask: u32,
    pub(crate) entity_id: u64,
    pub(crate) visual_id: u64,
    pub(crate) top_level_node_id: u64,
    pub(crate) visual_name: String,
    pub(crate) label: u32,
    pub(crate) instance_id: u32,
    pub(crate) has_temperature: bool,
    pub(crate) temperature: f32,
    pub(crate) thermal_map: Option<Arc<ThermalTex2D>>,
    pub(crate) thermal_map_min: f32,
    pub(crate) thermal_map_max: f32,
    pub(crate) has_laser_retro: bool,
    pub(crate) reflectivity: f32,
    pub(crate) lin_vel_bevy: Vec3,
    pub(crate) ang_vel_bevy: Vec3,
}

// ============================================================================
// GPU Compute Pipeline for Direct Lidar / RayTable / Thermal / Segmentation
// ============================================================================

#[derive(Resource, Clone, Default)]
pub struct V2SharedGpuHandles(pub Arc<OnceLock<(RenderDevice, RenderQueue)>>);

#[cfg(not(target_arch = "wasm32"))]
#[derive(Default)]
pub struct V2RaytraceGpuState {
    layout: Option<wgpu::BindGroupLayout>,
    pipeline: Option<wgpu::ComputePipeline>,
    blas_version: u64,
    blas_nodes_buf: Option<wgpu::Buffer>,
    blas_tris_buf: Option<wgpu::Buffer>,
    tlas_version: u64,
    tlas_nodes_cap: u64,
    tlas_nodes_buf: Option<wgpu::Buffer>,
    tlas_inst_cap: u64,
    tlas_inst_buf: Option<wgpu::Buffer>,
    ray_table_cap: u64,
    ray_table_buf: Option<wgpu::Buffer>,
    params_buf: Option<wgpu::Buffer>,
    out_cap: u64,
    out_gpu: Option<wgpu::Buffer>,
    out_staging: Option<wgpu::Buffer>,
}

#[cfg(not(target_arch = "wasm32"))]
impl V2RaytraceGpuState {
    fn ensure_pipeline(&mut self, dev: &wgpu::Device) {
        if self.pipeline.is_some() {
            return;
        }
        let ro_storage = |binding| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Storage { read_only: true },
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        };
        let layout = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("gz_v2_rt_bgl"),
            entries: &[
                ro_storage(0),
                ro_storage(1),
                ro_storage(2),
                ro_storage(3),
                ro_storage(4),
                wgpu::BindGroupLayoutEntry {
                    binding: 5,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 6,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let pl_layout = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("gz_v2_rt_pl"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let shader = dev.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("gz_v2_rt_wgsl"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(V2_RAYTRACE_WGSL)),
        });
        let pipeline = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("gz_v2_rt_pipeline"),
            layout: Some(&pl_layout),
            module: &shader,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        self.params_buf = Some(dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_v2_rt_params"),
            size: std::mem::size_of::<V2TraceParams>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        }));
        self.layout = Some(layout);
        self.pipeline = Some(pipeline);
    }

    fn upload_bvh_if_needed(
        &mut self,
        dev: &wgpu::Device,
        queue: &wgpu::Queue,
        bvh: &V2BvhCache,
    ) {
        self.ensure_pipeline(dev);

        // Upload BLAS when version changes
        if self.blas_nodes_buf.is_none() || self.blas_version != bvh.blas_version {
            let dummy_node = [V2BvhNode::zeroed()];
            let nbytes = if bvh.blas_nodes.is_empty() {
                bytemuck::cast_slice(&dummy_node)
            } else {
                bytemuck::cast_slice(&bvh.blas_nodes)
            };
            let dummy_tri = [V2Tri::zeroed()];
            let tbytes = if bvh.blas_tris.is_empty() {
                bytemuck::cast_slice(&dummy_tri)
            } else {
                bytemuck::cast_slice(&bvh.blas_tris)
            };
            let nb = dev.create_buffer(&wgpu::BufferDescriptor {
                label: Some("gz_v2_blas_nodes"),
                size: nbytes.len().max(32) as u64,
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            queue.write_buffer(&nb, 0, nbytes);
            let tb = dev.create_buffer(&wgpu::BufferDescriptor {
                label: Some("gz_v2_blas_tris"),
                size: tbytes.len().max(48) as u64,
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            queue.write_buffer(&tb, 0, tbytes);
            self.blas_nodes_buf = Some(nb);
            self.blas_tris_buf = Some(tb);
            self.blas_version = bvh.blas_version;
        }

        // Upload TLAS when version changes
        if self.tlas_nodes_buf.is_none() || self.tlas_version != bvh.tlas_version {
            let dummy_node = [V2BvhNode::zeroed()];
            let nbytes = if bvh.tlas_nodes.is_empty() {
                bytemuck::cast_slice(&dummy_node)
            } else {
                bytemuck::cast_slice(&bvh.tlas_nodes)
            };
            let dummy_inst = [V2GpuInstance::zeroed()];
            let ibytes = if bvh.tlas_gpu_instances.is_empty() {
                bytemuck::cast_slice(&dummy_inst)
            } else {
                bytemuck::cast_slice(&bvh.tlas_gpu_instances)
            };
            let need_n = (nbytes.len().max(32)) as u64;
            if self.tlas_nodes_buf.is_none() || self.tlas_nodes_cap < need_n {
                let cap = need_n.next_power_of_two().max(1024);
                self.tlas_nodes_buf = Some(dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("gz_v2_tlas_nodes"),
                    size: cap,
                    usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                }));
                self.tlas_nodes_cap = cap;
            }
            queue.write_buffer(self.tlas_nodes_buf.as_ref().unwrap(), 0, nbytes);

            let need_i = (ibytes.len().max(144)) as u64;
            if self.tlas_inst_buf.is_none() || self.tlas_inst_cap < need_i {
                let cap = need_i.next_power_of_two().max(1024);
                self.tlas_inst_buf = Some(dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("gz_v2_tlas_insts"),
                    size: cap,
                    usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                }));
                self.tlas_inst_cap = cap;
            }
            queue.write_buffer(self.tlas_inst_buf.as_ref().unwrap(), 0, ibytes);
            self.tlas_version = bvh.tlas_version;
        }
    }

    /// Encode a single raytrace compute pass + staging copy onto a caller-owned
    /// `CommandEncoder`, returning `(staging_buffer, out_bytes)` for batched wait.
    /// Note: callers encoding multiple compute jobs into the same encoder should
    /// only use this when there is 1 compute job (the common case: 1 Lidar per
    /// batch), or allocate separate per-job params/staging buffers.
    fn encode_raytrace_into(
        &mut self,
        dev: &wgpu::Device,
        queue: &wgpu::Queue,
        params: &V2TraceParams,
        ray_table: &[V2RayTableEntry],
        encoder: &mut wgpu::CommandEncoder,
    ) -> Option<(wgpu::Buffer, u64)> {
        let ray_count = params.ray_count as usize;
        if ray_count == 0 || self.blas_nodes_buf.is_none() || self.tlas_nodes_buf.is_none() {
            return None;
        }
        self.ensure_pipeline(dev);

        let dummy_rt = [V2RayTableEntry::zeroed()];
        let rt_bytes = if ray_table.is_empty() {
            bytemuck::cast_slice(&dummy_rt)
        } else {
            bytemuck::cast_slice(ray_table)
        };
        let need_rt = (rt_bytes.len().max(32)) as u64;
        if self.ray_table_buf.is_none() || self.ray_table_cap < need_rt {
            let cap = need_rt.next_power_of_two().max(1024);
            self.ray_table_buf = Some(dev.create_buffer(&wgpu::BufferDescriptor {
                label: Some("gz_v2_ray_table"),
                size: cap,
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            }));
            self.ray_table_cap = cap;
        }
        queue.write_buffer(self.ray_table_buf.as_ref().unwrap(), 0, rt_bytes);

        let out_bytes = (ray_count * std::mem::size_of::<V2RayHitOut>()) as u64;
        if self.out_gpu.is_none() || self.out_cap < out_bytes {
            let cap = out_bytes.next_power_of_two().max(4096);
            self.out_gpu = Some(dev.create_buffer(&wgpu::BufferDescriptor {
                label: Some("gz_v2_rt_out"),
                size: cap,
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
                mapped_at_creation: false,
            }));
            self.out_staging = Some(dev.create_buffer(&wgpu::BufferDescriptor {
                label: Some("gz_v2_rt_staging"),
                size: cap,
                usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                mapped_at_creation: false,
            }));
            self.out_cap = cap;
        }

        queue.write_buffer(
            self.params_buf.as_ref().unwrap(),
            0,
            bytemuck::bytes_of(params),
        );

        let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("gz_v2_rt_bg"),
            layout: self.layout.as_ref().unwrap(),
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: self.blas_nodes_buf.as_ref().unwrap().as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: self.blas_tris_buf.as_ref().unwrap().as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: self.tlas_nodes_buf.as_ref().unwrap().as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: self.tlas_inst_buf.as_ref().unwrap().as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: self.ray_table_buf.as_ref().unwrap().as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: self.params_buf.as_ref().unwrap().as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: self.out_gpu.as_ref().unwrap().as_entire_binding(),
                },
            ],
        });

        {
            let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("gz_v2_rt_pass"),
                timestamp_writes: None,
            });
            cpass.set_pipeline(self.pipeline.as_ref().unwrap());
            cpass.set_bind_group(0, &bg, &[]);
            cpass.dispatch_workgroups((params.ray_count).div_ceil(64), 1, 1);
        }
        let staging = self.out_staging.as_ref().unwrap().clone();
        encoder.copy_buffer_to_buffer(self.out_gpu.as_ref().unwrap(), 0, &staging, 0, out_bytes);
        Some((staging, out_bytes))
    }

    fn execute_raytrace(
        &mut self,
        render_dev: &RenderDevice,
        render_queue: &RenderQueue,
        bvh: &V2BvhCache,
        params: &V2TraceParams,
        ray_table: &[V2RayTableEntry],
    ) -> Vec<V2RayHitOut> {
        let ray_count = params.ray_count as usize;
        if ray_count == 0 {
            return Vec::new();
        }
        let dev = render_dev.wgpu_device();
        let queue: &wgpu::Queue = render_queue;
        self.upload_bvh_if_needed(dev, queue, bvh);

        let mut encoder = dev.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("gz_v2_rt_encoder"),
        });
        let Some((staging, out_bytes)) =
            self.encode_raytrace_into(dev, queue, params, ray_table, &mut encoder)
        else {
            return vec![V2RayHitOut::zeroed(); ray_count];
        };
        let sub_idx = queue.submit(std::iter::once(encoder.finish()));

        let slice = staging.slice(..out_bytes);
        slice.map_async(wgpu::MapMode::Read, |_| {});
        let _ = render_dev.poll(wgpu::PollType::Wait {
            submission_index: Some(sub_idx),
            timeout: Some(Duration::from_millis(2000)),
        });

        let mut hits = vec![V2RayHitOut::zeroed(); ray_count];
        if let Ok(mapped) = slice.get_mapped_range() {
            bytemuck::cast_slice_mut::<V2RayHitOut, u8>(&mut hits).copy_from_slice(&mapped);
        }
        staging.unmap();
        hits
    }
}

// ============================================================================
// Scene Graph Entities, Components & Dual-Namespace State
// ============================================================================

/// Metadata attached to every v2 visual node and propagated onto its mesh children (including glTF).
#[derive(Component, Clone, Debug)]
#[allow(dead_code)]
pub struct V2VisualMeta {
    pub namespace: String,
    pub node_id: u64,
    pub entity_id: u64,
    pub top_level_node_id: u64,
    pub name: String,
    pub visibility_mask: u32,
    pub label: u32,
    pub instance_id: u32,
    pub has_temperature: bool,
    pub temperature: f32,
    pub thermal_map: Option<Arc<ThermalTex2D>>,
    pub thermal_map_min: f32,
    pub thermal_map_max: f32,
    pub has_laser_retro: bool,
    pub reflectivity: f32,
    pub wireframe: bool,
    pub depth_check_enabled: bool,
    pub transparency: f32,
    /// True once an explicit `VisualFlagsUpdate` with `VISUAL_FLAG_TRANSPARENCY` was applied,
    /// so `transparency` directly specifies the override rather than combining with `mat_transparency`.
    pub transparency_overridden: bool,
    /// Material's unmodified `diffuse[3]` alpha (before `mat_transparency`) to avoid double-multiplying.
    pub mat_diffuse_alpha: f32,
    /// Material's own `MaterialUpsert.transparency` (`0.0` for embedded glTF materials).
    pub mat_transparency: f32,
    /// Material's `MaterialUpsert.depth_write_enabled` (`true` for embedded glTF materials).
    pub mat_depth_write: bool,
    /// Optional material handle override (e.g. from `VISUAL_FLAG_MATERIAL` on glTF or updated material).
    pub material_override: Option<Handle<StandardMaterial>>,
    /// Monotonic version of the bound `MaterialRecord`, bumped on in-place `MaterialUpsert` mutations.
    pub mat_version: u64,
    pub cast_shadows: bool,
    pub lin_vel_bevy: Vec3,
    pub ang_vel_bevy: Vec3,
    pub flags_version: u64,
}

/// Marker on spawned mesh entities tracking original mesh & material state so hollow wireframe,
/// transparency, material swap, and X-ray overrides preserve original PBR colors, glTF textures,
/// and exact BVH/RayPick triangle meshes!
#[derive(Component, Clone)]
pub struct V2MeshOverrideState {
    pub orig_mesh: Handle<Mesh>,
    pub orig_mat: Handle<StandardMaterial>,
    pub base_alpha: f32,
    pub orig_alpha_mode: AlphaMode,
    pub applied_flags_version: u64,
    pub applied_mat_version: u64,
    pub cloned_for_override: bool,
    pub wireframe_active: bool,
}

/// Tag identifying a v2 viewport `Camera3d` entity.
#[derive(Component)]
#[allow(dead_code)]
pub struct V2ViewportCamera {
    pub client_id: u64,
    pub camera_id: u64,
}

/// Tag identifying a v2 viewport's paired Layer-32/33 X-ray overlay `Camera3d` entity.
#[cfg(not(target_arch = "wasm32"))]
#[derive(Component)]
#[allow(dead_code)]
pub struct V2ViewportOverlayCamera {
    pub client_id: u64,
    pub camera_id: u64,
}

/// Tag identifying a v2 raster sensor `Camera3d` entity.
#[derive(Component)]
#[allow(dead_code)]
pub struct V2SensorCamera {
    pub sensor_id: u64,
    pub is_depth_only: bool,
    pub has_custom_bg: bool,
}

#[allow(dead_code)]
struct ClientSession {
    client_id: u64,
    role: ClientRole,
    namespace_prefix: String,
    client_name: String,
    asset_root_uris: Vec<String>,
    supported_transports: u32,
    last_activity: Instant,
    last_seq: u64,
    last_epoch: u64,
}

struct MaterialRecord {
    spec: MaterialUpsert,
    handle: Handle<StandardMaterial>,
    version: u64,
}

#[allow(dead_code)]
struct NodeRecord {
    spec: NodeUpsert,
    entity: Entity,
    mesh_child: Option<Entity>,
    is_gltf: bool,
    geom_scale: Vec3,
    base_mat_handle: Option<Handle<StandardMaterial>>,
    transparency_overridden: bool,
    unresolved_parent: bool,
    lin_vel_gz: Vec3,
    ang_vel_gz: Vec3,
    top_level_node_id: u64,
    eff_label: u32,
    eff_has_temperature: bool,
    eff_temperature: f32,
    eff_thermal_map: Option<Arc<ThermalTex2D>>,
    eff_thermal_map_min: f32,
    eff_thermal_map_max: f32,
    eff_has_laser_retro: bool,
    eff_laser_retro: f32,
    instance_id: u32,
    flags_version: u64,
}

struct LightRecord {
    spec: LightUpsert,
    entity: Entity,
}

/// 6-face 90-degree cubemap camera rig for `SensorKind::WideAngleCamera`:
/// indices `[0=+X right, 1=-X left, 2=+Y up, 3=-Y down, 4=-Z forward, 5=+Z back]`.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
struct WideAngleCubeRig {
    face_cams: [Entity; 6],
    face_images: [Handle<Image>; 6],
    env_size: u32,
}

/// Parsed Gazebo `CameraLens` specification for `WideAngleCamera`.
#[derive(Clone, Copy, Debug)]
pub struct WideAngleLensSpec {
    pub lens_type: i64,
    pub c1: f64,
    pub c2: f64,
    pub c3: f64,
    pub f: f64,
    pub fun: u32, // 0=Identity, 1=Sin, 2=Tan
    pub cutoff_angle: f64,
    pub scale_to_hfov: bool,
    pub env_texture_size: u32,
    pub hfov: f64,
    pub f_eff: f64,
    pub cut_radius: f64,
}

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
struct SensorRecord {
    spec: SensorUpsert,
    cam_entity: Option<Entity>,
    color_image: Option<Handle<Image>>,
    cube_rig: Option<WideAngleCubeRig>,
    color_target_active: bool,
    near_plane: f32,
    synced_quality_ver: u64,
}

impl SensorRecord {
    fn all_cam_entities(&self) -> Vec<Entity> {
        let mut out = Vec::with_capacity(6);
        if let Some(ce) = self.cam_entity {
            out.push(ce);
        }
        if let Some(ref rig) = self.cube_rig {
            out.extend_from_slice(&rig.face_cams);
        }
        out
    }
}

#[allow(dead_code)]
struct DynamicGeomRecord {
    spec: DynamicGeometryUpsert,
    entity: Entity,
    mesh_handle: Handle<Mesh>,
    mat_handle: Handle<StandardMaterial>,
    eff_vis_mask: u32,
    eff_depth_check: bool,
    unresolved_parent: bool,
}

#[derive(Default)]
#[allow(dead_code)]
struct NamespaceState {
    prefix: String,
    materials: HashMap<u64, MaterialRecord>,
    nodes: HashMap<u64, NodeRecord>,
    lights: HashMap<u64, LightRecord>,
    sensors: HashMap<u64, SensorRecord>,
    dynamic_geoms: HashMap<u64, DynamicGeomRecord>,
    entity_to_nodes: HashMap<u64, Vec<u64>>,
}

#[cfg(not(target_arch = "wasm32"))]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct ViewportKey {
    client_id: u64,
    camera_id: u64,
}

#[cfg(not(target_arch = "wasm32"))]
#[allow(dead_code)]
struct ViewportState {
    client_id: u64,
    camera_id: u64,
    namespace_prefix: String,
    cam_entity: Entity,
    overlay_cam_entity: Entity,
    color_image: Handle<Image>,
    shm_writer: Arc<Mutex<ShmViewportWriter>>,
    notify_pub: Option<Arc<V2Publisher>>,
    generation: u32,
    frame_id: Arc<AtomicU64>,
    width: u32,
    height: u32,
    pixel_format: ShmPixelFormat,
    config: ViewportConfig,
    active: bool,
    exposure_override: Option<f32>,
    tonemapper_override: Option<String>,
    synced_quality_ver: u64,
    /// `FrameCount::0` on which this viewport last rendered; used to ensure Bevy's
    /// TAA history ping-pong (`frame_count % 2`) and `TextureCache` (3-tick TTL)
    /// reset cleanly whenever a non-viewport tick caused a frame gap.
    last_rendered_frame_count: Option<u32>,
    fps_state: Arc<Mutex<ViewportFpsState>>,
    pending_config_reply: Option<(Sender<Vec<Vec<u8>>>, ViewportConfigReply)>,
}

#[cfg(not(target_arch = "wasm32"))]
pub struct ViewportFpsState {
    last_frame: Instant,
    ema_ms: f32,
    ema_render_ms: f32,
}

#[cfg(not(target_arch = "wasm32"))]
impl Default for ViewportFpsState {
    fn default() -> Self {
        Self {
            last_frame: Instant::now(),
            ema_ms: 16.6,
            ema_render_ms: 0.0,
        }
    }
}

// ============================================================================
// Main World -> Render World Bridge Resources
// ============================================================================

#[cfg(not(target_arch = "wasm32"))]
#[derive(Clone)]
pub struct V2ViewportRenderJob {
    pub key: (u64, u64),
    pub camera_id: u64,
    pub generation: u32,
    pub width: u32,
    pub height: u32,
    pub pixel_format: ShmPixelFormat,
    pub color_image_id: AssetId<Image>,
    pub shm_writer: Arc<Mutex<ShmViewportWriter>>,
    pub(crate) notify_pub: Option<Arc<V2Publisher>>,
    pub frame_id_counter: Arc<AtomicU64>,
    pub fps_state: Arc<Mutex<ViewportFpsState>>,
    pub sync_reply: Option<(Sender<Vec<Vec<u8>>>, ViewportConfigReply)>,
    pub screenshot_out: Option<PathBuf>,
    pub started_at: Instant,
}

#[derive(Clone)]
pub struct V2WideAngleJob {
    pub face_image_ids: [AssetId<Image>; 6],
    pub params: V2WideAngleParams,
}

#[derive(Clone)]
pub struct V2RasterSensorJob {
    pub item_index: usize,
    pub sensor_id: u64,
    pub kind: SensorKind,
    pub cam_entity: Entity,
    pub color_image_id: Option<AssetId<Image>>,
    pub wide_angle: Option<V2WideAngleJob>,
    pub width: u32,
    pub height: u32,
    pub hfov: f32,
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
    pub near_plane: f32,
    pub depth_near: f32,
    pub depth_far: f32,
    pub output_mask: u32,
    pub pixel_format: u32,
    pub want_rgb: bool,
    pub want_depth: bool,
    pub started_at: Instant,
}

/// Snapshot of a labeled mesh instance for `BoundingBoxCamera` (`Full2D` & `Box3D` OBB merging).
#[derive(Clone, Debug)]
pub struct BBoxInstanceSnap {
    pub top_level_node_id: u64,
    pub instance_id: u32,
    pub label: u32,
    pub world_mat: Mat4,
    pub local_min: Vec3,
    pub local_max: Vec3,
    pub group_world_rot: Quat,
}

#[derive(Clone)]
pub struct V2ComputeSensorJob {
    pub item_index: usize,
    pub sensor_id: u64,
    pub kind: SensorKind,
    pub width: u32,
    pub height: u32,
    pub pixel_format: u32,
    pub params: V2TraceParams,
    pub ray_table: Vec<V2RayTableEntry>,
    pub want_intensity: bool,
    pub want_return_index: bool,
    pub want_semantic_id: bool,
    pub want_seg_rgb: bool,
    pub seg_bg_label: u32,
    pub seg_bg_color: [u8; 3],
    pub thermal_has_clamp: bool,
    pub thermal_min: f32,
    pub thermal_max: f32,
    pub thermal_resolution: f32,
    pub force_cpu_trace: bool,
    pub bbox_kind: BoundingBoxKind,
    pub bbox_pose: Pose3d,
    pub bbox_near: f32,
    pub bbox_far: f32,
    pub bbox_instances: Option<Arc<Vec<BBoxInstanceSnap>>>,
    pub started_at: Instant,
}

#[cfg(not(target_arch = "wasm32"))]
#[derive(Clone)]
#[allow(dead_code)]
pub struct V2PendingRasterBatch {
    pub world_epoch: u64,
    pub batch_seq: u64,
    pub sim_time: f64,
    pub total_items: usize,
    pub precomputed: Vec<(usize, SensorResultItem)>,
    pub compute_jobs: Vec<V2ComputeSensorJob>,
    pub rt_gpu: Arc<Mutex<V2RaytraceGpuState>>,
    pub sensor_pools: Arc<Mutex<SensorPoolManager>>,
    pub raster_jobs: Vec<V2RasterSensorJob>,
    pub reply_tx: Sender<Vec<Vec<u8>>>,
    pub reply_buf_pool: Option<Arc<Mutex<Vec<Vec<u8>>>>>,
    pub prof: Option<SensorBatchProfSample>,
}

#[cfg(not(target_arch = "wasm32"))]
#[derive(Resource, Clone, Default, ExtractResource)]
#[extract_app(RenderApp)]
pub struct V2ExtractedFrame {
    pub viewport_jobs: Vec<V2ViewportRenderJob>,
    pub sensor_batch: Option<V2PendingRasterBatch>,
    pub total_viewport_frames: Arc<AtomicU64>,
    pub screenshot_saved: Arc<AtomicBool>,
    pub last_render_finish: Arc<Mutex<Option<Instant>>>,
}

/// Deferred sensor batch waiting 1 frame for newly spawned sensor cameras to materialize.
struct DeferredSensorBatch {
    trig: SensorBatchTrigger,
    reply_tx: Sender<Vec<Vec<u8>>>,
    #[allow(dead_code)]
    rx_at: Instant,
    #[allow(dead_code)]
    is_inproc: bool,
}

#[cfg(target_arch = "wasm32")]
#[derive(Clone)]
pub struct V2WasmPendingSensorBatch {
    pub world_epoch: u64,
    pub batch_seq: u64,
    pub sim_time: f64,
    pub precomputed: Vec<(usize, SensorResultItem)>,
    pub compute_jobs: Vec<V2ComputeSensorJob>,
    pub(crate) bvh_snap: Option<Arc<V2BvhCache>>,
    pub raster_jobs: Vec<V2RasterSensorJob>,
    pub reply_tx: Sender<Vec<Vec<u8>>>,
    pub sensor_frames_rendered: Arc<AtomicU64>,
}

#[cfg(target_arch = "wasm32")]
#[derive(Resource, Clone, Default, ExtractResource)]
#[extract_app(RenderApp)]
pub struct V2WasmExtractedSensors {
    pub sensor_batch: Option<V2WasmPendingSensorBatch>,
}

#[cfg(target_arch = "wasm32")]
#[derive(Clone, Copy, Debug)]
enum WebTextureSlot {
    BaseColor,
    Normal,
    MetallicRoughness,
    Emissive,
    Occlusion,
}

#[cfg(target_arch = "wasm32")]
struct PendingWebTexture {
    ns_prefix: String,
    material_id: u64,
    slot: WebTextureSlot,
}

#[cfg(target_arch = "wasm32")]
struct PendingWebGltf {
    ns_prefix: String,
    node_id: u64,
    node_entity: Entity,
    meta: V2VisualMeta,
}

#[cfg(target_arch = "wasm32")]
#[derive(Clone)]
struct CachedWebHdr {
    ibl_cubemap: Handle<Image>,
    sky_cubemap: Handle<Image>,
    sun: Option<crate::env_map::ExtractedSun>,
    sky: Arc<crate::env_map::SkyEquirect>,
}

#[cfg(target_arch = "wasm32")]
struct PendingWebMesh {
    ns_prefix: String,
    node_id: u64,
    node_entity: Entity,
    kind: AssetKind,
    spec: NodeUpsert,
    meta: V2VisualMeta,
}

// ============================================================================
// Main World Protocol v2 Server Resource
// ============================================================================

/// Captured startup defaults restored by `RendererSettingsOp::ResetDefaults`.
#[derive(Clone, Debug)]
struct InitialRendererDefaults {
    tier: QualityTier,
    flags: u32,
    gi_enabled: bool,
    exposure_ev: f32,
    env_map_override: EnvMapOverride,
    ibl_intensity_override: Option<f32>,
    env_map_intensity: f32,
}

#[derive(Resource)]
pub struct V2ServerState {
    cfg: V2ServerConfig,
    transport: Option<V2Transport>,
    next_client_id: u64,
    next_instance_id: u32,
    #[allow(dead_code)]
    next_cam_order: isize,
    authoritative_present: bool,
    authoritative_client_id: u64,
    world_epoch: u64,
    world_latest_seq: u64,
    has_world_scene_config: bool,
    last_world_scene_config: SceneConfigDelta,
    clients: HashMap<u64, ClientSession>,
    namespaces: HashMap<String, NamespaceState>,
    #[cfg(not(target_arch = "wasm32"))]
    viewports: HashMap<ViewportKey, ViewportState>,
    tex_cache: HashMap<(String, bool), Handle<Image>>,
    thermal_tex_cache: HashMap<String, Arc<ThermalTex2D>>,
    top_level_instance_ids: HashMap<(String, u64), u32>,
    mesh_uri_cache: HashMap<String, Handle<Mesh>>,
    inline_mesh_cache: HashMap<u64, Handle<Mesh>>,
    mesh_aabb_cache: HashMap<AssetId<Mesh>, Option<(Vec3, Vec3)>>,
    #[cfg(target_arch = "wasm32")]
    web_resolved_gltf_urls: HashMap<String, String>,
    #[cfg(target_arch = "wasm32")]
    pending_web_gltf: HashMap<String, Vec<PendingWebGltf>>,
    #[cfg(target_arch = "wasm32")]
    pending_web_meshes: HashMap<String, Vec<PendingWebMesh>>,
    #[cfg(target_arch = "wasm32")]
    pending_web_textures: HashMap<(String, bool), Vec<PendingWebTexture>>,
    #[cfg(target_arch = "wasm32")]
    web_hdr_cache: HashMap<String, CachedWebHdr>,
    bvh: V2BvhCache,
    #[cfg(not(target_arch = "wasm32"))]
    rt_gpu: Arc<Mutex<V2RaytraceGpuState>>,
    #[cfg(not(target_arch = "wasm32"))]
    sensor_pools: Arc<Mutex<SensorPoolManager>>,
    #[cfg(not(target_arch = "wasm32"))]
    sensor_pools_inproc: Option<Arc<Mutex<SensorPoolManager>>>,
    #[cfg(not(target_arch = "wasm32"))]
    external_stop: Option<Arc<AtomicBool>>,
    visual_flags_epoch: u64,
    deferred_sensor_batches: VecDeque<DeferredSensorBatch>,
    #[cfg(target_arch = "wasm32")]
    sensor_frames_rendered: Arc<AtomicU64>,
    #[cfg(target_arch = "wasm32")]
    last_sensor_batch_seq: u64,
    #[cfg(not(target_arch = "wasm32"))]
    consecutive_flush_ticks: u32,
    env_warmup_ticks: u32,
    quality_sync_ver: u64,
    initial_defaults: Option<InitialRendererDefaults>,
    scene_default_ibl_intensity: Option<f32>,
    #[cfg(not(target_arch = "wasm32"))]
    next_viewport_tick: Instant,
    #[cfg(not(target_arch = "wasm32"))]
    last_sensor_batch_at: Option<Instant>,
    last_structural_delta_at: Instant,
    #[cfg(not(target_arch = "wasm32"))]
    last_render_finish: Arc<Mutex<Option<Instant>>>,
    last_gc_check: Instant,
    #[cfg(not(target_arch = "wasm32"))]
    total_viewport_frames: Arc<AtomicU64>,
    #[cfg(not(target_arch = "wasm32"))]
    screenshot_saved: Arc<AtomicBool>,
    #[cfg(not(target_arch = "wasm32"))]
    screenshot_requested: bool,
    #[cfg(not(target_arch = "wasm32"))]
    screenshot_start_frame: Option<u64>,
    #[cfg(not(target_arch = "wasm32"))]
    default_viewport_created: bool,
    /// Shared unit primitive mesh handles (reused across nodes to maximize BLAS sharing!)
    unit_box: Option<Handle<Mesh>>,
    unit_sphere: Option<Handle<Mesh>>,
    unit_cylinder: Option<Handle<Mesh>>,
    unit_cone: Option<Handle<Mesh>>,
    unit_plane: Option<Handle<Mesh>>,
}

impl V2ServerState {
    #[cfg_attr(target_arch = "wasm32", allow(unused_mut))]
    pub fn new(mut cfg: V2ServerConfig) -> Self {
        #[cfg(not(target_arch = "wasm32"))]
        let transport = cfg
            .preopened_transport
            .take()
            .and_then(|m| m.lock().ok().and_then(|mut g| g.take()))
            .or_else(|| V2Transport::open(&cfg.session, &cfg.endpoint));
        #[cfg(target_arch = "wasm32")]
        let transport = V2Transport::open(&cfg.session, &cfg.endpoint);
        #[cfg(not(target_arch = "wasm32"))]
        let sensor_pools = Arc::new(Mutex::new(SensorPoolManager::new(cfg.session.clone())));
        #[cfg(not(target_arch = "wasm32"))]
        let sensor_pools_inproc = cfg.inproc_pool_allocator.as_ref().map(|alloc| {
            Arc::new(Mutex::new(SensorPoolManager::new_inproc(
                cfg.session.clone(),
                alloc.clone(),
            )))
        });
        #[cfg(not(target_arch = "wasm32"))]
        let external_stop = cfg.external_stop.clone();
        Self {
            cfg,
            transport,
            next_client_id: 1,
            next_instance_id: 1,
            next_cam_order: -10,
            authoritative_present: false,
            authoritative_client_id: 0,
            world_epoch: 1,
            world_latest_seq: 0,
            has_world_scene_config: false,
            last_world_scene_config: SceneConfigDelta::default(),
            clients: HashMap::new(),
            namespaces: HashMap::new(),
            #[cfg(not(target_arch = "wasm32"))]
            viewports: HashMap::new(),
            tex_cache: HashMap::new(),
            thermal_tex_cache: HashMap::new(),
            top_level_instance_ids: HashMap::new(),
            mesh_uri_cache: HashMap::new(),
            inline_mesh_cache: HashMap::new(),
            mesh_aabb_cache: HashMap::new(),
            #[cfg(target_arch = "wasm32")]
            web_resolved_gltf_urls: HashMap::new(),
            #[cfg(target_arch = "wasm32")]
            pending_web_gltf: HashMap::new(),
            #[cfg(target_arch = "wasm32")]
            pending_web_meshes: HashMap::new(),
            #[cfg(target_arch = "wasm32")]
            pending_web_textures: HashMap::new(),
            #[cfg(target_arch = "wasm32")]
            web_hdr_cache: HashMap::new(),
            bvh: V2BvhCache::default(),
            #[cfg(not(target_arch = "wasm32"))]
            rt_gpu: Arc::new(Mutex::new(V2RaytraceGpuState::default())),
            #[cfg(not(target_arch = "wasm32"))]
            sensor_pools,
            #[cfg(not(target_arch = "wasm32"))]
            sensor_pools_inproc,
            #[cfg(not(target_arch = "wasm32"))]
            external_stop,
            visual_flags_epoch: 1,
            deferred_sensor_batches: VecDeque::new(),
            #[cfg(target_arch = "wasm32")]
            sensor_frames_rendered: Arc::new(AtomicU64::new(0)),
            #[cfg(target_arch = "wasm32")]
            last_sensor_batch_seq: 0,
            #[cfg(not(target_arch = "wasm32"))]
            consecutive_flush_ticks: 0,
            env_warmup_ticks: 6,
            quality_sync_ver: 1,
            initial_defaults: None,
            scene_default_ibl_intensity: None,
            #[cfg(not(target_arch = "wasm32"))]
            next_viewport_tick: Instant::now(),
            #[cfg(not(target_arch = "wasm32"))]
            last_sensor_batch_at: None,
            last_structural_delta_at: Instant::now(),
            #[cfg(not(target_arch = "wasm32"))]
            last_render_finish: Arc::new(Mutex::new(None)),
            last_gc_check: Instant::now(),
            #[cfg(not(target_arch = "wasm32"))]
            total_viewport_frames: Arc::new(AtomicU64::new(0)),
            #[cfg(not(target_arch = "wasm32"))]
            screenshot_saved: Arc::new(AtomicBool::new(false)),
            #[cfg(not(target_arch = "wasm32"))]
            screenshot_requested: false,
            #[cfg(not(target_arch = "wasm32"))]
            screenshot_start_frame: None,
            #[cfg(not(target_arch = "wasm32"))]
            default_viewport_created: false,
            unit_box: None,
            unit_sphere: None,
            unit_cylinder: None,
            unit_cone: None,
            unit_plane: None,
        }
    }

    fn ensure_unit_meshes(&mut self, meshes: &mut Assets<Mesh>) {
        if self.unit_box.is_none() {
            self.unit_box = Some(meshes.add(Cuboid::new(1.0, 1.0, 1.0)));
            // Unit diameter 1.0 sphere (radius 0.5) matching gz-rendering CreateSphere()
            self.unit_sphere = Some(meshes.add(Sphere::new(0.5).mesh().uv(36, 20)));
            // Unit diameter 1.0, height 1.0 cylinder matching gz-rendering CreateCylinder()
            self.unit_cylinder = Some(meshes.add(Cylinder::new(0.5, 1.0)));
            // Unit diameter 1.0, height 1.0 cone matching gz-rendering CreateCone()
            self.unit_cone = Some(meshes.add(Cone::new(0.5, 1.0)));
            // Unit 1x1 plane matching gz-rendering CreatePlane()
            self.unit_plane = Some(meshes.add(Plane3d::default().mesh().size(1.0, 1.0)));
        }
    }

    fn capabilities_mask(&self) -> u64 {
        CAP_RAY_TRACING
            | CAP_RAY_TABLE
            | CAP_MULTI_RETURN
            | CAP_AREA_LIGHTS
            | CAP_HDRI_SKY
            | CAP_SEGMENTATION
            | CAP_THERMAL
            | CAP_BOUNDING_BOX
            | CAP_WIDE_ANGLE
    }

    /// Assign or retrieve a stable panoptic/bounding-box `instance_id` (`1..=65535`) grouped
    /// by `(ns_prefix, top_level_node_id)` so multi-link models share one unified instance ID.
    fn resolve_or_assign_instance_id(&mut self, ns_prefix: &str, top_level_node_id: u64) -> u32 {
        let key = (ns_prefix.to_string(), top_level_node_id);
        if let Some(&id) = self.top_level_instance_ids.get(&key) {
            return id;
        }
        let id = ((self.next_instance_id.saturating_sub(1)) % 65535) + 1;
        self.next_instance_id = (id % 65535) + 1;
        self.top_level_instance_ids.insert(key, id);
        id
    }

    #[cfg(not(target_arch = "wasm32"))]
    #[inline]
    fn is_stopping(&self) -> bool {
        self.external_stop
            .as_ref()
            .is_some_and(|s| s.load(Ordering::Acquire))
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn sensor_pools_for(&self, is_inproc_rpc: bool, client_id: u64) -> Arc<Mutex<SensorPoolManager>> {
        let client_inproc = is_inproc_rpc
            || self
                .clients
                .get(&client_id)
                .is_some_and(|c| (c.supported_transports & TRANSPORT_INPROC) != 0);
        if client_inproc {
            if let Some(ref p) = self.sensor_pools_inproc {
                return p.clone();
            }
        }
        self.sensor_pools.clone()
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn remove_sensor_pools(&self, sensor_id: u64) {
        if let Ok(mut pools) = self.sensor_pools.lock() {
            pools.remove_sensor(sensor_id);
        }
        if let Some(ref p) = self.sensor_pools_inproc {
            if let Ok(mut pools) = p.lock() {
                pools.remove_sensor(sensor_id);
            }
        }
    }

    fn touch_client(&mut self, client_id: u64) {
        if client_id == 0 {
            return;
        }
        if let Some(cs) = self.clients.get_mut(&client_id) {
            cs.last_activity = Instant::now();
        }
    }

    fn asset_roots_for_client(&self, client_id: u64) -> Vec<String> {
        self.clients
            .get(&client_id)
            .map(|c| c.asset_root_uris.clone())
            .unwrap_or_default()
    }

    fn resolve_parent_entity_checked(
        &self,
        ns_prefix: &str,
        parent_id: u64,
        world_root: Entity,
    ) -> (Entity, bool) {
        if parent_id == 0 {
            return (world_root, true);
        }
        if let Some(ns) = self.namespaces.get(ns_prefix) {
            if let Some(rec) = ns.nodes.get(&parent_id) {
                return (rec.entity, true);
            }
        }
        if ns_prefix != "world" {
            if let Some(world) = self.namespaces.get("world") {
                if let Some(rec) = world.nodes.get(&parent_id) {
                    return (rec.entity, true);
                }
            }
        }
        (world_root, false)
    }

    fn resolve_parent_entity(&self, ns_prefix: &str, parent_id: u64, world_root: Entity) -> Entity {
        self.resolve_parent_entity_checked(ns_prefix, parent_id, world_root).0
    }

    fn resolve_material_record(&self, ns_prefix: &str, mat_id: u64) -> Option<&MaterialRecord> {
        if mat_id == 0 {
            return None;
        }
        if let Some(ns) = self.namespaces.get(ns_prefix) {
            if let Some(m) = ns.materials.get(&mat_id) {
                return Some(m);
            }
        }
        if ns_prefix != "world" {
            if let Some(world) = self.namespaces.get("world") {
                if let Some(m) = world.materials.get(&mat_id) {
                    return Some(m);
                }
            }
        }
        None
    }

    fn resolve_node_record(&self, ns_prefix: &str, node_id: u64) -> Option<&NodeRecord> {
        if node_id == 0 {
            return None;
        }
        if let Some(ns) = self.namespaces.get(ns_prefix) {
            if let Some(rec) = ns.nodes.get(&node_id) {
                return Some(rec);
            }
        }
        if ns_prefix != "world" {
            if let Some(world) = self.namespaces.get("world") {
                if let Some(rec) = world.nodes.get(&node_id) {
                    return Some(rec);
                }
            }
        }
        None
    }

    /// Combine node-level `depth_check_enabled` with the bound `MaterialUpsert.depth_check_enabled`
    /// so material-level `SetDepthCheckEnabled(false)` (used by Gazebo COM/Inertia/Joint/Axis
    /// helper materials) activates true Layer-32/33 X-ray rendering even when `NodeUpsert` left
    /// `depth_check_enabled = true`.
    fn effective_node_depth_check(&self, ns_prefix: &str, spec: &NodeUpsert) -> bool {
        let mat_dc = self
            .resolve_material_record(ns_prefix, spec.material_id)
            .map(|m| m.spec.depth_check_enabled)
            .unwrap_or(true);
        spec.depth_check_enabled && mat_dc
    }

    /// Returns `(has_gui_xray, has_world_xray)` across all live visible nodes & dynamic geoms.
    pub(crate) fn xray_layer_presence(&self) -> (bool, bool) {
        let mut gui_xray = false;
        let mut world_xray = false;
        for (ns_name, ns) in &self.namespaces {
            for rec in ns.nodes.values() {
                if !rec.spec.visible || rec.spec.visibility_flags == 0 {
                    continue;
                }
                if !self.effective_node_depth_check(ns_name, &rec.spec) {
                    if is_gui_only_visibility(rec.spec.visibility_flags) {
                        gui_xray = true;
                    } else {
                        world_xray = true;
                    }
                    if gui_xray && world_xray {
                        return (true, true);
                    }
                }
            }
            for dg in ns.dynamic_geoms.values() {
                if !dg.eff_depth_check && dg.eff_vis_mask != 0 {
                    if is_gui_only_visibility(dg.eff_vis_mask) {
                        gui_xray = true;
                    } else {
                        world_xray = true;
                    }
                    if gui_xray && world_xray {
                        return (true, true);
                    }
                }
            }
        }
        (gui_xray, world_xray)
    }

    #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
    pub(crate) fn has_any_xray_visuals(&self) -> bool {
        let (g, w) = self.xray_layer_presence();
        g || w
    }

    /// Re-resolve any nodes or dynamic geometries whose `parent_id` arrived in a later batch
    /// (including cross-namespace `gui/*` helpers parenting to `world` link nodes).
    fn resolve_late_parents(&mut self, world_root: Entity, commands: &mut Commands) -> bool {
        let mut attached_nodes: Vec<(String, u64, Entity)> = Vec::new();
        let mut attached_dgs: Vec<(String, u64, Entity, u32, bool)> = Vec::new();
        for (ns_name, ns) in &self.namespaces {
            for (&nid, rec) in &ns.nodes {
                if rec.unresolved_parent && rec.spec.parent_id != 0 {
                    let (pent, found) =
                        self.resolve_parent_entity_checked(ns_name, rec.spec.parent_id, world_root);
                    if found {
                        attached_nodes.push((ns_name.clone(), nid, pent));
                    }
                }
            }
            for (&gid, dg) in &ns.dynamic_geoms {
                if dg.unresolved_parent && dg.spec.parent_visual_id != 0 {
                    let (pent, found) = self.resolve_parent_entity_checked(
                        ns_name,
                        dg.spec.parent_visual_id,
                        world_root,
                    );
                    if found {
                        let parent_rec =
                            self.resolve_node_record(ns_name, dg.spec.parent_visual_id);
                        let p_vis = parent_rec
                            .map(|r| r.spec.visibility_flags)
                            .unwrap_or(dg.eff_vis_mask);
                        let p_dc = parent_rec
                            .map(|r| self.effective_node_depth_check(ns_name, &r.spec))
                            .unwrap_or(true);
                        let m_dc = self
                            .resolve_material_record(ns_name, dg.spec.material_id)
                            .map(|m| m.spec.depth_check_enabled)
                            .unwrap_or(true);
                        attached_dgs.push((ns_name.clone(), gid, pent, p_vis, p_dc && m_dc));
                    }
                }
            }
        }
        let changed = !attached_nodes.is_empty() || !attached_dgs.is_empty();
        for (ns_name, nid, pent) in attached_nodes {
            if let Some(rec) = self
                .namespaces
                .get_mut(&ns_name)
                .and_then(|ns| ns.nodes.get_mut(&nid))
            {
                commands.entity(rec.entity).insert(ChildOf(pent));
                rec.unresolved_parent = false;
            }
        }
        for (ns_name, gid, pent, eff_vis, eff_dc) in attached_dgs {
            if let Some(dg) = self
                .namespaces
                .get_mut(&ns_name)
                .and_then(|ns| ns.dynamic_geoms.get_mut(&gid))
            {
                dg.eff_vis_mask = eff_vis;
                dg.eff_depth_check = eff_dc;
                dg.unresolved_parent = false;
                commands.entity(dg.entity).insert((
                    ChildOf(pent),
                    compute_effective_render_layers(eff_vis, eff_dc),
                ));
            }
        }
        changed
    }

    fn clear_namespace(&mut self, ns_prefix: &str, commands: &mut Commands) {
        let Some(mut ns) = self.namespaces.remove(ns_prefix) else {
            return;
        };
        let node_ids: HashSet<u64> = ns.nodes.keys().copied().collect();
        for (_, dg) in ns.dynamic_geoms.drain() {
            if dg.spec.parent_visual_id == 0 || !node_ids.contains(&dg.spec.parent_visual_id) {
                if let Ok(mut e) = commands.get_entity(dg.entity) {
                    e.despawn();
                }
            }
        }
        for (sid, s) in ns.sensors.drain() {
            #[cfg(not(target_arch = "wasm32"))]
            self.remove_sensor_pools(sid);
            #[cfg(target_arch = "wasm32")]
            crate::sab_ring::sab_sensor_remove(sid);
            for ent in s.all_cam_entities() {
                if let Ok(mut e) = commands.get_entity(ent) {
                    e.despawn();
                }
            }
        }
        self.top_level_instance_ids
            .retain(|(ns_name, _), _| ns_name != ns_prefix);
        for (_, l) in ns.lights.drain() {
            if l.spec.parent_id == 0 || !node_ids.contains(&l.spec.parent_id) {
                if let Ok(mut e) = commands.get_entity(l.entity) {
                    e.despawn();
                }
            }
        }
        for (_, n) in ns.nodes.drain() {
            if n.spec.parent_id == 0 || !node_ids.contains(&n.spec.parent_id) {
                if let Ok(mut e) = commands.get_entity(n.entity) {
                    e.despawn();
                }
            }
        }
        if ns_prefix == "world" {
            self.bvh.reset_preserving_versions();
        }
    }

    fn remove_client(&mut self, client_id: u64, ns_prefix_hint: &str, commands: &mut Commands) {
        let mut ns_to_clear = ns_prefix_hint.to_string();
        let mut was_auth = false;

        if let Some(cs) = self.clients.remove(&client_id) {
            if ns_to_clear.is_empty() {
                ns_to_clear = cs.namespace_prefix;
            }
            was_auth = cs.role == ClientRole::Authoritative
                || (client_id != 0 && client_id == self.authoritative_client_id);
        } else if client_id != 0 && client_id == self.authoritative_client_id {
            was_auth = true;
            if ns_to_clear.is_empty() {
                ns_to_clear = "world".to_string();
            }
        }

        // Destroy any viewports owned by this client & unlink their SHM segments
        #[cfg(not(target_arch = "wasm32"))]
        {
            let dead_keys: Vec<ViewportKey> = self
                .viewports
                .keys()
                .copied()
                .filter(|k| k.client_id == client_id)
                .collect();
            for key in dead_keys {
                if let Some(vp) = self.viewports.remove(&key) {
                    if let Ok(mut w) = vp.shm_writer.lock() {
                        w.close(true);
                    }
                    if let Ok(mut e) = commands.get_entity(vp.cam_entity) {
                        e.despawn();
                    }
                    if let Ok(mut e) = commands.get_entity(vp.overlay_cam_entity) {
                        e.despawn();
                    }
                }
            }
        }

        if was_auth {
            self.authoritative_present = false;
            self.authoritative_client_id = 0;
            self.clear_namespace("world", commands);
            self.world_epoch += 1;
            self.world_latest_seq = 0;
            if self.cfg.verbose {
                info!(
                    "[bevy-v2] Authoritative client {client_id} disconnected; world cleared, epoch={}",
                    self.world_epoch
                );
            }
            return;
        }

        if !ns_to_clear.is_empty() && ns_to_clear != "world" {
            self.clear_namespace(&ns_to_clear, commands);
            if self.cfg.verbose {
                info!(
                    "[bevy-v2] Garbage-collected overlay client {client_id} namespace '{ns_to_clear}'"
                );
            }
        }
    }

    fn gc_timed_out_clients(&mut self, commands: &mut Commands) {
        if self.cfg.client_timeout_sec <= 0.0 {
            return;
        }
        let now = Instant::now();
        let timeout = Duration::from_secs_f64(self.cfg.client_timeout_sec);
        let expired: Vec<(u64, String)> = self
            .clients
            .iter()
            .filter(|(_, cs)| {
                cs.role != ClientRole::Authoritative
                    && now.duration_since(cs.last_activity) > timeout
            })
            .map(|(&cid, cs)| (cid, cs.namespace_prefix.clone()))
            .collect();
        for (cid, ns) in expired {
            info!("[bevy-v2] GC timed-out client_id={cid} namespace='{ns}'");
            self.remove_client(cid, &ns, commands);
        }
    }

    /// Compute Gazebo Z-up world pose for a node in a namespace by composing its parent chain.
    fn compute_world_pose_gz(&self, ns_prefix: &str, node_id: u64) -> (Vec3, Quat, Vec3) {
        let mut chain = Vec::new();
        let mut cur = node_id;
        let mut guard = 0;
        while cur != 0 && guard < 64 {
            guard += 1;
            let rec = self
                .namespaces
                .get(ns_prefix)
                .and_then(|ns| ns.nodes.get(&cur))
                .or_else(|| {
                    if ns_prefix != "world" {
                        self.namespaces.get("world").and_then(|w| w.nodes.get(&cur))
                    } else {
                        None
                    }
                });
            let Some(rec) = rec else { break };
            chain.push(rec);
            cur = rec.spec.parent_id;
        }
        let mut pos = Vec3::ZERO;
        let mut rot = Quat::IDENTITY;
        let mut scale = Vec3::ONE;
        for rec in chain.into_iter().rev() {
            let (lp, lr) = pose3d_to_gz_pos_rot(&rec.spec.local_pose);
            let ls = Vec3::new(
                rec.spec.local_scale.x as f32,
                rec.spec.local_scale.y as f32,
                rec.spec.local_scale.z as f32,
            );
            pos += rot * (scale * lp);
            rot = (rot * lr).normalize();
            scale *= ls;
        }
        (pos, rot, scale)
    }

    /// Compute the Bevy Y-up world matrix corresponding to a Gazebo node (matching
    /// `world_root` `-FRAC_PI_2` X rotation composed with the node's parent chain).
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    fn compute_world_mat_bevy(&self, ns_prefix: &str, node_id: u64) -> Mat4 {
        let (pos, rot, scale) = self.compute_world_pose_gz(ns_prefix, node_id);
        let geom_scale = self
            .namespaces
            .get(ns_prefix)
            .and_then(|ns| ns.nodes.get(&node_id))
            .map(|r| r.geom_scale)
            .unwrap_or(Vec3::ONE);
        let r_gz_to_bevy = Quat::from_rotation_x(-FRAC_PI_2);
        let gz_mat = Mat4::from_scale_rotation_translation(scale * geom_scale, rot, pos);
        Mat4::from_quat(r_gz_to_bevy) * gz_mat
    }

    fn compute_node_world_aabb_gz(&self, ns_prefix: &str, node_id: u64) -> Option<(Vec3, Vec3)> {
        let ns = self.namespaces.get(ns_prefix)?;
        let rec = ns.nodes.get(&node_id)?;
        let (pos, rot, scale) = self.compute_world_pose_gz(ns_prefix, node_id);
        let eff_scale = scale * rec.geom_scale;

        let local_bounds = primitive_local_bounds_gz(rec.spec.geom_kind, rec.spec.geom_params)
            .or_else(|| {
                if rec.spec.has_inline_mesh && !rec.spec.inline_mesh.positions.is_empty() {
                    let mut mn = Vec3::splat(f32::INFINITY);
                    let mut mx = Vec3::splat(f32::NEG_INFINITY);
                    for c in rec.spec.inline_mesh.positions.chunks_exact(3) {
                        let p = Vec3::new(c[0], c[1], c[2]);
                        mn = mn.min(p);
                        mx = mx.max(p);
                    }
                    Some((mn, mx))
                } else if rec.spec.geom_kind == GeometryKind::MeshUri {
                    Some((Vec3::splat(-0.5), Vec3::splat(0.5)))
                } else {
                    None
                }
            })?;

        let mn = local_bounds.0 * eff_scale;
        let mx = local_bounds.1 * eff_scale;
        let mut wmin = Vec3::splat(f32::INFINITY);
        let mut wmax = Vec3::splat(f32::NEG_INFINITY);
        for x in [mn.x, mx.x] {
            for y in [mn.y, mx.y] {
                for z in [mn.z, mx.z] {
                    let wp = pos + rot * Vec3::new(x, y, z);
                    wmin = wmin.min(wp);
                    wmax = wmax.max(wp);
                }
            }
        }
        Some((wmin, wmax))
    }

    fn find_camera_for_pick(&self, client_id: u64, camera_id: u64) -> Option<(Pose3d, f64, u32, u32, bool)> {
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(vp) = self.viewports.get(&ViewportKey { client_id, camera_id }) {
            return Some((
                vp.config.camera_pose,
                vp.config.hfov,
                vp.width,
                vp.height,
                vp.config.is_orthographic,
            ));
        }
        // Check sensors in client's namespace, then "world", then any namespace
        if let Some(cs) = self.clients.get(&client_id) {
            if let Some(ns) = self.namespaces.get(&cs.namespace_prefix) {
                if let Some(s) = ns.sensors.get(&camera_id) {
                    let (pos, rot) = self.sensor_world_pose_gz(&cs.namespace_prefix, &s.spec);
                    return Some((
                        Pose3d {
                            px: pos.x as f64,
                            py: pos.y as f64,
                            pz: pos.z as f64,
                            qx: rot.x as f64,
                            qy: rot.y as f64,
                            qz: rot.z as f64,
                            qw: rot.w as f64,
                        },
                        s.spec.hfov,
                        s.spec.width,
                        s.spec.height,
                        s.spec.is_orthographic,
                    ));
                }
            }
        }
        if let Some(world) = self.namespaces.get("world") {
            if let Some(s) = world.sensors.get(&camera_id) {
                let (pos, rot) = self.sensor_world_pose_gz("world", &s.spec);
                return Some((
                    Pose3d {
                        px: pos.x as f64,
                        py: pos.y as f64,
                        pz: pos.z as f64,
                        qx: rot.x as f64,
                        qy: rot.y as f64,
                        qz: rot.z as f64,
                        qw: rot.w as f64,
                    },
                    s.spec.hfov,
                    s.spec.width,
                    s.spec.height,
                    s.spec.is_orthographic,
                ));
            }
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            for (k, vp) in &self.viewports {
                if camera_id == 0 || k.camera_id == camera_id {
                    return Some((
                        vp.config.camera_pose,
                        vp.config.hfov,
                        vp.width,
                        vp.height,
                        vp.config.is_orthographic,
                    ));
                }
            }
            return self.viewports.values().next().map(|vp| {
                (
                    vp.config.camera_pose,
                    vp.config.hfov,
                    vp.width,
                    vp.height,
                    vp.config.is_orthographic,
                )
            });
        }
        #[cfg(target_arch = "wasm32")]
        None
    }

    fn sensor_world_pose_gz(&self, ns_prefix: &str, spec: &SensorUpsert) -> (Vec3, Quat) {
        let (lp, lr) = pose3d_to_gz_pos_rot(&spec.local_pose);
        if spec.parent_id == 0 {
            return (lp, lr);
        }
        let (pp, pr, ps) = self.compute_world_pose_gz(ns_prefix, spec.parent_id);
        (pp + pr * (ps * lp), (pr * lr).normalize())
    }

    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    fn find_sensor_ns_and_id(&self, client_id: u64, sensor_id: u64) -> Option<String> {
        if let Some(cs) = self.clients.get(&client_id) {
            if self
                .namespaces
                .get(&cs.namespace_prefix)
                .is_some_and(|ns| ns.sensors.contains_key(&sensor_id))
            {
                return Some(cs.namespace_prefix.clone());
            }
        }
        if self
            .namespaces
            .get("world")
            .is_some_and(|ns| ns.sensors.contains_key(&sensor_id))
        {
            return Some("world".to_string());
        }
        for (name, ns) in &self.namespaces {
            if ns.sensors.contains_key(&sensor_id) {
                return Some(name.clone());
            }
        }
        None
    }

    fn apply_scene_config(
        &mut self,
        cfg: &SceneConfigDelta,
        asset_roots: &[String],
        clear_color: &mut ClearColor,
        quality: &mut QualityState,
        images: &mut Assets<Image>,
        #[cfg(target_arch = "wasm32")] web_assets: &mut WebAssetQueue,
    ) {
        if cfg.has_background {
            clear_color.0 = Color::linear_rgba(
                cfg.background[0],
                cfg.background[1],
                cfg.background[2],
                1.0,
            );
        }
        if cfg.has_ambient {
            quality.ambient_color = Color::linear_rgb(
                cfg.ambient[0].max(0.0),
                cfg.ambient[1].max(0.0),
                cfg.ambient[2].max(0.0),
            );
            quality.ambient_brightness = 280.0;
        }
        if cfg.has_sky {
            let new_sky = cfg.sky_enabled != 0;
            if quality.world_has_sky != new_sky {
                quality.world_has_sky = new_sky;
                quality.env_map_dirty = true;
            }
        }

        // Photorealism PropertyKV extensions for environment / camera
        let prop_hdri = find_prop(&cfg.properties, props::HDRI_URI)
            .and_then(|kv| kv.as_str())
            .filter(|s| !s.is_empty())
            .and_then(|u| resolve_asset_uri(u, asset_roots).or_else(|| Some(u.to_string())));
        if let Some(inten) = find_prop(&cfg.properties, props::HDRI_INTENSITY).and_then(|kv| kv.as_f32()) {
            if inten > 0.01 {
                quality.sky_intensity = inten;
            }
        }
        if let Some(ev) = find_prop(&cfg.properties, props::EXPOSURE_EV).and_then(|kv| kv.as_f32()) {
            quality.exposure_ev = ev;
        }

        let amb_arr = if cfg.has_ambient {
            cfg.ambient
        } else {
            [0.4, 0.4, 0.4, 1.0]
        };
        let bg_arr = if cfg.has_background {
            cfg.background
        } else {
            [0.2, 0.2, 0.2, 1.0]
        };

        let (target_key, target_is_default, target_intensity) = match quality.env_map_override.clone() {
            EnvMapOverride::Disabled => (None, false, quality.sky_intensity),
            EnvMapOverride::Path(p) => {
                let inten = quality
                    .ibl_intensity_override
                    .or_else(|| prop_hdri.is_some().then_some(quality.sky_intensity))
                    .unwrap_or(350.0);
                (Some(p), false, inten)
            }
            EnvMapOverride::Auto | EnvMapOverride::NoDefault => {
                if let Some(p) = prop_hdri {
                    let inten = if quality.sky_intensity > 1.01 {
                        quality.sky_intensity
                    } else {
                        350.0
                    };
                    (Some(p), false, inten)
                } else if quality.env_map_override == EnvMapOverride::Auto {
                    let key = format!(
                        "__default_studio__:{:.3},{:.3},{:.3}|{:.3},{:.3},{:.3}",
                        amb_arr[0], amb_arr[1], amb_arr[2], bg_arr[0], bg_arr[1], bg_arr[2]
                    );
                    let inten = crate::env_map::default_studio_ibl_intensity(amb_arr);
                    (Some(key), true, inten)
                } else {
                    (None, false, quality.sky_intensity)
                }
            }
        };

        if target_key != quality.env_map_path || target_is_default != quality.env_map_is_default {
            quality.env_map_path = target_key.clone();
            quality.env_map_is_default = target_is_default;
            quality.env_map_cubemap = None;
            quality.env_sky_cubemap = None;
            quality.env_sun = None;
            quality.env_sky = None;
            if target_is_default {
                let studio = crate::env_map::synthesize_studio_environment(amb_arr, bg_arr, 128);
                quality.env_map_cubemap = Some(images.add(studio));
            } else {
                #[cfg(not(target_arch = "wasm32"))]
                if let Some(env) = target_key
                    .as_deref()
                    .and_then(|p| crate::env_map::load_environment(p, 256))
                {
                    let ibl = images.add(env.ibl_cubemap);
                    quality.env_sky_cubemap =
                        Some(env.sky_cubemap.map_or_else(|| ibl.clone(), |s| images.add(s)));
                    quality.env_map_cubemap = Some(ibl);
                    quality.env_sun = env.sun;
                    quality.env_sky = Some(env.sky);
                }
                #[cfg(target_arch = "wasm32")]
                {
                    if let Some(cached) = target_key
                        .as_deref()
                        .and_then(|u| self.web_hdr_cache.get(u))
                        .cloned()
                    {
                        quality.env_map_cubemap = Some(cached.ibl_cubemap);
                        quality.env_sky_cubemap = Some(cached.sky_cubemap);
                        quality.env_sun = cached.sun;
                        quality.env_sky = Some(cached.sky);
                        quality.env_map_is_default = false;
                    } else {
                        // Provide immediate studio IBL while the real HDRI downloads over HTTP.
                        let studio =
                            crate::env_map::synthesize_studio_environment(amb_arr, bg_arr, 128);
                        quality.env_map_cubemap = Some(images.add(studio));
                        quality.env_map_is_default = true;
                        if let Some(ref hdr_uri) = target_key {
                            web_assets.request_hdr_bytes(hdr_uri, false);
                        }
                    }
                }
            }
            quality.env_map_dirty = true;
            self.env_warmup_ticks = self.env_warmup_ticks.max(4);
        }
        self.scene_default_ibl_intensity = Some(target_intensity);
        quality.env_map_intensity = target_intensity;
        quality.dirty = true;
        self.quality_sync_ver = self.quality_sync_ver.wrapping_add(1);
    }

    /// Apply a `SceneDeltaBatch` to ECS and return `(structural_change, mesh_transform_changed)`.
    /// `structural_change` is true ONLY when ECS entities were spawned/despawned/reparented
    /// and need a deferred flush tick; pure transform updates and in-place sensor updates
    /// apply immediately on the same tick with zero flush overhead.
    #[allow(clippy::too_many_arguments)]
    fn apply_delta_batch(
        &mut self,
        batch: &SceneDeltaBatch,
        world_root: Entity,
        commands: &mut Commands,
        meshes: &mut Assets<Mesh>,
        materials: &mut Assets<StandardMaterial>,
        images: &mut Assets<Image>,
        asset_server: &AssetServer,
        clear_color: &mut ClearColor,
        quality: &mut QualityState,
        sync: &mut SceneSyncState,
        transform_q: &mut Query<&mut Transform, Without<MainViewportCamera>>,
        vis_q: &mut Query<&mut Visibility>,
        meta_q: &mut Query<&mut V2VisualMeta>,
        cam_q: &mut Query<(&mut Camera, &mut Projection, &mut RenderLayers), Without<MainViewportCamera>>,
        #[cfg(target_arch = "wasm32")] web_assets: &mut WebAssetQueue,
    ) -> (bool, bool) {
        self.ensure_unit_meshes(meshes);
        self.touch_client(batch.client_id);
        let mut structural_change = false;
        let mut mesh_transform_changed = false;

        if let Some(cs) = self.clients.get_mut(&batch.client_id) {
            if batch.seq > 0 {
                if cs.last_seq > 0 && batch.seq != cs.last_seq + 1 {
                    warn!(
                        "[bevy-v2] Sequence gap for client_id={} ns='{}': expected={} got={}",
                        batch.client_id,
                        batch.namespace_prefix,
                        cs.last_seq + 1,
                        batch.seq
                    );
                }
                if batch.seq > cs.last_seq {
                    cs.last_seq = batch.seq;
                }
            }
            cs.last_epoch = batch.world_epoch;
        }

        // On wasm32, ws_bridge mediates authoritative ownership and streams late-join
        // replays (which may carry client_id=0 before live gz-sim deltas arrive with
        // client_id=1) as well as server-restart replays (clear_namespace=true).
        // Adopt the authoritative world client_id before the demotion guard so live
        // world physics TransformUpdates are never rerouted into gui/<cid>.
        #[cfg(target_arch = "wasm32")]
        if batch.namespace_prefix == "world"
            && (batch.clear_namespace
                || !self.authoritative_present
                || self.authoritative_client_id == 0)
        {
            self.authoritative_present = true;
            if batch.client_id != 0 {
                self.authoritative_client_id = batch.client_id;
            }
        }

        // Guard: if an authoritative server owns "world", any late batch from an
        // early Standalone client that still addresses "world" is rerouted to its
        // demoted gui/<cid> namespace and filtered to GUI-only overlays so it can
        // never duplicate world geometry/lights or overwrite world sky/IBL config.
        let is_demoted_world_client = self.authoritative_present
            && batch.client_id != 0
            && batch.client_id != self.authoritative_client_id
            && (batch.namespace_prefix.is_empty() || batch.namespace_prefix == "world");
        let ns_prefix = if self.authoritative_present
            && batch.client_id != 0
            && batch.client_id != self.authoritative_client_id
        {
            self.clients
                .get(&batch.client_id)
                .map(|c| c.namespace_prefix.clone())
                .filter(|p| !p.is_empty() && p != "world")
                .unwrap_or_else(|| format!("gui/{}", batch.client_id))
        } else if !batch.namespace_prefix.is_empty() {
            batch.namespace_prefix.clone()
        } else {
            self.clients
                .get(&batch.client_id)
                .map(|c| c.namespace_prefix.clone())
                .unwrap_or_else(|| "world".to_string())
        };
        let is_world = ns_prefix == "world"
            && (!self.authoritative_present
                || batch.client_id == 0
                || batch.client_id == self.authoritative_client_id);
        if is_world {
            sync.received_snapshot = true;
            if batch.seq > self.world_latest_seq {
                self.world_latest_seq = batch.seq;
            }
        }

        if batch.clear_namespace && !is_demoted_world_client {
            self.clear_namespace(&ns_prefix, commands);
            if is_world {
                self.world_epoch += 1;
                self.world_latest_seq = batch.seq;
            }
            sync.geometry_version = sync.geometry_version.wrapping_add(1);
            structural_change = true;
        }

        self.namespaces
            .entry(ns_prefix.clone())
            .or_insert_with(|| NamespaceState {
                prefix: ns_prefix.clone(),
                ..Default::default()
            });

        let asset_roots = self.asset_roots_for_client(batch.client_id);

        // Guard: overlay_client GUI must NEVER overwrite authoritative world sky/lighting!
        if batch.has_scene_config && (is_world || !self.authoritative_present) {
            self.apply_scene_config(
                &batch.scene_config,
                &asset_roots,
                clear_color,
                quality,
                images,
                #[cfg(target_arch = "wasm32")]
                web_assets,
            );
            if is_world {
                self.last_world_scene_config = batch.scene_config.clone();
                self.has_world_scene_config = true;
            }
        }

        // 1. Destroys first
        for &gid in &batch.destroy_dynamic_geoms {
            if let Some(ns) = self.namespaces.get_mut(&ns_prefix) {
                if let Some(dg) = ns.dynamic_geoms.remove(&gid) {
                    if let Ok(mut e) = commands.get_entity(dg.entity) {
                        e.despawn();
                    }
                    sync.geometry_version = sync.geometry_version.wrapping_add(1);
                    structural_change = true;
                }
            }
        }
        for &sid in &batch.destroy_sensors {
            if let Some(ns) = self.namespaces.get_mut(&ns_prefix) {
                if let Some(s) = ns.sensors.remove(&sid) {
                    #[cfg(not(target_arch = "wasm32"))]
                    self.remove_sensor_pools(sid);
                    #[cfg(target_arch = "wasm32")]
                    crate::sab_ring::sab_sensor_remove(sid);
                    for ent in s.all_cam_entities() {
                        if let Ok(mut e) = commands.get_entity(ent) {
                            e.despawn();
                        }
                        structural_change = true;
                    }
                }
            }
        }
        if !is_demoted_world_client {
            for &lid in &batch.destroy_lights {
                if let Some(ns) = self.namespaces.get_mut(&ns_prefix) {
                    if let Some(l) = ns.lights.remove(&lid) {
                        if let Ok(mut e) = commands.get_entity(l.entity) {
                            e.despawn();
                        }
                        quality.dirty = true;
                        structural_change = true;
                    }
                }
            }
        }
        for &nid in &batch.destroy_nodes {
            if self
                .namespaces
                .get(&ns_prefix)
                .is_some_and(|ns| ns.nodes.contains_key(&nid))
            {
                self.destroy_node(&ns_prefix, nid, commands);
                sync.geometry_version = sync.geometry_version.wrapping_add(1);
                structural_change = true;
            }
        }
        for &mid in &batch.destroy_materials {
            if let Some(ns) = self.namespaces.get_mut(&ns_prefix) {
                ns.materials.remove(&mid);
            }
        }

        // 2. Materials (mutate existing Handle<StandardMaterial> in place and refresh
        //    any bound NodeRecords / DynamicGeomRecords so live material edits take effect!)
        for mat in &batch.materials {
            if mat.material_id == 0 {
                continue;
            }
            let std_mat = build_v2_standard_material(mat, &asset_roots, &mut self.tex_cache, images);
            let (mat_h, new_mat_ver) = if let Some(existing) = self
                .namespaces
                .get_mut(&ns_prefix)
                .and_then(|ns| ns.materials.get_mut(&mat.material_id))
            {
                if let Some(mut dst) = materials.get_mut(&existing.handle) {
                    *dst = std_mat;
                } else {
                    existing.handle = materials.add(std_mat);
                }
                existing.spec = mat.clone();
                existing.version = existing.version.wrapping_add(1).max(1);
                (existing.handle.clone(), existing.version)
            } else {
                let h = materials.add(std_mat);
                if let Some(ns) = self.namespaces.get_mut(&ns_prefix) {
                    ns.materials.insert(
                        mat.material_id,
                        MaterialRecord {
                            spec: mat.clone(),
                            handle: h.clone(),
                            version: 1,
                        },
                    );
                }
                (h, 1)
            };
            #[cfg(target_arch = "wasm32")]
            {
                let mut queue_tex = |uri: &str, srgb: bool, slot: WebTextureSlot| {
                    let u = uri.trim();
                    if u.is_empty() || self.tex_cache.contains_key(&(u.to_string(), srgb)) {
                        return;
                    }
                    self.pending_web_textures
                        .entry((u.to_string(), srgb))
                        .or_default()
                        .push(PendingWebTexture {
                            ns_prefix: ns_prefix.clone(),
                            material_id: mat.material_id,
                            slot,
                        });
                    web_assets.request_texture_bytes(u, srgb);
                };
                queue_tex(&mat.albedo_map.uri, true, WebTextureSlot::BaseColor);
                queue_tex(&mat.normal_map.uri, false, WebTextureSlot::Normal);
                if !mat.roughness_map.is_empty() {
                    queue_tex(&mat.roughness_map.uri, false, WebTextureSlot::MetallicRoughness);
                } else if !mat.metalness_map.is_empty() {
                    queue_tex(&mat.metalness_map.uri, false, WebTextureSlot::MetallicRoughness);
                }
                queue_tex(&mat.emissive_map.uri, true, WebTextureSlot::Emissive);
                if let Some(ao_u) = find_prop(&mat.properties, props::AO_MAP)
                    .and_then(|kv| kv.as_str())
                    .filter(|s| !s.is_empty())
                {
                    queue_tex(ao_u, false, WebTextureSlot::Occlusion);
                } else if !mat.light_map.is_empty() {
                    queue_tex(&mat.light_map.uri, false, WebTextureSlot::Occlusion);
                }
            }
            {
                let base_mat_cloned = materials.get(&mat_h).cloned();
                // Collect affected nodes and dynamic geoms across this namespace (and gui/* if world)
                let target_ns_names: Vec<String> = if ns_prefix == "world" {
                    self.namespaces.keys().cloned().collect()
                } else {
                    vec![ns_prefix.clone()]
                };
                let mut refreshed_any = false;
                for tns in target_ns_names {
                    let Some(ns) = self.namespaces.get_mut(&tns) else {
                        continue;
                    };
                    // Refresh any NodeRecords referencing this material_id
                    for rec in ns.nodes.values_mut() {
                        if rec.spec.material_id != mat.material_id {
                            continue;
                        }
                        rec.base_mat_handle = Some(mat_h.clone());
                        rec.flags_version = rec.flags_version.wrapping_add(1);
                        let new_ver = rec.flags_version;
                        let eff_dc = rec.spec.depth_check_enabled && mat.depth_check_enabled;
                        let update_meta = |m: &mut V2VisualMeta| {
                            m.depth_check_enabled = eff_dc;
                            m.mat_diffuse_alpha = mat.diffuse[3].clamp(0.0, 1.0);
                            m.mat_transparency = mat.transparency.clamp(0.0, 1.0);
                            m.mat_depth_write = mat.depth_write_enabled;
                            m.mat_version = new_mat_ver;
                            if !rec.is_gltf {
                                m.material_override = Some(mat_h.clone());
                            }
                            m.flags_version = new_ver;
                        };
                        if let Ok(mut m) = meta_q.get_mut(rec.entity) {
                            update_meta(&mut m);
                        }
                        if let Some(mc) = rec.mesh_child {
                            if let Ok(mut m) = meta_q.get_mut(mc) {
                                update_meta(&mut m);
                            }
                        }
                        refreshed_any = true;
                    }
                    // Refresh any DynamicGeomRecords referencing this material_id
                    let dg_ids: Vec<u64> = ns
                        .dynamic_geoms
                        .iter()
                        .filter(|(_, dg)| dg.spec.material_id == mat.material_id)
                        .map(|(&gid, _)| gid)
                        .collect();
                    for gid in dg_ids {
                        let parent_info = ns.dynamic_geoms.get(&gid).and_then(|dg| {
                            ns.nodes
                                .get(&dg.spec.parent_visual_id)
                                .map(|r| (r.spec.transparency, r.spec.depth_check_enabled))
                        });
                        if let Some(dg) = ns.dynamic_geoms.get_mut(&gid) {
                            let (p_transp, p_dc) = parent_info.unwrap_or((0.0, true));
                            let (new_dg_mat, mat_dc) = build_dynamic_geom_material(
                                &dg.spec,
                                Some(mat),
                                base_mat_cloned.as_ref(),
                                p_transp,
                            );
                            if let Some(mut dst) = materials.get_mut(&dg.mat_handle) {
                                *dst = new_dg_mat;
                            }
                            dg.eff_depth_check = p_dc && mat_dc;
                            commands
                                .entity(dg.entity)
                                .insert(compute_effective_render_layers(
                                    dg.eff_vis_mask,
                                    dg.eff_depth_check,
                                ));
                            refreshed_any = true;
                        }
                    }
                }
                if refreshed_any {
                    self.visual_flags_epoch = self.visual_flags_epoch.wrapping_add(1);
                    structural_change = true;
                }
            }
        }

        // 3. Nodes (two passes for parent-order independence)
        let allow_node = |node: &NodeUpsert| -> bool {
            !is_demoted_world_client
                || (node.visibility_flags & !GZ_VISIBILITY_GUI) == 0
                || (node.entity_id == 0 && node.geom_kind == GeometryKind::None)
        };
        if batch.nodes.iter().any(&allow_node) {
            sync.geometry_version = sync.geometry_version.wrapping_add(1);
            self.visual_flags_epoch = self.visual_flags_epoch.wrapping_add(1);
            structural_change = true;
        }
        for node in batch.nodes.iter().filter(|n| allow_node(n)) {
            self.upsert_node(
                &ns_prefix,
                node,
                &asset_roots,
                world_root,
                commands,
                meshes,
                materials,
                asset_server,
                #[cfg(target_arch = "wasm32")]
                web_assets,
            );
        }
        // Pass 2: finalize parent links (and resolve any cross-batch late parents!)
        for node in batch.nodes.iter().filter(|n| allow_node(n)) {
            let (parent_ent, found) =
                self.resolve_parent_entity_checked(&ns_prefix, node.parent_id, world_root);
            if let Some(rec) = self
                .namespaces
                .get_mut(&ns_prefix)
                .and_then(|ns| ns.nodes.get_mut(&node.node_id))
            {
                commands.entity(rec.entity).insert(ChildOf(parent_ent));
                rec.unresolved_parent = !found;
            }
        }
        if !batch.nodes.is_empty() && self.resolve_late_parents(world_root, commands) {
            sync.geometry_version = sync.geometry_version.wrapping_add(1);
            structural_change = true;
        }

        // 4. Transforms (only bump geometry_version when a mesh node actually changed!)
        for tf in &batch.transforms {
            let (mesh_changed, reparented) = self.apply_transform(
                &ns_prefix,
                tf,
                world_root,
                commands,
                transform_q,
                meta_q,
            );
            if mesh_changed {
                mesh_transform_changed = true;
                sync.geometry_version = sync.geometry_version.wrapping_add(1);
            }
            if reparented {
                structural_change = true;
            }
        }

        // 5. Lights (never duplicate world lights from a demoted early standalone GUI)
        if !is_demoted_world_client {
            if !batch.lights.is_empty() {
                structural_change = true;
            }
            for light in &batch.lights {
                self.upsert_light(&ns_prefix, light, world_root, commands, quality);
            }
        }

        // 6. Sensors (also syncs viewport camera poses sent via RemoteCamera::SyncViewportCamera!)
        for sensor in &batch.sensors {
            if self.upsert_sensor(
                &ns_prefix,
                batch.client_id,
                sensor,
                commands,
                images,
                quality,
                transform_q,
                cam_q,
            ) {
                structural_change = true;
            }
        }

        // 7. Dynamic geometries
        if !batch.dynamic_geoms.is_empty() {
            sync.geometry_version = sync.geometry_version.wrapping_add(1);
            structural_change = true;
        }
        for dg in &batch.dynamic_geoms {
            self.upsert_dynamic_geom(
                &ns_prefix,
                dg,
                world_root,
                commands,
                meshes,
                materials,
            );
        }

        // 8. Visual flag overrides (works across gui/* and world/*)
        for vf in &batch.visual_flags {
            self.apply_visual_flags(
                &ns_prefix,
                vf,
                commands,
                materials,
                vis_q,
                meta_q,
            );
            sync.geometry_version = sync.geometry_version.wrapping_add(1);
            self.visual_flags_epoch = self.visual_flags_epoch.wrapping_add(1);
        }

        (structural_change, mesh_transform_changed)
    }

    fn destroy_node(&mut self, ns_prefix: &str, node_id: u64, commands: &mut Commands) {
        // Collect the full descendant subtree (within ns_prefix, and cross-namespace gui/*
        // children if destroying a "world" node) so Bevy recursive despawn never leaves stale
        // NodeRecord / DynamicGeomRecord / entity_to_nodes entries behind!
        let mut to_remove_same_ns: Vec<u64> = vec![node_id];
        let mut idx = 0;
        if let Some(ns) = self.namespaces.get(ns_prefix) {
            if !ns.nodes.contains_key(&node_id) {
                return;
            }
            while idx < to_remove_same_ns.len() {
                let cur = to_remove_same_ns[idx];
                idx += 1;
                for (&cid, crec) in &ns.nodes {
                    if crec.spec.parent_id == cur && !to_remove_same_ns.contains(&cid) {
                        to_remove_same_ns.push(cid);
                    }
                }
            }
        } else {
            return;
        }

        let removed_set: HashSet<u64> = to_remove_same_ns.iter().copied().collect();
        let mut root_entity: Option<Entity> = None;
        if let Some(ns) = self.namespaces.get_mut(ns_prefix) {
            for &nid in &to_remove_same_ns {
                if let Some(rec) = ns.nodes.remove(&nid) {
                    if nid == node_id {
                        root_entity = Some(rec.entity);
                    }
                    if rec.spec.entity_id != 0 {
                        if let Some(vec) = ns.entity_to_nodes.get_mut(&rec.spec.entity_id) {
                            vec.retain(|&id| id != nid);
                            if vec.is_empty() {
                                ns.entity_to_nodes.remove(&rec.spec.entity_id);
                            }
                        }
                    }
                }
            }
            // Prune attached dynamic geometries belonging to any removed node in this subtree
            let dg_ids: Vec<u64> = ns
                .dynamic_geoms
                .iter()
                .filter(|(_, dg)| removed_set.contains(&dg.spec.parent_visual_id))
                .map(|(&gid, _)| gid)
                .collect();
            for gid in dg_ids {
                ns.dynamic_geoms.remove(&gid);
            }
        }

        // If destroying a world node, prune any gui/* overlay nodes/dynamic_geoms parented under it
        if ns_prefix == "world" {
            let other_ns: Vec<String> = self
                .namespaces
                .keys()
                .filter(|k| k.as_str() != "world")
                .cloned()
                .collect();
            for ons in other_ns {
                let mut child_ids: Vec<u64> = Vec::new();
                if let Some(ns) = self.namespaces.get(&ons) {
                    for (&cid, crec) in &ns.nodes {
                        if removed_set.contains(&crec.spec.parent_id) {
                            child_ids.push(cid);
                        }
                    }
                    let mut i = 0;
                    while i < child_ids.len() {
                        let cur = child_ids[i];
                        i += 1;
                        for (&cid, crec) in &ns.nodes {
                            if crec.spec.parent_id == cur && !child_ids.contains(&cid) {
                                child_ids.push(cid);
                            }
                        }
                    }
                }
                if let Some(ns) = self.namespaces.get_mut(&ons) {
                    let child_set: HashSet<u64> = child_ids.iter().copied().collect();
                    for &cid in &child_ids {
                        if let Some(rec) = ns.nodes.remove(&cid) {
                            if rec.spec.entity_id != 0 {
                                if let Some(vec) = ns.entity_to_nodes.get_mut(&rec.spec.entity_id) {
                                    vec.retain(|&id| id != cid);
                                    if vec.is_empty() {
                                        ns.entity_to_nodes.remove(&rec.spec.entity_id);
                                    }
                                }
                            }
                        }
                    }
                    let dg_ids: Vec<u64> = ns
                        .dynamic_geoms
                        .iter()
                        .filter(|(_, dg)| {
                            removed_set.contains(&dg.spec.parent_visual_id)
                                || child_set.contains(&dg.spec.parent_visual_id)
                        })
                        .map(|(&gid, _)| gid)
                        .collect();
                    for gid in dg_ids {
                        ns.dynamic_geoms.remove(&gid);
                    }
                }
            }
        }

        if let Some(ent) = root_entity {
            if let Ok(mut e) = commands.get_entity(ent) {
                e.despawn();
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn upsert_node(
        &mut self,
        ns_prefix: &str,
        n: &NodeUpsert,
        asset_roots: &[String],
        world_root: Entity,
        commands: &mut Commands,
        meshes: &mut Assets<Mesh>,
        materials: &mut Assets<StandardMaterial>,
        asset_server: &AssetServer,
        #[cfg(target_arch = "wasm32")] web_assets: &mut WebAssetQueue,
    ) {
        if n.node_id == 0 {
            return;
        }
        // Preserve any existing child entities (nodes/lights/dynamic geoms) if a parent node
        // is re-upserted in place, so despawning the old parent never orphans/destroys children.
        let mut preserved_children: Vec<Entity> = Vec::new();
        let old_entity = self
            .namespaces
            .get_mut(ns_prefix)
            .and_then(|ns| {
                let old = ns.nodes.remove(&n.node_id)?;
                for rec in ns.nodes.values() {
                    if rec.spec.parent_id == n.node_id {
                        preserved_children.push(rec.entity);
                    }
                }
                for l in ns.lights.values() {
                    if l.spec.parent_id == n.node_id {
                        preserved_children.push(l.entity);
                    }
                }
                for dg in ns.dynamic_geoms.values() {
                    if dg.spec.parent_visual_id == n.node_id {
                        preserved_children.push(dg.entity);
                    }
                }
                if old.spec.entity_id != 0 {
                    if let Some(vec) = ns.entity_to_nodes.get_mut(&old.spec.entity_id) {
                        vec.retain(|&id| id != n.node_id);
                        if vec.is_empty() {
                            ns.entity_to_nodes.remove(&old.spec.entity_id);
                        }
                    }
                }
                Some(old.entity)
            });

        let (lp, lr) = pose3d_to_gz_pos_rot(&n.local_pose);
        let geom_scale = primitive_geom_scale(n.geom_kind, n.geom_params);
        let mesh_local_scale = primitive_mesh_local_scale(n.geom_kind, geom_scale);
        let node_local_scale = Vec3::new(
            n.local_scale.x as f32,
            n.local_scale.y as f32,
            n.local_scale.z as f32,
        );

        let (parent_ent, parent_found) =
            self.resolve_parent_entity_checked(ns_prefix, n.parent_id, world_root);
        let vis_comp = if n.visible {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        };
        let is_gui_ns = ns_prefix != "world";
        let is_gui_overlay = is_gui_only_visibility(n.visibility_flags)
            || (is_gui_ns && n.visibility_flags == 0xFFFF_FFFF)
            || find_prop(&n.properties, "gz:gui_overlay")
                .and_then(|kv| kv.as_bool())
                .unwrap_or(false);
        let eff_vis_flags = if is_gui_overlay {
            GZ_VISIBILITY_GUI
        } else {
            n.visibility_flags
        };
        let resolved_mat = self.resolve_material_record(ns_prefix, n.material_id);
        let base_mat_handle = resolved_mat.map(|m| m.handle.clone());
        let mat_diffuse_alpha = resolved_mat
            .map(|m| m.spec.diffuse[3].clamp(0.0, 1.0))
            .unwrap_or(1.0);
        let mat_transparency = resolved_mat
            .map(|m| m.spec.transparency.clamp(0.0, 1.0))
            .unwrap_or(0.0);
        let mat_depth_check = resolved_mat
            .map(|m| m.spec.depth_check_enabled)
            .unwrap_or(true);
        let mat_depth_write = resolved_mat
            .map(|m| m.spec.depth_write_enabled)
            .unwrap_or(true);
        let mat_version = resolved_mat.map(|m| m.version).unwrap_or(0);
        let eff_depth_check = n.depth_check_enabled && mat_depth_check;
        let eff_transp = n.transparency.clamp(0.0, 1.0).max(mat_transparency);
        let eff_alpha = (mat_diffuse_alpha * (1.0 - eff_transp)).clamp(0.0, 1.0);
        let eff_cast_shadows =
            n.cast_shadows && !is_gui_overlay && eff_depth_check && !n.wireframe && eff_alpha >= 0.995;
        let render_layers = compute_effective_render_layers(eff_vis_flags, eff_depth_check);

        // Walk ancestor chain for Gazebo metadata inheritance (label, temperature, thermal_map,
        // laser_retro, and top_level_node_id for stable panoptic & 3D/2D bounding-box grouping).
        let mut anc_label = 0u32;
        let mut anc_has_temp = false;
        let mut anc_temp = 0.0f32;
        let mut anc_thermal_map: Option<Arc<ThermalTex2D>> = None;
        let mut anc_tmap_min = 0.0f32;
        let mut anc_tmap_max = 0.0f32;
        let mut anc_has_retro = false;
        let mut anc_retro = 0.0f32;
        let mut anc_top_level = 0u64;
        let mut root_ancestor_id = 0u64;
        {
            let mut cur_id = n.parent_id;
            for _ in 0..16 {
                let Some(anc) = self.resolve_node_record(ns_prefix, cur_id) else {
                    break;
                };
                if anc_label == 0 && anc.eff_label != 0 {
                    anc_label = anc.eff_label;
                }
                if !anc_has_temp && anc.eff_has_temperature {
                    anc_has_temp = true;
                    anc_temp = anc.eff_temperature;
                }
                if anc_thermal_map.is_none() && anc.eff_thermal_map.is_some() {
                    anc_thermal_map = anc.eff_thermal_map.clone();
                    anc_tmap_min = anc.eff_thermal_map_min;
                    anc_tmap_max = anc.eff_thermal_map_max;
                }
                if !anc_has_retro && anc.eff_has_laser_retro {
                    anc_has_retro = true;
                    anc_retro = anc.eff_laser_retro;
                }
                if anc_top_level == 0 && anc.top_level_node_id != 0 {
                    anc_top_level = anc.top_level_node_id;
                }
                root_ancestor_id = cur_id;
                if anc.spec.parent_id == 0 || anc.spec.parent_id == cur_id {
                    break;
                }
                cur_id = anc.spec.parent_id;
            }
        }

        let eff_label = if n.label != 0 { n.label } else { anc_label };
        let (eff_has_temperature, eff_temperature) = if n.has_temperature {
            (true, n.temperature)
        } else {
            (anc_has_temp, anc_temp)
        };
        let own_tmap_uri = find_prop(&n.properties, props::TEMPERATURE_MAP_URI)
            .and_then(|kv| kv.as_str())
            .filter(|s| !s.is_empty());
        let own_tmap = own_tmap_uri.and_then(|uri| {
            let resolved = resolve_asset_uri(uri, asset_roots).unwrap_or_else(|| uri.to_string());
            load_thermal_texture_image(&resolved, &mut self.thermal_tex_cache)
        });
        let own_tmap_min = find_prop(&n.properties, props::TEMPERATURE_MIN)
            .and_then(|kv| kv.as_f32())
            .unwrap_or(0.0);
        let own_tmap_max = find_prop(&n.properties, props::TEMPERATURE_MAX)
            .and_then(|kv| kv.as_f32())
            .unwrap_or(0.0);
        let (eff_thermal_map, eff_thermal_map_min, eff_thermal_map_max) = if own_tmap.is_some() {
            (own_tmap, own_tmap_min, own_tmap_max)
        } else {
            (anc_thermal_map, anc_tmap_min, anc_tmap_max)
        };

        // Gazebo GpuRays `laser_retro`: clamped [0, 2000], inherited from parent, 0.0 when unset.
        let own_retro = find_prop(&n.properties, props::LASER_RETRO)
            .and_then(|kv| kv.as_f32())
            .map(|v| v.clamp(0.0, 2000.0));
        let (eff_has_laser_retro, eff_laser_retro) = if let Some(r) = own_retro {
            (true, r)
        } else if anc_has_retro {
            (true, anc_retro)
        } else {
            (false, 0.0)
        };

        let own_top_level = find_prop(&n.properties, props::TOP_LEVEL_NODE_ID)
            .and_then(|kv| kv.as_i64())
            .filter(|&v| v > 0)
            .map(|v| v as u64);
        let eff_top_level_node_id = own_top_level
            .or_else(|| (anc_top_level != 0).then_some(anc_top_level))
            .or_else(|| (root_ancestor_id != 0).then_some(root_ancestor_id))
            .unwrap_or(n.node_id);
        let instance_id = self.resolve_or_assign_instance_id(ns_prefix, eff_top_level_node_id);

        let meta = V2VisualMeta {
            namespace: ns_prefix.to_string(),
            node_id: n.node_id,
            entity_id: n.entity_id,
            top_level_node_id: eff_top_level_node_id,
            name: n.name.clone(),
            visibility_mask: eff_vis_flags,
            label: eff_label,
            instance_id,
            has_temperature: eff_has_temperature,
            temperature: eff_temperature,
            thermal_map: eff_thermal_map.clone(),
            thermal_map_min: eff_thermal_map_min,
            thermal_map_max: eff_thermal_map_max,
            has_laser_retro: eff_has_laser_retro,
            reflectivity: eff_laser_retro,
            wireframe: n.wireframe,
            depth_check_enabled: eff_depth_check,
            transparency: n.transparency.clamp(0.0, 1.0),
            transparency_overridden: false,
            mat_diffuse_alpha,
            mat_transparency,
            mat_depth_write,
            material_override: None,
            mat_version,
            cast_shadows: n.cast_shadows && !is_gui_overlay,
            lin_vel_bevy: Vec3::ZERO,
            ang_vel_bevy: Vec3::ZERO,
            flags_version: 1,
        };

        // Keep ONLY `n.local_scale` on `node_entity` so child debug visuals and
        // `DynamicGeometryUpsert`s never inherit primitive `geom_scale` dimensions!
        let node_entity = commands
            .spawn((
                Transform {
                    translation: lp,
                    rotation: lr,
                    scale: node_local_scale,
                },
                vis_comp,
                meta.clone(),
                ChildOf(parent_ent),
            ))
            .id();
        for child_ent in preserved_children {
            if let Ok(mut ec) = commands.get_entity(child_ent) {
                ec.insert(ChildOf(node_entity));
            }
        }
        if let Some(old_ent) = old_entity {
            if let Ok(mut ec) = commands.get_entity(old_ent) {
                ec.despawn();
            }
        }

        let mut is_gltf = false;
        let mut mesh_child: Option<Entity> = None;

        // Helper to spawn a single primitive/inline/OBJ/STL mesh child under node_entity
        let spawn_mesh_child = |mesh_h: Handle<Mesh>,
                                    child_rot: Quat,
                                    child_scale: Vec3,
                                    default_double_sided: bool,
                                    commands: &mut Commands,
                                    materials: &mut Assets<StandardMaterial>|
         -> Entity {
            let (orig_mat_h, active_mat_h, orig_alpha, orig_mode, cloned_flag) =
                if let Some(ref existing) = base_mat_handle {
                    let mut cloned = materials.get(existing).cloned().unwrap_or_default();
                    let orig_mode = cloned.alpha_mode;
                    if default_double_sided {
                        cloned.double_sided = true;
                        cloned.cull_mode = None;
                    }
                    // Apply effective transparency without double-multiplying mat_transparency
                    cloned.base_color.set_alpha(eff_alpha);
                    if eff_alpha < 0.995 || !mat_depth_write {
                        cloned.alpha_mode = AlphaMode::Blend;
                    }
                    cloned.depth_bias = 0.0;
                    (
                        existing.clone(),
                        materials.add(cloned),
                        mat_diffuse_alpha,
                        orig_mode,
                        true,
                    )
                } else {
                    let mut def = StandardMaterial {
                        base_color: Color::srgba(0.72, 0.72, 0.72, eff_alpha),
                        perceptual_roughness: 0.5,
                        metallic: 0.0,
                        double_sided: default_double_sided,
                        cull_mode: if default_double_sided {
                            None
                        } else {
                            Some(wgpu::Face::Back)
                        },
                        alpha_mode: if eff_alpha < 0.995 {
                            AlphaMode::Blend
                        } else {
                            AlphaMode::Opaque
                        },
                        depth_bias: 0.0,
                        ..default()
                    };
                    let orig_mode = if eff_alpha < 0.995 {
                        AlphaMode::Opaque
                    } else {
                        def.alpha_mode
                    };
                    let h = materials.add(def.clone());
                    if eff_alpha < 0.995 {
                        def.base_color.set_alpha(1.0);
                        def.alpha_mode = AlphaMode::Opaque;
                    }
                    let orig_h = materials.add(def);
                    (orig_h, h, 1.0, orig_mode, true)
                };

            let mut ec = commands.spawn((
                Mesh3d(mesh_h.clone()),
                MeshMaterial3d(active_mat_h),
                Transform {
                    translation: Vec3::ZERO,
                    rotation: child_rot,
                    scale: child_scale,
                },
                render_layers.clone(),
                meta.clone(),
                V2MeshOverrideState {
                    orig_mesh: mesh_h,
                    orig_mat: orig_mat_h,
                    base_alpha: orig_alpha,
                    orig_alpha_mode: orig_mode,
                    // If wireframe is requested on spawn, set applied_flags_version = 0 so
                    // `sync_v2_visual_overrides_system` swaps in the cached hollow edge LineList
                    // on this very tick!
                    applied_flags_version: if n.wireframe { 0 } else { 1 },
                    applied_mat_version: mat_version,
                    cloned_for_override: cloned_flag,
                    wireframe_active: false,
                },
                ChildOf(node_entity),
            ));
            if !eff_cast_shadows {
                ec.insert(NotShadowCaster);
            }
            if !eff_depth_check {
                ec.insert(NotShadowReceiver);
            }
            ec.id()
        };

        match n.geom_kind {
            GeometryKind::None | GeometryKind::Heightmap | GeometryKind::Text => {}
            GeometryKind::Box => {
                if let Some(mh) = self.unit_box.clone() {
                    mesh_child = Some(spawn_mesh_child(
                        mh,
                        Quat::IDENTITY,
                        mesh_local_scale,
                        false,
                        commands,
                        materials,
                    ));
                }
            }
            GeometryKind::Sphere => {
                if let Some(mh) = self.unit_sphere.clone() {
                    mesh_child = Some(spawn_mesh_child(
                        mh,
                        Quat::IDENTITY,
                        mesh_local_scale,
                        false,
                        commands,
                        materials,
                    ));
                }
            }
            GeometryKind::Cylinder => {
                if let Some(mh) = self.unit_cylinder.clone() {
                    mesh_child = Some(spawn_mesh_child(
                        mh,
                        Quat::from_rotation_x(FRAC_PI_2),
                        mesh_local_scale,
                        false,
                        commands,
                        materials,
                    ));
                }
            }
            GeometryKind::Cone => {
                if let Some(mh) = self.unit_cone.clone() {
                    mesh_child = Some(spawn_mesh_child(
                        mh,
                        Quat::from_rotation_x(FRAC_PI_2),
                        mesh_local_scale,
                        false,
                        commands,
                        materials,
                    ));
                }
            }
            GeometryKind::Capsule => {
                let r = if n.geom_params[0] > 0.0 { n.geom_params[0] } else { 0.5 };
                let l = if n.geom_params[1] > 0.0 { n.geom_params[1] } else { 1.0 };
                let mh = meshes.add(Capsule3d::new(r, l));
                mesh_child = Some(spawn_mesh_child(
                    mh,
                    Quat::from_rotation_x(FRAC_PI_2),
                    Vec3::ONE,
                    false,
                    commands,
                    materials,
                ));
            }
            GeometryKind::Plane => {
                if let Some(mh) = self.unit_plane.clone() {
                    mesh_child = Some(spawn_mesh_child(
                        mh,
                        Quat::from_rotation_x(FRAC_PI_2),
                        mesh_local_scale,
                        true,
                        commands,
                        materials,
                    ));
                }
            }
            GeometryKind::MeshInline => {
                if n.has_inline_mesh && !n.inline_mesh.positions.is_empty() {
                    let mid = n.inline_mesh.mesh_id;
                    let mh = if mid != 0 {
                        if let Some(cached) = self.inline_mesh_cache.get(&mid) {
                            Some(cached.clone())
                        } else {
                            build_inline_mesh(&n.inline_mesh).map(|m| {
                                let h = meshes.add(m);
                                self.inline_mesh_cache.insert(mid, h.clone());
                                h
                            })
                        }
                    } else {
                        build_inline_mesh(&n.inline_mesh).map(|m| meshes.add(m))
                    };
                    if let Some(mh) = mh {
                        mesh_child = Some(spawn_mesh_child(
                            mh,
                            Quat::IDENTITY,
                            Vec3::ONE,
                            false,
                            commands,
                            materials,
                        ));
                    }
                }
            }
            GeometryKind::MeshUri => {
                #[cfg(not(target_arch = "wasm32"))]
                if let Some(resolved) = resolve_asset_uri(&n.mesh_asset.uri, asset_roots) {
                    let kind = if n.mesh_asset.kind != AssetKind::Unknown {
                        n.mesh_asset.kind
                    } else {
                        guess_asset_kind(&resolved)
                    };
                    match kind {
                        AssetKind::MeshGltf => {
                            let scene_handle: Handle<WorldAsset> = asset_server
                                .load(GltfAssetLabel::Scene(0).from_asset(resolved.clone()));
                            let ge = commands
                                .spawn((
                                    WorldAssetRoot(scene_handle),
                                    Transform::IDENTITY,
                                    meta.clone(),
                                    ChildOf(node_entity),
                                ))
                                .id();
                            mesh_child = Some(ge);
                            is_gltf = true;
                            if self.cfg.verbose {
                                info!(
                                    "[bevy-v2] Spawned native glTF '{}' (node={}, entity={})",
                                    resolved, n.node_id, n.entity_id
                                );
                            }
                        }
                        AssetKind::MeshObj => {
                            let mh = if let Some(c) = self.mesh_uri_cache.get(&resolved) {
                                Some(c.clone())
                            } else {
                                load_obj_mesh(&resolved).map(|m| {
                                    let h = meshes.add(m);
                                    self.mesh_uri_cache.insert(resolved.clone(), h.clone());
                                    h
                                })
                            };
                            if let Some(mh) = mh {
                                mesh_child = Some(spawn_mesh_child(
                                    mh,
                                    Quat::IDENTITY,
                                    Vec3::ONE,
                                    false,
                                    commands,
                                    materials,
                                ));
                            }
                        }
                        AssetKind::MeshStl => {
                            let mh = if let Some(c) = self.mesh_uri_cache.get(&resolved) {
                                Some(c.clone())
                            } else {
                                load_stl_mesh(&resolved).map(|m| {
                                    let h = meshes.add(m);
                                    self.mesh_uri_cache.insert(resolved.clone(), h.clone());
                                    h
                                })
                            };
                            if let Some(mh) = mh {
                                mesh_child = Some(spawn_mesh_child(
                                    mh,
                                    Quat::IDENTITY,
                                    Vec3::ONE,
                                    false,
                                    commands,
                                    materials,
                                ));
                            }
                        }
                        AssetKind::MeshCollada => {
                            let mh = if let Some(c) = self.mesh_uri_cache.get(&resolved) {
                                Some(c.clone())
                            } else {
                                load_dae_mesh(&resolved)
                                    .or_else(|| {
                                        if n.has_inline_mesh {
                                            build_inline_mesh(&n.inline_mesh)
                                        } else {
                                            None
                                        }
                                    })
                                    .map(|m| {
                                        let h = meshes.add(m);
                                        self.mesh_uri_cache.insert(resolved.clone(), h.clone());
                                        h
                                    })
                            };
                            if let Some(mh) = mh {
                                mesh_child = Some(spawn_mesh_child(
                                    mh,
                                    Quat::IDENTITY,
                                    Vec3::ONE,
                                    false,
                                    commands,
                                    materials,
                                ));
                            } else if self.cfg.verbose {
                                warn!("[bevy-v2] Failed to parse COLLADA mesh '{}'", resolved);
                            }
                        }
                        _ => {
                            if n.has_inline_mesh {
                                if let Some(m) = build_inline_mesh(&n.inline_mesh) {
                                    let mh = meshes.add(m);
                                    mesh_child = Some(spawn_mesh_child(
                                        mh,
                                        Quat::IDENTITY,
                                        Vec3::ONE,
                                        false,
                                        commands,
                                        materials,
                                    ));
                                }
                            } else if self.cfg.verbose {
                                warn!(
                                    "[bevy-v2] Unsupported mesh URI format '{}' (kind={:?})",
                                    resolved, kind
                                );
                            }
                        }
                    }
                } else if n.has_inline_mesh {
                    if let Some(m) = build_inline_mesh(&n.inline_mesh) {
                        let mh = meshes.add(m);
                        mesh_child = Some(spawn_mesh_child(
                            mh,
                            Quat::IDENTITY,
                            Vec3::ONE,
                            false,
                            commands,
                            materials,
                        ));
                    }
                } else if self.cfg.verbose {
                    warn!("[bevy-v2] Could not resolve mesh URI '{}'", n.mesh_asset.uri);
                }

                #[cfg(target_arch = "wasm32")]
                {
                    let _ = asset_roots;
                    let uri = n.mesh_asset.uri.trim();
                    let kind = if n.mesh_asset.kind != AssetKind::Unknown {
                        n.mesh_asset.kind
                    } else {
                        guess_asset_kind(uri)
                    };
                    if !uri.is_empty() {
                        if let Some(canonical_url) = self.web_resolved_gltf_urls.get(uri) {
                            is_gltf = true;
                            let scene_handle: Handle<WorldAsset> = asset_server
                                .load(GltfAssetLabel::Scene(0).from_asset(canonical_url.clone()));
                            let ge = commands
                                .spawn((
                                    WorldAssetRoot(scene_handle),
                                    Transform::IDENTITY,
                                    meta.clone(),
                                    ChildOf(node_entity),
                                ))
                                .id();
                            mesh_child = Some(ge);
                        } else {
                            match kind {
                                AssetKind::MeshGltf => {
                                    is_gltf = true;
                                    self.pending_web_gltf
                                        .entry(uri.to_string())
                                        .or_default()
                                        .push(PendingWebGltf {
                                            ns_prefix: ns_prefix.to_string(),
                                            node_id: n.node_id,
                                            node_entity,
                                            meta: meta.clone(),
                                        });
                                    web_assets.request_gltf_resolve(uri);
                                }
                                AssetKind::MeshObj | AssetKind::MeshStl | AssetKind::MeshCollada => {
                                    if let Some(mh) = self.mesh_uri_cache.get(uri).cloned() {
                                        mesh_child = Some(spawn_mesh_child(
                                            mh,
                                            Quat::IDENTITY,
                                            Vec3::ONE,
                                            false,
                                            commands,
                                            materials,
                                        ));
                                    } else {
                                        self.pending_web_meshes
                                            .entry(uri.to_string())
                                            .or_default()
                                            .push(PendingWebMesh {
                                                ns_prefix: ns_prefix.to_string(),
                                                node_id: n.node_id,
                                                node_entity,
                                                kind,
                                                spec: n.clone(),
                                                meta: meta.clone(),
                                            });
                                        web_assets.request_mesh_bytes(uri);
                                    }
                                }
                                _ => {
                                    if n.has_inline_mesh {
                                        if let Some(m) = build_inline_mesh(&n.inline_mesh) {
                                            let mh = meshes.add(m);
                                            mesh_child = Some(spawn_mesh_child(
                                                mh,
                                                Quat::IDENTITY,
                                                Vec3::ONE,
                                                false,
                                                commands,
                                                materials,
                                            ));
                                        }
                                    }
                                }
                            }
                        }
                    } else if n.has_inline_mesh {
                        if let Some(m) = build_inline_mesh(&n.inline_mesh) {
                            let mh = meshes.add(m);
                            mesh_child = Some(spawn_mesh_child(
                                mh,
                                Quat::IDENTITY,
                                Vec3::ONE,
                                false,
                                commands,
                                materials,
                            ));
                        }
                    }
                }
            }
        }

        if let Some(ns) = self.namespaces.get_mut(ns_prefix) {
            if n.entity_id != 0 {
                let vec = ns.entity_to_nodes.entry(n.entity_id).or_default();
                if !vec.contains(&n.node_id) {
                    vec.push(n.node_id);
                }
            }
            let mut stored_spec = n.clone();
            stored_spec.visibility_flags = eff_vis_flags;
            stored_spec.cast_shadows = n.cast_shadows && !is_gui_overlay;
            ns.nodes.insert(
                n.node_id,
                NodeRecord {
                    spec: stored_spec,
                    entity: node_entity,
                    mesh_child,
                    is_gltf,
                    geom_scale,
                    base_mat_handle,
                    transparency_overridden: false,
                    unresolved_parent: !parent_found,
                    lin_vel_gz: Vec3::ZERO,
                    ang_vel_gz: Vec3::ZERO,
                    top_level_node_id: eff_top_level_node_id,
                    eff_label,
                    eff_has_temperature,
                    eff_temperature,
                    eff_thermal_map,
                    eff_thermal_map_min,
                    eff_thermal_map_max,
                    eff_has_laser_retro,
                    eff_laser_retro,
                    instance_id,
                    flags_version: 1,
                },
            );
        }
    }

    /// Apply a `TransformUpdate` and return `(mesh_changed, reparented)`.
    /// Skips no-op updates and avoids bumping `geometry_version` for non-mesh nodes
    /// (lights, sensors, viewports) so static-scene TLAS caches remain hot.
    fn apply_transform(
        &mut self,
        ns_prefix: &str,
        t: &TransformUpdate,
        world_root: Entity,
        commands: &mut Commands,
        transform_q: &mut Query<&mut Transform, Without<MainViewportCamera>>,
        meta_q: &mut Query<&mut V2VisualMeta>,
    ) -> (bool, bool) {
        let (lp, lr) = pose3d_to_gz_pos_rot(&t.local_pose);
        let lin_v = Vec3::new(t.linear_velocity.x, t.linear_velocity.y, t.linear_velocity.z);
        let ang_v = Vec3::new(t.angular_velocity.x, t.angular_velocity.y, t.angular_velocity.z);

        let node_target = self
            .namespaces
            .get_mut(ns_prefix)
            .and_then(|ns| ns.nodes.get_mut(&t.node_id))
            .map(|rec| {
                let did_reparent = t.reparent && rec.spec.parent_id != t.parent_id;
                let pose_changed = !pose3d_approx_eq(&rec.spec.local_pose, &t.local_pose)
                    || !vec3d_approx_eq(&rec.spec.local_scale, &t.local_scale);
                let vel_changed = (rec.lin_vel_gz - lin_v).length_squared() > 1e-10
                    || (rec.ang_vel_gz - ang_v).length_squared() > 1e-10;
                if !did_reparent && !pose_changed && !vel_changed {
                    return None;
                }
                rec.spec.local_pose = t.local_pose;
                rec.spec.local_scale = t.local_scale;
                rec.lin_vel_gz = lin_v;
                rec.ang_vel_gz = ang_v;
                if did_reparent {
                    rec.spec.parent_id = t.parent_id;
                }
                Some((rec.entity, rec.mesh_child, did_reparent))
            });

        if let Some(opt) = node_target {
            let Some((ent, mesh_child, did_reparent)) = opt else {
                return (false, false);
            };
            if did_reparent {
                let (new_parent, found) =
                    self.resolve_parent_entity_checked(ns_prefix, t.parent_id, world_root);
                commands.entity(ent).insert(ChildOf(new_parent));
                if let Some(rec) = self
                    .namespaces
                    .get_mut(ns_prefix)
                    .and_then(|ns| ns.nodes.get_mut(&t.node_id))
                {
                    rec.unresolved_parent = !found;
                }
            }
            let new_scale = Vec3::new(
                t.local_scale.x as f32,
                t.local_scale.y as f32,
                t.local_scale.z as f32,
            );
            if let Ok(mut tf) = transform_q.get_mut(ent) {
                if tf.translation != lp || tf.rotation != lr || tf.scale != new_scale {
                    tf.translation = lp;
                    tf.rotation = lr;
                    tf.scale = new_scale;
                }
            }
            let lin_b = gz_to_bevy_dir(lin_v);
            let ang_b = gz_to_bevy_dir(ang_v);
            if let Ok(mut m) = meta_q.get_mut(ent) {
                m.lin_vel_bevy = lin_b;
                m.ang_vel_bevy = ang_b;
            }
            if let Some(mc) = mesh_child {
                if let Ok(mut m) = meta_q.get_mut(mc) {
                    m.lin_vel_bevy = lin_b;
                    m.ang_vel_bevy = ang_b;
                }
            }
            return (true, did_reparent);
        }

        // Check lights
        let light_target = self
            .namespaces
            .get_mut(ns_prefix)
            .and_then(|ns| ns.lights.get_mut(&t.node_id))
            .map(|rec| {
                let did_reparent = t.reparent && rec.spec.parent_id != t.parent_id;
                rec.spec.local_pose = t.local_pose;
                if did_reparent {
                    rec.spec.parent_id = t.parent_id;
                }
                (rec.entity, rec.spec.direction, rec.spec.kind, did_reparent)
            });
        if let Some((ent, dir, kind, did_reparent)) = light_target {
            if did_reparent {
                let new_parent = self.resolve_parent_entity(ns_prefix, t.parent_id, world_root);
                commands.entity(ent).insert(ChildOf(new_parent));
            }
            let new_tf = Self::compute_light_local_transform(&t.local_pose, dir, kind);
            if let Ok(mut tf) = transform_q.get_mut(ent) {
                if *tf != new_tf {
                    *tf = new_tf;
                }
            }
            return (false, did_reparent);
        }

        // Check sensors
        let sensor_target = self
            .namespaces
            .get_mut(ns_prefix)
            .and_then(|ns| ns.sensors.get_mut(&t.node_id))
            .map(|rec| {
                rec.spec.local_pose = t.local_pose;
                (rec.cam_entity, rec.spec.clone())
            });
        if let Some((cam_ent, spec)) = sensor_target {
            if let Some(ce) = cam_ent {
                let (wp, wr) = self.sensor_world_pose_gz(ns_prefix, &spec);
                let pose = Pose3d {
                    px: wp.x as f64,
                    py: wp.y as f64,
                    pz: wp.z as f64,
                    qx: wr.x as f64,
                    qy: wr.y as f64,
                    qz: wr.z as f64,
                    qw: wr.w as f64,
                };
                let new_tf = gz_pose_to_bevy_camera_transform(&pose);
                if let Ok(mut tf) = transform_q.get_mut(ce) {
                    if *tf != new_tf {
                        *tf = new_tf;
                    }
                }
            }
        }

        // Check viewports matching camera_id
        #[cfg(not(target_arch = "wasm32"))]
        for vp in self.viewports.values_mut() {
            if vp.namespace_prefix == ns_prefix && vp.camera_id == t.node_id {
                vp.config.camera_pose = t.local_pose;
                let new_tf = gz_pose_to_bevy_camera_transform(&t.local_pose);
                if let Ok(mut tf) = transform_q.get_mut(vp.cam_entity) {
                    if *tf != new_tf {
                        *tf = new_tf;
                    }
                }
                if let Ok(mut tf) = transform_q.get_mut(vp.overlay_cam_entity) {
                    if *tf != new_tf {
                        *tf = new_tf;
                    }
                }
            }
        }
        (false, false)
    }

    fn compute_light_local_transform(pose: &Pose3d, direction: Vec3f, kind: LightKind) -> Transform {
        let (lp, lq) = pose3d_to_gz_pos_rot(pose);
        if kind == LightKind::RectArea {
            return Transform {
                translation: lp,
                rotation: lq,
                scale: Vec3::ONE,
            };
        }
        let dir_local = Vec3::new(direction.x, direction.y, direction.z);
        let dir_gz = (lq * dir_local).normalize_or(Vec3::NEG_Z);
        let up_gz = if dir_gz.z.abs() > 0.98 {
            Vec3::Y
        } else {
            Vec3::Z
        };
        Transform::from_translation(lp).looking_to(dir_gz, up_gz)
    }

    fn upsert_light(
        &mut self,
        ns_prefix: &str,
        l: &LightUpsert,
        world_root: Entity,
        commands: &mut Commands,
        quality: &mut QualityState,
    ) {
        if l.light_id == 0 {
            return;
        }
        if let Some(ns) = self.namespaces.get_mut(ns_prefix) {
            if let Some(old) = ns.lights.remove(&l.light_id) {
                if let Ok(mut e) = commands.get_entity(old.entity) {
                    e.despawn();
                }
            }
        }

        let parent_ent = self.resolve_parent_entity(ns_prefix, l.parent_id, world_root);
        let light_tf = Self::compute_light_local_transform(&l.local_pose, l.direction, l.kind);

        let mut rgb = [l.diffuse[0], l.diffuse[1], l.diffuse[2]];
        if let Some(kelvin) = find_prop(&l.properties, props::COLOR_TEMP_K).and_then(|kv| kv.as_f32())
        {
            if kelvin > 500.0 {
                let kt = color_temp_k_to_rgb(kelvin);
                rgb[0] *= kt[0];
                rgb[1] *= kt[1];
                rgb[2] *= kt[2];
            }
        }
        let color = Color::srgb(rgb[0], rgb[1], rgb[2]);
        let use_shadows = (quality.flags & QUALITY_SHADOWS) != 0 && l.cast_shadows;
        #[cfg(not(target_arch = "wasm32"))]
        let use_pcss = use_shadows && (quality.flags & QUALITY_SSAO) != 0;
        let meta = SdfLightMeta {
            cast_shadows: l.cast_shadows,
        };
        let all_layers = all_render_layers();
        let flux_prop = find_prop(&l.properties, props::LUMINOUS_FLUX).and_then(|kv| kv.as_f32());

        let ent = match l.kind {
            LightKind::Directional => {
                let illuminance = flux_prop
                    .unwrap_or_else(|| (l.intensity.max(0.05) * 3000.0).min(100_000.0));
                commands
                    .spawn((
                        DirectionalLight {
                            color,
                            illuminance,
                            shadow_maps_enabled: use_shadows,
                            contact_shadows_enabled: false,
                            ..default()
                        },
                        light_tf,
                        meta,
                        all_layers,
                        SunDisc {
                            angular_diameter: None,
                            illuminance,
                        },
                        ChildOf(parent_ent),
                    ))
                    .id()
            }
            LightKind::Point | LightKind::SphereArea => {
                let range = l.range.clamp(1.0, 200.0);
                let intensity = flux_prop.unwrap_or_else(|| {
                    sdf_local_light_lumens(
                        true,
                        l.intensity,
                        range,
                        l.atten_constant,
                        l.atten_linear,
                        l.atten_quadratic,
                    )
                });
                let radius = find_prop(&l.properties, props::AREA_RADIUS)
                    .and_then(|kv| kv.as_f32())
                    .filter(|&r| r > 0.001)
                    .unwrap_or_else(|| (range * 0.08).clamp(0.05, 0.35));
                commands
                    .spawn((
                        PointLight {
                            color,
                            intensity,
                            range,
                            radius,
                            shadow_maps_enabled: use_shadows,
                            contact_shadows_enabled: false,
                            #[cfg(not(target_arch = "wasm32"))]
                            soft_shadows_enabled: use_pcss,
                            ..default()
                        },
                        light_tf,
                        meta,
                        all_layers,
                        ChildOf(parent_ent),
                    ))
                    .id()
            }
            LightKind::Spot => {
                let range = l.range.clamp(1.0, 200.0);
                let intensity = flux_prop.unwrap_or_else(|| {
                    sdf_local_light_lumens(
                        false,
                        l.intensity,
                        range,
                        l.atten_constant,
                        l.atten_linear,
                        l.atten_quadratic,
                    )
                });
                let outer = (l.spot_outer_angle * 0.5).clamp(0.05, FRAC_PI_2 - 0.02);
                let inner = spot_inner_angle_for_linear_falloff(
                    (l.spot_inner_angle * 0.5).clamp(0.01, outer),
                    outer,
                );
                commands
                    .spawn((
                        SpotLight {
                            color,
                            intensity,
                            range,
                            radius: 0.70,
                            inner_angle: inner,
                            outer_angle: outer,
                            shadow_maps_enabled: use_shadows,
                            contact_shadows_enabled: false,
                            #[cfg(not(target_arch = "wasm32"))]
                            soft_shadows_enabled: use_pcss,
                            shadow_depth_bias: 0.03,
                            shadow_normal_bias: 0.6,
                            ..default()
                        },
                        light_tf,
                        meta,
                        all_layers,
                        ChildOf(parent_ent),
                    ))
                    .id()
            }
            LightKind::RectArea | LightKind::DiskArea => {
                let radius = find_prop(&l.properties, props::AREA_RADIUS)
                    .and_then(|kv| kv.as_f32())
                    .unwrap_or(0.5);
                let width = find_prop(&l.properties, props::AREA_WIDTH)
                    .and_then(|kv| kv.as_f32())
                    .unwrap_or_else(|| if l.kind == LightKind::DiskArea { radius * 2.0 } else { 1.0 })
                    .max(0.05);
                let height = find_prop(&l.properties, props::AREA_HEIGHT)
                    .and_then(|kv| kv.as_f32())
                    .unwrap_or_else(|| if l.kind == LightKind::DiskArea { radius * 2.0 } else { 1.0 })
                    .max(0.05);
                let intensity = flux_prop.unwrap_or_else(|| (l.intensity.max(0.1) * 1500.0).max(1.0));
                commands
                    .spawn((
                        RectLight {
                            color,
                            intensity,
                            range: l.range.clamp(1.0, 200.0),
                            width,
                            height,
                        },
                        light_tf,
                        meta,
                        all_layers,
                        ChildOf(parent_ent),
                    ))
                    .id()
            }
        };

        if let Some(ns) = self.namespaces.get_mut(ns_prefix) {
            ns.lights.insert(
                l.light_id,
                LightRecord {
                    spec: l.clone(),
                    entity: ent,
                },
            );
        }
        quality.dirty = true;
    }

    /// Upsert a sensor and return true ONLY when a new ECS camera entity was spawned
    /// or an old one despawned (in-place updates never require a structural flush tick).
    #[allow(clippy::too_many_arguments)]
    fn upsert_sensor(
        &mut self,
        ns_prefix: &str,
        client_id: u64,
        s: &SensorUpsert,
        commands: &mut Commands,
        images: &mut Assets<Image>,
        quality: &QualityState,
        transform_q: &mut Query<&mut Transform, Without<MainViewportCamera>>,
        cam_q: &mut Query<(&mut Camera, &mut Projection, &mut RenderLayers), Without<MainViewportCamera>>,
    ) -> bool {
        if s.sensor_id == 0 {
            return false;
        }

        // If this matches an active viewport camera (e.g. RemoteCamera::SyncViewportCamera!),
        // update the viewport camera pose/projection/visibility mask immediately.
        #[cfg(not(target_arch = "wasm32"))]
        {
            let vp_key = ViewportKey {
                client_id,
                camera_id: s.sensor_id,
            };
            if self.viewports.contains_key(&vp_key) {
                let (wp, wr) = if s.parent_id != 0 {
                    self.sensor_world_pose_gz(ns_prefix, s)
                } else {
                    pose3d_to_gz_pos_rot(&s.local_pose)
                };
                let world_pose = Pose3d {
                    px: wp.x as f64,
                    py: wp.y as f64,
                    pz: wp.z as f64,
                    qx: wr.x as f64,
                    qy: wr.y as f64,
                    qz: wr.z as f64,
                    qw: wr.w as f64,
                };
                if let Some(vp) = self.viewports.get_mut(&vp_key) {
                    let prev_hfov = vp.config.hfov;
                    let prev_near = vp.config.near_clip;
                    let prev_far = vp.config.far_clip;
                    let prev_ortho = vp.config.is_orthographic;
                    let prev_vis = vp.config.visibility_mask;

                    vp.config.camera_pose = world_pose;
                    if s.hfov > 0.01 && s.hfov < 3.13 {
                        vp.config.hfov = s.hfov;
                    }
                    if s.near_clip > 0.0 {
                        vp.config.near_clip = s.near_clip;
                    }
                    if s.far_clip > s.near_clip {
                        vp.config.far_clip = s.far_clip;
                    }
                    vp.config.visibility_mask = s.visibility_mask;
                    vp.config.is_orthographic = s.is_orthographic;

                    let new_tf = gz_pose_to_bevy_camera_transform(&world_pose);
                    if let Ok(mut tf) = transform_q.get_mut(vp.cam_entity) {
                        if *tf != new_tf {
                            *tf = new_tf;
                        }
                    }
                    if let Ok(mut tf) = transform_q.get_mut(vp.overlay_cam_entity) {
                        if *tf != new_tf {
                            *tf = new_tf;
                        }
                    }
                    let proj_changed = (vp.config.hfov - prev_hfov).abs() > 1e-6
                        || (vp.config.near_clip - prev_near).abs() > 1e-6
                        || (vp.config.far_clip - prev_far).abs() > 1e-6
                        || vp.config.is_orthographic != prev_ortho;
                    let vis_changed = vp.config.visibility_mask != prev_vis;
                    if proj_changed || vis_changed {
                        let new_proj = proj_changed.then(|| {
                            make_camera_projection(
                                vp.width,
                                vp.height,
                                vp.config.hfov,
                                vp.config.near_clip,
                                vp.config.far_clip,
                                vp.config.is_orthographic,
                            )
                        });
                        if let Ok((_, mut proj, mut layers)) = cam_q.get_mut(vp.cam_entity) {
                            if let Some(ref np) = new_proj {
                                *proj = np.clone();
                            }
                            if vis_changed {
                                *layers = visibility_mask_to_render_layers(vp.config.visibility_mask);
                            }
                        }
                        if let Ok((_, mut oproj, mut olayers)) =
                            cam_q.get_mut(vp.overlay_cam_entity)
                        {
                            if let Some(np) = new_proj {
                                *oproj = np;
                            }
                            if vis_changed {
                                *olayers = viewport_overlay_render_layers(vp.config.visibility_mask);
                            }
                        }
                    }
                }
            }
        }
        #[cfg(target_arch = "wasm32")]
        let _ = client_id;

        // Check if existing sensor has same kind & dims -> update in place
        let desired_env_size = if s.kind == SensorKind::WideAngleCamera {
            parse_wide_angle_lens(s).env_texture_size
        } else {
            0
        };
        let same_in_place = self
            .namespaces
            .get(ns_prefix)
            .and_then(|ns| ns.sensors.get(&s.sensor_id))
            .is_some_and(|ex| {
                ex.spec.kind == s.kind
                    && ex.spec.width == s.width
                    && ex.spec.height == s.height
                    && ex.spec.h_count == s.h_count
                    && ex.spec.v_count == s.v_count
                    && (s.kind != SensorKind::WideAngleCamera
                        || ex
                            .cube_rig
                            .as_ref()
                            .is_some_and(|r| r.env_size == desired_env_size))
            });

        if same_in_place {
            let (cam_ent_opt, face_cams_opt, near_saved) = self
                .namespaces
                .get_mut(ns_prefix)
                .and_then(|ns| ns.sensors.get_mut(&s.sensor_id))
                .map(|ex| {
                    ex.spec = s.clone();
                    (
                        ex.cam_entity,
                        ex.cube_rig.as_ref().map(|r| r.face_cams),
                        ex.near_plane,
                    )
                })
                .unwrap_or((None, None, 0.05));
            let bg_opt = sensor_bg_color(s);
            let clear_cfg = bg_opt
                .map(|c| ClearColorConfig::Custom(Color::srgba(c[0], c[1], c[2], c[3])))
                .unwrap_or(ClearColorConfig::Default);
            // Suppress scene skybox only when this sensor specifies a background color
            // distinct from the scene's own background color (RemoteCamera echoes
            // scene->BackgroundColor() on every camera even when sky is enabled).
            let has_custom_bg = bg_opt.is_some_and(|c| {
                if self.has_world_scene_config && self.last_world_scene_config.has_background {
                    let sb = self.last_world_scene_config.background;
                    (c[0] - sb[0]).abs() > 1e-3
                        || (c[1] - sb[1]).abs() > 1e-3
                        || (c[2] - sb[2]).abs() > 1e-3
                } else {
                    true
                }
            });
            let want_msaa = sensor_wants_msaa(s);
            let is_depth_only = s.kind == SensorKind::DepthCamera
                && (s.output_mask & (SENSOR_OUT_RGB | SENSOR_OUT_RGBA)) == 0;
            let eff_mask = if s.is_viewport {
                s.visibility_mask
            } else {
                effective_sensor_visibility_mask(s.visibility_mask)
            };
            let new_layers = visibility_mask_to_render_layers(eff_mask);

            if let Some(cam_ent) = cam_ent_opt {
                let (wp, wr) = self.sensor_world_pose_gz(ns_prefix, s);
                let pose = Pose3d {
                    px: wp.x as f64,
                    py: wp.y as f64,
                    pz: wp.z as f64,
                    qx: wr.x as f64,
                    qy: wr.y as f64,
                    qz: wr.z as f64,
                    qw: wr.w as f64,
                };
                let new_tf = gz_pose_to_bevy_camera_transform(&pose);
                if let Ok(mut tf) = transform_q.get_mut(cam_ent) {
                    if *tf != new_tf {
                        *tf = new_tf;
                    }
                }
                if let Ok((mut cam, mut proj, mut layers)) = cam_q.get_mut(cam_ent) {
                    cam.clear_color = clear_cfg;
                    let near = near_saved as f64;
                    let far = (s.far_clip.max(s.depth_far)).max(near + 1.0) * 1.1;
                    let (new_proj, _) =
                        make_sensor_camera_projection(s, s.width.max(1), s.height.max(1), near, far);
                    if proj.get_clip_from_view() != new_proj.get_clip_from_view() {
                        *proj = new_proj;
                    }
                    if *layers != new_layers {
                        *layers = new_layers.clone();
                    }
                }
                if let Ok(mut ec) = commands.get_entity(cam_ent) {
                    ec.insert((
                        V2SensorCamera {
                            sensor_id: s.sensor_id,
                            is_depth_only,
                            has_custom_bg,
                        },
                        if want_msaa { Msaa::Sample4 } else { Msaa::Off },
                    ));
                }
            }
            if let Some(face_cams) = face_cams_opt {
                let (wp, wr) = self.sensor_world_pose_gz(ns_prefix, s);
                let pose = Pose3d {
                    px: wp.x as f64,
                    py: wp.y as f64,
                    pz: wp.z as f64,
                    qx: wr.x as f64,
                    qy: wr.y as f64,
                    qz: wr.z as f64,
                    qw: wr.w as f64,
                };
                let base_tf = gz_pose_to_bevy_camera_transform(&pose);
                let rots = wide_angle_face_rotations();
                let near = (s.near_clip as f32).clamp(0.002, 10.0);
                let far = (s.far_clip as f32).max(near + 1.0) * 1.1;
                let face_proj = Projection::Perspective(PerspectiveProjection {
                    fov: FRAC_PI_2,
                    aspect_ratio: 1.0,
                    near,
                    far,
                    ..default()
                });
                for (fi, &fent) in face_cams.iter().enumerate() {
                    let ftf = Transform {
                        translation: base_tf.translation,
                        rotation: base_tf.rotation * rots[fi],
                        scale: Vec3::ONE,
                    };
                    if let Ok(mut tf) = transform_q.get_mut(fent) {
                        if *tf != ftf {
                            *tf = ftf;
                        }
                    }
                    if let Ok((mut cam, mut proj, mut layers)) = cam_q.get_mut(fent) {
                        cam.clear_color = clear_cfg;
                        if proj.get_clip_from_view() != face_proj.get_clip_from_view() {
                            *proj = face_proj.clone();
                        }
                        if *layers != new_layers {
                            *layers = new_layers.clone();
                        }
                    }
                    if let Ok(mut ec) = commands.get_entity(fent) {
                        ec.insert((
                            V2SensorCamera {
                                sensor_id: s.sensor_id,
                                is_depth_only: false,
                                has_custom_bg,
                            },
                            if want_msaa { Msaa::Sample4 } else { Msaa::Off },
                        ));
                    }
                }
            }
            return false;
        }

        // Remove old sensor if present
        let mut structural = false;
        if let Some(ns) = self.namespaces.get_mut(ns_prefix) {
            if let Some(old) = ns.sensors.remove(&s.sensor_id) {
                for ce in old.all_cam_entities() {
                    if let Ok(mut e) = commands.get_entity(ce) {
                        e.despawn();
                    }
                    structural = true;
                }
            }
        }

        #[allow(unused_mut)]
        let mut cam_entity = None;
        #[allow(unused_mut)]
        let mut color_image = None;
        #[allow(unused_mut)]
        let mut cube_rig: Option<WideAngleCubeRig> = None;
        #[allow(unused_mut)]
        let mut near_plane = 0.05f32;

        // Raster camera sensors (Camera, DepthCamera, RgbdCamera, WideAngleCamera)
        let bg_opt = sensor_bg_color(s);
        let clear_cfg = bg_opt
            .map(|c| ClearColorConfig::Custom(Color::srgba(c[0], c[1], c[2], c[3])))
            .unwrap_or(ClearColorConfig::Default);
        let has_custom_bg = bg_opt.is_some_and(|c| {
            if self.has_world_scene_config && self.last_world_scene_config.has_background {
                let sb = self.last_world_scene_config.background;
                (c[0] - sb[0]).abs() > 1e-3
                    || (c[1] - sb[1]).abs() > 1e-3
                    || (c[2] - sb[2]).abs() > 1e-3
            } else {
                true
            }
        });
        let want_msaa = sensor_wants_msaa(s);

        if !s.is_viewport && s.kind == SensorKind::WideAngleCamera {
            let lens = parse_wide_angle_lens(s);
            let env_size = lens.env_texture_size;
            near_plane = (s.near_clip as f32).clamp(0.002, 10.0);
            let far_plane = (s.far_clip as f32).max(near_plane + 1.0) * 1.1;
            let (wp, wr) = self.sensor_world_pose_gz(ns_prefix, s);
            let pose = Pose3d {
                px: wp.x as f64,
                py: wp.y as f64,
                pz: wp.z as f64,
                qx: wr.x as f64,
                qy: wr.y as f64,
                qz: wr.z as f64,
                qw: wr.w as f64,
            };
            let base_tf = gz_pose_to_bevy_camera_transform(&pose);
            let rots = wide_angle_face_rotations();
            let face_proj = Projection::Perspective(PerspectiveProjection {
                fov: FRAC_PI_2,
                aspect_ratio: 1.0,
                near: near_plane,
                far: far_plane,
                ..default()
            });
            let layers = visibility_mask_to_render_layers(effective_sensor_visibility_mask(
                s.visibility_mask,
            ));
            let mut face_cams = [Entity::PLACEHOLDER; 6];
            let mut face_imgs_vec: Vec<Handle<Image>> = Vec::with_capacity(6);
            for (fi, &frot) in rots.iter().enumerate() {
                let img_h = create_rgba_render_image(images, env_size, env_size);
                let order = self.next_cam_order;
                self.next_cam_order -= 1;
                let mut ec = commands.spawn((
                    V2SensorCamera {
                        sensor_id: s.sensor_id,
                        is_depth_only: false,
                        has_custom_bg,
                    },
                    Camera3d::default(),
                    bevy::light::cluster::ClusterConfig::Single,
                    Camera {
                        order,
                        is_active: false,
                        clear_color: clear_cfg,
                        ..default()
                    },
                    RenderTarget::Image(ImageRenderTarget::from(img_h.clone())),
                    face_proj.clone(),
                    Transform {
                        translation: base_tf.translation,
                        rotation: base_tf.rotation * frot,
                        scale: Vec3::ONE,
                    },
                    layers.clone(),
                ));
                apply_v2_camera_quality(&mut ec, quality, None, false, false, None, None, want_msaa);
                face_cams[fi] = ec.id();
                face_imgs_vec.push(img_h);
            }
            if let Ok(face_images) = <[Handle<Image>; 6]>::try_from(face_imgs_vec) {
                cube_rig = Some(WideAngleCubeRig {
                    face_cams,
                    face_images,
                    env_size,
                });
            }
            structural = true;
        } else if !s.is_viewport
            && matches!(
                s.kind,
                SensorKind::Camera | SensorKind::DepthCamera | SensorKind::RgbdCamera
            )
        {
            let w = s.width.max(1);
            let h = s.height.max(1);
            let depth_near = if s.depth_near > 0.0 {
                s.depth_near as f32
            } else {
                (s.near_clip as f32).max(1e-3)
            };
            near_plane = if matches!(s.kind, SensorKind::DepthCamera | SensorKind::RgbdCamera) {
                (depth_near * 0.1).clamp(0.002, 0.05)
            } else {
                (s.near_clip as f32).clamp(0.002, 10.0)
            };
            let far_plane = (s.far_clip.max(s.depth_far) as f32).max(near_plane + 1.0) * 1.1;
            let color_h = create_rgba_render_image(images, w, h);
            let (wp, wr) = self.sensor_world_pose_gz(ns_prefix, s);
            let pose = Pose3d {
                px: wp.x as f64,
                py: wp.y as f64,
                pz: wp.z as f64,
                qx: wr.x as f64,
                qy: wr.y as f64,
                qz: wr.z as f64,
                qw: wr.w as f64,
            };
            let order = self.next_cam_order;
            self.next_cam_order -= 1;

            let (proj, _) =
                make_sensor_camera_projection(s, w, h, near_plane as f64, far_plane as f64);
            let is_depth_only = s.kind == SensorKind::DepthCamera
                && (s.output_mask & (SENSOR_OUT_RGB | SENSOR_OUT_RGBA)) == 0;
            let mut ec = commands.spawn((
                V2SensorCamera {
                    sensor_id: s.sensor_id,
                    is_depth_only,
                    has_custom_bg,
                },
                Camera3d {
                    depth_texture_usages: (TextureUsages::RENDER_ATTACHMENT
                        | TextureUsages::TEXTURE_BINDING)
                        .into(),
                    ..default()
                },
                bevy::light::cluster::ClusterConfig::Single,
                Camera {
                    order,
                    is_active: false,
                    clear_color: clear_cfg,
                    ..default()
                },
                RenderTarget::Image(ImageRenderTarget::from(color_h.clone())),
                proj,
                gz_pose_to_bevy_camera_transform(&pose),
                visibility_mask_to_render_layers(effective_sensor_visibility_mask(
                    s.visibility_mask,
                )),
            ));
            apply_v2_camera_quality(
                &mut ec,
                quality,
                None,
                false,
                is_depth_only,
                None,
                None,
                want_msaa,
            );
            cam_entity = Some(ec.id());
            color_image = Some(color_h);
            structural = true;
        }

        if let Some(ns) = self.namespaces.get_mut(ns_prefix) {
            ns.sensors.insert(
                s.sensor_id,
                SensorRecord {
                    spec: s.clone(),
                    cam_entity,
                    color_image,
                    cube_rig,
                    color_target_active: true,
                    near_plane,
                    synced_quality_ver: self.quality_sync_ver,
                },
            );
        }
        structural
    }

    fn upsert_dynamic_geom(
        &mut self,
        ns_prefix: &str,
        g: &DynamicGeometryUpsert,
        world_root: Entity,
        commands: &mut Commands,
        meshes: &mut Assets<Mesh>,
        materials: &mut Assets<StandardMaterial>,
    ) {
        if g.geom_id == 0 {
            return;
        }
        let (parent_ent, parent_found) =
            self.resolve_parent_entity_checked(ns_prefix, g.parent_visual_id, world_root);
        let parent_rec = self.resolve_node_record(ns_prefix, g.parent_visual_id);
        let parent_vis_mask = if let Some(pr) = parent_rec {
            pr.spec.visibility_flags
        } else if g.parent_visual_id != 0 || ns_prefix != "world" {
            GZ_VISIBILITY_GUI
        } else {
            0xFFFF_FFFF
        };
        let parent_depth_check = parent_rec
            .map(|pr| self.effective_node_depth_check(ns_prefix, &pr.spec))
            .unwrap_or(true);
        let parent_transparency = parent_rec
            .map(|pr| pr.spec.transparency)
            .unwrap_or(0.0);

        let Some(new_mesh) = build_dynamic_geom_mesh(g) else {
            // Empty geometry -> remove if it existed
            if let Some(ns) = self.namespaces.get_mut(ns_prefix) {
                if let Some(old) = ns.dynamic_geoms.remove(&g.geom_id) {
                    if let Ok(mut e) = commands.get_entity(old.entity) {
                        e.despawn();
                    }
                }
            }
            return;
        };

        let resolved_mat = self.resolve_material_record(ns_prefix, g.material_id);
        let base_mat_spec = resolved_mat.map(|m| &m.spec);
        let base_mat = resolved_mat.and_then(|m| materials.get(&m.handle));
        let (mat, mat_depth_check) =
            build_dynamic_geom_material(g, base_mat_spec, base_mat, parent_transparency);
        let eff_depth_check = parent_depth_check && mat_depth_check;

        if let Some(ns) = self.namespaces.get_mut(ns_prefix) {
            if let Some(old) = ns.dynamic_geoms.remove(&g.geom_id) {
                if let Ok(mut e) = commands.get_entity(old.entity) {
                    e.despawn();
                }
            }
        }

        let mesh_handle = meshes.add(new_mesh);
        let mat_handle = materials.add(mat);
        let ent = commands
            .spawn((
                Mesh3d(mesh_handle.clone()),
                MeshMaterial3d(mat_handle.clone()),
                Transform::IDENTITY,
                compute_effective_render_layers(parent_vis_mask, eff_depth_check),
                NotShadowCaster,
                NotShadowReceiver,
                ChildOf(parent_ent),
            ))
            .id();

        if let Some(ns) = self.namespaces.get_mut(ns_prefix) {
            ns.dynamic_geoms.insert(
                g.geom_id,
                DynamicGeomRecord {
                    spec: g.clone(),
                    entity: ent,
                    mesh_handle,
                    mat_handle,
                    eff_vis_mask: parent_vis_mask,
                    eff_depth_check,
                    unresolved_parent: !parent_found,
                },
            );
        }
    }

    fn apply_visual_flags(
        &mut self,
        ns_prefix: &str,
        f: &VisualFlagsUpdate,
        commands: &mut Commands,
        materials: &mut Assets<StandardMaterial>,
        vis_q: &mut Query<&mut Visibility>,
        meta_q: &mut Query<&mut V2VisualMeta>,
    ) {
        if f.mask_bits == 0 {
            return;
        }

        // Resolve target (ns_prefix, node_id) pairs matching RemoteOgre2Server semantics:
        // entity_id first (sender ns then "world"), then fallback to visual_id.
        let mut targets: Vec<(String, u64)> = Vec::new();
        if f.entity_id != 0 {
            if let Some(ns) = self.namespaces.get(ns_prefix) {
                if let Some(ids) = ns.entity_to_nodes.get(&f.entity_id) {
                    for &nid in ids {
                        targets.push((ns_prefix.to_string(), nid));
                    }
                }
            }
            if targets.is_empty() && ns_prefix != "world" {
                if let Some(world) = self.namespaces.get("world") {
                    if let Some(ids) = world.entity_to_nodes.get(&f.entity_id) {
                        for &nid in ids {
                            targets.push(("world".to_string(), nid));
                        }
                    }
                }
            }
        }
        if targets.is_empty() && f.visual_id != 0 {
            if self
                .namespaces
                .get(ns_prefix)
                .is_some_and(|ns| ns.nodes.contains_key(&f.visual_id))
            {
                targets.push((ns_prefix.to_string(), f.visual_id));
            } else if ns_prefix != "world"
                && self
                    .namespaces
                    .get("world")
                    .is_some_and(|w| w.nodes.contains_key(&f.visual_id))
            {
                targets.push(("world".to_string(), f.visual_id));
            }
        }

        let new_mat_info = if (f.mask_bits & VISUAL_FLAG_MATERIAL) != 0 && f.material_id != 0 {
            self.resolve_material_record(ns_prefix, f.material_id)
                .map(|m| {
                    (
                        m.handle.clone(),
                        m.spec.clone(),
                        m.version,
                    )
                })
        } else {
            None
        };

        for (tns, nid) in targets {
            let cur_mat_id = self
                .namespaces
                .get(&tns)
                .and_then(|ns| ns.nodes.get(&nid))
                .map(|r| {
                    if new_mat_info.is_some() {
                        f.material_id
                    } else {
                        r.spec.material_id
                    }
                })
                .unwrap_or(0);
            let eff_mat_spec = new_mat_info
                .as_ref()
                .map(|(_, s, _)| s.clone())
                .or_else(|| {
                    self.resolve_material_record(&tns, cur_mat_id)
                        .map(|m| m.spec.clone())
                });
            let mat_depth_check = eff_mat_spec
                .as_ref()
                .map(|s| s.depth_check_enabled)
                .unwrap_or(true);
            let mat_diffuse_alpha = eff_mat_spec
                .as_ref()
                .map(|s| s.diffuse[3].clamp(0.0, 1.0));
            let mat_transparency = eff_mat_spec
                .as_ref()
                .map(|s| s.transparency.clamp(0.0, 1.0));
            let mat_depth_write = eff_mat_spec
                .as_ref()
                .map(|s| s.depth_write_enabled)
                .unwrap_or(true);

            let (updated_vis_mask, updated_eff_dc, updated_transp, updated_mat_id, updated_visible) = {
                let Some(rec) = self
                    .namespaces
                    .get_mut(&tns)
                    .and_then(|ns| ns.nodes.get_mut(&nid))
                else {
                    continue;
                };
                if (f.mask_bits & VISUAL_FLAG_VISIBILITY_MASK) != 0 {
                    rec.spec.visibility_flags = f.visibility_mask;
                    if is_gui_only_visibility(f.visibility_mask) {
                        rec.spec.cast_shadows = false;
                    }
                }
                if (f.mask_bits & VISUAL_FLAG_VISIBLE) != 0 {
                    rec.spec.visible = f.visible;
                    if let Ok(mut v) = vis_q.get_mut(rec.entity) {
                        *v = if f.visible {
                            Visibility::Inherited
                        } else {
                            Visibility::Hidden
                        };
                    }
                }
                if (f.mask_bits & VISUAL_FLAG_WIREFRAME) != 0 {
                    rec.spec.wireframe = f.wireframe;
                }
                if (f.mask_bits & VISUAL_FLAG_DEPTH_CHECK) != 0 {
                    rec.spec.depth_check_enabled = f.depth_check_enabled;
                }
                if (f.mask_bits & VISUAL_FLAG_TRANSPARENCY) != 0 {
                    rec.spec.transparency = f.transparency_override.clamp(0.0, 1.0);
                    rec.transparency_overridden = true;
                }
                if (f.mask_bits & VISUAL_FLAG_CAST_SHADOWS) != 0 {
                    rec.spec.cast_shadows =
                        f.cast_shadows && !is_gui_only_visibility(rec.spec.visibility_flags);
                }
                if let Some((ref mh, _, _)) = new_mat_info {
                    rec.spec.material_id = f.material_id;
                    rec.base_mat_handle = Some(mh.clone());
                }

                let eff_dc = rec.spec.depth_check_enabled && mat_depth_check;
                rec.flags_version = rec.flags_version.wrapping_add(1);
                let new_ver = rec.flags_version;
                let mat_override_h = new_mat_info.as_ref().map(|(h, _, _)| h.clone());
                let mat_override_ver = new_mat_info.as_ref().map(|(_, _, v)| *v);
                let update_meta = |m: &mut V2VisualMeta| {
                    m.visibility_mask = rec.spec.visibility_flags;
                    m.wireframe = rec.spec.wireframe;
                    m.depth_check_enabled = eff_dc;
                    m.transparency = rec.spec.transparency;
                    m.transparency_overridden = rec.transparency_overridden;
                    m.cast_shadows = rec.spec.cast_shadows;
                    m.mat_depth_write = mat_depth_write;
                    if let Some(da) = mat_diffuse_alpha {
                        m.mat_diffuse_alpha = da;
                    }
                    if let Some(mt) = mat_transparency {
                        m.mat_transparency = mt;
                    }
                    if let Some(ref mh) = mat_override_h {
                        // Applies cleanly to BOTH primitives AND glTF descendant meshes in
                        // `sync_v2_visual_overrides_system`!
                        m.material_override = Some(mh.clone());
                    }
                    if let Some(mv) = mat_override_ver {
                        m.mat_version = mv;
                    }
                    m.flags_version = new_ver;
                };
                if let Ok(mut m) = meta_q.get_mut(rec.entity) {
                    update_meta(&mut m);
                }
                if let Some(mc) = rec.mesh_child {
                    if let Ok(mut m) = meta_q.get_mut(mc) {
                        update_meta(&mut m);
                    }
                }
                (
                    rec.spec.visibility_flags,
                    eff_dc,
                    rec.spec.transparency,
                    rec.spec.material_id,
                    rec.spec.visible,
                )
            };

            // Propagate VisualFlagsUpdate to any attached DynamicGeomRecords parented to `nid`
            let dg_ns_list: Vec<String> = if tns == "world" {
                self.namespaces.keys().cloned().collect()
            } else {
                vec![tns.clone()]
            };
            for dg_ns in dg_ns_list {
                let dg_ids: Vec<(u64, u64)> = self
                    .namespaces
                    .get(&dg_ns)
                    .map(|ns| {
                        ns.dynamic_geoms
                            .iter()
                            .filter(|(_, dg)| dg.spec.parent_visual_id == nid)
                            .map(|(&gid, dg)| (gid, dg.spec.material_id))
                            .collect()
                    })
                    .unwrap_or_default();
                for (gid, orig_dg_mat_id) in dg_ids {
                    let eff_dg_mat_id = if (f.mask_bits & VISUAL_FLAG_MATERIAL) != 0
                        && updated_mat_id != 0
                    {
                        updated_mat_id
                    } else {
                        orig_dg_mat_id
                    };
                    let dg_mat_rec = self.resolve_material_record(&dg_ns, eff_dg_mat_id);
                    let dg_mat_spec = dg_mat_rec.map(|m| m.spec.clone());
                    let dg_mat_std = dg_mat_rec.and_then(|m| materials.get(&m.handle).cloned());
                    if let Some(dg) = self
                        .namespaces
                        .get_mut(&dg_ns)
                        .and_then(|ns| ns.dynamic_geoms.get_mut(&gid))
                    {
                        if (f.mask_bits & VISUAL_FLAG_MATERIAL) != 0 && updated_mat_id != 0 {
                            dg.spec.material_id = updated_mat_id;
                        }
                        if (f.mask_bits & VISUAL_FLAG_VISIBILITY_MASK) != 0 {
                            dg.eff_vis_mask = updated_vis_mask;
                        }
                        let (new_mat, dg_mat_dc) = build_dynamic_geom_material(
                            &dg.spec,
                            dg_mat_spec.as_ref(),
                            dg_mat_std.as_ref(),
                            updated_transp,
                        );
                        if let Some(mut dst) = materials.get_mut(&dg.mat_handle) {
                            *dst = new_mat;
                        }
                        dg.eff_depth_check = updated_eff_dc && dg_mat_dc;
                        commands
                            .entity(dg.entity)
                            .insert(compute_effective_render_layers(
                                dg.eff_vis_mask,
                                dg.eff_depth_check,
                            ));
                        if (f.mask_bits & VISUAL_FLAG_VISIBLE) != 0 {
                            if let Ok(mut v) = vis_q.get_mut(dg.entity) {
                                *v = if updated_visible {
                                    Visibility::Inherited
                                } else {
                                    Visibility::Hidden
                                };
                            }
                        }
                    }
                }
            }
        }
    }

    // ========================================================================
    // RPC Handlers
    // ========================================================================

    fn handle_handshake(&mut self, data: &[u8], commands: &mut Commands) -> Vec<u8> {
        #[cfg(not(target_arch = "wasm32"))]
        let supported_transports = TRANSPORT_SHM
            | if self.transport.as_ref().is_some_and(|t| t.has_inproc()) {
                TRANSPORT_INPROC
            } else {
                0
            };
        #[cfg(target_arch = "wasm32")]
        let supported_transports = TRANSPORT_SHM;

        let mut rep = HandshakeReply {
            protocol_version: PROTOCOL_VERSION_V2,
            accepted: 0,
            capabilities_mask: self.capabilities_mask(),
            supported_transports,
            backend_name: "gz_bevy_renderer(v2)".to_string(),
            ..Default::default()
        };

        let Some(req) = decode_handshake_request(data) else {
            rep.error_message = "Malformed HandshakeRequest".into();
            return encode_handshake_reply(&rep);
        };
        if req.protocol_version != PROTOCOL_VERSION_V2 {
            rep.error_message = format!("Unsupported protocol version: {}", req.protocol_version);
            return encode_handshake_reply(&rep);
        }

        let cid = self.next_client_id;
        self.next_client_id += 1;

        let ns_prefix = match req.role {
            ClientRole::Authoritative => {
                // Demote any early Standalone GUI client(s) that connected into "world"
                // before the authoritative simulation server arrived so they cannot
                // duplicate world geometry/lights or overwrite world sky/IBL config.
                let mut demoted_cids: Vec<u64> = Vec::new();
                for (&old_cid, cs) in self.clients.iter_mut() {
                    if cs.role != ClientRole::Authoritative && cs.namespace_prefix == "world" {
                        let new_ns = format!("gui/{old_cid}");
                        cs.role = ClientRole::OverlayClient;
                        cs.namespace_prefix = new_ns;
                        demoted_cids.push(old_cid);
                    }
                }
                for &old_cid in &demoted_cids {
                    let new_ns = format!("gui/{old_cid}");
                    self.namespaces
                        .entry(new_ns.clone())
                        .or_insert_with(|| NamespaceState {
                            prefix: new_ns.clone(),
                            ..Default::default()
                        });
                    #[cfg(not(target_arch = "wasm32"))]
                    for vp in self.viewports.values_mut() {
                        if vp.client_id == old_cid {
                            vp.namespace_prefix = new_ns.clone();
                        }
                    }
                }

                let had_world = self.authoritative_client_id != 0
                    || !demoted_cids.is_empty()
                    || self.namespaces.contains_key("world");
                if had_world {
                    // If "world" only held early Standalone GUI data (single demoted GUI client,
                    // no prior authoritative server), rescue pure GUI-only overlays (e.g. Grid)
                    // into its demoted gui/<cid> namespace before clearing "world".
                    if self.authoritative_client_id == 0 && demoted_cids.len() == 1 {
                        let target_ns = format!("gui/{}", demoted_cids[0]);
                        let mut rescued_nodes: Vec<(u64, NodeRecord)> = Vec::new();
                        let mut rescued_dgs: Vec<(u64, DynamicGeomRecord)> = Vec::new();
                        if let Some(world) = self.namespaces.get_mut("world") {
                            let keep_node_ids: Vec<u64> = world
                                .nodes
                                .iter()
                                .filter(|(_, rec)| {
                                    rec.spec.parent_id == 0
                                        && ((rec.spec.visibility_flags & !GZ_VISIBILITY_GUI) == 0
                                            || (rec.spec.entity_id == 0
                                                && rec.spec.geom_kind == GeometryKind::None))
                                })
                                .map(|(&nid, _)| nid)
                                .collect();
                            let keep_set: HashSet<u64> = keep_node_ids.iter().copied().collect();
                            let keep_dg_ids: Vec<u64> = world
                                .dynamic_geoms
                                .iter()
                                .filter(|(_, dg)| {
                                    dg.spec.parent_visual_id == 0
                                        || keep_set.contains(&dg.spec.parent_visual_id)
                                })
                                .map(|(&gid, _)| gid)
                                .collect();
                            for nid in keep_node_ids {
                                if let Some(rec) = world.nodes.remove(&nid) {
                                    if rec.spec.entity_id != 0 {
                                        if let Some(v) =
                                            world.entity_to_nodes.get_mut(&rec.spec.entity_id)
                                        {
                                            v.retain(|&id| id != nid);
                                        }
                                    }
                                    rescued_nodes.push((nid, rec));
                                }
                            }
                            for gid in keep_dg_ids {
                                if let Some(dg) = world.dynamic_geoms.remove(&gid) {
                                    rescued_dgs.push((gid, dg));
                                }
                            }
                        }
                        if let Some(gui_ns) = self.namespaces.get_mut(&target_ns) {
                            for (nid, rec) in rescued_nodes {
                                if rec.spec.entity_id != 0 {
                                    gui_ns
                                        .entity_to_nodes
                                        .entry(rec.spec.entity_id)
                                        .or_default()
                                        .push(nid);
                                }
                                gui_ns.nodes.insert(nid, rec);
                            }
                            for (gid, dg) in rescued_dgs {
                                gui_ns.dynamic_geoms.insert(gid, dg);
                            }
                        }
                    }

                    self.clear_namespace("world", commands);
                    self.has_world_scene_config = false;
                    self.world_epoch += 1;
                    self.world_latest_seq = 0;
                    if !demoted_cids.is_empty() {
                        info!(
                            "[bevy-v2] Authoritative client {} took ownership of 'world'; demoted early standalone client(s) {:?} to gui/* (epoch={})",
                            cid, demoted_cids, self.world_epoch
                        );
                    }
                }
                self.authoritative_client_id = cid;
                self.authoritative_present = true;
                "world".to_string()
            }
            ClientRole::OverlayClient => format!("gui/{cid}"),
            ClientRole::Standalone => {
                if self.authoritative_present {
                    format!("gui/{cid}")
                } else {
                    "world".to_string()
                }
            }
        };

        self.clients.insert(
            cid,
            ClientSession {
                client_id: cid,
                role: req.role,
                namespace_prefix: ns_prefix.clone(),
                client_name: req.client_name,
                asset_root_uris: req.asset_root_uris,
                supported_transports: req.supported_transports,
                last_activity: Instant::now(),
                last_seq: 0,
                last_epoch: self.world_epoch,
            },
        );
        self.namespaces
            .entry(ns_prefix.clone())
            .or_insert_with(|| NamespaceState {
                prefix: ns_prefix.clone(),
                ..Default::default()
            });

        rep.accepted = 1;
        rep.authoritative_present = if self.authoritative_present { 1 } else { 0 };
        rep.client_id = cid;
        rep.world_epoch = self.world_epoch;

        if self.cfg.verbose {
            info!(
                "[bevy-v2] Handshake accepted: client_id={} role={:?} ns='{}' auth_present={} epoch={}",
                cid, req.role, ns_prefix, rep.authoritative_present, rep.world_epoch
            );
        }
        encode_handshake_reply(&rep)
    }

    fn handle_snapshot(&mut self, data: &[u8]) -> Vec<Vec<u8>> {
        if let Some(req) = decode_snapshot_request(data) {
            self.touch_client(req.client_id);
        }
        const MAX_ITEMS_PER_CHUNK: usize = 64;
        let mut chunks: Vec<SnapshotChunk> = Vec::new();
        let make_chunk = |is_first: bool, epoch: u64, seq: u64| SnapshotChunk {
            world_epoch: epoch,
            chunk_index: 0,
            total_chunks: 1,
            batch: SceneDeltaBatch {
                namespace_prefix: "world".into(),
                world_epoch: epoch,
                seq,
                clear_namespace: is_first,
                ..Default::default()
            },
        };
        let item_count = |b: &SceneDeltaBatch| {
            b.materials.len()
                + b.nodes.len()
                + b.lights.len()
                + b.sensors.len()
                + b.dynamic_geoms.len()
        };

        chunks.push(make_chunk(true, self.world_epoch, self.world_latest_seq));
        if self.has_world_scene_config {
            chunks[0].batch.has_scene_config = true;
            chunks[0].batch.scene_config = self.last_world_scene_config.clone();
        }

        if let Some(world) = self.namespaces.get("world") {
            for rec in world.materials.values() {
                if item_count(&chunks.last().unwrap().batch) >= MAX_ITEMS_PER_CHUNK {
                    chunks.push(make_chunk(false, self.world_epoch, self.world_latest_seq));
                }
                chunks.last_mut().unwrap().batch.materials.push(rec.spec.clone());
            }
            for rec in world.nodes.values() {
                if item_count(&chunks.last().unwrap().batch) >= MAX_ITEMS_PER_CHUNK {
                    chunks.push(make_chunk(false, self.world_epoch, self.world_latest_seq));
                }
                chunks.last_mut().unwrap().batch.nodes.push(rec.spec.clone());
            }
            for rec in world.lights.values() {
                if item_count(&chunks.last().unwrap().batch) >= MAX_ITEMS_PER_CHUNK {
                    chunks.push(make_chunk(false, self.world_epoch, self.world_latest_seq));
                }
                chunks.last_mut().unwrap().batch.lights.push(rec.spec.clone());
            }
            for rec in world.sensors.values() {
                if item_count(&chunks.last().unwrap().batch) >= MAX_ITEMS_PER_CHUNK {
                    chunks.push(make_chunk(false, self.world_epoch, self.world_latest_seq));
                }
                chunks.last_mut().unwrap().batch.sensors.push(rec.spec.clone());
            }
            for rec in world.dynamic_geoms.values() {
                if item_count(&chunks.last().unwrap().batch) >= MAX_ITEMS_PER_CHUNK {
                    chunks.push(make_chunk(false, self.world_epoch, self.world_latest_seq));
                }
                chunks.last_mut().unwrap().batch.dynamic_geoms.push(rec.spec.clone());
            }
        }

        let total = chunks.len() as u32;
        chunks
            .into_iter()
            .enumerate()
            .map(|(i, mut c)| {
                c.chunk_index = i as u32;
                c.total_chunks = total;
                encode_snapshot_chunk(&c)
            })
            .collect()
    }

    fn mesh_local_aabb(
        &mut self,
        mesh_id: AssetId<Mesh>,
        meshes: &Assets<Mesh>,
    ) -> Option<(Vec3, Vec3)> {
        if let Some(&cached) = self.mesh_aabb_cache.get(&mesh_id) {
            return cached;
        }
        let mesh = meshes.get(mesh_id)?;
        let bounds = match mesh.attribute(Mesh::ATTRIBUTE_POSITION) {
            Some(VertexAttributeValues::Float32x3(pts)) if !pts.is_empty() => {
                let mut mn = Vec3::splat(f32::INFINITY);
                let mut mx = Vec3::splat(f32::NEG_INFINITY);
                for p in pts {
                    let v = Vec3::new(p[0], p[1], p[2]);
                    mn = mn.min(v);
                    mx = mx.max(v);
                }
                if mn.is_finite() && mx.is_finite() {
                    Some((mn, mx))
                } else {
                    None
                }
            }
            _ => None,
        };
        self.mesh_aabb_cache.insert(mesh_id, bounds);
        bounds
    }

    fn handle_scene_meta(
        &mut self,
        data: &[u8],
        meshes: &Assets<Mesh>,
        mesh_inst_q: &Query<(
            &GlobalTransform,
            &Mesh3d,
            Option<&V2VisualMeta>,
            Option<&InheritedVisibility>,
            Option<&V2MeshOverrideState>,
        )>,
        bvh_deltas: &HashMap<(String, u64), Mat4>,
    ) -> Vec<u8> {
        if let Some(req) = decode_scene_meta_request(data) {
            self.touch_client(req.client_id);
        }
        let rep = self.build_scene_meta_reply(meshes, mesh_inst_q, bvh_deltas);
        encode_scene_meta_reply(&rep)
    }

    pub(crate) fn build_scene_meta_reply(
        &mut self,
        meshes: &Assets<Mesh>,
        mesh_inst_q: &Query<(
            &GlobalTransform,
            &Mesh3d,
            Option<&V2VisualMeta>,
            Option<&InheritedVisibility>,
            Option<&V2MeshOverrideState>,
        )>,
        bvh_deltas: &HashMap<(String, u64), Mat4>,
    ) -> SceneMetaReply {
        let mut rep = SceneMetaReply {
            world_epoch: self.world_epoch,
            latest_seq: self.world_latest_seq,
            authoritative_present: if self.authoritative_present { 1 } else { 0 },
            entries: Vec::new(),
        };

        let node_ids: Vec<u64> = self
            .namespaces
            .get("world")
            .map(|w| w.nodes.keys().copied().collect())
            .unwrap_or_default();

        // Precompute Gazebo world poses and parent links for all world nodes
        let mut world_poses: HashMap<u64, (Vec3, Quat, Vec3)> =
            HashMap::with_capacity(node_ids.len());
        let mut parent_map: HashMap<u64, u64> = HashMap::with_capacity(node_ids.len());
        for &nid in &node_ids {
            let wp = self.compute_world_pose_gz("world", nid);
            world_poses.insert(nid, wp);
            if let Some(rec) = self
                .namespaces
                .get("world")
                .and_then(|w| w.nodes.get(&nid))
            {
                parent_map.insert(nid, rec.spec.parent_id);
            }
        }

        let mut world_aabbs: HashMap<u64, (Vec3, Vec3)> = HashMap::with_capacity(node_ids.len());
        let mut local_aabbs: HashMap<u64, (Vec3, Vec3)> = HashMap::with_capacity(node_ids.len());
        let mut ecs_covered: HashSet<u64> = HashSet::new();

        let merge_corners_up_chain = |start_nid: u64,
                                      corners_gz: &[Vec3; 8],
                                      world_poses: &HashMap<u64, (Vec3, Quat, Vec3)>,
                                      parent_map: &HashMap<u64, u64>,
                                      world_aabbs: &mut HashMap<u64, (Vec3, Vec3)>,
                                      local_aabbs: &mut HashMap<u64, (Vec3, Vec3)>| {
            let mut cur = start_nid;
            let mut guard = 0;
            while cur != 0 && guard < 64 {
                guard += 1;
                if let Some(&(cpos, crot, _)) = world_poses.get(&cur) {
                    let inv_rot = crot.inverse();
                    let w_ent = world_aabbs
                        .entry(cur)
                        .or_insert((Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)));
                    let l_ent = local_aabbs
                        .entry(cur)
                        .or_insert((Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)));
                    for &p_gz in corners_gz {
                        w_ent.0 = w_ent.0.min(p_gz);
                        w_ent.1 = w_ent.1.max(p_gz);
                        // Unscaled local frame of `cur` (matches Ogre2Visual::LocalBoundingBox
                        // and SelectEntities WireBox which uses SetInheritScale(false))
                        let p_loc = inv_rot * (p_gz - cpos);
                        l_ent.0 = l_ent.0.min(p_loc);
                        l_ent.1 = l_ent.1.max(p_loc);
                    }
                }
                cur = parent_map.get(&cur).copied().unwrap_or(0);
            }
        };

        // Pass 1: Use actual loaded Bevy ECS Mesh3d vertex AABBs (handles glTF, OBJ, STL,
        // DAE, primitives, inline meshes with exact transforms) and aggregate up parent chains!
        let r_bevy_to_gz = Quat::from_rotation_x(FRAC_PI_2);
        let ecs_meshes: Vec<(u64, AssetId<Mesh>, Mat4)> = mesh_inst_q
            .iter()
            .filter_map(|(gtf, mesh3d, meta_opt, _, ov_opt)| {
                let meta = meta_opt?;
                if meta.namespace != "world" || is_gui_only_visibility(meta.visibility_mask) {
                    return None;
                }
                let mut wm = gtf.to_matrix();
                if !bvh_deltas.is_empty() {
                    if let Some(delta) = bvh_deltas.get(&(meta.namespace.clone(), meta.node_id)) {
                        wm = *delta * wm;
                    }
                }
                let mesh_id = ov_opt.map(|s| s.orig_mesh.id()).unwrap_or(mesh3d.0.id());
                Some((meta.node_id, mesh_id, wm))
            })
            .collect();

        for (nid, mesh_id, wm_bevy) in ecs_meshes {
            let Some((mn, mx)) = self.mesh_local_aabb(mesh_id, meshes) else {
                continue;
            };
            ecs_covered.insert(nid);
            let corners_gz = [
                r_bevy_to_gz * wm_bevy.transform_point3(Vec3::new(mn.x, mn.y, mn.z)),
                r_bevy_to_gz * wm_bevy.transform_point3(Vec3::new(mx.x, mn.y, mn.z)),
                r_bevy_to_gz * wm_bevy.transform_point3(Vec3::new(mn.x, mx.y, mn.z)),
                r_bevy_to_gz * wm_bevy.transform_point3(Vec3::new(mx.x, mx.y, mn.z)),
                r_bevy_to_gz * wm_bevy.transform_point3(Vec3::new(mn.x, mn.y, mx.z)),
                r_bevy_to_gz * wm_bevy.transform_point3(Vec3::new(mx.x, mn.y, mx.z)),
                r_bevy_to_gz * wm_bevy.transform_point3(Vec3::new(mn.x, mx.y, mx.z)),
                r_bevy_to_gz * wm_bevy.transform_point3(Vec3::new(mx.x, mx.y, mx.z)),
            ];
            merge_corners_up_chain(
                nid,
                &corners_gz,
                &world_poses,
                &parent_map,
                &mut world_aabbs,
                &mut local_aabbs,
            );
        }

        // Pass 2: Analytical fallback for primitives & inline meshes whose Mesh3d hasn't
        // propagated through PostUpdate yet. Intentionally does NOT fabricate [-0.5..+0.5]
        // for unloaded async MeshUri (glTF) assets so RenderUtil cleanly re-syncs once loaded!
        for &nid in &node_ids {
            if ecs_covered.contains(&nid) {
                continue;
            }
            let Some(rec) = self
                .namespaces
                .get("world")
                .and_then(|w| w.nodes.get(&nid))
            else {
                continue;
            };
            let local_b = primitive_local_bounds_gz(rec.spec.geom_kind, rec.spec.geom_params)
                .or_else(|| {
                    if rec.spec.has_inline_mesh && !rec.spec.inline_mesh.positions.is_empty() {
                        let mut mn = Vec3::splat(f32::INFINITY);
                        let mut mx = Vec3::splat(f32::NEG_INFINITY);
                        for c in rec.spec.inline_mesh.positions.chunks_exact(3) {
                            let p = Vec3::new(c[0], c[1], c[2]);
                            mn = mn.min(p);
                            mx = mx.max(p);
                        }
                        if mn.is_finite() && mx.is_finite() {
                            Some((mn, mx))
                        } else {
                            None
                        }
                    } else {
                        None
                    }
                });
            let Some((lmn, lmx)) = local_b else {
                continue;
            };
            let Some(&(pos, rot, scale)) = world_poses.get(&nid) else {
                continue;
            };
            let eff_scale = scale * rec.geom_scale;
            let mn = lmn * eff_scale;
            let mx = lmx * eff_scale;
            let corners_gz = [
                pos + rot * Vec3::new(mn.x, mn.y, mn.z),
                pos + rot * Vec3::new(mx.x, mn.y, mn.z),
                pos + rot * Vec3::new(mn.x, mx.y, mn.z),
                pos + rot * Vec3::new(mx.x, mx.y, mn.z),
                pos + rot * Vec3::new(mn.x, mn.y, mx.z),
                pos + rot * Vec3::new(mx.x, mn.y, mx.z),
                pos + rot * Vec3::new(mn.x, mx.y, mx.z),
                pos + rot * Vec3::new(mx.x, mx.y, mx.z),
            ];
            merge_corners_up_chain(
                nid,
                &corners_gz,
                &world_poses,
                &parent_map,
                &mut world_aabbs,
                &mut local_aabbs,
            );
        }

        for nid in node_ids {
            let Some(rec) = self
                .namespaces
                .get("world")
                .and_then(|w| w.nodes.get(&nid))
            else {
                continue;
            };
            if is_gui_only_visibility(rec.spec.visibility_flags) {
                continue;
            }
            let (wp, wr, _) = world_poses.get(&nid).copied().unwrap_or((Vec3::ZERO, Quat::IDENTITY, Vec3::ONE));
            let (aabb_min, aabb_max) = world_aabbs
                .get(&nid)
                .copied()
                .unwrap_or((Vec3::ZERO, Vec3::ZERO));
            let (has_local_aabb, local_aabb_min, local_aabb_max) = match local_aabbs.get(&nid) {
                Some(&(lmn, lmx)) if lmn.is_finite() && lmx.is_finite() => (
                    true,
                    Vec3d {
                        x: lmn.x as f64,
                        y: lmn.y as f64,
                        z: lmn.z as f64,
                    },
                    Vec3d {
                        x: lmx.x as f64,
                        y: lmx.y as f64,
                        z: lmx.z as f64,
                    },
                ),
                _ => (false, Vec3d::default(), Vec3d::default()),
            };
            rep.entries.push(SceneMetaEntry {
                entity_id: rec.spec.entity_id,
                visual_id: rec.spec.node_id,
                parent_id: rec.spec.parent_id,
                name: rec.spec.name.clone(),
                world_pose: Pose3d {
                    px: wp.x as f64,
                    py: wp.y as f64,
                    pz: wp.z as f64,
                    qx: wr.x as f64,
                    qy: wr.y as f64,
                    qz: wr.z as f64,
                    qw: wr.w as f64,
                },
                aabb_min: Vec3d {
                    x: aabb_min.x as f64,
                    y: aabb_min.y as f64,
                    z: aabb_min.z as f64,
                },
                aabb_max: Vec3d {
                    x: aabb_max.x as f64,
                    y: aabb_max.y as f64,
                    z: aabb_max.z as f64,
                },
                is_visual: rec.spec.is_visual,
                is_light: false,
                has_local_aabb,
                local_aabb_min,
                local_aabb_max,
            });
        }

        if let Some(world) = self.namespaces.get("world") {
            for rec in world.lights.values() {
                let (lp, lr) = pose3d_to_gz_pos_rot(&rec.spec.local_pose);
                let (wp, wr) = if rec.spec.parent_id != 0 {
                    let (pp, pr, ps) = self.compute_world_pose_gz("world", rec.spec.parent_id);
                    (pp + pr * (ps * lp), (pr * lr).normalize())
                } else {
                    (lp, lr)
                };
                rep.entries.push(SceneMetaEntry {
                    entity_id: 0,
                    visual_id: rec.spec.light_id,
                    parent_id: rec.spec.parent_id,
                    name: rec.spec.name.clone(),
                    world_pose: Pose3d {
                        px: wp.x as f64,
                        py: wp.y as f64,
                        pz: wp.z as f64,
                        qx: wr.x as f64,
                        qy: wr.y as f64,
                        qz: wr.z as f64,
                        qw: wr.w as f64,
                    },
                    aabb_min: Vec3d::default(),
                    aabb_max: Vec3d::default(),
                    is_visual: false,
                    is_light: true,
                    has_local_aabb: false,
                    local_aabb_min: Vec3d::default(),
                    local_aabb_max: Vec3d::default(),
                });
            }
        }
        rep
    }

    fn handle_asset_blob(&self, data: &[u8]) -> Vec<u8> {
        let mut rep = AssetBlobReply::default();
        let Some(req) = decode_asset_blob_request(data) else {
            return encode_asset_blob_reply(&rep);
        };
        rep.asset_id = req.asset_id;
        #[cfg(not(target_arch = "wasm32"))]
        {
            let mut all_roots = Vec::new();
            for cs in self.clients.values() {
                all_roots.extend(cs.asset_root_uris.iter().cloned());
            }
            if let Some(resolved) = resolve_asset_uri(&req.uri, &all_roots) {
                if let Ok(meta) = fs::metadata(&resolved) {
                    if meta.is_file() && meta.len() > 0 && meta.len() <= 128 * 1024 * 1024 {
                        if let Ok(bytes) = fs::read(&resolved) {
                            rep.found = 1;
                            rep.kind = guess_asset_kind(&resolved);
                            rep.extension = Path::new(&resolved)
                                .extension()
                                .and_then(|e| e.to_str())
                                .map(|e| format!(".{e}"))
                                .unwrap_or_default();
                            rep.data = bytes;
                        }
                    }
                }
            }
        }
        encode_asset_blob_reply(&rep)
    }

    fn handle_ray_pick(
        &mut self,
        data: &[u8],
        geometry_version: u64,
        meshes: &Assets<Mesh>,
        mesh_snaps: &[MeshInstanceSnap],
    ) -> Vec<u8> {
        let Some(req) = decode_ray_pick_request(data) else {
            return encode_ray_pick_reply(&RayPickReply::default());
        };
        self.touch_client(req.client_id);

        let (origin_gz, dir_gz) = if req.use_explicit_ray {
            let o = Vec3::new(
                req.ray_origin.x as f32,
                req.ray_origin.y as f32,
                req.ray_origin.z as f32,
            );
            let d = Vec3::new(
                req.ray_dir.x as f32,
                req.ray_dir.y as f32,
                req.ray_dir.z as f32,
            )
            .normalize_or(Vec3::X);
            (o, d)
        } else {
            let Some((cam_pose, hfov, w, h, ortho)) =
                self.find_camera_for_pick(req.client_id, req.camera_id)
            else {
                return encode_ray_pick_reply(&RayPickReply::default());
            };
            camera_uv_to_gz_ray(&cam_pose, hfov, w, h, req.u, req.v, ortho)
        };

        self.bvh.rebuild_tlas_if_needed(geometry_version, meshes, mesh_snaps);
        let mut best = self.bvh.raycast_pick_gz(origin_gz, dir_gz, req.visibility_mask);

        // AABB fallback for nodes whose meshes have not loaded yet (or before PostUpdate)
        let inv_dir_gz = cpu_safe_inv_dir(dir_gz);
        let mut best_t = best.as_ref().map(|r| r.distance as f32).unwrap_or(f32::INFINITY);

        let ns_names: Vec<String> = self.namespaces.keys().cloned().collect();
        for ns_name in ns_names {
            let node_ids: Vec<u64> = self
                .namespaces
                .get(&ns_name)
                .map(|ns| ns.nodes.keys().copied().collect())
                .unwrap_or_default();
            for nid in node_ids {
                let Some(rec) = self
                    .namespaces
                    .get(&ns_name)
                    .and_then(|ns| ns.nodes.get(&nid))
                else {
                    continue;
                };
                if !rec.spec.visible
                    || (rec.spec.visibility_flags & req.visibility_mask) == 0
                    || rec.spec.geom_kind == GeometryKind::None
                {
                    continue;
                }
                // Skip if BVH already contains this node (mesh hit is more accurate than AABB)
                if self
                    .bvh
                    .tlas_cpu_instances
                    .iter()
                    .any(|inst| inst.visual_id == nid)
                {
                    continue;
                }
                if let Some((bmin, bmax)) = self.compute_node_world_aabb_gz(&ns_name, nid) {
                    let t = cpu_hit_aabb(origin_gz, inv_dir_gz, bmin, bmax, best_t);
                    if t < best_t {
                        best_t = t;
                        let hp = origin_gz + dir_gz * t;
                        let n = (-dir_gz).normalize_or(Vec3::Z);
                        best = Some(RayPickReply {
                            hit: 1,
                            entity_id: rec.spec.entity_id,
                            visual_id: rec.spec.node_id,
                            hit_pos: [hp.x as f64, hp.y as f64, hp.z as f64],
                            hit_normal: [n.x as f64, n.y as f64, n.z as f64],
                            distance: t as f64,
                            visual_name: rec.spec.name.clone(),
                        });
                    }
                }
            }
        }

        // Walk up parent chain if hit visual has entity_id == 0
        if let Some(ref mut rep) = best {
            if rep.entity_id == 0 && rep.visual_id != 0 {
                'outer: for ns in self.namespaces.values() {
                    let mut cur = rep.visual_id;
                    for _ in 0..32 {
                        let Some(rec) = ns.nodes.get(&cur) else { break };
                        if rec.spec.entity_id != 0 {
                            rep.entity_id = rec.spec.entity_id;
                            break 'outer;
                        }
                        if rec.spec.parent_id == 0 {
                            break;
                        }
                        cur = rec.spec.parent_id;
                    }
                }
            }
        }

        encode_ray_pick_reply(&best.unwrap_or_default())
    }

    #[cfg(not(target_arch = "wasm32"))]
    #[allow(clippy::too_many_arguments)]
    fn handle_viewport_config(
        &mut self,
        data: &[u8],
        reply_tx: Sender<Vec<Vec<u8>>>,
        commands: &mut Commands,
        images: &mut Assets<Image>,
        quality: &mut QualityState,
        gi: &GiBakeState,
        transform_q: &mut Query<&mut Transform, Without<MainViewportCamera>>,
        cam_q: &mut Query<(&mut Camera, &mut Projection, &mut RenderLayers), Without<MainViewportCamera>>,
    ) {
        let mut rep = ViewportConfigReply {
            ok: 0,
            ..Default::default()
        };
        let Some(cfg) = decode_viewport_config(data) else {
            rep.error_message = "Malformed ViewportConfig".into();
            let _ = reply_tx.send(vec![encode_viewport_config_reply(&rep)]);
            return;
        };
        self.touch_client(cfg.client_id);
        let w = cfg.width.clamp(16, 4096);
        let h = cfg.height.clamp(16, 4096);
        let pix_fmt = match ShmPixelFormat::from_u32(cfg.pixel_format) {
            ShmPixelFormat::Bgra8Srgb => ShmPixelFormat::Bgra8Srgb,
            _ => ShmPixelFormat::Rgba8Srgb,
        };
        let key = ViewportKey {
            client_id: cfg.client_id,
            camera_id: cfg.camera_id,
        };
        let ns_prefix = self
            .clients
            .get(&cfg.client_id)
            .map(|c| c.namespace_prefix.clone())
            .unwrap_or_else(|| format!("gui/{}", cfg.client_id));

        let exp_override = find_prop(&cfg.properties, props::EXPOSURE_EV).and_then(|kv| kv.as_f32());
        let tm_override = find_prop(&cfg.properties, props::TONEMAPPER)
            .and_then(|kv| kv.as_str())
            .map(|s| s.to_string());

        let need_new_ring = match self.viewports.get(&key) {
            None => true,
            Some(vp) => vp.width != w || vp.height != h || vp.pixel_format != pix_fmt,
        };

        let next_gen = self
            .viewports
            .get(&key)
            .map(|vp| if need_new_ring { vp.generation + 1 } else { vp.generation })
            .unwrap_or(1);

        if let Some(vp) = self.viewports.get_mut(&key) {
            if need_new_ring {
                let shm_name = make_client_shm_viewport_name(
                    &self.cfg.session,
                    cfg.client_id,
                    cfg.camera_id,
                    next_gen,
                );
                let mut new_writer = ShmViewportWriter::new();
                if !new_writer.create(&shm_name, w, h, pix_fmt, next_gen) {
                    rep.error_message = format!("Failed to create SHM ring: {shm_name}");
                    let _ = reply_tx.send(vec![encode_viewport_config_reply(&rep)]);
                    return;
                }
                let new_color = create_rgba_render_image(images, w, h);
                commands
                    .entity(vp.cam_entity)
                    .insert(RenderTarget::Image(ImageRenderTarget::from(new_color.clone())));
                commands
                    .entity(vp.overlay_cam_entity)
                    .insert(RenderTarget::Image(ImageRenderTarget::from(new_color.clone())));
                vp.color_image = new_color;
                // Swap writer cleanly inside the Arc<Mutex<_>>
                if let Ok(mut guard) = vp.shm_writer.lock() {
                    *guard = new_writer;
                }
                vp.generation = next_gen;
                vp.width = w;
                vp.height = h;
                vp.pixel_format = pix_fmt;
                vp.last_rendered_frame_count = None;
            }
            let prev_exp = vp.exposure_override;
            let prev_tm = vp.tonemapper_override.clone();
            let prev_hfov = vp.config.hfov;
            let prev_near = vp.config.near_clip;
            let prev_far = vp.config.far_clip;
            let prev_ortho = vp.config.is_orthographic;
            let prev_vis = vp.config.visibility_mask;

            vp.config = cfg.clone();
            vp.config.width = w;
            vp.config.height = h;
            vp.active = cfg.active;
            vp.exposure_override = exp_override;
            vp.tonemapper_override = tm_override.clone();

            let new_tf = gz_pose_to_bevy_camera_transform(&cfg.camera_pose);
            if let Ok(mut tf) = transform_q.get_mut(vp.cam_entity) {
                if *tf != new_tf {
                    *tf = new_tf;
                }
            }
            if let Ok(mut tf) = transform_q.get_mut(vp.overlay_cam_entity) {
                if *tf != new_tf {
                    *tf = new_tf;
                }
            }
            let proj_changed = need_new_ring
                || (cfg.hfov - prev_hfov).abs() > 1e-6
                || (cfg.near_clip - prev_near).abs() > 1e-6
                || (cfg.far_clip - prev_far).abs() > 1e-6
                || cfg.is_orthographic != prev_ortho;
            let vis_changed = cfg.visibility_mask != prev_vis;
            if proj_changed || vis_changed {
                let new_proj = proj_changed.then(|| {
                    make_camera_projection(
                        w,
                        h,
                        cfg.hfov,
                        cfg.near_clip,
                        cfg.far_clip,
                        cfg.is_orthographic,
                    )
                });
                if let Ok((_, mut proj, mut layers)) = cam_q.get_mut(vp.cam_entity) {
                    if let Some(ref np) = new_proj {
                        *proj = np.clone();
                    }
                    if vis_changed {
                        *layers = visibility_mask_to_render_layers(cfg.visibility_mask);
                    }
                }
                if let Ok((_, mut oproj, mut olayers)) = cam_q.get_mut(vp.overlay_cam_entity) {
                    if let Some(np) = new_proj {
                        *oproj = np;
                    }
                    if vis_changed {
                        *olayers = viewport_overlay_render_layers(cfg.visibility_mask);
                    }
                }
            }
            if exp_override != prev_exp || tm_override != prev_tm {
                let mut ec = commands.entity(vp.cam_entity);
                apply_v2_camera_quality(&mut ec, quality, Some(gi), true, false, exp_override, tm_override.as_deref(), false);
            }
        } else {
            let shm_name = make_client_shm_viewport_name(
                &self.cfg.session,
                cfg.client_id,
                cfg.camera_id,
                next_gen,
            );
            let mut writer = ShmViewportWriter::new();
            if !writer.create(&shm_name, w, h, pix_fmt, next_gen) {
                rep.error_message = format!("Failed to create SHM ring: {shm_name}");
                let _ = reply_tx.send(vec![encode_viewport_config_reply(&rep)]);
                return;
            }
            let color_image = create_rgba_render_image(images, w, h);
            let proj = make_camera_projection(
                w,
                h,
                cfg.hfov,
                cfg.near_clip,
                cfg.far_clip,
                cfg.is_orthographic,
            );
            // Reserve 2 consecutive orders: `order` for main PBR viewport, `order + 1` for
            // its paired Layer-32/33 X-ray overlay pass rendering onto the same `color_image`.
            let order = self.next_cam_order;
            self.next_cam_order -= 2;
            let cam_tf = gz_pose_to_bevy_camera_transform(&cfg.camera_pose);

            let mut ec = commands.spawn((
                V2ViewportCamera {
                    client_id: cfg.client_id,
                    camera_id: cfg.camera_id,
                },
                Camera3d::default(),
                bevy::light::cluster::ClusterConfig::Single,
                ScreenSpaceTransmission {
                    steps: 1,
                    quality: ScreenSpaceTransmissionQuality::High,
                },
                Camera {
                    order,
                    is_active: cfg.active,
                    ..default()
                },
                RenderTarget::Image(ImageRenderTarget::from(color_image.clone())),
                proj.clone(),
                cam_tf,
                visibility_mask_to_render_layers(cfg.visibility_mask),
            ));
            apply_v2_camera_quality(&mut ec, quality, Some(gi), true, false, exp_override, tm_override.as_deref(), false);
            let cam_entity = ec.id();

            // Paired Layer-32/33 X-ray overlay camera (0 GPU overhead when inactive / no X-ray visuals!)
            let overlay_cam_entity = commands
                .spawn((
                    V2ViewportOverlayCamera {
                        client_id: cfg.client_id,
                        camera_id: cfg.camera_id,
                    },
                    Camera3d::default(),
                    bevy::light::cluster::ClusterConfig::Single,
                    Camera {
                        order: order + 1,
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
                    RenderTarget::Image(ImageRenderTarget::from(color_image.clone())),
                    proj,
                    cam_tf,
                    viewport_overlay_render_layers(cfg.visibility_mask),
                ))
                .id();
            quality.dirty = true;

            let notify_pub = self.transport.as_ref().and_then(|tr| {
                tr.declare_publisher_ex(
                    &topics::viewport_notify_pub(&self.cfg.session, cfg.camera_id),
                    false,
                )
                .map(Arc::new)
            });

            if self.cfg.verbose {
                info!(
                    "[bevy-v2] Created SHM viewport ring '{}' {}x{} gen={} (client={}, cam={})",
                    writer.shm_name(),
                    w,
                    h,
                    next_gen,
                    cfg.client_id,
                    cfg.camera_id
                );
            }

            let mut cfg_norm = cfg.clone();
            cfg_norm.width = w;
            cfg_norm.height = h;
            self.viewports.insert(
                key,
                ViewportState {
                    client_id: cfg.client_id,
                    camera_id: cfg.camera_id,
                    namespace_prefix: ns_prefix,
                    cam_entity,
                    overlay_cam_entity,
                    color_image,
                    shm_writer: Arc::new(Mutex::new(writer)),
                    notify_pub,
                    generation: next_gen,
                    frame_id: Arc::new(AtomicU64::new(0)),
                    width: w,
                    height: h,
                    pixel_format: pix_fmt,
                    config: cfg_norm,
                    active: cfg.active,
                    exposure_override: exp_override,
                    tonemapper_override: tm_override,
                    synced_quality_ver: self.quality_sync_ver,
                    last_rendered_frame_count: None,
                    fps_state: Arc::new(Mutex::new(ViewportFpsState::default())),
                    pending_config_reply: None,
                },
            );
        }

        let vp = self.viewports.get_mut(&key).unwrap();
        let actual_shm_name = vp
            .shm_writer
            .lock()
            .map(|w| w.shm_name().to_string())
            .unwrap_or_default();

        let ok_reply = ViewportConfigReply {
            ok: 1,
            camera_id: vp.camera_id,
            generation: vp.generation,
            width: vp.width,
            height: vp.height,
            pixel_format: vp.pixel_format as u32,
            active_transport: TRANSPORT_SHM,
            shm_name: actual_shm_name,
            error_message: String::new(),
        };

        if vp.active {
            // Hold reply until RenderApp renders & writes the first frame into the new SHM ring!
            if let Some((old_tx, old_rep)) = vp.pending_config_reply.replace((reply_tx, ok_reply)) {
                let _ = old_tx.send(vec![encode_viewport_config_reply(&old_rep)]);
            }
        } else {
            let _ = reply_tx.send(vec![encode_viewport_config_reply(&ok_reply)]);
        }
    }

    pub(crate) fn snapshot_renderer_settings(
        &self,
        quality: &QualityState,
        gi: &GiBakeState,
    ) -> RendererSettings {
        let mut enabled: u32 = 0;
        if (quality.flags & QUALITY_IBL) != 0
            && quality.env_map_override != EnvMapOverride::Disabled
        {
            enabled |= FEATURE_IBL;
        }
        let ssao_on = (quality.flags & QUALITY_SSAO) != 0;
        if ssao_on {
            enabled |= FEATURE_SSAO;
        }
        if (quality.flags & QUALITY_BLOOM) != 0 {
            enabled |= FEATURE_BLOOM;
        }
        if (quality.flags & QUALITY_AGX) != 0 {
            enabled |= FEATURE_AGX;
        }
        if (quality.flags & QUALITY_SHADOWS) != 0 {
            enabled |= FEATURE_SHADOWS;
        }
        if (quality.flags & QUALITY_MSAA) != 0 && !ssao_on {
            enabled |= FEATURE_MSAA;
        }
        if gi.enabled {
            enabled |= FEATURE_GI;
        }
        #[cfg(not(target_arch = "wasm32"))]
        let (supported_features, backend_name) = (FEATURE_ALL_BEVY, "Bevy 0.20".to_string());
        #[cfg(target_arch = "wasm32")]
        let (supported_features, backend_name) = (
            FEATURE_ALL_BEVY,
            "Bevy 0.20 WebGPU".to_string(),
        );
        RendererSettings {
            quality_tier: quality.tier.to_wire_code() as u8,
            enabled_features: enabled,
            supported_features,
            exposure_ev: quality.exposure_ev,
            ibl_intensity: quality
                .ibl_intensity_override
                .unwrap_or(quality.env_map_intensity),
            backend_name,
        }
    }

    pub(crate) fn apply_renderer_settings_req(
        &mut self,
        req: &RendererSettingsRequest,
        quality: &mut QualityState,
        gi: &mut GiBakeState,
        images: &mut Assets<Image>,
    ) -> RendererSettingsReply {
        let mut ok = 1u8;
        let mut error = String::new();

        match req.op {
            RENDERER_OP_GET => {}
            RENDERER_OP_SET_TIER => {
                let prev_ibl = (quality.flags & QUALITY_IBL) != 0;
                let new_tier = QualityTier::from_wire_code(req.quality_tier as u32);
                quality.tier = new_tier;
                quality.flags = new_tier.default_flags();
                gi.enabled = new_tier.default_gi();
                gi.invalidate();
                quality.dirty = true;
                self.quality_sync_ver = self.quality_sync_ver.wrapping_add(1);
                if (quality.flags & QUALITY_IBL) != 0 && !prev_ibl {
                    self.env_warmup_ticks = self.env_warmup_ticks.max(4);
                }
                info!(
                    "[bevy-v2] Runtime quality tier -> {} (flags=0x{:02x}, GI={})",
                    new_tier.name(),
                    quality.flags,
                    gi.enabled
                );
            }
            RENDERER_OP_SET_FEATURES => {
                let prev_ibl = (quality.flags & QUALITY_IBL) != 0;
                let mask = req.feature_mask;
                let vals = req.feature_values;

                for (feat_bit, q_bit) in [
                    (FEATURE_IBL, QUALITY_IBL),
                    (FEATURE_BLOOM, QUALITY_BLOOM),
                    (FEATURE_AGX, QUALITY_AGX),
                    (FEATURE_SHADOWS, QUALITY_SHADOWS),
                ] {
                    if (mask & feat_bit) != 0 {
                        if (vals & feat_bit) != 0 {
                            quality.flags |= q_bit;
                        } else {
                            quality.flags &= !q_bit;
                        }
                    }
                }

                // SSAO+TAA and 4x MSAA are mutually exclusive in Bevy (SSAO requires Msaa::Off).
                {
                    let ssao_req_on = (mask & FEATURE_SSAO) != 0 && (vals & FEATURE_SSAO) != 0;
                    let ssao_req_off = (mask & FEATURE_SSAO) != 0 && (vals & FEATURE_SSAO) == 0;
                    let msaa_req_on = (mask & FEATURE_MSAA) != 0 && (vals & FEATURE_MSAA) != 0;
                    let msaa_req_off = (mask & FEATURE_MSAA) != 0 && (vals & FEATURE_MSAA) == 0;
                    if ssao_req_on {
                        quality.flags |= QUALITY_SSAO;
                        quality.flags &= !QUALITY_MSAA;
                    } else {
                        if ssao_req_off {
                            quality.flags &= !QUALITY_SSAO;
                        }
                        if msaa_req_on {
                            quality.flags |= QUALITY_MSAA;
                            quality.flags &= !QUALITY_SSAO;
                        } else if msaa_req_off {
                            quality.flags &= !QUALITY_MSAA;
                        }
                    }
                }

                if (mask & FEATURE_GI) != 0 {
                    gi.enabled = (vals & FEATURE_GI) != 0;
                }

                if req.has_exposure_ev != 0 && req.exposure_ev.is_finite() {
                    quality.exposure_ev = req.exposure_ev.clamp(2.0, 18.0);
                    #[cfg(not(target_arch = "wasm32"))]
                    for vp in self.viewports.values_mut() {
                        vp.exposure_override = None;
                    }
                }

                if req.has_ibl_intensity != 0 && req.ibl_intensity.is_finite() {
                    let clamped = req.ibl_intensity.clamp(0.0, 10_000.0);
                    quality.ibl_intensity_override = Some(clamped);
                    quality.env_map_intensity = clamped;
                }

                // If IBL was explicitly turned ON after --env-map none or 0 intensity, ensure a usable probe exists.
                if (mask & FEATURE_IBL) != 0 && (vals & FEATURE_IBL) != 0 {
                    if quality.env_map_override == EnvMapOverride::Disabled {
                        quality.env_map_override = EnvMapOverride::Auto;
                    }
                    if quality.ibl_intensity_override.is_some_and(|v| v <= 1e-4)
                        && req.has_ibl_intensity == 0
                    {
                        let restored = self.scene_default_ibl_intensity.unwrap_or(350.0);
                        quality.ibl_intensity_override = None;
                        quality.env_map_intensity = restored;
                    }
                    if quality.env_map_cubemap.is_none() {
                        let studio = crate::env_map::synthesize_studio_environment(
                            [0.4, 0.4, 0.4, 1.0],
                            [0.2, 0.2, 0.2, 1.0],
                            128,
                        );
                        quality.env_map_cubemap = Some(images.add(studio));
                        quality.env_map_is_default = true;
                        quality.env_map_dirty = true;
                    }
                }

                if (quality.flags & QUALITY_IBL) != 0 && !prev_ibl {
                    self.env_warmup_ticks = self.env_warmup_ticks.max(4);
                }
                if (mask & (FEATURE_IBL | FEATURE_GI)) != 0
                    || req.has_exposure_ev != 0
                    || req.has_ibl_intensity != 0
                {
                    gi.invalidate();
                }
                quality.dirty = true;
                self.quality_sync_ver = self.quality_sync_ver.wrapping_add(1);
                if self.cfg.verbose {
                    info!(
                        "[bevy-v2] Runtime features updated: flags=0x{:02x} GI={} ev={:.2} ibl={:.1}",
                        quality.flags,
                        gi.enabled,
                        quality.exposure_ev,
                        quality
                            .ibl_intensity_override
                            .unwrap_or(quality.env_map_intensity)
                    );
                }
            }
            RENDERER_OP_RESET_DEFAULTS => {
                if let Some(defs) = self.initial_defaults.clone() {
                    let prev_ibl = (quality.flags & QUALITY_IBL) != 0;
                    quality.tier = defs.tier;
                    quality.flags = defs.flags;
                    gi.enabled = defs.gi_enabled;
                    quality.exposure_ev = defs.exposure_ev;
                    quality.env_map_override = defs.env_map_override;
                    quality.ibl_intensity_override = defs.ibl_intensity_override;
                    quality.env_map_intensity = defs
                        .ibl_intensity_override
                        .or(self.scene_default_ibl_intensity)
                        .unwrap_or(defs.env_map_intensity);
                    #[cfg(not(target_arch = "wasm32"))]
                    for vp in self.viewports.values_mut() {
                        vp.exposure_override = None;
                    }
                    if (quality.flags & QUALITY_IBL) != 0 && !prev_ibl {
                        self.env_warmup_ticks = self.env_warmup_ticks.max(4);
                    }
                    gi.invalidate();
                    quality.dirty = true;
                    self.quality_sync_ver = self.quality_sync_ver.wrapping_add(1);
                    info!(
                        "[bevy-v2] Reset renderer settings to defaults (tier={}, flags=0x{:02x}, GI={})",
                        quality.tier.name(),
                        quality.flags,
                        gi.enabled
                    );
                }
            }
            other => {
                ok = 0;
                error = format!("Unsupported RendererSettingsOp: {other}");
            }
        }

        RendererSettingsReply {
            ok,
            error,
            current: self.snapshot_renderer_settings(quality, gi),
        }
    }

    fn handle_renderer_settings(
        &mut self,
        data: &[u8],
        quality: &mut QualityState,
        gi: &mut GiBakeState,
        images: &mut Assets<Image>,
    ) -> Vec<u8> {
        let Some(req) = decode_renderer_settings_request(data) else {
            let rep = RendererSettingsReply {
                ok: 0,
                error: "Malformed RendererSettingsRequest".into(),
                current: self.snapshot_renderer_settings(quality, gi),
            };
            return encode_renderer_settings_reply(&rep);
        };
        let rep = self.apply_renderer_settings_req(&req, quality, gi, images);
        encode_renderer_settings_reply(&rep)
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn stats_counts(&self) -> (usize, usize, bool, u64) {
        let mut nodes = 0usize;
        let mut lights = 0usize;
        for ns in self.namespaces.values() {
            nodes += ns.nodes.len();
            lights += ns.lights.len();
        }
        let (ws_connected, deltas_received) = self
            .transport
            .as_ref()
            .map(|tr| {
                (
                    tr.connected.load(Ordering::Relaxed),
                    tr.deltas_received.load(Ordering::Relaxed),
                )
            })
            .unwrap_or((false, 0));
        (nodes, lights, ws_connected, deltas_received)
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn resolve_entity_id_for_visual(&self, visual_id: u64) -> u64 {
        for ns in self.namespaces.values() {
            let mut cur = visual_id;
            for _ in 0..32 {
                let Some(rec) = ns.nodes.get(&cur) else { break };
                if rec.spec.entity_id != 0 {
                    return rec.spec.entity_id;
                }
                if rec.spec.parent_id == 0 {
                    break;
                }
                cur = rec.spec.parent_id;
            }
        }
        0
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn rebuild_and_clone_bvh(
        &mut self,
        geometry_version: u64,
        meshes: &Assets<Mesh>,
        mesh_snaps: &[MeshInstanceSnap],
    ) -> (u64, Option<Arc<V2BvhCache>>) {
        let prev = self.bvh.tlas_version;
        self.bvh.rebuild_tlas_if_needed(geometry_version, meshes, mesh_snaps);
        let cur = self.bvh.tlas_version;
        let cloned = if cur != prev {
            Some(Arc::new(self.bvh.clone()))
        } else {
            None
        };
        (cur, cloned)
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn bvh_snapshot(&self) -> Arc<V2BvhCache> {
        Arc::new(self.bvh.clone())
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn bvh_mut(&mut self) -> &mut V2BvhCache {
        &mut self.bvh
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn has_pending_web_assets(&self) -> bool {
        !self.pending_web_gltf.is_empty()
            || !self.pending_web_meshes.is_empty()
            || !self.pending_web_textures.is_empty()
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn has_pending_sensors(&self) -> bool {
        !self.deferred_sensor_batches.is_empty()
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn has_pending_viewport_work(&self) -> bool {
        self.has_pending_web_assets() || self.env_warmup_ticks > 0
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn world_ambient_background(&self) -> ([f32; 4], [f32; 4]) {
        let amb = if self.has_world_scene_config && self.last_world_scene_config.has_ambient {
            self.last_world_scene_config.ambient
        } else {
            [0.4, 0.4, 0.4, 1.0]
        };
        let bg = if self.has_world_scene_config && self.last_world_scene_config.has_background {
            self.last_world_scene_config.background
        } else {
            [0.2, 0.2, 0.2, 1.0]
        };
        (amb, bg)
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn sensor_stats(&self) -> (usize, u64, u64, bool) {
        let sensor_count: usize = self.namespaces.values().map(|ns| ns.sensors.len()).sum();
        let is_sab = self.transport.as_ref().is_some_and(|tr| tr.is_sab);
        (
            sensor_count,
            self.sensor_frames_rendered.load(Ordering::Relaxed),
            self.last_sensor_batch_seq,
            is_sab,
        )
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn set_web_env_map(
        &mut self,
        url: &str,
        quality: &mut QualityState,
        images: &mut Assets<Image>,
        web_assets: &mut WebAssetQueue,
    ) {
        let trimmed = url.trim();
        let amb_arr = if self.has_world_scene_config && self.last_world_scene_config.has_ambient {
            self.last_world_scene_config.ambient
        } else {
            [0.4, 0.4, 0.4, 1.0]
        };
        let bg_arr = if self.has_world_scene_config && self.last_world_scene_config.has_background {
            self.last_world_scene_config.background
        } else {
            [0.2, 0.2, 0.2, 1.0]
        };

        if trimmed.eq_ignore_ascii_case("none") || trimmed.eq_ignore_ascii_case("off") {
            quality.env_map_override = EnvMapOverride::Disabled;
            quality.env_map_path = None;
            quality.env_map_cubemap = None;
            quality.env_sky_cubemap = None;
            quality.env_sun = None;
            quality.env_sky = None;
            quality.env_map_is_default = false;
        } else if trimmed.is_empty() {
            let key = format!(
                "__default_studio__:{:.3},{:.3},{:.3}|{:.3},{:.3},{:.3}",
                amb_arr[0], amb_arr[1], amb_arr[2], bg_arr[0], bg_arr[1], bg_arr[2]
            );
            let studio = crate::env_map::synthesize_studio_environment(amb_arr, bg_arr, 128);
            quality.env_map_override = EnvMapOverride::Auto;
            quality.env_map_path = Some(key);
            quality.env_map_cubemap = Some(images.add(studio));
            quality.env_sky_cubemap = None;
            quality.env_sun = None;
            quality.env_sky = None;
            quality.env_map_is_default = true;
            if quality.ibl_intensity_override.is_none() {
                quality.env_map_intensity = crate::env_map::default_studio_ibl_intensity(amb_arr);
            }
        } else {
            quality.env_map_override = EnvMapOverride::Path(trimmed.to_string());
            if let Some(cached) = self.web_hdr_cache.get(trimmed).cloned() {
                quality.env_map_cubemap = Some(cached.ibl_cubemap);
                quality.env_sky_cubemap = Some(cached.sky_cubemap);
                quality.env_sun = cached.sun;
                quality.env_sky = Some(cached.sky);
                quality.env_map_path = Some(trimmed.to_string());
                quality.env_map_is_default = false;
            } else {
                // Immediate studio fallback while the new HDRI downloads over HTTP.
                let studio = crate::env_map::synthesize_studio_environment(amb_arr, bg_arr, 128);
                quality.env_map_cubemap = Some(images.add(studio));
                quality.env_sky_cubemap = None;
                quality.env_sun = None;
                quality.env_sky = None;
                quality.env_map_path = Some(trimmed.to_string());
                quality.env_map_is_default = true;
                web_assets.request_hdr_bytes(trimmed, false);
            }
            if let Some(inten) = quality.ibl_intensity_override {
                quality.env_map_intensity = inten;
            }
        }
        if let Some(ref mut defs) = self.initial_defaults {
            defs.env_map_override = quality.env_map_override.clone();
        }
        quality.env_map_dirty = true;
        quality.dirty = true;
        self.quality_sync_ver = self.quality_sync_ver.wrapping_add(1);
        self.env_warmup_ticks = self.env_warmup_ticks.max(4);
    }

    #[cfg(target_arch = "wasm32")]
    pub(crate) fn reattach_sab_transport(
        &mut self,
        commands: &mut Commands,
        sync: &mut SceneSyncState,
        quality: &mut QualityState,
        web_assets: &mut WebAssetQueue,
    ) {
        let ns_keys: Vec<String> = self.namespaces.keys().cloned().collect();
        for ns in ns_keys {
            self.clear_namespace(&ns, commands);
        }
        self.clients.clear();
        self.authoritative_present = false;
        self.authoritative_client_id = 0;
        self.world_epoch = self.world_epoch.wrapping_add(1).max(1);
        self.world_latest_seq = 0;
        self.deferred_sensor_batches.clear();
        // Drop ephemeral in-memory / blob / virtual-upload asset cache entries so re-uploading
        // custom .zip worlds never reuses stale URLs while static /assets/... stay warm.
        self.web_resolved_gltf_urls.retain(|_, v| {
            !v.starts_with("mem://")
                && !v.starts_with("blob:")
                && !v.starts_with("data:")
                && !v.contains("/__gz_virtual/")
        });
        self.pending_web_gltf.clear();
        self.pending_web_meshes.clear();
        self.pending_web_textures.clear();
        self.mesh_uri_cache.clear();
        self.tex_cache.clear();
        web_assets.clear_ephemeral_cache();
        self.cfg.endpoint = "sab://local".to_string();
        self.transport = V2Transport::open(&self.cfg.session, &self.cfg.endpoint);
        sync.geometry_version = sync.geometry_version.wrapping_add(1);
        quality.dirty = true;
    }

    fn prepare_compute_sensor_job(
        &self,
        item_index: usize,
        spec: &SensorUpsert,
        trig: &SensorTriggerItem,
    ) -> Option<V2ComputeSensorJob> {
        let out_mask = if trig.output_mask != 0 {
            trig.output_mask
        } else {
            spec.output_mask
        };
        let sensor_vis_mask = effective_sensor_visibility_mask(spec.visibility_mask);
        let (origin, bx, by, bz) = gz_pose_to_bevy_basis(&trig.world_pose);
        let started_at = Instant::now();

        match spec.kind {
            SensorKind::GpuRays => {
                let range_min = if spec.range_min > 0.0 {
                    spec.range_min as f32
                } else {
                    (spec.near_clip as f32).max(1e-3)
                };
                let range_max = if spec.range_max > range_min as f64 {
                    spec.range_max as f32
                } else {
                    (spec.far_clip as f32).max(range_min + 0.1)
                };

                let (params, rt_entries, out_w, out_h) =
                    if spec.has_ray_table && spec.ray_table.ray_count > 0 {
                        let rc = spec.ray_table.ray_count;
                        let mut entries = Vec::with_capacity(rc as usize);
                        let has_origins = spec.ray_table.ray_origins.len() >= (rc as usize) * 3;
                        let has_times =
                            spec.ray_table.ray_time_offsets_ns.len() >= rc as usize;
                        for idx in 0..(rc as usize) {
                            let dir_local = if idx * 3 + 2 < spec.ray_table.ray_dirs.len() {
                                [
                                    spec.ray_table.ray_dirs[idx * 3],
                                    spec.ray_table.ray_dirs[idx * 3 + 1],
                                    spec.ray_table.ray_dirs[idx * 3 + 2],
                                ]
                            } else {
                                [1.0, 0.0, 0.0]
                            };
                            let origin_local = if has_origins {
                                [
                                    spec.ray_table.ray_origins[idx * 3],
                                    spec.ray_table.ray_origins[idx * 3 + 1],
                                    spec.ray_table.ray_origins[idx * 3 + 2],
                                ]
                            } else {
                                [0.0, 0.0, 0.0]
                            };
                            let time_offset_s = if has_times {
                                (spec.ray_table.ray_time_offsets_ns[idx] as f64 * 1e-9) as f32
                            } else {
                                0.0
                            };
                            entries.push(V2RayTableEntry {
                                origin_local,
                                time_offset_s,
                                dir_local,
                                _pad: 0.0,
                            });
                        }
                        let (ow, oh) = if spec.h_count > 0
                            && spec.v_count > 0
                            && spec.h_count.saturating_mul(spec.v_count) == rc
                        {
                            (spec.h_count, spec.v_count)
                        } else {
                            (rc, 1)
                        };
                        let p = V2TraceParams {
                            origin: origin.to_array(),
                            range_min,
                            basis_x: bx.to_array(),
                            range_max,
                            basis_y: by.to_array(),
                            h_min: 0.0,
                            basis_z: bz.to_array(),
                            h_step: 0.0,
                            width: ow,
                            height: oh,
                            v_min: 0.0,
                            v_step: 0.0,
                            tlas_node_count: self.bvh.tlas_nodes.len() as u32,
                            ray_count: rc,
                            mode: 1,
                            visibility_mask: sensor_vis_mask,
                            tan_half_h: 0.0,
                            tan_half_v: 0.0,
                            ambient_temp: 0.0,
                            seg_type: 0,
                            seg_bg_label: 0,
                            ambient_temp_range: 0.0,
                            heat_source_temp_range: 0.0,
                            _pad_extra: 0,
                        };
                        (p, entries, ow, oh)
                    } else {
                        let hc = if spec.h_count > 0 {
                            spec.h_count
                        } else {
                            spec.width.max(1)
                        };
                        let vc = if spec.v_count > 0 {
                            spec.v_count
                        } else {
                            spec.height.max(1)
                        };
                        let h_step = if hc > 1 {
                            ((spec.h_angle_max - spec.h_angle_min) / (hc - 1) as f64) as f32
                        } else {
                            0.0
                        };
                        let v_step = if vc > 1 {
                            ((spec.v_angle_max - spec.v_angle_min) / (vc - 1) as f64) as f32
                        } else {
                            0.0
                        };
                        let p = V2TraceParams {
                            origin: origin.to_array(),
                            range_min,
                            basis_x: bx.to_array(),
                            range_max,
                            basis_y: by.to_array(),
                            h_min: spec.h_angle_min as f32,
                            basis_z: bz.to_array(),
                            h_step,
                            width: hc,
                            height: vc,
                            v_min: spec.v_angle_min as f32,
                            v_step,
                            tlas_node_count: self.bvh.tlas_nodes.len() as u32,
                            ray_count: hc * vc,
                            mode: 0,
                            visibility_mask: sensor_vis_mask,
                            tan_half_h: 0.0,
                            tan_half_v: 0.0,
                            ambient_temp: 0.0,
                            seg_type: 0,
                            seg_bg_label: 0,
                            ambient_temp_range: 0.0,
                            heat_source_temp_range: 0.0,
                            _pad_extra: 0,
                        };
                        (p, Vec::new(), hc, vc)
                    };

                Some(V2ComputeSensorJob {
                    item_index,
                    sensor_id: spec.sensor_id,
                    kind: spec.kind,
                    width: out_w,
                    height: out_h,
                    pixel_format: PF_FLOAT32_RGB,
                    params,
                    ray_table: rt_entries,
                    want_intensity: out_mask == 0 || (out_mask & SENSOR_OUT_INTENSITY) != 0,
                    want_return_index: (out_mask & SENSOR_OUT_RETURN_INDEX) != 0
                        || (spec.has_ray_table && spec.ray_table.max_returns > 1),
                    want_semantic_id: (out_mask & SENSOR_OUT_SEMANTIC_ID) != 0,
                    want_seg_rgb: false,
                    seg_bg_label: 0,
                    seg_bg_color: [0, 0, 0],
                    thermal_has_clamp: false,
                    thermal_min: 0.0,
                    thermal_max: 0.0,
                    thermal_resolution: 0.01,
                    force_cpu_trace: false,
                    bbox_kind: BoundingBoxKind::Visible2D,
                    bbox_pose: Pose3d::default(),
                    bbox_near: 0.05,
                    bbox_far: 100.0,
                    bbox_instances: None,
                    started_at,
                })
            }
            SensorKind::ThermalCamera => {
                let w = if trig.width > 0 { trig.width } else { spec.width }.max(1);
                let h = if trig.height > 0 { trig.height } else { spec.height }.max(1);
                let hfov = (spec.hfov as f32).clamp(0.05, 3.10);
                let aspect = find_prop(&spec.properties, props::ASPECT_RATIO)
                    .and_then(|kv| kv.as_f64())
                    .filter(|&a| a.is_finite() && a > 0.01 && a < 100.0)
                    .map(|a| a as f32)
                    .unwrap_or((w as f32) / (h as f32));
                let tan_half_h = (hfov * 0.5).tan();
                let tan_half_v = tan_half_h / aspect;
                let near_c = if spec.near_clip > 0.0 {
                    spec.near_clip as f32
                } else {
                    0.05
                };
                let far_c = if spec.far_clip > near_c as f64 {
                    spec.far_clip as f32
                } else {
                    200.0
                };
                let amb_t = if spec.ambient_temp > 0.0 {
                    spec.ambient_temp
                } else {
                    295.0
                };
                let amb_range = find_prop(&spec.properties, props::THERMAL_AMBIENT_RANGE)
                    .and_then(|kv| kv.as_f32())
                    .filter(|v| v.is_finite() && *v >= 0.0)
                    .unwrap_or(0.0);
                let heat_range = find_prop(&spec.properties, props::THERMAL_HEAT_SOURCE_RANGE)
                    .and_then(|kv| kv.as_f32())
                    .filter(|v| v.is_finite() && *v >= 0.0)
                    .unwrap_or(0.0);
                let resolution = if spec.thermal_resolution > 1e-6 {
                    spec.thermal_resolution
                } else {
                    0.01
                };
                let pixel_format = if spec.pixel_format == PF_L8 {
                    PF_L8
                } else {
                    PF_L16
                };
                let force_cpu_trace = self.bvh.has_thermal_map_for_mask(sensor_vis_mask);
                let params = V2TraceParams {
                    origin: origin.to_array(),
                    range_min: near_c,
                    basis_x: bx.to_array(),
                    range_max: far_c,
                    basis_y: by.to_array(),
                    h_min: 0.0,
                    basis_z: bz.to_array(),
                    h_step: 0.0,
                    width: w,
                    height: h,
                    v_min: 0.0,
                    v_step: 0.0,
                    tlas_node_count: self.bvh.tlas_nodes.len() as u32,
                    ray_count: w * h,
                    mode: 2,
                    visibility_mask: sensor_vis_mask,
                    tan_half_h,
                    tan_half_v,
                    ambient_temp: amb_t,
                    seg_type: 0,
                    seg_bg_label: 0,
                    ambient_temp_range: amb_range,
                    heat_source_temp_range: heat_range,
                    _pad_extra: 0,
                };
                Some(V2ComputeSensorJob {
                    item_index,
                    sensor_id: spec.sensor_id,
                    kind: spec.kind,
                    width: w,
                    height: h,
                    pixel_format,
                    params,
                    ray_table: Vec::new(),
                    want_intensity: false,
                    want_return_index: false,
                    want_semantic_id: false,
                    want_seg_rgb: false,
                    seg_bg_label: 0,
                    seg_bg_color: [0, 0, 0],
                    thermal_has_clamp: spec.thermal_max_temp > spec.thermal_min_temp
                        && spec.thermal_max_temp > 0.0,
                    thermal_min: spec.thermal_min_temp,
                    thermal_max: spec.thermal_max_temp,
                    thermal_resolution: resolution,
                    force_cpu_trace,
                    bbox_kind: BoundingBoxKind::Visible2D,
                    bbox_pose: Pose3d::default(),
                    bbox_near: near_c,
                    bbox_far: far_c,
                    bbox_instances: None,
                    started_at,
                })
            }
            SensorKind::SegmentationCamera => {
                let w = if trig.width > 0 { trig.width } else { spec.width }.max(1);
                let h = if trig.height > 0 { trig.height } else { spec.height }.max(1);
                let hfov = (spec.hfov as f32).clamp(0.05, 3.10);
                let aspect = find_prop(&spec.properties, props::ASPECT_RATIO)
                    .and_then(|kv| kv.as_f64())
                    .filter(|&a| a.is_finite() && a > 0.01 && a < 100.0)
                    .map(|a| a as f32)
                    .unwrap_or((w as f32) / (h as f32));
                let tan_half_h = (hfov * 0.5).tan();
                let tan_half_v = tan_half_h / aspect;
                let near_c = if spec.near_clip > 0.0 {
                    spec.near_clip as f32
                } else {
                    0.05
                };
                let far_c = if spec.far_clip > near_c as f64 {
                    spec.far_clip as f32
                } else {
                    200.0
                };
                let seg_bg_label = find_prop(&spec.properties, props::SEG_BACKGROUND_LABEL)
                    .and_then(|kv| kv.as_i64())
                    .map(|v| (v.clamp(0, 255)) as u32)
                    .unwrap_or(0);
                let seg_bg_color = find_prop(&spec.properties, props::SEG_BACKGROUND_COLOR)
                    .and_then(|kv| kv.as_vec4())
                    .map(|c| {
                        [
                            (c[0].clamp(0.0, 1.0) * 255.0).round() as u8,
                            (c[1].clamp(0.0, 1.0) * 255.0).round() as u8,
                            (c[2].clamp(0.0, 1.0) * 255.0).round() as u8,
                        ]
                    })
                    .unwrap_or([0, 0, 0]);
                let prop_colored = find_prop(&spec.properties, props::SEG_COLORED_MAP)
                    .and_then(|kv| kv.as_bool())
                    .unwrap_or(false);
                let params = V2TraceParams {
                    origin: origin.to_array(),
                    range_min: near_c,
                    basis_x: bx.to_array(),
                    range_max: far_c,
                    basis_y: by.to_array(),
                    h_min: 0.0,
                    basis_z: bz.to_array(),
                    h_step: 0.0,
                    width: w,
                    height: h,
                    v_min: 0.0,
                    v_step: 0.0,
                    tlas_node_count: self.bvh.tlas_nodes.len() as u32,
                    ray_count: w * h,
                    mode: 2,
                    visibility_mask: sensor_vis_mask,
                    tan_half_h,
                    tan_half_v,
                    ambient_temp: 0.0,
                    seg_type: spec.segmentation_type as u32,
                    seg_bg_label,
                    ambient_temp_range: 0.0,
                    heat_source_temp_range: 0.0,
                    _pad_extra: 0,
                };
                Some(V2ComputeSensorJob {
                    item_index,
                    sensor_id: spec.sensor_id,
                    kind: spec.kind,
                    width: w,
                    height: h,
                    pixel_format: PF_R8G8B8,
                    params,
                    ray_table: Vec::new(),
                    want_intensity: false,
                    want_return_index: false,
                    want_semantic_id: out_mask == 0 || (out_mask & SENSOR_OUT_SEMANTIC_ID) != 0,
                    want_seg_rgb: (out_mask & SENSOR_OUT_RGB) != 0 || prop_colored,
                    seg_bg_label,
                    seg_bg_color,
                    thermal_has_clamp: false,
                    thermal_min: 0.0,
                    thermal_max: 0.0,
                    thermal_resolution: 0.01,
                    force_cpu_trace: false,
                    bbox_kind: BoundingBoxKind::Visible2D,
                    bbox_pose: Pose3d::default(),
                    bbox_near: near_c,
                    bbox_far: far_c,
                    bbox_instances: None,
                    started_at,
                })
            }
            SensorKind::BoundingBoxCamera => {
                let w = if trig.width > 0 { trig.width } else { spec.width }.max(1);
                let h = if trig.height > 0 { trig.height } else { spec.height }.max(1);
                let hfov = (spec.hfov as f32).clamp(0.05, 3.10);
                let aspect = find_prop(&spec.properties, props::ASPECT_RATIO)
                    .and_then(|kv| kv.as_f64())
                    .filter(|&a| a.is_finite() && a > 0.01 && a < 100.0)
                    .map(|a| a as f32)
                    .unwrap_or((w as f32) / (h as f32));
                let tan_half_h = (hfov * 0.5).tan();
                let tan_half_v = tan_half_h / aspect;
                let near_c = if spec.near_clip > 0.0 {
                    spec.near_clip as f32
                } else {
                    0.05
                };
                let far_c = if spec.far_clip > near_c as f64 {
                    spec.far_clip as f32
                } else {
                    200.0
                };
                let bbox_kind = find_prop(&spec.properties, props::BBOX_TYPE)
                    .and_then(|kv| kv.as_i64())
                    .map(BoundingBoxKind::from_i64)
                    .unwrap_or(BoundingBoxKind::Visible2D);

                // Collect labeled BVH instances + their top-level model world rotation in Bevy space
                // so `Full2D` and `Box3D` merge multi-link models cleanly without needing V2ServerState.
                let r_gz_to_bevy = Quat::from_rotation_x(-FRAC_PI_2);
                let mut rot_cache: HashMap<u64, Quat> = HashMap::new();
                let mut bbox_insts: Vec<BBoxInstanceSnap> = Vec::new();
                for inst in &self.bvh.tlas_cpu_instances {
                    if inst.semantic_label == 0 || (inst.visibility_mask & sensor_vis_mask) == 0 {
                        continue;
                    }
                    let top_id = if inst.top_level_node_id != 0 {
                        inst.top_level_node_id
                    } else {
                        inst.visual_id
                    };
                    let group_world_rot = *rot_cache.entry(top_id).or_insert_with(|| {
                        let found_rot = self
                            .namespaces
                            .get("world")
                            .filter(|ns| ns.nodes.contains_key(&top_id))
                            .map(|_| self.compute_world_pose_gz("world", top_id).1)
                            .or_else(|| {
                                self.namespaces.iter().find_map(|(ns_name, ns)| {
                                    ns.nodes
                                        .contains_key(&top_id)
                                        .then(|| self.compute_world_pose_gz(ns_name, top_id).1)
                                })
                            });
                        if let Some(q_gz) = found_rot {
                            (r_gz_to_bevy * q_gz).normalize()
                        } else if inst.world_mat.determinant() > 1e-12 {
                            inst.world_mat.to_scale_rotation_translation().1.normalize()
                        } else {
                            r_gz_to_bevy
                        }
                    });
                    bbox_insts.push(BBoxInstanceSnap {
                        top_level_node_id: top_id,
                        instance_id: inst.instance_id,
                        label: inst.semantic_label,
                        world_mat: inst.world_mat,
                        local_min: inst.local_min,
                        local_max: inst.local_max,
                        group_world_rot,
                    });
                }

                // Run panoptic pinhole raytrace (mode=2, seg_type=1) for pixel-exact visibility/occlusion!
                let params = V2TraceParams {
                    origin: origin.to_array(),
                    range_min: near_c,
                    basis_x: bx.to_array(),
                    range_max: far_c,
                    basis_y: by.to_array(),
                    h_min: 0.0,
                    basis_z: bz.to_array(),
                    h_step: 0.0,
                    width: w,
                    height: h,
                    v_min: 0.0,
                    v_step: 0.0,
                    tlas_node_count: self.bvh.tlas_nodes.len() as u32,
                    ray_count: w * h,
                    mode: 2,
                    visibility_mask: sensor_vis_mask,
                    tan_half_h,
                    tan_half_v,
                    ambient_temp: 0.0,
                    seg_type: 1,
                    seg_bg_label: 0,
                    ambient_temp_range: 0.0,
                    heat_source_temp_range: 0.0,
                    _pad_extra: 0,
                };
                Some(V2ComputeSensorJob {
                    item_index,
                    sensor_id: spec.sensor_id,
                    kind: spec.kind,
                    width: w,
                    height: h,
                    pixel_format: PF_UNKNOWN,
                    params,
                    ray_table: Vec::new(),
                    want_intensity: false,
                    want_return_index: false,
                    want_semantic_id: false,
                    want_seg_rgb: false,
                    seg_bg_label: 0,
                    seg_bg_color: [0, 0, 0],
                    thermal_has_clamp: false,
                    thermal_min: 0.0,
                    thermal_max: 0.0,
                    thermal_resolution: 0.01,
                    force_cpu_trace: false,
                    bbox_kind,
                    bbox_pose: trig.world_pose,
                    bbox_near: near_c,
                    bbox_far: far_c,
                    bbox_instances: Some(Arc::new(bbox_insts)),
                    started_at,
                })
            }
            _ => None,
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn execute_compute_job(
        &mut self,
        job: &V2ComputeSensorJob,
        gpu_handles: &V2SharedGpuHandles,
        pools: &Arc<Mutex<SensorPoolManager>>,
    ) -> SensorResultItem {
        let hits = if !job.force_cpu_trace {
            if let Some((dev, queue)) = gpu_handles.0.get() {
                if let Ok(mut rt) = self.rt_gpu.lock() {
                    rt.execute_raytrace(dev, queue, &self.bvh, &job.params, &job.ray_table)
                } else {
                    self.bvh.trace_rays_cpu(&job.params, &job.ray_table)
                }
            } else {
                self.bvh.trace_rays_cpu(&job.params, &job.ray_table)
            }
        } else {
            self.bvh.trace_rays_cpu(&job.params, &job.ray_table)
        };
        hits_to_sensor_result_item(job, &hits, Some(pools))
    }
}

/// Compute `Visible2D`, `Full2D`, or `Box3D` bounding boxes (`#454` spec) from a panoptic
/// pinhole raytrace (`hits`) and the labeled `BBoxInstanceSnap` list.
fn compute_bounding_boxes(job: &V2ComputeSensorJob, hits: &[V2RayHitOut]) -> Vec<BoundingBoxResult> {
    let w = job.width.max(1);
    let h = job.height.max(1);
    let total_px = (w as usize) * (h as usize);
    let n = hits.len().min(total_px);

    // 1. Pixel-exact visibility + visible 2D pixel extents grouped by `instance_id` (top_level_node_id)
    // Tuple: (label, min_x, min_y, max_x, max_y)
    let mut vis_map: HashMap<u32, (u32, u32, u32, u32, u32)> = HashMap::new();
    for (idx, hit) in hits.iter().take(n).enumerate() {
        if !hit.distance.is_finite() {
            continue;
        }
        let sem = hit.semantic_id;
        let inst_id = sem & 0xFFFF;
        let label = (sem >> 16) & 0xFF;
        if inst_id == 0 || label == 0 {
            continue;
        }
        let px = (idx as u32) % w;
        let py = (idx as u32) / w;
        vis_map
            .entry(inst_id)
            .and_modify(|e| {
                e.1 = e.1.min(px);
                e.2 = e.2.min(py);
                e.3 = e.3.max(px);
                e.4 = e.4.max(py);
            })
            .or_insert((label, px, py, px, py));
    }
    if vis_map.is_empty() {
        return Vec::new();
    }

    let mut vis_ids: Vec<u32> = vis_map.keys().copied().collect();
    vis_ids.sort_unstable();

    match job.bbox_kind {
        BoundingBoxKind::Visible2D => {
            let mut out = Vec::with_capacity(vis_ids.len());
            for id in vis_ids {
                let (label, min_x, min_y, max_x, max_y) = vis_map[&id];
                let bw = (max_x - min_x) as f32;
                let bh = (max_y - min_y) as f32;
                out.push(BoundingBoxResult {
                    label,
                    center: [min_x as f32 + bw * 0.5, min_y as f32 + bh * 0.5, 0.0],
                    size: [bw, bh, 0.0],
                    orientation: [0.0, 0.0, 0.0, 1.0],
                });
            }
            out
        }
        BoundingBoxKind::Full2D => {
            let cam_tf = gz_pose_to_bevy_camera_transform(&job.bbox_pose);
            let view_mat = cam_tf.to_matrix().inverse();
            let near = job.bbox_near.max(1e-3);
            let tan_hh = job.params.tan_half_h.max(1e-4);
            let tan_hv = job.params.tan_half_v.max(1e-4);
            let wf = w as f32;
            let hf = h as f32;
            const EDGES: [(usize, usize); 12] = [
                (0, 1), (2, 3), (4, 5), (6, 7),
                (0, 2), (1, 3), (4, 6), (5, 7),
                (0, 4), (1, 5), (2, 6), (3, 7),
            ];

            let mut grouped: HashMap<u32, Vec<&BBoxInstanceSnap>> = HashMap::new();
            if let Some(ref insts) = job.bbox_instances {
                for inst in insts.iter() {
                    if vis_map.contains_key(&inst.instance_id) {
                        grouped.entry(inst.instance_id).or_default().push(inst);
                    }
                }
            }

            let mut out = Vec::with_capacity(vis_ids.len());
            for id in vis_ids {
                let (label, vmin_x, vmin_y, vmax_x, vmax_y) = vis_map[&id];
                let mut min_x = vmin_x as f32;
                let mut min_y = vmin_y as f32;
                let mut max_x = vmax_x as f32;
                let mut max_y = vmax_y as f32;
                let mut project_pt = |p: Vec3| {
                    let d = (-p.z).max(1e-5);
                    let ndc_x = (p.x / d) / tan_hh;
                    let ndc_y = (p.y / d) / tan_hv;
                    let sx = ((ndc_x + 1.0) * 0.5 * wf).clamp(0.0, (w - 1) as f32);
                    let sy = ((1.0 - ndc_y) * 0.5 * hf).clamp(0.0, (h - 1) as f32);
                    min_x = min_x.min(sx);
                    max_x = max_x.max(sx);
                    min_y = min_y.min(sy);
                    max_y = max_y.max(sy);
                };
                if let Some(insts) = grouped.get(&id) {
                    for inst in insts {
                        let mut vc = [Vec3::ZERO; 8];
                        for bits in 0..8usize {
                            let lx = if (bits & 1) != 0 { inst.local_max.x } else { inst.local_min.x };
                            let ly = if (bits & 2) != 0 { inst.local_max.y } else { inst.local_min.y };
                            let lz = if (bits & 4) != 0 { inst.local_max.z } else { inst.local_min.z };
                            let wp = inst.world_mat.transform_point3(Vec3::new(lx, ly, lz));
                            vc[bits] = view_mat.transform_point3(wp);
                        }
                        for p in &vc {
                            if p.z <= -near {
                                project_pt(*p);
                            }
                        }
                        for &(a_i, b_i) in &EDGES {
                            let a = vc[a_i];
                            let b = vc[b_i];
                            let a_in = a.z <= -near;
                            let b_in = b.z <= -near;
                            if a_in != b_in {
                                let denom = b.z - a.z;
                                if denom.abs() > 1e-6 {
                                    let t = ((-near) - a.z) / denom;
                                    project_pt(a + (b - a) * t);
                                }
                            }
                        }
                    }
                }
                let bw = (max_x - min_x).max(0.0);
                let bh = (max_y - min_y).max(0.0);
                out.push(BoundingBoxResult {
                    label,
                    center: [min_x + bw * 0.5, min_y + bh * 0.5, 0.0],
                    size: [bw, bh, 0.0],
                    orientation: [0.0, 0.0, 0.0, 1.0],
                });
            }
            out
        }
        BoundingBoxKind::Box3D => {
            let cam_tf = gz_pose_to_bevy_camera_transform(&job.bbox_pose);
            let view_mat = cam_tf.to_matrix().inverse();
            let q_view = cam_tf.rotation.inverse();

            let mut grouped: HashMap<u32, Vec<&BBoxInstanceSnap>> = HashMap::new();
            if let Some(ref insts) = job.bbox_instances {
                for inst in insts.iter() {
                    if vis_map.contains_key(&inst.instance_id) {
                        grouped.entry(inst.instance_id).or_default().push(inst);
                    }
                }
            }

            let mut out = Vec::with_capacity(vis_ids.len());
            for id in vis_ids {
                let label = vis_map[&id].0;
                let Some(insts) = grouped.get(&id) else {
                    continue;
                };
                if insts.is_empty() {
                    continue;
                }
                let q_body_bevy = insts[0].group_world_rot.normalize();
                let inv_body = q_body_bevy.inverse();
                let mut bmin = Vec3::splat(f32::INFINITY);
                let mut bmax = Vec3::splat(f32::NEG_INFINITY);
                for inst in insts {
                    for bits in 0..8usize {
                        let lx = if (bits & 1) != 0 { inst.local_max.x } else { inst.local_min.x };
                        let ly = if (bits & 2) != 0 { inst.local_max.y } else { inst.local_min.y };
                        let lz = if (bits & 4) != 0 { inst.local_max.z } else { inst.local_min.z };
                        let wp = inst.world_mat.transform_point3(Vec3::new(lx, ly, lz));
                        let bp = inv_body * wp;
                        bmin = bmin.min(bp);
                        bmax = bmax.max(bp);
                    }
                }
                if !bmin.is_finite() || !bmax.is_finite() {
                    continue;
                }
                let size = (bmax - bmin).max(Vec3::ZERO);
                let center_world = q_body_bevy * (0.5 * (bmin + bmax));
                let center_view = view_mat.transform_point3(center_world);
                let ori_view = (q_view * q_body_bevy).normalize();
                out.push(BoundingBoxResult {
                    label,
                    center: center_view.to_array(),
                    size: size.to_array(),
                    orientation: [ori_view.x, ori_view.y, ori_view.z, ori_view.w],
                });
            }
            out
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn hits_to_sensor_result_item(
    job: &V2ComputeSensorJob,
    hits: &[V2RayHitOut],
    sensor_pools: Option<&Arc<Mutex<SensorPoolManager>>>,
) -> SensorResultItem {
    let mut res = SensorResultItem {
        sensor_id: job.sensor_id,
        kind: job.kind,
        width: job.width,
        height: job.height,
        ..Default::default()
    };
    let n = hits.len();
    match job.kind {
        SensorKind::GpuRays => {
            res.pixel_format = PF_FLOAT32_RGB;
            res.output_mask |= SENSOR_OUT_DEPTH;
            if job.want_intensity {
                res.output_mask |= SENSOR_OUT_INTENSITY;
            }
            if job.want_return_index {
                res.return_index_data = hits.iter().map(|h| h.return_index as u8).collect();
                res.output_mask |= SENSOR_OUT_RETURN_INDEX;
            }
            if job.want_semantic_id {
                res.output_mask |= SENSOR_OUT_SEMANTIC_ID;
            }

            let depth_len = (n * 4) as u64;
            let int_len = if job.want_intensity { (n * 4) as u64 } else { 0 };
            let sem_len = if job.want_semantic_id { (n * 4) as u64 } else { 0 };
            let depth_off = 0u64;
            let int_off = align_sensor_plane_offset(depth_off + depth_len);
            let sem_off = align_sensor_plane_offset(int_off + int_len);
            let total_needed = sem_off + sem_len;

            let mut wrote_ext = false;
            if total_needed > 0 {
                if let Some(pools_arc) = sensor_pools {
                    if let Ok(mut pools) = pools_arc.lock() {
                        if let Some(writer) = pools.get_or_create(job.sensor_id, total_needed) {
                            if let Some((slot, slot_buf)) = writer.begin_write() {
                                let d_dst = &mut slot_buf[depth_off as usize..(depth_off + depth_len) as usize];
                                for (h, dst) in hits.iter().zip(d_dst.chunks_exact_mut(4)) {
                                    dst.copy_from_slice(&h.distance.to_le_bytes());
                                }
                                if job.want_intensity {
                                    let i_dst = &mut slot_buf[int_off as usize..(int_off + int_len) as usize];
                                    for (h, dst) in hits.iter().zip(i_dst.chunks_exact_mut(4)) {
                                        dst.copy_from_slice(&h.aux.to_le_bytes());
                                    }
                                }
                                if job.want_semantic_id {
                                    let s_dst = &mut slot_buf[sem_off as usize..(sem_off + sem_len) as usize];
                                    for (h, dst) in hits.iter().zip(s_dst.chunks_exact_mut(4)) {
                                        dst.copy_from_slice(&h.semantic_id.to_le_bytes());
                                    }
                                }
                                let seq = writer.end_write(slot, 0);
                                res.depth_buf = writer.make_descriptor(
                                    slot,
                                    seq,
                                    depth_off,
                                    depth_len,
                                    job.width,
                                    job.height,
                                    job.width * 4,
                                    PF_FLOAT32_R,
                                );
                                if job.want_intensity {
                                    res.intensity_buf = writer.make_descriptor(
                                        slot,
                                        seq,
                                        int_off,
                                        int_len,
                                        job.width,
                                        job.height,
                                        job.width * 4,
                                        PF_FLOAT32_R,
                                    );
                                }
                                if job.want_semantic_id {
                                    res.semantic_buf = writer.make_descriptor(
                                        slot,
                                        seq,
                                        sem_off,
                                        sem_len,
                                        job.width,
                                        job.height,
                                        job.width * 4,
                                        PF_UNKNOWN,
                                    );
                                }
                                wrote_ext = true;
                            }
                        }
                    }
                }
            }
            if !wrote_ext {
                res.depth_data = hits.iter().map(|h| h.distance).collect();
                if job.want_intensity {
                    res.intensity_data = hits.iter().map(|h| h.aux).collect();
                }
                if job.want_semantic_id {
                    res.semantic_id_data = hits.iter().map(|h| h.semantic_id).collect();
                }
            }
        }
        SensorKind::ThermalCamera => {
            let is_l8 = job.pixel_format == PF_L8;
            let max_q: f32 = if is_l8 { 255.0 } else { 65535.0 };
            let out_pf = if is_l8 { PF_L8 } else { PF_L16 };
            res.pixel_format = out_pf;
            res.output_mask = SENSOR_OUT_THERMAL;
            let th_len = (n * 2) as u64;
            let mut wrote_ext = false;
            if th_len > 0 {
                if let Some(pools_arc) = sensor_pools {
                    if let Ok(mut pools) = pools_arc.lock() {
                        if let Some(writer) = pools.get_or_create(job.sensor_id, th_len) {
                            if let Some((slot, slot_buf)) = writer.begin_write() {
                                let dst_bytes = &mut slot_buf[0..th_len as usize];
                                for (hit, dst) in hits.iter().zip(dst_bytes.chunks_exact_mut(2)) {
                                    let mut temp = hit.aux;
                                    if job.thermal_has_clamp {
                                        temp = temp.clamp(job.thermal_min, job.thermal_max);
                                    }
                                    let q = (temp / job.thermal_resolution)
                                        .round()
                                        .clamp(0.0, max_q) as u16;
                                    dst.copy_from_slice(&q.to_le_bytes());
                                }
                                let seq = writer.end_write(slot, 0);
                                res.thermal_buf = writer.make_descriptor(
                                    slot,
                                    seq,
                                    0,
                                    th_len,
                                    job.width,
                                    job.height,
                                    job.width * 2,
                                    out_pf,
                                );
                                wrote_ext = true;
                            }
                        }
                    }
                }
            }
            if !wrote_ext {
                res.thermal_data = hits
                    .iter()
                    .map(|hit| {
                        let mut temp = hit.aux;
                        if job.thermal_has_clamp {
                            temp = temp.clamp(job.thermal_min, job.thermal_max);
                        }
                        (temp / job.thermal_resolution).round().clamp(0.0, max_q) as u16
                    })
                    .collect();
            }
        }
        SensorKind::SegmentationCamera => {
            res.pixel_format = PF_R8G8B8;
            if job.want_semantic_id {
                res.output_mask |= SENSOR_OUT_SEMANTIC_ID;
            }
            if job.want_seg_rgb {
                res.output_mask |= SENSOR_OUT_RGB;
            }
            let bg_sem = if job.params.seg_type == 1 {
                (job.seg_bg_label & 0xFF) << 16
            } else {
                job.seg_bg_label & 0xFF
            };
            let color_for = |sem: u32| -> [u8; 3] {
                if sem == bg_sem {
                    job.seg_bg_color
                } else {
                    deterministic_seg_color(sem)
                }
            };
            let rgb_len = if job.want_seg_rgb { (n * 3) as u64 } else { 0 };
            let sem_len = if job.want_semantic_id { (n * 4) as u64 } else { 0 };
            let rgb_off = 0u64;
            let sem_off = if rgb_len > 0 {
                align_sensor_plane_offset(rgb_len)
            } else {
                0
            };
            let total_needed = sem_off + sem_len;

            let mut wrote_ext = false;
            if total_needed > 0 {
                if let Some(pools_arc) = sensor_pools {
                    if let Ok(mut pools) = pools_arc.lock() {
                        if let Some(writer) = pools.get_or_create(job.sensor_id, total_needed) {
                            if let Some((slot, slot_buf)) = writer.begin_write() {
                                if job.want_seg_rgb {
                                    let dst_rgb = &mut slot_buf[0..rgb_len as usize];
                                    for (hit, dst) in hits.iter().zip(dst_rgb.chunks_exact_mut(3)) {
                                        dst.copy_from_slice(&color_for(hit.semantic_id));
                                    }
                                }
                                if job.want_semantic_id {
                                    let dst_sem = &mut slot_buf[sem_off as usize..(sem_off + sem_len) as usize];
                                    for (hit, dst) in hits.iter().zip(dst_sem.chunks_exact_mut(4)) {
                                        dst.copy_from_slice(&hit.semantic_id.to_le_bytes());
                                    }
                                }
                                let seq = writer.end_write(slot, 0);
                                if job.want_seg_rgb {
                                    res.rgb_buf = writer.make_descriptor(
                                        slot,
                                        seq,
                                        rgb_off,
                                        rgb_len,
                                        job.width,
                                        job.height,
                                        job.width * 3,
                                        PF_R8G8B8,
                                    );
                                }
                                if job.want_semantic_id {
                                    res.semantic_buf = writer.make_descriptor(
                                        slot,
                                        seq,
                                        sem_off,
                                        sem_len,
                                        job.width,
                                        job.height,
                                        job.width * 4,
                                        PF_UNKNOWN,
                                    );
                                }
                                wrote_ext = true;
                            }
                        }
                    }
                }
            }
            if !wrote_ext {
                if job.want_semantic_id {
                    res.semantic_id_data = hits.iter().map(|h| h.semantic_id).collect();
                }
                if job.want_seg_rgb {
                    let mut rgb = Vec::with_capacity(n * 3);
                    for hit in hits {
                        rgb.extend_from_slice(&color_for(hit.semantic_id));
                    }
                    res.rgb_data = rgb;
                }
            }
        }
        SensorKind::BoundingBoxCamera => {
            res.pixel_format = PF_UNKNOWN;
            res.output_mask = SENSOR_OUT_BOUNDING_BOXES;
            res.bounding_boxes = compute_bounding_boxes(job, hits);
        }
        _ => {}
    }
    res.render_ms = job.started_at.elapsed().as_secs_f32() * 1000.0;
    res
}

// ============================================================================
// Camera Helpers
// ============================================================================

fn create_rgba_render_image(images: &mut Assets<Image>, width: u32, height: u32) -> Handle<Image> {
    let size = Extent3d {
        width: width.max(1),
        height: height.max(1),
        depth_or_array_layers: 1,
    };
    let mut img = Image::new_uninit(
        size,
        TextureDimension::D2,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    );
    img.texture_descriptor.usage = TextureUsages::TEXTURE_BINDING
        | TextureUsages::COPY_DST
        | TextureUsages::COPY_SRC
        | TextureUsages::RENDER_ATTACHMENT;
    images.add(img)
}

/// Custom Bevy `CameraProjection` honoring Gazebo `props::PROJECTION_MATRIX` (row-major OpenGL
/// converted to Bevy Reverse-Z) AND non-square `props::ASPECT_RATIO` without Bevy's `camera_system`
/// clobbering `aspect_ratio` on `update()`.
#[derive(Clone, Debug)]
pub struct GzCustomProjection {
    pub clip_from_view: Mat4,
    pub far_plane: f32,
    pub is_perspective: bool,
    pub m00: f32,
    pub m11: f32,
    pub m02: f32,
    pub m12: f32,
    pub m03: f32,
    pub m13: f32,
}

impl CameraProjection for GzCustomProjection {
    fn get_clip_from_view(&self) -> Mat4 {
        self.clip_from_view
    }

    fn get_clip_from_view_for_sub(&self, _sub_view: &SubCameraView) -> Mat4 {
        self.clip_from_view
    }

    fn update(&mut self, _width: f32, _height: f32) {
        // Intentionally preserve caller-specified matrix / custom aspect ratio.
    }

    fn far(&self) -> f32 {
        self.far_plane
    }

    fn get_frustum_corners(&self, z_near: f32, z_far: f32) -> [Vec3A; 8] {
        let im00 = if self.m00.abs() > 1e-6 {
            1.0 / self.m00
        } else {
            1.0
        };
        let im11 = if self.m11.abs() > 1e-6 {
            1.0 / self.m11
        } else {
            1.0
        };
        let corners_at = |z: f32| -> (f32, f32, f32, f32) {
            if self.is_perspective {
                let d = z.abs();
                let x_r = d * (1.0 + self.m02) * im00;
                let x_l = d * (-1.0 + self.m02) * im00;
                let y_t = d * (1.0 + self.m12) * im11;
                let y_b = d * (-1.0 + self.m12) * im11;
                (x_l, x_r, y_b, y_t)
            } else {
                let x_r = (1.0 - self.m03) * im00;
                let x_l = (-1.0 - self.m03) * im00;
                let y_t = (1.0 - self.m13) * im11;
                let y_b = (-1.0 - self.m13) * im11;
                (x_l, x_r, y_b, y_t)
            }
        };
        let (nl, nr, nb, nt) = corners_at(z_near);
        let (fl, fr, fb, ft) = corners_at(z_far);
        [
            Vec3A::new(nr, nb, z_near),
            Vec3A::new(nr, nt, z_near),
            Vec3A::new(nl, nt, z_near),
            Vec3A::new(nl, nb, z_near),
            Vec3A::new(fr, fb, z_far),
            Vec3A::new(fr, ft, z_far),
            Vec3A::new(fl, ft, z_far),
            Vec3A::new(fl, fb, z_far),
        ]
    }
}

/// Parse per-camera `props::BACKGROUND_COLOR` (`[r, g, b, a]` in `[0..1]`).
pub fn sensor_bg_color(spec: &SensorUpsert) -> Option<[f32; 4]> {
    find_prop(&spec.properties, props::BACKGROUND_COLOR)
        .and_then(|kv| kv.as_vec4())
        .map(|c| [c[0].clamp(0.0, 1.0), c[1].clamp(0.0, 1.0), c[2].clamp(0.0, 1.0), c[3].clamp(0.0, 1.0)])
}

/// True when a color-only camera requests MSAA (`props::ANTI_ALIASING >= 2`).
/// Never enabled on `DepthCamera` / `RgbdCamera` because `V2_RGBD_DEPTH_WGSL` reads a
/// non-multisampled `texture_depth_2d`.
pub fn sensor_wants_msaa(spec: &SensorUpsert) -> bool {
    if !matches!(spec.kind, SensorKind::Camera | SensorKind::WideAngleCamera) {
        return false;
    }
    find_prop(&spec.properties, props::ANTI_ALIASING)
        .and_then(|kv| kv.as_i64())
        .is_some_and(|aa| aa >= 2)
}

/// Return bytes-per-pixel for Gazebo sensor color pixel formats.
pub fn sensor_pixel_format_bpp(fmt: u32) -> usize {
    match fmt {
        PF_L8 => 1,
        PF_L16 => 2,
        PF_R8G8B8 | PF_B8G8R8 => 3,
        PF_R8G8B8A8 | PF_FLOAT32_R => 4,
        PF_FLOAT32_RGB => 12,
        PF_FLOAT32_RGBA => 16,
        _ => 3,
    }
}

/// Non-8-bit color formats that must be converted from GPU `RGBA8` via `write_rgba_mapped_to_dst`
/// instead of publishing raw `PF_R8G8B8A8` over zero-copy Metal `IOSurface`.
#[inline]
pub fn is_extended_pixel_format(fmt: u32) -> bool {
    matches!(fmt, PF_L16 | PF_FLOAT32_R | PF_FLOAT32_RGB | PF_FLOAT32_RGBA)
}

/// Parse Gazebo `CameraLens` parameters from `SensorUpsert` + `properties` (`#454` spec).
pub fn parse_wide_angle_lens(spec: &SensorUpsert) -> WideAngleLensSpec {
    let lens_type = find_prop(&spec.properties, props::LENS_TYPE)
        .and_then(|kv| kv.as_i64())
        .unwrap_or(1); // Gazebo default: stereographic
    let (def_c1, def_c2, def_c3, def_f, def_fun) = match lens_type {
        0 => (1.0, 1.0, 0.0, 1.0, 2u32), // Gnomonic: tan
        1 => (2.0, 2.0, 0.0, 1.0, 2u32), // Stereographic: 2*tan(theta/2)
        2 => (1.0, 1.0, 0.0, 1.0, 0u32), // Equidistant: theta
        3 => (2.0, 2.0, 0.0, 1.0, 1u32), // EquisolidAngle: 2*sin(theta/2)
        4 => (1.0, 1.0, 0.0, 1.0, 1u32), // Orthographic: sin(theta)
        _ => (1.0, 1.0, 0.0, 1.0, 2u32), // Custom defaults
    };
    let c1 = find_prop(&spec.properties, props::LENS_C1)
        .and_then(|kv| kv.as_f64())
        .filter(|v| v.is_finite() && v.abs() > 1e-8)
        .unwrap_or(def_c1);
    let c2 = find_prop(&spec.properties, props::LENS_C2)
        .and_then(|kv| kv.as_f64())
        .filter(|v| v.is_finite() && v.abs() > 1e-8)
        .unwrap_or(def_c2);
    let c3 = find_prop(&spec.properties, props::LENS_C3)
        .and_then(|kv| kv.as_f64())
        .filter(|v| v.is_finite())
        .unwrap_or(def_c3);
    let f = find_prop(&spec.properties, props::LENS_F)
        .and_then(|kv| kv.as_f64())
        .filter(|v| v.is_finite() && v.abs() > 1e-8)
        .unwrap_or(def_f);
    let fun = find_prop(&spec.properties, props::LENS_FUN)
        .and_then(|kv| kv.as_i64())
        .map(|v| v.clamp(0, 2) as u32)
        .unwrap_or(def_fun);
    let cutoff_angle = find_prop(&spec.properties, props::LENS_CUTOFF_ANGLE)
        .and_then(|kv| kv.as_f64())
        .filter(|v| v.is_finite())
        .unwrap_or(std::f64::consts::FRAC_PI_2)
        .clamp(0.01, std::f64::consts::PI);
    let scale_to_hfov = find_prop(&spec.properties, props::LENS_SCALE_TO_HFOV)
        .and_then(|kv| kv.as_bool())
        .unwrap_or(true);
    let env_texture_size = find_prop(&spec.properties, props::LENS_ENV_TEXTURE_SIZE)
        .and_then(|kv| kv.as_i64())
        .unwrap_or(512)
        .clamp(64, 2048) as u32;
    let hfov = if spec.hfov.is_finite() && spec.hfov > 0.01 {
        spec.hfov.clamp(0.05, 2.0 * std::f64::consts::PI - 1e-4)
    } else {
        std::f64::consts::FRAC_PI_2
    };

    let eval_fun = |x: f64| -> f64 {
        match fun {
            0 => x,
            1 => x.sin(),
            _ => x.tan(),
        }
    };
    let f_eff = if scale_to_hfov {
        let arg = (hfov * 0.5) / c2 + c3;
        let fv = eval_fun(arg);
        if fv.is_finite() && (c1 * fv).abs() > 1e-6 {
            1.0 / (c1 * fv)
        } else {
            f
        }
    } else {
        f
    };

    let cut_arg = cutoff_angle / c2 + c3;
    let cut_radius = if fun == 2 && cut_arg.abs() >= std::f64::consts::FRAC_PI_2 - 1e-4 {
        1.0e6
    } else if fun == 1 && cut_arg >= std::f64::consts::FRAC_PI_2 {
        (c1 * f_eff).abs().max(1e-4)
    } else {
        (c1 * f_eff * eval_fun(cut_arg)).abs().max(1e-4)
    };

    WideAngleLensSpec {
        lens_type,
        c1,
        c2,
        c3,
        f,
        fun,
        cutoff_angle,
        scale_to_hfov,
        env_texture_size,
        hfov,
        f_eff,
        cut_radius,
    }
}

/// 6 cubemap face camera rotations relative to parent OpenGL/Bevy camera transform (`-Z` forward,
/// `+Y` up): `[0=+X right, 1=-X left, 2=+Y up, 3=-Y down, 4=-Z forward, 5=+Z back]`.
#[inline]
pub fn wide_angle_face_rotations() -> [Quat; 6] {
    [
        Quat::from_rotation_y(-FRAC_PI_2),
        Quat::from_rotation_y(FRAC_PI_2),
        Quat::from_rotation_x(FRAC_PI_2),
        Quat::from_rotation_x(-FRAC_PI_2),
        Quat::IDENTITY,
        Quat::from_rotation_y(PI),
    ]
}

/// Build a Bevy `Projection` and pinhole intrinsics `[fx, fy, cx, cy]` for a Gazebo sensor camera,
/// honoring `props::PROJECTION_MATRIX` (64B row-major OpenGL -> Bevy Reverse-Z) and `props::ASPECT_RATIO`.
pub fn make_sensor_camera_projection(
    spec: &SensorUpsert,
    width: u32,
    height: u32,
    near_clip: f64,
    far_clip: f64,
) -> (Projection, [f32; 4]) {
    let w = width.max(1) as f32;
    let h = height.max(1) as f32;
    let near = (near_clip as f32).clamp(0.002, 50.0);
    let far = (far_clip as f32).max(near + 1.0);

    // 1. Custom 4x4 row-major OpenGL projection matrix (`props::PROJECTION_MATRIX`)
    if let Some(bytes) = find_prop(&spec.properties, props::PROJECTION_MATRIX)
        .and_then(|kv| kv.as_bytes())
        .filter(|b| b.len() == 64)
    {
        let mut r = [0.0f32; 16];
        for (i, ch) in bytes.chunks_exact(4).enumerate() {
            r[i] = f32::from_le_bytes([ch[0], ch[1], ch[2], ch[3]]);
        }
        if r.iter().all(|v| v.is_finite()) && r[0].abs() > 1e-6 && r[5].abs() > 1e-6 {
            let is_persp = (r[14] + 1.0).abs() < 1e-3 && r[15].abs() < 1e-3;
            let row0 = Vec4::new(r[0], r[1], r[2], r[3]);
            let row1 = Vec4::new(r[4], r[5], r[6], r[7]);
            let row3 = Vec4::new(r[12], r[13], r[14], r[15]);
            let row2 = if is_persp {
                // Infinite Reverse-Z row 2 matching Bevy's PerspectiveProjection & V2_RGBD_DEPTH_WGSL
                Vec4::new(0.0, 0.0, 0.0, near)
            } else {
                let gl_r2 = Vec4::new(r[8], r[9], r[10], r[11]);
                0.5 * (row3 - gl_r2)
            };
            let clip_from_view = Mat4::from_cols(
                Vec4::new(row0.x, row1.x, row2.x, row3.x),
                Vec4::new(row0.y, row1.y, row2.y, row3.y),
                Vec4::new(row0.z, row1.z, row2.z, row3.z),
                Vec4::new(row0.w, row1.w, row2.w, row3.w),
            );
            let fx = 0.5 * w * r[0].abs();
            let fy = 0.5 * h * r[5].abs();
            let cx = 0.5 * w * (1.0 - r[2]);
            let cy = 0.5 * h * (1.0 + r[6]);
            let custom = GzCustomProjection {
                clip_from_view,
                far_plane: far,
                is_perspective: is_persp,
                m00: r[0],
                m11: r[5],
                m02: r[2],
                m12: r[6],
                m03: r[3],
                m13: r[7],
            };
            return (Projection::custom(custom), [fx, fy, cx, cy]);
        }
    }

    // 2. Explicit custom aspect ratio differing from width/height
    let natural_aspect = w / h;
    let custom_aspect = find_prop(&spec.properties, props::ASPECT_RATIO)
        .and_then(|kv| kv.as_f64())
        .filter(|&a| a.is_finite() && a > 0.01 && a < 100.0)
        .map(|a| a as f32);
    let hfov = (spec.hfov as f32).clamp(0.05, 3.10);
    if let Some(aspect) = custom_aspect {
        if !spec.is_orthographic && (aspect - natural_aspect).abs() > 1e-4 {
            let tan_hh = (hfov * 0.5).tan();
            let tan_hv = tan_hh / aspect;
            let m00 = 1.0 / tan_hh;
            let m11 = 1.0 / tan_hv;
            let clip_from_view = Mat4::from_cols(
                Vec4::new(m00, 0.0, 0.0, 0.0),
                Vec4::new(0.0, m11, 0.0, 0.0),
                Vec4::new(0.0, 0.0, 0.0, -1.0),
                Vec4::new(0.0, 0.0, near, 0.0),
            );
            let custom = GzCustomProjection {
                clip_from_view,
                far_plane: far,
                is_perspective: true,
                m00,
                m11,
                m02: 0.0,
                m12: 0.0,
                m03: 0.0,
                m13: 0.0,
            };
            return (
                Projection::custom(custom),
                [0.5 * w * m00, 0.5 * h * m11, 0.5 * w, 0.5 * h],
            );
        }
    }

    // 3. Standard Gazebo perspective / orthographic projection
    let fx = w / (2.0 * (hfov * 0.5).tan());
    let proj = make_camera_projection(
        width,
        height,
        spec.hfov,
        near_clip,
        far_clip,
        spec.is_orthographic,
    );
    (proj, [fx, fx, 0.5 * w, 0.5 * h])
}

#[allow(dead_code)]
pub(crate) fn make_camera_projection(
    width: u32,
    height: u32,
    hfov_rad: f64,
    near_clip: f64,
    far_clip: f64,
    is_orthographic: bool,
) -> Projection {
    let near = (near_clip as f32).clamp(0.002, 50.0);
    let far = (far_clip as f32).max(near + 1.0);
    if is_orthographic {
        Projection::Orthographic(OrthographicProjection {
            near,
            far,
            scaling_mode: ScalingMode::FixedVertical {
                viewport_height: 10.0,
            },
            ..OrthographicProjection::default_3d()
        })
    } else {
        let aspect = (width.max(1) as f32) / (height.max(1) as f32);
        let hfov = (hfov_rad as f32).clamp(0.05, 3.10);
        let vfov = 2.0 * ((hfov * 0.5).tan() / aspect).atan();
        Projection::Perspective(PerspectiveProjection {
            fov: vfov.clamp(0.05, 3.0),
            aspect_ratio: aspect,
            near,
            far,
            ..default()
        })
    }
}

#[allow(dead_code, clippy::too_many_arguments)]
pub(crate) fn apply_v2_camera_quality(
    ecmd: &mut EntityCommands,
    quality: &QualityState,
    gi: Option<&GiBakeState>,
    is_viewport: bool,
    is_depth_only: bool,
    exposure_override: Option<f32>,
    tonemapper_override: Option<&str>,
    sensor_msaa: bool,
) {
    let use_agx = (quality.flags & QUALITY_AGX) != 0;
    let use_bloom = is_viewport && (quality.flags & QUALITY_BLOOM) != 0;
    let use_ssao = is_viewport && (quality.flags & QUALITY_SSAO) != 0;
    let use_msaa = is_viewport && (quality.flags & QUALITY_MSAA) != 0 && !use_ssao;
    let use_ibl = (quality.flags & QUALITY_IBL) != 0;
    let ibl_forced_off = quality.env_map_override == EnvMapOverride::Disabled
        || quality.ibl_intensity_override.is_some_and(|v| v <= 1e-4);
    let want_sky = use_ibl
        && !ibl_forced_off
        && quality.env_map_cubemap.is_some()
        && quality.world_has_sky
        && !quality.env_map_is_default;
    // Sensor cameras without a visible HDRI Skybox never run Bloom/SSAO/TAA, so
    // omitting `Hdr` engages Bevy 0.20's single-pass `TONEMAP_IN_SHADER` (full AgX
    // + Exposure inline into `Rgba8UnormSrgb`), eliminating the `Rgba16Float` HDR
    // target allocation, tile flush, and full-screen `tonemapping_pass`.
    let need_hdr = is_viewport || (!is_depth_only && want_sky);

    let ao_radius = gi
        .map(|g| g.ambient_occlusion_radius(SSAO_RADIUS))
        .unwrap_or(SSAO_RADIUS);

    let tonemapping = match tonemapper_override.map(|s| s.to_ascii_lowercase()).as_deref() {
        Some("none") => Tonemapping::None,
        Some("reinhard") => Tonemapping::Reinhard,
        Some("aces") | Some("aces_fitted") => Tonemapping::AcesFitted,
        Some("tony_mc_mapface") => Tonemapping::TonyMcMapface,
        Some("agx") => Tonemapping::AgX,
        _ => {
            if use_agx {
                Tonemapping::AgX
            } else {
                Tonemapping::ReinhardLuminance
            }
        }
    };

    ecmd.insert((
        Exposure {
            ev100: exposure_override.unwrap_or(quality.exposure_ev),
        },
        tonemapping,
        if use_ssao {
            ShadowFilteringMethod::Temporal
        } else if cfg!(target_arch = "wasm32") && !is_viewport {
            ShadowFilteringMethod::Hardware2x2
        } else {
            quality.tier.sensor_shadow_filtering()
        },
    ));
    if need_hdr {
        ecmd.insert(Hdr);
    } else {
        ecmd.remove::<Hdr>();
    }

    if use_bloom {
        ecmd.insert(Bloom::NATURAL);
    } else {
        ecmd.remove::<Bloom>();
    }

    if is_viewport {
        if use_ssao {
            ecmd.insert((
                Msaa::Off,
                ScreenSpaceAmbientOcclusion {
                    quality_level: quality.tier.viewport_ssao_quality(),
                    constant_object_thickness: 0.25,
                    radius: ao_radius,
                },
                TemporalAntiAliasing::default(),
            ));
        } else {
            ecmd.remove::<ScreenSpaceAmbientOcclusion>()
                .remove::<TemporalAntiAliasing>()
                .remove::<TemporalJitter>()
                .remove::<MipBias>()
                .remove::<DepthPrepass>()
                .remove::<NormalPrepass>()
                .remove::<MotionVectorPrepass>()
                .insert(if use_msaa { Msaa::Sample4 } else { Msaa::Off });
        }
    } else if !is_depth_only && sensor_msaa {
        ecmd.insert(Msaa::Sample4);
    } else {
        ecmd.insert(Msaa::Off);
    }

    // IBL (`EnvironmentMapLight`) and `Skybox` are synced cleanly by
    // `sync_v2_visual_overrides_system` from the single GPU-prefiltered
    // `MainViewportCamera` probe so cameras never lose IBL for 2 black frames
    // when unrelated quality settings change.
    ecmd.remove::<AtmosphereSettings>()
        .remove::<AtmosphereEnvironmentMapLight>()
        .remove::<GeneratedEnvironmentMapLight>();
}

// ============================================================================
// Main World Systems
// ============================================================================

#[cfg(not(target_arch = "wasm32"))]
fn spawn_v2_anchor_camera_system(
    mut commands: Commands,
    state: Res<V2ServerState>,
    mut quality: ResMut<QualityState>,
    mut images: ResMut<Assets<Image>>,
) {
    // Inactive anchor camera satisfying `quality.rs` & `sun_shadows.rs` single-camera queries
    commands.spawn((
        MainViewportCamera,
        ShadowLodOrigin,
        Camera3d::default(),
        bevy::light::cluster::ClusterConfig::None,
        Camera {
            order: -200,
            is_active: false,
            ..default()
        },
        RenderTarget::None {
            size: UVec2::new(64, 64),
        },
        Projection::Perspective(PerspectiveProjection {
            fov: 0.785,
            near: 0.05,
            far: 1000.0,
            ..default()
        }),
        Transform::from_xyz(4.0, 3.0, 4.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));

    // Eagerly load CLI --env-map at startup so frame 1 already has HDRI IBL/sun/skybox
    if let EnvMapOverride::Path(ref p) = quality.env_map_override.clone() {
        if quality.env_map_cubemap.is_none() {
            let resolved = resolve_asset_uri(p, &[]).unwrap_or_else(|| p.clone());
            if let Some(env) = crate::env_map::load_environment(&resolved, 256) {
                let ibl = images.add(env.ibl_cubemap);
                quality.env_sky_cubemap =
                    Some(env.sky_cubemap.map_or_else(|| ibl.clone(), |s| images.add(s)));
                quality.env_map_cubemap = Some(ibl);
                quality.env_sun = env.sun;
                quality.env_sky = Some(env.sky);
                quality.env_map_path = Some(p.clone());
                quality.env_map_is_default = false;
                if let Some(inten) = quality.ibl_intensity_override {
                    quality.env_map_intensity = inten;
                }
                quality.env_map_dirty = true;
                quality.dirty = true;
                info!(
                    "[bevy-v2] Loaded startup HDR environment '{}' (intensity={:.1})",
                    resolved, quality.env_map_intensity
                );
            }
        }
    }

    // Spawn any CLI --rect-light LTC area lights (e.g. extracted from legacy warehouse_bevy.sdf)
    if !state.cfg.rect_lights.is_empty() {
        let r_gz_to_bevy = Quat::from_rotation_x(-FRAC_PI_2);
        let all_layers = all_render_layers();
        for rl in &state.cfg.rect_lights {
            let [px, py, pz, roll, pitch, yaw] = rl.pose;
            let q_gz = Quat::from_rotation_z(yaw)
                * Quat::from_rotation_y(pitch)
                * Quat::from_rotation_x(roll);
            let pos_bevy = r_gz_to_bevy * Vec3::new(px, py, pz);
            let rect_tf = Transform {
                translation: pos_bevy,
                rotation: r_gz_to_bevy * q_gz,
                scale: Vec3::ONE,
            };
            commands.spawn((
                RectLight {
                    color: Color::srgb(rl.color[0], rl.color[1], rl.color[2]),
                    intensity: rl.intensity.max(1.0),
                    range: rl.range.clamp(1.0, 200.0),
                    width: rl.width.max(0.05),
                    height: rl.height.max(0.05),
                },
                rect_tf,
                SdfLightMeta {
                    cast_shadows: false,
                },
                all_layers.clone(),
            ));
        }
        info!(
            "[bevy-v2] Spawned {} CLI LTC RectLight(s)",
            state.cfg.rect_lights.len()
        );
    }
}

#[derive(SystemParam)]
pub struct SyncV2Resources<'w> {
    v2_state: Res<'w, V2ServerState>,
    meshes: ResMut<'w, Assets<Mesh>>,
    materials: ResMut<'w, Assets<StandardMaterial>>,
    quality: Res<'w, QualityState>,
    gi: Res<'w, GiBakeState>,
}

/// Propagates `V2VisualMeta` + `RenderLayers` + `VisualFlags` (transparency, depth_check X-ray,
/// hollow wireframe, material swaps, cast_shadows) onto newly spawned glTF descendant `Mesh3d`
/// entities AND updates existing meshes whenever `flags_version` / `mat_version` increments,
/// preserving original PBR base colors, glTF textures, and exact BVH triangle meshes!
#[allow(clippy::type_complexity)]
pub fn sync_v2_visual_overrides_system(
    mut commands: Commands,
    res: SyncV2Resources,
    parent_q: Query<&ChildOf>,
    meta_q: Query<&V2VisualMeta>,
    mut mesh_q: Query<(
        Entity,
        &mut Mesh3d,
        &MeshMaterial3d<StandardMaterial>,
        Option<&V2VisualMeta>,
        Option<&mut V2MeshOverrideState>,
    )>,
    new_mesh_q: Query<(), (With<Mesh3d>, Without<V2MeshOverrideState>)>,
    env_lights_q: Query<
        Entity,
        (
            Or<(With<EnvironmentSunLight>, With<SunSample>, With<LightProbe>)>,
            Without<RenderLayers>,
        ),
    >,
    inactive_atmo_q: Query<Entity, (With<MainViewportCamera>, With<AtmosphereEnvironmentMapLight>)>,
    #[cfg(not(target_arch = "wasm32"))] mut vp_ssao_q: Query<&mut ScreenSpaceAmbientOcclusion, With<V2ViewportCamera>>,
    anchor_env_q: Query<(Entity, Option<&EnvironmentMapLight>, Option<&bevy::light::cluster::ClusterConfig>), With<MainViewportCamera>>,
    v2_cams_q: Query<
        (
            Entity,
            Option<&V2SensorCamera>,
            Option<&Hdr>,
            Option<&EnvironmentMapLight>,
            Option<&Skybox>,
            Option<&bevy::light::cluster::ClusterConfig>,
        ),
        (
            Or<(With<V2ViewportCamera>, With<V2SensorCamera>)>,
            Without<MainViewportCamera>,
        ),
    >,
    local_lights_q: Query<(), Or<(With<PointLight>, With<SpotLight>, With<RectLight>)>>,
    mut last_flags_epoch: Local<u64>,
    mut wire_mesh_cache: Local<HashMap<AssetId<Mesh>, Handle<Mesh>>>,
) {
    let SyncV2Resources {
        v2_state,
        mut meshes,
        mut materials,
        quality,
        gi,
    } = res;
    // Strip AtmosphereEnvironmentMapLight from the inactive v2 anchor camera so Bevy 0.20's
    // atmosphere probe pass cannot unwrap on an empty AtmosphereTransforms buffer during idle ticks.
    #[cfg(not(target_arch = "wasm32"))]
    let prof_sync_t0 = if sensor_prof_enabled() { Some(Instant::now()) } else { None };
    #[cfg(not(target_arch = "wasm32"))]
    for ent in &inactive_atmo_q {
        commands
            .entity(ent)
            .remove::<AtmosphereSettings>()
            .remove::<AtmosphereEnvironmentMapLight>();
    }
    #[cfg(target_arch = "wasm32")]
    let _ = &inactive_atmo_q;
    // Ensure HDR-extracted sun, sun shadow samples, and baked GI probes illuminate all 32 layers
    for ent in &env_lights_q {
        commands.entity(ent).insert(all_render_layers());
    }
    // Keep SSAO radius synced with baked GI voxel cell size on every v2 viewport camera
    #[cfg(not(target_arch = "wasm32"))]
    {
        let target_ao_radius = gi.ambient_occlusion_radius(SSAO_RADIUS);
        for mut ssao in &mut vp_ssao_q {
            if (ssao.radius - target_ao_radius).abs() > 1e-4 {
                ssao.radius = target_ao_radius;
            }
        }
    }

    // Sync shared GPU-prefiltered EnvironmentMapLight (produced once on MainViewportCamera)
    // and HDRI Skybox onto every V2ViewportCamera and V2SensorCamera.
    let use_ibl = (quality.flags & QUALITY_IBL) != 0;
    let ibl_forced_off = quality.env_map_override == EnvMapOverride::Disabled
        || quality.ibl_intensity_override.is_some_and(|v| v <= 1e-4);
    let ibl_sky_scale = if !gi.enabled && quality.world_has_sky && !quality.env_map_is_default {
        0.38
    } else {
        1.0
    };
    let effective_ibl_intensity = quality
        .ibl_intensity_override
        .unwrap_or(quality.env_map_intensity * ibl_sky_scale)
        .max(0.0);
    let want_ibl = use_ibl
        && !ibl_forced_off
        && effective_ibl_intensity > 1e-4
        && quality.env_map_cubemap.is_some();
    let anchor_tuple = anchor_env_q.iter().next();
    let anchor_env = anchor_tuple.and_then(|(_, env, _)| env);

    let want_sky = want_ibl && quality.world_has_sky && !quality.env_map_is_default;
    let target_sky_img = if want_sky {
        quality
            .env_sky_cubemap
            .clone()
            .or_else(|| quality.env_map_cubemap.clone())
    } else {
        None
    };
    let target_sky_brightness = quality
        .ibl_intensity_override
        .unwrap_or(quality.env_map_intensity)
        .max(1.0);

    // Adaptive CPU light clustering:
    // - 0..=2 local lights: Single cluster (O(1) CPU, zero redundant fragment light work)
    // - 3..=32 local lights (e.g. Warehouse 10 spotlights/rect lights): compact 512-cluster
    //   FixedZ grid (8x cheaper CPU clustering than 4096 while preserving spatial culling!)
    // - >32 local lights: Bevy default 4096-cluster FixedZ grid.
    let local_light_count = local_lights_q.iter().count();
    let desired_cluster_tier: u8 = if local_light_count <= 2 {
        0
    } else if local_light_count <= 32 {
        1
    } else {
        2
    };

    // On wasm32, MainViewportCamera IS the active <canvas> camera — keep its ClusterConfig adaptive too!
    #[cfg(target_arch = "wasm32")]
    if let Some((anchor_ent, _, cur_cluster)) = anchor_tuple {
        let cur_tier: u8 = match cur_cluster {
            Some(bevy::light::cluster::ClusterConfig::Single) => 0,
            Some(bevy::light::cluster::ClusterConfig::FixedZ { total: 512, .. }) => 1,
            Some(_) => 2,
            None => 255,
        };
        if cur_tier != desired_cluster_tier {
            let new_cfg = match desired_cluster_tier {
                0 => bevy::light::cluster::ClusterConfig::Single,
                1 => bevy::light::cluster::ClusterConfig::FixedZ {
                    total: 512,
                    z_slices: 12,
                    z_config: bevy::light::cluster::ClusterZConfig::default(),
                    dynamic_resizing: true,
                },
                _ => bevy::light::cluster::ClusterConfig::default(),
            };
            commands.entity(anchor_ent).insert(new_cfg);
        }
    }

    for (cam_ent, sensor_cam, cur_hdr, cur_env, cur_sky, cur_cluster) in &v2_cams_q {
        let is_depth_only = sensor_cam.is_some_and(|s| s.is_depth_only);
        let has_custom_bg = sensor_cam.is_some_and(|s| s.has_custom_bg);
        let cam_want_ibl = want_ibl && !is_depth_only;
        let cam_want_sky = target_sky_img.is_some() && !is_depth_only && !has_custom_bg;
        let cam_want_hdr = sensor_cam.is_none() || cam_want_sky;

        if cam_want_hdr && cur_hdr.is_none() {
            commands.entity(cam_ent).insert(Hdr);
        } else if !cam_want_hdr && cur_hdr.is_some() {
            commands.entity(cam_ent).remove::<Hdr>();
        }

        let cur_tier: u8 = match cur_cluster {
            Some(bevy::light::cluster::ClusterConfig::Single) => 0,
            Some(bevy::light::cluster::ClusterConfig::FixedZ { total: 512, .. }) => 1,
            Some(_) => 2,
            None => 255,
        };
        if cur_tier != desired_cluster_tier {
            let new_cfg = match desired_cluster_tier {
                0 => bevy::light::cluster::ClusterConfig::Single,
                1 => bevy::light::cluster::ClusterConfig::FixedZ {
                    total: 512,
                    z_slices: 12,
                    z_config: bevy::light::cluster::ClusterZConfig::default(),
                    dynamic_resizing: true,
                },
                _ => bevy::light::cluster::ClusterConfig::default(),
            };
            commands.entity(cam_ent).insert(new_cfg);
        }

        if cam_want_ibl {
            if let Some(src_env) = anchor_env {
                let needs_env_update = match cur_env {
                    None => true,
                    Some(cur) => {
                        cur.diffuse_map != src_env.diffuse_map
                            || cur.specular_map != src_env.specular_map
                            || (cur.intensity - effective_ibl_intensity).abs() > 1e-3
                            || cur.rotation != src_env.rotation
                            || !cur.affects_lightmapped_mesh_diffuse
                    }
                };
                if needs_env_update {
                    commands.entity(cam_ent).insert(EnvironmentMapLight {
                        diffuse_map: src_env.diffuse_map.clone(),
                        specular_map: src_env.specular_map.clone(),
                        intensity: effective_ibl_intensity,
                        rotation: src_env.rotation,
                        affects_lightmapped_mesh_diffuse: true,
                    });
                }
            }
        } else if cur_env.is_some() {
            commands.entity(cam_ent).remove::<EnvironmentMapLight>();
        }

        if cam_want_sky {
            if let Some(ref sky_img) = target_sky_img {
                let needs_sky_update = match cur_sky {
                    None => true,
                    Some(cur) => {
                        cur.image.as_ref() != Some(sky_img)
                            || (cur.brightness - target_sky_brightness).abs() > 1e-3
                            || cur.rotation != Quat::IDENTITY
                    }
                };
                if needs_sky_update {
                    commands.entity(cam_ent).insert(Skybox {
                        image: Some(sky_img.clone()),
                        brightness: target_sky_brightness,
                        rotation: Quat::IDENTITY,
                    });
                }
            }
        } else if cur_sky.is_some() {
            commands.entity(cam_ent).remove::<Skybox>();
        }
    }

    let cur_flags_epoch = v2_state.visual_flags_epoch;
    let flags_dirty = *last_flags_epoch != cur_flags_epoch;
    *last_flags_epoch = cur_flags_epoch;

    // O(1) steady-state fast path: when no VisualFlagsUpdate/NodeUpsert changed and
    // no newly loaded glTF descendant Mesh3d awaits override initialization, skip the
    // full mesh scan completely.
    if !flags_dirty && new_mesh_q.is_empty() {
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(t0) = prof_sync_t0 {
            LAST_SYNC_OVERRIDES_US.store(t0.elapsed().as_micros() as u64, Ordering::Relaxed);
        }
        return;
    }

    for (ent, mut mesh3d, mat_comp, own_meta, mut ov_state) in &mut mesh_q {
        // Fast path: when mesh already has own_meta + applied override state and
        // no VisualFlagsUpdate/NodeUpsert/MaterialUpsert occurred since last tick, skip.
        if !flags_dirty {
            if let (Some(own), Some(ov)) = (own_meta, ov_state.as_ref()) {
                if ov.applied_flags_version == own.flags_version
                    && ov.applied_mat_version == own.mat_version
                {
                    continue;
                }
            }
        }
        // CRITICAL: Restrict ancestor `V2VisualMeta` walk ONLY to glTF sub-meshes:
        // - If `own_meta` is `None`: newly spawned glTF child `Mesh3d` inheriting its
        //   owning `WorldAssetRoot` / `node_entity` meta.
        // - If `own_meta` is `Some(own)`: ONLY inherit from an ancestor carrying the EXACT
        //   SAME `(namespace, node_id)` (i.e. glTF sub-mesh under its own `WorldAssetRoot`),
        //   stopping immediately upon hitting any different `node_id` so a parent Link's
        //   `VisualFlagsUpdate` (`View -> Transparent` / `Wireframe` / `GZ_VISIBILITY_ALL`)
        //   NEVER clobbers a child debug visual (`COM`/`Inertia`/`Joint`/`Axis` `GZ_VISIBILITY_GUI`)!
        let mut ancestor_meta: Option<&V2VisualMeta> = None;
        {
            let mut cur = ent;
            for _ in 0..16 {
                let Ok(p) = parent_q.get(cur) else { break };
                cur = p.parent();
                if let Ok(m) = meta_q.get(cur) {
                    match own_meta {
                        None => {
                            ancestor_meta = Some(m);
                            break;
                        }
                        Some(own) => {
                            if m.node_id == own.node_id && m.namespace == own.namespace {
                                ancestor_meta = Some(m);
                            }
                            break;
                        }
                    }
                }
            }
        }
        let (resolved_meta, need_sync_meta) = match (own_meta, ancestor_meta) {
            (Some(own), Some(anc))
                if anc.flags_version > own.flags_version || anc.mat_version > own.mat_version =>
            {
                (Some(anc), true)
            }
            (Some(own), _) => (Some(own), false),
            (None, Some(anc)) => (Some(anc), true),
            (None, None) => (None, false),
        };

        let Some(meta) = resolved_meta else {
            continue;
        };

        let need_apply = ov_state
            .as_ref()
            .map(|s| {
                s.applied_flags_version != meta.flags_version
                    || s.applied_mat_version != meta.mat_version
                    || s.wireframe_active != meta.wireframe
            })
            .unwrap_or(true);

        if !need_sync_meta && !need_apply {
            continue;
        }

        if need_sync_meta {
            commands.entity(ent).insert(meta.clone());
        }

        // Route `depth_check_enabled == false` visuals onto dedicated Layer 32/33 X-ray pass,
        // and normal depth-tested visuals onto Gazebo layers 0..31.
        commands.entity(ent).insert(compute_effective_render_layers(
            meta.visibility_mask,
            meta.depth_check_enabled,
        ));

        // Resolve original mesh & material state (initializing V2MeshOverrideState if absent)
        let (orig_mesh_h, src_mat_h, orig_base_alpha, orig_alpha_mode) =
            if let Some(ref state) = ov_state {
                let src_h = meta
                    .material_override
                    .as_ref()
                    .unwrap_or(&state.orig_mat)
                    .clone();
                let (ba, am) = if meta.material_override.is_some()
                    || state.applied_mat_version != meta.mat_version
                {
                    let sm = materials.get(&src_h);
                    let da = if meta.mat_diffuse_alpha > 0.0 || meta.material_override.is_some() {
                        meta.mat_diffuse_alpha.clamp(0.0, 1.0)
                    } else {
                        sm.map(|m| m.base_color.alpha()).unwrap_or(state.base_alpha)
                    };
                    let mode = sm.map(|m| m.alpha_mode).unwrap_or(state.orig_alpha_mode);
                    (da, mode)
                } else {
                    (state.base_alpha, state.orig_alpha_mode)
                };
                (state.orig_mesh.clone(), src_h, ba, am)
            } else {
                let orig_mesh = mesh3d.0.clone();
                let orig_mat = mat_comp.0.clone();
                let src_h = meta
                    .material_override
                    .as_ref()
                    .unwrap_or(&orig_mat)
                    .clone();
                let sm = materials.get(&src_h);
                let ba = if meta.material_override.is_some() {
                    meta.mat_diffuse_alpha.clamp(0.0, 1.0)
                } else {
                    sm.map(|m| m.base_color.alpha()).unwrap_or(1.0)
                };
                let am = sm.map(|m| m.alpha_mode).unwrap_or(AlphaMode::Opaque);
                (orig_mesh, src_h, ba, am)
            };

        // Compute effective alpha WITHOUT double-multiplying `mat_transparency` × `meta.transparency`
        let eff_transp = if meta.transparency_overridden {
            meta.transparency.clamp(0.0, 1.0)
        } else {
            meta.transparency.clamp(0.0, 1.0).max(meta.mat_transparency)
        };
        let eff_alpha = (orig_base_alpha * (1.0 - eff_transp)).clamp(0.0, 1.0);

        // True hollow wireframe (identical on Native Metal/Vulkan AND Wasm WebGPU!):
        // swap Mesh3d to a cached deduplicated edge `LineList` mesh so internal COM/inertia/joints
        // are clearly visible through wireframe bodies!
        let mut wireframe_applied = false;
        if meta.wireframe {
            let orig_id = orig_mesh_h.id();
            let edge_h = if let Some(cached) = wire_mesh_cache.get(&orig_id) {
                Some(cached.clone())
            } else if let Some(src_mesh) = meshes.get(&orig_mesh_h) {
                if let Some(edge_mesh) = build_wireframe_edge_mesh(src_mesh) {
                    let h = meshes.add(edge_mesh);
                    wire_mesh_cache.insert(orig_id, h.clone());
                    Some(h)
                } else {
                    None
                }
            } else {
                None
            };
            if let Some(eh) = edge_h {
                if mesh3d.0.id() != eh.id() {
                    mesh3d.0 = eh;
                }
                wireframe_applied = true;
            }
        } else if mesh3d.0.id() != orig_mesh_h.id() {
            mesh3d.0 = orig_mesh_h.clone();
        }

        // Disable shadow casting on GUI-only overlays, X-ray helpers, wireframes, and translucent bodies!
        let no_shadow = !meta.cast_shadows
            || is_gui_only_visibility(meta.visibility_mask)
            || !meta.depth_check_enabled
            || meta.wireframe
            || eff_alpha < 0.995;
        if no_shadow {
            commands.entity(ent).insert(NotShadowCaster);
        } else {
            commands.entity(ent).remove::<NotShadowCaster>();
        }
        if !meta.depth_check_enabled {
            commands.entity(ent).insert(NotShadowReceiver);
        } else {
            commands.entity(ent).remove::<NotShadowReceiver>();
        }

        // Apply material override (wireframe, transparency, depth_write, or material swap/mutation)
        let need_custom_mat = wireframe_applied
            || eff_transp > 0.001
            || !meta.mat_depth_write
            || meta.material_override.is_some();

        let src_mat_snapshot = materials.get(&src_mat_h).cloned().unwrap_or_default();
        let target_mat = if wireframe_applied {
            let wire_has_uv0 = meshes
                .get(&mesh3d.0)
                .is_some_and(|m| m.attribute(Mesh::ATTRIBUTE_UV_0).is_some());
            build_wireframe_material(&src_mat_snapshot, eff_alpha.max(0.55), wire_has_uv0)
        } else {
            let mut m = src_mat_snapshot;
            m.depth_bias = 0.0;
            m.base_color.set_alpha(eff_alpha);
            if eff_alpha < 0.995 || !meta.mat_depth_write {
                m.alpha_mode = AlphaMode::Blend;
            } else {
                m.alpha_mode = orig_alpha_mode;
            }
            m
        };

        if let Some(ref mut state) = ov_state {
            state.base_alpha = orig_base_alpha;
            state.orig_alpha_mode = orig_alpha_mode;
            if need_custom_mat || state.cloned_for_override {
                let mat_handle = if state.cloned_for_override && mat_comp.0.id() != state.orig_mat.id() {
                    mat_comp.0.clone()
                } else {
                    let h = materials.add(target_mat.clone());
                    commands.entity(ent).insert(MeshMaterial3d(h.clone()));
                    state.cloned_for_override = true;
                    h
                };
                if let Some(mut m) = materials.get_mut(&mat_handle) {
                    *m = target_mat;
                }
            }
            state.applied_flags_version = meta.flags_version;
            state.applied_mat_version = meta.mat_version;
            state.wireframe_active = wireframe_applied;
        } else {
            let mut cloned_flag = false;
            if need_custom_mat {
                let h = materials.add(target_mat);
                commands.entity(ent).insert(MeshMaterial3d(h));
                cloned_flag = true;
            }
            commands.entity(ent).insert(V2MeshOverrideState {
                orig_mesh: orig_mesh_h,
                orig_mat: mat_comp.0.clone(),
                base_alpha: orig_base_alpha,
                orig_alpha_mode,
                applied_flags_version: meta.flags_version,
                applied_mat_version: meta.mat_version,
                cloned_for_override: cloned_flag,
                wireframe_active: wireframe_applied,
            });
        }
    }
    #[cfg(not(target_arch = "wasm32"))]
    if let Some(t0) = prof_sync_t0 {
        LAST_SYNC_OVERRIDES_US.store(t0.elapsed().as_micros() as u64, Ordering::Relaxed);
    }
}

/// Wait on Zenoh events or next viewport deadline without spinning CPU.
///
/// When an active viewport is pacing at `target_fps > 0`, sleep in a loop until
/// EITHER an urgent RPC/disconnect arrives OR the viewport deadline is reached
/// (within 500 µs slack). This prevents OS timer early wakeups and async
/// `SceneDeltaBatch` packets from triggering idle `Camera::is_active = false`
/// ticks that advance `FrameCount` and corrupt Bevy's TAA history ping-pong.
#[cfg(not(target_arch = "wasm32"))]
fn v2_pace_and_wake_system(state: Res<V2ServerState>) {
    if state.is_stopping() {
        return;
    }
    let Some(ref tr) = state.transport else {
        return;
    };
    if !state.deferred_sensor_batches.is_empty()
        || state.consecutive_flush_ticks > 0
        || state.env_warmup_ticks > 0
    {
        return;
    }
    if state
        .viewports
        .values()
        .any(|vp| vp.pending_config_reply.is_some())
    {
        return;
    }
    let has_active_vp = state.viewports.values().any(|vp| vp.active);
    if has_active_vp {
        if state.cfg.target_fps <= 0.0 {
            return;
        }
        const WAKE_SLACK: Duration = Duration::from_micros(500);
        // When sensors are actively running and a combined sensor+viewport frame
        // took longer than `frame_interval` (e.g. Warehouse Ultra ~18 ms > 16.7 ms),
        // pace the next standalone viewport render from render completion so we don't
        // spin an immediate back-to-back standalone viewport frame that stalls the
        // very next 30 Hz SensorBatch (urgent RPCs still wake immediately!).
        let mut deadline = state.next_viewport_tick;
        let sensors_active = state
            .last_sensor_batch_at
            .is_some_and(|t| t.elapsed() < Duration::from_secs(1));
        if sensors_active {
            if let Ok(g) = state.last_render_finish.lock() {
                if let Some(last_fin) = *g {
                    if last_fin > deadline {
                        let interval = Duration::from_secs_f64(
                            1.0 / state.cfg.target_fps.clamp(1.0, 1000.0),
                        );
                        deadline = last_fin + interval;
                    }
                }
            }
        }
        loop {
            if state.is_stopping() || tr.has_urgent_work() {
                return;
            }
            let now = Instant::now();
            if now + WAKE_SLACK >= deadline {
                return;
            }
            let wait = deadline
                .saturating_duration_since(now)
                .min(Duration::from_millis(50));
            tr.wake.wait_timeout(wait);
        }
    } else {
        if tr.has_pending_work() {
            return;
        }
        // During initial scene/glTF loading (within 3s of a structural delta), poll at
        // 20 ms so newly streamed glTF descendants receive `V2VisualMeta` promptly; once
        // settled, sleep up to 200 ms between idle wakes (still waking in <10 µs on any
        // Zenoh delta, SensorBatchTrigger, or RPC) to keep multi-worker idle CPU near 0%.
        let idle_wait = if state.last_structural_delta_at.elapsed() < Duration::from_secs(3) {
            Duration::from_millis(20)
        } else {
            Duration::from_millis(200)
        };
        tr.wake.wait_timeout(idle_wait);
    }
}

/// Helper to capture current mesh instances for BVH (used by RayPick + GPU Compute sensors).
pub(crate) fn collect_v2_mesh_snaps(
    mesh_inst_q: &Query<(
        &GlobalTransform,
        &Mesh3d,
        Option<&V2VisualMeta>,
        Option<&InheritedVisibility>,
        Option<&V2MeshOverrideState>,
    )>,
    bvh_deltas: &HashMap<(String, u64), Mat4>,
) -> Vec<MeshInstanceSnap> {
    let mut snaps = Vec::new();
    for (gtf, mesh3d, meta_opt, inh_vis, ov_opt) in mesh_inst_q.iter() {
        if inh_vis.is_some_and(|v| !v.get()) {
            continue;
        }
        let Some(meta) = meta_opt else {
            continue;
        };
        if is_gui_only_visibility(meta.visibility_mask) {
            continue;
        }
        let mut world_mat = gtf.to_matrix();
        if !bvh_deltas.is_empty() {
            if let Some(delta) = bvh_deltas.get(&(meta.namespace.clone(), meta.node_id)) {
                world_mat = *delta * world_mat;
            }
        }
        // Preserve original triangle mesh for RayPick & GpuRays BVH even when displayed in wireframe!
        let mesh_id = ov_opt.map(|s| s.orig_mesh.id()).unwrap_or(mesh3d.0.id());
        snaps.push(MeshInstanceSnap {
            mesh_id,
            world_mat,
            visibility_mask: meta.visibility_mask,
            entity_id: meta.entity_id,
            visual_id: meta.node_id,
            top_level_node_id: meta.top_level_node_id,
            visual_name: meta.name.clone(),
            label: meta.label,
            instance_id: meta.instance_id,
            has_temperature: meta.has_temperature,
            temperature: meta.temperature,
            thermal_map: meta.thermal_map.clone(),
            thermal_map_min: meta.thermal_map_min,
            thermal_map_max: meta.thermal_map_max,
            has_laser_retro: meta.has_laser_retro,
            reflectivity: meta.reflectivity,
            lin_vel_bevy: meta.lin_vel_bevy,
            ang_vel_bevy: meta.ang_vel_bevy,
        });
    }
    snaps
}

#[derive(SystemParam)]
pub struct V2ServerAssets<'w> {
    meshes: ResMut<'w, Assets<Mesh>>,
    materials: ResMut<'w, Assets<StandardMaterial>>,
    images: ResMut<'w, Assets<Image>>,
    asset_server: Res<'w, AssetServer>,
}

#[derive(SystemParam)]
pub struct V2ServerQueries<'w, 's> {
    meta_set: ParamSet<
        'w,
        's,
        (
            Query<
                'w,
                's,
                (
                    &'static GlobalTransform,
                    &'static Mesh3d,
                    Option<&'static V2VisualMeta>,
                    Option<&'static InheritedVisibility>,
                    Option<&'static V2MeshOverrideState>,
                ),
            >,
            Query<'w, 's, &'static mut V2VisualMeta>,
        ),
    >,
    transform_q: Query<'w, 's, &'static mut Transform, Without<MainViewportCamera>>,
    vis_q: Query<'w, 's, &'static mut Visibility>,
    cam_q: Query<
        'w,
        's,
        (
            &'static mut Camera,
            &'static mut Projection,
            &'static mut RenderLayers,
        ),
        Without<MainViewportCamera>,
    >,
    #[cfg(not(target_arch = "wasm32"))]
    taa_q: Query<'w, 's, &'static mut TemporalAntiAliasing, With<V2ViewportCamera>>,
    #[cfg(not(target_arch = "wasm32"))]
    anchor_q: Query<
        'w,
        's,
        (&'static mut Transform, &'static mut Projection),
        (
            With<MainViewportCamera>,
            Without<V2ViewportCamera>,
            Without<V2SensorCamera>,
        ),
    >,
}

/// Main Protocol v2 server loop system (native):
/// 1. Drains disconnects & runs idle client GC.
/// 2. Drains ALL pending `SceneDeltaBatch` updates first.
/// 3. Processes HIGH-PRIORITY `SensorBatchTrigger` RPCs (preempting viewport frames).
/// 4. Processes control RPCs (`Handshake`, `Snapshot`, `SceneMeta`, `RayPick`, `ViewportConfig`, `AssetBlob`).
/// 5. Schedules due GUI viewport frames into `V2ExtractedFrame` (and handles `--screenshot` / `--max-frames`).
#[cfg(not(target_arch = "wasm32"))]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn v2_server_update_system(
    mut commands: Commands,
    mut state: ResMut<V2ServerState>,
    mut extracted: ResMut<V2ExtractedFrame>,
    mut sync: ResMut<SceneSyncState>,
    assets: V2ServerAssets,
    mut clear_color: ResMut<ClearColor>,
    mut quality: ResMut<QualityState>,
    mut gi: ResMut<GiBakeState>,
    mut vp_enabled: ResMut<ViewportEnabled>,
    gpu_handles: Res<V2SharedGpuHandles>,
    frame_count: Res<FrameCount>,
    mut exit_writer: MessageWriter<AppExit>,
    queries: V2ServerQueries,
) {
    let V2ServerAssets {
        mut meshes,
        mut materials,
        mut images,
        asset_server,
    } = assets;
    let V2ServerQueries {
        mut meta_set,
        mut transform_q,
        mut vis_q,
        mut cam_q,
        mut taa_q,
        mut anchor_q,
    } = queries;
    extracted.viewport_jobs.clear();
    extracted.sensor_batch = None;
    if state.is_stopping() {
        exit_writer.write(AppExit::Success);
        return;
    }
    let tick_start = Instant::now();

    let Some(world_root) = sync.world_root else {
        return;
    };

    if state.initial_defaults.is_none() {
        state.initial_defaults = Some(InitialRendererDefaults {
            tier: quality.tier,
            flags: quality.flags,
            gi_enabled: gi.enabled,
            exposure_ev: quality.exposure_ev,
            env_map_override: quality.env_map_override.clone(),
            ibl_intensity_override: quality.ibl_intensity_override,
            env_map_intensity: quality.env_map_intensity,
        });
    }

    if state.env_warmup_ticks > 0 {
        state.env_warmup_ticks -= 1;
    }

    // Create optional default viewport when --enable-default-viewport or --screenshot is requested
    if !state.default_viewport_created
        && (state.cfg.enable_default_viewport || state.cfg.screenshot_out.is_some())
    {
        state.default_viewport_created = true;
        let pose = state
            .cfg
            .camera_pose_override
            .map(euler_rpy_to_pose3d)
            .unwrap_or(Pose3d {
                px: 4.0,
                py: -3.0,
                pz: 2.5,
                qx: 0.0,
                qy: 0.2,
                qz: 0.9,
                qw: 0.38,
            });
        let cfg = ViewportConfig {
            client_id: 0,
            camera_id: 0,
            width: state.cfg.width,
            height: state.cfg.height,
            pixel_format: ShmPixelFormat::Rgba8Srgb as u32,
            requested_transport: TRANSPORT_SHM,
            visibility_mask: 0xFFFF_FFFF,
            camera_pose: pose,
            hfov: state.cfg.camera_hfov as f64,
            near_clip: 0.05,
            far_clip: 1000.0,
            is_orthographic: false,
            active: true,
            properties: Vec::new(),
        };
        let (dummy_tx, _dummy_rx) = bounded(1);
        let raw = encode_viewport_config(&cfg);
        state.handle_viewport_config(
            &raw,
            dummy_tx,
            &mut commands,
            &mut images,
            &mut quality,
            &gi,
            &mut transform_q,
            &mut cam_q,
        );
    }

    // 1. Drain disconnects & idle overlay client GC
    let disconnects: Vec<ClientDisconnect> = state
        .transport
        .as_ref()
        .map(|tr| {
            let mut out = Vec::new();
            while let Ok(s) = tr.disconnect_rx.try_recv() {
                if let Some(dc) = decode_client_disconnect(&s.data) {
                    out.push(dc);
                }
            }
            out
        })
        .unwrap_or_default();
    for dc in disconnects {
        state.remove_client(dc.client_id, &dc.namespace_prefix, &mut commands);
        sync.geometry_version = sync.geometry_version.wrapping_add(1);
    }

    if state.last_gc_check.elapsed() >= Duration::from_millis(500) {
        state.gc_timed_out_clients(&mut commands);
        state.last_gc_check = Instant::now();
    }

    // 1.5. Answer Handshake RPCs immediately without waiting for env_warmup_ticks or
    // structural flush ticks (Handshake mutates only client session metadata, never GPU state).
    let handshakes: Vec<PendingRpc> = state
        .transport
        .as_ref()
        .map(|tr| {
            let mut out = Vec::new();
            while let Ok(rpc) = tr.handshake_rx.try_recv() {
                out.push(rpc);
            }
            out
        })
        .unwrap_or_default();
    for rpc in handshakes {
        let prev_epoch = state.world_epoch;
        let rep = state.handle_handshake(&rpc.payload, &mut commands);
        if state.world_epoch != prev_epoch {
            sync.geometry_version = sync.geometry_version.wrapping_add(1);
            quality.dirty = true;
        }
        let _ = rpc.reply_tx.send(vec![rep]);
    }

    // 2. Drain ALL pending SceneDeltaBatch updates before any RPC or sensor execution
    let t_deltas = Instant::now();
    let deltas: Vec<SceneDeltaBatch> = state
        .transport
        .as_ref()
        .map(|tr| {
            let mut out = Vec::new();
            while let Ok(s) = tr.delta_rx.try_recv() {
                if let Some(b) = decode_scene_delta_batch(&s.data) {
                    out.push(b);
                }
            }
            out
        })
        .unwrap_or_default();

    // Snapshot pre-delta Bevy world matrices ONLY for nodes (and their descendants)
    // referenced by incoming TransformUpdates, so compute sensors & RayPick apply exact
    // same-tick world transforms without O(N) matrix/String work across static meshes.
    let mut moved_ids: HashSet<u64> = HashSet::new();
    for b in &deltas {
        for t in &b.transforms {
            moved_ids.insert(t.node_id);
        }
    }
    let old_node_mats: Vec<(String, u64, Mat4)> = if !moved_ids.is_empty() {
        let mut snap = Vec::new();
        for (ns_name, ns) in &state.namespaces {
            if !moved_ids.iter().any(|id| ns.nodes.contains_key(id)) {
                continue;
            }
            for (&nid, rec) in &ns.nodes {
                let mut affected = moved_ids.contains(&nid);
                if !affected {
                    let mut cur_parent = rec.spec.parent_id;
                    for _ in 0..16 {
                        if cur_parent == 0 {
                            break;
                        }
                        if moved_ids.contains(&cur_parent) {
                            affected = true;
                            break;
                        }
                        cur_parent = ns
                            .nodes
                            .get(&cur_parent)
                            .map(|p| p.spec.parent_id)
                            .unwrap_or(0);
                    }
                }
                if affected {
                    snap.push((ns_name.clone(), nid, state.compute_world_mat_bevy(ns_name, nid)));
                }
            }
        }
        snap
    } else {
        Vec::new()
    };

    let mut any_structural_change = false;
    let mut any_mesh_transform_changed = false;
    for batch in &deltas {
        let mut meta_q = meta_set.p1();
        let (sc, mc) = state.apply_delta_batch(
            batch,
            world_root,
            &mut commands,
            &mut meshes,
            &mut materials,
            &mut images,
            &asset_server,
            &mut clear_color,
            &mut quality,
            &mut sync,
            &mut transform_q,
            &mut vis_q,
            &mut meta_q,
            &mut cam_q,
        );
        any_structural_change |= sc;
        any_mesh_transform_changed |= mc;
    }
    if any_structural_change {
        state.last_structural_delta_at = Instant::now();
    }

    let mut tick_bvh_deltas: HashMap<(String, u64), Mat4> = HashMap::new();
    if any_mesh_transform_changed && !old_node_mats.is_empty() {
        for (ns_name, nid, old_mat) in old_node_mats {
            let new_mat = state.compute_world_mat_bevy(&ns_name, nid);
            if old_mat.abs_diff_eq(new_mat, 1e-6) {
                continue;
            }
            if old_mat.determinant().abs() > 1e-12 {
                tick_bvh_deltas.insert((ns_name, nid), new_mat * old_mat.inverse());
            }
        }
    }
    let deltas_us = t_deltas.elapsed().as_micros() as u64;

    // Only run a deferred flush tick when deltas actually spawned/despawned/reparented
    // ECS entities (or during cubemap GPU prefilter warmup). Pure TransformUpdates and
    // in-place sensor/viewport syncs apply on the exact same tick (raster via
    // PostUpdate::TransformPropagate, compute/RayPick via `tick_bvh_deltas`) with ZERO
    // wasted ticks!
    let cur_fc = frame_count.0;
    if (any_structural_change && state.consecutive_flush_ticks == 0)
        || (state.env_warmup_ticks >= 3 && state.consecutive_flush_ticks < 2)
    {
        state.consecutive_flush_ticks += 1;
        for ns in state.namespaces.values() {
            for s in ns.sensors.values() {
                for ce in s.all_cam_entities() {
                    if let Ok((mut cam, _, _)) = cam_q.get_mut(ce) {
                        if cam.is_active {
                            cam.is_active = false;
                        }
                    }
                }
            }
        }
        let (has_gui_xray, has_world_xray) = state.xray_layer_presence();
        for vp in state.viewports.values_mut() {
            if let Ok((mut cam, _, _)) = cam_q.get_mut(vp.cam_entity) {
                if cam.is_active != vp.active {
                    cam.is_active = vp.active;
                }
                if vp.active {
                    if taa_needs_reset_for_frame(vp.last_rendered_frame_count, cur_fc) {
                        if let Ok(mut taa) = taa_q.get_mut(vp.cam_entity) {
                            taa.reset = true;
                        }
                    }
                    vp.last_rendered_frame_count = Some(cur_fc);
                }
            }
            let vp_has_xray = has_world_xray
                || ((vp.config.visibility_mask & GZ_VISIBILITY_GUI) != 0 && has_gui_xray);
            if let Ok((mut ocam, _, _)) = cam_q.get_mut(vp.overlay_cam_entity) {
                let want_ov = vp.active && vp_has_xray;
                if ocam.is_active != want_ov {
                    ocam.is_active = want_ov;
                }
            }
        }
        return;
    }
    let flush_waited = state.consecutive_flush_ticks > 0;
    state.consecutive_flush_ticks = 0;

    // Keep ViewportEnabled in sync with actual active GUI viewports so headless
    // sensor-only sessions skip viewport-only PCSS shadow softening automatically.
    let has_active_vp_now = state.viewports.values().any(|vp| vp.active);
    if vp_enabled.0 != has_active_vp_now {
        vp_enabled.0 = has_active_vp_now;
        quality.dirty = true;
    }

    // Re-sync camera quality whenever QualityState changed (e.g. HDRI/ambient/exposure update)
    if quality.dirty {
        state.quality_sync_ver = state.quality_sync_ver.wrapping_add(1);
    }
    let q_ver = state.quality_sync_ver;
    for vp in state.viewports.values_mut() {
        if vp.synced_quality_ver != q_ver {
            let mut ec = commands.entity(vp.cam_entity);
            apply_v2_camera_quality(
                &mut ec,
                &quality,
                Some(&gi),
                true,
                false,
                vp.exposure_override,
                vp.tonemapper_override.as_deref(),
                false,
            );
            vp.synced_quality_ver = q_ver;
        }
    }
    for ns in state.namespaces.values_mut() {
        for s in ns.sensors.values_mut() {
            if s.synced_quality_ver != q_ver {
                let is_depth_only = s.spec.kind == SensorKind::DepthCamera
                    && (s.spec.output_mask & (SENSOR_OUT_RGB | SENSOR_OUT_RGBA)) == 0;
                let want_msaa = sensor_wants_msaa(&s.spec);
                for ce in s.all_cam_entities() {
                    let mut ec = commands.entity(ce);
                    apply_v2_camera_quality(
                        &mut ec,
                        &quality,
                        Some(&gi),
                        false,
                        is_depth_only,
                        None,
                        None,
                        want_msaa,
                    );
                }
                s.synced_quality_ver = q_ver;
            }
        }
    }

    // Helper to capture current mesh instances for BVH (used by RayPick + GPU Compute sensors)
    let collect_mesh_snaps = collect_v2_mesh_snaps;

    // 3. STRICT PRIORITY: Process pending SensorBatch RPCs before viewport frames!
    let mut next_sensor_batch: Option<DeferredSensorBatch> =
        state.deferred_sensor_batches.pop_front();
    if next_sensor_batch.is_none() {
        if let Some(rpc) = state
            .transport
            .as_ref()
            .and_then(|tr| tr.sensor_batch_rx.try_recv().ok())
        {
            if let Some(trig) = decode_sensor_batch_trigger(&rpc.payload) {
                next_sensor_batch = Some(DeferredSensorBatch {
                    trig,
                    reply_tx: rpc.reply_tx,
                    rx_at: rpc.rx_at,
                    is_inproc: rpc.is_inproc,
                });
            } else {
                let empty = SensorBatchResult {
                    world_epoch: state.world_epoch,
                    ..Default::default()
                };
                let _ = rpc.reply_tx.send(vec![encode_sensor_batch_result(&empty)]);
            }
        }
    }

    let mut sensor_batch_active_this_frame = false;

    if let Some(sb) = next_sensor_batch {
        state.touch_client(sb.trig.client_id);
        state.last_sensor_batch_at = Some(tick_start);

        // Check if any requested raster camera entity was just spawned this frame and isn't in ECS yet
        let mut need_defer = false;
        let mut has_compute = false;
        for item in &sb.trig.items {
            if let Some(ns_name) = state.find_sensor_ns_and_id(sb.trig.client_id, item.sensor_id) {
                if let Some(s) = state
                    .namespaces
                    .get(&ns_name)
                    .and_then(|ns| ns.sensors.get(&item.sensor_id))
                {
                    if matches!(
                        s.spec.kind,
                        SensorKind::GpuRays
                            | SensorKind::ThermalCamera
                            | SensorKind::SegmentationCamera
                            | SensorKind::BoundingBoxCamera
                    ) {
                        has_compute = true;
                    }
                    for ce in s.all_cam_entities() {
                        if cam_q.get(ce).is_err() {
                            need_defer = true;
                        }
                    }
                }
            }
        }

        if need_defer {
            // Newly spawned sensor camera materializes before next tick; retry immediately!
            state.deferred_sensor_batches.push_front(sb);
            sensor_batch_active_this_frame = true;
        } else {
            // Rebuild BVH once for all compute sensors in this batch
            let t_bvh = Instant::now();
            let prev_tlas_ver = state.bvh.tlas_version;
            if has_compute {
                let snaps = collect_mesh_snaps(&meta_set.p0(), &tick_bvh_deltas);
                state
                    .bvh
                    .rebuild_tlas_if_needed(sync.geometry_version, &meshes, &snaps);
            }
            let bvh_us = t_bvh.elapsed().as_micros() as u64;
            let tlas_rebuilt = state.bvh.tlas_version != prev_tlas_ver;

            let mut precomputed: Vec<(usize, SensorResultItem)> = Vec::new();
            let mut prepared_compute: Vec<V2ComputeSensorJob> = Vec::new();
            let mut raster_jobs: Vec<V2RasterSensorJob> = Vec::new();
            let mut activated_sensor_cams: HashSet<Entity> = HashSet::new();
            let mut compute_us: u64 = 0;
            let mut raster_setup_us: u64 = 0;

            for (item_idx, item) in sb.trig.items.iter().enumerate() {
                let Some(ns_name) = state.find_sensor_ns_and_id(sb.trig.client_id, item.sensor_id)
                else {
                    continue;
                };
                let spec_opt = state
                    .namespaces
                    .get(&ns_name)
                    .and_then(|ns| ns.sensors.get(&item.sensor_id))
                    .map(|s| s.spec.clone());
                let Some(spec) = spec_opt else { continue };

                match spec.kind {
                    SensorKind::GpuRays
                    | SensorKind::ThermalCamera
                    | SensorKind::SegmentationCamera
                    | SensorKind::BoundingBoxCamera => {
                        let tc = Instant::now();
                        if let Some(job) = state.prepare_compute_sensor_job(item_idx, &spec, item) {
                            prepared_compute.push(job);
                        }
                        compute_us += tc.elapsed().as_micros() as u64;
                    }
                    SensorKind::WideAngleCamera => {
                        let trs = Instant::now();
                        let out_mask = if item.output_mask != 0 {
                            item.output_mask
                        } else {
                            spec.output_mask
                        };
                        let w = if item.width > 0 { item.width } else { spec.width }.max(1);
                        let h = if item.height > 0 { item.height } else { spec.height }.max(1);
                        let rec = state
                            .namespaces
                            .get_mut(&ns_name)
                            .and_then(|ns| ns.sensors.get_mut(&item.sensor_id));
                        let Some(rec) = rec else { continue };
                        let Some(ref rig) = rec.cube_rig else { continue };

                        let lens = parse_wide_angle_lens(&rec.spec);
                        let need_back = lens.cutoff_angle >= 2.2 || lens.hfov >= 4.2;
                        let base_tf = gz_pose_to_bevy_camera_transform(&item.world_pose);
                        let rots = wide_angle_face_rotations();
                        let near = (rec.spec.near_clip as f32).clamp(0.002, 10.0);
                        let far = (rec.spec.far_clip as f32).max(near + 1.0) * 1.1;
                        let face_proj = Projection::Perspective(PerspectiveProjection {
                            fov: FRAC_PI_2,
                            aspect_ratio: 1.0,
                            near,
                            far,
                            ..default()
                        });
                        let new_layers = visibility_mask_to_render_layers(
                            effective_sensor_visibility_mask(rec.spec.visibility_mask),
                        );
                        let active_count = if need_back { 6 } else { 5 };
                        for fi in 0..active_count {
                            let fent = rig.face_cams[fi];
                            let ftf = Transform {
                                translation: base_tf.translation,
                                rotation: base_tf.rotation * rots[fi],
                                scale: Vec3::ONE,
                            };
                            if let Ok(mut tf) = transform_q.get_mut(fent) {
                                if *tf != ftf {
                                    *tf = ftf;
                                }
                            }
                            if let Ok((mut cam, mut proj, mut layers)) = cam_q.get_mut(fent) {
                                if !cam.is_active {
                                    cam.is_active = true;
                                }
                                if proj.get_clip_from_view() != face_proj.get_clip_from_view() {
                                    *proj = face_proj.clone();
                                }
                                if *layers != new_layers {
                                    *layers = new_layers.clone();
                                }
                            }
                            activated_sensor_cams.insert(fent);
                        }
                        let face_image_ids: [AssetId<Image>; 6] = [
                            rig.face_images[0].id(),
                            rig.face_images[1].id(),
                            rig.face_images[2].id(),
                            rig.face_images[3].id(),
                            rig.face_images[4].id(),
                            rig.face_images[5].id(),
                        ];
                        let bg = sensor_bg_color(&rec.spec).unwrap_or([0.0, 0.0, 0.0, 1.0]);
                        let padded_bpr = align_to_256(w * 4);
                        let wa_params = V2WideAngleParams {
                            width: w,
                            height: h,
                            row_stride_u32: padded_bpr / 4,
                            lens_fun: lens.fun,
                            c1: lens.c1 as f32,
                            c2: lens.c2 as f32,
                            c3: lens.c3 as f32,
                            f_eff: lens.f_eff as f32,
                            cut_radius: lens.cut_radius as f32,
                            bg_r: bg[0],
                            bg_g: bg[1],
                            bg_b: bg[2],
                        };
                        raster_jobs.push(V2RasterSensorJob {
                            item_index: item_idx,
                            sensor_id: rec.spec.sensor_id,
                            kind: rec.spec.kind,
                            cam_entity: rig.face_cams[4],
                            color_image_id: None,
                            wide_angle: Some(V2WideAngleJob {
                                face_image_ids,
                                params: wa_params,
                            }),
                            width: w,
                            height: h,
                            hfov: lens.hfov as f32,
                            fx: w as f32 * 0.5,
                            fy: h as f32 * 0.5,
                            cx: w as f32 * 0.5,
                            cy: h as f32 * 0.5,
                            near_plane: near,
                            depth_near: near,
                            depth_far: far,
                            output_mask: out_mask,
                            pixel_format: rec.spec.pixel_format,
                            want_rgb: true,
                            want_depth: false,
                            started_at: Instant::now(),
                        });
                        raster_setup_us += trs.elapsed().as_micros() as u64;
                    }
                    SensorKind::Camera
                    | SensorKind::DepthCamera
                    | SensorKind::RgbdCamera => {
                        let trs = Instant::now();
                        let out_mask = if item.output_mask != 0 {
                            item.output_mask
                        } else {
                            spec.output_mask
                        };
                        let w = if item.width > 0 { item.width } else { spec.width }.max(1);
                        let h = if item.height > 0 { item.height } else { spec.height }.max(1);

                        let want_depth = matches!(
                            spec.kind,
                            SensorKind::DepthCamera | SensorKind::RgbdCamera
                        ) && (out_mask == 0 || (out_mask & SENSOR_OUT_DEPTH) != 0);
                        let want_rgb = match spec.kind {
                            SensorKind::Camera => true,
                            SensorKind::RgbdCamera => {
                                out_mask == 0
                                    || (out_mask & (SENSOR_OUT_RGB | SENSOR_OUT_RGBA)) != 0
                            }
                            SensorKind::DepthCamera => {
                                (out_mask & (SENSOR_OUT_RGB | SENSOR_OUT_RGBA)) != 0
                            }
                            _ => false,
                        };

                        let rec = state
                            .namespaces
                            .get_mut(&ns_name)
                            .and_then(|ns| ns.sensors.get_mut(&item.sensor_id));
                        let Some(rec) = rec else { continue };
                        let Some(cam_ent) = rec.cam_entity else { continue };

                        // Dynamic resize if requested dimensions differ
                        if rec.spec.width != w || rec.spec.height != h {
                            let new_img = create_rgba_render_image(&mut images, w, h);
                            rec.color_image = Some(new_img.clone());
                            rec.spec.width = w;
                            rec.spec.height = h;
                            rec.color_target_active = true;
                            commands
                                .entity(cam_ent)
                                .insert(RenderTarget::Image(ImageRenderTarget::from(new_img)));
                        }

                        if want_rgb {
                            if !rec.color_target_active {
                                if let Some(ref handle) = rec.color_image {
                                    commands
                                        .entity(cam_ent)
                                        .remove::<DepthPrepass>()
                                        .insert(RenderTarget::Image(ImageRenderTarget::from(
                                            handle.clone(),
                                        )));
                                    rec.color_target_active = true;
                                }
                            }
                        } else if rec.color_target_active {
                            commands
                                .entity(cam_ent)
                                .insert((
                                    RenderTarget::None {
                                        size: UVec2::new(w, h),
                                    },
                                    DepthPrepass,
                                ));
                            rec.color_target_active = false;
                        }

                        let new_tf = gz_pose_to_bevy_camera_transform(&item.world_pose);
                        if let Ok(mut tf) = transform_q.get_mut(cam_ent) {
                            if *tf != new_tf {
                                *tf = new_tf;
                            }
                        }
                        let near = rec.near_plane as f64;
                        let far = (rec.spec.far_clip.max(rec.spec.depth_far)).max(near + 1.0) * 1.1;
                        let (new_proj, [fx, fy, cx, cy]) =
                            make_sensor_camera_projection(&rec.spec, w, h, near, far);
                        if let Ok((mut cam, mut proj, mut layers)) = cam_q.get_mut(cam_ent) {
                            if !cam.is_active {
                                cam.is_active = true;
                            }
                            if proj.get_clip_from_view() != new_proj.get_clip_from_view() {
                                *proj = new_proj;
                            }
                            let new_layers = visibility_mask_to_render_layers(
                                effective_sensor_visibility_mask(rec.spec.visibility_mask),
                            );
                            if *layers != new_layers {
                                *layers = new_layers;
                            }
                        }
                        activated_sensor_cams.insert(cam_ent);

                        let depth_near = if rec.spec.depth_near > 0.0 {
                            rec.spec.depth_near as f32
                        } else {
                            (rec.spec.near_clip as f32).max(1e-3)
                        };
                        let depth_far = if rec.spec.depth_far > depth_near as f64 {
                            rec.spec.depth_far as f32
                        } else {
                            (rec.spec.far_clip as f32).max(depth_near + 0.1)
                        };
                        raster_jobs.push(V2RasterSensorJob {
                            item_index: item_idx,
                            sensor_id: rec.spec.sensor_id,
                            kind: rec.spec.kind,
                            cam_entity: cam_ent,
                            color_image_id: if want_rgb {
                                rec.color_image.as_ref().map(|h| h.id())
                            } else {
                                None
                            },
                            wide_angle: None,
                            width: w,
                            height: h,
                            hfov: (rec.spec.hfov as f32).clamp(0.05, 3.10),
                            fx,
                            fy,
                            cx,
                            cy,
                            near_plane: rec.near_plane,
                            depth_near,
                            depth_far,
                            output_mask: out_mask,
                            pixel_format: rec.spec.pixel_format,
                            want_rgb,
                            want_depth,
                            started_at: Instant::now(),
                        });
                        raster_setup_us += trs.elapsed().as_micros() as u64;
                    }
                }
            }

            // Deactivate any untriggered sensor cameras (only mutate when changing)
            for ns in state.namespaces.values() {
                for s in ns.sensors.values() {
                    for ce in s.all_cam_entities() {
                        if !activated_sensor_cams.contains(&ce) {
                            if let Ok((mut cam, _, _)) = cam_q.get_mut(ce) {
                                if cam.is_active {
                                    cam.is_active = false;
                                }
                            }
                        }
                    }
                }
            }

            let batch_pools = state.sensor_pools_for(sb.is_inproc, sb.trig.client_id);
            let wake_us = tick_start.saturating_duration_since(sb.rx_at).as_micros() as u64;
            if raster_jobs.is_empty() {
                // Pure compute sensor batch (GpuRays / Thermal / Segmentation) -> run & reply IMMEDIATELY!
                let n_compute = prepared_compute.len();
                let tc = Instant::now();
                for job in &prepared_compute {
                    let r = state.execute_compute_job(job, &gpu_handles, &batch_pools);
                    precomputed.push((job.item_index, r));
                }
                compute_us += tc.elapsed().as_micros() as u64;
                precomputed.sort_by_key(|(idx, _)| *idx);
                let result = SensorBatchResult {
                    world_epoch: state.world_epoch,
                    batch_seq: sb.trig.batch_seq,
                    sim_time: sb.trig.sim_time,
                    results: precomputed.into_iter().map(|(_, r)| r).collect(),
                };
                let t_enc = Instant::now();
                let encoded = encode_sensor_batch_result(&result);
                let enc_us = t_enc.elapsed().as_micros() as u64;
                if sensor_prof_enabled() {
                    sensor_prof_record_stage(SensorBatchProfSample {
                        update_done_at: None,
                        wake_us,
                        deltas_us,
                        bvh_us,
                        compute_us,
                        raster_setup_us,
                        sync_overrides_us: 0,
                        render_graph_us: 0,
                        gpu_submit_us: 0,
                        gpu_wait_us: 0,
                        cpu_unpack_us: 0,
                        proto_encode_us: enc_us,
                        payload_bytes: encoded.len(),
                        n_raster: 0,
                        n_compute,
                        vp_active: 0,
                        flush_waited,
                        tlas_rebuilt,
                    });
                }
                let _ = sb.reply_tx.send(vec![encoded]);
            } else {
                // Combined raster + compute batch: pipeline up to 1 GPU compute sensor
                // (the common Lidar + Camera/RGB-D case) into `v2_render_finish_system`'s
                // single CommandEncoder & single `poll(Wait)` so compute NEVER stalls `Update`
                // waiting for the previous frame's viewport GPU work!
                let n_raster = raster_jobs.len();
                let n_compute = prepared_compute.len();
                let mut pipelined_compute: Vec<V2ComputeSensorJob> = Vec::new();
                if !prepared_compute.is_empty() {
                    // Run any CPU-required jobs (e.g. ThermalCamera with heat-signature textures) first
                    let mut gpu_eligible: Vec<V2ComputeSensorJob> =
                        Vec::with_capacity(prepared_compute.len());
                    let tc_cpu = Instant::now();
                    for job in prepared_compute {
                        if job.force_cpu_trace {
                            let r = state.execute_compute_job(&job, &gpu_handles, &batch_pools);
                            precomputed.push((job.item_index, r));
                        } else {
                            gpu_eligible.push(job);
                        }
                    }
                    compute_us += tc_cpu.elapsed().as_micros() as u64;

                    let can_gpu = gpu_handles.0.get().is_some();
                    if can_gpu && !gpu_eligible.is_empty() {
                        // Upload BLAS/TLAS non-blockingly now (0 µs when cached)
                        if let Some((dev, queue)) = gpu_handles.0.get() {
                            if let Ok(mut rt) = state.rt_gpu.lock() {
                                rt.upload_bvh_if_needed(dev.wgpu_device(), queue, &state.bvh);
                            }
                        }
                        // Pipeline the last compute job into RenderGraph::Finish; run any extras immediately
                        let last = gpu_eligible.pop().unwrap();
                        if !gpu_eligible.is_empty() {
                            let tc = Instant::now();
                            for extra in &gpu_eligible {
                                let r = state.execute_compute_job(extra, &gpu_handles, &batch_pools);
                                precomputed.push((extra.item_index, r));
                            }
                            compute_us += tc.elapsed().as_micros() as u64;
                        }
                        pipelined_compute.push(last);
                    } else if !gpu_eligible.is_empty() {
                        let tc = Instant::now();
                        for job in &gpu_eligible {
                            let r = state.execute_compute_job(job, &gpu_handles, &batch_pools);
                            precomputed.push((job.item_index, r));
                        }
                        compute_us += tc.elapsed().as_micros() as u64;
                    }
                }
                let prof = if sensor_prof_enabled() {
                    Some(SensorBatchProfSample {
                        update_done_at: None,
                        wake_us,
                        deltas_us,
                        bvh_us,
                        compute_us,
                        raster_setup_us,
                        sync_overrides_us: 0,
                        render_graph_us: 0,
                        gpu_submit_us: 0,
                        gpu_wait_us: 0,
                        cpu_unpack_us: 0,
                        proto_encode_us: 0,
                        payload_bytes: 0,
                        n_raster,
                        n_compute,
                        vp_active: 0,
                        flush_waited,
                        tlas_rebuilt,
                    })
                } else {
                    None
                };
                let reply_buf_pool = state
                    .transport
                    .as_ref()
                    .map(|tr| tr.reply_buf_pool.clone());
                extracted.sensor_batch = Some(V2PendingRasterBatch {
                    world_epoch: state.world_epoch,
                    batch_seq: sb.trig.batch_seq,
                    sim_time: sb.trig.sim_time,
                    total_items: sb.trig.items.len(),
                    precomputed,
                    compute_jobs: pipelined_compute,
                    rt_gpu: state.rt_gpu.clone(),
                    sensor_pools: batch_pools,
                    raster_jobs,
                    reply_tx: sb.reply_tx,
                    reply_buf_pool,
                    prof,
                });
                sensor_batch_active_this_frame = true;
            }
        }
    } else {
        // No sensor batch this tick -> ensure all sensor cameras are idle
        for ns in state.namespaces.values() {
            for s in ns.sensors.values() {
                for ce in s.all_cam_entities() {
                    if let Ok((mut cam, _, _)) = cam_q.get_mut(ce) {
                        if cam.is_active {
                            cam.is_active = false;
                        }
                    }
                }
            }
        }
    }

    // 4. Process control RPCs (preempted if a high-priority sensor batch arrived)
    while let Some(rpc) = {
        let has_sensor = state
            .transport
            .as_ref()
            .is_some_and(|tr| !tr.sensor_batch_rx.is_empty());
        if has_sensor {
            None
        } else {
            state
                .transport
                .as_ref()
                .and_then(|tr| tr.ctrl_rpc_rx.try_recv().ok())
        }
    } {
        // Drain any newly arrived deltas before answering RayPick/SceneMeta/Snapshot
        let extra_deltas: Vec<SceneDeltaBatch> = state
            .transport
            .as_ref()
            .map(|tr| {
                let mut out = Vec::new();
                while let Ok(s) = tr.delta_rx.try_recv() {
                    if let Some(b) = decode_scene_delta_batch(&s.data) {
                        out.push(b);
                    }
                }
                out
            })
            .unwrap_or_default();
        for batch in &extra_deltas {
            let mut meta_q = meta_set.p1();
            state.apply_delta_batch(
                batch,
                world_root,
                &mut commands,
                &mut meshes,
                &mut materials,
                &mut images,
                &asset_server,
                &mut clear_color,
                &mut quality,
                &mut sync,
                &mut transform_q,
                &mut vis_q,
                &mut meta_q,
                &mut cam_q,
            );
        }

        match rpc.kind {
            RpcKind::Handshake => {
                let prev_epoch = state.world_epoch;
                let rep = state.handle_handshake(&rpc.payload, &mut commands);
                if state.world_epoch != prev_epoch {
                    sync.geometry_version = sync.geometry_version.wrapping_add(1);
                    quality.dirty = true;
                }
                let _ = rpc.reply_tx.send(vec![rep]);
            }
            RpcKind::Snapshot => {
                let chunks = state.handle_snapshot(&rpc.payload);
                let _ = rpc.reply_tx.send(chunks);
            }
            RpcKind::SceneMeta => {
                let rep = state.handle_scene_meta(
                    &rpc.payload,
                    &meshes,
                    &meta_set.p0(),
                    &tick_bvh_deltas,
                );
                let _ = rpc.reply_tx.send(vec![rep]);
            }
            RpcKind::AssetBlob => {
                let rep = state.handle_asset_blob(&rpc.payload);
                let _ = rpc.reply_tx.send(vec![rep]);
            }
            RpcKind::RayPick => {
                let snaps = collect_mesh_snaps(&meta_set.p0(), &tick_bvh_deltas);
                let rep = state.handle_ray_pick(
                    &rpc.payload,
                    sync.geometry_version,
                    &meshes,
                    &snaps,
                );
                let _ = rpc.reply_tx.send(vec![rep]);
            }
            RpcKind::ViewportConfig => {
                state.handle_viewport_config(
                    &rpc.payload,
                    rpc.reply_tx,
                    &mut commands,
                    &mut images,
                    &mut quality,
                    &gi,
                    &mut transform_q,
                    &mut cam_q,
                );
            }
            RpcKind::RendererSettings => {
                let rep = state.handle_renderer_settings(
                    &rpc.payload,
                    &mut quality,
                    &mut gi,
                    &mut images,
                );
                let _ = rpc.reply_tx.send(vec![rep]);
            }
            RpcKind::SensorBatch => {}
        }
    }

    // Re-sync camera quality immediately if any control RPC (e.g. RendererSettings) updated it
    let q_ver_post = state.quality_sync_ver;
    for vp in state.viewports.values_mut() {
        if vp.synced_quality_ver != q_ver_post {
            let mut ec = commands.entity(vp.cam_entity);
            apply_v2_camera_quality(
                &mut ec,
                &quality,
                Some(&gi),
                true,
                false,
                vp.exposure_override,
                vp.tonemapper_override.as_deref(),
                false,
            );
            vp.synced_quality_ver = q_ver_post;
        }
    }
    for ns in state.namespaces.values_mut() {
        for s in ns.sensors.values_mut() {
            if s.synced_quality_ver != q_ver_post {
                let is_depth_only = s.spec.kind == SensorKind::DepthCamera
                    && (s.spec.output_mask & (SENSOR_OUT_RGB | SENSOR_OUT_RGBA)) == 0;
                let want_msaa = sensor_wants_msaa(&s.spec);
                for ce in s.all_cam_entities() {
                    let mut ec = commands.entity(ce);
                    apply_v2_camera_quality(
                        &mut ec,
                        &quality,
                        Some(&gi),
                        false,
                        is_depth_only,
                        None,
                        None,
                        want_msaa,
                    );
                }
                s.synced_quality_ver = q_ver_post;
            }
        }
    }

    // 5. Schedule active viewports.
    //
    // CRITICAL: Never set `cam.is_active = false` on an active viewport when the
    // loop woke early for a control RPC (e.g. 10 Hz `SceneMeta`) or a raster
    // `SensorBatch` (which renders to its own independent `RenderTarget::Image`
    // and replies in `v2_render_finish_system` Step 2 before Step 3 submits the
    // non-blocking async viewport copy). Deactivating `V2ViewportCamera` for even
    // a single Bevy tick advances `FrameCount` without rendering the viewport,
    // breaking TAA's `FrameCount % 2` history ping-pong (10 Hz jitter spikes) AND
    // causing Bevy 0.20's `prepare_clusters_for_gpu_clustering` to evict the
    // view's `ViewClusteringReadbackData` (blinking all local spot/point lights
    // off for 3 frames while GPU cluster buffers re-grow).
    let now = Instant::now();
    let frame_interval = if state.cfg.target_fps > 0.0 {
        Duration::from_secs_f64(1.0 / state.cfg.target_fps.clamp(1.0, 1000.0))
    } else {
        Duration::ZERO
    };
    let mut rendered_any_vp = false;

    // Mirror primary viewport pose/projection onto the anchor MainViewportCamera (for PCSS/ShadowLod)
    if let Some(primary) = state.viewports.values().find(|vp| vp.active) {
        if let Ok((mut atf, mut aproj)) = anchor_q.single_mut() {
            let new_atf = gz_pose_to_bevy_camera_transform(&primary.config.camera_pose);
            if *atf != new_atf {
                *atf = new_atf;
            }
            let new_aproj = make_camera_projection(
                primary.width,
                primary.height,
                primary.config.hfov,
                primary.config.near_clip,
                primary.config.far_clip,
                primary.config.is_orthographic,
            );
            if aproj.get_clip_from_view() != new_aproj.get_clip_from_view() {
                *aproj = new_aproj;
            }
        }
    }

    // Check auto-screenshot readiness (wait until scene nodes have arrived and GI settled)
    let mut screenshot_this_frame: Option<PathBuf> = None;
    if let Some(spath) = state.cfg.screenshot_out.clone() {
        let has_scene = state.namespaces.values().any(|ns| !ns.nodes.is_empty());
        let cur_frames = state.total_viewport_frames.load(Ordering::Acquire);
        if has_scene && gi.settled() {
            let start = *state.screenshot_start_frame.get_or_insert(cur_frames);
            if !state.screenshot_requested
                && cur_frames.saturating_sub(start) >= state.cfg.screenshot_after_frames
            {
                state.screenshot_requested = true;
                screenshot_this_frame = Some(spath);
            }
        } else if !state.screenshot_requested {
            state.screenshot_start_frame = None;
        }
    }

    let vp_uses_taa = (quality.flags & QUALITY_SSAO) != 0;
    let next_vp_tick = state.next_viewport_tick;
    let (has_gui_xray, has_world_xray) = state.xray_layer_presence();
    for (&key, vp) in state.viewports.iter_mut() {
        // When TAA is inactive (Low/Medium) and GPU light clustering is disabled,
        // pace the GUI viewport to `target_fps` during high-rate sensor bursts so
        // 120–250 Hz sensor ticks do not trigger redundant 1280×720 viewport renders.
        let vp_due = vp_uses_taa
            || !sensor_batch_active_this_frame
            || vp.pending_config_reply.is_some()
            || screenshot_this_frame.is_some()
            || frame_interval.is_zero()
            || now + Duration::from_micros(500) >= next_vp_tick;
        let should_render = vp.active && vp_due;
        let vp_has_xray = has_world_xray
            || ((vp.config.visibility_mask & GZ_VISIBILITY_GUI) != 0 && has_gui_xray);

        if let Ok((mut cam, _, _)) = cam_q.get_mut(vp.cam_entity) {
            cam.is_active = should_render;
        } else if should_render {
            // Newly spawned viewport camera isn't queryable yet; it will render on the very next tick!
            continue;
        }
        if let Ok((mut ocam, _, _)) = cam_q.get_mut(vp.overlay_cam_entity) {
            ocam.is_active = should_render && vp_has_xray;
        }

        if should_render {
            // Bevy's TAA selects read/write history buffers by `FrameCount % 2` and
            // evicts unused `TextureCache` entries after 3 inactive ticks. If this
            // viewport did not render on the immediately preceding `FrameCount`
            // (e.g. first frame after creation, resize, or unpause), reset TAA
            // history cleanly so it never blends against a stale/wrong-parity
            // or evicted texture.
            if taa_needs_reset_for_frame(vp.last_rendered_frame_count, cur_fc) {
                if let Ok(mut taa) = taa_q.get_mut(vp.cam_entity) {
                    taa.reset = true;
                }
            }
            vp.last_rendered_frame_count = Some(cur_fc);

            let sync_reply = vp.pending_config_reply.take();
            let shot = screenshot_this_frame.take();
            extracted.viewport_jobs.push(V2ViewportRenderJob {
                key: (key.client_id, key.camera_id),
                camera_id: vp.camera_id,
                generation: vp.generation,
                width: vp.width,
                height: vp.height,
                pixel_format: vp.pixel_format,
                color_image_id: vp.color_image.id(),
                shm_writer: vp.shm_writer.clone(),
                notify_pub: vp.notify_pub.clone(),
                frame_id_counter: vp.frame_id.clone(),
                fps_state: vp.fps_state.clone(),
                sync_reply,
                screenshot_out: shot,
                started_at: tick_start,
            });
            rendered_any_vp = true;
        }
    }

    if rendered_any_vp && !frame_interval.is_zero() {
        if now + Duration::from_micros(500) < state.next_viewport_tick {
            // Woke early for an urgent RPC / SensorBatch and rendered the viewport
            // to preserve TAA + GPU light-clustering continuity; pace the next
            // tick a full interval from now to avoid a back-to-back duplicate frame.
            state.next_viewport_tick = now + frame_interval;
        } else {
            let next = state.next_viewport_tick + frame_interval;
            state.next_viewport_tick = if next < now { now + frame_interval } else { next };
        }
    } else if sensor_batch_active_this_frame && !frame_interval.is_zero() && state.next_viewport_tick < now {
        // Drop stale viewport deadlines accumulated during headless sensor lockstep bursts
        state.next_viewport_tick = now;
    }

    let vp_job_count = extracted.viewport_jobs.len();
    if let Some(ref mut sb) = extracted.sensor_batch {
        if let Some(ref mut p) = sb.prof {
            p.vp_active = vp_job_count;
            p.update_done_at = Some(Instant::now());
            PROF_T_UPDATE_END.store(prof_now_ns(), Ordering::Relaxed);
        }
    }

    // Check exit conditions (--max-frames or --exit-after-screenshot)
    if state.cfg.exit_after_screenshot && state.screenshot_saved.load(Ordering::Acquire) {
        info!("[bevy-v2] Screenshot saved; exiting cleanly.");
        exit_writer.write(AppExit::Success);
    } else if state.cfg.max_frames > 0
        && state.total_viewport_frames.load(Ordering::Acquire) >= state.cfg.max_frames
    {
        info!("[bevy-v2] Reached max_frames={}; exiting cleanly.", state.cfg.max_frames);
        exit_writer.write(AppExit::Success);
    }
}

/// Main Protocol v2 update loop on `wasm32-unknown-unknown` (WebSocket OR
/// `SharedArrayBuffer` transport + direct `<canvas>` rendering + non-blocking
/// async WebGPU raster & compute sensors).
#[cfg(target_arch = "wasm32")]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn v2_server_update_system(
    mut commands: Commands,
    mut state: ResMut<V2ServerState>,
    mut sync: ResMut<SceneSyncState>,
    mut extracted_sensors: ResMut<V2WasmExtractedSensors>,
    gpu_handles: Res<V2SharedGpuHandles>,
    assets: V2ServerAssets,
    mut clear_color: ResMut<ClearColor>,
    mut quality: ResMut<QualityState>,
    mut gi: ResMut<GiBakeState>,
    mut vp_enabled: ResMut<ViewportEnabled>,
    mut web_assets: ResMut<WebAssetQueue>,
    queries: V2ServerQueries,
) {
    let V2ServerAssets {
        mut meshes,
        mut materials,
        mut images,
        asset_server,
    } = assets;
    let V2ServerQueries {
        mut meta_set,
        mut transform_q,
        mut vis_q,
        mut cam_q,
    } = queries;

    extracted_sensors.sensor_batch = None;

    let Some(world_root) = sync.world_root else {
        return;
    };

    if state.initial_defaults.is_none() {
        state.initial_defaults = Some(InitialRendererDefaults {
            tier: quality.tier,
            flags: quality.flags,
            gi_enabled: gi.enabled,
            exposure_ev: quality.exposure_ev,
            env_map_override: quality.env_map_override.clone(),
            ibl_intensity_override: quality.ibl_intensity_override,
            env_map_intensity: quality.env_map_intensity,
        });
    }

    if state.env_warmup_ticks > 0 {
        state.env_warmup_ticks -= 1;
    }
    if !vp_enabled.0 {
        vp_enabled.0 = true;
    }

    // 0. Poll lock-free SharedArrayBuffer `sim_to_ren` control ring (no-op in WS mode)
    if let Some(ref mut tr) = state.transport {
        tr.poll_incoming();
    }

    // 1. Drain disconnects & idle overlay client GC
    let disconnects: Vec<ClientDisconnect> = state
        .transport
        .as_ref()
        .map(|tr| {
            let mut out = Vec::new();
            while let Ok(s) = tr.disconnect_rx.try_recv() {
                if let Some(dc) = decode_client_disconnect(&s.data) {
                    out.push(dc);
                }
            }
            out
        })
        .unwrap_or_default();
    for dc in disconnects {
        state.remove_client(dc.client_id, &dc.namespace_prefix, &mut commands);
        sync.geometry_version = sync.geometry_version.wrapping_add(1);
    }

    if state.last_gc_check.elapsed() >= Duration::from_millis(500) {
        state.gc_timed_out_clients(&mut commands);
        state.last_gc_check = Instant::now();
    }

    // 2. Drain ALL pending SceneDeltaBatch updates before any sensor batch or RPC
    let deltas: Vec<SceneDeltaBatch> = state
        .transport
        .as_ref()
        .map(|tr| {
            let mut out = Vec::new();
            while let Ok(s) = tr.delta_rx.try_recv() {
                if let Some(b) = decode_scene_delta_batch(&s.data) {
                    out.push(b);
                }
            }
            out
        })
        .unwrap_or_default();

    // Snapshot pre-delta Bevy world matrices ONLY for nodes (and descendants) referenced by
    // incoming TransformUpdates so same-tick compute sensors & RayPick see exact poses.
    let mut moved_ids: HashSet<u64> = HashSet::new();
    for b in &deltas {
        for t in &b.transforms {
            moved_ids.insert(t.node_id);
        }
    }
    let old_node_mats: Vec<(String, u64, Mat4)> = if !moved_ids.is_empty() {
        let mut snap = Vec::new();
        for (ns_name, ns) in &state.namespaces {
            if !moved_ids.iter().any(|id| ns.nodes.contains_key(id)) {
                continue;
            }
            for (&nid, rec) in &ns.nodes {
                let mut affected = moved_ids.contains(&nid);
                if !affected {
                    let mut cur_parent = rec.spec.parent_id;
                    for _ in 0..16 {
                        if cur_parent == 0 {
                            break;
                        }
                        if moved_ids.contains(&cur_parent) {
                            affected = true;
                            break;
                        }
                        cur_parent = ns
                            .nodes
                            .get(&cur_parent)
                            .map(|p| p.spec.parent_id)
                            .unwrap_or(0);
                    }
                }
                if affected {
                    snap.push((ns_name.clone(), nid, state.compute_world_mat_bevy(ns_name, nid)));
                }
            }
        }
        snap
    } else {
        Vec::new()
    };

    let mut any_structural_change = false;
    let mut any_mesh_transform_changed = false;
    for batch in &deltas {
        let mut meta_q = meta_set.p1();
        let (sc, mc) = state.apply_delta_batch(
            batch,
            world_root,
            &mut commands,
            &mut meshes,
            &mut materials,
            &mut images,
            &asset_server,
            &mut clear_color,
            &mut quality,
            &mut sync,
            &mut transform_q,
            &mut vis_q,
            &mut meta_q,
            &mut cam_q,
            &mut web_assets,
        );
        any_structural_change |= sc;
        any_mesh_transform_changed |= mc;
    }
    if any_structural_change {
        state.last_structural_delta_at = Instant::now();
    }

    let mut tick_bvh_deltas: HashMap<(String, u64), Mat4> = HashMap::new();
    if any_mesh_transform_changed && !old_node_mats.is_empty() {
        for (ns_name, nid, old_mat) in old_node_mats {
            let new_mat = state.compute_world_mat_bevy(&ns_name, nid);
            if old_mat.abs_diff_eq(new_mat, 1e-6) {
                continue;
            }
            if old_mat.determinant().abs() > 1e-12 {
                tick_bvh_deltas.insert((ns_name, nid), new_mat * old_mat.inverse());
            }
        }
    }

    // Re-sync sensor camera quality whenever QualityState changed
    if quality.dirty {
        state.quality_sync_ver = state.quality_sync_ver.wrapping_add(1);
    }
    let q_ver = state.quality_sync_ver;
    for ns in state.namespaces.values_mut() {
        for s in ns.sensors.values_mut() {
            if s.synced_quality_ver != q_ver {
                let is_depth_only = s.spec.kind == SensorKind::DepthCamera
                    && (s.spec.output_mask & (SENSOR_OUT_RGB | SENSOR_OUT_RGBA)) == 0;
                let want_msaa = sensor_wants_msaa(&s.spec);
                for ce in s.all_cam_entities() {
                    let mut ec = commands.entity(ce);
                    apply_v2_camera_quality(
                        &mut ec,
                        &quality,
                        Some(&gi),
                        false,
                        is_depth_only,
                        None,
                        None,
                        want_msaa,
                    );
                }
                s.synced_quality_ver = q_ver;
            }
        }
    }

    // 3. STRICT PRIORITY: Process pending SensorBatch RPCs (async WebGPU readback, zero stall!)
    let mut next_sensor_batch: Option<DeferredSensorBatch> =
        state.deferred_sensor_batches.pop_front();
    if next_sensor_batch.is_none() {
        if let Some(rpc) = state
            .transport
            .as_ref()
            .and_then(|tr| tr.sensor_batch_rx.try_recv().ok())
        {
            if let Some(trig) = decode_sensor_batch_trigger(&rpc.payload) {
                next_sensor_batch = Some(DeferredSensorBatch {
                    trig,
                    reply_tx: rpc.reply_tx,
                    rx_at: rpc.rx_at,
                    is_inproc: rpc.is_inproc,
                });
            } else {
                let empty = SensorBatchResult {
                    world_epoch: state.world_epoch,
                    ..Default::default()
                };
                let _ = rpc.reply_tx.send(vec![encode_sensor_batch_result(&empty)]);
            }
        }
    }

    if let Some(sb) = next_sensor_batch {
        state.touch_client(sb.trig.client_id);

        // If structural deltas spawned nodes/sensors on this exact tick OR any requested raster
        // sensor camera hasn't materialized in ECS yet, defer 1 tick so Commands flush cleanly.
        let mut need_defer = any_structural_change;
        let mut has_compute = false;
        for item in &sb.trig.items {
            if let Some(ns_name) = state.find_sensor_ns_and_id(sb.trig.client_id, item.sensor_id) {
                if let Some(s) = state
                    .namespaces
                    .get(&ns_name)
                    .and_then(|ns| ns.sensors.get(&item.sensor_id))
                {
                    if matches!(
                        s.spec.kind,
                        SensorKind::GpuRays
                            | SensorKind::ThermalCamera
                            | SensorKind::SegmentationCamera
                            | SensorKind::BoundingBoxCamera
                    ) {
                        has_compute = true;
                    }
                    for ce in s.all_cam_entities() {
                        if cam_q.get(ce).is_err() {
                            need_defer = true;
                        }
                    }
                }
            }
        }

        if need_defer {
            state.deferred_sensor_batches.push_front(sb);
            for ns in state.namespaces.values() {
                for s in ns.sensors.values() {
                    for ce in s.all_cam_entities() {
                        if let Ok((mut cam, _, _)) = cam_q.get_mut(ce) {
                            if cam.is_active {
                                cam.is_active = false;
                            }
                        }
                    }
                }
            }
        } else {
            state.last_sensor_batch_seq = sb.trig.batch_seq;

            if has_compute {
                let snaps = collect_v2_mesh_snaps(&meta_set.p0(), &tick_bvh_deltas);
                state
                    .bvh
                    .rebuild_tlas_if_needed(sync.geometry_version, &meshes, &snaps);
            }

            let precomputed: Vec<(usize, SensorResultItem)> = Vec::new();
            let mut prepared_compute: Vec<V2ComputeSensorJob> = Vec::new();
            let mut raster_jobs: Vec<V2RasterSensorJob> = Vec::new();
            let mut activated_sensor_cams: HashSet<Entity> = HashSet::new();

            for (item_idx, item) in sb.trig.items.iter().enumerate() {
                let Some(ns_name) = state.find_sensor_ns_and_id(sb.trig.client_id, item.sensor_id)
                else {
                    continue;
                };
                let spec_opt = state
                    .namespaces
                    .get(&ns_name)
                    .and_then(|ns| ns.sensors.get(&item.sensor_id))
                    .map(|s| s.spec.clone());
                let Some(spec) = spec_opt else { continue };

                match spec.kind {
                    SensorKind::GpuRays
                    | SensorKind::ThermalCamera
                    | SensorKind::SegmentationCamera
                    | SensorKind::BoundingBoxCamera => {
                        if let Some(job) = state.prepare_compute_sensor_job(item_idx, &spec, item) {
                            prepared_compute.push(job);
                        }
                    }
                    SensorKind::WideAngleCamera => {
                        let out_mask = if item.output_mask != 0 {
                            item.output_mask
                        } else {
                            spec.output_mask
                        };
                        let w = if item.width > 0 { item.width } else { spec.width }.max(1);
                        let h = if item.height > 0 { item.height } else { spec.height }.max(1);
                        let rec = state
                            .namespaces
                            .get_mut(&ns_name)
                            .and_then(|ns| ns.sensors.get_mut(&item.sensor_id));
                        let Some(rec) = rec else { continue };
                        let Some(ref rig) = rec.cube_rig else { continue };

                        let lens = parse_wide_angle_lens(&rec.spec);
                        let need_back = lens.cutoff_angle >= 2.2 || lens.hfov >= 4.2;
                        let base_tf = gz_pose_to_bevy_camera_transform(&item.world_pose);
                        let rots = wide_angle_face_rotations();
                        let near = (rec.spec.near_clip as f32).clamp(0.002, 10.0);
                        let far = (rec.spec.far_clip as f32).max(near + 1.0) * 1.1;
                        let face_proj = Projection::Perspective(PerspectiveProjection {
                            fov: FRAC_PI_2,
                            aspect_ratio: 1.0,
                            near,
                            far,
                            ..default()
                        });
                        let new_layers = visibility_mask_to_render_layers(
                            effective_sensor_visibility_mask(rec.spec.visibility_mask),
                        );
                        let active_count = if need_back { 6 } else { 5 };
                        for fi in 0..active_count {
                            let fent = rig.face_cams[fi];
                            let ftf = Transform {
                                translation: base_tf.translation,
                                rotation: base_tf.rotation * rots[fi],
                                scale: Vec3::ONE,
                            };
                            if let Ok(mut tf) = transform_q.get_mut(fent) {
                                if *tf != ftf {
                                    *tf = ftf;
                                }
                            }
                            if let Ok((mut cam, mut proj, mut layers)) = cam_q.get_mut(fent) {
                                if !cam.is_active {
                                    cam.is_active = true;
                                }
                                if proj.get_clip_from_view() != face_proj.get_clip_from_view() {
                                    *proj = face_proj.clone();
                                }
                                if *layers != new_layers {
                                    *layers = new_layers.clone();
                                }
                            }
                            activated_sensor_cams.insert(fent);
                        }
                        let face_image_ids: [AssetId<Image>; 6] = [
                            rig.face_images[0].id(),
                            rig.face_images[1].id(),
                            rig.face_images[2].id(),
                            rig.face_images[3].id(),
                            rig.face_images[4].id(),
                            rig.face_images[5].id(),
                        ];
                        let bg = sensor_bg_color(&rec.spec).unwrap_or([0.0, 0.0, 0.0, 1.0]);
                        let padded_bpr = align_to_256(w * 4);
                        let wa_params = V2WideAngleParams {
                            width: w,
                            height: h,
                            row_stride_u32: padded_bpr / 4,
                            lens_fun: lens.fun,
                            c1: lens.c1 as f32,
                            c2: lens.c2 as f32,
                            c3: lens.c3 as f32,
                            f_eff: lens.f_eff as f32,
                            cut_radius: lens.cut_radius as f32,
                            bg_r: bg[0],
                            bg_g: bg[1],
                            bg_b: bg[2],
                        };
                        raster_jobs.push(V2RasterSensorJob {
                            item_index: item_idx,
                            sensor_id: rec.spec.sensor_id,
                            kind: rec.spec.kind,
                            cam_entity: rig.face_cams[4],
                            color_image_id: None,
                            wide_angle: Some(V2WideAngleJob {
                                face_image_ids,
                                params: wa_params,
                            }),
                            width: w,
                            height: h,
                            hfov: lens.hfov as f32,
                            fx: w as f32 * 0.5,
                            fy: h as f32 * 0.5,
                            cx: w as f32 * 0.5,
                            cy: h as f32 * 0.5,
                            near_plane: near,
                            depth_near: near,
                            depth_far: far,
                            output_mask: out_mask,
                            pixel_format: rec.spec.pixel_format,
                            want_rgb: true,
                            want_depth: false,
                            started_at: Instant::now(),
                        });
                    }
                    SensorKind::Camera
                    | SensorKind::DepthCamera
                    | SensorKind::RgbdCamera => {
                        let out_mask = if item.output_mask != 0 {
                            item.output_mask
                        } else {
                            spec.output_mask
                        };
                        let w = if item.width > 0 { item.width } else { spec.width }.max(1);
                        let h = if item.height > 0 { item.height } else { spec.height }.max(1);

                        let want_depth = matches!(
                            spec.kind,
                            SensorKind::DepthCamera | SensorKind::RgbdCamera
                        ) && (out_mask == 0 || (out_mask & SENSOR_OUT_DEPTH) != 0);
                        let want_rgb = match spec.kind {
                            SensorKind::Camera => true,
                            SensorKind::RgbdCamera => {
                                out_mask == 0
                                    || (out_mask & (SENSOR_OUT_RGB | SENSOR_OUT_RGBA)) != 0
                            }
                            SensorKind::DepthCamera => {
                                (out_mask & (SENSOR_OUT_RGB | SENSOR_OUT_RGBA)) != 0
                            }
                            _ => false,
                        };

                        let rec = state
                            .namespaces
                            .get_mut(&ns_name)
                            .and_then(|ns| ns.sensors.get_mut(&item.sensor_id));
                        let Some(rec) = rec else { continue };
                        let Some(cam_ent) = rec.cam_entity else { continue };

                        // Dynamic resize if requested dimensions differ
                        if rec.spec.width != w || rec.spec.height != h {
                            let new_img = create_rgba_render_image(&mut images, w, h);
                            rec.color_image = Some(new_img.clone());
                            rec.spec.width = w;
                            rec.spec.height = h;
                            rec.color_target_active = true;
                            commands
                                .entity(cam_ent)
                                .insert(RenderTarget::Image(ImageRenderTarget::from(new_img)));
                        }

                        if want_rgb {
                            if !rec.color_target_active {
                                if let Some(ref handle) = rec.color_image {
                                    commands
                                        .entity(cam_ent)
                                        .remove::<DepthPrepass>()
                                        .insert(RenderTarget::Image(ImageRenderTarget::from(
                                            handle.clone(),
                                        )));
                                    rec.color_target_active = true;
                                }
                            }
                        } else if rec.color_target_active {
                            commands
                                .entity(cam_ent)
                                .insert((
                                    RenderTarget::None {
                                        size: UVec2::new(w, h),
                                    },
                                    DepthPrepass,
                                ));
                            rec.color_target_active = false;
                        }

                        let new_tf = gz_pose_to_bevy_camera_transform(&item.world_pose);
                        if let Ok(mut tf) = transform_q.get_mut(cam_ent) {
                            if *tf != new_tf {
                                *tf = new_tf;
                            }
                        }
                        let near = rec.near_plane as f64;
                        let far = (rec.spec.far_clip.max(rec.spec.depth_far)).max(near + 1.0) * 1.1;
                        let (new_proj, [fx, fy, cx, cy]) =
                            make_sensor_camera_projection(&rec.spec, w, h, near, far);
                        if let Ok((mut cam, mut proj, mut layers)) = cam_q.get_mut(cam_ent) {
                            if !cam.is_active {
                                cam.is_active = true;
                            }
                            if proj.get_clip_from_view() != new_proj.get_clip_from_view() {
                                *proj = new_proj;
                            }
                            let new_layers = visibility_mask_to_render_layers(
                                effective_sensor_visibility_mask(rec.spec.visibility_mask),
                            );
                            if *layers != new_layers {
                                *layers = new_layers;
                            }
                        }
                        activated_sensor_cams.insert(cam_ent);

                        let depth_near = if rec.spec.depth_near > 0.0 {
                            rec.spec.depth_near as f32
                        } else {
                            (rec.spec.near_clip as f32).max(1e-3)
                        };
                        let depth_far = if rec.spec.depth_far > depth_near as f64 {
                            rec.spec.depth_far as f32
                        } else {
                            (rec.spec.far_clip as f32).max(depth_near + 0.1)
                        };
                        raster_jobs.push(V2RasterSensorJob {
                            item_index: item_idx,
                            sensor_id: rec.spec.sensor_id,
                            kind: rec.spec.kind,
                            cam_entity: cam_ent,
                            color_image_id: if want_rgb {
                                rec.color_image.as_ref().map(|h| h.id())
                            } else {
                                None
                            },
                            wide_angle: None,
                            width: w,
                            height: h,
                            hfov: (rec.spec.hfov as f32).clamp(0.05, 3.10),
                            fx,
                            fy,
                            cx,
                            cy,
                            near_plane: rec.near_plane,
                            depth_near,
                            depth_far,
                            output_mask: out_mask,
                            pixel_format: rec.spec.pixel_format,
                            want_rgb,
                            want_depth,
                            started_at: Instant::now(),
                        });
                    }
                }
            }

            // Deactivate untriggered sensor cameras so they incur zero WebGPU cost
            for ns in state.namespaces.values() {
                for s in ns.sensors.values() {
                    for ce in s.all_cam_entities() {
                        if !activated_sensor_cams.contains(&ce) {
                            if let Ok((mut cam, _, _)) = cam_q.get_mut(ce) {
                                if cam.is_active {
                                    cam.is_active = false;
                                }
                            }
                        }
                    }
                }
            }

            if raster_jobs.is_empty() {
                // Pure compute batch (GpuRays / Thermal / Segmentation): dispatch async on WebGPU
                // immediately (or CPU fallback before RenderApp initializes GPU handles) and wake
                // the Worker as soon as `map_async()` resolves.
                let bvh_snap = if prepared_compute.is_empty() {
                    None
                } else {
                    Some(state.bvh_snapshot())
                };
                execute_wasm_compute_batch_async(
                    state.world_epoch,
                    sb.trig.batch_seq,
                    sb.trig.sim_time,
                    bvh_snap,
                    precomputed,
                    prepared_compute,
                    sb.reply_tx,
                    state.sensor_frames_rendered.clone(),
                    &gpu_handles,
                );
            } else {
                // Raster or combined raster+compute batch: pipeline everything into RenderGraph::Finish
                // in a single CommandEncoder + non-blocking async `map_async()` readback!
                let bvh_snap = if prepared_compute.is_empty() {
                    None
                } else {
                    Some(state.bvh_snapshot())
                };
                extracted_sensors.sensor_batch = Some(V2WasmPendingSensorBatch {
                    world_epoch: state.world_epoch,
                    batch_seq: sb.trig.batch_seq,
                    sim_time: sb.trig.sim_time,
                    precomputed,
                    compute_jobs: prepared_compute,
                    bvh_snap,
                    raster_jobs,
                    reply_tx: sb.reply_tx,
                    sensor_frames_rendered: state.sensor_frames_rendered.clone(),
                });
            }
        }
    } else {
        // No sensor batch this tick -> ensure all offscreen sensor cameras are idle
        for ns in state.namespaces.values() {
            for s in ns.sensors.values() {
                for ce in s.all_cam_entities() {
                    if let Ok((mut cam, _, _)) = cam_q.get_mut(ce) {
                        if cam.is_active {
                            cam.is_active = false;
                        }
                    }
                }
            }
        }
    }

    // 4. Process incoming control RPCs from WebSocket / SharedArrayBuffer
    while let Some(rpc) = state
        .transport
        .as_ref()
        .and_then(|tr| tr.ctrl_rpc_rx.try_recv().ok())
    {
        match rpc.kind {
            RpcKind::Handshake => {
                let prev_epoch = state.world_epoch;
                let rep = state.handle_handshake(&rpc.payload, &mut commands);
                if state.world_epoch != prev_epoch {
                    sync.geometry_version = sync.geometry_version.wrapping_add(1);
                    quality.dirty = true;
                }
                let _ = rpc.reply_tx.send(vec![rep]);
            }
            RpcKind::Snapshot => {
                let chunks = state.handle_snapshot(&rpc.payload);
                let _ = rpc.reply_tx.send(chunks);
            }
            RpcKind::SceneMeta => {
                let rep = state.handle_scene_meta(
                    &rpc.payload,
                    &meshes,
                    &meta_set.p0(),
                    &tick_bvh_deltas,
                );
                let _ = rpc.reply_tx.send(vec![rep]);
            }
            RpcKind::AssetBlob => {
                let rep = state.handle_asset_blob(&rpc.payload);
                let _ = rpc.reply_tx.send(vec![rep]);
            }
            RpcKind::RayPick => {
                let snaps = collect_v2_mesh_snaps(&meta_set.p0(), &tick_bvh_deltas);
                let rep = state.handle_ray_pick(
                    &rpc.payload,
                    sync.geometry_version,
                    &meshes,
                    &snaps,
                );
                let _ = rpc.reply_tx.send(vec![rep]);
            }
            RpcKind::RendererSettings => {
                let rep = state.handle_renderer_settings(
                    &rpc.payload,
                    &mut quality,
                    &mut gi,
                    &mut images,
                );
                let _ = rpc.reply_tx.send(vec![rep]);
            }
            RpcKind::ViewportConfig => {
                let rep = ViewportConfigReply {
                    ok: 0,
                    error_message: "WebGPU Wasm renders directly to HTML canvas".into(),
                    ..Default::default()
                };
                let _ = rpc.reply_tx.send(vec![encode_viewport_config_reply(&rep)]);
            }
            RpcKind::SensorBatch => {}
        }
    }

    // Re-sync sensor camera quality if a control RPC (e.g. RendererSettings) updated it
    let q_ver_post = state.quality_sync_ver;
    for ns in state.namespaces.values_mut() {
        for s in ns.sensors.values_mut() {
            if s.synced_quality_ver != q_ver_post {
                let is_depth_only = s.spec.kind == SensorKind::DepthCamera
                    && (s.spec.output_mask & (SENSOR_OUT_RGB | SENSOR_OUT_RGBA)) == 0;
                let want_msaa = sensor_wants_msaa(&s.spec);
                for ce in s.all_cam_entities() {
                    let mut ec = commands.entity(ce);
                    apply_v2_camera_quality(
                        &mut ec,
                        &quality,
                        Some(&gi),
                        false,
                        is_depth_only,
                        None,
                        None,
                        want_msaa,
                    );
                }
                s.synced_quality_ver = q_ver_post;
            }
        }
    }

    // 5. Flush pending replies over WebSocket OR `sab_control` (`ren_to_sim` + `Atomics.notify`)
    if let Some(ref mut tr) = state.transport {
        tr.flush_replies();
    }
}

/// Drains completed asynchronous browser `fetch()` asset resolutions (glTF URLs,
/// OBJ/STL/DAE meshes, textures, and HDRI environment maps) into Bevy ECS.
#[cfg(target_arch = "wasm32")]
#[allow(clippy::too_many_arguments)]
pub(crate) fn drain_web_assets_system(
    mut commands: Commands,
    mut state: ResMut<V2ServerState>,
    mut sync: ResMut<SceneSyncState>,
    mut quality: ResMut<QualityState>,
    web_assets: Res<WebAssetQueue>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
    asset_server: Res<AssetServer>,
    mesh_mat_q: Query<&MeshMaterial3d<StandardMaterial>>,
) {
    while let Ok(ev) = web_assets.rx.try_recv() {
        match ev {
            WebAssetEvent::GltfResolved { uri, canonical_url } => {
                state
                    .web_resolved_gltf_urls
                    .insert(uri.clone(), canonical_url.clone());
                if let Some(waiters) = state.pending_web_gltf.remove(&uri) {
                    let mut spawned_any = false;
                    for w in waiters {
                        let is_live = state
                            .namespaces
                            .get(&w.ns_prefix)
                            .and_then(|ns| ns.nodes.get(&w.node_id))
                            .is_some_and(|r| r.entity == w.node_entity);
                        if !is_live {
                            continue;
                        }
                        let scene_handle: Handle<WorldAsset> = asset_server.load(
                            GltfAssetLabel::Scene(0).from_asset(canonical_url.clone()),
                        );
                        let ge = commands
                            .spawn((
                                WorldAssetRoot(scene_handle),
                                Transform::IDENTITY,
                                w.meta,
                                ChildOf(w.node_entity),
                            ))
                            .id();
                        if let Some(rec) = state
                            .namespaces
                            .get_mut(&w.ns_prefix)
                            .and_then(|ns| ns.nodes.get_mut(&w.node_id))
                        {
                            rec.mesh_child = Some(ge);
                            rec.is_gltf = true;
                        }
                        spawned_any = true;
                    }
                    if spawned_any {
                        sync.geometry_version = sync.geometry_version.wrapping_add(1);
                        state.visual_flags_epoch = state.visual_flags_epoch.wrapping_add(1);
                        info!("[bevy-v2-web] Loaded glTF '{uri}' -> '{canonical_url}'");
                    }
                }
            }
            WebAssetEvent::MeshBytes {
                uri,
                final_url,
                bytes,
            } => {
                let waiters = state.pending_web_meshes.remove(&uri).unwrap_or_default();
                if waiters.is_empty() {
                    continue;
                }
                // If ZipWorldLoader converted a .dae/.obj into binary GLB (magic "glTF")
                // under the original model://... URI, load it through Bevy's native GltfLoader!
                if bytes.starts_with(b"glTF") {
                    let mem_url = web_assets.insert_mem_asset("glb", bytes);
                    state
                        .web_resolved_gltf_urls
                        .insert(uri.clone(), mem_url.clone());
                    let mut spawned_any = false;
                    for w in waiters {
                        let is_live = state
                            .namespaces
                            .get(&w.ns_prefix)
                            .and_then(|ns| ns.nodes.get(&w.node_id))
                            .is_some_and(|r| r.entity == w.node_entity);
                        if !is_live {
                            continue;
                        }
                        let scene_handle: Handle<WorldAsset> =
                            asset_server.load(GltfAssetLabel::Scene(0).from_asset(mem_url.clone()));
                        let ge = commands
                            .spawn((
                                WorldAssetRoot(scene_handle),
                                Transform::IDENTITY,
                                w.meta,
                                ChildOf(w.node_entity),
                            ))
                            .id();
                        if let Some(rec) = state
                            .namespaces
                            .get_mut(&w.ns_prefix)
                            .and_then(|ns| ns.nodes.get_mut(&w.node_id))
                        {
                            rec.mesh_child = Some(ge);
                            rec.is_gltf = true;
                        }
                        spawned_any = true;
                    }
                    if spawned_any {
                        sync.geometry_version = sync.geometry_version.wrapping_add(1);
                        state.visual_flags_epoch = state.visual_flags_epoch.wrapping_add(1);
                        info!("[bevy-v2-web] Loaded converted GLB mesh '{uri}' -> '{mem_url}'");
                    }
                    continue;
                }
                let kind = waiters
                    .first()
                    .map(|w| w.kind)
                    .filter(|&k| k != AssetKind::Unknown)
                    .unwrap_or_else(|| guess_asset_kind(&final_url));
                let parsed = match kind {
                    AssetKind::MeshObj => {
                        std::str::from_utf8(&bytes).ok().and_then(parse_obj_mesh_str)
                    }
                    AssetKind::MeshStl => parse_stl_mesh_bytes(&bytes),
                    AssetKind::MeshCollada => {
                        std::str::from_utf8(&bytes).ok().and_then(parse_dae_mesh_str)
                    }
                    _ => None,
                };
                let Some(mesh) = parsed else {
                    warn!(
                        "[bevy-v2-web] Failed to parse fetched mesh '{uri}' ({} bytes, kind={:?})",
                        bytes.len(),
                        kind
                    );
                    continue;
                };
                let mh = meshes.add(mesh);
                state.mesh_uri_cache.insert(uri.clone(), mh.clone());

                let mut spawned_any = false;
                for w in waiters {
                    let is_live = state
                        .namespaces
                        .get(&w.ns_prefix)
                        .and_then(|ns| ns.nodes.get(&w.node_id))
                        .is_some_and(|r| r.entity == w.node_entity);
                    if !is_live {
                        continue;
                    }
                    let resolved_mat =
                        state.resolve_material_record(&w.ns_prefix, w.spec.material_id);
                    let base_mat_handle = resolved_mat.map(|m| m.handle.clone());
                    let mat_diffuse_alpha = resolved_mat
                        .map(|m| m.spec.diffuse[3].clamp(0.0, 1.0))
                        .unwrap_or(1.0);
                    let mat_transparency = resolved_mat
                        .map(|m| m.spec.transparency.clamp(0.0, 1.0))
                        .unwrap_or(0.0);
                    let mat_depth_check = resolved_mat
                        .map(|m| m.spec.depth_check_enabled)
                        .unwrap_or(true);
                    let mat_depth_write = resolved_mat
                        .map(|m| m.spec.depth_write_enabled)
                        .unwrap_or(true);
                    let mat_version = resolved_mat.map(|m| m.version).unwrap_or(0);
                    let eff_depth_check = w.spec.depth_check_enabled && mat_depth_check;
                    let eff_transp = w.spec.transparency.clamp(0.0, 1.0).max(mat_transparency);
                    let eff_alpha = (mat_diffuse_alpha * (1.0 - eff_transp)).clamp(0.0, 1.0);

                    let mut std_mat = base_mat_handle
                        .as_ref()
                        .and_then(|h| materials.get(h).cloned())
                        .unwrap_or_else(|| StandardMaterial {
                            base_color: Color::srgb(0.72, 0.72, 0.72),
                            perceptual_roughness: 0.5,
                            metallic: 0.0,
                            ..default()
                        });
                    let orig_mode = std_mat.alpha_mode;
                    std_mat.base_color.set_alpha(eff_alpha);
                    if eff_alpha < 0.995 || !mat_depth_write {
                        std_mat.alpha_mode = AlphaMode::Blend;
                    }
                    std_mat.depth_bias = 0.0;
                    let mat_h = materials.add(std_mat.clone());
                    let orig_mat_h = base_mat_handle.unwrap_or_else(|| materials.add(std_mat));
                    let render_layers = compute_effective_render_layers(
                        w.spec.visibility_flags,
                        eff_depth_check,
                    );
                    let no_shadow = !w.spec.cast_shadows
                        || is_gui_only_visibility(w.spec.visibility_flags)
                        || !eff_depth_check
                        || w.spec.wireframe
                        || eff_alpha < 0.995;
                    let mut ec = commands.spawn((
                        Mesh3d(mh.clone()),
                        MeshMaterial3d(mat_h),
                        Transform::IDENTITY,
                        render_layers,
                        w.meta,
                        V2MeshOverrideState {
                            orig_mesh: mh.clone(),
                            orig_mat: orig_mat_h,
                            base_alpha: mat_diffuse_alpha,
                            orig_alpha_mode: orig_mode,
                            applied_flags_version: if w.spec.wireframe { 0 } else { 1 },
                            applied_mat_version: mat_version,
                            cloned_for_override: true,
                            wireframe_active: false,
                        },
                        ChildOf(w.node_entity),
                    ));
                    if no_shadow {
                        ec.insert(NotShadowCaster);
                    }
                    if !eff_depth_check {
                        ec.insert(NotShadowReceiver);
                    }
                    let mc = ec.id();
                    if let Some(rec) = state
                        .namespaces
                        .get_mut(&w.ns_prefix)
                        .and_then(|ns| ns.nodes.get_mut(&w.node_id))
                    {
                        rec.mesh_child = Some(mc);
                    }
                    spawned_any = true;
                }
                if spawned_any {
                    sync.geometry_version = sync.geometry_version.wrapping_add(1);
                    state.visual_flags_epoch = state.visual_flags_epoch.wrapping_add(1);
                }
            }
            WebAssetEvent::TextureBytes {
                uri,
                is_srgb,
                bytes,
            } => {
                let Some(img_h) = decode_texture_image_from_bytes(&bytes, is_srgb, &mut images)
                else {
                    warn!("[bevy-v2-web] Failed to decode texture '{uri}'");
                    continue;
                };
                state
                    .tex_cache
                    .insert((uri.clone(), is_srgb), img_h.clone());
                if let Some(waiters) = state.pending_web_textures.remove(&(uri, is_srgb)) {
                    let apply_slot = |mat: &mut StandardMaterial, slot: WebTextureSlot, h: &Handle<Image>| {
                        match slot {
                            WebTextureSlot::BaseColor => mat.base_color_texture = Some(h.clone()),
                            WebTextureSlot::Normal => mat.normal_map_texture = Some(h.clone()),
                            WebTextureSlot::MetallicRoughness => {
                                mat.metallic_roughness_texture = Some(h.clone());
                            }
                            WebTextureSlot::Emissive => mat.emissive_texture = Some(h.clone()),
                            WebTextureSlot::Occlusion => mat.occlusion_texture = Some(h.clone()),
                        }
                    };
                    for w in waiters {
                        if let Some(ns) = state.namespaces.get(&w.ns_prefix) {
                            if let Some(mrec) = ns.materials.get(&w.material_id) {
                                if let Some(mut mat) = materials.get_mut(&mrec.handle) {
                                    apply_slot(&mut mat, w.slot, &img_h);
                                }
                            }
                            for nrec in ns.nodes.values() {
                                if nrec.spec.material_id == w.material_id {
                                    if let Some(mc) = nrec.mesh_child {
                                        if let Ok(mat_comp) = mesh_mat_q.get(mc) {
                                            if let Some(mut mat) = materials.get_mut(&mat_comp.0) {
                                                apply_slot(&mut mat, w.slot, &img_h);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            WebAssetEvent::HdrBytes {
                label,
                bytes,
                is_startup_override: _,
            } => {
                if let Some(env) = crate::env_map::load_environment_from_bytes(&label, &bytes, 256)
                {
                    let ibl = images.add(env.ibl_cubemap);
                    let sky_cubemap = env
                        .sky_cubemap
                        .map_or_else(|| ibl.clone(), |s| images.add(s));
                    let cached = CachedWebHdr {
                        ibl_cubemap: ibl,
                        sky_cubemap,
                        sun: env.sun,
                        sky: env.sky,
                    };
                    state.web_hdr_cache.insert(label.clone(), cached.clone());

                    // Only apply onto active QualityState if this HDRI is still the active
                    // requested target (prevents stale async fetches from clobbering hot switches).
                    let still_requested = matches!(
                        &quality.env_map_override,
                        EnvMapOverride::Path(p) if p == &label
                    ) || quality.env_map_path.as_deref() == Some(label.as_str());

                    if still_requested {
                        quality.env_map_cubemap = Some(cached.ibl_cubemap);
                        quality.env_sky_cubemap = Some(cached.sky_cubemap);
                        quality.env_sun = cached.sun;
                        quality.env_sky = Some(cached.sky);
                        quality.env_map_path = Some(label.clone());
                        quality.env_map_is_default = false;
                        if let Some(inten) = quality.ibl_intensity_override {
                            quality.env_map_intensity = inten;
                        }
                        quality.env_map_dirty = true;
                        quality.dirty = true;
                        state.quality_sync_ver = state.quality_sync_ver.wrapping_add(1);
                        state.env_warmup_ticks = state.env_warmup_ticks.max(4);
                        info!(
                            "[bevy-v2-web] Loaded HDR environment '{label}' (intensity={:.1}, sky={})",
                            quality.env_map_intensity, quality.world_has_sky
                        );
                    } else {
                        info!(
                            "[bevy-v2-web] Cached HDR environment '{label}' for future hot switches"
                        );
                    }
                } else {
                    warn!("[bevy-v2-web] Failed to decode HDR environment '{label}'");
                }
            }
        }
    }
}

// ============================================================================
// Render World Systems: Async 2-Slot Staging SHM Producer + Raster Sensor Readback
// ============================================================================

fn align_to_256(n: u32) -> u32 {
    (n + 255) & !255
}

#[cfg(not(target_arch = "wasm32"))]
struct InFlightViewportCopy {
    slot_idx: usize,
    submit_seq: u64,
    ready: Arc<AtomicBool>,
    camera_id: u64,
    generation: u32,
    width: u32,
    height: u32,
    padded_bpr: u32,
    pixel_format: ShmPixelFormat,
    shm_writer: Arc<Mutex<ShmViewportWriter>>,
    notify_pub: Option<Arc<V2Publisher>>,
    frame_id_counter: Arc<AtomicU64>,
    fps_state: Arc<Mutex<ViewportFpsState>>,
    render_ms: f32,
}

#[cfg(not(target_arch = "wasm32"))]
struct ViewportStagingRing {
    width: u32,
    height: u32,
    padded_bpr: u32,
    buffers: [wgpu::Buffer; 2],
    in_flight: [Option<InFlightViewportCopy>; 2],
    next_slot: usize,
    next_submit_seq: u64,
}

#[cfg(not(target_arch = "wasm32"))]
struct SensorRgbdGpuBufs {
    width: u32,
    height: u32,
    padded_bpr: u32,
    rgb_staging: wgpu::Buffer,
    depth_params: wgpu::Buffer,
    depth_out: wgpu::Buffer,
    depth_staging: wgpu::Buffer,
}

#[cfg(target_os = "macos")]
struct MetalSensorSlotPool {
    pool_id: u32,
    generation: u32,
    slot_size: u64,
    // IMPORTANT: `buffers` MUST be declared before `_backing` so Rust drops all
    // Metal `MTLBuffer` handles BEFORE `GpuMappedBacking::drop` releases IOSurface/InProcHeap.
    buffers: [wgpu::Buffer; SENSOR_RING_SLOTS],
    _backing: Arc<GpuMappedBacking>,
}

#[cfg(not(target_arch = "wasm32"))]
#[derive(Resource, Default)]
struct V2RenderPipelines {
    rgbd_layout: Option<wgpu::BindGroupLayout>,
    rgbd_pipeline: Option<wgpu::ComputePipeline>,
    wide_layout: Option<wgpu::BindGroupLayout>,
    wide_pipeline: Option<wgpu::ComputePipeline>,
    wide_sampler: Option<wgpu::Sampler>,
    wide_params: HashMap<u64, wgpu::Buffer>,
    wide_out_bufs: HashMap<u64, (u64, wgpu::Buffer)>,
    sensor_bufs: HashMap<u64, SensorRgbdGpuBufs>,
    sensor_depth_params: HashMap<u64, wgpu::Buffer>,
    #[cfg(target_os = "macos")]
    metal_sensor_pools: HashMap<(u64, u32), MetalSensorSlotPool>,
    viewport_rings: HashMap<(u64, u64), ViewportStagingRing>,
}

#[cfg(not(target_arch = "wasm32"))]
impl V2RenderPipelines {
    fn ensure_rgbd(&mut self, dev: &wgpu::Device) {
        if self.rgbd_pipeline.is_some() {
            return;
        }
        let layout = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("gz_v2_rgbd_depth_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let pl_layout = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("gz_v2_rgbd_depth_pl"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let shader = dev.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("gz_v2_rgbd_depth_wgsl"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(V2_RGBD_DEPTH_WGSL)),
        });
        let pipeline = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("gz_v2_rgbd_depth_pipeline"),
            layout: Some(&pl_layout),
            module: &shader,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        self.rgbd_layout = Some(layout);
        self.rgbd_pipeline = Some(pipeline);
    }

    fn ensure_wide_angle(&mut self, dev: &wgpu::Device) {
        if self.wide_pipeline.is_some() {
            return;
        }
        let tex_entry = |binding| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Float { filterable: true },
                view_dimension: wgpu::TextureViewDimension::D2,
                multisampled: false,
            },
            count: None,
        };
        let layout = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("gz_v2_wide_angle_bgl"),
            entries: &[
                tex_entry(0),
                tex_entry(1),
                tex_entry(2),
                tex_entry(3),
                tex_entry(4),
                tex_entry(5),
                wgpu::BindGroupLayoutEntry {
                    binding: 6,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 7,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 8,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let pl_layout = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("gz_v2_wide_angle_pl"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let shader = dev.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("gz_v2_wide_angle_wgsl"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(V2_WIDE_ANGLE_WGSL)),
        });
        let pipeline = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("gz_v2_wide_angle_pipeline"),
            layout: Some(&pl_layout),
            module: &shader,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        let sampler = dev.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("gz_v2_wide_angle_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            ..Default::default()
        });
        self.wide_layout = Some(layout);
        self.wide_pipeline = Some(pipeline);
        self.wide_sampler = Some(sampler);
    }

    fn get_or_create_wide_params(&mut self, dev: &wgpu::Device, sensor_id: u64) -> wgpu::Buffer {
        self.wide_params
            .entry(sensor_id)
            .or_insert_with(|| {
                dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("gz_v2_wide_params"),
                    size: std::mem::size_of::<V2WideAngleParams>() as u64,
                    usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                })
            })
            .clone()
    }

    fn get_or_create_wide_out(
        &mut self,
        dev: &wgpu::Device,
        sensor_id: u64,
        bytes: u64,
    ) -> wgpu::Buffer {
        let need = bytes.max(256);
        let recreate = self
            .wide_out_bufs
            .get(&sensor_id)
            .map(|(cap, _)| *cap < need)
            .unwrap_or(true);
        if recreate {
            let cap = need.next_power_of_two().max(4096);
            let buf = dev.create_buffer(&wgpu::BufferDescriptor {
                label: Some("gz_v2_wide_out"),
                size: cap,
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
                mapped_at_creation: false,
            });
            self.wide_out_bufs.insert(sensor_id, (cap, buf));
        }
        self.wide_out_bufs.get(&sensor_id).unwrap().1.clone()
    }

    #[allow(clippy::too_many_arguments)]
    fn encode_wide_angle_pass(
        &self,
        dev: &wgpu::Device,
        queue: &wgpu::Queue,
        face_views: [&wgpu::TextureView; 6],
        params: &V2WideAngleParams,
        params_buf: &wgpu::Buffer,
        dst_buf: &wgpu::Buffer,
        dst_bytes: u64,
        encoder: &mut wgpu::CommandEncoder,
    ) -> bool {
        let Some(nz_bytes) = std::num::NonZeroU64::new(dst_bytes) else {
            return false;
        };
        queue.write_buffer(params_buf, 0, bytemuck::bytes_of(params));
        let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("gz_v2_wide_angle_bg"),
            layout: self.wide_layout.as_ref().unwrap(),
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(face_views[0]),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(face_views[1]),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(face_views[2]),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::TextureView(face_views[3]),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::TextureView(face_views[4]),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::TextureView(face_views[5]),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: wgpu::BindingResource::Sampler(self.wide_sampler.as_ref().unwrap()),
                },
                wgpu::BindGroupEntry {
                    binding: 7,
                    resource: params_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 8,
                    resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                        buffer: dst_buf,
                        offset: 0,
                        size: Some(nz_bytes),
                    }),
                },
            ],
        });
        let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
            label: Some("gz_v2_wide_angle_pass"),
            timestamp_writes: None,
        });
        cpass.set_pipeline(self.wide_pipeline.as_ref().unwrap());
        cpass.set_bind_group(0, &bg, &[]);
        cpass.dispatch_workgroups(params.width.div_ceil(8), params.height.div_ceil(8), 1);
        true
    }

    fn get_or_create_sensor_bufs(
        &mut self,
        dev: &wgpu::Device,
        sensor_id: u64,
        width: u32,
        height: u32,
    ) -> &SensorRgbdGpuBufs {
        let need_new = self
            .sensor_bufs
            .get(&sensor_id)
            .map(|b| b.width != width || b.height != height)
            .unwrap_or(true);
        if need_new {
            let padded_bpr = align_to_256(width * 4);
            let depth_bytes = (width as u64) * (height as u64) * 4;
            self.sensor_bufs.insert(
                sensor_id,
                SensorRgbdGpuBufs {
                    width,
                    height,
                    padded_bpr,
                    rgb_staging: dev.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("gz_v2_sensor_rgb_staging"),
                        size: (padded_bpr as u64) * (height as u64),
                        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                        mapped_at_creation: false,
                    }),
                    depth_params: dev.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("gz_v2_sensor_depth_params"),
                        size: std::mem::size_of::<V2RgbdDepthParams>() as u64,
                        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                        mapped_at_creation: false,
                    }),
                    depth_out: dev.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("gz_v2_sensor_depth_out"),
                        size: depth_bytes.max(4),
                        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
                        mapped_at_creation: false,
                    }),
                    depth_staging: dev.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("gz_v2_sensor_depth_staging"),
                        size: depth_bytes.max(4),
                        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                        mapped_at_creation: false,
                    }),
                },
            );
        }
        self.sensor_bufs.get(&sensor_id).unwrap()
    }

    fn get_or_create_depth_params(&mut self, dev: &wgpu::Device, sensor_id: u64) -> wgpu::Buffer {
        self.sensor_depth_params
            .entry(sensor_id)
            .or_insert_with(|| {
                dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("gz_v2_sensor_depth_params_direct"),
                    size: std::mem::size_of::<V2RgbdDepthParams>() as u64,
                    usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                })
            })
            .clone()
    }

    /// Wrap the 4 page-aligned slots of a macOS global `IOSurface` sensor pool as
    /// zero-copy `StorageModeShared` Metal `wgpu::Buffer`s (`COPY_DST | STORAGE`).
    /// GPU texture copies and `V2_RGBD_DEPTH_WGSL` write directly into the shared
    /// `IOSurface` pages with zero staging buffers, zero `map_async`, and zero CPU copies.
    #[cfg(target_os = "macos")]
    fn get_or_create_metal_sensor_pool(
        &mut self,
        dev: &wgpu::Device,
        sensor_id: u64,
        backing: Arc<GpuMappedBacking>,
        pool_id: u32,
        generation: u32,
        slot_size: u64,
        slot_offsets: [u64; SENSOR_RING_SLOTS],
    ) -> Option<&MetalSensorSlotPool> {
        let key = (sensor_id, pool_id);
        let up_to_date = self
            .metal_sensor_pools
            .get(&key)
            .is_some_and(|p| {
                p.pool_id == pool_id && p.generation == generation && p.slot_size == slot_size
            });
        if !up_to_date {
            use objc2_metal::{MTLDevice, MTLResourceOptions};
            use std::ptr::NonNull;

            let page_size = unsafe { libc::sysconf(libc::_SC_PAGESIZE) };
            if page_size <= 0 {
                return None;
            }
            let page_sz = page_size as usize;
            let base_ptr = backing.base_ptr();
            let alloc_bytes = backing.alloc_bytes();
            if (slot_size as usize) == 0 || (slot_size as usize) % page_sz != 0 {
                return None;
            }

            // Create all 4 raw MTLBuffers while holding the HAL device guard, then drop
            // the guard BEFORE calling `dev.create_buffer_from_hal` to avoid lock re-entrancy.
            let raw_mtls = unsafe {
                let hal_dev = dev.as_hal::<wgpu_hal::api::Metal>()?;
                let mtl_dev = hal_dev.raw_device();
                let mut vec = Vec::with_capacity(SENSOR_RING_SLOTS);
                for &off in &slot_offsets {
                    let end = (off as usize).checked_add(slot_size as usize)?;
                    if end > alloc_bytes {
                        return None;
                    }
                    let slot_ptr = base_ptr.add(off as usize);
                    if (slot_ptr as usize) % page_sz != 0 {
                        return None;
                    }
                    let nn = NonNull::new(slot_ptr as *mut std::ffi::c_void)?;
                    let mtl_buf = mtl_dev.newBufferWithBytesNoCopy_length_options_deallocator(
                        nn,
                        slot_size as usize,
                        MTLResourceOptions::StorageModeShared,
                        None,
                    )?;
                    vec.push(mtl_buf);
                }
                vec
            };

            let mut wgpu_bufs = Vec::with_capacity(SENSOR_RING_SLOTS);
            for raw_mtl in raw_mtls {
                let wgpu_buf = unsafe {
                    let hal_buf = wgpu_hal::metal::Device::buffer_from_raw(raw_mtl, slot_size);
                    dev.create_buffer_from_hal::<wgpu_hal::api::Metal>(
                        hal_buf,
                        &wgpu::BufferDescriptor {
                            label: Some("gz_v2_iosurface_slot_nocopy"),
                            size: slot_size,
                            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::STORAGE,
                            mapped_at_creation: false,
                        },
                    )
                };
                wgpu_bufs.push(wgpu_buf);
            }
            let buffers: [wgpu::Buffer; SENSOR_RING_SLOTS] = wgpu_bufs.try_into().ok()?;
            self.metal_sensor_pools.insert(
                key,
                MetalSensorSlotPool {
                    pool_id,
                    generation,
                    slot_size,
                    buffers,
                    _backing: backing,
                },
            );
        }
        self.metal_sensor_pools.get(&key)
    }

    fn get_or_create_viewport_ring(
        &mut self,
        dev: &wgpu::Device,
        key: (u64, u64),
        width: u32,
        height: u32,
    ) -> &mut ViewportStagingRing {
        let need_new = self
            .viewport_rings
            .get(&key)
            .map(|r| r.width != width || r.height != height)
            .unwrap_or(true);
        if need_new {
            let padded_bpr = align_to_256(width * 4);
            let sz = (padded_bpr as u64) * (height as u64);
            let make_buf = |lbl| {
                dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some(lbl),
                    size: sz.max(256),
                    usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                    mapped_at_creation: false,
                })
            };
            self.viewport_rings.insert(
                key,
                ViewportStagingRing {
                    width,
                    height,
                    padded_bpr,
                    buffers: [
                        make_buf("gz_v2_vp_staging_0"),
                        make_buf("gz_v2_vp_staging_1"),
                    ],
                    in_flight: [None, None],
                    next_slot: 0,
                    next_submit_seq: 1,
                },
            );
        }
        self.viewport_rings.get_mut(&key).unwrap()
    }
}

fn capture_v2_gpu_handles_system(
    shared: Res<V2SharedGpuHandles>,
    render_device: Res<RenderDevice>,
    render_queue: Res<RenderQueue>,
) {
    if shared.0.get().is_none() {
        let _ = shared.0.set((render_device.clone(), render_queue.clone()));
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn publish_shm_frame_from_mapped(
    mapped: &[u8],
    padded_bpr: u32,
    width: u32,
    height: u32,
    pixel_format: ShmPixelFormat,
    camera_id: u64,
    generation: u32,
    shm_writer: &Arc<Mutex<ShmViewportWriter>>,
    notify_pub: &Option<Arc<V2Publisher>>,
    frame_id_counter: &Arc<AtomicU64>,
    fps_state: &Arc<Mutex<ViewportFpsState>>,
    raw_render_ms: f32,
    total_viewport_frames: &Arc<AtomicU64>,
) -> Option<u32> {
    let raw_ms = if raw_render_ms.is_finite() && raw_render_ms >= 0.0 {
        raw_render_ms
    } else {
        0.0
    };
    let (render_ms, fps) = if let Ok(mut st) = fps_state.lock() {
        let now = Instant::now();
        let dt_ms = now.duration_since(st.last_frame).as_secs_f32() * 1000.0;
        st.last_frame = now;
        if dt_ms > 0.1 && dt_ms < 2000.0 {
            st.ema_ms = st.ema_ms * 0.9 + dt_ms * 0.1;
        }
        if raw_ms > 0.0 && raw_ms < 2000.0 {
            st.ema_render_ms = if st.ema_render_ms <= 0.0 {
                raw_ms
            } else {
                st.ema_render_ms * 0.85 + raw_ms * 0.15
            };
        }
        let fps = if st.ema_ms > 0.05 {
            1000.0 / st.ema_ms
        } else {
            60.0
        };
        (if st.ema_render_ms > 0.0 { st.ema_render_ms } else { raw_ms }, fps)
    } else {
        (raw_ms, 60.0)
    };

    let fid = frame_id_counter.fetch_add(1, Ordering::AcqRel) + 1;
    let (slot, shm_name) = {
        let Ok(mut writer) = shm_writer.lock() else {
            return None;
        };
        if !writer.is_open() || writer.generation() != generation {
            return None;
        }
        let s = writer.write_frame_strided_rgba(
            mapped,
            padded_bpr as usize,
            false,
            fid,
            render_ms,
            fps,
        )?;
        (s, writer.shm_name().to_string())
    };

    total_viewport_frames.fetch_add(1, Ordering::AcqRel);

    if let Some(pub_h) = notify_pub {
        let notify = ViewportFrameNotify {
            camera_id,
            generation,
            latest_slot: slot,
            frame_id: fid,
            width,
            height,
            pixel_format: pixel_format as u32,
            render_ms,
            fps,
            shm_name,
        };
        pub_h.publish(&encode_viewport_frame_notify(&notify), false);
    }
    Some(slot)
}

#[cfg(not(target_arch = "wasm32"))]
fn save_shm_screenshot_png(shm_writer: &Arc<Mutex<ShmViewportWriter>>, path: &Path) -> bool {
    let shm_name = match shm_writer.lock() {
        Ok(w) if w.is_open() => w.shm_name().to_string(),
        _ => return false,
    };
    let mut reader = ShmViewportReader::new();
    if !reader.open(&shm_name) {
        return false;
    }
    let Some(snap) = reader.acquire_copy(0) else {
        return false;
    };
    let w = snap.width as usize;
    let h = snap.height as usize;
    let stride = snap.stride_bytes as usize;
    let mut rgba = vec![0u8; w * h * 4];
    for y in 0..h {
        let src_row = &snap.data[y * stride..y * stride + w * 4];
        let dst_row = &mut rgba[y * w * 4..(y + 1) * w * 4];
        if snap.pixel_format == ShmPixelFormat::Bgra8Srgb {
            for (s, d) in src_row.chunks_exact(4).zip(dst_row.chunks_exact_mut(4)) {
                d[0] = s[2];
                d[1] = s[1];
                d[2] = s[0];
                d[3] = 255;
            }
        } else {
            dst_row.copy_from_slice(src_row);
        }
    }
    if let Some(parent) = path.parent() {
        let _ = fs::create_dir_all(parent);
    }
    match image::save_buffer(path, &rgba, snap.width, snap.height, image::ColorType::Rgba8) {
        Ok(()) => {
            info!("[bevy-v2] Saved viewport screenshot ({w}x{h}) to {}", path.display());
            true
        }
        Err(e) => {
            error!("[bevy-v2] Failed to save screenshot {}: {e}", path.display());
            false
        }
    }
}

/// Unpack strided GPU `RGBA8` readback pixels straight into a destination slice
/// (either a zero-copy `IOSurface` / `PosixShmRing` slot or an inline wire buffer)
/// in the exact requested Gazebo pixel format (`PF_R8G8B8`, `PF_R8G8B8A8`, `PF_B8G8R8`,
/// `PF_L8`, `PF_L16`, `PF_FLOAT32_R`, `PF_FLOAT32_RGB`, `PF_FLOAT32_RGBA`).
fn write_rgba_mapped_to_dst(
    mapped: &[u8],
    bpr: usize,
    rw: usize,
    rh: usize,
    out_fmt: u32,
    out: &mut [u8],
) {
    match out_fmt {
        PF_R8G8B8A8 => {
            for y in 0..rh {
                let src = &mapped[y * bpr..y * bpr + rw * 4];
                let dst = &mut out[y * rw * 4..(y + 1) * rw * 4];
                dst.copy_from_slice(src);
                for px in dst.chunks_exact_mut(4) {
                    px[3] = 255;
                }
            }
        }
        PF_L8 => {
            for y in 0..rh {
                let src = &mapped[y * bpr..y * bpr + rw * 4];
                let dst = &mut out[y * rw..(y + 1) * rw];
                for x in 0..rw {
                    let lum = 0.299 * src[x * 4] as f32
                        + 0.587 * src[x * 4 + 1] as f32
                        + 0.114 * src[x * 4 + 2] as f32;
                    dst[x] = lum.round().clamp(0.0, 255.0) as u8;
                }
            }
        }
        PF_L16 => {
            for y in 0..rh {
                let src = &mapped[y * bpr..y * bpr + rw * 4];
                let dst = &mut out[y * rw * 2..(y + 1) * rw * 2];
                for (s, d) in src.chunks_exact(4).zip(dst.chunks_exact_mut(2)) {
                    let lum = (0.299 * s[0] as f32 + 0.587 * s[1] as f32 + 0.114 * s[2] as f32)
                        / 255.0;
                    let v = (lum * 65535.0).round().clamp(0.0, 65535.0) as u16;
                    d.copy_from_slice(&v.to_le_bytes());
                }
            }
        }
        PF_FLOAT32_R => {
            for y in 0..rh {
                let src = &mapped[y * bpr..y * bpr + rw * 4];
                let dst = &mut out[y * rw * 4..(y + 1) * rw * 4];
                for (s, d) in src.chunks_exact(4).zip(dst.chunks_exact_mut(4)) {
                    let lum = (0.299 * s[0] as f32 + 0.587 * s[1] as f32 + 0.114 * s[2] as f32)
                        / 255.0;
                    d.copy_from_slice(&lum.to_le_bytes());
                }
            }
        }
        PF_FLOAT32_RGB => {
            let inv = 1.0 / 255.0f32;
            for y in 0..rh {
                let src = &mapped[y * bpr..y * bpr + rw * 4];
                let dst = &mut out[y * rw * 12..(y + 1) * rw * 12];
                for (s, d) in src.chunks_exact(4).zip(dst.chunks_exact_mut(12)) {
                    d[0..4].copy_from_slice(&(s[0] as f32 * inv).to_le_bytes());
                    d[4..8].copy_from_slice(&(s[1] as f32 * inv).to_le_bytes());
                    d[8..12].copy_from_slice(&(s[2] as f32 * inv).to_le_bytes());
                }
            }
        }
        PF_FLOAT32_RGBA => {
            let inv = 1.0 / 255.0f32;
            for y in 0..rh {
                let src = &mapped[y * bpr..y * bpr + rw * 4];
                let dst = &mut out[y * rw * 16..(y + 1) * rw * 16];
                for (s, d) in src.chunks_exact(4).zip(dst.chunks_exact_mut(16)) {
                    d[0..4].copy_from_slice(&(s[0] as f32 * inv).to_le_bytes());
                    d[4..8].copy_from_slice(&(s[1] as f32 * inv).to_le_bytes());
                    d[8..12].copy_from_slice(&(s[2] as f32 * inv).to_le_bytes());
                    d[12..16].copy_from_slice(&1.0f32.to_le_bytes());
                }
            }
        }
        PF_B8G8R8 => {
            for y in 0..rh {
                let src = &mapped[y * bpr..y * bpr + rw * 4];
                let dst = &mut out[y * rw * 3..(y + 1) * rw * 3];
                for (s, d) in src.chunks_exact(4).zip(dst.chunks_exact_mut(3)) {
                    d[0] = s[2];
                    d[1] = s[1];
                    d[2] = s[0];
                }
            }
        }
        _ => {
            // 4-pixel unrolled RGBA8 -> RGB8 (auto-vectorizes to ARM64 NEON ld4/st3!)
            for y in 0..rh {
                let src = &mapped[y * bpr..y * bpr + rw * 4];
                let dst = &mut out[y * rw * 3..(y + 1) * rw * 3];
                let s4 = src.chunks_exact(16);
                let d4 = dst.chunks_exact_mut(12);
                let s_rem = s4.remainder();
                for (s, d) in s4.zip(d4) {
                    d[0] = s[0];
                    d[1] = s[1];
                    d[2] = s[2];
                    d[3] = s[4];
                    d[4] = s[5];
                    d[5] = s[6];
                    d[6] = s[8];
                    d[7] = s[9];
                    d[8] = s[10];
                    d[9] = s[12];
                    d[10] = s[13];
                    d[11] = s[14];
                }
                let rem_px = s_rem.len() / 4;
                if rem_px > 0 {
                    let dst_len = dst.len();
                    let d_rem = &mut dst[dst_len - rem_px * 3..];
                    for (s, d) in s_rem.chunks_exact(4).zip(d_rem.chunks_exact_mut(3)) {
                        d[0] = s[0];
                        d[1] = s[1];
                        d[2] = s[2];
                    }
                }
            }
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn v2_render_finish_system(
    extracted: Option<Res<V2ExtractedFrame>>,
    mut pipes: ResMut<V2RenderPipelines>,
    render_device: Res<RenderDevice>,
    render_queue: Res<RenderQueue>,
    gpu_images: Res<RenderAssets<GpuImage>>,
    views: Query<(
        MainEntity,
        Option<&ViewDepthStencilTexture>,
        Option<&ViewPrepassTextures>,
        Option<&ExtractedView>,
    )>,
) {
    let Some(ext) = extracted else {
        return;
    };
    let dev = render_device.wgpu_device();
    let queue: &wgpu::Queue = &render_queue;

    // 1. Poll any previously in-flight async viewport staging copies in strict submit order (ZERO stall!)
    let _ = render_device.poll(wgpu::PollType::Poll);
    for ring in pipes.viewport_rings.values_mut() {
        let mut ready_slots: Vec<(u64, usize)> = Vec::new();
        for slot_i in 0..2 {
            if let Some(ref inf) = ring.in_flight[slot_i] {
                if inf.ready.load(Ordering::Acquire) {
                    ready_slots.push((inf.submit_seq, slot_i));
                }
            }
        }
        ready_slots.sort_by_key(|(seq, _)| *seq);
        for (_, slot_i) in ready_slots {
            if let Some(inf) = ring.in_flight[slot_i].take() {
                let buf = &ring.buffers[inf.slot_idx];
                if let Ok(mapped) = buf.slice(..).get_mapped_range() {
                    let _ = publish_shm_frame_from_mapped(
                        &mapped,
                        inf.padded_bpr,
                        inf.width,
                        inf.height,
                        inf.pixel_format,
                        inf.camera_id,
                        inf.generation,
                        &inf.shm_writer,
                        &inf.notify_pub,
                        &inf.frame_id_counter,
                        &inf.fps_state,
                        inf.render_ms,
                        &ext.total_viewport_frames,
                    );
                }
                buf.unmap();
            }
        }
    }

    // 2. Execute raster SensorBatch readbacks (Camera / DepthCamera / RgbdCamera)
    if let Some(ref sb) = ext.sensor_batch {
        let t_rf_start = Instant::now();
        if sensor_prof_enabled() && sb.batch_seq > 30 && !PROF_STAGE_PRINTED.swap(true, Ordering::Relaxed) {
            let t_fin = prof_now_ns();
            let t_ue = PROF_T_UPDATE_END.load(Ordering::Relaxed);
            let t_ml = PROF_T_MAIN_LAST.load(Ordering::Relaxed);
            let t_ps = PROF_T_PREPARE_START.load(Ordering::Relaxed);
            let t_qs = PROF_T_QUEUE_START.load(Ordering::Relaxed);
            let t_gb = PROF_T_GRAPH_BEGIN.load(Ordering::Relaxed);
            let t_gs = PROF_T_GRAPH_SUBMIT.load(Ordering::Relaxed);
            let active_views = views.iter().filter(|(_, _, _, v)| v.is_some()).count();
            let ms = |a: u64, b: u64| b.saturating_sub(a) as f64 / 1e6;
            eprintln!(
                "[bevy-v2-stages] seq={} views={} | main_tail={:.2}ms extract={:.2}ms prepare={:.2}ms queue={:.2}ms graph_render={:.2}ms graph_submit={:.2}ms (sum={:.2}ms)",
                sb.batch_seq,
                active_views,
                ms(t_ue, t_ml),
                ms(t_ml, t_ps),
                ms(t_ps, t_qs),
                ms(t_qs, t_gb),
                ms(t_gb, t_gs),
                ms(t_gs, t_fin),
                ms(t_ue, t_fin),
            );
        }
        let render_graph_us = sb
            .prof
            .as_ref()
            .and_then(|p| p.update_done_at)
            .map(|t| t_rf_start.saturating_duration_since(t).as_micros() as u64)
            .unwrap_or(0);
        pipes.ensure_rgbd(dev);
        if sb.raster_jobs.iter().any(|j| j.wide_angle.is_some()) {
            pipes.ensure_wide_angle(dev);
        }
        let mut encoder = dev.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("gz_v2_sensor_batch_encoder"),
        });

        let ext_enabled = sb
            .sensor_pools
            .lock()
            .map(|p| p.is_enabled())
            .unwrap_or(false);

        struct DirectExtWrite {
            slot: u32,
            has_rgb: bool,
            has_depth: bool,
            rgb_bytes: u64,
            padded_bpr: u32,
            depth_off: u64,
            depth_bytes: u64,
        }
        struct RasterReadback {
            job: V2RasterSensorJob,
            direct_ext: Option<DirectExtWrite>,
            rgb_buf: Option<(wgpu::Buffer, u32)>,
            depth_buf: Option<wgpu::Buffer>,
        }
        let mut readbacks: Vec<RasterReadback> = Vec::with_capacity(sb.raster_jobs.len());

        for job in &sb.raster_jobs {
            let padded_bpr = align_to_256(job.width * 4);
            let rgb_ext_bytes = if job.want_rgb {
                (padded_bpr as u64) * (job.height as u64)
            } else {
                0
            };
            let depth_bytes = if job.want_depth {
                (job.width as u64) * (job.height as u64) * 4
            } else {
                0
            };
            // Align depth plane to 256 bytes (satisfies both Metal minStorageBufferOffsetAlignment
            // and `SENSOR_RING_PLANE_ALIGN = 64`).
            let depth_off = if rgb_ext_bytes > 0 {
                align_sensor_bytes(rgb_ext_bytes, 256)
            } else {
                0
            };
            let total_ext_needed = depth_off + depth_bytes;

            let color_gpu_img = if job.want_rgb && job.wide_angle.is_none() {
                job.color_image_id.and_then(|id| gpu_images.get(id))
            } else {
                None
            };
            let wide_face_views: Option<[&wgpu::TextureView; 6]> =
                job.wide_angle.as_ref().and_then(|wa| {
                    Some([
                        &*gpu_images.get(wa.face_image_ids[0])?.texture_view,
                        &*gpu_images.get(wa.face_image_ids[1])?.texture_view,
                        &*gpu_images.get(wa.face_image_ids[2])?.texture_view,
                        &*gpu_images.get(wa.face_image_ids[3])?.texture_view,
                        &*gpu_images.get(wa.face_image_ids[4])?.texture_view,
                        &*gpu_images.get(wa.face_image_ids[5])?.texture_view,
                    ])
                });
            let mut depth_view: Option<&wgpu::TextureView> = None;
            if job.want_depth {
                for (main_ent, vd, pp, _) in &views {
                    if main_ent == job.cam_entity {
                        if let Some(vd) = vd {
                            depth_view = Some(&vd.attachment.texture.default_view);
                        } else if let Some(pp) = pp {
                            if let Some(v) = pp.depth_only_view() {
                                depth_view = Some(v);
                            }
                        }
                        break;
                    }
                }
            }

            // macOS Apple Silicon unified-memory ZERO-COPY GPU-direct path:
            // Write RGBA8 texture copy / V2_WIDE_ANGLE_WGSL remap + V2_RGBD_DEPTH_WGSL linear
            // f32 depth DIRECTLY into the 16 KiB-aligned `IOSurfaceRing` slot via Metal
            // `newBufferWithBytesNoCopy` (`StorageModeShared`, `COPY_DST | STORAGE`).
            // Extended non-8-bit pixel formats (`PF_L16`, `PF_FLOAT32_*`) use the CPU unpack path
            // so the ring slot carries exact target pixel bytes!
            #[cfg(target_os = "macos")]
            let direct_ext: Option<DirectExtWrite> = if ext_enabled
                && !is_extended_pixel_format(job.pixel_format)
                && total_ext_needed > 0
                && (color_gpu_img.is_some() || wide_face_views.is_some() || depth_view.is_some())
            {
                let acquired = sb.sensor_pools.lock().ok().and_then(|mut pools| {
                    let writer = pools.get_or_create(job.sensor_id, total_ext_needed)?;
                    let mapping = writer.iosurface_gpu_mapping()?;
                    if mapping.3 < total_ext_needed {
                        return None;
                    }
                    let slot = writer.begin_write_gpu_slot()?;
                    Some((slot, mapping))
                });
                if let Some((slot, (backing, pool_id, generation, slot_size, slot_offsets))) =
                    acquired
                {
                    let slot_buf_opt = pipes
                        .get_or_create_metal_sensor_pool(
                            dev,
                            job.sensor_id,
                            backing,
                            pool_id,
                            generation,
                            slot_size,
                            slot_offsets,
                        )
                        .map(|p| p.buffers[slot as usize].clone());
                    if let Some(slot_buf) = slot_buf_opt {
                        let mut has_rgb = false;
                        if let (Some(wa), Some(fviews)) = (job.wide_angle.as_ref(), wide_face_views)
                        {
                            let params_buf = pipes.get_or_create_wide_params(dev, job.sensor_id);
                            let mut wp = wa.params;
                            wp.row_stride_u32 = padded_bpr / 4;
                            has_rgb = pipes.encode_wide_angle_pass(
                                dev,
                                queue,
                                fviews,
                                &wp,
                                &params_buf,
                                &slot_buf,
                                rgb_ext_bytes,
                                &mut encoder,
                            );
                        } else if let Some(gpu_img) = color_gpu_img {
                            encoder.copy_texture_to_buffer(
                                wgpu::TexelCopyTextureInfo {
                                    texture: &gpu_img.texture,
                                    mip_level: 0,
                                    origin: wgpu::Origin3d::ZERO,
                                    aspect: wgpu::TextureAspect::All,
                                },
                                wgpu::TexelCopyBufferInfo {
                                    buffer: &slot_buf,
                                    layout: wgpu::TexelCopyBufferLayout {
                                        offset: 0,
                                        bytes_per_row: Some(padded_bpr),
                                        rows_per_image: Some(job.height),
                                    },
                                },
                                wgpu::Extent3d {
                                    width: job.width,
                                    height: job.height,
                                    depth_or_array_layers: 1,
                                },
                            );
                            has_rgb = true;
                        }
                        let mut has_depth = false;
                        if let Some(dv) = depth_view {
                            if let Some(nz_depth_bytes) = std::num::NonZeroU64::new(depth_bytes) {
                                let depth_params =
                                    pipes.get_or_create_depth_params(dev, job.sensor_id);
                                let params = V2RgbdDepthParams {
                                    width: job.width,
                                    height: job.height,
                                    near_plane: job.near_plane,
                                    depth_near: job.depth_near,
                                    depth_far_sq: job.depth_far * job.depth_far,
                                    fx: job.fx,
                                    fy: job.fy,
                                    cx: job.cx,
                                    cy: job.cy,
                                    _p0: 0.0,
                                    _p1: 0.0,
                                    _p2: 0.0,
                                };
                                queue.write_buffer(&depth_params, 0, bytemuck::bytes_of(&params));
                                let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
                                    label: Some("gz_v2_rgbd_bg_direct"),
                                    layout: pipes.rgbd_layout.as_ref().unwrap(),
                                    entries: &[
                                        wgpu::BindGroupEntry {
                                            binding: 0,
                                            resource: wgpu::BindingResource::TextureView(dv),
                                        },
                                        wgpu::BindGroupEntry {
                                            binding: 1,
                                            resource: depth_params.as_entire_binding(),
                                        },
                                        wgpu::BindGroupEntry {
                                            binding: 2,
                                            resource: wgpu::BindingResource::Buffer(
                                                wgpu::BufferBinding {
                                                    buffer: &slot_buf,
                                                    offset: depth_off,
                                                    size: Some(nz_depth_bytes),
                                                },
                                            ),
                                        },
                                    ],
                                });
                                {
                                    let mut cpass =
                                        encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                                            label: Some("gz_v2_rgbd_depth_direct_pass"),
                                            timestamp_writes: None,
                                        });
                                    cpass.set_pipeline(pipes.rgbd_pipeline.as_ref().unwrap());
                                    cpass.set_bind_group(0, &bg, &[]);
                                    cpass.dispatch_workgroups(
                                        job.width.div_ceil(8),
                                        job.height.div_ceil(8),
                                        1,
                                    );
                                }
                                has_depth = true;
                            }
                        }
                        if has_rgb || has_depth {
                            Some(DirectExtWrite {
                                slot,
                                has_rgb,
                                has_depth,
                                rgb_bytes: if has_rgb { rgb_ext_bytes } else { 0 },
                                padded_bpr,
                                depth_off,
                                depth_bytes: if has_depth { depth_bytes } else { 0 },
                            })
                        } else {
                            if let Ok(mut pools) = sb.sensor_pools.lock() {
                                if let Some(writer) = pools.get_mut(job.sensor_id) {
                                    writer.cancel_write_slot(slot);
                                }
                            }
                            None
                        }
                    } else {
                        if let Ok(mut pools) = sb.sensor_pools.lock() {
                            if let Some(writer) = pools.get_mut(job.sensor_id) {
                                writer.cancel_write_slot(slot);
                            }
                        }
                        None
                    }
                } else {
                    None
                }
            } else {
                None
            };
            #[cfg(not(target_os = "macos"))]
            let direct_ext: Option<DirectExtWrite> = None;

            if direct_ext.is_some() {
                readbacks.push(RasterReadback {
                    job: job.clone(),
                    direct_ext,
                    rgb_buf: None,
                    depth_buf: None,
                });
                continue;
            }

            // Fallback staging readback (`PosixShmRing`, non-macOS, or `InlineCpu`)
            let (rgb_staging, padded_bpr, depth_params, depth_out, depth_staging) = {
                let b = pipes.get_or_create_sensor_bufs(dev, job.sensor_id, job.width, job.height);
                (
                    b.rgb_staging.clone(),
                    b.padded_bpr,
                    b.depth_params.clone(),
                    b.depth_out.clone(),
                    b.depth_staging.clone(),
                )
            };

            let mut rgb_buf = None;
            if let (Some(wa), Some(fviews)) = (job.wide_angle.as_ref(), wide_face_views) {
                let wide_bytes = (padded_bpr as u64) * (job.height as u64);
                let params_buf = pipes.get_or_create_wide_params(dev, job.sensor_id);
                let wide_out = pipes.get_or_create_wide_out(dev, job.sensor_id, wide_bytes);
                let mut wp = wa.params;
                wp.row_stride_u32 = padded_bpr / 4;
                if pipes.encode_wide_angle_pass(
                    dev,
                    queue,
                    fviews,
                    &wp,
                    &params_buf,
                    &wide_out,
                    wide_bytes,
                    &mut encoder,
                ) {
                    encoder.copy_buffer_to_buffer(&wide_out, 0, &rgb_staging, 0, wide_bytes);
                    rgb_buf = Some((rgb_staging, padded_bpr));
                }
            } else if let Some(gpu_img) = color_gpu_img {
                encoder.copy_texture_to_buffer(
                    wgpu::TexelCopyTextureInfo {
                        texture: &gpu_img.texture,
                        mip_level: 0,
                        origin: wgpu::Origin3d::ZERO,
                        aspect: wgpu::TextureAspect::All,
                    },
                    wgpu::TexelCopyBufferInfo {
                        buffer: &rgb_staging,
                        layout: wgpu::TexelCopyBufferLayout {
                            offset: 0,
                            bytes_per_row: Some(padded_bpr),
                            rows_per_image: Some(job.height),
                        },
                    },
                    wgpu::Extent3d {
                        width: job.width,
                        height: job.height,
                        depth_or_array_layers: 1,
                    },
                );
                rgb_buf = Some((rgb_staging, padded_bpr));
            }

            let mut depth_buf = None;
            if let Some(dv) = depth_view {
                let params = V2RgbdDepthParams {
                    width: job.width,
                    height: job.height,
                    near_plane: job.near_plane,
                    depth_near: job.depth_near,
                    depth_far_sq: job.depth_far * job.depth_far,
                    fx: job.fx,
                    fy: job.fy,
                    cx: job.cx,
                    cy: job.cy,
                    _p0: 0.0,
                    _p1: 0.0,
                    _p2: 0.0,
                };
                queue.write_buffer(&depth_params, 0, bytemuck::bytes_of(&params));
                let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some("gz_v2_rgbd_bg"),
                    layout: pipes.rgbd_layout.as_ref().unwrap(),
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: wgpu::BindingResource::TextureView(dv),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: depth_params.as_entire_binding(),
                        },
                        wgpu::BindGroupEntry {
                            binding: 2,
                            resource: depth_out.as_entire_binding(),
                        },
                    ],
                });
                {
                    let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                        label: Some("gz_v2_rgbd_depth_pass"),
                        timestamp_writes: None,
                    });
                    cpass.set_pipeline(pipes.rgbd_pipeline.as_ref().unwrap());
                    cpass.set_bind_group(0, &bg, &[]);
                    cpass.dispatch_workgroups(job.width.div_ceil(8), job.height.div_ceil(8), 1);
                }
                encoder.copy_buffer_to_buffer(&depth_out, 0, &depth_staging, 0, depth_bytes);
                depth_buf = Some(depth_staging);
            }

            readbacks.push(RasterReadback {
                job: job.clone(),
                direct_ext: None,
                rgb_buf,
                depth_buf,
            });
        }

        // Also encode any pipelined GPU compute sensor (e.g. GpuRays Lidar) into the
        // EXACT SAME CommandEncoder so raster + compute finish in ONE submission & ONE wait!
        struct ComputeReadback {
            job: V2ComputeSensorJob,
            staging: wgpu::Buffer,
            out_bytes: u64,
        }
        let mut compute_readbacks: Vec<ComputeReadback> = Vec::with_capacity(sb.compute_jobs.len());
        if !sb.compute_jobs.is_empty() {
            if let Ok(mut rt) = sb.rt_gpu.lock() {
                for cjob in &sb.compute_jobs {
                    if let Some((staging, out_bytes)) = rt.encode_raytrace_into(
                        dev,
                        queue,
                        &cjob.params,
                        &cjob.ray_table,
                        &mut encoder,
                    ) {
                        compute_readbacks.push(ComputeReadback {
                            job: cjob.clone(),
                            staging,
                            out_bytes,
                        });
                    }
                }
            }
        }

        let sub_idx = queue.submit(std::iter::once(encoder.finish()));
        for rb in &readbacks {
            if let Some((ref buf, _)) = rb.rgb_buf {
                buf.slice(..).map_async(wgpu::MapMode::Read, |_| {});
            }
            if let Some(ref buf) = rb.depth_buf {
                buf.slice(..).map_async(wgpu::MapMode::Read, |_| {});
            }
        }
        for crb in &compute_readbacks {
            crb.staging
                .slice(..crb.out_bytes)
                .map_async(wgpu::MapMode::Read, |_| {});
        }
        let gpu_submit_us = t_rf_start.elapsed().as_micros() as u64;
        let t_wait = Instant::now();
        let _ = render_device.poll(wgpu::PollType::Wait {
            submission_index: Some(sub_idx),
            timeout: Some(Duration::from_millis(2000)),
        });
        let gpu_wait_us = t_wait.elapsed().as_micros() as u64;
        let t_unpack = Instant::now();

        // Build unified ordered item list (precomputed + compute + raster) and write
        // directly from mapped GPU staging buffers into pre-allocated external
        // IOSurface/POSIX SHM ring slots (sending ~200-byte ExternalBufferDescriptors),
        // with automatic fallback to streaming inline encoding when disabled.
        let mut computed_items: Vec<(usize, SensorResultItem)> = sb.precomputed.clone();
        for crb in compute_readbacks {
            let ray_count = crb.job.params.ray_count as usize;
            let hit_bytes = ray_count * std::mem::size_of::<V2RayHitOut>();
            let item = if let Ok(mapped) = crb.staging.slice(..crb.out_bytes).get_mapped_range() {
                if mapped.len() >= hit_bytes {
                    if let Ok(hits) = bytemuck::try_cast_slice::<u8, V2RayHitOut>(&mapped[..hit_bytes])
                    {
                        hits_to_sensor_result_item(&crb.job, hits, Some(&sb.sensor_pools))
                    } else {
                        let mut hits = vec![V2RayHitOut::zeroed(); ray_count];
                        bytemuck::cast_slice_mut::<V2RayHitOut, u8>(&mut hits)
                            .copy_from_slice(&mapped[..hit_bytes]);
                        hits_to_sensor_result_item(&crb.job, &hits, Some(&sb.sensor_pools))
                    }
                } else {
                    hits_to_sensor_result_item(&crb.job, &[], Some(&sb.sensor_pools))
                }
            } else {
                hits_to_sensor_result_item(&crb.job, &[], Some(&sb.sensor_pools))
            };
            crb.staging.unmap();
            computed_items.push((crb.job.item_index, item));
        }

        enum OutSlot<'a> {
            Ready(&'a SensorResultItem),
            Raster(usize),
        }
        let mut slots: Vec<(usize, OutSlot)> =
            Vec::with_capacity(computed_items.len() + readbacks.len());
        for (idx, it) in &computed_items {
            slots.push((*idx, OutSlot::Ready(it)));
        }
        for (ri, rb) in readbacks.iter().enumerate() {
            slots.push((rb.job.item_index, OutSlot::Raster(ri)));
        }
        slots.sort_by_key(|(idx, _)| *idx);

        // Estimate wire size upfront (~512 B with external rings, or full inline size when disabled)
        let mut est_bytes = 64usize;
        for (_, it) in &computed_items {
            est_bytes += 64
                + it.rgb_data.len()
                + it.depth_data.len() * 4
                + it.intensity_data.len() * 4
                + it.return_index_data.len()
                + it.semantic_id_data.len() * 4
                + it.thermal_data.len() * 2
                + it.rgb_buf.encoded_size()
                + it.depth_buf.encoded_size()
                + it.intensity_buf.encoded_size()
                + it.thermal_buf.encoded_size()
                + it.semantic_buf.encoded_size();
            if (it.output_mask & SENSOR_OUT_BOUNDING_BOXES) != 0 {
                est_bytes += 4 + it.bounding_boxes.len() * 44;
            }
        }
        for rb in &readbacks {
            if ext_enabled {
                est_bytes += 384;
            } else {
                let px = (rb.job.width as usize) * (rb.job.height as usize);
                est_bytes += 96;
                if rb.rgb_buf.is_some() {
                    est_bytes += px * sensor_pixel_format_bpp(rb.job.pixel_format).max(4);
                }
                if rb.depth_buf.is_some() {
                    est_bytes += px * 4;
                }
            }
        }

        let reuse_buf = sb
            .reply_buf_pool
            .as_ref()
            .map(|p| take_pooled_reply_buf(p, est_bytes))
            .unwrap_or_else(|| Vec::with_capacity(est_bytes));
        let mut w = ByteWriter::from_reusable_vec(reuse_buf, est_bytes);
        w.begin_msg(MsgType::SensorBatchResult, 0);
        w.write_u64(sb.world_epoch);
        w.write_u64(sb.batch_seq);
        w.write_f64(sb.sim_time);
        w.write_u32(slots.len() as u32);

        for (_, slot) in slots {
            match slot {
                OutSlot::Ready(res) => {
                    w.write_u64(res.sensor_id);
                    w.write_u8(res.kind as u8);
                    w.write_u32(res.width);
                    w.write_u32(res.height);
                    w.write_u32(res.output_mask);
                    w.write_u32(res.pixel_format);
                    w.write_f32(res.render_ms);
                    w.write_bytes(&res.rgb_data);
                    w.write_f32_vec(&res.depth_data);
                    w.write_f32_vec(&res.intensity_data);
                    w.write_bytes(&res.return_index_data);
                    w.write_u32_vec(&res.semantic_id_data);
                    w.write_u16_vec(&res.thermal_data);
                    write_external_buffer_descriptor(&mut w, &res.rgb_buf);
                    write_external_buffer_descriptor(&mut w, &res.depth_buf);
                    write_external_buffer_descriptor(&mut w, &res.intensity_buf);
                    write_external_buffer_descriptor(&mut w, &res.thermal_buf);
                    write_external_buffer_descriptor(&mut w, &res.semantic_buf);
                    if (res.output_mask & SENSOR_OUT_BOUNDING_BOXES) != 0 {
                        let cnt = res.bounding_boxes.len().min(65536);
                        w.write_u32(cnt as u32);
                        for b in res.bounding_boxes.iter().take(cnt) {
                            w.write_u32(b.label);
                            for c in b.center {
                                w.write_f32(c);
                            }
                            for s in b.size {
                                w.write_f32(s);
                            }
                            for q in b.orientation {
                                w.write_f32(q);
                            }
                        }
                    }
                }
                OutSlot::Raster(ri) => {
                    let rb = &readbacks[ri];
                    if let Some(ref de) = rb.direct_ext {
                        // Zero-copy Metal GPU-direct `IOSurface` publish: GPU already wrote
                        // raw 256B-strided `PF_R8G8B8A8` + linear `PF_FLOAT32_R` depth directly
                        // into the shared `IOSurface` slot! Zero CPU pixel/depth copies.
                        let mut out_mask = 0u32;
                        let mut out_fmt = rb.job.pixel_format;
                        if de.has_rgb {
                            out_mask |= SENSOR_OUT_RGBA;
                            out_fmt = PF_R8G8B8A8;
                        }
                        if de.has_depth {
                            out_mask |= SENSOR_OUT_DEPTH;
                            if !de.has_rgb {
                                out_fmt = PF_FLOAT32_R;
                            }
                        }

                        w.write_u64(rb.job.sensor_id);
                        w.write_u8(rb.job.kind as u8);
                        w.write_u32(rb.job.width);
                        w.write_u32(rb.job.height);
                        w.write_u32(out_mask);
                        w.write_u32(out_fmt);
                        w.write_f32(rb.job.started_at.elapsed().as_secs_f32() * 1000.0);

                        let mut ext_rgb_desc = ExternalBufferDescriptor::default();
                        let mut ext_depth_desc = ExternalBufferDescriptor::default();
                        if let Ok(mut pools) = sb.sensor_pools.lock() {
                            if let Some(writer) = pools.get_mut(rb.job.sensor_id) {
                                let seq = writer.end_write(de.slot, 0);
                                if de.has_rgb && de.rgb_bytes > 0 {
                                    ext_rgb_desc = writer.make_descriptor(
                                        de.slot,
                                        seq,
                                        0,
                                        de.rgb_bytes,
                                        rb.job.width,
                                        rb.job.height,
                                        de.padded_bpr,
                                        PF_R8G8B8A8,
                                    );
                                }
                                if de.has_depth && de.depth_bytes > 0 {
                                    ext_depth_desc = writer.make_descriptor(
                                        de.slot,
                                        seq,
                                        de.depth_off,
                                        de.depth_bytes,
                                        rb.job.width,
                                        rb.job.height,
                                        rb.job.width * 4,
                                        PF_FLOAT32_R,
                                    );
                                }
                            }
                        }

                        w.write_u32(0); // rgb_data
                        w.write_u32(0); // depth_data
                        w.write_u32(0); // intensity_data
                        w.write_u32(0); // return_index_data
                        w.write_u32(0); // semantic_id_data
                        w.write_u32(0); // thermal_data
                        write_external_buffer_descriptor(&mut w, &ext_rgb_desc);
                        write_external_buffer_descriptor(&mut w, &ext_depth_desc);
                        w.write_u8(BufferKind::InlineCpu as u8); // intensity_buf
                        w.write_u8(BufferKind::InlineCpu as u8); // thermal_buf
                        w.write_u8(BufferKind::InlineCpu as u8); // semantic_buf
                        continue;
                    }

                    let rw = rb.job.width as usize;
                    let rh = rb.job.height as usize;
                    let ext_fmt = is_extended_pixel_format(rb.job.pixel_format);
                    let want_rgba = rb.job.pixel_format == PF_R8G8B8A8
                        || (!ext_fmt && (rb.job.output_mask & SENSOR_OUT_RGBA) != 0);
                    let want_bgr = rb.job.pixel_format == PF_B8G8R8;
                    let want_l8 = rb.job.pixel_format == PF_L8;

                    let rgb_view = rb
                        .rgb_buf
                        .as_ref()
                        .and_then(|(buf, bpr)| buf.slice(..).get_mapped_range().ok().map(|m| (m, *bpr as usize)));
                    let depth_view = rb
                        .depth_buf
                        .as_ref()
                        .and_then(|buf| buf.slice(..).get_mapped_range().ok());

                    // For 8-bit external POSIX SHM rings, emit raw GPU `PF_R8G8B8A8` with 256B row
                    // stride via a single contiguous memcpy (zero server-side RGBA->RGB swizzle;
                    // `RemoteSensor.cc` unpacks directly into `Image` with ARM64 NEON SIMD).
                    // For extended formats (`PF_L16`, `PF_FLOAT32_*`), convert into exact target bytes.
                    let mut out_mask = 0u32;
                    let mut out_fmt = rb.job.pixel_format;
                    let mut rgb_bpp = 3usize;
                    let mut rgb_ext_stride = 0usize;
                    let mut rgb_len = 0usize;
                    let mut ext_raw_rgba = false;
                    if let Some((ref _mapped, bpr)) = rgb_view {
                        if ext_fmt {
                            out_fmt = rb.job.pixel_format;
                            out_mask |= if out_fmt == PF_FLOAT32_RGBA {
                                SENSOR_OUT_RGBA
                            } else {
                                SENSOR_OUT_RGB
                            };
                            rgb_bpp = sensor_pixel_format_bpp(out_fmt);
                            rgb_ext_stride = rw * rgb_bpp;
                            rgb_len = rw * rh * rgb_bpp;
                        } else if ext_enabled {
                            out_fmt = PF_R8G8B8A8;
                            out_mask |= SENSOR_OUT_RGBA;
                            rgb_bpp = 4;
                            rgb_ext_stride = bpr;
                            rgb_len = bpr * rh;
                            ext_raw_rgba = true;
                        } else if want_rgba {
                            out_fmt = PF_R8G8B8A8;
                            out_mask |= SENSOR_OUT_RGBA;
                            rgb_bpp = 4;
                            rgb_len = rw * rh * 4;
                        } else if want_l8 {
                            out_fmt = PF_L8;
                            out_mask |= SENSOR_OUT_RGB;
                            rgb_bpp = 1;
                            rgb_len = rw * rh;
                        } else {
                            out_fmt = if want_bgr { PF_B8G8R8 } else { PF_R8G8B8 };
                            out_mask |= SENSOR_OUT_RGB;
                            rgb_bpp = 3;
                            rgb_len = rw * rh * 3;
                        }
                    }
                    let depth_count = rw * rh;
                    let depth_bytes = depth_count * 4;
                    let has_valid_depth = depth_view
                        .as_ref()
                        .is_some_and(|m| m.len() >= depth_bytes);
                    if has_valid_depth {
                        out_mask |= SENSOR_OUT_DEPTH;
                    }
                    let depth_len = if has_valid_depth { depth_bytes } else { 0 };

                    w.write_u64(rb.job.sensor_id);
                    w.write_u8(rb.job.kind as u8);
                    w.write_u32(rb.job.width);
                    w.write_u32(rb.job.height);
                    w.write_u32(out_mask);
                    w.write_u32(out_fmt);
                    w.write_f32(rb.job.started_at.elapsed().as_secs_f32() * 1000.0);

                    let depth_off = if rgb_len > 0 {
                        align_sensor_plane_offset(rgb_len as u64)
                    } else {
                        0
                    };
                    let total_needed = depth_off + depth_len as u64;
                    let mut ext_rgb_desc = ExternalBufferDescriptor::default();
                    let mut ext_depth_desc = ExternalBufferDescriptor::default();
                    let mut wrote_ext = false;

                    if ext_enabled && total_needed > 0 {
                        if let Ok(mut pools) = sb.sensor_pools.lock() {
                            if let Some(writer) = pools.get_or_create(rb.job.sensor_id, total_needed)
                            {
                                if let Some((slot, slot_buf)) = writer.begin_write() {
                                    if let Some((ref mapped, bpr)) = rgb_view {
                                        if ext_raw_rgba {
                                            slot_buf[0..rgb_len].copy_from_slice(&mapped[..rgb_len]);
                                        } else {
                                            write_rgba_mapped_to_dst(
                                                mapped,
                                                bpr,
                                                rw,
                                                rh,
                                                out_fmt,
                                                &mut slot_buf[0..rgb_len],
                                            );
                                        }
                                    }
                                    if has_valid_depth {
                                        if let Some(ref mapped) = depth_view {
                                            let doff = depth_off as usize;
                                            slot_buf[doff..doff + depth_bytes]
                                                .copy_from_slice(&mapped[..depth_bytes]);
                                        }
                                    }
                                    let seq = writer.end_write(slot, 0);
                                    if rgb_len > 0 {
                                        ext_rgb_desc = writer.make_descriptor(
                                            slot,
                                            seq,
                                            0,
                                            rgb_len as u64,
                                            rb.job.width,
                                            rb.job.height,
                                            rgb_ext_stride as u32,
                                            out_fmt,
                                        );
                                    }
                                    if depth_len > 0 {
                                        ext_depth_desc = writer.make_descriptor(
                                            slot,
                                            seq,
                                            depth_off,
                                            depth_len as u64,
                                            rb.job.width,
                                            rb.job.height,
                                            (rw * 4) as u32,
                                            PF_FLOAT32_R,
                                        );
                                    }
                                    wrote_ext = true;
                                }
                            }
                        }
                    }

                    if wrote_ext {
                        // Zero inline payload bytes — planes live zero-copy in IOSurface/SHM ring!
                        w.write_u32(0); // rgb_data
                        w.write_u32(0); // depth_data
                        w.write_u32(0); // intensity_data
                        w.write_u32(0); // return_index_data
                        w.write_u32(0); // semantic_id_data
                        w.write_u32(0); // thermal_data
                        write_external_buffer_descriptor(&mut w, &ext_rgb_desc);
                        write_external_buffer_descriptor(&mut w, &ext_depth_desc);
                        w.write_u8(BufferKind::InlineCpu as u8); // intensity_buf
                        w.write_u8(BufferKind::InlineCpu as u8); // thermal_buf
                        w.write_u8(BufferKind::InlineCpu as u8); // semantic_buf
                    } else {
                        // Inline fallback (`GZ_RENDERING_REMOTE_SENSOR_BUFFER=inline`)
                        if let Some((ref mapped, bpr)) = rgb_view {
                            let inline_rgb_len = rw * rh * rgb_bpp;
                            w.write_bytes_with(inline_rgb_len, |out| {
                                write_rgba_mapped_to_dst(mapped, bpr, rw, rh, out_fmt, out);
                            });
                        } else {
                            w.write_u32(0);
                        }
                        if has_valid_depth {
                            if let Some(ref mapped) = depth_view {
                                w.write_f32_raw_bytes(depth_count as u32, &mapped[..depth_bytes]);
                            } else {
                                w.write_u32(0);
                            }
                        } else {
                            w.write_u32(0);
                        }
                        // Empty intensity, return_index, semantic_id, thermal vectors
                        w.write_u32(0);
                        w.write_u32(0);
                        w.write_u32(0);
                        w.write_u32(0);
                        // 5 InlineCpu external buffer descriptors (0x00 * 5)
                        w.write_u8(BufferKind::InlineCpu as u8);
                        w.write_u8(BufferKind::InlineCpu as u8);
                        w.write_u8(BufferKind::InlineCpu as u8);
                        w.write_u8(BufferKind::InlineCpu as u8);
                        w.write_u8(BufferKind::InlineCpu as u8);
                    }

                    drop(rgb_view);
                    drop(depth_view);
                }
            }
        }

        for rb in &readbacks {
            if let Some((ref buf, _)) = rb.rgb_buf {
                buf.unmap();
            }
            if let Some(ref buf) = rb.depth_buf {
                buf.unmap();
            }
        }

        let encoded = w.finish_msg();
        let cpu_unpack_us = t_unpack.elapsed().as_micros() as u64;
        if let Some(mut p) = sb.prof.clone() {
            p.sync_overrides_us = LAST_SYNC_OVERRIDES_US.load(Ordering::Relaxed);
            p.render_graph_us = render_graph_us;
            p.gpu_submit_us = gpu_submit_us;
            p.gpu_wait_us = gpu_wait_us;
            p.cpu_unpack_us = cpu_unpack_us;
            p.proto_encode_us = 0; // fused into streaming unpack!
            p.payload_bytes = encoded.len();
            sensor_prof_record_stage(p);
        }
        let _ = sb.reply_tx.send(vec![encoded]);
    }

    // 3. Viewport readbacks into Tier 1 CPU SHM rings
    for vp_job in &ext.viewport_jobs {
        let Some(gpu_img) = gpu_images.get(vp_job.color_image_id) else {
            // Image asset still uploading; if a ViewportConfig reply was waiting, do not drop it silently
            if let Some((ref tx, ref rep)) = vp_job.sync_reply {
                let _ = tx.send(vec![encode_viewport_config_reply(rep)]);
            }
            continue;
        };

        let ring = pipes.get_or_create_viewport_ring(dev, vp_job.key, vp_job.width, vp_job.height);
        let need_sync = vp_job.sync_reply.is_some() || vp_job.screenshot_out.is_some();

        // Pick a staging buffer slot that is not currently in-flight
        let mut slot_idx = None;
        for off in 0..2 {
            let cand = (ring.next_slot + off) % 2;
            if ring.in_flight[cand].is_none() {
                slot_idx = Some(cand);
                break;
            }
        }
        // If both staging buffers are in-flight and we need a synchronous reply, wait for one
        if slot_idx.is_none() && need_sync {
            let _ = render_device.poll(wgpu::PollType::Wait {
                submission_index: None,
                timeout: Some(Duration::from_millis(2000)),
            });
            for s in 0..2 {
                if let Some(inf) = ring.in_flight[s].take() {
                    ring.buffers[inf.slot_idx].unmap();
                    slot_idx = Some(s);
                    break;
                }
            }
        }
        let Some(slot_idx) = slot_idx else {
            // Back-pressure: skip this async copy until GPU finishes the previous staging buffer
            continue;
        };
        ring.next_slot = (slot_idx + 1) % 2;

        let padded_bpr = ring.padded_bpr;
        let staging_buf = &ring.buffers[slot_idx];
        let mut encoder = dev.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("gz_v2_vp_copy"),
        });
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &gpu_img.texture,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: staging_buf,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded_bpr),
                    rows_per_image: Some(vp_job.height),
                },
            },
            wgpu::Extent3d {
                width: vp_job.width,
                height: vp_job.height,
                depth_or_array_layers: 1,
            },
        );
        queue.submit(std::iter::once(encoder.finish()));

        if need_sync {
            let slice = staging_buf.slice(..);
            slice.map_async(wgpu::MapMode::Read, |_| {});
            let _ = render_device.poll(wgpu::PollType::Wait {
                submission_index: None,
                timeout: Some(Duration::from_millis(2000)),
            });
            let raw_render_ms = vp_job.started_at.elapsed().as_secs_f32() * 1000.0;
            if let Ok(mapped) = slice.get_mapped_range() {
                let _ = publish_shm_frame_from_mapped(
                    &mapped,
                    padded_bpr,
                    vp_job.width,
                    vp_job.height,
                    vp_job.pixel_format,
                    vp_job.camera_id,
                    vp_job.generation,
                    &vp_job.shm_writer,
                    &vp_job.notify_pub,
                    &vp_job.frame_id_counter,
                    &vp_job.fps_state,
                    raw_render_ms,
                    &ext.total_viewport_frames,
                );
            }
            staging_buf.unmap();

            if let Some(ref shot_path) = vp_job.screenshot_out {
                if save_shm_screenshot_png(&vp_job.shm_writer, shot_path) {
                    ext.screenshot_saved.store(true, Ordering::Release);
                }
            }
            if let Some((ref tx, ref rep)) = vp_job.sync_reply {
                let _ = tx.send(vec![encode_viewport_config_reply(rep)]);
            }
        } else {
            // Capture active frame render+encode+submit duration BEFORE the next
            // tick's inter-frame pacing sleep so SHM `render_ms` reflects real
            // renderer frame time rather than including idle target-FPS sleep.
            let raw_render_ms = vp_job.started_at.elapsed().as_secs_f32() * 1000.0;
            // Non-stalling async staging readback: map_async completes on GPU while Bevy renders frame N+1!
            let ready = Arc::new(AtomicBool::new(false));
            let ready_cb = ready.clone();
            staging_buf.slice(..).map_async(wgpu::MapMode::Read, move |res| {
                if res.is_ok() {
                    ready_cb.store(true, Ordering::Release);
                }
            });
            let submit_seq = ring.next_submit_seq;
            ring.next_submit_seq = ring.next_submit_seq.wrapping_add(1);
            ring.in_flight[slot_idx] = Some(InFlightViewportCopy {
                slot_idx,
                submit_seq,
                ready,
                camera_id: vp_job.camera_id,
                generation: vp_job.generation,
                width: vp_job.width,
                height: vp_job.height,
                padded_bpr,
                pixel_format: vp_job.pixel_format,
                shm_writer: vp_job.shm_writer.clone(),
                notify_pub: vp_job.notify_pub.clone(),
                frame_id_counter: vp_job.frame_id_counter.clone(),
                fps_state: vp_job.fps_state.clone(),
                render_ms: raw_render_ms,
            });
        }
    }
    if let Ok(mut fin) = ext.last_render_finish.lock() {
        *fin = Some(Instant::now());
    }
}

// ============================================================================
// Wasm32 Non-Blocking Async WebGPU Sensor Pipelines & Readback
// ============================================================================

#[cfg(target_arch = "wasm32")]
struct MapBufferState {
    result: Option<Result<(), wgpu::BufferAsyncError>>,
    waker: Option<std::task::Waker>,
}

#[cfg(target_arch = "wasm32")]
pub(crate) struct MapBufferFuture {
    state: Arc<Mutex<MapBufferState>>,
}

#[cfg(target_arch = "wasm32")]
impl std::future::Future for MapBufferFuture {
    type Output = Result<(), wgpu::BufferAsyncError>;

    fn poll(
        self: std::pin::Pin<&mut Self>,
        cx: &mut std::task::Context<'_>,
    ) -> std::task::Poll<Self::Output> {
        let mut st = self.state.lock().unwrap();
        if let Some(res) = st.result.take() {
            std::task::Poll::Ready(res)
        } else {
            st.waker = Some(cx.waker().clone());
            std::task::Poll::Pending
        }
    }
}

#[cfg(target_arch = "wasm32")]
pub(crate) fn map_buffer_read_async(buf: &wgpu::Buffer, len: u64) -> MapBufferFuture {
    let state = Arc::new(Mutex::new(MapBufferState {
        result: None,
        waker: None,
    }));
    let st_cb = state.clone();
    buf.slice(..len).map_async(wgpu::MapMode::Read, move |res| {
        let waker = {
            let mut g = st_cb.lock().unwrap();
            g.result = Some(res);
            g.waker.take()
        };
        if let Some(w) = waker {
            w.wake();
        }
    });
    MapBufferFuture { state }
}

#[cfg(target_arch = "wasm32")]
#[derive(Default)]
struct WasmSensorGpuState {
    rgbd_pipeline: Option<wgpu::ComputePipeline>,
    rgbd_layout: Option<wgpu::BindGroupLayout>,
    wide_pipeline: Option<wgpu::ComputePipeline>,
    wide_layout: Option<wgpu::BindGroupLayout>,
    wide_sampler: Option<wgpu::Sampler>,
    rt_pipeline: Option<wgpu::ComputePipeline>,
    rt_layout: Option<wgpu::BindGroupLayout>,
    blas_nodes_buf: Option<wgpu::Buffer>,
    blas_tris_buf: Option<wgpu::Buffer>,
    blas_version: u64,
    tlas_nodes_buf: Option<wgpu::Buffer>,
    tlas_nodes_cap: u64,
    tlas_inst_buf: Option<wgpu::Buffer>,
    tlas_inst_cap: u64,
    tlas_version: u64,
}

#[cfg(target_arch = "wasm32")]
thread_local! {
    static WASM_SENSOR_GPU: std::cell::RefCell<WasmSensorGpuState> =
        std::cell::RefCell::new(WasmSensorGpuState::default());
}

#[cfg(target_arch = "wasm32")]
impl WasmSensorGpuState {
    fn ensure_rgbd(&mut self, dev: &wgpu::Device) {
        if self.rgbd_pipeline.is_some() {
            return;
        }
        let shader = dev.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("gz_v2_wasm_rgbd_depth_shader"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(V2_RGBD_DEPTH_WGSL)),
        });
        let bgl = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("gz_v2_wasm_rgbd_depth_bgl"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Depth,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let pl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("gz_v2_wasm_rgbd_depth_pl"),
            bind_group_layouts: &[Some(&bgl)],
            immediate_size: 0,
        });
        let pipe = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("gz_v2_wasm_rgbd_depth_pipe"),
            layout: Some(&pl),
            module: &shader,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        self.rgbd_layout = Some(bgl);
        self.rgbd_pipeline = Some(pipe);
    }

    fn ensure_rt(&mut self, dev: &wgpu::Device) {
        if self.rt_pipeline.is_some() {
            return;
        }
        let shader = dev.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("gz_v2_wasm_rt_shader"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(V2_RAYTRACE_WGSL)),
        });
        let ro_storage = |binding| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Storage { read_only: true },
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        };
        let bgl = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("gz_v2_wasm_rt_bgl"),
            entries: &[
                ro_storage(0),
                ro_storage(1),
                ro_storage(2),
                ro_storage(3),
                ro_storage(4),
                wgpu::BindGroupLayoutEntry {
                    binding: 5,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 6,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let pl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("gz_v2_wasm_rt_pl"),
            bind_group_layouts: &[Some(&bgl)],
            immediate_size: 0,
        });
        let pipe = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("gz_v2_wasm_rt_pipe"),
            layout: Some(&pl),
            module: &shader,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        self.rt_layout = Some(bgl);
        self.rt_pipeline = Some(pipe);
    }

    fn upload_bvh_if_needed(
        &mut self,
        dev: &wgpu::Device,
        queue: &wgpu::Queue,
        bvh: &V2BvhCache,
    ) -> bool {
        self.ensure_rt(dev);

        let limits = dev.limits();
        let max_bind = (limits.max_storage_buffer_binding_size as u64).min(limits.max_buffer_size);

        if self.blas_nodes_buf.is_none() || self.blas_version != bvh.blas_version {
            let dummy_node = [V2BvhNode::zeroed()];
            let nbytes = if bvh.blas_nodes.is_empty() {
                bytemuck::cast_slice(&dummy_node)
            } else {
                bytemuck::cast_slice(&bvh.blas_nodes)
            };
            let dummy_tri = [V2Tri::zeroed()];
            let tbytes = if bvh.blas_tris.is_empty() {
                bytemuck::cast_slice(&dummy_tri)
            } else {
                bytemuck::cast_slice(&bvh.blas_tris)
            };
            let n_size = nbytes.len().max(32) as u64;
            let t_size = tbytes.len().max(48) as u64;
            if n_size > max_bind || t_size > max_bind {
                warn!(
                    "[bevy-v2-web] BLAS buffers ({} B nodes, {} B tris) exceed WebGPU storage limit ({} B); falling back to CPU BVH raytrace",
                    n_size, t_size, max_bind
                );
                return false;
            }
            let nb = dev.create_buffer(&wgpu::BufferDescriptor {
                label: Some("gz_v2_wasm_blas_nodes"),
                size: n_size,
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            queue.write_buffer(&nb, 0, nbytes);
            let tb = dev.create_buffer(&wgpu::BufferDescriptor {
                label: Some("gz_v2_wasm_blas_tris"),
                size: t_size,
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            queue.write_buffer(&tb, 0, tbytes);
            self.blas_nodes_buf = Some(nb);
            self.blas_tris_buf = Some(tb);
            self.blas_version = bvh.blas_version;
        }

        if self.tlas_nodes_buf.is_none() || self.tlas_version != bvh.tlas_version {
            let dummy_node = [V2BvhNode::zeroed()];
            let nbytes = if bvh.tlas_nodes.is_empty() {
                bytemuck::cast_slice(&dummy_node)
            } else {
                bytemuck::cast_slice(&bvh.tlas_nodes)
            };
            let dummy_inst = [V2GpuInstance::zeroed()];
            let ibytes = if bvh.tlas_gpu_instances.is_empty() {
                bytemuck::cast_slice(&dummy_inst)
            } else {
                bytemuck::cast_slice(&bvh.tlas_gpu_instances)
            };
            let need_n = (nbytes.len().max(32)) as u64;
            let need_i = (ibytes.len().max(144)) as u64;
            if need_n > max_bind || need_i > max_bind {
                return false;
            }
            if self.tlas_nodes_buf.is_none() || self.tlas_nodes_cap < need_n {
                let cap = need_n.next_power_of_two().max(1024).min(max_bind);
                self.tlas_nodes_buf = Some(dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("gz_v2_wasm_tlas_nodes"),
                    size: cap,
                    usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                }));
                self.tlas_nodes_cap = cap;
            }
            queue.write_buffer(self.tlas_nodes_buf.as_ref().unwrap(), 0, nbytes);

            if self.tlas_inst_buf.is_none() || self.tlas_inst_cap < need_i {
                let cap = need_i.next_power_of_two().max(1024).min(max_bind);
                self.tlas_inst_buf = Some(dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("gz_v2_wasm_tlas_insts"),
                    size: cap,
                    usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                }));
                self.tlas_inst_cap = cap;
            }
            queue.write_buffer(self.tlas_inst_buf.as_ref().unwrap(), 0, ibytes);
            self.tlas_version = bvh.tlas_version;
        }
        true
    }

    /// Encode a single compute raytrace job using fresh per-job params/ray-table/output/staging
    /// buffers so multiple compute sensors and overlapping async `map_async()` tasks never collide.
    fn encode_raytrace_fresh(
        &mut self,
        dev: &wgpu::Device,
        queue: &wgpu::Queue,
        params: &V2TraceParams,
        ray_table: &[V2RayTableEntry],
        encoder: &mut wgpu::CommandEncoder,
    ) -> Option<(wgpu::Buffer, u64)> {
        let ray_count = params.ray_count as usize;
        if ray_count == 0 || self.blas_nodes_buf.is_none() || self.tlas_nodes_buf.is_none() {
            return None;
        }
        self.ensure_rt(dev);

        let dummy_rt = [V2RayTableEntry::zeroed()];
        let rt_bytes = if ray_table.is_empty() {
            bytemuck::cast_slice(&dummy_rt)
        } else {
            bytemuck::cast_slice(ray_table)
        };
        let rt_buf = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_v2_wasm_ray_table"),
            size: rt_bytes.len().max(32) as u64,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&rt_buf, 0, rt_bytes);

        let params_buf = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_v2_wasm_rt_params"),
            size: std::mem::size_of::<V2TraceParams>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&params_buf, 0, bytemuck::bytes_of(params));

        let out_bytes = (ray_count * std::mem::size_of::<V2RayHitOut>()) as u64;
        let alloc_bytes = out_bytes.max(64);
        let out_gpu = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_v2_wasm_rt_out"),
            size: alloc_bytes,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
            mapped_at_creation: false,
        });
        let out_staging = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_v2_wasm_rt_staging"),
            size: alloc_bytes,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });

        let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("gz_v2_wasm_rt_bg"),
            layout: self.rt_layout.as_ref().unwrap(),
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: self.blas_nodes_buf.as_ref().unwrap().as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: self.blas_tris_buf.as_ref().unwrap().as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: self.tlas_nodes_buf.as_ref().unwrap().as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: self.tlas_inst_buf.as_ref().unwrap().as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: rt_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: params_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: out_gpu.as_entire_binding(),
                },
            ],
        });

        {
            let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("gz_v2_wasm_rt_pass"),
                timestamp_writes: None,
            });
            cpass.set_pipeline(self.rt_pipeline.as_ref().unwrap());
            cpass.set_bind_group(0, &bg, &[]);
            cpass.dispatch_workgroups((params.ray_count).div_ceil(64), 1, 1);
        }
        encoder.copy_buffer_to_buffer(&out_gpu, 0, &out_staging, 0, out_bytes);
        Some((out_staging, out_bytes))
    }

    /// Encode a single RGB-D depth extraction compute pass using fresh per-job buffers.
    fn encode_rgbd_depth_fresh(
        &mut self,
        dev: &wgpu::Device,
        queue: &wgpu::Queue,
        depth_view: &wgpu::TextureView,
        job: &V2RasterSensorJob,
        encoder: &mut wgpu::CommandEncoder,
    ) -> Option<(wgpu::Buffer, u64)> {
        let depth_bytes = (job.width as u64) * (job.height as u64) * 4;
        if depth_bytes == 0 {
            return None;
        }
        self.ensure_rgbd(dev);

        let params = V2RgbdDepthParams {
            width: job.width,
            height: job.height,
            near_plane: job.near_plane,
            depth_near: job.depth_near,
            depth_far_sq: job.depth_far * job.depth_far,
            fx: job.fx,
            fy: job.fy,
            cx: job.cx,
            cy: job.cy,
            _p0: 0.0,
            _p1: 0.0,
            _p2: 0.0,
        };
        let params_buf = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_v2_wasm_depth_params"),
            size: std::mem::size_of::<V2RgbdDepthParams>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&params_buf, 0, bytemuck::bytes_of(&params));

        let alloc_bytes = depth_bytes.max(64);
        let depth_out = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_v2_wasm_depth_out"),
            size: alloc_bytes,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
            mapped_at_creation: false,
        });
        let depth_staging = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_v2_wasm_depth_staging"),
            size: alloc_bytes,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });

        let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("gz_v2_wasm_rgbd_bg"),
            layout: self.rgbd_layout.as_ref().unwrap(),
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(depth_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: params_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: depth_out.as_entire_binding(),
                },
            ],
        });
        {
            let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("gz_v2_wasm_rgbd_depth_pass"),
                timestamp_writes: None,
            });
            cpass.set_pipeline(self.rgbd_pipeline.as_ref().unwrap());
            cpass.set_bind_group(0, &bg, &[]);
            cpass.dispatch_workgroups(job.width.div_ceil(8), job.height.div_ceil(8), 1);
        }
        encoder.copy_buffer_to_buffer(&depth_out, 0, &depth_staging, 0, depth_bytes);
        Some((depth_staging, depth_bytes))
    }

    fn ensure_wide_angle(&mut self, dev: &wgpu::Device) {
        if self.wide_pipeline.is_some() {
            return;
        }
        let tex_entry = |binding| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Float { filterable: true },
                view_dimension: wgpu::TextureViewDimension::D2,
                multisampled: false,
            },
            count: None,
        };
        let bgl = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("gz_v2_wasm_wide_angle_bgl"),
            entries: &[
                tex_entry(0),
                tex_entry(1),
                tex_entry(2),
                tex_entry(3),
                tex_entry(4),
                tex_entry(5),
                wgpu::BindGroupLayoutEntry {
                    binding: 6,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 7,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 8,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let pl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("gz_v2_wasm_wide_angle_pl"),
            bind_group_layouts: &[Some(&bgl)],
            immediate_size: 0,
        });
        let shader = dev.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("gz_v2_wasm_wide_angle_wgsl"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(V2_WIDE_ANGLE_WGSL)),
        });
        let pipe = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("gz_v2_wasm_wide_angle_pipe"),
            layout: Some(&pl),
            module: &shader,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        let sampler = dev.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("gz_v2_wasm_wide_angle_sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            address_mode_w: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Nearest,
            ..Default::default()
        });
        self.wide_layout = Some(bgl);
        self.wide_pipeline = Some(pipe);
        self.wide_sampler = Some(sampler);
    }

    fn encode_wide_angle_fresh(
        &mut self,
        dev: &wgpu::Device,
        queue: &wgpu::Queue,
        face_views: [&wgpu::TextureView; 6],
        params: &V2WideAngleParams,
        padded_bpr: u32,
        encoder: &mut wgpu::CommandEncoder,
    ) -> Option<(wgpu::Buffer, u32, u64)> {
        let out_bytes = (padded_bpr as u64) * (params.height as u64);
        if out_bytes == 0 {
            return None;
        }
        self.ensure_wide_angle(dev);
        let mut wp = *params;
        wp.row_stride_u32 = padded_bpr / 4;
        let params_buf = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_v2_wasm_wide_params"),
            size: std::mem::size_of::<V2WideAngleParams>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&params_buf, 0, bytemuck::bytes_of(&wp));

        let alloc_bytes = out_bytes.max(256);
        let wide_out = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_v2_wasm_wide_out"),
            size: alloc_bytes,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
            mapped_at_creation: false,
        });
        let wide_staging = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_v2_wasm_wide_staging"),
            size: alloc_bytes,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });

        let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("gz_v2_wasm_wide_bg"),
            layout: self.wide_layout.as_ref().unwrap(),
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(face_views[0]),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(face_views[1]),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(face_views[2]),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::TextureView(face_views[3]),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: wgpu::BindingResource::TextureView(face_views[4]),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: wgpu::BindingResource::TextureView(face_views[5]),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: wgpu::BindingResource::Sampler(self.wide_sampler.as_ref().unwrap()),
                },
                wgpu::BindGroupEntry {
                    binding: 7,
                    resource: params_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 8,
                    resource: wide_out.as_entire_binding(),
                },
            ],
        });
        {
            let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("gz_v2_wasm_wide_pass"),
                timestamp_writes: None,
            });
            cpass.set_pipeline(self.wide_pipeline.as_ref().unwrap());
            cpass.set_bind_group(0, &bg, &[]);
            cpass.dispatch_workgroups(wp.width.div_ceil(8), wp.height.div_ceil(8), 1);
        }
        encoder.copy_buffer_to_buffer(&wide_out, 0, &wide_staging, 0, out_bytes);
        Some((wide_staging, padded_bpr, out_bytes))
    }
}

#[cfg(target_arch = "wasm32")]
fn wasm_hits_to_sensor_result_item(
    job: &V2ComputeSensorJob,
    hits: &[V2RayHitOut],
) -> SensorResultItem {
    let mut res = SensorResultItem {
        sensor_id: job.sensor_id,
        kind: job.kind,
        width: job.width,
        height: job.height,
        ..Default::default()
    };
    let n = hits.len();
    let sab_ready = sab_ring::is_sab_sensor_pool_installed();

    match job.kind {
        SensorKind::GpuRays => {
            res.pixel_format = PF_FLOAT32_RGB;
            res.output_mask |= SENSOR_OUT_DEPTH;
            if job.want_intensity {
                res.output_mask |= SENSOR_OUT_INTENSITY;
            }
            if job.want_return_index {
                res.return_index_data = hits.iter().map(|h| h.return_index as u8).collect();
                res.output_mask |= SENSOR_OUT_RETURN_INDEX;
            }
            if job.want_semantic_id {
                res.output_mask |= SENSOR_OUT_SEMANTIC_ID;
            }

            let mut wrote_sab = false;
            if sab_ready && n > 0 {
                let mut depth_bytes = Vec::with_capacity(n * 4);
                for h in hits {
                    depth_bytes.extend_from_slice(&h.distance.to_le_bytes());
                }
                let mut int_bytes = if job.want_intensity {
                    let mut v = Vec::with_capacity(n * 4);
                    for h in hits {
                        v.extend_from_slice(&h.aux.to_le_bytes());
                    }
                    v
                } else {
                    Vec::new()
                };
                let mut sem_bytes = if job.want_semantic_id {
                    let mut v = Vec::with_capacity(n * 4);
                    for h in hits {
                        v.extend_from_slice(&h.semantic_id.to_le_bytes());
                    }
                    v
                } else {
                    Vec::new()
                };

                let depth_len = depth_bytes.len() as u64;
                let int_len = int_bytes.len() as u64;
                let sem_len = sem_bytes.len() as u64;
                let depth_off = 0u64;
                let int_off = sab_ring::align_sensor_plane(depth_off + depth_len);
                let sem_off = sab_ring::align_sensor_plane(int_off + int_len);
                let total_needed = sem_off + sem_len;

                let mut planes: Vec<(u64, &[u8])> = Vec::with_capacity(3);
                planes.push((depth_off, &depth_bytes));
                if !int_bytes.is_empty() {
                    planes.push((int_off, &int_bytes));
                }
                if !sem_bytes.is_empty() {
                    planes.push((sem_off, &sem_bytes));
                }

                if let Some(slot) =
                    sab_ring::sab_sensor_write_planes(job.sensor_id, total_needed, &planes)
                {
                    res.depth_buf = slot.make_descriptor(
                        depth_off,
                        depth_len,
                        job.width,
                        job.height,
                        job.width * 4,
                        PF_FLOAT32_R,
                    );
                    if job.want_intensity {
                        res.intensity_buf = slot.make_descriptor(
                            int_off,
                            int_len,
                            job.width,
                            job.height,
                            job.width * 4,
                            PF_FLOAT32_R,
                        );
                    }
                    if job.want_semantic_id {
                        res.semantic_buf = slot.make_descriptor(
                            sem_off,
                            sem_len,
                            job.width,
                            job.height,
                            job.width * 4,
                            PF_UNKNOWN,
                        );
                    }
                    wrote_sab = true;
                }
                int_bytes.clear();
                sem_bytes.clear();
            }

            if !wrote_sab {
                res.depth_data = hits.iter().map(|h| h.distance).collect();
                if job.want_intensity {
                    res.intensity_data = hits.iter().map(|h| h.aux).collect();
                }
                if job.want_semantic_id {
                    res.semantic_id_data = hits.iter().map(|h| h.semantic_id).collect();
                }
            }
        }
        SensorKind::ThermalCamera => {
            let is_l8 = job.pixel_format == PF_L8;
            let max_q: f32 = if is_l8 { 255.0 } else { 65535.0 };
            let out_pf = if is_l8 { PF_L8 } else { PF_L16 };
            res.pixel_format = out_pf;
            res.output_mask = SENSOR_OUT_THERMAL;
            let mut wrote_sab = false;
            if sab_ready && n > 0 {
                let mut th_bytes = Vec::with_capacity(n * 2);
                for hit in hits {
                    let mut temp = hit.aux;
                    if job.thermal_has_clamp {
                        temp = temp.clamp(job.thermal_min, job.thermal_max);
                    }
                    let q = (temp / job.thermal_resolution).round().clamp(0.0, max_q) as u16;
                    th_bytes.extend_from_slice(&q.to_le_bytes());
                }
                let th_len = th_bytes.len() as u64;
                if let Some(slot) =
                    sab_ring::sab_sensor_write_planes(job.sensor_id, th_len, &[(0, &th_bytes)])
                {
                    res.thermal_buf = slot.make_descriptor(
                        0,
                        th_len,
                        job.width,
                        job.height,
                        job.width * 2,
                        out_pf,
                    );
                    wrote_sab = true;
                }
            }
            if !wrote_sab {
                res.thermal_data = hits
                    .iter()
                    .map(|hit| {
                        let mut temp = hit.aux;
                        if job.thermal_has_clamp {
                            temp = temp.clamp(job.thermal_min, job.thermal_max);
                        }
                        (temp / job.thermal_resolution).round().clamp(0.0, max_q) as u16
                    })
                    .collect();
            }
        }
        SensorKind::SegmentationCamera => {
            res.pixel_format = PF_R8G8B8;
            if job.want_semantic_id {
                res.output_mask |= SENSOR_OUT_SEMANTIC_ID;
            }
            if job.want_seg_rgb {
                res.output_mask |= SENSOR_OUT_RGB;
            }
            let bg_sem = if job.params.seg_type == 1 {
                (job.seg_bg_label & 0xFF) << 16
            } else {
                job.seg_bg_label & 0xFF
            };
            let color_for = |sem: u32| -> [u8; 3] {
                if sem == bg_sem {
                    job.seg_bg_color
                } else {
                    deterministic_seg_color(sem)
                }
            };
            let mut wrote_sab = false;
            if sab_ready && n > 0 && (job.want_seg_rgb || job.want_semantic_id) {
                let rgb_bytes = if job.want_seg_rgb {
                    let mut v = Vec::with_capacity(n * 3);
                    for hit in hits {
                        v.extend_from_slice(&color_for(hit.semantic_id));
                    }
                    v
                } else {
                    Vec::new()
                };
                let sem_bytes = if job.want_semantic_id {
                    let mut v = Vec::with_capacity(n * 4);
                    for hit in hits {
                        v.extend_from_slice(&hit.semantic_id.to_le_bytes());
                    }
                    v
                } else {
                    Vec::new()
                };
                let rgb_len = rgb_bytes.len() as u64;
                let sem_len = sem_bytes.len() as u64;
                let rgb_off = 0u64;
                let sem_off = if rgb_len > 0 {
                    sab_ring::align_sensor_plane(rgb_len)
                } else {
                    0
                };
                let total_needed = sem_off + sem_len;
                let mut planes: Vec<(u64, &[u8])> = Vec::with_capacity(2);
                if !rgb_bytes.is_empty() {
                    planes.push((rgb_off, &rgb_bytes));
                }
                if !sem_bytes.is_empty() {
                    planes.push((sem_off, &sem_bytes));
                }
                if let Some(slot) =
                    sab_ring::sab_sensor_write_planes(job.sensor_id, total_needed, &planes)
                {
                    if job.want_seg_rgb {
                        res.rgb_buf = slot.make_descriptor(
                            rgb_off,
                            rgb_len,
                            job.width,
                            job.height,
                            job.width * 3,
                            PF_R8G8B8,
                        );
                    }
                    if job.want_semantic_id {
                        res.semantic_buf = slot.make_descriptor(
                            sem_off,
                            sem_len,
                            job.width,
                            job.height,
                            job.width * 4,
                            PF_UNKNOWN,
                        );
                    }
                    wrote_sab = true;
                }
            }
            if !wrote_sab {
                if job.want_semantic_id {
                    res.semantic_id_data = hits.iter().map(|h| h.semantic_id).collect();
                }
                if job.want_seg_rgb {
                    let mut rgb = Vec::with_capacity(n * 3);
                    for hit in hits {
                        rgb.extend_from_slice(&color_for(hit.semantic_id));
                    }
                    res.rgb_data = rgb;
                }
            }
        }
        SensorKind::BoundingBoxCamera => {
            res.pixel_format = PF_UNKNOWN;
            res.output_mask = SENSOR_OUT_BOUNDING_BOXES;
            res.bounding_boxes = compute_bounding_boxes(job, hits);
        }
        _ => {}
    }

    res.render_ms = job.started_at.elapsed().as_secs_f32() * 1000.0;
    res
}

#[cfg(target_arch = "wasm32")]
#[allow(clippy::too_many_arguments)]
fn execute_wasm_compute_batch_async(
    world_epoch: u64,
    batch_seq: u64,
    sim_time: f64,
    bvh_snap: Option<Arc<V2BvhCache>>,
    mut precomputed: Vec<(usize, SensorResultItem)>,
    compute_jobs: Vec<V2ComputeSensorJob>,
    reply_tx: Sender<Vec<Vec<u8>>>,
    sensor_frames_rendered: Arc<AtomicU64>,
    gpu_handles: &V2SharedGpuHandles,
) {
    if compute_jobs.is_empty() {
        precomputed.sort_by_key(|(idx, _)| *idx);
        let n_res = precomputed.len() as u64;
        let result = SensorBatchResult {
            world_epoch,
            batch_seq,
            sim_time,
            results: precomputed.into_iter().map(|(_, r)| r).collect(),
        };
        if n_res > 0 {
            sensor_frames_rendered.fetch_add(n_res, Ordering::Relaxed);
        }
        let _ = reply_tx.send(vec![encode_sensor_batch_result(&result)]);
        crate::web_transport::flush_active_transport_replies();
        return;
    }

    // Prefer non-blocking WebGPU compute once RenderApp has exposed RenderDevice/RenderQueue
    if let (Some((render_dev, render_queue)), Some(bvh)) = (gpu_handles.0.get(), bvh_snap.as_ref()) {
        let dev = render_dev.wgpu_device();
        let queue: &wgpu::Queue = render_queue;

        struct InFlightCompute {
            job: V2ComputeSensorJob,
            staging: wgpu::Buffer,
            out_bytes: u64,
            fut: MapBufferFuture,
        }

        let mut encoder = dev.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("gz_v2_wasm_compute_batch_encoder"),
        });
        let mut encoded_jobs: Vec<(V2ComputeSensorJob, wgpu::Buffer, u64)> =
            Vec::with_capacity(compute_jobs.len());
        WASM_SENSOR_GPU.with(|cell| {
            let mut gpu = cell.borrow_mut();
            let uploaded = gpu.upload_bvh_if_needed(dev, queue, bvh);
            for job in compute_jobs {
                if uploaded && !job.force_cpu_trace {
                    if let Some((staging, out_bytes)) = gpu.encode_raytrace_fresh(
                        dev,
                        queue,
                        &job.params,
                        &job.ray_table,
                        &mut encoder,
                    ) {
                        encoded_jobs.push((job, staging, out_bytes));
                        continue;
                    }
                }
                let hits = bvh.trace_rays_cpu(&job.params, &job.ray_table);
                let item = wasm_hits_to_sensor_result_item(&job, &hits);
                precomputed.push((job.item_index, item));
            }
        });

        queue.submit(std::iter::once(encoder.finish()));

        let mut in_flight: Vec<InFlightCompute> = Vec::with_capacity(encoded_jobs.len());
        for (job, staging, out_bytes) in encoded_jobs {
            let fut = map_buffer_read_async(&staging, out_bytes);
            in_flight.push(InFlightCompute {
                job,
                staging,
                out_bytes,
                fut,
            });
        }

        wasm_bindgen_futures::spawn_local(async move {
            let mut items = precomputed;
            for inf in in_flight {
                let ray_count = inf.job.params.ray_count as usize;
                let hit_bytes = ray_count * std::mem::size_of::<V2RayHitOut>();
                let res_item = if inf.fut.await.is_ok() {
                    if let Ok(mapped) = inf.staging.slice(..inf.out_bytes).get_mapped_range() {
                        if mapped.len() >= hit_bytes {
                            if let Ok(hits) =
                                bytemuck::try_cast_slice::<u8, V2RayHitOut>(&mapped[..hit_bytes])
                            {
                                wasm_hits_to_sensor_result_item(&inf.job, hits)
                            } else {
                                let mut hits = vec![V2RayHitOut::zeroed(); ray_count];
                                bytemuck::cast_slice_mut::<V2RayHitOut, u8>(&mut hits)
                                    .copy_from_slice(&mapped[..hit_bytes]);
                                wasm_hits_to_sensor_result_item(&inf.job, &hits)
                            }
                        } else {
                            wasm_hits_to_sensor_result_item(&inf.job, &[])
                        }
                    } else {
                        wasm_hits_to_sensor_result_item(&inf.job, &[])
                    }
                } else {
                    wasm_hits_to_sensor_result_item(&inf.job, &[])
                };
                inf.staging.unmap();
                items.push((inf.job.item_index, res_item));
            }

            items.sort_by_key(|(idx, _)| *idx);
            let n_res = items.len() as u64;
            let result = SensorBatchResult {
                world_epoch,
                batch_seq,
                sim_time,
                results: items.into_iter().map(|(_, r)| r).collect(),
            };
            if n_res > 0 {
                sensor_frames_rendered.fetch_add(n_res, Ordering::Relaxed);
            }
            let _ = reply_tx.send(vec![encode_sensor_batch_result(&result)]);
            crate::web_transport::flush_active_transport_replies();
        });
        return;
    }

    // Frame-0 CPU fallback before RenderApp initializes GPU device/queue handles
    let empty_bvh = V2BvhCache::default();
    let bvh_ref = bvh_snap.as_deref().unwrap_or(&empty_bvh);
    for job in &compute_jobs {
        let hits = bvh_ref.trace_rays_cpu(&job.params, &job.ray_table);
        precomputed.push((job.item_index, wasm_hits_to_sensor_result_item(job, &hits)));
    }
    precomputed.sort_by_key(|(idx, _)| *idx);
    let n_res = precomputed.len() as u64;
    let result = SensorBatchResult {
        world_epoch,
        batch_seq,
        sim_time,
        results: precomputed.into_iter().map(|(_, r)| r).collect(),
    };
    if n_res > 0 {
        sensor_frames_rendered.fetch_add(n_res, Ordering::Relaxed);
    }
    let _ = reply_tx.send(vec![encode_sensor_batch_result(&result)]);
    crate::web_transport::flush_active_transport_replies();
}

/// Non-blocking async WebGPU readback for raster sensors (`Camera`, `DepthCamera`,
/// `RgbdCamera`, `WideAngleCamera`) and any pipelined compute sensors (`GpuRays`,
/// `ThermalCamera`, `SegmentationCamera`) inside `RenderGraphSystems::Finish`.
///
/// Submits ONE `CommandEncoder`, initiates `GPUBuffer.mapAsync()` for all staging
/// buffers, returns immediately so Bevy's 60 FPS main `<canvas>` loop NEVER stalls,
/// and wakes the `gz-sim` Worker via `sab_sensor_pool` + `Atomics.notify` as soon
/// as the browser resolves the map promises.
#[cfg(target_arch = "wasm32")]
#[allow(clippy::type_complexity)]
fn v2_wasm_render_finish_system(
    extracted: Option<Res<V2WasmExtractedSensors>>,
    render_device: Res<RenderDevice>,
    render_queue: Res<RenderQueue>,
    gpu_images: Res<RenderAssets<GpuImage>>,
    views: Query<(
        MainEntity,
        Option<&ViewDepthStencilTexture>,
        Option<&ViewPrepassTextures>,
        Option<&ExtractedView>,
    )>,
) {
    let Some(ext) = extracted else {
        return;
    };
    let Some(sb) = ext.sensor_batch.clone() else {
        return;
    };

    let dev = render_device.wgpu_device();
    let queue: &wgpu::Queue = &render_queue;

    let mut encoder = dev.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("gz_v2_wasm_sensor_batch_encoder"),
    });

    struct PendingRasterMap {
        job: V2RasterSensorJob,
        rgb: Option<(wgpu::Buffer, u32, u64, MapBufferFuture)>,
        depth: Option<(wgpu::Buffer, u64, MapBufferFuture)>,
    }
    struct PendingComputeMap {
        job: V2ComputeSensorJob,
        staging: wgpu::Buffer,
        out_bytes: u64,
        fut: MapBufferFuture,
    }

    let mut raw_raster: Vec<(
        V2RasterSensorJob,
        Option<(wgpu::Buffer, u32, u64)>,
        Option<(wgpu::Buffer, u64)>,
    )> = Vec::with_capacity(sb.raster_jobs.len());

    for job in &sb.raster_jobs {
        let padded_bpr = align_to_256(job.width * 4);
        let mut rgb_staging_opt: Option<(wgpu::Buffer, u32, u64)> = None;
        if job.want_rgb {
            if let Some(ref wa) = job.wide_angle {
                let fviews_opt: Option<[&wgpu::TextureView; 6]> = (|| {
                    Some([
                        &*gpu_images.get(wa.face_image_ids[0])?.texture_view,
                        &*gpu_images.get(wa.face_image_ids[1])?.texture_view,
                        &*gpu_images.get(wa.face_image_ids[2])?.texture_view,
                        &*gpu_images.get(wa.face_image_ids[3])?.texture_view,
                        &*gpu_images.get(wa.face_image_ids[4])?.texture_view,
                        &*gpu_images.get(wa.face_image_ids[5])?.texture_view,
                    ])
                })();
                if let Some(fviews) = fviews_opt {
                    WASM_SENSOR_GPU.with(|cell| {
                        let mut gpu = cell.borrow_mut();
                        rgb_staging_opt = gpu.encode_wide_angle_fresh(
                            dev,
                            queue,
                            fviews,
                            &wa.params,
                            padded_bpr,
                            &mut encoder,
                        );
                    });
                }
            } else if let Some(gpu_img) = job.color_image_id.and_then(|id| gpu_images.get(id)) {
                let rgb_bytes = (padded_bpr as u64) * (job.height as u64);
                let staging = dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("gz_v2_wasm_rgb_staging"),
                    size: rgb_bytes.max(256),
                    usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                    mapped_at_creation: false,
                });
                encoder.copy_texture_to_buffer(
                    wgpu::TexelCopyTextureInfo {
                        texture: &gpu_img.texture,
                        mip_level: 0,
                        origin: wgpu::Origin3d::ZERO,
                        aspect: wgpu::TextureAspect::All,
                    },
                    wgpu::TexelCopyBufferInfo {
                        buffer: &staging,
                        layout: wgpu::TexelCopyBufferLayout {
                            offset: 0,
                            bytes_per_row: Some(padded_bpr),
                            rows_per_image: Some(job.height),
                        },
                    },
                    wgpu::Extent3d {
                        width: job.width,
                        height: job.height,
                        depth_or_array_layers: 1,
                    },
                );
                rgb_staging_opt = Some((staging, padded_bpr, rgb_bytes));
            }
        }

        let mut depth_staging_opt: Option<(wgpu::Buffer, u64)> = None;
        if job.want_depth {
            let mut depth_view: Option<&wgpu::TextureView> = None;
            for (main_ent, vd, pp, _) in &views {
                if main_ent == job.cam_entity {
                    if let Some(vd) = vd {
                        depth_view = Some(&vd.attachment.texture.default_view);
                    } else if let Some(pp) = pp {
                        if let Some(v) = pp.depth_only_view() {
                            depth_view = Some(v);
                        }
                    }
                    break;
                }
            }
            if let Some(dv) = depth_view {
                WASM_SENSOR_GPU.with(|cell| {
                    let mut gpu = cell.borrow_mut();
                    depth_staging_opt =
                        gpu.encode_rgbd_depth_fresh(dev, queue, dv, job, &mut encoder);
                });
            }
        }

        raw_raster.push((job.clone(), rgb_staging_opt, depth_staging_opt));
    }

    let mut raw_compute: Vec<(V2ComputeSensorJob, wgpu::Buffer, u64)> =
        Vec::with_capacity(sb.compute_jobs.len());
    let mut precomputed = sb.precomputed;
    if !sb.compute_jobs.is_empty() {
        if let Some(ref bvh) = sb.bvh_snap {
            WASM_SENSOR_GPU.with(|cell| {
                let mut gpu = cell.borrow_mut();
                let uploaded = gpu.upload_bvh_if_needed(dev, queue, bvh);
                for cjob in sb.compute_jobs {
                    if uploaded && !cjob.force_cpu_trace {
                        if let Some((staging, out_bytes)) = gpu.encode_raytrace_fresh(
                            dev,
                            queue,
                            &cjob.params,
                            &cjob.ray_table,
                            &mut encoder,
                        ) {
                            raw_compute.push((cjob, staging, out_bytes));
                            continue;
                        }
                    }
                    let hits = bvh.trace_rays_cpu(&cjob.params, &cjob.ray_table);
                    let item = wasm_hits_to_sensor_result_item(&cjob, &hits);
                    precomputed.push((cjob.item_index, item));
                }
            });
        } else {
            for cjob in sb.compute_jobs {
                let item = wasm_hits_to_sensor_result_item(&cjob, &[]);
                precomputed.push((cjob.item_index, item));
            }
        }
    }

    queue.submit(std::iter::once(encoder.finish()));

    let mut pending_raster: Vec<PendingRasterMap> = Vec::with_capacity(raw_raster.len());
    for (job, rgb_opt, depth_opt) in raw_raster {
        let rgb = rgb_opt.map(|(buf, bpr, bytes)| {
            let fut = map_buffer_read_async(&buf, bytes);
            (buf, bpr, bytes, fut)
        });
        let depth = depth_opt.map(|(buf, bytes)| {
            let fut = map_buffer_read_async(&buf, bytes);
            (buf, bytes, fut)
        });
        pending_raster.push(PendingRasterMap { job, rgb, depth });
    }

    let mut pending_compute: Vec<PendingComputeMap> = Vec::with_capacity(raw_compute.len());
    for (job, staging, out_bytes) in raw_compute {
        let fut = map_buffer_read_async(&staging, out_bytes);
        pending_compute.push(PendingComputeMap {
            job,
            staging,
            out_bytes,
            fut,
        });
    }

    let world_epoch = sb.world_epoch;
    let batch_seq = sb.batch_seq;
    let sim_time = sb.sim_time;
    let reply_tx = sb.reply_tx;
    let sensor_frames_rendered = sb.sensor_frames_rendered;

    wasm_bindgen_futures::spawn_local(async move {
        let mut items: Vec<(usize, SensorResultItem)> = precomputed;
        let sab_ready = sab_ring::is_sab_sensor_pool_installed();

        // 1. Await and unpack all pipelined compute jobs (Lidar / Thermal / Segmentation)
        for pc in pending_compute {
            let ray_count = pc.job.params.ray_count as usize;
            let hit_bytes = ray_count * std::mem::size_of::<V2RayHitOut>();
            let item = if pc.fut.await.is_ok() {
                if let Ok(mapped) = pc.staging.slice(..pc.out_bytes).get_mapped_range() {
                    if mapped.len() >= hit_bytes {
                        if let Ok(hits) =
                            bytemuck::try_cast_slice::<u8, V2RayHitOut>(&mapped[..hit_bytes])
                        {
                            wasm_hits_to_sensor_result_item(&pc.job, hits)
                        } else {
                            let mut hits = vec![V2RayHitOut::zeroed(); ray_count];
                            bytemuck::cast_slice_mut::<V2RayHitOut, u8>(&mut hits)
                                .copy_from_slice(&mapped[..hit_bytes]);
                            wasm_hits_to_sensor_result_item(&pc.job, &hits)
                        }
                    } else {
                        wasm_hits_to_sensor_result_item(&pc.job, &[])
                    }
                } else {
                    wasm_hits_to_sensor_result_item(&pc.job, &[])
                }
            } else {
                wasm_hits_to_sensor_result_item(&pc.job, &[])
            };
            pc.staging.unmap();
            items.push((pc.job.item_index, item));
        }

        // 2. Await and unpack all raster sensor jobs (Camera / DepthCamera / RgbdCamera)
        for pr in pending_raster {
            let rw = pr.job.width as usize;
            let rh = pr.job.height as usize;
            let want_rgba = pr.job.pixel_format == PF_R8G8B8A8
                || (pr.job.output_mask & SENSOR_OUT_RGBA) != 0;
            let want_bgr = pr.job.pixel_format == PF_B8G8R8;
            let want_l8 = pr.job.pixel_format == PF_L8;

            let rgb_mapped = if let Some((buf, bpr, bytes, fut)) = pr.rgb {
                let ok = fut.await.is_ok();
                Some((buf, bpr, bytes, ok))
            } else {
                None
            };
            let depth_mapped = if let Some((buf, bytes, fut)) = pr.depth {
                let ok = fut.await.is_ok();
                Some((buf, bytes, ok))
            } else {
                None
            };

            let mut res = SensorResultItem {
                sensor_id: pr.job.sensor_id,
                kind: pr.job.kind,
                width: pr.job.width,
                height: pr.job.height,
                pixel_format: pr.job.pixel_format,
                ..Default::default()
            };

            {
                let rgb_view = rgb_mapped.as_ref().and_then(|(buf, bpr, bytes, ok)| {
                    if *ok {
                        buf.slice(..*bytes)
                            .get_mapped_range()
                            .ok()
                            .map(|m| (m, *bpr as usize, *bytes as usize))
                    } else {
                        None
                    }
                });
                let depth_count = rw * rh;
                let depth_bytes = depth_count * 4;
                let depth_view = depth_mapped.as_ref().and_then(|(buf, bytes, ok)| {
                    if *ok && (*bytes as usize) >= depth_bytes {
                        buf.slice(..*bytes).get_mapped_range().ok()
                    } else {
                        None
                    }
                });

                let ext_fmt = is_extended_pixel_format(pr.job.pixel_format);
                let mut wrote_sab = false;
                if sab_ready && !ext_fmt && (rgb_view.is_some() || depth_view.is_some()) {
                    let rgb_len = rgb_view.as_ref().map(|(_, _, n)| *n as u64).unwrap_or(0);
                    let d_len = if depth_view.is_some() {
                        depth_bytes as u64
                    } else {
                        0
                    };
                    let depth_off = if rgb_len > 0 {
                        sab_ring::align_sensor_plane(rgb_len)
                    } else {
                        0
                    };
                    let total_needed = depth_off + d_len;
                    let mut planes: Vec<(u64, &[u8])> = Vec::with_capacity(2);
                    if let Some((ref m, _, n)) = rgb_view {
                        planes.push((0, &m[..n]));
                    }
                    if let Some(ref m) = depth_view {
                        planes.push((depth_off, &m[..depth_bytes]));
                    }
                    if let Some(slot) =
                        sab_ring::sab_sensor_write_planes(pr.job.sensor_id, total_needed, &planes)
                    {
                        if let Some((_, bpr, n)) = rgb_view.as_ref() {
                            res.output_mask |= SENSOR_OUT_RGBA;
                            res.pixel_format = PF_R8G8B8A8;
                            res.rgb_buf = slot.make_descriptor(
                                0,
                                *n as u64,
                                pr.job.width,
                                pr.job.height,
                                *bpr as u32,
                                PF_R8G8B8A8,
                            );
                        }
                        if depth_view.is_some() {
                            res.output_mask |= SENSOR_OUT_DEPTH;
                            if rgb_view.is_none() {
                                res.pixel_format = PF_FLOAT32_R;
                            }
                            res.depth_buf = slot.make_descriptor(
                                depth_off,
                                d_len,
                                pr.job.width,
                                pr.job.height,
                                (rw * 4) as u32,
                                PF_FLOAT32_R,
                            );
                        }
                        wrote_sab = true;
                    }
                }

                if !wrote_sab {
                    if let Some((ref m, bpr, _)) = rgb_view {
                        let (out_fmt, out_flag, bpp) = if ext_fmt {
                            (
                                pr.job.pixel_format,
                                if pr.job.pixel_format == PF_FLOAT32_RGBA {
                                    SENSOR_OUT_RGBA
                                } else {
                                    SENSOR_OUT_RGB
                                },
                                sensor_pixel_format_bpp(pr.job.pixel_format),
                            )
                        } else if want_rgba {
                            (PF_R8G8B8A8, SENSOR_OUT_RGBA, 4usize)
                        } else if want_l8 {
                            (PF_L8, SENSOR_OUT_RGB, 1usize)
                        } else if want_bgr {
                            (PF_B8G8R8, SENSOR_OUT_RGB, 3usize)
                        } else {
                            (PF_R8G8B8, SENSOR_OUT_RGB, 3usize)
                        };
                        res.pixel_format = out_fmt;
                        res.output_mask |= out_flag;
                        let mut out_rgb = vec![0u8; rw * rh * bpp];
                        write_rgba_mapped_to_dst(m, bpr, rw, rh, out_fmt, &mut out_rgb);
                        res.rgb_data = out_rgb;
                    }
                    if let Some(ref m) = depth_view {
                        res.output_mask |= SENSOR_OUT_DEPTH;
                        if rgb_view.is_none() {
                            res.pixel_format = PF_FLOAT32_R;
                        }
                        let mut depth_f32 = vec![0.0f32; depth_count];
                        bytemuck::cast_slice_mut::<f32, u8>(&mut depth_f32)
                            .copy_from_slice(&m[..depth_bytes]);
                        res.depth_data = depth_f32;
                    }
                }
            }

            if let Some((buf, _, _, _)) = rgb_mapped {
                buf.unmap();
            }
            if let Some((buf, _, _)) = depth_mapped {
                buf.unmap();
            }

            res.render_ms = pr.job.started_at.elapsed().as_secs_f32() * 1000.0;
            items.push((pr.job.item_index, res));
        }

        items.sort_by_key(|(idx, _)| *idx);
        let n_res = items.len() as u64;
        let result = SensorBatchResult {
            world_epoch,
            batch_seq,
            sim_time,
            results: items.into_iter().map(|(_, r)| r).collect(),
        };
        if n_res > 0 {
            sensor_frames_rendered.fetch_add(n_res, Ordering::Relaxed);
        }
        let _ = reply_tx.send(vec![encode_sensor_batch_result(&result)]);
        crate::web_transport::flush_active_transport_replies();
    });
}

// ============================================================================
// Bevy Protocol v2 Plugin
// ============================================================================

/// Trims directional shadow cascades whose near overlap bound lies completely beyond
/// a camera's far clip plane (e.g. an RGB-D sensor with `far=10m` on Ultra skips the
/// `21m..150m` cascades that can never cover a single visible pixel), and skips
/// directional shadow cascades entirely for depth-only cameras (`DepthCamera`).
fn trim_sensor_shadow_cascades_system(
    cams: Query<(Entity, &Projection, Option<&V2SensorCamera>), With<Camera>>,
    mut lights: Query<(
        &DirectionalLight,
        &bevy::light::CascadeShadowConfig,
        &mut bevy::light::Cascades,
    )>,
) {
    let shadow_dir_count = lights
        .iter()
        .filter(|(l, _, _)| l.shadow_maps_enabled)
        .count();
    if shadow_dir_count == 0 {
        return;
    }

    for (light, cfg, mut cascades) in &mut lights {
        if !light.shadow_maps_enabled {
            continue;
        }
        let overlap_factor = (1.0 - cfg.overlap_proportion).clamp(0.0, 1.0);
        for (cam_ent, proj, sensor_opt) in &cams {
            let Some(view_cascades) = cascades.cascades.get_mut(&cam_ent) else {
                continue;
            };
            if sensor_opt.is_some_and(|s| s.is_depth_only) {
                view_cascades.clear();
                continue;
            }
            // Only trim non-depth views when there is a single shadow-casting sun so
            // multi-sun `depth_texture_base_index` offsets in `prepare_lights` stay exact.
            if shadow_dir_count != 1 {
                continue;
            }
            let Projection::Perspective(persp) = proj else {
                continue;
            };
            let mut keep = 1usize;
            for i in 1..view_cascades.len().min(cfg.bounds.len()) {
                let cascade_near = overlap_factor * cfg.bounds[i - 1];
                if cascade_near < persp.far {
                    keep = i + 1;
                } else {
                    break;
                }
            }
            if keep < view_cascades.len() {
                view_cascades.truncate(keep);
            }
        }
    }
}

pub struct RemoteV2Plugin {
    pub config: V2ServerConfig,
}

impl Plugin for RemoteV2Plugin {
    fn build(&self, app: &mut App) {
        let server = V2ServerState::new(self.config.clone());

        #[cfg(not(target_arch = "wasm32"))]
        {
            let extracted = V2ExtractedFrame {
                viewport_jobs: Vec::new(),
                sensor_batch: None,
                total_viewport_frames: server.total_viewport_frames.clone(),
                screenshot_saved: server.screenshot_saved.clone(),
                last_render_finish: server.last_render_finish.clone(),
            };
            let shared_gpu = V2SharedGpuHandles::default();

            app.insert_resource(server)
                .insert_resource(extracted)
                .insert_resource(shared_gpu.clone())
                .add_plugins(ExtractResourcePlugin::<V2ExtractedFrame>::default())
                .add_systems(Startup, spawn_v2_anchor_camera_system)
                .add_systems(First, v2_pace_and_wake_system)
                .add_systems(
                    Update,
                    (
                        v2_server_update_system,
                        sync_v2_visual_overrides_system,
                    )
                        .chain(),
                )
                .add_systems(
                    PostUpdate,
                    trim_sensor_shadow_cascades_system
                        .after(bevy::light::SimulationLightSystems::UpdateDirectionalLightCascades)
                        .before(bevy::light::SimulationLightSystems::UpdateLightFrusta),
                );
            if sensor_prof_enabled() {
                app.add_systems(Last, prof_mark_main_last_system);
            }

            if let Some(render_app) = app.get_sub_app_mut(RenderApp) {
                render_app
                    .insert_resource(shared_gpu)
                    .insert_resource(V2RenderPipelines::default())
                    .add_systems(Render, capture_v2_gpu_handles_system)
                    .add_systems(
                        RenderGraph,
                        v2_render_finish_system.in_set(RenderGraphSystems::Finish),
                    );
                if sensor_prof_enabled() {
                    render_app
                        .add_systems(
                            Render,
                            (
                                prof_mark_prepare_start_system.before(RenderSystems::Prepare),
                                prof_mark_queue_start_system.before(RenderSystems::Queue),
                            ),
                        )
                        .add_systems(
                            RenderGraph,
                            (
                                prof_mark_graph_begin_system.in_set(RenderGraphSystems::Begin),
                                prof_mark_graph_submit_system.in_set(RenderGraphSystems::Submit),
                            ),
                        );
                }
            }
        }

        #[cfg(target_arch = "wasm32")]
        {
            let shared_gpu = V2SharedGpuHandles::default();
            app.insert_resource(server)
                .insert_resource(V2WasmExtractedSensors::default())
                .insert_resource(shared_gpu.clone())
                .add_plugins(ExtractResourcePlugin::<V2WasmExtractedSensors>::default())
                .add_systems(
                    Update,
                    (
                        v2_server_update_system,
                        drain_web_assets_system,
                        sync_v2_visual_overrides_system,
                    )
                        .chain(),
                )
                .add_systems(
                    PostUpdate,
                    trim_sensor_shadow_cascades_system
                        .after(bevy::light::SimulationLightSystems::UpdateDirectionalLightCascades)
                        .before(bevy::light::SimulationLightSystems::UpdateLightFrusta),
                );
            if let Some(render_app) = app.get_sub_app_mut(RenderApp) {
                render_app
                    .insert_resource(shared_gpu)
                    .add_systems(Render, capture_v2_gpu_handles_system)
                    .add_systems(
                        RenderGraph,
                        v2_wasm_render_finish_system.in_set(RenderGraphSystems::Finish),
                    );
            }
        }
    }

    fn finish(&self, app: &mut App) {
        // Disable Bevy 0.20's 3-pass GPU light clustering (z-slice / raster / allocate
        // + 65k-entry per-view GPU cluster buffers & readback) in favor of fast CPU
        // clustering. Robotics scenes have 0-20 local lights where CPU clustering takes
        // microseconds, saves 3 GPU passes per active camera, and eliminates GPU cluster
        // readback eviction glitches when a view pauses for a tick.
        if let Some(mut cs) = app
            .world_mut()
            .get_resource_mut::<bevy::light::cluster::GlobalClusterSettings>()
        {
            cs.gpu_clustering = None;
        }
        // Keep `GpuPreprocessingSupport` consistent with `PbrPlugin {
        // use_gpu_instance_buffer_builder: false }` AFTER `BatchingPlugin`'s
        // `init_gpu_resource::<GpuPreprocessingSupport>` runs in `RenderStartup`,
        // so all render-phase/material/shadow systems cleanly use CPU
        // `no_gpu_preprocessing::BatchedInstanceBuffer` with zero GPU preprocess passes.
        if let Some(render_app) = app.get_sub_app_mut(RenderApp) {
            render_app.add_systems(
                bevy::render::RenderStartup,
                (|mut gps: ResMut<
                    bevy::render::batching::gpu_preprocessing::GpuPreprocessingSupport,
                >| {
                    gps.max_supported_mode =
                        bevy::render::batching::gpu_preprocessing::GpuPreprocessingMode::None;
                })
                .after(
                    bevy::render::init_gpu_resource::<
                        bevy::render::batching::gpu_preprocessing::GpuPreprocessingSupport,
                    >,
                ),
            );
        }
    }
}

// ============================================================================
// Unit Tests (RayPick, RayTable rolling shutter, RenderLayers visibility mask)
// ============================================================================

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use super::*;

    fn look_at_pose_gz(eye: Vec3, target: Vec3) -> Pose3d {
        let fwd = (target - eye).normalize();
        let right = fwd.cross(Vec3::Z).normalize();
        let up = right.cross(fwd).normalize();
        let left = -right;
        let m = Mat3::from_cols(fwd, left, up);
        let q = Quat::from_mat3(&m);
        Pose3d {
            px: eye.x as f64,
            py: eye.y as f64,
            pz: eye.z as f64,
            qx: q.x as f64,
            qy: q.y as f64,
            qz: q.z as f64,
            qw: q.w as f64,
        }
    }

    #[test]
    fn test_visibility_mask_render_layers_isolation() {
        let gui_only = visibility_mask_to_render_layers(GZ_VISIBILITY_GUI);
        let sensor_cam = visibility_mask_to_render_layers(GZ_VISIBILITY_ALL & !GZ_VISIBILITY_GUI);
        let viewport_cam = visibility_mask_to_render_layers(0xFFFF_FFFF);
        let world_visual = visibility_mask_to_render_layers(GZ_VISIBILITY_ALL);

        // Sensor cameras must NOT see GUI-only overlays (grid/gizmos/markers)
        assert!(!sensor_cam.intersects(&gui_only));
        // Viewport cameras see BOTH world visuals AND GUI overlays
        assert!(viewport_cam.intersects(&gui_only));
        assert!(viewport_cam.intersects(&world_visual));
        // Sensor cameras DO see world visuals
        assert!(sensor_cam.intersects(&world_visual));
        // Custom disjoint bitmasks stay isolated
        let bit4 = visibility_mask_to_render_layers(1u32 << 4);
        let bit5 = visibility_mask_to_render_layers(1u32 << 5);
        assert!(!bit4.intersects(&bit5));
    }

    #[test]
    fn test_ray_pick_bvh_explicit_and_camera_uv_and_mask() {
        let mut meshes = Assets::<Mesh>::default();
        let box_h = meshes.add(Cuboid::new(1.0, 1.0, 1.0));
        let mut bvh = V2BvhCache::default();

        // Box at Gazebo (0, 0, 0.5) -> Bevy (0, 0.5, 0)
        let box_world = Mat4::from_translation(gz_to_bevy_dir(Vec3::new(0.0, 0.0, 0.5)));
        let snaps = vec![MeshInstanceSnap {
            mesh_id: box_h.id(),
            world_mat: box_world,
            visibility_mask: GZ_VISIBILITY_ALL & !GZ_VISIBILITY_GUI,
            entity_id: 100,
            visual_id: 11,
            top_level_node_id: 11,
            visual_name: "target_box".into(),
            label: 7,
            instance_id: 1,
            has_temperature: true,
            temperature: 340.0,
            thermal_map: None,
            thermal_map_min: 0.0,
            thermal_map_max: 0.0,
            has_laser_retro: false,
            reflectivity: 0.8,
            lin_vel_bevy: Vec3::ZERO,
            ang_vel_bevy: Vec3::ZERO,
        }];
        bvh.rebuild_tlas_if_needed(1, &meshes, &snaps);

        // 1. Explicit ray from (4, 0, 0.5) along (-1, 0, 0) hits +X face at (0.5, 0, 0.5), dist=3.5
        let hit = bvh
            .raycast_pick_gz(Vec3::new(4.0, 0.0, 0.5), Vec3::NEG_X, 0xFFFF_FFFF)
            .expect("explicit ray hit");
        assert_eq!(hit.entity_id, 100);
        assert_eq!(hit.visual_id, 11);
        assert!((hit.distance - 3.5).abs() < 1e-3, "dist={}", hit.distance);
        assert!((hit.hit_pos[0] - 0.5).abs() < 1e-3);
        assert!((hit.hit_normal[0] - 1.0).abs() < 1e-3);

        // 2. Visibility mask exclusion (GUI-only mask must miss the world box)
        assert!(
            bvh.raycast_pick_gz(Vec3::new(4.0, 0.0, 0.5), Vec3::NEG_X, GZ_VISIBILITY_GUI)
                .is_none()
        );

        // 3. Camera-UV (0.5, 0.5) pick aimed directly at target_box center
        let cam_pose = look_at_pose_gz(Vec3::new(4.0, 0.0, 1.2), Vec3::new(0.0, 0.0, 0.5));
        let (orig, dir) = camera_uv_to_gz_ray(&cam_pose, 1.0472, 320, 240, 0.5, 0.5, false);
        let cam_hit = bvh
            .raycast_pick_gz(orig, dir, 0xFFFF_FFFF)
            .expect("camera UV pick hit");
        assert_eq!(cam_hit.entity_id, 100);
        assert!(cam_hit.distance > 3.0 && cam_hit.distance < 4.2);
    }

    #[test]
    fn test_ray_table_rolling_shutter_and_thermal_seg_cpu_trace() {
        let mut meshes = Assets::<Mesh>::default();
        let box_h = meshes.add(Cuboid::new(1.0, 1.0, 1.0));
        let mut bvh = V2BvhCache::default();

        // Box at Gazebo (0, 0, 0.5), moving along +X at +2.0 m/s!
        let box_world = Mat4::from_translation(gz_to_bevy_dir(Vec3::new(0.0, 0.0, 0.5)));
        let snaps = vec![MeshInstanceSnap {
            mesh_id: box_h.id(),
            world_mat: box_world,
            visibility_mask: 0xFFFF_FFFF,
            entity_id: 100,
            visual_id: 11,
            top_level_node_id: 11,
            visual_name: "moving_box".into(),
            label: 7,
            instance_id: 3,
            has_temperature: true,
            temperature: 340.0,
            thermal_map: None,
            thermal_map_min: 0.0,
            thermal_map_max: 0.0,
            has_laser_retro: false,
            reflectivity: 0.8,
            lin_vel_bevy: gz_to_bevy_dir(Vec3::new(2.0, 0.0, 0.0)),
            ang_vel_bevy: Vec3::ZERO,
        }];
        bvh.rebuild_tlas_if_needed(1, &meshes, &snaps);

        // Sensor at Gazebo (4, 0, 0.5) looking along -X
        let pose = look_at_pose_gz(Vec3::new(4.0, 0.0, 0.5), Vec3::new(0.0, 0.0, 0.5));
        let (origin, bx, by, bz) = gz_pose_to_bevy_basis(&pose);

        // Ray 0 at dt=0.0s -> hits face at x=0.5 -> distance 3.5m
        // Ray 1 at dt=+0.1s -> box moved +0.2m toward sensor (x=0.7) -> distance 3.3m!
        let rt = vec![
            V2RayTableEntry {
                origin_local: [0.0, 0.0, 0.0],
                time_offset_s: 0.0,
                dir_local: [1.0, 0.0, 0.0],
                _pad: 0.0,
            },
            V2RayTableEntry {
                origin_local: [0.0, 0.0, 0.0],
                time_offset_s: 0.1,
                dir_local: [1.0, 0.0, 0.0],
                _pad: 0.0,
            },
        ];
        let params = V2TraceParams {
            origin: origin.to_array(),
            range_min: 0.1,
            basis_x: bx.to_array(),
            range_max: 25.0,
            basis_y: by.to_array(),
            h_min: 0.0,
            basis_z: bz.to_array(),
            h_step: 0.0,
            width: 2,
            height: 1,
            v_min: 0.0,
            v_step: 0.0,
            tlas_node_count: bvh.tlas_nodes.len() as u32,
            ray_count: 2,
            mode: 1,
            visibility_mask: 0xFFFF_FFFF,
            tan_half_h: 0.0,
            tan_half_v: 0.0,
            ambient_temp: 295.0,
            seg_type: 0,
            seg_bg_label: 0,
            ambient_temp_range: 0.0,
            heat_source_temp_range: 0.0,
            _pad_extra: 0,
        };
        let hits = bvh.trace_rays_cpu(&params, &rt);
        assert_eq!(hits.len(), 2);
        assert!((hits[0].distance - 3.5).abs() < 1e-3, "r0={}", hits[0].distance);
        assert!((hits[1].distance - 3.3).abs() < 1e-3, "r1={}", hits[1].distance);
        assert!(hits[0].aux > 0.1);
        assert_eq!(hits[0].semantic_id, 7);

        // Mode 2: pinhole thermal + segmentation center pixel hits box (temp=340K, label=7)
        let p_cam = V2TraceParams {
            width: 1,
            height: 1,
            ray_count: 1,
            mode: 2,
            tan_half_h: 0.577,
            tan_half_v: 0.577,
            ambient_temp: 295.0,
            seg_type: 0,
            ..params
        };
        let chits = bvh.trace_rays_cpu(&p_cam, &[]);
        assert!((chits[0].aux - 340.0).abs() < 1e-3);
        assert_eq!(chits[0].semantic_id, 7);
    }

    #[test]
    fn test_standalone_gui_demoted_when_authoritative_joins_later() {
        use bevy::ecs::system::RunSystemOnce;

        let mut app = App::new();
        app.add_plugins((MinimalPlugins, AssetPlugin::default()));
        app.init_asset::<Mesh>()
            .init_asset::<StandardMaterial>()
            .init_asset::<Image>();

        let world_root = app.world_mut().spawn_empty().id();
        let state = V2ServerState {
            cfg: V2ServerConfig::default(),
            transport: None,
            next_client_id: 1,
            next_instance_id: 1,
            next_cam_order: -10,
            authoritative_present: false,
            authoritative_client_id: 0,
            world_epoch: 1,
            world_latest_seq: 0,
            has_world_scene_config: false,
            last_world_scene_config: SceneConfigDelta::default(),
            clients: HashMap::new(),
            namespaces: HashMap::new(),
            viewports: HashMap::new(),
            tex_cache: HashMap::new(),
            thermal_tex_cache: HashMap::new(),
            top_level_instance_ids: HashMap::new(),
            mesh_uri_cache: HashMap::new(),
            inline_mesh_cache: HashMap::new(),
            mesh_aabb_cache: HashMap::new(),
            bvh: V2BvhCache::default(),
            rt_gpu: Arc::new(Mutex::new(V2RaytraceGpuState::default())),
            sensor_pools: Arc::new(Mutex::new(SensorPoolManager::new("test".into()))),
            sensor_pools_inproc: None,
            external_stop: None,
            visual_flags_epoch: 1,
            deferred_sensor_batches: VecDeque::new(),
            consecutive_flush_ticks: 0,
            env_warmup_ticks: 0,
            quality_sync_ver: 1,
            initial_defaults: None,
            scene_default_ibl_intensity: None,
            next_viewport_tick: Instant::now(),
            last_sensor_batch_at: None,
            last_structural_delta_at: Instant::now(),
            last_render_finish: Arc::new(Mutex::new(None)),
            last_gc_check: Instant::now(),
            total_viewport_frames: Arc::new(AtomicU64::new(0)),
            screenshot_saved: Arc::new(AtomicBool::new(false)),
            screenshot_requested: false,
            screenshot_start_frame: None,
            default_viewport_created: false,
            unit_box: None,
            unit_sphere: None,
            unit_cylinder: None,
            unit_cone: None,
            unit_plane: None,
        };
        app.insert_resource(state)
            .insert_resource(ClearColor::default())
            .insert_resource(QualityState::default())
            .insert_resource(SceneSyncState::new(None, None, None));

        let run_handshake = |app: &mut App, role: ClientRole, name: &str| -> HandshakeReply {
            let hs = encode_handshake_request(&HandshakeRequest {
                protocol_version: PROTOCOL_VERSION_V2,
                role,
                client_name: name.into(),
                ..Default::default()
            });
            app.world_mut()
                .run_system_once(
                    move |mut state: ResMut<V2ServerState>, mut commands: Commands| {
                        decode_handshake_reply(&state.handle_handshake(&hs, &mut commands)).unwrap()
                    },
                )
                .unwrap()
        };

        let run_batch = |app: &mut App, batch: SceneDeltaBatch| {
            app.world_mut()
                .run_system_once(
                    move |mut state: ResMut<V2ServerState>,
                          mut commands: Commands,
                          mut meshes: ResMut<Assets<Mesh>>,
                          mut materials: ResMut<Assets<StandardMaterial>>,
                          mut images: ResMut<Assets<Image>>,
                          asset_server: Res<AssetServer>,
                          mut clear_color: ResMut<ClearColor>,
                          mut quality: ResMut<QualityState>,
                          mut sync: ResMut<SceneSyncState>,
                          mut transform_q: Query<&mut Transform, Without<MainViewportCamera>>,
                          mut vis_q: Query<&mut Visibility>,
                          mut meta_q: Query<&mut V2VisualMeta>,
                          mut cam_q: Query<
                              (&mut Camera, &mut Projection, &mut RenderLayers),
                              Without<MainViewportCamera>,
                          >| {
                        state.apply_delta_batch(
                            &batch,
                            world_root,
                            &mut commands,
                            &mut meshes,
                            &mut materials,
                            &mut images,
                            &asset_server,
                            &mut clear_color,
                            &mut quality,
                            &mut sync,
                            &mut transform_q,
                            &mut vis_q,
                            &mut meta_q,
                            &mut cam_q,
                        );
                    },
                )
                .unwrap();
        };

        // 1. Standalone GUI client connects FIRST and temporarily owns "world"
        let gui_rep = run_handshake(&mut app, ClientRole::Standalone, "gz-gui-minimal-scene");
        assert_eq!(gui_rep.client_id, 1);
        assert_eq!(gui_rep.authoritative_present, 0);
        assert_eq!(app.world().resource::<V2ServerState>().clients[&1].namespace_prefix, "world");

        // GUI sends sky=0, a world box visual, a directional light, and a GUI-only Grid
        run_batch(
            &mut app,
            SceneDeltaBatch {
                client_id: 1,
                namespace_prefix: "world".into(),
                seq: 1,
                has_scene_config: true,
                scene_config: SceneConfigDelta {
                    has_sky: true,
                    sky_enabled: 0,
                    ..Default::default()
                },
                nodes: vec![
                    NodeUpsert {
                        node_id: 10,
                        entity_id: 100,
                        name: "helmet_dup".into(),
                        geom_kind: GeometryKind::Box,
                        geom_params: [1.0, 1.0, 1.0, 0.0],
                        local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                        visibility_flags: GZ_VISIBILITY_ALL,
                        is_visual: true,
                        visible: true,
                        ..Default::default()
                    },
                    NodeUpsert {
                        node_id: 11,
                        entity_id: 0,
                        name: "gui_grid_root".into(),
                        geom_kind: GeometryKind::None,
                        local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                        visibility_flags: GZ_VISIBILITY_GUI,
                        visible: true,
                        ..Default::default()
                    },
                ],
                lights: vec![LightUpsert {
                    light_id: 20,
                    name: "gui_key_light".into(),
                    kind: LightKind::Directional,
                    intensity: 1.8,
                    ..Default::default()
                }],
                dynamic_geoms: vec![DynamicGeometryUpsert {
                    geom_id: 30,
                    parent_visual_id: 11,
                    prim_type: DynamicPrimType::Lines,
                    positions: vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                    ..Default::default()
                }],
                ..Default::default()
            },
        );
        assert!(!app.world().resource::<QualityState>().world_has_sky);

        // 2. Authoritative Sensors client connects LATER -> demotes GUI to gui/1 and clears "world"
        let auth_rep = run_handshake(&mut app, ClientRole::Authoritative, "gz-sim-sensors");
        assert_eq!(auth_rep.client_id, 2);
        assert_eq!(auth_rep.authoritative_present, 1);
        {
            let st = app.world().resource::<V2ServerState>();
            assert_eq!(st.clients[&1].role, ClientRole::OverlayClient);
            assert_eq!(st.clients[&1].namespace_prefix, "gui/1");
            assert_eq!(st.namespaces["world"].nodes.len(), 0);
            assert_eq!(st.namespaces["world"].lights.len(), 0);
            // Rescued pure GUI-only Grid & node into gui/1!
            assert!(st.namespaces["gui/1"].nodes.contains_key(&11));
            assert!(st.namespaces["gui/1"].dynamic_geoms.contains_key(&30));
        }

        // 3. Authoritative Sensors sends sky=1, real helmet visual, and 1 light into "world"
        run_batch(
            &mut app,
            SceneDeltaBatch {
                client_id: 2,
                namespace_prefix: "world".into(),
                seq: 1,
                has_scene_config: true,
                scene_config: SceneConfigDelta {
                    has_sky: true,
                    sky_enabled: 1,
                    ..Default::default()
                },
                nodes: vec![NodeUpsert {
                    node_id: 50,
                    entity_id: 100,
                    name: "helmet_auth".into(),
                    geom_kind: GeometryKind::Box,
                    geom_params: [1.0, 1.0, 1.0, 0.0],
                    local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                    visibility_flags: GZ_VISIBILITY_ALL,
                    is_visual: true,
                    visible: true,
                    ..Default::default()
                }],
                lights: vec![LightUpsert {
                    light_id: 60,
                    name: "auth_key_light".into(),
                    kind: LightKind::Directional,
                    intensity: 1.8,
                    ..Default::default()
                }],
                ..Default::default()
            },
        );
        assert!(app.world().resource::<QualityState>().world_has_sky);

        // 4. Late delta from demoted GUI (still stamped namespace_prefix="world"!)
        //    must NOT overwrite sky, must NOT duplicate world mesh or light,
        //    and MUST still allow GUI-only overlays into gui/1.
        run_batch(
            &mut app,
            SceneDeltaBatch {
                client_id: 1,
                namespace_prefix: "world".into(),
                seq: 2,
                clear_namespace: true,
                has_scene_config: true,
                scene_config: SceneConfigDelta {
                    has_sky: true,
                    sky_enabled: 0,
                    ..Default::default()
                },
                nodes: vec![
                    NodeUpsert {
                        node_id: 12,
                        entity_id: 100,
                        name: "helmet_late_dup".into(),
                        geom_kind: GeometryKind::Box,
                        geom_params: [1.0, 1.0, 1.0, 0.0],
                        local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                        visibility_flags: GZ_VISIBILITY_ALL,
                        is_visual: true,
                        visible: true,
                        ..Default::default()
                    },
                    NodeUpsert {
                        node_id: 13,
                        entity_id: 0,
                        name: "gui_gizmo".into(),
                        geom_kind: GeometryKind::Box,
                        geom_params: [0.1, 0.1, 0.1, 0.0],
                        local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                        visibility_flags: GZ_VISIBILITY_GUI,
                        is_visual: true,
                        visible: true,
                        ..Default::default()
                    },
                ],
                lights: vec![LightUpsert {
                    light_id: 21,
                    name: "gui_late_light".into(),
                    kind: LightKind::Directional,
                    intensity: 1.8,
                    ..Default::default()
                }],
                ..Default::default()
            },
        );

        assert!(
            app.world().resource::<QualityState>().world_has_sky,
            "Demoted GUI must NOT clobber authoritative world_has_sky"
        );
        let st = app.world().resource::<V2ServerState>();
        assert_eq!(st.namespaces["world"].nodes.len(), 1);
        assert_eq!(st.namespaces["world"].lights.len(), 1);
        assert!(!st.namespaces["gui/1"].nodes.contains_key(&12));
        assert!(st.namespaces["gui/1"].nodes.contains_key(&13));
        assert!(st.namespaces["gui/1"].lights.is_empty());
    }

    #[test]
    fn test_renderer_settings_get_set_tier_features_and_reset() {
        let mut images = Assets::<Image>::default();
        let mut quality = QualityState::default();
        quality.tier = QualityTier::Ultra;
        quality.flags = QualityTier::Ultra.default_flags();
        quality.exposure_ev = 9.7;
        quality.ibl_intensity_override = Some(1000.0);
        quality.env_map_intensity = 1000.0;
        let mut gi = GiBakeState::new(true);

        let mut state = V2ServerState {
            cfg: V2ServerConfig::default(),
            transport: None,
            next_client_id: 1,
            next_instance_id: 1,
            next_cam_order: -10,
            authoritative_present: false,
            authoritative_client_id: 0,
            world_epoch: 1,
            world_latest_seq: 0,
            has_world_scene_config: false,
            last_world_scene_config: SceneConfigDelta::default(),
            clients: HashMap::new(),
            namespaces: HashMap::new(),
            viewports: HashMap::new(),
            tex_cache: HashMap::new(),
            thermal_tex_cache: HashMap::new(),
            top_level_instance_ids: HashMap::new(),
            mesh_uri_cache: HashMap::new(),
            inline_mesh_cache: HashMap::new(),
            mesh_aabb_cache: HashMap::new(),
            bvh: V2BvhCache::default(),
            rt_gpu: Arc::new(Mutex::new(V2RaytraceGpuState::default())),
            sensor_pools: Arc::new(Mutex::new(SensorPoolManager::new("test".into()))),
            sensor_pools_inproc: None,
            external_stop: None,
            visual_flags_epoch: 1,
            deferred_sensor_batches: VecDeque::new(),
            consecutive_flush_ticks: 0,
            env_warmup_ticks: 0,
            quality_sync_ver: 1,
            initial_defaults: Some(InitialRendererDefaults {
                tier: quality.tier,
                flags: quality.flags,
                gi_enabled: gi.enabled,
                exposure_ev: quality.exposure_ev,
                env_map_override: quality.env_map_override.clone(),
                ibl_intensity_override: quality.ibl_intensity_override,
                env_map_intensity: quality.env_map_intensity,
            }),
            scene_default_ibl_intensity: Some(1000.0),
            next_viewport_tick: Instant::now(),
            last_sensor_batch_at: None,
            last_structural_delta_at: Instant::now(),
            last_render_finish: Arc::new(Mutex::new(None)),
            last_gc_check: Instant::now(),
            total_viewport_frames: Arc::new(AtomicU64::new(0)),
            screenshot_saved: Arc::new(AtomicBool::new(false)),
            screenshot_requested: false,
            screenshot_start_frame: None,
            default_viewport_created: false,
            unit_box: None,
            unit_sphere: None,
            unit_cylinder: None,
            unit_cone: None,
            unit_plane: None,
        };

        // 1. Get initial state
        let get_req = encode_renderer_settings_request(&RendererSettingsRequest {
            op: RENDERER_OP_GET,
            ..Default::default()
        });
        let rep = decode_renderer_settings_reply(&state.handle_renderer_settings(
            &get_req,
            &mut quality,
            &mut gi,
            &mut images,
        ))
        .unwrap();
        assert_eq!(rep.ok, 1);
        assert_eq!(rep.current.backend_name, "Bevy 0.20");
        assert_eq!(rep.current.quality_tier, 3);
        assert_eq!(rep.current.supported_features, FEATURE_ALL_BEVY);
        assert_ne!(rep.current.enabled_features & FEATURE_IBL, 0);
        assert_ne!(rep.current.enabled_features & FEATURE_SSAO, 0);
        assert_ne!(rep.current.enabled_features & FEATURE_GI, 0);
        assert_eq!(rep.current.enabled_features & FEATURE_MSAA, 0);
        assert!((rep.current.exposure_ev - 9.7).abs() < 1e-4);
        assert!((rep.current.ibl_intensity - 1000.0).abs() < 1e-3);

        // 2. SetTier -> Low disables shadows, SSAO, GI
        let low_req = encode_renderer_settings_request(&RendererSettingsRequest {
            op: RENDERER_OP_SET_TIER,
            quality_tier: 0,
            ..Default::default()
        });
        let rep = decode_renderer_settings_reply(&state.handle_renderer_settings(
            &low_req,
            &mut quality,
            &mut gi,
            &mut images,
        ))
        .unwrap();
        assert_eq!(rep.ok, 1);
        assert_eq!(rep.current.quality_tier, 0);
        assert_eq!(quality.tier, QualityTier::Low);
        assert!(!gi.enabled);
        assert_eq!(rep.current.enabled_features & FEATURE_SHADOWS, 0);
        assert_eq!(rep.current.enabled_features & FEATURE_SSAO, 0);
        assert_eq!(rep.current.enabled_features & FEATURE_GI, 0);
        assert_ne!(rep.current.enabled_features & FEATURE_IBL, 0);

        // 3. SetFeatures -> enable MSAA, disable IBL, adjust exposure & IBL intensity
        let feat_req = encode_renderer_settings_request(&RendererSettingsRequest {
            op: RENDERER_OP_SET_FEATURES,
            feature_mask: FEATURE_IBL | FEATURE_MSAA | FEATURE_BLOOM,
            feature_values: FEATURE_MSAA | FEATURE_BLOOM,
            has_exposure_ev: 1,
            exposure_ev: 11.2,
            has_ibl_intensity: 1,
            ibl_intensity: 650.0,
            ..Default::default()
        });
        let rep = decode_renderer_settings_reply(&state.handle_renderer_settings(
            &feat_req,
            &mut quality,
            &mut gi,
            &mut images,
        ))
        .unwrap();
        assert_eq!(rep.ok, 1);
        assert_eq!(rep.current.enabled_features & FEATURE_IBL, 0);
        assert_ne!(rep.current.enabled_features & FEATURE_MSAA, 0);
        assert_ne!(rep.current.enabled_features & FEATURE_BLOOM, 0);
        assert_eq!(rep.current.enabled_features & FEATURE_SSAO, 0);
        assert!((rep.current.exposure_ev - 11.2).abs() < 1e-4);
        assert!((rep.current.ibl_intensity - 650.0).abs() < 1e-3);

        // 4. Enabling SSAO automatically clears mutually exclusive MSAA
        let ssao_req = encode_renderer_settings_request(&RendererSettingsRequest {
            op: RENDERER_OP_SET_FEATURES,
            feature_mask: FEATURE_SSAO | FEATURE_IBL,
            feature_values: FEATURE_SSAO | FEATURE_IBL,
            ..Default::default()
        });
        let rep = decode_renderer_settings_reply(&state.handle_renderer_settings(
            &ssao_req,
            &mut quality,
            &mut gi,
            &mut images,
        ))
        .unwrap();
        assert_ne!(rep.current.enabled_features & FEATURE_SSAO, 0);
        assert_eq!(rep.current.enabled_features & FEATURE_MSAA, 0);
        assert_ne!(rep.current.enabled_features & FEATURE_IBL, 0);
        assert!(state.env_warmup_ticks >= 4);

        // 5. ResetDefaults restores Ultra + GI + 9.7 EV + 1000 lux
        let reset_req = encode_renderer_settings_request(&RendererSettingsRequest {
            op: RENDERER_OP_RESET_DEFAULTS,
            ..Default::default()
        });
        let rep = decode_renderer_settings_reply(&state.handle_renderer_settings(
            &reset_req,
            &mut quality,
            &mut gi,
            &mut images,
        ))
        .unwrap();
        assert_eq!(rep.ok, 1);
        assert_eq!(rep.current.quality_tier, 3);
        assert_eq!(quality.tier, QualityTier::Ultra);
        assert!(gi.enabled);
        assert_ne!(rep.current.enabled_features & FEATURE_GI, 0);
        assert_ne!(rep.current.enabled_features & FEATURE_SSAO, 0);
        assert_eq!(rep.current.enabled_features & FEATURE_BLOOM, 0);
        assert!((rep.current.exposure_ev - 9.7).abs() < 1e-4);
        assert!((rep.current.ibl_intensity - 1000.0).abs() < 1e-3);
    }

    #[test]
    fn test_delta_needs_structural_flush_preserves_taa_continuity() {
        // Pure viewport camera sync (MinimalScene::SyncViewportCamera) must NOT trigger an
        // inactive flush tick that breaks Bevy's TAA FrameCount % 2 history ping-pong.
        let vp_sync = SceneDeltaBatch {
            sensors: vec![SensorUpsert {
                sensor_id: 77,
                is_viewport: true,
                ..Default::default()
            }],
            ..Default::default()
        };
        assert!(!delta_needs_structural_flush(&vp_sync));

        // Pure TransformUpdate batches must NOT trigger a structural flush tick either.
        let tf_only = SceneDeltaBatch {
            transforms: vec![TransformUpdate {
                node_id: 10,
                ..Default::default()
            }],
            ..Default::default()
        };
        assert!(!delta_needs_structural_flush(&tf_only));

        // Structural node/light/non-viewport-sensor batches DO need a deferred flush tick.
        let node_batch = SceneDeltaBatch {
            nodes: vec![NodeUpsert {
                node_id: 10,
                ..Default::default()
            }],
            ..Default::default()
        };
        assert!(delta_needs_structural_flush(&node_batch));

        let sensor_batch = SceneDeltaBatch {
            sensors: vec![SensorUpsert {
                sensor_id: 88,
                is_viewport: false,
                ..Default::default()
            }],
            ..Default::default()
        };
        assert!(delta_needs_structural_flush(&sensor_batch));
    }

    #[test]
    fn test_taa_needs_reset_for_frame_continuity_and_wrapping() {
        // First render (no prior frame) must reset TAA history.
        assert!(taa_needs_reset_for_frame(None, 1));
        // Consecutive FrameCount ticks preserve TAA ping-pong parity -> no reset.
        assert!(!taa_needs_reset_for_frame(Some(10), 11));
        assert!(!taa_needs_reset_for_frame(Some(u32::MAX), 0));
        // Any skipped tick (even by 1, or same frame) breaks FrameCount % 2 parity -> reset.
        assert!(taa_needs_reset_for_frame(Some(10), 12));
        assert!(taa_needs_reset_for_frame(Some(10), 10));
        assert!(taa_needs_reset_for_frame(Some(10), 14));
    }

    fn make_test_v2_state() -> V2ServerState {
        V2ServerState {
            cfg: V2ServerConfig::default(),
            transport: None,
            next_client_id: 1,
            next_instance_id: 1,
            next_cam_order: -10,
            authoritative_present: false,
            authoritative_client_id: 0,
            world_epoch: 1,
            world_latest_seq: 0,
            has_world_scene_config: false,
            last_world_scene_config: SceneConfigDelta::default(),
            clients: HashMap::new(),
            namespaces: HashMap::new(),
            viewports: HashMap::new(),
            tex_cache: HashMap::new(),
            thermal_tex_cache: HashMap::new(),
            top_level_instance_ids: HashMap::new(),
            mesh_uri_cache: HashMap::new(),
            inline_mesh_cache: HashMap::new(),
            mesh_aabb_cache: HashMap::new(),
            bvh: V2BvhCache::default(),
            rt_gpu: Arc::new(Mutex::new(V2RaytraceGpuState::default())),
            sensor_pools: Arc::new(Mutex::new(SensorPoolManager::new("test".into()))),
            sensor_pools_inproc: None,
            external_stop: None,
            visual_flags_epoch: 1,
            deferred_sensor_batches: VecDeque::new(),
            consecutive_flush_ticks: 0,
            env_warmup_ticks: 0,
            quality_sync_ver: 1,
            initial_defaults: None,
            scene_default_ibl_intensity: None,
            next_viewport_tick: Instant::now(),
            last_sensor_batch_at: None,
            last_structural_delta_at: Instant::now(),
            last_render_finish: Arc::new(Mutex::new(None)),
            last_gc_check: Instant::now(),
            total_viewport_frames: Arc::new(AtomicU64::new(0)),
            screenshot_saved: Arc::new(AtomicBool::new(false)),
            screenshot_requested: false,
            screenshot_start_frame: None,
            default_viewport_created: false,
            unit_box: None,
            unit_sphere: None,
            unit_cylinder: None,
            unit_cone: None,
            unit_plane: None,
        }
    }

    #[test]
    fn test_scene_meta_tight_local_and_world_aabb_and_unloaded_mesh_uri() {
        let mut world = World::new();
        let mut meshes = Assets::<Mesh>::default();
        // Custom asymmetric mesh in Bevy Y-up: X in [-0.2, 0.8], Y (Gazebo Z) in [0.0, 1.4], Z (-Gazebo Y) in [-0.5, 0.1]
        // In Gazebo Z-up (x = bx, y = -bz, z = by): X in [-0.2, 0.8], Y in [-0.1, 0.5], Z in [0.0, 1.4]
        let mut custom_mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::MAIN_WORLD | RenderAssetUsages::RENDER_WORLD,
        );
        custom_mesh.insert_attribute(
            Mesh::ATTRIBUTE_POSITION,
            vec![
                [-0.2f32, 0.0, -0.5],
                [0.8, 0.0, 0.1],
                [0.0, 1.4, 0.0],
            ],
        );
        let custom_handle = meshes.add(custom_mesh);

        // Spawn ECS mesh entity for the loaded MeshUri visual (id=21) scaled 2x at Gazebo (10, 0, 0) -> Bevy (10, 0, 0)
        world.spawn((
            GlobalTransform::from(
                Transform::from_translation(Vec3::new(10.0, 0.0, 0.0))
                    .with_scale(Vec3::splat(2.0)),
            ),
            Mesh3d(custom_handle),
            V2VisualMeta {
                namespace: "world".into(),
                node_id: 21,
                entity_id: 200,
                top_level_node_id: 21,
                name: "loaded_gltf_vis".into(),
                visibility_mask: GZ_VISIBILITY_ALL,
                label: 0,
                instance_id: 0,
                has_temperature: false,
                temperature: 0.0,
                thermal_map: None,
                thermal_map_min: 0.0,
                thermal_map_max: 0.0,
                has_laser_retro: false,
                reflectivity: 0.5,
                wireframe: false,
                depth_check_enabled: true,
                transparency: 0.0,
                transparency_overridden: false,
                mat_diffuse_alpha: 1.0,
                mat_transparency: 0.0,
                mat_depth_write: true,
                material_override: None,
                mat_version: 0,
                cast_shadows: true,
                lin_vel_bevy: Vec3::ZERO,
                ang_vel_bevy: Vec3::ZERO,
                flags_version: 0,
            },
            InheritedVisibility::VISIBLE,
        ));

        let mut state = make_test_v2_state();
        state.authoritative_present = true;

        // 45° Z rotation around Gazebo world (3, 4, 5)
        let rot45 = Quat::from_rotation_z(std::f32::consts::FRAC_PI_4);
        let pose_rot45 = Pose3d {
            px: 3.0,
            py: 4.0,
            pz: 5.0,
            qx: rot45.x as f64,
            qy: rot45.y as f64,
            qz: rot45.z as f64,
            qw: rot45.w as f64,
        };
        let dummy_ent = Entity::from_bits(1);
        let make_rec = |spec: NodeUpsert, is_gltf: bool| NodeRecord {
            top_level_node_id: spec.node_id,
            eff_label: spec.label,
            eff_has_temperature: spec.has_temperature,
            eff_temperature: spec.temperature,
            eff_thermal_map: None,
            eff_thermal_map_min: 0.0,
            eff_thermal_map_max: 0.0,
            eff_has_laser_retro: false,
            eff_laser_retro: 0.0,
            spec,
            entity: dummy_ent,
            mesh_child: None,
            is_gltf,
            geom_scale: Vec3::ONE,
            base_mat_handle: None,
            transparency_overridden: false,
            unresolved_parent: false,
            lin_vel_gz: Vec3::ZERO,
            ang_vel_gz: Vec3::ZERO,
            instance_id: 1,
            flags_version: 0,
        };

        let mut wns = NamespaceState {
            prefix: "world".into(),
            ..Default::default()
        };
        // Model (id=10) -> Link (id=11) -> Rotated Box Visual (id=12, size 2x1x0.5)
        wns.nodes.insert(
            10,
            make_rec(
                NodeUpsert {
                    node_id: 10,
                    parent_id: 0,
                    entity_id: 100,
                    is_visual: false,
                    name: "box_model".into(),
                    local_pose: pose_rot45,
                    local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                    ..Default::default()
                },
                false,
            ),
        );
        wns.nodes.insert(
            11,
            make_rec(
                NodeUpsert {
                    node_id: 11,
                    parent_id: 10,
                    entity_id: 101,
                    is_visual: false,
                    name: "box_link".into(),
                    local_pose: Pose3d::default(),
                    local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                    ..Default::default()
                },
                false,
            ),
        );
        wns.nodes.insert(
            12,
            make_rec(
                NodeUpsert {
                    node_id: 12,
                    parent_id: 11,
                    entity_id: 102,
                    is_visual: true,
                    name: "box_vis".into(),
                    local_pose: Pose3d::default(),
                    local_scale: Vec3d { x: 2.0, y: 1.0, z: 0.5 },
                    geom_kind: GeometryKind::Box,
                    geom_params: [1.0, 1.0, 1.0, 0.0],
                    ..Default::default()
                },
                false,
            ),
        );
        // Loaded MeshUri Visual (id=21)
        wns.nodes.insert(
            21,
            make_rec(
                NodeUpsert {
                    node_id: 21,
                    parent_id: 0,
                    entity_id: 200,
                    is_visual: true,
                    name: "loaded_gltf_vis".into(),
                    local_pose: Pose3d {
                        px: 10.0,
                        py: 0.0,
                        pz: 0.0,
                        qx: 0.0,
                        qy: 0.0,
                        qz: 0.0,
                        qw: 1.0,
                    },
                    local_scale: Vec3d { x: 2.0, y: 2.0, z: 2.0 },
                    geom_kind: GeometryKind::MeshUri,
                    ..Default::default()
                },
                true,
            ),
        );
        // Unloaded async MeshUri Visual (id=22, no ECS Mesh3d spawned yet)
        wns.nodes.insert(
            22,
            make_rec(
                NodeUpsert {
                    node_id: 22,
                    parent_id: 0,
                    entity_id: 201,
                    is_visual: true,
                    name: "unloaded_gltf_vis".into(),
                    local_pose: Pose3d::default(),
                    local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                    geom_kind: GeometryKind::MeshUri,
                    ..Default::default()
                },
                true,
            ),
        );
        state.namespaces.insert("world".into(), wns);

        let mut qs = world.query::<(
            &GlobalTransform,
            &Mesh3d,
            Option<&V2VisualMeta>,
            Option<&InheritedVisibility>,
            Option<&V2MeshOverrideState>,
        )>();
        let q = qs.query(&world);
        let req = encode_scene_meta_request(&SceneMetaRequest {
            client_id: 2,
            ..Default::default()
        });
        let rep_bytes = state.handle_scene_meta(&req, &meshes, &q, &HashMap::new());
        let rep = decode_scene_meta_reply(&rep_bytes).expect("decode SceneMetaReply");

        let find = |nid: u64| rep.entries.iter().find(|e| e.visual_id == nid).unwrap();

        // 1. Rotated box visual (2x1x0.5): tight unscaled local AABB is invariant under 45° rotation!
        let vis = find(12);
        assert!(vis.has_local_aabb);
        assert!((vis.local_aabb_min.x - (-1.0)).abs() < 1e-4);
        assert!((vis.local_aabb_max.x - 1.0).abs() < 1e-4);
        assert!((vis.local_aabb_min.y - (-0.5)).abs() < 1e-4);
        assert!((vis.local_aabb_max.y - 0.5).abs() < 1e-4);
        assert!((vis.local_aabb_min.z - (-0.25)).abs() < 1e-4);
        assert!((vis.local_aabb_max.z - 0.25).abs() < 1e-4);
        // World AABB expands by (1.0 + 0.5) * cos(45°) = 1.06066 in X and Y around (3, 4, 5)
        let exp_xy = 1.5 * std::f64::consts::FRAC_1_SQRT_2;
        assert!((vis.aabb_min.x - (3.0 - exp_xy)).abs() < 1e-3);
        assert!((vis.aabb_max.x - (3.0 + exp_xy)).abs() < 1e-3);

        // 2. Parent model & link aggregate descendant tight local AABB cleanly
        let model = find(10);
        assert!(model.has_local_aabb);
        assert!((model.local_aabb_min.x - (-1.0)).abs() < 1e-4);
        assert!((model.local_aabb_max.x - 1.0).abs() < 1e-4);
        assert!((model.local_aabb_min.y - (-0.5)).abs() < 1e-4);
        assert!((model.local_aabb_max.y - 0.5).abs() < 1e-4);

        // 3. Loaded MeshUri visual uses real scaled ECS vertex bounds (NOT [-0.5..+0.5]!)
        let loaded = find(21);
        assert!(loaded.has_local_aabb);
        assert!((loaded.local_aabb_min.x - (-0.4)).abs() < 1e-4);
        assert!((loaded.local_aabb_max.x - 1.6).abs() < 1e-4);
        assert!((loaded.local_aabb_min.y - (-0.2)).abs() < 1e-4);
        assert!((loaded.local_aabb_max.y - 1.0).abs() < 1e-4);
        assert!((loaded.local_aabb_min.z - 0.0).abs() < 1e-4);
        assert!((loaded.local_aabb_max.z - 2.8).abs() < 1e-4);

        // 4. Unloaded async MeshUri visual reports has_local_aabb == false so RenderUtil retries
        let unloaded = find(22);
        assert!(!unloaded.has_local_aabb);
    }

    #[test]
    fn test_noop_transform_suppression_and_inline_world_mat() {
        let mut state = make_test_v2_state();
        let mut wns = NamespaceState {
            prefix: "world".into(),
            ..Default::default()
        };
        let dummy_ent = Entity::from_bits(7);
        wns.nodes.insert(
            5,
            NodeRecord {
                spec: NodeUpsert {
                    node_id: 5,
                    parent_id: 0,
                    entity_id: 50,
                    is_visual: true,
                    name: "moving_box".into(),
                    local_pose: Pose3d {
                        px: 1.0,
                        py: 2.0,
                        pz: 3.0,
                        qx: 0.0,
                        qy: 0.0,
                        qz: 0.0,
                        qw: 1.0,
                    },
                    local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                    geom_kind: GeometryKind::Box,
                    ..Default::default()
                },
                entity: dummy_ent,
                mesh_child: None,
                is_gltf: false,
                geom_scale: Vec3::ONE,
                base_mat_handle: None,
                transparency_overridden: false,
                unresolved_parent: false,
                lin_vel_gz: Vec3::ZERO,
                ang_vel_gz: Vec3::ZERO,
                top_level_node_id: 5,
                eff_label: 0,
                eff_has_temperature: false,
                eff_temperature: 0.0,
                eff_thermal_map: None,
                eff_thermal_map_min: 0.0,
                eff_thermal_map_max: 0.0,
                eff_has_laser_retro: false,
                eff_laser_retro: 0.0,
                instance_id: 1,
                flags_version: 0,
            },
        );
        state.namespaces.insert("world".into(), wns);

        // Verify pose3d_approx_eq and compute_world_mat_bevy (Gazebo (1,2,3) -> Bevy (1,3,-2))
        let p0 = Pose3d {
            px: 1.0,
            py: 2.0,
            pz: 3.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
        };
        let p_same = Pose3d {
            px: 1.0 + 1e-9,
            py: 2.0,
            pz: 3.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: -1.0, // opposite sign quaternion represents the same rotation!
        };
        assert!(pose3d_approx_eq(&p0, &p_same));
        let p_moved = Pose3d {
            px: 4.5,
            ..p0
        };
        assert!(!pose3d_approx_eq(&p0, &p_moved));

        let m = state.compute_world_mat_bevy("world", 5);
        let t = m.w_axis.truncate();
        assert!((t.x - 1.0).abs() < 1e-5);
        assert!((t.y - 3.0).abs() < 1e-5);
        assert!((t.z - (-2.0)).abs() < 1e-5);
    }

    #[test]
    fn test_compute_sensors_external_buffer_descriptors_and_empty_inline() {
        let pools = Arc::new(Mutex::new(SensorPoolManager::new(format!(
            "ut_ext_comp_{}",
            std::process::id()
        ))));
        let hits = vec![
            V2RayHitOut {
                distance: 2.5,
                aux: 310.0,
                semantic_id: 7,
                return_index: 0,
            },
            V2RayHitOut {
                distance: f32::INFINITY,
                aux: 295.0,
                semantic_id: 0,
                return_index: 0,
            },
        ];

        // 1. GpuRays
        let lidar_job = V2ComputeSensorJob {
            item_index: 0,
            sensor_id: 101,
            kind: SensorKind::GpuRays,
            width: 2,
            height: 1,
            pixel_format: PF_FLOAT32_RGB,
            params: V2TraceParams::zeroed(),
            ray_table: Vec::new(),
            want_intensity: true,
            want_return_index: true,
            want_semantic_id: true,
            want_seg_rgb: false,
            seg_bg_label: 0,
            seg_bg_color: [0, 0, 0],
            thermal_has_clamp: false,
            thermal_min: 0.0,
            thermal_max: 0.0,
            thermal_resolution: 0.01,
            force_cpu_trace: false,
            bbox_kind: BoundingBoxKind::Visible2D,
            bbox_pose: Pose3d::default(),
            bbox_near: 0.05,
            bbox_far: 100.0,
            bbox_instances: None,
            started_at: Instant::now(),
        };
        let lidar_res = hits_to_sensor_result_item(&lidar_job, &hits, Some(&pools));
        assert!(lidar_res.depth_buf.is_external());
        assert!(lidar_res.intensity_buf.is_external());
        assert!(lidar_res.semantic_buf.is_external());
        assert!(lidar_res.depth_data.is_empty());
        assert!(lidar_res.intensity_data.is_empty());
        assert!(lidar_res.semantic_id_data.is_empty());
        assert_eq!(lidar_res.return_index_data.len(), 2);

        // 2. ThermalCamera
        let th_job = V2ComputeSensorJob {
            sensor_id: 102,
            kind: SensorKind::ThermalCamera,
            ..lidar_job.clone()
        };
        let th_res = hits_to_sensor_result_item(&th_job, &hits, Some(&pools));
        assert!(th_res.thermal_buf.is_external());
        assert_eq!(th_res.thermal_buf.pixel_format, PF_L16);
        assert_eq!(th_res.thermal_buf.byte_length, 4);
        assert!(th_res.thermal_data.is_empty());

        // 3. SegmentationCamera
        let seg_job = V2ComputeSensorJob {
            sensor_id: 103,
            kind: SensorKind::SegmentationCamera,
            want_seg_rgb: true,
            want_semantic_id: true,
            ..lidar_job
        };
        let seg_res = hits_to_sensor_result_item(&seg_job, &hits, Some(&pools));
        assert!(seg_res.rgb_buf.is_external());
        assert!(seg_res.semantic_buf.is_external());
        assert_eq!(seg_res.rgb_buf.pixel_format, PF_R8G8B8);
        assert!(seg_res.rgb_data.is_empty());
        assert!(seg_res.semantic_id_data.is_empty());

        // Round-trip encoded SensorBatchResult must be tiny (< 600 bytes)
        let batch = SensorBatchResult {
            world_epoch: 1,
            batch_seq: 1,
            sim_time: 0.1,
            results: vec![lidar_res, th_res, seg_res],
        };
        let wire = encode_sensor_batch_result(&batch);
        assert!(wire.len() < 900, "wire payload unexpectedly large: {}", wire.len());
        assert_eq!(decode_sensor_batch_result(&wire).unwrap(), batch);
    }

    #[test]
    fn test_trim_sensor_shadow_cascades_preserves_overlap_and_clears_depth_only() {
        use bevy::ecs::system::RunSystemOnce;
        use bevy::light::cascade::Cascade;
        use bevy::light::{CascadeShadowConfigBuilder, Cascades};

        let mut world = World::new();
        let rgbd_cam = world
            .spawn((
                Camera::default(),
                Projection::Perspective(PerspectiveProjection {
                    near: 0.1,
                    far: 10.0,
                    ..default()
                }),
                V2SensorCamera {
                    sensor_id: 1,
                    is_depth_only: false,
                    has_custom_bg: false,
                },
            ))
            .id();
        let depth_cam = world
            .spawn((
                Camera::default(),
                Projection::Perspective(PerspectiveProjection {
                    near: 0.1,
                    far: 10.0,
                    ..default()
                }),
                V2SensorCamera {
                    sensor_id: 2,
                    is_depth_only: true,
                    has_custom_bg: false,
                },
            ))
            .id();
        let wide_cam = world
            .spawn((
                Camera::default(),
                Projection::Perspective(PerspectiveProjection {
                    near: 0.1,
                    far: 200.0,
                    ..default()
                }),
                V2SensorCamera {
                    sensor_id: 3,
                    is_depth_only: false,
                    has_custom_bg: false,
                },
            ))
            .id();

        let cfg = CascadeShadowConfigBuilder {
            num_cascades: 4,
            minimum_distance: 0.1,
            maximum_distance: 150.0,
            first_cascade_far_bound: 10.0,
            overlap_proportion: 0.2,
        }
        .build();
        let mut cascades = Cascades::default();
        cascades.cascades.insert(rgbd_cam, vec![Cascade::default(); 4]);
        cascades.cascades.insert(depth_cam, vec![Cascade::default(); 4]);
        cascades.cascades.insert(wide_cam, vec![Cascade::default(); 4]);

        let sun = world
            .spawn((
                DirectionalLight {
                    shadow_maps_enabled: true,
                    ..default()
                },
                cfg.clone(),
                cascades,
            ))
            .id();

        world
            .run_system_once(trim_sensor_shadow_cascades_system)
            .expect("trim cascades");

        let c = world.get::<Cascades>(sun).unwrap();
        // RGB-D far=10m: cascade 0 [0.1..10], cascade 1 overlap starts at 8.0 < 10.0 (kept),
        // cascades 2 & 3 start at >= 21.6m > 10.0m (trimmed).
        assert_eq!(c.cascades[&rgbd_cam].len(), 2);
        // Depth-only camera needs 0 shadow cascades.
        assert_eq!(c.cascades[&depth_cam].len(), 0);
        // Wide camera (far=200m) keeps all 4 cascades.
        assert_eq!(c.cascades[&wide_cam].len(), 4);

        // Multi-sun guard: with 2 shadow-casting suns, non-depth cameras keep all cascades
        // so `depth_texture_base_index` stays exact in `prepare_lights`.
        let mut c2 = Cascades::default();
        c2.cascades.insert(rgbd_cam, vec![Cascade::default(); 4]);
        c2.cascades.insert(depth_cam, vec![Cascade::default(); 4]);
        let sun2 = world
            .spawn((
                DirectionalLight {
                    shadow_maps_enabled: true,
                    ..default()
                },
                cfg,
                c2,
            ))
            .id();
        world
            .run_system_once(trim_sensor_shadow_cascades_system)
            .expect("trim cascades multi-sun");
        let c2_after = world.get::<Cascades>(sun2).unwrap();
        assert_eq!(c2_after.cascades[&rgbd_cam].len(), 4);
        assert_eq!(c2_after.cascades[&depth_cam].len(), 0);
    }

    #[test]
    fn test_bvh_cache_arc_shared_blas_and_reset_versions() {
        let mut meshes = Assets::<Mesh>::default();
        let box_h = meshes.add(Mesh::from(Cuboid::new(1.0, 1.0, 1.0)));
        let box_id = box_h.id();

        let make_snap = |tx: f32| MeshInstanceSnap {
            mesh_id: box_id,
            world_mat: Mat4::from_translation(Vec3::new(tx, 0.0, 0.0)),
            visibility_mask: 0xFFFF_FFFF,
            entity_id: 10,
            visual_id: 100,
            top_level_node_id: 100,
            visual_name: "cube".to_string(),
            label: 0,
            instance_id: 1,
            has_temperature: false,
            temperature: 288.15,
            thermal_map: None,
            thermal_map_min: 0.0,
            thermal_map_max: 0.0,
            has_laser_retro: false,
            reflectivity: 0.5,
            lin_vel_bevy: Vec3::ZERO,
            ang_vel_bevy: Vec3::ZERO,
        };

        let mut cache = V2BvhCache::default();
        cache.rebuild_tlas_if_needed(1, &meshes, &[make_snap(0.0)]);
        assert!(!cache.blas_nodes.is_empty());
        assert!(!cache.blas_tris.is_empty());
        let snap1 = cache.clone();

        // Moving an existing instance rebuilds only TLAS while sharing BLAS Arcs with 0 bytes copied!
        cache.rebuild_tlas_if_needed(2, &meshes, &[make_snap(3.0)]);
        assert!(Arc::ptr_eq(&cache.blas_nodes, &snap1.blas_nodes));
        assert!(Arc::ptr_eq(&cache.blas_tris, &snap1.blas_tris));
        assert_ne!(cache.tlas_version, snap1.tlas_version);

        // Resetting on world switch frees BLAS/TLAS memory while monotonically advancing versions.
        let prev_blas_v = cache.blas_version;
        let prev_tlas_v = cache.tlas_version;
        cache.reset_preserving_versions();
        assert!(cache.blas_nodes.is_empty());
        assert!(cache.blas_tris.is_empty());
        assert!(cache.tlas_nodes.is_empty());
        assert!(cache.blas_version > prev_blas_v);
        assert!(cache.tlas_version > prev_tlas_v);
    }

    #[test]
    fn test_gui_only_overlays_excluded_from_bvh_lidar_and_sensors() {
        // Sensor visibility mask ALWAYS strips GZ_VISIBILITY_GUI (even if 0 or 0xFFFF_FFFF)
        let gui_layers = visibility_mask_to_render_layers(GZ_VISIBILITY_GUI);
        let sensor_from_all =
            visibility_mask_to_render_layers(effective_sensor_visibility_mask(0xFFFF_FFFF));
        let sensor_from_zero =
            visibility_mask_to_render_layers(effective_sensor_visibility_mask(0));
        let viewport_layers = all_render_layers();
        assert!(!sensor_from_all.intersects(&gui_layers));
        assert!(!sensor_from_zero.intersects(&gui_layers));
        assert!(viewport_layers.intersects(&gui_layers));

        // Place a GUI-only nav_goal_beacon DIRECTLY in front of a real world target box
        let mut meshes = Assets::<Mesh>::default();
        let box_h = meshes.add(Mesh::from(Cuboid::new(1.0, 1.0, 1.0)));
        let beacon_snap = MeshInstanceSnap {
            mesh_id: box_h.id(),
            world_mat: Mat4::from_translation(gz_to_bevy_dir(Vec3::new(2.0, 0.0, 0.5))),
            visibility_mask: GZ_VISIBILITY_GUI,
            entity_id: 0,
            visual_id: 9001,
            top_level_node_id: 9001,
            visual_name: "nav_goal_orb".into(),
            label: 0,
            instance_id: 1,
            has_temperature: false,
            temperature: 288.15,
            thermal_map: None,
            thermal_map_min: 0.0,
            thermal_map_max: 0.0,
            has_laser_retro: false,
            reflectivity: 1.0,
            lin_vel_bevy: Vec3::ZERO,
            ang_vel_bevy: Vec3::ZERO,
        };
        let world_snap = MeshInstanceSnap {
            mesh_id: box_h.id(),
            world_mat: Mat4::from_translation(gz_to_bevy_dir(Vec3::new(0.0, 0.0, 0.5))),
            visibility_mask: GZ_VISIBILITY_ALL & !GZ_VISIBILITY_GUI,
            entity_id: 100,
            visual_id: 11,
            top_level_node_id: 11,
            visual_name: "target_box".into(),
            label: 7,
            instance_id: 2,
            has_temperature: false,
            temperature: 288.15,
            thermal_map: None,
            thermal_map_min: 0.0,
            thermal_map_max: 0.0,
            has_laser_retro: false,
            reflectivity: 0.8,
            lin_vel_bevy: Vec3::ZERO,
            ang_vel_bevy: Vec3::ZERO,
        };

        let mut bvh = V2BvhCache::default();
        bvh.rebuild_tlas_if_needed(1, &meshes, &[beacon_snap, world_snap]);

        // Only the real world visual enters BVH; GUI-only nav_goal_orb is excluded completely!
        assert_eq!(bvh.tlas_cpu_instances.len(), 1);
        assert_eq!(bvh.tlas_gpu_instances.len(), 1);
        assert_eq!(bvh.tlas_cpu_instances[0].visual_name, "target_box");

        // Ray from (4, 0, 0.5) toward -X passes straight through nav_goal_orb at x=2 and hits
        // target_box at x=0.5 (dist=3.5), even with an all-ones ray mask!
        let hit = bvh
            .raycast_pick_gz(Vec3::new(4.0, 0.0, 0.5), Vec3::NEG_X, 0xFFFF_FFFF)
            .expect("should hit world target behind GUI beacon");
        assert_eq!(hit.entity_id, 100);
        assert!((hit.distance - 3.5).abs() < 1e-3);
    }

    #[test]
    fn test_hollow_wireframe_edge_mesh_and_xray_layer_isolation() {
        // 1. Hollow wireframe edge mesh deduplicates triangle edges into LineList & preserves UVs
        let cube = Mesh::from(Cuboid::new(1.0, 1.0, 1.0));
        let wire = build_wireframe_edge_mesh(&cube).expect("wireframe edge mesh");
        assert_eq!(wire.primitive_topology(), PrimitiveTopology::LineList);
        assert!(wire.attribute(Mesh::ATTRIBUTE_UV_0).is_some());
        let Some(Indices::U32(edge_idx)) = wire.indices() else {
            panic!("expected U32 indices on wireframe edge mesh");
        };
        assert_eq!(edge_idx.len() % 2, 0);
        assert!(edge_idx.len() >= 36);
        // Calling build_wireframe_edge_mesh on an existing LineList returns None
        assert!(build_wireframe_edge_mesh(&wire).is_none());

        // Textured glTF wireframe material preserves base_color_texture when UV0 is present,
        // and untextured pure-white material uses a readable slate tint instead of white blob.
        let dummy_tex = Handle::<Image>::default();
        let gltf_tex_mat = StandardMaterial {
            base_color: Color::WHITE,
            base_color_texture: Some(dummy_tex.clone()),
            ..default()
        };
        let wf_tex = build_wireframe_material(&gltf_tex_mat, 1.0, true);
        assert!(wf_tex.base_color_texture.is_some());
        assert!(wf_tex.unlit);
        let wf_untex_white = build_wireframe_material(&StandardMaterial::default(), 1.0, false);
        assert!(wf_untex_white.base_color_texture.is_none());
        let ws = wf_untex_white.base_color.to_srgba();
        assert!(ws.red < 0.5 && ws.blue > ws.red);

        // 2. X-ray layers (32/33) NEVER intersect any sensor camera RenderLayers!
        let gui_xray = compute_effective_render_layers(GZ_VISIBILITY_GUI, false);
        let world_xray = compute_effective_render_layers(GZ_VISIBILITY_ALL, false);
        let sensor_all =
            visibility_mask_to_render_layers(effective_sensor_visibility_mask(0xFFFF_FFFF));
        let sensor_zero = visibility_mask_to_render_layers(effective_sensor_visibility_mask(0));
        assert!(!sensor_all.intersects(&gui_xray));
        assert!(!sensor_all.intersects(&world_xray));
        assert!(!sensor_zero.intersects(&gui_xray));
        assert!(!sensor_zero.intersects(&world_xray));

        // Viewport overlay layers respect GUI visibility bit
        let vp_ov_with_gui = viewport_overlay_render_layers(0xFFFF_FFFF);
        let vp_ov_no_gui = viewport_overlay_render_layers(GZ_VISIBILITY_ALL & !GZ_VISIBILITY_GUI);
        assert!(vp_ov_with_gui.intersects(&gui_xray));
        assert!(vp_ov_with_gui.intersects(&world_xray));
        assert!(!vp_ov_no_gui.intersects(&gui_xray));
        assert!(vp_ov_no_gui.intersects(&world_xray));
    }

    #[test]
    fn test_ancestor_meta_isolation_hollow_wireframe_and_bvh_orig_mesh() {
        use bevy::ecs::system::RunSystemOnce;

        let mut app = App::new();
        app.add_plugins(AssetPlugin::default());
        app.init_asset::<Mesh>();
        app.init_asset::<StandardMaterial>();
        app.init_asset::<Image>();
        app.init_asset::<WorldAsset>();
        app.insert_resource(make_test_v2_state());
        app.insert_resource(QualityState::default());
        app.insert_resource(GiBakeState::new(false));
        app.insert_resource(SceneSyncState::new(None, None, None));
        app.insert_resource(ClearColor(Color::BLACK));

        let world_root = app.world_mut().spawn((Transform::IDENTITY, Visibility::Visible)).id();
        let box_h = app
            .world_mut()
            .resource_mut::<Assets<Mesh>>()
            .add(Mesh::from(Cuboid::new(1.0, 1.0, 1.0)));
        let red_mat = app
            .world_mut()
            .resource_mut::<Assets<StandardMaterial>>()
            .add(StandardMaterial {
                base_color: Color::srgba(0.9, 0.2, 0.2, 1.0),
                ..default()
            });

        // Parent Link node (node_id=10, GZ_VISIBILITY_ALL)
        let link_meta = V2VisualMeta {
            namespace: "world".into(),
            node_id: 10,
            entity_id: 100,
            top_level_node_id: 10,
            name: "link_body".into(),
            visibility_mask: GZ_VISIBILITY_ALL,
            label: 0,
            instance_id: 1,
            has_temperature: false,
            temperature: 293.0,
            thermal_map: None,
            thermal_map_min: 0.0,
            thermal_map_max: 0.0,
            has_laser_retro: false,
            reflectivity: 0.5,
            wireframe: true,
            depth_check_enabled: true,
            transparency: 0.5,
            transparency_overridden: true,
            mat_diffuse_alpha: 1.0,
            mat_transparency: 0.0,
            mat_depth_write: true,
            material_override: None,
            mat_version: 1,
            cast_shadows: true,
            lin_vel_bevy: Vec3::ZERO,
            ang_vel_bevy: Vec3::ZERO,
            flags_version: 2, // Higher than child's flags_version=1!
        };
        let link_ent = app
            .world_mut()
            .spawn((Transform::IDENTITY, GlobalTransform::IDENTITY, Visibility::Visible, InheritedVisibility::VISIBLE, link_meta.clone(), ChildOf(world_root)))
            .id();

        // 1. glTF sub-mesh under Link (NO own V2VisualMeta -> SHOULD inherit Link's wireframe + transparency!)
        let gltf_mesh_ent = app
            .world_mut()
            .spawn((
                Mesh3d(box_h.clone()),
                MeshMaterial3d(red_mat.clone()),
                Transform::IDENTITY,
                GlobalTransform::IDENTITY,
                Visibility::Inherited,
                InheritedVisibility::VISIBLE,
                ChildOf(link_ent),
            ))
            .id();

        // 2. Child COM debug visual under Link (DISTINCT node_id=11, GZ_VISIBILITY_GUI, X-ray, flags_version=1)
        let com_meta = V2VisualMeta {
            node_id: 11,
            entity_id: 0,
            name: "com_visual".into(),
            visibility_mask: GZ_VISIBILITY_GUI,
            wireframe: false,
            depth_check_enabled: false,
            transparency: 0.0,
            transparency_overridden: false,
            cast_shadows: false,
            flags_version: 1,
            ..link_meta.clone()
        };
        let com_ent = app
            .world_mut()
            .spawn((
                Mesh3d(box_h.clone()),
                MeshMaterial3d(red_mat.clone()),
                Transform::IDENTITY,
                GlobalTransform::IDENTITY,
                Visibility::Inherited,
                InheritedVisibility::VISIBLE,
                com_meta,
                ChildOf(link_ent),
            ))
            .id();

        app.world_mut().resource_mut::<V2ServerState>().visual_flags_epoch = 1;
        app.world_mut()
            .run_system_once(sync_v2_visual_overrides_system)
            .expect("sync overrides pass 1");

        // Verify glTF sub-mesh inherited hollow LineList wireframe while preserving orig_mesh for BVH!
        let gltf_m3d = app.world().get::<Mesh3d>(gltf_mesh_ent).unwrap();
        let gltf_ov = app.world().get::<V2MeshOverrideState>(gltf_mesh_ent).unwrap();
        assert!(gltf_ov.wireframe_active);
        assert_eq!(gltf_ov.orig_mesh.id(), box_h.id());
        assert_ne!(gltf_m3d.0.id(), box_h.id());
        assert_eq!(
            app.world().resource::<Assets<Mesh>>().get(&gltf_m3d.0).unwrap().primitive_topology(),
            PrimitiveTopology::LineList
        );
        assert!(app.world().get::<NotShadowCaster>(gltf_mesh_ent).is_some());

        // Verify COM child visual was NOT clobbered by Link's flags_version=2!
        let com_m = app.world().get::<V2VisualMeta>(com_ent).unwrap();
        assert_eq!(com_m.node_id, 11);
        assert_eq!(com_m.visibility_mask, GZ_VISIBILITY_GUI);
        assert!(!com_m.wireframe);
        assert!(!com_m.depth_check_enabled);
        assert_eq!(
            app.world().get::<RenderLayers>(com_ent).unwrap(),
            &RenderLayers::layer(XRAY_GUI_OVERLAY_LAYER)
        );
        assert_eq!(app.world().get::<Mesh3d>(com_ent).unwrap().0.id(), box_h.id());
        assert!(app.world().get::<NotShadowCaster>(com_ent).is_some());
        assert!(app.world().get::<NotShadowReceiver>(com_ent).is_some());

        // Verify collect_v2_mesh_snaps returns original TriangleList for wireframe glTF mesh
        // AND completely excludes GUI-only COM child!
        let mut qs = app.world_mut().query::<(
            &GlobalTransform,
            &Mesh3d,
            Option<&V2VisualMeta>,
            Option<&InheritedVisibility>,
            Option<&V2MeshOverrideState>,
        )>();
        let q = qs.query(app.world());
        let snaps = collect_v2_mesh_snaps(&q, &HashMap::new());
        assert_eq!(snaps.len(), 1);
        assert_eq!(snaps[0].visual_id, 10);
        assert_eq!(snaps[0].mesh_id, box_h.id());

        // Toggle wireframe OFF + transparency OFF on Link -> restores original solid mesh & shadows!
        {
            let mut lm = app.world_mut().get_mut::<V2VisualMeta>(link_ent).unwrap();
            lm.wireframe = false;
            lm.transparency = 0.0;
            lm.flags_version = 3;
        }
        app.world_mut().resource_mut::<V2ServerState>().visual_flags_epoch = 2;
        app.world_mut()
            .run_system_once(sync_v2_visual_overrides_system)
            .expect("sync overrides pass 2");
        assert_eq!(app.world().get::<Mesh3d>(gltf_mesh_ent).unwrap().0.id(), box_h.id());
        assert!(!app.world().get::<V2MeshOverrideState>(gltf_mesh_ent).unwrap().wireframe_active);
        assert!(app.world().get::<NotShadowCaster>(gltf_mesh_ent).is_none());
    }

    #[test]
    fn test_geom_scale_separation_inplace_material_late_parent_and_subtree_destroy() {
        use bevy::ecs::system::RunSystemOnce;

        let mut app = App::new();
        app.add_plugins(AssetPlugin::default());
        app.init_asset::<Mesh>();
        app.init_asset::<StandardMaterial>();
        app.init_asset::<Image>();
        app.init_asset::<WorldAsset>();
        app.insert_resource(make_test_v2_state());
        app.insert_resource(QualityState::default());
        app.insert_resource(GiBakeState::new(false));
        app.insert_resource(SceneSyncState::new(None, None, None));
        app.insert_resource(ClearColor(Color::BLACK));

        let world_root = app.world_mut().spawn((Transform::IDENTITY, Visibility::Visible)).id();
        app.world_mut()
            .run_system_once(|mut st: ResMut<V2ServerState>, mut meshes: ResMut<Assets<Mesh>>| {
                st.ensure_unit_meshes(&mut meshes);
            })
            .expect("ensure unit meshes");

        let apply_batch = |app: &mut App, batch: SceneDeltaBatch| {
            let batch_arc = Arc::new(batch);
            app.world_mut()
                .run_system_once(
                    move |mut st: ResMut<V2ServerState>,
                          mut commands: Commands,
                          mut meshes: ResMut<Assets<Mesh>>,
                          mut materials: ResMut<Assets<StandardMaterial>>,
                          mut images: ResMut<Assets<Image>>,
                          asset_server: Res<AssetServer>,
                          mut clear_color: ResMut<ClearColor>,
                          mut quality: ResMut<QualityState>,
                          mut sync: ResMut<SceneSyncState>,
                          mut transform_q: Query<&mut Transform, Without<MainViewportCamera>>,
                          mut vis_q: Query<&mut Visibility>,
                          mut meta_q: Query<&mut V2VisualMeta>,
                          mut cam_q: Query<
                              (&mut Camera, &mut Projection, &mut RenderLayers),
                              Without<MainViewportCamera>,
                          >| {
                        st.apply_delta_batch(
                            &batch_arc,
                            world_root,
                            &mut commands,
                            &mut meshes,
                            &mut materials,
                            &mut images,
                            &asset_server,
                            &mut clear_color,
                            &mut quality,
                            &mut sync,
                            &mut transform_q,
                            &mut vis_q,
                            &mut meta_q,
                            &mut cam_q,
                        );
                    },
                )
                .expect("apply batch");
        };

        // 1. Batch A (gui/2): child visual + DynamicGeom referencing parent_id=500 BEFORE 500 exists,
        //    plus a material with transparency=0.3 & depth_check_enabled=false (X-ray!)
        let mut mat_orange = MaterialUpsert {
            material_id: 77,
            diffuse: [1.0, 0.5, 0.0, 1.0],
            transparency: 0.3,
            lighting_enabled: false,
            depth_check_enabled: false,
            depth_write_enabled: false,
            ..Default::default()
        };
        apply_batch(
            &mut app,
            SceneDeltaBatch {
                namespace_prefix: "gui/2".into(),
                client_id: 2,
                seq: 1,
                materials: vec![mat_orange.clone()],
                nodes: vec![NodeUpsert {
                    node_id: 600,
                    parent_id: 500, // Not created yet -> cross-batch late parent!
                    entity_id: 0,
                    is_visual: true,
                    name: "collision_box".into(),
                    local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                    geom_kind: GeometryKind::Box,
                    geom_params: [1.0, 1.0, 1.0, 0.0],
                    material_id: 77,
                    visibility_flags: 0xFFFF_FFFF, // gui/* default -> must coerce to GZ_VISIBILITY_GUI!
                    transparency: 0.3, // Same as material.transparency -> MUST NOT double-multiply to 0.49!
                    depth_check_enabled: true, // Material has depth_check=false -> must still be X-ray!
                    visible: true,
                    cast_shadows: true,
                    ..Default::default()
                }],
                dynamic_geoms: vec![DynamicGeometryUpsert {
                    geom_id: 800,
                    parent_visual_id: 600,
                    material_id: 77,
                    prim_type: DynamicPrimType::Lines,
                    positions: vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                    colors: vec![1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0], // all-white defaults -> keep material RGB!
                    ..Default::default()
                }],
                ..Default::default()
            },
        );

        {
            let st = app.world().resource::<V2ServerState>();
            let rec = &st.namespaces["gui/2"].nodes[&600];
            assert_eq!(rec.spec.visibility_flags, GZ_VISIBILITY_GUI);
            assert!(rec.unresolved_parent);
            assert_eq!(st.xray_layer_presence(), (true, false));

            // Verify alpha is 0.7 (NOT 0.7 * 0.7 = 0.49!) and Layer 32 X-ray applied
            let mc = rec.mesh_child.unwrap();
            let mh = &app.world().get::<MeshMaterial3d<StandardMaterial>>(mc).unwrap().0;
            let mat = app.world().resource::<Assets<StandardMaterial>>().get(mh).unwrap();
            assert!((mat.base_color.alpha() - 0.7).abs() < 1e-4, "alpha={}", mat.base_color.alpha());
            assert_eq!(mat.alpha_mode, AlphaMode::Blend);
            assert_eq!(
                app.world().get::<RenderLayers>(mc).unwrap(),
                &RenderLayers::layer(XRAY_GUI_OVERLAY_LAYER)
            );

            // Verify DynamicGeom kept orange material RGB (not wiped to white!) & X-ray Layer 32
            let dg = &st.namespaces["gui/2"].dynamic_geoms[&800];
            let dg_mat = app.world().resource::<Assets<StandardMaterial>>().get(&dg.mat_handle).unwrap();
            let srgba = dg_mat.base_color.to_srgba();
            assert!((srgba.red - 1.0).abs() < 1e-3 && (srgba.green - 0.5).abs() < 1e-3);
            assert!((srgba.alpha - 0.7).abs() < 1e-4);
            assert_eq!(
                app.world().get::<RenderLayers>(dg.entity).unwrap(),
                &RenderLayers::layer(XRAY_GUI_OVERLAY_LAYER)
            );
        }

        // 2. Batch B (world): spawn Cylinder parent node 500 with geom_params=[0.5, 4.0] and local_scale=(2,2,2).
        //    Verify geom_scale lives ONLY on mesh_child, and gui/2 node 600 late-parents onto 500!
        apply_batch(
            &mut app,
            SceneDeltaBatch {
                namespace_prefix: "world".into(),
                seq: 2,
                nodes: vec![NodeUpsert {
                    node_id: 500,
                    parent_id: 0,
                    entity_id: 50,
                    is_visual: true,
                    name: "cyl_link".into(),
                    local_scale: Vec3d { x: 2.0, y: 2.0, z: 2.0 },
                    geom_kind: GeometryKind::Cylinder,
                    geom_params: [0.5, 4.0, 0.0, 0.0],
                    visibility_flags: GZ_VISIBILITY_ALL,
                    visible: true,
                    cast_shadows: true,
                    ..Default::default()
                }],
                ..Default::default()
            },
        );
        {
            let st = app.world().resource::<V2ServerState>();
            let p_rec = &st.namespaces["world"].nodes[&500];
            let p_tf = app.world().get::<Transform>(p_rec.entity).unwrap();
            // Parent node_entity has ONLY local_scale (2, 2, 2) — NOT multiplied by geom_scale!
            assert_eq!(p_tf.scale, Vec3::splat(2.0));
            let mc_tf = app.world().get::<Transform>(p_rec.mesh_child.unwrap()).unwrap();
            // Cylinder mesh_child has pre-RotX(+90°) local scale (radius=0.5, height=4.0, radius=0.5)
            assert_eq!(mc_tf.scale, Vec3::new(0.5, 4.0, 0.5));

            // Cross-batch late parenting automatically attached gui/2 node 600 to world node 500!
            let c_rec = &st.namespaces["gui/2"].nodes[&600];
            assert!(!c_rec.unresolved_parent);
            assert_eq!(app.world().get::<ChildOf>(c_rec.entity).unwrap().parent(), p_rec.entity);
        }

        // 3. Mutate material 77 IN PLACE (green, depth_check_enabled=true) and verify both
        //    Handle identity preservation and DynamicGeom live update!
        let old_mat_id = app.world().resource::<V2ServerState>().namespaces["gui/2"].materials[&77]
            .handle
            .id();
        mat_orange.diffuse = [0.1, 0.9, 0.2, 1.0];
        mat_orange.depth_check_enabled = true;
        mat_orange.transparency = 0.0;
        apply_batch(
            &mut app,
            SceneDeltaBatch {
                namespace_prefix: "gui/2".into(),
                client_id: 2,
                seq: 3,
                materials: vec![mat_orange],
                ..Default::default()
            },
        );
        {
            let st = app.world().resource::<V2ServerState>();
            let new_mat_rec = &st.namespaces["gui/2"].materials[&77];
            assert_eq!(new_mat_rec.handle.id(), old_mat_id);
            assert_eq!(new_mat_rec.version, 2);
            let dg = &st.namespaces["gui/2"].dynamic_geoms[&800];
            assert!(dg.eff_depth_check);
            assert_eq!(st.xray_layer_presence(), (false, false));
            assert_eq!(
                app.world().get::<RenderLayers>(dg.entity).unwrap(),
                &visibility_mask_to_render_layers(GZ_VISIBILITY_GUI)
            );
        }

        // 4. Destroy world parent 500 -> prunes gui/2 descendant node 600 AND dynamic geom 800!
        apply_batch(
            &mut app,
            SceneDeltaBatch {
                namespace_prefix: "world".into(),
                seq: 4,
                destroy_nodes: vec![500],
                ..Default::default()
            },
        );
        {
            let st = app.world().resource::<V2ServerState>();
            assert!(!st.namespaces["world"].nodes.contains_key(&500));
            assert!(!st.namespaces["gui/2"].nodes.contains_key(&600));
            assert!(!st.namespaces["gui/2"].dynamic_geoms.contains_key(&800));
        }
    }

    #[test]
    fn test_sensor_pixel_formats_custom_projection_and_msaa_safety() {
        // 1. Pixel format conversion (RGBA8 -> BGR8, L8, L16, FLOAT32_R, FLOAT32_RGB, FLOAT32_RGBA)
        let rgba: Vec<u8> = vec![
            255, 0, 0, 128, // pure red
            0, 255, 0, 255, // pure green
        ];
        let mut bgr = vec![0u8; 6];
        write_rgba_mapped_to_dst(&rgba, 8, 2, 1, PF_B8G8R8, &mut bgr);
        assert_eq!(bgr, vec![0, 0, 255, 0, 255, 0]);

        let mut l8 = vec![0u8; 2];
        write_rgba_mapped_to_dst(&rgba, 8, 2, 1, PF_L8, &mut l8);
        assert_eq!(l8[0], 76); // round(0.299 * 255)
        assert_eq!(l8[1], 150); // round(0.587 * 255)

        let mut l16 = vec![0u8; 4];
        write_rgba_mapped_to_dst(&rgba, 8, 2, 1, PF_L16, &mut l16);
        let l16_0 = u16::from_le_bytes([l16[0], l16[1]]);
        let l16_1 = u16::from_le_bytes([l16[2], l16[3]]);
        assert!((l16_0 as i32 - (0.299 * 65535.0) as i32).abs() <= 2);
        assert!((l16_1 as i32 - (0.587 * 65535.0) as i32).abs() <= 2);

        let mut f32r = vec![0u8; 8];
        write_rgba_mapped_to_dst(&rgba, 8, 2, 1, PF_FLOAT32_R, &mut f32r);
        let fr0 = f32::from_le_bytes(f32r[0..4].try_into().unwrap());
        let fr1 = f32::from_le_bytes(f32r[4..8].try_into().unwrap());
        assert!((fr0 - 0.299).abs() < 1e-4);
        assert!((fr1 - 0.587).abs() < 1e-4);

        let mut f32rgb = vec![0u8; 24];
        write_rgba_mapped_to_dst(&rgba, 8, 2, 1, PF_FLOAT32_RGB, &mut f32rgb);
        assert!((f32::from_le_bytes(f32rgb[0..4].try_into().unwrap()) - 1.0).abs() < 1e-5);
        assert!((f32::from_le_bytes(f32rgb[4..8].try_into().unwrap()) - 0.0).abs() < 1e-5);
        assert!((f32::from_le_bytes(f32rgb[16..20].try_into().unwrap()) - 1.0).abs() < 1e-5);

        let mut f32rgba = vec![0u8; 32];
        write_rgba_mapped_to_dst(&rgba, 8, 2, 1, PF_FLOAT32_RGBA, &mut f32rgba);
        assert!((f32::from_le_bytes(f32rgba[12..16].try_into().unwrap()) - 1.0).abs() < 1e-5);

        // 2. Custom row-major OpenGL projection matrix -> Bevy infinite Reverse-Z + exact intrinsics
        let m_gl_row_major: [f32; 16] = [
            2.0, 0.0, 0.2, 0.0,
            0.0, 3.0, -0.1, 0.0,
            0.0, 0.0, -1.002, -0.2002,
            0.0, 0.0, -1.0, 0.0,
        ];
        let mut mat_bytes = Vec::with_capacity(64);
        for v in m_gl_row_major {
            mat_bytes.extend_from_slice(&v.to_le_bytes());
        }
        let spec_mat = SensorUpsert {
            kind: SensorKind::Camera,
            width: 640,
            height: 480,
            hfov: 1.0472,
            near_clip: 0.1,
            far_clip: 100.0,
            properties: vec![
                PropertyKV {
                    key: props::PROJECTION_MATRIX.into(),
                    value: PropertyValue::Bytes(mat_bytes),
                },
                PropertyKV {
                    key: props::BACKGROUND_COLOR.into(),
                    value: PropertyValue::Vec4f([0.1, 0.2, 0.3, 1.0]),
                },
                PropertyKV {
                    key: props::ANTI_ALIASING.into(),
                    value: PropertyValue::Int64(4),
                },
            ],
            ..Default::default()
        };
        let (mut proj, [fx, fy, cx, cy]) =
            make_sensor_camera_projection(&spec_mat, 640, 480, 0.1, 100.0);
        assert!((fx - 640.0).abs() < 1e-3);
        assert!((fy - 720.0).abs() < 1e-3);
        assert!((cx - 256.0).abs() < 1e-3); // 0.5 * 640 * (1 - 0.2)
        assert!((cy - 216.0).abs() < 1e-3); // 0.5 * 480 * (1 + -0.1)
        let m_before = proj.get_clip_from_view();
        // Verify Reverse-Z depth at z = -2.0 -> z_ndc = near / 2.0 = 0.05
        let clip = m_before * Vec4::new(0.0, 0.0, -2.0, 1.0);
        assert!((clip.z / clip.w - 0.05).abs() < 1e-5);
        // Bevy camera_system calling update() must NOT overwrite custom matrix!
        proj.update(1280.0, 720.0);
        assert_eq!(proj.get_clip_from_view(), m_before);

        // 3. Custom non-square aspect_ratio preserved across update()
        let spec_aspect = SensorUpsert {
            kind: SensorKind::Camera,
            width: 320,
            height: 240,
            hfov: std::f64::consts::FRAC_PI_2,
            properties: vec![PropertyKV {
                key: props::ASPECT_RATIO.into(),
                value: PropertyValue::Float64(2.0),
            }],
            ..Default::default()
        };
        let (mut aproj, [afx, afy, _, _]) =
            make_sensor_camera_projection(&spec_aspect, 320, 240, 0.05, 50.0);
        assert!((afx - 160.0).abs() < 1e-3);
        assert!((afy - 240.0).abs() < 1e-3); // tan_hv = 1/2 -> m11 = 2 -> fy = 0.5 * 240 * 2
        let am_before = aproj.get_clip_from_view();
        aproj.update(320.0, 240.0);
        assert_eq!(aproj.get_clip_from_view(), am_before);

        // 4. MSAA safety: enabled for Camera & WideAngleCamera, NEVER DepthCamera/RgbdCamera
        assert!(sensor_wants_msaa(&spec_mat));
        let mut spec_wide = spec_mat.clone();
        spec_wide.kind = SensorKind::WideAngleCamera;
        assert!(sensor_wants_msaa(&spec_wide));
        let mut spec_depth = spec_mat.clone();
        spec_depth.kind = SensorKind::DepthCamera;
        assert!(!sensor_wants_msaa(&spec_depth));
        let mut spec_rgbd = spec_mat.clone();
        spec_rgbd.kind = SensorKind::RgbdCamera;
        assert!(!sensor_wants_msaa(&spec_rgbd));

        // 5. Background color + capabilities mask
        assert_eq!(sensor_bg_color(&spec_mat), Some([0.1, 0.2, 0.3, 1.0]));
        let st = make_test_v2_state();
        assert_ne!(st.capabilities_mask() & CAP_BOUNDING_BOX, 0);
        assert_ne!(st.capabilities_mask() & CAP_WIDE_ANGLE, 0);
    }

    #[test]
    fn test_gpu_rays_laser_retro_inheritance_and_default_zero() {
        use bevy::ecs::system::RunSystemOnce;

        let mut app = App::new();
        app.add_plugins((MinimalPlugins, AssetPlugin::default()));
        app.init_asset::<Mesh>()
            .init_asset::<StandardMaterial>()
            .init_asset::<Image>();
        let world_root = app.world_mut().spawn_empty().id();
        app.insert_resource(make_test_v2_state())
            .insert_resource(ClearColor::default())
            .insert_resource(QualityState::default())
            .insert_resource(SceneSyncState::new(None, None, None));

        let batch = SceneDeltaBatch {
            namespace_prefix: "world".into(),
            seq: 1,
            nodes: vec![
                // Model parent with laser_retro = 1500.0
                NodeUpsert {
                    node_id: 100,
                    parent_id: 0,
                    name: "retro_model".into(),
                    geom_kind: GeometryKind::None,
                    local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                    visibility_flags: GZ_VISIBILITY_ALL,
                    visible: true,
                    properties: vec![PropertyKV {
                        key: props::LASER_RETRO.into(),
                        value: PropertyValue::Float32(1500.0),
                    }],
                    ..Default::default()
                },
                // Child visual inherits 1500.0 without setting its own laser_retro
                NodeUpsert {
                    node_id: 101,
                    parent_id: 100,
                    name: "retro_child".into(),
                    geom_kind: GeometryKind::Box,
                    geom_params: [1.0, 1.0, 1.0, 0.0],
                    local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                    visibility_flags: GZ_VISIBILITY_ALL,
                    is_visual: true,
                    visible: true,
                    ..Default::default()
                },
                // Unset visual -> default 0.0 matching Ogre2
                NodeUpsert {
                    node_id: 102,
                    parent_id: 0,
                    name: "plain_box".into(),
                    geom_kind: GeometryKind::Box,
                    geom_params: [1.0, 1.0, 1.0, 0.0],
                    local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                    visibility_flags: GZ_VISIBILITY_ALL,
                    is_visual: true,
                    visible: true,
                    ..Default::default()
                },
                // Out-of-range laser_retro=5000 clamped to 2000.0
                NodeUpsert {
                    node_id: 103,
                    parent_id: 0,
                    name: "clamped_box".into(),
                    geom_kind: GeometryKind::Box,
                    geom_params: [1.0, 1.0, 1.0, 0.0],
                    local_scale: Vec3d { x: 1.0, y: 1.0, z: 1.0 },
                    visibility_flags: GZ_VISIBILITY_ALL,
                    is_visual: true,
                    visible: true,
                    properties: vec![PropertyKV {
                        key: props::LASER_RETRO.into(),
                        value: PropertyValue::Float32(5000.0),
                    }],
                    ..Default::default()
                },
            ],
            ..Default::default()
        };

        app.world_mut()
            .run_system_once(
                move |mut state: ResMut<V2ServerState>,
                      mut commands: Commands,
                      mut meshes: ResMut<Assets<Mesh>>,
                      mut materials: ResMut<Assets<StandardMaterial>>,
                      mut images: ResMut<Assets<Image>>,
                      asset_server: Res<AssetServer>,
                      mut clear_color: ResMut<ClearColor>,
                      mut quality: ResMut<QualityState>,
                      mut sync: ResMut<SceneSyncState>,
                      mut transform_q: Query<&mut Transform, Without<MainViewportCamera>>,
                      mut vis_q: Query<&mut Visibility>,
                      mut meta_q: Query<&mut V2VisualMeta>,
                      mut cam_q: Query<
                          (&mut Camera, &mut Projection, &mut RenderLayers),
                          Without<MainViewportCamera>,
                      >| {
                    state.apply_delta_batch(
                        &batch,
                        world_root,
                        &mut commands,
                        &mut meshes,
                        &mut materials,
                        &mut images,
                        &asset_server,
                        &mut clear_color,
                        &mut quality,
                        &mut sync,
                        &mut transform_q,
                        &mut vis_q,
                        &mut meta_q,
                        &mut cam_q,
                    );
                },
            )
            .unwrap();

        let st = app.world().resource::<V2ServerState>();
        let c101 = &st.namespaces["world"].nodes[&101];
        assert!(c101.eff_has_laser_retro);
        assert!((c101.eff_laser_retro - 1500.0).abs() < 1e-4);
        let c102 = &st.namespaces["world"].nodes[&102];
        assert!(!c102.eff_has_laser_retro);
        assert_eq!(c102.eff_laser_retro, 0.0);
        let c103 = &st.namespaces["world"].nodes[&103];
        assert!(c103.eff_has_laser_retro);
        assert!((c103.eff_laser_retro - 2000.0).abs() < 1e-4);

        // Verify CPU BVH raytrace returns exact unattenuated laser_retro (even at oblique angle!)
        // and exact 0.0 when unset.
        let mut meshes = Assets::<Mesh>::default();
        let box_h = meshes.add(Cuboid::new(1.0, 1.0, 1.0));
        let mut bvh = V2BvhCache::default();
        let snaps = vec![
            MeshInstanceSnap {
                mesh_id: box_h.id(),
                world_mat: Mat4::from_translation(gz_to_bevy_dir(Vec3::new(0.0, 2.0, 0.0)))
                    * Mat4::from_rotation_y(0.6), // oblique normal
                visibility_mask: GZ_VISIBILITY_ALL,
                entity_id: 1,
                visual_id: 101,
                top_level_node_id: 100,
                visual_name: "retro".into(),
                label: 0,
                instance_id: 1,
                has_temperature: false,
                temperature: 0.0,
                thermal_map: None,
                thermal_map_min: 0.0,
                thermal_map_max: 0.0,
                has_laser_retro: true,
                reflectivity: 1500.0,
                lin_vel_bevy: Vec3::ZERO,
                ang_vel_bevy: Vec3::ZERO,
            },
            MeshInstanceSnap {
                mesh_id: box_h.id(),
                world_mat: Mat4::from_translation(gz_to_bevy_dir(Vec3::new(0.0, -2.0, 0.0))),
                visibility_mask: GZ_VISIBILITY_ALL,
                entity_id: 2,
                visual_id: 102,
                top_level_node_id: 102,
                visual_name: "plain".into(),
                label: 0,
                instance_id: 2,
                has_temperature: false,
                temperature: 0.0,
                thermal_map: None,
                thermal_map_min: 0.0,
                thermal_map_max: 0.0,
                has_laser_retro: false,
                reflectivity: 0.0,
                lin_vel_bevy: Vec3::ZERO,
                ang_vel_bevy: Vec3::ZERO,
            },
        ];
        bvh.rebuild_tlas_if_needed(1, &meshes, &snaps);

        let pose_retro = look_at_pose_gz(Vec3::new(4.0, 2.0, 0.0), Vec3::new(0.0, 2.0, 0.0));
        let (o1, bx1, by1, bz1) = gz_pose_to_bevy_basis(&pose_retro);
        let p1 = V2TraceParams {
            origin: o1.to_array(),
            range_min: 0.1,
            basis_x: bx1.to_array(),
            range_max: 20.0,
            basis_y: by1.to_array(),
            h_min: 0.0,
            basis_z: bz1.to_array(),
            h_step: 0.0,
            width: 1,
            height: 1,
            v_min: 0.0,
            v_step: 0.0,
            tlas_node_count: bvh.tlas_nodes.len() as u32,
            ray_count: 1,
            mode: 0,
            visibility_mask: GZ_VISIBILITY_ALL,
            tan_half_h: 0.0,
            tan_half_v: 0.0,
            ambient_temp: 0.0,
            seg_type: 0,
            seg_bg_label: 0,
            ambient_temp_range: 0.0,
            heat_source_temp_range: 0.0,
            _pad_extra: 0,
        };
        let h1 = bvh.trace_rays_cpu(&p1, &[]);
        assert!((h1[0].aux - 1500.0).abs() < 1e-3, "got {}", h1[0].aux);

        let pose_plain = look_at_pose_gz(Vec3::new(4.0, -2.0, 0.0), Vec3::new(0.0, -2.0, 0.0));
        let (o2, bx2, by2, bz2) = gz_pose_to_bevy_basis(&pose_plain);
        let p2 = V2TraceParams {
            origin: o2.to_array(),
            basis_x: bx2.to_array(),
            basis_y: by2.to_array(),
            basis_z: bz2.to_array(),
            ..p1
        };
        let h2 = bvh.trace_rays_cpu(&p2, &[]);
        assert_eq!(h2[0].aux, 0.0);
    }

    #[test]
    fn test_thermal_camera_pf_l8_near_clip_and_heat_map_uv() {
        let mut meshes = Assets::<Mesh>::default();
        let box_h = meshes.add(Cuboid::new(1.0, 1.0, 1.0));
        // 2x2 2D gradient thermal texture: spans [0.0..1.0] across both U and V -> [300K..400K]
        let grad_tex = Arc::new(ThermalTex2D {
            width: 2,
            height: 2,
            data: vec![0.0, 0.33, 0.67, 1.0],
        });
        let mut bvh = V2BvhCache::default();
        let snaps = vec![
            // Foreground blocker at Gazebo x=3.5 (dist=0.5m from camera at x=4.0 -> inside near_clip=1.0!)
            MeshInstanceSnap {
                mesh_id: box_h.id(),
                world_mat: Mat4::from_scale_rotation_translation(
                    Vec3::new(0.1, 2.0, 2.0),
                    Quat::IDENTITY,
                    gz_to_bevy_dir(Vec3::new(3.5, 0.0, 0.0)),
                ),
                visibility_mask: GZ_VISIBILITY_ALL,
                entity_id: 1,
                visual_id: 1,
                top_level_node_id: 1,
                visual_name: "near_blocker".into(),
                label: 1,
                instance_id: 1,
                has_temperature: true,
                temperature: 999.0,
                thermal_map: None,
                thermal_map_min: 0.0,
                thermal_map_max: 0.0,
                has_laser_retro: false,
                reflectivity: 0.0,
                lin_vel_bevy: Vec3::ZERO,
                ang_vel_bevy: Vec3::ZERO,
            },
            // Target box at Gazebo x=0.0 with UV heat-signature texture [300K..400K]
            MeshInstanceSnap {
                mesh_id: box_h.id(),
                world_mat: Mat4::from_scale_rotation_translation(
                    Vec3::new(1.0, 4.0, 4.0),
                    Quat::IDENTITY,
                    gz_to_bevy_dir(Vec3::new(0.0, 0.0, 0.0)),
                ),
                visibility_mask: GZ_VISIBILITY_ALL,
                entity_id: 2,
                visual_id: 2,
                top_level_node_id: 2,
                visual_name: "thermal_target".into(),
                label: 2,
                instance_id: 2,
                has_temperature: true,
                temperature: 350.0,
                thermal_map: Some(grad_tex),
                thermal_map_min: 300.0,
                thermal_map_max: 400.0,
                has_laser_retro: false,
                reflectivity: 0.0,
                lin_vel_bevy: Vec3::ZERO,
                ang_vel_bevy: Vec3::ZERO,
            },
        ];
        bvh.rebuild_tlas_if_needed(1, &meshes, &snaps);
        assert!(bvh.has_thermal_map_for_mask(GZ_VISIBILITY_ALL));

        let cam_pose = look_at_pose_gz(Vec3::new(4.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 0.0));
        let (origin, bx, by, bz) = gz_pose_to_bevy_basis(&cam_pose);
        let params = V2TraceParams {
            origin: origin.to_array(),
            range_min: 1.0, // MUST skip near_blocker at dist=0.5m!
            basis_x: bx.to_array(),
            range_max: 50.0,
            basis_y: by.to_array(),
            h_min: 0.0,
            basis_z: bz.to_array(),
            h_step: 0.0,
            width: 4,
            height: 4,
            v_min: 0.0,
            v_step: 0.0,
            tlas_node_count: bvh.tlas_nodes.len() as u32,
            ray_count: 16,
            mode: 2,
            visibility_mask: GZ_VISIBILITY_ALL,
            tan_half_h: 0.5,
            tan_half_v: 0.5,
            ambient_temp: 295.0,
            seg_type: 0,
            seg_bg_label: 0,
            ambient_temp_range: 0.0,
            heat_source_temp_range: 0.0,
            _pad_extra: 0,
        };
        let hits = bvh.trace_rays_cpu(&params, &[]);
        // Every pixel must bypass near_blocker (999K @ 0.5m) and hit thermal_target (~3.5m, 300..400K)
        for h in &hits {
            assert!(h.distance > 3.0 && h.distance < 4.5, "dist={}", h.distance);
            assert!(h.aux >= 299.9 && h.aux <= 400.1, "temp={}", h.aux);
        }
        // Horizontal UV gradient across pixels produces distinct temperatures across left vs right
        let t_min = hits.iter().map(|h| h.aux).fold(f32::INFINITY, f32::min);
        let t_max = hits.iter().map(|h| h.aux).fold(f32::NEG_INFINITY, f32::max);
        assert!(t_max - t_min > 20.0, "expected UV thermal gradient, got {}..{}", t_min, t_max);

        // Verify PF_L8 clamps quantized u16 to [0..255] while PF_L16 allows up to 65535
        let job_l8 = V2ComputeSensorJob {
            item_index: 0,
            sensor_id: 201,
            kind: SensorKind::ThermalCamera,
            width: 4,
            height: 4,
            pixel_format: PF_L8,
            params,
            ray_table: Vec::new(),
            want_intensity: false,
            want_return_index: false,
            want_semantic_id: false,
            want_seg_rgb: false,
            seg_bg_label: 0,
            seg_bg_color: [0, 0, 0],
            thermal_has_clamp: false,
            thermal_min: 0.0,
            thermal_max: 0.0,
            thermal_resolution: 1.0,
            force_cpu_trace: true,
            bbox_kind: BoundingBoxKind::Visible2D,
            bbox_pose: Pose3d::default(),
            bbox_near: 1.0,
            bbox_far: 50.0,
            bbox_instances: None,
            started_at: Instant::now(),
        };
        let res_l8 = hits_to_sensor_result_item(&job_l8, &hits, None);
        assert_eq!(res_l8.pixel_format, PF_L8);
        assert!(res_l8.thermal_data.iter().all(|&v| v == 255)); // 300..400K / 1.0 clamped to 255

        let mut job_l16 = job_l8;
        job_l16.pixel_format = PF_L16;
        let res_l16 = hits_to_sensor_result_item(&job_l16, &hits, None);
        assert_eq!(res_l16.pixel_format, PF_L16);
        assert!(res_l16.thermal_data.iter().all(|&v| (300..=400).contains(&v)));
    }

    #[test]
    fn test_segmentation_camera_semantic_panoptic_bg_and_top_level_grouping() {
        let mut state = make_test_v2_state();
        let inst_a1 = state.resolve_or_assign_instance_id("world", 100);
        let inst_a2 = state.resolve_or_assign_instance_id("world", 100);
        let inst_b = state.resolve_or_assign_instance_id("world", 200);
        assert!(inst_a1 >= 1 && inst_a1 <= 65535);
        assert_eq!(inst_a1, inst_a2, "links sharing top_level_node_id must share instance_id");
        assert_ne!(inst_a1, inst_b, "distinct top_level_node_ids must get distinct instance_ids");

        let mut meshes = Assets::<Mesh>::default();
        let box_h = meshes.add(Cuboid::new(1.0, 1.0, 1.0));
        let mut bvh = V2BvhCache::default();
        // Model A (2 links at y=+1.5, z=0 and z=1) + Model B (at y=-1.5, z=0), all label=7
        let snaps = vec![
            MeshInstanceSnap {
                mesh_id: box_h.id(),
                world_mat: Mat4::from_translation(gz_to_bevy_dir(Vec3::new(4.0, 1.5, 0.0))),
                visibility_mask: GZ_VISIBILITY_ALL,
                entity_id: 10,
                visual_id: 101,
                top_level_node_id: 100,
                visual_name: "model_a_link1".into(),
                label: 7,
                instance_id: inst_a1,
                has_temperature: false,
                temperature: 0.0,
                thermal_map: None,
                thermal_map_min: 0.0,
                thermal_map_max: 0.0,
                has_laser_retro: false,
                reflectivity: 0.0,
                lin_vel_bevy: Vec3::ZERO,
                ang_vel_bevy: Vec3::ZERO,
            },
            MeshInstanceSnap {
                mesh_id: box_h.id(),
                world_mat: Mat4::from_translation(gz_to_bevy_dir(Vec3::new(4.0, -1.5, 0.0))),
                visibility_mask: GZ_VISIBILITY_ALL,
                entity_id: 20,
                visual_id: 201,
                top_level_node_id: 200,
                visual_name: "model_b".into(),
                label: 7,
                instance_id: inst_b,
                has_temperature: false,
                temperature: 0.0,
                thermal_map: None,
                thermal_map_min: 0.0,
                thermal_map_max: 0.0,
                has_laser_retro: false,
                reflectivity: 0.0,
                lin_vel_bevy: Vec3::ZERO,
                ang_vel_bevy: Vec3::ZERO,
            },
        ];
        bvh.rebuild_tlas_if_needed(1, &meshes, &snaps);
        state.bvh = bvh;

        let cam_pose = look_at_pose_gz(Vec3::new(0.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 0.0));
        let make_seg = |seg_type: u8| SensorUpsert {
            sensor_id: 300,
            kind: SensorKind::SegmentationCamera,
            width: 32,
            height: 8,
            hfov: 1.4,
            near_clip: 0.1,
            far_clip: 50.0,
            segmentation_type: seg_type,
            visibility_mask: GZ_VISIBILITY_ALL,
            output_mask: SENSOR_OUT_SEMANTIC_ID | SENSOR_OUT_RGB,
            properties: vec![
                PropertyKV {
                    key: props::SEG_BACKGROUND_LABEL.into(),
                    value: PropertyValue::Int64(5),
                },
                PropertyKV {
                    key: props::SEG_BACKGROUND_COLOR.into(),
                    value: PropertyValue::Vec4f([0.2, 0.4, 0.8, 1.0]),
                },
            ],
            ..Default::default()
        };
        let trig = SensorTriggerItem {
            sensor_id: 300,
            world_pose: cam_pose,
            width: 32,
            height: 8,
            output_mask: SENSOR_OUT_SEMANTIC_ID | SENSOR_OUT_RGB,
        };

        // 1. Semantic mode: foreground=7, background=5 + custom bg color [51, 102, 204]
        let sem_job = state
            .prepare_compute_sensor_job(0, &make_seg(0), &trig)
            .unwrap();
        let sem_hits = state.bvh.trace_rays_cpu(&sem_job.params, &[]);
        let sem_res = hits_to_sensor_result_item(&sem_job, &sem_hits, None);
        let center_idx = 4 * 32 + 16; // gap between y=+1.5 and y=-1.5 -> background!
        assert_eq!(sem_res.semantic_id_data[center_idx], 5);
        assert_eq!(
            &sem_res.rgb_data[center_idx * 3..center_idx * 3 + 3],
            &[51, 102, 204]
        );
        assert!(sem_res.semantic_id_data.contains(&7));

        // 2. Panoptic mode: background=(5 << 16), Model A=(7 << 16)|inst_a1, Model B=(7 << 16)|inst_b
        let pan_job = state
            .prepare_compute_sensor_job(0, &make_seg(1), &trig)
            .unwrap();
        let pan_hits = state.bvh.trace_rays_cpu(&pan_job.params, &[]);
        let pan_res = hits_to_sensor_result_item(&pan_job, &pan_hits, None);
        assert_eq!(pan_res.semantic_id_data[center_idx], 5 << 16);
        assert_eq!(
            &pan_res.rgb_data[center_idx * 3..center_idx * 3 + 3],
            &[51, 102, 204]
        );
        let expected_a = (7 << 16) | (inst_a1 & 0xFFFF);
        let expected_b = (7 << 16) | (inst_b & 0xFFFF);
        assert!(pan_res.semantic_id_data.contains(&expected_a));
        assert!(pan_res.semantic_id_data.contains(&expected_b));
    }

    #[test]
    fn test_bounding_box_camera_visible2d_full2d_box3d_occlusion_and_multilink() {
        let mut meshes = Assets::<Mesh>::default();
        let box_h = meshes.add(Cuboid::new(1.0, 1.0, 1.0));
        let mut state = make_test_v2_state();
        let inst_a = state.resolve_or_assign_instance_id("world", 10);
        let inst_b = state.resolve_or_assign_instance_id("world", 20);
        let inst_c = state.resolve_or_assign_instance_id("world", 30);
        let inst_blk = state.resolve_or_assign_instance_id("world", 40);

        let r_gz_to_bevy = Quat::from_rotation_x(-FRAC_PI_2);
        let gz_box_mat = |pos_gz: Vec3, scale_gz: Vec3| -> Mat4 {
            Mat4::from_quat(r_gz_to_bevy)
                * Mat4::from_scale_rotation_translation(scale_gz, Quat::IDENTITY, pos_gz)
        };

        let snaps = vec![
            // Object A (label=7, multi-link top_level=10): 2 stacked 1m cubes at x=4, y=0, z=0 and z=1
            // Combined Gazebo bounds: x=[3.5,4.5], y=[-0.5,0.5], z=[-0.5,1.5] -> size=(1,1,2), center=(4,0,0.5)
            MeshInstanceSnap {
                mesh_id: box_h.id(),
                world_mat: gz_box_mat(Vec3::new(4.0, 0.0, 0.0), Vec3::ONE),
                visibility_mask: GZ_VISIBILITY_ALL,
                entity_id: 10,
                visual_id: 11,
                top_level_node_id: 10,
                visual_name: "model_a_low".into(),
                label: 7,
                instance_id: inst_a,
                has_temperature: false,
                temperature: 0.0,
                thermal_map: None,
                thermal_map_min: 0.0,
                thermal_map_max: 0.0,
                has_laser_retro: false,
                reflectivity: 0.0,
                lin_vel_bevy: Vec3::ZERO,
                ang_vel_bevy: Vec3::ZERO,
            },
            MeshInstanceSnap {
                mesh_id: box_h.id(),
                world_mat: gz_box_mat(Vec3::new(4.0, 0.0, 1.0), Vec3::ONE),
                visibility_mask: GZ_VISIBILITY_ALL,
                entity_id: 10,
                visual_id: 12,
                top_level_node_id: 10,
                visual_name: "model_a_high".into(),
                label: 7,
                instance_id: inst_a,
                has_temperature: false,
                temperature: 0.0,
                thermal_map: None,
                thermal_map_min: 0.0,
                thermal_map_max: 0.0,
                has_laser_retro: false,
                reflectivity: 0.0,
                lin_vel_bevy: Vec3::ZERO,
                ang_vel_bevy: Vec3::ZERO,
            },
            // Object B (label=9): small box at x=7, y=0, z=0 -> COMPLETELY OCCLUDED behind Object A!
            MeshInstanceSnap {
                mesh_id: box_h.id(),
                world_mat: gz_box_mat(Vec3::new(7.0, 0.0, 0.0), Vec3::splat(0.5)),
                visibility_mask: GZ_VISIBILITY_ALL,
                entity_id: 20,
                visual_id: 21,
                top_level_node_id: 20,
                visual_name: "occluded_b".into(),
                label: 9,
                instance_id: inst_b,
                has_temperature: false,
                temperature: 0.0,
                thermal_map: None,
                thermal_map_min: 0.0,
                thermal_map_max: 0.0,
                has_laser_retro: false,
                reflectivity: 0.0,
                lin_vel_bevy: Vec3::ZERO,
                ang_vel_bevy: Vec3::ZERO,
            },
            // Object C (label=11): box at x=5, y=+2.0, z=0 (left side of image), half-occluded by blocker!
            MeshInstanceSnap {
                mesh_id: box_h.id(),
                world_mat: gz_box_mat(Vec3::new(5.0, 2.0, 0.0), Vec3::new(1.0, 1.5, 1.0)),
                visibility_mask: GZ_VISIBILITY_ALL,
                entity_id: 30,
                visual_id: 31,
                top_level_node_id: 30,
                visual_name: "partial_c".into(),
                label: 11,
                instance_id: inst_c,
                has_temperature: false,
                temperature: 0.0,
                thermal_map: None,
                thermal_map_min: 0.0,
                thermal_map_max: 0.0,
                has_laser_retro: false,
                reflectivity: 0.0,
                lin_vel_bevy: Vec3::ZERO,
                ang_vel_bevy: Vec3::ZERO,
            },
            // Unlabeled blocker (label=0) covering the right half of Object C
            MeshInstanceSnap {
                mesh_id: box_h.id(),
                world_mat: gz_box_mat(Vec3::new(3.0, 0.9, 0.0), Vec3::new(0.2, 0.7, 2.0)),
                visibility_mask: GZ_VISIBILITY_ALL,
                entity_id: 40,
                visual_id: 41,
                top_level_node_id: 40,
                visual_name: "unlabeled_blocker".into(),
                label: 0,
                instance_id: inst_blk,
                has_temperature: false,
                temperature: 0.0,
                thermal_map: None,
                thermal_map_min: 0.0,
                thermal_map_max: 0.0,
                has_laser_retro: false,
                reflectivity: 0.0,
                lin_vel_bevy: Vec3::ZERO,
                ang_vel_bevy: Vec3::ZERO,
            },
        ];
        state.bvh.rebuild_tlas_if_needed(1, &meshes, &snaps);

        let cam_pose = look_at_pose_gz(Vec3::ZERO, Vec3::new(4.0, 0.0, 0.0));
        let run_bbox = |kind_i64: i64| -> Vec<BoundingBoxResult> {
            let spec = SensorUpsert {
                sensor_id: 400,
                kind: SensorKind::BoundingBoxCamera,
                width: 160,
                height: 120,
                hfov: 1.5,
                near_clip: 0.1,
                far_clip: 50.0,
                visibility_mask: GZ_VISIBILITY_ALL,
                output_mask: SENSOR_OUT_BOUNDING_BOXES,
                properties: vec![PropertyKV {
                    key: props::BBOX_TYPE.into(),
                    value: PropertyValue::Int64(kind_i64),
                }],
                ..Default::default()
            };
            let trig = SensorTriggerItem {
                sensor_id: 400,
                world_pose: cam_pose,
                width: 160,
                height: 120,
                output_mask: SENSOR_OUT_BOUNDING_BOXES,
            };
            let job = state.prepare_compute_sensor_job(0, &spec, &trig).unwrap();
            let hits = state.bvh.trace_rays_cpu(&job.params, &[]);
            let res = hits_to_sensor_result_item(&job, &hits, None);
            assert_eq!(res.output_mask, SENSOR_OUT_BOUNDING_BOXES);
            res.bounding_boxes
        };

        // 1. Visible2D: Object A (merged into 1 box!) + Object C; occluded B & unlabeled blocker excluded
        let vis = run_bbox(0);
        assert_eq!(vis.len(), 2, "expected 2 visible boxes, got {:?}", vis);
        let vis_a = vis.iter().find(|b| b.label == 7).unwrap();
        let vis_c = vis.iter().find(|b| b.label == 11).unwrap();
        assert!(vis.iter().all(|b| b.label != 9 && b.label != 0));
        assert_eq!(vis_a.orientation, [0.0, 0.0, 0.0, 1.0]);
        assert!(vis_a.size[1] > vis_a.size[0], "merged 2-link tower should be taller than wide");

        // 2. Full2D: Object C's full unoccluded 2D width > its Visible2D cropped width
        let full = run_bbox(1);
        assert_eq!(full.len(), 2);
        let full_c = full.iter().find(|b| b.label == 11).unwrap();
        assert!(
            full_c.size[0] > vis_c.size[0] + 4.0,
            "Full2D width {} should exceed occluded Visible2D width {}",
            full_c.size[0],
            vis_c.size[0]
        );

        // 3. Box3D: OpenGL/Bevy camera view space (+X right, +Y up, -Z forward => center.z < 0)
        let b3d = run_bbox(2);
        assert_eq!(b3d.len(), 2);
        let box_a = b3d.iter().find(|b| b.label == 7).unwrap();
        assert!((box_a.center[0] - 0.0).abs() < 1e-3, "cx={}", box_a.center[0]);
        assert!((box_a.center[1] - 0.5).abs() < 1e-3, "cy={}", box_a.center[1]);
        assert!((box_a.center[2] - (-4.0)).abs() < 1e-3, "cz={}", box_a.center[2]);
        // Verify BoundingBox::Vertices3D() = orientation * (±size/2) + center spans exact camera-space extents!
        let q = Quat::from_xyzw(
            box_a.orientation[0],
            box_a.orientation[1],
            box_a.orientation[2],
            box_a.orientation[3],
        );
        let c = Vec3::from_array(box_a.center);
        let hs = Vec3::from_array(box_a.size) * 0.5;
        let mut vmin = Vec3::splat(f32::INFINITY);
        let mut vmax = Vec3::splat(f32::NEG_INFINITY);
        for sx in [-1.0, 1.0] {
            for sy in [-1.0, 1.0] {
                for sz in [-1.0, 1.0] {
                    let v = c + q * Vec3::new(sx * hs.x, sy * hs.y, sz * hs.z);
                    vmin = vmin.min(v);
                    vmax = vmax.max(v);
                }
            }
        }
        // In OpenGL camera view frame: X=[-0.5,0.5], Y=[-0.5,1.5], Z=[-4.5,-3.5]
        assert!((vmin.x - (-0.5)).abs() < 1e-3 && (vmax.x - 0.5).abs() < 1e-3);
        assert!((vmin.y - (-0.5)).abs() < 1e-3 && (vmax.y - 1.5).abs() < 1e-3);
        assert!((vmin.z - (-4.5)).abs() < 1e-3 && (vmax.z - (-3.5)).abs() < 1e-3);
    }

    #[test]
    fn test_wide_angle_camera_all_6_lens_types_and_cubemap_rotations() {
        let make_wa = |lens_type: i64, hfov: f64, cutoff: f64, scale_to_hfov: bool| SensorUpsert {
            kind: SensorKind::WideAngleCamera,
            width: 320,
            height: 240,
            hfov,
            properties: vec![
                PropertyKV {
                    key: props::LENS_TYPE.into(),
                    value: PropertyValue::Int64(lens_type),
                },
                PropertyKV {
                    key: props::LENS_CUTOFF_ANGLE.into(),
                    value: PropertyValue::Float64(cutoff),
                },
                PropertyKV {
                    key: props::LENS_SCALE_TO_HFOV.into(),
                    value: PropertyValue::Bool(scale_to_hfov),
                },
                PropertyKV {
                    key: props::LENS_ENV_TEXTURE_SIZE.into(),
                    value: PropertyValue::Int64(256),
                },
            ],
            ..Default::default()
        };

        // 0=Gnomonic (90°): f_eff = 1.0, no artificial cutoff at pi/2
        let l0 = parse_wide_angle_lens(&make_wa(0, std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2, true));
        assert_eq!(l0.fun, 2);
        assert!((l0.f_eff - 1.0).abs() < 1e-5);
        assert!(l0.cut_radius > 1000.0);
        assert_eq!(l0.env_texture_size, 256);

        // 1=Stereographic (180°): c1=2, c2=2, fun=Tan -> f_eff=0.5, cut_radius=1.0
        let l1 = parse_wide_angle_lens(&make_wa(1, std::f64::consts::PI, std::f64::consts::FRAC_PI_2, true));
        assert_eq!(l1.fun, 2);
        assert!((l1.f_eff - 0.5).abs() < 1e-5);
        assert!((l1.cut_radius - 1.0).abs() < 1e-5);

        // 2=Equidistant (240° > pi!): c1=1, c2=1, fun=Id -> hfov preserved at 4pi/3, cut_radius=1.0
        let fov240 = 4.0 * std::f64::consts::FRAC_PI_3;
        let l2 = parse_wide_angle_lens(&make_wa(2, fov240, 2.0 * std::f64::consts::FRAC_PI_3, true));
        assert_eq!(l2.fun, 0);
        assert!((l2.hfov - fov240).abs() < 1e-5);
        assert!((l2.cut_radius - 1.0).abs() < 1e-5);

        // 3=EquisolidAngle (180°): c1=2, c2=2, fun=Sin -> f_eff = 1/sqrt(2), cut_radius=1.0
        let l3 = parse_wide_angle_lens(&make_wa(3, std::f64::consts::PI, std::f64::consts::FRAC_PI_2, true));
        assert_eq!(l3.fun, 1);
        assert!((l3.f_eff - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-5);
        assert!((l3.cut_radius - 1.0).abs() < 1e-5);

        // 4=Orthographic (180°): c1=1, c2=1, fun=Sin -> f_eff=1.0, cut_radius=1.0
        let l4 = parse_wide_angle_lens(&make_wa(4, std::f64::consts::PI, std::f64::consts::FRAC_PI_2, true));
        assert_eq!(l4.fun, 1);
        assert!((l4.f_eff - 1.0).abs() < 1e-5);
        assert!((l4.cut_radius - 1.0).abs() < 1e-5);

        // 5=Custom explicit coefficients without scale_to_hfov
        let mut s5 = make_wa(5, 2.5, 1.2, false);
        s5.properties.extend([
            PropertyKV { key: props::LENS_C1.into(), value: PropertyValue::Float64(1.05) },
            PropertyKV { key: props::LENS_C2.into(), value: PropertyValue::Float64(4.0) },
            PropertyKV { key: props::LENS_C3.into(), value: PropertyValue::Float64(0.0) },
            PropertyKV { key: props::LENS_F.into(), value: PropertyValue::Float64(1.8) },
            PropertyKV { key: props::LENS_FUN.into(), value: PropertyValue::Int64(2) },
        ]);
        let l5 = parse_wide_angle_lens(&s5);
        assert!((l5.c1 - 1.05).abs() < 1e-5);
        assert!((l5.c2 - 4.0).abs() < 1e-5);
        assert!((l5.f_eff - 1.8).abs() < 1e-5);
        assert_eq!(l5.fun, 2);

        // Verify all 6 cubemap face rotations map -Z forward to (+X,-X,+Y,-Y,-Z,+Z)
        // matching V2_WIDE_ANGLE_WGSL::sample_cubemap right/up axes exactly!
        let rots = wide_angle_face_rotations();
        let expected: [(Vec3, Vec3, Vec3); 6] = [
            (Vec3::X, Vec3::Z, Vec3::Y),        // +X: right=+Z, up=+Y
            (Vec3::NEG_X, Vec3::NEG_Z, Vec3::Y), // -X: right=-Z, up=+Y
            (Vec3::Y, Vec3::X, Vec3::Z),        // +Y: right=+X, up=+Z
            (Vec3::NEG_Y, Vec3::X, Vec3::NEG_Z), // -Y: right=+X, up=-Z
            (Vec3::NEG_Z, Vec3::X, Vec3::Y),    // -Z: right=+X, up=+Y
            (Vec3::Z, Vec3::NEG_X, Vec3::Y),    // +Z: right=-X, up=+Y
        ];
        for (i, (ef, er, eu)) in expected.iter().enumerate() {
            let fwd = rots[i] * Vec3::NEG_Z;
            let right = rots[i] * Vec3::X;
            let up = rots[i] * Vec3::Y;
            assert!((fwd - *ef).length() < 1e-5, "face {i} fwd={fwd:?} != {ef:?}");
            assert!((right - *er).length() < 1e-5, "face {i} right={right:?} != {er:?}");
            assert!((up - *eu).length() < 1e-5, "face {i} up={up:?} != {eu:?}");
        }
    }
}
