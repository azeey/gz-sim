//! WebGPU WGSL Compute Global Illumination Baker + `WebGiExtension` material for `wasm32`.
//!
//! Upstream `bevy_pbr 0.20.1` disables built-in `IrradianceVolume` on `wasm32`
//! (`IRRADIANCE_VOLUMES_ARE_USABLE = cfg!(not(target_arch = "wasm32"))`). This module
//! implements a complete, non-blocking WebGPU WGSL compute pipeline that:
//!
//! 1. Reuses `V2BvhCache`'s cached 2-level SAH BLAS (`blas_nodes`/`blas_tris`) with a
//!    lightweight opaque GI TLAS carrying per-instance PBR material reflectance + emissive.
//! 2. Runs a 3-stage WGSL compute pipeline on Bevy's `RenderDevice`/`RenderQueue`, chunked
//!    across frames so the browser never stalls rAF:
//!    - Pass 1 (`gi_direct_pass`): 128 Fibonacci-sphere rays + 48 relocated cosine-hemisphere
//!      rays per voxel against the 2-level SAH BVH, direct lights + shadow rays + blurred HDRI
//!      sky + emissive, back-face invalid detection, into 6-lobe Valve Ambient Cube basis.
//!    - Pass 2 (`gi_dilate_pass`): GPU ping-pong 6-connected dilation filling invalid lobes
//!      inside walls/floors from valid neighbors.
//!    - Pass 3 (`gi_bounce_pass`): 2 extra diffuse bounces (3 total bounces) sampling the
//!      dilated previous-bounce 3D Ambient Cube volume at primary hits, followed by dilation.
//! 3. Reads back the compact 3D Ambient Cube grid asynchronously via `map_async()`
//!    (`wasm_bindgen_futures::spawn_local`) with zero `std::thread` usage.
//! 4. Applies baked diffuse GI to lit world meshes via `ExtendedMaterial<StandardMaterial, WebGiExtension>`
//!    bound as a fragment-only read-only `ShaderBuffer` (0 extra sampled textures or samplers,
//!    staying strictly within WebGPU's 16-texture limit) while suppressing only diffuse IBL
//!    (`EnvironmentMapLight.diffuse_map` -> 1x1x6 black cubemap) so 100% full-resolution HDRI
//!    specular reflections remain crisp (e.g. `DamagedHelmet` visor).

use bevy::prelude::*;
use bytemuck::{Pod, Zeroable};

#[cfg(target_arch = "wasm32")]
use std::borrow::Cow;
#[cfg(target_arch = "wasm32")]
use std::cell::RefCell;
#[cfg(target_arch = "wasm32")]
use std::collections::HashMap;
#[cfg(target_arch = "wasm32")]
use std::sync::Arc;

#[cfg(target_arch = "wasm32")]
use bevy::asset::{RenderAssetUsages, uuid_handle};
#[cfg(target_arch = "wasm32")]
use bevy::light::{EnvironmentMapLight, GeneratedEnvironmentMapLight};
#[cfg(target_arch = "wasm32")]
use bevy::pbr::{ExtendedMaterial, MaterialExtension, MaterialPlugin};
#[cfg(target_arch = "wasm32")]
use bevy::platform::time::Instant;
#[cfg(target_arch = "wasm32")]
use bevy::render::render_resource::{AsBindGroup, ShaderType};
#[cfg(target_arch = "wasm32")]
use bevy::render::storage::ShaderBuffer;
#[cfg(target_arch = "wasm32")]
use bevy::shader::ShaderRef;
#[cfg(target_arch = "wasm32")]
use crossbeam_channel::Sender;

#[cfg(target_arch = "wasm32")]
use crate::camera_control::MainViewportCamera;
#[cfg(target_arch = "wasm32")]
use crate::env_map::black_cubemap_image;
#[cfg(target_arch = "wasm32")]
use crate::remote_v2::{
    V2BvhNode, V2SharedGpuHandles, V2Tri, V2VisualMeta, is_gui_only_visibility,
    map_buffer_read_async,
};

// ============================================================================
// Constants & Shared GPU Data Layouts (strictly 16-byte aligned for WGSL)
// ============================================================================

/// Compute-pass stride per voxel: 6 Ambient Cube lobes (`xyz` radiance, `w` validity) +
/// 1 metadata vec4 (`x` = relocated lobe bitmask).
pub const GI_COMPUTE_STRIDE: usize = 7;

/// Runtime shader stride per voxel: 6 Ambient Cube lobes (`+X, -X, +Y, -Y, +Z, -Z`).
pub const GI_RUNTIME_STRIDE: usize = 6;

/// Target probe grid resolution on `wasm32` (fast GPU bake, smooth multi-bounce GI).
pub const WASM_TARGET_CELLS_ON_LONGEST_AXIS: f32 = 24.0;
pub const WASM_MAX_VOXELS: usize = 6_000;
pub const WASM_DIRECT_RAYS: u32 = 128;
pub const WASM_RELOCATED_RAYS: u32 = 48;
pub const WASM_BOUNCE_RAYS: u32 = 64;
pub const WASM_BOUNCE_RELOCATED_RAYS: u32 = 24;
pub const WASM_EXTRA_BOUNCES: u32 = 2; // 1 direct + 2 indirect = 3 total diffuse bounces

#[cfg(target_arch = "wasm32")]
const WASM_DIRECT_VOXELS_PER_FRAME: u32 = 1024;
#[cfg(target_arch = "wasm32")]
const WASM_BOUNCE_VOXELS_PER_FRAME: u32 = 1536;

/// Per-instance TLAS payload for WebGPU GI raytracing (144 bytes = 9 x vec4).
/// Embedding material reflectance directly in the instance keeps every compute pass
/// strictly at `<= 7` storage buffers (WebGPU core limit is 8).
#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct GiGpuInstance {
    pub inv_world: [[f32; 4]; 4],
    pub blas_node_offset: u32,
    pub blas_tri_offset: u32,
    pub two_sided: u32,
    pub _pad0: u32,
    pub diffuse: [f32; 3],
    pub _pad1: f32,
    pub f0: [f32; 3],
    pub _pad2: f32,
    pub albedo: [f32; 3],
    pub _pad3: f32,
    pub emissive: [f32; 3],
    pub _pad4: f32,
}

/// Active scene light packed for WebGPU GI shading (64 bytes = 4 x vec4).
#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct GiGpuLight {
    /// Directional: unit vector toward light. Point/Spot: world position.
    pub pos_or_dir: [f32; 3],
    /// 0 = Directional, 1 = Point, 2 = Spot.
    pub kind: u32,
    /// Directional: RGB illuminance (lux). Point/Spot: RGB luminous intensity (cd = lm / 4pi).
    pub color_power: [f32; 3],
    /// `1.0 / (range * range)` for punctual lights.
    pub inv_range_sq: f32,
    /// Unit spot cone forward direction (`-Z` in Bevy light space).
    pub spot_dir: [f32; 3],
    /// `1.0 / (cos_inner - cos_outer)`.
    pub spot_scale: f32,
    /// `-cos_outer * spot_scale`.
    pub spot_offset: f32,
    pub _p0: f32,
    pub _p1: f32,
    pub _p2: f32,
}

/// Uniform parameters shared by all three GI compute passes (80 bytes = 5 x vec4).
#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct GiGpuParams {
    pub grid_min: [f32; 3],
    pub sky_intensity: f32,
    pub cell: [f32; 3],
    pub tlas_node_count: u32,
    pub dims: [u32; 3],
    pub light_count: u32,
    pub sky_w: u32,
    pub sky_h: u32,
    pub voxel_start: u32,
    pub voxel_end: u32,
    pub direct_rays: u32,
    pub relocated_rays: u32,
    pub bounce_rays: u32,
    pub bounce_relocated_rays: u32,
}

/// Transform a local triangle normal `n_local = e1 x e2` into world space using `inv_world`
/// (column-major). Because `e1' x e2' = det(M) * M^{-T} (e1 x e2)` and mirrored transforms
/// flip triangle winding, `M^{-T} * n_local` always points along the true outward front normal
/// for both positive and negative determinant transforms.
#[inline]
pub fn transform_normal_world_cpu(inv_world: Mat4, n_local: Vec3) -> Vec3 {
    let cols = inv_world.to_cols_array_2d();
    Vec3::new(
        Vec3::new(cols[0][0], cols[0][1], cols[0][2]).dot(n_local),
        Vec3::new(cols[1][0], cols[1][1], cols[1][2]).dot(n_local),
        Vec3::new(cols[2][0], cols[2][1], cols[2][2]).dot(n_local),
    )
    .normalize_or(Vec3::Y)
}

/// CPU reference of Valve's 6-lobe trilinear Ambient Cube evaluation (exact mirror of
/// `sample_web_gi_volume` in `WEB_GI_MATERIAL_WESL` and `eval_ambient_cube` in `GI_BOUNCE_WGSL`).
pub fn eval_ambient_cube_packed(
    voxels: &[[f32; 4]],
    stride: usize,
    grid_min: Vec3,
    inv_cell: Vec3,
    dims: UVec3,
    world_pos: Vec3,
    normal: Vec3,
) -> Vec3 {
    if dims.x == 0 || dims.y == 0 || dims.z == 0 || voxels.is_empty() {
        return Vec3::ZERO;
    }
    let max_coord = dims.as_vec3() - Vec3::ONE;
    let g = ((world_pos - grid_min) * inv_cell - Vec3::splat(0.5)).clamp(Vec3::ZERO, max_coord);
    let i0f = g.floor();
    let f = g - i0f;
    let i0 = i0f.as_uvec3();
    let i1 = (i0 + UVec3::ONE).min(dims - UVec3::ONE);
    let nn = normal * normal;
    let lx = if normal.x >= 0.0 { 0usize } else { 1usize };
    let ly = if normal.y >= 0.0 { 2usize } else { 3usize };
    let lz = if normal.z >= 0.0 { 4usize } else { 5usize };

    let sample_at = |x: u32, y: u32, z: u32| -> Vec3 {
        let idx = ((z * dims.y + y) * dims.x + x) as usize * stride;
        let cx = Vec3::new(voxels[idx + lx][0], voxels[idx + lx][1], voxels[idx + lx][2]);
        let cy = Vec3::new(voxels[idx + ly][0], voxels[idx + ly][1], voxels[idx + ly][2]);
        let cz = Vec3::new(voxels[idx + lz][0], voxels[idx + lz][1], voxels[idx + lz][2]);
        cx * nn.x + cy * nn.y + cz * nn.z
    };

    let x00 = sample_at(i0.x, i0.y, i0.z).lerp(sample_at(i1.x, i0.y, i0.z), f.x);
    let x10 = sample_at(i0.x, i1.y, i0.z).lerp(sample_at(i1.x, i1.y, i0.z), f.x);
    let x01 = sample_at(i0.x, i0.y, i1.z).lerp(sample_at(i1.x, i0.y, i1.z), f.x);
    let x11 = sample_at(i0.x, i1.y, i1.z).lerp(sample_at(i1.x, i1.y, i1.z), f.x);
    x00.lerp(x10, f.y).lerp(x01.lerp(x11, f.y), f.z)
}

// ============================================================================
// Chrome Tint-Clean WGSL Compute Shaders (3 Separate Modules, <= 7 Storage Buffers)
// ============================================================================

#[cfg(target_arch = "wasm32")]
const GI_COMMON_WGSL: &str = r#"
const PI: f32 = 3.14159265359;
const TAU: f32 = 6.28318530718;
const GOLDEN_ANGLE: f32 = 2.39996323;
const SHADOW_BIAS: f32 = 0.002;
const RELOCATE_OFFSET: f32 = 0.03;
const MAX_REFLECTANCE: f32 = 0.97;
const BACKFACE_INVALID_FRACTION: f32 = 0.2;
const GI_STRIDE: u32 = 7u;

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

struct GiInstance {
    inv_world: mat4x4<f32>,
    blas_node_offset: u32,
    blas_tri_offset: u32,
    two_sided: u32,
    _pad0: u32,
    diffuse: vec3<f32>,
    _pad1: f32,
    f0: vec3<f32>,
    _pad2: f32,
    albedo: vec3<f32>,
    _pad3: f32,
    emissive: vec3<f32>,
    _pad4: f32,
};

struct GiParams {
    grid_min: vec3<f32>,
    sky_intensity: f32,
    cell: vec3<f32>,
    tlas_node_count: u32,
    dims: vec3<u32>,
    light_count: u32,
    sky_w: u32,
    sky_h: u32,
    voxel_start: u32,
    voxel_end: u32,
    direct_rays: u32,
    relocated_rays: u32,
    bounce_rays: u32,
    bounce_relocated_rays: u32,
};

@group(0) @binding(0) var<uniform> params: GiParams;
@group(0) @binding(1) var<storage, read> blas_nodes: array<BvhNode>;
@group(0) @binding(2) var<storage, read> blas_tris: array<Tri>;
@group(0) @binding(3) var<storage, read> tlas_nodes: array<BvhNode>;
@group(0) @binding(4) var<storage, read> tlas_instances: array<GiInstance>;

fn safe_inv_dir(d: vec3<f32>) -> vec3<f32> {
    let eps = 1e-12;
    let ix = select(1.0 / d.x, select(1e12, -1e12, d.x < 0.0), abs(d.x) < eps);
    let iy = select(1.0 / d.y, select(1e12, -1e12, d.y < 0.0), abs(d.y) < eps);
    let iz = select(1.0 / d.z, select(1e12, -1e12, d.z < 0.0), abs(d.z) < eps);
    return vec3<f32>(ix, iy, iz);
}

fn hit_aabb(orig: vec3<f32>, inv_dir: vec3<f32>, bmin: vec3<f32>, bmax: vec3<f32>, t_max: f32) -> f32 {
    let t0 = (bmin - orig) * inv_dir;
    let t1 = (bmax - orig) * inv_dir;
    let tmin = max(max(min(t0.x, t1.x), min(t0.y, t1.y)), max(min(t0.z, t1.z), 0.0));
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

fn trace_blas(orig: vec3<f32>, dir: vec3<f32>, node_off: u32, tri_off: u32, best_t_in: f32) -> BlasHit {
    let inv_dir = safe_inv_dir(dir);
    var res = BlasHit(best_t_in, vec3<f32>(0.0, 1.0, 0.0), 0u);
    var stack: array<u32, 32>;
    var sp: u32 = 1u;
    stack[0] = 0u;

    while (sp > 0u) {
        sp -= 1u;
        let idx = stack[sp];
        let node = blas_nodes[node_off + idx];
        if (hit_aabb(orig, inv_dir, node.bmin, node.bmax, res.t) >= res.t) {
            continue;
        }
        if (node.count > 0u) {
            let first = tri_off + node.left_or_first;
            for (var k: u32 = 0u; k < node.count; k += 1u) {
                let tri = blas_tris[first + k];
                let pvec = cross(dir, tri.e2);
                let det = dot(tri.e1, pvec);
                if (abs(det) < 1e-9) {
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
                if (t > 1e-4 && t < res.t) {
                    res.t = t;
                    res.normal_local = cross(tri.e1, tri.e2);
                    res.hit = 1u;
                }
            }
        } else {
            let left = node.left_or_first;
            let right = left + 1u;
            let dl = hit_aabb(orig, inv_dir, blas_nodes[node_off + left].bmin, blas_nodes[node_off + left].bmax, res.t);
            let dr = hit_aabb(orig, inv_dir, blas_nodes[node_off + right].bmin, blas_nodes[node_off + right].bmax, res.t);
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

fn trace_blas_any(orig: vec3<f32>, dir: vec3<f32>, node_off: u32, tri_off: u32, t_max: f32) -> bool {
    let inv_dir = safe_inv_dir(dir);
    var stack: array<u32, 32>;
    var sp: u32 = 1u;
    stack[0] = 0u;

    while (sp > 0u) {
        sp -= 1u;
        let idx = stack[sp];
        let node = blas_nodes[node_off + idx];
        if (hit_aabb(orig, inv_dir, node.bmin, node.bmax, t_max) >= t_max) {
            continue;
        }
        if (node.count > 0u) {
            let first = tri_off + node.left_or_first;
            for (var k: u32 = 0u; k < node.count; k += 1u) {
                let tri = blas_tris[first + k];
                let pvec = cross(dir, tri.e2);
                let det = dot(tri.e1, pvec);
                if (abs(det) < 1e-9) {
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
                if (t > 1e-4 && t < t_max) {
                    return true;
                }
            }
        } else {
            let left = node.left_or_first;
            let right = left + 1u;
            let dl = hit_aabb(orig, inv_dir, blas_nodes[node_off + left].bmin, blas_nodes[node_off + left].bmax, t_max);
            let dr = hit_aabb(orig, inv_dir, blas_nodes[node_off + right].bmin, blas_nodes[node_off + right].bmax, t_max);
            if (dl < t_max && sp < 32u) { stack[sp] = left; sp += 1u; }
            if (dr < t_max && sp < 32u) { stack[sp] = right; sp += 1u; }
        }
    }
    return false;
}

struct SceneHit {
    t: f32,
    normal: vec3<f32>,
    inst_idx: u32,
    hit: u32,
    front: u32,
};

fn transform_normal_world(inv_world: mat4x4<f32>, n_local: vec3<f32>) -> vec3<f32> {
    let nw = vec3<f32>(
        dot(inv_world[0].xyz, n_local),
        dot(inv_world[1].xyz, n_local),
        dot(inv_world[2].xyz, n_local),
    );
    let len = length(nw);
    if (len > 1e-12) {
        return nw / len;
    }
    return vec3<f32>(0.0, 1.0, 0.0);
}

fn trace_scene(orig: vec3<f32>, dir: vec3<f32>, t_max: f32) -> SceneHit {
    var res = SceneHit(t_max, vec3<f32>(0.0, 1.0, 0.0), 0u, 0u, 1u);
    if (params.tlas_node_count == 0u) {
        return res;
    }
    let inv_dir = safe_inv_dir(dir);
    var stack: array<u32, 32>;
    var sp: u32 = 1u;
    stack[0] = 0u;

    while (sp > 0u) {
        sp -= 1u;
        let idx = stack[sp];
        let node = tlas_nodes[idx];
        if (hit_aabb(orig, inv_dir, node.bmin, node.bmax, res.t) >= res.t) {
            continue;
        }
        if (node.count > 0u) {
            let first = node.left_or_first;
            for (var k: u32 = 0u; k < node.count; k += 1u) {
                let inst_idx = first + k;
                let inst = tlas_instances[inst_idx];
                let o_l = (inst.inv_world * vec4<f32>(orig, 1.0)).xyz;
                let d_l = (inst.inv_world * vec4<f32>(dir, 0.0)).xyz;
                let bh = trace_blas(o_l, d_l, inst.blas_node_offset, inst.blas_tri_offset, res.t);
                if (bh.hit != 0u && bh.t < res.t) {
                    res.t = bh.t;
                    let nw = transform_normal_world(inst.inv_world, bh.normal_local);
                    res.normal = nw;
                    res.inst_idx = inst_idx;
                    res.hit = 1u;
                    res.front = select(0u, 1u, dot(nw, dir) < 0.0);
                }
            }
        } else {
            let left = node.left_or_first;
            let right = left + 1u;
            let dl = hit_aabb(orig, inv_dir, tlas_nodes[left].bmin, tlas_nodes[left].bmax, res.t);
            let dr = hit_aabb(orig, inv_dir, tlas_nodes[right].bmin, tlas_nodes[right].bmax, res.t);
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

fn scene_occluded(orig: vec3<f32>, dir: vec3<f32>, t_max: f32) -> bool {
    if (params.tlas_node_count == 0u) {
        return false;
    }
    let inv_dir = safe_inv_dir(dir);
    var stack: array<u32, 32>;
    var sp: u32 = 1u;
    stack[0] = 0u;

    while (sp > 0u) {
        sp -= 1u;
        let idx = stack[sp];
        let node = tlas_nodes[idx];
        if (hit_aabb(orig, inv_dir, node.bmin, node.bmax, t_max) >= t_max) {
            continue;
        }
        if (node.count > 0u) {
            let first = node.left_or_first;
            for (var k: u32 = 0u; k < node.count; k += 1u) {
                let inst = tlas_instances[first + k];
                let o_l = (inst.inv_world * vec4<f32>(orig, 1.0)).xyz;
                let d_l = (inst.inv_world * vec4<f32>(dir, 0.0)).xyz;
                if (trace_blas_any(o_l, d_l, inst.blas_node_offset, inst.blas_tri_offset, t_max)) {
                    return true;
                }
            }
        } else {
            let left = node.left_or_first;
            let right = left + 1u;
            let dl = hit_aabb(orig, inv_dir, tlas_nodes[left].bmin, tlas_nodes[left].bmax, t_max);
            let dr = hit_aabb(orig, inv_dir, tlas_nodes[right].bmin, tlas_nodes[right].bmax, t_max);
            if (dl < t_max && sp < 32u) { stack[sp] = left; sp += 1u; }
            if (dr < t_max && sp < 32u) { stack[sp] = right; sp += 1u; }
        }
    }
    return false;
}

fn lobe_axis(lobe: u32) -> vec3<f32> {
    if (lobe == 0u) { return vec3<f32>(1.0, 0.0, 0.0); }
    if (lobe == 1u) { return vec3<f32>(-1.0, 0.0, 0.0); }
    if (lobe == 2u) { return vec3<f32>(0.0, 1.0, 0.0); }
    if (lobe == 3u) { return vec3<f32>(0.0, -1.0, 0.0); }
    if (lobe == 4u) { return vec3<f32>(0.0, 0.0, 1.0); }
    return vec3<f32>(0.0, 0.0, -1.0);
}

fn cell_for_lobe(lobe: u32) -> f32 {
    if (lobe < 2u) { return params.cell.x; }
    if (lobe < 4u) { return params.cell.y; }
    return params.cell.z;
}

fn fibonacci_sphere_dir(i: u32, n: u32) -> vec3<f32> {
    let y = 1.0 - 2.0 * (f32(i) + 0.5) / f32(n);
    let r = sqrt(max(0.0, 1.0 - y * y));
    let phi = GOLDEN_ANGLE * f32(i);
    return vec3<f32>(r * cos(phi), y, r * sin(phi));
}

fn cosine_hemisphere_lobe_dir(i: u32, n: u32, lobe: u32) -> vec3<f32> {
    let u = (f32(i) + 0.5) / f32(n);
    let r = sqrt(u);
    let phi = GOLDEN_ANGLE * f32(i);
    let lx = r * cos(phi);
    let ly = r * sin(phi);
    let lz = sqrt(max(0.0, 1.0 - u));
    if (lobe == 0u) { return vec3<f32>(lz, lx, ly); }
    if (lobe == 1u) { return vec3<f32>(-lz, lx, ly); }
    if (lobe == 2u) { return vec3<f32>(ly, lz, lx); }
    if (lobe == 3u) { return vec3<f32>(ly, -lz, lx); }
    if (lobe == 4u) { return vec3<f32>(lx, ly, lz); }
    return vec3<f32>(lx, ly, -lz);
}

struct RelocateResult {
    origin: vec3<f32>,
    relocated: u32,
};

fn relocate_lobe(center: vec3<f32>, lobe: u32) -> RelocateResult {
    let dir = lobe_axis(lobe);
    let reach = cell_for_lobe(lobe);

    var has_behind = false;
    var behind_off = 0.0;
    let h_back = trace_scene(center, -dir, reach);
    if (h_back.hit != 0u) {
        let inst = tlas_instances[h_back.inst_idx];
        let faces_center = (h_back.front != 0u) || (inst.two_sided != 0u);
        let aligned = abs(dot(h_back.normal, dir)) > 0.3;
        if (faces_center && aligned) {
            has_behind = true;
            behind_off = -max(h_back.t - RELOCATE_OFFSET, 0.0);
        }
    }

    var has_ahead = false;
    var ahead_off = 0.0;
    let h_fwd = trace_scene(center, dir, reach);
    if (h_fwd.hit != 0u) {
        let inst = tlas_instances[h_fwd.inst_idx];
        if (h_fwd.front == 0u || inst.two_sided != 0u) {
            has_ahead = true;
            ahead_off = h_fwd.t + RELOCATE_OFFSET;
        } else {
            let entered = h_fwd.t + 1e-3;
            if (entered < reach) {
                let h_exit = trace_scene(center + dir * entered, dir, reach - h_fwd.t);
                if (h_exit.hit != 0u && h_exit.front == 0u) {
                    has_ahead = true;
                    ahead_off = entered + h_exit.t + RELOCATE_OFFSET;
                }
            }
        }
    }

    if (has_behind && has_ahead) {
        let off = select(ahead_off, behind_off, -behind_off <= ahead_off);
        return RelocateResult(center + dir * off, 1u);
    }
    if (has_behind) {
        return RelocateResult(center + dir * behind_off, 1u);
    }
    if (has_ahead) {
        return RelocateResult(center + dir * ahead_off, 1u);
    }
    return RelocateResult(center, 0u);
}

fn voxel_center(v: u32) -> vec3<f32> {
    let nx = params.dims.x;
    let ny = params.dims.y;
    let x = v % nx;
    let y = (v / nx) % ny;
    let z = v / (nx * ny);
    return params.grid_min + (vec3<f32>(f32(x), f32(y), f32(z)) + vec3<f32>(0.5)) * params.cell;
}
"#;

#[cfg(target_arch = "wasm32")]
const GI_DIRECT_ENTRY_WGSL: &str = r#"
struct GiLight {
    pos_or_dir: vec3<f32>,
    kind: u32,
    color_power: vec3<f32>,
    inv_range_sq: f32,
    spot_dir: vec3<f32>,
    spot_scale: f32,
    spot_offset: f32,
    _p0: f32,
    _p1: f32,
    _p2: f32,
};

@group(0) @binding(5) var<storage, read> lights: array<GiLight>;
@group(0) @binding(6) var<storage, read> sky_equirect: array<vec4<f32>>;
@group(0) @binding(7) var<storage, read_write> out_cubes: array<vec4<f32>>;

fn sample_sky_bevy(d: vec3<f32>) -> vec3<f32> {
    if (params.sky_w == 0u || params.sky_h == 0u || params.sky_intensity <= 0.0) {
        return vec3<f32>(0.0);
    }
    // Bevy Y-up -> Gazebo Z-up: (x, -z, y)
    let g = vec3<f32>(d.x, -d.z, d.y);
    let raw_u = 0.5 - atan2(g.y, g.x) / TAU;
    let u = raw_u - floor(raw_u);
    let v = clamp(acos(clamp(g.z, -1.0, 1.0)) / PI, 0.0, 1.0);
    let wf = f32(params.sky_w);
    let hf = f32(params.sky_h);
    let fx = u * wf - 0.5;
    let fy = clamp(v * hf - 0.5, 0.0, hf - 1.0);
    let x0f = floor(fx);
    let y0f = min(floor(fy), max(hf - 2.0, 0.0));
    let dx = fx - x0f;
    let dy = fy - y0f;
    let wi = i32(params.sky_w);
    let xa = u32(((i32(x0f) % wi) + wi) % wi);
    let xb = (xa + 1u) % params.sky_w;
    let ya = u32(max(y0f, 0.0));
    let yb = min(ya + 1u, params.sky_h - 1u);

    let c00 = sky_equirect[ya * params.sky_w + xa].xyz;
    let c10 = sky_equirect[ya * params.sky_w + xb].xyz;
    let c01 = sky_equirect[yb * params.sky_w + xa].xyz;
    let c11 = sky_equirect[yb * params.sky_w + xb].xyz;
    let top = mix(c00, c10, dx);
    let bot = mix(c01, c11, dx);
    return max(mix(top, bot, dy), vec3<f32>(0.0)) * params.sky_intensity;
}

fn reflectance_at(inst: GiInstance, cos_inc: f32) -> vec3<f32> {
    let one_m = 1.0 - clamp(cos_inc, 0.0, 1.0);
    let g2 = one_m * one_m;
    let grazing = g2 * g2 * one_m;
    let fresnel = inst.f0 + (vec3<f32>(1.0) - inst.f0) * grazing;
    return clamp(fresnel + (vec3<f32>(1.0) - fresnel) * inst.diffuse, vec3<f32>(0.0), vec3<f32>(MAX_REFLECTANCE));
}

fn direct_radiance(pos: vec3<f32>, n: vec3<f32>, inst: GiInstance) -> vec3<f32> {
    let origin = pos + n * SHADOW_BIAS;
    var total = vec3<f32>(0.0);
    for (var li: u32 = 0u; li < params.light_count; li += 1u) {
        let light = lights[li];
        if (light.kind == 0u) {
            let ndl = dot(n, light.pos_or_dir);
            if (ndl > 0.0 && !scene_occluded(origin, light.pos_or_dir, 1e30)) {
                total += light.color_power * ndl * reflectance_at(inst, ndl);
            }
        } else {
            let to_l = light.pos_or_dir - pos;
            let dist_sq = dot(to_l, to_l);
            if (dist_sq < 1e-8) {
                continue;
            }
            let dist = sqrt(dist_sq);
            let ldir = to_l / dist;
            let ndl = dot(n, ldir);
            if (ndl <= 0.0) {
                continue;
            }
            let factor = dist_sq * light.inv_range_sq;
            let smooth_w = clamp(1.0 - factor * factor, 0.0, 1.0);
            var atten = (smooth_w * smooth_w) / max(dist_sq, 1e-4);
            if (light.kind == 2u) {
                let cone = clamp(dot(light.spot_dir, -ldir) * light.spot_scale + light.spot_offset, 0.0, 1.0);
                atten *= cone * cone;
            }
            if (atten <= 0.0) {
                continue;
            }
            let t_occ = max(dist - 2.0 * SHADOW_BIAS, 1e-4);
            if (!scene_occluded(origin, ldir, t_occ)) {
                total += light.color_power * (atten * ndl) * reflectance_at(inst, ndl);
            }
        }
    }
    return total / PI + inst.emissive;
}

@compute @workgroup_size(64, 1, 1)
fn gi_direct_pass(@builtin(global_invocation_id) gid: vec3<u32>) {
    let v = params.voxel_start + gid.x;
    if (v >= params.voxel_end) {
        return;
    }
    let center = voxel_center(v);

    var cube: array<vec3<f32>, 6>;
    var valid: array<u32, 6>;
    var origins: array<vec3<f32>, 6>;
    var relocated_mask: u32 = 0u;

    for (var l: u32 = 0u; l < 6u; l += 1u) {
        cube[l] = vec3<f32>(0.0);
        valid[l] = 1u;
        let rr = relocate_lobe(center, l);
        origins[l] = rr.origin;
        if (rr.relocated != 0u) {
            relocated_mask |= (1u << l);
        }
    }

    if (relocated_mask != 63u) {
        let w = 4.0 / f32(params.direct_rays);
        var backfaces: u32 = 0u;
        for (var ri: u32 = 0u; ri < params.direct_rays; ri += 1u) {
            let d = fibonacci_sphere_dir(ri, params.direct_rays);
            let h = trace_scene(center, d, 1e30);
            var rad = vec3<f32>(0.0);
            var skip_ray = false;
            if (h.hit == 0u) {
                rad = sample_sky_bevy(d);
            } else {
                let inst = tlas_instances[h.inst_idx];
                if (h.front == 0u && inst.two_sided == 0u) {
                    backfaces += 1u;
                    skip_ray = true;
                } else {
                    let n = select(-h.normal, h.normal, h.front != 0u);
                    let pos = center + d * h.t;
                    rad = direct_radiance(pos, n, inst);
                }
            }
            if (!skip_ray) {
                let lx = select(1u, 0u, d.x > 0.0);
                if ((relocated_mask & (1u << lx)) == 0u) { cube[lx] += rad * (abs(d.x) * w); }
                let ly = select(3u, 2u, d.y > 0.0);
                if ((relocated_mask & (1u << ly)) == 0u) { cube[ly] += rad * (abs(d.y) * w); }
                let lz = select(5u, 4u, d.z > 0.0);
                if ((relocated_mask & (1u << lz)) == 0u) { cube[lz] += rad * (abs(d.z) * w); }
            }
        }
        if (f32(backfaces) > BACKFACE_INVALID_FRACTION * f32(params.direct_rays)) {
            for (var l: u32 = 0u; l < 6u; l += 1u) {
                if ((relocated_mask & (1u << l)) == 0u) {
                    valid[l] = 0u;
                }
            }
        }
    }

    let hemi_w = 1.0 / f32(params.relocated_rays);
    for (var l: u32 = 0u; l < 6u; l += 1u) {
        if ((relocated_mask & (1u << l)) == 0u) {
            continue;
        }
        let orig = origins[l];
        var backfaces: u32 = 0u;
        for (var ri: u32 = 0u; ri < params.relocated_rays; ri += 1u) {
            let d = cosine_hemisphere_lobe_dir(ri, params.relocated_rays, l);
            let h = trace_scene(orig, d, 1e30);
            if (h.hit == 0u) {
                cube[l] += sample_sky_bevy(d) * hemi_w;
            } else {
                let inst = tlas_instances[h.inst_idx];
                if (h.front == 0u && inst.two_sided == 0u) {
                    backfaces += 1u;
                } else {
                    let n = select(-h.normal, h.normal, h.front != 0u);
                    let pos = orig + d * h.t;
                    cube[l] += direct_radiance(pos, n, inst) * hemi_w;
                }
            }
        }
        if (f32(backfaces) > BACKFACE_INVALID_FRACTION * f32(params.relocated_rays)) {
            valid[l] = 0u;
        }
    }

    let base = v * GI_STRIDE;
    for (var l: u32 = 0u; l < 6u; l += 1u) {
        if (valid[l] != 0u) {
            out_cubes[base + l] = vec4<f32>(cube[l], 1.0);
        } else {
            out_cubes[base + l] = vec4<f32>(0.0, 0.0, 0.0, 0.0);
        }
    }
    out_cubes[base + 6u] = vec4<f32>(f32(relocated_mask), 0.0, 0.0, 0.0);
}
"#;

#[cfg(target_arch = "wasm32")]
const GI_DILATE_WGSL: &str = r#"
const GI_STRIDE: u32 = 7u;

struct GiParams {
    grid_min: vec3<f32>,
    sky_intensity: f32,
    cell: vec3<f32>,
    tlas_node_count: u32,
    dims: vec3<u32>,
    light_count: u32,
    sky_w: u32,
    sky_h: u32,
    voxel_start: u32,
    voxel_end: u32,
    direct_rays: u32,
    relocated_rays: u32,
    bounce_rays: u32,
    bounce_relocated_rays: u32,
};

@group(0) @binding(0) var<uniform> params: GiParams;
@group(0) @binding(1) var<storage, read> src_cubes: array<vec4<f32>>;
@group(0) @binding(2) var<storage, read_write> dst_cubes: array<vec4<f32>>;

fn voxel_idx(x: i32, y: i32, z: i32) -> u32 {
    return (u32(z) * params.dims.y + u32(y)) * params.dims.x + u32(x);
}

@compute @workgroup_size(64, 1, 1)
fn gi_dilate_pass(@builtin(global_invocation_id) gid: vec3<u32>) {
    let total = params.dims.x * params.dims.y * params.dims.z;
    let v = gid.x;
    if (v >= total) {
        return;
    }
    let nx = i32(params.dims.x);
    let ny = i32(params.dims.y);
    let nz = i32(params.dims.z);
    let x = i32(v % params.dims.x);
    let y = i32((v / params.dims.x) % params.dims.y);
    let z = i32(v / (params.dims.x * params.dims.y));
    let base = v * GI_STRIDE;

    for (var l: u32 = 0u; l < 6u; l += 1u) {
        let cur = src_cubes[base + l];
        if (cur.w > 0.5) {
            dst_cubes[base + l] = cur;
            continue;
        }
        var sum = vec3<f32>(0.0);
        var cnt = 0.0;
        if (x > 0) {
            let nb = src_cubes[voxel_idx(x - 1, y, z) * GI_STRIDE + l];
            if (nb.w > 0.5) { sum += nb.xyz; cnt += 1.0; }
        }
        if (x + 1 < nx) {
            let nb = src_cubes[voxel_idx(x + 1, y, z) * GI_STRIDE + l];
            if (nb.w > 0.5) { sum += nb.xyz; cnt += 1.0; }
        }
        if (y > 0) {
            let nb = src_cubes[voxel_idx(x, y - 1, z) * GI_STRIDE + l];
            if (nb.w > 0.5) { sum += nb.xyz; cnt += 1.0; }
        }
        if (y + 1 < ny) {
            let nb = src_cubes[voxel_idx(x, y + 1, z) * GI_STRIDE + l];
            if (nb.w > 0.5) { sum += nb.xyz; cnt += 1.0; }
        }
        if (z > 0) {
            let nb = src_cubes[voxel_idx(x, y, z - 1) * GI_STRIDE + l];
            if (nb.w > 0.5) { sum += nb.xyz; cnt += 1.0; }
        }
        if (z + 1 < nz) {
            let nb = src_cubes[voxel_idx(x, y, z + 1) * GI_STRIDE + l];
            if (nb.w > 0.5) { sum += nb.xyz; cnt += 1.0; }
        }
        if (cnt > 0.0) {
            dst_cubes[base + l] = vec4<f32>(sum / cnt, 1.0);
        } else {
            dst_cubes[base + l] = vec4<f32>(0.0, 0.0, 0.0, 0.0);
        }
    }
    dst_cubes[base + 6u] = src_cubes[base + 6u];
}
"#;

#[cfg(target_arch = "wasm32")]
const GI_BOUNCE_ENTRY_WGSL: &str = r#"
@group(0) @binding(5) var<storage, read> direct_cubes: array<vec4<f32>>;
@group(0) @binding(6) var<storage, read> prev_cubes: array<vec4<f32>>;
@group(0) @binding(7) var<storage, read_write> next_cubes: array<vec4<f32>>;

fn sample_prev_lobe(x: u32, y: u32, z: u32, lx: u32, ly: u32, lz: u32, nn: vec3<f32>) -> vec3<f32> {
    let base = ((z * params.dims.y + y) * params.dims.x + x) * GI_STRIDE;
    return prev_cubes[base + lx].xyz * nn.x
        + prev_cubes[base + ly].xyz * nn.y
        + prev_cubes[base + lz].xyz * nn.z;
}

fn eval_prev_ambient_cube(p: vec3<f32>, n: vec3<f32>) -> vec3<f32> {
    let dims_f = vec3<f32>(f32(params.dims.x), f32(params.dims.y), f32(params.dims.z));
    let max_c = dims_f - vec3<f32>(1.0);
    let g = clamp((p - params.grid_min) / params.cell - vec3<f32>(0.5), vec3<f32>(0.0), max_c);
    let i0f = floor(g);
    let f = g - i0f;
    let i0 = vec3<u32>(u32(i0f.x), u32(i0f.y), u32(i0f.z));
    let i1 = min(i0 + vec3<u32>(1u), params.dims - vec3<u32>(1u));
    let nn = n * n;
    let lx = select(1u, 0u, n.x >= 0.0);
    let ly = select(3u, 2u, n.y >= 0.0);
    let lz = select(5u, 4u, n.z >= 0.0);

    let x00 = mix(sample_prev_lobe(i0.x, i0.y, i0.z, lx, ly, lz, nn), sample_prev_lobe(i1.x, i0.y, i0.z, lx, ly, lz, nn), f.x);
    let x10 = mix(sample_prev_lobe(i0.x, i1.y, i0.z, lx, ly, lz, nn), sample_prev_lobe(i1.x, i1.y, i0.z, lx, ly, lz, nn), f.x);
    let x01 = mix(sample_prev_lobe(i0.x, i0.y, i1.z, lx, ly, lz, nn), sample_prev_lobe(i1.x, i0.y, i1.z, lx, ly, lz, nn), f.x);
    let x11 = mix(sample_prev_lobe(i0.x, i1.y, i1.z, lx, ly, lz, nn), sample_prev_lobe(i1.x, i1.y, i1.z, lx, ly, lz, nn), f.x);
    return mix(mix(x00, x10, f.y), mix(x01, x11, f.y), f.z);
}

@compute @workgroup_size(64, 1, 1)
fn gi_bounce_pass(@builtin(global_invocation_id) gid: vec3<u32>) {
    let v = params.voxel_start + gid.x;
    if (v >= params.voxel_end) {
        return;
    }
    let base = v * GI_STRIDE;
    let center = voxel_center(v);

    var cube: array<vec3<f32>, 6>;
    var valid: array<f32, 6>;
    var any_valid = false;
    for (var l: u32 = 0u; l < 6u; l += 1u) {
        let dc = direct_cubes[base + l];
        cube[l] = dc.xyz;
        valid[l] = dc.w;
        if (dc.w > 0.5) {
            any_valid = true;
        }
    }
    let cube_meta = direct_cubes[base + 6u];
    if (!any_valid) {
        for (var l: u32 = 0u; l < 6u; l += 1u) {
            next_cubes[base + l] = vec4<f32>(0.0, 0.0, 0.0, 0.0);
        }
        next_cubes[base + 6u] = cube_meta;
        return;
    }

    var origins: array<vec3<f32>, 6>;
    var relocated_mask: u32 = 0u;
    for (var l: u32 = 0u; l < 6u; l += 1u) {
        let rr = relocate_lobe(center, l);
        origins[l] = rr.origin;
        if (rr.relocated != 0u) {
            relocated_mask |= (1u << l);
        }
    }

    if (relocated_mask != 63u) {
        let w = 4.0 / f32(params.bounce_rays);
        for (var ri: u32 = 0u; ri < params.bounce_rays; ri += 1u) {
            let d = fibonacci_sphere_dir(ri, params.bounce_rays);
            let h = trace_scene(center, d, 1e30);
            if (h.hit == 0u) {
                continue;
            }
            let inst = tlas_instances[h.inst_idx];
            if (h.front == 0u && inst.two_sided == 0u) {
                continue;
            }
            let n = select(-h.normal, h.normal, h.front != 0u);
            let pos = center + d * h.t;
            let bounced = inst.albedo * eval_prev_ambient_cube(pos, n);
            let lx = select(1u, 0u, d.x > 0.0);
            if ((relocated_mask & (1u << lx)) == 0u) { cube[lx] += bounced * (abs(d.x) * w); }
            let ly = select(3u, 2u, d.y > 0.0);
            if ((relocated_mask & (1u << ly)) == 0u) { cube[ly] += bounced * (abs(d.y) * w); }
            let lz = select(5u, 4u, d.z > 0.0);
            if ((relocated_mask & (1u << lz)) == 0u) { cube[lz] += bounced * (abs(d.z) * w); }
        }
    }

    let hemi_w = 1.0 / f32(params.bounce_relocated_rays);
    for (var l: u32 = 0u; l < 6u; l += 1u) {
        if ((relocated_mask & (1u << l)) == 0u || valid[l] <= 0.5) {
            continue;
        }
        let orig = origins[l];
        for (var ri: u32 = 0u; ri < params.bounce_relocated_rays; ri += 1u) {
            let d = cosine_hemisphere_lobe_dir(ri, params.bounce_relocated_rays, l);
            let h = trace_scene(orig, d, 1e30);
            if (h.hit == 0u) {
                continue;
            }
            let inst = tlas_instances[h.inst_idx];
            if (h.front == 0u && inst.two_sided == 0u) {
                continue;
            }
            let n = select(-h.normal, h.normal, h.front != 0u);
            let pos = orig + d * h.t;
            cube[l] += inst.albedo * eval_prev_ambient_cube(pos, n) * hemi_w;
        }
    }

    for (var l: u32 = 0u; l < 6u; l += 1u) {
        if (valid[l] > 0.5) {
            next_cubes[base + l] = vec4<f32>(cube[l], 1.0);
        } else {
            next_cubes[base + l] = vec4<f32>(0.0, 0.0, 0.0, 0.0);
        }
    }
    next_cubes[base + 6u] = cube_meta;
}
"#;

// ============================================================================
// WebGPU Compute Pipeline Cache & Multi-Frame Chunked Bake Job (wasm32)
// ============================================================================

#[cfg(target_arch = "wasm32")]
struct WasmGiGpuPipelines {
    direct_layout: wgpu::BindGroupLayout,
    direct_pipeline: wgpu::ComputePipeline,
    dilate_layout: wgpu::BindGroupLayout,
    dilate_pipeline: wgpu::ComputePipeline,
    bounce_layout: wgpu::BindGroupLayout,
    bounce_pipeline: wgpu::ComputePipeline,
    blas_nodes_buf: Option<wgpu::Buffer>,
    blas_tris_buf: Option<wgpu::Buffer>,
    blas_version: u64,
}

#[cfg(target_arch = "wasm32")]
impl WasmGiGpuPipelines {
    fn new(dev: &wgpu::Device) -> Self {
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
        let rw_storage = |binding| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Storage { read_only: false },
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        };
        let uniform_entry = wgpu::BindGroupLayoutEntry {
            binding: 0,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Uniform,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        };

        let direct_src = format!("{GI_COMMON_WGSL}\n{GI_DIRECT_ENTRY_WGSL}");
        let direct_mod = dev.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("gz_web_gi_direct_shader"),
            source: wgpu::ShaderSource::Wgsl(Cow::Owned(direct_src)),
        });
        let direct_layout = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("gz_web_gi_direct_bgl"),
            entries: &[
                uniform_entry,
                ro_storage(1),
                ro_storage(2),
                ro_storage(3),
                ro_storage(4),
                ro_storage(5),
                ro_storage(6),
                rw_storage(7),
            ],
        });
        let direct_pl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("gz_web_gi_direct_pl"),
            bind_group_layouts: &[Some(&direct_layout)],
            immediate_size: 0,
        });
        let direct_pipeline = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("gz_web_gi_direct_pipe"),
            layout: Some(&direct_pl),
            module: &direct_mod,
            entry_point: Some("gi_direct_pass"),
            compilation_options: Default::default(),
            cache: None,
        });

        let dilate_mod = dev.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("gz_web_gi_dilate_shader"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(GI_DILATE_WGSL)),
        });
        let dilate_layout = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("gz_web_gi_dilate_bgl"),
            entries: &[uniform_entry, ro_storage(1), rw_storage(2)],
        });
        let dilate_pl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("gz_web_gi_dilate_pl"),
            bind_group_layouts: &[Some(&dilate_layout)],
            immediate_size: 0,
        });
        let dilate_pipeline = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("gz_web_gi_dilate_pipe"),
            layout: Some(&dilate_pl),
            module: &dilate_mod,
            entry_point: Some("gi_dilate_pass"),
            compilation_options: Default::default(),
            cache: None,
        });

        let bounce_src = format!("{GI_COMMON_WGSL}\n{GI_BOUNCE_ENTRY_WGSL}");
        let bounce_mod = dev.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("gz_web_gi_bounce_shader"),
            source: wgpu::ShaderSource::Wgsl(Cow::Owned(bounce_src)),
        });
        let bounce_layout = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("gz_web_gi_bounce_bgl"),
            entries: &[
                uniform_entry,
                ro_storage(1),
                ro_storage(2),
                ro_storage(3),
                ro_storage(4),
                ro_storage(5),
                ro_storage(6),
                rw_storage(7),
            ],
        });
        let bounce_pl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("gz_web_gi_bounce_pl"),
            bind_group_layouts: &[Some(&bounce_layout)],
            immediate_size: 0,
        });
        let bounce_pipeline = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("gz_web_gi_bounce_pipe"),
            layout: Some(&bounce_pl),
            module: &bounce_mod,
            entry_point: Some("gi_bounce_pass"),
            compilation_options: Default::default(),
            cache: None,
        });

        Self {
            direct_layout,
            direct_pipeline,
            dilate_layout,
            dilate_pipeline,
            bounce_layout,
            bounce_pipeline,
            blas_nodes_buf: None,
            blas_tris_buf: None,
            blas_version: 0,
        }
    }

    fn upload_blas_if_needed(
        &mut self,
        dev: &wgpu::Device,
        queue: &wgpu::Queue,
        blas_version: u64,
        blas_nodes: &[V2BvhNode],
        blas_tris: &[V2Tri],
    ) -> bool {
        if self.blas_nodes_buf.is_some() && self.blas_version == blas_version {
            return true;
        }
        let limits = dev.limits();
        let max_bind = (limits.max_storage_buffer_binding_size as u64).min(limits.max_buffer_size);
        let dummy_node = [V2BvhNode::zeroed()];
        let nbytes = if blas_nodes.is_empty() {
            bytemuck::cast_slice(&dummy_node)
        } else {
            bytemuck::cast_slice(blas_nodes)
        };
        let dummy_tri = [V2Tri::zeroed()];
        let tbytes = if blas_tris.is_empty() {
            bytemuck::cast_slice(&dummy_tri)
        } else {
            bytemuck::cast_slice(blas_tris)
        };
        let n_size = nbytes.len().max(32) as u64;
        let t_size = tbytes.len().max(48) as u64;
        if n_size > max_bind || t_size > max_bind {
            warn!(
                "[bevy-v2-gi] BLAS buffers ({} B nodes, {} B tris) exceed WebGPU storage limit ({} B)",
                n_size, t_size, max_bind
            );
            return false;
        }
        let nb = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_web_gi_blas_nodes"),
            size: n_size,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&nb, 0, nbytes);
        let tb = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_web_gi_blas_tris"),
            size: t_size,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&tb, 0, tbytes);
        self.blas_nodes_buf = Some(nb);
        self.blas_tris_buf = Some(tb);
        self.blas_version = blas_version;
        true
    }
}

#[cfg(target_arch = "wasm32")]
thread_local! {
    static WASM_GI_GPU: RefCell<Option<WasmGiGpuPipelines>> = const { RefCell::new(None) };
}

/// Completed WebGPU compute GI bake payload delivered asynchronously via channel.
#[cfg(target_arch = "wasm32")]
pub struct WasmGiBakeResult {
    pub signature: u64,
    pub dims: UVec3,
    pub grid_min: Vec3,
    pub cell: Vec3,
    pub cell_size: f32,
    /// Packed `dims.x * dims.y * dims.z * 6` Ambient Cube lobes (`[r, g, b, 1.0]`).
    pub voxels: Vec<[f32; 4]>,
    pub elapsed_ms: f32,
    pub summary: String,
}

#[cfg(target_arch = "wasm32")]
pub struct WasmGiBakeInput {
    pub signature: u64,
    pub blas_version: u64,
    pub blas_nodes: Arc<Vec<V2BvhNode>>,
    pub blas_tris: Arc<Vec<V2Tri>>,
    pub tlas_nodes: Vec<V2BvhNode>,
    pub tlas_instances: Vec<GiGpuInstance>,
    pub lights: Vec<GiGpuLight>,
    pub sky_w: u32,
    pub sky_h: u32,
    pub sky_pixels: Vec<[f32; 4]>,
    pub sky_intensity: f32,
    pub grid_min: Vec3,
    pub cell: Vec3,
    pub dims: UVec3,
}

#[cfg(target_arch = "wasm32")]
#[derive(Clone, Copy, PartialEq, Eq)]
enum WasmGiStage {
    Direct { next_voxel: u32 },
    DilateDirect,
    Bounce { bounce_idx: u32, next_voxel: u32 },
    DilateBounce { bounce_idx: u32 },
    ReadbackSubmitted,
}

/// Non-blocking multi-frame WebGPU compute GI job driven one chunk per frame from
/// `gi_bake_system` so the browser maintains 60 FPS throughout baking.
#[cfg(target_arch = "wasm32")]
pub struct WasmGpuGiBakeJob {
    pub signature: u64,
    started: Instant,
    dims: UVec3,
    grid_min: Vec3,
    cell: Vec3,
    total_voxels: u32,
    base_params: GiGpuParams,
    instance_count: usize,
    light_count: usize,
    params_buf: wgpu::Buffer,
    tlas_nodes_buf: wgpu::Buffer,
    tlas_inst_buf: wgpu::Buffer,
    lights_buf: wgpu::Buffer,
    sky_buf: wgpu::Buffer,
    cubes_direct: wgpu::Buffer,
    cubes_a: wgpu::Buffer,
    cubes_b: wgpu::Buffer,
    /// `true` when the latest dilated grid resides in `cubes_a`, `false` when in `cubes_b`.
    dilated_in_a: bool,
    stage: WasmGiStage,
    reply_tx: Option<Sender<WasmGiBakeResult>>,
}

#[cfg(target_arch = "wasm32")]
impl WasmGpuGiBakeJob {
    pub fn start(
        input: WasmGiBakeInput,
        gpu_handles: &V2SharedGpuHandles,
        reply_tx: Sender<WasmGiBakeResult>,
    ) -> Option<Self> {
        let (render_dev, render_queue) = gpu_handles.0.get()?;
        let dev = render_dev.wgpu_device();
        let queue: &wgpu::Queue = render_queue;
        let total_voxels = input.dims.x * input.dims.y * input.dims.z;
        if total_voxels == 0 || input.tlas_nodes.is_empty() || input.tlas_instances.is_empty() {
            return None;
        }

        let blas_ok = WASM_GI_GPU.with(|cell| {
            let mut slot = cell.borrow_mut();
            let pipe = slot.get_or_insert_with(|| WasmGiGpuPipelines::new(dev));
            pipe.upload_blas_if_needed(
                dev,
                queue,
                input.blas_version,
                &input.blas_nodes,
                &input.blas_tris,
            )
        });
        if !blas_ok {
            return None;
        }

        let base_params = GiGpuParams {
            grid_min: input.grid_min.to_array(),
            sky_intensity: input.sky_intensity,
            cell: input.cell.to_array(),
            tlas_node_count: input.tlas_nodes.len() as u32,
            dims: input.dims.to_array(),
            light_count: input.lights.len() as u32,
            sky_w: input.sky_w,
            sky_h: input.sky_h,
            voxel_start: 0,
            voxel_end: total_voxels,
            direct_rays: WASM_DIRECT_RAYS,
            relocated_rays: WASM_RELOCATED_RAYS,
            bounce_rays: WASM_BOUNCE_RAYS,
            bounce_relocated_rays: WASM_BOUNCE_RELOCATED_RAYS,
        };

        let params_buf = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_web_gi_params"),
            size: std::mem::size_of::<GiGpuParams>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&params_buf, 0, bytemuck::bytes_of(&base_params));

        let tn_bytes = bytemuck::cast_slice(&input.tlas_nodes);
        let tlas_nodes_buf = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_web_gi_tlas_nodes"),
            size: (tn_bytes.len().max(32)) as u64,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&tlas_nodes_buf, 0, tn_bytes);

        let ti_bytes = bytemuck::cast_slice(&input.tlas_instances);
        let tlas_inst_buf = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_web_gi_tlas_insts"),
            size: (ti_bytes.len().max(144)) as u64,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&tlas_inst_buf, 0, ti_bytes);

        let dummy_light = [GiGpuLight::zeroed()];
        let l_bytes = if input.lights.is_empty() {
            bytemuck::cast_slice(&dummy_light)
        } else {
            bytemuck::cast_slice(&input.lights)
        };
        let lights_buf = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_web_gi_lights"),
            size: (l_bytes.len().max(64)) as u64,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&lights_buf, 0, l_bytes);

        let dummy_sky = [[0.0f32; 4]];
        let s_bytes = if input.sky_pixels.is_empty() {
            bytemuck::cast_slice(&dummy_sky)
        } else {
            bytemuck::cast_slice(&input.sky_pixels)
        };
        let sky_buf = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_web_gi_sky"),
            size: (s_bytes.len().max(16)) as u64,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&sky_buf, 0, s_bytes);

        let cube_bytes = (total_voxels as u64) * (GI_COMPUTE_STRIDE as u64) * 16;
        let cube_usage =
            wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC | wgpu::BufferUsages::COPY_DST;
        let cubes_direct = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_web_gi_cubes_direct"),
            size: cube_bytes.max(112),
            usage: cube_usage,
            mapped_at_creation: false,
        });
        let cubes_a = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_web_gi_cubes_a"),
            size: cube_bytes.max(112),
            usage: cube_usage,
            mapped_at_creation: false,
        });
        let cubes_b = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_web_gi_cubes_b"),
            size: cube_bytes.max(112),
            usage: cube_usage,
            mapped_at_creation: false,
        });

        Some(Self {
            signature: input.signature,
            started: Instant::now(),
            dims: input.dims,
            grid_min: input.grid_min,
            cell: input.cell,
            total_voxels,
            base_params,
            instance_count: input.tlas_instances.len(),
            light_count: input.lights.len(),
            params_buf,
            tlas_nodes_buf,
            tlas_inst_buf,
            lights_buf,
            sky_buf,
            cubes_direct,
            cubes_a,
            cubes_b,
            dilated_in_a: true,
            stage: WasmGiStage::Direct { next_voxel: 0 },
            reply_tx: Some(reply_tx),
        })
    }

    pub fn is_readback_submitted(&self) -> bool {
        self.stage == WasmGiStage::ReadbackSubmitted
    }

    /// Execute one non-blocking chunk of the WebGPU compute GI pipeline.
    pub fn step(&mut self, gpu_handles: &V2SharedGpuHandles) {
        if self.stage == WasmGiStage::ReadbackSubmitted {
            return;
        }
        let Some((render_dev, render_queue)) = gpu_handles.0.get() else {
            return;
        };
        let dev = render_dev.wgpu_device();
        let queue: &wgpu::Queue = render_queue;

        WASM_GI_GPU.with(|cell| {
            let slot = cell.borrow();
            let Some(pipe) = slot.as_ref() else {
                return;
            };
            let (Some(blas_nodes_buf), Some(blas_tris_buf)) =
                (pipe.blas_nodes_buf.as_ref(), pipe.blas_tris_buf.as_ref())
            else {
                return;
            };

            match self.stage {
                WasmGiStage::Direct { next_voxel } => {
                    let end = (next_voxel + WASM_DIRECT_VOXELS_PER_FRAME).min(self.total_voxels);
                    let mut p = self.base_params;
                    p.voxel_start = next_voxel;
                    p.voxel_end = end;
                    queue.write_buffer(&self.params_buf, 0, bytemuck::bytes_of(&p));

                    let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
                        label: Some("gz_web_gi_direct_bg"),
                        layout: &pipe.direct_layout,
                        entries: &[
                            wgpu::BindGroupEntry {
                                binding: 0,
                                resource: self.params_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 1,
                                resource: blas_nodes_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 2,
                                resource: blas_tris_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 3,
                                resource: self.tlas_nodes_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 4,
                                resource: self.tlas_inst_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 5,
                                resource: self.lights_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 6,
                                resource: self.sky_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 7,
                                resource: self.cubes_direct.as_entire_binding(),
                            },
                        ],
                    });
                    let mut enc = dev.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                        label: Some("gz_web_gi_direct_enc"),
                    });
                    {
                        let mut cpass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
                            label: Some("gz_web_gi_direct_pass"),
                            timestamp_writes: None,
                        });
                        cpass.set_pipeline(&pipe.direct_pipeline);
                        cpass.set_bind_group(0, &bg, &[]);
                        cpass.dispatch_workgroups((end - next_voxel).div_ceil(64), 1, 1);
                    }
                    queue.submit(std::iter::once(enc.finish()));
                    if end >= self.total_voxels {
                        self.stage = WasmGiStage::DilateDirect;
                    } else {
                        self.stage = WasmGiStage::Direct { next_voxel: end };
                    }
                }
                WasmGiStage::DilateDirect => {
                    let cube_bytes = (self.total_voxels as u64) * (GI_COMPUTE_STRIDE as u64) * 16;
                    let iters = self.dims.max_element().clamp(2, 32);
                    let mut enc = dev.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                        label: Some("gz_web_gi_dilate_direct_enc"),
                    });
                    enc.copy_buffer_to_buffer(&self.cubes_direct, 0, &self.cubes_a, 0, cube_bytes);
                    self.dilated_in_a =
                        Self::encode_dilate_ping_pong(dev, pipe, &self.params_buf, &self.cubes_a, &self.cubes_b, true, iters, self.total_voxels, &mut enc);
                    queue.submit(std::iter::once(enc.finish()));
                    if WASM_EXTRA_BOUNCES > 0 {
                        self.stage = WasmGiStage::Bounce {
                            bounce_idx: 0,
                            next_voxel: 0,
                        };
                    } else {
                        self.submit_readback(dev, queue);
                    }
                }
                WasmGiStage::Bounce {
                    bounce_idx,
                    next_voxel,
                } => {
                    let end = (next_voxel + WASM_BOUNCE_VOXELS_PER_FRAME).min(self.total_voxels);
                    let mut p = self.base_params;
                    p.voxel_start = next_voxel;
                    p.voxel_end = end;
                    queue.write_buffer(&self.params_buf, 0, bytemuck::bytes_of(&p));

                    let (prev_buf, next_buf) = if self.dilated_in_a {
                        (&self.cubes_a, &self.cubes_b)
                    } else {
                        (&self.cubes_b, &self.cubes_a)
                    };
                    let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
                        label: Some("gz_web_gi_bounce_bg"),
                        layout: &pipe.bounce_layout,
                        entries: &[
                            wgpu::BindGroupEntry {
                                binding: 0,
                                resource: self.params_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 1,
                                resource: blas_nodes_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 2,
                                resource: blas_tris_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 3,
                                resource: self.tlas_nodes_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 4,
                                resource: self.tlas_inst_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 5,
                                resource: self.cubes_direct.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 6,
                                resource: prev_buf.as_entire_binding(),
                            },
                            wgpu::BindGroupEntry {
                                binding: 7,
                                resource: next_buf.as_entire_binding(),
                            },
                        ],
                    });
                    let mut enc = dev.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                        label: Some("gz_web_gi_bounce_enc"),
                    });
                    {
                        let mut cpass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
                            label: Some("gz_web_gi_bounce_pass"),
                            timestamp_writes: None,
                        });
                        cpass.set_pipeline(&pipe.bounce_pipeline);
                        cpass.set_bind_group(0, &bg, &[]);
                        cpass.dispatch_workgroups((end - next_voxel).div_ceil(64), 1, 1);
                    }
                    queue.submit(std::iter::once(enc.finish()));
                    if end >= self.total_voxels {
                        self.stage = WasmGiStage::DilateBounce { bounce_idx };
                    } else {
                        self.stage = WasmGiStage::Bounce {
                            bounce_idx,
                            next_voxel: end,
                        };
                    }
                }
                WasmGiStage::DilateBounce { bounce_idx } => {
                    // The un-dilated bounce result sits in the opposite buffer of `dilated_in_a`.
                    let src_in_a = !self.dilated_in_a;
                    let iters = self.dims.max_element().clamp(2, 32);
                    let mut enc = dev.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                        label: Some("gz_web_gi_dilate_bounce_enc"),
                    });
                    self.dilated_in_a = Self::encode_dilate_ping_pong(
                        dev,
                        pipe,
                        &self.params_buf,
                        &self.cubes_a,
                        &self.cubes_b,
                        src_in_a,
                        iters,
                        self.total_voxels,
                        &mut enc,
                    );
                    queue.submit(std::iter::once(enc.finish()));
                    if bounce_idx + 1 < WASM_EXTRA_BOUNCES {
                        self.stage = WasmGiStage::Bounce {
                            bounce_idx: bounce_idx + 1,
                            next_voxel: 0,
                        };
                    } else {
                        self.submit_readback(dev, queue);
                    }
                }
                WasmGiStage::ReadbackSubmitted => {}
            }
        });
    }

    #[allow(clippy::too_many_arguments)]
    fn encode_dilate_ping_pong(
        dev: &wgpu::Device,
        pipe: &WasmGiGpuPipelines,
        params_buf: &wgpu::Buffer,
        cubes_a: &wgpu::Buffer,
        cubes_b: &wgpu::Buffer,
        start_in_a: bool,
        iters: u32,
        total_voxels: u32,
        enc: &mut wgpu::CommandEncoder,
    ) -> bool {
        let bg_a_to_b = dev.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("gz_web_gi_dilate_a2b"),
            layout: &pipe.dilate_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: params_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: cubes_a.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: cubes_b.as_entire_binding(),
                },
            ],
        });
        let bg_b_to_a = dev.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("gz_web_gi_dilate_b2a"),
            layout: &pipe.dilate_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: params_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: cubes_b.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: cubes_a.as_entire_binding(),
                },
            ],
        });
        let wg = total_voxels.div_ceil(64);
        let mut cur_in_a = start_in_a;
        for _ in 0..iters {
            let mut cpass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("gz_web_gi_dilate_pass"),
                timestamp_writes: None,
            });
            cpass.set_pipeline(&pipe.dilate_pipeline);
            cpass.set_bind_group(0, if cur_in_a { &bg_a_to_b } else { &bg_b_to_a }, &[]);
            cpass.dispatch_workgroups(wg, 1, 1);
            cur_in_a = !cur_in_a;
        }
        cur_in_a
    }

    fn submit_readback(&mut self, dev: &wgpu::Device, queue: &wgpu::Queue) {
        self.stage = WasmGiStage::ReadbackSubmitted;
        let Some(reply_tx) = self.reply_tx.take() else {
            return;
        };
        let cube_bytes = (self.total_voxels as u64) * (GI_COMPUTE_STRIDE as u64) * 16;
        let staging = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_web_gi_staging"),
            size: cube_bytes.max(112),
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let src = if self.dilated_in_a {
            &self.cubes_a
        } else {
            &self.cubes_b
        };
        let mut enc = dev.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("gz_web_gi_readback_enc"),
        });
        enc.copy_buffer_to_buffer(src, 0, &staging, 0, cube_bytes);
        queue.submit(std::iter::once(enc.finish()));

        let fut = map_buffer_read_async(&staging, cube_bytes);
        let signature = self.signature;
        let dims = self.dims;
        let grid_min = self.grid_min;
        let cell = self.cell;
        let total_voxels = self.total_voxels as usize;
        let instance_count = self.instance_count;
        let light_count = self.light_count;
        let started = self.started;

        wasm_bindgen_futures::spawn_local(async move {
            if fut.await.is_ok() {
                let mut voxels = Vec::with_capacity(total_voxels * GI_RUNTIME_STRIDE);
                if let Ok(mapped) = staging.slice(..cube_bytes).get_mapped_range() {
                    let raw: &[[f32; 4]] = bytemuck::cast_slice(&mapped);
                    for v in 0..total_voxels {
                        let base = v * GI_COMPUTE_STRIDE;
                        for l in 0..GI_RUNTIME_STRIDE {
                            let c = raw[base + l];
                            let r = if c[0].is_finite() && c[0] > 0.0 { c[0] } else { 0.0 };
                            let g = if c[1].is_finite() && c[1] > 0.0 { c[1] } else { 0.0 };
                            let b = if c[2].is_finite() && c[2] > 0.0 { c[2] } else { 0.0 };
                            voxels.push([r, g, b, 1.0]);
                        }
                    }
                }
                staging.unmap();
                if voxels.len() != total_voxels * GI_RUNTIME_STRIDE {
                    warn!("[bevy-v2-gi] Async WebGPU GI staging buffer mapping failed");
                    return;
                }
                let elapsed_ms = started.elapsed().as_secs_f32() * 1000.0;
                let summary = format!(
                    "{}x{}x{} probes ({:.2} m cells, {} voxels, {} bounces, {} instances, {} lights) in {:.1} ms (WebGPU compute)",
                    dims.x,
                    dims.y,
                    dims.z,
                    cell.max_element(),
                    total_voxels,
                    1 + WASM_EXTRA_BOUNCES,
                    instance_count,
                    light_count,
                    elapsed_ms,
                );
                let _ = reply_tx.send(WasmGiBakeResult {
                    signature,
                    dims,
                    grid_min,
                    cell,
                    cell_size: cell.max_element(),
                    voxels,
                    elapsed_ms,
                    summary,
                });
            } else {
                warn!("[bevy-v2-gi] Async WebGPU GI staging readback failed");
            }
        });
    }
}

// ============================================================================
// Runtime WebGiExtension Material (`ExtendedMaterial<StandardMaterial, WebGiExtension>`)
// ============================================================================

#[cfg(target_arch = "wasm32")]
const WEB_GI_SHADER_HANDLE: Handle<Shader> =
    uuid_handle!("9f4c83a1-6b2e-4f88-a4c1-27d9b6e01234");

#[cfg(target_arch = "wasm32")]
const WEB_GI_MATERIAL_WESL: &str = r#"
import bevy_pbr::{
    render::{
        forward_io::{VertexOutput, FragmentOutput},
        mesh_view_bindings::view,
        pbr_types::STANDARD_MATERIAL_FLAGS_UNLIT_BIT,
        pbr_functions::{
            alpha_discard,
            apply_pbr_lighting,
            calculate_diffuse_color,
            main_pass_post_lighting_processing,
        },
        pbr_fragment::pbr_input_from_standard_material,
    },
    decal::clustered::apply_decals,
};

struct WebGiUniform {
    grid_min: vec3<f32>,
    enabled: f32,
    inv_cell: vec3<f32>,
    _pad0: f32,
    dims: vec3<u32>,
    _pad1: u32,
};

@group(constants::MATERIAL_BIND_GROUP) @binding(100) var<uniform> web_gi: WebGiUniform;
@group(constants::MATERIAL_BIND_GROUP) @binding(101) var<storage, read> web_gi_voxels: array<vec4<f32>>;

fn sample_web_gi_voxel(x: u32, y: u32, z: u32, lx: u32, ly: u32, lz: u32, nn: vec3<f32>) -> vec3<f32> {
    let base = ((z * web_gi.dims.y + y) * web_gi.dims.x + x) * 6u;
    return web_gi_voxels[base + lx].xyz * nn.x
        + web_gi_voxels[base + ly].xyz * nn.y
        + web_gi_voxels[base + lz].xyz * nn.z;
}

fn sample_web_gi_volume(world_pos: vec3<f32>, N: vec3<f32>) -> vec3<f32> {
    if (web_gi.enabled <= 0.5 || web_gi.dims.x == 0u || web_gi.dims.y == 0u || web_gi.dims.z == 0u) {
        return vec3<f32>(0.0);
    }
    let dims_f = vec3<f32>(f32(web_gi.dims.x), f32(web_gi.dims.y), f32(web_gi.dims.z));
    let max_c = dims_f - vec3<f32>(1.0);
    let g = clamp((world_pos - web_gi.grid_min) * web_gi.inv_cell - vec3<f32>(0.5), vec3<f32>(0.0), max_c);
    let i0f = floor(g);
    let f = g - i0f;
    let i0 = vec3<u32>(u32(i0f.x), u32(i0f.y), u32(i0f.z));
    let i1 = min(i0 + vec3<u32>(1u), web_gi.dims - vec3<u32>(1u));
    let nn = N * N;
    let lx = select(1u, 0u, N.x >= 0.0);
    let ly = select(3u, 2u, N.y >= 0.0);
    let lz = select(5u, 4u, N.z >= 0.0);

    let x00 = mix(
        sample_web_gi_voxel(i0.x, i0.y, i0.z, lx, ly, lz, nn),
        sample_web_gi_voxel(i1.x, i0.y, i0.z, lx, ly, lz, nn),
        f.x,
    );
    let x10 = mix(
        sample_web_gi_voxel(i0.x, i1.y, i0.z, lx, ly, lz, nn),
        sample_web_gi_voxel(i1.x, i1.y, i0.z, lx, ly, lz, nn),
        f.x,
    );
    let x01 = mix(
        sample_web_gi_voxel(i0.x, i0.y, i1.z, lx, ly, lz, nn),
        sample_web_gi_voxel(i1.x, i0.y, i1.z, lx, ly, lz, nn),
        f.x,
    );
    let x11 = mix(
        sample_web_gi_voxel(i0.x, i1.y, i1.z, lx, ly, lz, nn),
        sample_web_gi_voxel(i1.x, i1.y, i1.z, lx, ly, lz, nn),
        f.x,
    );
    return mix(mix(x00, x10, f.y), mix(x01, x11, f.y), f.z);
}

@fragment
fn fragment(
    vertex_output: VertexOutput,
    @builtin(front_facing) is_front: bool,
) -> FragmentOutput {
    var in = vertex_output;
    var pbr_input = pbr_input_from_standard_material(in, is_front);

    pbr_input.material.base_color = alpha_discard(
        pbr_input.material.flags,
        pbr_input.material.alpha_cutoff,
        pbr_input.material.base_color,
    );

    apply_decals(&pbr_input);

    var out: FragmentOutput;
    if (pbr_input.material.flags & STANDARD_MATERIAL_FLAGS_UNLIT_BIT) == 0u {
        out.color = apply_pbr_lighting(pbr_input);
        let diffuse_color = calculate_diffuse_color(
            pbr_input.material.base_color.rgb,
            pbr_input.material.metallic,
            pbr_input.material.specular_transmission,
            pbr_input.material.diffuse_transmission,
        );
        let gi_irrad = sample_web_gi_volume(pbr_input.world_position.xyz, pbr_input.N);
        out.color = vec4<f32>(
            out.color.rgb + view.exposure * gi_irrad * diffuse_color * pbr_input.diffuse_occlusion,
            out.color.a,
        );
    } else {
        out.color = pbr_input.material.base_color;
    }

    out.color = main_pass_post_lighting_processing(pbr_input, out.color);
    return out;
}
"#;

#[cfg(target_arch = "wasm32")]
#[derive(Clone, Copy, Debug, Default, ShaderType)]
pub struct WebGiUniform {
    pub grid_min: Vec3,
    pub enabled: f32,
    pub inv_cell: Vec3,
    pub _pad0: f32,
    pub dims: UVec3,
    pub _pad1: u32,
}

#[cfg(target_arch = "wasm32")]
#[derive(Asset, AsBindGroup, TypePath, Clone, Debug)]
pub struct WebGiExtension {
    #[uniform(100, visibility(fragment))]
    pub volume: WebGiUniform,
    #[storage(101, read_only, visibility(fragment))]
    pub voxels: Handle<ShaderBuffer>,
}

#[cfg(target_arch = "wasm32")]
impl MaterialExtension for WebGiExtension {
    fn fragment_shader() -> ShaderRef {
        ShaderRef::Handle(WEB_GI_SHADER_HANDLE)
    }

    fn enable_oit() -> bool {
        false
    }
}

#[cfg(target_arch = "wasm32")]
pub type WebGiMaterial = ExtendedMaterial<StandardMaterial, WebGiExtension>;

/// Preserves the original `Handle<StandardMaterial>` on meshes wrapped with `WebGiMaterial`
/// so `gi_bake_system` sees a stable signature and toggling GI OFF restores `StandardMaterial` cleanly.
#[cfg(target_arch = "wasm32")]
#[derive(Component, Clone)]
pub struct WebGiBaseMaterial(pub Handle<StandardMaterial>);

#[cfg(target_arch = "wasm32")]
#[derive(Resource, Default)]
pub struct WebGiVolumeState {
    pub active: bool,
    pub generation: u64,
    pub uniform: WebGiUniform,
    pub voxel_buffer: Option<Handle<ShaderBuffer>>,
    pub black_cubemap: Option<Handle<Image>>,
    pub saved_diffuse_maps: HashMap<AssetId<Image>, Handle<Image>>,
    pub mat_cache: HashMap<AssetId<StandardMaterial>, Handle<WebGiMaterial>>,
    pub last_bake_ms: f32,
}

#[cfg(target_arch = "wasm32")]
impl WebGiVolumeState {
    pub fn install(
        &mut self,
        res: &WasmGiBakeResult,
        buffers: &mut Assets<ShaderBuffer>,
        images: &mut Assets<Image>,
    ) {
        let inv_cell = Vec3::new(
            1.0 / res.cell.x.max(1e-5),
            1.0 / res.cell.y.max(1e-5),
            1.0 / res.cell.z.max(1e-5),
        );
        self.uniform = WebGiUniform {
            grid_min: res.grid_min,
            enabled: 1.0,
            inv_cell,
            _pad0: 0.0,
            dims: res.dims,
            _pad1: 0,
        };
        let mut sbuf = ShaderBuffer::new(res.voxels.clone(), RenderAssetUsages::RENDER_WORLD);
        sbuf.label = Cow::Borrowed("gz_web_gi_voxels");
        if let Some(ref handle) = self.voxel_buffer {
            if let Some(mut existing) = buffers.get_mut(handle) {
                *existing = sbuf;
            } else {
                self.voxel_buffer = Some(buffers.add(sbuf));
            }
        } else {
            self.voxel_buffer = Some(buffers.add(sbuf));
        }
        if self.black_cubemap.is_none() {
            self.black_cubemap = Some(images.add(black_cubemap_image()));
        }
        self.active = true;
        self.generation = self.generation.wrapping_add(1).max(1);
        self.last_bake_ms = res.elapsed_ms;
    }

    pub fn clear(&mut self) {
        if self.active {
            self.active = false;
            self.uniform.enabled = 0.0;
            self.generation = self.generation.wrapping_add(1).max(1);
        }
    }
}

#[cfg(target_arch = "wasm32")]
pub struct WebGiPlugin;

#[cfg(target_arch = "wasm32")]
impl Plugin for WebGiPlugin {
    fn build(&self, app: &mut App) {
        {
            let mut shaders = app.world_mut().resource_mut::<Assets<Shader>>();
            let _ = shaders.insert(
                &WEB_GI_SHADER_HANDLE,
                Shader::from_wesl(
                    WEB_GI_MATERIAL_WESL,
                    "embedded://gz_bevy_renderer/web_gi_material.wesl",
                ),
            );
        }
        app.init_resource::<WebGiVolumeState>()
            .add_plugins(MaterialPlugin::<WebGiMaterial>::default());
    }
}

/// Keeps lit world meshes and `MainViewportCamera`'s `EnvironmentMapLight.diffuse_map`
/// synchronized with `WebGiVolumeState`.
#[cfg(target_arch = "wasm32")]
#[allow(clippy::type_complexity)]
pub fn sync_web_gi_materials_system(
    mut commands: Commands,
    mut vol: ResMut<WebGiVolumeState>,
    std_mats: Res<Assets<StandardMaterial>>,
    mut ext_mats: ResMut<Assets<WebGiMaterial>>,
    mut mat_events: MessageReader<AssetEvent<StandardMaterial>>,
    unwrapped_q: Query<
        (Entity, &MeshMaterial3d<StandardMaterial>, Option<&V2VisualMeta>),
        (With<Mesh3d>, Without<WebGiBaseMaterial>),
    >,
    wrapped_q: Query<(Entity, &WebGiBaseMaterial), With<MeshMaterial3d<WebGiMaterial>>>,
    mut main_cam_q: Query<
        (&mut EnvironmentMapLight, Option<&GeneratedEnvironmentMapLight>),
        With<MainViewportCamera>,
    >,
    mut applied_gen: Local<u64>,
) {
    // Track modified StandardMaterials so live material/transparency changes propagate immediately.
    let mut modified_std_ids: Vec<AssetId<StandardMaterial>> = Vec::new();
    for ev in mat_events.read() {
        if let AssetEvent::Modified { id } = ev {
            modified_std_ids.push(*id);
        }
    }

    if !vol.active {
        // Restore original diffuse_map on MainViewportCamera
        if let Ok((mut env_light, gen_opt)) = main_cam_q.single_mut() {
            if gen_opt.is_none() {
                if let Some(orig_diff) = vol.saved_diffuse_maps.get(&env_light.specular_map.id()) {
                    if env_light.diffuse_map.id() != orig_diff.id() {
                        env_light.diffuse_map = orig_diff.clone();
                    }
                }
            }
        }
        // Unwrap any meshes holding WebGiMaterial back to their original StandardMaterial
        if !wrapped_q.is_empty() {
            for (ent, base) in &wrapped_q {
                commands
                    .entity(ent)
                    .remove::<MeshMaterial3d<WebGiMaterial>>()
                    .remove::<WebGiBaseMaterial>()
                    .insert(MeshMaterial3d(base.0.clone()));
            }
            vol.mat_cache.clear();
        }
        *applied_gen = vol.generation;
        return;
    }

    let Some(voxel_buf) = vol.voxel_buffer.clone() else {
        return;
    };
    let Some(black_cube) = vol.black_cubemap.clone() else {
        return;
    };

    // Suppress unoccluded diffuse IBL while keeping 100% full-res HDRI specular_map intact!
    if let Ok((mut env_light, gen_opt)) = main_cam_q.single_mut() {
        if gen_opt.is_none() && env_light.diffuse_map.id() != black_cube.id() {
            let spec_id = env_light.specular_map.id();
            let orig_diff = env_light.diffuse_map.clone();
            vol.saved_diffuse_maps.insert(spec_id, orig_diff);
            env_light.diffuse_map = black_cube;
        }
    }

    // Update volume uniform on all existing WebGiMaterials if a newer bake landed.
    if *applied_gen != vol.generation {
        let uniform = vol.uniform;
        for ext_h in vol.mat_cache.values() {
            if let Some(mut ext) = ext_mats.get_mut(ext_h) {
                ext.extension.volume = uniform;
                ext.extension.voxels = voxel_buf.clone();
            }
        }
        *applied_gen = vol.generation;
    }

    // Propagate any modified StandardMaterial properties to cached WebGiMaterials.
    for std_id in modified_std_ids {
        if let (Some(std_mat), Some(ext_h)) = (std_mats.get(std_id), vol.mat_cache.get(&std_id)) {
            if let Some(mut ext) = ext_mats.get_mut(ext_h) {
                ext.base = std_mat.clone();
            }
        }
    }

    // Wrap newly spawned or unwrapped lit world meshes with WebGiMaterial.
    let uniform = vol.uniform;
    for (ent, mat_comp, meta_opt) in &unwrapped_q {
        if meta_opt.is_some_and(|m| is_gui_only_visibility(m.visibility_mask)) {
            continue;
        }
        let std_id = mat_comp.0.id();
        let Some(std_mat) = std_mats.get(std_id) else {
            continue;
        };
        if std_mat.unlit {
            continue;
        }
        let ext_h = if let Some(existing) = vol.mat_cache.get(&std_id) {
            existing.clone()
        } else {
            let h = ext_mats.add(ExtendedMaterial {
                base: std_mat.clone(),
                extension: WebGiExtension {
                    volume: uniform,
                    voxels: voxel_buf.clone(),
                },
            });
            vol.mat_cache.insert(std_id, h.clone());
            h
        };
        commands
            .entity(ent)
            .remove::<MeshMaterial3d<StandardMaterial>>()
            .insert((MeshMaterial3d(ext_h), WebGiBaseMaterial(mat_comp.0.clone())));
    }
}

// ============================================================================
// Unit Tests (Native + Cross-Platform Math Parity)
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_gi_gpu_struct_sizes_and_alignment() {
        assert_eq!(std::mem::size_of::<GiGpuInstance>(), 144);
        assert_eq!(std::mem::size_of::<GiGpuInstance>() % 16, 0);
        assert_eq!(std::mem::size_of::<GiGpuLight>(), 64);
        assert_eq!(std::mem::size_of::<GiGpuLight>() % 16, 0);
        assert_eq!(std::mem::size_of::<GiGpuParams>(), 80);
        assert_eq!(std::mem::size_of::<GiGpuParams>() % 16, 0);
    }

    #[test]
    fn test_cofactor_normal_transform_handles_nonuniform_and_mirrored_scales() {
        // Non-uniform positive scale
        let m_pos = Mat4::from_scale_rotation_translation(
            Vec3::new(2.0, 0.5, 1.0),
            Quat::from_rotation_y(0.4),
            Vec3::new(1.0, 2.0, -3.0),
        );
        let v0 = Vec3::ZERO;
        let v1 = Vec3::X;
        let v2 = Vec3::Y;
        let n_local = (v1 - v0).cross(v2 - v0);
        let n_expected = (m_pos.transform_point3(v1) - m_pos.transform_point3(v0))
            .cross(m_pos.transform_point3(v2) - m_pos.transform_point3(v0))
            .normalize();
        let n_gpu = transform_normal_world_cpu(m_pos.inverse(), n_local);
        assert!(
            n_gpu.dot(n_expected) > 0.9999,
            "positive det mismatch: gpu={n_gpu:?} expected={n_expected:?}"
        );

        // Mirrored transform (negative determinant): winding flips so outward normal swaps (v1, v2)
        let m_neg = Mat4::from_scale(Vec3::new(-1.0, 2.0, 1.0));
        let w0 = m_neg.transform_point3(v0);
        let w1 = m_neg.transform_point3(v2); // swapped for mirrored winding
        let w2 = m_neg.transform_point3(v1);
        let n_expected_mir = (w1 - w0).cross(w2 - w0).normalize();
        let n_gpu_mir = transform_normal_world_cpu(m_neg.inverse(), n_local);
        assert!(
            n_gpu_mir.dot(n_expected_mir) > 0.9999,
            "mirrored det mismatch: gpu={n_gpu_mir:?} expected={n_expected_mir:?}"
        );
    }

    #[test]
    fn test_eval_ambient_cube_packed_trilinear_and_lobe_signs() {
        // 2x2x2 grid covering [0, 2]^3 with cell = 1.0 (voxel centers at 0.5 and 1.5).
        let dims = UVec3::new(2, 2, 2);
        let mut voxels = vec![[0.0f32; 4]; 8 * GI_RUNTIME_STRIDE];
        for z in 0..2 {
            for y in 0..2 {
                for x in 0..2 {
                    let base = (z * 4 + y * 2 + x) * GI_RUNTIME_STRIDE;
                    // +X lobe scales with x, -X lobe is constant 2.0, +Y lobe is 3.0
                    voxels[base + 0] = [1.0 + x as f32 * 2.0, 0.0, 0.0, 1.0];
                    voxels[base + 1] = [2.0, 0.0, 0.0, 1.0];
                    voxels[base + 2] = [0.0, 3.0, 0.0, 1.0];
                    voxels[base + 3] = [0.0, 0.5, 0.0, 1.0];
                    voxels[base + 4] = [0.0, 0.0, 4.0, 1.0];
                    voxels[base + 5] = [0.0, 0.0, 1.0, 1.0];
                }
            }
        }
        // Center of grid (1.0, 1.0, 1.0) -> midpoint between x=0 (val 1) and x=1 (val 3) => 2.0
        let pos_x = eval_ambient_cube_packed(
            &voxels,
            GI_RUNTIME_STRIDE,
            Vec3::ZERO,
            Vec3::ONE,
            dims,
            Vec3::splat(1.0),
            Vec3::X,
        );
        assert!((pos_x.x - 2.0).abs() < 1e-5);
        assert!(pos_x.y.abs() < 1e-5 && pos_x.z.abs() < 1e-5);

        // Diagonal normal (+X, +Y)/sqrt(2) -> 0.5 * +X + 0.5 * +Y = (1.0, 1.5, 0.0)
        let diag = eval_ambient_cube_packed(
            &voxels,
            GI_RUNTIME_STRIDE,
            Vec3::ZERO,
            Vec3::ONE,
            dims,
            Vec3::splat(1.0),
            Vec3::new(1.0, 1.0, 0.0).normalize(),
        );
        assert!((diag.x - 1.0).abs() < 1e-5);
        assert!((diag.y - 1.5).abs() < 1e-5);
        assert!(diag.z.abs() < 1e-5);
    }
}
