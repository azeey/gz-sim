//! GPU-accelerated RGB-D Camera and GPU Lidar sensors for Bevy 0.20.
//!
//! * **RGB-D camera**: Dedicated `Camera3d` (`Msaa::Off`, `DepthPrepass`, `RenderTarget::Image`
//!   or `RenderTarget::None` for depth-only) activated only on triggered frames. A WGSL compute
//!   shader linearizes Bevy's infinite reverse-Z `ViewPrepassTextures.depth` (`z = near / d`)
//!   with exact Gazebo/REP-117 near/far clamping (`-inf`/`+inf`), and reads back RGB + depth in
//!   one GPU submission over Zenoh POSIX SHM.
//! * **GPU Lidar**: Two-level **BLAS + TLAS WGSL compute raytracer** on Metal GPU. Each unique
//!   `Mesh` asset builds a static local-space BVH (BLAS) once; each triggered scan updates a tiny
//!   dynamic instance TLAS over current `GlobalTransform`s (<0.1 ms) and traces all spherical
//!   `(azimuth, inclination)` rays directly on GPU with exact analytical ray-triangle distances.

use std::borrow::Cow;
use std::collections::{HashMap, HashSet, VecDeque};
use std::f32::consts::FRAC_PI_2;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use bevy::asset::RenderAssetUsages;
use bevy::camera::{Exposure, Hdr, ImageRenderTarget, RenderTarget};
use bevy::core_pipeline::prepass::{DepthPrepass, ViewPrepassTextures};
use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::light::{GeneratedEnvironmentMapLight, Skybox};
use bevy::mesh::{Indices, PrimitiveTopology, VertexAttributeValues};
use bevy::prelude::*;
use bevy::render::extract_resource::{ExtractResource, ExtractResourcePlugin};
use bevy::render::render_asset::RenderAssets;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat, TextureUsages};
use bevy::render::renderer::{RenderDevice, RenderGraph, RenderGraphSystems, RenderQueue};
use bevy::render::sync_world::MainEntity;
use bevy::render::texture::GpuImage;
use bevy::render::view::{Msaa, ViewDepthStencilTexture};
use bevy::render::{Render, RenderApp};
use bytemuck::{Pod, Zeroable};
use crossbeam_channel::Receiver;

use crate::gi_bake::GiBakeState;
use crate::protocol::{
    MSG_SENSOR_DATA, MSG_SENSOR_TRIGGER, MsgHeader, PROTOCOL_MAGIC, PROTOCOL_VERSION, PoseWire,
    QUALITY_AGX, QUALITY_IBL, SENSOR_KIND_GPU_LIDAR, SENSOR_KIND_RGBD_CAMERA, SENSOR_OUT_DEPTH,
    SENSOR_OUT_RGB, SensorDataWire, SensorTriggerWire, SensorUpsertWire, parse_header, read_pod,
};
use crate::quality::{QualityState, QualityTier};
use crate::scene_sync::SceneSyncState;
use crate::zenoh_ffi::{ReceivedSample, ZenohPublisher, ZenohSubscriber};

// ---------------------------------------------------------------------------
// WGSL Shaders (embedded so zero external shader asset loading is needed)
// ---------------------------------------------------------------------------

const RGBD_DEPTH_WGSL: &str = r#"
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
    let pos_inf = bitcast<f32>(0x7f800000u);
    let neg_inf = bitcast<f32>(0xff800000u);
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

const LIDAR_RAYTRACE_WGSL: &str = r#"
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
    _p0: u32,
    _p1: u32,
};

struct LidarParams {
    origin: vec3<f32>,
    range_min: f32,
    basis_x: vec3<f32>,
    range_max: f32,
    basis_y: vec3<f32>,
    h_min: f32,
    basis_z: vec3<f32>,
    h_step: f32,
    h_count: u32,
    v_count: u32,
    v_min: f32,
    v_step: f32,
    tlas_node_count: u32,
    _p0: u32,
    _p1: u32,
    _p2: u32,
};

@group(0) @binding(0) var<storage, read> blas_nodes: array<BvhNode>;
@group(0) @binding(1) var<storage, read> blas_tris: array<Tri>;
@group(0) @binding(2) var<storage, read> tlas_nodes: array<BvhNode>;
@group(0) @binding(3) var<storage, read> tlas_instances: array<Instance>;
@group(0) @binding(4) var<uniform> params: LidarParams;
@group(0) @binding(5) var<storage, read_write> out_ranges: array<f32>;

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
    let tmin = max(max(min(t0.x, t1.x), min(t0.y, t1.y)), max(min(t0.z, t1.z), 1e-4));
    let tmax = min(min(max(t0.x, t1.x), max(t0.y, t1.y)), min(max(t0.z, t1.z), t_max));
    if (tmax >= tmin) {
        return tmin;
    }
    return 1e30;
}

fn trace_blas(orig: vec3<f32>, dir: vec3<f32>, node_off: u32, tri_off: u32, best_t_in: f32) -> f32 {
    let inv_dir = safe_inv_dir(dir);
    var best_t = best_t_in;
    var stack: array<u32, 32>;
    var sp: u32 = 0u;
    stack[0] = 0u;
    sp = 1u;

    while (sp > 0u) {
        sp -= 1u;
        let idx = stack[sp];
        let node = blas_nodes[node_off + idx];
        if (hit_aabb(orig, inv_dir, node.bmin, node.bmax, best_t) >= best_t) {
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
                if (t > 1e-4 && t < best_t) {
                    best_t = t;
                }
            }
        } else {
            let left = node.left_or_first;
            let right = left + 1u;
            let dl = hit_aabb(orig, inv_dir, blas_nodes[node_off + left].bmin, blas_nodes[node_off + left].bmax, best_t);
            let dr = hit_aabb(orig, inv_dir, blas_nodes[node_off + right].bmin, blas_nodes[node_off + right].bmax, best_t);
            if (dl < dr) {
                if (dr < best_t && sp < 32u) { stack[sp] = right; sp += 1u; }
                if (dl < best_t && sp < 32u) { stack[sp] = left; sp += 1u; }
            } else {
                if (dl < best_t && sp < 32u) { stack[sp] = left; sp += 1u; }
                if (dr < best_t && sp < 32u) { stack[sp] = right; sp += 1u; }
            }
        }
    }
    return best_t;
}

@compute @workgroup_size(64, 1, 1)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let total = params.h_count * params.v_count;
    let ray_idx = gid.x;
    if (ray_idx >= total) {
        return;
    }
    let pos_inf = bitcast<f32>(0x7f800000u);
    let neg_inf = bitcast<f32>(0xff800000u);

    if (params.tlas_node_count == 0u) {
        out_ranges[ray_idx] = pos_inf;
        return;
    }

    let j = ray_idx / params.h_count;
    let i = ray_idx - j * params.h_count;
    let az = params.h_min + f32(i) * params.h_step;
    let inc = params.v_min + f32(j) * params.v_step;
    let cos_inc = cos(inc);
    let dir_local = vec3<f32>(cos_inc * cos(az), cos_inc * sin(az), sin(inc));
    let dir_world = normalize(
        params.basis_x * dir_local.x +
        params.basis_y * dir_local.y +
        params.basis_z * dir_local.z
    );
    let inv_world_dir = safe_inv_dir(dir_world);

    // Query slightly past range_max so exact boundary checks match REP-117 cleanly
    var best_t = params.range_max * 1.001 + 0.01;
    var hit = false;

    var stack: array<u32, 32>;
    var sp: u32 = 0u;
    stack[0] = 0u;
    sp = 1u;

    while (sp > 0u) {
        sp -= 1u;
        let idx = stack[sp];
        let node = tlas_nodes[idx];
        if (hit_aabb(params.origin, inv_world_dir, node.bmin, node.bmax, best_t) >= best_t) {
            continue;
        }
        if (node.count > 0u) {
            for (var k: u32 = 0u; k < node.count; k += 1u) {
                let inst = tlas_instances[node.left_or_first + k];
                let o_l = (inst.inv_world * vec4<f32>(params.origin, 1.0)).xyz;
                let d_l = (inst.inv_world * vec4<f32>(dir_world, 0.0)).xyz;
                let t = trace_blas(o_l, d_l, inst.blas_node_offset, inst.blas_tri_offset, best_t);
                if (t < best_t) {
                    best_t = t;
                    hit = true;
                }
            }
        } else {
            let left = node.left_or_first;
            let right = left + 1u;
            let dl = hit_aabb(params.origin, inv_world_dir, tlas_nodes[left].bmin, tlas_nodes[left].bmax, best_t);
            let dr = hit_aabb(params.origin, inv_world_dir, tlas_nodes[right].bmin, tlas_nodes[right].bmax, best_t);
            if (dl < dr) {
                if (dr < best_t && sp < 32u) { stack[sp] = right; sp += 1u; }
                if (dl < best_t && sp < 32u) { stack[sp] = left; sp += 1u; }
            } else {
                if (dl < best_t && sp < 32u) { stack[sp] = left; sp += 1u; }
                if (dr < best_t && sp < 32u) { stack[sp] = right; sp += 1u; }
            }
        }
    }

    if (!hit || best_t > params.range_max) {
        out_ranges[ray_idx] = pos_inf;
    } else if (best_t < params.range_min) {
        out_ranges[ray_idx] = neg_inf;
    } else {
        out_ranges[ray_idx] = best_t;
    }
}
"#;

// ---------------------------------------------------------------------------
// GPU POD structs (matching WGSL layouts byte-for-byte)
// ---------------------------------------------------------------------------

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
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
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct GpuBvhNode {
    bmin: [f32; 3],
    left_or_first: u32,
    bmax: [f32; 3],
    count: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct GpuTri {
    v0: [f32; 3],
    _p0: f32,
    e1: [f32; 3],
    _p1: f32,
    e2: [f32; 3],
    _p2: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct GpuInstance {
    inv_world: [[f32; 4]; 4],
    blas_node_offset: u32,
    blas_tri_offset: u32,
    _p0: u32,
    _p1: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
struct LidarParams {
    origin: [f32; 3],
    range_min: f32,
    basis_x: [f32; 3],
    range_max: f32,
    basis_y: [f32; 3],
    h_min: f32,
    basis_z: [f32; 3],
    h_step: f32,
    h_count: u32,
    v_count: u32,
    v_min: f32,
    v_step: f32,
    tlas_node_count: u32,
    _p0: u32,
    _p1: u32,
    _p2: u32,
}

// ---------------------------------------------------------------------------
// Compact BVH builder (shared for mesh-local BLAS and world-space TLAS)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy)]
struct PrimBounds {
    bmin: Vec3,
    bmax: Vec3,
    centroid: Vec3,
    orig_idx: usize,
}

#[inline]
fn aabb_half_area(bmin: Vec3, bmax: Vec3) -> f32 {
    let e = (bmax - bmin).max(Vec3::ZERO);
    e.x * e.y + e.y * e.z + e.z * e.x
}

/// 8-bin Surface Area Heuristic (SAH) split across all 3 axes.
/// Dramatically reduces node visits vs object-median splitting on complex meshes like Sponza.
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

    // Fallback: object median along longest centroid axis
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

fn build_flat_bvh(prims: &mut [PrimBounds], leaf_max: usize) -> (Vec<GpuBvhNode>, Vec<usize>) {
    if prims.is_empty() {
        return (Vec::new(), Vec::new());
    }
    let mut nodes: Vec<GpuBvhNode> = Vec::with_capacity(prims.len() * 2);
    let mut ordered: Vec<usize> = Vec::with_capacity(prims.len());

    fn fill_slot(
        slot: u32,
        prims: &mut [PrimBounds],
        nodes: &mut Vec<GpuBvhNode>,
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
        nodes.push(GpuBvhNode::zeroed());
        nodes.push(GpuBvhNode::zeroed());
        nodes[slot as usize].left_or_first = child_left;
        nodes[slot as usize].count = 0;

        fill_slot(child_left, l, nodes, ordered, leaf_max, depth + 1);
        fill_slot(child_left + 1, r, nodes, ordered, leaf_max, depth + 1);
    }

    nodes.push(GpuBvhNode::zeroed());
    fill_slot(0, prims, &mut nodes, &mut ordered, leaf_max, 0);
    (nodes, ordered)
}

#[derive(Clone, Copy)]
struct BlasEntry {
    node_offset: u32,
    tri_offset: u32,
    local_min: Vec3,
    local_max: Vec3,
}

fn extract_mesh_tris(mesh: &Mesh) -> Vec<GpuTri> {
    if mesh.primitive_topology() != PrimitiveTopology::TriangleList {
        return Vec::new();
    }
    let Some(VertexAttributeValues::Float32x3(positions)) =
        mesh.attribute(Mesh::ATTRIBUTE_POSITION)
    else {
        return Vec::new();
    };
    let mut tris = Vec::new();
    let push_tri = |tris: &mut Vec<GpuTri>, i0: usize, i1: usize, i2: usize| {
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
        tris.push(GpuTri {
            v0: v0.to_array(),
            _p0: 0.0,
            e1: e1.to_array(),
            _p1: 0.0,
            e2: e2.to_array(),
            _p2: 0.0,
        });
    };

    match mesh.indices() {
        Some(Indices::U32(idx)) => {
            for c in idx.chunks_exact(3) {
                push_tri(&mut tris, c[0] as usize, c[1] as usize, c[2] as usize);
            }
        }
        Some(Indices::U16(idx)) => {
            for c in idx.chunks_exact(3) {
                push_tri(&mut tris, c[0] as usize, c[1] as usize, c[2] as usize);
            }
        }
        None => {
            for i in (0..positions.len()).step_by(3) {
                if i + 2 < positions.len() {
                    push_tri(&mut tris, i, i + 1, i + 2);
                }
            }
        }
    }
    tris
}

// ---------------------------------------------------------------------------
// Main World sensor management & extraction to Render World
// ---------------------------------------------------------------------------

#[derive(Component)]
pub struct SensorRgbdCamera {
    #[allow(dead_code)]
    pub sensor_id: u64,
}

#[derive(Clone)]
struct RegisteredSensor {
    cfg: SensorUpsertWire,
    cam_entity: Option<Entity>,
    color_image: Option<Handle<Image>>,
    color_target_active: bool,
    near_plane: f32,
    synced_env_map: Option<AssetId<Image>>,
    synced_quality_flags: u32,
    synced_exposure_bits: u32,
    synced_tier: QualityTier,
}

/// Shared handle to Bevy's wgpu device & queue captured once from `RenderApp` so Lidar-only
/// triggers can run directly on Metal GPU without incurring Bevy's full `RenderApp` frame overhead.
#[derive(Resource, Clone, Default)]
pub struct SharedGpuHandles(pub Arc<OnceLock<(RenderDevice, RenderQueue)>>);

#[derive(Clone)]
pub struct PendingRgbdJob {
    pub entity_id: u64,
    pub cam_entity: Entity,
    pub color_image_id: Option<AssetId<Image>>,
    pub seq: u64,
    pub sim_time: f64,
    pub width: u32,
    pub height: u32,
    pub hfov: f32,
    pub near_plane: f32,
    pub depth_near: f32,
    pub depth_far: f32,
    pub want_rgb: bool,
    pub want_depth: bool,
    pub started_at: Instant,
}

#[derive(Clone)]
pub struct PendingLidarJob {
    pub entity_id: u64,
    pub seq: u64,
    pub sim_time: f64,
    pub h_count: u32,
    pub v_count: u32,
    pub origin: Vec3,
    pub basis_x: Vec3,
    pub basis_y: Vec3,
    pub basis_z: Vec3,
    pub h_min: f32,
    pub h_step: f32,
    pub v_min: f32,
    pub v_step: f32,
    pub range_min: f32,
    pub range_max: f32,
    pub tlas_version: u64,
    pub tlas_nodes: Arc<Vec<GpuBvhNode>>,
    pub tlas_instances: Arc<Vec<GpuInstance>>,
    pub started_at: Instant,
}

#[derive(Clone)]
pub struct BlasUploadPayload {
    pub version: u64,
    pub nodes: Arc<Vec<GpuBvhNode>>,
    pub tris: Arc<Vec<GpuTri>>,
}

/// Shared sensor publisher + job bridge extracted into the Render World each frame.
#[derive(Resource, Clone, ExtractResource)]
#[extract_app(RenderApp)]
pub struct ExtractedSensorBatch {
    pub data_pub: Option<Arc<ZenohPublisher>>,
    pub blas_upload: Option<BlasUploadPayload>,
    pub rgbd_jobs: Vec<PendingRgbdJob>,
    pub lidar_jobs: Vec<PendingLidarJob>,
    pub main_start_at: Option<Instant>,
    pub main_done_at: Option<Instant>,
    pub mesh_instance_count: usize,
}

#[derive(Resource)]
pub struct SensorManager {
    pub _trig_sub: Option<ZenohSubscriber>,
    pub trig_rx: Option<Receiver<ReceivedSample>>,
    pub data_pub: Option<Arc<ZenohPublisher>>,
    pub no_viewport: bool,

    sensors: HashMap<u64, RegisteredSensor>,
    pending_upserts: VecDeque<SensorUpsertWire>,
    pending_despawns: VecDeque<u64>,
    pending_triggers: VecDeque<SensorTriggerWire>,
    active_cam_order: isize,
    scene_ready_frames: u32,

    // Static BLAS cache keyed by Mesh AssetId
    blas_cache: HashMap<AssetId<Mesh>, BlasEntry>,
    blas_empty: HashSet<AssetId<Mesh>>,
    blas_nodes: Vec<GpuBvhNode>,
    blas_tris: Vec<GpuTri>,
    blas_version: u64,
    blas_dirty: bool,
    blas_arc_nodes: Arc<Vec<GpuBvhNode>>,
    blas_arc_tris: Arc<Vec<GpuTri>>,

    // Dynamic TLAS cache keyed by (geometry_version, mesh_count, blas_version)
    tlas_cache_key: Option<(u64, usize, u64)>,
    tlas_version: u64,
    tlas_arc_nodes: Arc<Vec<GpuBvhNode>>,
    tlas_arc_instances: Arc<Vec<GpuInstance>>,

    // Shared Metal GPU Lidar pipeline + cached buffers (used by both direct Lidar fast-path and RenderApp)
    lidar_gpu: Arc<Mutex<LidarGpuState>>,
}

impl SensorManager {
    pub fn new(
        trig_sub: Option<ZenohSubscriber>,
        trig_rx: Option<Receiver<ReceivedSample>>,
        data_pub: Option<ZenohPublisher>,
        no_viewport: bool,
    ) -> Self {
        Self {
            _trig_sub: trig_sub,
            trig_rx,
            data_pub: data_pub.map(Arc::new),
            no_viewport,
            sensors: HashMap::new(),
            pending_upserts: VecDeque::new(),
            pending_despawns: VecDeque::new(),
            pending_triggers: VecDeque::new(),
            active_cam_order: -10,
            scene_ready_frames: 0,
            blas_cache: HashMap::new(),
            blas_empty: HashSet::new(),
            blas_nodes: Vec::new(),
            blas_tris: Vec::new(),
            blas_version: 0,
            blas_dirty: false,
            blas_arc_nodes: Arc::new(Vec::new()),
            blas_arc_tris: Arc::new(Vec::new()),
            tlas_cache_key: None,
            tlas_version: 0,
            tlas_arc_nodes: Arc::new(Vec::new()),
            tlas_arc_instances: Arc::new(Vec::new()),
            lidar_gpu: Arc::new(Mutex::new(LidarGpuState::default())),
        }
    }

    pub fn enqueue_upsert(&mut self, cfg: SensorUpsertWire) {
        self.pending_upserts.push_back(cfg);
    }

    pub fn enqueue_despawn(&mut self, entity_id: u64) {
        self.pending_despawns.push_back(entity_id);
    }

    pub fn clear_all(&mut self, commands: &mut Commands) {
        for (_, s) in self.sensors.drain() {
            if let Some(ent) = s.cam_entity {
                commands.entity(ent).despawn();
            }
        }
        self.pending_upserts.clear();
        self.pending_despawns.clear();
        self.pending_triggers.clear();
        self.scene_ready_frames = 0;
    }

    fn ensure_blas(&mut self, mesh_id: AssetId<Mesh>, meshes: &Assets<Mesh>) -> Option<BlasEntry> {
        if let Some(&entry) = self.blas_cache.get(&mesh_id) {
            return Some(entry);
        }
        if self.blas_empty.contains(&mesh_id) {
            return None;
        }
        let mesh = meshes.get(mesh_id)?;
        let raw_tris = extract_mesh_tris(mesh);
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
        let node_offset = self.blas_nodes.len() as u32;
        let tri_offset = self.blas_tris.len() as u32;
        self.blas_nodes.extend(nodes);
        for orig_idx in ordered {
            self.blas_tris.push(raw_tris[orig_idx]);
        }

        let entry = BlasEntry {
            node_offset,
            tri_offset,
            local_min,
            local_max,
        };
        self.blas_cache.insert(mesh_id, entry);
        self.blas_version += 1;
        self.blas_dirty = true;
        Some(entry)
    }
}

fn gz_pose_to_bevy_camera_transform(pose: &PoseWire) -> Transform {
    let r_gz_to_bevy = Quat::from_rotation_x(-FRAC_PI_2);
    let p_gz = Vec3::new(pose.px, pose.py, pose.pz);
    let q_raw = Quat::from_xyzw(pose.qx, pose.qy, pose.qz, pose.qw);
    let q_gz = if q_raw.length_squared() > 1e-8 {
        q_raw.normalize()
    } else {
        Quat::IDENTITY
    };
    let pos_bevy = r_gz_to_bevy * p_gz;
    let fwd_bevy = (r_gz_to_bevy * (q_gz * Vec3::X)).normalize_or_zero();
    let up_bevy = (r_gz_to_bevy * (q_gz * Vec3::Z)).normalize_or_zero();
    if fwd_bevy.length_squared() < 1e-6 || up_bevy.length_squared() < 1e-6 {
        return Transform::from_translation(pos_bevy);
    }
    Transform::from_translation(pos_bevy).looking_to(fwd_bevy, up_bevy)
}

fn gz_pose_to_bevy_basis(pose: &PoseWire) -> (Vec3, Vec3, Vec3, Vec3) {
    let r_gz_to_bevy = Quat::from_rotation_x(-FRAC_PI_2);
    let p_gz = Vec3::new(pose.px, pose.py, pose.pz);
    let q_raw = Quat::from_xyzw(pose.qx, pose.qy, pose.qz, pose.qw);
    let q_gz = if q_raw.length_squared() > 1e-8 {
        q_raw.normalize()
    } else {
        Quat::IDENTITY
    };
    let origin = r_gz_to_bevy * p_gz;
    let bx = (r_gz_to_bevy * (q_gz * Vec3::X)).normalize_or_zero();
    let by = (r_gz_to_bevy * (q_gz * Vec3::Y)).normalize_or_zero();
    let bz = (r_gz_to_bevy * (q_gz * Vec3::Z)).normalize_or_zero();
    (origin, bx, by, bz)
}

fn create_rgbd_color_image(images: &mut Assets<Image>, width: u32, height: u32) -> Handle<Image> {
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

fn apply_sensor_camera_quality(
    ecmd: &mut EntityCommands,
    quality: &QualityState,
    gi_enabled: bool,
) {
    let use_ibl = (quality.flags & QUALITY_IBL) != 0;
    let use_agx = (quality.flags & QUALITY_AGX) != 0;
    let ibl_forced_off = quality.env_map_override == crate::quality::EnvMapOverride::Disabled
        || quality.ibl_intensity_override.is_some_and(|v| v <= 1e-4);
    let ibl_sky_scale = if !gi_enabled && quality.world_has_sky && !quality.env_map_is_default {
        0.38
    } else {
        1.0
    };
    let effective_ibl_intensity = quality
        .ibl_intensity_override
        .unwrap_or(quality.env_map_intensity * ibl_sky_scale)
        .max(0.0);
    // Note: DepthPrepass is intentionally omitted here — RGB-D reads the main opaque pass's
    // ViewDepthStencilTexture directly (via TextureUsages::TEXTURE_BINDING on Camera3d), avoiding
    // an entire extra full-scene geometry prepass with zero depth accuracy loss.
    ecmd.insert((
        Hdr,
        Msaa::Off,
        quality.tier.sensor_shadow_filtering(),
        Exposure {
            ev100: quality.exposure_ev,
        },
        if use_agx {
            Tonemapping::AgX
        } else {
            Tonemapping::ReinhardLuminance
        },
    ));
    if use_ibl && !ibl_forced_off && effective_ibl_intensity > 1e-4 {
        if let Some(ref cubemap) = quality.env_map_cubemap {
            ecmd.insert(GeneratedEnvironmentMapLight {
                environment_map: cubemap.clone(),
                intensity: effective_ibl_intensity,
                rotation: Quat::IDENTITY,
                affects_lightmapped_mesh_diffuse: true,
            });
            if quality.world_has_sky && !quality.env_map_is_default {
                let sky_img = quality
                    .env_sky_cubemap
                    .clone()
                    .unwrap_or_else(|| cubemap.clone());
                ecmd.insert(Skybox {
                    image: Some(sky_img),
                    brightness: quality.env_map_intensity.max(1.0),
                    rotation: Quat::IDENTITY,
                });
            } else {
                ecmd.remove::<Skybox>();
            }
        } else {
            ecmd.remove::<GeneratedEnvironmentMapLight>()
                .remove::<bevy::light::EnvironmentMapLight>()
                .remove::<Skybox>();
        }
    } else {
        ecmd.remove::<GeneratedEnvironmentMapLight>()
            .remove::<bevy::light::EnvironmentMapLight>()
            .remove::<Skybox>();
    }
}

/// Main World system: manages RGB-D cameras, drains Zenoh sensor triggers, builds dynamic TLAS
/// for GPU Lidar scans, executes Lidar-only scans directly on Metal GPU when no RGB-D camera is
/// active (bypassing Bevy's full RenderApp overhead), and fills `ExtractedSensorBatch` otherwise.
#[allow(clippy::too_many_arguments)]
pub fn process_sensors_main_system(
    mut commands: Commands,
    mut mgr: ResMut<SensorManager>,
    mut batch: ResMut<ExtractedSensorBatch>,
    mut images: ResMut<Assets<Image>>,
    meshes: Res<Assets<Mesh>>,
    asset_server: Res<AssetServer>,
    sync: Res<SceneSyncState>,
    gi: Res<GiBakeState>,
    quality: Res<QualityState>,
    gpu_handles: Res<SharedGpuHandles>,
    scene_roots: Query<&WorldAssetRoot>,
    mesh_instances: Query<(&GlobalTransform, &Mesh3d, Option<&ViewVisibility>)>,
    mut cam_q: Query<
        (Entity, &mut Camera, &mut Transform, &mut RenderTarget, &SensorRgbdCamera),
    >,
) {
    batch.rgbd_jobs.clear();
    batch.lidar_jobs.clear();
    batch.blas_upload = None;

    // 2. Process despawns
    while let Some(eid) = mgr.pending_despawns.pop_front() {
        if let Some(s) = mgr.sensors.remove(&eid) {
            if let Some(ent) = s.cam_entity {
                commands.entity(ent).despawn();
            }
        }
    }

    // 3. Process upserts
    while let Some(cfg) = mgr.pending_upserts.pop_front() {
        let eid = cfg.entity_id;
        if let Some(old) = mgr.sensors.remove(&eid) {
            if let Some(ent) = old.cam_entity {
                commands.entity(ent).despawn();
            }
        }
        let kind = cfg.kind;
        if kind == SENSOR_KIND_RGBD_CAMERA {
            let w = cfg.width.max(1);
            let h = cfg.height.max(1);
            let hfov = cfg.hfov.clamp(0.05, 3.0);
            let vfov = 2.0 * ((hfov * 0.5).tan() * (h as f32) / (w as f32)).atan();
            let depth_near = if cfg.depth_near > 0.0 {
                cfg.depth_near
            } else {
                cfg.near_clip.max(1e-3)
            };
            // Render slightly closer than depth_near so closer pixels report -inf cleanly
            let near_plane = (depth_near * 0.1).clamp(0.002, 0.05);
            let far_plane = cfg.far_clip.max(depth_near + 1.0) * 1.1;

            let color_handle = create_rgbd_color_image(&mut images, w, h);
            let pose = cfg.pose;
            let tf = gz_pose_to_bevy_camera_transform(&pose);
            let order = mgr.active_cam_order;
            mgr.active_cam_order -= 1;

            let mut ecmd = commands.spawn((
                SensorRgbdCamera { sensor_id: eid },
                Camera3d {
                    depth_texture_usages: (TextureUsages::RENDER_ATTACHMENT
                        | TextureUsages::TEXTURE_BINDING)
                        .into(),
                    ..default()
                },
                Camera {
                    order,
                    is_active: false,
                    ..default()
                },
                RenderTarget::Image(ImageRenderTarget::from(color_handle.clone())),
                Projection::Perspective(PerspectiveProjection {
                    fov: vfov,
                    aspect_ratio: (w as f32) / (h as f32),
                    near: near_plane,
                    far: far_plane,
                    ..default()
                }),
                tf,
            ));
            apply_sensor_camera_quality(&mut ecmd, &quality, gi.enabled);
            let cam_ent = ecmd.id();

            info!(
                "Registered Bevy RGB-D sensor entity={eid} ({w}x{h}, hfov={:.1} deg, near={:.3}, far={:.1})",
                hfov.to_degrees(),
                depth_near,
                if cfg.depth_far > 0.0 { cfg.depth_far } else { cfg.far_clip }
            );
            mgr.sensors.insert(
                eid,
                RegisteredSensor {
                    cfg,
                    cam_entity: Some(cam_ent),
                    color_image: Some(color_handle),
                    color_target_active: true,
                    near_plane,
                    synced_env_map: quality.env_map_cubemap.as_ref().map(|h| h.id()),
                    synced_quality_flags: quality.flags,
                    synced_exposure_bits: quality.exposure_ev.to_bits(),
                    synced_tier: quality.tier,
                },
            );
        } else if kind == SENSOR_KIND_GPU_LIDAR {
            let (lw, lh) = (cfg.width, cfg.height);
            let (hmin, hmax) = (cfg.h_angle_min, cfg.h_angle_max);
            let (vmin, vmax) = (cfg.v_angle_min, cfg.v_angle_max);
            let (rmin, rmax) = (cfg.near_clip, cfg.far_clip);
            info!(
                "Registered Bevy GPU Lidar sensor entity={eid} ({lw}x{lh}, h=[{hmin:.2},{hmax:.2}], v=[{vmin:.2},{vmax:.2}], range=[{rmin:.2},{rmax:.1}])"
            );
            mgr.sensors.insert(
                eid,
                RegisteredSensor {
                    cfg,
                    cam_entity: None,
                    color_image: None,
                    color_target_active: false,
                    near_plane: 0.01,
                    synced_env_map: None,
                    synced_quality_flags: 0,
                    synced_exposure_bits: 0,
                    synced_tier: quality.tier,
                },
            );
        }
    }

    // Only re-apply quality/IBL components to RGB-D cameras when cubemap, flags, tier, or exposure
    // actually change (re-inserting GeneratedEnvironmentMapLight every frame forces a full GPU
    // cubemap PMREM re-prefilter!).
    let cur_env_id = quality.env_map_cubemap.as_ref().map(|h| h.id());
    let cur_flags = quality.flags;
    let cur_exp_bits = quality.exposure_ev.to_bits();
    let cur_tier = quality.tier;
    for (_, s) in mgr.sensors.iter_mut() {
        if let Some(cam_ent) = s.cam_entity {
            if s.synced_env_map != cur_env_id
                || s.synced_quality_flags != cur_flags
                || s.synced_exposure_bits != cur_exp_bits
                || s.synced_tier != cur_tier
            {
                if let Ok(mut ecmd) = commands.get_entity(cam_ent) {
                    apply_sensor_camera_quality(&mut ecmd, &quality, gi.enabled);
                    s.synced_env_map = cur_env_id;
                    s.synced_quality_flags = cur_flags;
                    s.synced_exposure_bits = cur_exp_bits;
                    s.synced_tier = cur_tier;
                }
            }
        }
    }

    // 4. Drain incoming Zenoh triggers into the pending queue (deduplicating stale triggers per sensor).
    // In headless --no-viewport mode once the scene is settled, block briefly on the trigger channel
    // so we wake up immediately when Gazebo fires the next sensor step without churning empty Bevy
    // frames that deactivate cameras and discard prepass/render target caches.
    let all_scenes_loaded = scene_roots
        .iter()
        .all(|sr| asset_server.is_loaded_with_dependencies(sr.0.id()));
    let scene_settled = sync.received_snapshot && all_scenes_loaded && gi.settled();
    if scene_settled {
        mgr.scene_ready_frames = mgr.scene_ready_frames.saturating_add(1);
    } else {
        mgr.scene_ready_frames = 0;
    }

    if let Some(ref rx) = mgr.trig_rx {
        let mut incoming = Vec::new();
        while let Ok(sample) = rx.try_recv() {
            if let Some((hdr, payload)) = parse_header(&sample.data) {
                if hdr.msg_type == MSG_SENSOR_TRIGGER {
                    if let Some((trig, _)) = read_pod::<SensorTriggerWire>(payload, 0) {
                        incoming.push(trig);
                    }
                }
            }
        }
        if incoming.is_empty()
            && mgr.pending_triggers.is_empty()
            && mgr.no_viewport
            && mgr.scene_ready_frames >= 2
        {
            if let Ok(sample) = rx.recv_timeout(Duration::from_millis(8)) {
                if let Some((hdr, payload)) = parse_header(&sample.data) {
                    if hdr.msg_type == MSG_SENSOR_TRIGGER {
                        if let Some((trig, _)) = read_pod::<SensorTriggerWire>(payload, 0) {
                            incoming.push(trig);
                        }
                    }
                }
                // Briefly coalesce sibling triggers emitted on the same Gazebo sim step
                if mgr.sensors.len() > 1 {
                    let coalesce_until = Instant::now() + Duration::from_micros(150);
                    while Instant::now() < coalesce_until {
                        match rx.try_recv() {
                            Ok(sample) => {
                                if let Some((hdr, payload)) = parse_header(&sample.data) {
                                    if hdr.msg_type == MSG_SENSOR_TRIGGER {
                                        if let Some((trig, _)) =
                                            read_pod::<SensorTriggerWire>(payload, 0)
                                        {
                                            incoming.push(trig);
                                        }
                                    }
                                }
                            }
                            Err(_) => std::thread::yield_now(),
                        }
                    }
                }
            }
        }
        for trig in incoming {
            let eid = trig.entity_id;
            // Keep only the newest trigger per sensor if multiple queued up
            mgr.pending_triggers.retain(|t| t.entity_id != eid);
            mgr.pending_triggers.push_back(trig);
        }
    }

    // 5. Wait until scene assets & GI bake are ready before capturing the first sensor frame
    if !scene_settled || mgr.scene_ready_frames < 2 || mgr.pending_triggers.is_empty() {
        for (_, mut cam, _, _, _) in &mut cam_q {
            if cam.is_active {
                cam.is_active = false;
            }
        }
        return;
    }

    // Helper closure to build/reuse the cached TLAS + BLAS payload on demand
    let mesh_count = mesh_instances.iter().count();
    let ensure_tlas_and_blas = |mgr: &mut SensorManager| -> (BlasUploadPayload, u64, Arc<Vec<GpuBvhNode>>, Arc<Vec<GpuInstance>>) {
        let mut need_rebuild = mgr
            .tlas_cache_key
            .map(|(gv, mc, bv)| gv != sync.geometry_version || mc != mesh_count || bv != mgr.blas_version)
            .unwrap_or(true);
        // Ensure all currently loaded meshes have BLAS built (first scan populates blas_cache)
        if need_rebuild {
            let mut raw_instances: Vec<GpuInstance> = Vec::with_capacity(mesh_count);
            let mut prims: Vec<PrimBounds> = Vec::with_capacity(mesh_count);
            for (gtf, mesh3d, _vis) in &mesh_instances {
                let mesh_id = mesh3d.0.id();
                let Some(blas) = mgr.ensure_blas(mesh_id, &meshes) else {
                    continue;
                };
                let world_mat = gtf.to_matrix();
                if world_mat.determinant().abs() < 1e-12 {
                    continue;
                }
                let inv_world = world_mat.inverse();

                let lmin = blas.local_min;
                let lmax = blas.local_max;
                let mut wmin = Vec3::splat(f32::INFINITY);
                let mut wmax = Vec3::splat(f32::NEG_INFINITY);
                for cx in [lmin.x, lmax.x] {
                    for cy in [lmin.y, lmax.y] {
                        for cz in [lmin.z, lmax.z] {
                            let wp = world_mat.transform_point3(Vec3::new(cx, cy, cz));
                            wmin = wmin.min(wp);
                            wmax = wmax.max(wp);
                        }
                    }
                }

                let idx = raw_instances.len();
                raw_instances.push(GpuInstance {
                    inv_world: inv_world.to_cols_array_2d(),
                    blas_node_offset: blas.node_offset,
                    blas_tri_offset: blas.tri_offset,
                    _p0: 0,
                    _p1: 0,
                });
                prims.push(PrimBounds {
                    bmin: wmin,
                    bmax: wmax,
                    centroid: (wmin + wmax) * 0.5,
                    orig_idx: idx,
                });
            }

            let (nodes, ordered) = build_flat_bvh(&mut prims, 2);
            let ordered_instances: Vec<GpuInstance> =
                ordered.into_iter().map(|i| raw_instances[i]).collect();
            mgr.tlas_version = mgr.tlas_version.wrapping_add(1);
            mgr.tlas_arc_nodes = Arc::new(nodes);
            mgr.tlas_arc_instances = Arc::new(ordered_instances);
            mgr.tlas_cache_key = Some((sync.geometry_version, mesh_count, mgr.blas_version));
            need_rebuild = false;
        }
        let _ = need_rebuild;
        if mgr.blas_dirty {
            mgr.blas_arc_nodes = Arc::new(mgr.blas_nodes.clone());
            mgr.blas_arc_tris = Arc::new(mgr.blas_tris.clone());
            mgr.blas_dirty = false;
        }
        let blas_payload = BlasUploadPayload {
            version: mgr.blas_version,
            nodes: mgr.blas_arc_nodes.clone(),
            tris: mgr.blas_arc_tris.clone(),
        };
        (
            blas_payload,
            mgr.tlas_version,
            mgr.tlas_arc_nodes.clone(),
            mgr.tlas_arc_instances.clone(),
        )
    };

    // Fast path: when ONLY GPU Lidar triggers are queued (no RGB-D camera active) and we have
    // Metal RenderDevice/RenderQueue handles, dispatch LIDAR_RAYTRACE_WGSL directly here —
    // completely bypassing Bevy's PostUpdate / Extract / Prepare / Queue / RenderGraph overhead!
    let all_known_lidar = !mgr.pending_triggers.is_empty()
        && mgr.pending_triggers.iter().all(|t| {
            let eid = t.entity_id;
            mgr.sensors
                .get(&eid)
                .is_some_and(|s| s.cfg.kind == SENSOR_KIND_GPU_LIDAR)
        });
    if all_known_lidar {
        if let (Some((render_dev, render_queue)), Some(data_pub)) =
            (gpu_handles.0.get(), mgr.data_pub.clone())
        {
            // Deactivate any previously active sensor cameras once before entering the Lidar loop
            for (_, mut cam, _, _, _) in &mut cam_q {
                if cam.is_active {
                    cam.is_active = false;
                }
            }
            let loop_deadline = Instant::now() + Duration::from_millis(50);
            let lidar_gpu_arc = mgr.lidar_gpu.clone();
            loop {
                let t_start = Instant::now();
                let (blas_payload, tlas_ver, tlas_nodes, tlas_instances) =
                    ensure_tlas_and_blas(&mut mgr);
                let mut jobs = Vec::with_capacity(mgr.pending_triggers.len());
                while let Some(trig) = mgr.pending_triggers.pop_front() {
                    let eid = trig.entity_id;
                    let Some(sensor) = mgr.sensors.get(&eid) else {
                        continue;
                    };
                    if sensor.cfg.kind != SENSOR_KIND_GPU_LIDAR {
                        mgr.pending_triggers.push_front(trig);
                        break;
                    }
                    let pose = trig.pose;
                    let (origin, bx, by, bz) = gz_pose_to_bevy_basis(&pose);
                    let h_count = sensor.cfg.width.max(1);
                    let v_count = sensor.cfg.height.max(1);
                    let h_step = if h_count > 1 {
                        (sensor.cfg.h_angle_max - sensor.cfg.h_angle_min) / (h_count - 1) as f32
                    } else {
                        0.0
                    };
                    let v_step = if v_count > 1 {
                        (sensor.cfg.v_angle_max - sensor.cfg.v_angle_min) / (v_count - 1) as f32
                    } else {
                        0.0
                    };
                    jobs.push(PendingLidarJob {
                        entity_id: eid,
                        seq: trig.seq,
                        sim_time: trig.sim_time,
                        h_count,
                        v_count,
                        origin,
                        basis_x: bx,
                        basis_y: by,
                        basis_z: bz,
                        h_min: sensor.cfg.h_angle_min,
                        h_step,
                        v_min: sensor.cfg.v_angle_min,
                        v_step,
                        range_min: sensor.cfg.near_clip.max(1e-3),
                        range_max: sensor.cfg.far_clip.max(sensor.cfg.near_clip + 0.1),
                        tlas_version: tlas_ver,
                        tlas_nodes: tlas_nodes.clone(),
                        tlas_instances: tlas_instances.clone(),
                        started_at: t_start,
                    });
                }

                if !jobs.is_empty() {
                    if let Ok(mut lgpu) = lidar_gpu_arc.lock() {
                        lgpu.execute_and_publish_direct(
                            render_dev,
                            render_queue,
                            &blas_payload,
                            &jobs,
                            &data_pub,
                        );
                    }
                }

                // In headless --no-viewport mode, stay in the fast loop while no scene/transform
                // events arrive and only Lidar triggers come in (yield every 50 ms to keep ECS fresh).
                if !mgr.no_viewport
                    || !mgr.pending_triggers.is_empty()
                    || sync.has_pending_events()
                    || Instant::now() >= loop_deadline
                {
                    break;
                }
                let Some(rx) = mgr.trig_rx.clone() else {
                    break;
                };
                let Ok(sample) = rx.recv_timeout(Duration::from_millis(8)) else {
                    break;
                };
                let mut got_non_lidar = false;
                let mut process_sample = |sample: ReceivedSample, mgr: &mut SensorManager| {
                    if let Some((hdr, payload)) = parse_header(&sample.data) {
                        if hdr.msg_type == MSG_SENSOR_TRIGGER {
                            if let Some((trig, _)) = read_pod::<SensorTriggerWire>(payload, 0) {
                                let eid = trig.entity_id;
                                if !mgr
                                    .sensors
                                    .get(&eid)
                                    .is_some_and(|s| s.cfg.kind == SENSOR_KIND_GPU_LIDAR)
                                {
                                    got_non_lidar = true;
                                }
                                mgr.pending_triggers.retain(|t| t.entity_id != eid);
                                mgr.pending_triggers.push_back(trig);
                            }
                        }
                    }
                };
                process_sample(sample, &mut mgr);
                while let Ok(more) = rx.try_recv() {
                    process_sample(more, &mut mgr);
                }
                if got_non_lidar || sync.has_pending_events() || mgr.pending_triggers.is_empty() {
                    break;
                }
            }
            if mgr.pending_triggers.is_empty() {
                return;
            }
        }
    }

    // 6. Dispatch pending triggers (at most one per sensor per Bevy frame)
    batch.main_start_at = Some(Instant::now());
    batch.mesh_instance_count = mesh_count;
    let mut deferred = VecDeque::new();
    let mut activated_cams: HashSet<Entity> = HashSet::new();

    while let Some(trig) = mgr.pending_triggers.pop_front() {
        let eid = trig.entity_id;
        let Some(sensor) = mgr.sensors.get(&eid).cloned() else {
            deferred.push_back(trig);
            continue;
        };

        if sensor.cfg.kind == SENSOR_KIND_RGBD_CAMERA {
            let Some(cam_ent) = sensor.cam_entity else {
                continue;
            };
            let Ok((_, mut cam, mut tf, mut target, _)) = cam_q.get_mut(cam_ent) else {
                // Camera entity was just spawned this frame; run next frame once it exists
                deferred.push_back(trig);
                continue;
            };
            let want_rgb = (trig.output_mask & SENSOR_OUT_RGB) != 0;
            let want_depth = (trig.output_mask & SENSOR_OUT_DEPTH) != 0;
            if !want_rgb && !want_depth {
                continue;
            }

            let pose = trig.pose;
            let new_tf = gz_pose_to_bevy_camera_transform(&pose);
            if tf.translation.distance_squared(new_tf.translation) > 1e-10
                || tf.rotation.dot(new_tf.rotation).abs() < 0.999_999_9
            {
                *tf = new_tf;
            }
            if !cam.is_active {
                cam.is_active = true;
            }
            activated_cams.insert(cam_ent);

            // Switch to RenderTarget::None + DepthPrepass only when depth-only is requested
            // (for RGB+Depth, the main opaque pass fills ViewDepthStencilTexture with zero prepass!)
            if want_rgb {
                if !sensor.color_target_active {
                    if let Some(ref handle) = sensor.color_image {
                        *target = RenderTarget::Image(ImageRenderTarget::from(handle.clone()));
                        commands.entity(cam_ent).remove::<DepthPrepass>();
                        if let Some(s) = mgr.sensors.get_mut(&eid) {
                            s.color_target_active = true;
                        }
                    }
                }
            } else if sensor.color_target_active {
                *target = RenderTarget::None {
                    size: UVec2::new(sensor.cfg.width.max(1), sensor.cfg.height.max(1)),
                };
                commands.entity(cam_ent).insert(DepthPrepass);
                if let Some(s) = mgr.sensors.get_mut(&eid) {
                    s.color_target_active = false;
                }
            }

            let depth_near = if sensor.cfg.depth_near > 0.0 {
                sensor.cfg.depth_near
            } else {
                sensor.cfg.near_clip.max(1e-3)
            };
            let depth_far = if sensor.cfg.depth_far > 0.0 {
                sensor.cfg.depth_far
            } else {
                sensor.cfg.far_clip.max(depth_near + 0.1)
            };

            batch.rgbd_jobs.push(PendingRgbdJob {
                entity_id: eid,
                cam_entity: cam_ent,
                color_image_id: if want_rgb {
                    sensor.color_image.as_ref().map(|h| h.id())
                } else {
                    None
                },
                seq: trig.seq,
                sim_time: trig.sim_time,
                width: sensor.cfg.width,
                height: sensor.cfg.height,
                hfov: sensor.cfg.hfov,
                near_plane: sensor.near_plane,
                depth_near,
                depth_far,
                want_rgb,
                want_depth,
                started_at: Instant::now(),
            });
        } else if sensor.cfg.kind == SENSOR_KIND_GPU_LIDAR {
            let started_at = Instant::now();
            let (blas_payload, tlas_ver, tlas_nodes, tlas_instances) =
                ensure_tlas_and_blas(&mut mgr);
            batch.blas_upload = Some(blas_payload);

            let pose = trig.pose;
            let (origin, bx, by, bz) = gz_pose_to_bevy_basis(&pose);
            let h_count = sensor.cfg.width.max(1);
            let v_count = sensor.cfg.height.max(1);
            let h_step = if h_count > 1 {
                (sensor.cfg.h_angle_max - sensor.cfg.h_angle_min) / (h_count - 1) as f32
            } else {
                0.0
            };
            let v_step = if v_count > 1 {
                (sensor.cfg.v_angle_max - sensor.cfg.v_angle_min) / (v_count - 1) as f32
            } else {
                0.0
            };

            batch.lidar_jobs.push(PendingLidarJob {
                entity_id: eid,
                seq: trig.seq,
                sim_time: trig.sim_time,
                h_count,
                v_count,
                origin,
                basis_x: bx,
                basis_y: by,
                basis_z: bz,
                h_min: sensor.cfg.h_angle_min,
                h_step,
                v_min: sensor.cfg.v_angle_min,
                v_step,
                range_min: sensor.cfg.near_clip.max(1e-3),
                range_max: sensor.cfg.far_clip.max(sensor.cfg.near_clip + 0.1),
                tlas_version: tlas_ver,
                tlas_nodes,
                tlas_instances,
                started_at,
            });
        }
    }

    // Deactivate any sensor cameras that were NOT triggered on this frame
    for (ent, mut cam, _, _, _) in &mut cam_q {
        if cam.is_active && !activated_cams.contains(&ent) {
            cam.is_active = false;
        }
    }

    for trig in deferred {
        mgr.pending_triggers.push_back(trig);
    }
    batch.main_done_at = Some(Instant::now());
}

// ---------------------------------------------------------------------------
// Render World GPU compute execution & zero-copy Zenoh SHM publishing
// ---------------------------------------------------------------------------

struct RgbdGpuBuffers {
    width: u32,
    height: u32,
    padded_bpr: u32,
    rgb_staging: wgpu::Buffer,
    depth_params: wgpu::Buffer,
    depth_out: wgpu::Buffer,
    depth_staging: wgpu::Buffer,
}

struct LidarSensorBuffers {
    capacity_rays: u32,
    params_buf: wgpu::Buffer,
    out_gpu: wgpu::Buffer,
    staging: wgpu::Buffer,
}

#[derive(Default)]
struct LidarGpuState {
    layout: Option<wgpu::BindGroupLayout>,
    pipeline: Option<wgpu::ComputePipeline>,

    // Persistent GPU BLAS buffers (re-uploaded only when new Mesh assets load)
    blas_version: u64,
    blas_nodes_buf: Option<wgpu::Buffer>,
    blas_tris_buf: Option<wgpu::Buffer>,

    // Grow-only GPU TLAS buffers (re-uploaded only when tlas_version changes)
    tlas_version: u64,
    tlas_nodes_cap: u64,
    tlas_nodes_buf: Option<wgpu::Buffer>,
    tlas_inst_cap: u64,
    tlas_inst_buf: Option<wgpu::Buffer>,

    // Per-sensor reusable params/output/staging buffers
    sensor_bufs: HashMap<u64, LidarSensorBuffers>,
    pkt_buf: Vec<u8>,
}

impl LidarGpuState {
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
            label: Some("gz_lidar_rt_bgl"),
            entries: &[
                ro_storage(0),
                ro_storage(1),
                ro_storage(2),
                ro_storage(3),
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 5,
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
            label: Some("gz_lidar_rt_pl"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let shader = dev.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("gz_lidar_rt_wgsl"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(LIDAR_RAYTRACE_WGSL)),
        });
        let pipeline = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("gz_lidar_rt_pipeline"),
            layout: Some(&pl_layout),
            module: &shader,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        self.layout = Some(layout);
        self.pipeline = Some(pipeline);
    }

    fn ensure_blas_uploaded(
        &mut self,
        dev: &wgpu::Device,
        queue: &wgpu::Queue,
        upload: &BlasUploadPayload,
    ) {
        if self.blas_nodes_buf.is_some() && self.blas_version == upload.version {
            return;
        }
        let dummy_node = [GpuBvhNode::zeroed()];
        let nodes_bytes = if upload.nodes.is_empty() {
            bytemuck::cast_slice(&dummy_node)
        } else {
            bytemuck::cast_slice(&upload.nodes)
        };
        let dummy_tri = [GpuTri::zeroed()];
        let tris_bytes = if upload.tris.is_empty() {
            bytemuck::cast_slice(&dummy_tri)
        } else {
            bytemuck::cast_slice(&upload.tris)
        };

        let nb = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_lidar_blas_nodes"),
            size: nodes_bytes.len() as u64,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&nb, 0, nodes_bytes);

        let tb = dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gz_lidar_blas_tris"),
            size: tris_bytes.len() as u64,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        queue.write_buffer(&tb, 0, tris_bytes);

        self.blas_nodes_buf = Some(nb);
        self.blas_tris_buf = Some(tb);
        self.blas_version = upload.version;
    }

    fn ensure_tlas_uploaded(
        &mut self,
        dev: &wgpu::Device,
        queue: &wgpu::Queue,
        tlas_version: u64,
        tlas_nodes: &[GpuBvhNode],
        tlas_instances: &[GpuInstance],
    ) {
        if self.tlas_nodes_buf.is_some() && self.tlas_version == tlas_version {
            return;
        }
        let dummy_node = [GpuBvhNode::zeroed()];
        let nodes_bytes = if tlas_nodes.is_empty() {
            bytemuck::cast_slice(&dummy_node)
        } else {
            bytemuck::cast_slice(tlas_nodes)
        };
        let dummy_inst = [GpuInstance::zeroed()];
        let inst_bytes = if tlas_instances.is_empty() {
            bytemuck::cast_slice(&dummy_inst)
        } else {
            bytemuck::cast_slice(tlas_instances)
        };

        let need_n = (nodes_bytes.len().max(16)) as u64;
        if self.tlas_nodes_buf.is_none() || self.tlas_nodes_cap < need_n {
            let cap = need_n.next_power_of_two().max(1024);
            self.tlas_nodes_buf = Some(dev.create_buffer(&wgpu::BufferDescriptor {
                label: Some("gz_lidar_tlas_nodes"),
                size: cap,
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            }));
            self.tlas_nodes_cap = cap;
        }
        queue.write_buffer(self.tlas_nodes_buf.as_ref().unwrap(), 0, nodes_bytes);

        let need_i = (inst_bytes.len().max(16)) as u64;
        if self.tlas_inst_buf.is_none() || self.tlas_inst_cap < need_i {
            let cap = need_i.next_power_of_two().max(1024);
            self.tlas_inst_buf = Some(dev.create_buffer(&wgpu::BufferDescriptor {
                label: Some("gz_lidar_tlas_insts"),
                size: cap,
                usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            }));
            self.tlas_inst_cap = cap;
        }
        queue.write_buffer(self.tlas_inst_buf.as_ref().unwrap(), 0, inst_bytes);
        self.tlas_version = tlas_version;
    }

    fn encode_jobs(
        &mut self,
        dev: &wgpu::Device,
        queue: &wgpu::Queue,
        encoder: &mut wgpu::CommandEncoder,
        blas: Option<&BlasUploadPayload>,
        jobs: &[PendingLidarJob],
    ) -> Vec<(PendingLidarJob, wgpu::Buffer)> {
        if jobs.is_empty() {
            return Vec::new();
        }
        self.ensure_pipeline(dev);
        if let Some(upload) = blas {
            self.ensure_blas_uploaded(dev, queue, upload);
        } else if self.blas_nodes_buf.is_none() {
            let empty = BlasUploadPayload {
                version: 0,
                nodes: Arc::new(Vec::new()),
                tris: Arc::new(Vec::new()),
            };
            self.ensure_blas_uploaded(dev, queue, &empty);
        }

        let mut readbacks = Vec::with_capacity(jobs.len());
        for job in jobs {
            self.ensure_tlas_uploaded(
                dev,
                queue,
                job.tlas_version,
                &job.tlas_nodes,
                &job.tlas_instances,
            );

            let total_rays = (job.h_count * job.v_count).max(1);
            let out_bytes = (total_rays as u64) * 4;
            let entry = self.sensor_bufs.entry(job.entity_id).or_insert_with(|| {
                let cap_rays = total_rays.next_power_of_two().max(1024);
                let cap_bytes = (cap_rays as u64) * 4;
                LidarSensorBuffers {
                    capacity_rays: cap_rays,
                    params_buf: dev.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("gz_lidar_params"),
                        size: std::mem::size_of::<LidarParams>() as u64,
                        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                        mapped_at_creation: false,
                    }),
                    out_gpu: dev.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("gz_lidar_out"),
                        size: cap_bytes,
                        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
                        mapped_at_creation: false,
                    }),
                    staging: dev.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("gz_lidar_staging"),
                        size: cap_bytes,
                        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                        mapped_at_creation: false,
                    }),
                }
            });
            if entry.capacity_rays < total_rays {
                let cap_rays = total_rays.next_power_of_two();
                let cap_bytes = (cap_rays as u64) * 4;
                entry.capacity_rays = cap_rays;
                entry.out_gpu = dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("gz_lidar_out"),
                    size: cap_bytes,
                    usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
                    mapped_at_creation: false,
                });
                entry.staging = dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("gz_lidar_staging"),
                    size: cap_bytes,
                    usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                    mapped_at_creation: false,
                });
            }

            let params = LidarParams {
                origin: job.origin.to_array(),
                range_min: job.range_min,
                basis_x: job.basis_x.to_array(),
                range_max: job.range_max,
                basis_y: job.basis_y.to_array(),
                h_min: job.h_min,
                basis_z: job.basis_z.to_array(),
                h_step: job.h_step,
                h_count: job.h_count,
                v_count: job.v_count,
                v_min: job.v_min,
                v_step: job.v_step,
                tlas_node_count: job.tlas_nodes.len() as u32,
                _p0: 0,
                _p1: 0,
                _p2: 0,
            };
            queue.write_buffer(&entry.params_buf, 0, bytemuck::bytes_of(&params));

            let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("gz_lidar_rt_bg"),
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
                        resource: entry.params_buf.as_entire_binding(),
                    },
                    wgpu::BindGroupEntry {
                        binding: 5,
                        resource: entry.out_gpu.as_entire_binding(),
                    },
                ],
            });
            {
                let mut cpass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                    label: Some("gz_lidar_rt_pass"),
                    timestamp_writes: None,
                });
                cpass.set_pipeline(self.pipeline.as_ref().unwrap());
                cpass.set_bind_group(0, &bg, &[]);
                cpass.dispatch_workgroups(total_rays.div_ceil(64), 1, 1);
            }
            encoder.copy_buffer_to_buffer(&entry.out_gpu, 0, &entry.staging, 0, out_bytes);
            readbacks.push((job.clone(), entry.staging.clone()));
        }
        readbacks
    }

    fn execute_and_publish_direct(
        &mut self,
        render_dev: &RenderDevice,
        render_queue: &RenderQueue,
        blas: &BlasUploadPayload,
        jobs: &[PendingLidarJob],
        data_pub: &ZenohPublisher,
    ) {
        let t_enc = Instant::now();
        let dev = render_dev.wgpu_device();
        let queue: &wgpu::Queue = render_queue;
        let mut encoder = dev.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("gz_lidar_direct_encoder"),
        });
        let readbacks = self.encode_jobs(dev, queue, &mut encoder, Some(blas), jobs);
        if readbacks.is_empty() {
            return;
        }
        let t_sub = Instant::now();
        queue.submit(std::iter::once(encoder.finish()));

        for (job, buf) in &readbacks {
            let depth_bytes = (job.h_count as u64) * (job.v_count as u64) * 4;
            buf.slice(..depth_bytes)
                .map_async(wgpu::MapMode::Read, |_| {});
        }
        let _ = render_dev.poll(wgpu::PollType::Wait {
            submission_index: None,
            timeout: Some(Duration::from_millis(2000)),
        });
        let t_poll = Instant::now();

        for (job, buf) in readbacks {
            let w = job.h_count;
            let h = job.v_count;
            let depth_bytes = w * h * 4;
            let render_ms = job.started_at.elapsed().as_secs_f32() * 1000.0;
            let sd = SensorDataWire {
                entity_id: job.entity_id,
                seq: job.seq,
                sim_time: job.sim_time,
                kind: SENSOR_KIND_GPU_LIDAR,
                has_rgb: 0,
                has_depth: 1,
                has_intensity: 0,
                width: w,
                height: h,
                render_ms,
                rgb_bytes: 0,
                depth_bytes,
                intensity_bytes: 0,
                _pad: 0,
            };
            let payload_len = std::mem::size_of::<SensorDataWire>() + depth_bytes as usize;
            let msg_hdr = MsgHeader {
                magic: PROTOCOL_MAGIC,
                version: PROTOCOL_VERSION,
                msg_type: MSG_SENSOR_DATA,
                count: 1,
                payload_bytes: payload_len as u32,
            };
            self.pkt_buf.clear();
            self.pkt_buf
                .reserve(std::mem::size_of::<MsgHeader>() + payload_len);
            self.pkt_buf.extend_from_slice(bytemuck::bytes_of(&msg_hdr));
            self.pkt_buf.extend_from_slice(bytemuck::bytes_of(&sd));
            if let Ok(mapped) = buf.slice(..(depth_bytes as u64)).get_mapped_range() {
                self.pkt_buf.extend_from_slice(&mapped);
            }
            buf.unmap();
            data_pub.publish(&self.pkt_buf, true);
        }

        if std::env::var_os("GZ_BEVY_PROFILE").is_some() {
            let t_end = Instant::now();
            info!(
                "[BevySensorProfile] direct_lidar={} | encode={:.2}ms gpu_poll={:.2}ms pack+pub={:.2}ms | total={:.2}ms",
                jobs.len(),
                t_sub.saturating_duration_since(t_enc).as_secs_f32() * 1000.0,
                t_poll.saturating_duration_since(t_sub).as_secs_f32() * 1000.0,
                t_end.saturating_duration_since(t_poll).as_secs_f32() * 1000.0,
                t_end.saturating_duration_since(jobs[0].started_at).as_secs_f32() * 1000.0,
            );
        }
    }
}

#[derive(Resource)]
struct SensorGpuPipelines {
    rgbd_layout: Option<wgpu::BindGroupLayout>,
    rgbd_pipeline: Option<wgpu::ComputePipeline>,
    rgbd_bufs: HashMap<u64, RgbdGpuBuffers>,
    lidar_gpu: Arc<Mutex<LidarGpuState>>,
    pkt_buf: Vec<u8>,
}

impl SensorGpuPipelines {
    fn new(lidar_gpu: Arc<Mutex<LidarGpuState>>) -> Self {
        Self {
            rgbd_layout: None,
            rgbd_pipeline: None,
            rgbd_bufs: HashMap::new(),
            lidar_gpu,
            pkt_buf: Vec::new(),
        }
    }

    fn ensure_rgbd(&mut self, dev: &wgpu::Device) {
        if self.rgbd_pipeline.is_some() {
            return;
        }
        let layout = dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("gz_rgbd_depth_bgl"),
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
            label: Some("gz_rgbd_depth_pl"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let shader = dev.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("gz_rgbd_depth_wgsl"),
            source: wgpu::ShaderSource::Wgsl(Cow::Borrowed(RGBD_DEPTH_WGSL)),
        });
        let pipeline = dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("gz_rgbd_depth_pipeline"),
            layout: Some(&pl_layout),
            module: &shader,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        self.rgbd_layout = Some(layout);
        self.rgbd_pipeline = Some(pipeline);
    }

    fn get_or_create_rgbd_bufs(
        &mut self,
        dev: &wgpu::Device,
        entity_id: u64,
        width: u32,
        height: u32,
    ) -> &RgbdGpuBuffers {
        let needs_new = self
            .rgbd_bufs
            .get(&entity_id)
            .map(|b| b.width != width || b.height != height)
            .unwrap_or(true);
        if needs_new {
            let padded_bpr = align_to_256(width * 4);
            let depth_bytes = (width as u64) * (height as u64) * 4;
            let bufs = RgbdGpuBuffers {
                width,
                height,
                padded_bpr,
                rgb_staging: dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("gz_rgbd_rgb_staging"),
                    size: (padded_bpr as u64) * (height as u64),
                    usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                    mapped_at_creation: false,
                }),
                depth_params: dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("gz_rgbd_params"),
                    size: std::mem::size_of::<RgbdDepthParams>() as u64,
                    usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                }),
                depth_out: dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("gz_rgbd_depth_out"),
                    size: depth_bytes,
                    usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
                    mapped_at_creation: false,
                }),
                depth_staging: dev.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("gz_rgbd_depth_staging"),
                    size: depth_bytes,
                    usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                    mapped_at_creation: false,
                }),
            };
            self.rgbd_bufs.insert(entity_id, bufs);
        }
        self.rgbd_bufs.get(&entity_id).unwrap()
    }
}

fn align_to_256(n: u32) -> u32 {
    (n + 255) & !255
}

fn capture_gpu_handles_system(
    shared: Res<SharedGpuHandles>,
    render_device: Res<RenderDevice>,
    render_queue: Res<RenderQueue>,
) {
    if shared.0.get().is_none() {
        let _ = shared.0.set((render_device.clone(), render_queue.clone()));
    }
}

fn execute_sensors_render_system(
    batch: Option<Res<ExtractedSensorBatch>>,
    mut gpu: ResMut<SensorGpuPipelines>,
    render_device: Res<RenderDevice>,
    render_queue: Res<RenderQueue>,
    gpu_images: Res<RenderAssets<GpuImage>>,
    views: Query<(
        MainEntity,
        Option<&ViewDepthStencilTexture>,
        Option<&ViewPrepassTextures>,
    )>,
) {
    let Some(batch) = batch else {
        return;
    };
    if batch.rgbd_jobs.is_empty() && batch.lidar_jobs.is_empty() {
        return;
    }
    let Some(ref data_pub) = batch.data_pub else {
        return;
    };

    let t_render_enter = Instant::now();
    let dev = render_device.wgpu_device();
    let queue: &wgpu::Queue = &render_queue;

    struct RgbdReadback {
        job: PendingRgbdJob,
        rgb_buf: Option<(wgpu::Buffer, u32)>,
        depth_buf: Option<wgpu::Buffer>,
    }

    let mut rgbd_readbacks: Vec<RgbdReadback> = Vec::with_capacity(batch.rgbd_jobs.len());
    let mut encoder = dev.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("gz_sensors_encoder"),
    });

    // 1. Encode RGB-D depth linearization (reading ViewDepthStencilTexture directly — zero DepthPrepass!)
    //    and cached staging readback copies.
    if !batch.rgbd_jobs.is_empty() {
        gpu.ensure_rgbd(dev);
        for job in &batch.rgbd_jobs {
            // Prepare cached per-sensor buffers (cloned wgpu::Buffer handles are cheap Arc bumps)
            let (rgb_staging, padded_bpr, depth_params, depth_out, depth_staging) = {
                let bufs = gpu.get_or_create_rgbd_bufs(dev, job.entity_id, job.width, job.height);
                (
                    bufs.rgb_staging.clone(),
                    bufs.padded_bpr,
                    bufs.depth_params.clone(),
                    bufs.depth_out.clone(),
                    bufs.depth_staging.clone(),
                )
            };

            let mut rgb_buf = None;
            if job.want_rgb {
                if let Some(img_id) = job.color_image_id {
                    if let Some(gpu_img) = gpu_images.get(img_id) {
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
                }
            }

            let mut depth_buf = None;
            if job.want_depth {
                // Prefer the main opaque pass's ViewDepthStencilTexture (zero prepass!);
                // fall back to ViewPrepassTextures if running depth-only with RenderTarget::None.
                let mut depth_view: Option<&wgpu::TextureView> = None;
                for (main_ent, view_depth, prepass) in &views {
                    if main_ent == job.cam_entity {
                        if let Some(vd) = view_depth {
                            depth_view = Some(&vd.attachment.texture.default_view);
                        } else if let Some(pp) = prepass {
                            if let Some(v) = pp.depth_only_view() {
                                depth_view = Some(v);
                            }
                        }
                        break;
                    }
                }
                if let Some(dv) = depth_view {
                    let fx = (job.width as f32) / (2.0 * (job.hfov * 0.5).tan());
                    let params = RgbdDepthParams {
                        width: job.width,
                        height: job.height,
                        near_plane: job.near_plane,
                        depth_near: job.depth_near,
                        depth_far_sq: job.depth_far * job.depth_far,
                        fx,
                        fy: fx,
                        cx: job.width as f32 * 0.5,
                        cy: job.height as f32 * 0.5,
                        _p0: 0.0,
                        _p1: 0.0,
                        _p2: 0.0,
                    };
                    queue.write_buffer(&depth_params, 0, bytemuck::bytes_of(&params));
                    let depth_bytes = (job.width as u64) * (job.height as u64) * 4;
                    let bg = dev.create_bind_group(&wgpu::BindGroupDescriptor {
                        label: Some("gz_rgbd_depth_bg"),
                        layout: gpu.rgbd_layout.as_ref().unwrap(),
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
                            label: Some("gz_rgbd_depth_pass"),
                            timestamp_writes: None,
                        });
                        cpass.set_pipeline(gpu.rgbd_pipeline.as_ref().unwrap());
                        cpass.set_bind_group(0, &bg, &[]);
                        cpass.dispatch_workgroups(job.width.div_ceil(8), job.height.div_ceil(8), 1);
                    }
                    encoder.copy_buffer_to_buffer(&depth_out, 0, &depth_staging, 0, depth_bytes);
                    depth_buf = Some(depth_staging);
                }
            }

            if rgb_buf.is_some() || depth_buf.is_some() {
                rgbd_readbacks.push(RgbdReadback {
                    job: job.clone(),
                    rgb_buf,
                    depth_buf,
                });
            }
        }
    }

    // 2. Encode GPU Lidar BLAS+TLAS compute raytracing (batched into the same Metal submission)
    let lidar_readbacks = if !batch.lidar_jobs.is_empty() {
        if let Ok(mut lgpu) = gpu.lidar_gpu.lock() {
            lgpu.encode_jobs(
                dev,
                queue,
                &mut encoder,
                batch.blas_upload.as_ref(),
                &batch.lidar_jobs,
            )
        } else {
            Vec::new()
        }
    } else {
        Vec::new()
    };

    if rgbd_readbacks.is_empty() && lidar_readbacks.is_empty() {
        return;
    }

    // 3. Submit all sensor compute + readback copies and wait ONCE on Metal GPU
    let t_after_encode = Instant::now();
    queue.submit(std::iter::once(encoder.finish()));

    for rb in &rgbd_readbacks {
        if let Some((ref buf, _)) = rb.rgb_buf {
            buf.slice(..).map_async(wgpu::MapMode::Read, |_| {});
        }
        if let Some(ref buf) = rb.depth_buf {
            buf.slice(..).map_async(wgpu::MapMode::Read, |_| {});
        }
    }
    for (job, buf) in &lidar_readbacks {
        let depth_bytes = (job.h_count as u64) * (job.v_count as u64) * 4;
        buf.slice(..depth_bytes)
            .map_async(wgpu::MapMode::Read, |_| {});
    }

    let _ = render_device.poll(wgpu::PollType::Wait {
        submission_index: None,
        timeout: Some(Duration::from_millis(2000)),
    });
    let t_after_poll = Instant::now();

    // 4. Pack and publish each completed sensor frame over Zenoh POSIX SHM
    let hdr_bytes = std::mem::size_of::<MsgHeader>();
    let sd_bytes = std::mem::size_of::<SensorDataWire>();
    let prefix_bytes = hdr_bytes + sd_bytes;

    for rb in rgbd_readbacks {
        let w = rb.job.width;
        let h = rb.job.height;
        let rgb_bytes = if rb.rgb_buf.is_some() { w * h * 3 } else { 0 };
        let depth_bytes = if rb.depth_buf.is_some() { w * h * 4 } else { 0 };
        let render_ms = rb.job.started_at.elapsed().as_secs_f32() * 1000.0;

        let sd = SensorDataWire {
            entity_id: rb.job.entity_id,
            seq: rb.job.seq,
            sim_time: rb.job.sim_time,
            kind: SENSOR_KIND_RGBD_CAMERA,
            has_rgb: if rgb_bytes > 0 { 1 } else { 0 },
            has_depth: if depth_bytes > 0 { 1 } else { 0 },
            has_intensity: 0,
            width: w,
            height: h,
            render_ms,
            rgb_bytes,
            depth_bytes,
            intensity_bytes: 0,
            _pad: 0,
        };
        let payload_len = sd_bytes + rgb_bytes as usize + depth_bytes as usize;
        let msg_hdr = MsgHeader {
            magic: PROTOCOL_MAGIC,
            version: PROTOCOL_VERSION,
            msg_type: MSG_SENSOR_DATA,
            count: 1,
            payload_bytes: payload_len as u32,
        };

        let total_len = prefix_bytes + rgb_bytes as usize + depth_bytes as usize;
        gpu.pkt_buf.resize(total_len, 0);
        gpu.pkt_buf[..hdr_bytes].copy_from_slice(bytemuck::bytes_of(&msg_hdr));
        gpu.pkt_buf[hdr_bytes..prefix_bytes].copy_from_slice(bytemuck::bytes_of(&sd));

        if let Some((ref buf, padded_bpr)) = rb.rgb_buf {
            if let Ok(mapped) = buf.slice(..).get_mapped_range() {
                let bpr = padded_bpr as usize;
                let row_w = w as usize;
                let dst_all = &mut gpu.pkt_buf[prefix_bytes..prefix_bytes + rgb_bytes as usize];
                for (y, dst_row) in dst_all.chunks_exact_mut(row_w * 3).enumerate() {
                    let src_row = &mapped[y * bpr..y * bpr + row_w * 4];
                    for (src_px, dst_px) in src_row.chunks_exact(4).zip(dst_row.chunks_exact_mut(3))
                    {
                        dst_px[0] = src_px[0];
                        dst_px[1] = src_px[1];
                        dst_px[2] = src_px[2];
                    }
                }
            }
            buf.unmap();
        }
        if let Some(ref buf) = rb.depth_buf {
            if let Ok(mapped) = buf.slice(..).get_mapped_range() {
                let d_off = prefix_bytes + rgb_bytes as usize;
                gpu.pkt_buf[d_off..d_off + depth_bytes as usize]
                    .copy_from_slice(&mapped[..depth_bytes as usize]);
            }
            buf.unmap();
        }

        data_pub.publish(&gpu.pkt_buf, true);
    }

    for (job, buf) in lidar_readbacks {
        let w = job.h_count;
        let h = job.v_count;
        let depth_bytes = w * h * 4;
        let render_ms = job.started_at.elapsed().as_secs_f32() * 1000.0;

        let sd = SensorDataWire {
            entity_id: job.entity_id,
            seq: job.seq,
            sim_time: job.sim_time,
            kind: SENSOR_KIND_GPU_LIDAR,
            has_rgb: 0,
            has_depth: 1,
            has_intensity: 0,
            width: w,
            height: h,
            render_ms,
            rgb_bytes: 0,
            depth_bytes,
            intensity_bytes: 0,
            _pad: 0,
        };
        let payload_len = sd_bytes + depth_bytes as usize;
        let msg_hdr = MsgHeader {
            magic: PROTOCOL_MAGIC,
            version: PROTOCOL_VERSION,
            msg_type: MSG_SENSOR_DATA,
            count: 1,
            payload_bytes: payload_len as u32,
        };

        let total_len = prefix_bytes + depth_bytes as usize;
        gpu.pkt_buf.resize(total_len, 0);
        gpu.pkt_buf[..hdr_bytes].copy_from_slice(bytemuck::bytes_of(&msg_hdr));
        gpu.pkt_buf[hdr_bytes..prefix_bytes].copy_from_slice(bytemuck::bytes_of(&sd));

        if let Ok(mapped) = buf.slice(..(depth_bytes as u64)).get_mapped_range() {
            gpu.pkt_buf[prefix_bytes..total_len].copy_from_slice(&mapped);
        }
        buf.unmap();

        data_pub.publish(&gpu.pkt_buf, true);
    }

    if std::env::var_os("GZ_BEVY_PROFILE").is_some() {
        let t_end = Instant::now();
        let main_ms = match (batch.main_start_at, batch.main_done_at) {
            (Some(s), Some(e)) => e.saturating_duration_since(s).as_secs_f32() * 1000.0,
            _ => 0.0,
        };
        let graph_ms = batch
            .main_done_at
            .map(|e| t_render_enter.saturating_duration_since(e).as_secs_f32() * 1000.0)
            .unwrap_or(0.0);
        let encode_ms = t_after_encode.saturating_duration_since(t_render_enter).as_secs_f32() * 1000.0;
        let poll_ms = t_after_poll.saturating_duration_since(t_after_encode).as_secs_f32() * 1000.0;
        let pack_ms = t_end.saturating_duration_since(t_after_poll).as_secs_f32() * 1000.0;
        let total_ms = batch
            .main_start_at
            .map(|s| t_end.saturating_duration_since(s).as_secs_f32() * 1000.0)
            .unwrap_or(0.0);
        info!(
            "[BevySensorProfile] meshes={} rgbd={} lidar={} | main={:.2}ms graph+extract={:.2}ms encode={:.2}ms gpu_poll={:.2}ms pack+pub={:.2}ms | total={:.2}ms",
            batch.mesh_instance_count,
            batch.rgbd_jobs.len(),
            batch.lidar_jobs.len(),
            main_ms,
            graph_ms,
            encode_ms,
            poll_ms,
            pack_ms,
            total_ms,
        );
    }
}

// ---------------------------------------------------------------------------
// Bevy Plugin
// ---------------------------------------------------------------------------

pub struct ExternalSensorsPlugin;

impl Plugin for ExternalSensorsPlugin {
    fn build(&self, app: &mut App) {
        let (data_pub, lidar_gpu) = {
            let mgr = app.world().get_resource::<SensorManager>();
            (
                mgr.and_then(|m| m.data_pub.clone()),
                mgr.map(|m| m.lidar_gpu.clone())
                    .unwrap_or_else(|| Arc::new(Mutex::new(LidarGpuState::default()))),
            )
        };
        let shared_gpu = SharedGpuHandles::default();

        app.insert_resource(shared_gpu.clone())
            .insert_resource(ExtractedSensorBatch {
                data_pub,
                blas_upload: None,
                rgbd_jobs: Vec::new(),
                lidar_jobs: Vec::new(),
                main_start_at: None,
                main_done_at: None,
                mesh_instance_count: 0,
            })
            .add_plugins(ExtractResourcePlugin::<ExtractedSensorBatch>::default());

        if let Some(render_app) = app.get_sub_app_mut(RenderApp) {
            render_app
                .insert_resource(shared_gpu)
                .insert_resource(SensorGpuPipelines::new(lidar_gpu))
                .add_systems(Render, capture_gpu_handles_system)
                .add_systems(
                    RenderGraph,
                    execute_sensors_render_system.in_set(RenderGraphSystems::Finish),
                );
        }
    }
}
