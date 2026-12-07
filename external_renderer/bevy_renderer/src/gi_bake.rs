#![cfg_attr(target_arch = "wasm32", allow(dead_code))]

//! Baked diffuse global illumination.
//!
//! Image-based lighting has no visibility term: it lights the inside of a
//! building as brightly as an open field, and it cannot produce light bounced
//! off sunlit surfaces. A path tracer gets both from its ray casts. This module
//! closes most of that gap for static geometry by ray casting the scene on the
//! CPU once it has finished loading and storing the result in an irradiance
//! volume, which Bevy then samples while rendering at no extra cost:
//!
//! * sky light only arrives through openings the rays can actually see, and
//! * light from directional, spot and point lights is followed for several
//!   diffuse bounces, so a wall next to a sunlit floor picks up its colour.
//!
//! The bake runs on worker threads and is redone when the lights or the set of
//! visuals change. Moving objects are lit by the volume but do not update it.
//!
//! Surfaces are shaded with one average colour per material, which is enough
//! for the low-frequency lighting an irradiance volume can represent.

use std::collections::HashMap;
use std::f32::consts::PI;
use std::hash::{Hash, Hasher};
use std::sync::Arc;

use bevy::platform::time::Instant;

use bevy::asset::RenderAssetUsages;
use bevy::light::{
    DirectionalLight, GeneratedEnvironmentMapLight, IrradianceVolume, LightProbe,
    ParallaxCorrection, PointLight, SpotLight,
};
use bevy::mesh::{Indices, PrimitiveTopology, VertexAttributeValues};
use bevy::pbr::ScreenSpaceAmbientOcclusion;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use crossbeam_channel::{Receiver, bounded};

use crate::env_map::{
    SkyEquirect, bevy_to_gz_dir, cube_face_dir, cubemap_image_from_rgba16f, f32_to_f16_bits,
};
use crate::protocol::QUALITY_IBL;
use crate::quality::{QualityState, SSAO_RADIUS};
use crate::scene_sync::SceneSyncState;
use crate::sun_shadows::{SunDisc, SunSample};

/// Rays cast from every probe position.
const RAYS_PER_PROBE: usize = 256;
/// Diffuse bounces followed for indirect light (Cycles' default diffuse limit is 4).
const INDIRECT_BOUNCES: usize = 4;
const TARGET_CELLS_ON_LONGEST_AXIS: f32 = 40.0;
const MIN_CELL_SIZE: f32 = 0.4;
const MAX_CELL_SIZE: f32 = 3.0;
const MAX_VOXELS: usize = 24_000;
/// Margin around the scene bounds so surfaces on the boundary are inside the volume.
const VOLUME_PADDING: f32 = 0.6;
/// Probes that see this fraction of back faces are inside or behind geometry.
const BACKFACE_INVALID_FRACTION: f32 = 0.2;
/// Frames the scene must stay unchanged before a bake starts.
const SETTLE_FRAMES: u32 = 30;
/// Give up waiting for assets that never finish loading after this long.
const ASSET_WAIT_TIMEOUT_SECS: f32 = 20.0;
/// Stored texel value times this is radiance in cd/m^2 (keeps f16 texels in range).
const VOLUME_SCALE: f32 = 1000.0;
const SHADOW_BIAS: f32 = 2e-3;
/// Face size of the ray traced reflection cubemap.
const REFLECTION_FACE_SIZE: u32 = 128;
/// Rays cast for a lobe that is gathered in front of a nearby surface.
const RAYS_PER_RELOCATED_LOBE: usize = 96;
/// How far in front of that surface the gather starts.
const RELOCATE_OFFSET: f32 = 0.03;
/// Materials emitting less than this (cd/m^2) are not treated as light sources.
const MIN_EMITTER_NITS: f32 = 5.0;
/// Emissive triangles are merged into patches of about this size (metres).
const EMITTER_PATCH_SIZE: f32 = 0.3;
const MAX_EMITTER_PATCHES: usize = 2048;
/// Emitter contributions below this (cd/m^2) are skipped before testing visibility.
const EMITTER_CUTOFF_NITS: f32 = 0.02;
/// No surface returns more than this share of the light it receives.
const MAX_REFLECTANCE: f32 = 0.97;
/// Reach of screen-space ambient occlusion relative to the probe spacing.
const AO_RADIUS_PER_CELL: f32 = 0.75;
const MIN_AO_RADIUS: f32 = 0.15;
/// Minimum scene bounding-box extent (metres) along every axis to treat the scene as an
/// enclosed interior room eligible for a single parallax-corrected reflection probe.
const REFLECTION_PROBE_MIN_ROOM_EXTENT: f32 = 2.5;
/// Minimum nearest-surface clearance (metres) around the reflection probe origin so it
/// never spawns inside a hollow prop/helmet or flush against geometry.
const REFLECTION_PROBE_MIN_CLEARANCE: f32 = 0.75;
/// Maximum median sky visibility (both full-sphere and upper hemisphere) among interior
/// open voxels for a scene to qualify as an enclosed interior room. Open studio,
/// tabletop, and outdoor scenes exceed this and keep the view's crisp HDRI reflections
/// while `IrradianceVolume` provides baked diffuse GI + sky occlusion.
const REFLECTION_PROBE_MAX_SKY_FRACTION: f32 = 0.25;

#[derive(Clone, Copy)]
struct Tri {
    v0: Vec3,
    e1: Vec3,
    e2: Vec3,
    /// Unit geometric normal of the counter-clockwise (front) side.
    n: Vec3,
    mat: u32,
}

#[derive(Clone, Copy)]
struct BakeMaterial {
    /// Diffuse reflectance of the non-metallic part, linear RGB.
    diffuse: Vec3,
    /// Specular reflectance at normal incidence, linear RGB.
    f0: Vec3,
    /// Share of evenly arriving light that leaves the surface again, diffusely
    /// or as a reflection. Bounced light is scaled by this.
    albedo: Vec3,
    /// Emitted radiance in cd/m^2.
    emissive: Vec3,
    two_sided: bool,
}

impl BakeMaterial {
    fn new(diffuse: Vec3, f0: Vec3, emissive: Vec3, two_sided: bool) -> Self {
        // Fresnel reflectance averaged over a cosine-weighted hemisphere.
        let f_avg = f0 + (Vec3::ONE - f0) / 21.0;
        Self {
            diffuse,
            f0,
            albedo: Self::reflectance(diffuse, f_avg),
            emissive,
            two_sided,
        }
    }

    /// Reflected share of light when a fraction `fresnel` of it is mirrored at
    /// the surface and the rest reaches the diffuse layer underneath.
    ///
    /// A path tracer bounces both parts on through the scene. Leaving the
    /// mirrored part out makes dark and metallic surfaces swallow light: a floor
    /// with 15% diffuse reflectance returns about a quarter more than that.
    /// (The reflection is redistributed evenly here, like the diffuse part.)
    fn reflectance(diffuse: Vec3, fresnel: Vec3) -> Vec3 {
        (fresnel + (Vec3::ONE - fresnel) * diffuse).clamp(Vec3::ZERO, Vec3::splat(MAX_REFLECTANCE))
    }

    /// Reflected share of light arriving at `cos_incidence` to the normal.
    fn reflectance_at(&self, cos_incidence: f32) -> Vec3 {
        let grazing = (1.0 - cos_incidence.clamp(0.0, 1.0)).powi(5);
        Self::reflectance(self.diffuse, self.f0 + (Vec3::ONE - self.f0) * grazing)
    }
}

#[derive(Clone, Copy)]
enum BakeLight {
    Directional {
        to_light: Vec3,
        /// RGB illuminance on a surface facing the light, in lux.
        illuminance: Vec3,
    },
    Punctual {
        pos: Vec3,
        /// RGB luminous intensity in candela.
        intensity: Vec3,
        inv_range_sq: f32,
        /// `(direction, scale, offset)` of the cone for spot lights.
        spot: Option<(Vec3, f32, f32)>,
    },
}

/// A patch of emissive surface, lit from explicitly instead of by chance.
///
/// Light fixtures are small and very bright, so probe rays that happen to hit one
/// would make neighbouring probes disagree wildly (blotchy walls). Connecting every
/// probe to every emitter patch gives a smooth, noise-free result instead.
#[derive(Clone, Copy)]
struct Emitter {
    pos: Vec3,
    /// Area-weighted mean normal of the patch.
    normal: Vec3,
    /// 1 for a flat patch, towards 0 when its faces point in all directions (a tube or bulb).
    flatness: f32,
    area: f32,
    /// Emitted radiance in cd/m^2.
    radiance: Vec3,
    two_sided: bool,
    mat: u32,
}

fn build_emitters(tris: &[Tri], materials: &[BakeMaterial]) -> Vec<Emitter> {
    let mut cell = EMITTER_PATCH_SIZE;
    loop {
        // (material, grid cell) -> (area, area * centroid, area * normal)
        let mut patches: HashMap<(u32, i32, i32, i32), (f32, Vec3, Vec3)> = HashMap::new();
        for t in tris {
            if materials[t.mat as usize].emissive.max_element() < MIN_EMITTER_NITS {
                continue;
            }
            let area = 0.5 * t.e1.cross(t.e2).length();
            let centroid = t.v0 + (t.e1 + t.e2) / 3.0;
            let key = (centroid / cell).floor().as_ivec3();
            let patch = patches
                .entry((t.mat, key.x, key.y, key.z))
                .or_insert((0.0, Vec3::ZERO, Vec3::ZERO));
            patch.0 += area;
            patch.1 += centroid * area;
            patch.2 += t.n * area;
        }
        if patches.len() > MAX_EMITTER_PATCHES && cell < 64.0 {
            cell *= 2.0;
            continue;
        }
        return patches
            .into_iter()
            .filter(|(_, (area, _, _))| *area > 1e-8)
            .map(|((mat, ..), (area, centroid_sum, normal_sum))| {
                let material = &materials[mat as usize];
                let mean_normal = normal_sum / area;
                Emitter {
                    pos: centroid_sum / area,
                    normal: mean_normal.normalize_or_zero(),
                    flatness: mean_normal.length().min(1.0),
                    area,
                    radiance: material.emissive,
                    two_sided: material.two_sided,
                    mat,
                }
            })
            .collect();
    }
}

#[derive(Clone, Copy, Default)]
struct BvhNode {
    bmin: Vec3,
    bmax: Vec3,
    /// Leaf: index of the first triangle. Inner: index of the left child (right is `+ 1`).
    a: u32,
    /// Number of triangles for a leaf, zero for an inner node.
    count: u32,
}

struct Bvh {
    nodes: Vec<BvhNode>,
    tris: Vec<Tri>,
}

struct BvhHit {
    t: f32,
    tri: u32,
    front: bool,
}

#[inline]
fn safe_inverse(d: Vec3) -> Vec3 {
    let fix = |c: f32| if c.abs() < 1e-12 { 1e-12f32.copysign(c) } else { c };
    Vec3::new(1.0 / fix(d.x), 1.0 / fix(d.y), 1.0 / fix(d.z))
}

/// Entry distance of the ray into the box, if it hits before `tmax`.
#[inline]
fn slab_entry(bmin: Vec3, bmax: Vec3, o: Vec3, inv: Vec3, tmax: f32) -> Option<f32> {
    let t0 = (bmin - o) * inv;
    let t1 = (bmax - o) * inv;
    let tnear = t0.min(t1).max_element().max(0.0);
    let tfar = t0.max(t1).min_element().min(tmax);
    (tnear <= tfar).then_some(tnear)
}

#[inline]
fn tri_hit(tri: &Tri, o: Vec3, d: Vec3, tmax: f32) -> Option<f32> {
    let p = d.cross(tri.e2);
    let det = tri.e1.dot(p);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv = 1.0 / det;
    let s = o - tri.v0;
    let u = s.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = s.cross(tri.e1);
    let v = d.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = tri.e2.dot(q) * inv;
    (t > 1e-4 && t < tmax).then_some(t)
}

impl Bvh {
    const LEAF_SIZE: usize = 4;

    fn build(mut tris: Vec<Tri>) -> Self {
        let n = tris.len();
        let mut centroids: Vec<Vec3> = tris.iter().map(|t| t.v0 + (t.e1 + t.e2) / 3.0).collect();
        let mut nodes: Vec<BvhNode> = Vec::with_capacity(n.max(1) * 2);
        nodes.push(BvhNode::default());
        let mut stack = vec![(0usize, 0usize, n)];

        while let Some((ni, first, count)) = stack.pop() {
            let mut bmin = Vec3::splat(f32::MAX);
            let mut bmax = Vec3::splat(f32::MIN);
            let mut cmin = Vec3::splat(f32::MAX);
            let mut cmax = Vec3::splat(f32::MIN);
            for i in first..first + count {
                let t = &tris[i];
                for v in [t.v0, t.v0 + t.e1, t.v0 + t.e2] {
                    bmin = bmin.min(v);
                    bmax = bmax.max(v);
                }
                cmin = cmin.min(centroids[i]);
                cmax = cmax.max(centroids[i]);
            }
            nodes[ni].bmin = bmin;
            nodes[ni].bmax = bmax;

            let extent = cmax - cmin;
            let axis = if extent.x >= extent.y && extent.x >= extent.z {
                0
            } else if extent.y >= extent.z {
                1
            } else {
                2
            };
            if count <= Self::LEAF_SIZE || extent[axis] < 1e-9 {
                nodes[ni].a = first as u32;
                nodes[ni].count = count as u32;
                continue;
            }

            // Partition around the spatial median of the centroids.
            let split = 0.5 * (cmin[axis] + cmax[axis]);
            let mut i = first;
            let mut j = first + count;
            while i < j {
                if centroids[i][axis] < split {
                    i += 1;
                } else {
                    j -= 1;
                    tris.swap(i, j);
                    centroids.swap(i, j);
                }
            }
            let mid = if i == first || i == first + count {
                first + count / 2
            } else {
                i
            };

            let left = nodes.len();
            nodes.push(BvhNode::default());
            nodes.push(BvhNode::default());
            nodes[ni].a = left as u32;
            nodes[ni].count = 0;
            stack.push((left, first, mid - first));
            stack.push((left + 1, mid, first + count - mid));
        }
        Self { nodes, tris }
    }

    /// Closest hit along the ray, from either side of a triangle.
    fn intersect(&self, o: Vec3, d: Vec3, tmax: f32) -> Option<BvhHit> {
        if self.tris.is_empty() {
            return None;
        }
        let inv = safe_inverse(d);
        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        let mut best_t = tmax;
        let mut best = u32::MAX;
        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp] as usize];
            if node.count > 0 {
                for ti in node.a..node.a + node.count {
                    if let Some(t) = tri_hit(&self.tris[ti as usize], o, d, best_t) {
                        best_t = t;
                        best = ti;
                    }
                }
                continue;
            }
            let (l, r) = (node.a, node.a + 1);
            let nl = &self.nodes[l as usize];
            let nr = &self.nodes[r as usize];
            let tl = slab_entry(nl.bmin, nl.bmax, o, inv, best_t);
            let tr = slab_entry(nr.bmin, nr.bmax, o, inv, best_t);
            // Visit the nearer child first so the farther one can be culled by `best_t`.
            match (tl, tr) {
                (Some(a), Some(b)) => {
                    let (near, far) = if a <= b { (l, r) } else { (r, l) };
                    if sp + 2 <= stack.len() {
                        stack[sp] = far;
                        stack[sp + 1] = near;
                        sp += 2;
                    }
                }
                (Some(_), None) => {
                    stack[sp] = l;
                    sp += 1;
                }
                (None, Some(_)) => {
                    stack[sp] = r;
                    sp += 1;
                }
                (None, None) => {}
            }
        }
        (best != u32::MAX).then(|| BvhHit {
            t: best_t,
            tri: best,
            front: self.tris[best as usize].n.dot(d) < 0.0,
        })
    }

    /// Whether anything blocks the ray before `tmax`.
    fn occluded(&self, o: Vec3, d: Vec3, tmax: f32) -> bool {
        if self.tris.is_empty() {
            return false;
        }
        let inv = safe_inverse(d);
        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp] as usize];
            if slab_entry(node.bmin, node.bmax, o, inv, tmax).is_none() {
                continue;
            }
            if node.count > 0 {
                for ti in node.a..node.a + node.count {
                    if tri_hit(&self.tris[ti as usize], o, d, tmax).is_some() {
                        return true;
                    }
                }
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.a;
                stack[sp + 1] = node.a + 1;
                sp += 2;
            }
        }
        false
    }
}

/// Evenly distributed directions on the unit sphere.
fn fibonacci_sphere(n: usize) -> Vec<Vec3> {
    let golden = PI * (3.0 - 5.0f32.sqrt());
    (0..n)
        .map(|i| {
            let z = 1.0 - (2.0 * i as f32 + 1.0) / n as f32;
            let r = (1.0 - z * z).max(0.0).sqrt();
            let phi = golden * i as f32;
            Vec3::new(r * phi.cos(), r * phi.sin(), z)
        })
        .collect()
}

/// Ambient cube: irradiance / pi for normals along +X, -X, +Y, -Y, +Z, -Z.
type AmbientCube = [Vec3; 6];

/// Marks a cached hit that came from the probe's shared sphere of rays.
const SHARED_LOBE: u8 = u8::MAX;

/// Unit axis of ambient cube lobe `lobe`.
#[inline]
fn lobe_axis(lobe: usize) -> Vec3 {
    let mut d = Vec3::ZERO;
    d[lobe / 2] = if lobe % 2 == 0 { 1.0 } else { -1.0 };
    d
}

/// Add radiance `l` arriving from direction `d` (weight `w` = 4 / ray count) to
/// every lobe whose bit is not set in `skip`.
#[inline]
fn accumulate(cube: &mut AmbientCube, d: Vec3, l: Vec3, w: f32, skip: u8) {
    for axis in 0..3 {
        let c = d[axis];
        let lobe = if c > 0.0 { axis * 2 } else { axis * 2 + 1 };
        if skip & (1 << lobe) == 0 {
            cube[lobe] += l * (c.abs() * w);
        }
    }
}

/// Cosine-weighted directions on the hemisphere around +Z.
fn cosine_hemisphere(n: usize) -> Vec<Vec3> {
    let golden = PI * (3.0 - 5.0f32.sqrt());
    (0..n)
        .map(|i| {
            let r = ((i as f32 + 0.5) / n as f32).sqrt();
            let phi = golden * i as f32;
            Vec3::new(r * phi.cos(), r * phi.sin(), (1.0 - r * r).max(0.0).sqrt())
        })
        .collect()
}

/// A probe ray that reached a lit surface; kept so later bounces need no ray casts.
struct CachedHit {
    pos: Vec3,
    n: Vec3,
    albedo: Vec3,
    /// Index into the shared sphere directions (unused for relocated lobes).
    dir: u16,
    /// `SHARED_LOBE`, or the single lobe this hit contributes to.
    lobe: u8,
}

struct ProbeFirstPass {
    cube: AmbientCube,
    hits: Vec<CachedHit>,
    /// Per lobe: whether its value can be trusted (otherwise filled from neighbours).
    valid: [bool; 6],
    /// Bit per lobe that was gathered in front of a nearby surface instead of at the centre.
    relocated: u8,
    /// Fraction of shared-sphere rays that escaped to the sky (populated when `relocated == 0`).
    sky_fraction: f32,
    /// Fraction of upper-hemisphere (`d.y > 0.15`) shared-sphere rays that escaped to the sky.
    upper_sky_fraction: f32,
    /// Distance to the nearest hit triangle among shared-sphere rays (`f32::MAX` if none).
    min_hit_dist: f32,
}

/// A surface point reached by a probe ray.
struct Shaded {
    /// Reflected radiance from direct light.
    radiance: Vec3,
    /// Radiance the surface emits itself.
    emissive: Vec3,
    pos: Vec3,
    n: Vec3,
    albedo: Vec3,
}

struct BakeInput {
    signature: u64,
    tris: Vec<Tri>,
    materials: Vec<BakeMaterial>,
    lights: Vec<BakeLight>,
    sky: Option<Arc<SkyEquirect>>,
    /// cd/m^2 per unit of sky radiance.
    sky_intensity: f32,
    grid_min: Vec3,
    cell: Vec3,
    dims: UVec3,
    /// Scene bounds without padding; the reflection cubemap is projected onto this box.
    room_min: Vec3,
    room_max: Vec3,
}

struct BakeOutput {
    signature: u64,
    dims: UVec3,
    cell_size: f32,
    center: Vec3,
    size: Vec3,
    texels: Vec<u8>,
    reflection: Option<ReflectionProbe>,
    summary: String,
}

/// Ray traced cubemap of the lit scene around one point, as RGBA16F faces.
struct ReflectionProbe {
    origin: Vec3,
    faces: Vec<u8>,
    /// Half size of the box the cubemap is projected onto (parallax correction).
    room_half: Vec3,
    /// Edge length of the cube, centred on `origin`, that contains the whole volume.
    influence: f32,
}

/// The ray casting scene together with its finished irradiance volume.
struct BakedScene {
    baker: Baker,
    cubes: Vec<AmbientCube>,
}

impl BakedScene {
    /// Radiance seen from `o` along `d`: the sky, or a surface lit directly and by the volume.
    fn radiance(&self, o: Vec3, d: Vec3) -> Vec3 {
        let b = &self.baker;
        let Some(hit) = b.bvh.intersect(o, d, f32::MAX) else {
            return b.sky_radiance(d);
        };
        match b.shade(o, d, &hit) {
            Some(s) => s.radiance + s.emissive + s.albedo * b.eval(&self.cubes, s.pos, s.n),
            None => Vec3::ZERO,
        }
    }

    /// Image-based reflections otherwise show the open sky everywhere, even deep
    /// indoors. A cubemap of the actual surroundings fixes what glossy surfaces reflect.
    fn render_reflection_faces(&self, origin: Vec3) -> Vec<u8> {
        let fs = REFLECTION_FACE_SIZE as usize;
        let texels = parallel_map(6 * fs * fs, |i| {
            let (face, y, x) = (i / (fs * fs), (i / fs) % fs, i % fs);
            let u = ((x as f32 + 0.5) / fs as f32) * 2.0 - 1.0;
            let v = ((y as f32 + 0.5) / fs as f32) * 2.0 - 1.0;
            self.radiance(origin, cube_face_dir(face, u, v)) / VOLUME_SCALE
        });
        let one = f32_to_f16_bits(1.0).to_le_bytes();
        let mut faces = Vec::with_capacity(texels.len() * 8);
        for c in texels {
            faces.extend_from_slice(&f32_to_f16_bits(c.x).to_le_bytes());
            faces.extend_from_slice(&f32_to_f16_bits(c.y).to_le_bytes());
            faces.extend_from_slice(&f32_to_f16_bits(c.z).to_le_bytes());
            faces.extend_from_slice(&one);
        }
        faces
    }
}

struct Baker {
    bvh: Bvh,
    materials: Vec<BakeMaterial>,
    lights: Vec<BakeLight>,
    sky: Option<Arc<SkyEquirect>>,
    sky_intensity: f32,
    grid_min: Vec3,
    cell: Vec3,
    dims: UVec3,
    dirs: Vec<Vec3>,
    hemisphere: Vec<Vec3>,
    emitters: Vec<Emitter>,
}

/// Run `f(i)` for `i in 0..n` across worker threads, preserving order.
#[cfg(not(target_arch = "wasm32"))]
fn parallel_map<T: Send, F: Fn(usize) -> T + Sync>(n: usize, f: F) -> Vec<T> {
    let threads = std::thread::available_parallelism()
        .map(|v| v.get().saturating_sub(2))
        .unwrap_or(4)
        .clamp(1, 16);
    let chunk = n.div_ceil(threads).max(1);
    let mut out: Vec<Option<T>> = (0..n).map(|_| None).collect();
    std::thread::scope(|scope| {
        for (ci, slice) in out.chunks_mut(chunk).enumerate() {
            let f = &f;
            scope.spawn(move || {
                for (k, slot) in slice.iter_mut().enumerate() {
                    *slot = Some(f(ci * chunk + k));
                }
            });
        }
    });
    out.into_iter().flatten().collect()
}

#[cfg(target_arch = "wasm32")]
fn parallel_map<T: Send, F: Fn(usize) -> T + Sync>(n: usize, f: F) -> Vec<T> {
    (0..n).map(f).collect()
}

impl Baker {
    #[inline]
    fn voxel_index(&self, x: u32, y: u32, z: u32) -> usize {
        ((z * self.dims.y + y) * self.dims.x + x) as usize
    }

    fn voxel_center(&self, i: usize) -> Vec3 {
        let x = i as u32 % self.dims.x;
        let y = (i as u32 / self.dims.x) % self.dims.y;
        let z = i as u32 / (self.dims.x * self.dims.y);
        self.grid_min + (Vec3::new(x as f32, y as f32, z as f32) + 0.5) * self.cell
    }

    /// Sky radiance along `d`, in full detail (for reflections).
    fn sky_radiance(&self, d: Vec3) -> Vec3 {
        match &self.sky {
            Some(sky) => sky.radiance_gz(bevy_to_gz_dir(d)) * self.sky_intensity,
            None => Vec3::ZERO,
        }
    }

    /// Sky radiance averaged over the patch of sky a single probe ray stands for.
    fn sky_radiance_for_probe_ray(&self, d: Vec3) -> Vec3 {
        match &self.sky {
            Some(sky) => sky.radiance_blurred_gz(bevy_to_gz_dir(d)) * self.sky_intensity,
            None => Vec3::ZERO,
        }
    }

    /// Radiance (cd/m^2) a surface of material `mat` at `x` with normal `n` sends
    /// back from the lights shining on it. Mirrors Bevy's own direct-light falloff
    /// so baked and live lighting agree.
    fn direct_radiance(&self, x: Vec3, n: Vec3, mat: &BakeMaterial) -> Vec3 {
        let origin = x + n * SHADOW_BIAS;
        let mut total = Vec3::ZERO;
        for light in &self.lights {
            match *light {
                BakeLight::Directional {
                    to_light,
                    illuminance,
                } => {
                    let ndl = n.dot(to_light);
                    if ndl > 0.0 && !self.bvh.occluded(origin, to_light, f32::MAX) {
                        total += illuminance * ndl * mat.reflectance_at(ndl);
                    }
                }
                BakeLight::Punctual {
                    pos,
                    intensity,
                    inv_range_sq,
                    spot,
                } => {
                    let to = pos - x;
                    let dist_sq = to.length_squared();
                    if dist_sq < 1e-8 {
                        continue;
                    }
                    let dist = dist_sq.sqrt();
                    let l = to / dist;
                    let ndl = n.dot(l);
                    if ndl <= 0.0 {
                        continue;
                    }
                    let factor = dist_sq * inv_range_sq;
                    let smooth = (1.0 - factor * factor).clamp(0.0, 1.0);
                    let mut attenuation = smooth * smooth / dist_sq.max(1e-4);
                    if let Some((dir, scale, offset)) = spot {
                        let cone = (dir.dot(-l) * scale + offset).clamp(0.0, 1.0);
                        attenuation *= cone * cone;
                    }
                    if attenuation <= 0.0 {
                        continue;
                    }
                    if !self.bvh.occluded(origin, l, dist - 2.0 * SHADOW_BIAS) {
                        total += intensity * (attenuation * ndl) * mat.reflectance_at(ndl);
                    }
                }
            }
        }
        total / PI
    }

    /// Shade the surface a probe ray hit. `None` for faces the renderer culls,
    /// which block light without reflecting any.
    fn shade(&self, origin: Vec3, d: Vec3, hit: &BvhHit) -> Option<Shaded> {
        let tri = &self.bvh.tris[hit.tri as usize];
        let mat = &self.materials[tri.mat as usize];
        if !hit.front && !mat.two_sided {
            return None;
        }
        let n = if hit.front { tri.n } else { -tri.n };
        let pos = origin + d * hit.t;
        Some(Shaded {
            radiance: self.direct_radiance(pos, n, mat),
            emissive: mat.emissive,
            pos,
            n,
            albedo: mat.albedo,
        })
    }

    /// Add the light arriving at `origin` straight from the emitter patches to the
    /// lobes selected by `lobes` (one visibility ray per patch).
    fn add_emitters(&self, origin: Vec3, cube: &mut AmbientCube, lobes: u8) {
        for e in &self.emitters {
            let to = e.pos - origin;
            let dist_sq = to.length_squared();
            if dist_sq < 1e-8 {
                continue;
            }
            let dist = dist_sq.sqrt();
            let w = to / dist;
            // Share of the patch area that faces the receiver: exact for a flat patch,
            // a quarter of the surface on average for one that wraps around.
            let facing = e.normal.dot(-w);
            let flat = if e.two_sided { facing.abs() } else { facing.max(0.0) };
            let projected = e.area * (0.25 + (flat - 0.25) * e.flatness);
            // Regularized so a probe right next to a patch does not blow up.
            let solid_angle = projected / (dist_sq + e.area / PI);
            let arriving = e.radiance * (solid_angle / PI);
            if arriving.max_element() < EMITTER_CUTOFF_NITS {
                continue;
            }
            let mut weights = [0.0f32; 6];
            let mut any = false;
            for (lobe, weight) in weights.iter_mut().enumerate() {
                if lobes & (1 << lobe) != 0 {
                    *weight = w.dot(lobe_axis(lobe)).max(0.0);
                    any |= *weight > 0.0;
                }
            }
            if !any || !self.emitter_visible(e, origin, w, dist) {
                continue;
            }
            for (lobe, weight) in weights.iter().enumerate() {
                cube[lobe] += arriving * *weight;
            }
        }
    }

    /// Whether the patch can be seen from `origin` (`w` points at it, `dist` away).
    ///
    /// The ray is followed all the way to the patch: a lamp's glowing panel usually
    /// sits inside a housing, and stopping short of it would let the light through
    /// the housing onto the ceiling above.
    fn emitter_visible(&self, e: &Emitter, origin: Vec3, w: Vec3, dist: f32) -> bool {
        // The patch centre can float slightly off its triangles (curved or split patches).
        let slack = 0.02 + 0.5 * e.area.sqrt();
        match self.bvh.intersect(origin, w, dist + slack) {
            None => true,
            Some(hit) => {
                // Reaching any part of the same glowing surface counts as seeing it.
                self.bvh.tris[hit.tri as usize].mat == e.mat || hit.t >= dist - 1e-3
            }
        }
    }

    /// Where to gather `lobe` from when a surface that reads it is within one cell:
    /// a point just in front of that surface. `None` keeps the probe centre.
    ///
    /// A lobe holds the light arriving at surfaces whose normal points along it,
    /// and the renderer blends the probes on both sides of every surface. Two
    /// things go wrong if every lobe is measured at the probe centre:
    ///
    /// * a probe behind a wall measures the far side and bleeds it into the wall;
    /// * a probe close to a light measures far more light than the wall behind it
    ///   actually receives, which shows up as blotches.
    ///
    /// Measuring at the surface itself gives both neighbouring probes the same,
    /// correct value, much like a lightmap would.
    fn relocate(&self, center: Vec3, lobe: usize) -> Option<Vec3> {
        let dir = lobe_axis(lobe);
        let reach = self.cell[lobe / 2];
        let material = |hit: &BvhHit| &self.materials[self.bvh.tris[hit.tri as usize].mat as usize];

        // A surface behind the centre that faces it: step back onto that surface.
        let behind = self.bvh.intersect(center, -dir, reach).and_then(|hit| {
            let faces_centre = hit.front || material(&hit).two_sided;
            let aligned = self.bvh.tris[hit.tri as usize].n.dot(dir).abs() > 0.3;
            (faces_centre && aligned).then_some(-(hit.t - RELOCATE_OFFSET).max(0.0))
        });

        // A surface ahead whose far side faces away from the centre (a wall the
        // centre is behind or inside): step through to just beyond it.
        let ahead = self.bvh.intersect(center, dir, reach).and_then(|first| {
            if !first.front || material(&first).two_sided {
                // Leaving a solid, crossing a culled face, or passing a thin two-sided sheet.
                return Some(first.t + RELOCATE_OFFSET);
            }
            // Entering a solid: only relevant if it ends again within reach.
            let entered = first.t + 1e-3;
            let second = self.bvh.intersect(center + dir * entered, dir, reach - first.t)?;
            (!second.front).then_some(entered + second.t + RELOCATE_OFFSET)
        });

        // Signed distance along the lobe axis; prefer whichever surface is nearer.
        let offset = match (behind, ahead) {
            (Some(b), Some(a)) => Some(if -b <= a { b } else { a }),
            (b, a) => b.or(a),
        }?;
        Some(center + dir * offset)
    }

    /// Cast the probe's rays once: gather sky and directly lit surfaces, and
    /// remember where the rays landed for the later bounces.
    fn first_pass(&self, center: Vec3) -> ProbeFirstPass {
        let mut cube = [Vec3::ZERO; 6];
        let mut hits = Vec::new();
        let mut valid = [true; 6];

        let mut origins = [center; 6];
        let mut relocated = 0u8;
        for lobe in 0..6 {
            if let Some(origin) = self.relocate(center, lobe) {
                origins[lobe] = origin;
                relocated |= 1 << lobe;
            }
        }

        // One sphere of rays shared by every lobe that stays at the probe centre.
        let mut sky_fraction = 1.0f32;
        let mut upper_sky_fraction = 1.0f32;
        let mut min_hit_dist = f32::MAX;
        if relocated != 0b11_1111 {
            let w = 4.0 / self.dirs.len() as f32;
            let mut backfaces = 0usize;
            let mut sky_rays = 0usize;
            let mut upper_total = 0usize;
            let mut upper_sky = 0usize;
            for (di, &d) in self.dirs.iter().enumerate() {
                let is_upper = d.y > 0.15;
                if is_upper {
                    upper_total += 1;
                }
                let Some(hit) = self.bvh.intersect(center, d, f32::MAX) else {
                    sky_rays += 1;
                    if is_upper {
                        upper_sky += 1;
                    }
                    accumulate(&mut cube, d, self.sky_radiance_for_probe_ray(d), w, relocated);
                    continue;
                };
                min_hit_dist = min_hit_dist.min(hit.t);
                let Some(shaded) = self.shade(center, d, &hit) else {
                    backfaces += 1;
                    continue;
                };
                accumulate(&mut cube, d, shaded.radiance, w, relocated);
                hits.push(CachedHit {
                    pos: shaded.pos,
                    n: shaded.n,
                    albedo: shaded.albedo,
                    dir: di as u16,
                    lobe: SHARED_LOBE,
                });
            }
            sky_fraction = sky_rays as f32 / self.dirs.len().max(1) as f32;
            upper_sky_fraction = if upper_total > 0 {
                upper_sky as f32 / upper_total as f32
            } else {
                sky_fraction
            };
            self.add_emitters(center, &mut cube, !relocated & 0b11_1111);
            // Seeing many culled faces means the centre is inside or behind geometry.
            if backfaces as f32 > BACKFACE_INVALID_FRACTION * self.dirs.len() as f32 {
                for (lobe, ok) in valid.iter_mut().enumerate() {
                    if relocated & (1 << lobe) == 0 {
                        *ok = false;
                    }
                }
            }
        }

        // Lobes facing a nearby surface: gather the hemisphere in front of that surface.
        let w = 1.0 / self.hemisphere.len() as f32;
        for lobe in 0..6 {
            if relocated & (1 << lobe) == 0 {
                continue;
            }
            let origin = origins[lobe];
            let axis = lobe / 2;
            let sign = if lobe % 2 == 0 { 1.0 } else { -1.0 };
            let mut backfaces = 0usize;
            for local in &self.hemisphere {
                // `local.z` runs along the lobe axis; x and y span the tangent plane.
                let mut d = Vec3::ZERO;
                d[axis] = sign * local.z;
                d[(axis + 1) % 3] = local.x;
                d[(axis + 2) % 3] = local.y;
                let Some(hit) = self.bvh.intersect(origin, d, f32::MAX) else {
                    cube[lobe] += self.sky_radiance_for_probe_ray(d) * w;
                    continue;
                };
                let Some(shaded) = self.shade(origin, d, &hit) else {
                    backfaces += 1;
                    continue;
                };
                cube[lobe] += shaded.radiance * w;
                hits.push(CachedHit {
                    pos: shaded.pos,
                    n: shaded.n,
                    albedo: shaded.albedo,
                    dir: 0,
                    lobe: lobe as u8,
                });
            }
            self.add_emitters(origin, &mut cube, 1 << lobe);
            if backfaces as f32 > BACKFACE_INVALID_FRACTION * self.hemisphere.len() as f32 {
                valid[lobe] = false;
            }
        }

        ProbeFirstPass {
            cube,
            hits,
            valid,
            relocated,
            sky_fraction,
            upper_sky_fraction,
            min_hit_dist,
        }
    }

    /// Trilinearly interpolated irradiance / pi at `p` for normal `n`, evaluated
    /// the same way the irradiance volume shader does.
    fn eval(&self, cubes: &[AmbientCube], p: Vec3, n: Vec3) -> Vec3 {
        let max = self.dims.as_vec3() - 1.0;
        let g = ((p - self.grid_min) / self.cell - 0.5).clamp(Vec3::ZERO, max);
        let i0 = g.floor();
        let f = g - i0;
        let i0 = i0.as_uvec3();
        let i1 = (i0 + 1).min(self.dims - 1);
        let nn = n * n;
        let lobe = |c: &AmbientCube| {
            c[if n.x >= 0.0 { 0 } else { 1 }] * nn.x
                + c[if n.y >= 0.0 { 2 } else { 3 }] * nn.y
                + c[if n.z >= 0.0 { 4 } else { 5 }] * nn.z
        };
        let at = |x: u32, y: u32, z: u32| lobe(&cubes[self.voxel_index(x, y, z)]);
        let x00 = at(i0.x, i0.y, i0.z).lerp(at(i1.x, i0.y, i0.z), f.x);
        let x10 = at(i0.x, i1.y, i0.z).lerp(at(i1.x, i1.y, i0.z), f.x);
        let x01 = at(i0.x, i0.y, i1.z).lerp(at(i1.x, i0.y, i1.z), f.x);
        let x11 = at(i0.x, i1.y, i1.z).lerp(at(i1.x, i1.y, i1.z), f.x);
        x00.lerp(x10, f.y).lerp(x01.lerp(x11, f.y), f.z)
    }

    /// Fill lobes that could not be measured (inside or behind geometry) from
    /// their valid neighbours, so interpolation near walls never pulls in
    /// meaningless values.
    fn dilate(&self, cubes: &mut [AmbientCube], valid: &[[bool; 6]]) {
        let d = self.dims;
        for lobe in 0..6 {
            let mut filled: Vec<bool> = valid.iter().map(|v| v[lobe]).collect();
            for (cube, ok) in cubes.iter_mut().zip(&filled) {
                if !ok {
                    cube[lobe] = Vec3::ZERO;
                }
            }
            for _ in 0..d.max_element() {
                let before = filled.clone();
                let mut changed = false;
                for z in 0..d.z {
                    for y in 0..d.y {
                        for x in 0..d.x {
                            let i = self.voxel_index(x, y, z);
                            if before[i] {
                                continue;
                            }
                            let mut sum = Vec3::ZERO;
                            let mut count = 0.0f32;
                            for (dx, dy, dz) in [
                                (-1i32, 0i32, 0i32),
                                (1, 0, 0),
                                (0, -1, 0),
                                (0, 1, 0),
                                (0, 0, -1),
                                (0, 0, 1),
                            ] {
                                let (nx, ny, nz) = (x as i32 + dx, y as i32 + dy, z as i32 + dz);
                                if nx < 0
                                    || ny < 0
                                    || nz < 0
                                    || nx >= d.x as i32
                                    || ny >= d.y as i32
                                    || nz >= d.z as i32
                                {
                                    continue;
                                }
                                let j = self.voxel_index(nx as u32, ny as u32, nz as u32);
                                if before[j] {
                                    sum += cubes[j][lobe];
                                    count += 1.0;
                                }
                            }
                            if count > 0.0 {
                                cubes[i][lobe] = sum / count;
                                filled[i] = true;
                                changed = true;
                            }
                        }
                    }
                }
                if !changed {
                    break;
                }
            }
        }
    }

    fn encode(&self, cubes: &[AmbientCube]) -> Vec<u8> {
        // Layout expected by Bevy's irradiance volume shader: a (Rx, 2*Ry, 3*Rz) texture
        // holding the X, Y and Z lobes in consecutive depth ranges, with the lobe for
        // negative normals in the second half of the height.
        let (rx, ry, rz) = (
            self.dims.x as usize,
            self.dims.y as usize,
            self.dims.z as usize,
        );
        let (tw, th) = (rx, 2 * ry);
        let mut data = vec![0u8; tw * th * 3 * rz * 8];
        let one = f32_to_f16_bits(1.0).to_le_bytes();
        for z in 0..rz {
            for y in 0..ry {
                for x in 0..rx {
                    let cube = &cubes[self.voxel_index(x as u32, y as u32, z as u32)];
                    for (lobe, value) in cube.iter().enumerate() {
                        let t = y + if lobe % 2 == 1 { ry } else { 0 };
                        let p = z + (lobe / 2) * rz;
                        let o = ((p * th + t) * tw + x) * 8;
                        let v = *value / VOLUME_SCALE;
                        data[o..o + 2].copy_from_slice(&f32_to_f16_bits(v.x).to_le_bytes());
                        data[o + 2..o + 4].copy_from_slice(&f32_to_f16_bits(v.y).to_le_bytes());
                        data[o + 4..o + 6].copy_from_slice(&f32_to_f16_bits(v.z).to_le_bytes());
                        data[o + 6..o + 8].copy_from_slice(&one);
                    }
                }
            }
        }
        data
    }
}

struct ReflectionCandidate {
    pos: Vec3,
    sky_fraction: f32,
    upper_sky_fraction: f32,
    min_hit_dist: f32,
}

fn median_f32(vals: &mut [f32]) -> f32 {
    if vals.is_empty() {
        return 1.0;
    }
    vals.sort_unstable_by(f32::total_cmp);
    vals[vals.len() / 2]
}

/// Choose a reflection-probe origin ONLY when the scene is a genuinely enclosed
/// interior room (walls + floor + roof).
///
/// In Bevy 0.20, a scene-covering `LightProbe` with `EnvironmentMapLight` completely
/// overrides the camera's high-resolution HDRI `EnvironmentMapLight` for specular
/// reflections (`environment_map.wesl`). On open studio / hero-asset / tabletop /
/// outdoor scenes (e.g. DamagedHelmet, MetalRoughSpheres, tabletop kitchen),
/// spawning a single finite-box reflection probe near `room_center` traps the probe
/// inside or right beside the hero geometry and parallax-warps the studio HDRI,
/// suppressing or destroying crisp specular HDRI reflections — whereas skipping the
/// local reflection probe lets `IrradianceVolume` provide baked diffuse GI + sky
/// occlusion (`found_diffuse_indirect = true` disables diffuse IBL automatically)
/// while preserving 100% crisp view-HDRI specular reflections.
fn select_reflection_probe_origin(
    room_min: Vec3,
    room_max: Vec3,
    candidates: &[ReflectionCandidate],
) -> (Option<Vec3>, f32, f32) {
    let room_extent = room_max - room_min;
    let interior: Vec<&ReflectionCandidate> = candidates
        .iter()
        .filter(|c| {
            c.pos.x >= room_min.x
                && c.pos.x <= room_max.x
                && c.pos.y >= room_min.y
                && c.pos.y <= room_max.y
                && c.pos.z >= room_min.z
                && c.pos.z <= room_max.z
        })
        .collect();
    if interior.is_empty() {
        return (None, 1.0, 1.0);
    }

    let mut sky_vals: Vec<f32> = interior.iter().map(|c| c.sky_fraction).collect();
    let mut upper_vals: Vec<f32> = interior.iter().map(|c| c.upper_sky_fraction).collect();
    let median_sky = median_f32(&mut sky_vals);
    let median_upper_sky = median_f32(&mut upper_vals);

    if room_extent.min_element() < REFLECTION_PROBE_MIN_ROOM_EXTENT
        || median_sky > REFLECTION_PROBE_MAX_SKY_FRACTION
        || median_upper_sky > REFLECTION_PROBE_MAX_SKY_FRACTION
    {
        return (None, median_sky, median_upper_sky);
    }

    let room_center = (room_min + room_max) * 0.5;
    let origin = interior
        .into_iter()
        .filter(|c| {
            c.sky_fraction <= REFLECTION_PROBE_MAX_SKY_FRACTION
                && c.upper_sky_fraction <= REFLECTION_PROBE_MAX_SKY_FRACTION
                && c.min_hit_dist >= REFLECTION_PROBE_MIN_CLEARANCE
        })
        .min_by(|a, b| {
            a.pos
                .distance_squared(room_center)
                .total_cmp(&b.pos.distance_squared(room_center))
        })
        .map(|c| c.pos);

    (origin, median_sky, median_upper_sky)
}

fn run_bake(input: BakeInput) -> BakeOutput {
    let started = Instant::now();
    let tri_count = input.tris.len();
    let emitters = build_emitters(&input.tris, &input.materials);
    let baker = Baker {
        emitters,
        bvh: Bvh::build(input.tris),
        materials: input.materials,
        lights: input.lights,
        sky: input.sky,
        sky_intensity: input.sky_intensity,
        grid_min: input.grid_min,
        cell: input.cell,
        dims: input.dims,
        dirs: fibonacci_sphere(RAYS_PER_PROBE),
        hemisphere: cosine_hemisphere(RAYS_PER_RELOCATED_LOBE),
    };
    let voxels = (input.dims.x * input.dims.y * input.dims.z) as usize;
    let bvh_time = started.elapsed();

    let first = parallel_map(voxels, |i| baker.first_pass(baker.voxel_center(i)));
    let valid: Vec<[bool; 6]> = first.iter().map(|p| p.valid).collect();
    let direct: Vec<AmbientCube> = first.iter().map(|p| p.cube).collect();

    // `direct` already holds one bounce (light -> surface -> probe). Each further
    // pass lets those surfaces also reflect the indirect light found so far.
    let mut current = direct.clone();
    baker.dilate(&mut current, &valid);
    let shared_w = 4.0 / baker.dirs.len() as f32;
    let lobe_w = 1.0 / baker.hemisphere.len() as f32;
    for _ in 1..INDIRECT_BOUNCES {
        let mut next = parallel_map(voxels, |i| {
            let probe = &first[i];
            let mut cube = direct[i];
            for hit in &probe.hits {
                let bounced = hit.albedo * baker.eval(&current, hit.pos, hit.n);
                if hit.lobe == SHARED_LOBE {
                    let d = baker.dirs[hit.dir as usize];
                    accumulate(&mut cube, d, bounced, shared_w, probe.relocated);
                } else {
                    cube[hit.lobe as usize] += bounced * lobe_w;
                }
            }
            cube
        });
        baker.dilate(&mut next, &valid);
        current = next;
    }

    let size = input.dims.as_vec3() * input.cell;
    let open: Vec<bool> = first
        .iter()
        .map(|p| p.relocated == 0 && p.valid.iter().all(|ok| *ok))
        .collect();
    let open_count = open.iter().filter(|ok| **ok).count();
    let relocated_lobes: usize = first.iter().map(|p| p.relocated.count_ones() as usize).sum();
    let texels = baker.encode(&current);
    let light_count = baker.lights.len();
    let emitter_count = baker.emitters.len();
    let scene = BakedScene {
        baker,
        cubes: current,
    };
    // Spawn an interior reflection probe ONLY for genuinely enclosed indoor rooms so
    // open studio / showcase / outdoor scenes retain crisp full-resolution HDRI
    // specular reflections from the view's `EnvironmentMapLight`.
    let candidates: Vec<ReflectionCandidate> = (0..voxels)
        .filter(|i| open[*i])
        .map(|i| ReflectionCandidate {
            pos: scene.baker.voxel_center(i),
            sky_fraction: first[i].sky_fraction,
            upper_sky_fraction: first[i].upper_sky_fraction,
            min_hit_dist: first[i].min_hit_dist,
        })
        .collect();
    let (reflection_origin, median_sky, median_upper_sky) =
        select_reflection_probe_origin(input.room_min, input.room_max, &candidates);
    let reflection = reflection_origin.map(|origin| {
        let grid_max = input.grid_min + size;
        let reach = (origin - input.grid_min).max(grid_max - origin);
        ReflectionProbe {
            origin,
            faces: scene.render_reflection_faces(origin),
            room_half: (input.room_max - input.room_min) * 0.5,
            influence: 2.0 * reach.max_element(),
        }
    });
    let refl_note = if reflection.is_some() {
        format!(
            "interior reflection probe (sky={:.0}%/{:.0}%)",
            median_sky * 100.0,
            median_upper_sky * 100.0
        )
    } else {
        format!(
            "view HDRI reflections kept (sky={:.0}%/{:.0}%)",
            median_sky * 100.0,
            median_upper_sky * 100.0
        )
    };
    BakeOutput {
        signature: input.signature,
        dims: input.dims,
        cell_size: input.cell.max_element(),
        center: input.grid_min + size * 0.5,
        size,
        texels,
        reflection,
        summary: format!(
            "{}x{}x{} probes ({:.2} m cells, {} of {} in open space, {} lobes gathered at \
             nearby surfaces), {}, {} triangles, {} lights, {} emitter patches, BVH {:.0} ms, total {:.0} ms",
            input.dims.x,
            input.dims.y,
            input.dims.z,
            input.cell.max_element(),
            open_count,
            voxels,
            relocated_lobes,
            refl_note,
            tri_count,
            light_count,
            emitter_count,
            bvh_time.as_secs_f32() * 1000.0,
            started.elapsed().as_secs_f32() * 1000.0,
        ),
    }
}

fn srgb_to_linear(c: f32) -> f32 {
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

/// Average linear RGBA of an 8-bit texture, or `None` for formats not handled here.
fn average_texel(image: &Image) -> Option<Vec4> {
    let srgb = match image.texture_descriptor.format {
        TextureFormat::Rgba8UnormSrgb => true,
        TextureFormat::Rgba8Unorm => false,
        _ => return None,
    };
    let data = image.data.as_ref()?;
    let n = (image.width() as usize) * (image.height() as usize);
    if n == 0 || data.len() < n * 4 {
        return None;
    }
    let decode = |px: &[u8]| {
        let c = |v: u8| {
            let f = v as f32 / 255.0;
            if srgb { srgb_to_linear(f) } else { f }
        };
        Vec4::new(c(px[0]), c(px[1]), c(px[2]), px[3] as f32 / 255.0)
    };
    // The mipmap generator appends a full chain; its last (1x1) level is the box-filtered mean.
    if image.texture_descriptor.mip_level_count > 1 && data.len() >= n * 4 + 4 {
        return Some(decode(&data[data.len() - 4..]));
    }
    let step = (n / 4096).max(1);
    let mut acc = Vec4::ZERO;
    let mut count = 0.0f32;
    for i in (0..n).step_by(step) {
        acc += decode(&data[i * 4..i * 4 + 4]);
        count += 1.0;
    }
    Some(acc / count)
}

/// Collect opaque world-space triangles and one diffuse material per `StandardMaterial`.
/// Returns `None` while any mesh, material or texture is still loading.
fn gather_scene(
    mesh_q: &Query<(Entity, &Mesh3d, &MeshMaterial3d<StandardMaterial>, &GlobalTransform)>,
    meshes: &Assets<Mesh>,
    materials: &Assets<StandardMaterial>,
    images: &Assets<Image>,
    exposure: f32,
) -> Option<(Vec<Tri>, Vec<BakeMaterial>)> {
    let mut tris = Vec::new();
    let mut bake_materials: Vec<BakeMaterial> = Vec::new();
    let mut material_index: HashMap<AssetId<StandardMaterial>, Option<u32>> = HashMap::new();
    let mut texture_mean: HashMap<AssetId<Image>, Option<Vec4>> = HashMap::new();

    for (_, mesh3d, material3d, transform) in mesh_q.iter() {
        let material_id = material3d.0.id();
        let index = match material_index.get(&material_id) {
            Some(index) => *index,
            None => {
                let mat = materials.get(material_id)?;
                let mut mean = |handle: &Option<Handle<Image>>| -> Option<Option<Vec4>> {
                    let Some(handle) = handle else {
                        return Some(None);
                    };
                    if let Some(cached) = texture_mean.get(&handle.id()) {
                        return Some(*cached);
                    }
                    // `None` here means the texture has not finished loading yet.
                    let value = average_texel(images.get(handle.id())?);
                    texture_mean.insert(handle.id(), value);
                    Some(value)
                };
                let base_tex = mean(&mat.base_color_texture)?;
                let emissive_tex = mean(&mat.emissive_texture)?;
                let metal_tex = mean(&mat.metallic_roughness_texture)?;

                let index = if matches!(mat.alpha_mode, AlphaMode::Opaque) {
                    let base = LinearRgba::from(mat.base_color);
                    let tex = base_tex.unwrap_or(Vec4::ONE);
                    // glTF packs metalness in the blue channel.
                    let metallic = (mat.metallic * metal_tex.map_or(1.0, |m| m.z)).clamp(0.0, 1.0);
                    let base_color = (Vec3::new(base.red, base.green, base.blue) * tex.truncate())
                        .clamp(Vec3::ZERO, Vec3::ONE);
                    let diffuse = base_color * (1.0 - metallic);
                    // Same split as the PBR shader: dielectrics reflect a few percent,
                    // metals reflect their base colour.
                    let dielectric_f0 = 0.16 * mat.reflectance * mat.reflectance;
                    let f0 = Vec3::splat(dielectric_f0).lerp(base_color, metallic);
                    // Emissive is defined in display-linear units unless weighted by exposure;
                    // convert it to the cd/m^2 it appears as at the current exposure.
                    let weight = mat.emissive_exposure_weight.clamp(0.0, 1.0);
                    let to_nits = weight + (1.0 - weight) / exposure.max(1e-9);
                    let emissive = Vec3::new(mat.emissive.red, mat.emissive.green, mat.emissive.blue)
                        * emissive_tex.map_or(Vec3::ONE, |e| e.truncate())
                        * to_nits;
                    bake_materials.push(BakeMaterial::new(
                        diffuse,
                        f0,
                        emissive,
                        mat.double_sided || mat.cull_mode.is_none(),
                    ));
                    Some(bake_materials.len() as u32 - 1)
                } else {
                    // Cut-out and blended surfaces (foliage, glass) neither block nor bounce here.
                    None
                };
                material_index.insert(material_id, index);
                index
            }
        };
        let Some(mat) = index else {
            continue;
        };

        let mesh = meshes.get(mesh3d.0.id())?;
        if mesh.primitive_topology() != PrimitiveTopology::TriangleList {
            continue;
        }
        let Ok(VertexAttributeValues::Float32x3(positions)) =
            mesh.try_attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            continue;
        };
        let affine = transform.affine();
        let world: Vec<Vec3> = positions
            .iter()
            .map(|p| affine.transform_point3(Vec3::from_array(*p)))
            .collect();
        // A mirroring transform flips the winding, and with it which side is the front.
        let mirrored = affine.matrix3.determinant() < 0.0;
        let mut push = |a: usize, b: usize, c: usize| {
            let (Some(&v0), Some(&v1), Some(&v2)) = (world.get(a), world.get(b), world.get(c)) else {
                return;
            };
            let (v1, v2) = if mirrored { (v2, v1) } else { (v1, v2) };
            let (e1, e2) = (v1 - v0, v2 - v0);
            let n = e1.cross(e2);
            let len = n.length();
            if len > 1e-12 && n.is_finite() {
                tris.push(Tri {
                    v0,
                    e1,
                    e2,
                    n: n / len,
                    mat,
                });
            }
        };
        match mesh.try_indices() {
            Ok(Indices::U32(idx)) => idx
                .chunks_exact(3)
                .for_each(|t| push(t[0] as usize, t[1] as usize, t[2] as usize)),
            Ok(Indices::U16(idx)) => idx
                .chunks_exact(3)
                .for_each(|t| push(t[0] as usize, t[1] as usize, t[2] as usize)),
            Err(_) => (0..world.len() / 3).for_each(|t| push(t * 3, t * 3 + 1, t * 3 + 2)),
        }
    }
    Some((tris, bake_materials))
}

fn linear_rgb(color: Color) -> Vec3 {
    let c = LinearRgba::from(color);
    Vec3::new(c.red, c.green, c.blue)
}

#[derive(Resource)]
pub struct GiBakeState {
    /// Set from `--gi` / `GZ_BEVY_GI`.
    pub enabled: bool,
    /// Whether the current quality mode and scene call for a bake at all.
    active: bool,
    signature: u64,
    stable_frames: u32,
    waiting_since: Option<Instant>,
    baked_signature: Option<u64>,
    running: Option<Receiver<BakeOutput>>,
    #[cfg(target_arch = "wasm32")]
    wasm_job: Option<crate::gi_bake_gpu::WasmGpuGiBakeJob>,
    #[cfg(target_arch = "wasm32")]
    wasm_rx: Option<Receiver<crate::gi_bake_gpu::WasmGiBakeResult>>,
    probe: Option<Entity>,
    reflection_probe: Option<Entity>,
    /// Probe spacing (metres) of the bake currently applied.
    cell_size: Option<f32>,
}

impl GiBakeState {
    pub fn new(enabled: bool) -> Self {
        Self {
            enabled,
            active: false,
            signature: 0,
            stable_frames: 0,
            waiting_since: None,
            baked_signature: None,
            running: None,
            #[cfg(target_arch = "wasm32")]
            wasm_job: None,
            #[cfg(target_arch = "wasm32")]
            wasm_rx: None,
            probe: None,
            reflection_probe: None,
            cell_size: None,
        }
    }

    /// How far screen-space ambient occlusion should reach while this bake is shown.
    ///
    /// The baked volume already contains occlusion by anything larger than its probe
    /// spacing, so ambient occlusion is limited to finer detail; reaching further
    /// would darken the same corners twice.
    pub fn ambient_occlusion_radius(&self, default_radius: f32) -> f32 {
        match self.cell_size {
            Some(cell) => (cell * AO_RADIUS_PER_CELL).clamp(MIN_AO_RADIUS, default_radius),
            None => default_radius,
        }
    }

    /// Cancel any in-flight background bake and restart the settle counter so stale
    /// irradiance volumes from superseded settings (e.g. a previous exposure EV or
    /// IBL intensity) can never land after a runtime settings change.
    pub fn invalidate(&mut self) {
        self.running = None;
        #[cfg(target_arch = "wasm32")]
        {
            self.wasm_job = None;
            self.wasm_rx = None;
        }
        self.stable_frames = 0;
        self.waiting_since = None;
    }

    /// True while a GI bake is waiting to settle or actively running GPU/CPU passes.
    pub fn is_busy(&self) -> bool {
        if !self.enabled || !self.active {
            return false;
        }
        #[cfg(target_arch = "wasm32")]
        if self.wasm_job.is_some() || self.wasm_rx.is_some() {
            return true;
        }
        self.running.is_some() || self.baked_signature != Some(self.signature)
    }

    /// True once the lighting on screen reflects the current scene, i.e. there is
    /// no bake pending or running. Used to hold back automatic screenshots.
    pub fn settled(&self) -> bool {
        !self.is_busy()
    }
}

/// Keep the reach of screen-space ambient occlusion in step with the bake on screen.
pub fn sync_ambient_occlusion_radius_system(
    gi: Res<GiBakeState>,
    mut ssao_q: Query<&mut ScreenSpaceAmbientOcclusion>,
) {
    let radius = gi.ambient_occlusion_radius(SSAO_RADIUS);
    for mut ssao in &mut ssao_q {
        if (ssao.radius - radius).abs() > 1e-4 {
            ssao.radius = radius;
        }
    }
}

fn hash_f32(h: &mut impl Hasher, v: f32) {
    ((v * 1000.0).round() as i64).hash(h);
}

fn hash_vec3(h: &mut impl Hasher, v: Vec3) {
    hash_f32(h, v.x);
    hash_f32(h, v.y);
    hash_f32(h, v.z);
}

#[derive(bevy::ecs::system::SystemParam)]
#[allow(clippy::type_complexity)]
pub struct GiSceneChanges<'w, 's> {
    changed_mesh_q: Query<
        'w,
        's,
        (),
        Or<(
            Added<Mesh3d>,
            Changed<Mesh3d>,
            Changed<MeshMaterial3d<StandardMaterial>>,
        )>,
    >,
    removed_meshes: RemovedComponents<'w, 's, Mesh3d>,
    changed_dir_q: Query<
        'w,
        's,
        (),
        (
            Or<(
                Added<DirectionalLight>,
                Changed<DirectionalLight>,
                Changed<GlobalTransform>,
                Changed<SunDisc>,
            )>,
            Without<SunSample>,
        ),
    >,
    removed_dirs: RemovedComponents<'w, 's, DirectionalLight>,
    changed_point_q: Query<
        'w,
        's,
        (),
        Or<(Added<PointLight>, Changed<PointLight>, Changed<GlobalTransform>)>,
    >,
    removed_points: RemovedComponents<'w, 's, PointLight>,
    changed_spot_q: Query<
        'w,
        's,
        (),
        Or<(Added<SpotLight>, Changed<SpotLight>, Changed<GlobalTransform>)>,
    >,
    removed_spots: RemovedComponents<'w, 's, SpotLight>,
}

#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn gi_bake_system(
    mut commands: Commands,
    mut gi: ResMut<GiBakeState>,
    quality: Res<QualityState>,
    sync: Res<SceneSyncState>,
    asset_server: Res<AssetServer>,
    meshes: Res<Assets<Mesh>>,
    materials: Res<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
    mesh_q: Query<(Entity, &Mesh3d, &MeshMaterial3d<StandardMaterial>, &GlobalTransform)>,
    roots: Query<&WorldAssetRoot>,
    dir_q: Query<(&DirectionalLight, &GlobalTransform, Option<&SunDisc>), Without<SunSample>>,
    point_q: Query<(&PointLight, &GlobalTransform)>,
    spot_q: Query<(&SpotLight, &GlobalTransform)>,
    mut changes: GiSceneChanges,
) {
    let any_removed = !changes.removed_meshes.is_empty()
        || !changes.removed_dirs.is_empty()
        || !changes.removed_points.is_empty()
        || !changes.removed_spots.is_empty();
    if any_removed {
        changes.removed_meshes.clear();
        changes.removed_dirs.clear();
        changes.removed_points.clear();
        changes.removed_spots.clear();
    }

    let active = !cfg!(target_arch = "wasm32")
        && gi.enabled
        && (quality.flags & QUALITY_IBL) != 0
        && quality.env_map_cubemap.is_some()
        && !quality.env_map_is_default
        && sync.received_snapshot;
    gi.active = active;
    if !active {
        if let Some(probe) = gi.probe.take() {
            commands.entity(probe).despawn();
        }
        gi.cell_size = None;
        gi.baked_signature = None;
        gi.running = None;
        gi.stable_frames = 0;
        if let Some(probe) = gi.reflection_probe.take() {
            commands.entity(probe).despawn();
        }
        return;
    }

    // O(1) steady-state fast path: once GI is baked for the current signature and
    // no mesh, material, light, quality, or snapshot state changed this tick (and no
    // background bake is in flight), skip the O(N) per-frame SipHash pass completely.
    if gi.running.is_none()
        && gi.baked_signature == Some(gi.signature)
        && !any_removed
        && !quality.is_changed()
        && !sync.is_changed()
        && changes.changed_mesh_q.is_empty()
        && changes.changed_dir_q.is_empty()
        && changes.changed_point_q.is_empty()
        && changes.changed_spot_q.is_empty()
    {
        return;
    }

    // Compute the current scene/lighting/exposure signature BEFORE checking any finished
    // background bake so stale bakes from superseded settings can never be installed.
    let mut entities = 0u64;
    for (entity, mesh, material, _) in mesh_q.iter() {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        entity.hash(&mut h);
        mesh.0.id().hash(&mut h);
        material.0.id().hash(&mut h);
        entities = entities.wrapping_add(h.finish());
    }
    let mut lights = 0u64;
    let mut hash_light = |kind: u8, color: Color, power: f32, a: Vec3, b: Vec3, extra: [f32; 3]| {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        kind.hash(&mut h);
        hash_vec3(&mut h, linear_rgb(color));
        hash_f32(&mut h, power / 100.0);
        hash_vec3(&mut h, a);
        hash_vec3(&mut h, b);
        extra.iter().for_each(|v| hash_f32(&mut h, *v));
        lights = lights.wrapping_add(h.finish());
    };
    // A sun split into shadow samples is baked as the single light it stands for.
    let sun_illuminance =
        |l: &DirectionalLight, disc: Option<&SunDisc>| disc.map_or(l.illuminance, |d| d.illuminance);
    for (l, t, disc) in dir_q.iter() {
        let to_light = t.affine().transform_vector3(Vec3::Z).normalize_or_zero();
        hash_light(0, l.color, sun_illuminance(l, disc), to_light, Vec3::ZERO, [0.0; 3]);
    }
    for (l, t) in point_q.iter() {
        hash_light(1, l.color, l.intensity, t.translation(), Vec3::ZERO, [l.range, 0.0, 0.0]);
    }
    for (l, t) in spot_q.iter() {
        let dir = t.affine().transform_vector3(Vec3::NEG_Z).normalize_or_zero();
        hash_light(
            2,
            l.color,
            l.intensity,
            t.translation(),
            dir,
            [l.range, l.inner_angle, l.outer_angle],
        );
    }
    let effective_sky_intensity = quality
        .ibl_intensity_override
        .unwrap_or(quality.env_map_intensity)
        .max(1.0);
    let mut h = std::collections::hash_map::DefaultHasher::new();
    entities.hash(&mut h);
    lights.hash(&mut h);
    quality.env_map_path.hash(&mut h);
    effective_sky_intensity.to_bits().hash(&mut h);
    quality.exposure_ev.to_bits().hash(&mut h);
    let signature = h.finish();

    // Apply a finished bake ONLY if its signature still matches the current scene & settings.
    let finished = match gi.running.as_ref().map(|rx| rx.try_recv()) {
        Some(Ok(out)) => Some(out),
        Some(Err(crossbeam_channel::TryRecvError::Disconnected)) => {
            warn!("Global illumination bake failed; keeping the previous lighting");
            gi.running = None;
            gi.baked_signature = Some(gi.signature);
            None
        }
        _ => None,
    };
    if let Some(out) = finished {
        gi.running = None;
        if out.signature != signature {
            debug!("Discarding stale global illumination bake (signature changed while in flight)");
        } else {
            let mut image = Image::new(
                Extent3d {
                    width: out.dims.x,
                    height: out.dims.y * 2,
                    depth_or_array_layers: out.dims.z * 3,
                },
                TextureDimension::D3,
                out.texels,
                TextureFormat::Rgba16Float,
                RenderAssetUsages::RENDER_WORLD,
            );
            image.sampler = bevy::image::ImageSampler::linear();
            if let Some(old) = gi.probe.take() {
                commands.entity(old).despawn();
            }
            let probe = commands
                .spawn((
                    LightProbe::default(),
                    IrradianceVolume {
                        voxels: images.add(image),
                        intensity: VOLUME_SCALE,
                        affects_lightmapped_meshes: true,
                    },
                    Transform::from_translation(out.center).with_scale(out.size),
                ))
                .id();
            gi.probe = Some(probe);
            gi.baked_signature = Some(out.signature);
            gi.cell_size = Some(out.cell_size);

            // Reflection probe: a cubemap of the lit scene, projected onto the scene bounds so
            // surfaces reflect what is actually next to them rather than the open sky.
            if let Some(old) = gi.reflection_probe.take() {
                commands.entity(old).despawn();
            }
            if let Some(reflection) = out.reflection {
                let cubemap = cubemap_image_from_rgba16f(REFLECTION_FACE_SIZE, reflection.faces);
                // Uniform scale keeps cubemap directions undistorted; the box is given separately.
                let scale = reflection.influence.max(1e-3);
                let entity = commands
                    .spawn((
                        LightProbe::default(),
                        GeneratedEnvironmentMapLight {
                            environment_map: images.add(cubemap),
                            intensity: VOLUME_SCALE,
                            rotation: Quat::IDENTITY,
                            affects_lightmapped_mesh_diffuse: true,
                        },
                        ParallaxCorrection::Custom(reflection.room_half / scale),
                        Transform::from_translation(reflection.origin).with_scale(Vec3::splat(scale)),
                    ))
                    .id();
                gi.reflection_probe = Some(entity);
            }
            info!("Baked global illumination: {}", out.summary);
        }
    }

    if signature != gi.signature {
        gi.signature = signature;
        gi.invalidate();
        return;
    }
    gi.stable_frames = gi.stable_frames.saturating_add(1);
    if gi.stable_frames < SETTLE_FRAMES
        || gi.running.is_some()
        || gi.baked_signature == Some(signature)
    {
        return;
    }

    // Wait for glTF scenes and their textures before baking, but not forever.
    let waited = gi.waiting_since.get_or_insert_with(Instant::now).elapsed();
    let timed_out = waited.as_secs_f32() > ASSET_WAIT_TIMEOUT_SECS;
    let scenes_loaded = roots
        .iter()
        .all(|root| asset_server.is_loaded_with_dependencies(root.0.id()));
    if !scenes_loaded && !timed_out {
        return;
    }
    let exposure = 1.0 / (2.0f32.powf(quality.exposure_ev) * 1.2);
    let Some((tris, bake_materials)) = gather_scene(&mesh_q, &meshes, &materials, &images, exposure)
    else {
        if timed_out {
            warn!("Global illumination bake skipped: scene assets did not finish loading");
            gi.baked_signature = Some(signature);
        }
        return;
    };
    if tris.is_empty() {
        gi.baked_signature = Some(signature);
        return;
    }

    let mut bake_lights = Vec::new();
    for (l, t, disc) in dir_q.iter() {
        bake_lights.push(BakeLight::Directional {
            to_light: t.affine().transform_vector3(Vec3::Z).normalize_or(Vec3::Y),
            illuminance: linear_rgb(l.color) * sun_illuminance(l, disc),
        });
    }
    for (l, t) in point_q.iter() {
        bake_lights.push(BakeLight::Punctual {
            pos: t.translation(),
            intensity: linear_rgb(l.color) * (l.intensity / (4.0 * PI)),
            inv_range_sq: 1.0 / (l.range * l.range).max(1e-6),
            spot: None,
        });
    }
    for (l, t) in spot_q.iter() {
        let cos_outer = l.outer_angle.cos();
        let scale = 1.0 / (l.inner_angle.cos() - cos_outer).max(1e-4);
        bake_lights.push(BakeLight::Punctual {
            pos: t.translation(),
            intensity: linear_rgb(l.color) * (l.intensity / (4.0 * PI)),
            inv_range_sq: 1.0 / (l.range * l.range).max(1e-6),
            spot: Some((
                t.affine().transform_vector3(Vec3::NEG_Z).normalize_or(Vec3::NEG_Y),
                scale,
                -cos_outer * scale,
            )),
        });
    }

    let mut bmin = Vec3::splat(f32::MAX);
    let mut bmax = Vec3::splat(f32::MIN);
    for t in &tris {
        for v in [t.v0, t.v0 + t.e1, t.v0 + t.e2] {
            bmin = bmin.min(v);
            bmax = bmax.max(v);
        }
    }
    bmin -= VOLUME_PADDING;
    bmax += VOLUME_PADDING;
    let extent = (bmax - bmin).max(Vec3::splat(MIN_CELL_SIZE));
    let mut cell = (extent.max_element() / TARGET_CELLS_ON_LONGEST_AXIS).clamp(MIN_CELL_SIZE, MAX_CELL_SIZE);
    let dims_for = |cell: f32| (extent / cell).ceil().max(Vec3::splat(2.0)).as_uvec3();
    while {
        let d = dims_for(cell);
        (d.x * d.y * d.z) as usize > MAX_VOXELS
    } {
        cell *= 1.1;
    }
    let dims = dims_for(cell);
    // Stretch the cells slightly per axis so the grid covers the bounds exactly.
    let cell = extent / dims.as_vec3();

    let input = BakeInput {
        signature,
        tris,
        materials: bake_materials,
        lights: bake_lights,
        sky: quality.env_sky.clone(),
        sky_intensity: effective_sky_intensity,
        grid_min: bmin,
        cell,
        dims,
        room_min: bmin + VOLUME_PADDING,
        room_max: bmax - VOLUME_PADDING,
    };
    #[cfg(not(target_arch = "wasm32"))]
    {
        let (tx, rx) = bounded(1);
        gi.running = Some(rx);
        std::thread::spawn(move || {
            let _ = tx.send(run_bake(input));
        });
    }
    #[cfg(target_arch = "wasm32")]
    {
        let _ = input;
        gi.baked_signature = Some(signature);
    }
}

#[cfg(target_arch = "wasm32")]
#[derive(bevy::ecs::system::SystemParam)]
pub struct WasmGiAssets<'w> {
    asset_server: Res<'w, AssetServer>,
    meshes: Res<'w, Assets<Mesh>>,
    materials: Res<'w, Assets<StandardMaterial>>,
    images: ResMut<'w, Assets<Image>>,
    shader_buffers: ResMut<'w, Assets<bevy::render::storage::ShaderBuffer>>,
    mean_cache: Option<Res<'w, crate::mipmap::TextureMeanCache>>,
}

/// Non-blocking WebGPU WGSL compute Global Illumination baker for `wasm32`.
///
/// Reuses `V2BvhCache`'s cached 2-level SAH BLAS, executes chunked WGSL compute passes
/// across a few frames (direct + GPU ping-pong dilation + 2 indirect diffuse bounces),
/// reads back asynchronously via `map_async()`, and installs the baked 3D Ambient Cube
/// volume into `WebGiVolumeState` with zero ongoing per-frame compute overhead.
#[cfg(target_arch = "wasm32")]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn wasm_gi_bake_system(
    mut gi: ResMut<GiBakeState>,
    quality: Res<QualityState>,
    sync: Res<SceneSyncState>,
    mut v2_state: ResMut<crate::remote_v2::V2ServerState>,
    gpu_handles: Res<crate::remote_v2::V2SharedGpuHandles>,
    mut web_gi: ResMut<crate::gi_bake_gpu::WebGiVolumeState>,
    assets: WasmGiAssets,
    mesh_q: Query<(
        Entity,
        &Mesh3d,
        Option<&MeshMaterial3d<StandardMaterial>>,
        Option<&crate::gi_bake_gpu::WebGiBaseMaterial>,
        &GlobalTransform,
        Option<&crate::remote_v2::V2VisualMeta>,
    )>,
    dir_q: Query<(&DirectionalLight, &GlobalTransform, Option<&SunDisc>), Without<SunSample>>,
    point_q: Query<(&PointLight, &GlobalTransform)>,
    spot_q: Query<(&SpotLight, &GlobalTransform)>,
    mut changes: GiSceneChanges,
) {
    let WasmGiAssets {
        asset_server,
        meshes,
        materials,
        mut images,
        mut shader_buffers,
        mean_cache,
    } = assets;
    use crate::gi_bake_gpu::{
        GiGpuInstance, GiGpuLight, WASM_MAX_VOXELS, WASM_TARGET_CELLS_ON_LONGEST_AXIS,
        WasmGiBakeInput, WasmGpuGiBakeJob,
    };
    use crate::remote_v2::{PrimBounds, build_flat_bvh, is_gui_only_visibility};

    const WASM_SETTLE_FRAMES: u32 = 12;

    let any_removed = !changes.removed_meshes.is_empty()
        || !changes.removed_dirs.is_empty()
        || !changes.removed_points.is_empty()
        || !changes.removed_spots.is_empty();
    if any_removed {
        changes.removed_meshes.clear();
        changes.removed_dirs.clear();
        changes.removed_points.clear();
        changes.removed_spots.clear();
    }

    // Wait for explicit `.hdr` downloads to finish before baking, while allowing worlds
    // without an `.hdr` (Shapes / uploaded .zip / Fuel worlds) to bake using studio sky + SDF lights.
    let explicit_hdr_pending = quality
        .env_map_path
        .as_deref()
        .is_some_and(|p| !p.starts_with("__default_studio__"))
        && quality.env_map_is_default;
    let active = gi.enabled
        && (quality.flags & QUALITY_IBL) != 0
        && quality.env_map_cubemap.is_some()
        && !explicit_hdr_pending
        && sync.received_snapshot;
    gi.active = active;
    if !active {
        gi.cell_size = None;
        gi.baked_signature = None;
        gi.wasm_job = None;
        gi.wasm_rx = None;
        gi.stable_frames = 0;
        gi.waiting_since = None;
        web_gi.clear();
        return;
    }

    // O(1) steady-state fast path: zero per-frame compute and zero scene hashing once baked!
    if gi.wasm_job.is_none()
        && gi.wasm_rx.is_none()
        && gi.baked_signature == Some(gi.signature)
        && !any_removed
        && !quality.is_changed()
        && !sync.is_changed()
        && changes.changed_mesh_q.is_empty()
        && changes.changed_dir_q.is_empty()
        && changes.changed_point_q.is_empty()
        && changes.changed_spot_q.is_empty()
    {
        return;
    }

    // Compute scene/lighting/exposure signature using original StandardMaterial IDs
    // (preserving identical signature before & after WebGiMaterial wrapping).
    let mut entities = 0u64;
    let mut world_mesh_count = 0usize;
    for (entity, mesh, std_mat, wrapped_base, _, meta_opt) in mesh_q.iter() {
        if meta_opt.is_some_and(|m| is_gui_only_visibility(m.visibility_mask)) {
            continue;
        }
        let Some(mat_id) = std_mat
            .map(|m| m.0.id())
            .or_else(|| wrapped_base.map(|b| b.0.id()))
        else {
            continue;
        };
        let mut h = std::collections::hash_map::DefaultHasher::new();
        entity.hash(&mut h);
        mesh.0.id().hash(&mut h);
        mat_id.hash(&mut h);
        entities = entities.wrapping_add(h.finish());
        world_mesh_count += 1;
    }

    let mut lights_hash = 0u64;
    let mut hash_light = |kind: u8, color: Color, power: f32, a: Vec3, b: Vec3, extra: [f32; 3]| {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        kind.hash(&mut h);
        hash_vec3(&mut h, linear_rgb(color));
        hash_f32(&mut h, power / 100.0);
        hash_vec3(&mut h, a);
        hash_vec3(&mut h, b);
        extra.iter().for_each(|v| hash_f32(&mut h, *v));
        lights_hash = lights_hash.wrapping_add(h.finish());
    };
    let sun_illuminance =
        |l: &DirectionalLight, disc: Option<&SunDisc>| disc.map_or(l.illuminance, |d| d.illuminance);
    for (l, t, disc) in dir_q.iter() {
        let to_light = t.affine().transform_vector3(Vec3::Z).normalize_or_zero();
        hash_light(0, l.color, sun_illuminance(l, disc), to_light, Vec3::ZERO, [0.0; 3]);
    }
    for (l, t) in point_q.iter() {
        hash_light(1, l.color, l.intensity, t.translation(), Vec3::ZERO, [l.range, 0.0, 0.0]);
    }
    for (l, t) in spot_q.iter() {
        let dir = t.affine().transform_vector3(Vec3::NEG_Z).normalize_or_zero();
        hash_light(
            2,
            l.color,
            l.intensity,
            t.translation(),
            dir,
            [l.range, l.inner_angle, l.outer_angle],
        );
    }
    let effective_sky_intensity = quality
        .ibl_intensity_override
        .unwrap_or(quality.env_map_intensity)
        .max(1.0);
    let mut h = std::collections::hash_map::DefaultHasher::new();
    entities.hash(&mut h);
    lights_hash.hash(&mut h);
    quality.env_map_path.hash(&mut h);
    quality.env_map_is_default.hash(&mut h);
    effective_sky_intensity.to_bits().hash(&mut h);
    quality.exposure_ev.to_bits().hash(&mut h);
    let signature = h.finish();

    // Check if an in-flight async WebGPU readback completed.
    let finished = match gi.wasm_rx.as_ref().map(|rx| rx.try_recv()) {
        Some(Ok(res)) => Some(res),
        Some(Err(crossbeam_channel::TryRecvError::Disconnected)) => {
            warn!("[bevy-v2-gi] WebGPU GI bake channel closed unexpectedly");
            gi.wasm_rx = None;
            gi.wasm_job = None;
            gi.baked_signature = Some(gi.signature);
            None
        }
        _ => None,
    };
    if let Some(res) = finished {
        gi.wasm_rx = None;
        gi.wasm_job = None;
        if res.signature != signature {
            debug!("[bevy-v2-gi] Discarding stale WebGPU GI bake (signature changed while in flight)");
        } else {
            web_gi.install(&res, &mut shader_buffers, &mut images);
            gi.baked_signature = Some(res.signature);
            gi.cell_size = Some(res.cell_size);
            info!("Baked global illumination: {}", res.summary);
        }
    }

    // If scene/light/exposure signature changed, cancel stale in-flight GPU work and clear
    // the previous world's GI volume so new worlds never display mismatched lighting while baking.
    if signature != gi.signature {
        gi.signature = signature;
        gi.invalidate();
        web_gi.clear();
        return;
    }

    // Step an active chunked WebGPU compute job (1 chunk per frame -> smooth 60 FPS).
    if let Some(ref mut job) = gi.wasm_job {
        if job.signature != signature {
            gi.wasm_job = None;
            gi.wasm_rx = None;
        } else if !job.is_readback_submitted() {
            job.step(&gpu_handles);
        }
        return;
    }
    if gi.wasm_rx.is_some() || gi.baked_signature == Some(signature) {
        return;
    }

    // Hold until scene downloads complete and mesh set stabilizes.
    if world_mesh_count == 0 || v2_state.has_pending_web_assets() {
        gi.stable_frames = 0;
        return;
    }
    gi.stable_frames = gi.stable_frames.saturating_add(1);
    if gi.stable_frames < WASM_SETTLE_FRAMES {
        return;
    }
    if gpu_handles.0.get().is_none() {
        return;
    }

    let waited = gi.waiting_since.get_or_insert_with(Instant::now).elapsed();
    let timed_out = waited.as_secs_f32() > ASSET_WAIT_TIMEOUT_SECS;

    // Collect opaque world instances reusing V2BvhCache's cached 2-level SAH BLAS!
    let exposure = 1.0 / (2.0f32.powf(quality.exposure_ev) * 1.2);
    let mut mat_cache: HashMap<AssetId<StandardMaterial>, Option<BakeMaterial>> = HashMap::new();
    let mut tex_mean_local: HashMap<AssetId<Image>, Option<Vec4>> = HashMap::new();
    let mut raw_instances: Vec<GiGpuInstance> = Vec::new();
    let mut prims: Vec<PrimBounds> = Vec::new();
    let mut bmin = Vec3::splat(f32::MAX);
    let mut bmax = Vec3::splat(f32::MIN);

    let bvh = v2_state.bvh_mut();
    for (_, mesh3d, std_mat, wrapped_base, gtf, meta_opt) in mesh_q.iter() {
        if meta_opt.is_some_and(|m| is_gui_only_visibility(m.visibility_mask)) {
            continue;
        }
        let Some(mat_id) = std_mat
            .map(|m| m.0.id())
            .or_else(|| wrapped_base.map(|b| b.0.id()))
        else {
            continue;
        };
        let bake_mat = match mat_cache.get(&mat_id) {
            Some(bm) => *bm,
            None => {
                let Some(mat) = materials.get(mat_id) else {
                    if !timed_out {
                        return;
                    }
                    continue;
                };
                let mut resolve_mean = |handle: &Option<Handle<Image>>| -> Option<Option<Vec4>> {
                    let Some(handle) = handle else {
                        return Some(None);
                    };
                    let id = handle.id();
                    if let Some(cached) = tex_mean_local.get(&id) {
                        return Some(*cached);
                    }
                    if let Some(m) = mean_cache.as_ref().and_then(|c| c.0.get(&id).copied()) {
                        tex_mean_local.insert(id, Some(m));
                        return Some(Some(m));
                    }
                    if let Some(img) = images.get(id) {
                        let m = average_texel(img);
                        tex_mean_local.insert(id, m);
                        return Some(m);
                    }
                    if asset_server.is_loaded(id) || timed_out {
                        tex_mean_local.insert(id, None);
                        return Some(None);
                    }
                    None
                };
                let Some(base_tex) = resolve_mean(&mat.base_color_texture) else {
                    return;
                };
                let Some(emissive_tex) = resolve_mean(&mat.emissive_texture) else {
                    return;
                };
                let Some(metal_tex) = resolve_mean(&mat.metallic_roughness_texture) else {
                    return;
                };
                let bm = if matches!(mat.alpha_mode, AlphaMode::Opaque) && !mat.unlit {
                    let base = LinearRgba::from(mat.base_color);
                    let tex = base_tex.unwrap_or(Vec4::ONE);
                    let metallic = (mat.metallic * metal_tex.map_or(1.0, |m| m.z)).clamp(0.0, 1.0);
                    let base_color = (Vec3::new(base.red, base.green, base.blue) * tex.truncate())
                        .clamp(Vec3::ZERO, Vec3::ONE);
                    let diffuse = base_color * (1.0 - metallic);
                    let dielectric_f0 = 0.16 * mat.reflectance * mat.reflectance;
                    let f0 = Vec3::splat(dielectric_f0).lerp(base_color, metallic);
                    let weight = mat.emissive_exposure_weight.clamp(0.0, 1.0);
                    let to_nits = weight + (1.0 - weight) / exposure.max(1e-9);
                    let emissive = Vec3::new(mat.emissive.red, mat.emissive.green, mat.emissive.blue)
                        * emissive_tex.map_or(Vec3::ONE, |e| e.truncate())
                        * to_nits;
                    Some(BakeMaterial::new(
                        diffuse,
                        f0,
                        emissive,
                        mat.double_sided || mat.cull_mode.is_none(),
                    ))
                } else {
                    None
                };
                mat_cache.insert(mat_id, bm);
                bm
            }
        };
        let Some(bm) = bake_mat else {
            continue;
        };

        let Some(blas) = bvh.ensure_blas(mesh3d.0.id(), &meshes) else {
            if meshes.get(mesh3d.0.id()).is_none() && !timed_out {
                return;
            }
            continue;
        };
        let world_mat = gtf.to_matrix();
        if world_mat.determinant().abs() < 1e-12 {
            continue;
        }
        let inv_world = world_mat.inverse();
        let mut wmin = Vec3::splat(f32::INFINITY);
        let mut wmax = Vec3::splat(f32::NEG_INFINITY);
        for cx in [blas.local_min.x, blas.local_max.x] {
            for cy in [blas.local_min.y, blas.local_max.y] {
                for cz in [blas.local_min.z, blas.local_max.z] {
                    let wp = world_mat.transform_point3(Vec3::new(cx, cy, cz));
                    wmin = wmin.min(wp);
                    wmax = wmax.max(wp);
                }
            }
        }
        if !wmin.is_finite() || !wmax.is_finite() {
            continue;
        }
        bmin = bmin.min(wmin);
        bmax = bmax.max(wmax);
        let idx = raw_instances.len();
        raw_instances.push(GiGpuInstance {
            inv_world: inv_world.to_cols_array_2d(),
            blas_node_offset: blas.node_offset,
            blas_tri_offset: blas.tri_offset,
            two_sided: if bm.two_sided { 1 } else { 0 },
            _pad0: 0,
            diffuse: bm.diffuse.to_array(),
            _pad1: 0.0,
            f0: bm.f0.to_array(),
            _pad2: 0.0,
            albedo: bm.albedo.to_array(),
            _pad3: 0.0,
            emissive: bm.emissive.to_array(),
            _pad4: 0.0,
        });
        prims.push(PrimBounds {
            bmin: wmin,
            bmax: wmax,
            centroid: (wmin + wmax) * 0.5,
            orig_idx: idx,
        });
    }

    if raw_instances.is_empty() {
        gi.baked_signature = Some(signature);
        return;
    }

    let blas_version = bvh.blas_version();
    let blas_nodes = bvh.blas_nodes();
    let blas_tris = bvh.blas_tris();
    let (tlas_nodes, ordered) = build_flat_bvh(&mut prims, 2);
    let tlas_instances: Vec<GiGpuInstance> = ordered.iter().map(|&i| raw_instances[i]).collect();

    let mut gpu_lights: Vec<GiGpuLight> = Vec::new();
    for (l, t, disc) in dir_q.iter() {
        let to_light = t.affine().transform_vector3(Vec3::Z).normalize_or(Vec3::Y);
        let illum = linear_rgb(l.color) * sun_illuminance(l, disc);
        gpu_lights.push(GiGpuLight {
            pos_or_dir: to_light.to_array(),
            kind: 0,
            color_power: illum.to_array(),
            inv_range_sq: 0.0,
            spot_dir: [0.0; 3],
            spot_scale: 0.0,
            spot_offset: 0.0,
            _p0: 0.0,
            _p1: 0.0,
            _p2: 0.0,
        });
    }
    for (l, t) in point_q.iter() {
        let intensity = linear_rgb(l.color) * (l.intensity / (4.0 * PI));
        gpu_lights.push(GiGpuLight {
            pos_or_dir: t.translation().to_array(),
            kind: 1,
            color_power: intensity.to_array(),
            inv_range_sq: 1.0 / (l.range * l.range).max(1e-6),
            spot_dir: [0.0; 3],
            spot_scale: 0.0,
            spot_offset: 0.0,
            _p0: 0.0,
            _p1: 0.0,
            _p2: 0.0,
        });
    }
    for (l, t) in spot_q.iter() {
        let cos_outer = l.outer_angle.cos();
        let scale = 1.0 / (l.inner_angle.cos() - cos_outer).max(1e-4);
        let intensity = linear_rgb(l.color) * (l.intensity / (4.0 * PI));
        let dir = t.affine().transform_vector3(Vec3::NEG_Z).normalize_or(Vec3::NEG_Y);
        gpu_lights.push(GiGpuLight {
            pos_or_dir: t.translation().to_array(),
            kind: 2,
            color_power: intensity.to_array(),
            inv_range_sq: 1.0 / (l.range * l.range).max(1e-6),
            spot_dir: dir.to_array(),
            spot_scale: scale,
            spot_offset: -cos_outer * scale,
            _p0: 0.0,
            _p1: 0.0,
            _p2: 0.0,
        });
    }

    let (sky_w, sky_h, sky_pixels) = if let Some(ref sky) = quality.env_sky {
        sky.blurred_rgba_f32()
    } else {
        let (amb, bg) = v2_state.world_ambient_background();
        crate::env_map::studio_sky_blurred_rgba_f32(amb, bg)
    };

    bmin -= VOLUME_PADDING;
    bmax += VOLUME_PADDING;
    let extent = (bmax - bmin).max(Vec3::splat(MIN_CELL_SIZE));
    let mut cell =
        (extent.max_element() / WASM_TARGET_CELLS_ON_LONGEST_AXIS).clamp(MIN_CELL_SIZE, MAX_CELL_SIZE);
    let dims_for = |c: f32| (extent / c).ceil().max(Vec3::splat(2.0)).as_uvec3();
    while {
        let d = dims_for(cell);
        (d.x * d.y * d.z) as usize > WASM_MAX_VOXELS
    } {
        cell *= 1.1;
    }
    let dims = dims_for(cell);
    let cell = extent / dims.as_vec3();

    let input = WasmGiBakeInput {
        signature,
        blas_version,
        blas_nodes,
        blas_tris,
        tlas_nodes,
        tlas_instances,
        lights: gpu_lights,
        sky_w,
        sky_h,
        sky_pixels,
        sky_intensity: effective_sky_intensity,
        grid_min: bmin,
        cell,
        dims,
    };
    let (tx, rx) = bounded(1);
    if let Some(mut job) = WasmGpuGiBakeJob::start(input, &gpu_handles, tx) {
        job.step(&gpu_handles);
        gi.wasm_job = Some(job);
        gi.wasm_rx = Some(rx);
    } else {
        warn!("[bevy-v2-gi] Failed to launch WebGPU compute GI job; skipping for current signature");
        gi.baked_signature = Some(signature);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::ecs::system::RunSystemOnce;

    #[test]
    fn test_stale_in_flight_gi_bake_is_discarded() {
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, AssetPlugin::default()));
        app.init_asset::<Mesh>()
            .init_asset::<StandardMaterial>()
            .init_asset::<Image>();

        let cubemap_h = app
            .world_mut()
            .resource_mut::<Assets<Image>>()
            .add(Image::default());

        let mut quality = QualityState::default();
        quality.flags = QUALITY_IBL;
        quality.env_map_cubemap = Some(cubemap_h);
        quality.env_map_is_default = false;
        quality.exposure_ev = 9.7;

        let mut sync = SceneSyncState::new(None, None, None);
        sync.received_snapshot = true;

        // Pre-populate an already-completed stale bake from a superseded exposure (e.g. 11.5 EV)
        let (tx, rx) = bounded(1);
        tx.send(BakeOutput {
            signature: 0xDEAD_BEEF_CAFE_BABE,
            dims: UVec3::new(2, 2, 2),
            texels: vec![0u8; 2 * 4 * 6 * 8],
            center: Vec3::ZERO,
            size: Vec3::splat(2.0),
            cell_size: 1.0,
            reflection: None,
            summary: "stale".into(),
        })
        .unwrap();

        let mut gi = GiBakeState::new(true);
        gi.running = Some(rx);

        app.insert_resource(quality)
            .insert_resource(sync)
            .insert_resource(gi);

        app.world_mut().run_system_once(gi_bake_system).unwrap();

        let gi_after = app.world().resource::<GiBakeState>();
        assert!(gi_after.running.is_none(), "Stale in-flight handle should be cleared");
        assert!(
            gi_after.probe.is_none(),
            "Stale bake output with mismatched signature must NOT be installed"
        );
        assert_ne!(gi_after.baked_signature, Some(0xDEAD_BEEF_CAFE_BABE));

        // Verify invalidate() also cancels an in-flight bake and resets settle frames
        let mut gi_mut = app.world_mut().resource_mut::<GiBakeState>();
        let (_tx2, rx2) = bounded(1);
        gi_mut.running = Some(rx2);
        gi_mut.stable_frames = 25;
        gi_mut.invalidate();
        assert!(gi_mut.running.is_none());
        assert_eq!(gi_mut.stable_frames, 0);
    }

    #[test]
    fn test_reflection_probe_skipped_for_open_studio_and_hollow_hero_models() {
        // 1. Small isolated hero asset (e.g. DamagedHelmet 2x2x2m) with a trapped hollow
        //    interior voxel at (0,0,0) surrounded by open studio sky voxels -> must keep
        //    the view's crisp HDRI reflections (return None).
        let helmet_candidates = vec![
            ReflectionCandidate {
                pos: Vec3::ZERO,
                sky_fraction: 0.05,
                upper_sky_fraction: 0.0,
                min_hit_dist: 0.35,
            },
            ReflectionCandidate {
                pos: Vec3::new(0.8, 0.5, 0.8),
                sky_fraction: 0.90,
                upper_sky_fraction: 0.95,
                min_hit_dist: 0.5,
            },
            ReflectionCandidate {
                pos: Vec3::new(-0.8, 0.5, -0.8),
                sky_fraction: 0.88,
                upper_sky_fraction: 0.95,
                min_hit_dist: 0.5,
            },
        ];
        let (origin, _, _) = select_reflection_probe_origin(
            Vec3::splat(-1.0),
            Vec3::splat(1.0),
            &helmet_candidates,
        );
        assert!(
            origin.is_none(),
            "Small isolated hero model must not spawn an overriding local reflection probe"
        );

        // 2. Large open-top tabletop / outdoor scene (10x4x10m, open sky above) -> None.
        let open_top_candidates = vec![
            ReflectionCandidate {
                pos: Vec3::new(0.0, 1.5, 0.0),
                sky_fraction: 0.55,
                upper_sky_fraction: 0.85,
                min_hit_dist: 1.5,
            },
            ReflectionCandidate {
                pos: Vec3::new(2.0, 2.0, 2.0),
                sky_fraction: 0.60,
                upper_sky_fraction: 0.90,
                min_hit_dist: 2.0,
            },
        ];
        let (origin, _, _) = select_reflection_probe_origin(
            Vec3::new(-5.0, 0.0, -5.0),
            Vec3::new(5.0, 4.0, 5.0),
            &open_top_candidates,
        );
        assert!(
            origin.is_none(),
            "Open-top scenes with sky visibility must keep crisp view HDRI reflections"
        );

        // 3. Large enclosed indoor room (16x6x24m) with a hollow prop at center (0.25m
        //    clearance) and spacious interior voxels -> picks the nearest clear interior voxel.
        let warehouse_candidates = vec![
            ReflectionCandidate {
                pos: Vec3::new(0.0, 3.0, 0.0),
                sky_fraction: 0.0,
                upper_sky_fraction: 0.0,
                min_hit_dist: 0.25, // trapped inside a prop at room center
            },
            ReflectionCandidate {
                pos: Vec3::new(1.5, 3.0, 0.0),
                sky_fraction: 0.02,
                upper_sky_fraction: 0.0,
                min_hit_dist: 2.2,
            },
            ReflectionCandidate {
                pos: Vec3::new(5.0, 3.0, 4.0),
                sky_fraction: 0.03,
                upper_sky_fraction: 0.0,
                min_hit_dist: 2.5,
            },
        ];
        let (origin, med_sky, med_upper) = select_reflection_probe_origin(
            Vec3::new(-8.0, 0.0, -12.0),
            Vec3::new(8.0, 6.0, 12.0),
            &warehouse_candidates,
        );
        assert_eq!(origin, Some(Vec3::new(1.5, 3.0, 0.0)));
        assert!(med_sky < 0.05 && med_upper < 0.05);
    }
}
