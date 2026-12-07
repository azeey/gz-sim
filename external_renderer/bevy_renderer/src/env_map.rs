use std::f32::consts::{PI, TAU};
use std::sync::Arc;

use bevy::asset::RenderAssetUsages;
use bevy::prelude::*;
use bevy::render::render_resource::{
    Extent3d, TextureDimension, TextureFormat, TextureUsages, TextureViewDescriptor,
    TextureViewDimension,
};

/// Convert IEEE-754 f32 to IEEE-754 binary16 (f16) bits.
#[inline]
pub fn f32_to_f16_bits(val: f32) -> u16 {
    let val = if val.is_finite() {
        val.clamp(-65504.0, 65504.0)
    } else {
        0.0
    };
    let bits = val.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let exp = ((bits >> 23) & 0xff) as i32 - 127 + 15;
    let frac = bits & 0x007f_ffff;

    if exp <= 0 {
        if exp < -10 {
            return sign;
        }
        let mant = (frac | 0x0080_0000) >> (1 - exp);
        return sign | ((mant + 0x1000) >> 13) as u16;
    } else if exp >= 31 {
        return sign | 0x7bff; // max finite f16
    }

    let rounded = frac + 0x1000;
    if (rounded & 0x0080_0000) != 0 {
        sign | (((exp + 1).min(30) as u16) << 10)
    } else {
        sign | ((exp as u16) << 10) | ((rounded >> 13) as u16)
    }
}

/// World direction (Bevy, Y-up, right-handed) that samples the texel at `(u, v)`
/// of cubemap face `face` (0=+X, 1=-X, 2=+Y, 3=-Y, 4=+Z, 5=-Z; u right, v down,
/// both in [-1, 1]).
///
/// Cubemap faces are laid out for a left-handed frame, so Bevy negates Z whenever
/// it samples one (skybox, environment light, reflection probes). The direction
/// returned here has that flip applied; without it everything written into a
/// cubemap would come out mirrored.
#[inline]
pub fn cube_face_dir(face: usize, u: f32, v: f32) -> Vec3 {
    // Direction in the cubemap's own (left-handed) frame.
    let d = match face {
        0 => Vec3::new(1.0, -v, -u),  // +X
        1 => Vec3::new(-1.0, -v, u),  // -X
        2 => Vec3::new(u, 1.0, v),    // +Y
        3 => Vec3::new(u, -1.0, -v),  // -Y
        4 => Vec3::new(u, -v, 1.0),   // +Z
        _ => Vec3::new(-u, -v, -1.0), // -Z
    };
    Vec3::new(d.x, d.y, -d.z).normalize()
}

/// Bevy Y-up world direction -> Gazebo Z-up world direction (inverse of the
/// `GazeboWorldRoot` Rx(-90 deg) rotation).
#[inline]
pub fn bevy_to_gz_dir(b: Vec3) -> Vec3 {
    Vec3::new(b.x, -b.z, b.y)
}

/// Gazebo Z-up world direction -> Bevy Y-up world direction.
#[inline]
pub fn gz_to_bevy_dir(g: Vec3) -> Vec3 {
    Vec3::new(g.x, g.z, -g.y)
}

/// A sun-like source found in an HDR environment map.
///
/// Image-based lighting has no visibility term, so a sun left inside the
/// environment map lights (and glints off) every surface, including those that
/// are indoors or behind walls. Pulling it out into an analytic directional
/// light lets it cast real shadows, like a path tracer would.
#[derive(Clone, Debug)]
pub struct ExtractedSun {
    /// Unit direction from the scene toward the sun, Gazebo Z-up world frame.
    pub dir_to_sun_gz: Vec3,
    /// RGB irradiance on a surface facing the sun, in environment-map radiance
    /// units times steradians. Multiply by the environment intensity for lux.
    pub irradiance: Vec3,
    /// Solid angle of the extracted region in steradians.
    pub solid_angle: f32,
    /// Fraction of the whole map's luminous flux that was extracted.
    pub energy_share: f32,
}

/// One resolution of the sky, in Gazebo's Z-up equirectangular layout.
struct SkyLevel {
    width: usize,
    height: usize,
    pixels: Vec<Vec3>,
}

impl SkyLevel {
    /// Bilinearly filtered radiance arriving from the unit Gazebo Z-up direction `dir`.
    fn sample(&self, dir: Vec3) -> Vec3 {
        let u = (0.5 - dir.y.atan2(dir.x) / TAU).rem_euclid(1.0);
        let v = (dir.z.clamp(-1.0, 1.0).acos() / PI).clamp(0.0, 1.0);
        let x = u * self.width as f32 - 0.5;
        let y = (v * self.height as f32 - 0.5).clamp(0.0, (self.height - 1) as f32);
        let (x0, y0) = (x.floor(), y.floor().min((self.height.max(2) - 2) as f32));
        let (fx, fy) = (x - x0, y - y0);
        let wrap = |x: f32| (x as i64).rem_euclid(self.width as i64) as usize;
        let (xa, xb) = (wrap(x0), wrap(x0 + 1.0));
        let (ya, yb) = (y0 as usize, (y0 as usize + 1).min(self.height - 1));
        let at = |x: usize, y: usize| self.pixels[y * self.width + x];
        at(xa, ya)
            .lerp(at(xb, ya), fx)
            .lerp(at(xa, yb).lerp(at(xb, yb), fx), fy)
    }
}

/// Sun-free copy of the environment for the global illumination baker.
pub struct SkyEquirect {
    /// Sharp enough for reflections.
    detail: SkyLevel,
    /// Blurred to roughly the spacing of the rays a light probe casts.
    blurred: SkyLevel,
}

impl SkyEquirect {
    /// Radiance arriving from the unit Gazebo Z-up world direction `dir`.
    #[inline]
    pub fn radiance_gz(&self, dir: Vec3) -> Vec3 {
        self.detail.sample(dir)
    }

    /// The same, averaged over the patch of sky one of a few hundred probe rays
    /// stands for.
    ///
    /// A probe covers the whole sphere with a few hundred rays. Looked up in a
    /// detailed sky they would hit or miss small bright lights by chance, and since
    /// every probe uses the same directions the error would not even average out:
    /// the sky light comes out wrong by tens of percent for studio-style maps.
    #[inline]
    pub fn radiance_blurred_gz(&self, dir: Vec3) -> Vec3 {
        self.blurred.sample(dir)
    }

    /// Export the blurred (`32x16` Gazebo Z-up equirectangular) sky buffer as RGBA f32
    /// texels ready for upload to a WebGPU compute GI storage buffer.
    pub fn blurred_rgba_f32(&self) -> (u32, u32, Vec<[f32; 4]>) {
        let pixels = self
            .blurred
            .pixels
            .iter()
            .map(|c| [c.x, c.y, c.z, 1.0])
            .collect();
        (self.blurred.width as u32, self.blurred.height as u32, pixels)
    }
}

/// Synthesize a `32x16` blurred Gazebo Z-up equirectangular sky buffer matching
/// `synthesize_studio_environment()` for WebGPU GI bakes on worlds without an `.hdr`.
pub fn studio_sky_blurred_rgba_f32(ambient: [f32; 4], background: [f32; 4]) -> (u32, u32, Vec<[f32; 4]>) {
    const W: usize = 32;
    const H: usize = 16;
    let amb = Vec3::new(ambient[0].max(0.0), ambient[1].max(0.0), ambient[2].max(0.0));
    let bg = Vec3::new(background[0].max(0.0), background[1].max(0.0), background[2].max(0.0));
    let amb_lum = (amb.x + amb.y + amb.z) / 3.0;
    let raw_tint = if amb_lum > 1e-4 {
        (amb / amb_lum).clamp(Vec3::splat(0.55), Vec3::splat(1.5))
    } else {
        Vec3::ONE
    };
    let tint = Vec3::ONE.lerp(raw_tint, 0.65);
    let studio_scale = (default_studio_ibl_intensity(ambient) / 998.1).max(0.05);
    let horizon_col = (bg / studio_scale).clamp(Vec3::splat(0.02), Vec3::splat(1.0));
    let nadir_col = (horizon_col * 0.6 + tint * 0.08).min(Vec3::splat(0.35));
    let key_dir = Vec3::new(0.45, -0.45, 0.77).normalize();
    let fill_dir = Vec3::new(-0.62, 0.52, 0.59).normalize();
    let panel_tint = Vec3::new(0.96, 0.98, 1.0);
    let smoothstep = |e0: f32, e1: f32, x: f32| -> f32 {
        let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
        t * t * (3.0 - 2.0 * t)
    };
    let mut out = Vec::with_capacity(W * H);
    for y in 0..H {
        for x in 0..W {
            let g = equirect_dir_gz(x, y, W, H);
            let base = if g.z >= 0.0 {
                let sky_blend = smoothstep(0.06, 0.45, g.z);
                let dome = tint * (0.45 + 0.65 * g.z);
                horizon_col.lerp(dome, sky_blend)
            } else {
                let ground_blend = smoothstep(0.0, 0.35, -g.z);
                horizon_col.lerp(nadir_col, ground_blend)
            };
            let upper_mask = smoothstep(0.10, 0.32, g.z);
            let strip = ((g.z - 0.68) / 0.32).max(0.0);
            let grid = 0.5 + 0.5 * (g.x * 5.0).cos() * (g.y * 5.0).cos();
            let ceiling = strip * strip * (0.55 + 1.25 * grid);
            let key_lobe = g.dot(key_dir).max(0.0).powi(8) * 1.45 * upper_mask;
            let fill_lobe = g.dot(fill_dir).max(0.0).powi(6) * 0.70 * upper_mask;
            let c = base + panel_tint * (ceiling + key_lobe) + tint * fill_lobe;
            out.push([c.x, c.y, c.z, 1.0]);
        }
    }
    (W as u32, H as u32, out)
}

/// 1×1×6 zeroed `Rgba16Float` cubemap used on `wasm32` to suppress unoccluded diffuse IBL
/// while baked WebGPU GI supplies occluded multi-bounce diffuse irradiance and the original
/// high-resolution HDRI `specular_map` remains 100% intact.
pub fn black_cubemap_image() -> Image {
    let mut data = Vec::with_capacity(6 * 8);
    let zero_f16 = f32_to_f16_bits(0.0).to_le_bytes();
    let one_f16 = f32_to_f16_bits(1.0).to_le_bytes();
    for _ in 0..6 {
        data.extend_from_slice(&zero_f16);
        data.extend_from_slice(&zero_f16);
        data.extend_from_slice(&zero_f16);
        data.extend_from_slice(&one_f16);
    }
    cubemap_image_from_rgba16f(1, data)
}

pub struct LoadedEnvironment {
    /// Cubemap for image-based lighting, with any sun removed.
    pub ibl_cubemap: Image,
    /// Unmodified cubemap for the visible skybox. `None` when no sun was
    /// extracted, in which case the IBL cubemap can be shown directly.
    pub sky_cubemap: Option<Image>,
    pub sun: Option<ExtractedSun>,
    pub sky: Arc<SkyEquirect>,
}

#[inline]
fn luminance_at(pixels: &[f32], i: usize) -> f32 {
    0.2126 * pixels[i * 3] + 0.7152 * pixels[i * 3 + 1] + 0.0722 * pixels[i * 3 + 2]
}

/// Direction of equirect pixel centre `(x, y)` in Gazebo's Z-up convention
/// (`u = 0.5 - atan2(wy, wx) / 2pi`, `v = acos(wz) / pi`).
#[inline]
fn equirect_dir_gz(x: usize, y: usize, w: usize, h: usize) -> Vec3 {
    let az = (0.5 - (x as f32 + 0.5) / w as f32) * TAU;
    let polar = (y as f32 + 0.5) / h as f32 * PI;
    let (sp, cp) = polar.sin_cos();
    Vec3::new(sp * az.cos(), sp * az.sin(), cp)
}

/// Angular radius around the brightest pixel that may belong to the sun.
const SUN_GATE_DEG: f32 = 12.0;
/// Pixels brighter than this multiple of the 99th-percentile luminance count as sun.
const SUN_THRESHOLD_OVER_P99: f32 = 8.0;
/// The peak must exceed the threshold by this factor to be considered at all.
const SUN_MIN_PEAK_OVER_THRESHOLD: f32 = 4.0;
/// Minimum share of the map's flux a sun must carry to be worth extracting.
const SUN_MIN_ENERGY_SHARE: f32 = 0.10;
/// Broader sources than this (softboxes, windows) stay in the IBL.
const SUN_MAX_SOLID_ANGLE_SR: f32 = 0.03;

/// Find a compact, dominant light source and clamp it out of `pixels` in place.
fn extract_sun(pixels: &mut [f32], w: usize, h: usize) -> Option<ExtractedSun> {
    let n = w * h;
    let step = (n / 65_536).max(1);
    let mut sample: Vec<f32> = (0..n)
        .step_by(step)
        .map(|i| luminance_at(pixels, i))
        .filter(|v| v.is_finite())
        .collect();
    if sample.len() < 16 {
        return None;
    }
    sample.sort_unstable_by(f32::total_cmp);
    let p99 = sample[((sample.len() as f32 * 0.99) as usize).min(sample.len() - 1)];
    let threshold = (p99 * SUN_THRESHOLD_OVER_P99).max(1e-4);

    let d_theta = PI / h as f32;
    let d_phi = TAU / w as f32;
    let row_solid_angle = |y: usize| d_theta * d_phi * ((y as f32 + 0.5) * d_theta).sin();

    let mut total_flux = 0.0f64;
    let mut peak = 0.0f32;
    let mut peak_i = 0usize;
    for y in 0..h {
        let sa = row_solid_angle(y);
        for x in 0..w {
            let i = y * w + x;
            let l = luminance_at(pixels, i);
            if !l.is_finite() {
                continue;
            }
            total_flux += (l * sa) as f64;
            if l > peak {
                peak = l;
                peak_i = i;
            }
        }
    }
    if total_flux <= 0.0 || peak < threshold * SUN_MIN_PEAK_OVER_THRESHOLD {
        return None;
    }

    let peak_dir = equirect_dir_gz(peak_i % w, peak_i / w, w, h);
    let gate = SUN_GATE_DEG.to_radians();
    let cos_gate = gate.cos();
    let row_span = (gate / d_theta).ceil() as usize + 1;
    let y0 = (peak_i / w).saturating_sub(row_span);
    let y1 = (peak_i / w + row_span).min(h - 1);

    let mut flux = Vec3::ZERO;
    let mut dir_sum = Vec3::ZERO;
    let mut solid_angle = 0.0f32;
    let mut members: Vec<(usize, f32)> = Vec::new();
    for y in y0..=y1 {
        let sa = row_solid_angle(y);
        for x in 0..w {
            let i = y * w + x;
            let l = luminance_at(pixels, i);
            if !(l > threshold) {
                continue;
            }
            let d = equirect_dir_gz(x, y, w, h);
            if d.dot(peak_dir) < cos_gate {
                continue;
            }
            // Leave `threshold` worth of radiance behind as sky; move the rest to the sun.
            let keep = threshold / l;
            let excess = 1.0 - keep;
            let rgb = Vec3::new(pixels[i * 3], pixels[i * 3 + 1], pixels[i * 3 + 2]);
            flux += rgb * (excess * sa);
            dir_sum += d * (l * excess * sa);
            solid_angle += sa;
            members.push((i, keep));
        }
    }

    let flux_lum = 0.2126 * flux.x + 0.7152 * flux.y + 0.0722 * flux.z;
    let energy_share = flux_lum / total_flux as f32;
    if energy_share < SUN_MIN_ENERGY_SHARE
        || solid_angle > SUN_MAX_SOLID_ANGLE_SR
        || dir_sum.length_squared() < 1e-12
    {
        return None;
    }

    for (i, keep) in members {
        pixels[i * 3] *= keep;
        pixels[i * 3 + 1] *= keep;
        pixels[i * 3 + 2] *= keep;
    }

    Some(ExtractedSun {
        dir_to_sun_gz: dir_sum.normalize(),
        irradiance: flux,
        solid_angle,
        energy_share,
    })
}

fn sample_bilinear(pixels: &[f32], w: usize, h: usize, u: f32, v: f32) -> [f32; 3] {
    let fx = u.rem_euclid(1.0) * (w as f32) - 0.5;
    let fy = (v.clamp(0.0, 1.0) * (h as f32) - 0.5).clamp(0.0, (h - 1) as f32);
    let x0 = (fx.floor() as isize).rem_euclid(w as isize) as usize;
    let x1 = (x0 + 1) % w;
    let y0 = (fy.floor() as usize).min(h - 1);
    let y1 = (y0 + 1).min(h - 1);
    let dx = fx - fx.floor();
    let dy = fy - fy.floor();

    let i00 = (y0 * w + x0) * 3;
    let i10 = (y0 * w + x1) * 3;
    let i01 = (y1 * w + x0) * 3;
    let i11 = (y1 * w + x1) * 3;

    let mut out = [0.0f32; 3];
    for c in 0..3 {
        let top = pixels[i00 + c] * (1.0 - dx) + pixels[i10 + c] * dx;
        let bot = pixels[i01 + c] * (1.0 - dx) + pixels[i11 + c] * dx;
        let val = top * (1.0 - dy) + bot * dy;
        out[c] = if val.is_finite() && val > 0.0 { val } else { 0.0 };
    }
    out
}

/// Wrap six `face_size`^2 RGBA16F faces (Bevy cube face order) into a cubemap `Image`.
pub fn cubemap_image_from_rgba16f(face_size: u32, data: Vec<u8>) -> Image {
    let mut img = Image::new(
        Extent3d {
            width: face_size,
            height: face_size,
            depth_or_array_layers: 6,
        },
        TextureDimension::D2,
        data,
        TextureFormat::Rgba16Float,
        RenderAssetUsages::default(),
    );
    img.texture_descriptor.usage = TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST;
    img.texture_view_descriptor = Some(TextureViewDescriptor {
        dimension: Some(TextureViewDimension::Cube),
        ..default()
    });
    img
}

fn build_cubemap(pixels: &[f32], w: usize, h: usize, face_size: u32) -> Image {
    let fs = face_size as usize;
    let mut data = Vec::with_capacity(6 * fs * fs * 8);
    let one_f16 = f32_to_f16_bits(1.0).to_le_bytes();

    for face in 0..6 {
        for y in 0..fs {
            let vf = ((y as f32 + 0.5) / fs as f32) * 2.0 - 1.0;
            for x in 0..fs {
                let uf = ((x as f32 + 0.5) / fs as f32) * 2.0 - 1.0;
                let g = bevy_to_gz_dir(cube_face_dir(face, uf, vf));
                let u_eq = (0.5 - g.y.atan2(g.x) / TAU).rem_euclid(1.0);
                let v_eq = (g.z.clamp(-1.0, 1.0).acos() / PI).clamp(0.0, 1.0);
                let c = sample_bilinear(pixels, w, h, u_eq, v_eq);

                data.extend_from_slice(&f32_to_f16_bits(c[0]).to_le_bytes());
                data.extend_from_slice(&f32_to_f16_bits(c[1]).to_le_bytes());
                data.extend_from_slice(&f32_to_f16_bits(c[2]).to_le_bytes());
                data.extend_from_slice(&one_f16);
            }
        }
    }
    cubemap_image_from_rgba16f(face_size, data)
}

/// Average the equirectangular map down to `out_w` x `out_h`, weighting source
/// rows by the solid angle they cover so that energy is preserved near the poles.
fn downsample_equirect(pixels: &[f32], w: usize, h: usize, out_w: usize, out_h: usize) -> SkyLevel {
    let out_w = out_w.min(w).max(1);
    let out_h = out_h.min(h).max(2);
    let mut out = Vec::with_capacity(out_w * out_h);
    for oy in 0..out_h {
        let sy0 = oy * h / out_h;
        let sy1 = ((oy + 1) * h / out_h).max(sy0 + 1);
        for ox in 0..out_w {
            let sx0 = ox * w / out_w;
            let sx1 = ((ox + 1) * w / out_w).max(sx0 + 1);
            let mut acc = Vec3::ZERO;
            let mut weight = 0.0f32;
            for sy in sy0..sy1 {
                let row_weight = ((sy as f32 + 0.5) / h as f32 * PI).sin().max(1e-6);
                for sx in sx0..sx1 {
                    let i = (sy * w + sx) * 3;
                    let c = Vec3::new(pixels[i], pixels[i + 1], pixels[i + 2]);
                    if c.is_finite() {
                        acc += c.max(Vec3::ZERO) * row_weight;
                    }
                    weight += row_weight;
                }
            }
            out.push(acc / weight);
        }
    }
    SkyLevel {
        width: out_w,
        height: out_h,
        pixels: out,
    }
}

/// Load a Radiance `.hdr` equirectangular environment map from in-memory bytes
/// (Gazebo's Z-up convention), split off any sun, and resample it into power-of-two
/// `Rgba16Float` cubemaps ready for Bevy's GPU-filtered
/// `GeneratedEnvironmentMapLight` and `Skybox`.
pub fn load_environment_from_bytes(
    label: &str,
    bytes: &[u8],
    face_size: u32,
) -> Option<LoadedEnvironment> {
    let face_size = face_size.next_power_of_two().clamp(64, 512);
    let dyn_img = match image::load_from_memory(bytes) {
        Ok(im) => im,
        Err(err) => {
            warn!("Failed to decode environment map '{label}': {err}");
            return None;
        }
    };
    build_loaded_environment(label, dyn_img, face_size)
}

/// Load a Radiance `.hdr` equirectangular environment map from disk (Gazebo's Z-up
/// convention), split off any sun, and resample it into power-of-two
/// `Rgba16Float` cubemaps ready for Bevy's GPU-filtered
/// `GeneratedEnvironmentMapLight` and `Skybox`.
#[cfg(not(target_arch = "wasm32"))]
pub fn load_environment(path: &str, face_size: u32) -> Option<LoadedEnvironment> {
    let face_size = face_size.next_power_of_two().clamp(64, 512);
    let dyn_img = match image::open(path) {
        Ok(im) => im,
        Err(err) => {
            warn!("Failed to load environment map '{path}': {err}");
            return None;
        }
    };
    build_loaded_environment(path, dyn_img, face_size)
}

#[cfg(target_arch = "wasm32")]
#[allow(dead_code)]
pub fn load_environment(_path: &str, _face_size: u32) -> Option<LoadedEnvironment> {
    None
}

fn build_loaded_environment(
    path: &str,
    dyn_img: image::DynamicImage,
    face_size: u32,
) -> Option<LoadedEnvironment> {
    let rgb = dyn_img.into_rgb32f();
    let w = rgb.width() as usize;
    let h = rgb.height() as usize;
    if w < 2 || h < 2 {
        warn!("Environment map '{path}' has invalid dimensions {w}x{h}");
        return None;
    }
    let original = rgb.into_raw();
    let mut sunless = original.clone();
    let sun = extract_sun(&mut sunless, w, h);

    let ibl_cubemap = build_cubemap(&sunless, w, h, face_size);
    let sky_cubemap = sun
        .is_some()
        .then(|| build_cubemap(&original, w, h, face_size));
    let sky = Arc::new(SkyEquirect {
        detail: downsample_equirect(&sunless, w, h, 512, 256),
        blurred: downsample_equirect(&sunless, w, h, 32, 16),
    });

    match &sun {
        Some(s) => {
            let elevation = s.dir_to_sun_gz.z.clamp(-1.0, 1.0).asin().to_degrees();
            let azimuth = s.dir_to_sun_gz.y.atan2(s.dir_to_sun_gz.x).to_degrees();
            info!(
                "Loaded HDR environment map '{path}' ({w}x{h}) -> {face_size}x{face_size}x6 cubemap; extracted sun \
                 (elevation={elevation:.1} deg, azimuth={azimuth:.1} deg, {:.0}% of flux, irradiance={:?})",
                s.energy_share * 100.0,
                s.irradiance
            );
        }
        None => info!(
            "Loaded HDR environment map '{path}' ({w}x{h}) -> {face_size}x{face_size}x6 cubemap (no sun extracted)"
        ),
    }

    Some(LoadedEnvironment {
        ibl_cubemap,
        sky_cubemap,
        sun,
        sky,
    })
}

/// Recommended IBL intensity (lux, matched to Exposure::BLENDER EV100=9.7) for the procedural
/// studio fallback derived from SDF `<ambient>`.
pub fn default_studio_ibl_intensity(ambient: [f32; 4]) -> f32 {
    let amb_lum = ((ambient[0].max(0.0) + ambient[1].max(0.0) + ambient[2].max(0.0)) / 3.0)
        .clamp(0.15, 0.85);
    amb_lum * 1400.0
}

/// Synthesize a lightweight procedural studio HDR cubemap (IBL-only, no skybox or extracted sun)
/// when an SDF omits both `<sky>` and `<environment_map>`.
///
/// The horizon band blends cleanly into SDF `<background>` so glossy ground planes never develop a
/// bright artificial horizon seam, while the upper hemisphere provides a soft ambient-tinted
/// studio dome plus overhead/angled softbox panels so metallic surfaces catch realistic highlights.
pub fn synthesize_studio_environment(
    ambient: [f32; 4],
    background: [f32; 4],
    face_size: u32,
) -> Image {
    let face_size = face_size.next_power_of_two().clamp(32, 128);
    let fs = face_size as usize;
    let amb = Vec3::new(
        ambient[0].max(0.0),
        ambient[1].max(0.0),
        ambient[2].max(0.0),
    );
    let bg = Vec3::new(
        background[0].max(0.0),
        background[1].max(0.0),
        background[2].max(0.0),
    );
    let amb_lum = (amb.x + amb.y + amb.z) / 3.0;
    let raw_tint = if amb_lum > 1e-4 {
        (amb / amb_lum).clamp(Vec3::splat(0.55), Vec3::splat(1.5))
    } else {
        Vec3::ONE
    };
    let tint = Vec3::ONE.lerp(raw_tint, 0.65);

    // Horizon radiance normalized to studio intensity units so grazing floor reflections match the
    // scene backdrop smoothly (dark backdrop -> dark horizon, bright backdrop -> bright horizon).
    let studio_scale = (default_studio_ibl_intensity(ambient) / 998.1).max(0.05);
    let horizon_col = (bg / studio_scale).clamp(Vec3::splat(0.02), Vec3::splat(1.0));
    let nadir_col = (horizon_col * 0.6 + tint * 0.08).min(Vec3::splat(0.35));

    let key_dir = Vec3::new(0.45, -0.45, 0.77).normalize();
    let fill_dir = Vec3::new(-0.62, 0.52, 0.59).normalize();
    let panel_tint = Vec3::new(0.96, 0.98, 1.0);

    let smoothstep = |e0: f32, e1: f32, x: f32| -> f32 {
        let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
        t * t * (3.0 - 2.0 * t)
    };

    let mut data = Vec::with_capacity(6 * fs * fs * 8);
    let one_f16 = f32_to_f16_bits(1.0).to_le_bytes();

    for face in 0..6 {
        for y in 0..fs {
            let vf = ((y as f32 + 0.5) / fs as f32) * 2.0 - 1.0;
            for x in 0..fs {
                let uf = ((x as f32 + 0.5) / fs as f32) * 2.0 - 1.0;
                // Gazebo Z-up direction
                let g = bevy_to_gz_dir(cube_face_dir(face, uf, vf));

                let base = if g.z >= 0.0 {
                    let sky_blend = smoothstep(0.06, 0.45, g.z);
                    let dome = tint * (0.45 + 0.65 * g.z);
                    horizon_col.lerp(dome, sky_blend)
                } else {
                    let ground_blend = smoothstep(0.0, 0.35, -g.z);
                    horizon_col.lerp(nadir_col, ground_blend)
                };

                // Keep studio softboxes well above the horizon (g.z > 0.12) so distant grazing
                // floor reflections stay clean while metals and bevels catch crisp studio light.
                let upper_mask = smoothstep(0.10, 0.32, g.z);
                let strip = ((g.z - 0.68) / 0.32).max(0.0);
                let grid = 0.5 + 0.5 * (g.x * 5.0).cos() * (g.y * 5.0).cos();
                let ceiling = strip * strip * (0.55 + 1.25 * grid);
                let key_lobe = g.dot(key_dir).max(0.0).powi(8) * 1.45 * upper_mask;
                let fill_lobe = g.dot(fill_dir).max(0.0).powi(6) * 0.70 * upper_mask;

                let c = base + panel_tint * (ceiling + key_lobe) + tint * fill_lobe;

                data.extend_from_slice(&f32_to_f16_bits(c.x).to_le_bytes());
                data.extend_from_slice(&f32_to_f16_bits(c.y).to_le_bytes());
                data.extend_from_slice(&f32_to_f16_bits(c.z).to_le_bytes());
                data.extend_from_slice(&one_f16);
            }
        }
    }
    cubemap_image_from_rgba16f(face_size, data)
}
