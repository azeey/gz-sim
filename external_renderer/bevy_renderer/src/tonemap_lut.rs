#![cfg_attr(target_arch = "wasm32", allow(dead_code))]

//! Optional replacement of the display transform's lookup table.
//!
//! Bevy's `Tonemapping::AgX` implements the original AgX formulation: an inset
//! matrix, a log2 encode over [-10, +6.5] EV around middle grey, then a 3D
//! lookup table shipped with Bevy. Other tools use later revisions of AgX
//! (Blender's adds an outset that restores chroma and has a slightly different
//! contrast curve), so identical scene-linear pixels come out lighter and less
//! saturated here than they do there.
//!
//! Loading a table baked from the other tool's display transform makes the two
//! agree. The file is a standard `.cube` 3D LUT whose input is the coordinate
//! Bevy's shader samples the AgX table with (`applyAgXLog` in
//! `bevy_core_pipeline/src/tonemapping.wesl`) and whose output is linear
//! display light.

#[cfg(not(target_arch = "wasm32"))]
use std::path::Path;
use std::path::PathBuf;

use bevy::asset::RenderAssetUsages;
#[cfg(not(target_arch = "wasm32"))]
use bevy::core_pipeline::tonemapping::TonemappingLuts;
use bevy::image::{ImageAddressMode, ImageFilterMode, ImageSampler, ImageSamplerDescriptor};
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};

use crate::env_map::f32_to_f16_bits;

/// Table size the tone mapping shader was written for: it samples at
/// `c * 31 / 32 + 0.5 / 32` regardless of the size of the bound texture.
const SHADER_LUT_SIZE: f32 = 32.0;
/// Texture size used for tables that are not exactly 32^3 and need resampling.
const RESAMPLED_SIZE: usize = 64;

#[derive(Resource, Default)]
pub struct TonemapLutConfig {
    /// `.cube` file replacing the AgX lookup table (`--tonemap-lut`, `GZ_BEVY_TONEMAP_LUT`).
    pub path: Option<PathBuf>,
}

/// A 3D LUT with the usual `.cube` layout: red varies fastest, then green, then blue.
struct CubeLut {
    size: usize,
    data: Vec<Vec3>,
}

impl CubeLut {
    fn parse(text: &str) -> Result<Self, String> {
        let mut size = None;
        let mut data = Vec::new();
        for (number, raw) in text.lines().enumerate() {
            let line = raw.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let mut words = line.split_whitespace();
            let first = words.next().unwrap_or_default();
            match first {
                "TITLE" => {}
                "LUT_3D_SIZE" => {
                    size = words.next().and_then(|w| w.parse::<usize>().ok());
                }
                "LUT_1D_SIZE" => return Err("1D LUTs are not supported".into()),
                "DOMAIN_MIN" | "DOMAIN_MAX" => {
                    let expected = if first == "DOMAIN_MIN" { 0.0 } else { 1.0 };
                    if words.any(|w| w.parse::<f32>().ok() != Some(expected)) {
                        return Err(format!("line {}: only the 0..1 domain is supported", number + 1));
                    }
                }
                _ => {
                    let value = |w: Option<&str>| {
                        w.and_then(|w| w.parse::<f32>().ok())
                            .ok_or_else(|| format!("line {}: expected three numbers", number + 1))
                    };
                    let r = value(Some(first))?;
                    let g = value(words.next())?;
                    let b = value(words.next())?;
                    data.push(Vec3::new(r, g, b));
                }
            }
        }
        let size = size.ok_or("missing LUT_3D_SIZE")?;
        if size < 2 || data.len() != size * size * size {
            return Err(format!(
                "expected {size}^3 = {} entries, found {}",
                size * size * size,
                data.len()
            ));
        }
        Ok(Self { size, data })
    }

    fn at(&self, r: usize, g: usize, b: usize) -> Vec3 {
        self.data[(b * self.size + g) * self.size + r]
    }

    /// Trilinear lookup for an input in `[0, 1]^3`.
    fn sample(&self, c: Vec3) -> Vec3 {
        let p = c.clamp(Vec3::ZERO, Vec3::ONE) * (self.size - 1) as f32;
        let lo = p.floor().min(Vec3::splat((self.size - 2) as f32));
        let f = p - lo;
        let (r, g, b) = (lo.x as usize, lo.y as usize, lo.z as usize);
        let along_r = |g: usize, b: usize| self.at(r, g, b).lerp(self.at(r + 1, g, b), f.x);
        let low = along_r(g, b).lerp(along_r(g + 1, b), f.y);
        let high = along_r(g, b + 1).lerp(along_r(g + 1, b + 1), f.y);
        low.lerp(high, f.z)
    }

    /// The table as the 3D texture the tone mapping shader samples.
    fn to_image(&self) -> Image {
        // A 32^3 table lines up with the shader's sampling exactly. Any other size is
        // resampled so that each texel holds the value for the coordinate it is read at.
        let size = if self.size == SHADER_LUT_SIZE as usize {
            self.size
        } else {
            RESAMPLED_SIZE
        };
        let coordinate = |i: usize| {
            let texel_centre = (i as f32 + 0.5) / size as f32;
            (texel_centre - 0.5 / SHADER_LUT_SIZE) * SHADER_LUT_SIZE / (SHADER_LUT_SIZE - 1.0)
        };
        let one = f32_to_f16_bits(1.0).to_le_bytes();
        let mut bytes = Vec::with_capacity(size * size * size * 8);
        for b in 0..size {
            for g in 0..size {
                for r in 0..size {
                    let value = if size == self.size {
                        self.at(r, g, b)
                    } else {
                        self.sample(Vec3::new(coordinate(r), coordinate(g), coordinate(b)))
                    };
                    for channel in value.to_array() {
                        bytes.extend_from_slice(&f32_to_f16_bits(channel.max(0.0)).to_le_bytes());
                    }
                    bytes.extend_from_slice(&one);
                }
            }
        }
        let mut image = Image::new(
            Extent3d {
                width: size as u32,
                height: size as u32,
                depth_or_array_layers: size as u32,
            },
            TextureDimension::D3,
            bytes,
            TextureFormat::Rgba16Float,
            RenderAssetUsages::default(),
        );
        image.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
            label: Some("Tonemapping LUT sampler".to_string()),
            address_mode_u: ImageAddressMode::ClampToEdge,
            address_mode_v: ImageAddressMode::ClampToEdge,
            address_mode_w: ImageAddressMode::ClampToEdge,
            mag_filter: ImageFilterMode::Linear,
            min_filter: ImageFilterMode::Linear,
            mipmap_filter: ImageFilterMode::Linear,
            ..default()
        });
        image
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn load(path: &Path) -> Result<Image, String> {
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    Ok(CubeLut::parse(&text)?.to_image())
}

/// Swap Bevy's AgX table for the configured one. Runs once at startup; on any
/// error the built-in table stays in place.
#[cfg(not(target_arch = "wasm32"))]
pub fn install_tonemap_lut_system(
    config: Res<TonemapLutConfig>,
    mut luts: ResMut<TonemappingLuts>,
    mut images: ResMut<Assets<Image>>,
) {
    let Some(path) = config.path.as_deref() else {
        return;
    };
    match load(path) {
        Ok(image) => {
            let size = image.width();
            luts.agx = images.add(image);
            info!(
                "Display transform: using lookup table '{}' ({size}^3 texture) in place of Bevy's AgX table",
                path.display()
            );
        }
        Err(err) => warn!(
            "Display transform: could not load '{}' ({err}); keeping Bevy's AgX table",
            path.display()
        ),
    }
}

#[cfg(target_arch = "wasm32")]
#[allow(dead_code)]
pub fn install_tonemap_lut_system() {}
