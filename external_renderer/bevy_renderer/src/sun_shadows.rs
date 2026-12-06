#![cfg_attr(target_arch = "wasm32", allow(dead_code))]

//! Soft shadows for directional lights (the sun).
//!
//! A real sun is a disc, so its shadows have a penumbra that widens with the
//! distance to whatever casts them: razor sharp where an object touches the
//! ground, tens of centimetres wide below a roof ten metres up. Two tools are
//! combined to get that from Bevy's shadow maps:
//!
//! * Percentage-closer soft shadows (PCSS), which Bevy parameterizes for
//!   directional lights with a search size in world units rather than an angle.
//!   The size that corresponds to a given angular diameter is derived here from
//!   the camera and cascade geometry. PCSS alone works for small discs; pushed
//!   far enough to give a wide penumbra it also washes out contact shadows.
//! * Optionally, several shadow-casting samples spread over the disc. Their
//!   shadows coincide near the caster and fan out with distance, which is the
//!   penumbra a path tracer produces, at the cost of one set of cascades each.

use std::f32::consts::TAU;

use bevy::light::{CascadeShadowConfig, DirectionalLight, DirectionalLightShadowMap};
use bevy::prelude::*;

use crate::camera_control::{MainViewportCamera, ViewportEnabled};
use crate::protocol::{QUALITY_SHADOWS, QUALITY_SSAO};
use crate::quality::QualityState;
use crate::scene_sync::SdfLightMeta;

/// Angular diameter of the sun as seen from Earth, in degrees.
pub const SOLAR_ANGULAR_DIAMETER_DEG: f32 = 0.53;
/// Bevy supports this many directional lights per view.
const MAX_DIRECTIONAL_LIGHTS: usize = 10;
const MAX_SAMPLES: u32 = 8;

/// PCSS size that reproduces a given penumbra, relative to the first-order
/// estimate below. Fitted once against a path-traced sun shadow (a roof edge
/// 11 m above the floor, 1.8 degree disc); it absorbs the shape of Bevy's 8-tap
/// kernel and the blockers its search finds on the receiving surface itself.
const PCSS_CALIBRATION: f32 = 1.9;
const MIN_PCSS_SIZE: f32 = 0.25;
const MAX_PCSS_SIZE: f32 = 8.0;
/// When the disc is sampled, PCSS only has to blend the shadows of neighbouring
/// samples into each other, which takes less than the full share of the disc each
/// sample stands for. Keeping it small matters: Bevy's blocker search reaches as
/// far as the PCSS size (in metres), and a far-away occluder found by it blurs
/// the contact shadows of everything nearby.
const SAMPLE_BLEND: f32 = 0.45;

#[derive(Resource, Clone, Copy)]
pub struct SunShadowSettings {
    /// Angular diameter (radians) given to directional lights that do not carry
    /// their own; SDF has no field for it.
    pub angular_diameter: f32,
    /// Shadow-casting samples per directional light (1 = PCSS only).
    pub samples: u32,
}

impl Default for SunShadowSettings {
    fn default() -> Self {
        Self {
            angular_diameter: SOLAR_ANGULAR_DIAMETER_DEG.to_radians(),
            samples: 1,
        }
    }
}

/// Describes the disc a directional light stands for. The light's own
/// `illuminance` and `soft_shadow_size` are derived from this every frame.
#[derive(Component, Clone, Copy)]
pub struct SunDisc {
    /// Angular diameter in radians; `None` uses [`SunShadowSettings::angular_diameter`].
    pub angular_diameter: Option<f32>,
    /// Illuminance of the whole disc in lux.
    pub illuminance: f32,
}

/// An extra shadow-casting sample of a [`SunDisc`], spawned as a child of it.
#[derive(Component)]
pub struct SunSample {
    index: u32,
}

/// Offset of sample `index` of `count` on the unit disc. Sample 0 is the centre
/// (the light itself); the others sit on a ring sized so that the samples have
/// the same spread as a uniformly bright disc.
fn sample_offset(index: u32, count: u32) -> Vec2 {
    if index == 0 || count < 2 {
        return Vec2::ZERO;
    }
    let ring = (count - 1) as f32;
    let radius = (0.5 * count as f32 / ring).sqrt().min(0.95);
    // The phase keeps the samples off the image axes, so their shadows do not line up.
    let angle = 0.3927 + TAU * (index - 1) as f32 / ring;
    Vec2::new(angle.cos(), angle.sin()) * radius
}

/// Bevy's `soft_shadow_size` for a disc of `angular_diameter` radians.
///
/// In `bevy_pbr`'s `sample_shadow_map_pcss` the penumbra radius in world units is
/// `f * size * (z_blocker - z_receiver) / z_receiver`, where the depths are
/// normalized over the cascade's depth range `R` (1 at the plane nearest the
/// light) and `f` is a small length that grows linearly with the cascade's texel
/// size. For a receiver in the middle of that range the radius becomes
/// `2 * f * size * distance / R`; setting it equal to the physical
/// `distance * tan(angular_diameter / 2)` gives the size. The first cascade is
/// used, as it covers what is closest to the camera.
fn pcss_size(
    angular_diameter: f32,
    projection: &Projection,
    camera: &GlobalTransform,
    direction_to_light: Vec3,
    cascades: Option<&CascadeShadowConfig>,
    shadow_map_size: f32,
) -> f32 {
    let Projection::Perspective(perspective) = projection else {
        return 1.5;
    };
    let default_cascades = CascadeShadowConfig::default();
    let cascades = cascades.unwrap_or(&default_cascades);
    let near = cascades.minimum_distance.max(1e-3);
    let far = cascades.bounds.first().copied().unwrap_or(10.0).max(near + 1e-3);

    let tan_y = (perspective.fov * 0.5).tan();
    let tan_x = tan_y * perspective.aspect_ratio;
    let corner = |distance: f32, sx: f32, sy: f32| {
        camera.transform_point(Vec3::new(sx * tan_x * distance, sy * tan_y * distance, -distance))
    };
    let (mut lowest, mut highest) = (f32::MAX, f32::MIN);
    for distance in [near, far] {
        for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
            let height = corner(distance, sx, sy).dot(direction_to_light);
            lowest = lowest.min(height);
            highest = highest.max(height);
        }
    }
    let depth_range = (highest - lowest).max(1e-3);

    // Same cascade size and kernel scale as bevy_light's `calculate_cascade` and
    // bevy_pbr's `calculate_uv_offset_scale_jimenez_fourteen`.
    let far_diagonal = 2.0 * far * (tan_x * tan_x + tan_y * tan_y).sqrt();
    let body_diagonal = corner(near, -1.0, -1.0).distance(corner(far, 1.0, 1.0));
    let texel_size = far_diagonal.max(body_diagonal).ceil() / shadow_map_size.max(1.0);
    let kernel_scale = 0.015 + (texel_size - 0.003_906_25) * (0.035 - 0.015) / (0.022_949_219 - 0.003_906_25);

    let size = PCSS_CALIBRATION * (angular_diameter * 0.5).tan() * depth_range / (2.0 * kernel_scale.max(1e-4));
    size.clamp(MIN_PCSS_SIZE, MAX_PCSS_SIZE)
}

/// Keep every sun's samples, brightness and soft shadow size up to date.
#[allow(clippy::type_complexity)]
pub fn sun_shadow_system(
    mut commands: Commands,
    settings: Res<SunShadowSettings>,
    quality: Res<QualityState>,
    shadow_map: Res<DirectionalLightShadowMap>,
    vp_enabled: Option<Res<ViewportEnabled>>,
    cameras: Query<(&Projection, &GlobalTransform), With<MainViewportCamera>>,
    mut suns: Query<
        (
            Entity,
            &mut DirectionalLight,
            &GlobalTransform,
            &SunDisc,
            &SdfLightMeta,
            Option<&Children>,
            Option<&CascadeShadowConfig>,
        ),
        Without<SunSample>,
    >,
    mut samples: Query<(&mut DirectionalLight, &mut Transform, &SunSample)>,
) {
    let viewport_active = vp_enabled.map(|v| v.0).unwrap_or(true);
    let soft_shadows = cfg!(not(target_arch = "wasm32"))
        && (quality.flags & QUALITY_SHADOWS) != 0
        && (quality.flags & QUALITY_SSAO) != 0
        && viewport_active
        && quality.tier.pcss_enabled();
    let sun_count = suns.iter().count().max(1);
    let max_samples = (MAX_DIRECTIONAL_LIGHTS / sun_count).max(1) as u32;
    #[cfg(not(target_arch = "wasm32"))]
    let camera = cameras.single().ok();
    #[cfg(target_arch = "wasm32")]
    let _ = (&cameras, &shadow_map);

    for (entity, mut light, transform, disc, meta, children, cascades) in &mut suns {
        let casts_soft_shadows = soft_shadows && meta.cast_shadows;
        let count = if casts_soft_shadows {
            settings.samples.clamp(1, MAX_SAMPLES).min(max_samples)
        } else {
            1
        };
        let angular_diameter = disc.angular_diameter.unwrap_or(settings.angular_diameter);

        #[cfg(not(target_arch = "wasm32"))]
        let soft_shadow_size = {
            // Each sample stands for an equal share of the disc; PCSS blends between them.
            let share_diameter = if count > 1 {
                SAMPLE_BLEND * angular_diameter / (count as f32).sqrt()
            } else {
                angular_diameter
            };
            match (casts_soft_shadows, camera) {
                (true, Some((projection, camera_transform))) => Some(pcss_size(
                    share_diameter,
                    projection,
                    camera_transform,
                    transform.back().as_vec3(),
                    cascades,
                    shadow_map.size as f32,
                )),
                (true, None) => Some(1.5),
                (false, _) => None,
            }
        };
        #[cfg(target_arch = "wasm32")]
        let _ = (transform, cascades);
        let illuminance = disc.illuminance / count as f32;
        if light.illuminance != illuminance {
            light.illuminance = illuminance;
        }
        #[cfg(not(target_arch = "wasm32"))]
        if light.soft_shadow_size != soft_shadow_size {
            light.soft_shadow_size = soft_shadow_size;
        }

        let existing: Vec<Entity> = children
            .map(|c| c.iter().filter(|e| samples.contains(*e)).collect())
            .unwrap_or_default();
        if existing.len() as u32 != count - 1 {
            for sample in existing {
                commands.entity(sample).despawn();
            }
            for index in 1..count {
                commands.spawn((light.clone(), Transform::IDENTITY, SunSample { index }, ChildOf(entity)));
            }
            continue;
        }
        for sample in existing {
            let Ok((mut sample_light, mut sample_transform, sample)) = samples.get_mut(sample) else {
                continue;
            };
            // Tilt the sample away from the disc centre (lights shine along their -Z axis).
            let offset = sample_offset(sample.index, count) * (angular_diameter * 0.5);
            let rotation = Quat::from_rotation_y(offset.x) * Quat::from_rotation_x(offset.y);
            if sample_transform.rotation != rotation {
                sample_transform.rotation = rotation;
            }
            #[cfg(not(target_arch = "wasm32"))]
            let soft_diff = sample_light.soft_shadow_size != light.soft_shadow_size;
            #[cfg(target_arch = "wasm32")]
            let soft_diff = false;
            if sample_light.illuminance != light.illuminance
                || sample_light.color != light.color
                || sample_light.shadow_maps_enabled != light.shadow_maps_enabled
                || soft_diff
            {
                *sample_light = light.clone();
            }
        }
    }
}
