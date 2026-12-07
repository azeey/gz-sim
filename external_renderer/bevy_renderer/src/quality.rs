use bevy::anti_alias::taa::TemporalAntiAliasing;
use bevy::camera::{Exposure, Hdr};
use bevy::core_pipeline::prepass::{DepthPrepass, MotionVectorPrepass, NormalPrepass};
use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::light::atmosphere::ScatteringMedium;
use bevy::light::{
    Atmosphere, AtmosphereEnvironmentMapLight, CascadeShadowConfigBuilder, DirectionalLight,
    DirectionalLightShadowMap, EnvironmentMapLight, GeneratedEnvironmentMapLight,
    GlobalAmbientLight, PointLight, PointLightShadowMap, ShadowFilteringMethod, Skybox, SpotLight,
};
use bevy::pbr::generate::{
    GeneratorBindGroups, GeneratorPipelines, IntermediateTextures, RenderEnvironmentMap,
    extract_generated_environment_map_entities, filtering_system,
};
use bevy::pbr::{
    AtmosphereSettings, ScreenSpaceAmbientOcclusion, ScreenSpaceAmbientOcclusionQualityLevel,
};
use bevy::post_process::bloom::Bloom;
use bevy::prelude::*;
use bevy::render::camera::{MipBias, TemporalJitter};
use bevy::render::render_asset::RenderAssets;
use bevy::render::render_resource::PipelineCache;
use bevy::render::sync_world::RenderEntity;
use bevy::render::texture::GpuImage;
use bevy::render::view::Msaa;
use bevy::render::{Extract, ExtractSchedule, Render, RenderApp, RenderSystems};

use std::sync::{Arc, Mutex};

use crate::camera_control::{MainViewportCamera, ViewportEnabled};
use crate::env_map::{ExtractedSun, SkyEquirect, gz_to_bevy_dir};
use crate::protocol::{
    QUALITY_AGX, QUALITY_BLOOM, QUALITY_DEFAULT, QUALITY_IBL, QUALITY_MSAA, QUALITY_SHADOWS,
    QUALITY_SSAO,
};
use crate::scene_sync::SdfLightMeta;
use crate::sun_shadows::SunDisc;

/// Reach of screen-space ambient occlusion in metres (Bevy's default).
pub const SSAO_RADIUS: f32 = 0.7285;

/// Marks the directional light synthesized from the sun found in the HDR environment map.
#[derive(Component)]
pub struct EnvironmentSunLight;

/// Scalability tier mirroring Filament's `low` / `medium` / `high` / `ultra` presets.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum QualityTier {
    /// Integrated / low-end GPUs: zero shadow passes, fast IBL + AgX, no GI/SSAO.
    Low,
    /// Fast real-time (Filament Medium parity): 2×1024 dir cascades, 512 local shadows (cap 2),
    /// Hardware2x2 PCF, IBL + AgX, no GI bake/SSAO/PCSS.
    Medium,
    /// Balanced PBR + baked GI: 3×2048 dir cascades, 1024 local shadows (cap 4),
    /// Castano Gaussian PCF, baked GI + IBL + AgX, SSAO Medium (viewport).
    High,
    /// Maximum Cycles-matched fidelity: 4×2048 dir cascades, all shadow-casting lights,
    /// HDR sun shadows, baked GI + IBL + AgX LUT, SSAO High + TAA + PCSS (viewport).
    Ultra,
}

impl QualityTier {
    pub fn parse(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "0" | "low" | "fast" => Some(Self::Low),
            "1" | "medium" | "med" => Some(Self::Medium),
            "2" | "high" | "default" => Some(Self::High),
            "3" | "ultra" | "max" | "ssao" => Some(Self::Ultra),
            _ => None,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Low => "low",
            Self::Medium => "medium",
            Self::High => "high",
            Self::Ultra => "ultra",
        }
    }

    pub const fn to_wire_code(self) -> u32 {
        match self {
            Self::Low => 0,
            Self::Medium => 1,
            Self::High => 2,
            Self::Ultra => 3,
        }
    }

    pub const fn from_wire_code(code: u32) -> Self {
        match code & 0x3 {
            0 => Self::Low,
            1 => Self::Medium,
            2 => Self::High,
            _ => Self::Ultra,
        }
    }

    pub fn default_flags(self) -> u32 {
        match self {
            Self::Low => QUALITY_IBL | QUALITY_AGX,
            Self::Medium => QUALITY_IBL | QUALITY_AGX | QUALITY_SHADOWS,
            Self::High => QUALITY_IBL | QUALITY_AGX | QUALITY_SHADOWS | QUALITY_SSAO,
            Self::Ultra => QUALITY_IBL | QUALITY_AGX | QUALITY_SHADOWS | QUALITY_SSAO,
        }
    }

    pub fn default_gi(self) -> bool {
        #[cfg(target_arch = "wasm32")]
        {
            matches!(self, Self::Ultra)
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            matches!(self, Self::High | Self::Ultra)
        }
    }

    pub fn dir_shadow_map_size(self) -> usize {
        match self {
            Self::Low => 512,
            Self::Medium => 1024,
            Self::High | Self::Ultra => 2048,
        }
    }

    pub fn local_shadow_map_size(self) -> usize {
        match self {
            Self::Low => 256,
            Self::Medium => 512,
            Self::High | Self::Ultra => 1024,
        }
    }

    pub fn dir_cascade_config(self) -> bevy::light::CascadeShadowConfig {
        match self {
            Self::Low => CascadeShadowConfigBuilder {
                num_cascades: 1,
                minimum_distance: 0.1,
                maximum_distance: 35.0,
                first_cascade_far_bound: 35.0,
                overlap_proportion: 0.1,
            }
            .build(),
            Self::Medium => CascadeShadowConfigBuilder {
                num_cascades: 2,
                minimum_distance: 0.1,
                maximum_distance: 45.0,
                first_cascade_far_bound: 10.0,
                overlap_proportion: 0.15,
            }
            .build(),
            Self::High => CascadeShadowConfigBuilder {
                num_cascades: 3,
                minimum_distance: 0.1,
                maximum_distance: 75.0,
                first_cascade_far_bound: 10.0,
                overlap_proportion: 0.2,
            }
            .build(),
            Self::Ultra => {
                #[cfg(target_arch = "wasm32")]
                {
                    CascadeShadowConfigBuilder {
                        num_cascades: 3,
                        minimum_distance: 0.1,
                        maximum_distance: 75.0,
                        first_cascade_far_bound: 10.0,
                        overlap_proportion: 0.2,
                    }
                    .build()
                }
                #[cfg(not(target_arch = "wasm32"))]
                {
                    CascadeShadowConfigBuilder::default().build()
                }
            }
        }
    }

    /// Maximum number of local (spot/point) lights allowed to render shadow maps simultaneously.
    /// Non-shadow-casting lights still illuminate the scene.
    pub fn max_local_shadow_lights(self) -> usize {
        match self {
            Self::Low => 0,
            Self::Medium => 2,
            Self::High => 4,
            Self::Ultra => {
                #[cfg(target_arch = "wasm32")]
                {
                    4
                }
                #[cfg(not(target_arch = "wasm32"))]
                {
                    usize::MAX
                }
            }
        }
    }

    /// Whether the HDR-extracted environment sun should be spawned alongside an existing SDF
    /// DirectionalLight (both casting shadows). Below High, when an SDF DirectionalLight already
    /// exists, we keep a single primary directional sun to halve shadow-cascade cost without
    /// flooding shaded walls with an unshadowed duplicate sun.
    pub fn allow_duplicate_env_sun(self) -> bool {
        matches!(self, Self::High | Self::Ultra)
    }

    pub fn anisotropy(self) -> u16 {
        match self {
            Self::Low => 2,
            Self::Medium => 4,
            Self::High => 8,
            Self::Ultra => 16,
        }
    }

    pub fn sensor_shadow_filtering(self) -> ShadowFilteringMethod {
        match self {
            Self::Low | Self::Medium => ShadowFilteringMethod::Hardware2x2,
            Self::High | Self::Ultra => ShadowFilteringMethod::Gaussian,
        }
    }

    pub fn viewport_ssao_quality(self) -> ScreenSpaceAmbientOcclusionQualityLevel {
        match self {
            Self::Ultra => ScreenSpaceAmbientOcclusionQualityLevel::High,
            Self::Low | Self::Medium | Self::High => {
                ScreenSpaceAmbientOcclusionQualityLevel::Medium
            }
        }
    }

    pub fn pcss_enabled(self) -> bool {
        matches!(self, Self::Ultra)
    }
}

/// User-level override for environment-map IBL (via CLI flags or `GZ_BEVY_IBL_*` env vars).
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub enum EnvMapOverride {
    /// Follow SDF `<environment_map>` / `<sky>`, falling back to procedural studio IBL when
    /// neither is set (unless the SDF disables `<default_ibl>`).
    #[default]
    Auto,
    /// Disable the automatic procedural studio fallback, while still honoring explicit SDF
    /// `<environment_map>` or `<sky>`.
    NoDefault,
    /// Force environment-map IBL completely off (overrides SDF `<environment_map>` and skips
    /// default studio fallback).
    Disabled,
    /// Force a specific `.hdr` environment map (overrides SDF).
    Path(String),
}

#[derive(Resource)]
pub struct QualityState {
    pub tier: QualityTier,
    pub flags: u32,
    pub dirty: bool,
    pub world_has_sky: bool,
    pub sky_intensity: f32,
    pub env_map_override: EnvMapOverride,
    pub ibl_intensity_override: Option<f32>,
    pub env_map_path: Option<String>,
    /// True when `env_map_cubemap` is the synthesized procedural studio fallback (IBL-only).
    pub env_map_is_default: bool,
    /// Cubemap used for image-based lighting (sun removed).
    pub env_map_cubemap: Option<Handle<Image>>,
    /// Cubemap shown as the visible skybox (sun kept).
    pub env_sky_cubemap: Option<Handle<Image>>,
    /// Sun split off from the environment map, lit as a shadow-casting directional light.
    pub env_sun: Option<ExtractedSun>,
    pub env_sun_entity: Option<Entity>,
    /// Sun-free sky radiance for the global illumination baker.
    pub env_sky: Option<Arc<SkyEquirect>>,
    pub env_map_intensity: f32,
    pub env_map_dirty: bool,
    pub env_map_active: bool,
    pub ambient_color: Color,
    pub ambient_brightness: f32,
    pub exposure_ev: f32,
    pub atmosphere_entity: Option<Entity>,
    pub scattering_medium: Option<Handle<ScatteringMedium>>,
}

impl Default for QualityState {
    fn default() -> Self {
        Self {
            tier: QualityTier::High,
            flags: QUALITY_DEFAULT,
            dirty: true,
            world_has_sky: false,
            sky_intensity: 1.0,
            env_map_override: EnvMapOverride::Auto,
            ibl_intensity_override: None,
            env_map_path: None,
            env_map_is_default: false,
            env_map_cubemap: None,
            env_sky_cubemap: None,
            env_sun: None,
            env_sun_entity: None,
            env_sky: None,
            env_map_intensity: 350.0,
            env_map_dirty: false,
            env_map_active: false,
            ambient_color: Color::linear_rgb(0.4, 0.4, 0.4),
            ambient_brightness: 280.0,
            exposure_ev: Exposure::BLENDER.ev100,
            atmosphere_entity: None,
            scattering_medium: None,
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub fn apply_quality_settings_system(
    mut commands: Commands,
    mut quality: ResMut<QualityState>,
    mut scattering_media: ResMut<Assets<ScatteringMedium>>,
    mut ambient: ResMut<GlobalAmbientLight>,
    mut dir_shadow_map: ResMut<DirectionalLightShadowMap>,
    mut local_shadow_map: ResMut<PointLightShadowMap>,
    vp_enabled: Option<Res<ViewportEnabled>>,
    camera_q: Query<(Entity, &GlobalTransform), With<MainViewportCamera>>,
    mut dir_lights: Query<
        (Entity, &mut DirectionalLight, &SdfLightMeta, Option<&EnvironmentSunLight>),
    >,
    mut point_lights: Query<(Entity, &mut PointLight, &GlobalTransform, &SdfLightMeta)>,
    mut spot_lights: Query<(Entity, &mut SpotLight, &GlobalTransform, &SdfLightMeta)>,
    gi: Res<crate::gi_bake::GiBakeState>,
) {
    if !quality.dirty {
        return;
    }
    let Ok((cam_entity, cam_gtf)) = camera_q.single() else {
        return;
    };
    quality.dirty = false;

    let tier = quality.tier;
    let viewport_active = vp_enabled.map(|v| v.0).unwrap_or(true);
    let flags = quality.flags;
    let use_ibl = (flags & QUALITY_IBL) != 0;
    let use_ssao = (flags & QUALITY_SSAO) != 0;
    let use_bloom = (flags & QUALITY_BLOOM) != 0;
    let use_agx = (flags & QUALITY_AGX) != 0;
    let use_shadows = (flags & QUALITY_SHADOWS) != 0;
    let use_msaa = (flags & QUALITY_MSAA) != 0 && !use_ssao;
    let use_pcss = use_shadows && use_ssao && viewport_active && tier.pcss_enabled();

    let target_dir_size = tier.dir_shadow_map_size();
    if dir_shadow_map.size != target_dir_size {
        dir_shadow_map.size = target_dir_size;
    }
    let target_local_size = tier.local_shadow_map_size();
    if local_shadow_map.size != target_local_size {
        local_shadow_map.size = target_local_size;
    }

    // IBL: prefer explicit HDR environment probe (or procedural studio fallback) over procedural sky Atmosphere
    let ibl_forced_off = quality.env_map_override == EnvMapOverride::Disabled
        || quality.ibl_intensity_override.is_some_and(|v| v <= 1e-4);
    let has_env_probe = quality.env_map_cubemap.is_some() && !ibl_forced_off;
    // Without baked GI occlusion (Low/Medium), an open-sky cubemap illuminates shaded outdoor
    // walls/courtyards with 100% unoccluded sky radiance; attenuate slightly for realistic contrast.
    let ibl_sky_scale = if !gi.enabled && quality.world_has_sky && !quality.env_map_is_default {
        0.38
    } else {
        1.0
    };
    let effective_ibl_intensity = quality
        .ibl_intensity_override
        .unwrap_or(quality.env_map_intensity * ibl_sky_scale)
        .max(0.0);
    let env_probe_active = use_ibl && has_env_probe && effective_ibl_intensity > 1e-4;
    if env_probe_active {
        if let Some(atmo_ent) = quality.atmosphere_entity.take() {
            commands.entity(atmo_ent).despawn();
        }
        commands
            .entity(cam_entity)
            .remove::<AtmosphereSettings>()
            .remove::<AtmosphereEnvironmentMapLight>();

        if quality.env_map_dirty || !quality.env_map_active {
            if let Some(ref cubemap) = quality.env_map_cubemap {
                // Remove any prior generated EnvironmentMapLight so Bevy re-filters the new cubemap
                let mut ecmd = commands.entity(cam_entity);
                ecmd.remove::<EnvironmentMapLight>()
                    .insert(GeneratedEnvironmentMapLight {
                        environment_map: cubemap.clone(),
                        intensity: effective_ibl_intensity,
                        rotation: Quat::IDENTITY,
                        affects_lightmapped_mesh_diffuse: true,
                    });
                if quality.world_has_sky && !quality.env_map_is_default {
                    // The visible sky keeps its sun disc; only the lighting copy has it removed.
                    let sky_image = quality
                        .env_sky_cubemap
                        .clone()
                        .unwrap_or_else(|| cubemap.clone());
                    ecmd.insert(Skybox {
                        image: Some(sky_image),
                        brightness: quality.env_map_intensity.max(1.0),
                        rotation: Quat::IDENTITY,
                    });
                } else {
                    ecmd.remove::<Skybox>();
                }
                quality.env_map_dirty = false;
                quality.env_map_active = true;
            }
        }
    } else if use_ibl && !ibl_forced_off && quality.world_has_sky {
        if quality.env_map_active {
            commands
                .entity(cam_entity)
                .remove::<GeneratedEnvironmentMapLight>()
                .remove::<EnvironmentMapLight>()
                .remove::<Skybox>();
            quality.env_map_active = false;
        }
        let medium = quality
            .scattering_medium
            .get_or_insert_with(|| scattering_media.add(ScatteringMedium::earth(256, 256)))
            .clone();
        if quality.atmosphere_entity.is_none() {
            let atmo_ent = commands.spawn(Atmosphere::earth(medium)).id();
            quality.atmosphere_entity = Some(atmo_ent);
        }
        commands.entity(cam_entity).insert((
            AtmosphereSettings::default(),
            AtmosphereEnvironmentMapLight {
                intensity: quality.sky_intensity.max(0.25),
                ..default()
            },
        ));
    } else {
        if let Some(atmo_ent) = quality.atmosphere_entity.take() {
            commands.entity(atmo_ent).despawn();
        }
        commands
            .entity(cam_entity)
            .remove::<AtmosphereSettings>()
            .remove::<AtmosphereEnvironmentMapLight>()
            .remove::<GeneratedEnvironmentMapLight>()
            .remove::<EnvironmentMapLight>()
            .remove::<Skybox>();
        quality.env_map_active = false;
    }

    // Sun split off from the HDR environment: light it analytically so it casts shadows.
    // Left inside the environment map it would light every surface with no occlusion.
    // On Low/Medium, if an SDF DirectionalLight already provides direct sunlight, skip spawning
    // a duplicate HDR sun so we never pay for a second set of shadow cascades or flood shaded
    // surfaces with an unshadowed duplicate sun.
    let has_sdf_dir = dir_lights
        .iter()
        .any(|(_, _, _, env_tag)| env_tag.is_none());
    let spawn_env_sun = !has_sdf_dir || tier.allow_duplicate_env_sun();
    let env_sun_shadows = use_shadows && spawn_env_sun;
    let cascade_cfg = tier.dir_cascade_config();

    let despawned_env_sun = quality.env_sun_entity.take();
    if let Some(ent) = despawned_env_sun {
        if let Ok(mut ecmd) = commands.get_entity(ent) {
            ecmd.despawn();
        }
    }
    if use_ibl && has_env_probe && spawn_env_sun {
        if let Some(sun) = quality.env_sun.clone() {
            let irradiance = sun.irradiance * quality.env_map_intensity.max(1.0);
            let peak = irradiance.max_element().max(1e-6);
            let light_dir = -gz_to_bevy_dir(sun.dir_to_sun_gz);
            let up = if light_dir.y.abs() > 0.98 {
                Vec3::Z
            } else {
                Vec3::Y
            };
            let ent = commands
                .spawn((
                    DirectionalLight {
                        color: Color::linear_rgb(
                            irradiance.x / peak,
                            irradiance.y / peak,
                            irradiance.z / peak,
                        ),
                        illuminance: peak,
                        shadow_maps_enabled: env_sun_shadows,
                        contact_shadows_enabled: false,
                        ..default()
                    },
                    cascade_cfg.clone(),
                    Transform::IDENTITY.looking_to(light_dir, up),
                    SdfLightMeta {
                        cast_shadows: env_sun_shadows,
                    },
                    EnvironmentSunLight,
                    // The size of the bright region in the map is the size of its sun.
                    SunDisc {
                        angular_diameter: Some(
                            (2.0 * (sun.solid_angle / std::f32::consts::PI).max(0.0).sqrt())
                                .clamp(0.25f32.to_radians(), 5.0f32.to_radians()),
                        ),
                        illuminance: peak,
                    },
                ))
                .id();
            quality.env_sun_entity = Some(ent);
        }
    }

    // Shadow filtering for main viewport camera
    commands.entity(cam_entity).insert(if use_ssao {
        ShadowFilteringMethod::Temporal
    } else {
        tier.sensor_shadow_filtering()
    });

    // HDR + Exposure + Tonemapping
    commands.entity(cam_entity).insert((
        Hdr,
        Exposure {
            ev100: quality.exposure_ev,
        },
        if use_agx {
            Tonemapping::AgX
        } else {
            Tonemapping::Reinhard
        },
    ));

    // Bloom
    if use_bloom {
        commands.entity(cam_entity).insert(Bloom::NATURAL);
    } else {
        commands.entity(cam_entity).remove::<Bloom>();
    }

    // SSAO + TAA vs MSAA (Bevy SSAO requires Msaa::Off).
    // IMPORTANT: TemporalAntiAliasing and ScreenSpaceAmbientOcclusion pull in required
    // components (TemporalJitter, MipBias(-1.0), DepthPrepass, NormalPrepass,
    // MotionVectorPrepass). ECS .remove() does not strip required components, so we
    // must explicitly remove them when disabling SSAO+TAA — otherwise MipBias(-1.0)
    // and TemporalJitter remain stuck on the camera in MSAA mode, undersampling
    // mipmaps by 2x and causing severe brick-wall aliasing/shimmering.
    if use_ssao {
        let ssao_lvl = tier.viewport_ssao_quality();
        commands.entity(cam_entity).insert((
            Msaa::Off,
            ScreenSpaceAmbientOcclusion {
                quality_level: ssao_lvl,
                constant_object_thickness: 0.25,
                radius: gi.ambient_occlusion_radius(SSAO_RADIUS),
            },
            TemporalAntiAliasing::default(),
        ));
    } else {
        commands
            .entity(cam_entity)
            .remove::<ScreenSpaceAmbientOcclusion>()
            .remove::<TemporalAntiAliasing>()
            .remove::<TemporalJitter>()
            .remove::<MipBias>()
            .remove::<DepthPrepass>()
            .remove::<NormalPrepass>()
            .remove::<MotionVectorPrepass>()
            .insert(if use_msaa { Msaa::Sample4 } else { Msaa::Off });
    }

    // Ambient light: the SDF <ambient> term is a stand-in for missing indirect light, so it is
    // dropped once an HDR or studio environment supplies that light (a flat, unoccluded term would
    // otherwise lift every shadow).
    ambient.color = quality.ambient_color;
    ambient.brightness = if env_probe_active {
        0.0
    } else if use_ibl && !ibl_forced_off && quality.world_has_sky {
        quality.ambient_brightness * 0.05
    } else {
        quality.ambient_brightness
    };

    // Directional shadow configuration & cascades per tier
    for (ent, mut l, meta, env_tag) in &mut dir_lights {
        if Some(ent) == despawned_env_sun {
            continue;
        }
        let on = if env_tag.is_some() {
            env_sun_shadows
        } else {
            use_shadows && meta.cast_shadows
        };
        l.shadow_maps_enabled = on;
        l.contact_shadows_enabled = false;
        if let Ok(mut ecmd) = commands.get_entity(ent) {
            ecmd.insert(cascade_cfg.clone());
        }
    }

    // Local (spot + point) shadow budget per tier: prioritize lights by intensity / (1 + dist^2)
    // relative to the reference camera so nearby lights keep shadows while distant lights still
    // illuminate without burning shadow-map draw calls.
    let ref_pos = cam_gtf.translation();
    let local_cap = if use_shadows {
        tier.max_local_shadow_lights()
    } else {
        0
    };
    let mut local_candidates: Vec<(Entity, f32)> = Vec::new();
    for (ent, l, gtf, meta) in &point_lights {
        if meta.cast_shadows {
            let d2 = gtf.translation().distance_squared(ref_pos);
            let score = l.intensity / (1.0 + d2);
            local_candidates.push((ent, score));
        }
    }
    for (ent, l, gtf, meta) in &spot_lights {
        if meta.cast_shadows {
            let d2 = gtf.translation().distance_squared(ref_pos);
            let score = l.intensity / (1.0 + d2);
            local_candidates.push((ent, score));
        }
    }
    local_candidates.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));
    let allowed_local: std::collections::HashSet<Entity> = local_candidates
        .into_iter()
        .take(local_cap)
        .map(|(e, _)| e)
        .collect();

    for (ent, mut l, _, meta) in &mut point_lights {
        let on = use_shadows && meta.cast_shadows && allowed_local.contains(&ent);
        l.shadow_maps_enabled = on;
        l.contact_shadows_enabled = false;
        #[cfg(not(target_arch = "wasm32"))]
        {
            l.soft_shadows_enabled = on && use_pcss;
        }
    }
    for (ent, mut l, _, meta) in &mut spot_lights {
        let on = use_shadows && meta.cast_shadows && allowed_local.contains(&ent);
        l.shadow_maps_enabled = on;
        l.contact_shadows_enabled = false;
        #[cfg(not(target_arch = "wasm32"))]
        {
            l.soft_shadows_enabled = on && use_pcss;
        }
    }

    info!(
        "Applied Bevy quality tier={} flags=0x{flags:02x} (IBL={use_ibl}, SSAO+TAA={use_ssao}, Shadows={use_shadows} [dir={}x{}, local={} cap={}], PCSS={use_pcss}, AgX={use_agx})",
        tier.name(),
        cascade_cfg.bounds.len(),
        target_dir_size,
        target_local_size,
        if local_cap == usize::MAX {
            "all".to_string()
        } else {
            local_cap.to_string()
        }
    );
}

#[derive(Resource, Clone, Default)]
struct CompletedGeneratedEnvMaps(Arc<Mutex<Vec<(Entity, AssetId<Image>)>>>);

#[derive(Component, Clone, Copy)]
struct ExtractedGeneratedEnvSource {
    main_entity: Entity,
    source_image: AssetId<Image>,
}

/// Retires `GeneratedEnvironmentMapLight` once Bevy 0.20 has actually GPU-filtered its
/// cubemap into `EnvironmentMapLight`.
///
/// Bevy 0.20's `EnvironmentMapGenerationPlugin` leaves `GeneratedEnvironmentMapLight`
/// attached permanently after creating `EnvironmentMapLight`, which otherwise forces
/// intermediate cubemap allocation, uniform buffer uploads, 1×1 placeholder texture
/// clears, and 12+ SPD/GGX/irradiance compute dispatches on EVERY frame for every
/// camera and GI reflection probe.
pub struct EnvMapOneShotPlugin;

impl Plugin for EnvMapOneShotPlugin {
    fn build(&self, app: &mut App) {
        let shared = CompletedGeneratedEnvMaps::default();
        app.insert_resource(shared.clone())
            .add_systems(PreUpdate, retire_completed_generated_env_maps_system);
        if let Some(render_app) = app.get_sub_app_mut(RenderApp) {
            render_app.insert_resource(shared);
        }
    }

    fn finish(&self, app: &mut App) {
        let Some(render_app) = app.get_sub_app_mut(RenderApp) else {
            return;
        };
        render_app
            .add_systems(
                ExtractSchedule,
                extract_generated_env_source_system
                    .after(extract_generated_environment_map_entities),
            )
            .add_systems(
                Render,
                (
                    mark_generated_env_maps_complete_system
                        .after(filtering_system)
                        .before(RenderSystems::Render),
                    cleanup_retired_generated_env_maps_system.in_set(RenderSystems::Cleanup),
                ),
            );
    }
}

fn extract_generated_env_source_system(
    mut commands: Commands,
    query: Extract<Query<(RenderEntity, Entity, &GeneratedEnvironmentMapLight, &EnvironmentMapLight)>>,
    render_images: Res<RenderAssets<GpuImage>>,
) {
    for (render_entity, main_entity, gen_env, env_light) in &query {
        if render_images.get(&gen_env.environment_map).is_none()
            || render_images.get(&env_light.diffuse_map).is_none()
            || render_images.get(&env_light.specular_map).is_none()
        {
            continue;
        }
        if let Ok(mut ecmd) = commands.get_entity(render_entity) {
            ecmd.insert(ExtractedGeneratedEnvSource {
                main_entity,
                source_image: gen_env.environment_map.id(),
            });
        }
    }
}

fn mark_generated_env_maps_complete_system(
    query: Query<(&ExtractedGeneratedEnvSource, &GeneratorBindGroups, &RenderEnvironmentMap)>,
    pipeline_cache: Res<PipelineCache>,
    pipelines: Option<Res<GeneratorPipelines>>,
    completed: Res<CompletedGeneratedEnvMaps>,
) {
    let Some(pipelines) = pipelines else {
        return;
    };
    if pipeline_cache.get_compute_pipeline(pipelines.copy).is_none()
        || pipeline_cache
            .get_compute_pipeline(pipelines.downsample_first)
            .is_none()
        || pipeline_cache
            .get_compute_pipeline(pipelines.downsample_second)
            .is_none()
        || pipeline_cache
            .get_compute_pipeline(pipelines.radiance)
            .is_none()
        || pipeline_cache
            .get_compute_pipeline(pipelines.irradiance)
            .is_none()
    {
        return;
    }
    if query.is_empty() {
        return;
    }
    let mut done = completed.0.lock().unwrap();
    for (src, _, _) in &query {
        done.push((src.main_entity, src.source_image));
    }
}

fn cleanup_retired_generated_env_maps_system(
    mut commands: Commands,
    query: Query<
        Entity,
        (
            Without<RenderEnvironmentMap>,
            Or<(
                With<IntermediateTextures>,
                With<GeneratorBindGroups>,
                With<ExtractedGeneratedEnvSource>,
            )>,
        ),
    >,
) {
    for entity in &query {
        commands
            .entity(entity)
            .remove::<IntermediateTextures>()
            .remove::<GeneratorBindGroups>()
            .remove::<ExtractedGeneratedEnvSource>();
    }
}

fn retire_completed_generated_env_maps_system(
    mut commands: Commands,
    completed: Res<CompletedGeneratedEnvMaps>,
    query: Query<(&GeneratedEnvironmentMapLight, &EnvironmentMapLight)>,
) {
    let items: Vec<(Entity, AssetId<Image>)> = {
        let mut done = completed.0.lock().unwrap();
        if done.is_empty() {
            return;
        }
        std::mem::take(&mut *done)
    };
    for (entity, source_image) in items {
        if let Ok((gen_env, _)) = query.get(entity) {
            if gen_env.environment_map.id() == source_image {
                commands
                    .entity(entity)
                    .remove::<GeneratedEnvironmentMapLight>();
            }
        }
    }
}
