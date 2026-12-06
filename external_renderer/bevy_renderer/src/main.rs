#[cfg(target_arch = "wasm32")]
fn main() {}

#[cfg(not(target_arch = "wasm32"))]
fn main() {
    native_main::run_native_main();
}

#[cfg(not(target_arch = "wasm32"))]
mod native_main {
use gz_bevy_renderer::{
    camera_control, gi_bake, mipmap, protocol, quality, remote_v2, scene_sync, sensors,
    sun_shadows, swapchain, tonemap_lut, zenoh_ffi,
};

use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::time::Duration;

use bevy::app::ScheduleRunnerPlugin;
use bevy::asset::{AssetEventSystems, UnapprovedPathMode};
use bevy::gltf::GltfPlugin;
use bevy::image::ImageSamplerDescriptor;
use bevy::light::{DirectionalLight, DirectionalLightShadowMap, PointLightShadowMap};
use bevy::log::LogPlugin;
use bevy::prelude::*;
use bevy::render::pipelined_rendering::PipelinedRenderingPlugin;
use bevy::window::{ExitCondition, WindowPlugin};
use bevy::winit::WinitPlugin;

use camera_control::{
    GuiInputChannel, OrbitCameraState, ViewportEnabled, process_gui_input_system,
    spawn_viewport_camera_system, update_viewport_camera_system,
};
use protocol::{
    QUALITY_AGX, QUALITY_BLOOM, QUALITY_DEFAULT, QUALITY_IBL, QUALITY_MSAA, QUALITY_SHADOWS,
    QUALITY_SSAO,
};
use quality::{EnvMapOverride, QualityState, QualityTier, apply_quality_settings_system};
use scene_sync::{
    SceneSyncState, SdfLightMeta, process_scene_events_system, spawn_world_root_system,
};
use swapchain::{ExternalSwapchain, ExternalSwapchainPlugin, SwapchainSharedState};
use zenoh_ffi::ZenohSession;

struct CliArgs {
    protocol: String,
    session: String,
    endpoint: String,
    width: u32,
    height: u32,
    fps: f64,
    quality_tier: QualityTier,
    quality_flags: u32,
    standalone_demo: bool,
    screenshot_out: Option<PathBuf>,
    screenshot_after_frames: u64,
    exit_after_screenshot: bool,
    camera_pose_override: Option<[f32; 6]>, // x y z roll pitch yaw (Gazebo coords)
    camera_hfov: f32,
    exposure_ev: Option<f32>,
    /// Bake diffuse global illumination (occluded sky light and bounced light).
    /// When `None`, follows `quality_tier.default_gi()`.
    gi: Option<bool>,
    /// Overrides the preset's bloom setting when given.
    bloom: Option<bool>,
    /// `.cube` lookup table replacing Bevy's AgX display transform table.
    tonemap_lut: Option<PathBuf>,
    /// Angular diameter of directional lights in degrees (sets how soft their shadows are).
    sun_angular_diameter_deg: f32,
    /// Shadow-casting samples per directional light (1 = filtered shadow map only).
    sun_shadow_samples: u32,
    /// Disable main GUI viewport rendering (headless RGB-D / GPU Lidar sensor server mode).
    no_viewport: bool,
    /// Environment map IBL override (`--env-map <path|none>` / `--no-default-ibl` / `GZ_BEVY_IBL_HDR`).
    env_map_override: EnvMapOverride,
    /// Optional override for IBL intensity in lux (`--ibl-intensity` / `GZ_BEVY_IBL_INTENSITY`).
    ibl_intensity_override: Option<f32>,
    /// Verbose Protocol v2 diagnostics (`--verbose` / `-v`).
    verbose: bool,
    /// Optional frame limit for automated smoke tests (`--max-frames <N>`).
    max_frames: u64,
    /// Idle overlay client garbage-collection timeout in seconds (`--client-timeout <sec>`).
    client_timeout_sec: f64,
    /// Pre-create a default SHM viewport at startup in Protocol v2 mode (`--enable-default-viewport`).
    enable_default_viewport: bool,
    /// Optional static LTC rectangular area lights (`--rect-light x,y,z,r,p,y,w,h,R,G,B,intensity,range`).
    rect_lights: Vec<remote_v2::V2RectLightSpec>,
}

/// Parse an on/off style switch; anything unrecognized keeps `default`.
fn parse_switch(value: &str, default: bool) -> bool {
    match value.trim().to_ascii_lowercase().as_str() {
        "1" | "on" | "true" | "yes" | "baked" => true,
        "0" | "off" | "false" | "no" | "none" => false,
        _ => default,
    }
}

/// Parse an env-map CLI/env string (`none`/`off`/`false`/`0` disables IBL; non-empty loads path).
fn parse_env_map_override(raw: &str) -> EnvMapOverride {
    let trimmed = raw.trim();
    match trimmed.to_ascii_lowercase().as_str() {
        "" | "auto" => EnvMapOverride::Auto,
        "none" | "off" | "false" | "0" => EnvMapOverride::Disabled,
        "no_default" | "no-default" => EnvMapOverride::NoDefault,
        _ => EnvMapOverride::Path(trimmed.to_string()),
    }
}

fn parse_args() -> CliArgs {
    let env_tier = std::env::var("GZ_BEVY_QUALITY_PRESET")
        .ok()
        .and_then(|v| QualityTier::parse(&v));
    let initial_tier = env_tier.unwrap_or(QualityTier::High);
    let initial_flags = env_tier
        .map(QualityTier::default_flags)
        .unwrap_or(QUALITY_DEFAULT);

    let mut env_map_override = std::env::var("GZ_BEVY_IBL_HDR")
        .ok()
        .map(|v| parse_env_map_override(&v))
        .unwrap_or(EnvMapOverride::Auto);
    if env_map_override == EnvMapOverride::Auto {
        if let Ok(v) = std::env::var("GZ_BEVY_DEFAULT_IBL") {
            if !parse_switch(&v, true) {
                env_map_override = EnvMapOverride::NoDefault;
            }
        }
    }
    let ibl_intensity_override = std::env::var("GZ_BEVY_IBL_INTENSITY")
        .ok()
        .and_then(|v| v.parse::<f32>().ok());

    let mut session_from_cli = false;
    let mut endpoint_from_cli = false;

    let mut args = CliArgs {
        protocol: std::env::var("GZ_BEVY_PROTOCOL").unwrap_or_else(|_| "v1".into()),
        session: std::env::var("GZ_EXT_RENDER_SESSION").unwrap_or_else(|_| "default".into()),
        endpoint: std::env::var("GZ_EXT_RENDER_ENDPOINT")
            .unwrap_or_else(|_| "tcp/127.0.0.1:17447".into()),
        width: 1280,
        height: 720,
        fps: 60.0,
        quality_tier: initial_tier,
        quality_flags: initial_flags,
        standalone_demo: false,
        screenshot_out: None,
        screenshot_after_frames: 60,
        exit_after_screenshot: false,
        camera_pose_override: None,
        camera_hfov: 1.0472,
        exposure_ev: std::env::var("GZ_BEVY_EXPOSURE_EV")
            .ok()
            .and_then(|v| v.parse::<f32>().ok()),
        gi: std::env::var("GZ_BEVY_GI")
            .ok()
            .map(|v| parse_switch(&v, true)),
        bloom: None,
        tonemap_lut: std::env::var("GZ_BEVY_TONEMAP_LUT")
            .ok()
            .filter(|v| !v.is_empty())
            .map(PathBuf::from),
        sun_angular_diameter_deg: std::env::var("GZ_BEVY_SUN_ANGULAR_DIAMETER")
            .ok()
            .and_then(|v| v.parse::<f32>().ok())
            .unwrap_or(sun_shadows::SOLAR_ANGULAR_DIAMETER_DEG),
        sun_shadow_samples: std::env::var("GZ_BEVY_SUN_SHADOW_SAMPLES")
            .ok()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(1),
        no_viewport: false,
        env_map_override,
        ibl_intensity_override,
        verbose: false,
        max_frames: 0,
        client_timeout_sec: 30.0,
        enable_default_viewport: false,
        rect_lights: Vec::new(),
    };

    let argv: Vec<String> = std::env::args().collect();
    let mut i = 1;
    while i < argv.len() {
        match argv[i].as_str() {
            "--protocol" if i + 1 < argv.len() => {
                args.protocol = argv[i + 1].clone();
                i += 2;
            }
            "--session" if i + 1 < argv.len() => {
                args.session = argv[i + 1].clone();
                session_from_cli = true;
                i += 2;
            }
            "--endpoint" if i + 1 < argv.len() => {
                args.endpoint = argv[i + 1].clone();
                endpoint_from_cli = true;
                i += 2;
            }
            "--width" if i + 1 < argv.len() => {
                args.width = argv[i + 1].parse().unwrap_or(1280);
                i += 2;
            }
            "--height" if i + 1 < argv.len() => {
                args.height = argv[i + 1].parse().unwrap_or(720);
                i += 2;
            }
            "--fps" | "--target-fps" if i + 1 < argv.len() => {
                args.fps = argv[i + 1].parse().unwrap_or(60.0);
                i += 2;
            }
            "--quality" | "--quality-preset" if i + 1 < argv.len() => {
                if let Some(tier) = QualityTier::parse(&argv[i + 1]) {
                    args.quality_tier = tier;
                    args.quality_flags = tier.default_flags();
                }
                i += 2;
            }
            "--preset" if i + 1 < argv.len() => {
                match argv[i + 1].to_ascii_lowercase().as_str() {
                    "strict" => {
                        args.quality_tier = QualityTier::Medium;
                        args.quality_flags = QUALITY_SHADOWS | QUALITY_MSAA;
                    }
                    "ssao" => {
                        args.quality_tier = QualityTier::Ultra;
                        args.quality_flags =
                            QUALITY_IBL | QUALITY_SSAO | QUALITY_BLOOM | QUALITY_AGX | QUALITY_SHADOWS;
                    }
                    "default" => {
                        args.quality_tier = QualityTier::High;
                        args.quality_flags = QUALITY_DEFAULT;
                    }
                    other => {
                        if let Some(tier) = QualityTier::parse(other) {
                            args.quality_tier = tier;
                            args.quality_flags = tier.default_flags();
                        } else {
                            args.quality_tier = QualityTier::High;
                            args.quality_flags = QUALITY_DEFAULT;
                        }
                    }
                }
                i += 2;
            }
            "--standalone-demo" => {
                args.standalone_demo = true;
                i += 1;
            }
            "--screenshot" if i + 1 < argv.len() => {
                args.screenshot_out = Some(PathBuf::from(&argv[i + 1]));
                i += 2;
            }
            "--screenshot-after-frames" if i + 1 < argv.len() => {
                args.screenshot_after_frames = argv[i + 1].parse().unwrap_or(60);
                i += 2;
            }
            "--exit-after-screenshot" => {
                args.exit_after_screenshot = true;
                i += 1;
            }
            "--camera-pose" if i + 1 < argv.len() => {
                // Support either a single quoted "x y z r p y" arg or 6 separate float args
                let split: Vec<f32> = argv[i + 1]
                    .split(|c: char| c.is_whitespace() || c == ',')
                    .filter(|s| !s.is_empty())
                    .filter_map(|s| s.parse::<f32>().ok())
                    .collect();
                if split.len() == 6 {
                    args.camera_pose_override = Some([
                        split[0], split[1], split[2], split[3], split[4], split[5],
                    ]);
                    i += 2;
                } else if i + 6 < argv.len() {
                    let mut v = [0.0f32; 6];
                    for k in 0..6 {
                        v[k] = argv[i + 1 + k].parse().unwrap_or(0.0);
                    }
                    args.camera_pose_override = Some(v);
                    i += 7;
                } else {
                    i += 2;
                }
            }
            "--camera-hfov" | "--hfov" if i + 1 < argv.len() => {
                let raw: f32 = argv[i + 1].parse().unwrap_or(1.0472);
                args.camera_hfov = if raw > 3.15 { raw.to_radians() } else { raw };
                i += 2;
            }
            "--exposure-ev" if i + 1 < argv.len() => {
                args.exposure_ev = argv[i + 1].parse().ok();
                i += 2;
            }
            "--gi" if i + 1 < argv.len() => {
                args.gi = Some(parse_switch(&argv[i + 1], true));
                i += 2;
            }
            "--bloom" if i + 1 < argv.len() => {
                args.bloom = Some(parse_switch(&argv[i + 1], true));
                i += 2;
            }
            "--sun-angular-diameter" if i + 1 < argv.len() => {
                if let Ok(deg) = argv[i + 1].parse::<f32>() {
                    args.sun_angular_diameter_deg = deg;
                }
                i += 2;
            }
            "--sun-shadow-samples" if i + 1 < argv.len() => {
                if let Ok(n) = argv[i + 1].parse::<u32>() {
                    args.sun_shadow_samples = n;
                }
                i += 2;
            }
            "--tonemap-lut" if i + 1 < argv.len() => {
                args.tonemap_lut = Some(PathBuf::from(&argv[i + 1])).filter(|p| !p.as_os_str().is_empty());
                i += 2;
            }
            "--no-viewport" | "--sensors-only" => {
                args.no_viewport = true;
                i += 1;
            }
            "--env-map" | "--ibl-hdr" if i + 1 < argv.len() => {
                args.env_map_override = parse_env_map_override(&argv[i + 1]);
                i += 2;
            }
            "--no-default-ibl" => {
                if args.env_map_override == EnvMapOverride::Auto {
                    args.env_map_override = EnvMapOverride::NoDefault;
                }
                i += 1;
            }
            "--ibl-intensity" if i + 1 < argv.len() => {
                args.ibl_intensity_override = argv[i + 1].parse().ok();
                i += 2;
            }
            "--verbose" | "-v" => {
                args.verbose = true;
                i += 1;
            }
            "--max-frames" if i + 1 < argv.len() => {
                args.max_frames = argv[i + 1].parse().unwrap_or(0);
                i += 2;
            }
            "--client-timeout" if i + 1 < argv.len() => {
                args.client_timeout_sec = argv[i + 1].parse().unwrap_or(30.0);
                i += 2;
            }
            "--enable-default-viewport" | "--default-viewport" => {
                args.enable_default_viewport = true;
                i += 1;
            }
            "--rect-light" if i + 1 < argv.len() => {
                // Format: x,y,z,roll,pitch,yaw,width,height,r,g,b,intensity,range
                let nums: Vec<f32> = argv[i + 1]
                    .split(|c: char| c == ',' || c.is_whitespace())
                    .filter(|s| !s.is_empty())
                    .filter_map(|s| s.parse::<f32>().ok())
                    .collect();
                if nums.len() >= 13 {
                    args.rect_lights.push(remote_v2::V2RectLightSpec {
                        pose: [nums[0], nums[1], nums[2], nums[3], nums[4], nums[5]],
                        width: nums[6],
                        height: nums[7],
                        color: [nums[8], nums[9], nums[10]],
                        intensity: nums[11],
                        range: nums[12],
                    });
                }
                i += 2;
            }
            _ => {
                i += 1;
            }
        }
    }
    if args.protocol.eq_ignore_ascii_case("v2") || args.protocol == "2" {
        if !session_from_cli {
            if let Ok(v) = std::env::var("GZ_RENDERING_REMOTE_SESSION") {
                if !v.is_empty() {
                    args.session = v;
                }
            }
        }
        if !endpoint_from_cli {
            if let Ok(v) = std::env::var("GZ_RENDERING_REMOTE_ENDPOINT") {
                if !v.is_empty() {
                    args.endpoint = v;
                }
            }
        }
    }
    match args.bloom {
        Some(true) => args.quality_flags |= QUALITY_BLOOM,
        Some(false) => args.quality_flags &= !QUALITY_BLOOM,
        None => {}
    }
    args
}

#[derive(Resource)]
struct AutoScreenshotConfig {
    output: Option<PathBuf>,
    after_frames: u64,
    exit_after: bool,
    requested: bool,
    wait_for_snapshot: bool,
    snapshot_frame: Option<u64>,
}

fn auto_screenshot_system(
    mut cfg: ResMut<AutoScreenshotConfig>,
    swapchain: Res<ExternalSwapchain>,
    sync: Res<SceneSyncState>,
    gi: Res<gi_bake::GiBakeState>,
    mut exit_writer: MessageWriter<AppExit>,
) {
    let Some(out_path) = cfg.output.clone() else {
        return;
    };
    let cur_frame = swapchain.shared.frame_counter.load(Ordering::Acquire);

    if cfg.wait_for_snapshot && !sync.received_snapshot {
        return;
    }
    // Count frames only once the baked lighting matches the scene on screen.
    if !cfg.requested && !gi.settled() {
        cfg.snapshot_frame = None;
        return;
    }
    if cfg.snapshot_frame.is_none() {
        cfg.snapshot_frame = Some(cur_frame);
    }
    let elapsed_frames = cur_frame.saturating_sub(cfg.snapshot_frame.unwrap_or(0));

    if !cfg.requested && elapsed_frames >= cfg.after_frames {
        if let Ok(mut pending) = swapchain.shared.pending_screenshot.lock() {
            *pending = Some(out_path.clone());
            cfg.requested = true;
            info!(
                "Triggering auto-screenshot to {} at frame {cur_frame}",
                out_path.display()
            );
        }
    }

    if cfg.requested && cfg.exit_after {
        let saved = swapchain
            .shared
            .last_saved_screenshot_frame
            .load(Ordering::Acquire);
        if saved > 0 {
            info!("Screenshot captured at frame {saved}; exiting cleanly.");
            exit_writer.write(AppExit::Success);
        }
    }
}

#[derive(Component)]
struct DemoOrbitBox;

fn spawn_standalone_demo_system(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    sync: Res<SceneSyncState>,
    mut cam_state: ResMut<OrbitCameraState>,
) {
    let Some(root) = sync.world_root else {
        return;
    };

    // Checkerboard-like ground plane
    commands.spawn((
        Mesh3d(meshes.add(Plane3d::default().mesh().size(20.0, 20.0))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.32, 0.34, 0.38),
            perceptual_roughness: 0.75,
            metallic: 0.05,
            ..default()
        })),
        Transform::from_rotation(Quat::from_rotation_x(std::f32::consts::FRAC_PI_2)),
        ChildOf(root),
    ));

    // Metallic sphere + orbiting crimson PBR box
    commands.spawn((
        Mesh3d(meshes.add(Sphere::new(0.65).mesh().uv(48, 24))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.88, 0.72, 0.32),
            metallic: 0.95,
            perceptual_roughness: 0.12,
            ..default()
        })),
        Transform::from_xyz(0.0, 0.0, 0.65),
        ChildOf(root),
    ));

    commands.spawn((
        DemoOrbitBox,
        Mesh3d(meshes.add(Cuboid::new(0.7, 0.7, 0.7))),
        MeshMaterial3d(materials.add(StandardMaterial {
            base_color: Color::srgb(0.85, 0.16, 0.14),
            metallic: 0.25,
            perceptual_roughness: 0.28,
            ..default()
        })),
        Transform::from_xyz(1.8, 0.0, 0.7),
        ChildOf(root),
    ));

    // Directional sunlight
    commands.spawn((
        DirectionalLight {
            color: Color::srgb(1.0, 0.97, 0.92),
            illuminance: 16_000.0,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_xyz(4.0, 6.0, 4.0).looking_at(Vec3::ZERO, Vec3::Y),
        SdfLightMeta { cast_shadows: true },
    ));

    cam_state.focus = Vec3::new(0.0, 0.6, 0.0);
    cam_state.distance = 4.6;
    cam_state.yaw = 0.65;
    cam_state.pitch = 0.35;
    cam_state.save_initial();
    cam_state.dirty = true;
}

fn animate_standalone_demo_system(
    time: Res<Time>,
    mut q: Query<&mut Transform, With<DemoOrbitBox>>,
) {
    let t = time.elapsed_secs();
    for mut tf in &mut q {
        tf.translation = Vec3::new(1.8 * t.cos(), 1.8 * t.sin(), 0.7 + 0.15 * (2.0 * t).sin());
        tf.rotation = Quat::from_rotation_z(t * 0.9) * Quat::from_rotation_x(t * 0.4);
    }
}

fn euler_rpy_to_quat(roll: f32, pitch: f32, yaw: f32) -> Quat {
    // Gazebo SDF convention: intrinsic Z-Y'-X'' (yaw, pitch, roll)
    Quat::from_rotation_z(yaw) * Quat::from_rotation_y(pitch) * Quat::from_rotation_x(roll)
}

fn run_protocol_v2(args: CliArgs) {
    let mut quality = QualityState::default();
    quality.tier = args.quality_tier;
    quality.flags = args.quality_flags;
    quality.env_map_override = args.env_map_override.clone();
    quality.ibl_intensity_override = args.ibl_intensity_override;
    if let Some(inten) = args.ibl_intensity_override {
        quality.env_map_intensity = inten;
    }
    if let Some(ev) = args.exposure_ev {
        quality.exposure_ev = ev;
    }
    let gi_enabled = args.gi.unwrap_or_else(|| args.quality_tier.default_gi());
    let aniso = args.quality_tier.anisotropy();

    let mut default_sampler = ImageSamplerDescriptor::linear();
    default_sampler.set_anisotropic_filter(aniso);

    let log_filter = if args.verbose {
        "info,gz_bevy_renderer=debug,bevy_gltf::loader=error,wgpu=error".to_string()
    } else {
        "info,bevy_gltf::loader=error,wgpu=error".to_string()
    };

    let default_plugins = DefaultPlugins
        .set(LogPlugin {
            filter: log_filter,
            ..default()
        })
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
        // Disable pipelined rendering in v2 mode so lockstep SensorBatch and
        // synchronous first-frame ViewportConfig replies match the exact frame
        // with zero cross-thread pipeline skew.
        .disable::<PipelinedRenderingPlugin>()
        // Headless remote renderer: disable unused input/gamepad/picking/a11y/state
        // plugins so they don't spawn idle OS threads or tick systems on every sensor batch.
        .disable::<bevy::gilrs::GilrsPlugin>()
        .disable::<bevy::picking::input::PointerInputPlugin>()
        .disable::<bevy::picking::PickingPlugin>()
        .disable::<bevy::picking::InteractionPlugin>()
        .disable::<bevy::a11y::AccessibilityPlugin>()
        .disable::<bevy::clipboard::ClipboardPlugin>()
        .disable::<bevy::state::app::StatesPlugin>()
        .disable::<bevy::diagnostic::DiagnosticsPlugin>();

    let mut v2_cfg = remote_v2::V2ServerConfig::default();
    v2_cfg.session = args.session.clone();
    v2_cfg.endpoint = args.endpoint.clone();
    v2_cfg.width = args.width;
    v2_cfg.height = args.height;
    v2_cfg.target_fps = args.fps;
    v2_cfg.client_timeout_sec = args.client_timeout_sec;
    v2_cfg.enable_default_viewport = args.enable_default_viewport;
    v2_cfg.screenshot_out = args.screenshot_out.clone();
    v2_cfg.screenshot_after_frames = args.screenshot_after_frames;
    v2_cfg.exit_after_screenshot = args.exit_after_screenshot;
    v2_cfg.camera_pose_override = args.camera_pose_override;
    v2_cfg.camera_hfov = args.camera_hfov;
    v2_cfg.max_frames = args.max_frames;
    v2_cfg.verbose = args.verbose;
    v2_cfg.rect_lights = args.rect_lights.clone();

    let mut app = App::new();
    app.add_plugins(default_plugins)
        .add_plugins(ScheduleRunnerPlugin::run_loop(Duration::ZERO))
        .add_plugins(quality::EnvMapOneShotPlugin)
        .add_plugins(bevy::pbr::wireframe::WireframePlugin::default())
        .add_plugins(remote_v2::RemoteV2Plugin { config: v2_cfg })
        .insert_resource(DirectionalLightShadowMap {
            size: args.quality_tier.dir_shadow_map_size(),
        })
        .insert_resource(PointLightShadowMap {
            size: args.quality_tier.local_shadow_map_size(),
        })
        .insert_resource(mipmap::MipmapConfig { anisotropy: aniso })
        .insert_resource(ViewportEnabled(!args.no_viewport))
        .insert_resource(quality)
        .insert_resource(gi_bake::GiBakeState::new(gi_enabled))
        .insert_resource(tonemap_lut::TonemapLutConfig {
            path: args.tonemap_lut.clone(),
        })
        .insert_resource(sun_shadows::SunShadowSettings {
            angular_diameter: args.sun_angular_diameter_deg.clamp(0.05, 20.0).to_radians(),
            samples: args.sun_shadow_samples.max(1),
        })
        .insert_resource(SceneSyncState::new(None, None, None))
        .add_systems(
            Startup,
            (
                spawn_world_root_system,
                tonemap_lut::install_tonemap_lut_system,
            ),
        )
        .add_systems(
            Update,
            (
                apply_quality_settings_system,
                sun_shadows::sun_shadow_system,
                gi_bake::gi_bake_system,
                gi_bake::sync_ambient_occlusion_radius_system,
            )
                .chain()
                .after(remote_v2::v2_server_update_system)
                .before(remote_v2::sync_v2_visual_overrides_system),
        )
        .add_systems(
            PostUpdate,
            mipmap::generate_texture_mipmaps_system.after(AssetEventSystems),
        );

    // Eliminate MultiThreadedExecutor mutex/condvar wakeup churn across tiny headless
    // ECS systems on 3–8 ms sensor ticks (also cuts multi-worker CPU contention).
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

    app.run();
}

pub fn run_native_main() {
    let args = parse_args();
    if args.protocol.eq_ignore_ascii_case("v2") || args.protocol == "2" {
        run_protocol_v2(args);
        return;
    }

    let prefix = format!("gz_ext/{}", args.session);
    let service_name = format!("org.gazebosim.ext_renderer.{}", args.session);

    // Open Zenoh 1.8 peer listener with 64 MB POSIX SHM pool (for zero-copy RGB-D/Lidar publishing)
    let z_sess = ZenohSession::open(&args.endpoint, true, 64 * 1024 * 1024);
    let (
        scene_sub,
        scene_rx,
        snapshot_pub,
        input_sub,
        input_rx,
        slot_sub,
        slot_rx,
        frame_pub,
        sensor_trig_sub,
        sensor_trig_rx,
        sensor_data_pub,
    ) = if let Some(ref s) = z_sess {
        let (ss, sr) = s
            .declare_subscriber(&format!("{prefix}/scene/events"))
            .unzip();
        let sp = s.declare_publisher(&format!("{prefix}/scene/snapshot_req"));
        let (is, ir) = s
            .declare_subscriber(&format!("{prefix}/gui/input"))
            .unzip();
        let (ls, lr) = s
            .declare_subscriber(&format!("{prefix}/gui/slot_acquired"))
            .unzip();
        let fp = s.declare_publisher(&format!("{prefix}/gui/frame_ready"));
        let (sts, strx) = s
            .declare_subscriber(&format!("{prefix}/sensor/trigger"))
            .unzip();
        let sdp = s.declare_publisher(&format!("{prefix}/sensor/data"));
        (ss, sr, sp, is, ir, ls, lr, fp, sts, strx, sdp)
    } else {
        (None, None, None, None, None, None, None, None, None, None, None)
    };

    let shared = Arc::new(SwapchainSharedState::new(&service_name, frame_pub));
    shared.quality_flags.store(
        protocol::pack_quality_flags(args.quality_flags, args.quality_tier.to_wire_code()),
        Ordering::Relaxed,
    );

    let mut cam_state = OrbitCameraState::default();
    if let Some([x, y, z, roll, pitch, yaw]) = args.camera_pose_override {
        let q = euler_rpy_to_quat(roll, pitch, yaw);
        let pw = protocol::PoseWire {
            px: x,
            py: y,
            pz: z,
            qx: q.x,
            qy: q.y,
            qz: q.z,
            qw: q.w,
        };
        cam_state.set_from_gazebo_pose(&pw, args.camera_hfov);
    }

    let mut quality = QualityState::default();
    quality.tier = args.quality_tier;
    quality.flags = args.quality_flags;
    quality.env_map_override = args.env_map_override.clone();
    quality.ibl_intensity_override = args.ibl_intensity_override;
    if let Some(inten) = args.ibl_intensity_override {
        quality.env_map_intensity = inten;
    }
    if let Some(ev) = args.exposure_ev {
        quality.exposure_ev = ev;
    }
    if args.standalone_demo {
        quality.world_has_sky = true;
    }
    let gi_enabled = args.gi.unwrap_or_else(|| args.quality_tier.default_gi());
    let aniso = args.quality_tier.anisotropy();

    let frame_dt = if args.no_viewport || args.fps <= 0.0 {
        Duration::ZERO
    } else {
        Duration::from_secs_f64(1.0 / args.fps.clamp(5.0, 1000.0))
    };

    let mut default_sampler = ImageSamplerDescriptor::linear();
    default_sampler.set_anisotropic_filter(aniso);

    let mut default_plugins = DefaultPlugins
        .set(LogPlugin {
            filter: "info,bevy_gltf::loader=error,wgpu=error".into(),
            ..default()
        })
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
        .disable::<WinitPlugin>();
    if args.no_viewport {
        // In lockstep headless sensor mode, PipelinedRenderingPlugin's cross-thread sync
        // only adds latency without overlapping frames.
        default_plugins = default_plugins.disable::<PipelinedRenderingPlugin>();
    }

    let mut app = App::new();
    app.add_plugins(default_plugins)
    .add_plugins(ScheduleRunnerPlugin::run_loop(frame_dt))
    .add_plugins(quality::EnvMapOneShotPlugin)
    .add_plugins(ExternalSwapchainPlugin {
        shared: shared.clone(),
        initial_width: args.width,
        initial_height: args.height,
        enabled: !args.no_viewport,
    })
    .insert_resource(DirectionalLightShadowMap {
        size: args.quality_tier.dir_shadow_map_size(),
    })
    .insert_resource(PointLightShadowMap {
        size: args.quality_tier.local_shadow_map_size(),
    })
    .insert_resource(mipmap::MipmapConfig { anisotropy: aniso })
    .insert_resource(cam_state)
    .insert_resource(ViewportEnabled(!args.no_viewport))
    .insert_resource(quality)
    .insert_resource(gi_bake::GiBakeState::new(gi_enabled))
    .insert_resource(tonemap_lut::TonemapLutConfig {
        path: args.tonemap_lut.clone(),
    })
    .insert_resource(sun_shadows::SunShadowSettings {
        angular_diameter: args.sun_angular_diameter_deg.clamp(0.05, 20.0).to_radians(),
        samples: args.sun_shadow_samples.max(1),
    })
    .insert_resource(SceneSyncState::new(scene_sub, scene_rx, snapshot_pub))
    .insert_resource(sensors::SensorManager::new(
        sensor_trig_sub,
        sensor_trig_rx,
        sensor_data_pub,
        args.no_viewport,
    ))
    .add_plugins(sensors::ExternalSensorsPlugin)
    .insert_resource(GuiInputChannel {
        _input_sub: input_sub,
        input_rx,
        _slot_sub: slot_sub,
        slot_rx,
        screenshot_dir: std::env::current_dir().unwrap_or_else(|_| PathBuf::from("/tmp")),
        screenshot_seq: 0,
    })
    .insert_resource(AutoScreenshotConfig {
        output: args.screenshot_out.clone(),
        after_frames: args.screenshot_after_frames,
        exit_after: args.exit_after_screenshot,
        requested: false,
        wait_for_snapshot: !args.standalone_demo,
        snapshot_frame: None,
    })
    .add_systems(
        Startup,
        (
            (spawn_world_root_system, spawn_viewport_camera_system).chain(),
            tonemap_lut::install_tonemap_lut_system,
        ),
    )
    .add_systems(
        Update,
        (
            process_scene_events_system,
            process_gui_input_system,
            apply_quality_settings_system,
            sun_shadows::sun_shadow_system,
            gi_bake::gi_bake_system,
            gi_bake::sync_ambient_occlusion_radius_system,
            sensors::process_sensors_main_system,
            update_viewport_camera_system,
            auto_screenshot_system,
        )
            .chain(),
    )
    .add_systems(
        PostUpdate,
        mipmap::generate_texture_mipmaps_system.after(AssetEventSystems),
    );

    if args.standalone_demo {
        app.add_systems(
            Startup,
            spawn_standalone_demo_system.after(spawn_world_root_system),
        )
        .add_systems(Update, animate_standalone_demo_system);
    }

    // Keep ZenohSession alive for the full duration of the app
    let _keep_session = z_sess;
    app.run();
}
}
