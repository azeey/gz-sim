mod abi;
mod bridge;
mod components;
mod driver;

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

use bevy_app::App;
use bevy_ecs::prelude::{IntoSystemConfigs, Schedule};
use bevy_ecs::schedule::ScheduleLabel;
use clap::{Parser, ValueEnum};

use bridge::{
    bevy_changed_reverse_scan_system, bridge_is_loaded, mean_us, no_bridge_error, p99_us,
    pull_from_gazebo_system, step_real_gazebo_system, sync_initial_snapshot_into_world, ProbeMode,
    RealBridgeResource,
};
use components::{EntityName, GzEntityId, GzEntityKind, GzParentId, Pose, SimStepClock, Velocity};
use driver::{rust_driver_system, rust_only_step_system, DriverConfig};

#[derive(ValueEnum, Clone, Copy, Debug, PartialEq, Eq)]
enum CliMode {
    #[value(name = "rust-only")]
    RustOnly,
    #[value(name = "observe-real")]
    ObserveReal,
    #[value(name = "rust-drives-sensors")]
    RustDrivesSensors,
}

impl From<CliMode> for ProbeMode {
    fn from(m: CliMode) -> Self {
        match m {
            CliMode::RustOnly => ProbeMode::RustOnly,
            CliMode::ObserveReal => ProbeMode::ObserveReal,
            CliMode::RustDrivesSensors => ProbeMode::RustDrivesSensors,
        }
    }
}

#[derive(Parser, Debug)]
#[command(
    name = "rust_gz_host",
    about = "100% Pure-Cargo Rust/Bevy host for real Gazebo C++ plugin FFI delta-sync probe"
)]
struct Cli {
    /// Path to real Gazebo SDF world file (required in observe-real and rust-drives-sensors modes).
    #[arg(long)]
    sdf: Option<PathBuf>,

    /// Path to `libgz_real_bevy_bridge.{dylib,so}` (ignored in `--mode=rust-only`).
    #[arg(long, env = "GZ_REAL_BRIDGE_LIB")]
    bridge_lib: Option<PathBuf>,

    /// Execution mode: `rust-only`, `observe-real` (Mode 1), or `rust-drives-sensors` (Mode 2).
    #[arg(long, value_enum, default_value_t = CliMode::ObserveReal)]
    mode: CliMode,

    /// Number of simulation steps to execute.
    #[arg(long, default_value_t = 1000)]
    steps: u64,

    /// Optional render engine override passed to the bridge (e.g. `remote` or `ogre2`).
    #[arg(long)]
    render_engine: Option<String>,

    /// Strip `gz-sim-physics-system` in memory (automatically enabled for `--mode=rust-drives-sensors`).
    #[arg(long, default_value_t = false)]
    strip_physics: bool,
}

#[derive(ScheduleLabel, Debug, Clone, PartialEq, Eq, Hash)]
struct SimStep;

fn platform_lib_name(base: &str) -> String {
    if cfg!(target_os = "macos") {
        format!("lib{}.dylib", base)
    } else if cfg!(target_os = "windows") {
        format!("{}.dll", base)
    } else {
        format!("lib{}.so", base)
    }
}

fn resolve_bridge_lib(explicit: Option<&Path>) -> Result<PathBuf, String> {
    if let Some(p) = explicit {
        return Ok(p.to_path_buf());
    }
    let fname = platform_lib_name("gz_real_bevy_bridge");
    let candidates = [
        format!("cpp_real_bridge/build/{}", fname),
        format!("cpp_real_bridge/build/Release/{}", fname),
        format!("../cpp_real_bridge/build/{}", fname),
        format!("src/gz-sim/rust_bevy_probe/cpp_real_bridge/build/{}", fname),
    ];

    let mut roots: Vec<PathBuf> = Vec::new();
    if let Ok(cwd) = std::env::current_dir() {
        roots.push(cwd);
    }
    if let Ok(exe) = std::env::current_exe() {
        for ancestor in exe.ancestors().skip(1).take(5) {
            roots.push(ancestor.to_path_buf());
        }
    }
    for root in &roots {
        for rel in &candidates {
            let cand = root.join(rel);
            if cand.is_file() {
                return Ok(cand);
            }
        }
    }
    Err(format!(
        "could not locate {} (searched {:?}); pass --bridge-lib or GZ_REAL_BRIDGE_LIB",
        fname, candidates
    ))
}

fn spawn_rust_only_world(app: &mut App) {
    let world = app.world_mut();
    world.spawn((
        GzEntityId(1),
        GzParentId(0),
        GzEntityKind::Model,
        EntityName("rust_only_robot_0".into()),
        Pose::default(),
        Velocity::default(),
    ));
    world.spawn((
        GzEntityId(2),
        GzParentId(0),
        GzEntityKind::Model,
        EntityName("rust_only_robot_1".into()),
        Pose::default(),
        Velocity::default(),
    ));
    for i in 0..100u64 {
        world.spawn((
            GzEntityId(10 + i),
            GzParentId(0),
            GzEntityKind::Link,
            EntityName(format!("static_body_{}", i)),
            Pose {
                x: i as f64,
                ..Pose::default()
            },
            Velocity::default(),
        ));
    }
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    let mode: ProbeMode = cli.mode.into();
    let strip_physics = cli.strip_physics || mode == ProbeMode::RustDrivesSensors;
    let driver_cfg = DriverConfig::for_total_steps(cli.steps);

    let mut app = App::new();
    app.init_resource::<SimStepClock>();
    app.insert_resource(driver_cfg);

    // CRITICAL Lazy Loading rule: `--mode=rust-only` NEVER resolves or opens `--bridge-lib`,
    // even if it points to a non-existent path!
    let bridge_res = if mode == ProbeMode::RustOnly {
        RealBridgeResource::unloaded()
    } else {
        let Some(sdf_path) = cli.sdf.as_deref() else {
            eprintln!("ERROR: --sdf is required for --mode={}", mode.as_str());
            return ExitCode::from(1);
        };
        let bridge_path = match resolve_bridge_lib(cli.bridge_lib.as_deref()) {
            Ok(p) => p,
            Err(msg) => {
                eprintln!("ERROR: {}", msg);
                return ExitCode::from(1);
            }
        };
        match RealBridgeResource::load_live(
            &bridge_path,
            sdf_path,
            cli.render_engine.as_deref(),
            strip_physics,
            mode,
        ) {
            Ok(r) => r,
            Err(err) => {
                eprintln!("ERROR: failed to initialize real Gazebo bridge: {}", err);
                return ExitCode::from(2);
            }
        }
    };

    app.insert_resource(bridge_res);

    let mut schedule = Schedule::new(SimStep);
    match mode {
        ProbeMode::RustOnly => {
            spawn_rust_only_world(&mut app);
            schedule.add_systems(rust_only_step_system);
        }
        ProbeMode::ObserveReal => {
            if let Err(err) = sync_initial_snapshot_into_world(app.world_mut()) {
                eprintln!("ERROR: initial snapshot sync failed: {}", err);
                return ExitCode::from(2);
            }
            schedule.add_systems(
                (
                    step_real_gazebo_system
                        .run_if(bridge_is_loaded)
                        .run_if(no_bridge_error),
                    pull_from_gazebo_system
                        .run_if(bridge_is_loaded)
                        .run_if(no_bridge_error),
                    bevy_changed_reverse_scan_system
                        .run_if(bridge_is_loaded)
                        .run_if(no_bridge_error),
                )
                    .chain(),
            );
        }
        ProbeMode::RustDrivesSensors => {
            if let Err(err) = sync_initial_snapshot_into_world(app.world_mut()) {
                eprintln!("ERROR: initial snapshot sync failed: {}", err);
                return ExitCode::from(2);
            }
            schedule.add_systems(
                (
                    rust_driver_system.run_if(no_bridge_error),
                    bevy_changed_reverse_scan_system
                        .run_if(bridge_is_loaded)
                        .run_if(no_bridge_error),
                    step_real_gazebo_system
                        .run_if(bridge_is_loaded)
                        .run_if(no_bridge_error),
                    pull_from_gazebo_system
                        .run_if(bridge_is_loaded)
                        .run_if(no_bridge_error),
                )
                    .chain(),
            );
        }
    }
    app.add_schedule(schedule);

    let wall_t0 = Instant::now();
    for step in 1..=cli.steps {
        app.world_mut().resource_mut::<SimStepClock>().step = step;
        app.world_mut()
            .resource_mut::<RealBridgeResource>()
            .begin_tick();
        app.world_mut().run_schedule(SimStep);

        if let Some(err) = app
            .world_mut()
            .resource_mut::<RealBridgeResource>()
            .take_error()
        {
            let _ = std::io::stdout().flush();
            println!(
                "EXCEPTION FIREWALL CAUGHT: code={} msg={}",
                err.code, err.message
            );
            let _ = std::io::stdout().flush();
            return ExitCode::from(2);
        }

        app.world_mut()
            .resource_mut::<RealBridgeResource>()
            .finish_tick();
    }
    let wall_elapsed = wall_t0.elapsed().as_secs_f64();

    {
        let mut bridge = app.world_mut().resource_mut::<RealBridgeResource>();
        bridge.metrics.wall_time_s = wall_elapsed;
    }

    let clock = *app.world().resource::<SimStepClock>();
    let bridge = app.world().resource::<RealBridgeResource>();
    let m = &bridge.metrics;

    println!("=== Real-Gazebo Rust/Bevy Host Summary ===");
    println!("Mode:                       {}", mode.as_str());
    if let Some(sdf) = &cli.sdf {
        println!("SDF:                        {}", sdf.display());
    }
    if let Some(eng) = &cli.render_engine {
        println!("Render engine:              {}", eng);
    }
    println!("Strip physics:              {}", strip_physics);
    println!("C++ bridge loaded:          {}", bridge.is_loaded());
    println!(
        "Steps executed:             {} (sim_time = {:.6} s, wall = {:.4} s, RTF = {:.2}x)",
        cli.steps,
        if bridge.is_loaded() {
            m.sim_time_s
        } else {
            clock.sim_time
        },
        wall_elapsed,
        if bridge.is_loaded() {
            m.rtf()
        } else if wall_elapsed > 0.0 {
            clock.sim_time / wall_elapsed
        } else {
            0.0
        }
    );

    if bridge.is_loaded() {
        println!(
            "Discovered entities:        {} (contact_subs = {}, wrench_subs = {})",
            m.initial_entities, m.contact_subscriptions, m.joint_wrench_subscriptions
        );
        if mode == ProbeMode::RustDrivesSensors {
            println!(
                "Mode 2 driver window:       contacts=[{}..={}], dvl_vx={:.2} m/s",
                driver_cfg.contact_start_step, driver_cfg.contact_end_step, driver_cfg.dvl_world_vx
            );
        }
        println!(
            "Pulled/tick (avg):          poses={:.2}, vels={:.2}, joints={:.2}, wrenches={:.2}, contact_hdrs={:.2}, contact_pts={:.2}",
            m.avg(m.total_poses_pulled),
            m.avg(m.total_vels_pulled),
            m.avg(m.total_joints_pulled),
            m.avg(m.total_wrenches_pulled),
            m.avg(m.total_contact_headers_pulled),
            m.avg(m.total_contact_points_pulled)
        );
        println!(
            "Pushed/tick (avg):          poses={:.2}, vels={:.2}, wrenches={:.2}, contact_hdrs={:.2}, contact_pts={:.2}",
            m.avg(m.total_poses_pushed),
            m.avg(m.total_vels_pushed),
            m.avg(m.total_wrenches_pushed),
            m.avg(m.total_contact_headers_pushed),
            m.avg(m.total_contact_points_pushed)
        );
        println!(
            "Stage cpp_extract (us):     mean={:.2}, p99={:.2}",
            mean_us(&m.cpp_extract_ns),
            p99_us(&m.cpp_extract_ns)
        );
        println!(
            "Stage ffi+bevy_ecs (us):    mean={:.2}, p99={:.2}",
            mean_us(&m.ffi_bevy_ecs_ns),
            p99_us(&m.ffi_bevy_ecs_ns)
        );
        println!(
            "Stage bevy_changed (us):    mean={:.2}, p99={:.2}",
            mean_us(&m.bevy_changed_scan_ns),
            p99_us(&m.bevy_changed_scan_ns)
        );
        println!(
            "Stage cpp_inject (us):      mean={:.2}, p99={:.2}",
            mean_us(&m.cpp_inject_ns),
            p99_us(&m.cpp_inject_ns)
        );
        println!(
            "Stage run_once (us):        mean={:.2}, p99={:.2}",
            mean_us(&m.run_once_ns),
            p99_us(&m.run_once_ns)
        );
        println!(
            "Total sync (us):            mean={:.2}, p99={:.2} ({:.2}% of RunOnce)",
            mean_us(&m.total_sync_ns),
            p99_us(&m.total_sync_ns),
            m.sync_pct_of_run_once()
        );
    } else {
        let mut q = app.world_mut().query::<(&EntityName, &Pose)>();
        for (name, pose) in q.iter(app.world()) {
            if name.0 == "rust_only_robot_0" {
                println!("Rust-only final state:      {} x = {:.6}", name.0, pose.x);
                break;
            }
        }
    }

    let _ = std::io::stdout().flush();
    ExitCode::SUCCESS
}
