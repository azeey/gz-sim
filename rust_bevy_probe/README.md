# Real-Gazebo Rust/Bevy ↔ C++ Plugin FFI Probe (`rust_bevy_probe`)

A decoupled, zero-core-fork real-Gazebo prototype validating whether unmodified compiled C++ Gazebo plugins—specifically **Contacts (`ContactSensorData`)**, **Force/Torque (`JointTransmittedWrench`)**, and **Custom Rendering Sensors (`DopplerVelocityLogSystem`, `OpticalTactilePlugin`) over Wire Protocol v2 (`libgz-rendering-remote` + `libgz_bevy_renderer`)**—work cleanly across a lazily loaded columnar C FFI bridge with a **100% Pure-Cargo** Rust/Bevy ECS host.

## Architecture

- **`abi/gz_real_bridge_abi.h`**: Pure C11 flat POD delta structs (`EntityDesc`, `SensorSubDesc`, `PoseDelta`, `VelocityDelta`, `JointSlabHeader`, `JointCmdDelta`, `WrenchDelta`, `ContactHeader`, `ContactPoint`, `StepStats`, `GzStatus`) and 15 `extern "C"` entry points. Zero protobuf serialization on hot paths.
- **`cpp_real_bridge/`**: Standalone CMake shared library (`libgz_real_bevy_bridge.{dylib,so}`) linking installed `gz-sim`, `gz-msgs`, `gz-transport`, and `sdformat` without modifying `src/gz-sim/CMakeLists.txt` or `src/gz-sim/src/`. Wraps a real `gz::sim::Server` with in-memory SDF DOM preprocessing (`<render_engine>`, `--strip-physics`), `try/catch` exception firewalls around every `extern "C"` function, and `BevyBridgeSystem` (`ISystemConfigurePriority = -1000`) for dirty-only ECM extraction (`ComponentState != NoChange`) and Mode 2 in-place ECM injection.
- **`rust_gz_host/`**: **100% Pure-Cargo** Rust binary (`bevy_app`, `bevy_ecs`, `clap`, `libloading`; zero `build.rs`, zero CMake/C++ linkage). Lazily opens `libgz_real_bevy_bridge` only when needed (`--mode=rust-only` succeeds even with a missing bridge library). Uses `bevy_app` + `bevy_ecs` only (zero AppKit/windowing conflict with embedded `libgz_bevy_renderer.dylib`).
- **`scripts/`**:
  - `test_wire_v2_custom_sensors.sh`: Milestone 1 Wire v2 custom rendering audit (`dvl_world.sdf` and `optical_tactile_sensor_plugin.sdf`, Ogre2 vs. Wire v2 embedded Bevy).
  - `run_real_benchmark.sh`: End-to-end build, pure-Cargo/lazy-load/firewall verification, Milestone 3 Mode 1 overhead benchmarks across all 5 real worlds, and Milestone 4 Mode 2 live `gz-transport` verification.
  - `run_diff_drive_gui_demo.sh`: One-command interactive closed-loop demo pairing `rust_gz_host --mode=rust-diff-drive` (controlling `vehicle_blue` in Bevy ECS under live C++ DART physics with `gz-sim-diff-drive-system` stripped in-memory) with unmodified stock C++ `gz sim -g`.

## Build & Run

### 1. Build Both Decoupled Halves

```bash
# C++ real-Gazebo bridge (CMake + Ninja inside Pixi workspace)
/opt/homebrew/bin/pixi run zsh -c '
  source /Users/addisuzt/ws/rotary/install/setup.zsh
  cmake -S src/gz-sim/rust_bevy_probe/cpp_real_bridge -B src/gz-sim/rust_bevy_probe/cpp_real_bridge/build -G Ninja -DCMAKE_BUILD_TYPE=Release
  cmake --build src/gz-sim/rust_bevy_probe/cpp_real_bridge/build
'

# Rust/Bevy host (100% pure Cargo — zero CMake/C++ toolchain dependency)
"$HOME/.cargo/bin/cargo" test --manifest-path src/gz-sim/rust_bevy_probe/rust_gz_host/Cargo.toml
"$HOME/.cargo/bin/cargo" build --release --manifest-path src/gz-sim/rust_bevy_probe/rust_gz_host/Cargo.toml
```

### 2. Run Verification Suites

```bash
# Milestone 1: Wire v2 custom rendering audit (Ogre2 vs Wire v2 Embedded Bevy)
./src/gz-sim/rust_bevy_probe/scripts/test_wire_v2_custom_sensors.sh

# Milestones 3 & 4: Pure-Cargo checks + Mode 1 1,000-step benchmarks + Mode 2 live gz-transport verification
./src/gz-sim/rust_bevy_probe/scripts/run_real_benchmark.sh

# Interactive Closed-Loop Diff-Drive + Stock C++ `gz sim -g` Demo
./src/gz-sim/rust_bevy_probe/scripts/run_diff_drive_gui_demo.sh
# Optional flags:
#   --render-engine ogre2|remote  (default: ogre2; `remote` uses embedded Bevy 0.20, zero Ogre2)
#   --paused                      (start paused; use stock `gz sim -g` Play / Pause / Step buttons)
#   --steps 0                     (0 = run continuously until Ctrl-C or GUI window closes)
```

### 3. Direct CLI Examples

```bash
# Pure-Rust lazy loading check (succeeds even with missing bridge library)
./src/gz-sim/rust_bevy_probe/rust_gz_host/target/release/rust_gz_host \
  --mode=rust-only --bridge-lib /nonexistent/missing.dylib --steps 1000

# Mode 1: Observe real Gazebo DART/MuJoCo physics + measure dirty sync overhead
export GZ_IP=127.0.0.1
/opt/homebrew/bin/pixi run zsh -c '
  source /Users/addisuzt/ws/rotary/install/setup.zsh
  ./src/gz-sim/rust_bevy_probe/rust_gz_host/target/release/rust_gz_host \
    --mode=observe-real \
    --sdf /Users/addisuzt/ws/rotary/panda_sanding_demo.sdf \
    --bridge-lib ./src/gz-sim/rust_bevy_probe/cpp_real_bridge/build/libgz_real_bevy_bridge.dylib \
    --steps 1000
'

# Mode 2: Strip C++ Physics; Rust/Bevy drives real unmodified DVL plugin over Wire v2 Embedded Bevy
export GZ_IP=127.0.0.1
/opt/homebrew/bin/pixi run zsh -c '
  source /Users/addisuzt/ws/rotary/install/setup.zsh
  GZ_RENDERING_EMBEDDED_BACKEND=bevy \
  GZ_RENDERING_EMBEDDED_BACKEND_LIB=/Users/addisuzt/ws/rotary/src/gz-sim/external_renderer/bevy_renderer/target/release/libgz_bevy_renderer.dylib \
  ./src/gz-sim/rust_bevy_probe/rust_gz_host/target/release/rust_gz_host \
    --mode=rust-drives-sensors --strip-physics --render-engine remote \
    --sdf /Users/addisuzt/ws/rotary/src/gz-sim/examples/worlds/dvl_world.sdf \
    --bridge-lib ./src/gz-sim/rust_bevy_probe/cpp_real_bridge/build/libgz_real_bevy_bridge.dylib \
    --steps 1200
'
```

## Measured Results (macOS Apple Silicon M4 Pro)

### Closed-Loop Rust/Bevy `diff_drive.sdf` + Stock C++ `gz sim -g` Demo

`rust_gz_host --mode=rust-diff-drive` strips `gz-sim-diff-drive-system` in-memory via `gz_real_bridge_create_ex` (`strip_plugin_substr="diff-drive"`, `apply_commands_with_physics=1`) while keeping real C++ `gz-sim-physics-system` (DART), `gz-sim-scene-broadcaster-system`, and `gz-sim-user-commands-system` active. A Bevy ECS system (`src/diff_drive.rs::rust_diff_drive_system`) reads live `vehicle_blue` pose & wheel joint velocities from Bevy ECS, computes differential-drive waypoint commands (`wheel_separation=1.25 m`, `wheel_radius=0.3 m`) around the repeating square loop `(4,0) -> (4,4) -> (0,4) -> (0,0)`, and stages `JointCmdDelta` velocity setpoints back into DART every 1 ms tick while stock C++ `gz sim -g` attaches live over `gz-transport` (including interactive Play / Pause / Step via `/world/diff_drive/control`).

- **6,000-step headless verification (`--mode=rust-diff-drive --steps 6000`):**
  - `vehicle_blue` smoothly drives from `(0.00, 2.00, 0.00 rad)` under real DART physics, tracks wheel velocity commands to `0.00–0.02 rad/s`, reaches waypoint `#0 (4.0, 0.0)` at `t = 4.66 s`, and pivots smoothly toward waypoint `#1 (4.0, 4.0)` (`pose = (4.084, -0.458, +0.849 rad)` at `t = 6.00 s`).
  - **Closed-loop FFI sync overhead:** `5.92 µs/tick` mean / `29.33 µs` p99 (**`0.58%`** of `1020.64 µs` `RunOnce`), pushing strictly `2.00` `joint_cmds/tick` and pulling `4.01` `poses/tick` + `4.00` `joints/tick`.
- **Interactive signal & pause handling:** `--steps 0` shuts down cleanly on `SIGINT`/`SIGTERM` (`exit 0`, calling `gz_real_bridge_destroy`); `--paused` holds `sim_time = 0.0 s` until stock `gz sim -g` sends Play/Step.

### Pure-Cargo Linkage, Lazy Loading & Error Firewall
- **`otool -L rust_gz_host`**: Links **only** Apple system libraries (`/usr/lib/libSystem.B.dylib`, `/usr/lib/libobjc.A.dylib`, `Foundation.framework`, `/usr/lib/libiconv.2.dylib`) — **0 Gazebo / C++ / AppKit dependencies**.
- **`--mode=rust-only --bridge-lib /nonexistent/does_not_exist.dylib`**: Exits `0` with `C++ bridge loaded: false` (`3573x` RTF over 1,000 steps).
- **C++ Exception/Error Firewall**: Invalid SDF path returns cleanly across FFI (`code=3`, exit code `2`, zero abort/crash).
- **Unit tests**: `cargo test` **6/6 PASS** (exact C ABI struct sizes/alignments, `GzStatus` owned error copy, Tick-1 `Added<T>`→`Changed<T>` filtering with 200 static entities, lazy subscription discovery, Mode 2 non-contact clearing, and error propagation).

### Milestone 3 — Mode 1 Real Overhead Benchmarks (`1,000` steps @ `1 kHz`, real-time paced SDFs)

#### Table A: Wall Time, RTF & Dirty Changed Components per Tick

| World | Entities | `gz sim -s` Wall (Proc RTF) | `rust_gz_host` Wall (Loop RTF) | Poses/t | Vels/t | Joints/t | Wrenches/t | Contact Hdr/Pt |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `contact_sensor.sdf` | 8 | 3.540s (0.28x) | 3.186s (0.96x) | 1.00 | 0.00 | 0.00 | 0.00 | 0.30 / 0.30 |
| `joint_transmitted_wrench_demo.sdf` | 31 | 3.680s (0.27x) | 3.336s (0.98x) | 6.00 | 0.00 | 0.00 | 0.00* | 0.00 / 0.00 |
| `panda_sanding_demo.sdf` | 47 | 3.525s (0.28x) | 3.181s (0.98x) | 1.06 | 0.00 | 12.00 | 0.15 | 0.00 / 0.00 |
| `dvl_world.sdf` (Wire v2 Bevy) | 19 | 3.629s (0.28x) | 3.520s (0.83x) | 0.01 | 0.00 | 2.00 | 0.00 | 0.00 / 0.00 |
| `optical_tactile_sensor_plugin.sdf` (Wire v2 Bevy) | 21 | 3.757s (0.27x) | 3.509s (0.81x) | 0.43 | 0.00 | 0.00 | 0.00 | 0.99 / 18.83 |

\* *Note: In `joint_transmitted_wrench_demo.sdf`, MuJoCo mutates `JointTransmittedWrench` in-place via `Data()` without flagging `SetChanged`, so ECM marks it dirty only on initial creation (2/1000 ticks); DART (`panda_sanding_demo.sdf`) explicitly marks `JointTransmittedWrench` dirty (`0.15/tick`).*

#### Table B: Per-Stage Sync Latency (`mean / p99` µs/tick)

| World | `cpp_extract` | `ffi+bevy_ecs` | `bevy_changed` | `cpp_inject` | **Total Sync** | `RunOnce` | **Sync %** |
|---|---:|---:|---:|---:|---:|---:|---:|
| `contact_sensor.sdf` | 0.68 / 3.50 | 1.37 / 11.21 | 0.97 / 5.08 | 0.09 / 0.67 | **3.10 / 19.17** | 1032.04 / 1463.17 | **0.30%** |
| `joint_transmitted_wrench_demo.sdf` | 1.55 / 5.12 | 1.39 / 7.79 | 0.59 / 5.12 | 0.06 / 0.50 | **3.59 / 14.79** | 1015.70 / 1250.00 | **0.35%** |
| `panda_sanding_demo.sdf` | 1.66 / 5.54 | 1.62 / 7.71 | 0.43 / 2.67 | 0.06 / 0.67 | **3.78 / 13.42** | 1012.93 / 1231.62 | **0.37%** |
| `dvl_world.sdf` (Wire v2 Bevy) | 0.82 / 4.38 | 1.40 / 5.71 | 0.42 / 2.54 | 0.07 / 0.71 | **2.71 / 10.46** | 1203.01 / 1714.00 | **0.23%** |
| `optical_tactile_sensor_plugin.sdf` (Wire v2 Bevy) | 0.63 / 1.29 | 1.51 / 6.58 | 0.56 / 2.42 | 0.04 / 0.25 | **2.74 / 10.92** | 1229.84 / 1150.42 | **0.22%** |

Across all 5 real worlds—including active multi-point tactile contact (`18.83` contact points/tick) and 12-DOF robot arm dynamics—end-to-end columnar FFI sync (C++ dirty extract + Rust FFI pull + Bevy ECS update + Bevy `Changed<T>` reverse scan + C++ staging) averages **2.71–3.78 µs/tick (`0.22%–0.37%` of `RunOnce`)**.

### Milestone 4 — Mode 2 Live Unmodified C++ Plugin Verification (`--mode=rust-drives-sensors --strip-physics`)

| World | Unmodified C++ Plugin(s) | Live `gz-transport` Topic Verified | Result |
|---|---|---|---|
| `contact_sensor.sdf` (500 steps) | `gz-sim-contact-system` | `/contact_example` (`gz.msgs.Contacts`) | **PASS** — `21` active msgs strictly inside `[0.15s..0.35s]` (`depth=0.015`, `normal=(0,0,1)`, `fz=9.81 N`), **0** pre-contact msgs, **0** post-contact msgs |
| `joint_transmitted_wrench_demo.sdf` (300 steps) | `gz-sim-forcetorque-system` | `/active_gyro/inner_gimbal_ft`, `/static_gyro/inner_gimbal_ft` (`gz.msgs.Wrench`) | **PASS** — `31` msgs each; exact match `F=(12.5, -3.25, 42.0), T=(1.5, -2.5, 7.75)` (active) & `F=(5.0, -1.5, 18.0), T=(0.5, 0.75, -1.25)` (static) |
| `dvl_world.sdf` (1,200 steps, Wire v2 Embedded Bevy) | `gz-sim-dvl-system`, `gz-sim-sensors-system` (`remote`) | `/dvl/velocity` (`gz.msgs.DVLVelocityTracking`) | **PASS** — `2` msgs, `DVL_TARGET_BOTTOM (1)`, `4/4` beams locked (`[22.7762, 22.6925, 22.8664, 22.7823]` m), `v=(-1.4995, -0.0030, -0.0004)` m/s (`speed=1.4995` vs `1.5000` m/s driven), **`ogre2_loaded=False`** (`DYLD_PRINT_LIBRARIES` verified) |
