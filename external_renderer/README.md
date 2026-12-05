# Gazebo External Renderer (Zenoh SHM + Metal IOSurface + Qt 6 — Bevy 0.20 & Blender 5.0)

This directory contains an interprocess external rendering architecture for Gazebo (`gz-sim` + `gz-gui`) supporting pluggable external renderer processes over **Zenoh 1.8 POSIX Shared Memory** and **triple-buffered macOS Metal `IOSurface`** zero-copy GPU texture sharing:

* **Bevy 0.20 External Renderer** (`bevy_renderer/`): Real-time Rust/`wgpu` Metal PBR renderer with `low` / `medium` / `high` / `ultra` quality tiers (switchable live in the GUI HUD), baked diffuse GI + irradiance probes, custom AgX `.cube` LUT tonemapping, LTC rectangular area lights, HDR IBL + procedural studio IBL fallback, GPU-accelerated `rgbd_camera` (zero-prepass depth readback), and Metal compute `gpu_lidar` (two-level SAH BVH raytracer).
* **Blender 5.0 External Renderer** (`blender_renderer/` + `blender_bridge/`): Photorealistic **Cycles Metal GPU** (path tracing + OpenImageDenoise GPU) and **EEVEE Metal** (real-time raytraced GI/reflections) with **AgX** filmic color management, adaptive interactive-to-photoreal refinement, native `.glb` collection instancing, `rgbd_camera` + `gpu_lidar` sensor support, `--show-blender` debug window mode, and live `.blend` scene export.

---

## Building

From `src/gz-sim/external_renderer` (with your Gazebo workspace sourced, e.g. `source ../../../install/setup.sh`):

### 1. Build the Gazebo Sim Plugin, Qt 6 Metal GUI Plugin, & Blender Native Bridge
```bash
cmake -G Ninja -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j8
```
This builds:
* `build/libgz-sim-external-renderer-system.dylib` — Gazebo Sim server ECM sync plugin
* `build/libExternalRendererGui.dylib` — Qt 6 Metal zero-copy viewport & adaptive HUD plugin
* `build/libgz_blender_bridge.dylib` — Native Zenoh SHM + Mach `IOSurface` swapchain bridge loaded into Blender 5.0 via `ctypes`
* `build/test_gpu_ipc_consumer` — Cross-process `IOSurface` → `MTLTexture` verifier

### 2. Build the Bevy 0.20 Renderer (Rust)
```bash
cargo build --release --manifest-path bevy_renderer/Cargo.toml
```

---

## Running the Examples

All commands below assume you are in `src/gz-sim/external_renderer` (or pass paths relative to it).

### 1. Robotics Render Comparison Suite (4 Multi-Asset Scenes)
Self-contained SDF 1.9 + glTF 2.0 scenes in `examples/robotics_render_comparison/` that run across **Bevy 0.20**, **Blender 5.0** (standalone Cycles or interactive `blender-gz`), **Ogre2**, and **Filament**:

| ID | Alias | Scene |
|----|-------|-------|
| `01_warehouse_intralogistics` | `01`, `warehouse` | Warehouse hall + UR10 + Dingo + ThorLabs table + forklifts + boxes |
| `02_tabletop_kitchen_manipulation` | `02`, `kitchen` | UR10 + wood counter + glass refrigerator + cookware, bottles & fruit |
| `03_outdoor_urban_delivery` | `03`, `sponza`, `outdoor` | Sunlit Sponza courtyard + Dingo AMR + concrete barriers, hydrant & parcels |
| `04_industrial_workshop_inspection` | `04`, `workshop` | Dingo + UR10 workbench + steel drums, tool chest, vice, drill & brick bay |

```bash
# Interactive Gazebo GUI with Bevy 0.20
./examples/robotics_render_comparison/run_scene.py 01 bevy
./examples/robotics_render_comparison/run_scene.py 02 bevy
./examples/robotics_render_comparison/run_scene.py 03 bevy
./examples/robotics_render_comparison/run_scene.py 04 bevy

# Interactive Gazebo GUI with Blender 5.0 Cycles
./examples/robotics_render_comparison/run_scene.py 03 blender-gz

# Interactive Cycles directly in Blender 5.0 GUI
./examples/robotics_render_comparison/run_scene.py 03 blender

# Interactive Ogre2 or Filament GUI (if built in your workspace)
./examples/robotics_render_comparison/run_scene.py 01 ogre2
./examples/robotics_render_comparison/run_scene.py 03 filament
```
See [examples/robotics_render_comparison/README.md](examples/robotics_render_comparison/README.md) for batch rendering and FPS benchmarking scripts.

### 2. glTF 2.0 PBR & Interior Showcase (6 Scenes)
Self-contained Khronos glTF 2.0 PBR assets plus the Blender 4.1 splash interior gallery (`examples/gltf_showcase/`):

| ID | Aliases | Scene |
|----|---------|-------|
| `damaged_helmet` | `1`, `helmet` | Khronos `DamagedHelmet` (metallic/roughness, emissive, normal, AO) |
| `antique_camera` | `2`, `camera` | Khronos `AntiqueCamera` (leather, brass, glass, wood tripod) |
| `metal_rough_spheres` | `3`, `spheres` | Khronos `MetalRoughSpheres` (11×11 PBR calibration grid) |
| `a_beautiful_game` | `4`, `chess` | Khronos `ABeautifulGame` (marble, brass & glass chess set) |
| `toy_car` | `5`, `car` | Khronos `ToyCar` (clearcoat, transmission & velvet sheen) |
| `blender_4_1_splash` | `6`, `splash`, `lynxsdesign` | Blender 4.1 Splash interior gallery (`Lynxsdesign`, exported to glTF) |

```bash
# Interactive Gazebo GUI with Bevy 0.20 (default)
./examples/gltf_showcase/run_scene.py helmet
./examples/gltf_showcase/run_scene.py camera
./examples/gltf_showcase/run_scene.py spheres
./examples/gltf_showcase/run_scene.py chess
./examples/gltf_showcase/run_scene.py toy_car
./examples/gltf_showcase/run_scene.py splash

# Interactive Gazebo GUI with Blender 5.0 Cycles or stock Ogre2
./examples/gltf_showcase/run_scene.py chess blender-gz
./examples/gltf_showcase/run_scene.py splash ogre2
```
See [examples/gltf_showcase/README.md](examples/gltf_showcase/README.md) for details.

### 3. Warehouse Case Study (Bevy & Blender Tuned Worlds)
Tuned warehouse worlds with rectangular LTC / physical area lights and indoor HDR probe (`warehouse_case_study/study/warehouse_probe.hdr`):

```bash
# Bevy 0.20
./scripts/run_with_bevy.sh warehouse_case_study/study/warehouse_bevy.sdf -r

# Blender 5.0 Cycles (requires Blender 5.0 at /Applications/Blender.app or GZ_BLENDER_BIN)
./scripts/run_with_blender.sh --engine cycles warehouse_case_study/study/warehouse_blender.sdf -r
```

### 4. Any Stock Gazebo World (e.g. `shapes.sdf`, `kinematic_workshop.sdf`)
`run_with_bevy.sh` and `run_with_blender.sh` automatically inject `ExternalRendererSystem` and launch Gazebo's Qt GUI with `ExternalRendererGui`:

```bash
# Built-in primitive world
./scripts/run_with_bevy.sh shapes.sdf -r

# Studio-lit kinematic demo (uses procedural default studio IBL when no <sky>/<environment_map> is set)
./scripts/run_with_bevy.sh kinematic_workshop.sdf -r

# Blender EEVEE / Cycles
./scripts/run_with_blender.sh shapes.sdf -r
./scripts/run_with_blender.sh --engine cycles ../examples/worlds/kinematic_workshop.sdf -r
```

---

## Bevy Quality Tiers & Environment Options

* **Quality Tiers (`low` / `medium` / `high` / `ultra`):**
  * Switch **live at runtime** in the GUI HUD via the `Low` / `Medium` / `High` / `Ultra` chips, or set at startup with `--quality <tier>` / `GZ_BEVY_QUALITY_PRESET=<tier>` (e.g. `GZ_EXT_RENDER_ARGS="--quality medium" ./scripts/run_with_bevy.sh shapes.sdf`).
* **Default Studio IBL:**
  * Worlds without `<sky>` or `<environment_map>` automatically receive a lightweight procedural studio IBL derived from SDF `<ambient>` so metallic surfaces do not reflect pure black.
  * Override or disable via `--env-map <path|none>` (`GZ_BEVY_IBL_HDR`), `--no-default-ibl` (`GZ_BEVY_DEFAULT_IBL=0`), `--ibl-intensity <lux>` (`GZ_BEVY_IBL_INTENSITY`), or `<default_ibl>false</default_ibl>` in the `ExternalRendererSystem` SDF block.

## Manual Renderer Launch (Optional)
Run the renderer in a separate terminal for live logs or fast iteration without restarting `gz sim`:
```bash
# Terminal 1 (Bevy or Blender)
./bevy_renderer/target/release/gz_bevy_renderer --session default --endpoint tcp/127.0.0.1:17447
# or: ./blender_renderer/gz_blender_renderer --session default --endpoint tcp/127.0.0.1:17447 --engine cycles --verbose

# Terminal 2
GZ_EXT_RENDER_MANUAL=1 ./scripts/run_with_bevy.sh shapes.sdf -r
```

## Viewport Controls & HUD
* **Left-drag**: Orbit camera | **Right-drag / Middle-drag / Shift+Left-drag**: Pan | **Wheel**: Zoom
* **R**: Reset camera | **P**: Save PNG screenshot | **B** (Blender): Save live scene as `gz_blender_scene.blend`
* **Bevy HUD**: Switch **`Low` / `Medium` / `High` / `Ultra`** live, or toggle **IBL**, **SSAO+TAA**, **Bloom**, **AgX**, **Shadows**.
* **Blender HUD**: Switch **EEVEE / Cycles GPU**, toggle **IBL/Sky**, **RT/GI**, **Denoise**, **AgX**, **Shadows**, or click **Interactive** / **Photoreal** / **Save .blend**.
