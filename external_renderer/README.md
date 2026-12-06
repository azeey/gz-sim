# Gazebo External Renderer (`gz-rendering-remote` v2 + Legacy v1 — Bevy 0.20, Google Filament, Ogre2 & Blender 5.0)

This directory contains interprocess external rendering backends and launchers for Gazebo (`gz-sim` + `gz-gui`):

* **Wire Protocol v2 (`gz-rendering-remote`, recommended — macOS & Linux):**
  Standard Gazebo `Sensors` (`<render_engine>remote</render_engine>`) and stock `MinimalScene` / `GzSceneManager` (`<engine>remote</engine>`) connect over **Zenoh** to a single shared external renderer process using the universal **Tier 1 CPU SHM Viewport Ring** (`gz_ext_vp_*`) with dual namespaces (`world/*` + per-GUI `gui/<client_id>/*`), full GUI gizmos/overlays/ray-picking, and lockstep camera/depth/RGB-D/GPU-LiDAR sensors:
  * **Google Filament (`gz_remote_filament_server`)**: Native C++20 Metal/Vulkan/OpenGL PBR renderer (`low`/`medium`/`high`/`ultra`, AgX tonemapping, HDR IBL + procedural studio IBL fallback, SSAO, bloom, multi-worker sensor sharding, zero-copy `IOSurface`/SHM external sensor buffers, CPU BVH ray-picking & GPU LiDAR/Depth/Thermal/Segmentation). Launch via `./scripts/run_with_remote_filament.sh` or `run_scene.py <scene> remote-filament`.
  * **Bevy 0.20 (`gz_bevy_renderer --protocol v2`)**: Real-time Rust/`wgpu` PBR renderer (`low`/`medium`/`high`/`ultra`, baked diffuse GI, AgX `.cube` LUT, LTC rectangular area lights, HDR IBL + procedural studio IBL fallback, GPU `rgbd_camera` & `gpu_lidar`). Launch via `./scripts/run_with_remote_bevy.sh` or `run_scene.py <scene> remote-bevy`.
  * **Blender 5.0 (`gz_blender_renderer --protocol v2`)**: Photorealistic **Cycles Metal GPU** (path tracing + OpenImageDenoise GPU) and interactive **EEVEE Metal** (`low`/`medium` EEVEE ↔ `high`/`ultra` Cycles live via `RemoteRenderSettings`, AgX, HDR IBL, URI-first `.glb`/`.dae`/`.obj`/`.stl`/`.usd`, `Camera`/`RgbdCamera`/`GpuRays`/`Thermal`/`Segmentation`). Launch via `./scripts/run_with_remote_blender.sh` or `run_scene.py <scene> remote-blender`.
  * **Reference Ogre2 Server (`gz_remote_ogre2_server`)**: In-process `gz-rendering` Ogre2 reference server implementing Protocol v2 + Tier 1 SHM on both macOS (Metal) and Linux (OpenGL). Launch via `./scripts/run_with_remote_ogre2.sh` or `run_scene.py <scene> remote-ogre2`.
* **Legacy Protocol v1 (`ExternalRendererSystem` + `ExternalRendererGui` — macOS Metal `IOSurface`):**
  * **Bevy 0.20 (`bevy_renderer/`)**: Zero-copy macOS Metal `IOSurface` viewport with adaptive Qt 6 HUD (`run_with_bevy.sh`, `run_scene.py <scene> bevy`).
  * **Blender 5.0 (`blender_renderer/` + `blender_bridge/`)**: Photorealistic **Cycles Metal GPU** (path tracing + OpenImageDenoise GPU) and **EEVEE Metal** with AgX color management, interactive-to-photoreal refinement, native `.glb` collection instancing, `rgbd_camera` + `gpu_lidar`, `--show-blender`, and live `.blend` export (`run_with_blender.sh`, `run_scene.py <scene> blender-gz`).

---

## Building

From `src/gz-sim/external_renderer` (with your Gazebo workspace sourced, e.g. `source ../../../install/setup.sh`, or inside `pixi run`):

### 1. Build the Remote Filament & Ogre2 Servers, Legacy Sim/GUI Plugins & Blender Bridge
```bash
cmake -G Ninja -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j8
```
This builds:
* `build/gz_remote_filament_server` — Cross-platform Wire Protocol v2 Google Filament C++20 external renderer server (built automatically when `FILAMENT_ROOT` or workspace `scratch/filament-install` provides the Filament SDK + `matc`; gracefully skipped otherwise)
* `build/gz_remote_ogre2_server` — Cross-platform Wire Protocol v2 reference external renderer server (`gz-rendering` Ogre2 + Tier 1 SHM)
* `build/test_remote_ogre2_server` — End-to-end Protocol v2 smoke test (handshake, scene deltas, dynamic overlays, ray-picking, sensors, SHM viewport, external sensor buffer parity; works against Ogre2, Filament, and Bevy)
* `build/libgz-sim-external-renderer-system.dylib` — Legacy v1 Gazebo Sim server ECM sync plugin
* `build/libExternalRendererGui.dylib` — Legacy v1 Qt 6 Metal zero-copy viewport & adaptive HUD plugin
* `build/libgz_blender_bridge.dylib` — Native Zenoh SHM (Protocol v2 + Tier 1 SHM viewport ring) + legacy v1 Mach `IOSurface` swapchain bridge loaded into Blender 5.0 via `ctypes`
* `build/test_gpu_ipc_consumer` — Cross-process `IOSurface` → `MTLTexture` verifier

### 2. Build the Bevy 0.20 Renderer (Rust, Protocol v2 & Legacy v1)
```bash
cargo build --release --manifest-path bevy_renderer/Cargo.toml
```

---

## Running the Examples

All commands below assume you are in `src/gz-sim/external_renderer` (or pass paths relative to it).

### 1. Robotics Render Comparison Suite (4 Multi-Asset Scenes)
Self-contained SDF 1.9 + glTF 2.0 scenes in `examples/robotics_render_comparison/` that run across **`remote-filament`** / **`remote-bevy`** / **`remote-blender`** / **`remote-ogre2`** (Wire Protocol v2 + stock `MinimalScene`), legacy **Bevy 0.20**, **Blender 5.0** (standalone Cycles or interactive `blender-gz`), **Ogre2**, and in-process **Filament**:

| ID | Alias | Scene |
|----|-------|-------|
| `01_warehouse_intralogistics` | `01`, `warehouse` | Warehouse hall + UR10 + Dingo + ThorLabs table + forklifts + boxes |
| `02_tabletop_kitchen_manipulation` | `02`, `kitchen` | UR10 + wood counter + glass refrigerator + cookware, bottles & fruit |
| `03_outdoor_urban_delivery` | `03`, `sponza`, `outdoor` | Sunlit Sponza courtyard + Dingo AMR + concrete barriers, hydrant & parcels |
| `04_industrial_workshop_inspection` | `04`, `workshop` | Dingo + UR10 workbench + steel drums, tool chest, vice, drill & brick bay |

```bash
# Wire Protocol v2 via gz-rendering-remote (stock MinimalScene + Tier 1 SHM)
./examples/robotics_render_comparison/run_scene.py 01 remote-filament
./examples/robotics_render_comparison/run_scene.py 03 remote-filament
./examples/robotics_render_comparison/run_scene.py 01 remote-bevy
./examples/robotics_render_comparison/run_scene.py 02 remote-bevy
./examples/robotics_render_comparison/run_scene.py 03 remote-bevy
./examples/robotics_render_comparison/run_scene.py 04 remote-bevy

# Wire Protocol v2 with Blender 5.0 (EEVEE default; pass GZ_RENDERING_REMOTE_ARGS="--engine cycles" or switch live in RemoteRenderSettings)
./examples/robotics_render_comparison/run_scene.py 03 remote-blender

# Wire Protocol v2 with the reference Ogre2 external server
./examples/robotics_render_comparison/run_scene.py 01 remote-ogre2
./examples/robotics_render_comparison/run_scene.py 03 remote-ogre2

# Interactive Gazebo GUI with legacy Protocol v1 Bevy 0.20
./examples/robotics_render_comparison/run_scene.py 01 bevy
./examples/robotics_render_comparison/run_scene.py 03 bevy

# Interactive Gazebo GUI with legacy Protocol v1 Blender 5.0 Cycles
./examples/robotics_render_comparison/run_scene.py 03 blender-gz

# Interactive Cycles directly in Blender 5.0 GUI
./examples/robotics_render_comparison/run_scene.py 03 blender

# Interactive native Ogre2 or Filament GUI (if built in your workspace)
./examples/robotics_render_comparison/run_scene.py 01 ogre2
./examples/robotics_render_comparison/run_scene.py 03 filament
```
Engine aliases: `bevy-remote` / `bevy-v2` → `remote-bevy`, `filament-remote` / `filament-v2` → `remote-filament`, `ogre2-remote` / `ogre2-v2` → `remote-ogre2`, `blender-remote` / `blender-v2` → `remote-blender`.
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
# Wire Protocol v2 via gz-rendering-remote (Google Filament, Bevy 0.20, Blender 5.0, or Reference Ogre2)
./examples/gltf_showcase/run_scene.py helmet remote-filament
./examples/gltf_showcase/run_scene.py chess remote-filament
./examples/gltf_showcase/run_scene.py helmet remote-bevy
./examples/gltf_showcase/run_scene.py chess remote-bevy
./examples/gltf_showcase/run_scene.py splash remote-bevy
./examples/gltf_showcase/run_scene.py helmet remote-blender
./examples/gltf_showcase/run_scene.py helmet remote-ogre2

# Legacy Protocol v1 Bevy 0.20 (default)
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
# Wire Protocol v2 (stock MinimalScene + gz-rendering-remote)
./scripts/run_with_remote_filament.sh warehouse_case_study/study/warehouse_bevy.sdf -r
./scripts/run_with_remote_bevy.sh warehouse_case_study/study/warehouse_bevy.sdf -r
./scripts/run_with_remote_blender.sh --engine cycles warehouse_case_study/study/warehouse_blender.sdf -r
./scripts/run_with_remote_ogre2.sh warehouse_case_study/study/warehouse_bevy.sdf -r

# Legacy Protocol v1 Bevy 0.20
./scripts/run_with_bevy.sh warehouse_case_study/study/warehouse_bevy.sdf -r

# Blender 5.0 Cycles (requires Blender 5.0 at /Applications/Blender.app or GZ_BLENDER_BIN)
./scripts/run_with_blender.sh --engine cycles warehouse_case_study/study/warehouse_blender.sdf -r
```

### 4. Any Stock Gazebo World (e.g. `shapes.sdf`, `kinematic_workshop.sdf`, `rgbd_camera.sdf`)

**Wire Protocol v2 (`run_with_remote_filament.sh` / `run_with_remote_bevy.sh` / `run_with_remote_blender.sh` / `run_with_remote_ogre2.sh`):**
Automatically switches `<render_engine>` in `gz-sim-sensors-system` to `remote`, configures stock `MinimalScene` (`<engine>remote</engine>`, `<remote_role>auto</remote_role>`, `<frame_transport>shm</frame_transport>`), strips any legacy v1 `ExternalRendererSystem` plugin block, sets `GZ_SIM_RESOURCE_PATH` before launching the renderer, and starts `gz sim --render-engine remote`:

```bash
# Google Filament via gz-rendering-remote (macOS Metal & Linux Vulkan/OpenGL)
./scripts/run_with_remote_filament.sh shapes.sdf -r
./scripts/run_with_remote_filament.sh --quality ultra kinematic_workshop.sdf -r
./scripts/run_with_remote_filament.sh rgbd_camera.sdf -r

# Bevy 0.20 via gz-rendering-remote (macOS & Linux)
./scripts/run_with_remote_bevy.sh shapes.sdf -r
./scripts/run_with_remote_bevy.sh --quality high kinematic_workshop.sdf -r
./scripts/run_with_remote_bevy.sh rgbd_camera.sdf -r

# Blender 5.0 via gz-rendering-remote (EEVEE interactive default, or --engine cycles)
./scripts/run_with_remote_blender.sh shapes.sdf -r
./scripts/run_with_remote_blender.sh --engine cycles examples/gltf_showcase/scenes/damaged_helmet.sdf -r

# Reference Ogre2 external server via gz-rendering-remote (macOS & Linux)
./scripts/run_with_remote_ogre2.sh shapes.sdf -r
./scripts/run_with_remote_ogre2.sh rgbd_camera.sdf -r
```

**Legacy Protocol v1 (`run_with_bevy.sh` / `run_with_blender.sh`):**
Automatically injects `ExternalRendererSystem` and launches Gazebo's Qt GUI with `ExternalRendererGui`:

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

## Quality Tiers, `RemoteRenderSettings` GUI Plugin & Environment Options

* **Runtime GUI Controls (`RemoteRenderSettings` plugin — Wire Protocol v2):**
  * Automatically docked at the top of the right panel in `run_with_remote_filament.sh`, `run_with_remote_bevy.sh`, `run_with_remote_blender.sh`, `run_with_remote_ogre2.sh`, and `run_scene.py <scene> remote-filament|remote-bevy|remote-blender|remote-ogre2` (or add manually from Gazebo's plugin menu, or opt out via `--no-settings-panel` / `GZ_RENDERING_REMOTE_NO_SETTINGS_PANEL=1`).
  * Switch quality tiers (**`Low`** / **`Medium`** / **`High`** / **`Ultra`**) live at runtime, toggle individual rendering features (**IBL**, **Ambient Occlusion / SSAO+TAA**, **Global Illumination**, **Shadows**, **Bloom**, **AgX Tonemapping**, **MSAA**), adjust **Exposure EV** and **IBL Intensity** sliders, or click **Reset Defaults**.
  * Controls automatically reflect each external renderer's live capabilities (`Filament` supports all 4 quality tiers, live `IBL`/`AO`/`Shadows`/`Bloom`/`AgX`/`MSAA`, Exposure EV, and IBL Intensity; `Bevy 0.20` supports all tiers/toggles/sliders; `Blender 5.0` maps `Low`/`Medium` to EEVEE and `High`/`Ultra` to Cycles Metal GPU with live `IBL`/`Shadows`/`AgX`/`GI`/Exposure EV/IBL Intensity controls; `Ogre2` exposes live `Shadows` toggling while unsupported controls stay cleanly disabled).
* **Startup Quality Tiers (`low` / `medium` / `high` / `ultra`):**
  * Set at startup with `--quality <tier>` (e.g. `./scripts/run_with_remote_filament.sh --quality high shapes.sdf -r`, `./scripts/run_with_remote_bevy.sh --quality medium shapes.sdf -r`, or `GZ_RENDERING_REMOTE_ARGS="--quality ultra" ./examples/gltf_showcase/run_scene.py helmet remote-filament`).
  * In legacy Protocol v1 (`ExternalRendererGui`), tiers can also be switched live via the HUD chips.
* **Default Studio IBL:**
  * Worlds without `<sky>` or `<environment_map>` automatically receive a lightweight procedural studio IBL derived from SDF `<ambient>` so metallic surfaces do not reflect pure black.
  * Override or disable via `--env-map <path|none>` (`GZ_BEVY_IBL_HDR`), `--no-default-ibl` (`GZ_BEVY_DEFAULT_IBL=0`), `--ibl-intensity <lux>` (`GZ_BEVY_IBL_INTENSITY`), or `<default_ibl>false</default_ibl>` in the legacy `ExternalRendererSystem` SDF block.

## Manual Renderer Launch (Optional)
Run the external renderer in a separate terminal for live logs or fast iteration without restarting `gz sim`:

### Wire Protocol v2 (`gz-rendering-remote`)
```bash
# Terminal 1 (Filament v2, Bevy v2, Blender v2, or Reference Ogre2 server)
./build/gz_remote_filament_server --session default --endpoint tcp/127.0.0.1:17447 --verbose
# or: ./bevy_renderer/target/release/gz_bevy_renderer --protocol v2 --session default --endpoint tcp/127.0.0.1:17447 --verbose
# or: ./blender_renderer/gz_blender_renderer --protocol v2 --session default --endpoint tcp/127.0.0.1:17447 --engine eevee --verbose
# or: ./build/gz_remote_ogre2_server --session default --endpoint tcp/127.0.0.1:17447 --verbose

# Terminal 2
GZ_RENDERING_REMOTE_MANUAL=1 ./scripts/run_with_remote_filament.sh shapes.sdf -r
# or with run_scene.py (matching the printed --session / --port):
GZ_RENDERING_REMOTE_MANUAL=1 ./examples/gltf_showcase/run_scene.py helmet remote-filament
```

### Legacy Protocol v1 (`ExternalRendererGui`)
```bash
# Terminal 1 (Bevy or Blender)
./bevy_renderer/target/release/gz_bevy_renderer --session default --endpoint tcp/127.0.0.1:17447
# or: ./blender_renderer/gz_blender_renderer --session default --endpoint tcp/127.0.0.1:17447 --engine cycles --verbose

# Terminal 2
GZ_EXT_RENDER_MANUAL=1 ./scripts/run_with_bevy.sh shapes.sdf -r
```

## Viewport Controls & HUD
* **Wire Protocol v2 (`MinimalScene`):** Uses standard Gazebo GUI camera controls, entity selection, transform gizmos, entity tree, and markers (`gz-gui` stock plugins).
* **Legacy Protocol v1 (`ExternalRendererGui`):**
  * **Left-drag**: Orbit camera | **Right-drag / Middle-drag / Shift+Left-drag**: Pan | **Wheel**: Zoom
  * **R**: Reset camera | **P**: Save PNG screenshot | **B** (Blender): Save live scene as `gz_blender_scene.blend`
  * **Bevy HUD**: Switch **`Low` / `Medium` / `High` / `Ultra`** live, or toggle **IBL**, **SSAO+TAA**, **Bloom**, **AgX**, **Shadows**.
  * **Blender HUD**: Switch **EEVEE / Cycles GPU**, toggle **IBL/Sky**, **RT/GI**, **Denoise**, **AgX**, **Shadows**, or click **Interactive** / **Photoreal** / **Save .blend**.
