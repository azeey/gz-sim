# Gazebo External & Embedded Renderer (`gz-rendering-remote` Wire Protocol v2)

This directory contains native Wire Protocol v2 rendering backends, launchers, example scenes, and sensor benchmarks for Gazebo (`gz-sim` + `gz-gui`) on **macOS (Metal)** and **Linux (Vulkan / OpenGL)**, plus an optional self-contained browser/WebAssembly stack (`web/`).

Standard Gazebo `Sensors` (`<render_engine>remote</render_engine>`) and stock `MinimalScene` / `GzSceneManager` (`<engine>remote</engine>`) talk to a shared renderer over Wire Protocol v2 (`GZR2`) in two unified topologies:

* **Intra-Process Embedded (Recommended):** `libgz-rendering-remote` loads `libgz_embedded_filament` or `libgz_bevy_renderer` directly inside `gz sim` on headless background Metal/Vulkan threads (leaving the macOS main thread free for Qt). Local physics/sensors communicate over zero-socket `InProcBus` + 16 KiB-aligned `BufferKind::InProcHeap` rings, optionally spawning `N` in-process sensor workers and/or exposing a dual-homed Zenoh listener (`inproc://<session>+tcp/127.0.0.1:17447`) for live local or detachable `gz sim -g` GUIs.
* **Out-of-Process / Inter-Process:** A standalone renderer daemon (`gz_remote_filament_server`, `gz_bevy_renderer --protocol v2`, `gz_blender_renderer --protocol v2`, or `gz_remote_ogre2_server`) serves one or more `gz sim` / `gz sim -g` clients over Zenoh, using the universal Tier 1 CPU SHM viewport ring (`gz_ext_vp_*`) and zero-copy `IOSurface` (macOS) / POSIX SHM sensor rings.

### Supported Native Backends

| Backend | Standalone Binary | Embedded Plugin | Highlights |
|---|---|---|---|
| **Google Filament** (`filament_renderer/`) | `build/gz_remote_filament_server` | `libgz_embedded_filament.{dylib,so}` | C++20 Metal/Vulkan/OpenGL PBR, AgX, GPU IBL prefiltering + studio fallback, GTAO/SSCT, PCSS/PCF shadows, multi-threaded 2-level SAH BVH Lidar & ray-picking, lowest memory footprint |
| **Bevy 0.20** (`bevy_renderer/`) | `bevy_renderer/target/release/gz_bevy_renderer` | `bevy_renderer/target/release/libgz_bevy_renderer.{dylib,so}` | Rust/`wgpu` PBR, baked diffuse GI, AgX `.cube` LUT, LTC rectangular area lights, GPU compute Lidar & RGB-D with macOS `MTLDevice::newBufferWithBytesNoCopy` zero-copy readback |
| **Blender 5.0** (`blender_renderer/` + `blender_bridge/`) | `blender_renderer/gz_blender_renderer` | *(out-of-process only)* | Cycles Metal GPU path tracing (+ OpenImageDenoise) and EEVEE Metal, live EEVEE↔Cycles switching via `RemoteRenderSettings`, AgX |
| **Reference Ogre2** (`remote_server/`) | `build/gz_remote_ogre2_server` | *(out-of-process only)* | Cross-platform `gz-rendering` Ogre2 reference server + 11-step conformance test (`build/test_remote_ogre2_server`) |

---

## Repositories & Branches

All native desktop features span three Gazebo workspace repositories (using a Pixi + Colcon workspace such as `~/ws/rotary`):

| Workspace Path | Remote / Fork | Branch | Role |
|---|---|---|---|
| `src/gz-rendering` | `azeey/gz-rendering` | `remote_render` | `gz-rendering-remote` proxy engine, Wire Protocol v2 (`GZR2`), `InProcBus`, `InProcHeap`/`IOSurface`/`PosixShm` sensor rings, `EmbeddedBackendLoader` |
| `src/gz-gui` | `azeey/gz-gui` | `remote_render` | `MinimalScene` `GraphicsAPI::REMOTE` Tier 1 SHM viewport presentation + `RemoteRenderSettings` live quality/feature GUI plugin |
| `src/gz-sim` | `azeey/gz-sim` | `external_renderer` | `GzSceneManager` / `RenderUtil` `overlay_client` mode + `external_renderer/` backends, scripts, examples, and benchmarks |

> For the optional browser/WebAssembly stack (`external_renderer/web/`, no separate `gzweb` repository checkout needed), see [Optional: Web & Browser Simulation (web/ & Wasm)](#optional-web--browser-simulation-web--wasm).

---

## Building (Native Desktop)

### 0. Pixi Environment (Includes Google Filament from `conda-forge`)

A self-contained, cross-platform (`osx-arm64` and `linux-64`) manifest is included at [pixi.toml](pixi.toml). It installs **Google Filament (`filament` + `filament-gltfio`, v1.81+ from `conda-forge`)** — providing shared Filament/Metal/Vulkan/OpenGL libraries, `gltfio_core`, `libuberarchive.a`, `FilamentConfig.cmake`, and `matc` (~9 MiB total, no manual Filament source build required) — alongside CMake, Ninja, Colcon, Qt 6, `libzenohc`, Ogre2, Assimp, and all Gazebo build dependencies.

You can either:
* **Use `external_renderer/pixi.toml` directly** for building `external_renderer/` (or copy it to your Gazebo workspace root as `pixi.toml`), or
* **Add two lines** to an existing Gazebo workspace `pixi.toml` (`conda-forge` channel):
  ```toml
  filament = ">=1.80,<2"
  filament-gltfio = ">=1.80,<2"
  ```

### 1. Core Gazebo Workspace (`gz-rendering`, `gz-gui`, `gz-sim`)

From the workspace root (e.g. `~/ws/rotary`, using your workspace `pixi.toml` or `src/gz-sim/external_renderer/pixi.toml`):

```bash
pixi run colcon build \
  --packages-select gz-rendering gz-gui gz-sim \
  --merge-install \
  --cmake-args -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo

# Source the workspace and pin Gazebo Transport to loopback before running gz sim
source install/setup.sh   # or: source install/setup.zsh
export GZ_IP=127.0.0.1
```

### 2. Native C++ External & Embedded Backends (`external_renderer/`)

From `src/gz-sim/external_renderer`:

```bash
cd src/gz-sim/external_renderer

# Option A (Recommended): Build directly using the bundled Pixi manifest (uses conda-forge Filament)
pixi run --manifest-path pixi.toml build

# Or run CMake explicitly (also works from a workspace pixi.toml that includes filament + filament-gltfio):
pixi run --manifest-path pixi.toml cmake -G Ninja -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
pixi run --manifest-path pixi.toml cmake --build build -j8
```

`CMakeLists.txt` auto-detects Filament in this priority order:
1. **Explicit `FILAMENT_ROOT`** (env var or `-DFILAMENT_ROOT=...`), supporting either a `conda-forge` prefix (`FilamentConfig.cmake`) or a static source-built Filament SDK (`lib/<arch>/*.a`).
2. **Pixi / `conda-forge` `FilamentConfig.cmake`** (`filament` + `filament-gltfio` in `$CONDA_PREFIX` / `CMAKE_PREFIX_PATH`).
3. **Workspace static SDK fallback** at `<ws>/scratch/filament-install` (gracefully skipped if neither is present).

> **Note (`conda-forge` Filament vs. full static source SDK):** `conda-forge`'s `filament` + `filament-gltfio` packages ship shared core/backend/gltfio libraries, `libuberarchive.a`, and `matc`, but omit `libfilament-iblprefilter`, `libfilamat` JIT shaders, and exported `stb_image` symbols. `CMakeLists.txt` detects this automatically (`GZ_FILAMENT_HAS_IBLPREFILTER=0`, `GZ_FILAMENT_HAS_JIT_SHADERS=0`, `GZ_FILAMENT_HAS_STB=0`): `FilamentSceneEngine` uses mipmapped HDRI/studio cubemaps + 3-band SH irradiance, the precompiled `uberarchive` glTF 2.0 ubershader provider, and `gz::common::Image` for in-memory texture decoding. If you need GPU-prefiltered specular IBL mips or glTF JIT clearcoat+transmission shaders, pass `-DFILAMENT_ROOT=/path/to/static-filament-install`.

This builds:
* `build/gz_remote_filament_server` — Standalone Google Filament Wire Protocol v2 server
* `build/libgz_embedded_filament.{dylib,so}` — Intra-process Filament plugin (exports only `gz_embedded_renderer_get_api`; automatically staged into `<ws>/install/lib/` unless `-DGZ_EXT_STAGE_EMBEDDED_LIBS=OFF`)
* `build/gz_remote_ogre2_server` — Cross-platform reference Ogre2 Wire Protocol v2 server
* `build/test_remote_ogre2_server` — End-to-end 11-step Protocol v2 conformance & external sensor parity test (works against Filament, Bevy, and Ogre2)
* `build/libgz_blender_bridge.{dylib,so}` — Native Zenoh v2 + Tier 1 SHM `ctypes` bridge loaded by Blender 5.0
* `build/libgz-sim-external-renderer-system.{dylib,so}` & `build/libExternalRendererGui.{dylib,so}` — Legacy Protocol v1 compatibility plugins

### 3. Bevy 0.20 Backend (Rust — Standalone + Embedded Plugin)

```bash
cargo build --release --manifest-path bevy_renderer/Cargo.toml
```

This builds both:
* `bevy_renderer/target/release/gz_bevy_renderer` — Standalone server (`--protocol v2`)
* `bevy_renderer/target/release/libgz_bevy_renderer.{dylib,so}` — Intra-process embedded C-ABI plugin (auto-discovered by `EmbeddedBackendLoader`)

### 4. Blender 5.0 Backend (Optional)

Requires Blender 5.0 at `/Applications/Blender.app/Contents/MacOS/Blender` (or set `GZ_BLENDER_BIN=/path/to/blender`) plus `build/libgz_blender_bridge.{dylib,so}` from Step 2.

---

## Running with `gz sim`

All commands below assume you are in `src/gz-sim/external_renderer` with the workspace sourced (`source ../../../install/setup.sh` or `pixi shell`) and `export GZ_IP=127.0.0.1` (the launcher scripts also source `install/setup.sh` and set `GZ_IP=127.0.0.1` automatically).

### Option A — Intra-Process Embedded (`run_with_embedded.sh`, Recommended)

No separate renderer process to manage: `gz sim` loads `libgz_embedded_filament` or `libgz_bevy_renderer` directly on background Metal/Vulkan threads.

```bash
# Single-command GUI + embedded Filament or Bevy
./scripts/run_with_embedded.sh --backend filament shapes.sdf -r
./scripts/run_with_embedded.sh --backend bevy --quality ultra kinematic_workshop.sdf -r

# Multi-worker hybrid: Ultra GUI + 3 dedicated low-tier in-process sensor workers
./scripts/run_with_embedded.sh --backend filament --quality ultra \
  --sensor-workers 3 --sensor-quality low sensors_demo.sdf -r

# Dual-homed headless server + detachable external `gz sim -g` GUI (requires a world with Sensors)
./scripts/run_with_embedded.sh --backend filament --gui-mode external sensors_demo.sdf -r

# Headless server-only (optionally exposing a Zenoh endpoint so `gz sim -g` can attach/detach later)
./scripts/run_with_embedded.sh --backend bevy --gui-mode none \
  --external-endpoint tcp/127.0.0.1:17447 sensors_demo.sdf -r
```

To run `gz sim` directly without the wrapper script, set the `GZ_RENDERING_EMBEDDED_*` variables:

```bash
export GZ_IP=127.0.0.1
export GZ_RENDERING_EMBEDDED_BACKEND=filament        # or: bevy
export GZ_RENDERING_EMBEDDED_QUALITY=high            # low | medium | high | ultra
export GZ_RENDERING_EMBEDDED_SENSOR_WORKERS=0        # >0 spawns inproc://<session>-sw0..sw{N-1}
export GZ_RENDERING_EMBEDDED_SENSOR_QUALITY=low      # optional; defaults to EMBEDDED_QUALITY
# Optional dual-homed Zenoh listener for external gz sim -g / ws_bridge:
export GZ_RENDERING_EMBEDDED_EXTERNAL_ENDPOINT=tcp/127.0.0.1:17447
gz sim -s -r --render-engine remote sensors_demo.sdf
```

> **Note:** Never export `GZ_RENDERING_REMOTE_ROLE` globally when running both server sensors and GUI; `gz-sim-sensors-system` defaults to `authoritative`, while `MinimalScene` sets `<remote_role>auto</remote_role>` in its GUI config.

### Option B — Out-of-Process Wire Protocol v2 (`run_with_remote_*.sh`)

Launches the external renderer process, rewrites `<render_engine>` to `remote`, configures stock `MinimalScene` (`<engine>remote</engine>`, `<frame_transport>shm</frame_transport>`), and docks `RemoteRenderSettings`:

```bash
# Google Filament (macOS Metal / Linux Vulkan & OpenGL)
./scripts/run_with_remote_filament.sh shapes.sdf -r
./scripts/run_with_remote_filament.sh --quality ultra --sensor-workers 2 --sensor-quality low sensors_demo.sdf -r

# Bevy 0.20
./scripts/run_with_remote_bevy.sh shapes.sdf -r
./scripts/run_with_remote_bevy.sh --quality high kinematic_workshop.sdf -r

# Blender 5.0 (EEVEE interactive default, or --engine cycles for Cycles Metal GPU)
./scripts/run_with_remote_blender.sh shapes.sdf -r
./scripts/run_with_remote_blender.sh --engine cycles examples/gltf_showcase/scenes/damaged_helmet.sdf -r

# Reference Ogre2 external server
./scripts/run_with_remote_ogre2.sh shapes.sdf -r
```

#### Manual Renderer Launch (Optional)

Run the server in a separate terminal for live logs or fast iteration without restarting `gz sim`:

```bash
# Terminal 1
./build/gz_remote_filament_server --session default --endpoint tcp/127.0.0.1:17447 --verbose
# or: ./bevy_renderer/target/release/gz_bevy_renderer --protocol v2 --session default --endpoint tcp/127.0.0.1:17447 --verbose
# or: ./blender_renderer/gz_blender_renderer --protocol v2 --session default --endpoint tcp/127.0.0.1:17447 --engine eevee --verbose
# or: ./build/gz_remote_ogre2_server --session default --endpoint tcp/127.0.0.1:17447 --verbose

# Terminal 2
GZ_RENDERING_REMOTE_MANUAL=1 ./scripts/run_with_remote_filament.sh shapes.sdf -r
```

---

## Runtime `RemoteRenderSettings` Panel & Lighting

* **Docked GUI Controls:** Automatically docked in `run_with_embedded.sh`, `run_with_remote_*.sh`, and `run_scene.py` (opt out via `--no-settings-panel` or `GZ_RENDERING_REMOTE_NO_SETTINGS_PANEL=1`).
* **Live Controls:** Switch quality tiers (**Low / Medium / High / Ultra**), toggle **IBL**, **AO / SSAO**, **GI**, **Shadows**, **Bloom**, **AgX Tonemapping**, and **MSAA**, adjust **Exposure EV** and **IBL Intensity** sliders, monitor live render FPS / ms stats, or click **Reset Defaults**. Unsupported controls per backend stay cleanly disabled.
* **Default Studio IBL:** Worlds without `<sky>` or `--env-map` automatically receive a procedural studio IBL derived from SDF `<ambient>` so metallic PBR surfaces reflect realistic gradients instead of pure black. Override with `--env-map <path.hdr|none>`, `--ibl-intensity <lux>`, `--exposure-ev <ev100>`, or `--no-default-ibl`.

---

## Example Suites, Verification & Benchmarks

### 1. Robotics Render Comparison Suite (4 Multi-Asset Scenes)

Self-contained SDF 1.9 + glTF 2.0 scenes in [examples/robotics_render_comparison/README.md](examples/robotics_render_comparison/README.md):

| ID | Aliases | Scene |
|---|---|---|
| `01_warehouse_intralogistics` | `01`, `warehouse` | Warehouse hall + UR10 + Dingo + ThorLabs table + forklifts + boxes |
| `02_tabletop_kitchen_manipulation` | `02`, `kitchen` | UR10 + wood counter + glass refrigerator + cookware, bottles & fruit |
| `03_outdoor_urban_delivery` | `03`, `sponza`, `outdoor` | Sunlit Sponza courtyard + Dingo AMR + concrete barriers, hydrant & parcels |
| `04_industrial_workshop_inspection` | `04`, `workshop` | Dingo + UR10 workbench + steel drums, tool chest, vice, drill & brick bay |

```bash
# Intra-process embedded (recommended)
./examples/robotics_render_comparison/run_scene.py 01 embedded-filament
./examples/robotics_render_comparison/run_scene.py 03 embedded-bevy

# Out-of-process Wire Protocol v2
./examples/robotics_render_comparison/run_scene.py 01 remote-filament
./examples/robotics_render_comparison/run_scene.py 03 remote-bevy
./examples/robotics_render_comparison/run_scene.py 03 remote-blender
./examples/robotics_render_comparison/run_scene.py 01 remote-ogre2
```

### 2. glTF 2.0 PBR & Interior Showcase (6 Scenes)

Khronos glTF 2.0 PBR calibration assets plus the Blender 4.1 Splash interior gallery in [examples/gltf_showcase/README.md](examples/gltf_showcase/README.md):

```bash
./examples/gltf_showcase/run_scene.py helmet embedded-filament
./examples/gltf_showcase/run_scene.py chess embedded-bevy
./examples/gltf_showcase/run_scene.py splash remote-bevy
./examples/gltf_showcase/run_scene.py helmet remote-blender
```

### 3. Protocol v2 Conformance Smoke Test & Sensor Benchmarks

```bash
# Run 11-step Protocol v2 smoke test against any Wire v2 server (Filament, Bevy, or Ogre2)
./build/gz_remote_filament_server --session smoke --endpoint tcp/127.0.0.1:17490 &
./build/test_remote_ogre2_server --session smoke --endpoint tcp/127.0.0.1:17490 --require-external

# Head-to-head sensor & live-GUI benchmarks (In-Process Ogre2 vs Inter-Process vs Intra-Process Embedded)
./scripts/bench_remote_vs_inprocess_sensors.py --compare-4
./scripts/bench_remote_vs_inprocess_sensors.py --compare-embedded
```

---

## Optional: Web & Browser Simulation (`web/` & Wasm)

> This section is **completely optional** and not required for native desktop Gazebo workflows. Everything lives inside `src/gz-sim/external_renderer/web/` — no separate `gzweb` checkout is required.

Two browser modes are supported by the self-contained `gz-remote-web` npm package under `web/`:

| Component | Path | Purpose |
|---|---|---|
| `web/` | `src/gz-sim/external_renderer/web/` | Self-contained TypeScript/Rollup web client (`gz-remote-web`) for live native `ws_bridge` streaming (`demo/bevy_remote.html`) and 100% serverless in-browser simulation (`demo/serverless_gazebo.html`) |
| `ws_bridge/` | `src/gz-sim/external_renderer/ws_bridge/` | Native Rust Zenoh v2 ↔ binary WebSocket (`GZR2`) bridge + sandboxed HTTP `/assets` server + COOP/COEP static file host |
| `wasm_build/` | `src/gz-sim/external_renderer/wasm_build/` | Emscripten static build of `MuJoCo 3.11` + `gz-physics` + `sdformat` + `gz-rendering-remote` (`dist/gz_sim_worker.{js,wasm}`) |
| `filament_renderer/wasm/` | `src/gz-sim/external_renderer/filament_renderer/wasm/` | Emscripten WebGL2 Filament Wasm renderer (`wasm_dist/gz_filament_renderer.{js,wasm}`) |
| `bevy_renderer/` | `src/gz-sim/external_renderer/bevy_renderer/` | Rust `wasm32` Bevy 0.20 WebGPU Wasm renderer (`pkg/gz_bevy_renderer.{js,wasm}`) |

**Web Prerequisites:** Node.js 22+ / npm, Emscripten SDK (`emsdk`, auto-detected from `<ws>/scratch/emsdk`), and `wasm-pack` with `rustup target add wasm32-unknown-unknown` (for Bevy WebGPU Wasm).

### Build the Web / Wasm Artifacts

```bash
# From src/gz-sim/external_renderer:

# 1. Build Bevy 0.20 WebGPU Wasm package (-> bevy_renderer/pkg/)
./bevy_renderer/package_wasm.sh

# 2. Build Filament WebGL2 Wasm package (-> filament_renderer/wasm_dist/)
./filament_renderer/wasm/build_wasm.sh

# 3. Build serverless MuJoCo + Gazebo Wasm worker (-> wasm_build/dist/gz_sim_worker.{js,wasm})
(cd wasm_build && ./build.sh)
# Optional Node.js SAB + worker_threads smoke test:
(cd wasm_build && node tests/smoke_test.mjs)

# 4. Build ws_bridge (only needed for Mode 1 live native gz sim streaming)
cargo build --release --manifest-path ws_bridge/Cargo.toml

# 5. Install, build, and test the self-contained web package (-> web/dist/)
(cd web && npm install && npm run build && npm test)
```

### Run Mode 1 — Live Native `gz sim -s` Streamed to Chrome (`ws_bridge`)

```bash
# From src/gz-sim/external_renderer:
./scripts/run_with_remote_web.sh shapes.sdf -r
# Launches headless `gz sim -s -r` + `gz_remote_ws_bridge` serving `web/` on http://127.0.0.1:8080
# Open http://127.0.0.1:8080/demo/bevy_remote.html in Chrome/Edge (WebGPU enabled)
```

### Run Mode 2 — 100% Serverless In-Browser Gazebo (Zero Native Server)

Runs MuJoCo physics in a Web Worker connected via `SharedArrayBuffer` lock-free rings to Filament WebGL2 or Bevy WebGPU directly in the browser (automatically resolving sibling `../bevy_renderer/pkg`, `../filament_renderer/wasm_dist`, `../wasm_build/dist`, `../examples`, and `../warehouse_case_study/study`):

```bash
cd src/gz-sim/external_renderer/web
npm run serve:serverless
# Open http://127.0.0.1:8080/demo/serverless_gazebo.html
# (e.g. ?world=shapes, ?world=damaged_helmet, or ?world=mobile_robot)
```

To assemble a self-contained static site bundle locally (e.g. for static hosting):

```bash
cd src/gz-sim/external_renderer/web
npm run build:netlify
# Verify locally: node scripts/serve_serverless.mjs --site-dir netlify-site --no-resolve-api
```

---

## Directory Structure

```text
external_renderer/
├── pixi.toml                     # Cross-platform (osx-arm64 / linux-64) Pixi manifest with conda-forge Filament + Gazebo deps
├── CMakeLists.txt                # Builds native Filament (Pixi or static SDK), Ogre2 reference server, Blender bridge & legacy v1 plugins
├── ARCHITECTURE_EVALUATION.md    # Architecture design & benchmark evaluation notes
├── filament_renderer/            # Native C++20 Filament v2 server, embedded plugin, matc materials & optional WebGL2 Wasm build
├── bevy_renderer/                # Native Rust Bevy 0.20 v2 server, embedded cdylib & optional WebGPU Wasm build
├── blender_renderer/             # Blender 5.0 EEVEE / Cycles Metal GPU Wire v2 renderer (Python)
├── blender_bridge/               # Native C++/ObjC++ Zenoh + SHM ctypes bridge for Blender 5.0
├── remote_server/                # Cross-platform Reference Ogre2 Wire v2 server & 11-step conformance smoke test
├── scripts/
│   ├── run_with_embedded.sh      # Unified intra-process embedded Filament/Bevy launcher (local / external / headless)
│   ├── run_with_remote_*.sh      # Out-of-process Wire v2 launchers (filament, bevy, blender, ogre2, web)
│   ├── bench_remote_vs_inprocess_sensors.py  # 4-engine & intra-vs-inter-process sensor/GUI benchmark harness
│   └── run_with_{bevy,blender}.sh            # Legacy Protocol v1 launchers
├── examples/
│   ├── robotics_render_comparison/  # 4 multi-asset SDF + glTF robotics scenes & launchers
│   └── gltf_showcase/               # 6 Khronos glTF 2.0 + Blender 4.1 Splash showcase scenes
├── warehouse_case_study/         # Tuned warehouse assets, HDRI probe & models used by examples/benchmarks
├── web/                          # Optional self-contained browser UI & serverless Wasm npm package (`gz-remote-web`)
├── ws_bridge/                    # Optional Zenoh v2 <-> WebSocket bridge & asset server for `web/`
├── wasm_build/                   # Optional Emscripten static MuJoCo + Gazebo Wasm worker build
└── {common,config,gz_sim_plugin,gz_gui_plugin}/  # Shared legacy Protocol v1 compatibility layer
```
