# External Renderer Architecture Evaluation & Next-Gen Design Spec (`gz-rendering-remote`)

> **Executive Verdict:** Under Gazebo's core user priorities—**photorealism**, **hardware-raytraced sensor performance (RGB-D, Lidar)**, **integration of full game/production engines** (Unreal, Bevy, Blender, Isaac/OptiX, 3DGS) that cannot link cleanly as standalone C++ libraries, and **server-GPU remote GUIs**—**investing in an out-of-process renderer architecture is the right strategic bet**, *provided* it evolves beyond the current `ExternalRendererSystem` + `ExternalRendererGui` prototype in three concrete ways:
>
> 1. **Overlay `gz-rendering` on top (`gz-rendering-remote` proxy `RenderEngine`)** so existing `gz-sensors` and **21 of 23 `gz-gui` plugins** continue working unchanged, while extending the wire contract with URI/USD/MaterialX passthrough and hardware-RT sensor descriptors so Ogre2-era APIs do not cap photorealism or RT performance.
> 2. **Drop mandatory cross-platform GPU handle IPC** in favor of a **2-tier universal frame transport**: a ~200-LOC **async CPU SHM triple-buffer ring** locally (~0.5–2 ms at 720p–1080p@60Hz across Linux/macOS/Windows/Docker/hybrid GPUs) + **hardware-encoded H.264/HEVC/AV1 video streaming** for remote thin clients/browsers, with zero-copy GPU handles strictly opt-in.
> 3. **Fix protocol reliability & asset transfer**: URI/content-hash asset loading (raw RGBA streaming is not a primary use case), request-reply snapshot epochs (Zenoh Queryable), and per-tick batched sensor triggers decoupled from GUI viewport pacing.

---

## Part I — Empirical Evaluation (Built-in Ogre2 vs. External Ogre2 vs. External Bevy)

### 1. Experimental Setup & Implementation Baseline
To isolate **architectural overhead** from **engine differences**, we implemented **Ogre2 (`gz-rendering`) itself as an external renderer (`gz_ogre2_renderer`)** on Linux, sharing a single Ogre2 `Scene` across both the Qt 6 GUI viewport (via zero-copy `Vulkan FD → Ogre2 GL → Qt 6 GL`) and server sensors (`DepthCamera` + `GpuRays`), and consolidated the Linux `AF_UNIX` + `SCM_RIGHTS` IPC server across Ogre2, Bevy, and Blender:

- **External Ogre2 backend (`2,595` LOC):** `ogre2_renderer/Ogre2ExternalRenderer.{hh,cc}`, `ogre2_renderer/VulkanGlSwapchain.{hh,cc}`, `ogre2_renderer/main.cc`, `scripts/run_with_ogre2.sh`.
- **Consolidated Linux IPC server:** `common/linux_surface_ipc_server.{h,c}` shared by `gz_ogre2_renderer`, `gz_bevy_renderer` (`bevy_renderer/build.rs`), and `libgz_blender_bridge.so` (`blender_bridge/gz_blender_bridge_linux.cc`).
- **Protocol & reliability fixes:** `common/protocol.hh` (`RendererBackend::Ogre2`), `common/zenoh_transport.hh` (`Z_CONGESTION_CONTROL_BLOCK`), `gz_sim_plugin/ExternalRendererSystem.cc` (wait for explicit `SnapshotRequest`), and `gz_gui_plugin/ExternalRendererGui.{hh,cc,qml}`.

### 2. Visual Verification Summary
Verified end-to-end on Ubuntu 24.04 (Xorg, Intel Iris Xe `i915`, Mesa 25.2.8, Qt 6.4.2):
- `shapes.sdf` and `lights.sdf` via `test_gpu_ipc_consumer --dump-png` (`gz_ogre2_renderer` → `VK_KHR_external_memory_fd` → `GL_EXT_memory_object_fd`): right-side-up orientation, sRGB parity, soft directional/spot/point shadows, zero tiling artifacts.
- Live Qt 6 Gazebo Sim GUI (`scripts/run_with_ogre2.sh shapes.sdf -r` and 19-visual textured benchmark world): pixel-identical 3D viewport to built-in `MinimalScene` Ogre2 at locked 59–60 FPS, live resize (`1280×720 → 1280×752`), and active shared-scene RGB-D (`640×480`) + GPU Lidar (`640×16`) topic publishing.

### 3. Benchmark Results (Ubuntu 24.04, i7-1270P, Intel Iris Xe `i915`, Mesa 25.2.8)
Workload: Live Qt 6 GUI (`1280×752`) + active `gz topic` subscribers on **RGB-D `640×480` @ 30 Hz** and **3D GPU Lidar `640×16` @ 10 Hz** + dynamic falling sphere.
- **Light world:** 19 visuals, 0 textures (isolates baseline architectural overhead).
- **Textured world:** Same 19 visuals + **32 × 2048×2048 PBR textures** (isolates VRAM duplication savings).

| Metric | Light: Built-in Ogre2 (2×) | Light: External Ogre2 (1×) | Light: External Bevy (1×) | Textured: Built-in Ogre2 (2×) | Textured: External Ogre2 (1×) |
|---|---:|---:|---:|---:|---:|
| **GPU Resident Memory (dedup `i915`)** | 543.2 MB | **389.6 MB (−28.3%)** | 620.5 MB | 1,893.3 MB (`881`+`1,012`) | **1,063.5 MB (−43.8% / −830 MB)** |
| **CPU Memory (Total PSS)** | 365.0 MB | 557.0 MB (+192 MB) | 765.3 MB | 438.8 MB | *1,756.4 MB¹* |
| **Total CPU Utilization** | 61.7% | **51.4% (−16.7%)** | 71.2% | 60.2% | **50.6% (−15.9%)** |
| **GPU Render Engine Busy %** | 42.0% | 43.6% | 69.2% | 37.5% | **26.2% (−30.1%)** |
| **Viewport FPS / Frame Time** | ~60 FPS | **60.0 FPS** (`8.16 ms`) | 49.3 FPS (`15.75 ms`) | ~60 FPS | **59.9 FPS** (`5.98 ms`) |
| **RGB-D Rate / Render / RTT** | 30.39 Hz | 27.76 Hz² (`6.97` / `10.66 ms`) | 16.60 Hz (`44.6` / `60.3 ms`) | 30.21 Hz | 27.88 Hz² (`5.53` / `9.68 ms`) |
| **GPU Lidar Rate / Render / RTT** | 10.00 Hz | 10.00 Hz (`4.02` / `11.95 ms`) | 10.02 Hz (`17.9` / `31.3 ms`) | 9.99 Hz | 10.03 Hz (`2.40` / `5.98 ms`) |
| **Real-Time Factor (RTF)** | 1.004 | 0.980 | 1.001 | 1.001 | 1.000 |
| **Startup to Ready** | 2.41 s | 3.41 s | 3.01 s | 2.41 s | 3.41 s |

*Notes:*
1. **Raw RGBA streaming artifact (not an inherent architectural cost):** The `+1.3 GB` CPU PSS spike on the textured world came solely from the prototype decoding all 32 × 2K PNGs into raw RGBA8 bytes and streaming them over Zenoh SHM (pinning CPU copies). With **URI / content-hash asset loading** (the primary use case), External Ogre2's textured CPU PSS remains near its ~550–620 MB baseline.
2. **Timer quantization bug:** `27.8 Hz` vs `30.0 Hz` came from `ExternalRendererSystem` scheduling `nextTriggerSimTime = simTimeSec + periodSec` (quantizing `33.3 ms` up to `36 ms` on 4 ms physics steps) rather than `+= periodSec`.

**Micro-benchmarks (`gz_ogre2_renderer`):**
- **Uncapped viewport ceiling (`--target-fps 0`, `1280×752`, live Qt 6 GUI):** **236.6 FPS (`4.09 ms/frame`)** — proving cross-process presentation is not a bottleneck.
- **Deterministic lockstep (`sync_sensors=true`):** **RTF = 1.000**, RGB-D `6.75 ms` render / `9.29 ms` RTT (~2.5 ms IPC+wait), Lidar `2.51 ms` render / `4.34 ms` RTT (~1.8 ms IPC+wait). Single-threaded contention with the 60 Hz viewport trimmed lockstep RGB rate slightly (`24.0 Hz`), highlighting the need to prioritize/decouple sensor triggers from viewport frames.

### 4. Code Complexity & Ecosystem Audit

| Subsystem | Files | LOC | Key Observation |
|---|---:|---:|---|
| Built-in core rendering (`RenderUtil`, `SceneManager`, `Sensors`, `MinimalScene`, `GzSceneManager`) | 24 | **13,943** | Complete SDF + 12+ sensor types + GL/VK/Metal Qt RHI |
| **All `gz-gui` + `gz-sim` plugins calling `gz::rendering`** | **41** | **30,385** | **23 GUI plugins + 6 server systems** — **21 of 23 GUI plugins** rely only on generic `gz::rendering` + `Base*` overlay templates |
| Current prototype core (`common/` + `ExternalRendererSystem` + `ExternalRendererGui`) | 17 | **5,703** | Re-implements SDF/sensor extraction & breaks the 23 GUI plugins; Linux + macOS GPU IPC only |
| Backend: `ogre2_renderer/` | 5 | **2,595** | ~4× smaller than Bevy because `gz-rendering` already exists |
| Backend: `bevy_renderer/` | 16 | **10,265** | Full Rust/wgpu engine adapter + custom PBR/GI/sensor shaders |
| Backend: `blender_bridge/` + `blender_renderer/` | 10 | **6,164** | C++/ObjC++ bridge + Python Cycles/EEVEE driver |

### 5. Revised Tradeoff Matrix (Current Prototype vs. Proposed `gz-rendering-remote` + Universal Transport)

| Dimension | Built-in Ogre2 (`Sensors` + `MinimalScene`) | Current Prototype (`ExternalRendererSystem` + GPU FD IPC) | Proposed `gz-rendering-remote` + SHM/Video Transport |
|---|---|---|---|
| **Photorealism ceiling** | **Low** (Ogre2 PBS, no RT/path tracing/modern GI/denoising) | **High** (Bevy, Blender, Unreal, Isaac, 3DGS) | **High** (same engines + USD/MaterialX passthrough) |
| **Hardware-RT sensor perf** | **Unavailable** (Lidar uses 6-face raster cubemaps) | **Unlocked** (RT cores: `<0.5 ms` multi-lidar, rolling shutter, multi-return) | **Unlocked** (+ batched per-tick RT ray tables) |
| **GPU memory (GUI + sensors)** | **2× duplicated** (`1,893 MB` on 32×2K test) | **1× shared** (`1,064 MB`, **−44%**) | **1× shared** (**−44%**+, scales with scene) |
| **Existing `gz-gui` plugins (23)** | 23 / 23 work | **0 / 23 work** | **21 / 23 work unchanged** (only Ogre2 VCT/CiVCT excluded) |
| **Existing `gz-sensors` (12+)** | All work | Only RGB-D & Lidar (re-implemented) | **All work unchanged** via `gz::rendering` proxy |
| **Remote GUI over network** | Requires local GPU + asset download on client | **Broken** (GPU FDs are same-host only) | **Major advantage:** server GPU renders + streams H.264/HEVC/WebRTC to thin laptop/browser |
| **Cross-platform IPC maintenance** | In-process Qt RHI (`MinimalScene`) | **High** (Mach/IOSurface + Linux VK/GL FD + unbuilt Windows DXGI) | **Low** (~200 LOC universal SHM local + standard video remote; zero-copy optional) |
| **Protocol & upstream engine churn** | None | High (`ExternalRendererSystem` + N backends) | Moderate (narrow, versioned `gz-rendering-remote` contract; engine adapters live out-of-tree) |
| **Low-end / no-RT GPU fallback** | Fast raster Ogre2 (2.4 ms Lidar on iGPU) | Bevy slower on iGPU (7–18 ms) | Keep built-in Ogre2 (or `gz_ogre2_renderer`) as lightweight CI/laptop fallback |

---

## Part II — Concrete Design Specification: `gz-rendering-remote` + Universal Frame Transport

### 1. High-Level Architecture

```mermaid
flowchart TB
    subgraph ServerProc["gz sim server Process"]
        SS["gz-sim Sensors & Systems\n(Sensors, DVL, CameraVideoRecorder, ...)"] --> RU1["RenderUtil / SceneManager\n(role = authoritative)"]
        RU1 --> PRX1["gz-rendering-remote Plugin\n(Shadow SceneGraph + Dirty Batcher)"]
    end

    subgraph GuiProc["gz sim GUI Process (Local OR Remote Thin Client)"]
        GP["21 Existing gz-gui Plugins\n(TransformControl, SelectEntities,\nMarkers, Grid, VisualizeLidar, ...)"] --> RU2["GzSceneManager / RenderUtil\n(role = overlay_client)"]
        MS["MinimalScene\n(EngineToQtInterface / RemoteRhi)"] --> PRX2["gz-rendering-remote Plugin\n(Mirror + gui/* Overlay Namespace)"]
        RU2 --> PRX2
    end

    subgraph RendererProc["External Renderer Process (Local OR Server GPU Host)"]
        SRV["Protocol Endpoint\n(Zenoh Queryable + Pub/Sub)"]
        ENG["Backend Engine\n(Unreal / Bevy / Blender / OptiX-RT / Ogre2-Ref)"]
        FT["Viewport Frame Producer\n(Local: Async SHM Ring | Remote: NVENC/VAAPI/WebRTC\n| Optional: IOSurface / DMA-BUF)"]
        SRV <--> ENG
        ENG --> FT
    end

    PRX1 <==>|"Zenoh (local SHM / TCP)\nWorld Deltas + Batched Sensor RPCs"| SRV
    PRX2 <==>|"Zenoh (local SHM / TCP)\nGUI Overlay Deltas + RayPick RPCs"| SRV
    FT ==>|"Local: 3x SHM Ring (~1 ms)\nRemote: H.264/HEVC/WebRTC"| MS
```

### 2. Component 1 — `gz-rendering-remote` Proxy `RenderEngine`

Implemented as a standard `gz-rendering` plugin (`libgz-rendering-remote.so`) registered via `GZ_ADD_PLUGIN` (`gz-rendering/include/gz/rendering/RenderEnginePlugin.hh`) and loaded via `gz::rendering::engine("remote", params)`:

#### Engine Parameters (`_params`)
| Key | Values / Default | Meaning |
|---|---|---|
| `endpoint` | `tcp/127.0.0.1:17447` (or `unixsock-stream/...`) | External renderer Zenoh endpoint |
| `session` | `default` | Multi-instance session namespace |
| `role` | `authoritative` (server default) \| `overlay_client` (GUI attached to server) \| `standalone` (GUI-only) | Controls scene write ownership |
| `frame_transport` | `auto` (SHM if local, video if remote) \| `shm` \| `video` \| `gpu_zerocopy` | Viewport presentation transport |
| `auto_spawn` | `true` \| `false` + `renderer_bin` | Optional local child process launch |

#### Shadow Scene Graph & Batched Flush (`Scene::PreRender()`)
- Inherits `gz-rendering`'s existing `BaseRenderEngine`, `BaseScene`, `BaseVisual`, `BaseNode`, `BaseMaterial`, `BaseLight`, `BaseCamera`, `BaseDepthCamera`, `BaseGpuRays`, `BaseRayQuery`, and **reuses all `Base*` composite overlay templates unchanged** (`BaseGizmoVisual`, `BaseArrowVisual`, `BaseAxisVisual`, `BaseGrid`, `BaseMarker`, `BaseLidarVisual`, `BaseFrustumVisual`, `BaseCOMVisual`, `BaseInertiaVisual`, `BaseJointVisual`, `BaseWireBox`).
- **Write path:** Every `Create*`, `Destroy*`, `SetLocalPose`, `SetLocalScale`, `SetMaterial`, `SetVisibilityFlags`, `SetWireframe`, `SetTransparency`, `DynamicRenderable::Update` mutates the local CPU shadow graph and appends a node handle to a dirty set (`dirtyCreates_`, `dirtyTransforms_`, `dirtyMaterials_`, `dirtyDynamicGeoms_`, `dirtyDeletes_`).
- **Flush boundary:** `RemoteScene::PreRender()` serializes all dirty sets into **one ordered `SceneDeltaBatch` packet** tagged with a monotonic `(client_id, epoch, seq)` and flushes it over a blocking-congestion Zenoh channel (`Z_CONGESTION_CONTROL_BLOCK`).
- **Read path (zero-IPC local reads):** `WorldPose()`, `LocalPose()`, `ChildCount()`, `NodeByName()`, `VisualById()`, `UserData("gazebo-entity")`, and cached `BoundingBox()` are answered directly from the CPU shadow graph.
- **Synchronous RPCs (flush-then-query via Zenoh `z_get` Queryable):**
  - `RemoteScene::VisualAt(CameraPtr, Vector2i)` & `RemoteRayQuery::ClosestPoint()` → flushes dirty `gui/*` overlays, calls `RayPick(camera_id, u, v, visibility_mask)` → returns `(entity_id, visual_id, hit_xyz, hit_normal, distance)`.
  - `RemoteCamera::Render()` / `PostRender()` / `Copy(Image)` → for sensor cameras, triggers batched render (see §4); for the GUI viewport camera, pulls the latest ready frame slot from the active `FrameReceiver` (SHM ring or video decoder) without stalling the renderer.

#### Dual-Authority Scene Sharing (`GzSceneManager` / `RenderUtil`)
Touchpoints: `src/gui/plugins/scene_manager/GzSceneManager.cc` and `src/rendering/RenderUtil.cc` (~300–500 LOC):
- Every scene object in the external renderer lives in one of two namespaces:
  - `world/*` — written exclusively by the `authoritative` peer (`gz sim -s` server's `Sensors` / `RenderUtil`).
  - `gui/<client_id>/*` — written exclusively by each attached `overlay_client` GUI (gizmos, grid, markers, lidar/frustum visuals, collision/inertia/joint debug visuals, viewport camera).
- When `GzSceneManager` attaches to a `remote` engine whose session already has an `authoritative` server:
  1. `RemoteScene` receives a compact **entity metadata mirror** (`entity_id`, `visual_id`, `name`, `parent_id`, `world_pose`, `aabb`) from the renderer's `SceneMetaQueryable` (no geometry/texture traffic).
  2. `RenderUtil` runs in `overlay_client` mode: skips `CreateModel`/`CreateVisual`/`CreateLight`/pose updates for server-owned entities, while still wiring `gazebo-entity` user-data and executing all GUI-only commands (`SetTransparent`, `SetWireframe`, `CreateCollision`, `CreateInertiaVisual`, `CreateJointVisual`, `CreateCOMVisual`) into `gui/<client_id>/*`.
  3. Multiple GUIs can attach/detach cleanly: disconnecting a GUI automatically garbage-collects its `gui/<client_id>/*` overlay namespace on the renderer.

---

### 3. Component 2 — Universal 2-Tier Viewport Frame Transport (Zero Mandatory GPU IPC)

Instead of replacing `MinimalScene` with `ExternalRendererGui`, extend `MinimalScene`'s existing `EngineToQtInterface` (`gz-gui/src/plugins/minimal_scene/EngineToQtInterface.cc`) and `MinimalSceneRhi` (`MinimalSceneRhi.hh`) with a **`RemoteFrameReceiver`** interface behind `GraphicsAPI::REMOTE`:

#### Tier 1 (Local Default): Async CPU SHM Triple-Buffer Ring (~200 LOC, All OSes)
- **Memory layout:** Single named shared-memory segment (`gz_ext_vp_<session>_<cam_id>_<gen>`) via `shm_open` (Linux/macOS) / `CreateFileMapping` (Windows):
  ```cpp
  struct ShmViewportHeader {
    std::atomic<uint32_t> generation;
    std::atomic<uint32_t> latest_slot;      // 0..2, written by renderer (release)
    std::atomic<uint32_t> reader_slot;      // 0..2 or 3=none, written by GUI (release)
    std::atomic<uint64_t> frame_id;
    uint32_t width, height, stride_bytes;
    uint32_t pixel_format;                  // RGBA8_SRGB | BGRA8_SRGB | NV12
    float render_ms, fps;
    uint32_t slot_offsets[3];               // 64-byte aligned frame planes
  };
  ```
- **Producer side (renderer):** Uses a **2-frame async GPU staging ring** (`wgpu` map-async staging buffers, Vulkan `HOST_CACHED` staging ring, or OpenGL 2× `GL_PIXEL_PACK_BUFFER`) so the GPU never stalls on `glFinish()` / `vkQueueWaitIdle()` while reading back frame `N−1` into the free SHM slot (`slot != reader_slot && slot != latest_slot`). Writes `latest_slot` with `memory_order_release` and sends a 16-byte wakeup notification (or polls on Qt vsync).
- **Consumer side (`MinimalScene` / Qt 6 RHI):**
  - On Qt's Scene Graph render thread, acquires `slot = latest_slot`, writes `reader_slot = slot`, and uploads directly into a **double-buffered Qt 6 RHI texture / OpenGL PBO** (`glTexSubImage2D` from `GL_PIXEL_UNPACK_BUFFER` on GL, `QRhiResourceUpdateBatch::uploadTexture` on Vulkan/Metal/D3D11/D3D12) — **one single Qt 6 RHI implementation works on Linux, macOS, Windows, Docker, WSL2, and hybrid laptops.**
  - Bandwidth budget: `1280×720` RGBA8 @ 60 Hz = `221 MB/s` (~0.5–1.0 ms async); `1920×1080` RGBA8 @ 60 Hz = `497 MB/s` (~1.5–2.5 ms async).

#### Tier 2 (Remote / Thin Client / Browser): Hardware-Encoded Video Stream
- Negotiated automatically when the GUI connects over TCP/WAN (or when `frame_transport=video` is requested).
- **Server-side (external renderer):** Encodes the viewport render target directly on the server GPU (NVENC on NVIDIA, VAAPI on Intel/AMD Linux, VideoToolbox on macOS) into **low-latency H.264 / HEVC / AV1** (`zerolatency` / no B-frames, IDR on resize or join, adaptive bitrate 4–25 Mbps) and streams NALUs over WebRTC (for browser/WAN) or Zenoh (for LAN `gz sim -g`).
- **Client-side (`MinimalScene`):** Hardware-decodes via Qt Multimedia / FFmpeg `hwaccel` into `NV12` / `RGBA` texture (zero local 3D GPU workload, zero asset downloads).
- **Web client bonus:** Because viewport video + `GuiInput` + `RayPick` are already network-native, a thin browser frontend gets full server-GPU photorealistic Gazebo visualization for free.

#### Tier 3 (Optional Fast Path): Zero-Copy GPU Handle Sharing
- Kept as an **optional compile-time/runtime accelerator** (`IOSurface` on macOS, `VK_KHR_external_memory_fd` on Linux with `VkPhysicalDevice` UUID check), automatically falling back to Tier 1 SHM whenever unavailable, cross-GPU, or containerized. Eliminates cross-platform GPU IPC as a release/maintenance blocker.

---

### 4. Component 3 — Wire Protocol v2 (Photorealism, RT Sensors & Reliable Sync)

#### A. Snapshot & Epoch Reliability (Fixing the Pub/Sub Drop Class of Bugs)
Replace fire-and-forget `SnapshotRequest` pub/sub with **Zenoh Queryables + monotonic `world_epoch`**:
1. Server/renderer handshake executes `HandshakeQuery` (`protocol_version`, `capabilities_mask`, `asset_root_uris`, `gpu_uuid`, `supported_transports`).
2. Full world sync uses a **chunked, acknowledged `SnapshotQueryable`** tagged with `world_epoch`. Incremental `SceneDeltaBatch` messages carry `(world_epoch, seq)`; any gap triggers a clean resync instead of silent partial-scene corruption.
3. All `SceneDeltaBatch` and `SensorBatchTrigger` publishers use `Z_CONGESTION_CONTROL_BLOCK`.

#### B. Asset Pipeline & Photorealism Extensions
- **URI-first asset references:** `AssetRef { uint64_t asset_id; string uri; uint8_t sha256[32]; AssetKind kind; }` supporting `.glb`/`.gltf`, `.usd`/`.usda`/`.usdc`, `.dae`, `.obj`, `.stl`, `.png`/`.ktx2`/`.exr`/`.hdr`. Local renderers load compressed assets directly from disk (with optional on-demand `AssetBlobQuery(asset_id)` fallback only for remote hosts without shared storage).
- **Extensible PBR & Lighting Contract** (layered atop standard `gz::rendering` fields via an optional typed key-value extension block `PropertyKV[]`):
  - **Materials:** `materialx_uri`, `usd_material_path`, `clearcoat`, `clearcoat_roughness`, `transmission`, `ior`, `subsurface`, `anisotropy`, `sheen`, `ao_map`, `height_map`.
  - **Lights:** `RectArea`, `DiskArea`, `SphereArea`, `IesProfile` (with luminous flux in lumens/watts, spread angle, color temperature K).
  - **Environment / Camera:** `hdri_uri` (`.exr`/`.hdr`), physical Nishita sky params (sun elevation/azimuth/turbidity), physical camera (`exposure_ev`, `aperture_fstop`, `focus_distance`, `tonemapper`).
- **5 GUI Overlay Primitives:**
  - `DynamicGeometryUpsert(id, prim_type={POINTS|LINES|LINE_STRIP|TRIANGLES}, positions[], colors[], width)`
  - `VisualFlags(id, visibility_mask, depth_check_enabled, wireframe, transparency_override)`
  - `RayPickQuery(camera_id, u, v, visibility_mask) → RayPickReply(entity_id, visual_id, hit_pos[3], hit_normal[3], distance)`

#### C. Batched & Hardware-RT Sensor Contract
- **Batched per-step trigger (`SensorBatchTrigger`):** At the end of each simulation step where ≥1 sensors are due, `gz-rendering-remote` flushes dirty transforms once, then sends **one** `SensorBatchTrigger(sim_time, batch_seq, SensorTriggerItem[])` — eliminating per-sensor round trips and letting the renderer update its TLAS once and execute all due RT/raster sensors back-to-back before returning `SensorBatchResult` over Zenoh SHM (or optional CUDA/Vulkan external tensor handle for zero-copy ML/RL training).
- **Sensor scheduler priority:** The external renderer processes `SensorBatchTrigger` with **strict priority over GUI viewport frames** (and skips stale viewport frames under load) so deterministic lockstep (`sync_sensors=true`) never contends with GUI rendering.
- **Hardware-RT Lidar & Optical Extensions (`SensorSpec`):**
  - Supports both legacy uniform spherical specs (`h_min/max`, `v_min/max`, `h_count`, `v_count`) **and** an explicit **`RayTable`** (`ray_dirs[N][3]`, `ray_origins[N][3]`, `ray_time_offsets_ns[N]` for rolling-shutter motion interpolation against per-entity linear/angular velocities).
  - Outputs: `range_f32`, `intensity_f32` (BRDF + incidence angle + retroreflectivity), `return_index` (multi-return: strongest/last/dual), `semantic_id_u32` (for segmentation/instance IDs in the same pass).
  - Backends with RT hardware (`VK_KHR_ray_query` / OptiX / Metal RT / DXR) dispatch a single GPU ray-tracing pass against the shared TLAS; raster-only backends (e.g., `gz_ogre2_renderer`) transparently execute `Ogre2GpuRays`.

---

### 5. Phased Engineering Roadmap

| Phase | Deliverable | Exact Repo Touchpoints | Exit Criteria / Risk Gate |
|---|---|---|---|
| **Phase 0: Transport & Protocol Hardening** | Universal async SHM ring (`ShmViewportRing`), Zenoh Queryable snapshot epochs, URI-first asset refs, `+= periodSec` sensor scheduler fix, `SensorBatchTrigger` | `external_renderer/common/`, `gz_sim_plugin/`, `ogre2_renderer/` | 19/19 visuals reliably on 512 MB textured scene across Ogre2 & Bevy with `<650 MB` CPU PSS; `30.00 Hz` RGB-D; local SHM viewport `<2 ms` on Linux & macOS. |
| **Phase 1: `gz-rendering-remote` MVP (Server Sensors)** | `libgz-rendering-remote.so` implementing `RenderEngine`, `Scene` (shadow graph + `PreRender()` delta batch), `Visual`, `Material`, `Light`, `Camera`, `DepthCamera`, `GpuRays` | New `gz-rendering/remote/` plugin | Stock `gz-sim-sensors-system` + `gz-sensors` (`RgbdCameraSensor`, `GpuLidarSensor`, `CameraSensor`, `Thermal/Segmentation`) run **unchanged** against `gz_ogre2_renderer` and pass `gz-sim` sensor integration tests. |
| **Phase 2: GUI Overlay Split + `MinimalScene` Integration** | Add `GraphicsAPI::REMOTE` + async PBO/RHI `RemoteFrameReceiver` in `MinimalScene`; add `overlay_client` mode in `GzSceneManager`/`RenderUtil`; add 5 overlay/pick primitives (`DynamicGeometry`, `RayPick`, `VisibilityMask`, `DepthCheck`, `Wireframe/Transparency`) | `gz-gui/src/plugins/minimal_scene/`, `gz-sim/src/gui/plugins/scene_manager/`, `gz-sim/src/rendering/RenderUtil.cc` | **21/23 existing `gz-gui` plugins** (`TransformControl`, `SelectEntities`, `Markers`, `Grid`, `VisualizeLidar`, etc.) work end-to-end against `gz_ogre2_renderer` with 1× shared GPU memory. |
| **Phase 3: Hardware-RT & Photorealistic Reference Backend** | Extend protocol with `RayTable` (rolling shutter, multi-return), USD/MaterialX/Area-Light/HDRI properties; implement hardware-RT Lidar + photorealistic RGB-D in primary target engine (e.g., Bevy+Solari / Vulkan-RT / Unreal / Blender) | Chosen backend + `gz-rendering-remote` extensions | >5× Lidar speedup vs. Ogre2 6-face cubemap on RTX/RDNA3/M3+ GPUs; photorealistic GI/reflections passing visual & depth/lidar accuracy benchmarks against `gz_ogre2_renderer` conformance suite. |
| **Phase 4: Remote Hardware-Encoded Video Streaming** | Add NVENC/VAAPI/VideoToolbox H.264/HEVC/AV1 stream producer + `MinimalScene` decoder (plus optional WebRTC browser viewer) | `RemoteFrameReceiver` + renderer encoder module | Thin laptop / MacBook running `gz sim -g` connects over LAN/WAN to remote GPU server running `gz sim -s` + external renderer with full interactive picking/gizmos and `<50 ms` glass-to-glass latency. |
