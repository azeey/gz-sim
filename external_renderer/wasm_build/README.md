# Gazebo Sim + MuJoCo Emscripten Wasm Worker (`wasm_build`)

100% serverless in-browser Gazebo simulation runtime compiled statically to `wasm32-emscripten` for Phase W3 of the Gazebo + Bevy 0.20 WebGPU Wasm architecture.

## Stack Compiled into `dist/gz_sim_worker.{js,wasm}`
- **Single-threaded Emscripten Web Worker** (no `-pthread` / nested sub-workers; runs inside a dedicated Web Worker with full `Atomics.wait()` access on external standalone JS `SharedArrayBuffer`s without `ALLOW_MEMORY_GROWTH` detachment risk).
- **Real Gazebo & MuJoCo C++ libraries (statically linked):**
  - `MuJoCo 3.11.0` (`libmujoco.a`, `ccd`, `lodepng`, `qhullstatic_r`, `tinyobjloader`, `tinyxml2`, `miniz`)
  - `gz-utils`, `gz-math` (+ Eigen3), `sdformat` (full SDF 1.0–1.12 DOM + embedded schemas + internal URDF), `gz-plugin` (core, zero `dlopen`)
  - `gz-physics` core + **`gz-physics-mujoco-plugin`** (`SDFFeatures`, `SimulationFeatures`, `LinkFeatures`, `FreeGroupFeatures`, `JointFeatures`, `KinematicsFeatures`, `WorldFeatures`, `ShapeFeatures`)
  - `gz-rendering/remote` (`RemoteProtocol.hh`, `SabControlRing.hh`, `RemoteTransport.hh`, `SensorBufferRing.hh`) using `BufferKind::SharedArrayBuffer = 5`
- **In-browser `MessagePort` `gz-transport` shim:** Routes `/world/<w>/stats`, `/world/<w>/wrench`, `/world/<w>/control`, `/world/<w>/set_pose`, `/world/<w>/dynamic_pose/info`, `/world/<w>/scene/info`, `/cmd_vel`, and RGB/Depth/3D Lidar sensor streams straight to `gzweb`'s `Transport.ts` / `ServerlessGazebo.ts`.

## Build
```bash
./build.sh
```
Outputs `dist/gz_sim_worker.js` (~97 KB) and `dist/gz_sim_worker.wasm` (~4.8 MB), gitignored under `dist/`.

## Automated Smoke Test (Node.js `worker_threads` + SAB Mock Bevy)
```bash
node tests/smoke_test.mjs
```
Proves MuJoCo physics gravity & RTF on `shapes.sdf`, `EntityWrench` moving dynamic rigid bodies, pause/step/reset, hot-loading `damaged_helmet.sdf`, DiffDrive `/cmd_vel` on `mobile_robot_sensors.sdf`, GZR2 `SceneDeltaBatch` + `SensorBatchTrigger` over `sab_control`, zero-copy Dekker-pinned RGB/Depth/3D Lidar readback from `sab_sensor_pool` (`BufferKind = 5`, 0 leaked pins), and browser `WorkerGlobalScope` bootstrap execution.

## Launch 100% Serverless Gazebo in Chrome
```bash
cd ~/ws/gazebo-web/gzweb
npm run serve:serverless
# Open http://127.0.0.1:8080/demo/serverless_gazebo.html?world=shapes
#   or http://127.0.0.1:8080/demo/serverless_gazebo.html?world=damaged_helmet
#   or http://127.0.0.1:8080/demo/serverless_gazebo.html?world=mobile_robot
```
