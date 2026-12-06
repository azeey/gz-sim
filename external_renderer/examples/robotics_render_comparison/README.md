# Robotics Render Comparison Examples

Four self-contained Gazebo SDF 1.9 + glTF 2.0 scenes with matching HDRIs and camera viewpoints for interactive viewing and multi-engine benchmarking across **`remote-filament`** / **`remote-bevy`** / **`remote-blender`** / **`remote-ogre2`** (`gz-rendering-remote` Wire Protocol v2), **Bevy 0.20** (legacy v1), **Blender 5.0**, **Ogre2**, and in-process **Filament**.

## Scenes

| Scene ID | Aliases | Description |
|----------|---------|-------------|
| `01_warehouse_intralogistics` | `01`, `warehouse` | Multi-asset warehouse hall + UR10 + Dingo + ThorLabs table + forklifts + boxes |
| `02_tabletop_kitchen_manipulation` | `02`, `kitchen` | UR10 + wood counter + glass refrigerator + cookware, bottles & fruit |
| `03_outdoor_urban_delivery` | `03`, `sponza`, `outdoor` | Sunlit Sponza courtyard + Dingo AMR + concrete barriers, hydrant & parcels |
| `04_industrial_workshop_inspection` | `04`, `workshop` | Dingo + UR10 workbench + steel drums, tool chest, vice, drill & brick bay |

## Interactive Launch (`run_scene.py`)

```bash
# Wire Protocol v2 via gz-rendering-remote (stock Gazebo MinimalScene + Tier 1 SHM)
# Aliases: filament-remote, filament-v2 -> remote-filament; bevy-remote, bevy-v2 -> remote-bevy;
#          ogre2-remote, ogre2-v2 -> remote-ogre2; blender-remote, blender-v2 -> remote-blender
./run_scene.py 01 remote-filament
./run_scene.py 03 remote-filament
./run_scene.py 01 remote-bevy
./run_scene.py 02 remote-bevy
./run_scene.py 03 remote-bevy
./run_scene.py 04 remote-bevy

# Blender 5.0 via gz-rendering-remote (Wire Protocol v2 + SHM; EEVEE default, or pass GZ_RENDERING_REMOTE_ARGS="--engine cycles")
./run_scene.py 03 remote-blender

# Reference Ogre2 external server via gz-rendering-remote (Wire Protocol v2 + SHM)
./run_scene.py 01 remote-ogre2
./run_scene.py 03 remote-ogre2

# Legacy Protocol v1 Bevy 0.20 (default)
./run_scene.py 01 bevy
./run_scene.py 02 bevy
./run_scene.py 03 bevy
./run_scene.py 04 bevy

# Blender 5.0 Cycles inside Gazebo GUI
./run_scene.py 03 blender-gz

# Blender 5.0 Cycles directly in Blender GUI
./run_scene.py 03 blender

# Native Ogre2 / Filament GUI (set GZ_OGRE_MAIN_PREFIX / GZ_FILAMENT_PREFIX if outside default worktree path)
./run_scene.py 01 ogre2
./run_scene.py 03 filament
```

Useful options and environment variables:
* `--dry-run`: Print the exact environment and launch command without executing.
* `--port <N>`: Override the Zenoh TCP endpoint port (default: `17447`).
* `-- <extra gz sim args>`: Forward additional arguments to `gz sim`.
* `GZ_RENDERING_REMOTE_ARGS="..."`: Pass extra flags to `gz_remote_filament_server`, `gz_bevy_renderer --protocol v2`, `gz_blender_renderer --protocol v2`, or `gz_remote_ogre2_server` (e.g. `GZ_RENDERING_REMOTE_ARGS="--quality ultra --verbose"` or `GZ_RENDERING_REMOTE_ARGS="--engine cycles"`).
* `GZ_RENDERING_REMOTE_MANUAL=1`: Skip auto-spawning the external renderer server so you can run it in a separate terminal.

## Headless Batch Rendering & Benchmarks

```bash
# Render all 4 scenes with Bevy (outputs to renders/bevy/)
python3 render_bevy.py

# Render all 4 scenes with headless Blender Cycles (outputs to renders/blender_cycles/)
/Applications/Blender.app/Contents/MacOS/Blender --background --python render_blender_cycles.py

# Render with Filament / Ogre2
python3 render_filament.py
python3 render_ogre2_main.py

# Benchmark FPS across engines and scenes
python3 benchmark_fps.py
```

## Regenerating Scenes or Tonemap LUT
* `generate_scenes.py` — regenerates `scenes/*.sdf` and `scenes/scenes.json`.
* `tonemap/make_blender_agx_lut.py` — regenerates `tonemap/blender_agx_for_bevy.cube` using Blender's AgX view transform.
