# Robotics Render Comparison Examples

Four self-contained Gazebo SDF 1.9 + glTF 2.0 scenes with matching HDRIs and camera viewpoints for interactive viewing and multi-engine benchmarking across **Bevy 0.20**, **Blender 5.0**, **Ogre2**, and **Filament**.

## Scenes

| Scene ID | Aliases | Description |
|----------|---------|-------------|
| `01_warehouse_intralogistics` | `01`, `warehouse` | Multi-asset warehouse hall + UR10 + Dingo + ThorLabs table + forklifts + boxes |
| `02_tabletop_kitchen_manipulation` | `02`, `kitchen` | UR10 + wood counter + glass refrigerator + cookware, bottles & fruit |
| `03_outdoor_urban_delivery` | `03`, `sponza`, `outdoor` | Sunlit Sponza courtyard + Dingo AMR + concrete barriers, hydrant & parcels |
| `04_industrial_workshop_inspection` | `04`, `workshop` | Dingo + UR10 workbench + steel drums, tool chest, vice, drill & brick bay |

## Interactive Launch (`run_scene.py`)

```bash
# Bevy 0.20 (default)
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

You can also pass `--dry-run` to print the exact environment and launch command, or append extra `gz sim` flags after `--`.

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
