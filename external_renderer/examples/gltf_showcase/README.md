# glTF 2.0 Showcase Scenes

Six self-contained glTF 2.0 / PBR showcase worlds for Gazebo (`gz-sim`) with **`remote-filament`** / **`remote-bevy`** / **`remote-blender`** / **`remote-ogre2`** (`gz-rendering-remote` Wire Protocol v2), **Bevy 0.20** (legacy v1), **Blender 5.0** (`blender-gz`), and **Ogre2**.

## Scenes

| # | Scene ID | Aliases | Description | Asset Source |
|---|----------|---------|-------------|--------------|
| 1 | `damaged_helmet` | `1`, `helmet` | Sci-fi helmet testing metallic/roughness, emissive, normal, and AO maps | Khronos `glTF-Sample-Assets` (`DamagedHelmet`) |
| 2 | `antique_camera` | `2`, `camera` | Folding bellows camera on wooden tripod (leather, brass, glass, wood) | Khronos `glTF-Sample-Assets` (`AntiqueCamera`) |
| 3 | `metal_rough_spheres` | `3`, `spheres` | 11×11 metallic vs. roughness calibration sphere grid | Khronos `glTF-Sample-Assets` (`MetalRoughSpheres`) |
| 4 | `a_beautiful_game` | `4`, `chess` | Marble, brass, and glass chess set with transmission & specular detail | Khronos `glTF-Sample-Assets` (`ABeautifulGame`) |
| 5 | `toy_car` | `5`, `car` | Painted toy car on draped velvet cloth (clearcoat, transmission, sheen) | Khronos `glTF-Sample-Assets` (`ToyCar`) |
| 6 | `blender_4_1_splash` | `6`, `splash`, `lynxsdesign` | Blender 4.1 splash interior gallery scene exported to glTF (CC-BY 4.0) | Blender 4.1 Demo (`Lynxsdesign`) |

## Quick Start

From `src/gz-sim/external_renderer/examples/gltf_showcase` (or via relative path from `external_renderer/`):

```bash
# Launch via gz-rendering-remote Wire Protocol v2 (stock MinimalScene + Tier 1 SHM)
# Aliases: filament-remote, filament-v2 -> remote-filament; bevy-remote, bevy-v2 -> remote-bevy;
#          ogre2-remote, ogre2-v2 -> remote-ogre2; blender-remote, blender-v2 -> remote-blender
./run_scene.py helmet remote-filament
./run_scene.py chess remote-filament
./run_scene.py helmet remote-bevy
./run_scene.py chess remote-bevy
./run_scene.py splash remote-bevy
./run_scene.py helmet remote-blender
./run_scene.py helmet remote-ogre2

# Launch any scene in legacy Protocol v1 Bevy 0.20 (default)
./run_scene.py helmet
./run_scene.py camera
./run_scene.py spheres
./run_scene.py chess
./run_scene.py toy_car
./run_scene.py splash

# Launch in Blender 5.0 Cycles (interactive Gazebo GUI)
./run_scene.py chess blender-gz
./run_scene.py splash blender-gz

# Launch in stock Gazebo Ogre2
./run_scene.py helmet ogre2

# Print the exact launch command without executing
./run_scene.py splash remote-bevy --dry-run
```

You can also run any of the SDF worlds directly with `scripts/run_with_remote_filament.sh`, `scripts/run_with_remote_bevy.sh`, `scripts/run_with_remote_blender.sh`, `scripts/run_with_remote_ogre2.sh`, `scripts/run_with_bevy.sh`, or `scripts/run_with_blender.sh` from `src/gz-sim/external_renderer`:

```bash
# Wire Protocol v2 (gz-rendering-remote + Tier 1 SHM)
./scripts/run_with_remote_filament.sh examples/gltf_showcase/scenes/a_beautiful_game.sdf -r
./scripts/run_with_remote_bevy.sh examples/gltf_showcase/scenes/a_beautiful_game.sdf -r
./scripts/run_with_remote_bevy.sh examples/gltf_showcase/scenes/blender_4_1_splash.sdf -r
./scripts/run_with_remote_blender.sh --engine cycles examples/gltf_showcase/scenes/damaged_helmet.sdf -r
./scripts/run_with_remote_ogre2.sh examples/gltf_showcase/scenes/damaged_helmet.sdf -r

# Legacy Protocol v1 (ExternalRendererGui)
./scripts/run_with_bevy.sh examples/gltf_showcase/scenes/a_beautiful_game.sdf -r
./scripts/run_with_blender.sh --engine cycles examples/gltf_showcase/scenes/damaged_helmet.sdf -r
```

## Notes

- All SDFs use portable relative `assets/...` URIs resolved via `GZ_SIM_RESOURCE_PATH`.
- For `remote-filament` / `remote-bevy` / `remote-blender` / `remote-ogre2`, you can pass extra server flags via `GZ_RENDERING_REMOTE_ARGS="..."` (e.g. `GZ_RENDERING_REMOTE_ARGS="--quality ultra --verbose"` or `GZ_RENDERING_REMOTE_ARGS="--engine cycles"`), override the port with `--port <N>`, or run the server manually with `GZ_RENDERING_REMOTE_MANUAL=1`.
- `blender_4_1_splash.glb` was exported from the official `blender-4.1-splash.blend` demo file with subdivision levels capped, ultra-dense furniture/plant meshes decimated while preserving instancing, and textures capped at 1024px JPEG so the scene loads quickly and stays compact in git (~44 MB).
