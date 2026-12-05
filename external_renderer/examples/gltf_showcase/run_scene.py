#!/usr/bin/env python3
"""Launch any of the 6 glTF showcase scenes interactively in Gazebo GUI.

Usage:
  ./run_scene.py <scene> [engine] [--dry-run] [-- extra gz sim args...]

Examples:
  ./run_scene.py helmet bevy         # DamagedHelmet in Bevy
  ./run_scene.py chess bevy          # ABeautifulGame in Bevy
  ./run_scene.py splash bevy         # Blender 4.1 Splash (Lynxsdesign) in Bevy
  ./run_scene.py toy_car ogre2       # ToyCar in Ogre2
  ./run_scene.py camera blender-gz   # AntiqueCamera in Gazebo via Blender Cycles
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shlex
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SCENES_JSON = ROOT / "scenes" / "scenes.json"
EXT_DIR = ROOT.parent.parent
WS_ROOT = Path(os.environ.get("GZ_WS_ROOT", str(EXT_DIR.parent.parent.parent)))
BEVY_BIN = EXT_DIR / "bevy_renderer" / "target" / "release" / "gz_bevy_renderer"
BLENDER_EXT_BIN = EXT_DIR / "blender_renderer" / "gz_blender_renderer"
GZ_RUBY = WS_ROOT / ".pixi" / "envs" / "default" / "bin" / "ruby"
GZ_BIN = WS_ROOT / "install" / "bin" / "gz"
DEFAULT_GUI_CFG = WS_ROOT / "install" / "share" / "gz" / "gz-sim" / "gui" / "gui.config"
BEVY_GUI_CFG = EXT_DIR / "config" / "bevy_gui.config"
BEVY_SERVER_CFG = EXT_DIR / "config" / "bevy_server.config"


def resolve_rel(p: str) -> str:
    path = Path(p)
    return str(path if path.is_absolute() else (ROOT / path).resolve())


def resolve_scene_paths(sc: dict) -> dict:
    sc = dict(sc)
    for k in ("sdf", "hdr", "bevy_tonemap_lut"):
        if sc.get(k):
            sc[k] = resolve_rel(str(sc[k]))
    return sc


def resolve_scene(manifest: list[dict], query: str) -> dict:
    q = query.strip().lower().replace("-", "_")
    aliases = {
        "1": "damaged_helmet",
        "helmet": "damaged_helmet",
        "damagedhelmet": "damaged_helmet",
        "2": "antique_camera",
        "camera": "antique_camera",
        "antiquecamera": "antique_camera",
        "3": "metal_rough_spheres",
        "spheres": "metal_rough_spheres",
        "metalroughspheres": "metal_rough_spheres",
        "4": "a_beautiful_game",
        "chess": "a_beautiful_game",
        "abeautifulgame": "a_beautiful_game",
        "5": "toy_car",
        "car": "toy_car",
        "toycar": "toy_car",
        "6": "blender_4_1_splash",
        "splash": "blender_4_1_splash",
        "lynxsdesign": "blender_4_1_splash",
        "blender41": "blender_4_1_splash",
    }
    target = aliases.get(q, q)
    for sc in manifest:
        if sc["id"].lower() == target or target in sc["id"].lower():
            return sc
    ids = ", ".join(s["id"] for s in manifest)
    raise SystemExit(f"Unknown scene '{query}'. Available: {ids}")


def strip_sensors_plugin(xml: str) -> str:
    return re.sub(
        r'\s*<plugin\s+filename="gz-sim-sensors-system"[\s\S]*?</plugin>',
        "",
        xml,
    )


def prepare_bevy(sc: dict, tmp_dir: Path, port: int) -> tuple[Path, Path, dict[str, str], list[str]]:
    sid = sc["id"]
    session = f"gltf_showcase_{sid}"
    endpoint = f"tcp/127.0.0.1:{port}"

    xml = strip_sensors_plugin(Path(sc["sdf"]).read_text(encoding="utf-8"))
    ext_plugin = f"""
    <plugin filename="gz-sim-external-renderer-system" name="gz::sim::systems::ExternalRendererSystem">
      <session>{session}</session>
      <endpoint>{endpoint}</endpoint>
      <camera_pose>{sc['camera_pose']}</camera_pose>
      <camera_hfov>{sc['hfov']}</camera_hfov>
      <environment_map>{sc['hdr']}</environment_map>
      <environment_intensity>{sc['bevy_env_intensity']}</environment_intensity>
    </plugin>"""
    xml = xml.replace(
        '<plugin filename="gz-sim-scene-broadcaster-system"',
        ext_plugin + '\n    <plugin filename="gz-sim-scene-broadcaster-system"',
        1,
    )
    sdf_out = tmp_dir / f"{sid}_bevy.sdf"
    sdf_out.write_text(xml, encoding="utf-8")

    gui_xml = BEVY_GUI_CFG.read_text(encoding="utf-8")
    gui_xml = gui_xml.replace(
        "<auto_spawn>true</auto_spawn>",
        (
            "<auto_spawn>true</auto_spawn>\n"
            f"  <session>{session}</session>\n"
            f"  <endpoint>{endpoint}</endpoint>\n"
            f"  <camera_pose>{sc['camera_pose']}</camera_pose>\n"
            f"  <horizontal_fov>{sc['hfov']}</horizontal_fov>"
        ),
        1,
    )
    gui_out = tmp_dir / f"{sid}_bevy_gui.config"
    gui_out.write_text(gui_xml, encoding="utf-8")

    extra_args = [
        "--preset", "ssao",
        "--gi", str(sc.get("bevy_gi", "on")),
        "--bloom", str(sc.get("bevy_bloom", "off")),
        "--exposure-ev", str(sc.get("bevy_exposure_ev", 9.7)),
    ]
    if sc.get("bevy_tonemap_lut"):
        extra_args += ["--tonemap-lut", str(sc["bevy_tonemap_lut"])]

    env = {
        "GZ_EXT_RENDER_SESSION": session,
        "GZ_EXT_RENDER_ENDPOINT": endpoint,
        "GZ_EXT_RENDER_BIN": str(BEVY_BIN),
        "GZ_EXT_RENDER_ARGS": " ".join(extra_args),
        "GZ_SIM_SYSTEM_PLUGIN_PATH": f"{EXT_DIR / 'build'}:${{GZ_SIM_SYSTEM_PLUGIN_PATH:-}}",
        "GZ_GUI_PLUGIN_PATH": f"{EXT_DIR / 'build'}:${{GZ_GUI_PLUGIN_PATH:-}}",
        "GZ_SIM_SERVER_CONFIG_PATH": str(BEVY_SERVER_CFG),
    }
    gz_args = ["sim", "-r", "--gui-config", str(gui_out), str(sdf_out)]
    return sdf_out, gui_out, env, gz_args


def prepare_blender_gz(sc: dict, tmp_dir: Path, port: int) -> tuple[Path, Path, dict[str, str], list[str]]:
    sid = sc["id"]
    session = f"gltf_showcase_blender_{sid}"
    endpoint = f"tcp/127.0.0.1:{port}"

    xml = strip_sensors_plugin(Path(sc["sdf"]).read_text(encoding="utf-8"))
    ext_plugin = f"""
    <plugin filename="gz-sim-external-renderer-system" name="gz::sim::systems::ExternalRendererSystem">
      <session>{session}</session>
      <endpoint>{endpoint}</endpoint>
      <camera_pose>{sc['camera_pose']}</camera_pose>
      <camera_hfov>{sc['hfov']}</camera_hfov>
      <environment_map>{sc['hdr']}</environment_map>
      <environment_intensity>{sc['blender_hdr_strength']}</environment_intensity>
    </plugin>"""
    xml = xml.replace(
        '<plugin filename="gz-sim-scene-broadcaster-system"',
        ext_plugin + '\n    <plugin filename="gz-sim-scene-broadcaster-system"',
        1,
    )
    sdf_out = tmp_dir / f"{sid}_blender.sdf"
    sdf_out.write_text(xml, encoding="utf-8")

    gui_xml = BEVY_GUI_CFG.read_text(encoding="utf-8")
    gui_xml = gui_xml.replace(
        "<auto_spawn>true</auto_spawn>",
        (
            "<auto_spawn>true</auto_spawn>\n"
            f"  <session>{session}</session>\n"
            f"  <endpoint>{endpoint}</endpoint>\n"
            f"  <camera_pose>{sc['camera_pose']}</camera_pose>\n"
            f"  <horizontal_fov>{sc['hfov']}</horizontal_fov>"
        ),
        1,
    )
    gui_out = tmp_dir / f"{sid}_blender_gui.config"
    gui_out.write_text(gui_xml, encoding="utf-8")

    env = {
        "GZ_EXT_RENDER_SESSION": session,
        "GZ_EXT_RENDER_ENDPOINT": endpoint,
        "GZ_EXT_RENDER_BIN": str(BLENDER_EXT_BIN),
        "GZ_EXT_RENDER_ARGS": "--engine cycles",
        "GZ_SIM_SYSTEM_PLUGIN_PATH": f"{EXT_DIR / 'build'}:${{GZ_SIM_SYSTEM_PLUGIN_PATH:-}}",
        "GZ_GUI_PLUGIN_PATH": f"{EXT_DIR / 'build'}:${{GZ_GUI_PLUGIN_PATH:-}}",
        "GZ_SIM_SERVER_CONFIG_PATH": str(BEVY_SERVER_CFG),
    }
    gz_args = ["sim", "-r", "--gui-config", str(gui_out), str(sdf_out)]
    return sdf_out, gui_out, env, gz_args


def prepare_ogre2(sc: dict, tmp_dir: Path) -> tuple[Path, Path, dict[str, str], list[str]]:
    sid = sc["id"]
    sdf_out = tmp_dir / f"{sid}_ogre2.sdf"
    sdf_out.write_text(Path(sc["sdf"]).read_text(encoding="utf-8"), encoding="utf-8")

    hfov_deg = math.degrees(float(sc["hfov"]))
    gui_xml = DEFAULT_GUI_CFG.read_text(encoding="utf-8")
    gui_xml = gui_xml.replace("<width>1000</width>", "<width>1280</width>", 1)
    gui_xml = gui_xml.replace("<height>845</height>", "<height>780</height>", 1)
    gui_xml = re.sub(
        r"<camera_pose>[^<]+</camera_pose>",
        (
            f"<camera_pose>{sc['camera_pose']}</camera_pose>\n"
            f"  <horizontal_fov>{hfov_deg:.2f}</horizontal_fov>\n"
            "  <camera_clip><near>0.05</near><far>200</far></camera_clip>"
        ),
        gui_xml,
        count=1,
    )
    gui_out = tmp_dir / f"{sid}_ogre2_gui.config"
    gui_out.write_text(gui_xml, encoding="utf-8")

    gz_args = ["sim", "-r", "--render-engine", "ogre2", "--gui-config", str(gui_out), str(sdf_out)]
    return sdf_out, gui_out, {}, gz_args


def main() -> None:
    ap = argparse.ArgumentParser(description="Launch a glTF showcase scene interactively.")
    ap.add_argument(
        "scene",
        help="Scene number, alias, or id (helmet, camera, spheres, chess, toy_car, splash)",
    )
    ap.add_argument(
        "engine",
        nargs="?",
        default="bevy",
        choices=["bevy", "ogre2", "blender-gz"],
        help="Renderer engine (default: bevy)",
    )
    ap.add_argument("--port", type=int, default=17447, help="Zenoh endpoint port (default: 17447)")
    ap.add_argument("--dry-run", action="store_true", help="Print the shell command without running it")
    args, extra = ap.parse_known_args()

    manifest = json.loads(SCENES_JSON.read_text(encoding="utf-8"))
    sc = resolve_scene_paths(resolve_scene(manifest, args.scene))

    if extra and extra[0] == "--":
        extra = extra[1:]

    with tempfile.TemporaryDirectory(prefix=f"gz_gltf_{sc['id']}_") as td:
        tmp_dir = Path(td)
        if args.engine == "bevy":
            _sdf, _gui, extra_env, gz_args = prepare_bevy(sc, tmp_dir, args.port)
        elif args.engine == "blender-gz":
            _sdf, _gui, extra_env, gz_args = prepare_blender_gz(sc, tmp_dir, args.port)
        else:
            _sdf, _gui, extra_env, gz_args = prepare_ogre2(sc, tmp_dir)

        pixi_bin = WS_ROOT / ".pixi" / "envs" / "default" / "bin"
        install_bin = WS_ROOT / "install" / "bin"
        lines = [
            f'export PATH="{pixi_bin}:{install_bin}:/opt/homebrew/bin:$HOME/.local/bin:$PATH"',
            "export GZ_IP=127.0.0.1",
            f"if [ -f {shlex.quote(str(WS_ROOT / 'install' / 'setup.sh'))} ]; then set +u; source {shlex.quote(str(WS_ROOT / 'install' / 'setup.sh'))}; set -u; fi",
            f'export GZ_SIM_RESOURCE_PATH="{ROOT}:${{GZ_SIM_RESOURCE_PATH:-}}"',
        ]
        for k, v in extra_env.items():
            if "${" in v:
                lines.append(f'export {k}="{v}"')
            else:
                lines.append(f"export {k}={shlex.quote(v)}")

        gz_cmd = [str(GZ_RUBY), str(GZ_BIN)] if GZ_RUBY.exists() and GZ_BIN.exists() else ["gz"]
        cmd_parts = [*gz_cmd, *gz_args, *extra]
        lines.append("exec " + " ".join(shlex.quote(p) for p in cmd_parts))
        shell_script = "\n".join(lines)

        if args.dry_run:
            print(f"# Scene: {sc['id']} | Engine: {args.engine}")
            print(shell_script)
            return

        print(f"Launching {sc['id']} with {args.engine}...", flush=True)
        subprocess.run(["/bin/zsh", "-c", shell_script], check=False)


if __name__ == "__main__":
    main()
