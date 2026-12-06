#!/usr/bin/env python3
"""Launch any of the 6 glTF showcase scenes interactively in Gazebo GUI.

Usage:
  ./run_scene.py <scene> [engine] [--dry-run] [-- extra gz sim args...]

Examples:
  ./run_scene.py helmet remote-bevy       # DamagedHelmet in Bevy via gz-rendering-remote (Wire v2 + SHM)
  ./run_scene.py helmet remote-filament   # DamagedHelmet in Google Filament via gz-rendering-remote (Wire v2 + SHM)
  ./run_scene.py helmet embedded-filament # DamagedHelmet in intra-process embedded Filament (1-process Server+GUI)
  ./run_scene.py helmet embedded-bevy     # DamagedHelmet in intra-process embedded Bevy (1-process Server+GUI)
  ./run_scene.py splash remote-bevy       # Blender 4.1 Splash in Bevy via gz-rendering-remote (Wire v2 + SHM)
  ./run_scene.py helmet remote-ogre2      # DamagedHelmet in Ogre2 via gz-rendering-remote (Wire v2 + SHM)
  ./run_scene.py helmet remote-blender    # DamagedHelmet in Blender 5.0 via gz-rendering-remote (Wire v2 + SHM)
  ./run_scene.py helmet bevy              # DamagedHelmet in Bevy (legacy Protocol v1 ExternalRendererGui)
  ./run_scene.py chess bevy               # ABeautifulGame in Bevy
  ./run_scene.py toy_car ogre2            # ToyCar in Ogre2
  ./run_scene.py camera blender-gz        # AntiqueCamera in Gazebo via Blender Cycles (legacy v1)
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
REMOTE_OGRE2_BIN = EXT_DIR / "build" / "gz_remote_ogre2_server"
REMOTE_FILAMENT_BIN = EXT_DIR / "build" / "gz_remote_filament_server"
BLENDER_EXT_BIN = EXT_DIR / "blender_renderer" / "gz_blender_renderer"
GZ_RUBY = WS_ROOT / ".pixi" / "envs" / "default" / "bin" / "ruby"
GZ_BIN = WS_ROOT / "install" / "bin" / "gz"
DEFAULT_GUI_CFG = WS_ROOT / "install" / "share" / "gz" / "gz-sim" / "gui" / "gui.config"
BEVY_GUI_CFG = EXT_DIR / "config" / "bevy_gui.config"
BEVY_SERVER_CFG = EXT_DIR / "config" / "bevy_server.config"


def find_default_gui_cfg() -> Path:
    for cand in (
        DEFAULT_GUI_CFG,
        WS_ROOT / "src" / "gz-sim" / "src" / "gui" / "gui.config",
        WS_ROOT / "install" / "share" / "gz" / "gz-sim11" / "gui" / "gui.config",
    ):
        if cand.exists():
            return cand
    return DEFAULT_GUI_CFG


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


def normalize_engine(engine: str) -> str:
    aliases = {
        "bevy-remote": "remote-bevy",
        "bevy-v2": "remote-bevy",
        "filament-remote": "remote-filament",
        "filament-v2": "remote-filament",
        "filament-embedded": "embedded-filament",
        "inproc-filament": "embedded-filament",
        "bevy-embedded": "embedded-bevy",
        "inproc-bevy": "embedded-bevy",
        "ogre2-remote": "remote-ogre2",
        "ogre2-v2": "remote-ogre2",
        "blender-remote": "remote-blender",
        "blender-v2": "remote-blender",
    }
    return aliases.get(engine, engine)


def find_embedded_lib(backend: str) -> Path | None:
    ext = "dylib" if os.uname().sysname == "Darwin" else "so"
    if backend == "filament":
        cands = (
            WS_ROOT / "install" / "lib" / f"libgz_embedded_filament.{ext}",
            EXT_DIR / "build" / f"libgz_embedded_filament.{ext}",
        )
    else:
        cands = (
            EXT_DIR / "bevy_renderer" / "target" / "release" / f"libgz_bevy_renderer.{ext}",
            WS_ROOT / "install" / "lib" / f"libgz_bevy_renderer.{ext}",
        )
    for c in cands:
        if c.exists():
            return c
    return None


def strip_sensors_plugin(xml: str) -> str:
    return re.sub(
        r'\s*<plugin\s+filename="gz-sim-sensors-system"[\s\S]*?</plugin>',
        "",
        xml,
    )


def strip_gui_block(xml: str) -> str:
    return re.sub(r"\s*<gui\b[^>]*>[\s\S]*?</gui>", "", xml)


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


def prepare_remote(
    sc: dict, backend: str, tmp_dir: Path, port: int,
    include_settings_panel: bool = True,
) -> tuple[Path, Path, dict[str, str], list[str], list[str]]:
    sid = sc["id"]
    session = f"gltf_remote_{backend}_{sid}"
    endpoint = f"tcp/127.0.0.1:{port}"

    xml = strip_gui_block(Path(sc["sdf"]).read_text(encoding="utf-8"))
    xml = re.sub(
        r"<render_engine>[^<]+</render_engine>",
        "<render_engine>remote</render_engine>",
        xml,
    )
    sdf_out = tmp_dir / f"{sid}_remote_{backend}.sdf"
    sdf_out.write_text(xml, encoding="utf-8")

    hfov_val = float(sc["hfov"])
    hfov_deg = math.degrees(hfov_val) if hfov_val <= 3.2 else hfov_val
    gui_xml = find_default_gui_cfg().read_text(encoding="utf-8")
    gui_xml = gui_xml.replace("<width>1000</width>", "<width>1280</width>", 1)
    gui_xml = gui_xml.replace("<height>845</height>", "<height>780</height>", 1)
    gui_role = os.environ.get("GZ_RENDERING_REMOTE_ROLE", "auto")
    remote_tags = (
        "<engine>remote</engine>\n"
        f"  <remote_endpoint>{endpoint}</remote_endpoint>\n"
        f"  <remote_session>{session}</remote_session>\n"
        f"  <remote_role>{gui_role}</remote_role>\n"
        "  <frame_transport>shm</frame_transport>"
    )
    gui_xml = re.sub(r"<engine>[^<]*</engine>", remote_tags, gui_xml, count=1)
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
    if include_settings_panel and 'filename="RemoteRenderSettings"' not in gui_xml:
        settings_plugin = (
            '<!-- Remote render settings -->\n'
            '<plugin filename="RemoteRenderSettings" name="Remote Render Settings">\n'
            '  <gz-gui>\n'
            '    <title>Remote Render Settings</title>\n'
            '    <property type="bool" key="showTitleBar">true</property>\n'
            '    <property type="string" key="state">docked</property>\n'
            '  </gz-gui>\n'
            '</plugin>\n\n'
        )
        if '<plugin filename="ComponentInspector"' in gui_xml:
            gui_xml = gui_xml.replace(
                '<plugin filename="ComponentInspector"',
                settings_plugin + '<plugin filename="ComponentInspector"',
                1,
            )
        elif '<plugin filename="EntityTree"' in gui_xml:
            gui_xml = gui_xml.replace(
                '<plugin filename="EntityTree"',
                settings_plugin + '<plugin filename="EntityTree"',
                1,
            )
        else:
            gui_xml = gui_xml.rstrip() + "\n\n" + settings_plugin
    gui_out = tmp_dir / f"{sid}_remote_{backend}_gui.config"
    gui_out.write_text(gui_xml, encoding="utf-8")

    if backend == "bevy":
        server_cmd = [
            str(BEVY_BIN),
            "--protocol", "v2",
            "--session", session,
            "--endpoint", endpoint,
            "--preset", "ssao",
            "--gi", str(sc.get("bevy_gi", "on")),
            "--bloom", str(sc.get("bevy_bloom", "off")),
            "--exposure-ev", str(sc.get("bevy_exposure_ev", 9.7)),
        ]
        if sc.get("hdr"):
            server_cmd += ["--env-map", str(sc["hdr"])]
        if sc.get("bevy_env_intensity") is not None:
            server_cmd += ["--ibl-intensity", str(sc["bevy_env_intensity"])]
        if sc.get("bevy_tonemap_lut"):
            server_cmd += ["--tonemap-lut", str(sc["bevy_tonemap_lut"])]
    elif backend == "filament":
        server_cmd = [
            str(REMOTE_FILAMENT_BIN),
            "--session", session,
            "--endpoint", endpoint,
            "--exposure-ev", str(sc.get("bevy_exposure_ev", 9.7)),
        ]
        if sc.get("hdr"):
            server_cmd += ["--env-map", str(sc["hdr"])]
        if sc.get("bevy_env_intensity") is not None:
            server_cmd += ["--ibl-intensity", str(sc["bevy_env_intensity"])]
    elif backend == "blender":
        server_cmd = [
            str(BLENDER_EXT_BIN),
            "--protocol", "v2",
            "--session", session,
            "--endpoint", endpoint,
        ]
        if sc.get("hdr"):
            server_cmd += ["--env-map", str(sc["hdr"])]
        if sc.get("blender_hdr_strength") is not None:
            server_cmd += ["--ibl-intensity", str(sc["blender_hdr_strength"])]
    else:
        server_cmd = [
            str(REMOTE_OGRE2_BIN),
            "--session", session,
            "--endpoint", endpoint,
        ]

    # Do NOT export GZ_RENDERING_REMOTE_ROLE globally: gz-sim Sensors must
    # default to "authoritative", while MinimalScene gets <remote_role> via gui.config.
    env = {
        "GZ_RENDERING_REMOTE_SESSION": session,
        "GZ_RENDERING_REMOTE_ENDPOINT": endpoint,
        "GZ_RENDERING_REMOTE_TRANSPORT": "shm",
    }
    gz_args = ["sim", "-r", "--render-engine", "remote", "--gui-config", str(gui_out), str(sdf_out)]
    return sdf_out, gui_out, env, gz_args, server_cmd


def prepare_embedded(
    sc: dict,
    backend: str,
    tmp_dir: Path,
    port: int,
    gui_mode: str = "local",
    sensor_workers: int = 0,
    sensor_quality: str = "",
    quality: str = "",
    include_settings_panel: bool = True,
) -> tuple[Path, Path, dict[str, str], list[str], str | None]:
    sid = sc["id"]
    session = f"gltf_embedded_{backend}_{sid}"
    inproc_ep = f"inproc://{session}"
    ext_ep = f"tcp/127.0.0.1:{port}"
    gui_ep = ext_ep if gui_mode == "external" else inproc_ep

    xml = strip_gui_block(Path(sc["sdf"]).read_text(encoding="utf-8"))
    has_sensors_plugin = bool(re.search(r"<plugin\b[^>]*gz-sim-sensors-system[^>]*>", xml))
    if gui_mode == "external" and not has_sensors_plugin:
        raise SystemExit(
            f"Error: --gui-mode external requires gz-sim-sensors-system in {sc['id']}. "
            f"Use --gui-mode local for sensorless worlds."
        )
    use_dual_homed = gui_mode == "external" or (gui_mode == "local" and has_sensors_plugin)
    gui_ep = ext_ep if use_dual_homed else inproc_ep
    xml = re.sub(
        r"<render_engine>[^<]+</render_engine>",
        "<render_engine>remote</render_engine>",
        xml,
    )
    sdf_out = tmp_dir / f"{sid}_embedded_{backend}.sdf"
    sdf_out.write_text(xml, encoding="utf-8")

    hfov_val = float(sc["hfov"])
    hfov_deg = math.degrees(hfov_val) if hfov_val <= 3.2 else hfov_val
    gui_xml = find_default_gui_cfg().read_text(encoding="utf-8")
    gui_xml = gui_xml.replace("<width>1000</width>", "<width>1280</width>", 1)
    gui_xml = gui_xml.replace("<height>845</height>", "<height>780</height>", 1)
    gui_role = os.environ.get("GZ_RENDERING_REMOTE_ROLE", "auto")
    remote_tags = (
        "<engine>remote</engine>\n"
        f"  <remote_endpoint>{gui_ep}</remote_endpoint>\n"
        f"  <remote_session>{session}</remote_session>\n"
        f"  <remote_role>{gui_role}</remote_role>\n"
        "  <frame_transport>shm</frame_transport>"
    )
    gui_xml = re.sub(r"<engine>[^<]*</engine>", remote_tags, gui_xml, count=1)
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
    if include_settings_panel and 'filename="RemoteRenderSettings"' not in gui_xml:
        settings_plugin = (
            '<!-- Remote render settings -->\n'
            '<plugin filename="RemoteRenderSettings" name="Remote Render Settings">\n'
            '  <gz-gui>\n'
            '    <title>Remote Render Settings</title>\n'
            '    <property type="bool" key="showTitleBar">true</property>\n'
            '    <property type="string" key="state">docked</property>\n'
            '  </gz-gui>\n'
            '</plugin>\n\n'
        )
        if '<plugin filename="ComponentInspector"' in gui_xml:
            gui_xml = gui_xml.replace(
                '<plugin filename="ComponentInspector"',
                settings_plugin + '<plugin filename="ComponentInspector"',
                1,
            )
        elif '<plugin filename="EntityTree"' in gui_xml:
            gui_xml = gui_xml.replace(
                '<plugin filename="EntityTree"',
                settings_plugin + '<plugin filename="EntityTree"',
                1,
            )
        else:
            gui_xml = gui_xml.rstrip() + "\n\n" + settings_plugin
    gui_out = tmp_dir / f"{sid}_embedded_{backend}_gui.config"
    gui_out.write_text(gui_xml, encoding="utf-8")

    env: dict[str, str] = {
        "GZ_RENDERING_REMOTE_SESSION": session,
        "GZ_RENDERING_REMOTE_ENDPOINT": inproc_ep,
        "GZ_RENDERING_REMOTE_TRANSPORT": "shm",
        "GZ_RENDERING_EMBEDDED_BACKEND": backend,
        "GZ_RENDERING_EMBEDDED_SENSOR_WORKERS": str(sensor_workers),
        "GZ_RENDERING_EMBEDDED_EXPOSURE_EV": str(sc.get("bevy_exposure_ev", 9.7)),
    }
    lib_path = find_embedded_lib(backend)
    if lib_path is not None:
        env["GZ_RENDERING_EMBEDDED_BACKEND_LIB"] = str(lib_path)
    if quality:
        env["GZ_RENDERING_EMBEDDED_QUALITY"] = quality
    if sensor_quality:
        env["GZ_RENDERING_EMBEDDED_SENSOR_QUALITY"] = sensor_quality
    if use_dual_homed:
        env["GZ_RENDERING_EMBEDDED_EXTERNAL_ENDPOINT"] = ext_ep
    if sc.get("hdr"):
        env["GZ_RENDERING_EMBEDDED_ENV_MAP"] = str(sc["hdr"])
    if sc.get("bevy_env_intensity") is not None:
        env["GZ_RENDERING_EMBEDDED_IBL_INTENSITY"] = str(sc["bevy_env_intensity"])
    if backend == "bevy":
        gi_raw = str(sc.get("bevy_gi", "on")).strip().lower()
        env["GZ_RENDERING_EMBEDDED_GI"] = "1" if gi_raw in ("1", "true", "yes", "on") else "0"
        bloom_raw = str(sc.get("bevy_bloom", "off")).strip().lower()
        env["GZ_RENDERING_EMBEDDED_BLOOM"] = "1" if bloom_raw in ("1", "true", "yes", "on") else "0"
        if sc.get("bevy_tonemap_lut"):
            env["GZ_RENDERING_EMBEDDED_TONEMAP_LUT"] = str(sc["bevy_tonemap_lut"])

    if gui_mode == "none":
        gz_args = ["sim", "-s", "-r", "--render-engine", "remote", str(sdf_out)]
        return sdf_out, gui_out, env, gz_args, None
    if gui_mode == "external":
        gz_args = ["sim", "-s", "-r", "--render-engine", "remote", str(sdf_out)]
        return sdf_out, gui_out, env, gz_args, ext_ep
    gz_args = ["sim", "-r", "--render-engine", "remote", "--gui-config", str(gui_out), str(sdf_out)]
    return sdf_out, gui_out, env, gz_args, None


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
    gui_xml = find_default_gui_cfg().read_text(encoding="utf-8")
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
        choices=[
            "bevy",
            "remote-bevy", "bevy-remote", "bevy-v2",
            "remote-filament", "filament-remote", "filament-v2",
            "embedded-filament", "filament-embedded", "inproc-filament",
            "embedded-bevy", "bevy-embedded", "inproc-bevy",
            "remote-ogre2", "ogre2-remote", "ogre2-v2",
            "remote-blender", "blender-remote", "blender-v2",
            "ogre2", "blender-gz",
        ],
        help="Renderer engine (default: bevy; use remote-* for inter-process or embedded-filament/embedded-bevy for intra-process Wire v2)",
    )
    ap.add_argument("--port", type=int, default=17447, help="Zenoh endpoint port (default: 17447)")
    ap.add_argument("--quality", default="", help="Optional quality tier override for embedded-* (low|medium|high|ultra)")
    ap.add_argument("--sensor-workers", type=int, default=0, help="With embedded-*, spawn N in-process sensor workers (default: 0)")
    ap.add_argument("--sensor-quality", default="", help="With embedded-* + --sensor-workers, quality tier for sensor workers")
    ap.add_argument(
        "--gui-mode",
        choices=["local", "external", "none"],
        default="local",
        help="With embedded-*, choose single-process GUI ('local'), detachable gz sim -g ('external'), or headless ('none')",
    )
    ap.add_argument(
        "--no-settings-panel",
        action="store_true",
        help="With remote-*/embedded-*, omit the docked RemoteRenderSettings GUI plugin",
    )
    ap.add_argument("--dry-run", action="store_true", help="Print the shell command without running it")
    args, extra = ap.parse_known_args()

    engine = normalize_engine(args.engine)
    manifest = json.loads(SCENES_JSON.read_text(encoding="utf-8"))
    sc = resolve_scene_paths(resolve_scene(manifest, args.scene))

    if extra and extra[0] == "--":
        extra = extra[1:]

    with tempfile.TemporaryDirectory(prefix=f"gz_gltf_{sc['id']}_") as td:
        tmp_dir = Path(td)
        server_cmd: list[str] | None = None
        embedded_ext_gui: tuple[Path, str, str] | None = None
        include_settings = (
            not args.no_settings_panel
            and os.environ.get("GZ_RENDERING_REMOTE_NO_SETTINGS_PANEL", "0") != "1"
        )
        if engine == "bevy":
            _sdf, _gui, extra_env, gz_args = prepare_bevy(sc, tmp_dir, args.port)
        elif engine == "remote-bevy":
            _sdf, _gui, extra_env, gz_args, server_cmd = prepare_remote(
                sc, "bevy", tmp_dir, args.port, include_settings_panel=include_settings
            )
        elif engine == "remote-filament":
            _sdf, _gui, extra_env, gz_args, server_cmd = prepare_remote(
                sc, "filament", tmp_dir, args.port, include_settings_panel=include_settings
            )
        elif engine in ("embedded-filament", "embedded-bevy"):
            emb_backend = "filament" if engine == "embedded-filament" else "bevy"
            _sdf, _gui, extra_env, gz_args, ext_ep = prepare_embedded(
                sc,
                emb_backend,
                tmp_dir,
                args.port,
                gui_mode=args.gui_mode,
                sensor_workers=args.sensor_workers,
                sensor_quality=args.sensor_quality,
                quality=args.quality,
                include_settings_panel=include_settings,
            )
            if ext_ep is not None:
                embedded_ext_gui = (_gui, ext_ep, extra_env["GZ_RENDERING_REMOTE_SESSION"])
        elif engine == "remote-ogre2":
            _sdf, _gui, extra_env, gz_args, server_cmd = prepare_remote(
                sc, "ogre2", tmp_dir, args.port, include_settings_panel=include_settings
            )
        elif engine == "remote-blender":
            _sdf, _gui, extra_env, gz_args, server_cmd = prepare_remote(
                sc, "blender", tmp_dir, args.port, include_settings_panel=include_settings
            )
        elif engine == "blender-gz":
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

        if embedded_ext_gui is not None:
            gui_cfg_path, ext_ep, ext_sess = embedded_ext_gui
            gui_cmd_parts = [*gz_cmd, "sim", "-g", "--gui-config", str(gui_cfg_path)]
            lines += [
                'SERVER_PID=""',
                "cleanup() {",
                '  if [ -n "${SERVER_PID}" ] && kill -0 "${SERVER_PID}" 2>/dev/null; then',
                '    kill "${SERVER_PID}" 2>/dev/null || true',
                '    wait "${SERVER_PID}" 2>/dev/null || true',
                "  fi",
                "}",
                "trap cleanup EXIT INT TERM",
                " ".join(shlex.quote(p) for p in cmd_parts) + " &",
                "SERVER_PID=$!",
                "sleep 1.2",
                'if ! kill -0 "${SERVER_PID}" 2>/dev/null; then',
                '  echo "Error: embedded gz sim -s exited unexpectedly." >&2',
                "  exit 1",
                "fi",
                "(",
                "  unset GZ_RENDERING_EMBEDDED_BACKEND GZ_RENDERING_EMBEDDED_BACKEND_LIB GZ_RENDERING_EMBEDDED_SENSOR_WORKERS GZ_RENDERING_EMBEDDED_SENSOR_QUALITY GZ_RENDERING_EMBEDDED_EXTERNAL_ENDPOINT GZ_RENDERING_EMBEDDED_QUALITY",
                f"  export GZ_RENDERING_REMOTE_ENDPOINT={shlex.quote(ext_ep)}",
                f"  export GZ_RENDERING_REMOTE_SESSION={shlex.quote(ext_sess)}",
                '  export GZ_RENDERING_REMOTE_TRANSPORT="shm"',
                "  " + " ".join(shlex.quote(p) for p in gui_cmd_parts),
                ")",
            ]
        elif server_cmd is not None:
            extra_srv = shlex.split(os.environ.get("GZ_RENDERING_REMOTE_ARGS", ""))
            srv_str = " ".join(shlex.quote(p) for p in [*server_cmd, *extra_srv])
            lines += [
                'SERVER_PID=""',
                "cleanup() {",
                '  if [ -n "${SERVER_PID}" ] && kill -0 "${SERVER_PID}" 2>/dev/null; then',
                '    kill "${SERVER_PID}" 2>/dev/null || true',
                '    wait "${SERVER_PID}" 2>/dev/null || true',
                "  fi",
                "}",
                "trap cleanup EXIT INT TERM",
                'if [ "${GZ_RENDERING_REMOTE_MANUAL:-0}" != "1" ]; then',
                f"  if [ ! -x {shlex.quote(server_cmd[0])} ]; then",
                f'    echo "Error: renderer binary not found: {server_cmd[0]}" >&2',
                "    exit 1",
                "  fi",
                f"  {srv_str} &",
                "  SERVER_PID=$!",
                f"  sleep {'1.5' if engine == 'remote-blender' else '0.6'}",
                '  if ! kill -0 "${SERVER_PID}" 2>/dev/null; then',
                '    echo "Error: external renderer exited unexpectedly." >&2',
                "    exit 1",
                "  fi",
                "fi",
                " ".join(shlex.quote(p) for p in cmd_parts),
            ]
        else:
            lines.append("exec " + " ".join(shlex.quote(p) for p in cmd_parts))

        shell_script = "\n".join(lines)

        if args.dry_run:
            print(f"# Scene: {sc['id']} | Engine: {engine}")
            print(shell_script)
            return

        print(f"Launching {sc['id']} with {engine}...", flush=True)
        subprocess.run(["/bin/zsh", "-c", shell_script], check=False)


if __name__ == "__main__":
    main()
