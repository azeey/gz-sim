#!/usr/bin/env python3
"""Launch any of the 4 robotics comparison scenes interactively in Gazebo GUI.

Usage:
  ./run_scene.py <scene> [engine] [--dry-run] [-- extra gz sim args...]

Examples:
  ./run_scene.py 03 remote-bevy       # Sponza in Bevy 0.20 via gz-rendering-remote (Wire v2 + SHM)
  ./run_scene.py 03 remote-filament   # Sponza in Google Filament via gz-rendering-remote (Wire v2 + SHM)
  ./run_scene.py 01 embedded-filament # Warehouse in intra-process embedded Filament (1-process Server+GUI)
  ./run_scene.py 03 embedded-bevy     # Sponza in intra-process embedded Bevy (1-process Server+GUI)
  ./run_scene.py 01 remote-ogre2      # Warehouse in Ogre2 via gz-rendering-remote (Wire v2 + SHM)
  ./run_scene.py 03 remote-blender    # Sponza in Blender 5.0 via gz-rendering-remote (Wire v2 + SHM)
  ./run_scene.py 03 bevy              # Sponza in Bevy 0.20 (legacy Protocol v1 ExternalRendererGui)
  ./run_scene.py sponza filament      # Sponza in in-process Filament (Ultra + AgX)
  ./run_scene.py 01 ogre2             # Warehouse in Ogre2 (in-process baseline)
  ./run_scene.py 03 blender           # Exact Cycles reference scene directly in Blender 5.0 GUI
  ./run_scene.py 03 blender-gz        # Sponza in Gazebo GUI via Blender external renderer (legacy v1 Cycles)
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
UPGRADED_MODELS = EXT_DIR / "warehouse_case_study" / "study" / "upgraded_models"
FIL_PREFIX = Path(os.environ.get("GZ_FILAMENT_PREFIX", str(WS_ROOT.parent / "rotary-worktrees" / "install_filament")))
OGRE_MAIN_PREFIX = Path(os.environ.get("GZ_OGRE_MAIN_PREFIX", str(WS_ROOT.parent / "rotary-worktrees" / "install_ogre_main")))
BEVY_BIN = EXT_DIR / "bevy_renderer" / "target" / "release" / "gz_bevy_renderer"
REMOTE_OGRE2_BIN = EXT_DIR / "build" / "gz_remote_ogre2_server"
REMOTE_FILAMENT_BIN = EXT_DIR / "build" / "gz_remote_filament_server"
BLENDER_EXT_BIN = EXT_DIR / "blender_renderer" / "gz_blender_renderer"
BLENDER_APP = Path(os.environ.get("GZ_BLENDER_BIN", "/Applications/Blender.app/Contents/MacOS/Blender"))
CYCLES_SCRIPT = ROOT / "render_blender_cycles.py"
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
    for k in ("sdf", "hdr", "filament_hdr", "bevy_tonemap_lut"):
        if sc.get(k):
            sc[k] = resolve_rel(str(sc[k]))
    return sc


def resolve_scene(manifest: list[dict], query: str) -> dict:
    q = query.strip().lower()
    aliases = {
        "1": "01_warehouse_intralogistics",
        "01": "01_warehouse_intralogistics",
        "warehouse": "01_warehouse_intralogistics",
        "2": "02_tabletop_kitchen_manipulation",
        "02": "02_tabletop_kitchen_manipulation",
        "kitchen": "02_tabletop_kitchen_manipulation",
        "3": "03_outdoor_urban_delivery",
        "03": "03_outdoor_urban_delivery",
        "sponza": "03_outdoor_urban_delivery",
        "outdoor": "03_outdoor_urban_delivery",
        "4": "04_industrial_workshop_inspection",
        "04": "04_industrial_workshop_inspection",
        "workshop": "04_industrial_workshop_inspection",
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


def strip_eval_camera(xml: str) -> str:
    return re.sub(
        r'\s*<model\s+name="eval_camera"[\s\S]*?</model>',
        "",
        xml,
    )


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
    session = f"interactive_{sid}"
    endpoint = f"tcp/127.0.0.1:{port}"

    xml = Path(sc["sdf"]).read_text(encoding="utf-8")
    xml = strip_eval_camera(strip_sensors_plugin(xml))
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
    if "sun_angle_deg" in sc:
        extra_args += ["--sun-angular-diameter", str(sc["sun_angle_deg"])]
    if "bevy_sun_shadow_samples" in sc:
        extra_args += ["--sun-shadow-samples", str(sc["bevy_sun_shadow_samples"])]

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
    session = f"remote_{backend}_{sid}"
    endpoint = f"tcp/127.0.0.1:{port}"

    xml = strip_gui_block(strip_eval_camera(Path(sc["sdf"]).read_text(encoding="utf-8")))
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
        if "sun_angle_deg" in sc:
            server_cmd += ["--sun-angular-diameter", str(sc["sun_angle_deg"])]
        if "bevy_sun_shadow_samples" in sc:
            server_cmd += ["--sun-shadow-samples", str(sc["bevy_sun_shadow_samples"])]
    elif backend == "filament":
        fil_hdr = sc.get("filament_hdr", sc.get("hdr"))
        if sc.get("remote_filament_ibl_lux") is not None:
            ibl_lux = float(sc["remote_filament_ibl_lux"])
        elif sc.get("bevy_env_intensity") is not None:
            # gz_remote_filament_server uses physical EV100=9.7 lux matching
            # bevy_env_intensity, capped at 900 lux for high-dynamic-range sky
            # HDRIs (e.g. autumn_field_puresky_2k.hdr sun spike on Sponza).
            raw_lux = float(sc["bevy_env_intensity"])
            ibl_lux = 900.0 if raw_lux > 1200.0 else raw_lux
        else:
            ibl_lux = 1000.0
        server_cmd = [
            str(REMOTE_FILAMENT_BIN),
            "--session", session,
            "--endpoint", endpoint,
            "--exposure-ev", str(sc.get("bevy_exposure_ev", 9.7)),
            "--ibl-intensity", str(round(ibl_lux, 1)),
        ]
        if fil_hdr:
            server_cmd += ["--env-map", str(fil_hdr)]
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
    session = f"embedded_{backend}_{sid}"
    inproc_ep = f"inproc://{session}"
    ext_ep = f"tcp/127.0.0.1:{port}"
    gui_ep = ext_ep if gui_mode == "external" else inproc_ep

    xml = strip_gui_block(strip_eval_camera(Path(sc["sdf"]).read_text(encoding="utf-8")))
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

    if backend == "filament":
        fil_hdr = sc.get("filament_hdr", sc.get("hdr"))
        if fil_hdr:
            env["GZ_RENDERING_EMBEDDED_ENV_MAP"] = str(fil_hdr)
        if sc.get("remote_filament_ibl_lux") is not None:
            ibl_lux = float(sc["remote_filament_ibl_lux"])
        elif sc.get("bevy_env_intensity") is not None:
            raw_lux = float(sc["bevy_env_intensity"])
            ibl_lux = 900.0 if raw_lux > 1200.0 else raw_lux
        else:
            ibl_lux = 1000.0
        env["GZ_RENDERING_EMBEDDED_IBL_INTENSITY"] = str(round(ibl_lux, 1))
    else:
        if sc.get("hdr"):
            env["GZ_RENDERING_EMBEDDED_ENV_MAP"] = str(sc["hdr"])
        if sc.get("bevy_env_intensity") is not None:
            env["GZ_RENDERING_EMBEDDED_IBL_INTENSITY"] = str(sc["bevy_env_intensity"])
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


def prepare_gz_native(sc: dict, engine: str, tmp_dir: Path) -> tuple[Path, Path, dict[str, str], list[str]]:
    sid = sc["id"]
    xml = strip_eval_camera(Path(sc["sdf"]).read_text(encoding="utf-8"))
    xml = re.sub(r"<render_engine>[^<]+</render_engine>", f"<render_engine>{engine}</render_engine>", xml)
    sdf_out = tmp_dir / f"{sid}_{engine}.sdf"
    sdf_out.write_text(xml, encoding="utf-8")

    hfov_deg = math.degrees(float(sc["hfov"]))
    gui_xml = find_default_gui_cfg().read_text(encoding="utf-8")
    gui_xml = gui_xml.replace("<width>1000</width>", "<width>1280</width>", 1)
    gui_xml = gui_xml.replace("<height>845</height>", "<height>780</height>", 1)
    gui_xml = gui_xml.replace("<engine>ogre2</engine>", f"<engine>{engine}</engine>", 1)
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
    gui_out = tmp_dir / f"{sid}_{engine}_gui.config"
    gui_out.write_text(gui_xml, encoding="utf-8")

    env: dict[str, str] = {}
    if engine == "filament":
        fil_hdr = sc.get("filament_hdr", sc["hdr"])
        env.update(
            {
                "GZ_RENDERING_INSTALL_PREFIX": str(FIL_PREFIX),
                "GZ_RENDERING_PLUGIN_PATH": str(FIL_PREFIX / "lib" / "gz-rendering" / "engine-plugins"),
                "GZ_RENDERING_RESOURCE_PATH": str(FIL_PREFIX / "share" / "gz" / "gz-rendering"),
                "GZ_RENDERING_FILAMENT_RESOURCE_PATH": str(FIL_PREFIX / "share" / "gz" / "gz-rendering" / "filament" / "media"),
                "DYLD_LIBRARY_PATH": f"{FIL_PREFIX / 'lib'}:${{DYLD_LIBRARY_PATH:-}}",
                "GZ_FILAMENT_QUALITY_PRESET": "ultra",
                "GZ_FILAMENT_TONEMAPPER": "agx",
                "GZ_FILAMENT_IBL_INTENSITY": str(sc["filament_ibl_intensity"]),
                "GZ_FILAMENT_EXPOSURE": str(sc.get("filament_exposure", 1.0)),
                "GZ_FILAMENT_SENSOR_TONEMAP": "1",
                "GZ_FILAMENT_SSR": "0",
                ("GZ_FILAMENT_SKY_HDR" if sc["has_sky"] else "GZ_FILAMENT_IBL_HDR"): str(fil_hdr),
            }
        )
        if sid == "01_warehouse_intralogistics":
            env.update(
                {
                    "GZ_FILAMENT_SPOT_BULB_RADIUS": "0.45",
                    "GZ_FILAMENT_PENUMBRA_SCALE": "1.4",
                    "GZ_FILAMENT_BLOOM_STRENGTH": "0.06",
                }
            )
    elif engine == "ogre2" and OGRE_MAIN_PREFIX.exists():
        env.update(
            {
                "GZ_RENDERING_INSTALL_PREFIX": str(OGRE_MAIN_PREFIX),
                "GZ_RENDERING_PLUGIN_PATH": str(OGRE_MAIN_PREFIX / "lib" / "gz-rendering" / "engine-plugins"),
                "GZ_RENDERING_RESOURCE_PATH": str(OGRE_MAIN_PREFIX / "share" / "gz" / "gz-rendering"),
                "DYLD_LIBRARY_PATH": f"{OGRE_MAIN_PREFIX / 'lib'}:${{DYLD_LIBRARY_PATH:-}}",
            }
        )

    gz_args = ["sim", "-r", "--render-engine", engine, "--gui-config", str(gui_out), str(sdf_out)]
    return sdf_out, gui_out, env, gz_args


def prepare_blender_gz(sc: dict, tmp_dir: Path, port: int) -> tuple[Path, Path, dict[str, str], list[str]]:
    sid = sc["id"]
    session = f"interactive_blender_{sid}"
    endpoint = f"tcp/127.0.0.1:{port}"

    xml = Path(sc["sdf"]).read_text(encoding="utf-8")
    xml = strip_eval_camera(strip_sensors_plugin(xml))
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


def main() -> None:
    ap = argparse.ArgumentParser(description="Launch a robotics comparison scene interactively.")
    ap.add_argument("scene", help="Scene number, alias, or id (01/warehouse, 02/kitchen, 03/sponza, 04/workshop)")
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
            "filament", "ogre2", "blender", "cycles", "blender-gz",
        ],
        help="Renderer engine (default: bevy; use remote-* for inter-process or embedded-filament/embedded-bevy for intra-process Wire v2)",
    )
    ap.add_argument("--port", type=int, default=17447, help="Zenoh endpoint port for Bevy/Filament/Ogre2/Blender (default: 17447)")
    ap.add_argument("--quality", default="", help="Optional quality tier override for embedded-* (low|medium|high|ultra)")
    ap.add_argument("--sensor-workers", type=int, default=0, help="With embedded-*, spawn N in-process sensor workers (default: 0)")
    ap.add_argument("--sensor-quality", default="", help="With embedded-* + --sensor-workers, quality tier for sensor workers")
    ap.add_argument(
        "--gui-mode",
        choices=["local", "external", "none"],
        default="local",
        help="With embedded-*, choose single-process GUI ('local'), detachable gz sim -g ('external'), or headless ('none')",
    )
    ap.add_argument("--save-blend", default="", help="With 'blender'/'cycles', also save the built scene to a .blend file")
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

    if engine in ("blender", "cycles"):
        cmd = [
            str(BLENDER_APP),
            "--python", str(CYCLES_SCRIPT),
            "--",
            "--scene", sc["id"],
            "--interactive",
        ]
        if args.save_blend:
            cmd += ["--save-blend", args.save_blend]
        cmd += extra
        if args.dry_run:
            print(f"# Scene: {sc['id']} | Engine: {engine} (Blender 5.0 GUI)")
            print(" ".join(shlex.quote(c) for c in cmd))
            return
        print(f"Launching {sc['id']} in Blender 5.0 GUI (Cycles)...", flush=True)
        subprocess.run(cmd, check=False)
        return

    with tempfile.TemporaryDirectory(prefix=f"gz_run_{sc['id']}_") as td:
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
            _sdf, _gui, extra_env, gz_args = prepare_gz_native(sc, engine, tmp_dir)

        pixi_bin = WS_ROOT / ".pixi" / "envs" / "default" / "bin"
        install_bin = WS_ROOT / "install" / "bin"
        lines = [
            f'export PATH="{pixi_bin}:{install_bin}:/opt/homebrew/bin:$HOME/.local/bin:$PATH"',
            "export GZ_IP=127.0.0.1",
            f"if [ -f {shlex.quote(str(WS_ROOT / 'install' / 'setup.sh'))} ]; then set +u; source {shlex.quote(str(WS_ROOT / 'install' / 'setup.sh'))}; set -u; fi",
            f'export GZ_SIM_RESOURCE_PATH="{ROOT}:{UPGRADED_MODELS}:${{GZ_SIM_RESOURCE_PATH:-}}"',
        ]
        for k, v in extra_env.items():
            # Allow shell expansion of ${VAR:-} while keeping literal values safe.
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
