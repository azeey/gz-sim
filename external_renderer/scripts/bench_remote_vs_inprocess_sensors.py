#!/usr/bin/env python3
"""Apples-to-apples sensor performance benchmark: In-Process Ogre2 vs Remote Ogre2 vs Remote Filament vs Remote Bevy 0.20.

Compares:
  - inproc_ogre2          : <render_engine>ogre2</render_engine> (in-process Metal Ogre2; 2x scenes with GUI)
  - remote_ogre2[_mw]     : <render_engine>remote</render_engine> + gz_remote_ogre2_server (1w or multi-worker)
  - remote_filament_*     : <render_engine>remote</render_engine> + gz_remote_filament_server (low/med/high/ultra, 1w/mw/hybrid)
  - remote_bevy_*         : <render_engine>remote</render_engine> + gz_bevy_renderer --protocol v2 (low/med/high/ultra, 1w/mw/hybrid)

Workloads (all with identical max_step_size=0.01, warmup, and real active gz-transport subscribers):
  - A_unthrottled : Light multi-sensor (shapes + DamagedHelmet.glb + lights),
                    camera (640x480 @ 30Hz) + rgbd_camera (640x480 @ 30Hz, RGB+Depth+Points)
                    + 3D gpu_lidar (640x16 @ 10Hz), headless, real_time_factor=0.0
                    (measures max throughput ceiling & effective wall ms per sensor frame).
  - A_headless    : Same Workload A, headless server-only, real_time_factor=1.0.
  - A_gui         : Same Workload A, server + live Gazebo GUI (MinimalScene 1280x780), real_time_factor=1.0.
  - B_gui         : Heavy multi-asset 01_warehouse_intralogistics (487k tris + UR10 + Dingo + forklifts)
                    + rgbd_camera (640x480 @ 30Hz, RGB+Depth+Points)
                    + 3D gpu_lidar (640x16 @ 10Hz) + live Gazebo GUI, real_time_factor=1.0.

Usage:
  ./scripts/bench_remote_vs_inprocess_sensors.py [--workloads ...] [--engines ...] [--warmup 5] [--duration 10]
"""
from __future__ import annotations

import argparse
import ctypes
import json
import math
import mmap
import os
import re
import signal
import socket
import statistics
import struct
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
EXT_DIR = SCRIPT_DIR.parent
WS_ROOT = EXT_DIR.parent.parent.parent

GLTF_DIR = EXT_DIR / "examples" / "gltf_showcase"
CMP_DIR = EXT_DIR / "examples" / "robotics_render_comparison"
UPGRADED_MODELS = EXT_DIR / "warehouse_case_study" / "study" / "upgraded_models"
WAREHOUSE_SDF = CMP_DIR / "scenes" / "01_warehouse_intralogistics.sdf"
WAREHOUSE_HDR = EXT_DIR / "warehouse_case_study" / "study" / "warehouse_probe.hdr"
STUDIO_HDR = CMP_DIR / "assets" / "hdris" / "brown_photostudio_02_2k.hdr"
AGX_LUT = CMP_DIR / "tonemap" / "blender_agx_for_bevy.cube"

BEVY_BIN = EXT_DIR / "bevy_renderer" / "target" / "release" / "gz_bevy_renderer"
REMOTE_OGRE2_BIN = EXT_DIR / "build" / "gz_remote_ogre2_server"
REMOTE_FILAMENT_BIN = EXT_DIR / "build" / "gz_remote_filament_server"
GZ_RUBY = WS_ROOT / ".pixi" / "envs" / "default" / "bin" / "ruby"
GZ_BIN = WS_ROOT / "install" / "bin" / "gz"
TOPIC_BIN = WS_ROOT / "install" / "libexec" / "gz" / "transport" / "gz-transport-topic"

ALL_WORKLOADS = ["A_unthrottled", "A_headless", "A_gui", "B_gui"]
DEFAULT_ENGINES = [
    "inproc_ogre2",
    "remote_ogre2",
    "remote_filament_medium",
    "remote_filament_high",
    "remote_filament_ultra",
    "remote_bevy_medium",
    "remote_bevy_high",
    "remote_bevy_ultra",
]
ALL_ENGINES = [
    "inproc_ogre2",
    "remote_ogre2",
    "remote_ogre2_mw",
    "remote_filament_low",
    "remote_filament_low_mw",
    "remote_filament_medium",
    "remote_filament_medium_mw",
    "remote_filament_high",
    "remote_filament_high_mw",
    "remote_filament_ultra",
    "remote_filament_ultra_mw",
    "remote_filament_hybrid_med_low",
    "remote_filament_hybrid_high_low",
    "remote_filament_hybrid_ultra_low",
    "embedded_filament_low",
    "embedded_filament_low_mw",
    "embedded_filament_medium",
    "embedded_filament_medium_mw",
    "embedded_filament_high",
    "embedded_filament_ultra",
    "embedded_filament_hybrid_ultra_low",
    "embedded_filament_ultra_extgui",
    "embedded_filament_hybrid_ultra_low_extgui",
    "remote_bevy_low",
    "remote_bevy_low_mw",
    "remote_bevy_medium",
    "remote_bevy_medium_mw",
    "remote_bevy_high",
    "remote_bevy_high_mw",
    "remote_bevy_ultra",
    "remote_bevy_ultra_mw",
    "remote_bevy_hybrid_med_low",
    "remote_bevy_hybrid_ultra_low",
    "embedded_bevy_low",
    "embedded_bevy_low_mw",
    "embedded_bevy_medium",
    "embedded_bevy_medium_mw",
    "embedded_bevy_high",
    "embedded_bevy_ultra",
    "embedded_bevy_hybrid_ultra_low",
    "embedded_bevy_ultra_extgui",
    "embedded_bevy_hybrid_ultra_low_extgui",
]

COMPARE_EMBEDDED_MATRIX: dict[str, list[str]] = {
    "A_unthrottled": [
        "inproc_ogre2",
        "remote_filament_low",
        "embedded_filament_low",
        "remote_filament_low_mw",
        "embedded_filament_low_mw",
        "remote_filament_ultra",
        "embedded_filament_ultra",
        "remote_bevy_low",
        "embedded_bevy_low",
        "remote_bevy_low_mw",
        "embedded_bevy_low_mw",
        "remote_bevy_ultra",
        "embedded_bevy_ultra",
    ],
    "A_headless": [
        "inproc_ogre2",
        "remote_filament_medium",
        "embedded_filament_medium",
        "embedded_filament_low_mw",
        "remote_bevy_medium",
        "embedded_bevy_medium",
        "embedded_bevy_low_mw",
    ],
    "A_gui": [
        "inproc_ogre2",
        "remote_filament_ultra",
        "embedded_filament_ultra",
        "embedded_filament_hybrid_ultra_low",
        "embedded_filament_ultra_extgui",
        "embedded_filament_hybrid_ultra_low_extgui",
        "remote_bevy_ultra",
        "embedded_bevy_ultra",
        "embedded_bevy_hybrid_ultra_low",
        "embedded_bevy_ultra_extgui",
        "embedded_bevy_hybrid_ultra_low_extgui",
    ],
    "B_gui": [
        "inproc_ogre2",
        "remote_filament_medium",
        "embedded_filament_medium",
        "remote_filament_ultra",
        "embedded_filament_ultra",
        "embedded_filament_hybrid_ultra_low",
        "embedded_filament_ultra_extgui",
        "remote_bevy_ultra",
        "embedded_bevy_ultra",
        "embedded_bevy_hybrid_ultra_low",
        "embedded_bevy_ultra_extgui",
    ],
}

COMPARE_4_MATRIX: dict[str, list[str]] = {
    "A_unthrottled": [
        "inproc_ogre2",
        "remote_ogre2",
        "remote_ogre2_mw",
        "remote_filament_low",
        "remote_filament_low_mw",
        "remote_filament_medium",
        "remote_filament_medium_mw",
        "remote_filament_high",
        "remote_filament_high_mw",
        "remote_filament_ultra",
        "remote_filament_ultra_mw",
        "remote_bevy_low",
        "remote_bevy_low_mw",
        "remote_bevy_medium",
        "remote_bevy_medium_mw",
        "remote_bevy_high",
        "remote_bevy_ultra",
    ],
    "A_headless": [
        "inproc_ogre2",
        "remote_ogre2",
        "remote_ogre2_mw",
        "remote_filament_medium",
        "remote_filament_high",
        "remote_filament_ultra",
        "remote_bevy_low",
        "remote_bevy_medium",
        "remote_bevy_ultra",
    ],
    "A_gui": [
        "inproc_ogre2",
        "remote_ogre2",
        "remote_ogre2_mw",
        "remote_filament_medium",
        "remote_filament_high",
        "remote_filament_ultra",
        "remote_filament_hybrid_ultra_low",
        "remote_bevy_medium",
        "remote_bevy_high",
        "remote_bevy_ultra",
        "remote_bevy_hybrid_ultra_low",
    ],
    "B_gui": [
        "inproc_ogre2",
        "remote_ogre2",
        "remote_filament_low",
        "remote_filament_medium",
        "remote_filament_high",
        "remote_filament_ultra",
        "remote_filament_hybrid_ultra_low",
        "remote_bevy_medium",
        "remote_bevy_ultra",
        "remote_bevy_hybrid_ultra_low",
    ],
}

MULTI_WORKER_MATRIX: dict[str, list[str]] = {
    "A_unthrottled": [
        "inproc_ogre2",
        "remote_ogre2",
        "remote_ogre2_mw",
        "remote_filament_low",
        "remote_filament_low_mw",
        "remote_filament_medium",
        "remote_filament_medium_mw",
        "remote_bevy_low",
        "remote_bevy_low_mw",
        "remote_bevy_medium",
        "remote_bevy_medium_mw",
    ],
    "A_headless": [
        "inproc_ogre2",
        "remote_ogre2",
        "remote_ogre2_mw",
        "remote_filament_low",
        "remote_filament_low_mw",
        "remote_filament_medium",
        "remote_filament_medium_mw",
        "remote_bevy_low",
        "remote_bevy_low_mw",
        "remote_bevy_medium",
        "remote_bevy_medium_mw",
    ],
    "A_gui": [
        "inproc_ogre2",
        "remote_ogre2",
        "remote_ogre2_mw",
        "remote_filament_medium",
        "remote_filament_medium_mw",
        "remote_filament_hybrid_ultra_low",
        "remote_bevy_low",
        "remote_bevy_low_mw",
        "remote_bevy_medium",
        "remote_bevy_medium_mw",
        "remote_bevy_hybrid_med_low",
        "remote_bevy_hybrid_ultra_low",
    ],
    "B_gui": [
        "inproc_ogre2",
        "remote_ogre2",
        "remote_filament_medium",
        "remote_filament_ultra",
        "remote_filament_hybrid_ultra_low",
        "remote_bevy_medium",
        "remote_bevy_hybrid_med_low",
        "remote_bevy_ultra",
        "remote_bevy_hybrid_ultra_low",
    ],
}

ENGINE_LABELS = {
    "inproc_ogre2": "In-Process Ogre2",
    "remote_ogre2": "Remote Ogre2 (1w)",
    "remote_ogre2_mw": "Remote Ogre2 (1w/sensor)",
    "remote_filament_low": "Remote Filament low (1w)",
    "remote_filament_low_mw": "Remote Filament low (1w/sensor)",
    "remote_filament_medium": "Remote Filament med (1w)",
    "remote_filament_medium_mw": "Remote Filament med (1w/sensor)",
    "remote_filament_high": "Remote Filament high (1w)",
    "remote_filament_high_mw": "Remote Filament high (1w/sensor)",
    "remote_filament_ultra": "Remote Filament ultra (1w)",
    "remote_filament_ultra_mw": "Remote Filament ultra (1w/sensor)",
    "remote_filament_hybrid_med_low": "Hybrid Filament GUI(med)+Low/s",
    "remote_filament_hybrid_high_low": "Hybrid Filament GUI(high)+Low/s",
    "remote_filament_hybrid_ultra_low": "Hybrid Filament GUI(ultra)+Low/s",
    "embedded_filament_low": "Embedded Filament low (1w)",
    "embedded_filament_low_mw": "Embedded Filament low (1+sw)",
    "embedded_filament_medium": "Embedded Filament med (1w)",
    "embedded_filament_medium_mw": "Embedded Filament med (1+sw)",
    "embedded_filament_high": "Embedded Filament high (1w)",
    "embedded_filament_ultra": "Embedded Filament ultra (1w)",
    "embedded_filament_hybrid_ultra_low": "Embedded Filament GUI(ultra)+Low/s",
    "embedded_filament_ultra_extgui": "Embedded Filament ultra + ext GUI",
    "embedded_filament_hybrid_ultra_low_extgui": "Embedded Filament GUI(ultra)+Low/s + ext GUI",
    "remote_bevy_low": "Remote Bevy low (1w)",
    "remote_bevy_low_mw": "Remote Bevy low (1w/sensor)",
    "remote_bevy_medium": "Remote Bevy med (1w)",
    "remote_bevy_medium_mw": "Remote Bevy med (1w/sensor)",
    "remote_bevy_high": "Remote Bevy high (1w)",
    "remote_bevy_high_mw": "Remote Bevy high (1w/sensor)",
    "remote_bevy_ultra": "Remote Bevy ultra (1w)",
    "remote_bevy_ultra_mw": "Remote Bevy ultra (1w/sensor)",
    "remote_bevy_hybrid_med_low": "Hybrid Bevy GUI(med)+Low/s",
    "remote_bevy_hybrid_ultra_low": "Hybrid Bevy GUI(ultra)+Low/s",
    "embedded_bevy_low": "Embedded Bevy low (1w)",
    "embedded_bevy_low_mw": "Embedded Bevy low (1+sw)",
    "embedded_bevy_medium": "Embedded Bevy med (1w)",
    "embedded_bevy_medium_mw": "Embedded Bevy med (1+sw)",
    "embedded_bevy_high": "Embedded Bevy high (1w)",
    "embedded_bevy_ultra": "Embedded Bevy ultra (1w)",
    "embedded_bevy_hybrid_ultra_low": "Embedded Bevy GUI(ultra)+Low/s",
    "embedded_bevy_ultra_extgui": "Embedded Bevy ultra + ext GUI",
    "embedded_bevy_hybrid_ultra_low_extgui": "Embedded Bevy GUI(ultra)+Low/s + ext GUI",
}


def find_default_gui_cfg() -> Path:
    for cand in (
        WS_ROOT / "install" / "share" / "gz" / "gz-sim" / "gui" / "gui.config",
        WS_ROOT / "src" / "gz-sim" / "src" / "gui" / "gui.config",
        WS_ROOT / "install" / "share" / "gz" / "gz-sim11" / "gui" / "gui.config",
    ):
        if cand.exists():
            return cand
    raise FileNotFoundError("Could not locate Gazebo Sim default gui.config")


def build_base_env(partition: str, resource_paths: list[Path]) -> dict[str, str]:
    """Build a clean workspace environment by sourcing install/setup.sh once."""
    setup_sh = WS_ROOT / "install" / "setup.sh"
    pixi_bin = WS_ROOT / ".pixi" / "envs" / "default" / "bin"
    install_bin = WS_ROOT / "install" / "bin"
    cmd = (
        f'export PATH="{pixi_bin}:{install_bin}:/opt/homebrew/bin:$HOME/.local/bin:$PATH"; '
        f'if [ -f "{setup_sh}" ]; then set +u; source "{setup_sh}"; set -u; fi; '
        'python3 -c "import os, json; print(json.dumps(dict(os.environ)))"'
    )
    out = subprocess.check_output(["/bin/bash", "-c", cmd], text=True)
    env = json.loads(out)
    env["GZ_IP"] = "127.0.0.1"
    env["GZ_PARTITION"] = partition
    # Ensure GZ_RENDERING_REMOTE_ROLE is NEVER exported globally so gz-sim
    # Sensors defaults to authoritative and MinimalScene uses <remote_role>auto</remote_role>.
    env.pop("GZ_RENDERING_REMOTE_ROLE", None)
    env.pop("GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS", None)
    for k in list(env.keys()):
        if k.startswith("GZ_RENDERING_EMBEDDED_"):
            env.pop(k, None)
    existing_res = env.get("GZ_SIM_RESOURCE_PATH", "")
    res_entries = [str(p) for p in resource_paths if p.exists()]
    if existing_res:
        res_entries.append(existing_res)
    env["GZ_SIM_RESOURCE_PATH"] = ":".join(res_entries)
    return env


def make_sensor_rig_xml(
    include_rgb_cam: bool,
    pose: str = "-2.6 -2.6 1.25 0 0.12 0.785",
) -> str:
    cam_xml = ""
    if include_rgb_cam:
        cam_xml = """
        <sensor name="bench_camera" type="camera">
          <topic>/bench/camera</topic>
          <always_on>1</always_on>
          <update_rate>30</update_rate>
          <visualize>false</visualize>
          <camera>
            <horizontal_fov>1.047</horizontal_fov>
            <image>
              <width>640</width>
              <height>480</height>
              <format>R8G8B8</format>
            </image>
            <clip><near>0.05</near><far>100</far></clip>
          </camera>
        </sensor>"""
    return f"""
    <model name="bench_sensor_rig">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">{cam_xml}
        <sensor name="bench_rgbd" type="rgbd_camera">
          <topic>/bench/rgbd</topic>
          <always_on>1</always_on>
          <update_rate>30</update_rate>
          <visualize>false</visualize>
          <camera>
            <horizontal_fov>1.047</horizontal_fov>
            <image>
              <width>640</width>
              <height>480</height>
              <format>R8G8B8</format>
            </image>
            <clip><near>0.1</near><far>50</far></clip>
          </camera>
        </sensor>
        <sensor name="bench_lidar" type="gpu_lidar">
          <topic>/bench/lidar</topic>
          <always_on>1</always_on>
          <update_rate>10</update_rate>
          <visualize>false</visualize>
          <ray>
            <scan>
              <horizontal>
                <samples>640</samples>
                <resolution>1</resolution>
                <min_angle>-3.14159</min_angle>
                <max_angle>3.14159</max_angle>
              </horizontal>
              <vertical>
                <samples>16</samples>
                <resolution>1</resolution>
                <min_angle>-0.2618</min_angle>
                <max_angle>0.2618</max_angle>
              </vertical>
            </scan>
            <range>
              <min>0.1</min>
              <max>30.0</max>
              <resolution>0.01</resolution>
            </range>
          </ray>
        </sensor>
      </link>
    </model>"""


def generate_workload_a_sdf(render_engine: str, rtf: float, out_path: Path) -> Path:
    sensors_xml = make_sensor_rig_xml(
        include_rgb_cam=True, pose="-3.0 -3.0 1.35 0 0.16 0.785"
    )
    xml = f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="bench_light_world">
    <physics name="bench_physics" type="ignored">
      <max_step_size>0.01</max_step_size>
      <real_time_factor>{rtf}</real_time_factor>
    </physics>

    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>{render_engine}</render_engine>
    </plugin>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>

    <scene>
      <ambient>0.25 0.25 0.28 1</ambient>
      <background>0.12 0.14 0.18 1</background>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.95 0.93 0.88 1</diffuse>
      <specular>0.6 0.6 0.6 1</specular>
      <direction>-0.45 0.25 -0.85</direction>
      <intensity>2.5</intensity>
    </light>
    <light type="point" name="fill_light">
      <cast_shadows>false</cast_shadows>
      <pose>-2.5 2.0 3.0 0 0 0</pose>
      <diffuse>0.5 0.6 0.8 1</diffuse>
      <specular>0.3 0.3 0.4 1</specular>
      <intensity>1.5</intensity>
      <attenuation><range>20</range><constant>0.2</constant><linear>0.05</linear><quadratic>0.02</quadratic></attenuation>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>24 24</size></plane></geometry>
          <material>
            <ambient>0.35 0.36 0.38 1</ambient>
            <diffuse>0.45 0.46 0.48 1</diffuse>
            <pbr><metal><roughness>0.75</roughness><metalness>0.05</metalness></metal></pbr>
          </material>
        </visual>
      </link>
    </model>

    <model name="damaged_helmet">
      <static>true</static>
      <pose>0 0 1.0 0 0 -0.8</pose>
      <link name="link">
        <visual name="visual">
          <geometry><mesh><uri>assets/DamagedHelmet/DamagedHelmet.glb</uri></mesh></geometry>
        </visual>
      </link>
    </model>

    <model name="red_box">
      <static>true</static>
      <pose>1.6 -0.8 0.5 0 0 0.4</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>0.9 0.9 1.0</size></box></geometry>
          <material><diffuse>0.85 0.18 0.15 1</diffuse><pbr><metal><roughness>0.35</roughness><metalness>0.1</metalness></metal></pbr></material>
        </visual>
      </link>
    </model>

    <model name="blue_cylinder">
      <static>true</static>
      <pose>-1.4 1.4 0.65 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><cylinder><radius>0.42</radius><length>1.3</length></cylinder></geometry>
          <material><diffuse>0.15 0.45 0.85 1</diffuse><pbr><metal><roughness>0.25</roughness><metalness>0.4</metalness></metal></pbr></material>
        </visual>
      </link>
    </model>

    <model name="gold_sphere">
      <static>true</static>
      <pose>0.8 1.5 0.55 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><sphere><radius>0.55</radius></sphere></geometry>
          <material><diffuse>0.92 0.72 0.25 1</diffuse><pbr><metal><roughness>0.18</roughness><metalness>0.88</metalness></metal></pbr></material>
        </visual>
      </link>
    </model>

    <model name="green_pillar">
      <static>true</static>
      <pose>2.2 1.8 1.0 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>0.6 0.6 2.0</size></box></geometry>
          <material><diffuse>0.2 0.7 0.35 1</diffuse></material>
        </visual>
      </link>
    </model>

    <model name="back_wall">
      <static>true</static>
      <pose>0 4.2 1.5 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>9.0 0.25 3.0</size></box></geometry>
          <material><diffuse>0.55 0.55 0.58 1</diffuse></material>
        </visual>
      </link>
    </model>
    {sensors_xml}
  </world>
</sdf>
"""
    out_path.write_text(xml, encoding="utf-8")
    return out_path


def generate_workload_b_sdf(render_engine: str, rtf: float, out_path: Path) -> Path:
    xml = WAREHOUSE_SDF.read_text(encoding="utf-8")
    # Strip eval_camera so it does not write PNGs to disk during the benchmark
    xml = re.sub(r'\s*<model\s+name="eval_camera"[\s\S]*?</model>', "", xml)
    xml = re.sub(r"\s*<gui\b[^>]*>[\s\S]*?</gui>", "", xml)
    xml = re.sub(
        r"<render_engine>[^<]+</render_engine>",
        f"<render_engine>{render_engine}</render_engine>",
        xml,
    )
    xml = re.sub(
        r"<real_time_factor>[^<]+</real_time_factor>",
        f"<real_time_factor>{rtf}</real_time_factor>",
        xml,
    )
    # Inject RGB-D (640x480 @ 30Hz) + 3D GPU-LiDAR (640x16 @ 10Hz) overlooking workcell + warehouse
    sensors_xml = make_sensor_rig_xml(
        include_rgb_cam=False, pose="2.2 -4.6 1.45 0 0.14 2.25"
    )
    xml = xml.replace("</world>", sensors_xml + "\n  </world>", 1)
    out_path.write_text(xml, encoding="utf-8")
    return out_path


def generate_gui_config(
    engine: str,
    session: str,
    endpoint: str,
    camera_pose: str,
    hfov_deg: float,
    out_path: Path,
) -> Path:
    gui_xml = find_default_gui_cfg().read_text(encoding="utf-8")
    gui_xml = gui_xml.replace("<width>1000</width>", "<width>1280</width>", 1)
    gui_xml = gui_xml.replace("<height>845</height>", "<height>780</height>", 1)
    if engine == "inproc_ogre2":
        gui_xml = re.sub(
            r"<engine>[^<]*</engine>",
            "<engine>ogre2</engine>",
            gui_xml,
            count=1,
        )
    else:
        remote_tags = (
            "<engine>remote</engine>\n"
            f"  <remote_endpoint>{endpoint}</remote_endpoint>\n"
            f"  <remote_session>{session}</remote_session>\n"
            "  <remote_role>auto</remote_role>\n"
            "  <frame_transport>shm</frame_transport>"
        )
        gui_xml = re.sub(r"<engine>[^<]*</engine>", remote_tags, gui_xml, count=1)

    gui_xml = re.sub(
        r"<camera_pose>[^<]+</camera_pose>",
        (
            f"<camera_pose>{camera_pose}</camera_pose>\n"
            f"  <horizontal_fov>{hfov_deg:.2f}</horizontal_fov>\n"
            "  <camera_clip><near>0.05</near><far>200</far></camera_clip>"
        ),
        gui_xml,
        count=1,
    )
    out_path.write_text(gui_xml, encoding="utf-8")
    return out_path


def kill_process_group(proc: subprocess.Popen | None) -> None:
    if proc is None:
        return
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGTERM)
    except ProcessLookupError:
        return
    except Exception:
        try:
            proc.terminate()
        except Exception:
            pass
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            return
        time.sleep(0.05)
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGKILL)
    except Exception:
        try:
            proc.kill()
        except Exception:
            pass
    try:
        proc.wait(timeout=2.0)
    except Exception:
        pass


def get_descendant_pids(root_pids: list[int]) -> dict[int, tuple[float, float, str]]:
    """Return {pid: (cpu_pct, rss_mb, comm)} for root_pids and all descendants."""
    valid_roots = {p for p in root_pids if p and p > 0}
    if not valid_roots:
        return {}
    try:
        out = subprocess.check_output(
            ["ps", "-axo", "pid=,ppid=,%cpu=,rss=,comm="],
            text=True,
            stderr=subprocess.DEVNULL,
        )
    except Exception:
        return {}

    children: dict[int, list[int]] = {}
    info: dict[int, tuple[float, float, str]] = {}
    for line in out.splitlines():
        parts = line.strip().split(None, 4)
        if len(parts) < 5:
            continue
        try:
            pid = int(parts[0])
            ppid = int(parts[1])
            cpu = float(parts[2])
            rss_mb = float(parts[3]) / 1024.0
            comm = parts[4].strip()
        except ValueError:
            continue
        children.setdefault(ppid, []).append(pid)
        info[pid] = (cpu, rss_mb, comm)

    seen: set[int] = set()
    stack = list(valid_roots)
    while stack:
        p = stack.pop()
        if p in seen:
            continue
        if p in info:
            seen.add(p)
        for ch in children.get(p, []):
            if ch not in seen:
                stack.append(ch)
    return {p: info[p] for p in seen if p in info}


def measure_footprint_mb(pids: list[int]) -> float | None:
    """Measure macOS physical memory footprint (incl. Metal GPU unified memory) across pids."""
    total_mb = 0.0
    got_any = False
    for pid in pids:
        try:
            out = subprocess.check_output(
                ["footprint", "-p", str(pid)],
                text=True,
                stderr=subprocess.DEVNULL,
                timeout=5.0,
            )
        except Exception:
            continue
        m = re.search(r"Footprint:\s+([0-9.]+)\s*(B|KB|MB|GB)\b", out)
        if not m:
            continue
        val = float(m.group(1))
        unit = m.group(2)
        if unit == "B":
            val /= 1024.0 * 1024.0
        elif unit == "KB":
            val /= 1024.0
        elif unit == "GB":
            val *= 1024.0
        total_mb += val
        got_any = True
    return total_mb if got_any else None


@dataclass
class TopicRateMonitor:
    topic: str
    env: dict[str, str]
    proc: subprocess.Popen | None = None
    thread: threading.Thread | None = None
    samples: list[tuple[float, float]] = field(default_factory=list)  # (mono_t, dt_sec)
    avg_rates: list[tuple[float, float]] = field(default_factory=list)  # (mono_t, hz)
    lock: threading.Lock = field(default_factory=threading.Lock)

    def start(self) -> None:
        self.proc = subprocess.Popen(
            [str(TOPIC_BIN), "-f", "-t", self.topic],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
            env=self.env,
            start_new_session=True,
        )
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self) -> None:
        assert self.proc is not None and self.proc.stdout is not None
        re_int = re.compile(r"interval\s+\[\d+\]:\s+([0-9.]+)s")
        re_avg = re.compile(r"average rate:\s+([0-9.]+)")
        for line in self.proc.stdout:
            now = time.monotonic()
            m1 = re_int.search(line)
            if m1:
                dt = float(m1.group(1))
                with self.lock:
                    self.samples.append((now, dt))
                continue
            m2 = re_avg.search(line)
            if m2:
                hz = float(m2.group(1))
                with self.lock:
                    self.avg_rates.append((now, hz))

    def rate_in_window(self, t_start: float, t_end: float) -> tuple[float, int, float]:
        """Return (mean_hz, interval_count, median_dt_ms) in [t_start, t_end]."""
        with self.lock:
            dts = [dt for (ts, dt) in self.samples if t_start <= ts <= t_end and dt > 0.0]
            avgs = [hz for (ts, hz) in self.avg_rates if t_start <= ts <= t_end]
        if dts:
            total_dt = sum(dts)
            hz = (len(dts) / total_dt) if total_dt > 0 else 0.0
            med_ms = statistics.median(dts) * 1000.0
            return hz, len(dts), med_ms
        if avgs:
            mean_hz = statistics.mean(avgs)
            return mean_hz, len(avgs) * 10, (1000.0 / mean_hz if mean_hz > 0 else 0.0)
        return 0.0, 0, 0.0

    def stop(self) -> None:
        kill_process_group(self.proc)
        if self.thread is not None:
            self.thread.join(timeout=1.0)


@dataclass
class FirstFrameProbe:
    topic: str
    env: dict[str, str]
    proc: subprocess.Popen | None = None
    thread: threading.Thread | None = None
    first_ts: float | None = None

    def start(self) -> None:
        self.proc = subprocess.Popen(
            [str(TOPIC_BIN), "-e", "-n", "1", "-t", self.topic],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
            env=self.env,
            start_new_session=True,
        )
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self) -> None:
        assert self.proc is not None and self.proc.stdout is not None
        for line in self.proc.stdout:
            if line.strip():
                if self.first_ts is None:
                    self.first_ts = time.monotonic()
                # Immediately terminate once first message header arrives to avoid
                # wasting CPU formatting megabytes of pixel/pointcloud text.
                kill_process_group(self.proc)
                return

    def stop(self) -> None:
        kill_process_group(self.proc)
        if self.thread is not None:
            self.thread.join(timeout=1.0)


@dataclass
class WorldStatsMonitor:
    env: dict[str, str]
    proc: subprocess.Popen | None = None
    thread: threading.Thread | None = None
    # List of (mono_t, sim_s, real_s, rtf, iterations)
    records: list[tuple[float, float, float, float, int]] = field(default_factory=list)
    lock: threading.Lock = field(default_factory=threading.Lock)

    def start(self) -> None:
        self.proc = subprocess.Popen(
            [str(TOPIC_BIN), "-e", "-t", "/stats"],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
            env=self.env,
            start_new_session=True,
        )
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self) -> None:
        assert self.proc is not None and self.proc.stdout is not None
        block: list[str] = []
        for line in self.proc.stdout:
            if line.strip() == "":
                if block:
                    self._parse_block("\n".join(block), time.monotonic())
                    block.clear()
            else:
                block.append(line)
        if block:
            self._parse_block("\n".join(block), time.monotonic())

    def _parse_block(self, txt: str, ts: float) -> None:
        def parse_time(field_name: str) -> float | None:
            m = re.search(rf"{field_name}\s*\{{([^}}]*)\}}", txt, flags=re.DOTALL)
            if not m:
                return None
            body = m.group(1)
            sec_m = re.search(r"\bsec:\s*(-?\d+)", body)
            nsec_m = re.search(r"\bnsec:\s*(-?\d+)", body)
            sec = int(sec_m.group(1)) if sec_m else 0
            nsec = int(nsec_m.group(1)) if nsec_m else 0
            return sec + nsec * 1e-9

        sim_s = parse_time("sim_time")
        real_s = parse_time("real_time")
        rtf_m = re.search(r"real_time_factor:\s*([0-9.eE+-]+)", txt)
        it_m = re.search(r"iterations:\s*(\d+)", txt)
        if sim_s is not None and real_s is not None and rtf_m:
            rtf = float(rtf_m.group(1))
            iters = int(it_m.group(1)) if it_m else 0
            with self.lock:
                self.records.append((ts, sim_s, real_s, rtf, iters))

    def rtf_in_window(self, t_start: float, t_end: float) -> tuple[float, float, int]:
        """Return (cumulative_rtf, mean_inst_rtf, delta_iters)."""
        with self.lock:
            win = [r for r in self.records if t_start <= r[0] <= t_end]
        if len(win) >= 2:
            dsim = win[-1][1] - win[0][1]
            dreal = win[-1][2] - win[0][2]
            cum_rtf = (dsim / dreal) if dreal > 1e-6 else 0.0
            mean_rtf = statistics.mean(r[3] for r in win)
            diters = win[-1][4] - win[0][4]
            return cum_rtf, mean_rtf, diters
        if len(win) == 1:
            return win[0][3], win[0][3], 0
        return 0.0, 0.0, 0

    def stop(self) -> None:
        kill_process_group(self.proc)
        if self.thread is not None:
            self.thread.join(timeout=1.0)


def _fnv1a_32(s: str) -> int:
    h = 2166136261
    for b in s.encode("utf-8"):
        h ^= b
        h = (h * 16777619) & 0xFFFFFFFF
    return h


def make_shm_viewport_name(session: str, client_id: int, camera_id: int, generation: int) -> str:
    """Exact Python mirror of ShmViewportRing.hh::MakeShmViewportName."""
    session_key = f"{session}_c{client_id}" if client_id > 0 else session
    sanitized = "".join(c if (c.isalnum() or c == "_") else "_" for c in session_key) or "default"
    full = f"/gz_ext_vp_{sanitized}_{camera_id}_{generation}"
    if len(full) <= 30:
        return full
    return f"/gz_vp_{_fnv1a_32(sanitized):08x}_{camera_id % 10000}_{generation % 10000}"


class ShmViewportProbe:
    """Zero-overhead read-only probe of the active remote GUI SHM viewport ring."""

    _MAGIC = 0x475A5650
    _FMT = "<IIIIIIQIIIIff"  # 56 bytes: magic..fps in ShmViewportHeader

    def __init__(self, session: str) -> None:
        self.session = session
        self._libc = ctypes.CDLL(None)
        self._libc.shm_open.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_uint]
        self._libc.shm_open.restype = ctypes.c_int
        self._fd: int = -1
        self._mm: mmap.mmap | None = None
        self._shm_name: str = ""
        self._gen: int = 0
        self.samples: list[tuple[float, int, float, float]] = []  # (t, frame_id, fps, render_ms)

    def _try_open_name(self, name: str) -> bool:
        fd = self._libc.shm_open(name.encode("utf-8"), os.O_RDONLY, 0)
        if fd < 0:
            return False
        try:
            mm = mmap.mmap(fd, 64, flags=mmap.MAP_SHARED, prot=mmap.PROT_READ)
        except Exception:
            os.close(fd)
            return False
        try:
            vals = struct.unpack(self._FMT, mm[:56])
            if vals[0] != self._MAGIC or vals[7] == 0 or vals[8] == 0:
                mm.close()
                os.close(fd)
                return False
        except Exception:
            mm.close()
            os.close(fd)
            return False
        self.close()
        self._fd = fd
        self._mm = mm
        self._shm_name = name
        self._gen = vals[2]
        return True

    def discover(self) -> bool:
        # Probe active generation (highest first so post-resize ring wins)
        cam_ids = list(range(65535, 65470, -1)) + list(range(0, 16))
        for gen in (6, 5, 4, 3, 2, 1):
            for cid in (2, 1, 3, 4, 0):
                for cam_id in cam_ids:
                    name = make_shm_viewport_name(self.session, cid, cam_id, gen)
                    if self._try_open_name(name):
                        return True
        return False

    def sample(self) -> None:
        if self._mm is None and not self.discover():
            return
        if self._mm is None:
            return
        try:
            vals = struct.unpack(self._FMT, self._mm[:56])
        except Exception:
            return
        if vals[0] != self._MAGIC:
            return
        now = time.monotonic()
        frame_id = int(vals[6])
        render_ms = float(vals[11])
        fps = float(vals[12])
        if frame_id > 0:
            self.samples.append((now, frame_id, fps, render_ms))

    def summary(self) -> tuple[float | None, float | None]:
        """Return (measured_gui_fps, median_render_ms)."""
        if not self.samples:
            return None, None
        valid_ms = [s[3] for s in self.samples if math.isfinite(s[3]) and s[3] > 0.0]
        med_ms = round(statistics.median(valid_ms), 2) if valid_ms else None
        if len(self.samples) >= 2:
            t0, f0, _, _ = self.samples[0]
            t1, f1, _, _ = self.samples[-1]
            dt = t1 - t0
            df = f1 - f0
            if dt > 0.25 and df > 0:
                return round(df / dt, 1), med_ms
        valid_fps = [s[2] for s in self.samples if math.isfinite(s[2]) and s[2] > 0.0]
        med_fps = round(statistics.median(valid_fps), 1) if valid_fps else None
        return med_fps, med_ms

    def close(self) -> None:
        if self._mm is not None:
            try:
                self._mm.close()
            except Exception:
                pass
            self._mm = None
        if self._fd >= 0:
            try:
                os.close(self._fd)
            except Exception:
                pass
            self._fd = -1


def build_bevy_cmd(session: str, endpoint: str, quality: str, is_workload_a: bool) -> list[str]:
    cmd = [
        str(BEVY_BIN),
        "--protocol", "v2",
        "--session", session,
        "--endpoint", endpoint,
        "--quality", quality,
        "--exposure-ev", "9.7",
    ]
    if is_workload_a:
        if STUDIO_HDR.exists():
            cmd += ["--env-map", str(STUDIO_HDR), "--ibl-intensity", "800.0"]
    else:
        if WAREHOUSE_HDR.exists():
            cmd += ["--env-map", str(WAREHOUSE_HDR), "--ibl-intensity", "450.0"]
    if AGX_LUT.exists():
        cmd += ["--tonemap-lut", str(AGX_LUT)]
    return cmd


def build_filament_cmd(session: str, endpoint: str, quality: str, is_workload_a: bool) -> list[str]:
    cmd = [
        str(REMOTE_FILAMENT_BIN),
        "--session", session,
        "--endpoint", endpoint,
        "--quality", quality,
        "--exposure-ev", "9.7",
    ]
    if is_workload_a:
        if STUDIO_HDR.exists():
            cmd += ["--env-map", str(STUDIO_HDR), "--ibl-intensity", "800.0"]
    else:
        if WAREHOUSE_HDR.exists():
            cmd += ["--env-map", str(WAREHOUSE_HDR), "--ibl-intensity", "450.0"]
    return cmd


def build_ogre2_cmd(session: str, endpoint: str, headless: bool) -> list[str]:
    cmd = [
        str(REMOTE_OGRE2_BIN),
        "--session", session,
        "--endpoint", endpoint,
    ]
    if headless:
        cmd.append("--headless")
    return cmd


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


def is_embedded_engine(engine: str) -> bool:
    return engine.startswith("embedded_")


def plan_embedded_env(
    engine: str,
    session: str,
    base_port: int,
    is_workload_a: bool,
    use_gui: bool,
) -> tuple[dict[str, str], str, bool]:
    """Return (embedded_env_vars, gui_endpoint, spawn_external_gui)."""
    parts = engine.split("_")
    backend = parts[1]  # filament | bevy
    ext_gui = engine.endswith("_extgui") and use_gui
    core = engine[:-7] if engine.endswith("_extgui") else engine
    num_sensors = 3 if is_workload_a else 2

    if core.endswith("_hybrid_ultra_low"):
        primary_q = "ultra"
        sensor_workers = num_sensors
        sensor_q = "low"
    elif core.endswith("_mw"):
        primary_q = core.split("_")[2]
        sensor_workers = num_sensors
        sensor_q = primary_q
    else:
        primary_q = core.split("_")[2]
        sensor_workers = 0
        sensor_q = ""

    inproc_ep = f"inproc://{session}"
    ext_ep = f"tcp/127.0.0.1:{base_port}"
    # Both Workload A and Workload B run gz-sim-sensors-system inside gz-sim-main,
    # while `gz sim` spawns `gz-sim-gui-client` as a separate OS child process.
    # Therefore ANY GUI workload (`use_gui=True`, both default `gz sim` and
    # explicit `gz sim -s` + `gz sim -g`) exposes the dual-homed Zenoh leg on
    # `ext_ep` so the GUI process attaches as OverlayClient to the single shared
    # embedded renderer (zero duplicate scenes, zero external renderer daemon!).
    gui_ep = ext_ep if use_gui else inproc_ep

    emb_env: dict[str, str] = {
        "GZ_RENDERING_REMOTE_SESSION": session,
        "GZ_RENDERING_REMOTE_ENDPOINT": inproc_ep,
        "GZ_RENDERING_REMOTE_TRANSPORT": "shm",
        "GZ_RENDERING_EMBEDDED_BACKEND": backend,
        "GZ_RENDERING_EMBEDDED_QUALITY": primary_q,
        "GZ_RENDERING_EMBEDDED_SENSOR_WORKERS": str(sensor_workers),
        "GZ_RENDERING_EMBEDDED_EXPOSURE_EV": "9.7",
    }
    lib_path = find_embedded_lib(backend)
    if lib_path is not None:
        emb_env["GZ_RENDERING_EMBEDDED_BACKEND_LIB"] = str(lib_path)
    if sensor_q:
        emb_env["GZ_RENDERING_EMBEDDED_SENSOR_QUALITY"] = sensor_q
    if use_gui:
        emb_env["GZ_RENDERING_EMBEDDED_EXTERNAL_ENDPOINT"] = ext_ep

    if is_workload_a:
        if STUDIO_HDR.exists():
            emb_env["GZ_RENDERING_EMBEDDED_ENV_MAP"] = str(STUDIO_HDR)
            emb_env["GZ_RENDERING_EMBEDDED_IBL_INTENSITY"] = "800.0"
    else:
        if WAREHOUSE_HDR.exists():
            emb_env["GZ_RENDERING_EMBEDDED_ENV_MAP"] = str(WAREHOUSE_HDR)
            emb_env["GZ_RENDERING_EMBEDDED_IBL_INTENSITY"] = "450.0"

    if backend == "bevy" and AGX_LUT.exists():
        emb_env["GZ_RENDERING_EMBEDDED_TONEMAP_LUT"] = str(AGX_LUT)

    return emb_env, gui_ep, ext_gui


def plan_renderer_workers(
    engine: str,
    session: str,
    base_port: int,
    is_workload_a: bool,
    use_gui: bool,
) -> tuple[str, list[str], list[tuple[str, list[str]]]]:
    """Return (primary_endpoint, sensor_endpoints, [(worker_tag, cmd), ...])."""
    primary_ep = f"tcp/127.0.0.1:{base_port}"
    if engine == "inproc_ogre2" or is_embedded_engine(engine):
        return (f"inproc://{session}" if is_embedded_engine(engine) else primary_ep), [], []

    num_sensors = 3 if is_workload_a else 2

    if engine == "remote_ogre2":
        return primary_ep, [], [("primary", build_ogre2_cmd(session, primary_ep, not use_gui))]

    if engine == "remote_ogre2_mw":
        if not use_gui:
            eps = [f"tcp/127.0.0.1:{base_port + i}" for i in range(num_sensors)]
            workers = [(f"ogre2_w{i}", build_ogre2_cmd(session, ep, True)) for i, ep in enumerate(eps)]
            return primary_ep, eps, workers
        sensor_eps = [f"tcp/127.0.0.1:{base_port + 1 + i}" for i in range(num_sensors)]
        workers = [("gui_primary", build_ogre2_cmd(session, primary_ep, False))] + [
            (f"ogre2_s{i}", build_ogre2_cmd(session, ep, True)) for i, ep in enumerate(sensor_eps)
        ]
        return primary_ep, sensor_eps, workers

    if engine in ("remote_filament_low", "remote_filament_medium", "remote_filament_high", "remote_filament_ultra"):
        quality = engine.split("_")[-1]
        return primary_ep, [], [("primary", build_filament_cmd(session, primary_ep, quality, is_workload_a))]

    if engine in (
        "remote_filament_low_mw",
        "remote_filament_medium_mw",
        "remote_filament_high_mw",
        "remote_filament_ultra_mw",
    ):
        quality = engine.split("_")[2]
        if not use_gui:
            eps = [f"tcp/127.0.0.1:{base_port + i}" for i in range(num_sensors)]
            workers = [
                (f"filament_{quality}_w{i}", build_filament_cmd(session, ep, quality, is_workload_a))
                for i, ep in enumerate(eps)
            ]
            return primary_ep, eps, workers
        sensor_eps = [f"tcp/127.0.0.1:{base_port + 1 + i}" for i in range(num_sensors)]
        workers = [("gui_primary", build_filament_cmd(session, primary_ep, quality, is_workload_a))] + [
            (f"filament_{quality}_s{i}", build_filament_cmd(session, ep, quality, is_workload_a))
            for i, ep in enumerate(sensor_eps)
        ]
        return primary_ep, sensor_eps, workers

    if engine in (
        "remote_filament_hybrid_med_low",
        "remote_filament_hybrid_high_low",
        "remote_filament_hybrid_ultra_low",
    ):
        gui_q_map = {
            "remote_filament_hybrid_med_low": "medium",
            "remote_filament_hybrid_high_low": "high",
            "remote_filament_hybrid_ultra_low": "ultra",
        }
        gui_q = gui_q_map[engine]
        sensor_eps = [f"tcp/127.0.0.1:{base_port + 1 + i}" for i in range(num_sensors)]
        workers = [(f"gui_{gui_q}", build_filament_cmd(session, primary_ep, gui_q, is_workload_a))] + [
            (f"sensor_low_{i}", build_filament_cmd(session, ep, "low", is_workload_a))
            for i, ep in enumerate(sensor_eps)
        ]
        return primary_ep, sensor_eps, workers

    if engine in ("remote_bevy_low", "remote_bevy_medium", "remote_bevy_high", "remote_bevy_ultra"):
        quality = engine.split("_")[-1]
        return primary_ep, [], [("primary", build_bevy_cmd(session, primary_ep, quality, is_workload_a))]

    if engine in ("remote_bevy_low_mw", "remote_bevy_medium_mw", "remote_bevy_high_mw", "remote_bevy_ultra_mw"):
        quality = engine.split("_")[2]
        if not use_gui:
            eps = [f"tcp/127.0.0.1:{base_port + i}" for i in range(num_sensors)]
            workers = [(f"bevy_{quality}_w{i}", build_bevy_cmd(session, ep, quality, is_workload_a)) for i, ep in enumerate(eps)]
            return primary_ep, eps, workers
        sensor_eps = [f"tcp/127.0.0.1:{base_port + 1 + i}" for i in range(num_sensors)]
        workers = [("gui_primary", build_bevy_cmd(session, primary_ep, quality, is_workload_a))] + [
            (f"bevy_{quality}_s{i}", build_bevy_cmd(session, ep, quality, is_workload_a)) for i, ep in enumerate(sensor_eps)
        ]
        return primary_ep, sensor_eps, workers

    if engine in ("remote_bevy_hybrid_med_low", "remote_bevy_hybrid_ultra_low"):
        gui_q = "medium" if engine == "remote_bevy_hybrid_med_low" else "ultra"
        sensor_eps = [f"tcp/127.0.0.1:{base_port + 1 + i}" for i in range(num_sensors)]
        workers = [(f"gui_{gui_q}", build_bevy_cmd(session, primary_ep, gui_q, is_workload_a))] + [
            (f"sensor_low_{i}", build_bevy_cmd(session, ep, "low", is_workload_a)) for i, ep in enumerate(sensor_eps)
        ]
        return primary_ep, sensor_eps, workers

    raise ValueError(f"Unsupported engine: {engine}")


def run_single_benchmark(
    workload: str,
    engine: str,
    port: int,
    warmup_sec: float,
    measure_sec: float,
    run_idx: int,
) -> dict:
    is_workload_a = workload.startswith("A_")
    use_gui = workload.endswith("_gui")
    unthrottled = workload == "A_unthrottled"
    rtf_target = 0.0 if unthrottled else 1.0

    session = f"bench_{workload}_{engine}_{os.getpid()}_{run_idx}"
    partition = f"gz_bench_{os.getpid()}_{run_idx}"
    embedded = is_embedded_engine(engine)
    spawn_external_gui = False
    gui_endpoint = ""

    res_paths = [GLTF_DIR, CMP_DIR, UPGRADED_MODELS]
    env = build_base_env(partition, res_paths)

    if embedded:
        emb_env, gui_endpoint, spawn_external_gui = plan_embedded_env(
            engine, session, port, is_workload_a, use_gui
        )
        env.update(emb_env)
        endpoint = emb_env["GZ_RENDERING_REMOTE_ENDPOINT"]
        sensor_endpoints: list[str] = []
        worker_specs: list[tuple[str, list[str]]] = []
    else:
        endpoint, sensor_endpoints, worker_specs = plan_renderer_workers(
            engine, session, port, is_workload_a, use_gui
        )
        gui_endpoint = endpoint
        if engine != "inproc_ogre2":
            env["GZ_RENDERING_REMOTE_SESSION"] = session
            env["GZ_RENDERING_REMOTE_ENDPOINT"] = endpoint
            env["GZ_RENDERING_REMOTE_TRANSPORT"] = "shm"
            if sensor_endpoints:
                env["GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS"] = ",".join(sensor_endpoints)

    with tempfile.TemporaryDirectory(prefix=f"gz_bench_{workload}_{engine}_") as td:
        tmp_dir = Path(td)
        gz_engine_name = "ogre2" if engine == "inproc_ogre2" else "remote"

        if is_workload_a:
            sdf_path = generate_workload_a_sdf(gz_engine_name, rtf_target, tmp_dir / "world.sdf")
            cam_pose = "-3.2 -3.2 1.85 0 0.25 0.785"
            hfov_deg = 60.0
            sensor_topics = [
                "/bench/camera",
                "/bench/rgbd/image",
                "/bench/rgbd/depth_image",
                "/bench/rgbd/points",
                "/bench/lidar/points",
            ]
        else:
            sdf_path = generate_workload_b_sdf(gz_engine_name, rtf_target, tmp_dir / "world.sdf")
            cam_pose = "7.4 -9.2 4.55 0.0 0.21 2.22"
            hfov_deg = math.degrees(1.24)
            sensor_topics = [
                "/bench/rgbd/image",
                "/bench/rgbd/depth_image",
                "/bench/rgbd/points",
                "/bench/lidar/points",
            ]

        gui_cfg: Path | None = None
        if use_gui:
            gui_cfg = generate_gui_config(
                engine, session, gui_endpoint, cam_pose, hfov_deg, tmp_dir / "gui.config"
            )

        # Start subscribers BEFORE launch so Gazebo renders all outputs from frame 1
        # and first-frame probe catches exact cold-start latency.
        first_probe = FirstFrameProbe("/bench/rgbd/image", env)
        stats_mon = WorldStatsMonitor(env)
        rate_mons = {t: TopicRateMonitor(t, env) for t in sensor_topics}

        first_probe.start()
        stats_mon.start()
        for m in rate_mons.values():
            m.start()
        time.sleep(0.35)

        ext_procs: list[tuple[str, subprocess.Popen, Path]] = []
        gz_proc: subprocess.Popen | None = None
        gz_log = tmp_dir / "gz_sim.log"
        vp_probe: ShmViewportProbe | None = (
            ShmViewportProbe(session) if (use_gui and engine != "inproc_ogre2") else None
        )

        def wait_for_ready(log_path: Path, proc: subprocess.Popen, timeout_s: float = 8.0) -> None:
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                if proc.poll() is not None:
                    return
                try:
                    if log_path.exists():
                        txt = log_path.read_text(errors="replace")
                        if "Ready:" in txt or "Listening" in txt:
                            return
                except Exception:
                    pass
                time.sleep(0.02)

        def wait_for_tcp_port(ep: str, proc: subprocess.Popen, timeout_s: float = 12.0) -> None:
            m = re.match(r"^(?:tcp/)?([^:]+):(\d+)$", ep)
            host, tcp_port = (m.group(1), int(m.group(2))) if m else ("127.0.0.1", port)
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                if proc.poll() is not None:
                    return
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.settimeout(0.1)
                try:
                    s.connect((host, tcp_port))
                    s.close()
                    return
                except OSError:
                    s.close()
                    time.sleep(0.05)

        t_launch = time.monotonic()
        try:
            # Launch all renderer worker processes in parallel, then wait for all to be Ready.
            worker_env = dict(env)
            worker_env.pop("GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS", None)
            for tag, srv_cmd in worker_specs:
                wlog = tmp_dir / f"ext_{tag}.log"
                proc = subprocess.Popen(
                    srv_cmd,
                    stdout=open(wlog, "w"),
                    stderr=subprocess.STDOUT,
                    env=worker_env,
                    start_new_session=True,
                )
                ext_procs.append((tag, proc, wlog))
            for _tag, proc, wlog in ext_procs:
                wait_for_ready(wlog, proc)

            gz_cmd = [str(GZ_RUBY), str(GZ_BIN)] if GZ_RUBY.exists() and GZ_BIN.exists() else ["gz"]
            gz_cmd += ["sim", "-r", "--render-engine", gz_engine_name]
            if (not use_gui) or spawn_external_gui:
                gz_cmd.append("-s")
            elif gui_cfg is not None:
                gz_cmd += ["--gui-config", str(gui_cfg)]
            gz_cmd.append(str(sdf_path))

            gz_proc = subprocess.Popen(
                gz_cmd,
                stdout=open(gz_log, "w"),
                stderr=subprocess.STDOUT,
                env=env,
                start_new_session=True,
            )

            if spawn_external_gui and gui_cfg is not None:
                wait_for_tcp_port(gui_endpoint, gz_proc)
                gui_env = dict(env)
                for k in list(gui_env.keys()):
                    if k.startswith("GZ_RENDERING_EMBEDDED_"):
                        gui_env.pop(k, None)
                gui_env["GZ_RENDERING_REMOTE_ENDPOINT"] = gui_endpoint
                gui_env["GZ_RENDERING_REMOTE_SESSION"] = session
                gui_env["GZ_RENDERING_REMOTE_TRANSPORT"] = "shm"
                gui_cmd = [str(GZ_RUBY), str(GZ_BIN)] if GZ_RUBY.exists() and GZ_BIN.exists() else ["gz"]
                gui_cmd += ["sim", "-g", "--gui-config", str(gui_cfg)]
                gui_log = tmp_dir / "ext_gui.log"
                gui_proc = subprocess.Popen(
                    gui_cmd,
                    stdout=open(gui_log, "w"),
                    stderr=subprocess.STDOUT,
                    env=gui_env,
                    start_new_session=True,
                )
                ext_procs.append(("ext_gui", gui_proc, gui_log))

            # Wait for first sensor frame (bounded) so warmup begins only once running
            first_wait_deadline = time.monotonic() + (35.0 if not is_workload_a else 25.0)
            while first_probe.first_ts is None and time.monotonic() < first_wait_deadline:
                if gz_proc.poll() is not None:
                    break
                if any(p.poll() is not None for _, p, _ in ext_procs):
                    break
                time.sleep(0.05)

            startup_s = (
                (first_probe.first_ts - t_launch)
                if first_probe.first_ts is not None
                else float("nan")
            )

            # Warmup phase (allows GI bake, shader compilation, caches to settle)
            time.sleep(warmup_sec)

            # Steady-state measurement window
            t_meas_start = time.monotonic()
            t_meas_end_target = t_meas_start + measure_sec
            if vp_probe is not None:
                vp_probe.sample()

            cpu_samples_total: list[float] = []
            cpu_samples_gz: list[float] = []
            cpu_samples_ext: list[float] = []
            rss_samples_total: list[float] = []
            rss_samples_gz: list[float] = []
            rss_samples_ext: list[float] = []
            footprint_total_mb: float | None = None
            footprint_gz_mb: float | None = None
            footprint_ext_mb: float | None = None
            proc_breakdown_sample: list[dict] = []

            did_footprint = False
            while time.monotonic() < t_meas_end_target:
                gz_pids = get_descendant_pids([gz_proc.pid]) if gz_proc else {}
                ext_pids = (
                    get_descendant_pids([p.pid for _, p, _ in ext_procs])
                    if ext_procs
                    else {}
                )

                gz_cpu = sum(v[0] for v in gz_pids.values())
                ext_cpu = sum(v[0] for v in ext_pids.values())
                gz_rss = sum(v[1] for v in gz_pids.values())
                ext_rss = sum(v[1] for v in ext_pids.values())

                cpu_samples_gz.append(gz_cpu)
                cpu_samples_ext.append(ext_cpu)
                cpu_samples_total.append(gz_cpu + ext_cpu)
                rss_samples_gz.append(gz_rss)
                rss_samples_ext.append(ext_rss)
                rss_samples_total.append(gz_rss + ext_rss)

                if vp_probe is not None:
                    vp_probe.sample()

                # Capture macOS physical memory footprint halfway through steady-state window
                if (not did_footprint) and (time.monotonic() >= t_meas_start + measure_sec * 0.5):
                    did_footprint = True
                    fp_gz = measure_footprint_mb(list(gz_pids.keys()))
                    fp_ext = measure_footprint_mb(list(ext_pids.keys())) if ext_pids else 0.0
                    footprint_gz_mb = fp_gz
                    footprint_ext_mb = fp_ext if ext_pids else 0.0
                    if fp_gz is not None:
                        footprint_total_mb = fp_gz + (fp_ext or 0.0)
                    proc_breakdown_sample = [
                        {"pid": p, "comm": v[2], "cpu": round(v[0], 1), "rss_mb": round(v[1], 1), "group": "gz"}
                        for p, v in gz_pids.items()
                    ] + [
                        {"pid": p, "comm": v[2], "cpu": round(v[0], 1), "rss_mb": round(v[1], 1), "group": "ext"}
                        for p, v in ext_pids.items()
                    ]

                time.sleep(0.5)

            if vp_probe is not None:
                vp_probe.sample()
            t_meas_end = time.monotonic()

            gui_fps, gui_render_ms = vp_probe.summary() if vp_probe is not None else (None, None)

            cum_rtf, mean_inst_rtf, delta_iters = stats_mon.rtf_in_window(t_meas_start, t_meas_end)
            rates = {}
            counts = {}
            for t, mon in rate_mons.items():
                hz, cnt, med_ms = mon.rate_in_window(t_meas_start, t_meas_end)
                rates[t] = round(hz, 2)
                counts[t] = cnt

            cam_hz = rates.get("/bench/camera", 0.0)
            rgbd_rgb_hz = rates.get("/bench/rgbd/image", 0.0)
            rgbd_depth_hz = rates.get("/bench/rgbd/depth_image", 0.0)
            rgbd_pts_hz = rates.get("/bench/rgbd/points", 0.0)
            lidar_hz = rates.get("/bench/lidar/points", 0.0)

            agg_sensor_hz = (cam_hz if is_workload_a else 0.0) + rgbd_rgb_hz + lidar_hz
            eff_ms_per_frame = (1000.0 / agg_sensor_hz) if agg_sensor_hz > 0.01 else float("nan")

            gz_alive = gz_proc.poll() is None if gz_proc else False
            ext_alive = all(p.poll() is None for _, p, _ in ext_procs)

            result = {
                "workload": workload,
                "engine": engine,
                "label": ENGINE_LABELS[engine],
                "worker_count": len(ext_procs),
                "startup_first_frame_s": None if math.isnan(startup_s) else round(startup_s, 2),
                "rtf": round(cum_rtf, 3),
                "rtf_inst_mean": round(mean_inst_rtf, 3),
                "delta_iters": delta_iters,
                "camera_hz": cam_hz if is_workload_a else None,
                "rgbd_rgb_hz": rgbd_rgb_hz,
                "rgbd_depth_hz": rgbd_depth_hz,
                "rgbd_points_hz": rgbd_pts_hz,
                "lidar_hz": lidar_hz,
                "agg_sensor_fps": round(agg_sensor_hz, 2),
                "eff_ms_per_sensor_frame": None if math.isnan(eff_ms_per_frame) else round(eff_ms_per_frame, 2),
                "gui_fps": gui_fps,
                "gui_render_ms": gui_render_ms,
                "cpu_total_pct": round(statistics.mean(cpu_samples_total), 1) if cpu_samples_total else 0.0,
                "cpu_gz_pct": round(statistics.mean(cpu_samples_gz), 1) if cpu_samples_gz else 0.0,
                "cpu_ext_pct": round(statistics.mean(cpu_samples_ext), 1) if cpu_samples_ext else 0.0,
                "rss_total_mb": round(statistics.mean(rss_samples_total), 1) if rss_samples_total else 0.0,
                "rss_peak_mb": round(max(rss_samples_total), 1) if rss_samples_total else 0.0,
                "rss_gz_mb": round(statistics.mean(rss_samples_gz), 1) if rss_samples_gz else 0.0,
                "rss_ext_mb": round(statistics.mean(rss_samples_ext), 1) if rss_samples_ext else 0.0,
                "footprint_total_mb": round(footprint_total_mb, 1) if footprint_total_mb is not None else None,
                "footprint_gz_mb": round(footprint_gz_mb, 1) if footprint_gz_mb is not None else None,
                "footprint_ext_mb": round(footprint_ext_mb, 1) if footprint_ext_mb is not None else None,
                "sample_counts": counts,
                "processes": proc_breakdown_sample,
                "healthy": bool(gz_alive and ext_alive and rgbd_rgb_hz > 0.1 and lidar_hz > 0.1),
            }
            if not result["healthy"]:
                result["gz_log_tail"] = gz_log.read_text(errors="replace")[-1500:] if gz_log.exists() else ""
                ext_tails = []
                for tag, _, wlog in ext_procs:
                    if wlog.exists():
                        ext_tails.append(f"[{tag}] " + wlog.read_text(errors="replace")[-600:])
                result["ext_log_tail"] = "\n".join(ext_tails)[-1800:]
            return result
        finally:
            if vp_probe is not None:
                vp_probe.close()
            kill_process_group(gz_proc)
            for _, p, _ in ext_procs:
                kill_process_group(p)
            first_probe.stop()
            stats_mon.stop()
            for m in rate_mons.values():
                m.stop()
            time.sleep(0.5)


def format_markdown(results: list[dict], meta: dict) -> str:
    lines: list[str] = []
    lines.append(
        f"### Sensor Performance Benchmark ({meta['cpu']}, {meta['ncpu']} cores, "
        f"{meta['ram_gb']} GB RAM, `max_step_size=0.01s`, warmup={meta['warmup_sec']}s, "
        f"window={meta['measure_sec']}s)"
    )
    lines.append("")

    by_wl: dict[str, list[dict]] = {}
    for r in results:
        by_wl.setdefault(r["workload"], []).append(r)

    def fmt(val, suffix: str = "") -> str:
        if val is None:
            return "—"
        return f"{val}{suffix}"

    def fmt_fp(r: dict) -> str:
        if r["footprint_total_mb"] is None:
            return "—"
        return (
            f"{r['footprint_total_mb']:.0f} "
            f"({(r['footprint_gz_mb'] or 0):.0f}+{(r['footprint_ext_mb'] or 0):.0f})"
        )

    def fmt_s(val: float | None) -> str:
        return "—" if val is None else f"{val:.2f}s"

    def fmt_gui(r: dict) -> str:
        fps = r.get("gui_fps")
        ms = r.get("gui_render_ms")
        if fps is None and ms is None:
            return "—"
        if fps is not None and ms is not None:
            return f"{fps:.1f} ({ms:.1f} ms)"
        if fps is not None:
            return f"{fps:.1f}"
        return f"— ({ms:.1f} ms)"

    titles = {
        "A_unthrottled": "Workload A — Unthrottled Headless Max Throughput (`RTF=0.0`, shapes + `DamagedHelmet.glb`: Cam 640×480 @ 30Hz, RGB-D 640×480 @ 30Hz RGB+Depth+Pts, 3D Lidar 640×16 @ 10Hz)",
        "A_headless": "Workload A — Real-Time Headless Server-Only (`RTF=1.0`, same multi-sensor rig)",
        "A_gui": "Workload A — Real-Time Server + Live Gazebo GUI (`RTF=1.0`, `MinimalScene` 1280×780 + same multi-sensor rig)",
        "B_gui": "Workload B — Heavy Multi-Asset `01_warehouse_intralogistics` + Live Gazebo GUI (`RTF=1.0`, 487k tris + RGB-D 640×480 @ 30Hz RGB+Depth+Pts + 3D Lidar 640×16 @ 10Hz)",
    }

    for wl in ALL_WORKLOADS:
        rows = by_wl.get(wl)
        if not rows:
            continue
        lines.append(f"#### {titles.get(wl, wl)}")
        if wl == "A_unthrottled":
            lines.append(
                "| Engine | Max RTF | Cam Hz | RGB-D (RGB/Depth/Pts) Hz | Lidar Hz | Agg Sensor FPS | Eff. ms/Sensor | CPU % (gz+ext) | RSS MB (gz+ext) | Phys Footprint MB (gz+ext) | 1st Frame |"
            )
            lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
            for r in rows:
                rgbd_s = f"{r['rgbd_rgb_hz']:.1f} / {r['rgbd_depth_hz']:.1f} / {r['rgbd_points_hz']:.1f}"
                cpu_s = f"{r['cpu_total_pct']:.0f}% ({r['cpu_gz_pct']:.0f}+{r['cpu_ext_pct']:.0f})"
                rss_s = f"{r['rss_total_mb']:.0f} ({r['rss_gz_mb']:.0f}+{r['rss_ext_mb']:.0f})"
                lines.append(
                    f"| {r['label']} | **{r['rtf']:.2f}x** | {r['camera_hz']:.1f} | {rgbd_s} | "
                    f"{r['lidar_hz']:.1f} | **{r['agg_sensor_fps']:.1f}** | {fmt(r['eff_ms_per_sensor_frame'], ' ms')} | "
                    f"{cpu_s} | {rss_s} | {fmt_fp(r)} | {fmt_s(r['startup_first_frame_s'])} |"
                )
        elif wl == "A_headless":
            lines.append(
                "| Engine | RTF | Cam Hz (30) | RGB-D (RGB/Depth/Pts, 30) Hz | Lidar Hz (10) | CPU % (gz+ext) | RSS MB (gz+ext) | Phys Footprint MB (gz+ext) | 1st Frame |"
            )
            lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---:|")
            for r in rows:
                rgbd_s = f"{r['rgbd_rgb_hz']:.1f} / {r['rgbd_depth_hz']:.1f} / {r['rgbd_points_hz']:.1f}"
                cpu_s = f"{r['cpu_total_pct']:.0f}% ({r['cpu_gz_pct']:.0f}+{r['cpu_ext_pct']:.0f})"
                rss_s = f"{r['rss_total_mb']:.0f} ({r['rss_gz_mb']:.0f}+{r['rss_ext_mb']:.0f})"
                lines.append(
                    f"| {r['label']} | {r['rtf']*100:.1f}% | {r['camera_hz']:.1f} | {rgbd_s} | "
                    f"{r['lidar_hz']:.1f} | {cpu_s} | {rss_s} | {fmt_fp(r)} | {fmt_s(r['startup_first_frame_s'])} |"
                )
        elif wl == "A_gui":
            lines.append(
                "| Engine | RTF | GUI FPS (ms) | Cam Hz (30) | RGB-D (RGB/Depth/Pts, 30) Hz | Lidar Hz (10) | CPU % (gz+ext) | RSS MB (gz+ext) | Phys Footprint MB (gz+ext) | 1st Frame |"
            )
            lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
            for r in rows:
                rgbd_s = f"{r['rgbd_rgb_hz']:.1f} / {r['rgbd_depth_hz']:.1f} / {r['rgbd_points_hz']:.1f}"
                cpu_s = f"{r['cpu_total_pct']:.0f}% ({r['cpu_gz_pct']:.0f}+{r['cpu_ext_pct']:.0f})"
                rss_s = f"{r['rss_total_mb']:.0f} ({r['rss_gz_mb']:.0f}+{r['rss_ext_mb']:.0f})"
                lines.append(
                    f"| {r['label']} | {r['rtf']*100:.1f}% | {fmt_gui(r)} | {r['camera_hz']:.1f} | {rgbd_s} | "
                    f"{r['lidar_hz']:.1f} | {cpu_s} | {rss_s} | {fmt_fp(r)} | {fmt_s(r['startup_first_frame_s'])} |"
                )
        else:
            lines.append(
                "| Engine | RTF | GUI FPS (ms) | RGB-D (RGB/Depth/Pts, 30) Hz | Lidar Hz (10) | CPU % (gz+ext) | RSS MB (gz+ext) | Phys Footprint MB (gz+ext) | 1st Frame |"
            )
            lines.append("|---|---:|---:|---:|---:|---:|---:|---:|---:|")
            for r in rows:
                rgbd_s = f"{r['rgbd_rgb_hz']:.1f} / {r['rgbd_depth_hz']:.1f} / {r['rgbd_points_hz']:.1f}"
                cpu_s = f"{r['cpu_total_pct']:.0f}% ({r['cpu_gz_pct']:.0f}+{r['cpu_ext_pct']:.0f})"
                rss_s = f"{r['rss_total_mb']:.0f} ({r['rss_gz_mb']:.0f}+{r['rss_ext_mb']:.0f})"
                lines.append(
                    f"| {r['label']} | {r['rtf']*100:.1f}% | {fmt_gui(r)} | {rgbd_s} | "
                    f"{r['lidar_hz']:.1f} | {cpu_s} | {rss_s} | {fmt_fp(r)} | {fmt_s(r['startup_first_frame_s'])} |"
                )
        lines.append("")
    return "\n".join(lines)


def main() -> None:
    ap = argparse.ArgumentParser(description="Benchmark remote vs in-process Ogre2 sensors.")
    ap.add_argument(
        "--workloads",
        nargs="+",
        choices=ALL_WORKLOADS,
        default=ALL_WORKLOADS,
        help="Workloads to run (default: all 4)",
    )
    ap.add_argument(
        "--engines",
        nargs="+",
        choices=ALL_ENGINES,
        default=None,
        help="Engines to benchmark (default: 8 single-worker engines, or matrix with --multi-worker / --compare-4)",
    )
    ap.add_argument(
        "--multi-worker",
        action="store_true",
        help="Run the multi-worker & hybrid GUI+sensor benchmark matrix across selected workloads",
    )
    ap.add_argument(
        "--compare-4",
        action="store_true",
        help="Run the full 4-engine head-to-head comparison matrix (In-Process Ogre2, Remote Ogre2 1w/3w, Remote Filament 1w/3w/hybrid, Remote Bevy 1w/3w/hybrid)",
    )
    ap.add_argument(
        "--compare-embedded",
        action="store_true",
        help="Run the head-to-head Legacy In-Process Ogre2 vs Inter-Process vs Intra-Process Embedded (1w, 3w, hybrid, local 1-proc GUI & external gz sim -g) matrix",
    )
    ap.add_argument("--warmup", type=float, default=5.0, help="Warmup seconds after first frame (default: 5.0)")
    ap.add_argument("--warehouse-warmup", type=float, default=7.0, help="Warmup seconds for Workload B (default: 7.0)")
    ap.add_argument("--duration", type=float, default=10.0, help="Measurement window seconds (default: 10.0)")
    ap.add_argument("--base-port", type=int, default=17620, help="Starting Zenoh TCP port (default: 17620)")
    ap.add_argument("--json-out", default="", help="Optional path to save raw JSON results")
    ap.add_argument("--md-out", default="", help="Optional path to save Markdown report")
    args = ap.parse_args()

    def sysctl_str(key: str, default: str = "") -> str:
        try:
            return subprocess.check_output(["sysctl", "-n", key], text=True).strip()
        except Exception:
            return default

    cpu_brand = sysctl_str("machdep.cpu.brand_string", "Unknown CPU")
    ncpu = int(sysctl_str("hw.ncpu", "0") or "0")
    ram_gb = round(int(sysctl_str("hw.memsize", "0") or "0") / (1024**3))

    run_plan: list[tuple[str, str]] = []
    for wl in args.workloads:
        if args.engines is not None:
            wl_engines = args.engines
        elif args.compare_embedded:
            wl_engines = COMPARE_EMBEDDED_MATRIX[wl]
        elif args.compare_4:
            wl_engines = COMPARE_4_MATRIX[wl]
        elif args.multi_worker:
            wl_engines = MULTI_WORKER_MATRIX[wl]
        else:
            wl_engines = DEFAULT_ENGINES
        for eng in wl_engines:
            run_plan.append((wl, eng))

    meta = {
        "cpu": cpu_brand,
        "ncpu": ncpu,
        "ram_gb": ram_gb,
        "warmup_sec": args.warmup,
        "warehouse_warmup_sec": args.warehouse_warmup,
        "measure_sec": args.duration,
        "workloads": args.workloads,
        "engines": sorted({e for _, e in run_plan}),
        "multi_worker": args.multi_worker,
        "compare_4": args.compare_4,
        "compare_embedded": args.compare_embedded,
    }

    results: list[dict] = []
    total_runs = len(run_plan)
    for run_idx, (wl, eng) in enumerate(run_plan):
        w_sec = args.warehouse_warmup if wl == "B_gui" else args.warmup
        port = args.base_port + run_idx * 6
        print(
            f"[{run_idx + 1}/{total_runs}] "
            f"Running {wl} | {ENGINE_LABELS[eng]} (base_port={port}, warmup={w_sec}s, measure={args.duration}s)...",
            flush=True,
        )
        res = run_single_benchmark(wl, eng, port, w_sec, args.duration, run_idx)
        results.append(res)
        status = "OK" if res["healthy"] else "WARN/UNHEALTHY"
        gui_str = (
            f" | GUI={res['gui_fps']}fps({res['gui_render_ms']}ms)"
            if res.get("gui_fps") is not None
            else ""
        )
        print(
            f"  -> {status}: RTF={res['rtf']:.2f}{gui_str} | "
            f"Cam={res['camera_hz']} | RGBD={res['rgbd_rgb_hz']}/{res['rgbd_depth_hz']}/{res['rgbd_points_hz']} | "
            f"Lidar={res['lidar_hz']} | CPU={res['cpu_total_pct']}% | "
            f"RSS={res['rss_total_mb']}MB | FP={res['footprint_total_mb']}MB | "
            f"1st={res['startup_first_frame_s']}s",
            flush=True,
        )
        if not res["healthy"]:
            print("  [gz_log_tail]", res.get("gz_log_tail", "")[-400:], flush=True)
            print("  [ext_log_tail]", res.get("ext_log_tail", "")[-400:], flush=True)

    md = format_markdown(results, meta)
    print("\n" + md)

    if args.json_out:
        out_p = Path(args.json_out)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps({"meta": meta, "results": results}, indent=2), encoding="utf-8")
        print(f"Saved JSON to {out_p}", flush=True)
    if args.md_out:
        out_m = Path(args.md_out)
        out_m.parent.mkdir(parents=True, exist_ok=True)
        out_m.write_text(md, encoding="utf-8")
        print(f"Saved Markdown to {out_m}", flush=True)


if __name__ == "__main__":
    main()
