#!/usr/bin/env python3
"""Render all 4 robotics comparison scenes in Bevy 0.19 (ExternalRendererSystem + gz_bevy_renderer)."""
from __future__ import annotations

import argparse
import json
import os
import re
import signal
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
EXT_DIR = ROOT.parent.parent
WS_ROOT = EXT_DIR.parent.parent.parent
SCENES_JSON = ROOT / "scenes" / "scenes.json"
OUT_DIR = ROOT / "renders" / "bevy"
LOG_DIR = ROOT / "logs" / "bevy"
UPGRADED = str(EXT_DIR / "warehouse_case_study" / "study" / "upgraded_models")
BEVY_BIN = EXT_DIR / "bevy_renderer" / "target" / "release" / "gz_bevy_renderer"


def make_bevy_sdf(sc: dict, session: str, endpoint: str) -> Path:
    xml = Path(sc["sdf"]).read_text(encoding="utf-8")
    # Strip gz-sim-sensors-system so gz sim does not initialize ogre2
    xml = re.sub(
        r'\s*<plugin\s+filename="gz-sim-sensors-system"[\s\S]*?</plugin>',
        "",
        xml,
    )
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
    tmp = Path(f"/tmp/gz_cmp_bevy_{sc['id']}.sdf")
    tmp.write_text(xml, encoding="utf-8")
    return tmp


def render_one(sc: dict, port: int, preset: str, frames: int):
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    sid = sc["id"]
    out_png = OUT_DIR / f"{sid}.png"
    if out_png.exists():
        out_png.unlink()

    session = f"cmp_{sid}"
    endpoint = f"tcp/127.0.0.1:{port}"
    tmp_sdf = make_bevy_sdf(sc, session, endpoint)

    cam_vals = sc["camera_pose"].split()
    bevy_log = (LOG_DIR / f"{sid}_bevy.log").open("w", encoding="utf-8")
    gz_log = (LOG_DIR / f"{sid}_gz.log").open("w", encoding="utf-8")

    bevy_cmd = [
        str(BEVY_BIN),
        "--session", session,
        "--endpoint", endpoint,
        "--width", "1280",
        "--height", "720",
        "--preset", preset,
        "--screenshot", str(out_png),
        "--screenshot-after-frames", str(frames),
        "--exit-after-screenshot",
        "--camera-pose", *cam_vals[:6],
        "--camera-hfov", str(sc["hfov"]),
        "--exposure-ev", str(sc.get("bevy_exposure_ev", 9.7)),
        "--gi", str(sc.get("bevy_gi", "on")),
    ]
    if "bevy_bloom" in sc:
        bevy_cmd += ["--bloom", str(sc["bevy_bloom"])]
    if sc.get("bevy_tonemap_lut"):
        bevy_cmd += ["--tonemap-lut", str(sc["bevy_tonemap_lut"])]
    if "sun_angle_deg" in sc:
        bevy_cmd += ["--sun-angular-diameter", str(sc["sun_angle_deg"])]
    if "bevy_sun_shadow_samples" in sc:
        bevy_cmd += ["--sun-shadow-samples", str(sc["bevy_sun_shadow_samples"])]

    gz_cmd = [
        "/bin/zsh", "-c",
        (
            f'export PATH="{WS_ROOT}/.pixi/envs/default/bin:{WS_ROOT}/install/bin:/opt/homebrew/bin:$HOME/.local/bin:$PATH"; '
            'export GZ_IP=127.0.0.1; '
            f'export GZ_SIM_RESOURCE_PATH="{ROOT}:{UPGRADED}:${{GZ_SIM_RESOURCE_PATH:-}}"; '
            f'export GZ_EXT_RENDER_SESSION="{session}"; '
            f'export GZ_EXT_RENDER_ENDPOINT="{endpoint}"; '
            f'set +u; if [ -f {WS_ROOT}/install/setup.sh ]; then source {WS_ROOT}/install/setup.sh; fi; set -u; '
            f'export GZ_SIM_SYSTEM_PLUGIN_PATH="{EXT_DIR}/build:${{GZ_SIM_SYSTEM_PLUGIN_PATH:-}}"; '
            f'exec gz sim -s -r -v 2 "{tmp_sdf}"'
        ),
    ]

    print(f"\n[bevy] === Rendering {sid} (preset={preset}, port={port}) ===", flush=True)
    t0 = time.monotonic()

    gz_proc = subprocess.Popen(gz_cmd, stdout=gz_log, stderr=subprocess.STDOUT, start_new_session=True)
    time.sleep(2.5)
    bevy_proc = subprocess.Popen(bevy_cmd, stdout=bevy_log, stderr=subprocess.STDOUT, start_new_session=True)

    try:
        bevy_proc.wait(timeout=120)
    except subprocess.TimeoutExpired:
        print(f"[bevy] TIMEOUT on {sid}!", flush=True)
        os.killpg(os.getpgid(bevy_proc.pid), signal.SIGKILL)
    finally:
        for p in (bevy_proc, gz_proc):
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGTERM)
                except ProcessLookupError:
                    pass
        time.sleep(0.5)
        for p in (bevy_proc, gz_proc):
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
        bevy_log.close()
        gz_log.close()

    dt = time.monotonic() - t0
    if out_png.exists() and out_png.stat().st_size > 1000:
        print(f"[bevy] Saved {out_png} ({out_png.stat().st_size // 1024} KB) in {dt:.1f}s", flush=True)
    else:
        print(f"[bevy] ERROR: {out_png} not created! Check {LOG_DIR / f'{sid}_bevy.log'}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default=None)
    ap.add_argument("--preset", default="ssao")
    ap.add_argument("--frames", type=int, default=120)
    args = ap.parse_args()

    manifest = json.loads(SCENES_JSON.read_text(encoding="utf-8"))
    for _s in manifest:
        for _k in ("sdf", "hdr", "filament_hdr", "bevy_tonemap_lut"):
            if _s.get(_k) and not Path(_s[_k]).is_absolute():
                _s[_k] = str((ROOT / _s[_k]).resolve())
    for idx, sc in enumerate(manifest):
        if args.scene and sc["id"] != args.scene:
            continue
        render_one(sc, port=17510 + idx, preset=args.preset, frames=args.frames)


if __name__ == "__main__":
    main()
