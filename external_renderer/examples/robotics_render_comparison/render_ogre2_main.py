#!/usr/bin/env python3
"""Render all 4 robotics comparison scenes in Ogre2 using the clean `main`-branch worktree overlay."""
from __future__ import annotations

import argparse
import glob
import json
import os
import shutil
import signal
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
EXT_DIR = ROOT.parent.parent
WS_ROOT = EXT_DIR.parent.parent.parent
SCENES_JSON = ROOT / "scenes" / "scenes.json"
OUT_DIR = ROOT / "renders" / "ogre2"
LOG_DIR = ROOT / "logs" / "ogre2"
UPGRADED = str(EXT_DIR / "warehouse_case_study" / "study" / "upgraded_models")
OGRE_PREFIX = os.environ.get("GZ_OGRE_OGRE_PREFIX", str(WS_ROOT.parent / "rotary-worktrees" / "install_ogre_main"))


def render_one(sc: dict):
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    sid = sc["id"]
    out_png = OUT_DIR / f"{sid}.png"
    if out_png.exists():
        out_png.unlink()

    world_name = sid.split("_", 1)[1]
    frame_dir = Path(f"/tmp/gz_cmp_frames_{world_name}")
    if frame_dir.exists():
        shutil.rmtree(frame_dir)

    env_prefix = (
        f'export PATH="{WS_ROOT}/.pixi/envs/default/bin:{WS_ROOT}/install/bin:/opt/homebrew/bin:$HOME/.local/bin:$PATH"; '
        'export GZ_IP=127.0.0.1; '
        f'export GZ_SIM_RESOURCE_PATH="{ROOT}:{UPGRADED}:${{GZ_SIM_RESOURCE_PATH:-}}"; '
        f'set +u; if [ -f {WS_ROOT}/install/setup.sh ]; then source {WS_ROOT}/install/setup.sh; fi; set -u; '
        f'export GZ_RENDERING_INSTALL_PREFIX="{OGRE_PREFIX}"; '
        f'export GZ_RENDERING_PLUGIN_PATH="{OGRE_PREFIX}/lib/gz-rendering/engine-plugins"; '
        f'export GZ_RENDERING_RESOURCE_PATH="{OGRE_PREFIX}/share/gz/gz-rendering"; '
        f'export DYLD_LIBRARY_PATH="{OGRE_PREFIX}/lib:${{DYLD_LIBRARY_PATH:-}}"; '
    )

    gz_ruby = f"{WS_ROOT}/.pixi/envs/default/bin/ruby {WS_ROOT}/install/bin/gz" if (WS_ROOT / ".pixi/envs/default/bin/ruby").exists() else "gz"
    sub_cmd = ["/bin/zsh", "-c", env_prefix + f'exec {gz_ruby} topic -e -n 10 -t /eval_camera >/dev/null 2>&1']
    gz_cmd = [
        "/bin/zsh", "-c",
        env_prefix + f'exec {gz_ruby} sim -s -r -v 3 --iterations 45 --render-engine-server ogre2 "{sc["sdf"]}"',
    ]

    log_path = LOG_DIR / f"{sid}.log"
    print(f"\n[ogre2-main] === Rendering {sid} ===", flush=True)
    t0 = time.monotonic()

    sub_proc = subprocess.Popen(sub_cmd, start_new_session=True)
    time.sleep(0.5)
    with log_path.open("w", encoding="utf-8") as log_f:
        gz_proc = subprocess.Popen(gz_cmd, stdout=log_f, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            gz_proc.wait(timeout=120)
        except subprocess.TimeoutExpired:
            print(f"[ogre2-main] TIMEOUT on {sid}!", flush=True)
            os.killpg(os.getpgid(gz_proc.pid), signal.SIGKILL)
        finally:
            if sub_proc.poll() is None:
                try:
                    os.killpg(os.getpgid(sub_proc.pid), signal.SIGTERM)
                except ProcessLookupError:
                    pass
            time.sleep(0.2)
            if sub_proc.poll() is None:
                try:
                    os.killpg(os.getpgid(sub_proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass

    pngs = sorted(glob.glob(str(frame_dir / "*.png")))
    dt = time.monotonic() - t0
    if pngs:
        shutil.copy2(pngs[-1], out_png)
        print(f"[ogre2-main] Saved {out_png} ({out_png.stat().st_size // 1024} KB, {len(pngs)} frames) in {dt:.1f}s", flush=True)
    else:
        print(f"[ogre2-main] ERROR: no frames in {frame_dir}! Check {log_path}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default=None)
    args = ap.parse_args()

    manifest = json.loads(SCENES_JSON.read_text(encoding="utf-8"))
    for _s in manifest:
        for _k in ("sdf", "hdr", "filament_hdr", "bevy_tonemap_lut"):
            if _s.get(_k) and not Path(_s[_k]).is_absolute():
                _s[_k] = str((ROOT / _s[_k]).resolve())
    for sc in manifest:
        if args.scene and sc["id"] != args.scene:
            continue
        render_one(sc)


if __name__ == "__main__":
    main()
