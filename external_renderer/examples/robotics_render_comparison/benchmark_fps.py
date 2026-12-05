#!/usr/bin/env python3
"""Benchmark steady-state 1280x720 frame time & FPS across Ogre2, Filament (medium/high/ultra), and Bevy 0.20.

Also computes sRGB MAE vs Blender 5.0 Cycles for Filament medium/high/ultra and Bevy (samples=1 vs 5)
so visual fidelity can be weighed directly against interactive frame rate.
"""
from __future__ import annotations

import glob
import json
import os
import re
import shutil
import signal
import statistics
import subprocess
import tempfile
import time
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
EXT_DIR = ROOT.parent.parent
WS_ROOT = EXT_DIR.parent.parent.parent
SCENES_JSON = ROOT / "scenes" / "scenes.json"
REF_DIR = ROOT / "renders" / "blender_cycles"
UPGRADED = str(EXT_DIR / "warehouse_case_study" / "study" / "upgraded_models")
FIL_PREFIX = os.environ.get("GZ_FILAMENT_PREFIX", str(WS_ROOT.parent / "rotary-worktrees" / "install_filament"))
OGRE_PREFIX = os.environ.get("GZ_OGRE_OGRE_PREFIX", str(WS_ROOT.parent / "rotary-worktrees" / "install_ogre_main"))
BEVY_BIN = EXT_DIR / "bevy_renderer" / "target" / "release" / "gz_bevy_renderer"
GZ_RUBY = f"{WS_ROOT}/.pixi/envs/default/bin/ruby {WS_ROOT}/install/bin/gz" if (WS_ROOT / ".pixi/envs/default/bin/ruby").exists() else "gz"
FFMPEG = str(WS_ROOT / ".pixi/envs/default/bin/ffmpeg") if (WS_ROOT / ".pixi/envs/default/bin/ffmpeg").exists() else "ffmpeg"
OUT_JSON = ROOT / "report" / "benchmark_fps.json"


def load_rgb(png: Path) -> np.ndarray:
    cmd = [FFMPEG, "-v", "error", "-i", str(png), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"]
    raw = subprocess.check_output(cmd)
    return np.frombuffer(raw, dtype=np.uint8).astype(np.float32).reshape(720, 1280, 3) / 255.0


def mae_vs_ref(sid: str, png: Path) -> float:
    ref = load_rgb(REF_DIR / f"{sid}.png")
    cand = load_rgb(png)
    return float(np.mean(np.abs(cand - ref)))


def make_unthrottled_sdf(sc: dict, tmp_dir: Path, save_dir: Path | None) -> Path:
    xml = Path(sc["sdf"]).read_text(encoding="utf-8")
    # Unthrottle sim clock so render loop runs as fast as the GPU allows (1 camera frame per 10ms step).
    xml = re.sub(r"<real_time_factor>[^<]+</real_time_factor>", "<real_time_factor>0.0</real_time_factor>", xml)
    xml = re.sub(r"<update_rate>[^<]+</update_rate>", "<update_rate>100</update_rate>", xml)
    if save_dir is None:
        xml = re.sub(r"<save\s+enabled=\"true\">.*?</save>", "", xml, flags=re.DOTALL)
    else:
        xml = re.sub(
            r"<save\s+enabled=\"true\">.*?</save>",
            f'<save enabled="true"><path>{save_dir}</path></save>',
            xml,
            flags=re.DOTALL,
        )
    out = tmp_dir / f"{sc['id']}_bench.sdf"
    out.write_text(xml, encoding="utf-8")
    return out


def bench_filament_one(sc: dict, preset: str, tmp_dir: Path, capture_png: Path | None) -> dict:
    sid = sc["id"]
    save_dir = (tmp_dir / f"frames_{sid}_{preset}") if capture_png else None
    if save_dir and save_dir.exists():
        shutil.rmtree(save_dir)
    sdf = make_unthrottled_sdf(sc, tmp_dir, save_dir=None)

    env_prefix = (
        f'export PATH="{WS_ROOT}/.pixi/envs/default/bin:{WS_ROOT}/install/bin:/opt/homebrew/bin:$HOME/.local/bin:$PATH"; '
        'export GZ_IP=127.0.0.1; '
        f'export GZ_SIM_RESOURCE_PATH="{ROOT}:{UPGRADED}:${{GZ_SIM_RESOURCE_PATH:-}}"; '
        f'set +u; if [ -f {WS_ROOT}/install/setup.sh ]; then source {WS_ROOT}/install/setup.sh; fi; set -u; '
        f'export GZ_RENDERING_INSTALL_PREFIX="{FIL_PREFIX}"; '
        f'export GZ_RENDERING_PLUGIN_PATH="{FIL_PREFIX}/lib/gz-rendering/engine-plugins"; '
        f'export GZ_RENDERING_RESOURCE_PATH="{FIL_PREFIX}/share/gz/gz-rendering"; '
        f'export GZ_RENDERING_FILAMENT_RESOURCE_PATH="{FIL_PREFIX}/share/gz/gz-rendering/filament/media"; '
        f'export DYLD_LIBRARY_PATH="{FIL_PREFIX}/lib:${{DYLD_LIBRARY_PATH:-}}"; '
    )
    fil_hdr = sc.get("filament_hdr", sc["hdr"])
    hdr_env = (
        f'export GZ_FILAMENT_SKY_HDR="{fil_hdr}"; '
        if sc["has_sky"]
        else f'export GZ_FILAMENT_IBL_HDR="{fil_hdr}"; '
    )
    fil_env = (
        f'export GZ_FILAMENT_QUALITY_PRESET="{preset}"; '
        'export GZ_FILAMENT_TONEMAPPER="agx"; '
        f'export GZ_FILAMENT_IBL_INTENSITY="{sc["filament_ibl_intensity"]}"; '
        f'export GZ_FILAMENT_EXPOSURE="{sc.get("filament_exposure", 1.0)}"; '
        'export GZ_FILAMENT_SENSOR_TONEMAP=1; '
        'export GZ_FILAMENT_SSR=0; '
        'export GZ_FILAMENT_LOG_FRAMETIME=1; '
        + hdr_env
    )
    if sid == "01_warehouse_intralogistics":
        fil_env += (
            'export GZ_FILAMENT_SPOT_BULB_RADIUS=0.45; '
            'export GZ_FILAMENT_PENUMBRA_SCALE=1.4; '
            'export GZ_FILAMENT_BLOOM_STRENGTH=0.06; '
        )

    n_iters = 40
    sub_cmd = ["/bin/zsh", "-c", env_prefix + f'exec {GZ_RUBY} topic -e -n {n_iters} -t /eval_camera >/dev/null 2>&1']
    gz_cmd = [
        "/bin/zsh", "-c",
        env_prefix + fil_env + f'exec {GZ_RUBY} sim -s -r -v 3 --iterations {n_iters} --render-engine-server filament "{sdf}"',
    ]

    sub = subprocess.Popen(sub_cmd, start_new_session=True)
    time.sleep(0.4)
    try:
        proc = subprocess.run(gz_cmd, capture_output=True, text=True, timeout=180)
        log = proc.stdout + "\n" + proc.stderr
    finally:
        for sig in (signal.SIGTERM, signal.SIGKILL):
            if sub.poll() is None:
                try:
                    os.killpg(os.getpgid(sub.pid), sig)
                except ProcessLookupError:
                    pass
                time.sleep(0.15)

    times = [float(m.group(1)) for m in re.finditer(r"\[FilamentFrameTime\][^\n]*?ms=([0-9.]+)", log)]
    steady = times[8:] if len(times) > 12 else times[3:]
    med_ms = statistics.median(steady) if steady else float("nan")
    mean_ms = statistics.mean(steady) if steady else float("nan")
    p95_ms = sorted(steady)[int(0.95 * (len(steady) - 1))] if steady else float("nan")

    # Optionally render one frame to PNG to measure MAE vs Cycles
    mae = None
    if capture_png is not None:
        if preset == "ultra":
            mae = mae_vs_ref(sid, ROOT / "renders" / "filament" / f"{sid}.png")
        else:
            sdf_cap = make_unthrottled_sdf(sc, tmp_dir, save_dir=save_dir)
            sub2 = subprocess.Popen(
                ["/bin/zsh", "-c", env_prefix + f'exec {GZ_RUBY} topic -e -n 12 -t /eval_camera >/dev/null 2>&1'],
                start_new_session=True,
            )
            time.sleep(0.3)
            try:
                subprocess.run(
                    ["/bin/zsh", "-c", env_prefix + fil_env + f'exec {GZ_RUBY} sim -s -r -v 2 --iterations 15 --render-engine-server filament "{sdf_cap}"'],
                    capture_output=True, text=True, timeout=120,
                )
            finally:
                for sig in (signal.SIGTERM, signal.SIGKILL):
                    if sub2.poll() is None:
                        try:
                            os.killpg(os.getpgid(sub2.pid), sig)
                        except ProcessLookupError:
                            pass
                        time.sleep(0.1)
            pngs = sorted(glob.glob(str(save_dir / "*.png")))
            if pngs:
                shutil.copy2(pngs[-1], capture_png)
                mae = mae_vs_ref(sid, capture_png)

    res = {
        "n_frames": len(times),
        "steady_frames": len(steady),
        "median_ms": round(med_ms, 2),
        "mean_ms": round(mean_ms, 2),
        "p95_ms": round(p95_ms, 2),
        "fps": round(1000.0 / med_ms, 1) if med_ms > 0 else 0.0,
    }
    if mae is not None:
        res["mae"] = round(mae, 4)
    return res


def bench_ogre2_one(sc: dict, tmp_dir: Path) -> dict:
    """Measure Ogre2 steady-state render rate via unthrottled 100 Hz sensor camera (no PNG saving)."""
    sdf = make_unthrottled_sdf(sc, tmp_dir, save_dir=None)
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

    def run_n(n_iters: int) -> float:
        # Time wall clock of gz sim running n_iters (each iteration renders 1 camera frame when subscribed).
        sub = subprocess.Popen(
            ["/bin/zsh", "-c", env_prefix + f'exec {GZ_RUBY} topic -e -n {n_iters + 5} -t /eval_camera >/dev/null 2>&1'],
            start_new_session=True,
        )
        time.sleep(0.4)
        t0 = time.monotonic()
        try:
            subprocess.run(
                ["/bin/zsh", "-c", env_prefix + f'exec {GZ_RUBY} sim -s -r -v 1 --iterations {n_iters} --render-engine-server ogre2 "{sdf}"'],
                capture_output=True, text=True, timeout=120,
            )
            return time.monotonic() - t0
        finally:
            for sig in (signal.SIGTERM, signal.SIGKILL):
                if sub.poll() is None:
                    try:
                        os.killpg(os.getpgid(sub.pid), sig)
                    except ProcessLookupError:
                        pass
                    time.sleep(0.1)

    t_short = run_n(20)
    t_long = run_n(120)
    ms = max(0.1, (t_long - t_short) * 1000.0 / 100.0)
    return {
        "t20_s": round(t_short, 3),
        "t120_s": round(t_long, 3),
        "median_ms": round(ms, 2),
        "fps": round(1000.0 / ms, 1),
        "mae": round(mae_vs_ref(sc["id"], ROOT / "renders" / "ogre2" / f"{sc['id']}.png"), 4),
    }


def make_bevy_sdf(sc: dict, session: str, endpoint: str, tmp_dir: Path) -> Path:
    xml = Path(sc["sdf"]).read_text(encoding="utf-8")
    xml = re.sub(r'\s*<plugin\s+filename="gz-sim-sensors-system"[\s\S]*?</plugin>', "", xml)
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
    out = tmp_dir / f"{sc['id']}_bevy.sdf"
    out.write_text(xml, encoding="utf-8")
    return out


def parse_bevy_ts(line: str) -> float:
    clean = re.sub(r"\x1b\[[0-9;]*m", "", line)
    m = re.search(r"(\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}\.\d+)Z", clean)
    if not m:
        return 0.0
    dt = datetime.fromisoformat(m.group(1))
    return dt.timestamp()


def bench_bevy_one(
    sc: dict,
    sun_samples: int,
    port: int,
    tmp_dir: Path,
    capture_png: Path | None,
    width: int = 1280,
    height: int = 720,
    preset: str = "ssao",
) -> dict:
    """Measure uncapped (--fps 240) steady-state Bevy frame time via delta(180 frames - 30 frames)."""
    sid = sc["id"]
    session = f"bench_{sid}_{preset}_s{sun_samples}_{width}"
    endpoint = f"tcp/127.0.0.1:{port}"
    sdf = make_bevy_sdf(sc, session, endpoint, tmp_dir)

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
            f'exec gz sim -s -r -v 1 "{sdf}"'
        ),
    ]
    gz_proc = subprocess.Popen(gz_cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    time.sleep(2.2)

    cam_vals = sc["camera_pose"].split()

    def run_bevy(n_frames: int, out_png: Path) -> tuple[float, int]:
        cmd = [
            str(BEVY_BIN),
            "--session", session,
            "--endpoint", endpoint,
            "--width", str(width),
            "--height", str(height),
            "--fps", "240",
            "--preset", preset,
            "--screenshot", str(out_png),
            "--screenshot-after-frames", str(n_frames),
            "--exit-after-screenshot",
            "--camera-pose", *cam_vals[:6],
            "--camera-hfov", str(sc["hfov"]),
            "--exposure-ev", str(sc.get("bevy_exposure_ev", 9.7)),
            "--gi", str(sc.get("bevy_gi", "on")),
            "--bloom", str(sc.get("bevy_bloom", "off")),
            "--tonemap-lut", str(sc["bevy_tonemap_lut"]),
            "--sun-angular-diameter", str(sc.get("sun_angle_deg", 1.8)),
            "--sun-shadow-samples", str(sun_samples),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
        log = res.stdout + "\n" + res.stderr
        t_bake = 0.0
        t_shot = 0.0
        bake_ms = 0
        for line in log.splitlines():
            if "Baked global illumination:" in line:
                t_bake = parse_bevy_ts(line)
                m = re.search(r"total (\d+) ms", line)
                if m:
                    bake_ms = int(m.group(1))
            elif "Triggering auto-screenshot" in line:
                t_shot = parse_bevy_ts(line)
        return (t_shot - t_bake), bake_ms

    try:
        dt_30, bake_ms = run_bevy(30, tmp_dir / f"{sid}_s{sun_samples}_30.png")
        shot_png = capture_png or (tmp_dir / f"{sid}_s{sun_samples}_180.png")
        dt_180, _ = run_bevy(180, shot_png)
    finally:
        for sig in (signal.SIGTERM, signal.SIGKILL):
            if gz_proc.poll() is None:
                try:
                    os.killpg(os.getpgid(gz_proc.pid), sig)
                except ProcessLookupError:
                    pass
                time.sleep(0.2)

    ms = max(0.1, (dt_180 - dt_30) * 1000.0 / 150.0)
    mae = mae_vs_ref(sid, shot_png) if (shot_png.exists() and width == 1280 and height == 720) else None
    out = {
        "dt30_s": round(dt_30, 3),
        "dt180_s": round(dt_180, 3),
        "median_ms": round(ms, 2),
        "fps": round(1000.0 / ms, 1),
        "gi_bake_ms": bake_ms,
    }
    if mae is not None:
        out["mae"] = round(mae, 4)
    return out


def make_unthrottled_sdf_res(sc: dict, tmp_dir: Path, width: int, height: int) -> Path:
    xml = Path(sc["sdf"]).read_text(encoding="utf-8")
    xml = re.sub(r"<real_time_factor>[^<]+</real_time_factor>", "<real_time_factor>0.0</real_time_factor>", xml)
    xml = re.sub(r"<update_rate>[^<]+</update_rate>", "<update_rate>100</update_rate>", xml)
    xml = re.sub(r"<width>\d+</width>", f"<width>{width}</width>", xml)
    xml = re.sub(r"<height>\d+</height>", f"<height>{height}</height>", xml)
    xml = re.sub(r"<save\s+enabled=\"true\">.*?</save>", "", xml, flags=re.DOTALL)
    out = tmp_dir / f"{sc['id']}_{width}x{height}_bench.sdf"
    out.write_text(xml, encoding="utf-8")
    return out


def bench_filament_res(sc: dict, preset: str, tmp_dir: Path, width: int, height: int) -> dict:
    sid = sc["id"]
    sdf = make_unthrottled_sdf_res(sc, tmp_dir, width, height)
    env_prefix = (
        f'export PATH="{WS_ROOT}/.pixi/envs/default/bin:{WS_ROOT}/install/bin:/opt/homebrew/bin:$HOME/.local/bin:$PATH"; '
        'export GZ_IP=127.0.0.1; '
        f'export GZ_SIM_RESOURCE_PATH="{ROOT}:{UPGRADED}:${{GZ_SIM_RESOURCE_PATH:-}}"; '
        f'set +u; if [ -f {WS_ROOT}/install/setup.sh ]; then source {WS_ROOT}/install/setup.sh; fi; set -u; '
        f'export GZ_RENDERING_INSTALL_PREFIX="{FIL_PREFIX}"; '
        f'export GZ_RENDERING_PLUGIN_PATH="{FIL_PREFIX}/lib/gz-rendering/engine-plugins"; '
        f'export GZ_RENDERING_RESOURCE_PATH="{FIL_PREFIX}/share/gz/gz-rendering"; '
        f'export GZ_RENDERING_FILAMENT_RESOURCE_PATH="{FIL_PREFIX}/share/gz/gz-rendering/filament/media"; '
        f'export DYLD_LIBRARY_PATH="{FIL_PREFIX}/lib:${{DYLD_LIBRARY_PATH:-}}"; '
    )
    fil_hdr = sc.get("filament_hdr", sc["hdr"])
    hdr_env = (
        f'export GZ_FILAMENT_SKY_HDR="{fil_hdr}"; '
        if sc["has_sky"]
        else f'export GZ_FILAMENT_IBL_HDR="{fil_hdr}"; '
    )
    fil_env = (
        f'export GZ_FILAMENT_QUALITY_PRESET="{preset}"; '
        'export GZ_FILAMENT_TONEMAPPER="agx"; '
        f'export GZ_FILAMENT_IBL_INTENSITY="{sc["filament_ibl_intensity"]}"; '
        f'export GZ_FILAMENT_EXPOSURE="{sc.get("filament_exposure", 1.0)}"; '
        'export GZ_FILAMENT_SENSOR_TONEMAP=1; '
        'export GZ_FILAMENT_SSR=0; '
        'export GZ_FILAMENT_LOG_FRAMETIME=1; '
        + hdr_env
    )
    if sid == "01_warehouse_intralogistics":
        fil_env += (
            'export GZ_FILAMENT_SPOT_BULB_RADIUS=0.45; '
            'export GZ_FILAMENT_PENUMBRA_SCALE=1.4; '
            'export GZ_FILAMENT_BLOOM_STRENGTH=0.06; '
        )
    n_iters = 30
    sub_cmd = ["/bin/zsh", "-c", env_prefix + f'exec {GZ_RUBY} topic -e -n {n_iters} -t /eval_camera >/dev/null 2>&1']
    gz_cmd = [
        "/bin/zsh", "-c",
        env_prefix + fil_env + f'exec {GZ_RUBY} sim -s -r -v 3 --iterations {n_iters} --render-engine-server filament "{sdf}"',
    ]
    sub = subprocess.Popen(sub_cmd, start_new_session=True)
    time.sleep(0.4)
    try:
        proc = subprocess.run(gz_cmd, capture_output=True, text=True, timeout=180)
        log = proc.stdout + "\n" + proc.stderr
    finally:
        for sig in (signal.SIGTERM, signal.SIGKILL):
            if sub.poll() is None:
                try:
                    os.killpg(os.getpgid(sub.pid), sig)
                except ProcessLookupError:
                    pass
                time.sleep(0.15)
    times = [float(m.group(1)) for m in re.finditer(r"\[FilamentFrameTime\][^\n]*?ms=([0-9.]+)", log)]
    steady = times[6:] if len(times) > 10 else times[2:]
    med_ms = statistics.median(steady) if steady else float("nan")
    return {
        "n_frames": len(times),
        "median_ms": round(med_ms, 2),
        "fps": round(1000.0 / med_ms, 1) if med_ms > 0 else 0.0,
    }


def main() -> None:
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--bevy-and-hidpi", action="store_true", help="Reuse existing Ogre2/Filament 720p results, re-run Bevy 720p + HiDPI 2560x1440 check")
    args = ap.parse_args()

    manifest = json.loads(SCENES_JSON.read_text(encoding="utf-8"))
    for _s in manifest:
        for _k in ("sdf", "hdr", "filament_hdr", "bevy_tonemap_lut"):
            if _s.get(_k) and not Path(_s[_k]).is_absolute():
                _s[_k] = str((ROOT / _s[_k]).resolve())
    if args.bevy_and_hidpi and OUT_JSON.exists():
        results = json.loads(OUT_JSON.read_text(encoding="utf-8"))
    else:
        results = {"resolution": "1280x720", "scenes": {}}
    diag_dir = ROOT / "diag"
    diag_dir.mkdir(exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="gz_bench_fps_") as td:
        tmp_dir = Path(td)
        for idx, sc in enumerate(manifest):
            sid = sc["id"]
            print(f"\n================ {sid} ================", flush=True)
            sres: dict[str, dict] = results["scenes"].setdefault(sid, {})

            if not args.bevy_and_hidpi:
                print("  [ogre2-main]...", flush=True)
                sres["ogre2_main"] = bench_ogre2_one(sc, tmp_dir)
                print(f"    -> {sres['ogre2_main']}", flush=True)

                for preset in ("medium", "high", "ultra"):
                    print(f"  [filament-{preset}]...", flush=True)
                    cap = diag_dir / f"bench_fil_{sid[:2]}_{preset}.png"
                    sres[f"filament_{preset}"] = bench_filament_one(sc, preset, tmp_dir, capture_png=cap)
                    print(f"    -> {sres[f'filament_{preset}']}", flush=True)

            for ns in (5, 1):
                print(f"  [bevy-ssao-gi-s{ns} 1280x720]...", flush=True)
                cap = diag_dir / f"bench_bevy_{sid[:2]}_s{ns}.png"
                sres[f"bevy_ssao_gi_s{ns}"] = bench_bevy_one(sc, ns, 17650 + idx * 10 + ns, tmp_dir, capture_png=cap)
                print(f"    -> {sres[f'bevy_ssao_gi_s{ns}']}", flush=True)

            results["scenes"][sid] = sres

        # HiDPI (2560x1440, ~Retina GUI viewport) comparison on the two heaviest scenes: Warehouse & Sponza
        hidpi = results.setdefault("hidpi_2560x1440", {})
        for idx, sc in enumerate(manifest):
            sid = sc["id"]
            if sid not in ("01_warehouse_intralogistics", "03_outdoor_urban_delivery"):
                continue
            print(f"\n================ HiDPI 2560x1440: {sid} ================", flush=True)
            hres: dict[str, dict] = {}
            for preset in ("medium", "high", "ultra"):
                print(f"  [filament-{preset} 2560x1440]...", flush=True)
                hres[f"filament_{preset}"] = bench_filament_res(sc, preset, tmp_dir, 2560, 1440)
                print(f"    -> {hres[f'filament_{preset}']}", flush=True)
            for ns in (5, 1):
                print(f"  [bevy-ssao-gi-s{ns} 2560x1440]...", flush=True)
                hres[f"bevy_ssao_gi_s{ns}"] = bench_bevy_one(sc, ns, 17750 + idx * 10 + ns, tmp_dir, capture_png=None, width=2560, height=1440)
                print(f"    -> {hres[f'bevy_ssao_gi_s{ns}']}", flush=True)
            hidpi[sid] = hres

    OUT_JSON.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"\nWrote {OUT_JSON}", flush=True)


if __name__ == "__main__":
    main()
