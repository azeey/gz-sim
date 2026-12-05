#!/usr/bin/env python3
"""Score every engine's render against the Cycles reference, per scene.

Prints mean luminance and mean absolute error (sRGB-encoded 0-1, all pixels and
channels) and writes report/metrics.json. With --baseline <dir-suffix> it also
scores an earlier set of renders (renders/<engine>_<suffix>/) for a before/after
comparison; with --ref-dir a different reference directory can be scored against.
"""
from __future__ import annotations

import argparse
import json
import subprocess
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
EXT_DIR = ROOT.parent.parent
WS_ROOT = EXT_DIR.parent.parent.parent
FF = str(WS_ROOT / ".pixi/envs/default/bin/ffmpeg") if (WS_ROOT / ".pixi/envs/default/bin/ffmpeg").exists() else "ffmpeg"


def load(path: Path) -> np.ndarray:
    raw = subprocess.check_output(
        [FF, "-v", "error", "-i", str(path), "-vf", "scale=1280:720", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"]
    )
    return np.frombuffer(raw, dtype=np.uint8).reshape(720, 1280, 3).astype(np.float32) / 255.0


def lum(a: np.ndarray) -> float:
    return float((0.2126 * a[..., 0] + 0.7152 * a[..., 1] + 0.0722 * a[..., 2]).mean())


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ref-dir", default="blender_cycles", help="directory under renders/ holding the reference")
    ap.add_argument("--engines", nargs="+", default=["ogre2", "filament", "bevy"])
    ap.add_argument("--extra", nargs="*", default=[], help="additional directories under renders/ to score")
    ap.add_argument("--out", default=str(ROOT / "report" / "metrics.json"))
    args = ap.parse_args()

    manifest = json.loads((ROOT / "scenes" / "scenes.json").read_text(encoding="utf-8"))
    columns = [*args.engines, *args.extra]
    result = {"reference": args.ref_dir, "metric": "mean absolute error, sRGB-encoded 0-1", "scenes": {}}
    print(f"reference: renders/{args.ref_dir}")
    print(f"{'scene':36s} {'ref L':>6s} " + " ".join(f"{c[:22]:>22s}" for c in columns))
    means = {c: [] for c in columns}
    for sc in manifest:
        sid = sc["id"]
        ref = load(ROOT / "renders" / args.ref_dir / f"{sid}.png")
        row = f"{sid:36s} {lum(ref):6.3f} "
        result["scenes"][sid] = {"reference_mean_luminance": round(lum(ref), 4)}
        for c in columns:
            path = ROOT / "renders" / c / f"{sid}.png"
            if not path.exists():
                row += f"{'-':>22s} "
                continue
            img = load(path)
            mae = float(np.abs(img - ref).mean())
            means[c].append(mae)
            result["scenes"][sid][c] = {"mae": round(mae, 4), "mean_luminance": round(lum(img), 4)}
            row += f"{f'MAE {mae:.4f} (L {lum(img):.3f})':>22s} "
        print(row)
    print(f"{'mean MAE':36s} {'':6s} " + " ".join(f"{np.mean(v):22.4f}" if v else f"{'-':>22s}" for v in means.values()))
    result["mean_mae"] = {c: round(float(np.mean(v)), 4) for c, v in means.items() if v}
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
