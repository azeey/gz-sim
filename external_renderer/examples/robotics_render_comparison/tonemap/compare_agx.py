#!/usr/bin/env python3
"""Compare Bevy's AgX with Blender's AgX view transform on a set of test colours."""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bevy_agx  # noqa: E402

BLENDER = "/Applications/Blender.app/Contents/MacOS/Blender"


def blender_display(rgb: np.ndarray, view: str = "AgX") -> np.ndarray:
    src, dst = HERE / "_in.npy", HERE / "_out.npy"
    np.save(src, rgb.astype(np.float32))
    subprocess.run(
        [BLENDER, "-b", "--python", str(HERE / "blender_view_transform.py"), "--", str(src), str(dst), view],
        check=True,
        capture_output=True,
    )
    out = np.load(dst).astype(np.float64)
    src.unlink()
    dst.unlink()
    return np.clip(out, 0.0, 1.0)


def main() -> None:
    lut = bevy_agx.load_ktx2_lut(bevy_agx.find_bevy_agx_lut())
    print(f"Bevy AgX LUT {lut.shape}, range [{lut.min():.4f}, {lut.max():.4f}]")

    names, colours = [], []
    for ev in (-6, -4, -2, -1, 0, 1, 2, 3, 4, 5):
        names.append(f"grey 0.18 {ev:+d} EV")
        colours.append(np.full(3, 0.18 * 2.0**ev))
    chroma = {
        "warehouse yellow": (0.80, 0.45, 0.05),
        "orange": (0.80, 0.25, 0.03),
        "red curtain": (0.55, 0.03, 0.03),
        "green curtain": (0.03, 0.35, 0.05),
        "blue banner": (0.04, 0.10, 0.55),
        "stone": (0.55, 0.50, 0.40),
        "skin/wood": (0.45, 0.28, 0.15),
        "pure red": (1.0, 0.0, 0.0),
        "pure green": (0.0, 1.0, 0.0),
        "pure blue": (0.0, 0.0, 1.0),
    }
    for label, c in chroma.items():
        for scale in (0.05, 0.25, 1.0, 4.0):
            names.append(f"{label} x{scale:g}")
            colours.append(np.array(c) * scale)
    rgb = np.array(colours)

    bevy = bevy_agx.bevy_agx_display(rgb, lut)
    blender = blender_display(rgb)

    def sat(c: np.ndarray) -> np.ndarray:
        mx, mn = c.max(-1), c.min(-1)
        return np.where(mx > 1e-6, (mx - mn) / np.maximum(mx, 1e-6), 0.0)

    print(f"{'colour':26s} {'scene-linear':>20s} | {'Bevy AgX sRGB':>17s} sat | {'Blender AgX sRGB':>17s} sat | max diff")
    for n, c, a, b in zip(names, rgb, bevy, blender):
        print(
            f"{n:26s} ({c[0]:6.3f},{c[1]:6.3f},{c[2]:6.3f}) | ({a[0]:.3f},{a[1]:.3f},{a[2]:.3f}) {sat(a):.2f} | "
            f"({b[0]:.3f},{b[1]:.3f},{b[2]:.3f}) {sat(b):.2f} | {np.abs(a - b).max():.3f}"
        )
    print(f"mean abs diff over all test colours: {np.abs(bevy - blender).mean():.4f}")


if __name__ == "__main__":
    main()
