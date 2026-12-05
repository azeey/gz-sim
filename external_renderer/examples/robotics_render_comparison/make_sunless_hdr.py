#!/usr/bin/env python3
"""Write a copy of an equirectangular .hdr with its sun clamped out.

Image-based lighting has no shadows, so a sun left in the environment map lights
surfaces that are indoors or behind walls. The Bevy renderer splits the sun off at
load time; this does the same offline for renderers that cannot (same detection
rules as `extract_sun` in bevy_renderer/src/env_map.rs).
"""
from __future__ import annotations

import argparse
import math
import re
import subprocess

import numpy as np

FF = str(WS_ROOT / ".pixi/envs/default/bin/ffmpeg") if (WS_ROOT / ".pixi/envs/default/bin/ffmpeg").exists() else "ffmpeg"

SUN_GATE_DEG = 12.0
SUN_THRESHOLD_OVER_P99 = 8.0
SUN_MIN_PEAK_OVER_THRESHOLD = 4.0
SUN_MIN_ENERGY_SHARE = 0.10
SUN_MAX_SOLID_ANGLE_SR = 0.03


def read_hdr(path: str) -> np.ndarray:
    head = open(path, "rb").read(1024)
    m = re.search(rb"-Y (\d+) \+X (\d+)", head)
    if not m:
        raise SystemExit(f"{path}: unsupported Radiance header")
    h, w = int(m.group(1)), int(m.group(2))
    raw = subprocess.check_output([FF, "-v", "error", "-i", path, "-f", "rawvideo", "-pix_fmt", "gbrpf32le", "-"])
    planes = np.frombuffer(raw, dtype=np.float32).reshape(3, h, w)
    return np.stack([planes[2], planes[0], planes[1]], axis=-1).copy()  # G,B,R planes -> RGB


def write_hdr(path: str, img: np.ndarray) -> None:
    """Radiance RGBE with flat (non run-length) scanlines."""
    h, w, _ = img.shape
    img = np.maximum(img, 0.0).astype(np.float32)
    maxv = img.max(axis=2)
    rgbe = np.zeros((h, w, 4), dtype=np.uint8)
    nz = maxv > 1e-32
    mant, exp = np.frexp(maxv[nz])
    scale = (mant * 256.0) / maxv[nz]
    for c in range(3):
        rgbe[nz, c] = np.clip(img[nz, c] * scale, 0, 255).astype(np.uint8)
    rgbe[nz, 3] = np.clip(exp + 128, 0, 255).astype(np.uint8)
    with open(path, "wb") as f:
        f.write(b"#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n")
        f.write(f"-Y {h} +X {w}\n".encode("ascii"))
        f.write(rgbe.tobytes())


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("dst")
    args = ap.parse_args()

    img = read_hdr(args.src)
    h, w, _ = img.shape
    lum = 0.2126 * img[..., 0] + 0.7152 * img[..., 1] + 0.0722 * img[..., 2]
    flat = lum.reshape(-1)[:: max(lum.size // 65536, 1)]
    p99 = np.sort(flat)[min(int(len(flat) * 0.99), len(flat) - 1)]
    threshold = max(p99 * SUN_THRESHOLD_OVER_P99, 1e-4)

    polar = (np.arange(h) + 0.5) / h * math.pi
    solid = (math.pi / h) * (2 * math.pi / w) * np.sin(polar)
    total = float((lum * solid[:, None]).sum())
    iy, ix = np.unravel_index(np.argmax(lum), lum.shape)
    if total <= 0 or lum[iy, ix] < threshold * SUN_MIN_PEAK_OVER_THRESHOLD:
        raise SystemExit(f"{args.src}: no sun found (peak {lum[iy, ix]:.1f}, threshold {threshold:.1f})")

    # Gazebo Z-up equirect convention: u = 0.5 - atan2(y, x) / 2pi, v = acos(z) / pi
    az = (0.5 - (np.arange(w) + 0.5) / w) * 2 * math.pi
    dirs = np.stack(
        [
            np.sin(polar)[:, None] * np.cos(az)[None, :],
            np.sin(polar)[:, None] * np.sin(az)[None, :],
            np.repeat(np.cos(polar)[:, None], w, axis=1),
        ],
        axis=-1,
    )
    mask = (lum > threshold) & ((dirs @ dirs[iy, ix]) > math.cos(math.radians(SUN_GATE_DEG)))
    keep = np.where(mask, threshold / np.maximum(lum, 1e-9), 1.0)
    excess = (1.0 - keep) * solid[:, None] * mask
    flux_rgb = (img * excess[..., None]).reshape(-1, 3).sum(axis=0)
    flux = float((lum * excess).sum())
    solid_angle = float((solid[:, None] * mask).sum())
    if flux / total < SUN_MIN_ENERGY_SHARE or solid_angle > SUN_MAX_SOLID_ANGLE_SR:
        raise SystemExit(f"{args.src}: brightest source is not sun-like ({flux / total:.0%} of flux, {solid_angle:.3f} sr)")

    to_sun = (dirs * (lum * excess)[..., None]).reshape(-1, 3).sum(axis=0)
    to_sun /= np.linalg.norm(to_sun)
    write_hdr(args.dst, img * keep[..., None])
    print(f"wrote {args.dst}")
    print(f"  sun: {flux / total:.0%} of flux, elevation {math.degrees(math.asin(to_sun[2])):.1f} deg, "
          f"direction to sun (Gazebo) = ({to_sun[0]:.3f}, {to_sun[1]:.3f}, {to_sun[2]:.3f})")
    print(f"  sun irradiance RGB (radiance units x sr) = ({flux_rgb[0]:.2f}, {flux_rgb[1]:.2f}, {flux_rgb[2]:.2f})")


if __name__ == "__main__":
    main()
