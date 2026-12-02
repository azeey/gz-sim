#!/usr/bin/env python3
"""Merge multi-exposure 6-face cubemap PNGs captured inside the warehouse into a
true 32-bit float Radiance .hdr equirectangular environment probe for Filament IBL.
"""
import math
import os
import subprocess
import numpy as np

FF = "/Users/addisuzt/ws/rotary/.pixi/envs/default/bin/ffmpeg"
STUDY = "/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/study"


def load_srgb_linear(path, size=512):
    raw = subprocess.check_output(
        [FF, "-v", "error", "-i", path, "-f", "rawvideo", "-pix_fmt", "rgb24", "-"]
    )
    arr = np.frombuffer(raw, dtype=np.uint8).reshape((size, size, 3)).astype(np.float32) / 255.0
    # sRGB to linear
    return np.where(arr <= 0.04045, arr / 12.92, ((arr + 0.055) / 1.055) ** 2.4)


def merge_exposures(low_dir, mid_dir, high_dir, face, size=512):
    """Merge 3 linear-tonemapped exposures captured via Filament setExposure(ev_div).
    Note: Filament Camera::setExposure(d) scales pixel radiance by 1/d, so:
      d=1.0 -> normal exposure (base room)
      d=4.0 -> 4x darker (2 stops down, captures bright walls/highlights)
      d=25.0 -> 25x darker (4.6 stops down, captures 28x HDR fluorescent lamps)
    True scene radiance = linear_pixel * d.
    """
    lin_h = load_srgb_linear(os.path.join(high_dir, f"{face}.png"), size)
    lin_m = load_srgb_linear(os.path.join(mid_dir,  f"{face}.png"), size)
    lin_l = load_srgb_linear(os.path.join(low_dir,  f"{face}.png"), size)

    # Start with d=1.0 radiance; blend in d=5.0 where d=1.0 nears saturation, then d=35.0 where d=5.0 nears saturation
    rad = lin_h * 1.0
    wm = np.clip((np.max(lin_h, axis=2, keepdims=True) - 0.72) / 0.22, 0.0, 1.0)
    rad = rad * (1.0 - wm) + (lin_m * 5.0) * wm
    wl = np.clip((np.max(lin_m, axis=2, keepdims=True) - 0.72) / 0.22, 0.0, 1.0)
    rad = rad * (1.0 - wl) + (lin_l * 35.0) * wl
    return np.clip(rad, 0.0, 42.0)


def write_radiance_hdr(path, img_rgb):
    """Write a standard Radiance RGBE .hdr file (uncompressed RLE-free scanlines)."""
    h, w, _ = img_rgb.shape
    img = np.maximum(img_rgb, 0.0).astype(np.float32)
    maxv = np.max(img, axis=2)
    rgbe = np.zeros((h, w, 4), dtype=np.uint8)
    nz = maxv > 1e-32
    m, e = np.frexp(maxv[nz])
    scale = (m * 256.0) / maxv[nz]
    rgbe[nz, 0] = np.clip(img[nz, 0] * scale, 0, 255).astype(np.uint8)
    rgbe[nz, 1] = np.clip(img[nz, 1] * scale, 0, 255).astype(np.uint8)
    rgbe[nz, 2] = np.clip(img[nz, 2] * scale, 0, 255).astype(np.uint8)
    rgbe[nz, 3] = np.clip(e + 128, 0, 255).astype(np.uint8)

    with open(path, "wb") as f:
        f.write(b"#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n")
        f.write(f"-Y {h} +X {w}\n".encode("ascii"))
        f.write(rgbe.tobytes())


def sample_face(face_img, u, v):
    """Bilinear sample face_img[H, W, 3] with u, v in [-1, 1] (u right, v down)."""
    h, w, _ = face_img.shape
    fx = np.clip((u * 0.5 + 0.5) * (w - 1), 0.0, w - 1.001)
    fy = np.clip((v * 0.5 + 0.5) * (h - 1), 0.0, h - 1.001)
    x0 = fx.astype(np.int32)
    y0 = fy.astype(np.int32)
    dx = (fx - x0)[:, :, None]
    dy = (fy - y0)[:, :, None]
    c00 = face_img[y0, x0]
    c10 = face_img[y0, x0 + 1]
    c01 = face_img[y0 + 1, x0]
    c11 = face_img[y0 + 1, x0 + 1]
    return (c00 * (1 - dx) + c10 * dx) * (1 - dy) + (c01 * (1 - dx) + c11 * dx) * dy


def main():
    low_d = os.path.join(STUDY, "probe_ev_low")
    mid_d = os.path.join(STUDY, "probe_ev_mid")
    high_d = os.path.join(STUDY, "probe_ev_high")

    cubemap = {}
    for fn in ["px", "nx", "py", "ny", "pz", "nz"]:
        cubemap[fn] = merge_exposures(low_d, mid_d, high_d, fn, 512)
        print(f"  Merged face {fn}: mean={cubemap[fn].mean():.3f} p99={np.percentile(cubemap[fn], 99):.2f} max={cubemap[fn].max():.2f}")

    # Convert Z-up world cubemap -> equirectangular matching FilamentScene::EquirectToZUpCube!
    # Check FilamentScene.cc convention:
    #   Equirect u in [0,1] -> lon = (u - 0.5)*2*pi; v in [0,1] -> lat = (0.5 - v)*pi
    #   Filament Z-up world dir (dx, dy, dz):
    #     dx = cos(lat)*cos(lon), dy = cos(lat)*sin(lon), dz = sin(lat)
    # Wait: let's match FilamentScene::EquirectToZUpCube EXACTLY!
    W, H = 1024, 512
    jj, ii = np.meshgrid(np.arange(H, dtype=np.float32), np.arange(W, dtype=np.float32), indexing="ij")
    u_eq = (ii + 0.5) / W
    v_eq = (jj + 0.5) / H
    # Match FilamentScene::EquirectToZUpCube EXACTLY:
    #   u = 0.5 - atan2(ny, nx) / (2*pi)  =>  lon = (0.5 - u) * 2*pi
    #   v = acos(nz) / pi                 =>  theta = v * pi
    lon = (0.5 - u_eq) * 2.0 * math.pi
    theta = v_eq * math.pi
    wx = np.sin(theta) * np.cos(lon)
    wy = np.sin(theta) * np.sin(lon)
    wz = np.cos(theta)

    # Gazebo camera looking along F with image-right R and image-down D:
    #   px: F=(+1,0,0), R=(0,-1,0), D=(0,0,-1)
    #   nx: F=(-1,0,0), R=(0,+1,0), D=(0,0,-1)
    #   py: F=(0,+1,0), R=(+1,0,0), D=(0,0,-1)
    #   ny: F=(0,-1,0), R=(-1,0,0), D=(0,0,-1)
    #   pz: F=(0,0,+1), R=(0,-1,0), D=(+1,0,0)  (pitch -pi/2: +X->+Z, +Z->-X => image-up=-X => image-down=+X)
    #   nz: F=(0,0,-1), R=(0,-1,0), D=(-1,0,0)  (pitch +pi/2: +X->-Z, +Z->+X => image-up=+X => image-down=-X)
    ax = np.abs(wx)
    ay = np.abs(wy)
    az = np.abs(wz)

    out = np.zeros((H, W, 3), dtype=np.float32)
    face_defs = [
        ("px", (ax >= ay) & (ax >= az) & (wx > 0),  lambda x, y, z: (-y / x, -z / x)),
        ("nx", (ax >= ay) & (ax >= az) & (wx <= 0), lambda x, y, z: ( y / (-x), -z / (-x))),
        ("py", (ay > ax)  & (ay >= az) & (wy > 0),  lambda x, y, z: ( x / y, -z / y)),
        ("ny", (ay > ax)  & (ay >= az) & (wy <= 0), lambda x, y, z: (-x / (-y), -z / (-y))),
        ("pz", (az > ax)  & (az > ay)  & (wz > 0),  lambda x, y, z: (-y / z,  x / z)),
        ("nz", (az > ax)  & (az > ay)  & (wz <= 0), lambda x, y, z: (-y / (-z), -x / (-z))),
    ]
    for fn, mask, uv_fn in face_defs:
        fu, fv = uv_fn(wx, wy, wz)
        sampled = sample_face(cubemap[fn], fu, fv)
        out[mask] = sampled[mask]

    hdr_path = os.path.join(STUDY, "warehouse_probe.hdr")
    write_radiance_hdr(hdr_path, out)
    # Also save a tone-mapped preview PNG right in study/ so we can visually inspect the probe!
    prev = np.clip(out / (out + 1.0), 0.0, 1.0)
    prev_srgb = np.where(prev <= 0.0031308, prev * 12.92, 1.055 * (prev ** (1.0 / 2.4)) - 0.055)
    u8 = np.clip(np.round(prev_srgb * 255.0), 0, 255).astype(np.uint8)
    subprocess.run(
        [FF, "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{W}x{H}", "-i", "-", os.path.join(STUDY, "warehouse_probe_preview.png")],
        input=u8.tobytes(), check=True,
    )
    print(f"Saved {hdr_path} ({os.path.getsize(hdr_path)//1024} KB) and warehouse_probe_preview.png")


if __name__ == "__main__":
    main()
