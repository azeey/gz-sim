#!/usr/bin/env python3
"""Build Variant A (O3DE-style high-contrast sealed concrete) and Variant B
(Isaac-style satin-matte weathered concrete) Floor material in separate test GLBs
so we can visually compare SSR=1 vs SSR=0 and roughness/normal detail at 1:1 crop!
"""
import json, os, shutil, struct, subprocess
import numpy as np

FF = "/Users/addisuzt/ws/rotary/.pixi/envs/default/bin/ffmpeg"
ROOT = "/Users/addisuzt/ws/rotary/scratch/warehouse_case_study"
USD_WH_TEX = os.path.join(
    ROOT, "isaac_usd/isaacsim-demos-opensource/Collected_warehouse_with_forklifts/Materials/Textures"
)
STUDY = os.path.join(ROOT, "study")
UPG_WH = os.path.join(STUDY, "upgraded_models/warehouse/simple_warehouse.glb")
DIAG = os.path.join(STUDY, "floor_diag")
os.makedirs(DIAG, exist_ok=True)


def decode_rgba(path, size=(2048, 2048)):
    w, h = size
    raw = subprocess.check_output(
        [FF, "-v", "error", "-i", path, "-vf", f"scale={w}:{h}:flags=lanczos",
         "-f", "rawvideo", "-pix_fmt", "rgba", "-"]
    )
    return np.frombuffer(raw, dtype=np.uint8).reshape((h, w, 4)).astype(np.float32) / 255.0


def encode_png(arr_f32):
    h, w, _ = arr_f32.shape
    u8 = np.clip(np.round(arr_f32[:, :, :3] * 255.0), 0, 255).astype(np.uint8)
    out = os.path.join(DIAG, "tmp_enc.png")
    subprocess.run(
        [FF, "-y", "-v", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{w}x{h}", "-i", "-", "-compression_level", "3", out],
        input=u8.tobytes(), check=True,
    )
    return open(out, "rb").read()


def load_glb(path):
    with open(path, "rb") as f:
        f.read(12)
        jl, _ = struct.unpack("<I4s", f.read(8))
        doc = json.loads(f.read(jl).decode("utf-8"))
        bl, _ = struct.unpack("<I4s", f.read(8))
        bd = bytearray(f.read(bl))
    return doc, bd


def save_glb(path, doc, bd):
    while len(bd) % 4 != 0:
        bd.append(0)
    doc["buffers"][0]["byteLength"] = len(bd)
    jb = json.dumps(doc, separators=(",", ":")).encode("utf-8")
    while len(jb) % 4 != 0:
        jb += b" "
    tot = 12 + 8 + len(jb) + 8 + len(bd)
    with open(path, "wb") as f:
        f.write(struct.pack("<4sII", b"glTF", 2, tot))
        f.write(struct.pack("<I4s", len(jb), b"JSON"))
        f.write(jb)
        f.write(struct.pack("<I4s", len(bd), b"BIN\x00"))
        f.write(bd)


def append_png(doc, bd, png_bytes):
    while len(bd) % 4 != 0:
        bd.append(0)
    off = len(bd)
    bd.extend(png_bytes)
    bv = len(doc["bufferViews"])
    doc["bufferViews"].append({"buffer": 0, "byteOffset": off, "byteLength": len(png_bytes)})
    ii = len(doc["images"])
    doc["images"].append({"bufferView": bv, "mimeType": "image/png"})
    ti = len(doc["textures"])
    doc["textures"].append({"source": ii})
    return ti


print("Decoding lossless 2048x2048 USD Floor ORM, Normal, Albedo...")
orm_usd = decode_rgba(os.path.join(USD_WH_TEX, "T_Floor_01_ORM.png"))
n_usd = decode_rgba(os.path.join(USD_WH_TEX, "T_Floor_01_N.png"))
d_usd = decode_rgba(os.path.join(USD_WH_TEX, "T_Floor_01_D.png"))

# Build enhanced concrete normal map:
# 1. Start from lossless T_Floor_01_N.png (boost existing trowel/seam slope by 1.8x)
# 2. Add subtle high-frequency concrete grain & trowel-ridge micro-relief from ORM.g & Albedo
g = orm_usd[:, :, 1]
lum = d_usd[:, :, :3].mean(axis=2)
# High-pass heightfield from concrete scratches/trowel grooves/pores (zero-mean local variation)
hfield = (g * 0.65 + (1.0 - lum) * 0.35)
# Sobel gradients with wrap-around (tileable!)
gx = (np.roll(hfield, -1, axis=1) - np.roll(hfield, 1, axis=1)) * 0.5
gy = (np.roll(hfield, -1, axis=0) - np.roll(hfield, 1, axis=0)) * 0.5

nx0 = (n_usd[:, :, 0] * 2.0 - 1.0) * 1.8 + gx * 1.35
ny0 = (n_usd[:, :, 1] * 2.0 - 1.0) * 1.8 + gy * 1.35
nx0 = np.clip(nx0, -0.85, 0.85)
ny0 = np.clip(ny0, -0.85, 0.85)
nz0 = np.sqrt(np.clip(1.0 - nx0 * nx0 - ny0 * ny0, 0.01, 1.0))
n_enh = np.stack([nx0 * 0.5 + 0.5, ny0 * 0.5 + 0.5, nz0 * 0.5 + 0.5], axis=2)
print("Enhanced concrete normal interior std:", np.round(n_enh[128:-128, 128:-128].std(axis=(0, 1)), 4))
n_png = encode_png(n_enh)


def make_variant(tag, r_low, r_span, r_grout_add):
    # Stretch actual concrete scuff/trowel/scratch distribution in T_Floor_01_ORM.png!
    # Raw g percentiles: p01=0.216, p25=0.251, p50=0.275, p75=0.298, p90=0.329, p95=0.365, p99=0.682
    t = np.clip((g - 0.210) / (0.375 - 0.210), 0.0, 1.0)
    grout = np.clip((g - 0.375) / (0.680 - 0.375), 0.0, 1.0)
    r = np.clip(r_low + r_span * (t ** 0.85) + r_grout_add * grout, 0.18, 0.96)
    print(f"Variant {tag} roughness percentiles [1,10,25,50,75,90,95,99]:",
          np.round(np.percentile(r, [1, 10, 25, 50, 75, 90, 95, 99]), 3))
    orm_out = orm_usd[:, :, :3].copy()
    orm_out[:, :, 1] = r
    orm_png = encode_png(orm_out)

    doc, bd = load_glb(UPG_WH)
    for m in doc["materials"]:
        if m.get("name") == "Floor":
            ti_orm = append_png(doc, bd, orm_png)
            ti_n = append_png(doc, bd, n_png)
            m["pbrMetallicRoughness"]["metallicRoughnessTexture"] = {"index": ti_orm}
            m["occlusionTexture"] = {"index": ti_orm}
            m["normalTexture"] = {"index": ti_n}
            break
    dst_dir = os.path.join(DIAG, f"models_{tag}/warehouse")
    os.makedirs(dst_dir, exist_ok=True)
    for fn in ["model.config", "model.sdf"]:
        shutil.copy2(os.path.join(STUDY, "upgraded_models/warehouse", fn), os.path.join(dst_dir, fn))
    save_glb(os.path.join(dst_dir, "simple_warehouse.glb"), doc, bd)
    # Symlink sibling models so GZ_SIM_RESOURCE_PATH works cleanly
    for sib in os.listdir(os.path.join(STUDY, "upgraded_models")):
        if sib == "warehouse":
            continue
        sp = os.path.join(STUDY, "upgraded_models", sib)
        dp = os.path.join(DIAG, f"models_{tag}", sib)
        if not os.path.exists(dp):
            os.symlink(sp, dp)


# Variant A: O3DE-inspired high-contrast sealed concrete (worn patches 0.25, median 0.44, scuffs/trowels 0.68, grout 0.93)
make_variant("A", r_low=0.24, r_span=0.48, r_grout_add=0.22)
# Variant B: Isaac-inspired satin-matte industrial concrete (worn patches 0.36, median 0.56, scuffs/trowels 0.78, grout 0.94)
make_variant("B", r_low=0.36, r_span=0.44, r_grout_add=0.16)
print("Done building floor test variants A and B.")
