#!/usr/bin/env python3
"""Shared helpers: Bevy's AgX display transform evaluated on the CPU.

Bevy tone maps with ``applyAgXLog`` (an inset matrix followed by a log2 encode
over [-10, +6.5] EV around 0.18) and then a 32^3 lookup table shipped inside
``bevy_core_pipeline``. Reading that table lets us compare Bevy's AgX with the
AgX view transform Blender applies to Cycles renders, colour by colour.
"""
from __future__ import annotations

import glob
import os
import struct

import numpy as np

AGX_MIN_EV = -10.0
AGX_MAX_EV = 6.5
LUT_SIZE = 32
# Rows of the inset matrix in bevy_core_pipeline/src/tonemapping.wesl (applyAgXLog).
AGX_INSET = np.array(
    [
        [0.84247906, 0.0784336, 0.07922375],
        [0.04232824, 0.87846864, 0.07916613],
        [0.04237565, 0.0784336, 0.87914297],
    ],
    dtype=np.float64,
)


def find_bevy_agx_lut() -> str:
    pattern = os.path.expanduser(
        "~/.cargo/registry/src/*/bevy_core_pipeline-0.20.*/src/tonemapping/luts/AgX-default_contrast.ktx2"
    )
    hits = sorted(glob.glob(pattern))
    if not hits:
        raise FileNotFoundError(pattern)
    return hits[-1]


def _decode_rgb9e5(words: np.ndarray) -> np.ndarray:
    r = (words & 0x1FF).astype(np.float64)
    g = ((words >> 9) & 0x1FF).astype(np.float64)
    b = ((words >> 18) & 0x1FF).astype(np.float64)
    e = ((words >> 27) & 0x1F).astype(np.float64)
    scale = np.exp2(e - 15.0 - 9.0)
    return np.stack([r * scale, g * scale, b * scale], axis=-1)


def load_ktx2_lut(path: str) -> np.ndarray:
    """Return the LUT as float64 [blue, green, red, 3] (texture z, y, x order)."""
    data = open(path, "rb").read()
    if data[:12] != b"\xabKTX 20\xbb\r\n\x1a\n":
        raise ValueError("not a KTX2 file")
    (vk_format, _type_size, width, height, depth, _layers, _faces, levels, scheme) = struct.unpack_from("<9I", data, 12)
    level_offset, level_length, level_uncompressed = struct.unpack_from("<3Q", data, 12 + 36 + 32)
    payload = data[level_offset : level_offset + level_length]
    if scheme == 2:
        from compression import zstd  # Python 3.14+

        payload = zstd.decompress(payload)
    elif scheme != 0:
        raise ValueError(f"unsupported supercompression scheme {scheme}")
    depth = max(depth, 1)
    n = width * height * depth
    if vk_format == 123:  # VK_FORMAT_E5B9G9R9_UFLOAT_PACK32
        rgb = _decode_rgb9e5(np.frombuffer(payload, dtype="<u4", count=n))
    elif vk_format == 97:  # VK_FORMAT_R16G16B16A16_SFLOAT
        rgb = np.frombuffer(payload, dtype="<f2", count=n * 4).reshape(n, 4)[:, :3].astype(np.float64)
    elif vk_format == 109:  # VK_FORMAT_R32G32B32A32_SFLOAT
        rgb = np.frombuffer(payload, dtype="<f4", count=n * 4).reshape(n, 4)[:, :3].astype(np.float64)
    else:
        raise ValueError(f"unsupported vkFormat {vk_format}")
    assert levels >= 1 and level_uncompressed >= 0
    return rgb.reshape(depth, height, width, 3)


def agx_log_encode(rgb: np.ndarray) -> np.ndarray:
    """Scene-linear Rec.709 -> the [0, 1]^3 coordinates Bevy samples its AgX LUT at."""
    v = np.maximum(rgb, 0.0) @ AGX_INSET.T
    v = np.where(v < 0.00003051757, v + 0.00001525878, v)
    ev = np.clip(np.log2(v / 0.18), AGX_MIN_EV, AGX_MAX_EV)
    return np.clip((ev - AGX_MIN_EV) / (AGX_MAX_EV - AGX_MIN_EV), 0.0, 1.0)


def agx_log_decode(coords: np.ndarray) -> np.ndarray:
    """Inverse of :func:`agx_log_encode` (may leave the Rec.709 gamut: negatives are kept)."""
    v = 0.18 * np.exp2(coords * (AGX_MAX_EV - AGX_MIN_EV) + AGX_MIN_EV)
    return v @ np.linalg.inv(AGX_INSET).T


def sample_lut(lut: np.ndarray, coords: np.ndarray) -> np.ndarray:
    """Trilinear lookup, texel centres at (i + 0.5) / size like the shader's applyLUT3D."""
    size = lut.shape[0]
    p = np.clip(coords, 0.0, 1.0) * (size - 1)
    i0 = np.clip(np.floor(p).astype(int), 0, size - 2)
    f = p - i0
    out = np.zeros(coords.shape[:-1] + (3,), dtype=np.float64)
    for dz in (0, 1):
        for dy in (0, 1):
            for dx in (0, 1):
                w = (
                    (f[..., 0] if dx else 1 - f[..., 0])
                    * (f[..., 1] if dy else 1 - f[..., 1])
                    * (f[..., 2] if dz else 1 - f[..., 2])
                )
                out += w[..., None] * lut[i0[..., 2] + dz, i0[..., 1] + dy, i0[..., 0] + dx]
    return out


def srgb_oetf(x: np.ndarray) -> np.ndarray:
    x = np.clip(x, 0.0, 1.0)
    return np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1 / 2.4) - 0.055)


def srgb_eotf(x: np.ndarray) -> np.ndarray:
    x = np.clip(x, 0.0, 1.0)
    return np.where(x <= 0.04045, x / 12.92, np.power((x + 0.055) / 1.055, 2.4))


def bevy_agx_display(rgb: np.ndarray, lut: np.ndarray | None = None) -> np.ndarray:
    """Scene-linear Rec.709 -> sRGB-encoded pixel value as Bevy writes it."""
    if lut is None:
        lut = load_ktx2_lut(find_bevy_agx_lut())
    return srgb_oetf(sample_lut(lut, agx_log_encode(rgb)))
