"""Blender 5.0 Wire Protocol v2 (gz-rendering-remote) external renderer server.

Supports:
  - Dual namespaces (`world` vs `gui/<client_id>`) with `scene_config` guard,
    early Standalone GUI demotion when an Authoritative server joins, and
    disconnect / idle timeout garbage collection.
  - URI-first asset loading (.glb/.gltf, .obj, .stl, .usd, .dae via pure-Python
    COLLADA parser) with shared bpy.types.Mesh datablocks (zero mesh/texture
    duplication + exact per-instance ray picking & visual flag overrides),
    Gazebo unit primitives, InlineMeshData, PBR materials + PropertyKV extensions.
  - All 5 GUI overlay & pick primitives: DynamicGeometryUpsert (POINTS, LINES,
    LINE_STRIP, TRIANGLES/STRIP/FAN rendered as crisp unlit 3D geometry),
    VisualFlagsUpdate (visibility_mask, depth_check, wireframe, transparency
    preserving existing materials/textures), and RayPickQueryable (camera-UV +
    explicit ray, respecting visibility_mask).
  - Priority SensorBatchQueryable: Camera, DepthCamera/RgbdCamera, GpuRays
    (uniform spherical + explicit rolling-shutter RayTable via Blender BVH),
    ThermalCamera, and SegmentationCamera.
  - Live RendererSettingsQueryable (Low/Medium EEVEE, High/Ultra Cycles GPU,
    IBL, Shadows, AgX, GI, Exposure EV, IBL Intensity, ResetDefaults).
  - Universal Tier 1 CPU SHM triple-buffered viewport producer with multi-GUI
    isolation and dynamic resize (generation++).
"""

from __future__ import annotations

import contextlib
import math
import os
import struct
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import bmesh
import bpy
import numpy as np
from mathutils import Euler, Matrix, Quaternion, Vector

try:
    import gpu as _bl_gpu
except Exception:
    _bl_gpu = None

from bridge_v2 import (
    RPC_ASSET_BLOB,
    RPC_HANDSHAKE,
    RPC_RAY_PICK,
    RPC_RENDERER_SETTINGS,
    RPC_SCENE_META,
    RPC_SNAPSHOT,
    RPC_VIEWPORT_CONFIG,
    NativeBridgeV2,
)
from lighting import _find_builtin_hdri
from protocol_v2 import (
    ALPHA_BLEND,
    ALPHA_MASK,
    ASSET_ENVIRONMENT_HDR,
    ASSET_IES_PROFILE,
    ASSET_MATERIALX,
    ASSET_MESH_COLLADA,
    ASSET_MESH_GLTF,
    ASSET_MESH_OBJ,
    ASSET_MESH_STL,
    ASSET_MESH_USD,
    ASSET_TEXTURE_2D,
    ASSET_UNKNOWN,
    BBOX_BOX_3D,
    BBOX_FULL_2D,
    BBOX_VISIBLE_2D,
    CAP_AREA_LIGHTS,
    CAP_BOUNDING_BOX,
    CAP_HDRI_SKY,
    CAP_MULTI_RETURN,
    CAP_RAY_TABLE,
    CAP_RAY_TRACING,
    CAP_SEGMENTATION,
    CAP_THERMAL,
    CAP_USD,
    CAP_WIDE_ANGLE,
    DYN_LINE_STRIP,
    DYN_LINES,
    DYN_POINTS,
    DYN_TRIANGLE_FAN,
    DYN_TRIANGLE_STRIP,
    DYN_TRIANGLES,
    FEATURE_AGX,
    FEATURE_EXPOSURE,
    FEATURE_GI,
    FEATURE_IBL,
    FEATURE_IBL_INTENSITY,
    FEATURE_QUALITY_TIERS,
    FEATURE_SHADOWS,
    GEOM_BOX,
    GEOM_CAPSULE,
    GEOM_CONE,
    GEOM_CYLINDER,
    GEOM_MESH_INLINE,
    GEOM_MESH_URI,
    GEOM_NONE,
    GEOM_PLANE,
    GEOM_SPHERE,
    GEOM_TEXT,
    LENS_CUSTOM,
    LENS_EQUIDISTANT,
    LENS_EQUISOLID_ANGLE,
    LENS_FUN_IDENTITY,
    LENS_FUN_SIN,
    LENS_FUN_TAN,
    LENS_GNOMONIC,
    LENS_ORTHOGRAPHIC,
    LENS_STEREOGRAPHIC,
    LIGHT_DIRECTIONAL,
    LIGHT_DISK_AREA,
    LIGHT_POINT,
    LIGHT_RECT_AREA,
    LIGHT_SPHERE_AREA,
    LIGHT_SPOT,
    PF_B8G8R8,
    PF_BAYER_BGGR8,
    PF_BAYER_GBRG8,
    PF_BAYER_GRBG8,
    PF_BAYER_RGGB8,
    PF_FLOAT32_R,
    PF_FLOAT32_RGB,
    PF_FLOAT32_RGBA,
    PF_L8,
    PF_L16,
    PF_R8G8B8,
    PF_R8G8B8A8,
    PROP_BOOL,
    PROP_BYTES,
    PROP_FLOAT32,
    PROP_FLOAT64,
    PROP_INT64,
    PROP_STRING,
    PROP_VEC3F,
    PROP_VEC4F,
    PROTOCOL_VERSION_V2,
    ROLE_AUTHORITATIVE,
    ROLE_OVERLAY_CLIENT,
    ROLE_STANDALONE,
    SENSOR_BOUNDING_BOX_CAMERA,
    SENSOR_CAMERA,
    SENSOR_DEPTH_CAMERA,
    SENSOR_GPU_RAYS,
    SENSOR_OUT_BOUNDING_BOXES,
    SENSOR_OUT_DEPTH,
    SENSOR_OUT_INTENSITY,
    SENSOR_OUT_RETURN_INDEX,
    SENSOR_OUT_RGB,
    SENSOR_OUT_RGBA,
    SENSOR_OUT_SEMANTIC_ID,
    SENSOR_OUT_THERMAL,
    SENSOR_RGBD_CAMERA,
    SENSOR_SEGMENTATION_CAMERA,
    SENSOR_THERMAL_CAMERA,
    SENSOR_WIDE_ANGLE_CAMERA,
    SETTINGS_OP_GET,
    SETTINGS_OP_RESET_DEFAULTS,
    SETTINGS_OP_SET_FEATURES,
    SETTINGS_OP_SET_TIER,
    SHM_PF_RGBA8_SRGB,
    TIER_HIGH,
    TIER_LOW,
    TIER_MEDIUM,
    TIER_ULTRA,
    TRANSPORT_SHM,
    VFLAG_CAST_SHADOWS,
    VFLAG_DEPTH_CHECK,
    VFLAG_MATERIAL,
    VFLAG_TRANSPARENCY,
    VFLAG_VISIBILITY_MASK,
    VFLAG_VISIBLE,
    VFLAG_WIREFRAME,
    AssetBlobReply,
    AssetRef,
    BoundingBoxResult,
    DynamicGeometryUpsert,
    HandshakeReply,
    LightUpsert,
    MaterialUpsert,
    NodeUpsert,
    Pose3d,
    PropertyKV,
    RayPickReply,
    RendererSettings,
    RendererSettingsReply,
    SceneConfigDelta,
    SceneDeltaBatch,
    SceneMetaEntry,
    SceneMetaReply,
    SensorBatchResult,
    SensorResultItem,
    SensorTriggerItem,
    SensorUpsert,
    SHM_PF_BGRA8_SRGB,
    SnapshotChunk,
    TransformUpdate,
    ViewportConfig,
    ViewportConfigReply,
    VisualFlagsUpdate,
    decode_asset_blob_request,
    decode_client_disconnect,
    decode_handshake_request,
    decode_ray_pick_request,
    decode_renderer_settings_request,
    decode_scene_delta_batch,
    decode_scene_meta_request,
    decode_sensor_batch_trigger,
    decode_snapshot_request,
    decode_viewport_config,
    encode_asset_blob_reply,
    encode_handshake_reply,
    encode_ray_pick_reply,
    encode_renderer_settings_reply,
    encode_scene_meta_reply,
    encode_sensor_batch_result,
    encode_snapshot_chunk,
    encode_viewport_config_reply,
)
from scene_sync import _sanitize_coplanar_overlaps
from sensors import _ColorTransform

# Gazebo camera (+X forward, +Y left, +Z up) -> Blender camera (-Z forward, +X right, +Y up)
_M_GZ_TO_BL_CAM = Matrix(
    (
        (0.0, 0.0, -1.0, 0.0),
        (-1.0, 0.0, 0.0, 0.0),
        (0.0, 1.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 1.0),
    )
)

_BLENDER_SUPPORTED_FEATURES = (
    FEATURE_IBL
    | FEATURE_AGX
    | FEATURE_SHADOWS
    | FEATURE_GI
    | FEATURE_EXPOSURE
    | FEATURE_IBL_INTENSITY
    | FEATURE_QUALITY_TIERS
)

_DEFAULT_EXPOSURE_EV100 = 9.7
_DEFAULT_IBL_LUX = 1000.0

# Gazebo visibility bitmask constants (gz/rendering/RenderTypes.hh)
GZ_VISIBILITY_GUI = 0x00000001
GZ_VISIBILITY_SELECTABLE = 0x00000002
GZ_VISIBILITY_ALL = 0x0FFFFFFF
GZ_VISIBILITY_SELECTION = 0x10000000
_GZ_VISIBILITY_GUI_ONLY_BITS = GZ_VISIBILITY_GUI | GZ_VISIBILITY_SELECTABLE


def _is_gui_only_flags(flags: int) -> bool:
    """True when flags only have GUI (0x1) or GUI|SELECTABLE (0x3) bits set."""
    f = int(flags) & 0xFFFFFFFF
    return (f & GZ_VISIBILITY_GUI) != 0 and (f & ~_GZ_VISIBILITY_GUI_ONLY_BITS) == 0


def _is_non_selectable_gui_only(flags: int) -> bool:
    """True when flags only have GZ_VISIBILITY_GUI (0x1) and NOT GZ_VISIBILITY_SELECTABLE."""
    f = int(flags) & 0xFFFFFFFF
    return (f & GZ_VISIBILITY_GUI) != 0 and (f & ~GZ_VISIBILITY_GUI) == 0


def _effective_world_scale(obj: Optional[bpy.types.Object]) -> tuple[float, float, float]:
    """Compute cumulative absolute scale along the Blender parent chain without forcing a depsgraph rebuild."""
    sx = sy = sz = 1.0
    cur = obj
    for _ in range(64):
        if cur is None:
            break
        try:
            sc = cur.scale
            sx *= abs(float(sc[0]))
            sy *= abs(float(sc[1]))
            sz *= abs(float(sc[2]))
            cur = cur.parent
        except ReferenceError:
            break
    return (sx, sy, sz)


def _cleanup_materials(mats: list[bpy.types.Material]) -> None:
    """Remove unreferenced Blender material datablocks safely."""
    for m in mats:
        if m is None:
            continue
        try:
            if m.users == 0 and not m.use_fake_user:
                bpy.data.materials.remove(m)
        except ReferenceError:
            pass


@contextlib.contextmanager
def _suppress_stdout(enabled: bool):
    if not enabled:
        yield
        return
    devnull_fd = os.open(os.devnull, os.O_WRONLY)
    saved_fd = os.dup(1)
    try:
        os.dup2(devnull_fd, 1)
        yield
    finally:
        os.dup2(saved_fd, 1)
        os.close(saved_fd)
        os.close(devnull_fd)


def _srgb_to_linear_ch(c: float) -> float:
    c = max(0.0, float(c))
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def _srgb_to_linear_rgb(rgb) -> tuple[float, float, float]:
    return (
        _srgb_to_linear_ch(rgb[0]),
        _srgb_to_linear_ch(rgb[1]),
        _srgb_to_linear_ch(rgb[2]),
    )


def _pose_to_quat(p: Pose3d) -> Quaternion:
    q = Quaternion((p.qw, p.qx, p.qy, p.qz))
    if q.magnitude > 1e-6:
        q.normalize()
    else:
        q = Quaternion((1.0, 0.0, 0.0, 0.0))
    return q


def _pose_to_mat(p: Pose3d) -> Matrix:
    return Matrix.Translation((p.px, p.py, p.pz)) @ _pose_to_quat(p).to_matrix().to_4x4()


def _mat_to_pose(m: Matrix) -> Pose3d:
    loc, rot, _scale = m.decompose()
    rot.normalize()
    return Pose3d(
        px=float(loc.x),
        py=float(loc.y),
        pz=float(loc.z),
        qx=float(rot.x),
        qy=float(rot.y),
        qz=float(rot.z),
        qw=float(rot.w),
    )


def _props_dict(props: list[PropertyKV]) -> dict[str, PropertyKV]:
    return {kv.key: kv for kv in props}


def _prop_float(props: dict[str, PropertyKV], key: str, default: Optional[float] = None) -> Optional[float]:
    kv = props.get(key)
    if kv is None:
        return default
    if kv.type == PROP_FLOAT32:
        return float(kv.vec_val[0])
    if kv.type == PROP_FLOAT64:
        return float(kv.double_val)
    if kv.type == PROP_INT64:
        return float(kv.int_val)
    if kv.type == PROP_BOOL:
        return 1.0 if kv.bool_val else 0.0
    if kv.type == PROP_STRING:
        try:
            return float(kv.str_val)
        except ValueError:
            return default
    return default


def _prop_str(props: dict[str, PropertyKV], key: str, default: str = "") -> str:
    kv = props.get(key)
    if kv is None:
        return default
    if kv.type == PROP_STRING:
        return kv.str_val
    return default


def _prop_int(props: dict[str, PropertyKV], key: str, default: Optional[int] = None) -> Optional[int]:
    kv = props.get(key)
    if kv is None:
        return default
    if kv.type == PROP_INT64:
        return int(kv.int_val)
    if kv.type == PROP_BOOL:
        return 1 if kv.bool_val else 0
    if kv.type == PROP_FLOAT32:
        return int(round(kv.vec_val[0]))
    if kv.type == PROP_FLOAT64:
        return int(round(kv.double_val))
    if kv.type == PROP_STRING:
        try:
            return int(kv.str_val)
        except ValueError:
            return default
    return default


def _prop_bool(props: dict[str, PropertyKV], key: str, default: Optional[bool] = None) -> Optional[bool]:
    kv = props.get(key)
    if kv is None:
        return default
    if kv.type == PROP_BOOL:
        return bool(kv.bool_val)
    if kv.type == PROP_INT64:
        return kv.int_val != 0
    if kv.type == PROP_FLOAT32:
        return abs(kv.vec_val[0]) > 0.5
    if kv.type == PROP_FLOAT64:
        return abs(kv.double_val) > 0.5
    if kv.type == PROP_STRING:
        s = kv.str_val.strip().lower()
        if s in ("1", "true", "yes", "on"):
            return True
        if s in ("0", "false", "no", "off"):
            return False
    return default


def _prop_vec4(
    props: dict[str, PropertyKV], key: str, default: Optional[tuple[float, float, float, float]] = None
) -> Optional[tuple[float, float, float, float]]:
    kv = props.get(key)
    if kv is None:
        return default
    if kv.type == PROP_VEC4F:
        return (float(kv.vec_val[0]), float(kv.vec_val[1]), float(kv.vec_val[2]), float(kv.vec_val[3]))
    if kv.type == PROP_VEC3F:
        return (float(kv.vec_val[0]), float(kv.vec_val[1]), float(kv.vec_val[2]), 1.0)
    return default


def _prop_bytes(props: dict[str, PropertyKV], key: str) -> Optional[bytes]:
    kv = props.get(key)
    if kv is None:
        return None
    if kv.type == PROP_BYTES and kv.bytes_val:
        return kv.bytes_val
    return None


def _convert_rgba_to_pixel_format(
    rgba_u8: np.ndarray,
    pixel_format: int,
    out_mask: int,
    lin_rgba: Optional[np.ndarray] = None,
) -> tuple[bytes, int, int]:
    """Convert a top-down (H, W, 4) uint8 sRGB (and optional float32 linear) image into
    the requested Gazebo PixelFormat. Returns (bytes, pixel_format, output_mask_bits)."""
    h, w = int(rgba_u8.shape[0]), int(rgba_u8.shape[1])
    want_rgba = bool(out_mask & SENSOR_OUT_RGBA) or (pixel_format == PF_R8G8B8A8)
    if pixel_format == PF_FLOAT32_R:
        src = lin_rgba[:, :, :3] if lin_rgba is not None else (rgba_u8[:, :, :3].astype(np.float32) * (1.0 / 255.0))
        lum = (0.2126 * src[:, :, 0] + 0.7152 * src[:, :, 1] + 0.0722 * src[:, :, 2]).astype("<f4")
        return np.ascontiguousarray(lum).tobytes(), PF_FLOAT32_R, SENSOR_OUT_RGB
    if pixel_format == PF_FLOAT32_RGB:
        src = lin_rgba[:, :, :3] if lin_rgba is not None else (rgba_u8[:, :, :3].astype(np.float32) * (1.0 / 255.0))
        return np.ascontiguousarray(src, dtype="<f4").tobytes(), PF_FLOAT32_RGB, SENSOR_OUT_RGB
    if pixel_format == PF_FLOAT32_RGBA:
        src = lin_rgba if lin_rgba is not None else (rgba_u8.astype(np.float32) * (1.0 / 255.0))
        return np.ascontiguousarray(src, dtype="<f4").tobytes(), PF_FLOAT32_RGBA, SENSOR_OUT_RGBA
    if pixel_format == PF_L8:
        rgb_f = rgba_u8[:, :, :3].astype(np.float32)
        lum = np.clip(
            np.rint(0.2126 * rgb_f[:, :, 0] + 0.7152 * rgb_f[:, :, 1] + 0.0722 * rgb_f[:, :, 2]),
            0.0,
            255.0,
        ).astype(np.uint8)
        return np.ascontiguousarray(lum).tobytes(), PF_L8, SENSOR_OUT_RGB
    if pixel_format == PF_L16:
        if lin_rgba is not None:
            c = np.clip(lin_rgba[:, :, :3], 0.0, 1.0)
            srgb = np.where(c <= 0.0031308, c * 12.92, 1.055 * np.power(c, 1.0 / 2.4) - 0.055)
            lum_f = 0.2126 * srgb[:, :, 0] + 0.7152 * srgb[:, :, 1] + 0.0722 * srgb[:, :, 2]
            lum16 = np.clip(np.rint(lum_f * 65535.0), 0.0, 65535.0).astype("<u2")
        else:
            rgb_f = rgba_u8[:, :, :3].astype(np.float32)
            lum8 = 0.2126 * rgb_f[:, :, 0] + 0.7152 * rgb_f[:, :, 1] + 0.0722 * rgb_f[:, :, 2]
            lum16 = np.clip(np.rint(lum8 * 257.0), 0.0, 65535.0).astype("<u2")
        return np.ascontiguousarray(lum16).tobytes(), PF_L16, SENSOR_OUT_RGB
    if pixel_format in (PF_BAYER_RGGB8, PF_BAYER_BGGR8, PF_BAYER_GBRG8, PF_BAYER_GRBG8):
        bayer = np.empty((h, w), dtype=np.uint8)
        if pixel_format == PF_BAYER_RGGB8:
            c00, c01, c10, c11 = 0, 1, 1, 2
        elif pixel_format == PF_BAYER_BGGR8:
            c00, c01, c10, c11 = 2, 1, 1, 0
        elif pixel_format == PF_BAYER_GBRG8:
            c00, c01, c10, c11 = 1, 2, 0, 1
        else:  # PF_BAYER_GRBG8
            c00, c01, c10, c11 = 1, 0, 2, 1
        bayer[0::2, 0::2] = rgba_u8[0::2, 0::2, c00]
        bayer[0::2, 1::2] = rgba_u8[0::2, 1::2, c01]
        bayer[1::2, 0::2] = rgba_u8[1::2, 0::2, c10]
        bayer[1::2, 1::2] = rgba_u8[1::2, 1::2, c11]
        return np.ascontiguousarray(bayer).tobytes(), pixel_format, SENSOR_OUT_RGB
    if pixel_format == PF_B8G8R8:
        bgr = np.ascontiguousarray(rgba_u8[:, :, [2, 1, 0]], dtype=np.uint8)
        return bgr.tobytes(), PF_B8G8R8, SENSOR_OUT_RGB
    if want_rgba:
        return np.ascontiguousarray(rgba_u8, dtype=np.uint8).tobytes(), PF_R8G8B8A8, SENSOR_OUT_RGBA
    return np.ascontiguousarray(rgba_u8[:, :, :3], dtype=np.uint8).tobytes(), PF_R8G8B8, SENSOR_OUT_RGB


def _bilinear_sample_rgb(
    img: np.ndarray, u: np.ndarray, v: np.ndarray, *, wrap_x: bool = False
) -> np.ndarray:
    """Vectorized bilinear sample of (H_src, W_src, C) uint8/float image at normalized u,v in [0,1]."""
    sh, sw = int(img.shape[0]), int(img.shape[1])
    if wrap_x:
        fx = (u * sw - 0.5) % float(sw)
        x0 = np.floor(fx).astype(np.int32) % sw
        x1 = (x0 + 1) % sw
        wx = (fx - np.floor(fx))[..., None].astype(np.float32)
    else:
        fx = np.clip(u * sw - 0.5, 0.0, float(sw - 1))
        x0 = np.floor(fx).astype(np.int32)
        x1 = np.minimum(x0 + 1, sw - 1)
        wx = (fx - x0)[..., None].astype(np.float32)
    fy = np.clip(v * sh - 0.5, 0.0, float(sh - 1))
    y0 = np.floor(fy).astype(np.int32)
    y1 = np.minimum(y0 + 1, sh - 1)
    wy = (fy - y0)[..., None].astype(np.float32)
    c00 = img[y0, x0].astype(np.float32)
    c10 = img[y0, x1].astype(np.float32)
    c01 = img[y1, x0].astype(np.float32)
    c11 = img[y1, x1].astype(np.float32)
    return (c00 * (1.0 - wx) + c10 * wx) * (1.0 - wy) + (c01 * (1.0 - wx) + c11 * wx) * wy


def _kelvin_to_rgb(kelvin: float) -> tuple[float, float, float]:
    """Approximate blackbody color temperature in Kelvin to linear RGB."""
    t = max(1000.0, min(40000.0, kelvin)) / 100.0
    if t <= 66.0:
        r = 1.0
        g = max(0.0, min(1.0, (99.4708025861 * math.log(max(t, 1.0)) - 161.1195681661) / 255.0))
        b = 0.0 if t <= 19.0 else max(0.0, min(1.0, (138.5177312231 * math.log(t - 10.0) - 305.0447927307) / 255.0))
    else:
        r = max(0.0, min(1.0, (329.698727446 * ((t - 60.0) ** -0.1332047592)) / 255.0))
        g = max(0.0, min(1.0, (288.1221695283 * ((t - 60.0) ** -0.0755148492)) / 255.0))
        b = 1.0
    return _srgb_to_linear_rgb((r, g, b))


def _strip_uri_prefix(uri: str) -> str:
    if uri.startswith("file://"):
        return uri[7:]
    return uri


def _strip_model_prefix(uri: str) -> str:
    if uri.startswith("model://"):
        return uri[8:]
    if uri.startswith("package://"):
        return uri[10:]
    return uri


def _guess_asset_kind(path: str) -> int:
    ext = Path(path).suffix.lower()
    if ext in (".glb", ".gltf"):
        return ASSET_MESH_GLTF
    if ext in (".usd", ".usda", ".usdc"):
        return ASSET_MESH_USD
    if ext == ".dae":
        return ASSET_MESH_COLLADA
    if ext == ".obj":
        return ASSET_MESH_OBJ
    if ext == ".stl":
        return ASSET_MESH_STL
    if ext in (".png", ".jpg", ".jpeg", ".ktx2", ".tga", ".bmp"):
        return ASSET_TEXTURE_2D
    if ext in (".hdr", ".exr"):
        return ASSET_ENVIRONMENT_HDR
    if ext == ".mtlx":
        return ASSET_MATERIALX
    if ext == ".ies":
        return ASSET_IES_PROFILE
    return ASSET_UNKNOWN


VP_STAGE_INTERACTIVE = 0
VP_STAGE_SETTLED = 1
VP_STAGE_PHOTOREAL = 2
VP_STAGE_DONE = 3

_MAX_RENDER_DIM = 1920


def _pose_changed(a: Pose3d, b: Pose3d, eps: float = 1e-6) -> bool:
    if (
        abs(a.px - b.px) > eps
        or abs(a.py - b.py) > eps
        or abs(a.pz - b.pz) > eps
    ):
        return True
    dot = a.qx * b.qx + a.qy * b.qy + a.qz * b.qz + a.qw * b.qw
    return abs(dot) < (1.0 - eps)


def _vec3_changed(
    a: tuple[float, float, float], b: tuple[float, float, float], eps: float = 1e-6
) -> bool:
    return (
        abs(a[0] - b[0]) > eps
        or abs(a[1] - b[1]) > eps
        or abs(a[2] - b[2]) > eps
    )


def _set_smooth(mesh, smooth: bool = True) -> None:
    if len(mesh.polygons) > 0:
        mesh.polygons.foreach_set("use_smooth", [smooth] * len(mesh.polygons))


def _geom_scale_for_node(spec: NodeUpsert) -> tuple[float, float, float]:
    gk = spec.geom_kind
    p = spec.geom_params
    if gk == GEOM_BOX and p[0] > 0.0 and p[1] > 0.0 and p[2] > 0.0:
        return (p[0], p[1], p[2])
    if gk == GEOM_SPHERE and p[0] > 0.0:
        return (p[0], p[0], p[0])
    if gk in (GEOM_CYLINDER, GEOM_CONE) and p[0] > 0.0 and p[1] > 0.0:
        return (p[0], p[0], p[1])
    if gk == GEOM_PLANE and p[0] > 0.0 and p[1] > 0.0:
        return (p[0], p[1], 1.0)
    return (1.0, 1.0, 1.0)


def _color_from_label(label: int) -> tuple[int, int, int]:
    """Deterministic vibrant RGB color for semantic segmentation visualization."""
    if label == 0:
        return (0, 0, 0)
    h = ((label * 2654435761) & 0xFFFFFFFF)
    r = 64 + (h & 0xBF)
    g = 64 + ((h >> 8) & 0xBF)
    b = 64 + ((h >> 16) & 0xBF)
    return (int(r), int(g), int(b))


# ============================================================================
# Pure-Python COLLADA (.dae) Importer (Blender 5.0 removed wm.collada_import)
# ============================================================================

def _parse_dae_meshes(path: Path) -> list[tuple[str, bpy.types.Mesh, Matrix]]:
    """Lightweight pure-Python COLLADA mesh loader for standard Gazebo .dae assets."""
    try:
        tree = ET.parse(str(path))
        root = tree.getroot()
    except Exception:
        return []

    def strip_ns(tag: str) -> str:
        return tag.split("}", 1)[-1] if "}" in tag else tag

    # Parse asset unit & up_axis
    unit_scale = 1.0
    up_axis = "Z_UP"
    for elem in root:
        if strip_ns(elem.tag) == "asset":
            for ch in elem:
                t = strip_ns(ch.tag)
                if t == "unit":
                    try:
                        unit_scale = float(ch.attrib.get("meter", "1.0"))
                    except ValueError:
                        pass
                elif t == "up_axis" and ch.text:
                    up_axis = ch.text.strip().upper()

    axis_mat = Matrix.Identity(4)
    if up_axis == "Y_UP":
        axis_mat = Matrix.Rotation(math.pi * 0.5, 4, "X")
    elif up_axis == "X_UP":
        axis_mat = Matrix.Rotation(-math.pi * 0.5, 4, "Y")
    if abs(unit_scale - 1.0) > 1e-6:
        axis_mat = axis_mat @ Matrix.Diagonal((unit_scale, unit_scale, unit_scale, 1.0))

    results: list[tuple[str, bpy.types.Mesh, Matrix]] = []
    mesh_idx = 0

    for lib in root:
        if strip_ns(lib.tag) != "library_geometries":
            continue
        for geom in lib:
            if strip_ns(geom.tag) != "geometry":
                continue
            gname = geom.attrib.get("name") or geom.attrib.get("id") or f"dae_{mesh_idx}"
            for mnode in geom:
                if strip_ns(mnode.tag) != "mesh":
                    continue
                sources: dict[str, tuple[np.ndarray, int]] = {}
                vertices_map: dict[str, str] = {}
                for ch in mnode:
                    t = strip_ns(ch.tag)
                    if t == "source":
                        sid = ch.attrib.get("id", "")
                        farr = None
                        stride = 3
                        for sub in ch:
                            st = strip_ns(sub.tag)
                            if st == "float_array" and sub.text:
                                farr = np.fromstring(sub.text, sep=" ", dtype=np.float32)
                            elif st == "technique_common":
                                for acc in sub:
                                    if strip_ns(acc.tag) == "accessor":
                                        stride = int(acc.attrib.get("stride", "3"))
                        if sid and farr is not None:
                            sources[sid] = (farr, stride)
                    elif t == "vertices":
                        vid = ch.attrib.get("id", "")
                        for inp in ch:
                            if strip_ns(inp.tag) == "input" and inp.attrib.get("semantic") == "POSITION":
                                vertices_map[vid] = inp.attrib.get("source", "").lstrip("#")

                all_verts: list[np.ndarray] = []
                all_tris: list[tuple[int, int, int]] = []
                vert_offset = 0

                for ch in mnode:
                    t = strip_ns(ch.tag)
                    if t not in ("triangles", "polylist", "polygons"):
                        continue
                    pos_src_id = ""
                    pos_offset = 0
                    max_offset = 0
                    vcount_list = None
                    p_elems = []
                    for sub in ch:
                        st = strip_ns(sub.tag)
                        if st == "input":
                            off = int(sub.attrib.get("offset", "0"))
                            max_offset = max(max_offset, off)
                            sem = sub.attrib.get("semantic", "")
                            src = sub.attrib.get("source", "").lstrip("#")
                            if sem == "VERTEX":
                                pos_src_id = vertices_map.get(src, src)
                                pos_offset = off
                            elif sem == "POSITION" and not pos_src_id:
                                pos_src_id = src
                                pos_offset = off
                        elif st == "vcount" and sub.text:
                            vcount_list = [int(x) for x in sub.text.split()]
                        elif st == "p" and sub.text:
                            p_elems.append([int(x) for x in sub.text.split()])

                    if pos_src_id not in sources or not p_elems:
                        continue
                    farr, stride = sources[pos_src_id]
                    if stride < 3 or len(farr) < 3:
                        continue
                    vcount = len(farr) // stride
                    pos_arr = farr[: vcount * stride].reshape((vcount, stride))[:, :3]
                    step = max_offset + 1

                    all_verts.append(pos_arr)
                    if t == "triangles":
                        raw = p_elems[0]
                        n_idx = len(raw) // step
                        for k in range(0, n_idx - 2, 3):
                            i0 = raw[(k + 0) * step + pos_offset] + vert_offset
                            i1 = raw[(k + 1) * step + pos_offset] + vert_offset
                            i2 = raw[(k + 2) * step + pos_offset] + vert_offset
                            if i0 != i1 and i1 != i2 and i2 != i0:
                                all_tris.append((i0, i1, i2))
                    elif t == "polylist" and vcount_list is not None:
                        raw = p_elems[0]
                        cursor = 0
                        for nv in vcount_list:
                            if nv >= 3 and (cursor + nv) * step <= len(raw):
                                i0 = raw[cursor * step + pos_offset] + vert_offset
                                for k in range(1, nv - 1):
                                    i1 = raw[(cursor + k) * step + pos_offset] + vert_offset
                                    i2 = raw[(cursor + k + 1) * step + pos_offset] + vert_offset
                                    if i0 != i1 and i1 != i2 and i2 != i0:
                                        all_tris.append((i0, i1, i2))
                            cursor += nv
                    else:
                        for raw in p_elems:
                            nv = len(raw) // step
                            if nv >= 3:
                                i0 = raw[pos_offset] + vert_offset
                                for k in range(1, nv - 1):
                                    i1 = raw[k * step + pos_offset] + vert_offset
                                    i2 = raw[(k + 1) * step + pos_offset] + vert_offset
                                    if i0 != i1 and i1 != i2 and i2 != i0:
                                        all_tris.append((i0, i1, i2))
                    vert_offset += vcount

                if not all_verts or not all_tris:
                    continue

                verts_np = np.concatenate(all_verts, axis=0)
                verts_np = np.nan_to_num(verts_np, nan=0.0, posinf=0.0, neginf=0.0)
                tris_np = np.asarray(all_tris, dtype=np.int32)
                valid = (
                    (tris_np[:, 0] >= 0)
                    & (tris_np[:, 1] >= 0)
                    & (tris_np[:, 2] >= 0)
                    & (tris_np[:, 0] < len(verts_np))
                    & (tris_np[:, 1] < len(verts_np))
                    & (tris_np[:, 2] < len(verts_np))
                )
                tris_np = tris_np[valid]
                if len(tris_np) == 0:
                    continue

                mesh = bpy.data.meshes.new(name=f"gz_dae_{mesh_idx}_{gname[:24]}")
                mesh.vertices.add(len(verts_np))
                mesh.vertices.foreach_set("co", np.ascontiguousarray(verts_np, dtype=np.float32).ravel())
                n_tri = len(tris_np)
                mesh.loops.add(n_tri * 3)
                mesh.loops.foreach_set("vertex_index", np.ascontiguousarray(tris_np.ravel(), dtype=np.int32))
                mesh.polygons.add(n_tri)
                mesh.polygons.foreach_set("loop_start", np.arange(0, n_tri * 3, 3, dtype=np.int32))
                mesh.polygons.foreach_set("loop_total", np.full(n_tri, 3, dtype=np.int32))
                mesh.polygons.foreach_set("use_smooth", np.ones(n_tri, dtype=bool))
                mesh.validate(verbose=False, clean_customdata=False)
                mesh.update(calc_edges=True)
                mesh.use_fake_user = True
                results.append((gname, mesh, axis_mat.copy()))
                mesh_idx += 1

    return results


# ============================================================================
# Dynamic Geometry Builder (Unlit 3D Ribbons / Octahedra / Triangles)
# ============================================================================

def _build_dynamic_geom_mesh(
    dg: DynamicGeometryUpsert,
    name: str,
    fallback_rgba: tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0),
    scale_hint: float = 1.0,
) -> tuple[Optional[bpy.types.Mesh], bool]:
    """Convert DynamicGeometryUpsert into a renderable Blender mesh with vertex Color attribute.
    Returns (mesh, has_alpha_blend).
    """
    pos = dg.positions
    if pos is None or pos.size < 3:
        return None, False
    vcount = pos.size // 3
    pts = np.nan_to_num(pos[: vcount * 3].reshape((vcount, 3)), nan=0.0, posinf=0.0, neginf=0.0).astype(
        np.float32
    )

    if dg.colors is not None and dg.colors.size >= vcount * 4:
        cols = np.clip(
            np.nan_to_num(dg.colors[: vcount * 4].reshape((vcount, 4)), nan=1.0), 0.0, 1.0
        ).astype(np.float32)
        if dg.material_id != 0:
            fb = np.asarray(fallback_rgba, dtype=np.float32)
            # If vertex colors are all default white (1,1,1,1) while a non-white
            # material is bound (e.g. Marker::AddPoint(pt) + SetMaterial), use material RGBA.
            if bool(np.all(cols > 0.995)) and bool(np.any(fb < 0.995)):
                cols = np.broadcast_to(fb, (vcount, 4)).copy()
            elif fb[3] < 0.995 and bool(np.all(cols[:, 3] > 0.995)):
                # Preserve material transparency when AddPoint passed Diffuse() with alpha=1.0
                cols[:, 3] = fb[3]
    else:
        cols = np.broadcast_to(np.asarray(fallback_rgba, dtype=np.float32), (vcount, 4)).copy()

    if dg.indices is not None and dg.indices.size > 0:
        idx = dg.indices.astype(np.int64)
        idx = idx[(idx >= 0) & (idx < vcount)]
        if idx.size == 0:
            return None, False
        pts = pts[idx]
        cols = cols[idx]
        vcount = len(pts)

    has_alpha = bool(np.any(cols[:, 3] < 0.99))

    # Convert sRGB vertex colors to linear for Blender Emission shader
    cols_lin = cols.copy()
    rgb = cols_lin[:, :3]
    cols_lin[:, :3] = np.where(rgb <= 0.04045, rgb / 12.92, np.power((rgb + 0.055) / 1.055, 2.4))

    pt = dg.prim_type
    eff_scale = max(1e-3, float(scale_hint))

    if pt in (DYN_LINES, DYN_LINE_STRIP):
        if pt == DYN_LINES:
            n_seg = vcount // 2
            if n_seg == 0:
                return None, False
            p0 = pts[0 : n_seg * 2 : 2]
            p1 = pts[1 : n_seg * 2 : 2]
            c0 = cols_lin[0 : n_seg * 2 : 2]
            c1 = cols_lin[1 : n_seg * 2 : 2]
        else:
            if vcount < 2:
                return None, False
            n_seg = vcount - 1
            p0 = pts[:-1]
            p1 = pts[1:]
            c0 = cols_lin[:-1]
            c1 = cols_lin[1:]

        d = p1 - p0
        lengths = np.linalg.norm(d, axis=1, keepdims=True)
        valid = lengths[:, 0] > 1e-6
        if not np.any(valid):
            return None, False
        p0, p1, c0, c1, d, lengths = p0[valid], p1[valid], c0[valid], c1[valid], d[valid], lengths[valid]
        n_seg = len(p0)
        d_unit = d / lengths

        # Orthonormal frame (u, v) perpendicular to each line segment
        ref = np.where(
            np.abs(d_unit[:, 2:3]) < 0.9,
            np.array([[0.0, 0.0, 1.0]], dtype=np.float32),
            np.array([[1.0, 0.0, 0.0]], dtype=np.float32),
        )
        u = np.cross(d_unit, ref)
        u_len = np.linalg.norm(u, axis=1, keepdims=True)
        u = u / np.maximum(u_len, 1e-6)
        v = np.cross(d_unit, u)

        # Crisp adaptive 3D prism radius: scales down cleanly for small crosshairs
        # (e.g. COMVisual) and compensates for non-unit parent scale, while keeping
        # grids, wireboxes, and light rays clearly visible in EEVEE & Cycles.
        lw = max(1.0, float(dg.line_width))
        base_world_rad = min(0.018, max(0.003, lw * 0.0025))
        world_med_len = float(np.median(lengths)) * eff_scale
        world_rad = min(base_world_rad, max(0.0008, world_med_len * 0.018))
        rad = world_rad / eff_scale
        u_r = u * rad
        v_r = v * rad

        # 8 vertices per segment (4 at p0, 4 at p1) -> 4 side quads (8 triangles)
        verts = np.empty((n_seg, 8, 3), dtype=np.float32)
        verts[:, 0] = p0 + u_r
        verts[:, 1] = p0 + v_r
        verts[:, 2] = p0 - u_r
        verts[:, 3] = p0 - v_r
        verts[:, 4] = p1 + u_r
        verts[:, 5] = p1 + v_r
        verts[:, 6] = p1 - u_r
        verts[:, 7] = p1 - v_r

        vcols = np.empty((n_seg, 8, 4), dtype=np.float32)
        vcols[:, 0:4] = c0[:, None, :]
        vcols[:, 4:8] = c1[:, None, :]

        # 4 quads per segment = 16 loop vertex indices per segment
        base = (np.arange(n_seg, dtype=np.int32) * 8)[:, None]
        quad_tpl = np.array(
            [0, 1, 5, 4, 1, 2, 6, 5, 2, 3, 7, 6, 3, 0, 4, 7], dtype=np.int32
        )[None, :]
        loop_vidx = (base + quad_tpl).ravel()
        n_polys = n_seg * 4

        mesh = bpy.data.meshes.new(name)
        mesh.vertices.add(n_seg * 8)
        mesh.vertices.foreach_set("co", verts.reshape(-1))
        mesh.loops.add(n_polys * 4)
        mesh.loops.foreach_set("vertex_index", loop_vidx)
        mesh.polygons.add(n_polys)
        mesh.polygons.foreach_set("loop_start", np.arange(0, n_polys * 4, 4, dtype=np.int32))
        mesh.polygons.foreach_set("loop_total", np.full(n_polys, 4, dtype=np.int32))
        mesh.polygons.foreach_set("use_smooth", np.zeros(n_polys, dtype=bool))
        mesh.update(calc_edges=True)

        ca = mesh.color_attributes.new(name="Color", type="FLOAT_COLOR", domain="POINT")
        ca.data.foreach_set("color", vcols.reshape(-1))
        return mesh, has_alpha

    if pt == DYN_POINTS:
        # Small octahedra (6 verts, 8 tris per point)
        lw = max(1.0, float(dg.line_width))
        rad = min(0.035, max(0.005, lw * 0.005)) / eff_scale
        oct_offs = np.array(
            [
                [rad, 0.0, 0.0],
                [-rad, 0.0, 0.0],
                [0.0, rad, 0.0],
                [0.0, -rad, 0.0],
                [0.0, 0.0, rad],
                [0.0, 0.0, -rad],
            ],
            dtype=np.float32,
        )
        oct_tris = np.array(
            [
                0, 2, 4, 2, 1, 4, 1, 3, 4, 3, 0, 4,
                2, 0, 5, 1, 2, 5, 3, 1, 5, 0, 3, 5,
            ],
            dtype=np.int32,
        )
        verts = (pts[:, None, :] + oct_offs[None, :, :]).reshape(-1, 3)
        vcols = np.repeat(cols_lin, 6, axis=0)
        base = (np.arange(vcount, dtype=np.int32) * 6)[:, None]
        loop_vidx = (base + oct_tris[None, :]).ravel()
        n_polys = vcount * 8

        mesh = bpy.data.meshes.new(name)
        mesh.vertices.add(vcount * 6)
        mesh.vertices.foreach_set("co", verts.reshape(-1))
        mesh.loops.add(n_polys * 3)
        mesh.loops.foreach_set("vertex_index", loop_vidx)
        mesh.polygons.add(n_polys)
        mesh.polygons.foreach_set("loop_start", np.arange(0, n_polys * 3, 3, dtype=np.int32))
        mesh.polygons.foreach_set("loop_total", np.full(n_polys, 3, dtype=np.int32))
        mesh.update(calc_edges=True)

        ca = mesh.color_attributes.new(name="Color", type="FLOAT_COLOR", domain="POINT")
        ca.data.foreach_set("color", vcols.reshape(-1))
        return mesh, has_alpha

    # TRIANGLES / TRIANGLE_STRIP / TRIANGLE_FAN
    if vcount < 3:
        return None, False
    if pt == DYN_TRIANGLES:
        n_tri = vcount // 3
        tri_idx = np.arange(n_tri * 3, dtype=np.int32).reshape((n_tri, 3))
    elif pt == DYN_TRIANGLE_STRIP:
        n_tri = vcount - 2
        i = np.arange(n_tri, dtype=np.int32)
        even = (i % 2) == 0
        tri_idx = np.empty((n_tri, 3), dtype=np.int32)
        tri_idx[:, 0] = i
        tri_idx[:, 1] = np.where(even, i + 1, i + 2)
        tri_idx[:, 2] = np.where(even, i + 2, i + 1)
    elif pt == DYN_TRIANGLE_FAN:
        n_tri = vcount - 2
        i = np.arange(1, n_tri + 1, dtype=np.int32)
        tri_idx = np.stack([np.zeros(n_tri, dtype=np.int32), i, i + 1], axis=1)
    else:
        return None, False

    mesh = bpy.data.meshes.new(name)
    mesh.vertices.add(vcount)
    mesh.vertices.foreach_set("co", np.ascontiguousarray(pts, dtype=np.float32).ravel())
    mesh.loops.add(n_tri * 3)
    mesh.loops.foreach_set("vertex_index", np.ascontiguousarray(tri_idx.ravel(), dtype=np.int32))
    mesh.polygons.add(n_tri)
    mesh.polygons.foreach_set("loop_start", np.arange(0, n_tri * 3, 3, dtype=np.int32))
    mesh.polygons.foreach_set("loop_total", np.full(n_tri, 3, dtype=np.int32))
    mesh.validate(verbose=False, clean_customdata=False)
    mesh.update(calc_edges=True)

    ca = mesh.color_attributes.new(name="Color", type="FLOAT_COLOR", domain="POINT")
    ca.data.foreach_set("color", np.ascontiguousarray(cols_lin, dtype=np.float32).ravel())
    return mesh, has_alpha


# ============================================================================
# Server State Records
# ============================================================================

@dataclass
class _TemplatePart:
    name: str
    mesh: bpy.types.Mesh
    rel_matrix: Matrix
    materials: list[Optional[bpy.types.Material]]


@dataclass
class _ClientSession:
    client_id: int
    role: int
    client_name: str
    namespace_prefix: str
    asset_root_uris: list[str]
    last_activity: float
    last_epoch: int = 0
    last_seq: int = 0


@dataclass
class _MaterialRecord:
    spec: MaterialUpsert
    bl_mat: bpy.types.Material


@dataclass
class _NodeRecord:
    spec: NodeUpsert
    namespace_prefix: str
    root_obj: bpy.types.Object
    mesh_objs: list[bpy.types.Object] = field(default_factory=list)
    orig_materials: dict[str, list[Optional[bpy.types.Material]]] = field(default_factory=dict)
    override_materials: list[bpy.types.Material] = field(default_factory=list)
    linear_velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)
    angular_velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)
    has_laser_retro: bool = False
    laser_retro: float = 0.0
    temperature_map_uri: str = ""
    temperature_min: float = 0.0
    temperature_max: float = 0.0
    top_level_node_id: int = 0
    asset_roots: list[str] = field(default_factory=list)


@dataclass
class _LightRecord:
    spec: LightUpsert
    bl_obj: bpy.types.Object


@dataclass
class _SensorRecord:
    spec: SensorUpsert
    namespace_prefix: str
    cam_obj: bpy.types.Object
    kx_sq: Optional[np.ndarray] = None
    ky_sq: Optional[np.ndarray] = None
    depth_slopes_key: Optional[tuple] = None
    wide_lut_key: Optional[tuple] = None
    wide_lut: Optional[dict] = None


@dataclass
class _DynamicGeomRecord:
    spec: DynamicGeometryUpsert
    bl_obj: bpy.types.Object
    visibility_flags: int = 0xFFFFFFFF


@dataclass
class _ViewportState:
    client_id: int
    camera_id: int
    namespace_prefix: str
    config: ViewportConfig
    cam_obj: bpy.types.Object
    owns_cam: bool = True
    generation: int = 0
    width: int = 0
    height: int = 0
    pixel_format: int = SHM_PF_RGBA8_SRGB
    shm_name: str = ""
    active: bool = True
    dirty: bool = True
    frame_count: int = 0
    stage: int = VP_STAGE_INTERACTIVE
    last_change_time: float = field(default_factory=time.monotonic)
    last_render_ms: float = 0.0
    last_sample_count: int = 0


@dataclass
class _NamespaceState:
    prefix: str
    collection: bpy.types.Collection
    materials: dict[int, _MaterialRecord] = field(default_factory=dict)
    nodes: dict[int, _NodeRecord] = field(default_factory=dict)
    lights: dict[int, _LightRecord] = field(default_factory=dict)
    sensors: dict[int, _SensorRecord] = field(default_factory=dict)
    dynamic_geoms: dict[int, _DynamicGeomRecord] = field(default_factory=dict)
    entity_to_nodes: dict[int, list[int]] = field(default_factory=dict)


@dataclass
class _SettingsState:
    tier: int
    enabled_features: int
    exposure_ev: float
    ibl_intensity: float


# ============================================================================
# Blender 5.0 Wire Protocol v2 Server
# ============================================================================

class BlenderV2Server:
    """Wire Protocol v2 (`gz-rendering-remote`) external renderer backed by Blender 5.0."""

    def __init__(
        self,
        session: str = "default",
        endpoint: str = "tcp/127.0.0.1:17447",
        engine: str = "eevee",
        quality: Optional[str] = None,
        width: int = 1280,
        height: int = 720,
        target_fps: Optional[float] = None,
        env_map: Optional[str] = None,
        no_default_ibl: bool = False,
        ibl_intensity: Optional[float] = None,
        exposure_ev: Optional[float] = None,
        gi_override: Optional[str] = None,
        camera_pose: Optional[tuple[float, float, float, float, float, float]] = None,
        camera_hfov: float = 1.0472,
        enable_default_viewport: bool = False,
        screenshot_path: Optional[str] = None,
        screenshot_after_frames: int = 1,
        max_frames: int = 0,
        client_timeout_sec: float = 30.0,
        sensor_samples: int = 4,
        save_blend_path: Optional[str] = None,
        show_blender: bool = False,
        verbose: bool = False,
    ) -> None:
        self.session = session
        self.endpoint = endpoint
        self.default_width = max(16, int(width))
        self.default_height = max(16, int(height))
        self.verbose = bool(verbose)
        self.show_blender = bool(show_blender) and (not bpy.app.background)
        self.sensor_samples = max(1, int(sensor_samples))
        self.client_timeout_sec = float(client_timeout_sec)
        self.screenshot_path = screenshot_path
        self.screenshot_after_frames = max(1, int(screenshot_after_frames))
        self.max_frames = max(0, int(max_frames))
        self.save_blend_path = save_blend_path
        self.should_exit = False
        self._screenshot_saved = False
        self._total_viewport_frames = 0

        # Interactive viewport preview & --show-blender UI state
        self.auto_sync_blender = True
        self.mirror_viewport_shading = self.show_blender
        self.include_viewport_overlays = False
        self.use_blender_viewport_camera = False
        self.last_render_ms = 0.0
        self.last_sample_count = 0
        self.settle_delay_s = 0.22
        self._blender_interaction_until = 0.0
        self._debug_viewport_initialized = False
        self._offscreen = None
        self._offscreen_size: tuple[int, int] = (0, 0)
        self._last_gc_check = time.monotonic()
        self._next_vp_tick = time.monotonic()

        # Resolve CLI quality tier & features
        q_lower = (quality or "").strip().lower()
        if q_lower == "low":
            init_tier = TIER_LOW
        elif q_lower == "medium":
            init_tier = TIER_MEDIUM
        elif q_lower == "high":
            init_tier = TIER_HIGH
        elif q_lower in ("ultra", "photoreal"):
            init_tier = TIER_ULTRA
        elif engine == "cycles":
            init_tier = TIER_HIGH
        else:
            init_tier = TIER_MEDIUM

        init_features = FEATURE_IBL | FEATURE_AGX | FEATURE_SHADOWS
        if init_tier != TIER_LOW:
            init_features |= FEATURE_GI
        if no_default_ibl or (env_map and env_map.strip().lower() == "none"):
            init_features &= ~FEATURE_IBL
        if gi_override is not None:
            if gi_override.lower() == "off":
                init_features &= ~FEATURE_GI
            elif gi_override.lower() == "on":
                init_features |= FEATURE_GI

        # Normalize CLI exposure_ev (accepts either Blender stops [-5..+5] or EV100 [>5])
        if exposure_ev is None:
            init_exp = _DEFAULT_EXPOSURE_EV100
        elif abs(exposure_ev) <= 5.0:
            init_exp = _DEFAULT_EXPOSURE_EV100 - float(exposure_ev)
        else:
            init_exp = float(exposure_ev)

        # Normalize CLI ibl_intensity (accepts either multiplier <=20 or lux >20)
        if ibl_intensity is None:
            init_ibl = _DEFAULT_IBL_LUX
        elif ibl_intensity <= 20.0:
            init_ibl = max(0.0, float(ibl_intensity)) * 1000.0
        else:
            init_ibl = max(0.0, float(ibl_intensity))

        self.cli_env_map = (
            None
            if (not env_map or env_map.strip().lower() in ("auto", "none"))
            else env_map.strip()
        )
        self.no_default_ibl = bool(no_default_ibl) or (
            bool(env_map) and env_map.strip().lower() == "none"
        )

        self._initial_defaults = _SettingsState(
            tier=init_tier,
            enabled_features=init_features,
            exposure_ev=init_exp,
            ibl_intensity=init_ibl,
        )
        self._settings = _SettingsState(
            tier=init_tier,
            enabled_features=init_features,
            exposure_ev=init_exp,
            ibl_intensity=init_ibl,
        )

        if target_fps is None:
            self.target_fps = 30.0
        else:
            self.target_fps = max(0.0, float(target_fps))

        # Session & namespace state
        self.next_client_id = 1
        self.world_epoch = 1
        self.world_latest_seq = 0
        self.authoritative_present = False
        self.authoritative_client_id = 0

        self.clients: dict[int, _ClientSession] = {}
        self.namespaces: dict[str, _NamespaceState] = {}
        self.viewports: dict[tuple[int, int], _ViewportState] = {}
        self._obj_to_node: dict[str, tuple[str, int]] = {}  # bl_obj.name -> (ns_prefix, node_id)

        self._world_scene_config: Optional[SceneConfigDelta] = None
        self._active_scene_config: Optional[SceneConfigDelta] = None
        self._world_dirty = True
        self._scene_dirty = True
        self._engine_dirty = True
        self._sensor_meta_dirty = True
        self._has_scene_data = False
        self._frames_with_scene = 0

        # Shared caches
        self._unit_meshes: dict[int, bpy.types.Mesh] = {}
        self._capsule_meshes: dict[tuple[int, int], bpy.types.Mesh] = {}
        self._inline_meshes: dict[int, bpy.types.Mesh] = {}
        self._asset_cache: dict[str, list[_TemplatePart]] = {}
        self._image_cache: dict[tuple[str, str], bpy.types.Image] = {}
        self._hdri_cache: dict[str, bpy.types.Image] = {}
        self._thermal_map_mats: dict[tuple[str, float, float], bpy.types.Material] = {}
        self._panoptic_group_to_inst: dict[tuple[int, int], int] = {}
        self._panoptic_inst_to_group: dict[int, tuple[int, int]] = {}
        self._dyn_mat_opaque: Optional[bpy.types.Material] = None
        self._dyn_mat_alpha: Optional[bpy.types.Material] = None
        self._default_pbr_mat: Optional[bpy.types.Material] = None
        self._thermal_override_mat: Optional[bpy.types.Material] = None
        self._seg_override_mat: Optional[bpy.types.Material] = None
        self._comp_tree: Optional[bpy.types.NodeTree] = None
        self._color = _ColorTransform()
        self._uid = 1
        self._cycles_gpu_available = False

        # Temp files for zero-overhead TGA/EXR readback
        pid = os.getpid()
        tmp = tempfile.gettempdir()
        self._tga_path = os.path.join(tmp, f"gz_blender_v2_vp_{pid}.tga")
        self._overlay_tga_path = os.path.join(tmp, f"gz_blender_v2_vp_ov_{pid}.tga")
        self._exr_path = os.path.join(tmp, f"gz_blender_v2_sensor_{pid}.exr")
        self._last_vp_rgba: Optional[np.ndarray] = None

        # Initialize Blender scene
        self._init_blender_scene()

        # Open native Zenoh v2 bridge
        self.bridge = NativeBridgeV2(self.session, self.endpoint)

        if enable_default_viewport:
            self._ensure_default_viewport(camera_pose, camera_hfov)

        print(
            f"[gz_blender_v2] Ready: session='{self.session}' endpoint='{self.endpoint}' "
            f"backend='{self._backend_name()}' tier={self._settings.tier} "
            f"target_fps={self.target_fps}",
            flush=True,
        )

    # ------------------------------------------------------------------
    # Blender Initialization & Render Settings
    # ------------------------------------------------------------------

    def _init_blender_scene(self) -> None:
        scene = bpy.context.scene
        for obj in list(bpy.data.objects):
            bpy.data.objects.remove(obj, do_unlink=True)
        for col in list(bpy.data.collections):
            if col != scene.collection:
                bpy.data.collections.remove(col)

        scene.render.pixel_aspect_x = 1.0
        scene.render.pixel_aspect_y = 1.0
        scene.render.resolution_percentage = 100
        scene.render.use_persistent_data = True
        scene.render.use_compositing = False
        scene.render.use_sequencer = False
        scene.render.use_file_extension = False
        scene.render.film_transparent = False

        # Configure Cycles GPU compute device once
        try:
            prefs = bpy.context.preferences.addons["cycles"].preferences
            candidates = ("METAL",) if sys.platform == "darwin" else ("OPTIX", "CUDA", "HIP", "ONEAPI")
            found_gpu = False
            chosen = "NONE"
            for dt in candidates:
                try:
                    prefs.compute_device_type = dt
                    prefs.get_devices()
                except Exception:
                    continue
                gpu_devs = [d for d in prefs.devices if d.type == dt]
                if gpu_devs:
                    for d in prefs.devices:
                        d.use = d.type == dt
                    found_gpu = True
                    chosen = dt
                    break
            if not found_gpu:
                try:
                    prefs.compute_device_type = "NONE"
                    prefs.get_devices()
                except Exception:
                    pass
            self._cycles_gpu_available = found_gpu
            scene.cycles.device = "GPU" if found_gpu else "CPU"
            scene.cycles.denoising_use_gpu = found_gpu
            if self.verbose:
                print(
                    f"[gz_blender_v2] Cycles device={scene.cycles.device} ({chosen})",
                    flush=True,
                )
        except Exception as exc:
            self._cycles_gpu_available = False
            scene.cycles.device = "CPU"
            scene.cycles.denoising_use_gpu = False
            print(f"[gz_blender_v2] Cycles GPU setup fallback to CPU: {exc}", flush=True)

        scene.cycles.use_adaptive_sampling = True
        scene.cycles.adaptive_threshold = 0.02
        scene.cycles.denoiser = "OPENIMAGEDENOISE"
        scene.cycles.denoising_input_passes = "RGB_ALBEDO_NORMAL"
        scene.cycles.sample_clamp_indirect = 10.0

        scene.eevee.shadow_pool_size = "1024"
        scene.eevee.shadow_resolution_scale = 1.0
        scene.eevee.use_taa_reprojection = True
        scene.eevee.gi_diffuse_bounces = 2

        self._build_shared_materials_and_unit_meshes()
        self._apply_render_settings(scene)
        self._apply_world(scene)

    def _build_shared_materials_and_unit_meshes(self) -> None:
        # Default clean PBR material for untextured primitives
        dmat = bpy.data.materials.new(name="_GzV2DefaultPbr")
        dmat.use_nodes = True
        bsdf = dmat.node_tree.nodes.get("Principled BSDF")
        if bsdf is not None:
            bsdf.inputs["Base Color"].default_value = (*_srgb_to_linear_rgb((0.7, 0.7, 0.7)), 1.0)
            bsdf.inputs["Roughness"].default_value = 0.5
            bsdf.inputs["Metallic"].default_value = 0.0
        dmat.use_fake_user = True
        self._default_pbr_mat = dmat

        # Dynamic geometry unlit vertex-color materials (opaque + alpha-blended)
        for attr_name, mat_name, blended in (
            ("_dyn_mat_opaque", "_GzV2DynOpaque", False),
            ("_dyn_mat_alpha", "_GzV2DynAlpha", True),
        ):
            m = bpy.data.materials.new(name=mat_name)
            m.use_nodes = True
            m.use_backface_culling = False
            m.surface_render_method = "BLENDED" if blended else "DITHERED"
            if blended and hasattr(m, "use_transparency_overlap"):
                m.use_transparency_overlap = False
            nt = m.node_tree
            nt.nodes.clear()
            out = nt.nodes.new("ShaderNodeOutputMaterial")
            attr = nt.nodes.new("ShaderNodeAttribute")
            attr.attribute_name = "Color"
            em = nt.nodes.new("ShaderNodeEmission")
            em.inputs["Strength"].default_value = 1.0
            nt.links.new(attr.outputs["Color"], em.inputs["Color"])
            if blended:
                tr = nt.nodes.new("ShaderNodeBsdfTransparent")
                mix = nt.nodes.new("ShaderNodeMixShader")
                nt.links.new(attr.outputs["Alpha"], mix.inputs["Fac"])
                nt.links.new(tr.outputs["BSDF"], mix.inputs[1])
                nt.links.new(em.outputs["Emission"], mix.inputs[2])
                nt.links.new(mix.outputs["Shader"], out.inputs["Surface"])
            else:
                nt.links.new(em.outputs["Emission"], out.inputs["Surface"])
            m.use_fake_user = True
            setattr(self, attr_name, m)

        # Thermal override material: ObjectInfo.Color -> Emission (R=tempK, G=has_temp, B=label)
        tmat = bpy.data.materials.new(name="_GzV2ThermalOverride")
        tmat.use_nodes = True
        tnt = tmat.node_tree
        tnt.nodes.clear()
        tout = tnt.nodes.new("ShaderNodeOutputMaterial")
        tinfo = tnt.nodes.new("ShaderNodeObjectInfo")
        tem = tnt.nodes.new("ShaderNodeEmission")
        tem.inputs["Strength"].default_value = 1.0
        tnt.links.new(tinfo.outputs["Color"], tem.inputs["Color"])
        tnt.links.new(tem.outputs["Emission"], tout.inputs["Surface"])
        tmat.use_fake_user = True
        self._thermal_override_mat = tmat

        # Segmentation override material: CombineColor(R=label, G=pass_index, B=1.0) -> Emission
        smat = bpy.data.materials.new(name="_GzV2SegOverride")
        smat.use_nodes = True
        snt = smat.node_tree
        snt.nodes.clear()
        sout = snt.nodes.new("ShaderNodeOutputMaterial")
        sinfo = snt.nodes.new("ShaderNodeObjectInfo")
        ssep = snt.nodes.new("ShaderNodeSeparateColor")
        scomb = snt.nodes.new("ShaderNodeCombineColor")
        sem = snt.nodes.new("ShaderNodeEmission")
        sem.inputs["Strength"].default_value = 1.0
        snt.links.new(sinfo.outputs["Color"], ssep.inputs["Color"])
        snt.links.new(ssep.outputs["Blue"], scomb.inputs["Red"])
        snt.links.new(sinfo.outputs["Object Index"], scomb.inputs["Green"])
        scomb.inputs["Blue"].default_value = 1.0
        snt.links.new(scomb.outputs["Color"], sem.inputs["Color"])
        snt.links.new(sem.outputs["Emission"], sout.inputs["Surface"])
        smat.use_fake_user = True
        self._seg_override_mat = smat

        # Unit primitive meshes matching gz-rendering unit bounds [-0.5, +0.5]
        # Box: 1x1x1
        bm = bmesh.new()
        bmesh.ops.create_cube(bm, size=1.0)
        uv_layer = bm.loops.layers.uv.verify()
        for f in bm.faces:
            n = f.normal
            ax, ay, az = abs(n.x), abs(n.y), abs(n.z)
            for loop in f.loops:
                co = loop.vert.co
                if az >= ax and az >= ay:
                    u, v = co.x + 0.5, co.y + 0.5
                elif ax >= ay:
                    u, v = co.y + 0.5, co.z + 0.5
                else:
                    u, v = co.x + 0.5, co.z + 0.5
                loop[uv_layer].uv = (u, v)
        m_box = bpy.data.meshes.new("_GzUnitBox")
        bm.to_mesh(m_box)
        bm.free()
        _set_smooth(m_box, False)
        m_box.use_fake_user = True
        self._unit_meshes[GEOM_BOX] = m_box

        # Sphere: diameter 1.0 (radius 0.5)
        bm = bmesh.new()
        bmesh.ops.create_uvsphere(bm, u_segments=40, v_segments=20, radius=0.5)
        m_sph = bpy.data.meshes.new("_GzUnitSphere")
        bm.to_mesh(m_sph)
        bm.free()
        _set_smooth(m_sph, True)
        m_sph.use_fake_user = True
        self._unit_meshes[GEOM_SPHERE] = m_sph

        # Cylinder: diameter 1.0 (radius 0.5), depth 1.0
        bm = bmesh.new()
        bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=40, radius1=0.5, radius2=0.5, depth=1.0)
        for f in bm.faces:
            f.smooth = abs(f.normal.z) < 0.7
        m_cyl = bpy.data.meshes.new("_GzUnitCylinder")
        bm.to_mesh(m_cyl)
        bm.free()
        m_cyl.use_fake_user = True
        self._unit_meshes[GEOM_CYLINDER] = m_cyl

        # Cone: base diameter 1.0 (radius 0.5) at z=-0.5, tip at z=+0.5
        bm = bmesh.new()
        bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=40, radius1=0.5, radius2=0.0, depth=1.0)
        for f in bm.faces:
            f.smooth = f.normal.z > -0.7
        m_cone = bpy.data.meshes.new("_GzUnitCone")
        bm.to_mesh(m_cone)
        bm.free()
        m_cone.use_fake_user = True
        self._unit_meshes[GEOM_CONE] = m_cone

        # Plane: 1x1 at z=0, normal +Z
        bm = bmesh.new()
        v0 = bm.verts.new((-0.5, -0.5, 0.0))
        v1 = bm.verts.new((0.5, -0.5, 0.0))
        v2 = bm.verts.new((0.5, 0.5, 0.0))
        v3 = bm.verts.new((-0.5, 0.5, 0.0))
        face = bm.faces.new((v0, v1, v2, v3))
        uv_layer = bm.loops.layers.uv.verify()
        for loop, uv in zip(face.loops, ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0))):
            loop[uv_layer].uv = uv
        m_plane = bpy.data.meshes.new("_GzUnitPlane")
        bm.to_mesh(m_plane)
        bm.free()
        _set_smooth(m_plane, False)
        m_plane.use_fake_user = True
        self._unit_meshes[GEOM_PLANE] = m_plane

    def _get_capsule_mesh(self, radius: float, length: float) -> bpy.types.Mesh:
        r = max(1e-3, float(radius) if radius > 0.0 else 0.5)
        l = max(1e-3, float(length) if length > 0.0 else 1.0)
        key = (int(round(r * 1000.0)), int(round(l * 1000.0)))
        existing = self._capsule_meshes.get(key)
        if existing is not None:
            return existing
        bm = bmesh.new()
        bmesh.ops.create_uvsphere(bm, u_segments=32, v_segments=16, radius=r)
        half = l * 0.5
        for v in bm.verts:
            if v.co.z > 1e-5:
                v.co.z += half
            elif v.co.z < -1e-5:
                v.co.z -= half
        mesh = bpy.data.meshes.new(f"_GzCap_{key[0]}_{key[1]}")
        bm.to_mesh(mesh)
        bm.free()
        _set_smooth(mesh, True)
        mesh.use_fake_user = True
        self._capsule_meshes[key] = mesh
        return mesh

    def _backend_name(self) -> str:
        is_cycles = self._settings.tier in (TIER_HIGH, TIER_ULTRA)
        return "Blender 5.0 (Cycles)" if is_cycles else "Blender 5.0 (EEVEE)"

    def _build_renderer_settings(self) -> RendererSettings:
        return RendererSettings(
            quality_tier=self._settings.tier,
            enabled_features=self._settings.enabled_features & _BLENDER_SUPPORTED_FEATURES,
            supported_features=_BLENDER_SUPPORTED_FEATURES,
            exposure_ev=float(self._settings.exposure_ev),
            ibl_intensity=float(self._settings.ibl_intensity),
            backend_name=self._backend_name(),
        )

    def _apply_render_settings(self, scene: bpy.types.Scene) -> None:
        st = self._settings
        feats = st.enabled_features
        use_cycles = st.tier in (TIER_HIGH, TIER_ULTRA)
        gi_on = bool(feats & FEATURE_GI)
        shadows_on = bool(feats & FEATURE_SHADOWS)
        agx_on = bool(feats & FEATURE_AGX)

        scene.render.engine = "CYCLES" if use_cycles else "BLENDER_EEVEE"

        # Color management & exposure
        vs = scene.view_settings
        if agx_on:
            vs.view_transform = "AgX"
            try:
                vs.look = "AgX - Medium High Contrast"
            except Exception:
                vs.look = "None"
        else:
            try:
                vs.view_transform = "Khronos PBR Neutral"
                vs.look = "None"
            except Exception:
                vs.view_transform = "Standard"
                vs.look = "None"
        # Photographic EV100 mapping: 9.7 EV100 = 0.0 Blender exposure stops
        vs.exposure = max(-8.0, min(8.0, _DEFAULT_EXPOSURE_EV100 - float(st.exposure_ev)))
        vs.gamma = 1.0

        # EEVEE settings
        scene.eevee.use_shadows = shadows_on
        scene.eevee.use_raytracing = gi_on
        if st.tier == TIER_LOW:
            scene.eevee.taa_render_samples = 4
            scene.eevee.shadow_resolution_scale = 0.5
        else:
            scene.eevee.taa_render_samples = 16
            scene.eevee.shadow_resolution_scale = 1.0

        # Cycles GPU settings
        scene.cycles.device = "GPU" if self._cycles_gpu_available else "CPU"
        scene.cycles.denoising_use_gpu = self._cycles_gpu_available
        scene.cycles.use_denoising = True
        if st.tier == TIER_ULTRA:
            scene.cycles.samples = 64
            scene.cycles.max_bounces = 8 if gi_on else 2
            scene.cycles.diffuse_bounces = 4 if gi_on else 1
            scene.cycles.glossy_bounces = 4 if gi_on else 1
            scene.cycles.transmission_bounces = 8 if gi_on else 2
        else:
            scene.cycles.samples = 16
            scene.cycles.max_bounces = 4 if gi_on else 2
            scene.cycles.diffuse_bounces = 2 if gi_on else 1
            scene.cycles.glossy_bounces = 2 if gi_on else 1
            scene.cycles.transmission_bounces = 4 if gi_on else 2

        # Propagate global shadows toggle to all active lights
        for ns in self.namespaces.values():
            for lrec in ns.lights.values():
                if lrec.bl_obj and lrec.bl_obj.data:
                    lrec.bl_obj.data.use_shadow = shadows_on and bool(lrec.spec.cast_shadows)

        self._engine_dirty = False

    def _load_hdri(self, path: Path) -> Optional[bpy.types.Image]:
        key = str(path)
        img = self._hdri_cache.get(key)
        if img is not None:
            try:
                _ = img.name
                return img
            except ReferenceError:
                pass
        try:
            img = bpy.data.images.load(key, check_existing=True)
            self._hdri_cache[key] = img
            return img
        except Exception:
            return None

    def _find_primary_sun_dir(self) -> Optional[Vector]:
        world_ns = self.namespaces.get("world")
        ns_list = [world_ns] if world_ns is not None else list(self.namespaces.values())
        for ns in ns_list:
            for lrec in ns.lights.values():
                if lrec.spec.kind == LIGHT_DIRECTIONAL:
                    q = _pose_to_quat(lrec.spec.local_pose)
                    ld = Vector(lrec.spec.direction)
                    if ld.length_squared < 1e-8:
                        ld = Vector((0.0, 0.0, -1.0))
                    return (q @ ld).normalized()
        return None

    def _apply_world(self, scene: bpy.types.Scene) -> None:
        world = scene.world
        if world is None:
            world = bpy.data.worlds.new("GazeboWorldV2")
            scene.world = world

        world.use_nodes = True
        if hasattr(world, "cycles"):
            world.cycles.sampling_method = "AUTOMATIC"
        nt = world.node_tree
        nt.nodes.clear()
        out_node = nt.nodes.new("ShaderNodeOutputWorld")
        out_node.location = (600, 0)

        cfg = self._active_scene_config
        props = _props_dict(cfg.properties) if cfg else {}
        ibl_on = bool(self._settings.enabled_features & FEATURE_IBL)
        ibl_mult = max(0.0, float(self._settings.ibl_intensity) / 1000.0)

        bg_srgb = cfg.background if (cfg and cfg.has_background) else (0.16, 0.17, 0.20, 1.0)
        bg_lin = _srgb_to_linear_rgb(bg_srgb)
        amb_srgb = cfg.ambient if (cfg and cfg.has_ambient) else (0.35, 0.35, 0.35, 1.0)
        amb_lin = _srgb_to_linear_rgb(amb_srgb)
        sky_enabled = bool(cfg and cfg.has_sky and cfg.sky_enabled != 0)

        # Optional PropertyKV HDRI or CLI --env-map
        prop_hdri = _prop_str(props, "hdri_uri")
        prop_hdri_int = _prop_float(props, "hdri_intensity")
        prop_exp = _prop_float(props, "exposure_ev")
        if prop_exp is not None and abs(prop_exp) <= 5.0:
            scene.view_settings.exposure = max(-8.0, min(8.0, prop_exp))

        env_uri = self.cli_env_map or prop_hdri
        env_path: Optional[Path] = None
        if env_uri:
            resolved = self._resolve_asset_uri(env_uri, [])
            if resolved:
                env_path = Path(resolved)

        # 1. Explicit HDRI env map
        if ibl_on and env_path and env_path.is_file():
            img = self._load_hdri(env_path)
            if img is not None:
                env_node = nt.nodes.new("ShaderNodeTexEnvironment")
                env_node.image = img
                bg = nt.nodes.new("ShaderNodeBackground")
                base_str = prop_hdri_int if (prop_hdri_int is not None and prop_hdri_int >= 0.0) else 0.75
                bg.inputs["Strength"].default_value = base_str * ibl_mult
                nt.links.new(env_node.outputs["Color"], bg.inputs["Color"])
                nt.links.new(bg.outputs["Background"], out_node.inputs["Surface"])
                self._world_dirty = False
                return

        # 2. Physical sky when world enables <sky> and IBL is ON
        if ibl_on and sky_enabled:
            sky = nt.nodes.new("ShaderNodeTexSky")
            sky.sky_type = "MULTIPLE_SCATTERING"
            sky.sun_disc = True
            sky.sun_size = math.radians(1.2)
            sky.sun_intensity = 0.30
            sky.air_density = 1.0
            sky.aerosol_density = 1.0
            sky.ozone_density = 1.5
            turb = _prop_float(props, "nishita_turbidity")
            if turb is not None and hasattr(sky, "aerosol_density"):
                sky.aerosol_density = max(0.1, min(10.0, turb * 0.5))
            sun_elev = _prop_float(props, "nishita_sun_elevation")
            sun_az = _prop_float(props, "nishita_sun_azimuth")
            if sun_elev is not None:
                sky.sun_elevation = sun_elev
                if sun_az is not None:
                    sky.sun_rotation = sun_az
            else:
                sun_dir = self._find_primary_sun_dir()
                if sun_dir is not None:
                    to_sun = (-sun_dir).normalized()
                    sky.sun_elevation = max(math.radians(8.0), math.asin(max(-0.1, min(1.0, to_sun.z))))
                    sky.sun_rotation = math.atan2(to_sun.x, to_sun.y)
                else:
                    sky.sun_elevation = math.radians(38.0)
                    sky.sun_rotation = math.radians(35.0)
            bg_sky = nt.nodes.new("ShaderNodeBackground")
            bg_sky.inputs["Strength"].default_value = 0.42 * ibl_mult
            nt.links.new(sky.outputs["Color"], bg_sky.inputs["Color"])
            nt.links.new(bg_sky.outputs["Background"], out_node.inputs["Surface"])
            self._world_dirty = False
            return

        # 3. Studio HDRI IBL for lighting + exact authoritative background color for camera rays
        if ibl_on and not self.no_default_ibl:
            num_local_lights = 0
            for ns in self.namespaces.values():
                for lrec in ns.lights.values():
                    if lrec.spec.kind != LIGHT_DIRECTIONAL:
                        num_local_lights += 1
            is_indoor = num_local_lights >= 4
            hdri_path = _find_builtin_hdri("interior.exr" if is_indoor else "studio.exr")
            if hdri_path is not None:
                img = self._load_hdri(hdri_path)
                if img is not None:
                    env_node = nt.nodes.new("ShaderNodeTexEnvironment")
                    env_node.image = img
                    bg_ibl = nt.nodes.new("ShaderNodeBackground")
                    bg_ibl.inputs["Strength"].default_value = (0.25 if is_indoor else 0.55) * ibl_mult
                    nt.links.new(env_node.outputs["Color"], bg_ibl.inputs["Color"])

                    bg_cam = nt.nodes.new("ShaderNodeBackground")
                    bg_cam.inputs["Color"].default_value = (*bg_lin, 1.0)
                    bg_cam.inputs["Strength"].default_value = 1.0

                    lp = nt.nodes.new("ShaderNodeLightPath")
                    mix = nt.nodes.new("ShaderNodeMixShader")
                    nt.links.new(lp.outputs["Is Camera Ray"], mix.inputs["Fac"])
                    nt.links.new(bg_ibl.outputs["Background"], mix.inputs[1])
                    nt.links.new(bg_cam.outputs["Background"], mix.inputs[2])
                    nt.links.new(mix.outputs["Shader"], out_node.inputs["Surface"])
                    self._world_dirty = False
                    return

        # 4. IBL OFF: clean ambient lighting + exact background color for camera rays
        bg_amb = nt.nodes.new("ShaderNodeBackground")
        bg_amb.inputs["Color"].default_value = (*amb_lin, 1.0)
        bg_amb.inputs["Strength"].default_value = 0.45

        bg_cam = nt.nodes.new("ShaderNodeBackground")
        bg_cam.inputs["Color"].default_value = (*bg_lin, 1.0)
        bg_cam.inputs["Strength"].default_value = 1.0

        lp = nt.nodes.new("ShaderNodeLightPath")
        mix = nt.nodes.new("ShaderNodeMixShader")
        nt.links.new(lp.outputs["Is Camera Ray"], mix.inputs["Fac"])
        nt.links.new(bg_amb.outputs["Background"], mix.inputs[1])
        nt.links.new(bg_cam.outputs["Background"], mix.inputs[2])
        nt.links.new(mix.outputs["Shader"], out_node.inputs["Surface"])
        self._world_dirty = False

    # ------------------------------------------------------------------
    # --show-blender Live 3D Viewport Helpers (Gazebo Sync UI parity)
    # ------------------------------------------------------------------

    def _find_view3d_context(self):
        """Return (window, area, region, space) for the primary 3D Viewport, or None."""
        wm = getattr(bpy.context, "window_manager", None)
        if wm is None:
            return None
        best = None
        best_area_px = -1
        for win in wm.windows:
            scr = getattr(win, "screen", None)
            if scr is None:
                continue
            for area in scr.areas:
                if area.type != "VIEW_3D":
                    continue
                space = area.spaces.active
                region = next((r for r in area.regions if r.type == "WINDOW"), None)
                if space is None or region is None:
                    continue
                px = area.width * area.height
                if px > best_area_px:
                    best_area_px = px
                    best = (win, area, region, space)
        return best

    def active_viewport_shading_mode(self) -> str:
        if not self.mirror_viewport_shading:
            return "RENDERED"
        vp_ctx = self._find_view3d_context()
        if vp_ctx is None:
            return "RENDERED"
        return vp_ctx[3].shading.type

    def trigger_rerender_now(self) -> None:
        self._blender_interaction_until = 0.0
        self._mark_all_viewports_dirty()

    def note_blender_ui_interaction(self, active: bool) -> None:
        now = time.monotonic()
        if active:
            self._blender_interaction_until = now + 0.5
        else:
            self._blender_interaction_until = 0.0
            self._mark_all_viewports_dirty()

    def _sync_debug_viewport(self) -> None:
        if not self.show_blender or self._debug_viewport_initialized:
            return
        vp_ctx = self._find_view3d_context()
        if vp_ctx is not None:
            space = vp_ctx[3]
            if space and space.region_3d:
                space.region_3d.view_perspective = "CAMERA"
                if space.shading.type == "SOLID":
                    space.shading.type = "RENDERED"
                self._debug_viewport_initialized = True

    # ------------------------------------------------------------------
    # Main Loop (Strict Sensor Priority + Adaptive Viewport Refinement)
    # ------------------------------------------------------------------

    def step(self) -> bool:
        """Run one non-blocking poll + adaptive render tick. Returns True if work ran."""
        if self.should_exit:
            return False

        if self.show_blender:
            self._sync_debug_viewport()

        # 1. Client disconnects & idle client GC
        self._drain_disconnects()
        now = time.monotonic()
        if self.client_timeout_sec > 0.0 and (now - self._last_gc_check) >= 0.5:
            self._gc_timed_out_clients()
            self._last_gc_check = now

        # 2. Apply pending scene deltas before any sensor render or RPC
        self._drain_deltas()

        # 3. STRICT PRIORITY: drain all pending SensorBatch RPCs before control/viewports
        if self.bridge.has_sensor_batch():
            self._process_sensor_batches()
            if self.target_fps > 0.0:
                after_s = time.monotonic()
                if self._next_vp_tick < after_s:
                    self._next_vp_tick = after_s
            return True

        # 4. Process control/query RPCs (Handshake, ViewportConfig, RayPick, SceneMeta, Snapshot, AssetBlob, RendererSettings)
        self._process_control_rpcs()

        # Preempt immediately if a sensor batch arrived during control RPCs
        if self.bridge.has_sensor_batch():
            return True

        # Pause blocking renders while user is actively dragging inside Blender's UI
        if self.show_blender and time.monotonic() < self._blender_interaction_until:
            return False

        # 5. Render active GUI viewports only when dirty or refining (0% GPU in STAGE_DONE!)
        rendered = False
        t_now = time.monotonic()
        frame_interval = (1.0 / self.target_fps) if self.target_fps > 0.0 else 0.0
        if frame_interval == 0.0 or t_now >= self._next_vp_tick:
            rendered = self._render_due_viewports()
            if self.max_frames > 0 and self._total_viewport_frames >= self.max_frames:
                self.should_exit = True
                return rendered
            if rendered and frame_interval > 0.0:
                self._next_vp_tick += frame_interval
                after_vp = time.monotonic()
                if self._next_vp_tick < after_vp:
                    self._next_vp_tick = after_vp
        return rendered

    def run(self) -> int:
        self._last_gc_check = time.monotonic()
        self._next_vp_tick = time.monotonic()

        while not self.should_exit:
            did_work = self.step()
            if self.should_exit:
                break
            if did_work and self.bridge.has_sensor_batch():
                continue

            # Compute exact sleep timeout: 0% GPU/CPU sleep when all viewports are STAGE_DONE,
            # or wake promptly for next interactive tick / settle refinement deadline!
            wait_ms = 50
            now = time.monotonic()
            for vp in self.viewports.values():
                if not vp.active or not vp.shm_name or vp.stage == VP_STAGE_DONE:
                    continue
                if vp.stage == VP_STAGE_INTERACTIVE:
                    if vp.dirty or vp.frame_count == 0:
                        rem = max(0.0, self._next_vp_tick - now) * 1000.0
                        wait_ms = min(wait_ms, max(1, int(rem)))
                    else:
                        rem_settle = max(0.0, (vp.last_change_time + self.settle_delay_s) - now) * 1000.0
                        wait_ms = min(wait_ms, max(1, int(rem_settle)))
                else:
                    # STAGE_SETTLED or STAGE_PHOTOREAL ready now
                    wait_ms = 1
                    break

            self.bridge.wait_events(wait_ms)

        return 0

    def close(self) -> None:
        if self._offscreen is not None:
            try:
                self._offscreen.free()
            except Exception:
                pass
            self._offscreen = None
            self._offscreen_size = (0, 0)
        if self.save_blend_path:
            try:
                bpy.ops.wm.save_as_mainfile(filepath=self.save_blend_path, copy=True)
            except Exception:
                pass
        self.bridge.close()
        for p in (self._tga_path, self._overlay_tga_path, self._exr_path):
            try:
                if os.path.exists(p):
                    os.unlink(p)
            except OSError:
                pass

    # ------------------------------------------------------------------
    # Client / Namespace Lifecycle & Guards
    # ------------------------------------------------------------------

    def _get_or_create_ns(self, prefix: str) -> _NamespaceState:
        ns = self.namespaces.get(prefix)
        if ns is not None:
            return ns
        col = bpy.data.collections.new(f"_GzNs_{prefix.replace('/', '_')}")
        bpy.context.scene.collection.children.link(col)
        ns = _NamespaceState(prefix=prefix, collection=col)
        self.namespaces[prefix] = ns
        return ns

    def _touch_client(self, client_id: int) -> None:
        if client_id == 0:
            return
        cs = self.clients.get(client_id)
        if cs is not None:
            cs.last_activity = time.monotonic()

    def _asset_roots_for_client(self, client_id: int) -> list[str]:
        cs = self.clients.get(client_id)
        return cs.asset_root_uris if cs is not None else []

    def _drain_disconnects(self) -> None:
        while True:
            raw = self.bridge.pop_disconnect()
            if raw is None:
                break
            msg = decode_client_disconnect(raw)
            if msg is not None:
                self._remove_client(msg.client_id, msg.namespace_prefix)

    def _gc_timed_out_clients(self) -> None:
        now = time.monotonic()
        expired: list[tuple[int, str]] = []
        for cid, cs in self.clients.items():
            # Never auto-expire the authoritative server purely on idle time
            if cs.role == ROLE_AUTHORITATIVE:
                continue
            if (now - cs.last_activity) > self.client_timeout_sec:
                expired.append((cid, cs.namespace_prefix))
        for cid, ns_prefix in expired:
            if self.verbose:
                print(
                    f"[gz_blender_v2] GC timed-out client_id={cid} ns='{ns_prefix}'",
                    flush=True,
                )
            self._remove_client(cid, ns_prefix)

    def _remove_client(self, client_id: int, ns_prefix: str) -> None:
        cs = self.clients.pop(client_id, None)
        ns_to_clear = ns_prefix
        was_auth = False
        if cs is not None:
            if not ns_to_clear:
                ns_to_clear = cs.namespace_prefix
            was_auth = (cs.role == ROLE_AUTHORITATIVE) or (client_id == self.authoritative_client_id)
        elif client_id != 0 and client_id == self.authoritative_client_id:
            was_auth = True
            if not ns_to_clear:
                ns_to_clear = "world"

        # Destroy viewports owned by this client
        self.bridge.viewport_destroy_client(client_id)
        for key in [k for k in self.viewports if k[0] == client_id]:
            vp = self.viewports.pop(key)
            if vp.owns_cam and vp.cam_obj is not None:
                self._remove_blender_object(vp.cam_obj)

        if was_auth:
            self.authoritative_present = False
            self.authoritative_client_id = 0
            self._clear_namespace("world")
            self.world_epoch += 1
            self.world_latest_seq = 0
            if self.verbose:
                print(
                    f"[gz_blender_v2] Authoritative client {client_id} disconnected; "
                    f"world cleared, epoch={self.world_epoch}",
                    flush=True,
                )
            return

        if ns_to_clear and ns_to_clear != "world":
            self._clear_namespace(ns_to_clear)
            ns = self.namespaces.pop(ns_to_clear, None)
            if ns is not None:
                try:
                    bpy.data.collections.remove(ns.collection)
                except Exception:
                    pass
            if self.verbose:
                print(
                    f"[gz_blender_v2] Garbage-collected overlay client {client_id} ns='{ns_to_clear}'",
                    flush=True,
                )

    def _clear_namespace(self, prefix: str) -> None:
        ns = self.namespaces.get(prefix)
        if ns is None:
            return
        for gid in list(ns.dynamic_geoms.keys()):
            self._destroy_dynamic_geom(ns, gid)
        for sid in list(ns.sensors.keys()):
            self._destroy_sensor(ns, sid)
        for lid in list(ns.lights.keys()):
            self._destroy_light(ns, lid)
        for nid in list(ns.nodes.keys()):
            self._destroy_node(ns, nid)
        for mid in list(ns.materials.keys()):
            self._destroy_material(ns, mid)
        ns.entity_to_nodes.clear()
        self._scene_dirty = True

    def _remove_blender_object(self, obj: Optional[bpy.types.Object]) -> None:
        if obj is None:
            return
        try:
            name = obj.name
            self._obj_to_node.pop(name, None)
            data = obj.data
            obj_type = obj.type
            bpy.data.objects.remove(obj, do_unlink=True)
            if data is not None and data.users == 0 and not data.use_fake_user:
                if obj_type == "MESH":
                    bpy.data.meshes.remove(data)
                elif obj_type == "LIGHT":
                    bpy.data.lights.remove(data)
                elif obj_type == "CAMERA":
                    bpy.data.cameras.remove(data)
                elif obj_type == "FONT":
                    bpy.data.curves.remove(data)
        except ReferenceError:
            pass

    # ------------------------------------------------------------------
    # RPC Dispatch & Handlers
    # ------------------------------------------------------------------

    def _process_sensor_batches(self) -> None:
        while not self.should_exit:
            item = self.bridge.pop_sensor_rpc()
            if item is None:
                break
            req_id, payload = item
            # Always drain newly arrived world transforms before rendering sensors!
            self._drain_deltas()
            rep = self._handle_sensor_batch(payload)
            self.bridge.rpc_reply(req_id, rep, is_final=True)

    def _process_control_rpcs(self) -> None:
        while not self.should_exit:
            if self.bridge.has_sensor_batch():
                break
            item = self.bridge.pop_control_rpc()
            if item is None:
                break
            req_id, kind, payload = item
            # Drain any deltas that arrived before RayPick / SceneMeta / Snapshot / ViewportConfig
            self._drain_deltas()

            if kind == RPC_HANDSHAKE:
                self.bridge.rpc_reply(req_id, self._handle_handshake(payload), is_final=True)
            elif kind == RPC_SNAPSHOT:
                chunks = self._handle_snapshot(payload)
                if not chunks:
                    self.bridge.rpc_reply(req_id, b"", is_final=True)
                else:
                    for idx, cbytes in enumerate(chunks):
                        self.bridge.rpc_reply(req_id, cbytes, is_final=(idx == len(chunks) - 1))
            elif kind == RPC_SCENE_META:
                self.bridge.rpc_reply(req_id, self._handle_scene_meta(payload), is_final=True)
            elif kind == RPC_RAY_PICK:
                self.bridge.rpc_reply(req_id, self._handle_ray_pick(payload), is_final=True)
            elif kind == RPC_VIEWPORT_CONFIG:
                self.bridge.rpc_reply(req_id, self._handle_viewport_config(payload), is_final=True)
            elif kind == RPC_ASSET_BLOB:
                self.bridge.rpc_reply(req_id, self._handle_asset_blob(payload), is_final=True)
            elif kind == RPC_RENDERER_SETTINGS:
                self.bridge.rpc_reply(req_id, self._handle_renderer_settings(payload), is_final=True)
            else:
                self.bridge.rpc_reply(req_id, b"", is_final=True)

    def _capabilities_mask(self) -> int:
        return (
            CAP_RAY_TRACING
            | CAP_RAY_TABLE
            | CAP_MULTI_RETURN
            | CAP_USD
            | CAP_AREA_LIGHTS
            | CAP_HDRI_SKY
            | CAP_SEGMENTATION
            | CAP_THERMAL
            | CAP_BOUNDING_BOX
            | CAP_WIDE_ANGLE
        )

    def _handle_handshake(self, payload: bytes) -> bytes:
        req = decode_handshake_request(payload)
        rep = HandshakeReply(
            protocol_version=PROTOCOL_VERSION_V2,
            accepted=0,
            capabilities_mask=self._capabilities_mask(),
            supported_transports=TRANSPORT_SHM,
            backend_name=self._backend_name(),
        )
        if req is None:
            rep.error_message = "Malformed HandshakeRequest"
            return encode_handshake_reply(rep)
        if req.protocol_version != PROTOCOL_VERSION_V2:
            rep.error_message = f"Unsupported protocol version: {req.protocol_version}"
            return encode_handshake_reply(rep)

        cid = self.next_client_id
        self.next_client_id += 1

        if req.role == ROLE_AUTHORITATIVE:
            # Demote any early Standalone GUI client(s) that joined into "world"
            # before the authoritative server arrived!
            demoted_cids: list[int] = []
            for old_cid, ocs in self.clients.items():
                if ocs.role != ROLE_AUTHORITATIVE and ocs.namespace_prefix == "world":
                    new_ns = f"gui/{old_cid}"
                    ocs.namespace_prefix = new_ns
                    self._get_or_create_ns(new_ns)
                    demoted_cids.append(old_cid)
                    for vp in self.viewports.values():
                        if vp.client_id == old_cid and vp.namespace_prefix == "world":
                            vp.namespace_prefix = new_ns

            had_world = (
                self.authoritative_client_id != 0
                or bool(demoted_cids)
                or ("world" in self.namespaces)
            )
            if had_world:
                # Rescue pure GUI overlays (e.g. Grid / entity_id==0 dynamic geoms)
                # if "world" only held a single early Standalone GUI client.
                if self.authoritative_client_id == 0 and len(demoted_cids) == 1:
                    self._rescue_standalone_overlays_from_world(f"gui/{demoted_cids[0]}")
                self._clear_namespace("world")
                self.world_epoch += 1
                self.world_latest_seq = 0

            ns_prefix = "world"
            self.authoritative_client_id = cid
            self.authoritative_present = True
        elif req.role == ROLE_OVERLAY_CLIENT:
            ns_prefix = f"gui/{cid}"
        else:
            ns_prefix = f"gui/{cid}" if self.authoritative_present else "world"

        self.clients[cid] = _ClientSession(
            client_id=cid,
            role=req.role,
            client_name=req.client_name,
            namespace_prefix=ns_prefix,
            asset_root_uris=list(req.asset_root_uris),
            last_activity=time.monotonic(),
            last_epoch=self.world_epoch,
        )
        self._get_or_create_ns(ns_prefix)

        rep.accepted = 1
        rep.authoritative_present = 1 if self.authoritative_present else 0
        rep.client_id = cid
        rep.world_epoch = self.world_epoch
        if self.verbose:
            print(
                f"[gz_blender_v2] Handshake accepted: client_id={cid} role={req.role} "
                f"ns='{ns_prefix}' auth_present={rep.authoritative_present} epoch={rep.world_epoch}",
                flush=True,
            )
        return encode_handshake_reply(rep)

    def _rescue_standalone_overlays_from_world(self, target_ns_prefix: str) -> None:
        world = self.namespaces.get("world")
        if world is None:
            return
        target = self._get_or_create_ns(target_ns_prefix)
        # Move dynamic_geoms (e.g. Grid) into demoted GUI namespace
        for gid, drec in list(world.dynamic_geoms.items()):
            world.dynamic_geoms.pop(gid)
            if drec.bl_obj is not None:
                try:
                    world.collection.objects.unlink(drec.bl_obj)
                    target.collection.objects.link(drec.bl_obj)
                except Exception:
                    pass
            target.dynamic_geoms[gid] = drec
        # Move viewport sensors into demoted GUI namespace
        for sid, srec in list(world.sensors.items()):
            if srec.spec.is_viewport:
                world.sensors.pop(sid)
                srec.namespace_prefix = target_ns_prefix
                if srec.cam_obj is not None:
                    try:
                        world.collection.objects.unlink(srec.cam_obj)
                        target.collection.objects.link(srec.cam_obj)
                    except Exception:
                        pass
                target.sensors[sid] = srec

    def _handle_snapshot(self, payload: bytes) -> list[bytes]:
        req = decode_snapshot_request(payload)
        if req is not None:
            self._touch_client(req.client_id)

        max_per_chunk = 64
        chunks: list[SnapshotChunk] = []

        def new_chunk() -> SnapshotChunk:
            c = SnapshotChunk(
                world_epoch=self.world_epoch,
                batch=SceneDeltaBatch(
                    namespace_prefix="world",
                    world_epoch=self.world_epoch,
                    seq=self.world_latest_seq,
                    clear_namespace=(len(chunks) == 0),
                ),
            )
            chunks.append(c)
            return c

        def item_count(b: SceneDeltaBatch) -> int:
            return len(b.materials) + len(b.nodes) + len(b.lights) + len(b.sensors) + len(b.dynamic_geoms)

        first = new_chunk()
        if self._world_scene_config is not None:
            first.batch.has_scene_config = True
            first.batch.scene_config = self._world_scene_config

        world = self.namespaces.get("world")
        if world is not None:
            for mrec in world.materials.values():
                if item_count(chunks[-1].batch) >= max_per_chunk:
                    new_chunk()
                chunks[-1].batch.materials.append(mrec.spec)
            for nrec in world.nodes.values():
                if item_count(chunks[-1].batch) >= max_per_chunk:
                    new_chunk()
                chunks[-1].batch.nodes.append(nrec.spec)
            for lrec in world.lights.values():
                if item_count(chunks[-1].batch) >= max_per_chunk:
                    new_chunk()
                chunks[-1].batch.lights.append(lrec.spec)
            for srec in world.sensors.values():
                if item_count(chunks[-1].batch) >= max_per_chunk:
                    new_chunk()
                chunks[-1].batch.sensors.append(srec.spec)
            for drec in world.dynamic_geoms.values():
                if item_count(chunks[-1].batch) >= max_per_chunk:
                    new_chunk()
                chunks[-1].batch.dynamic_geoms.append(drec.spec)

        total = len(chunks)
        encoded: list[bytes] = []
        for idx, c in enumerate(chunks):
            c.chunk_index = idx
            c.total_chunks = total
            encoded.append(encode_snapshot_chunk(c))
        return encoded

    def _compute_node_aabbs(
        self, ns: _NamespaceState, node_id: int
    ) -> tuple[
        Optional[tuple[tuple[float, float, float], tuple[float, float, float]]],
        Optional[tuple[tuple[float, float, float], tuple[float, float, float]]],
    ]:
        """Compute tight world AABB and node-local AABB across this node and all descendant mesh objects."""
        rec = ns.nodes.get(node_id)
        if rec is None or rec.root_obj is None:
            return None, None

        # Gazebo LocalBoundingBox() is expressed in the visual's unscaled rigid
        # pose frame (WorldPose()), so it MUST retain local_scale / world_scale
        # (matching Ogre2Visual::LocalBoundingBox()).
        loc, rot, _scale = rec.root_obj.matrix_world.decompose()
        rigid_root = Matrix.Translation(loc) @ rot.to_matrix().to_4x4()
        inv_root = rigid_root.inverted_safe()
        w_min = [math.inf, math.inf, math.inf]
        w_max = [-math.inf, -math.inf, -math.inf]
        l_min = [math.inf, math.inf, math.inf]
        l_max = [-math.inf, -math.inf, -math.inf]
        found = False

        # Walk Blender object subtree starting at root_obj (staying within ns.prefix
        # so gui/* overlays and DynamicGeometries never bloat world SceneMeta AABBs).
        stack = [rec.root_obj]
        while stack:
            cur = stack.pop()
            if cur.type == "MESH" and cur.data is not None and len(cur.data.vertices) > 0:
                mw = cur.matrix_world
                ml = inv_root @ mw
                for corner in cur.bound_box:
                    v = Vector(corner)
                    pw = mw @ v
                    pl = ml @ v
                    for i in range(3):
                        if pw[i] < w_min[i]:
                            w_min[i] = float(pw[i])
                        if pw[i] > w_max[i]:
                            w_max[i] = float(pw[i])
                        if pl[i] < l_min[i]:
                            l_min[i] = float(pl[i])
                        if pl[i] > l_max[i]:
                            l_max[i] = float(pl[i])
                found = True
            for ch in cur.children:
                info = self._obj_to_node.get(ch.name)
                if info is not None and info[0] == ns.prefix:
                    stack.append(ch)

        if not found:
            return None, None
        return (tuple(w_min), tuple(w_max)), (tuple(l_min), tuple(l_max))

    def _handle_scene_meta(self, payload: bytes) -> bytes:
        req = decode_scene_meta_request(payload)
        if req is not None:
            self._touch_client(req.client_id)

        bpy.context.view_layer.update()

        rep = SceneMetaReply(
            world_epoch=self.world_epoch,
            latest_seq=self.world_latest_seq,
            authoritative_present=1 if self.authoritative_present else 0,
        )
        world = self.namespaces.get("world")
        if world is not None:
            for nid, rec in world.nodes.items():
                world_pose = (
                    _mat_to_pose(rec.root_obj.matrix_world)
                    if rec.root_obj is not None
                    else rec.spec.local_pose
                )
                world_aabb, local_aabb = self._compute_node_aabbs(world, nid)
                entry = SceneMetaEntry(
                    entity_id=rec.spec.entity_id,
                    visual_id=rec.spec.node_id,
                    parent_id=rec.spec.parent_id,
                    name=rec.spec.name,
                    world_pose=world_pose,
                    aabb_min=world_aabb[0] if world_aabb else (0.0, 0.0, 0.0),
                    aabb_max=world_aabb[1] if world_aabb else (0.0, 0.0, 0.0),
                    is_visual=rec.spec.is_visual,
                    is_light=False,
                    has_local_aabb=(local_aabb is not None),
                    local_aabb_min=local_aabb[0] if local_aabb else (0.0, 0.0, 0.0),
                    local_aabb_max=local_aabb[1] if local_aabb else (0.0, 0.0, 0.0),
                )
                rep.entries.append(entry)

            for lid, lrec in world.lights.items():
                world_pose = (
                    _mat_to_pose(lrec.bl_obj.matrix_world)
                    if lrec.bl_obj is not None
                    else lrec.spec.local_pose
                )
                rep.entries.append(
                    SceneMetaEntry(
                        entity_id=0,
                        visual_id=lrec.spec.light_id,
                        parent_id=lrec.spec.parent_id,
                        name=lrec.spec.name,
                        world_pose=world_pose,
                        is_visual=False,
                        is_light=True,
                        has_local_aabb=False,
                    )
                )

        return encode_scene_meta_reply(rep, include_local_aabb=True)

    @contextlib.contextmanager
    def _apply_visibility_mask(
        self, mask: int, for_raycast: bool, for_sensor: bool = False
    ):
        """Temporarily hide objects whose effective visibility_flags do not match `mask`.

        - When `for_sensor=True` (Camera, Depth/RGBD, Thermal, Segmentation, GpuRays):
          ALWAYS excludes non-world (`gui/*`) overlay namespaces and GUI-only flags
          (`0x1` / `0x3`), even when `mask == 0xFFFFFFFF` or `0`.
        - When `for_raycast=True` (RayPick, GpuRays):
          ALWAYS excludes non-triangle DynamicGeoms (`POINTS`/`LINES`/`LINE_STRIP` 3D
          prisms) and `gui/*` DynamicGeoms, and hides non-selectable GUI-only (`0x1`)
          overlays unless the caller exclusively requested `GZ_VISIBILITY_GUI`.
        """
        hidden: list[tuple[bpy.types.Object, bool]] = []
        disabled_wf: list[tuple[bpy.types.Modifier, bool]] = []
        raw_mask = (int(mask) & 0xFFFFFFFF) if mask != 0 else 0xFFFFFFFF
        eff_mask = (raw_mask & ~GZ_VISIBILITY_GUI) if for_sensor else raw_mask
        want_gui_only_ray = for_raycast and (not for_sensor) and _is_non_selectable_gui_only(eff_mask)

        def _hide_obj(obj: bpy.types.Object) -> None:
            try:
                if for_raycast:
                    prev = bool(obj.hide_viewport)
                    if not prev:
                        obj.hide_viewport = True
                        hidden.append((obj, prev))
                else:
                    prev = bool(obj.hide_render)
                    if not prev:
                        obj.hide_render = True
                        hidden.append((obj, prev))
            except ReferenceError:
                pass

        for ns in self.namespaces.values():
            is_overlay_ns = ns.prefix != "world"
            for rec in ns.nodes.values():
                if not rec.mesh_objs:
                    continue
                eff_flags = self._effective_visibility_flags(ns, rec.spec.node_id)
                should_hide = False
                if for_sensor:
                    if is_overlay_ns or _is_gui_only_flags(eff_flags) or (eff_flags & eff_mask) == 0:
                        should_hide = True
                elif for_raycast:
                    if (eff_flags & eff_mask) == 0:
                        should_hide = True
                    elif (not want_gui_only_ray) and _is_non_selectable_gui_only(eff_flags):
                        should_hide = True
                else:
                    if eff_mask != 0xFFFFFFFF and (eff_flags & eff_mask) == 0:
                        should_hide = True
                if should_hide:
                    for obj in rec.mesh_objs:
                        _hide_obj(obj)
                elif for_raycast and rec.spec.wireframe:
                    # Keep wireframe visuals solidly pickable / lidar-hittable instead of
                    # letting rays pass through hollow WIREFRAME modifier openings!
                    for obj in rec.mesh_objs:
                        try:
                            wf_mod = obj.modifiers.get("_GzWireframe")
                            if wf_mod is not None and wf_mod.show_viewport:
                                wf_mod.show_viewport = False
                                disabled_wf.append((wf_mod, True))
                        except ReferenceError:
                            pass

            for drec in ns.dynamic_geoms.values():
                obj = drec.bl_obj
                if obj is None:
                    continue
                eff_flags = self._effective_dynamic_geom_visibility_flags(ns, drec)
                is_non_tri = drec.spec.prim_type in (DYN_POINTS, DYN_LINES, DYN_LINE_STRIP)
                should_hide = False
                if for_sensor:
                    if (
                        is_overlay_ns
                        or _is_gui_only_flags(eff_flags)
                        or (eff_flags & eff_mask) == 0
                        or (for_raycast and is_non_tri)
                    ):
                        should_hide = True
                elif for_raycast:
                    if is_non_tri or is_overlay_ns or (eff_flags & eff_mask) == 0:
                        should_hide = True
                    elif (not want_gui_only_ray) and _is_gui_only_flags(eff_flags):
                        should_hide = True
                else:
                    if eff_mask != 0xFFFFFFFF and (eff_flags & eff_mask) == 0:
                        should_hide = True
                if should_hide:
                    _hide_obj(obj)
        try:
            yield
        finally:
            for wf_mod, prev_vp in disabled_wf:
                try:
                    wf_mod.show_viewport = prev_vp
                except ReferenceError:
                    pass
            for obj, prev in hidden:
                try:
                    if for_raycast:
                        obj.hide_viewport = prev
                    else:
                        obj.hide_render = prev
                except ReferenceError:
                    pass

    def _find_camera_for_pick(
        self, client_id: int, camera_id: int
    ) -> Optional[tuple[bpy.types.Object, float, float, bool]]:
        """Returns (cam_obj, hfov, aspect, is_ortho) for RayPick."""
        vp = self.viewports.get((client_id, camera_id))
        if vp is not None and vp.cam_obj is not None:
            aspect = float(vp.width) / float(max(1, vp.height))
            return vp.cam_obj, vp.config.hfov, aspect, vp.config.is_orthographic

        srec = self._find_sensor(client_id, camera_id)
        if srec is not None and srec.cam_obj is not None:
            aspect = float(max(1, srec.spec.width)) / float(max(1, srec.spec.height))
            return srec.cam_obj, srec.spec.hfov, aspect, srec.spec.is_orthographic

        for (cid, camid), v in self.viewports.items():
            if v.cam_obj is not None and (camera_id == 0 or camid == camera_id):
                return v.cam_obj, v.config.hfov, float(v.width) / float(max(1, v.height)), v.config.is_orthographic
        for v in self.viewports.values():
            if v.cam_obj is not None:
                return v.cam_obj, v.config.hfov, float(v.width) / float(max(1, v.height)), v.config.is_orthographic
        return None

    def _resolve_hit_metadata(self, hit_obj: bpy.types.Object) -> tuple[int, int, str]:
        """Walk hit object up node hierarchy to return (visual_id, entity_id, visual_name)."""
        cur = hit_obj
        vis_id = 0
        vis_name = ""
        ent_id = 0
        while cur is not None:
            info = self._obj_to_node.get(cur.name)
            if info is not None:
                ns_prefix, nid = info
                ns = self.namespaces.get(ns_prefix)
                rec = ns.nodes.get(nid) if ns else None
                if rec is not None:
                    if vis_id == 0:
                        vis_id = rec.spec.node_id
                        vis_name = rec.spec.name
                    if rec.spec.entity_id != 0:
                        ent_id = rec.spec.entity_id
                        break
            cur = cur.parent
        return vis_id, ent_id, vis_name

    def _handle_ray_pick(self, payload: bytes) -> bytes:
        req = decode_ray_pick_request(payload)
        rep = RayPickReply()
        if req is None:
            return encode_ray_pick_reply(rep)
        self._touch_client(req.client_id)

        scene = bpy.context.scene
        bpy.context.view_layer.update()

        if req.use_explicit_ray:
            origin = Vector(req.ray_origin)
            direction = Vector(req.ray_dir)
            if direction.length_squared < 1e-12:
                return encode_ray_pick_reply(rep)
            direction.normalize()
        else:
            cam_info = self._find_camera_for_pick(req.client_id, req.camera_id)
            if cam_info is None:
                return encode_ray_pick_reply(rep)
            cam_obj, hfov, aspect, is_ortho = cam_info
            # Convert Blender camera world matrix back to Gazebo camera pose (+X fwd, +Y left, +Z up)
            gz_cam_mat = cam_obj.matrix_world @ _M_GZ_TO_BL_CAM.inverted()
            cam_loc, cam_rot, _ = gz_cam_mat.decompose()
            ndc_x = float(req.u) * 2.0 - 1.0
            ndc_y = 1.0 - float(req.v) * 2.0
            hfov = max(0.05, min(3.0, float(hfov)))
            aspect = max(0.01, float(aspect))
            tan_half_h = math.tan(hfov * 0.5)
            tan_half_v = tan_half_h / aspect
            if is_ortho:
                half_w = cam_obj.data.ortho_scale * 0.5
                half_h = half_w / aspect
                origin = cam_loc + cam_rot @ Vector((0.0, -ndc_x * half_w, ndc_y * half_h))
                direction = (cam_rot @ Vector((1.0, 0.0, 0.0))).normalized()
            else:
                origin = cam_loc
                local_dir = Vector((1.0, -ndc_x * tan_half_h, ndc_y * tan_half_v)).normalized()
                direction = (cam_rot @ local_dir).normalized()

        with self._apply_visibility_mask(req.visibility_mask, for_raycast=True):
            bpy.context.view_layer.update()
            dg = bpy.context.evaluated_depsgraph_get()
            hit, loc, norm, _poly_idx, obj, _mat = scene.ray_cast(dg, origin, direction, distance=1e5)

        if hit and obj is not None:
            rep.hit = 1
            rep.hit_pos = (float(loc.x), float(loc.y), float(loc.z))
            if norm.length_squared > 1e-12:
                norm = norm.normalized()
                rep.hit_normal = (float(norm.x), float(norm.y), float(norm.z))
            else:
                inv_d = -direction
                rep.hit_normal = (float(inv_d.x), float(inv_d.y), float(inv_d.z))
            rep.distance = float((loc - origin).length)
            vis_id, ent_id, vis_name = self._resolve_hit_metadata(obj)
            rep.visual_id = vis_id
            rep.entity_id = ent_id
            rep.visual_name = vis_name

        return encode_ray_pick_reply(rep)

    def _handle_asset_blob(self, payload: bytes) -> bytes:
        req = decode_asset_blob_request(payload)
        rep = AssetBlobReply()
        if req is None:
            return encode_asset_blob_reply(rep)
        rep.asset_id = req.asset_id
        all_roots: list[str] = []
        for cs in self.clients.values():
            all_roots.extend(cs.asset_root_uris)
        resolved = self._resolve_asset_uri(req.uri, all_roots)
        if resolved and os.path.isfile(resolved):
            try:
                sz = os.path.getsize(resolved)
                if 0 < sz <= 128 * 1024 * 1024:
                    rep.data = Path(resolved).read_bytes()
                    rep.found = 1
                    rep.kind = _guess_asset_kind(resolved)
                    rep.extension = Path(resolved).suffix
            except OSError:
                pass
        return encode_asset_blob_reply(rep)

    def _handle_renderer_settings(self, payload: bytes) -> bytes:
        req = decode_renderer_settings_request(payload)
        rep = RendererSettingsReply()
        if req is None:
            rep.ok = 0
            rep.error = "Malformed RendererSettingsRequest"
            rep.current = self._build_renderer_settings()
            return encode_renderer_settings_reply(rep)

        op = req.op
        if op == SETTINGS_OP_GET:
            rep.ok = 1
        elif op == SETTINGS_OP_SET_TIER:
            if req.quality_tier > TIER_ULTRA:
                rep.ok = 0
                rep.error = f"Invalid quality tier: {req.quality_tier}"
            else:
                self._settings.tier = int(req.quality_tier)
                if self._settings.tier == TIER_LOW:
                    self._settings.enabled_features &= ~FEATURE_GI
                else:
                    self._settings.enabled_features |= FEATURE_GI
                self._engine_dirty = True
                self._scene_dirty = True
                self._mark_all_viewports_dirty()
                rep.ok = 1
        elif op == SETTINGS_OP_SET_FEATURES:
            valid_mask = req.feature_mask & _BLENDER_SUPPORTED_FEATURES
            old_feats = self._settings.enabled_features
            self._settings.enabled_features = (
                (old_feats & ~valid_mask) | (req.feature_values & valid_mask)
            )
            if req.has_exposure_ev:
                self._settings.exposure_ev = float(req.exposure_ev)
            if req.has_ibl_intensity:
                self._settings.ibl_intensity = max(0.0, float(req.ibl_intensity))
                self._world_dirty = True
            if (old_feats ^ self._settings.enabled_features) & FEATURE_IBL:
                self._world_dirty = True
            self._engine_dirty = True
            self._scene_dirty = True
            self._mark_all_viewports_dirty()
            rep.ok = 1
        elif op == SETTINGS_OP_RESET_DEFAULTS:
            self._settings = _SettingsState(
                tier=self._initial_defaults.tier,
                enabled_features=self._initial_defaults.enabled_features,
                exposure_ev=self._initial_defaults.exposure_ev,
                ibl_intensity=self._initial_defaults.ibl_intensity,
            )
            self._engine_dirty = True
            self._world_dirty = True
            self._scene_dirty = True
            self._mark_all_viewports_dirty()
            rep.ok = 1
        else:
            rep.ok = 0
            rep.error = f"Unsupported RendererSettingsOp: {op}"

        scene = bpy.context.scene
        if self._engine_dirty:
            self._apply_render_settings(scene)
        if self._world_dirty:
            self._apply_world(scene)

        rep.current = self._build_renderer_settings()
        if self.verbose:
            print(
                f"[gz_blender_v2] RendererSettings op={op} tier={rep.current.quality_tier} "
                f"backend='{rep.current.backend_name}' feats=0x{rep.current.enabled_features:x} "
                f"ev={rep.current.exposure_ev:.2f} ibl={rep.current.ibl_intensity:.0f}",
                flush=True,
            )
        return encode_renderer_settings_reply(rep)

    # ------------------------------------------------------------------
    # Scene Delta Processing
    # ------------------------------------------------------------------

    def _drain_deltas(self) -> bool:
        any_applied = False
        while True:
            raw = self.bridge.pop_delta()
            if raw is None:
                break
            batch = decode_scene_delta_batch(raw)
            if batch is not None:
                self._apply_delta_batch(batch)
                any_applied = True
        return any_applied

    def _apply_delta_batch(self, batch: SceneDeltaBatch) -> None:
        self._touch_client(batch.client_id)
        cs = self.clients.get(batch.client_id)
        if cs is not None:
            if batch.seq > 0 and batch.seq > cs.last_seq:
                cs.last_seq = batch.seq
            cs.last_epoch = batch.world_epoch

        ns_prefix = batch.namespace_prefix
        if not ns_prefix:
            ns_prefix = cs.namespace_prefix if cs is not None else "world"

        # Guard: if an early Standalone client was demoted after an Authoritative
        # server joined, reroute its late "world" batches into gui/<cid> and filter
        # to GUI-only overlays so it cannot duplicate world objects or clobber sky!
        is_demoted = (
            self.authoritative_present
            and batch.client_id != 0
            and batch.client_id != self.authoritative_client_id
            and ns_prefix == "world"
        )
        if is_demoted:
            ns_prefix = cs.namespace_prefix if cs is not None else f"gui/{batch.client_id}"

        is_world = ns_prefix == "world"
        if is_world and batch.seq > self.world_latest_seq:
            self.world_latest_seq = batch.seq

        any_visual_change = False

        if batch.clear_namespace and not is_demoted:
            self._clear_namespace(ns_prefix)
            any_visual_change = True
            if is_world:
                self.world_epoch += 1
                self.world_latest_seq = batch.seq

        ns = self._get_or_create_ns(ns_prefix)
        asset_roots = self._asset_roots_for_client(batch.client_id)

        # Dual-namespace scene_config guard
        if batch.has_scene_config and not is_demoted and (is_world or not self.authoritative_present):
            self._active_scene_config = batch.scene_config
            if is_world:
                self._world_scene_config = batch.scene_config
            self._world_dirty = True
            any_visual_change = True

        # 1. Destroys first
        if batch.destroy_dynamic_geoms:
            any_visual_change = True
        for gid in batch.destroy_dynamic_geoms:
            self._destroy_dynamic_geom(ns, gid)
        for sid in batch.destroy_sensors:
            self._destroy_sensor(ns, sid)
        if not is_demoted:
            if batch.destroy_lights or batch.destroy_nodes or batch.destroy_materials:
                any_visual_change = True
            for lid in batch.destroy_lights:
                self._destroy_light(ns, lid)
            for nid in batch.destroy_nodes:
                self._destroy_node(ns, nid)
            for mid in batch.destroy_materials:
                self._destroy_material(ns, mid)

        # 2. Materials
        if batch.materials:
            any_visual_change = True
        for mat in batch.materials:
            self._upsert_material(ns, mat, asset_roots)

        # 3. Nodes (two passes for parent-order independence)
        upserted_nodes: list[NodeUpsert] = []
        for node in batch.nodes:
            if is_demoted and node.entity_id != 0:
                continue
            self._upsert_node(ns, node, asset_roots)
            upserted_nodes.append(node)
        if upserted_nodes:
            any_visual_change = True
        for node in upserted_nodes:
            rec = ns.nodes.get(node.node_id)
            if rec is None:
                continue
            self._attach_node_parent_and_pose(ns, rec, node.parent_id, node.local_pose, node.local_scale)
            self._attach_deferred_dynamic_geoms(ns, node.node_id)
        for node in upserted_nodes:
            rec = ns.nodes.get(node.node_id)
            if rec is None:
                continue
            self._sync_node_and_descendant_visibility(ns, node.node_id)
            self._sync_node_shadows(ns, rec)
            if rec.spec.wireframe:
                self._set_node_wireframe(rec, True)

        # 4. Transforms (suppress no-op updates so static scenes reach STAGE_DONE!)
        for tf in batch.transforms:
            if self._apply_transform(ns, tf):
                any_visual_change = True

        # 5. Lights
        if not is_demoted and batch.lights:
            any_visual_change = True
            for light in batch.lights:
                self._upsert_light(ns, light)

        # 6. Sensors
        for sensor in batch.sensors:
            if is_demoted and not sensor.is_viewport:
                continue
            self._upsert_sensor(ns, batch.client_id, sensor)

        # 7. Dynamic overlay geometries
        if batch.dynamic_geoms:
            any_visual_change = True
        for dg in batch.dynamic_geoms:
            self._upsert_dynamic_geom(ns, dg)

        # 8. Visual flag overrides
        if batch.visual_flags:
            any_visual_change = True
        for vf in batch.visual_flags:
            self._apply_visual_flags(ns, vf)

        if batch.nodes or batch.lights or batch.dynamic_geoms:
            self._has_scene_data = True
        if batch.nodes or batch.destroy_nodes or batch.materials or batch.transforms or batch.clear_namespace:
            self._sensor_meta_dirty = True
        if any_visual_change:
            self._scene_dirty = True
            self._mark_all_viewports_dirty()

    # ------------------------------------------------------------------
    # Assets, Materials, Nodes, Lights, Sensors, Overlays
    # ------------------------------------------------------------------

    def _resolve_asset_uri(self, uri: str, asset_roots: list[str]) -> Optional[str]:
        if not uri:
            return None
        cleaned = _strip_uri_prefix(uri)
        if os.path.isfile(cleaned):
            return cleaned

        rel = _strip_model_prefix(cleaned)
        for root in asset_roots:
            cand = os.path.join(_strip_uri_prefix(root), rel)
            if os.path.isfile(cand):
                return cand

        for env_name in (
            "GZ_SIM_RESOURCE_PATH",
            "IGN_GAZEBO_RESOURCE_PATH",
            "SDF_PATH",
            "GZ_FILE_PATH",
        ):
            val = os.environ.get(env_name, "")
            if not val:
                continue
            for d in val.split(":"):
                if not d:
                    continue
                cand = os.path.join(d, rel)
                if os.path.isfile(cand):
                    return cand

        # Check ~/.gz/fuel cache if fuel URI
        if cleaned.startswith("https://") or cleaned.startswith("http://"):
            sub = cleaned.split("://", 1)[1]
            cand = os.path.join(os.path.expanduser("~"), ".gz", "fuel", sub)
            if os.path.isfile(cand):
                return cand
        return None

    def _load_texture(self, ref: AssetRef, asset_roots: list[str], colorspace: str) -> Optional[bpy.types.Image]:
        if ref.empty():
            return None
        resolved = self._resolve_asset_uri(ref.uri, asset_roots)
        if not resolved:
            return None
        key = (resolved, colorspace)
        img = self._image_cache.get(key)
        if img is not None:
            try:
                _ = img.name
                return img
            except ReferenceError:
                pass
        try:
            img = bpy.data.images.load(resolved, check_existing=True)
            img.colorspace_settings.name = colorspace
            self._image_cache[key] = img
            return img
        except Exception:
            return None

    def _upsert_material(
        self, ns: _NamespaceState, spec: MaterialUpsert, asset_roots: list[str]
    ) -> None:
        if spec.material_id == 0:
            return

        # Reuse existing bpy.types.Material datablock in place on re-upsert so every
        # already-bound NodeRecord & DynamicGeometry sees mutations immediately!
        old_rec = ns.materials.get(spec.material_id)
        reused = False
        mat: Optional[bpy.types.Material] = None
        if old_rec is not None and old_rec.bl_mat is not None:
            try:
                _ = old_rec.bl_mat.name
                mat = old_rec.bl_mat
                reused = True
            except ReferenceError:
                mat = None
        if mat is None:
            mat = bpy.data.materials.new(name=f"gz_{ns.prefix}_mat_{spec.material_id}")

        mat.use_nodes = True
        mat.use_backface_culling = not spec.double_sided
        nt = mat.node_tree
        nt.nodes.clear()

        out = nt.nodes.new("ShaderNodeOutputMaterial")
        out.location = (640, 0)

        diff_lin = _srgb_to_linear_rgb(spec.diffuse)
        em_lin = _srgb_to_linear_rgb(spec.emissive)
        transp = max(0.0, min(1.0, float(spec.transparency)))
        alpha_val = 1.0 - transp
        # Honor diffuse[3] alpha even when transparency == 0 or alpha_mode != ALPHA_BLEND
        # (e.g. Default/TransPurple used by InertiaVisual, Default/TransRed/Green/Blue).
        diff_a = max(0.0, min(1.0, float(spec.diffuse[3])))
        if diff_a < 0.995:
            alpha_val = min(alpha_val, diff_a)
        is_blended = (alpha_val < 0.995) or (spec.alpha_mode == ALPHA_BLEND)
        mat.surface_render_method = "BLENDED" if is_blended else "DITHERED"
        if hasattr(mat, "use_transparency_overlap"):
            mat.use_transparency_overlap = bool(spec.depth_write_enabled)

        if not spec.lighting_enabled:
            # Unlit emission shader: fall back to emissive when diffuse is black,
            # and support albedo_map + texture/scalar alpha cleanly.
            unlit_lin = diff_lin
            if max(diff_lin) < 1e-4 and max(em_lin) >= 1e-4:
                unlit_lin = em_lin

            em = nt.nodes.new("ShaderNodeEmission")
            em.inputs["Color"].default_value = (*unlit_lin, 1.0)
            em.inputs["Strength"].default_value = 1.0

            albedo_img = self._load_texture(spec.albedo_map, asset_roots, "sRGB")
            alpha_sock = None
            if albedo_img is not None:
                tex_bc = nt.nodes.new("ShaderNodeTexImage")
                tex_bc.location = (-380, 200)
                tex_bc.image = albedo_img
                if (
                    abs(unlit_lin[0] - 1.0) > 0.01
                    or abs(unlit_lin[1] - 1.0) > 0.01
                    or abs(unlit_lin[2] - 1.0) > 0.01
                ):
                    mix_tint = nt.nodes.new("ShaderNodeMix")
                    mix_tint.data_type = "RGBA"
                    mix_tint.blend_type = "MULTIPLY"
                    mix_tint.inputs[0].default_value = 1.0
                    mix_tint.inputs[7].default_value = (*unlit_lin, 1.0)
                    nt.links.new(tex_bc.outputs["Color"], mix_tint.inputs[6])
                    nt.links.new(mix_tint.outputs[2], em.inputs["Color"])
                else:
                    nt.links.new(tex_bc.outputs["Color"], em.inputs["Color"])

                if spec.alpha_mode in (ALPHA_MASK, ALPHA_BLEND):
                    if alpha_val < 0.995:
                        amul = nt.nodes.new("ShaderNodeMath")
                        amul.operation = "MULTIPLY"
                        amul.use_clamp = True
                        amul.inputs[1].default_value = alpha_val
                        nt.links.new(tex_bc.outputs["Alpha"], amul.inputs[0])
                        alpha_sock = amul.outputs["Value"]
                    else:
                        alpha_sock = tex_bc.outputs["Alpha"]

            if alpha_sock is not None or alpha_val < 0.995:
                tr = nt.nodes.new("ShaderNodeBsdfTransparent")
                mix = nt.nodes.new("ShaderNodeMixShader")
                if alpha_sock is not None:
                    nt.links.new(alpha_sock, mix.inputs["Fac"])
                else:
                    mix.inputs["Fac"].default_value = alpha_val
                nt.links.new(tr.outputs["BSDF"], mix.inputs[1])
                nt.links.new(em.outputs["Emission"], mix.inputs[2])
                nt.links.new(mix.outputs["Shader"], out.inputs["Surface"])
            else:
                nt.links.new(em.outputs["Emission"], out.inputs["Surface"])

            ns.materials[spec.material_id] = _MaterialRecord(spec=spec, bl_mat=mat)
            if reused:
                self._refresh_material_dependents(ns, spec.material_id)
            return

        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
        bsdf.location = (260, 0)
        nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])

        bsdf.inputs["Base Color"].default_value = (*diff_lin, 1.0)
        bsdf.inputs["Metallic"].default_value = max(0.0, min(1.0, float(spec.metallic)))
        bsdf.inputs["Roughness"].default_value = max(0.04, min(1.0, float(spec.roughness)))
        bsdf.inputs["Alpha"].default_value = alpha_val

        props = _props_dict(spec.properties)

        # Albedo map
        base_socket = None
        albedo_img = self._load_texture(spec.albedo_map, asset_roots, "sRGB")
        if albedo_img is not None:
            tex_bc = nt.nodes.new("ShaderNodeTexImage")
            tex_bc.location = (-380, 260)
            tex_bc.image = albedo_img
            if abs(diff_lin[0] - 1.0) > 0.01 or abs(diff_lin[1] - 1.0) > 0.01 or abs(diff_lin[2] - 1.0) > 0.01:
                mix_tint = nt.nodes.new("ShaderNodeMix")
                mix_tint.data_type = "RGBA"
                mix_tint.blend_type = "MULTIPLY"
                mix_tint.inputs[0].default_value = 1.0
                mix_tint.inputs[7].default_value = (*diff_lin, 1.0)
                nt.links.new(tex_bc.outputs["Color"], mix_tint.inputs[6])
                base_socket = mix_tint.outputs[2]
            else:
                base_socket = tex_bc.outputs["Color"]

            if spec.alpha_mode in (ALPHA_MASK, ALPHA_BLEND):
                if alpha_val < 0.995:
                    amul = nt.nodes.new("ShaderNodeMath")
                    amul.operation = "MULTIPLY"
                    amul.use_clamp = True
                    amul.inputs[1].default_value = alpha_val
                    nt.links.new(tex_bc.outputs["Alpha"], amul.inputs[0])
                    nt.links.new(amul.outputs["Value"], bsdf.inputs["Alpha"])
                else:
                    nt.links.new(tex_bc.outputs["Alpha"], bsdf.inputs["Alpha"])

        # AO map (PropertyKV "ao_map")
        ao_uri = _prop_str(props, "ao_map")
        if ao_uri:
            ao_img = self._load_texture(AssetRef(uri=ao_uri), asset_roots, "Non-Color")
            if ao_img is not None:
                tex_ao = nt.nodes.new("ShaderNodeTexImage")
                tex_ao.image = ao_img
                mix_ao = nt.nodes.new("ShaderNodeMix")
                mix_ao.data_type = "RGBA"
                mix_ao.blend_type = "MULTIPLY"
                mix_ao.inputs[0].default_value = 0.75
                if base_socket is not None:
                    nt.links.new(base_socket, mix_ao.inputs[6])
                else:
                    mix_ao.inputs[6].default_value = (*diff_lin, 1.0)
                nt.links.new(tex_ao.outputs["Color"], mix_ao.inputs[7])
                base_socket = mix_ao.outputs[2]

        if base_socket is not None:
            nt.links.new(base_socket, bsdf.inputs["Base Color"])

        # Roughness / Metalness maps
        rough_img = self._load_texture(spec.roughness_map, asset_roots, "Non-Color")
        if rough_img is not None:
            tex_r = nt.nodes.new("ShaderNodeTexImage")
            tex_r.image = rough_img
            nt.links.new(tex_r.outputs["Color"], bsdf.inputs["Roughness"])

        metal_img = self._load_texture(spec.metalness_map, asset_roots, "Non-Color")
        if metal_img is not None:
            tex_m = nt.nodes.new("ShaderNodeTexImage")
            tex_m.image = metal_img
            nt.links.new(tex_m.outputs["Color"], bsdf.inputs["Metallic"])

        # Normal / Height map
        normal_socket = None
        norm_img = self._load_texture(spec.normal_map, asset_roots, "Non-Color")
        if norm_img is not None:
            tex_n = nt.nodes.new("ShaderNodeTexImage")
            tex_n.image = norm_img
            nmap = nt.nodes.new("ShaderNodeNormalMap")
            nt.links.new(tex_n.outputs["Color"], nmap.inputs["Color"])
            normal_socket = nmap.outputs["Normal"]

        height_uri = _prop_str(props, "height_map")
        if height_uri:
            h_img = self._load_texture(AssetRef(uri=height_uri), asset_roots, "Non-Color")
            if h_img is not None:
                tex_h = nt.nodes.new("ShaderNodeTexImage")
                tex_h.image = h_img
                bump = nt.nodes.new("ShaderNodeBump")
                bump.inputs["Strength"].default_value = 0.35
                nt.links.new(tex_h.outputs["Color"], bump.inputs["Height"])
                if normal_socket is not None:
                    nt.links.new(normal_socket, bump.inputs["Normal"])
                normal_socket = bump.outputs["Normal"]

        if normal_socket is not None:
            nt.links.new(normal_socket, bsdf.inputs["Normal"])

        # Emissive
        em_img = self._load_texture(spec.emissive_map, asset_roots, "sRGB")
        if em_img is not None:
            tex_e = nt.nodes.new("ShaderNodeTexImage")
            tex_e.image = em_img
            nt.links.new(tex_e.outputs["Color"], bsdf.inputs["Emission Color"])
            bsdf.inputs["Emission Strength"].default_value = 1.0
        elif em_lin[0] > 0.002 or em_lin[1] > 0.002 or em_lin[2] > 0.002:
            bsdf.inputs["Emission Color"].default_value = (*em_lin, 1.0)
            bsdf.inputs["Emission Strength"].default_value = 1.0

        # Photorealism PropertyKV PBR extensions (Blender 5.0 Principled BSDF socket names)
        for pkey, bsocket, lo, hi in (
            ("clearcoat", "Coat Weight", 0.0, 1.0),
            ("clearcoat_roughness", "Coat Roughness", 0.0, 1.0),
            ("transmission", "Transmission Weight", 0.0, 1.0),
            ("ior", "IOR", 1.0, 3.0),
            ("subsurface", "Subsurface Weight", 0.0, 1.0),
            ("anisotropy", "Anisotropic", 0.0, 1.0),
            ("sheen", "Sheen Weight", 0.0, 1.0),
        ):
            val = _prop_float(props, pkey)
            if val is not None and bsocket in bsdf.inputs:
                bsdf.inputs[bsocket].default_value = max(lo, min(hi, val))

        ns.materials[spec.material_id] = _MaterialRecord(spec=spec, bl_mat=mat)
        if reused:
            self._refresh_material_dependents(ns, spec.material_id)

    def _refresh_material_dependents(self, ns: _NamespaceState, mat_id: int) -> None:
        """Propagate live MaterialUpsert re-upserts to bound nodes (shadows/overrides) and DynamicGeoms."""
        spaces = list(self.namespaces.values()) if ns.prefix == "world" else [ns]
        for sp in spaces:
            for rec in sp.nodes.values():
                if rec.spec.material_id == mat_id:
                    self._sync_node_shadows(sp, rec)
                    if rec.override_materials and rec.spec.transparency > 0.001:
                        self._set_node_transparency(rec, rec.spec.transparency)
            for gid, drec in list(sp.dynamic_geoms.items()):
                if drec.spec.material_id == mat_id and (
                    drec.spec.colors is None or drec.spec.colors.size == 0
                ):
                    self._upsert_dynamic_geom(sp, drec.spec)

    def _destroy_material(self, ns: _NamespaceState, mat_id: int) -> None:
        rec = ns.materials.pop(mat_id, None)
        if rec is not None and rec.bl_mat is not None:
            try:
                if rec.bl_mat.users == 0:
                    bpy.data.materials.remove(rec.bl_mat)
            except ReferenceError:
                pass

    def _resolve_material_record(
        self, ns: _NamespaceState, mat_id: int
    ) -> Optional[_MaterialRecord]:
        if mat_id == 0:
            return None
        rec = ns.materials.get(mat_id)
        if rec is not None:
            return rec
        if ns.prefix != "world":
            world = self.namespaces.get("world")
            if world is not None and mat_id in world.materials:
                return world.materials[mat_id]
        return None

    def _resolve_material(self, ns: _NamespaceState, mat_id: int) -> Optional[bpy.types.Material]:
        rec = self._resolve_material_record(ns, mat_id)
        return rec.bl_mat if rec is not None else None

    def _load_mesh_asset_parts(self, resolved_path: str, kind: int) -> list[_TemplatePart]:
        cached = self._asset_cache.get(resolved_path)
        if cached is not None:
            return cached

        p = Path(resolved_path)
        if not p.is_file():
            return []

        eff_kind = kind if kind != ASSET_UNKNOWN else _guess_asset_kind(resolved_path)

        # Pure-Python COLLADA parser (Blender 5.0 removed wm.collada_import)
        if eff_kind == ASSET_MESH_COLLADA:
            parts = [
                _TemplatePart(name=gname, mesh=mesh, rel_matrix=mat, materials=[])
                for gname, mesh, mat in _parse_dae_meshes(p)
            ]
            self._asset_cache[resolved_path] = parts
            if self.verbose:
                print(f"[gz_blender_v2] Loaded DAE '{p.name}' ({len(parts)} mesh part(s))", flush=True)
            return parts

        before = set(bpy.data.objects)
        try:
            with _suppress_stdout(not self.verbose):
                if eff_kind == ASSET_MESH_GLTF:
                    bpy.ops.import_scene.gltf(filepath=str(p), loglevel=40)
                elif eff_kind == ASSET_MESH_OBJ:
                    bpy.ops.wm.obj_import(filepath=str(p), forward_axis="Y", up_axis="Z")
                elif eff_kind == ASSET_MESH_STL:
                    bpy.ops.wm.stl_import(filepath=str(p))
                elif eff_kind == ASSET_MESH_USD:
                    bpy.ops.wm.usd_import(filepath=str(p))
                else:
                    return []
        except Exception as exc:
            print(f"[gz_blender_v2] Failed to import asset '{resolved_path}': {exc}", flush=True)
            return []

        added = [obj for obj in bpy.data.objects if obj not in before]
        bpy.context.view_layer.update()

        # Undo Blender's automatic Rx(+90 deg) glTF Y-up->Z-up conversion so Gazebo
        # SDF poses (which apply Rx(+90 deg) themselves, e.g. damaged_helmet.sdf) align exactly!
        axis_fix = (
            Matrix.Rotation(-math.pi * 0.5, 4, "X")
            if eff_kind == ASSET_MESH_GLTF
            else Matrix.Identity(4)
        )

        if eff_kind == ASSET_MESH_GLTF and added:
            _sanitize_coplanar_overlaps(added, p.name)

        parts: list[_TemplatePart] = []
        for obj in added:
            if obj.type == "MESH" and obj.data is not None and len(obj.data.vertices) > 0:
                mesh = obj.data
                mesh.use_fake_user = True
                mats: list[Optional[bpy.types.Material]] = []
                for m in mesh.materials:
                    if m is not None:
                        m.use_fake_user = True
                    mats.append(m)
                rel_mat = axis_fix @ obj.matrix_world.copy()
                parts.append(_TemplatePart(name=obj.name, mesh=mesh, rel_matrix=rel_mat, materials=mats))

        # Remove temporary imported objects (meshes/materials kept alive via use_fake_user)
        for obj in added:
            try:
                bpy.data.objects.remove(obj, do_unlink=True)
            except ReferenceError:
                pass

        self._asset_cache[resolved_path] = parts
        if self.verbose:
            print(
                f"[gz_blender_v2] Cached asset '{p.name}' ({len(parts)} mesh part(s))",
                flush=True,
            )
        return parts

    def _get_or_build_inline_mesh(self, n: NodeUpsert) -> Optional[bpy.types.Mesh]:
        im = n.inline_mesh
        if im.positions is None or im.positions.size < 9:
            return None
        mid = im.mesh_id
        if mid != 0 and mid in self._inline_meshes:
            return self._inline_meshes[mid]

        vcount = im.positions.size // 3
        positions = np.nan_to_num(
            im.positions[: vcount * 3].reshape((vcount, 3)), nan=0.0, posinf=0.0, neginf=0.0
        ).astype(np.float32)

        if im.indices is not None and im.indices.size >= 3:
            tri_count = im.indices.size // 3
            tris = im.indices[: tri_count * 3].reshape((tri_count, 3)).astype(np.int64)
        else:
            tri_count = vcount // 3
            tris = np.arange(tri_count * 3, dtype=np.int64).reshape((tri_count, 3))

        valid = (
            (tris[:, 0] < vcount)
            & (tris[:, 1] < vcount)
            & (tris[:, 2] < vcount)
            & (tris[:, 0] != tris[:, 1])
            & (tris[:, 1] != tris[:, 2])
            & (tris[:, 2] != tris[:, 0])
        )
        tris = tris[valid]
        tri_count = len(tris)
        if tri_count == 0:
            return None

        usable = np.ascontiguousarray(tris.ravel(), dtype=np.int32)
        mesh = bpy.data.meshes.new(name=f"gz_inline_{mid}_{self._uid}")
        self._uid += 1
        mesh.vertices.add(vcount)
        mesh.vertices.foreach_set("co", np.ascontiguousarray(positions, dtype=np.float32).ravel())
        mesh.loops.add(tri_count * 3)
        mesh.loops.foreach_set("vertex_index", usable)
        mesh.polygons.add(tri_count)
        mesh.polygons.foreach_set("loop_start", np.arange(0, tri_count * 3, 3, dtype=np.int32))
        mesh.polygons.foreach_set("loop_total", np.full(tri_count, 3, dtype=np.int32))
        mesh.polygons.foreach_set("use_smooth", np.ones(tri_count, dtype=bool))

        if im.uvs is not None and im.uvs.size >= vcount * 2:
            uvs = np.nan_to_num(im.uvs[: vcount * 2].reshape((vcount, 2)), nan=0.0).copy()
            uvs[:, 1] = 1.0 - uvs[:, 1]
            uv_layer = mesh.uv_layers.new(name="UVMap")
            uv_layer.data.foreach_set("uv", np.ascontiguousarray(uvs[usable], dtype=np.float32).ravel())

        mesh.validate(verbose=False, clean_customdata=False)
        mesh.update(calc_edges=True)

        if im.normals is not None and im.normals.size >= vcount * 3 and len(mesh.vertices) == vcount:
            norms = np.nan_to_num(im.normals[: vcount * 3].reshape((vcount, 3)), nan=0.0).copy()
            lens = np.linalg.norm(norms, axis=1, keepdims=True)
            ok_n = lens[:, 0] > 1e-6
            norms[ok_n] /= lens[ok_n]
            norms[~ok_n] = (0.0, 0.0, 1.0)
            try:
                mesh.normals_split_custom_set_from_vertices(norms.tolist())
            except Exception:
                pass

        if mid != 0:
            mesh.use_fake_user = True
            self._inline_meshes[mid] = mesh
        return mesh

    def _resolve_node_record(
        self, ns: _NamespaceState, node_id: int
    ) -> Optional[tuple[_NamespaceState, _NodeRecord]]:
        if node_id == 0:
            return None
        rec = ns.nodes.get(node_id)
        if rec is not None:
            return ns, rec
        if ns.prefix != "world":
            world = self.namespaces.get("world")
            if world is not None and node_id in world.nodes:
                return world, world.nodes[node_id]
        return None

    def _effective_node_visible(self, ns: _NamespaceState, node_id: int) -> bool:
        """True iff node_id and every ancestor node in its parent chain have visible=True."""
        cur_ns = ns
        cur_id = node_id
        seen: set[tuple[str, int]] = set()
        for _ in range(64):
            if cur_id == 0:
                return True
            resolved = self._resolve_node_record(cur_ns, cur_id)
            if resolved is None:
                return True
            cur_ns, rec = resolved
            key = (cur_ns.prefix, cur_id)
            if key in seen:
                return bool(rec.spec.visible)
            seen.add(key)
            if not rec.spec.visible:
                return False
            cur_id = rec.spec.parent_id
        return True

    def _sync_node_and_descendant_visibility(
        self, ns: _NamespaceState, root_node_id: int
    ) -> None:
        """Cascade effective visibility in Blender to a node, its child nodes, and child DynamicGeoms."""
        queue: list[tuple[_NamespaceState, int]] = [(ns, root_node_id)]
        visited: set[tuple[str, int]] = set()
        while queue:
            cur_ns, cur_id = queue.pop(0)
            key = (cur_ns.prefix, cur_id)
            if key in visited:
                continue
            visited.add(key)
            rec = cur_ns.nodes.get(cur_id)
            if rec is None:
                continue
            eff_vis = self._effective_node_visible(cur_ns, cur_id)
            hidden = not eff_vis
            if rec.root_obj is not None:
                try:
                    rec.root_obj.hide_render = hidden
                    rec.root_obj.hide_viewport = hidden
                except ReferenceError:
                    pass
            for mobj in rec.mesh_objs:
                try:
                    mobj.hide_render = hidden
                    mobj.hide_viewport = hidden
                except ReferenceError:
                    pass

            # World nodes can have children in world or in gui/* overlay namespaces
            spaces = list(self.namespaces.values()) if cur_ns.prefix == "world" else [cur_ns]
            for sp in spaces:
                if sp is not cur_ns and cur_id in sp.nodes:
                    # sp defines its own local node with this ID, shadowing world
                    continue
                for drec in sp.dynamic_geoms.values():
                    if drec.spec.parent_visual_id == cur_id and drec.bl_obj is not None:
                        try:
                            drec.bl_obj.hide_render = hidden
                            drec.bl_obj.hide_viewport = hidden
                        except ReferenceError:
                            pass
                for cid, crec in sp.nodes.items():
                    if crec.spec.parent_id == cur_id:
                        queue.append((sp, cid))

    def _effective_visibility_flags(self, ns: _NamespaceState, node_id: int) -> int:
        """Bitwise AND of visibility_flags along node_id and all ancestor nodes."""
        cur_ns = ns
        cur_id = node_id
        eff = 0xFFFFFFFF
        seen: set[tuple[str, int]] = set()
        for _ in range(64):
            if cur_id == 0:
                break
            resolved = self._resolve_node_record(cur_ns, cur_id)
            if resolved is None:
                break
            cur_ns, rec = resolved
            key = (cur_ns.prefix, cur_id)
            if key in seen:
                break
            seen.add(key)
            eff &= int(rec.spec.visibility_flags) & 0xFFFFFFFF
            cur_id = rec.spec.parent_id
        return eff

    def _effective_dynamic_geom_visibility_flags(
        self, ns: _NamespaceState, drec: _DynamicGeomRecord
    ) -> int:
        """Effective visibility_flags for a DynamicGeometry, inheriting its parent chain."""
        eff = int(drec.visibility_flags) & 0xFFFFFFFF
        if drec.spec.parent_visual_id != 0:
            resolved = self._resolve_node_record(ns, drec.spec.parent_visual_id)
            if resolved is not None:
                eff &= self._effective_visibility_flags(resolved[0], drec.spec.parent_visual_id)
        return eff

    def _should_cast_shadows(self, ns: _NamespaceState, rec: _NodeRecord) -> bool:
        """True iff this node should cast shadows into the scene."""
        if rec.spec.geom_kind == GEOM_TEXT:
            return False
        if ns.prefix != "world":
            return False
        if _is_gui_only_flags(self._effective_visibility_flags(ns, rec.spec.node_id)):
            return False
        if not rec.spec.cast_shadows:
            return False
        if self._is_node_depth_check_disabled(ns, rec):
            return False
        if rec.spec.transparency > 0.001:
            return False
        if rec.spec.material_id != 0:
            mat_rec = self._resolve_material_record(ns, rec.spec.material_id)
            if mat_rec is not None:
                if not mat_rec.spec.cast_shadows:
                    return False
                if mat_rec.spec.transparency > 0.001 or mat_rec.spec.diffuse[3] < 0.995:
                    return False
        return True

    def _sync_node_shadows(self, ns: _NamespaceState, rec: _NodeRecord) -> None:
        cast = self._should_cast_shadows(ns, rec)
        for mobj in rec.mesh_objs:
            try:
                mobj.visible_shadow = cast and (mobj.type == "MESH")
            except ReferenceError:
                pass

    def _collect_descendant_nodes(
        self, ns: _NamespaceState, root_node_id: int
    ) -> list[_NodeRecord]:
        """Collect root_node_id and all descendant NodeRecords within the SAME namespace."""
        out: list[_NodeRecord] = []
        queue: list[int] = [root_node_id]
        visited: set[int] = set()
        while queue:
            cur_id = queue.pop(0)
            if cur_id in visited:
                continue
            visited.add(cur_id)
            rec = ns.nodes.get(cur_id)
            if rec is None:
                continue
            out.append(rec)
            for cid, crec in ns.nodes.items():
                if crec.spec.parent_id == cur_id and cid not in visited:
                    queue.append(cid)
        return out

    def _attach_deferred_dynamic_geoms(self, ns: _NamespaceState, node_id: int) -> None:
        """Attach any child NodeRecords or DynamicGeometries waiting on parent node_id."""
        rec = ns.nodes.get(node_id)
        if rec is None or rec.root_obj is None:
            return
        eff_vis = self._effective_node_visible(ns, node_id)
        spaces = list(self.namespaces.values()) if ns.prefix == "world" else [ns]
        for sp in spaces:
            if sp is not ns and node_id in sp.nodes:
                continue
            for cid, crec in sp.nodes.items():
                if crec.spec.parent_id == node_id and crec.root_obj is not None and crec.root_obj.parent is None:
                    try:
                        crec.root_obj.parent = rec.root_obj
                        crec.root_obj.matrix_parent_inverse = Matrix.Identity(4)
                        self._sync_node_shadows(sp, crec)
                        if crec.spec.wireframe:
                            self._set_node_wireframe(crec, True)
                    except ReferenceError:
                        pass
            for gid, drec in list(sp.dynamic_geoms.items()):
                if drec.spec.parent_visual_id != node_id or drec.bl_obj is None:
                    continue
                try:
                    was_unattached = drec.bl_obj.parent is None
                    if drec.bl_obj.parent != rec.root_obj:
                        drec.bl_obj.parent = rec.root_obj
                        drec.bl_obj.matrix_parent_inverse = Matrix.Identity(4)
                    if was_unattached and drec.spec.prim_type in (DYN_LINES, DYN_LINE_STRIP, DYN_POINTS):
                        sx, sy, sz = _effective_world_scale(rec.root_obj)
                        if abs(max(sx, sy, sz) - 1.0) > 0.05 or abs(min(sx, sy, sz) - 1.0) > 0.05:
                            self._upsert_dynamic_geom(sp, drec.spec)
                            continue
                    drec.bl_obj.hide_render = not eff_vis
                    drec.bl_obj.hide_viewport = not eff_vis
                except ReferenceError:
                    pass

    def _resolve_parent_obj(self, ns: _NamespaceState, parent_id: int) -> Optional[bpy.types.Object]:
        resolved = self._resolve_node_record(ns, parent_id)
        if resolved is not None and resolved[1].root_obj is not None:
            return resolved[1].root_obj
        return None

    def _attach_node_parent_and_pose(
        self,
        ns: _NamespaceState,
        rec: _NodeRecord,
        parent_id: int,
        local_pose: Pose3d,
        local_scale: tuple[float, float, float],
    ) -> None:
        obj = rec.root_obj
        if obj is None:
            return
        parent_obj = self._resolve_parent_obj(ns, parent_id)
        if obj.parent != parent_obj:
            obj.parent = parent_obj
            obj.matrix_parent_inverse = Matrix.Identity(4)

        obj.location = (local_pose.px, local_pose.py, local_pose.pz)
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = _pose_to_quat(local_pose)
        # Keep geom_scale strictly on the child mesh object (never root_obj) so
        # attached child visuals and DynamicGeoms are never distorted!
        obj.scale = (local_scale[0], local_scale[1], local_scale[2])

    def _effective_node_label(self, ns: _NamespaceState, node_id: int) -> int:
        """Walk parent chain returning the nearest non-zero semantic label (or 0)."""
        cur_ns = ns
        cur_id = node_id
        seen: set[tuple[str, int]] = set()
        for _ in range(64):
            if cur_id == 0:
                break
            resolved = self._resolve_node_record(cur_ns, cur_id)
            if resolved is None:
                break
            cur_ns, rec = resolved
            key = (cur_ns.prefix, cur_id)
            if key in seen:
                break
            seen.add(key)
            if rec.spec.label != 0:
                return int(rec.spec.label)
            cur_id = rec.spec.parent_id
        return 0

    def _effective_node_temperature(
        self, ns: _NamespaceState, node_id: int
    ) -> tuple[bool, float, str, float, float, list[str]]:
        """Walk parent chain returning (has_temp, temp_k, temp_map_uri, tmin, tmax, asset_roots)."""
        cur_ns = ns
        cur_id = node_id
        seen: set[tuple[str, int]] = set()
        for _ in range(64):
            if cur_id == 0:
                break
            resolved = self._resolve_node_record(cur_ns, cur_id)
            if resolved is None:
                break
            cur_ns, rec = resolved
            key = (cur_ns.prefix, cur_id)
            if key in seen:
                break
            seen.add(key)
            if rec.temperature_map_uri:
                return (
                    True,
                    float(rec.spec.temperature),
                    rec.temperature_map_uri,
                    float(rec.temperature_min),
                    float(rec.temperature_max),
                    rec.asset_roots,
                )
            if rec.spec.has_temperature:
                return (True, float(rec.spec.temperature), "", 0.0, 0.0, rec.asset_roots)
            cur_id = rec.spec.parent_id
        return (False, 0.0, "", 0.0, 0.0, [])

    def _effective_node_laser_retro(self, ns: _NamespaceState, node_id: int) -> tuple[bool, float]:
        """Walk parent chain returning (has_laser_retro, laser_retro) clamped to [0, 2000]."""
        cur_ns = ns
        cur_id = node_id
        seen: set[tuple[str, int]] = set()
        for _ in range(64):
            if cur_id == 0:
                break
            resolved = self._resolve_node_record(cur_ns, cur_id)
            if resolved is None:
                break
            cur_ns, rec = resolved
            key = (cur_ns.prefix, cur_id)
            if key in seen:
                break
            seen.add(key)
            if rec.has_laser_retro:
                return (True, float(rec.laser_retro))
            cur_id = rec.spec.parent_id
        return (False, 0.0)

    def _effective_top_level_group_id(self, ns: _NamespaceState, node_id: int) -> int:
        """Walk parent chain to determine stable model/entity group ID for panoptic & bounding boxes."""
        cur_ns = ns
        cur_id = node_id
        top_labeled = 0
        first_entity = 0
        seen: set[tuple[str, int]] = set()
        for _ in range(64):
            if cur_id == 0:
                break
            resolved = self._resolve_node_record(cur_ns, cur_id)
            if resolved is None:
                break
            cur_ns, rec = resolved
            key = (cur_ns.prefix, cur_id)
            if key in seen:
                break
            seen.add(key)
            if rec.top_level_node_id != 0:
                return int(rec.top_level_node_id)
            if first_entity == 0 and rec.spec.entity_id != 0:
                first_entity = int(rec.spec.entity_id)
            if rec.spec.label != 0:
                top_labeled = int(rec.spec.node_id)
            cur_id = rec.spec.parent_id
        if top_labeled != 0 and top_labeled != node_id:
            return top_labeled
        if first_entity != 0:
            return first_entity
        return top_labeled if top_labeled != 0 else node_id

    def _node_diffuse_luminance(self, ns: _NamespaceState, rec: _NodeRecord) -> float:
        """Return sRGB diffuse luminance [0..1] for Ogre2-compatible ambient thermal variation."""
        if rec.spec.material_id != 0:
            mrec = self._resolve_material_record(ns, rec.spec.material_id)
            if mrec is not None:
                d = mrec.spec.diffuse
                return max(0.0, min(1.0, 0.299 * float(d[0]) + 0.587 * float(d[1]) + 0.114 * float(d[2])))
        return 0.5

    def _refresh_world_sensor_metadata(self) -> None:
        """Refresh inherited thermal/label/group metadata on all world objects and build
        deterministic 1-based panoptic/bbox instance IDs grouped by (label, top_level_group_id)."""
        if not self._sensor_meta_dirty:
            return
        self._sensor_meta_dirty = False
        world = self.namespaces.get("world")
        self._panoptic_group_to_inst.clear()
        self._panoptic_inst_to_group.clear()
        if world is None:
            return

        # 1. Collect all unique labeled groups deterministically (sorted for frame stability)
        groups: set[tuple[int, int]] = set()
        node_info: dict[int, tuple[int, int, bool, float]] = {}
        for nid, rec in world.nodes.items():
            eff_label = self._effective_node_label(world, nid) & 0xFF
            has_t, temp_k, _turi, _tmin, _tmax, _aroots = self._effective_node_temperature(world, nid)
            grp_id = self._effective_top_level_group_id(world, nid) if eff_label > 0 else 0
            if eff_label > 0:
                groups.add((eff_label, grp_id))
            node_info[nid] = (eff_label, grp_id, has_t, temp_k)

        for idx, gkey in enumerate(sorted(groups), start=1):
            inst_id = idx & 0xFFFF
            if inst_id == 0:
                inst_id = 1
            self._panoptic_group_to_inst[gkey] = inst_id
            self._panoptic_inst_to_group[inst_id] = gkey

        # 2. Tag Object.color = (temp_or_gray, has_temp, label, inst_id) and pass_index = inst_id
        for nid, rec in world.nodes.items():
            eff_label, grp_id, has_t, temp_k = node_info[nid]
            inst_id = self._panoptic_group_to_inst.get((eff_label, grp_id), 0) if eff_label > 0 else 0
            r_val = float(temp_k) if has_t else self._node_diffuse_luminance(world, rec)
            has_val = 1.0 if has_t else 0.0
            col = (r_val, has_val, float(eff_label), float(inst_id))
            try:
                if rec.root_obj is not None:
                    rec.root_obj.color = col
                    rec.root_obj.pass_index = inst_id
            except ReferenceError:
                pass
            for mobj in rec.mesh_objs:
                try:
                    mobj.color = col
                    mobj.pass_index = inst_id
                except ReferenceError:
                    pass

    def _tag_sensor_metadata_on_obj(self, obj: bpy.types.Object, spec: NodeUpsert) -> None:
        """Store initial temperature, has_temperature, semantic label, and instance_id on Object.color & pass_index."""
        temp = float(spec.temperature) if spec.has_temperature else 0.5
        has_temp = 1.0 if spec.has_temperature else 0.0
        label = float(spec.label & 0xFF)
        inst_id = int(spec.node_id & 0x7FFF) if spec.label != 0 else 0
        obj.color = (temp, has_temp, label, float(inst_id))
        obj.pass_index = inst_id

    def _upsert_node(
        self, ns: _NamespaceState, spec: NodeUpsert, asset_roots: list[str]
    ) -> None:
        if spec.node_id == 0:
            return

        # Preserve any Blender children parented to this node if re-upserted
        detached_children: list[bpy.types.Object] = []
        old_rec = ns.nodes.get(spec.node_id)
        if old_rec is not None:
            owned_meshes = set(old_rec.mesh_objs)
            if old_rec.root_obj is not None:
                for ch in list(old_rec.root_obj.children):
                    if ch not in owned_meshes:
                        ch.parent = None
                        detached_children.append(ch)
            self._destroy_node(ns, spec.node_id, preserve_children=True)

        uid = self._uid
        self._uid += 1
        base_name = f"gz_{ns.prefix}_n{spec.node_id}_{uid}"

        explicit_mat_rec = (
            self._resolve_material_record(ns, spec.material_id) if spec.material_id != 0 else None
        )
        explicit_mat = explicit_mat_rec.bl_mat if explicit_mat_rec is not None else None
        mesh_objs: list[bpy.types.Object] = []

        gk = spec.geom_kind
        if gk in (GEOM_BOX, GEOM_SPHERE, GEOM_CYLINDER, GEOM_CONE, GEOM_PLANE):
            mesh = self._unit_meshes[gk]
            gs = _geom_scale_for_node(spec)
            has_geom_scale = (
                abs(gs[0] - 1.0) > 1e-6
                or abs(gs[1] - 1.0) > 1e-6
                or abs(gs[2] - 1.0) > 1e-6
            )
            if has_geom_scale:
                # Separate primitive geom_scale onto a child mesh object so root_obj
                # carries ONLY local_pose & local_scale (preventing distortion of
                # attached child visuals & DynamicGeoms!).
                root_obj = bpy.data.objects.new(base_name, None)
                root_obj.empty_display_size = 0.02
                ns.collection.objects.link(root_obj)
                mobj = bpy.data.objects.new(f"{base_name}_geom", mesh)
                ns.collection.objects.link(mobj)
                mobj.parent = root_obj
                mobj.matrix_parent_inverse = Matrix.Identity(4)
                mobj.scale = gs
            else:
                root_obj = bpy.data.objects.new(base_name, mesh)
                ns.collection.objects.link(root_obj)
                mobj = root_obj
            mat_to_use = explicit_mat or self._default_pbr_mat
            # Use object-level material slot so shared unit mesh supports unique materials per object!
            if len(mobj.data.materials) == 0:
                mobj.data.materials.append(self._default_pbr_mat)
            mobj.material_slots[0].link = "OBJECT"
            mobj.material_slots[0].material = mat_to_use
            mesh_objs.append(mobj)

        elif gk == GEOM_CAPSULE:
            mesh = self._get_capsule_mesh(spec.geom_params[0], spec.geom_params[1])
            root_obj = bpy.data.objects.new(base_name, mesh)
            ns.collection.objects.link(root_obj)
            if len(root_obj.data.materials) == 0:
                root_obj.data.materials.append(self._default_pbr_mat)
            root_obj.material_slots[0].link = "OBJECT"
            root_obj.material_slots[0].material = explicit_mat or self._default_pbr_mat
            mesh_objs.append(root_obj)

        elif gk == GEOM_MESH_INLINE and spec.has_inline_mesh:
            mesh = self._get_or_build_inline_mesh(spec)
            if mesh is not None:
                root_obj = bpy.data.objects.new(base_name, mesh)
                ns.collection.objects.link(root_obj)
                if len(root_obj.data.materials) == 0:
                    root_obj.data.materials.append(self._default_pbr_mat)
                root_obj.material_slots[0].link = "OBJECT"
                root_obj.material_slots[0].material = explicit_mat or self._default_pbr_mat
                mesh_objs.append(root_obj)
            else:
                root_obj = bpy.data.objects.new(base_name, None)
                ns.collection.objects.link(root_obj)

        elif gk == GEOM_MESH_URI:
            root_obj = bpy.data.objects.new(base_name, None)
            root_obj.empty_display_size = 0.02
            ns.collection.objects.link(root_obj)

            resolved = self._resolve_asset_uri(spec.mesh_asset.uri, asset_roots)
            if resolved:
                parts = self._load_mesh_asset_parts(resolved, spec.mesh_asset.kind)
                if spec.mesh_asset.submesh_name:
                    filtered = [pt for pt in parts if spec.mesh_asset.submesh_name in pt.name]
                    if filtered:
                        parts = filtered

                center_offset = Vector((0.0, 0.0, 0.0))
                if spec.mesh_asset.center_submesh and parts:
                    bmin = Vector((math.inf, math.inf, math.inf))
                    bmax = Vector((-math.inf, -math.inf, -math.inf))
                    for pt in parts:
                        for v in pt.mesh.vertices:
                            p = pt.rel_matrix @ v.co
                            for i in range(3):
                                bmin[i] = min(bmin[i], p[i])
                                bmax[i] = max(bmax[i], p[i])
                    if math.isfinite(bmin.x):
                        center_offset = -0.5 * (bmin + bmax)

                for pidx, pt in enumerate(parts):
                    cobj = bpy.data.objects.new(f"{base_name}_p{pidx}", pt.mesh)
                    ns.collection.objects.link(cobj)
                    cobj.parent = root_obj
                    cobj.matrix_parent_inverse = Matrix.Identity(4)
                    cobj.matrix_local = Matrix.Translation(center_offset) @ pt.rel_matrix
                    if explicit_mat is not None:
                        if len(cobj.data.materials) == 0:
                            cobj.data.materials.append(self._default_pbr_mat)
                        for slot in cobj.material_slots:
                            slot.link = "OBJECT"
                            slot.material = explicit_mat
                    elif len(cobj.data.materials) == 0:
                        cobj.data.materials.append(self._default_pbr_mat)
                    mesh_objs.append(cobj)
            elif self.verbose and spec.mesh_asset.uri:
                print(
                    f"[gz_blender_v2] Could not resolve mesh URI: '{spec.mesh_asset.uri}'",
                    flush=True,
                )

        elif gk == GEOM_TEXT:
            curve = bpy.data.curves.new(name=f"{base_name}_txt", type="FONT")
            curve.body = spec.text_value or ""
            if spec.geom_params[0] > 0.0:
                curve.size = spec.geom_params[0]
            root_obj = bpy.data.objects.new(base_name, curve)
            ns.collection.objects.link(root_obj)
            mat_to_use = explicit_mat or self._default_pbr_mat
            if len(curve.materials) == 0:
                curve.materials.append(mat_to_use)
            root_obj.material_slots[0].link = "OBJECT"
            root_obj.material_slots[0].material = mat_to_use
            mesh_objs.append(root_obj)

        else:
            root_obj = bpy.data.objects.new(base_name, None)
            root_obj.empty_display_size = 0.02
            ns.collection.objects.link(root_obj)

        # Record reverse-lookup & original materials for clean visual flag overrides
        nprops = _props_dict(spec.properties)
        lr_val = _prop_float(nprops, "laser_retro")
        has_lr = lr_val is not None
        lr_clamped = max(0.0, min(2000.0, float(lr_val))) if lr_val is not None else 0.0
        tmap_uri = _prop_str(nprops, "temperature_map_uri", "")
        tmin_val = _prop_float(nprops, "temperature_min", 0.0) or 0.0
        tmax_val = _prop_float(nprops, "temperature_max", 0.0) or 0.0
        top_nid = _prop_int(nprops, "top_level_node_id", 0) or 0

        rec = _NodeRecord(
            spec=spec,
            namespace_prefix=ns.prefix,
            root_obj=root_obj,
            mesh_objs=mesh_objs,
            has_laser_retro=has_lr,
            laser_retro=lr_clamped,
            temperature_map_uri=tmap_uri,
            temperature_min=float(tmin_val),
            temperature_max=float(tmax_val),
            top_level_node_id=int(top_nid),
            asset_roots=list(asset_roots),
        )
        self._sensor_meta_dirty = True
        self._obj_to_node[root_obj.name] = (ns.prefix, spec.node_id)
        self._tag_sensor_metadata_on_obj(root_obj, spec)
        for mobj in mesh_objs:
            self._obj_to_node[mobj.name] = (ns.prefix, spec.node_id)
            self._tag_sensor_metadata_on_obj(mobj, spec)
            rec.orig_materials[mobj.name] = [slot.material for slot in mobj.material_slots]
            mobj.hide_render = not spec.visible
            mobj.hide_viewport = not spec.visible

        root_obj.hide_render = not spec.visible
        root_obj.hide_viewport = not spec.visible

        # Reattach preserved children
        for ch in detached_children:
            ch.parent = root_obj
            ch.matrix_parent_inverse = Matrix.Identity(4)

        self._attach_node_parent_and_pose(ns, rec, spec.parent_id, spec.local_pose, spec.local_scale)

        ns.nodes[spec.node_id] = rec
        if spec.entity_id != 0:
            vec = ns.entity_to_nodes.setdefault(spec.entity_id, [])
            if spec.node_id not in vec:
                vec.append(spec.node_id)

        if spec.wireframe:
            self._set_node_wireframe(rec, True)
        # explicit_mat already encodes its MaterialUpsert.transparency & diffuse[3];
        # only apply a per-node transparency override when there is no explicit
        # material (e.g. embedded glTF materials) or when spec.transparency
        # explicitly differs from the assigned material's effective transparency.
        mat_transp = 0.0
        if explicit_mat_rec is not None:
            mat_transp = max(
                float(explicit_mat_rec.spec.transparency),
                1.0 - max(0.0, min(1.0, float(explicit_mat_rec.spec.diffuse[3]))),
            )
        if spec.transparency > 0.001 and (
            explicit_mat_rec is None or abs(float(spec.transparency) - mat_transp) > 0.001
        ):
            self._set_node_transparency(rec, spec.transparency)

        self._attach_deferred_dynamic_geoms(ns, spec.node_id)
        self._sync_node_shadows(ns, rec)
        self._sync_node_and_descendant_visibility(ns, spec.node_id)

    def _destroy_node(
        self, ns: _NamespaceState, node_id: int, *, preserve_children: bool = False
    ) -> None:
        rec = ns.nodes.pop(node_id, None)
        if rec is None:
            return
        if rec.spec.entity_id != 0:
            vec = ns.entity_to_nodes.get(rec.spec.entity_id)
            if vec is not None:
                if node_id in vec:
                    vec.remove(node_id)
                if not vec:
                    ns.entity_to_nodes.pop(rec.spec.entity_id, None)

        if not preserve_children:
            # Clean up same-namespace child DynamicGeoms, and hide cross-namespace
            # overlays attached to this node so they never float orphaned at (0,0,0).
            for gid, drec in list(ns.dynamic_geoms.items()):
                if drec.spec.parent_visual_id == node_id:
                    self._destroy_dynamic_geom(ns, gid)
            if ns.prefix == "world":
                for sp in self.namespaces.values():
                    if sp.prefix == "world" or node_id in sp.nodes:
                        continue
                    for drec in sp.dynamic_geoms.values():
                        if drec.spec.parent_visual_id == node_id and drec.bl_obj is not None:
                            try:
                                drec.bl_obj.parent = None
                                drec.bl_obj.hide_render = True
                                drec.bl_obj.hide_viewport = True
                            except ReferenceError:
                                pass

        owned_meshes = set(rec.mesh_objs)
        if rec.root_obj is not None:
            # Detach non-owned children before removing root_obj
            try:
                for ch in list(rec.root_obj.children):
                    if ch not in owned_meshes:
                        ch.parent = None
            except ReferenceError:
                pass
        for mobj in rec.mesh_objs:
            if mobj != rec.root_obj:
                self._remove_blender_object(mobj)
        self._remove_blender_object(rec.root_obj)
        _cleanup_materials(rec.override_materials)
        rec.override_materials.clear()

    def _apply_transform(self, ns: _NamespaceState, tf: TransformUpdate) -> bool:
        """Apply a TransformUpdate; returns True only if pose, scale, or parent changed."""
        rec = ns.nodes.get(tf.node_id)
        if rec is not None:
            parent_changed = tf.reparent and (rec.spec.parent_id != tf.parent_id)
            scale_changed = _vec3_changed(rec.spec.local_scale, tf.local_scale)
            changed = (
                parent_changed
                or _pose_changed(rec.spec.local_pose, tf.local_pose)
                or scale_changed
            )
            rec.linear_velocity = tf.linear_velocity
            rec.angular_velocity = tf.angular_velocity
            if not changed:
                return False
            rec.spec.local_pose = tf.local_pose
            rec.spec.local_scale = tf.local_scale
            if tf.reparent:
                rec.spec.parent_id = tf.parent_id
            self._attach_node_parent_and_pose(
                ns, rec, rec.spec.parent_id, tf.local_pose, tf.local_scale
            )
            if scale_changed or parent_changed:
                for drec in self._collect_descendant_nodes(ns, tf.node_id):
                    if drec.spec.wireframe:
                        self._set_node_wireframe(drec, True)
            if tf.reparent:
                self._sync_node_and_descendant_visibility(ns, tf.node_id)
                for drec in self._collect_descendant_nodes(ns, tf.node_id):
                    self._sync_node_shadows(ns, drec)
            return True

        lrec = ns.lights.get(tf.node_id)
        if lrec is not None:
            parent_changed = tf.reparent and (lrec.spec.parent_id != tf.parent_id)
            changed = parent_changed or _pose_changed(lrec.spec.local_pose, tf.local_pose)
            if not changed:
                return False
            lrec.spec.local_pose = tf.local_pose
            if tf.reparent:
                lrec.spec.parent_id = tf.parent_id
            self._apply_light_pose(ns, lrec)
            return True

        srec = ns.sensors.get(tf.node_id)
        if srec is not None:
            parent_changed = tf.reparent and (srec.spec.parent_id != tf.parent_id)
            changed = parent_changed or _pose_changed(srec.spec.local_pose, tf.local_pose)
            if not changed:
                return False
            srec.spec.local_pose = tf.local_pose
            if tf.reparent:
                srec.spec.parent_id = tf.parent_id
            self._apply_sensor_pose(ns, srec)
            # Also sync any matching viewport that shares this sensor's camera!
            for vp in self.viewports.values():
                if vp.namespace_prefix == ns.prefix and vp.camera_id == tf.node_id:
                    vp.config.camera_pose = tf.local_pose
                    self._mark_viewport_dirty(vp)
            return False  # Only the moved viewport needs rerendering, not unrelated viewports

        for vp in self.viewports.values():
            if vp.namespace_prefix == ns.prefix and vp.camera_id == tf.node_id and vp.cam_obj is not None:
                if _pose_changed(vp.config.camera_pose, tf.local_pose):
                    vp.config.camera_pose = tf.local_pose
                    vp.cam_obj.matrix_world = _pose_to_mat(tf.local_pose) @ _M_GZ_TO_BL_CAM
                    self._mark_viewport_dirty(vp)
        return False

    def _apply_light_pose(self, ns: _NamespaceState, lrec: _LightRecord) -> None:
        lobj = lrec.bl_obj
        spec = lrec.spec
        parent_obj = self._resolve_parent_obj(ns, spec.parent_id)
        if lobj.parent != parent_obj:
            lobj.parent = parent_obj
            lobj.matrix_parent_inverse = Matrix.Identity(4)

        lobj.location = (spec.local_pose.px, spec.local_pose.py, spec.local_pose.pz)
        q = _pose_to_quat(spec.local_pose)
        ldir = Vector(spec.direction)
        if ldir.length_squared < 1e-8:
            ldir = Vector((0.0, 0.0, -1.0))
        else:
            ldir.normalize()

        if spec.kind in (LIGHT_RECT_AREA, LIGHT_DISK_AREA):
            lobj.rotation_mode = "QUATERNION"
            lobj.rotation_quaternion = q
        elif spec.kind in (LIGHT_DIRECTIONAL, LIGHT_SPOT):
            rot_dir = (q @ ldir).normalized()
            lobj.rotation_mode = "QUATERNION"
            lobj.rotation_quaternion = Vector((0.0, 0.0, -1.0)).rotation_difference(rot_dir)
        else:
            lobj.rotation_mode = "QUATERNION"
            lobj.rotation_quaternion = q

    def _upsert_light(self, ns: _NamespaceState, spec: LightUpsert) -> None:
        if spec.light_id == 0:
            return
        self._destroy_light(ns, spec.light_id)

        props = _props_dict(spec.properties)
        if spec.kind == LIGHT_DIRECTIONAL:
            bl_type = "SUN"
        elif spec.kind == LIGHT_SPOT:
            bl_type = "SPOT"
        elif spec.kind in (LIGHT_RECT_AREA, LIGHT_DISK_AREA):
            bl_type = "AREA"
        else:
            bl_type = "POINT"

        ldata = bpy.data.lights.new(name=f"gz_{ns.prefix}_light_{spec.light_id}", type=bl_type)
        col_lin = _srgb_to_linear_rgb(spec.diffuse)
        ct_k = _prop_float(props, "color_temp_k")
        if ct_k is not None and ct_k >= 1000.0:
            kel = _kelvin_to_rgb(ct_k)
            col_lin = (col_lin[0] * kel[0], col_lin[1] * kel[1], col_lin[2] * kel[2])
        ldata.color = col_lin

        shadows_on = bool(self._settings.enabled_features & FEATURE_SHADOWS)
        ldata.use_shadow = shadows_on and bool(spec.cast_shadows)
        flux = _prop_float(props, "luminous_flux")

        if bl_type == "SUN":
            ldata.energy = max(spec.intensity, 0.05) * 3.0
            ldata.angle = math.radians(1.8)
        elif bl_type == "POINT":
            ldata.energy = flux if (flux is not None and flux > 0.0) else max(spec.intensity, 0.05) * 60.0
            rad = _prop_float(props, "area_radius")
            ldata.shadow_soft_size = max(0.02, rad) if (rad is not None and rad > 0.0) else 0.12
        elif bl_type == "AREA":
            if spec.kind == LIGHT_DISK_AREA:
                ldata.shape = "DISK"
                rad = _prop_float(props, "area_radius", 0.5)
                ldata.size = max(0.05, 2.0 * rad)
            else:
                ldata.shape = "RECTANGLE"
                ldata.size = max(0.05, _prop_float(props, "area_width", 1.0))
                ldata.size_y = max(0.05, _prop_float(props, "area_height", 1.0))
            ldata.energy = flux if (flux is not None and flux > 0.0) else max(0.1, spec.intensity) * 50.0
            spread = _prop_float(props, "spread_angle")
            if spread is not None and hasattr(ldata, "spread"):
                ldata.spread = max(math.radians(5.0), min(math.pi, spread))
        else:
            ldata.energy = flux if (flux is not None and flux > 0.0) else max(spec.intensity, 0.05) * 40.0
            ldata.shadow_soft_size = 0.15
            outer = max(0.08, min(math.pi - 0.02, float(spec.spot_outer_angle)))
            inner = max(0.02, min(outer, float(spec.spot_inner_angle)))
            ldata.spot_size = outer
            ldata.spot_blend = max(0.08, min(1.0, 1.0 - (inner / max(outer, 0.01))))

        lobj = bpy.data.objects.new(name=f"gz_{ns.prefix}_light_{spec.light_id}", object_data=ldata)
        if bl_type == "AREA":
            lobj.visible_camera = False
        ns.collection.objects.link(lobj)

        lrec = _LightRecord(spec=spec, bl_obj=lobj)
        self._apply_light_pose(ns, lrec)
        ns.lights[spec.light_id] = lrec
        self._world_dirty = True

    def _destroy_light(self, ns: _NamespaceState, light_id: int) -> None:
        lrec = ns.lights.pop(light_id, None)
        if lrec is not None:
            self._remove_blender_object(lrec.bl_obj)

    def _configure_blender_camera(
        self,
        cam_data: bpy.types.Camera,
        hfov: float,
        near_clip: float,
        far_clip: float,
        is_ortho: bool,
    ) -> None:
        hfov_c = max(0.05, min(3.0, float(hfov) if hfov > 0.01 else 1.0472))
        near_c = max(0.002, float(near_clip) if near_clip > 0.0 else 0.05)
        far_c = max(near_c + 1.0, float(far_clip) if far_clip > near_c else 500.0)
        cam_data.type = "ORTHO" if is_ortho else "PERSP"
        cam_data.sensor_fit = "HORIZONTAL"
        cam_data.lens_unit = "FOV"
        cam_data.angle = hfov_c
        if is_ortho:
            cam_data.ortho_scale = max(0.1, 2.0 * math.tan(hfov_c * 0.5) * 5.0)
        cam_data.clip_start = near_c
        cam_data.clip_end = far_c

    def _apply_sensor_pose(self, ns: _NamespaceState, srec: _SensorRecord) -> None:
        parent_obj = self._resolve_parent_obj(ns, srec.spec.parent_id)
        if srec.cam_obj.parent != parent_obj:
            srec.cam_obj.parent = parent_obj
            srec.cam_obj.matrix_parent_inverse = Matrix.Identity(4)
        srec.cam_obj.matrix_local = _pose_to_mat(srec.spec.local_pose) @ _M_GZ_TO_BL_CAM

    def _upsert_sensor(self, ns: _NamespaceState, client_id: int, spec: SensorUpsert) -> None:
        if spec.sensor_id == 0:
            return
        existing = ns.sensors.get(spec.sensor_id)
        if existing is not None and existing.spec.kind == spec.kind:
            existing.spec = spec
            self._configure_blender_camera(
                existing.cam_obj.data, spec.hfov, spec.near_clip, spec.far_clip, spec.is_orthographic
            )
            self._apply_sensor_pose(ns, existing)
            self._update_depth_pinhole_slopes(existing)
            # Keep matching viewport camera synced if shared (only mark dirty on actual change)
            vp = self.viewports.get((client_id, spec.sensor_id))
            if vp is not None:
                vp_changed = (
                    _pose_changed(vp.config.camera_pose, spec.local_pose)
                    or abs(vp.config.hfov - spec.hfov) > 1e-5
                    or abs(vp.config.near_clip - spec.near_clip) > 1e-5
                    or abs(vp.config.far_clip - spec.far_clip) > 1e-4
                    or vp.config.visibility_mask != spec.visibility_mask
                    or vp.config.is_orthographic != spec.is_orthographic
                )
                vp.config.camera_pose = spec.local_pose
                vp.config.hfov = spec.hfov
                vp.config.near_clip = spec.near_clip
                vp.config.far_clip = spec.far_clip
                vp.config.visibility_mask = spec.visibility_mask
                vp.config.is_orthographic = spec.is_orthographic
                if vp_changed:
                    self._mark_viewport_dirty(vp)
            return

        self._destroy_sensor(ns, spec.sensor_id)

        # Share existing viewport camera if ViewportConfig arrived first
        vp = self.viewports.get((client_id, spec.sensor_id))
        if vp is not None and vp.cam_obj is not None:
            cam_obj = vp.cam_obj
            vp.owns_cam = False
        else:
            cname = f"gz_{ns.prefix}_sensor_{spec.sensor_id}_{self._uid}"
            self._uid += 1
            cdata = bpy.data.cameras.new(cname)
            cam_obj = bpy.data.objects.new(cname, cdata)
            ns.collection.objects.link(cam_obj)

        self._configure_blender_camera(
            cam_obj.data, spec.hfov, spec.near_clip, spec.far_clip, spec.is_orthographic
        )
        srec = _SensorRecord(spec=spec, namespace_prefix=ns.prefix, cam_obj=cam_obj)
        self._apply_sensor_pose(ns, srec)
        self._update_depth_pinhole_slopes(srec)
        ns.sensors[spec.sensor_id] = srec

    def _update_depth_pinhole_slopes(self, srec: _SensorRecord) -> None:
        if srec.spec.kind not in (SENSOR_DEPTH_CAMERA, SENSOR_RGBD_CAMERA):
            return
        w = max(1, int(srec.spec.width))
        h = max(1, int(srec.spec.height))
        hfov = max(0.05, min(3.0, float(srec.spec.hfov) if srec.spec.hfov > 0.01 else 1.0472))
        fx = w / (2.0 * math.tan(hfov * 0.5))
        u = np.arange(w, dtype=np.float32) + 0.5 - (w * 0.5)
        v = np.arange(h, dtype=np.float32) + 0.5 - (h * 0.5)
        srec.kx_sq = (u / fx) ** 2
        srec.ky_sq = (v / fx) ** 2

    def _destroy_sensor(self, ns: _NamespaceState, sensor_id: int) -> None:
        srec = ns.sensors.pop(sensor_id, None)
        if srec is None:
            return
        for vp in self.viewports.values():
            if vp.cam_obj == srec.cam_obj:
                vp.cam_obj = None
                vp.active = False
        self._remove_blender_object(srec.cam_obj)

    def _find_sensor(self, client_id: int, sensor_id: int) -> Optional[_SensorRecord]:
        cs = self.clients.get(client_id)
        if cs is not None:
            ns = self.namespaces.get(cs.namespace_prefix)
            if ns is not None and sensor_id in ns.sensors:
                return ns.sensors[sensor_id]
        world = self.namespaces.get("world")
        if world is not None and sensor_id in world.sensors:
            return world.sensors[sensor_id]
        for ns in self.namespaces.values():
            if sensor_id in ns.sensors:
                return ns.sensors[sensor_id]
        return None

    def _upsert_dynamic_geom(self, ns: _NamespaceState, dg: DynamicGeometryUpsert) -> None:
        if dg.geom_id == 0:
            return
        self._destroy_dynamic_geom(ns, dg.geom_id)

        fallback_rgba = (1.0, 1.0, 1.0, 1.0)
        mat_rec = self._resolve_material_record(ns, dg.material_id) if dg.material_id != 0 else None
        if mat_rec is not None:
            d = mat_rec.spec.diffuse
            e = mat_rec.spec.emissive
            if max(d[0], d[1], d[2]) < 1e-4 and max(e[0], e[1], e[2]) >= 1e-4:
                rgb = (e[0], e[1], e[2])
            else:
                rgb = (d[0], d[1], d[2])
            alpha = max(0.0, min(1.0, 1.0 - float(mat_rec.spec.transparency)))
            diff_a = max(0.0, min(1.0, float(d[3])))
            if diff_a < 0.995:
                alpha = min(alpha, diff_a)
            fallback_rgba = (rgb[0], rgb[1], rgb[2], alpha)

        resolved_parent = (
            self._resolve_node_record(ns, dg.parent_visual_id)
            if dg.parent_visual_id != 0
            else None
        )
        scale_hint = 1.0
        if resolved_parent is not None and resolved_parent[1].root_obj is not None:
            sx, sy, sz = _effective_world_scale(resolved_parent[1].root_obj)
            scale_hint = max(1e-3, (sx * sy * sz) ** (1.0 / 3.0))

        mesh, has_alpha = _build_dynamic_geom_mesh(
            dg,
            f"gz_{ns.prefix}_dyn_{dg.geom_id}_{self._uid}",
            fallback_rgba,
            scale_hint=scale_hint,
        )
        self._uid += 1
        if mesh is None:
            return

        obj = bpy.data.objects.new(f"gz_{ns.prefix}_dyn_{dg.geom_id}", mesh)
        ns.collection.objects.link(obj)
        obj.visible_shadow = False
        # Clear sensor metadata so DynamicGeoms never emit fake Thermal (1.0K) or Seg (label=1) values!
        obj.color = (0.0, 0.0, 0.0, 0.0)
        obj.pass_index = 0

        if dg.prim_type in (DYN_TRIANGLES, DYN_TRIANGLE_STRIP, DYN_TRIANGLE_FAN) and (
            dg.colors is None or dg.colors.size == 0
        ) and mat_rec is not None:
            mesh.materials.append(mat_rec.bl_mat)
        else:
            mesh.materials.append(self._dyn_mat_alpha if has_alpha else self._dyn_mat_opaque)

        vis_flags = 0xFFFFFFFF
        eff_vis = True
        if dg.parent_visual_id != 0:
            if resolved_parent is not None:
                p_ns, parent_rec = resolved_parent
                if parent_rec.root_obj is not None:
                    obj.parent = parent_rec.root_obj
                    obj.matrix_parent_inverse = Matrix.Identity(4)
                vis_flags = self._effective_visibility_flags(p_ns, dg.parent_visual_id)
                eff_vis = self._effective_node_visible(p_ns, dg.parent_visual_id)
            else:
                # Parent visual hasn't arrived yet; keep hidden until deferred attachment!
                eff_vis = False

        obj.hide_render = not eff_vis
        obj.hide_viewport = not eff_vis

        ns.dynamic_geoms[dg.geom_id] = _DynamicGeomRecord(
            spec=dg, bl_obj=obj, visibility_flags=vis_flags
        )

    def _destroy_dynamic_geom(self, ns: _NamespaceState, geom_id: int) -> None:
        drec = ns.dynamic_geoms.pop(geom_id, None)
        if drec is not None:
            self._remove_blender_object(drec.bl_obj)

    # ------------------------------------------------------------------
    # VisualFlagsUpdate (Preserves Existing Materials & Textures!)
    # ------------------------------------------------------------------

    @staticmethod
    def _compute_wireframe_thickness(obj: bpy.types.Object) -> float:
        """Compute scale- and density-normalized local wireframe modifier thickness."""
        sx, sy, sz = _effective_world_scale(obj)
        try:
            bb = obj.bound_box
            xs = [float(c[0]) for c in bb]
            ys = [float(c[1]) for c in bb]
            zs = [float(c[2]) for c in bb]
            lx = max(xs) - min(xs)
            ly = max(ys) - min(ys)
            lz = max(zs) - min(zs)
        except Exception:
            lx = ly = lz = 1.0

        w_dims = (lx * sx, ly * sy, lz * sz)
        pos_w_dims = [d for d in w_dims if d > 1e-4]
        min_w_dim = min(pos_w_dims) if pos_w_dims else 1.0
        max_w_dim = max(pos_w_dims) if pos_w_dims else 1.0
        n_polys = len(obj.data.polygons) if (obj.data is not None and hasattr(obj.data, "polygons")) else 0

        if n_polys > 2000:
            target_world = min(0.004, max(0.0005, max_w_dim * 0.0025))
        elif n_polys > 200:
            target_world = min(0.008, max(0.001, min_w_dim * 0.012))
        else:
            target_world = min(0.025, max(0.002, min(min_w_dim * 0.03, max_w_dim * 0.012)))

        active_scales = [s for s, ld in zip((sx, sy, sz), (lx, ly, lz)) if ld > 1e-4]
        ref_scale = max(active_scales) if active_scales else max(sx, sy, sz, 1e-4)
        return max(1e-5, target_world / max(1e-4, ref_scale))

    def _set_node_wireframe(self, rec: _NodeRecord, enabled: bool) -> None:
        for obj in rec.mesh_objs:
            if obj.type != "MESH":
                continue
            existing = obj.modifiers.get("_GzWireframe")
            if enabled:
                mod = existing if existing is not None else obj.modifiers.new(name="_GzWireframe", type="WIREFRAME")
                mod.thickness = self._compute_wireframe_thickness(obj)
                mod.use_replace = True
                mod.use_even_offset = False
                mod.use_boundary = True
            else:
                if existing is not None:
                    obj.modifiers.remove(existing)

    def _clone_mat_with_transparency(
        self, src: Optional[bpy.types.Material], transparency: float
    ) -> bpy.types.Material:
        alpha_val = max(0.0, min(1.0, 1.0 - float(transparency)))
        if src is not None:
            cloned = src.copy()
        else:
            cloned = self._default_pbr_mat.copy()
        cloned.use_nodes = True
        cloned.surface_render_method = "BLENDED" if alpha_val < 0.995 else "DITHERED"
        if hasattr(cloned, "use_transparency_overlap") and alpha_val < 0.995:
            cloned.use_transparency_overlap = False
        nt = cloned.node_tree
        bsdf = None
        out_node = None
        em_node = None
        for node in nt.nodes:
            if node.type == "BSDF_PRINCIPLED":
                bsdf = node
            elif node.type == "OUTPUT_MATERIAL":
                out_node = node
            elif node.type == "EMISSION":
                em_node = node
        if bsdf is not None:
            alpha_inp = bsdf.inputs["Alpha"]
            if alpha_inp.is_linked:
                orig_link = alpha_inp.links[0]
                from_sock = orig_link.from_socket
                nt.links.remove(orig_link)
                mul = nt.nodes.new("ShaderNodeMath")
                mul.operation = "MULTIPLY"
                mul.use_clamp = True
                mul.inputs[1].default_value = alpha_val
                nt.links.new(from_sock, mul.inputs[0])
                nt.links.new(mul.outputs["Value"], alpha_inp)
            else:
                # Set absolute alpha directly (matching Ogre2Material::SetTransparency),
                # never multiplying on top of an already-transparent material's default Alpha.
                alpha_inp.default_value = alpha_val
        elif em_node is not None and out_node is not None:
            # Handle unlit ShaderNodeEmission materials (e.g. Default/TransRed)
            surf_inp = out_node.inputs.get("Surface")
            if surf_inp is not None and surf_inp.is_linked:
                src_node = surf_inp.links[0].from_node
                if src_node.type == "MIX_SHADER":
                    src_node.inputs["Fac"].default_value = alpha_val
                elif alpha_val < 0.995:
                    nt.links.remove(surf_inp.links[0])
                    tr = nt.nodes.new("ShaderNodeBsdfTransparent")
                    mix = nt.nodes.new("ShaderNodeMixShader")
                    mix.inputs["Fac"].default_value = alpha_val
                    nt.links.new(tr.outputs["BSDF"], mix.inputs[1])
                    nt.links.new(em_node.outputs["Emission"], mix.inputs[2])
                    nt.links.new(mix.outputs["Shader"], surf_inp)
        return cloned

    def _set_node_transparency(self, rec: _NodeRecord, transparency: float) -> None:
        # Defer cleanup of previous override clones until AFTER slots are reassigned,
        # otherwise om.users is still > 0 and bpy.data.materials.remove() never frees them!
        prev_overrides = list(rec.override_materials)
        rec.override_materials.clear()

        if transparency <= 0.001:
            # Restore exact original materials
            for obj in rec.mesh_objs:
                origs = rec.orig_materials.get(obj.name, [])
                for idx, slot in enumerate(obj.material_slots):
                    if idx < len(origs):
                        slot.link = "OBJECT"
                        slot.material = origs[idx]
            _cleanup_materials(prev_overrides)
            return

        for obj in rec.mesh_objs:
            origs = rec.orig_materials.get(obj.name)
            if not origs:
                origs = [slot.material for slot in obj.material_slots]
                rec.orig_materials[obj.name] = origs
            if len(obj.data.materials) == 0:
                obj.data.materials.append(self._default_pbr_mat)
            for idx, slot in enumerate(obj.material_slots):
                base_mat = origs[idx] if idx < len(origs) else slot.material
                cloned = self._clone_mat_with_transparency(base_mat, transparency)
                slot.link = "OBJECT"
                slot.material = cloned
                rec.override_materials.append(cloned)
        _cleanup_materials(prev_overrides)

    def _apply_visual_flags(self, ns: _NamespaceState, vf: VisualFlagsUpdate) -> None:
        if vf.mask_bits == 0:
            return

        # Prefer visual_id first (exact visual target from RemoteVisual::SetWireframe /
        # SetVisible / SetMaterial / SetVisibilityFlags); fall back to entity_id when
        # visual_id == 0 (or not found, e.g. entity-wide RenderUtil::SetRemoteVisualFlags).
        targets: list[_NodeRecord] = []
        if vf.visual_id != 0:
            if vf.visual_id in ns.nodes:
                targets.append(ns.nodes[vf.visual_id])
            elif ns.prefix != "world":
                wns = self.namespaces.get("world")
                if wns is not None and vf.visual_id in wns.nodes:
                    targets.append(wns.nodes[vf.visual_id])

        if not targets and vf.entity_id != 0:
            def collect(space: _NamespaceState):
                for nid in space.entity_to_nodes.get(vf.entity_id, ()):
                    if nid in space.nodes:
                        targets.append(space.nodes[nid])

            collect(ns)
            if not targets and ns.prefix != "world":
                wns = self.namespaces.get("world")
                if wns is not None:
                    collect(wns)

        for rec in targets:
            rec_ns = self.namespaces.get(rec.namespace_prefix, ns)
            subtree = self._collect_descendant_nodes(rec_ns, rec.spec.node_id)
            target_is_gui = _is_gui_only_flags(
                self._effective_visibility_flags(rec_ns, rec.spec.node_id)
            )
            # When cascading visual style overrides (wireframe/transparency/material/
            # shadows/depth_check) from a non-GUI world node, never clobber GUI-only
            # debug children (e.g. COMVisual/InertiaVisual in Standalone mode).
            eff_subtree = [
                nrec
                for nrec in subtree
                if nrec is rec
                or target_is_gui
                or not _is_gui_only_flags(nrec.spec.visibility_flags)
            ]

            if vf.mask_bits & VFLAG_VISIBILITY_MASK:
                for nrec in subtree:
                    nrec.spec.visibility_flags = vf.visibility_mask
                    for drec in rec_ns.dynamic_geoms.values():
                        if drec.spec.parent_visual_id == nrec.spec.node_id:
                            drec.visibility_flags = vf.visibility_mask
                    self._sync_node_shadows(rec_ns, nrec)
            if vf.mask_bits & VFLAG_VISIBLE:
                rec.spec.visible = vf.visible
                self._sync_node_and_descendant_visibility(rec_ns, rec.spec.node_id)
            if vf.mask_bits & VFLAG_WIREFRAME:
                for nrec in eff_subtree:
                    nrec.spec.wireframe = vf.wireframe
                    self._set_node_wireframe(nrec, vf.wireframe)
            if vf.mask_bits & VFLAG_CAST_SHADOWS:
                for nrec in eff_subtree:
                    nrec.spec.cast_shadows = vf.cast_shadows
                    self._sync_node_shadows(rec_ns, nrec)
            if vf.mask_bits & VFLAG_DEPTH_CHECK:
                for nrec in eff_subtree:
                    nrec.spec.depth_check_enabled = vf.depth_check_enabled
                    self._sync_node_shadows(rec_ns, nrec)
            assigned_mat_rec: Optional[_MaterialRecord] = None
            if (vf.mask_bits & VFLAG_MATERIAL) and vf.material_id != 0:
                assigned_mat_rec = self._resolve_material_record(ns, vf.material_id)
                if assigned_mat_rec is not None:
                    mat = assigned_mat_rec.bl_mat
                    for nrec in eff_subtree:
                        prev_ov = list(nrec.override_materials)
                        nrec.override_materials.clear()
                        nrec.spec.material_id = vf.material_id
                        for mobj in nrec.mesh_objs:
                            if len(mobj.data.materials) == 0:
                                mobj.data.materials.append(self._default_pbr_mat)
                            for slot in mobj.material_slots:
                                slot.link = "OBJECT"
                                slot.material = mat
                            nrec.orig_materials[mobj.name] = [mat] * len(mobj.material_slots)
                        _cleanup_materials(prev_ov)
                        self._sync_node_shadows(rec_ns, nrec)
            if vf.mask_bits & VFLAG_TRANSPARENCY:
                eff_mat_transp = 0.0
                if assigned_mat_rec is not None:
                    eff_mat_transp = max(
                        float(assigned_mat_rec.spec.transparency),
                        1.0 - max(0.0, min(1.0, float(assigned_mat_rec.spec.diffuse[3]))),
                    )
                for nrec in eff_subtree:
                    nrec.spec.transparency = vf.transparency_override
                    if assigned_mat_rec is not None and (
                        abs(eff_mat_transp - float(vf.transparency_override)) <= 0.001
                    ):
                        prev_ov = list(nrec.override_materials)
                        nrec.override_materials.clear()
                        _cleanup_materials(prev_ov)
                    else:
                        self._set_node_transparency(nrec, vf.transparency_override)
                    self._sync_node_shadows(rec_ns, nrec)

    # ------------------------------------------------------------------
    # Viewport Configuration & Tier 1 SHM Producer
    # ------------------------------------------------------------------

    def _mark_viewport_dirty(self, vp: _ViewportState) -> None:
        vp.dirty = True
        vp.stage = VP_STAGE_INTERACTIVE
        vp.last_change_time = time.monotonic()

    def _mark_all_viewports_dirty(self) -> None:
        now = time.monotonic()
        for vp in self.viewports.values():
            vp.dirty = True
            vp.stage = VP_STAGE_INTERACTIVE
            vp.last_change_time = now

    def _ensure_default_viewport(
        self,
        cam_pose: Optional[tuple[float, float, float, float, float, float]],
        cam_hfov: float,
    ) -> None:
        if cam_pose is not None:
            q = Euler((cam_pose[3], cam_pose[4], cam_pose[5]), "XYZ").to_quaternion()
            pose = Pose3d(cam_pose[0], cam_pose[1], cam_pose[2], q.x, q.y, q.z, q.w)
        else:
            q = Euler((0.0, 0.35, 2.35), "XYZ").to_quaternion()
            pose = Pose3d(4.0, -4.0, 2.5, q.x, q.y, q.z, q.w)
        hfov = math.radians(cam_hfov) if cam_hfov > 3.2 else cam_hfov
        cfg = ViewportConfig(
            client_id=0,
            camera_id=0,
            width=self.default_width,
            height=self.default_height,
            pixel_format=SHM_PF_RGBA8_SRGB,
            camera_pose=pose,
            hfov=hfov,
            near_clip=0.05,
            far_clip=1000.0,
            active=True,
        )
        self._configure_viewport(cfg)

    def _configure_viewport(self, req: ViewportConfig) -> ViewportConfigReply:
        rep = ViewportConfigReply(ok=0, camera_id=req.camera_id)
        key = (req.client_id, req.camera_id)
        vp = self.viewports.get(key)
        is_new = vp is None

        if vp is None:
            cs = self.clients.get(req.client_id)
            ns_prefix = cs.namespace_prefix if cs is not None else (f"gui/{req.client_id}" if req.client_id > 0 else "world")
            ns = self._get_or_create_ns(ns_prefix)

            # Reuse sensor camera if already registered with same id
            cam_obj = None
            owns_cam = True
            srec = ns.sensors.get(req.camera_id)
            if srec is not None and srec.cam_obj is not None:
                cam_obj = srec.cam_obj
                owns_cam = False
            else:
                cname = f"gz_vp_c{req.client_id}_k{req.camera_id}_{self._uid}"
                self._uid += 1
                cdata = bpy.data.cameras.new(cname)
                cam_obj = bpy.data.objects.new(cname, cdata)
                ns.collection.objects.link(cam_obj)

            vp = _ViewportState(
                client_id=req.client_id,
                camera_id=req.camera_id,
                namespace_prefix=ns_prefix,
                config=req,
                cam_obj=cam_obj,
                owns_cam=owns_cam,
            )
            self.viewports[key] = vp

        prev_gen = vp.generation
        prev_w, prev_h = vp.width, vp.height
        prev_cfg = vp.config

        res = self.bridge.viewport_configure(
            req.client_id, req.camera_id, req.width, req.height, req.pixel_format
        )
        if res is None:
            rep.error_message = "Failed to create SHM viewport ring"
            return rep

        gen, out_w, out_h, out_fmt, shm_name = res
        vp.generation = gen
        vp.width = out_w
        vp.height = out_h
        vp.pixel_format = out_fmt
        vp.shm_name = shm_name
        vp.config = req
        vp.active = bool(req.active)

        changed = (
            is_new
            or gen != prev_gen
            or out_w != prev_w
            or out_h != prev_h
            or _pose_changed(prev_cfg.camera_pose, req.camera_pose)
            or abs(prev_cfg.hfov - req.hfov) > 1e-5
            or abs(prev_cfg.near_clip - req.near_clip) > 1e-5
            or abs(prev_cfg.far_clip - req.far_clip) > 1e-4
            or prev_cfg.visibility_mask != req.visibility_mask
            or prev_cfg.is_orthographic != req.is_orthographic
        )

        self._configure_blender_camera(
            vp.cam_obj.data, req.hfov, req.near_clip, req.far_clip, req.is_orthographic
        )
        vp.cam_obj.matrix_world = _pose_to_mat(req.camera_pose) @ _M_GZ_TO_BL_CAM

        if changed:
            self._mark_viewport_dirty(vp)

        # Render a fast interactive first frame on new/resized SHM generation so the
        # consumer has a ready slot immediately (~35-55 ms instead of blocking for 1s!),
        # then let the main loop refine progressively to STAGE_SETTLED.
        if vp.active and (is_new or gen != prev_gen or vp.frame_count == 0):
            if self._render_viewport(vp, VP_STAGE_INTERACTIVE):
                vp.stage = VP_STAGE_INTERACTIVE
                vp.last_change_time = time.monotonic()

        rep.ok = 1
        rep.camera_id = vp.camera_id
        rep.generation = vp.generation
        rep.width = vp.width
        rep.height = vp.height
        rep.pixel_format = vp.pixel_format
        rep.active_transport = TRANSPORT_SHM
        rep.shm_name = vp.shm_name
        return rep

    def _handle_viewport_config(self, payload: bytes) -> bytes:
        req = decode_viewport_config(payload)
        if req is None:
            return encode_viewport_config_reply(
                ViewportConfigReply(ok=0, error_message="Malformed ViewportConfig")
            )
        self._touch_client(req.client_id)
        return encode_viewport_config_reply(self._configure_viewport(req))

    def _render_due_viewports(self) -> bool:
        rendered_any = False
        now = time.monotonic()
        for vp in list(self.viewports.values()):
            if not vp.active or not vp.shm_name or vp.cam_obj is None:
                continue
            if self.bridge.has_sensor_batch():
                break

            if vp.stage == VP_STAGE_DONE:
                continue

            stage_to_render: Optional[int] = None
            if vp.stage == VP_STAGE_INTERACTIVE:
                if vp.dirty or vp.frame_count == 0:
                    stage_to_render = VP_STAGE_INTERACTIVE
                elif (now - vp.last_change_time) >= self.settle_delay_s:
                    vp.stage = VP_STAGE_SETTLED
                    stage_to_render = VP_STAGE_SETTLED
                else:
                    continue
            elif vp.stage == VP_STAGE_SETTLED:
                stage_to_render = VP_STAGE_SETTLED
            elif vp.stage == VP_STAGE_PHOTOREAL:
                stage_to_render = VP_STAGE_PHOTOREAL

            if stage_to_render is None:
                continue

            # In automated screenshot mode, once scene data arrives and either settled
            # or enough animated frames rendered, jump straight to full quality for capture.
            if (
                self.screenshot_path
                and not self._screenshot_saved
                and self._has_scene_data
                and stage_to_render == VP_STAGE_INTERACTIVE
                and self._frames_with_scene >= max(1, self.screenshot_after_frames - 1)
            ):
                stage_to_render = (
                    VP_STAGE_PHOTOREAL
                    if self._settings.tier == TIER_ULTRA
                    else VP_STAGE_SETTLED
                )
                vp.stage = stage_to_render

            full_done = self._render_viewport(vp, stage_to_render)
            if not full_done:
                continue

            rendered_any = True
            self._total_viewport_frames += 1
            if self._has_scene_data:
                self._frames_with_scene += 1

            # Advance adaptive refinement state machine
            if stage_to_render == VP_STAGE_INTERACTIVE:
                if vp.stage != VP_STAGE_DONE:
                    vp.stage = VP_STAGE_INTERACTIVE
            elif stage_to_render == VP_STAGE_SETTLED:
                if self._settings.tier == TIER_ULTRA:
                    vp.stage = VP_STAGE_PHOTOREAL
                else:
                    vp.stage = VP_STAGE_DONE
            else:
                vp.stage = VP_STAGE_DONE

            if (
                self.screenshot_path
                and not self._screenshot_saved
                and self._has_scene_data
                and (
                    vp.stage == VP_STAGE_DONE
                    or self._frames_with_scene >= max(3, self.screenshot_after_frames)
                )
            ):
                self._save_current_render_png(self.screenshot_path)
                self._screenshot_saved = True
        return rendered_any

    def _is_node_depth_check_disabled(
        self, ns: _NamespaceState, rec: _NodeRecord
    ) -> bool:
        """True iff rec or any ancestor node (or its bound material) has depth_check_enabled=False."""
        cur_ns = ns
        cur_rec: Optional[_NodeRecord] = rec
        seen: set[tuple[str, int]] = set()
        for _ in range(64):
            if cur_rec is None:
                return False
            key = (cur_ns.prefix, cur_rec.spec.node_id)
            if key in seen:
                return False
            seen.add(key)
            if not cur_rec.spec.depth_check_enabled:
                return True
            if cur_rec.spec.material_id != 0:
                mat_rec = self._resolve_material_record(cur_ns, cur_rec.spec.material_id)
                if mat_rec is not None and not mat_rec.spec.depth_check_enabled:
                    return True
            if cur_rec.spec.parent_id == 0:
                return False
            resolved = self._resolve_node_record(cur_ns, cur_rec.spec.parent_id)
            if resolved is None:
                return False
            cur_ns, cur_rec = resolved
        return False

    def _collect_visible_xray_objects(self) -> list[bpy.types.Object]:
        """Collect currently-visible renderable objects whose depth_check_enabled is False."""
        xray: list[bpy.types.Object] = []
        seen: set[int] = set()
        for ns in self.namespaces.values():
            for rec in ns.nodes.values():
                if not rec.mesh_objs or not self._is_node_depth_check_disabled(ns, rec):
                    continue
                for mobj in rec.mesh_objs:
                    try:
                        if not mobj.hide_render and id(mobj) not in seen:
                            seen.add(id(mobj))
                            xray.append(mobj)
                    except ReferenceError:
                        pass
            for drec in ns.dynamic_geoms.values():
                obj = drec.bl_obj
                if obj is None:
                    continue
                try:
                    if obj.hide_render:
                        continue
                except ReferenceError:
                    continue
                is_xray = False
                if drec.spec.material_id != 0:
                    mat_rec = self._resolve_material_record(ns, drec.spec.material_id)
                    if mat_rec is not None and not mat_rec.spec.depth_check_enabled:
                        is_xray = True
                if not is_xray and drec.spec.parent_visual_id != 0:
                    rp = self._resolve_node_record(ns, drec.spec.parent_visual_id)
                    if rp is not None and self._is_node_depth_check_disabled(rp[0], rp[1]):
                        is_xray = True
                if is_xray and id(obj) not in seen:
                    seen.add(id(obj))
                    xray.append(obj)
        return xray

    def _render_via_gpu_offscreen(
        self,
        scene: bpy.types.Scene,
        vp: _ViewportState,
        vp_ctx,
        rw: int,
        rh: int,
        stage: int,
    ) -> Optional[tuple[np.ndarray, int, bool]]:
        """Capture Blender's live GPU 3D Viewport via GPUOffScreen.draw_view3d (zero disk I/O).
        Returns (rgba_top_down, samples, is_final_quality) or None if unavailable.
        """
        if _bl_gpu is None or vp_ctx is None:
            return None
        _win, _area, region, space = vp_ctx
        vp_mode = space.shading.type
        if vp_mode not in ("WIREFRAME", "SOLID", "MATERIAL", "RENDERED"):
            return None
        if vp_mode == "RENDERED" and scene.render.engine == "CYCLES":
            return None

        if self._offscreen is None or self._offscreen_size != (rw, rh):
            if self._offscreen is not None:
                try:
                    self._offscreen.free()
                except Exception:
                    pass
                self._offscreen = None
            try:
                self._offscreen = _bl_gpu.types.GPUOffScreen(rw, rh, format="RGBA8")
                self._offscreen_size = (rw, rh)
            except Exception:
                self._offscreen = None
                self._offscreen_size = (0, 0)
                return None

        prev_overlays = space.overlay.show_overlays
        prev_taa = int(scene.eevee.taa_samples)
        is_workbench = vp_mode in ("WIREFRAME", "SOLID")
        samples = 1 if is_workbench else (4 if stage == VP_STAGE_INTERACTIVE else 16)
        is_final = is_workbench or (stage != VP_STAGE_INTERACTIVE)
        try:
            space.overlay.show_overlays = self.include_viewport_overlays
            scene.eevee.taa_samples = samples
            bpy.context.view_layer.update()
            depsgraph = bpy.context.evaluated_depsgraph_get()
            if self.use_blender_viewport_camera and space.region_3d is not None:
                view_mat = space.region_3d.view_matrix
                proj_mat = space.region_3d.window_matrix
            else:
                view_mat = vp.cam_obj.matrix_world.inverted()
                proj_mat = vp.cam_obj.calc_matrix_camera(depsgraph, x=rw, y=rh)

            self._offscreen.draw_view3d(
                scene,
                bpy.context.view_layer,
                space,
                region,
                view_mat,
                proj_mat,
                do_color_management=True,
            )
            with self._offscreen.bind():
                fb = _bl_gpu.state.active_framebuffer_get()
                px = fb.read_color(0, 0, rw, rh, 4, 0, "UBYTE")
            px.dimensions = rw * rh * 4
            arr = np.frombuffer(px, dtype=np.uint8).reshape((rh, rw, 4))[::-1].copy()
            arr[..., 3] = 255
            return arr, samples, is_final
        except Exception:
            return None
        finally:
            try:
                space.overlay.show_overlays = prev_overlays
                scene.eevee.taa_samples = prev_taa
            except Exception:
                pass

    def _configure_stage_params(
        self, scene: bpy.types.Scene, vp: _ViewportState, stage: int
    ) -> tuple[int, int]:
        """Configure adaptive per-stage resolution % and sample/GI/denoiser settings.
        Returns (render_pct, sample_count).
        """
        st = self._settings
        gi_on = bool(st.enabled_features & FEATURE_GI)
        use_cycles = st.tier in (TIER_HIGH, TIER_ULTRA)

        # Cap internal render resolution at 1920px max dim (matching v1) so HiDPI
        # Retina displays never stall rendering 3200x2000+ raw buffers; C++ bilinear
        # blit upscales cleanly into the full SHM viewport slot.
        max_dim = max(vp.width, vp.height)
        base_pct = (
            max(25, min(100, int(round(100.0 * _MAX_RENDER_DIM / float(max_dim)))))
            if max_dim > _MAX_RENDER_DIM
            else 100
        )

        if not use_cycles:
            e = scene.eevee
            if stage == VP_STAGE_INTERACTIVE:
                pct = max(25, int(round(base_pct * 0.75)))
                scene.render.resolution_percentage = pct
                e.taa_render_samples = 2
                e.use_raytracing = gi_on and (st.tier != TIER_LOW)
                e.shadow_resolution_scale = 0.5
                if hasattr(e, "shadow_ray_count"):
                    e.shadow_ray_count = 1
                if hasattr(e, "shadow_step_count"):
                    e.shadow_step_count = 4
                e.gi_diffuse_bounces = 1
                if hasattr(e, "ray_tracing_options") and hasattr(e.ray_tracing_options, "resolution_scale"):
                    try:
                        e.ray_tracing_options.resolution_scale = "4"
                    except Exception:
                        pass
                return pct, 2
            else:
                scene.render.resolution_percentage = base_pct
                samples = 4 if st.tier == TIER_LOW else 16
                e.taa_render_samples = samples
                e.use_raytracing = gi_on and (st.tier != TIER_LOW)
                e.shadow_resolution_scale = 0.5 if st.tier == TIER_LOW else 1.0
                if hasattr(e, "shadow_ray_count"):
                    e.shadow_ray_count = 1
                if hasattr(e, "shadow_step_count"):
                    e.shadow_step_count = 6
                e.gi_diffuse_bounces = 2
                if hasattr(e, "ray_tracing_options") and hasattr(e.ray_tracing_options, "resolution_scale"):
                    try:
                        e.ray_tracing_options.resolution_scale = "2"
                    except Exception:
                        pass
                return base_pct, samples

        # Cycles Metal GPU progressive refinement
        c = scene.cycles
        if stage == VP_STAGE_INTERACTIVE:
            pct = max(25, int(round(base_pct * 0.50)))
            scene.render.resolution_percentage = pct
            c.samples = 2
            c.use_adaptive_sampling = False
            c.use_denoising = True
            # RGB-only OIDN adds only ~6 ms vs +66 ms for RGB_ALBEDO_NORMAL AOVs!
            c.denoising_input_passes = "RGB"
            c.max_bounces = 2
            c.diffuse_bounces = 1
            c.glossy_bounces = 1
            c.transmission_bounces = 2
            return pct, 2
        elif stage == VP_STAGE_SETTLED:
            scene.render.resolution_percentage = base_pct
            c.samples = 16
            c.use_adaptive_sampling = True
            c.use_denoising = True
            c.denoising_input_passes = "RGB_ALBEDO_NORMAL"
            c.max_bounces = (8 if st.tier == TIER_ULTRA else 4) if gi_on else 2
            c.diffuse_bounces = (4 if st.tier == TIER_ULTRA else 2) if gi_on else 1
            c.glossy_bounces = (4 if st.tier == TIER_ULTRA else 2) if gi_on else 1
            c.transmission_bounces = (8 if st.tier == TIER_ULTRA else 4) if gi_on else 2
            return base_pct, 16
        else:
            scene.render.resolution_percentage = base_pct
            c.samples = 64
            c.use_adaptive_sampling = True
            c.use_denoising = True
            c.denoising_input_passes = "RGB_ALBEDO_NORMAL"
            c.max_bounces = 8 if gi_on else 2
            c.diffuse_bounces = 4 if gi_on else 1
            c.glossy_bounces = 4 if gi_on else 1
            c.transmission_bounces = 8 if gi_on else 2
            return base_pct, 64

    def _render_viewport(self, vp: _ViewportState, stage: int = VP_STAGE_SETTLED) -> bool:
        scene = bpy.context.scene
        if self._engine_dirty:
            self._apply_render_settings(scene)
        if self._world_dirty:
            self._apply_world(scene)

        r = scene.render
        scene.camera = vp.cam_obj
        r.resolution_x = max(16, vp.width)
        r.resolution_y = max(16, vp.height)
        r.use_compositing = False
        r.film_transparent = False
        r.filter_size = 1.5
        r.use_file_extension = False
        r.image_settings.file_format = "TARGA_RAW"
        r.image_settings.color_mode = "RGBA"

        t0 = time.perf_counter()
        comp_rgba: Optional[np.ndarray] = None
        sample_count = 1
        offscreen_final = False

        with self._apply_visibility_mask(vp.config.visibility_mask, for_raycast=False):
            xray_objs = self._collect_visible_xray_objects()

            # Fast GPU 3D Viewport preview path when --show-blender is active (zero disk I/O!)
            if self.show_blender and self.mirror_viewport_shading and not xray_objs:
                vp_ctx = self._find_view3d_context()
                max_dim = max(vp.width, vp.height)
                if max_dim > _MAX_RENDER_DIM:
                    s = _MAX_RENDER_DIM / float(max_dim)
                    off_w = max(16, int(round(vp.width * s)))
                    off_h = max(16, int(round(vp.height * s)))
                else:
                    off_w, off_h = max(16, vp.width), max(16, vp.height)
                off_res = self._render_via_gpu_offscreen(scene, vp, vp_ctx, off_w, off_h, stage)
                if off_res is not None:
                    comp_rgba, sample_count, offscreen_final = off_res

            if comp_rgba is None:
                _render_pct, sample_count = self._configure_stage_params(scene, vp, stage)
                try:
                    if not xray_objs:
                        with _suppress_stdout(not self.verbose):
                            bpy.ops.render.render(write_still=False)
                            bpy.data.images["Render Result"].save_render(self._tga_path)
                    else:
                        # 2-pass X-ray overlay composite for depth_check_enabled=False
                        # visuals (MouseDrag arrows/boxes, TransformControl gizmos, COM).
                        xray_set = set(xray_objs)
                        saved_other_hide: list[tuple[bpy.types.Object, bool]] = []
                        old_engine = r.engine
                        old_eevee_samples = scene.eevee.taa_render_samples
                        old_eevee_rt = getattr(scene.eevee, "use_raytracing", False)
                        old_eevee_shadows = getattr(scene.eevee, "use_shadows", True)
                        old_film_transp = r.film_transparent
                        try:
                            # Pass 1: main scene without X-ray overlays
                            for obj in xray_objs:
                                obj.hide_render = True
                            with _suppress_stdout(not self.verbose):
                                bpy.ops.render.render(write_still=False)
                                bpy.data.images["Render Result"].save_render(self._tga_path)

                            # Pass 2: fast 1-spp transparent EEVEE pass with ONLY X-ray overlays
                            for obj in scene.objects:
                                if obj in xray_set:
                                    continue
                                if obj.type in ("MESH", "CURVE", "FONT", "SURFACE", "META") and not obj.hide_render:
                                    saved_other_hide.append((obj, False))
                                    obj.hide_render = True
                            for obj in xray_objs:
                                obj.hide_render = False
                            r.engine = "BLENDER_EEVEE"
                            scene.eevee.taa_render_samples = 1
                            if hasattr(scene.eevee, "use_raytracing"):
                                scene.eevee.use_raytracing = False
                            if hasattr(scene.eevee, "use_shadows"):
                                scene.eevee.use_shadows = False
                            r.film_transparent = True
                            with _suppress_stdout(not self.verbose):
                                bpy.ops.render.render(write_still=False)
                                bpy.data.images["Render Result"].save_render(self._overlay_tga_path)
                        finally:
                            for obj in xray_objs:
                                try:
                                    obj.hide_render = False
                                except ReferenceError:
                                    pass
                            for obj, prev in saved_other_hide:
                                try:
                                    obj.hide_render = prev
                                except ReferenceError:
                                    pass
                            r.engine = old_engine
                            scene.eevee.taa_render_samples = old_eevee_samples
                            if hasattr(scene.eevee, "use_raytracing"):
                                scene.eevee.use_raytracing = old_eevee_rt
                            if hasattr(scene.eevee, "use_shadows"):
                                scene.eevee.use_shadows = old_eevee_shadows
                            r.film_transparent = old_film_transp

                        bg_res = self.bridge.read_tga_rgb(self._tga_path, want_rgba=True)
                        ov_res = self.bridge.read_tga_rgb(self._overlay_tga_path, want_rgba=True)
                        if bg_res is not None and ov_res is not None:
                            bw, bh, bg_buf = bg_res
                            ow, oh, ov_buf = ov_res
                            if bw == ow and bh == oh and bw > 0 and bh > 0:
                                bg = np.frombuffer(bg_buf, dtype=np.uint8).reshape((bh, bw, 4))
                                ov = np.frombuffer(ov_buf, dtype=np.uint8).reshape((oh, ow, 4))
                                # Blend in linear light space (matching GPU framebuffer alpha blending)
                                a = ov[..., 3:4].astype(np.float32) * (1.0 / 255.0)
                                bg_lin = np.power(bg[..., :3].astype(np.float32) * (1.0 / 255.0), 2.2)
                                ov_lin = np.power(ov[..., :3].astype(np.float32) * (1.0 / 255.0), 2.2)
                                out_lin = ov_lin * a + bg_lin * (1.0 - a)
                                out_srgb = np.power(np.clip(out_lin, 0.0, 1.0), 1.0 / 2.2) * 255.0
                                comp_rgba = np.empty((bh, bw, 4), dtype=np.uint8)
                                comp_rgba[..., :3] = np.clip(out_srgb + 0.5, 0.0, 255.0).astype(np.uint8)
                                comp_rgba[..., 3] = 255
                finally:
                    # Keep canonical 100% resolution_percentage & UI sample counts
                    # without touching view_settings/lights (preserves persistent GPU cache!)
                    r.resolution_percentage = 100
                    if self.show_blender:
                        st = self._settings
                        scene.eevee.taa_render_samples = 4 if st.tier == TIER_LOW else 16
                        scene.cycles.samples = 64 if st.tier == TIER_ULTRA else 16
                        scene.cycles.denoising_input_passes = "RGB_ALBEDO_NORMAL"

        render_ms = (time.perf_counter() - t0) * 1000.0
        self._last_vp_rgba = comp_rgba
        vp.last_render_ms = render_ms
        vp.last_sample_count = sample_count
        self.last_render_ms = render_ms
        self.last_sample_count = sample_count

        if comp_rgba is not None:
            ok = self.bridge.viewport_publish_rgba(
                vp.client_id, vp.camera_id, comp_rgba, render_ms
            )
        else:
            ok = self.bridge.viewport_publish_tga_file(
                vp.client_id, vp.camera_id, self._tga_path, render_ms
            )
        if ok:
            vp.dirty = False
            vp.frame_count += 1
            if offscreen_final:
                vp.stage = VP_STAGE_DONE
        return ok

    @staticmethod
    def _write_rgba_png(rgba: np.ndarray, png_path: str) -> None:
        arr = np.ascontiguousarray(rgba, dtype=np.uint8)
        h, w = int(arr.shape[0]), int(arr.shape[1])

        def chunk(tag: bytes, data: bytes) -> bytes:
            crc = zlib.crc32(tag + data) & 0xFFFFFFFF
            return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)

        raw = b"".join(b"\x00" + arr[y].tobytes() for y in range(h))
        ihdr = struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0)
        png = (
            b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", ihdr)
            + chunk(b"IDAT", zlib.compress(raw, level=4))
            + chunk(b"IEND", b"")
        )
        with open(png_path, "wb") as f:
            f.write(png)

    def _save_current_render_png(self, png_path: str) -> None:
        if self._last_vp_rgba is not None:
            try:
                self._write_rgba_png(self._last_vp_rgba, png_path)
                print(f"[gz_blender_v2] Saved screenshot to {png_path}", flush=True)
            except Exception as exc:
                print(f"[gz_blender_v2] Failed to save screenshot '{png_path}': {exc}", flush=True)
            return
        scene = bpy.context.scene
        old_fmt = scene.render.image_settings.file_format
        old_mode = scene.render.image_settings.color_mode
        try:
            scene.render.image_settings.file_format = "PNG"
            scene.render.image_settings.color_mode = "RGBA"
            bpy.data.images["Render Result"].save_render(png_path)
            print(f"[gz_blender_v2] Saved screenshot to {png_path}", flush=True)
        except Exception as exc:
            print(f"[gz_blender_v2] Failed to save screenshot '{png_path}': {exc}", flush=True)
        finally:
            scene.render.image_settings.file_format = old_fmt
            scene.render.image_settings.color_mode = old_mode

    # ------------------------------------------------------------------
    # Priority SensorBatchQueryable (All 5 Sensor Types!)
    # ------------------------------------------------------------------

    def _ensure_depth_comp_tree(self, scene: bpy.types.Scene) -> bpy.types.NodeTree:
        if self._comp_tree is not None:
            return self._comp_tree
        scene.view_layers[0].use_pass_z = True
        ng = bpy.data.node_groups.new("GzV2SensorRgbdComp", "CompositorNodeTree")
        ng.interface.new_socket("Image", in_out="OUTPUT", socket_type="NodeSocketColor")
        rl = ng.nodes.new("CompositorNodeRLayers")
        rl.scene = scene
        sa = ng.nodes.new("CompositorNodeSetAlpha")
        try:
            sa.inputs["Type"].default_value = "Replace Alpha"
        except Exception:
            pass
        out = ng.nodes.new("NodeGroupOutput")
        ng.links.new(rl.outputs["Image"], sa.inputs["Image"])
        ng.links.new(rl.outputs["Depth"], sa.inputs["Alpha"])
        ng.links.new(sa.outputs["Image"], out.inputs["Image"])
        self._comp_tree = ng
        return ng

    def _read_exr_rgba(self) -> np.ndarray:
        img = bpy.data.images.load(self._exr_path, check_existing=False)
        try:
            iw, ih = int(img.size[0]), int(img.size[1])
            arr = np.empty(iw * ih * 4, dtype=np.float32)
            img.pixels.foreach_get(arr)
            return arr.reshape((ih, iw, 4))
        finally:
            bpy.data.images.remove(img)

    @contextlib.contextmanager
    def _override_camera_background(
        self,
        scene: bpy.types.Scene,
        bg_rgba: Optional[tuple[float, float, float, float]],
    ):
        """Temporarily override camera-ray world background color while preserving scene IBL."""
        if bg_rgba is None or scene.world is None or not scene.world.use_nodes:
            yield
            return
        nt = scene.world.node_tree
        out_node = None
        for node in nt.nodes:
            if node.type == "OUTPUT_WORLD":
                out_node = node
                break
        if out_node is None:
            yield
            return

        orig_sockets = [lk.from_socket for lk in out_node.inputs["Surface"].links]
        bg_lin = _srgb_to_linear_rgb(bg_rgba)
        lp = nt.nodes.new("ShaderNodeLightPath")
        bg_cam = nt.nodes.new("ShaderNodeBackground")
        bg_cam.inputs["Color"].default_value = (*bg_lin, 1.0)
        bg_cam.inputs["Strength"].default_value = 1.0
        mix = nt.nodes.new("ShaderNodeMixShader")
        for lk in list(out_node.inputs["Surface"].links):
            nt.links.remove(lk)
        nt.links.new(lp.outputs["Is Camera Ray"], mix.inputs["Fac"])
        if orig_sockets:
            nt.links.new(orig_sockets[0], mix.inputs[1])
        nt.links.new(bg_cam.outputs["Background"], mix.inputs[2])
        nt.links.new(mix.outputs["Shader"], out_node.inputs["Surface"])
        try:
            yield
        finally:
            try:
                for lk in list(out_node.inputs["Surface"].links):
                    nt.links.remove(lk)
                nt.nodes.remove(mix)
                nt.nodes.remove(bg_cam)
                nt.nodes.remove(lp)
                if orig_sockets:
                    nt.links.new(orig_sockets[0], out_node.inputs["Surface"])
            except Exception:
                self._world_dirty = True

    @contextlib.contextmanager
    def _configure_sensor_camera_for_trigger(
        self,
        scene: bpy.types.Scene,
        srec: _SensorRecord,
        w: int,
        h: int,
        rw: int,
        rh: int,
        sprops: dict[str, PropertyKV],
    ):
        """Configure sensor camera intrinsics (HFOV, aspect_ratio, custom projection_matrix)
        for one trigger and yield the active 4x4 OpenGL projection matrix, restoring on exit."""
        cam_data = srec.cam_obj.data
        r = scene.render
        spec = srec.spec

        saved_cam = (
            cam_data.type,
            cam_data.sensor_fit,
            cam_data.lens_unit,
            cam_data.angle,
            cam_data.ortho_scale,
            cam_data.shift_x,
            cam_data.shift_y,
            cam_data.clip_start,
            cam_data.clip_end,
            r.pixel_aspect_x,
            r.pixel_aspect_y,
        )
        saved_pano = (
            getattr(cam_data, "panorama_type", None),
            getattr(cam_data, "longitude_min", None),
            getattr(cam_data, "longitude_max", None),
            getattr(cam_data, "latitude_min", None),
            getattr(cam_data, "latitude_max", None),
        )

        try:
            self._configure_blender_camera(
                cam_data, spec.hfov, spec.near_clip, spec.far_clip, spec.is_orthographic
            )
            cam_data.shift_x = 0.0
            cam_data.shift_y = 0.0
            r.pixel_aspect_x = 1.0
            r.pixel_aspect_y = 1.0

            nat_aspect = float(rw) / float(max(1, rh))
            aspect_ov = _prop_float(sprops, "aspect_ratio")
            if aspect_ov is not None and aspect_ov > 1e-4:
                r.pixel_aspect_x = 1.0
                r.pixel_aspect_y = nat_aspect / float(aspect_ov)

            custom_proj: Optional[Matrix] = None
            proj_bytes = _prop_bytes(sprops, "projection_matrix")
            if proj_bytes is not None and len(proj_bytes) >= 64:
                vals = struct.unpack("<16f", proj_bytes[:64])
                p00, p01, p02, p03 = vals[0], vals[1], vals[2], vals[3]
                p10, p11, p12, p13 = vals[4], vals[5], vals[6], vals[7]
                p20, p21, p22, p23 = vals[8], vals[9], vals[10], vals[11]
                p30, p31, p32, p33 = vals[12], vals[13], vals[14], vals[15]
                if abs(p00) > 1e-6 and abs(p11) > 1e-6 and abs(p32) > 0.5:
                    hfov_p = max(0.01, min(math.pi - 0.01, 2.0 * math.atan(1.0 / abs(p00))))
                    eff_aspect = abs(p11 / p00)
                    cam_data.type = "PERSP"
                    cam_data.sensor_fit = "HORIZONTAL"
                    cam_data.lens_unit = "FOV"
                    cam_data.angle = hfov_p
                    r.pixel_aspect_x = 1.0
                    r.pixel_aspect_y = nat_aspect / max(1e-4, eff_aspect)
                    cam_data.shift_x = 0.5 * p02
                    cam_data.shift_y = 0.5 * p12 / max(1e-4, eff_aspect)
                    if p22 < -1.0001 and p23 < -1e-6:
                        n_est = p23 / (p22 - 1.0)
                        f_est = p23 / (p22 + 1.0)
                        if 0.001 < n_est < f_est < 1e7:
                            cam_data.clip_start = n_est
                            cam_data.clip_end = f_est
                    custom_proj = Matrix(
                        (
                            (p00, p01, p02, p03),
                            (p10, p11, p12, p13),
                            (p20, p21, p22, p23),
                            (p30, p31, p32, p33),
                        )
                    )

            if custom_proj is not None:
                proj_mat = custom_proj
            else:
                bpy.context.view_layer.update()
                dg = bpy.context.evaluated_depsgraph_get()
                proj_mat = srec.cam_obj.calc_matrix_camera(
                    dg,
                    x=max(1, w),
                    y=max(1, h),
                    scale_x=r.pixel_aspect_x,
                    scale_y=r.pixel_aspect_y,
                )
            yield proj_mat
        finally:
            (
                cam_data.type,
                cam_data.sensor_fit,
                cam_data.lens_unit,
                cam_data.angle,
                cam_data.ortho_scale,
                cam_data.shift_x,
                cam_data.shift_y,
                cam_data.clip_start,
                cam_data.clip_end,
                r.pixel_aspect_x,
                r.pixel_aspect_y,
            ) = saved_cam
            if saved_pano[0] is not None and hasattr(cam_data, "panorama_type"):
                try:
                    cam_data.panorama_type = saved_pano[0]
                except Exception:
                    pass
            for attr, val in zip(
                ("longitude_min", "longitude_max", "latitude_min", "latitude_max"),
                saved_pano[1:],
            ):
                if val is not None and hasattr(cam_data, attr):
                    try:
                        setattr(cam_data, attr, val)
                    except Exception:
                        pass

    def _get_thermal_map_material(
        self,
        uri: str,
        tmin: float,
        tmax: float,
        asset_roots: list[str],
    ) -> Optional[bpy.types.Material]:
        """Return a cached emission material mapping heat-signature texture R in [0..1]
        linearly into [tmin, tmax] Kelvin in R, with G=1.0 (is_heat_source), B=0.0."""
        resolved = self._resolve_asset_uri(uri, asset_roots)
        if not resolved:
            return None
        key = (resolved, round(float(tmin), 4), round(float(tmax), 4))
        existing = self._thermal_map_mats.get(key)
        if existing is not None:
            try:
                _ = existing.name
                return existing
            except ReferenceError:
                self._thermal_map_mats.pop(key, None)

        img = self._load_texture(
            AssetRef(uri=resolved, kind=ASSET_TEXTURE_2D), asset_roots, "Non-Color"
        )
        if img is None:
            return None

        mat = bpy.data.materials.new(name=f"_GzV2ThermalMap_{self._uid}")
        self._uid += 1
        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()
        out = nt.nodes.new("ShaderNodeOutputMaterial")
        tex = nt.nodes.new("ShaderNodeTexImage")
        tex.image = img
        sep = nt.nodes.new("ShaderNodeSeparateColor")
        mr = nt.nodes.new("ShaderNodeMapRange")
        mr.clamp = True
        mr.inputs["From Min"].default_value = 0.0
        mr.inputs["From Max"].default_value = 1.0
        mr.inputs["To Min"].default_value = float(tmin)
        mr.inputs["To Max"].default_value = float(tmax)
        comb = nt.nodes.new("ShaderNodeCombineColor")
        comb.inputs["Green"].default_value = 1.0
        comb.inputs["Blue"].default_value = 0.0
        em = nt.nodes.new("ShaderNodeEmission")
        em.inputs["Strength"].default_value = 1.0

        nt.links.new(tex.outputs["Color"], sep.inputs["Color"])
        nt.links.new(sep.outputs["Red"], mr.inputs["Value"])
        nt.links.new(mr.outputs["Result"], comb.inputs["Red"])
        nt.links.new(comb.outputs["Color"], em.inputs["Color"])
        nt.links.new(em.outputs["Emission"], out.inputs["Surface"])
        mat.use_fake_user = True
        self._thermal_map_mats[key] = mat
        return mat

    @staticmethod
    def _get_or_build_wide_angle_lut(
        srec: _SensorRecord,
        w: int,
        h: int,
        sprops: dict[str, PropertyKV],
        use_equirect: bool,
    ) -> dict:
        """Build & cache vectorized NumPy WideAngleCamera projection LUT matching
        gz-rendering CameraLens + wide_lens_map_fp.glsl."""
        spec = srec.spec
        lens_type = _prop_int(sprops, "lens_type", LENS_GNOMONIC)
        if lens_type is None:
            lens_type = LENS_GNOMONIC

        # Exact CameraLens::SetType defaults
        preset_map = {
            LENS_GNOMONIC: (1.0, 1.0, 0.0, 1.0, LENS_FUN_TAN),
            LENS_STEREOGRAPHIC: (2.0, 2.0, 0.0, 1.0, LENS_FUN_TAN),
            LENS_EQUIDISTANT: (1.0, 1.0, 0.0, 1.0, LENS_FUN_IDENTITY),
            LENS_EQUISOLID_ANGLE: (2.0, 2.0, 0.0, 1.0, LENS_FUN_SIN),
            LENS_ORTHOGRAPHIC: (1.0, 1.0, 0.0, 1.0, LENS_FUN_SIN),
            LENS_CUSTOM: (1.0, 1.0, 0.0, 1.0, LENS_FUN_IDENTITY),
        }
        p_c1, p_c2, p_c3, p_f, p_fun = preset_map.get(
            int(lens_type), (1.0, 1.0, 0.0, 1.0, LENS_FUN_TAN)
        )
        c1 = float(_prop_float(sprops, "lens_c1", p_c1))
        c2 = float(_prop_float(sprops, "lens_c2", p_c2))
        c3 = float(_prop_float(sprops, "lens_c3", p_c3))
        f_val = float(_prop_float(sprops, "lens_f", p_f))
        fun = int(_prop_int(sprops, "lens_fun", p_fun))
        if abs(c1) < 1e-6:
            c1 = 1.0
        if abs(c2) < 1e-6:
            c2 = 1.0

        hfov = float(spec.hfov) if spec.hfov > 1e-4 else math.radians(180.0)
        cutoff = float(_prop_float(sprops, "lens_cutoff_angle", math.pi * 0.5))
        scale_to_hfov = bool(_prop_bool(sprops, "lens_scale_to_hfov", True))
        aspect_ov = _prop_float(sprops, "aspect_ratio")
        ratio = float(aspect_ov) if (aspect_ov is not None and aspect_ov > 1e-4) else (float(w) / float(max(1, h)))

        lut_key = (
            w,
            h,
            int(lens_type),
            round(c1, 6),
            round(c2, 6),
            round(c3, 6),
            round(f_val, 6),
            fun,
            round(hfov, 6),
            round(cutoff, 6),
            scale_to_hfov,
            round(ratio, 6),
            bool(use_equirect),
        )
        if srec.wide_lut_key == lut_key and srec.wide_lut is not None:
            return srec.wide_lut

        def _apply_fun_scalar(x: float) -> float:
            if fun == LENS_FUN_SIN:
                return math.sin(x)
            if fun == LENS_FUN_TAN:
                return math.tan(x)
            return x

        if scale_to_hfov:
            denom = c1 * _apply_fun_scalar((hfov * 0.5) / c2 + c3)
            f_eff = (1.0 / denom) if abs(denom) > 1e-6 else f_val
        else:
            f_eff = f_val

        px = np.arange(w, dtype=np.float64)
        py = np.arange(h, dtype=np.float64)
        dx = (2.0 * (px + 0.5) / float(w) - 1.0)[None, :]
        dy = ((1.0 - 2.0 * (py + 0.5) / float(h)) / ratio)[:, None]
        dx_g, dy_g = np.broadcast_arrays(dx, dy)
        r_g = np.hypot(dx_g, dy_g)
        r_safe = np.maximum(r_g, 1e-12)

        param = r_g / (c1 * f_eff)
        if fun == LENS_FUN_SIN:
            valid_dom = np.abs(param) <= 1.0
            raw_theta = np.arcsin(np.clip(param, -1.0, 1.0))
        elif fun == LENS_FUN_TAN:
            valid_dom = np.ones_like(r_g, dtype=bool)
            raw_theta = np.arctan(param)
        else:
            valid_dom = np.ones_like(r_g, dtype=bool)
            raw_theta = param
        theta = (raw_theta - c3) * c2

        param2 = cutoff / c2 + c3
        cut_radius = c1 * f_eff * _apply_fun_scalar(param2)
        if not math.isfinite(cut_radius) or cut_radius <= 0.0:
            cut_radius = 1e6
        t_sm = np.clip((r_g - (cut_radius - 0.02)) / 0.02, 0.0, 1.0)
        smooth = t_sm * t_sm * (3.0 - 2.0 * t_sm)
        atten = np.where(valid_dom & (theta >= -1e-6) & (theta <= cutoff + 0.05), 1.0 - smooth, 0.0).astype(np.float32)

        sin_th = np.sin(theta)
        cos_th = np.cos(theta)
        # OpenGL / Blender camera local ray (+X right, +Y up, -Z forward)
        rx = np.where(r_g > 1e-10, sin_th * (dx_g / r_safe), 0.0)
        ry = np.where(r_g > 1e-10, sin_th * (dy_g / r_safe), 0.0)
        rz = -cos_th

        if use_equirect:
            lon = np.arctan2(rx, -rz)
            lat = np.arcsin(np.clip(ry, -1.0, 1.0))
            u = ((lon + math.pi) / (2.0 * math.pi)).astype(np.float32)
            v = ((0.5 * math.pi - lat) / math.pi).astype(np.float32)
            lut = {"mode": "equirect", "u": u, "v": v, "atten": atten}
        else:
            ax = np.abs(rx)
            ay = np.abs(ry)
            az = np.abs(rz)
            face = np.zeros((h, w), dtype=np.int8)
            u = np.zeros((h, w), dtype=np.float32)
            v = np.zeros((h, w), dtype=np.float32)

            m_z = (az >= ax) & (az >= ay)
            m_x = (~m_z) & (ax >= ay)
            m_y = (~m_z) & (~m_x)

            # Face 0: -Z (front), Face 1: +Z (back)
            m0 = m_z & (rz <= 0.0)
            m1 = m_z & (rz > 0.0)
            # Face 2: +X (right), Face 3: -X (left)
            m2 = m_x & (rx >= 0.0)
            m3 = m_x & (rx < 0.0)
            # Face 4: +Y (up), Face 5: -Y (down)
            m4 = m_y & (ry >= 0.0)
            m5 = m_y & (ry < 0.0)

            face[m0] = 0
            face[m1] = 1
            face[m2] = 2
            face[m3] = 3
            face[m4] = 4
            face[m5] = 5

            active = atten > 1e-4
            needed_faces: list[int] = []
            face_specs = (
                (0, m0, lambda: (0.5 * (1.0 + rx[m0] / (-rz[m0])), 0.5 * (1.0 - ry[m0] / (-rz[m0])))),
                (1, m1, lambda: (0.5 * (1.0 - rx[m1] / rz[m1]), 0.5 * (1.0 - ry[m1] / rz[m1]))),
                (2, m2, lambda: (0.5 * (1.0 + rz[m2] / rx[m2]), 0.5 * (1.0 - ry[m2] / rx[m2]))),
                (3, m3, lambda: (0.5 * (1.0 + rz[m3] / rx[m3]), 0.5 * (1.0 + ry[m3] / rx[m3]))),
                (4, m4, lambda: (0.5 * (1.0 + rx[m4] / ry[m4]), 0.5 * (1.0 - rz[m4] / ry[m4]))),
                (5, m5, lambda: (0.5 * (1.0 - rx[m5] / ry[m5]), 0.5 * (1.0 - rz[m5] / ry[m5]))),
            )
            # Verify face 3 & 5 signs cleanly:
            # Face 3 (-X): -z_f = -rx > 0, x_f = -rz, y_f = ry => u = 0.5*(1 + (-rz)/(-rx)) = 0.5*(1 + rz/rx),
            #              v = 0.5*(1 - ry/(-rx)) = 0.5*(1 + ry/rx).
            # Face 5 (-Y): -z_f = -ry > 0, x_f = rx, y_f = -rz => u = 0.5*(1 + rx/(-ry)) = 0.5*(1 - rx/ry),
            #              v = 0.5*(1 - (-rz)/(-ry)) = 0.5*(1 - rz/ry).
            face_indices: dict[int, tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = {}
            for fid, fmask, uv_fn in face_specs:
                fmask_act = fmask & active
                if np.any(fmask_act):
                    needed_faces.append(fid)
                    fu, fv = uv_fn()
                    u[fmask] = fu.astype(np.float32)
                    v[fmask] = fv.astype(np.float32)
                    ys, xs = np.nonzero(fmask_act)
                    face_indices[fid] = (ys, xs, u[ys, xs], v[ys, xs])

            lut = {
                "mode": "cubemap",
                "needed_faces": needed_faces,
                "face_indices": face_indices,
                "atten": atten,
            }

        srec.wide_lut_key = lut_key
        srec.wide_lut = lut
        return lut

    @staticmethod
    def _mesh_local_points(mobj: bpy.types.Object) -> np.ndarray:
        """Return (N, 3) float32 local-space vertices (or 8 bound_box corners for large meshes)."""
        if mobj.type == "MESH" and mobj.data is not None:
            n_verts = len(mobj.data.vertices)
            if 0 < n_verts <= 8192:
                co = np.empty(n_verts * 3, dtype=np.float32)
                mobj.data.vertices.foreach_get("co", co)
                return co.reshape((n_verts, 3))
        return np.array([(float(c[0]), float(c[1]), float(c[2])) for c in mobj.bound_box], dtype=np.float32)

    def _execute_bounding_box_camera(
        self,
        scene: bpy.types.Scene,
        srec: _SensorRecord,
        w: int,
        h: int,
        rw: int,
        rh: int,
        sprops: dict[str, PropertyKV],
        res: SensorResultItem,
    ) -> None:
        """Execute BoundingBoxCamera (Visible2D=0, Full2D=1, Box3D=2) with occlusion & multi-link merging."""
        self._refresh_world_sensor_metadata()
        spec = srec.spec
        bbox_type = _prop_int(sprops, "bbox_type", BBOX_VISIBLE_2D)
        if bbox_type is None:
            bbox_type = BBOX_VISIBLE_2D

        r = scene.render
        vl = scene.view_layers[0]
        world = self.namespaces.get("world")

        with self._configure_sensor_camera_for_trigger(scene, srec, w, h, rw, rh, sprops) as proj_mat:
            scene.camera = srec.cam_obj
            r.engine = "BLENDER_EEVEE"
            r.resolution_x = rw
            r.resolution_y = rh
            r.resolution_percentage = 100
            r.use_compositing = False
            r.film_transparent = True
            r.filter_size = 0.01
            scene.eevee.taa_render_samples = 1
            vl.material_override = self._seg_override_mat
            r.use_file_extension = False
            r.filepath = self._exr_path
            r.image_settings.file_format = "OPEN_EXR"
            r.image_settings.color_mode = "RGBA"
            r.image_settings.color_depth = "32"
            r.image_settings.exr_codec = "NONE"

            with self._apply_visibility_mask(spec.visibility_mask, for_raycast=False, for_sensor=True):
                bpy.context.view_layer.update()
                with _suppress_stdout(not self.verbose):
                    bpy.ops.render.render(write_still=True)

                rgba = self._read_exr_rgba()[::-1, :, :][:h, :w, :]
                hit = rgba[:, :, 3] > 0.5
                pix_labels = np.where(hit, np.rint(np.maximum(0.0, rgba[:, :, 0])), 0.0).astype(np.int32)
                pix_insts = np.where(hit, np.rint(np.maximum(0.0, rgba[:, :, 1])), 0.0).astype(np.int32)
                fg = hit & (pix_labels > 0) & (pix_insts > 0)
                vis_insts = [int(v) for v in np.unique(pix_insts[fg])]

                boxes: list[BoundingBoxResult] = []
                if bbox_type == BBOX_VISIBLE_2D:
                    for inst_id in vis_insts:
                        ginfo = self._panoptic_inst_to_group.get(inst_id)
                        label = int(ginfo[0]) if ginfo is not None else 0
                        if label <= 0:
                            continue
                        ys, xs = np.nonzero(fg & (pix_insts == inst_id))
                        if xs.size == 0:
                            continue
                        min_x = float(xs.min())
                        max_x = float(xs.max())
                        min_y = float(ys.min())
                        max_y = float(ys.max())
                        bw = max_x - min_x
                        bh = max_y - min_y
                        boxes.append(
                            BoundingBoxResult(
                                label=label,
                                center=(min_x + bw * 0.5, min_y + bh * 0.5, 0.0),
                                size=(bw, bh, 0.0),
                                orientation=(0.0, 0.0, 0.0, 1.0),
                            )
                        )
                elif world is not None and vis_insts:
                    vis_set = set(vis_insts)
                    inst_to_nodes: dict[int, list[_NodeRecord]] = {}
                    for rec in world.nodes.values():
                        if not rec.mesh_objs:
                            continue
                        obj_inst = int(rec.root_obj.pass_index) if rec.root_obj is not None else 0
                        if obj_inst not in vis_set:
                            for mobj in rec.mesh_objs:
                                if int(mobj.pass_index) in vis_set:
                                    obj_inst = int(mobj.pass_index)
                                    break
                        if obj_inst in vis_set:
                            inst_to_nodes.setdefault(obj_inst, []).append(rec)

                    view_mat = srec.cam_obj.matrix_world.inverted()

                    if bbox_type == BBOX_FULL_2D:
                        proj_np = np.array(proj_mat, dtype=np.float32)
                        near_z = -max(1e-3, float(srec.cam_obj.data.clip_start))
                        # 12 edges of Blender's 8-corner bound_box
                        bb_edges = (
                            (0, 1), (1, 2), (2, 3), (3, 0),
                            (4, 5), (5, 6), (6, 7), (7, 4),
                            (0, 4), (1, 5), (2, 6), (3, 7),
                        )
                        for inst_id in vis_insts:
                            ginfo = self._panoptic_inst_to_group.get(inst_id)
                            label = int(ginfo[0]) if ginfo is not None else 0
                            nodes = inst_to_nodes.get(inst_id)
                            if label <= 0 or not nodes:
                                continue
                            min_x, min_y = math.inf, math.inf
                            max_x, max_y = -math.inf, -math.inf
                            for rec in nodes:
                                for mobj in rec.mesh_objs:
                                    try:
                                        if mobj.hide_render:
                                            continue
                                    except ReferenceError:
                                        continue
                                    co = self._mesh_local_points(mobj)
                                    mv = np.array(view_mat @ mobj.matrix_world, dtype=np.float32)
                                    pts_v = co @ mv[:3, :3].T + mv[:3, 3]
                                    front = pts_v[pts_v[:, 2] < near_z]
                                    if front.shape[0] < pts_v.shape[0]:
                                        # Clip bounding-box edges straddling the near plane
                                        bb_co = np.array(
                                            [(float(c[0]), float(c[1]), float(c[2])) for c in mobj.bound_box],
                                            dtype=np.float32,
                                        )
                                        bb_v = bb_co @ mv[:3, :3].T + mv[:3, 3]
                                        clipped_pts = []
                                        for i0, i1 in bb_edges:
                                            p0, p1 = bb_v[i0], bb_v[i1]
                                            in0 = p0[2] < near_z
                                            in1 = p1[2] < near_z
                                            if in0 != in1:
                                                dz = float(p1[2] - p0[2])
                                                if abs(dz) > 1e-7:
                                                    t = (near_z - float(p0[2])) / dz
                                                    clipped_pts.append(p0 + t * (p1 - p0))
                                        if clipped_pts:
                                            cp = np.asarray(clipped_pts, dtype=np.float32)
                                            front = np.vstack([front, cp]) if front.shape[0] > 0 else cp
                                    if front.shape[0] == 0:
                                        continue
                                    ones = np.ones((front.shape[0], 1), dtype=np.float32)
                                    clip = np.hstack([front, ones]) @ proj_np.T
                                    inv_w = 1.0 / np.maximum(clip[:, 3], 1e-6)
                                    px_arr = (clip[:, 0] * inv_w + 1.0) * 0.5 * float(w)
                                    py_arr = (1.0 - clip[:, 1] * inv_w) * 0.5 * float(h)
                                    min_x = min(min_x, float(px_arr.min()))
                                    max_x = max(max_x, float(px_arr.max()))
                                    min_y = min(min_y, float(py_arr.min()))
                                    max_y = max(max_y, float(py_arr.max()))
                            if not math.isfinite(min_x):
                                continue
                            min_x = max(0.0, min(float(w), min_x))
                            max_x = max(0.0, min(float(w), max_x))
                            min_y = max(0.0, min(float(h), min_y))
                            max_y = max(0.0, min(float(h), max_y))
                            bw = max_x - min_x
                            bh = max_y - min_y
                            if bw > 0.0 and bh > 0.0:
                                boxes.append(
                                    BoundingBoxResult(
                                        label=label,
                                        center=(min_x + bw * 0.5, min_y + bh * 0.5, 0.0),
                                        size=(bw, bh, 0.0),
                                        orientation=(0.0, 0.0, 0.0, 1.0),
                                    )
                                )
                    else:  # BBOX_BOX_3D
                        q_view = view_mat.to_quaternion()
                        q_view.normalize()
                        for inst_id in vis_insts:
                            ginfo = self._panoptic_inst_to_group.get(inst_id)
                            if ginfo is None:
                                continue
                            label, grp_id = int(ginfo[0]), int(ginfo[1])
                            nodes = inst_to_nodes.get(inst_id)
                            if label <= 0 or not nodes:
                                continue
                            ref_obj = None
                            if len(nodes) == 1 and nodes[0].root_obj is not None:
                                ref_obj = nodes[0].root_obj
                            else:
                                grp_rec = world.nodes.get(grp_id)
                                if grp_rec is not None and grp_rec.root_obj is not None:
                                    ref_obj = grp_rec.root_obj
                                elif nodes[0].root_obj is not None:
                                    ref_obj = nodes[0].root_obj
                            if ref_obj is None:
                                continue
                            loc, rot, _sc = ref_obj.matrix_world.decompose()
                            rot.normalize()
                            body_rt = Matrix.Translation(loc) @ rot.to_matrix().to_4x4()
                            body_inv = body_rt.inverted()

                            bmin = np.array([math.inf, math.inf, math.inf], dtype=np.float64)
                            bmax = np.array([-math.inf, -math.inf, -math.inf], dtype=np.float64)
                            for rec in nodes:
                                for mobj in rec.mesh_objs:
                                    try:
                                        if mobj.hide_render:
                                            continue
                                    except ReferenceError:
                                        continue
                                    co = self._mesh_local_points(mobj)
                                    rel = np.array(body_inv @ mobj.matrix_world, dtype=np.float32)
                                    pts_b = co @ rel[:3, :3].T + rel[:3, 3]
                                    bmin = np.minimum(bmin, pts_b.min(axis=0))
                                    bmax = np.maximum(bmax, pts_b.max(axis=0))
                            if not np.all(np.isfinite(bmin)):
                                continue
                            lc = 0.5 * (bmin + bmax)
                            sz = bmax - bmin
                            wc = body_rt @ Vector((float(lc[0]), float(lc[1]), float(lc[2])))
                            vc = view_mat @ wc
                            q_obb = (q_view @ rot).normalized()
                            boxes.append(
                                BoundingBoxResult(
                                    label=label,
                                    center=(float(vc.x), float(vc.y), float(vc.z)),
                                    size=(float(sz[0]), float(sz[1]), float(sz[2])),
                                    orientation=(float(q_obb.x), float(q_obb.y), float(q_obb.z), float(q_obb.w)),
                                )
                            )

                res.width = w
                res.height = h
                res.bounding_boxes = boxes
                res.output_mask |= SENSOR_OUT_BOUNDING_BOXES

    def _execute_wide_angle_camera(
        self,
        scene: bpy.types.Scene,
        srec: _SensorRecord,
        w: int,
        h: int,
        sprops: dict[str, PropertyKV],
        out_mask: int,
        res: SensorResultItem,
    ) -> None:
        """Execute WideAngleCamera via Cycles 1-pass Equirectangular or EEVEE minimal cubemap faces."""
        spec = srec.spec
        r = scene.render
        vl = scene.view_layers[0]
        cam_data = srec.cam_obj.data
        use_agx = bool(self._settings.enabled_features & FEATURE_AGX)

        pf = int(spec.pixel_format)
        need_exr = pf in (PF_FLOAT32_R, PF_FLOAT32_RGB, PF_FLOAT32_RGBA, PF_L16)
        env_size = _prop_int(sprops, "lens_env_texture_size", 512)
        env_size = max(64, min(1024, int(env_size if env_size and env_size > 0 else 512)))
        bg_rgba = _prop_vec4(sprops, "background_color")
        aa = _prop_int(sprops, "anti_aliasing")
        samples = max(1, min(64, int(aa))) if (aa is not None and aa > 0) else self.sensor_samples

        is_cycles = r.engine == "CYCLES"
        use_equirect = is_cycles and hasattr(cam_data, "panorama_type")
        lut = self._get_or_build_wide_angle_lut(srec, w, h, sprops, use_equirect=use_equirect)
        atten = lut["atten"]

        saved_cam_mat = srec.cam_obj.matrix_world.copy()
        with self._configure_sensor_camera_for_trigger(scene, srec, w, h, max(4, w), max(4, h), sprops):
            scene.camera = srec.cam_obj
            r.resolution_percentage = 100
            r.use_compositing = False
            r.film_transparent = False
            r.filter_size = 0.01 if samples == 1 else 1.5
            vl.material_override = None
            r.use_file_extension = False
            if is_cycles:
                scene.cycles.samples = samples
                scene.cycles.use_denoising = samples >= 2
            else:
                scene.eevee.taa_render_samples = samples

            if need_exr:
                r.filepath = self._exr_path
                r.image_settings.file_format = "OPEN_EXR"
                r.image_settings.color_mode = "RGBA"
                r.image_settings.color_depth = "32"
                r.image_settings.exr_codec = "NONE"
            else:
                r.image_settings.file_format = "TARGA_RAW"
                r.image_settings.color_mode = "RGBA"

            def _render_view_image(vw: int, vh: int) -> Optional[np.ndarray]:
                r.resolution_x = vw
                r.resolution_y = vh
                r.pixel_aspect_x = 1.0
                r.pixel_aspect_y = 1.0
                with _suppress_stdout(not self.verbose):
                    if need_exr:
                        bpy.ops.render.render(write_still=True)
                    else:
                        bpy.ops.render.render(write_still=False)
                        bpy.data.images["Render Result"].save_render(self._tga_path)
                if need_exr:
                    return self._read_exr_rgba()[::-1, :, :]
                tga_res = self.bridge.read_tga_rgb(self._tga_path, want_rgba=True)
                if tga_res is None:
                    return None
                tw, th, buf = tga_res
                return np.frombuffer(buf, dtype=np.uint8).reshape((th, tw, 4))

            try:
                with self._override_camera_background(scene, bg_rgba):
                    with self._apply_visibility_mask(spec.visibility_mask, for_raycast=False, for_sensor=True):
                        if lut["mode"] == "equirect":
                            cam_data.type = "PANO"
                            cam_data.panorama_type = "EQUIRECTANGULAR"
                            cam_data.longitude_min = -math.pi
                            cam_data.longitude_max = math.pi
                            cam_data.latitude_min = -0.5 * math.pi
                            cam_data.latitude_max = 0.5 * math.pi
                            ew = max(128, min(2048, env_size * 2))
                            eh = max(64, min(1024, env_size))
                            src = _render_view_image(ew, eh)
                            if src is None:
                                return
                            sampled = _bilinear_sample_rgb(src, lut["u"], lut["v"], wrap_x=True)
                        else:
                            # 90-deg square cubemap faces (only rendering faces referenced by LUT)
                            cam_data.type = "PERSP"
                            cam_data.sensor_fit = "HORIZONTAL"
                            cam_data.lens_unit = "FOV"
                            cam_data.angle = math.pi * 0.5
                            cam_data.shift_x = 0.0
                            cam_data.shift_y = 0.0
                            face_rots = {
                                0: Matrix.Identity(4),
                                1: Matrix.Rotation(math.pi, 4, "Y"),
                                2: Matrix.Rotation(-math.pi * 0.5, 4, "Y"),
                                3: Matrix.Rotation(math.pi * 0.5, 4, "Y"),
                                4: Matrix.Rotation(math.pi * 0.5, 4, "X"),
                                5: Matrix.Rotation(-math.pi * 0.5, 4, "X"),
                            }
                            sampled = np.zeros((h, w, 4), dtype=np.float32)
                            sampled[:, :, 3] = 1.0 if need_exr else 255.0
                            for fid in lut["needed_faces"]:
                                srec.cam_obj.matrix_world = saved_cam_mat @ face_rots[fid]
                                face_img = _render_view_image(env_size, env_size)
                                if face_img is None:
                                    continue
                                ys, xs, fu, fv = lut["face_indices"][fid]
                                sampled[ys, xs] = _bilinear_sample_rgb(face_img, fu, fv, wrap_x=False)
            finally:
                srec.cam_obj.matrix_world = saved_cam_mat

        # Apply smoothstep circular cutoff attenuation
        sampled[:, :, :3] *= atten[:, :, None]
        if need_exr:
            exp_scale = float(2.0 ** float(scene.view_settings.exposure))
            lin_rgba = sampled.astype(np.float32, copy=False)
            if abs(exp_scale - 1.0) > 1e-5:
                lin_rgba = lin_rgba.copy()
                lin_rgba[:, :, :3] *= exp_scale
            lin_rgba[:, :, 3] = 1.0
            rgb_u8 = self._color.linear_to_srgb_u8(
                sampled[:, :, :3], use_agx=use_agx, exposure=float(scene.view_settings.exposure)
            )
            rgba_u8 = np.empty((h, w, 4), dtype=np.uint8)
            rgba_u8[:, :, :3] = rgb_u8
            rgba_u8[:, :, 3] = 255
            buf, out_pf, out_bits = _convert_rgba_to_pixel_format(
                rgba_u8, pf, out_mask, lin_rgba=lin_rgba
            )
        else:
            rgba_u8 = np.empty((h, w, 4), dtype=np.uint8)
            rgba_u8[:, :, :3] = np.clip(np.rint(sampled[:, :, :3]), 0.0, 255.0).astype(np.uint8)
            rgba_u8[:, :, 3] = 255
            buf, out_pf, out_bits = _convert_rgba_to_pixel_format(rgba_u8, pf, out_mask)

        res.width = w
        res.height = h
        res.rgb_data = buf
        res.pixel_format = out_pf
        res.output_mask |= out_bits

    def _handle_sensor_batch(self, payload: bytes) -> bytes:
        trig = decode_sensor_batch_trigger(payload)
        batch_res = SensorBatchResult(world_epoch=self.world_epoch)
        if trig is None:
            return encode_sensor_batch_result(batch_res)

        self._touch_client(trig.client_id)
        batch_res.batch_seq = trig.batch_seq
        batch_res.sim_time = trig.sim_time

        scene = bpy.context.scene
        if self._engine_dirty:
            self._apply_render_settings(scene)
        if self._world_dirty:
            self._apply_world(scene)

        # Preserve main scene render settings across sensor batch execution
        r = scene.render
        vl = scene.view_layers[0]
        saved = (
            scene.camera,
            r.engine,
            r.resolution_x,
            r.resolution_y,
            r.resolution_percentage,
            r.pixel_aspect_x,
            r.pixel_aspect_y,
            r.use_file_extension,
            r.filepath,
            r.image_settings.file_format,
            r.image_settings.color_mode,
            r.image_settings.color_depth,
            r.image_settings.exr_codec,
            r.use_compositing,
            scene.compositing_node_group,
            r.film_transparent,
            r.filter_size,
            vl.use_pass_z,
            vl.material_override,
            scene.eevee.taa_render_samples,
            scene.cycles.samples,
            scene.cycles.use_denoising,
        )

        try:
            for item in trig.items:
                srec = self._find_sensor(trig.client_id, item.sensor_id)
                if srec is None:
                    if self.verbose:
                        print(
                            f"[gz_blender_v2] SensorBatch: unknown sensor_id={item.sensor_id}",
                            flush=True,
                        )
                    continue
                batch_res.results.append(self._execute_sensor_item(scene, srec, item))
        finally:
            (
                scene.camera,
                r.engine,
                r.resolution_x,
                r.resolution_y,
                r.resolution_percentage,
                r.pixel_aspect_x,
                r.pixel_aspect_y,
                r.use_file_extension,
                r.filepath,
                r.image_settings.file_format,
                r.image_settings.color_mode,
                r.image_settings.color_depth,
                r.image_settings.exr_codec,
                r.use_compositing,
                scene.compositing_node_group,
                r.film_transparent,
                r.filter_size,
                vl.use_pass_z,
                vl.material_override,
                scene.eevee.taa_render_samples,
                scene.cycles.samples,
                scene.cycles.use_denoising,
            ) = saved

        return encode_sensor_batch_result(batch_res)

    def _execute_sensor_item(
        self,
        scene: bpy.types.Scene,
        srec: _SensorRecord,
        trig: SensorTriggerItem,
    ) -> SensorResultItem:
        t0 = time.perf_counter()
        spec = srec.spec
        out_mask = trig.output_mask if trig.output_mask != 0 else spec.output_mask
        sprops = _props_dict(spec.properties)

        res = SensorResultItem(sensor_id=spec.sensor_id, kind=spec.kind)

        # Position sensor camera at exact triggered world_pose
        world_mat = _pose_to_mat(trig.world_pose)
        srec.cam_obj.matrix_world = world_mat @ _M_GZ_TO_BL_CAM

        w = max(1, int(trig.width if trig.width > 0 else spec.width))
        h = max(1, int(trig.height if trig.height > 0 else spec.height))
        rw = max(4, w)
        rh = max(4, h)

        r = scene.render
        vl = scene.view_layers[0]
        use_agx = bool(self._settings.enabled_features & FEATURE_AGX)

        if spec.kind == SENSOR_CAMERA:
            pf = int(spec.pixel_format)
            need_exr = pf in (PF_FLOAT32_R, PF_FLOAT32_RGB, PF_FLOAT32_RGBA, PF_L16)
            bg_rgba = _prop_vec4(sprops, "background_color")
            aa = _prop_int(sprops, "anti_aliasing")
            samples = max(1, min(64, int(aa))) if (aa is not None and aa > 0) else self.sensor_samples

            with self._configure_sensor_camera_for_trigger(scene, srec, w, h, rw, rh, sprops):
                scene.camera = srec.cam_obj
                r.resolution_x = rw
                r.resolution_y = rh
                r.resolution_percentage = 100
                r.use_compositing = False
                r.film_transparent = False
                r.filter_size = 0.01 if samples == 1 else 1.5
                vl.material_override = None
                r.use_file_extension = False
                if need_exr:
                    r.filepath = self._exr_path
                    r.image_settings.file_format = "OPEN_EXR"
                    r.image_settings.color_mode = "RGBA"
                    r.image_settings.color_depth = "32"
                    r.image_settings.exr_codec = "NONE"
                else:
                    r.image_settings.file_format = "TARGA_RAW"
                    r.image_settings.color_mode = "RGBA"
                if r.engine == "CYCLES":
                    scene.cycles.samples = samples
                    scene.cycles.use_denoising = samples >= 2
                else:
                    scene.eevee.taa_render_samples = samples

                with self._override_camera_background(scene, bg_rgba):
                    with self._apply_visibility_mask(spec.visibility_mask, for_raycast=False, for_sensor=True):
                        with _suppress_stdout(not self.verbose):
                            if need_exr:
                                bpy.ops.render.render(write_still=True)
                            else:
                                bpy.ops.render.render(write_still=False)
                                bpy.data.images["Render Result"].save_render(self._tga_path)

            if need_exr:
                lin_top = self._read_exr_rgba()[::-1, :, :][:h, :w, :]
                exp_val = float(scene.view_settings.exposure)
                exp_scale = float(2.0 ** exp_val)
                lin_scaled = lin_top.copy()
                if abs(exp_scale - 1.0) > 1e-5:
                    lin_scaled[:, :, :3] *= exp_scale
                lin_scaled[:, :, 3] = 1.0
                rgb_u8 = self._color.linear_to_srgb_u8(
                    lin_top[:, :, :3], use_agx=use_agx, exposure=exp_val
                )
                rgba_u8 = np.empty((h, w, 4), dtype=np.uint8)
                rgba_u8[:, :, :3] = rgb_u8
                rgba_u8[:, :, 3] = 255
                buf, out_pf, out_bits = _convert_rgba_to_pixel_format(
                    rgba_u8, pf, out_mask, lin_rgba=lin_scaled
                )
                res.width = w
                res.height = h
                res.rgb_data = buf
                res.pixel_format = out_pf
                res.output_mask |= out_bits
            else:
                tga_res = self.bridge.read_tga_rgb(self._tga_path, want_rgba=True)
                if tga_res is not None:
                    tw, th, raw_buf = tga_res
                    rgba_u8 = np.frombuffer(raw_buf, dtype=np.uint8).reshape((th, tw, 4))[:h, :w, :]
                    buf, out_pf, out_bits = _convert_rgba_to_pixel_format(rgba_u8, pf, out_mask)
                    res.width = w
                    res.height = h
                    res.rgb_data = buf
                    res.pixel_format = out_pf
                    res.output_mask |= out_bits

        elif spec.kind in (SENSOR_DEPTH_CAMERA, SENSOR_RGBD_CAMERA):
            want_depth = (out_mask == 0) or bool(out_mask & SENSOR_OUT_DEPTH)
            want_rgb = (spec.kind == SENSOR_RGBD_CAMERA and out_mask == 0) or bool(out_mask & SENSOR_OUT_RGB)
            want_rgba = bool(out_mask & SENSOR_OUT_RGBA)
            bg_rgba = _prop_vec4(sprops, "background_color")
            aa = _prop_int(sprops, "anti_aliasing")
            rgb_samples = max(1, min(64, int(aa))) if (aa is not None and aa > 0) else self.sensor_samples

            near_clip = max(0.002, float(spec.near_clip) if spec.near_clip > 0.0 else 0.05)
            far_clip = max(near_clip + 1.0, float(spec.far_clip) if spec.far_clip > near_clip else 500.0)
            depth_near = float(spec.depth_near) if spec.depth_near > 0.0 else near_clip
            depth_far = float(spec.depth_far) if spec.depth_far > depth_near else max(depth_near + 0.1, far_clip)

            with self._configure_sensor_camera_for_trigger(scene, srec, w, h, rw, rh, sprops) as proj_mat:
                # Cover both camera clip range and depth clip range so near-clipped objects
                # rasterize cleanly into -inf rather than disappearing behind clip_start.
                srec.cam_obj.data.clip_start = max(0.001, min(near_clip, depth_near) * 0.1)
                srec.cam_obj.data.clip_end = max(far_clip, depth_far) * 1.1

                p00 = float(proj_mat[0][0])
                p02 = float(proj_mat[0][2])
                p11 = float(proj_mat[1][1])
                p12 = float(proj_mat[1][2])
                slopes_key = (w, h, round(p00, 6), round(p02, 6), round(p11, 6), round(p12, 6))
                if srec.depth_slopes_key != slopes_key and abs(p00) > 1e-6 and abs(p11) > 1e-6:
                    x_ndc = 2.0 * (np.arange(w, dtype=np.float32) + 0.5) / float(w) - 1.0
                    y_ndc = 1.0 - 2.0 * (np.arange(h, dtype=np.float32) + 0.5) / float(h)
                    srec.kx_sq = ((x_ndc + p02) / p00) ** 2
                    srec.ky_sq = ((y_ndc + p12) / p11) ** 2
                    srec.depth_slopes_key = slopes_key

                scene.camera = srec.cam_obj
                r.resolution_x = rw
                r.resolution_y = rh
                r.resolution_percentage = 100
                r.use_file_extension = False
                r.filepath = self._exr_path
                r.image_settings.file_format = "OPEN_EXR"
                r.image_settings.color_mode = "RGBA"
                r.image_settings.color_depth = "32"
                r.image_settings.exr_codec = "NONE"
                r.film_transparent = False
                r.filter_size = 1.5 if (want_rgb or want_rgba) else 0.01
                vl.use_pass_z = True
                vl.material_override = None
                r.use_compositing = True
                scene.compositing_node_group = self._ensure_depth_comp_tree(scene)
                if r.engine == "CYCLES":
                    scene.cycles.samples = 1 if not (want_rgb or want_rgba) else rgb_samples
                    scene.cycles.use_denoising = (want_rgb or want_rgba) and (rgb_samples >= 2)
                else:
                    scene.eevee.taa_render_samples = 1 if not (want_rgb or want_rgba) else rgb_samples

                with self._override_camera_background(scene, bg_rgba):
                    with self._apply_visibility_mask(spec.visibility_mask, for_raycast=False, for_sensor=True):
                        with _suppress_stdout(not self.verbose):
                            bpy.ops.render.render(write_still=True)

            rgba = self._read_exr_rgba()
            rgba_top = rgba[::-1, :, :][:h, :w, :]
            res.width = w
            res.height = h

            if want_depth:
                z = rgba_top[:, :, 3].astype(np.float32, copy=True)
                far_mask = (z >= 1e9) | ~np.isfinite(z) | (z <= 0.0)
                far_limit = max(0.0, depth_far - 1e-6)
                if srec.kx_sq is not None and srec.ky_sq is not None and srec.kx_sq.size == w and srec.ky_sq.size == h:
                    r2 = (z * z) * (1.0 + srec.kx_sq[None, :] + srec.ky_sq[:, None])
                    far_mask |= r2 > (far_limit * far_limit)
                else:
                    far_mask |= z > far_limit
                near_mask = (~far_mask) & (z < (depth_near + 1e-6))
                z[far_mask] = np.float32(np.inf)
                z[near_mask] = np.float32(-np.inf)
                res.depth_data = np.ascontiguousarray(z.ravel(), dtype="<f4")
                res.output_mask |= SENSOR_OUT_DEPTH

            if want_rgb or want_rgba:
                exp_val = float(scene.view_settings.exposure)
                rgb_u8 = self._color.linear_to_srgb_u8(
                    rgba_top[:, :, :3], use_agx=use_agx, exposure=exp_val
                )
                rgba_u8 = np.empty((h, w, 4), dtype=np.uint8)
                rgba_u8[:, :, :3] = rgb_u8
                rgba_u8[:, :, 3] = 255
                lin_scaled = rgba_top.copy()
                exp_scale = float(2.0 ** exp_val)
                if abs(exp_scale - 1.0) > 1e-5:
                    lin_scaled[:, :, :3] *= exp_scale
                lin_scaled[:, :, 3] = 1.0
                eff_mask = out_mask if (out_mask & (SENSOR_OUT_RGB | SENSOR_OUT_RGBA)) else (
                    SENSOR_OUT_RGBA if want_rgba else SENSOR_OUT_RGB
                )
                buf, out_pf, out_bits = _convert_rgba_to_pixel_format(
                    rgba_u8, int(spec.pixel_format), eff_mask, lin_rgba=lin_scaled
                )
                res.rgb_data = buf
                res.pixel_format = out_pf
                res.output_mask |= out_bits

        elif spec.kind == SENSOR_GPU_RAYS:
            self._execute_gpu_rays(scene, spec, trig.world_pose, out_mask, res)

        elif spec.kind == SENSOR_THERMAL_CAMERA:
            self._refresh_world_sensor_metadata()
            world = self.namespaces.get("world")
            amb = float(spec.ambient_temp) if spec.ambient_temp > 0.0 else 295.0
            amb_range = max(0.0, float(_prop_float(sprops, "thermal_ambient_range", 0.0) or 0.0))

            # Check whether any world node uses a heat-signature texture map
            temp_map_overrides: dict[int, bpy.types.Material] = {}
            if world is not None:
                for nid, rec in world.nodes.items():
                    if not rec.mesh_objs:
                        continue
                    _ht, _tk, turi, tmin, tmax, aroots = self._effective_node_temperature(world, nid)
                    if turi:
                        eff_min = tmin if (tmin > 0.0 or tmax > 0.0) else (
                            float(spec.thermal_min_temp) if spec.thermal_min_temp > 0.0 else amb
                        )
                        eff_max = tmax if tmax > eff_min else (
                            float(spec.thermal_max_temp) if spec.thermal_max_temp > eff_min else (eff_min + 50.0)
                        )
                        tmat = self._get_thermal_map_material(turi, eff_min, eff_max, aroots)
                        if tmat is not None:
                            temp_map_overrides[nid] = tmat

            with self._configure_sensor_camera_for_trigger(scene, srec, w, h, rw, rh, sprops):
                scene.camera = srec.cam_obj
                r.engine = "BLENDER_EEVEE"
                r.resolution_x = rw
                r.resolution_y = rh
                r.resolution_percentage = 100
                r.use_compositing = False
                r.film_transparent = True
                r.filter_size = 0.01
                scene.eevee.taa_render_samples = 1
                r.use_file_extension = False
                r.filepath = self._exr_path
                r.image_settings.file_format = "OPEN_EXR"
                r.image_settings.color_mode = "RGBA"
                r.image_settings.color_depth = "32"
                r.image_settings.exr_codec = "NONE"

                saved_slots: list[tuple[bpy.types.MaterialSlot, str, Optional[bpy.types.Material]]] = []
                if temp_map_overrides and world is not None:
                    vl.material_override = None
                    for nid, rec in world.nodes.items():
                        omat = temp_map_overrides.get(nid, self._thermal_override_mat)
                        for mobj in rec.mesh_objs:
                            try:
                                for slot in mobj.material_slots:
                                    saved_slots.append((slot, slot.link, slot.material))
                                    slot.link = "OBJECT"
                                    slot.material = omat
                            except ReferenceError:
                                pass
                else:
                    vl.material_override = self._thermal_override_mat

                try:
                    with self._apply_visibility_mask(spec.visibility_mask, for_raycast=False, for_sensor=True):
                        with _suppress_stdout(not self.verbose):
                            bpy.ops.render.render(write_still=True)
                finally:
                    for slot, orig_link, orig_mat in saved_slots:
                        try:
                            slot.link = orig_link
                            slot.material = orig_mat
                        except ReferenceError:
                            pass

            rgba = self._read_exr_rgba()[::-1, :, :][:h, :w, :]
            # R=temp_kelvin (if G>0.5) or diffuse_luminance gray in [0..1] (if G<=0.5), A=hit alpha
            hit = rgba[:, :, 3] > 0.5
            is_heat = hit & (rgba[:, :, 1] > 0.5)
            is_amb_obj = hit & (~is_heat)
            temp_k = np.full((h, w), amb, dtype=np.float32)
            if amb_range > 1e-6:
                gray = np.clip(rgba[:, :, 0], 0.0, 1.0)
                amb_varied = amb - (amb_range * 0.5) + (gray * amb_range)
                temp_k = np.where(is_amb_obj, amb_varied, temp_k)
            temp_k = np.where(is_heat, rgba[:, :, 0], temp_k)
            if spec.thermal_min_temp > 0.0:
                temp_k = np.maximum(temp_k, float(spec.thermal_min_temp))
            if spec.thermal_max_temp > spec.thermal_min_temp and spec.thermal_max_temp > 0.0:
                temp_k = np.minimum(temp_k, float(spec.thermal_max_temp))

            is_l8 = int(spec.pixel_format) == PF_L8
            if is_l8:
                res_step = float(spec.thermal_resolution) if spec.thermal_resolution > 0.0 else 3.0
                max_q = 255.0
                out_pf = PF_L8
            else:
                res_step = float(spec.thermal_resolution) if spec.thermal_resolution > 0.0 else 0.01
                max_q = 65535.0
                out_pf = PF_L16
            therm_u16 = np.clip(np.rint(temp_k / res_step), 0.0, max_q).astype("<u2")
            res.width = w
            res.height = h
            res.pixel_format = out_pf
            res.thermal_data = np.ascontiguousarray(therm_u16.ravel(), dtype="<u2")
            res.output_mask = SENSOR_OUT_THERMAL

        elif spec.kind == SENSOR_SEGMENTATION_CAMERA:
            self._refresh_world_sensor_metadata()
            bg_label = int(_prop_int(sprops, "seg_background_label", 0) or 0) & 0xFF
            bg_color = _prop_vec4(sprops, "seg_background_color", (0.0, 0.0, 0.0, 1.0))
            colored_map = bool(_prop_bool(sprops, "seg_colored_map", False))

            with self._configure_sensor_camera_for_trigger(scene, srec, w, h, rw, rh, sprops):
                scene.camera = srec.cam_obj
                r.engine = "BLENDER_EEVEE"
                r.resolution_x = rw
                r.resolution_y = rh
                r.resolution_percentage = 100
                r.use_compositing = False
                r.film_transparent = True
                r.filter_size = 0.01
                scene.eevee.taa_render_samples = 1
                vl.material_override = self._seg_override_mat
                r.use_file_extension = False
                r.filepath = self._exr_path
                r.image_settings.file_format = "OPEN_EXR"
                r.image_settings.color_mode = "RGBA"
                r.image_settings.color_depth = "32"
                r.image_settings.exr_codec = "NONE"

                with self._apply_visibility_mask(spec.visibility_mask, for_raycast=False, for_sensor=True):
                    with _suppress_stdout(not self.verbose):
                        bpy.ops.render.render(write_still=True)

            rgba = self._read_exr_rgba()[::-1, :, :][:h, :w, :]
            hit = rgba[:, :, 3] > 0.5
            raw_labels = (np.where(hit, np.rint(np.maximum(0.0, rgba[:, :, 0])), 0.0).astype("<u4")) & np.uint32(0xFF)
            raw_insts = (np.where(hit, np.rint(np.maximum(0.0, rgba[:, :, 1])), 0.0).astype("<u4")) & np.uint32(0xFFFF)
            is_fg = hit & (raw_labels > 0)

            if spec.segmentation_type == 1:  # ST_PANOPTIC
                bg_val = np.uint32((bg_label & 0xFF) << 16)
                fg_val = ((raw_labels & np.uint32(0xFF)) << np.uint32(16)) | np.maximum(raw_insts, np.uint32(1))
                sem_ids = np.where(is_fg, fg_val, bg_val).astype("<u4")
            else:  # ST_SEMANTIC
                bg_val = np.uint32(bg_label & 0xFF)
                sem_ids = np.where(is_fg, raw_labels, bg_val).astype("<u4")

            res.width = w
            res.height = h
            res.pixel_format = PF_R8G8B8
            res.semantic_id_data = np.ascontiguousarray(sem_ids.ravel(), dtype="<u4")
            res.output_mask |= SENSOR_OUT_SEMANTIC_ID

            if (out_mask & SENSOR_OUT_RGB) or colored_map:
                bg_r = int(round(max(0.0, min(1.0, float(bg_color[0]))) * 255.0))
                bg_g = int(round(max(0.0, min(1.0, float(bg_color[1]))) * 255.0))
                bg_b = int(round(max(0.0, min(1.0, float(bg_color[2]))) * 255.0))
                rgb_map = np.empty((h, w, 3), dtype=np.uint8)
                rgb_map[:, :, 0] = bg_r
                rgb_map[:, :, 1] = bg_g
                rgb_map[:, :, 2] = bg_b
                if np.any(is_fg):
                    unique_ids = np.unique(sem_ids[is_fg])
                    for uid_val in unique_ids:
                        c = _color_from_label(int(uid_val))
                        rgb_map[is_fg & (sem_ids == uid_val)] = c
                res.rgb_data = rgb_map.tobytes()
                res.output_mask |= SENSOR_OUT_RGB

        elif spec.kind == SENSOR_BOUNDING_BOX_CAMERA:
            self._execute_bounding_box_camera(scene, srec, w, h, rw, rh, sprops, res)

        elif spec.kind == SENSOR_WIDE_ANGLE_CAMERA:
            self._execute_wide_angle_camera(scene, srec, w, h, sprops, out_mask, res)

        res.render_ms = float((time.perf_counter() - t0) * 1000.0)
        return res

    def _execute_gpu_rays(
        self,
        scene: bpy.types.Scene,
        spec: SensorUpsert,
        world_pose: Pose3d,
        out_mask: int,
        res: SensorResultItem,
    ) -> None:
        """Execute GpuRays (uniform spherical AND explicit rolling-shutter RayTable) via Blender BVH."""
        r_min = float(spec.range_min) if spec.range_min > 0.0 else max(1e-3, float(spec.near_clip))
        r_max = float(spec.range_max) if spec.range_max > r_min else max(r_min + 0.1, float(spec.far_clip))

        sensor_orig = Vector((world_pose.px, world_pose.py, world_pose.pz))
        sensor_rot = _pose_to_quat(world_pose)
        rot_m = sensor_rot.to_matrix()

        want_int = (out_mask == 0) or bool(out_mask & SENSOR_OUT_INTENSITY)
        want_ret = bool(out_mask & SENSOR_OUT_RETURN_INDEX)
        want_sem = bool(out_mask & SENSOR_OUT_SEMANTIC_ID)

        if want_sem:
            self._refresh_world_sensor_metadata()

        if spec.has_ray_table and spec.ray_table.ray_count > 0:
            rt = spec.ray_table
            n_rays = int(rt.ray_count)
            res.width = n_rays
            res.height = 1
            dirs_local = rt.ray_dirs[: n_rays * 3].reshape((n_rays, 3))
            has_origs = rt.ray_origins.size >= n_rays * 3
            origs_local = rt.ray_origins[: n_rays * 3].reshape((n_rays, 3)) if has_origs else None
            has_times = rt.ray_time_offsets_ns.size >= n_rays
            time_offs = rt.ray_time_offsets_ns[:n_rays] if has_times else None
        else:
            hc = max(1, int(spec.h_count if spec.h_count > 0 else spec.width))
            vc = max(1, int(spec.v_count if spec.v_count > 0 else spec.height))
            n_rays = hc * vc
            res.width = hc
            res.height = vc
            h_angles = (
                np.linspace(spec.h_angle_min, spec.h_angle_max, hc, dtype=np.float64)
                if hc > 1
                else np.array([0.5 * (spec.h_angle_min + spec.h_angle_max)], dtype=np.float64)
            )
            v_angles = (
                np.linspace(spec.v_angle_min, spec.v_angle_max, vc, dtype=np.float64)
                if vc > 1
                else np.array([0.5 * (spec.v_angle_min + spec.v_angle_max)], dtype=np.float64)
            )
            az = np.tile(h_angles, vc)
            inc = np.repeat(v_angles, hc)
            cos_inc = np.cos(inc)
            dirs_local = np.stack(
                [cos_inc * np.cos(az), cos_inc * np.sin(az), np.sin(inc)], axis=1
            ).astype(np.float32)
            has_origs = False
            origs_local = None
            has_times = False
            time_offs = None

        # Transform all local ray directions to world space in one vectorized numpy matmul
        rot_np = np.array(
            [
                [rot_m[0][0], rot_m[0][1], rot_m[0][2]],
                [rot_m[1][0], rot_m[1][1], rot_m[1][2]],
                [rot_m[2][0], rot_m[2][1], rot_m[2][2]],
            ],
            dtype=np.float32,
        )
        dirs_world = dirs_local @ rot_np.T
        norms = np.linalg.norm(dirs_world, axis=1, keepdims=True)
        dirs_world /= np.maximum(norms, 1e-8)

        if has_origs and origs_local is not None:
            origs_world = origs_local @ rot_np.T + np.array(
                [sensor_orig.x, sensor_orig.y, sensor_orig.z], dtype=np.float32
            )
        else:
            origs_world = None

        ranges = np.full(n_rays, np.inf, dtype="<f4")
        intensities = np.zeros(n_rays, dtype="<f4") if want_int else None
        returns = bytearray(n_rays) if want_ret else None
        semantics = np.zeros(n_rays, dtype="<u4") if want_sem else None

        max_dist = r_max * 1.001 + 0.01
        ray_cast = scene.ray_cast
        retro_cache: dict[tuple[str, int], float] = {}

        with self._apply_visibility_mask(spec.visibility_mask, for_raycast=True, for_sensor=True):
            bpy.context.view_layer.update()
            dg = bpy.context.evaluated_depsgraph_get()
            ox, oy, oz = sensor_orig.x, sensor_orig.y, sensor_orig.z
            d_list = dirs_world.tolist()
            o_list = origs_world.tolist() if origs_world is not None else None

            for idx in range(n_rays):
                o = o_list[idx] if o_list is not None else (ox, oy, oz)
                d = d_list[idx]
                hit, loc, _norm, _pidx, obj, _mat = ray_cast(dg, o, d, distance=max_dist)
                if not hit or obj is None:
                    continue
                dx = loc.x - o[0]
                dy = loc.y - o[1]
                dz = loc.z - o[2]
                dist = math.sqrt(dx * dx + dy * dy + dz * dz)

                # Rolling-shutter first-order linear velocity compensation if time offsets provided
                info = self._obj_to_node.get(obj.name)
                if has_times and time_offs is not None and info is not None:
                    dt_s = float(time_offs[idx]) * 1e-9
                    if abs(dt_s) > 1e-9:
                        ns = self.namespaces.get(info[0])
                        nrec = ns.nodes.get(info[1]) if ns else None
                        if nrec is not None:
                            lv = nrec.linear_velocity
                            if lv[0] != 0.0 or lv[1] != 0.0 or lv[2] != 0.0:
                                dist += (lv[0] * d[0] + lv[1] * d[1] + lv[2] * d[2]) * dt_s

                if dist > r_max:
                    continue
                if dist < r_min:
                    ranges[idx] = -np.inf
                    continue

                ranges[idx] = dist
                if intensities is not None:
                    if info is not None:
                        retro = retro_cache.get(info)
                        if retro is None:
                            ns_hit = self.namespaces.get(info[0])
                            has_r, val_r = (
                                self._effective_node_laser_retro(ns_hit, info[1])
                                if ns_hit is not None
                                else (False, 0.0)
                            )
                            retro = val_r if has_r else 0.0
                            retro_cache[info] = retro
                        intensities[idx] = retro
                    else:
                        intensities[idx] = 0.0
                if returns is not None:
                    returns[idx] = 1
                if semantics is not None:
                    semantics[idx] = int(round(max(0.0, float(obj.color[2]))))

        res.depth_data = ranges
        res.output_mask |= SENSOR_OUT_DEPTH
        if intensities is not None:
            res.intensity_data = intensities
            res.output_mask |= SENSOR_OUT_INTENSITY
        if returns is not None:
            res.return_index_data = bytes(returns)
            res.output_mask |= SENSOR_OUT_RETURN_INDEX
        if semantics is not None:
            res.semantic_id_data = semantics
            res.output_mask |= SENSOR_OUT_SEMANTIC_ID
