"""Wire Protocol v2 (GZR2) binary codec matching gz/rendering/remote/RemoteProtocol.hh."""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

PROTOCOL_MAGIC_V2 = 0x475A5232  # "GZR2"
PROTOCOL_VERSION_V2 = 2
MSG_HEADER_BYTES = 16

# MsgType
MSG_HANDSHAKE_REQUEST = 1
MSG_HANDSHAKE_REPLY = 2
MSG_ASSET_BLOB_REQUEST = 3
MSG_ASSET_BLOB_REPLY = 4
MSG_SCENE_DELTA_BATCH = 5
MSG_SNAPSHOT_REQUEST = 6
MSG_SNAPSHOT_CHUNK = 7
MSG_SCENE_META_REQUEST = 8
MSG_SCENE_META_REPLY = 9
MSG_RAY_PICK_REQUEST = 10
MSG_RAY_PICK_REPLY = 11
MSG_SENSOR_BATCH_TRIGGER = 12
MSG_SENSOR_BATCH_RESULT = 13
MSG_VIEWPORT_CONFIG = 14
MSG_VIEWPORT_CONFIG_REPLY = 15
MSG_VIEWPORT_FRAME_NOTIFY = 16
MSG_CLIENT_DISCONNECT = 17
MSG_RENDERER_SETTINGS_REQUEST = 18
MSG_RENDERER_SETTINGS_REPLY = 19

# QualityTier
TIER_LOW = 0
TIER_MEDIUM = 1
TIER_HIGH = 2
TIER_ULTRA = 3

# RendererFeatureFlags
FEATURE_IBL = 1 << 0
FEATURE_SSAO = 1 << 1
FEATURE_BLOOM = 1 << 2
FEATURE_AGX = 1 << 3
FEATURE_SHADOWS = 1 << 4
FEATURE_MSAA = 1 << 5
FEATURE_GI = 1 << 6
FEATURE_EXPOSURE = 1 << 7
FEATURE_IBL_INTENSITY = 1 << 8
FEATURE_QUALITY_TIERS = 1 << 9

# RendererSettingsOp
SETTINGS_OP_GET = 0
SETTINGS_OP_SET_TIER = 1
SETTINGS_OP_SET_FEATURES = 2
SETTINGS_OP_RESET_DEFAULTS = 3

# ClientRole
ROLE_AUTHORITATIVE = 0
ROLE_OVERLAY_CLIENT = 1
ROLE_STANDALONE = 2

# FrameTransportFlags
TRANSPORT_SHM = 1 << 0
TRANSPORT_VIDEO = 1 << 1
TRANSPORT_GPU_ZEROCOPY = 1 << 2

# CapabilitiesFlags
CAP_RAY_TRACING = 1 << 0
CAP_RAY_TABLE = 1 << 1
CAP_MULTI_RETURN = 1 << 2
CAP_MATERIALX = 1 << 3
CAP_USD = 1 << 4
CAP_AREA_LIGHTS = 1 << 5
CAP_HDRI_SKY = 1 << 6
CAP_VIDEO_STREAM = 1 << 7
CAP_SEGMENTATION = 1 << 8
CAP_THERMAL = 1 << 9
CAP_BOUNDING_BOX = 1 << 10
CAP_WIDE_ANGLE = 1 << 11

# AssetKind
ASSET_UNKNOWN = 0
ASSET_MESH_GLTF = 1
ASSET_MESH_USD = 2
ASSET_MESH_COLLADA = 3
ASSET_MESH_OBJ = 4
ASSET_MESH_STL = 5
ASSET_TEXTURE_2D = 6
ASSET_ENVIRONMENT_HDR = 7
ASSET_MATERIALX = 8
ASSET_IES_PROFILE = 9

# PropertyValueType
PROP_BOOL = 0
PROP_INT64 = 1
PROP_FLOAT32 = 2
PROP_FLOAT64 = 3
PROP_VEC2F = 4
PROP_VEC3F = 5
PROP_VEC4F = 6
PROP_STRING = 7
PROP_BYTES = 8

# GeometryKind
GEOM_NONE = 0
GEOM_BOX = 1
GEOM_SPHERE = 2
GEOM_CYLINDER = 3
GEOM_CAPSULE = 4
GEOM_CONE = 5
GEOM_PLANE = 6
GEOM_MESH_URI = 7
GEOM_MESH_INLINE = 8
GEOM_HEIGHTMAP = 9
GEOM_TEXT = 10

# DynamicPrimType
DYN_POINTS = 0
DYN_LINES = 1
DYN_LINE_STRIP = 2
DYN_TRIANGLES = 3
DYN_TRIANGLE_STRIP = 4
DYN_TRIANGLE_FAN = 5

# AlphaMode
ALPHA_OPAQUE = 0
ALPHA_MASK = 1
ALPHA_BLEND = 2

# LightKind
LIGHT_DIRECTIONAL = 0
LIGHT_POINT = 1
LIGHT_SPOT = 2
LIGHT_RECT_AREA = 3
LIGHT_DISK_AREA = 4
LIGHT_SPHERE_AREA = 5

# SensorKind
SENSOR_CAMERA = 0
SENSOR_DEPTH_CAMERA = 1
SENSOR_RGBD_CAMERA = 2
SENSOR_GPU_RAYS = 3
SENSOR_THERMAL_CAMERA = 4
SENSOR_SEGMENTATION_CAMERA = 5
SENSOR_WIDE_ANGLE_CAMERA = 6
SENSOR_BOUNDING_BOX_CAMERA = 7

# SensorOutputMask
SENSOR_OUT_RGB = 1 << 0
SENSOR_OUT_DEPTH = 1 << 1
SENSOR_OUT_INTENSITY = 1 << 2
SENSOR_OUT_RETURN_INDEX = 1 << 3
SENSOR_OUT_SEMANTIC_ID = 1 << 4
SENSOR_OUT_THERMAL = 1 << 5
SENSOR_OUT_RGBA = 1 << 6
SENSOR_OUT_BOUNDING_BOXES = 1 << 7

# Wire BoundingBoxKind (matches RemoteProtocol.hh props::kBboxType)
BBOX_VISIBLE_2D = 0
BBOX_FULL_2D = 1
BBOX_BOX_3D = 2

# WideAngleCamera lens projection enums (matches gz/rendering/CameraLens.hh)
LENS_GNOMONIC = 0
LENS_STEREOGRAPHIC = 1
LENS_EQUIDISTANT = 2
LENS_EQUISOLID_ANGLE = 3
LENS_ORTHOGRAPHIC = 4
LENS_CUSTOM = 5

LENS_FUN_IDENTITY = 0
LENS_FUN_SIN = 1
LENS_FUN_TAN = 2

# VisualFlagBits
VFLAG_VISIBILITY_MASK = 1 << 0
VFLAG_DEPTH_CHECK = 1 << 1
VFLAG_WIREFRAME = 1 << 2
VFLAG_TRANSPARENCY = 1 << 3
VFLAG_VISIBLE = 1 << 4
VFLAG_CAST_SHADOWS = 1 << 5
VFLAG_MATERIAL = 1 << 6

# gz::rendering::PixelFormat enum values
PF_UNKNOWN = 0
PF_L8 = 1
PF_R8G8B8 = 2
PF_B8G8R8 = 3
PF_BAYER_RGGB8 = 4
PF_BAYER_BGGR8 = 5
PF_BAYER_GBRG8 = 6
PF_BAYER_GRBG8 = 7
PF_FLOAT32_R = 8
PF_FLOAT32_RGBA = 9
PF_FLOAT32_RGB = 10
PF_L16 = 11
PF_R8G8B8A8 = 12

# ShmPixelFormat
SHM_PF_RGBA8_SRGB = 0
SHM_PF_BGRA8_SRGB = 1
SHM_PF_NV12 = 2


# ============================================================================
# Data Classes
# ============================================================================

@dataclass(slots=True)
class Pose3d:
    px: float = 0.0
    py: float = 0.0
    pz: float = 0.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0


@dataclass(slots=True)
class PropertyKV:
    key: str = ""
    type: int = PROP_FLOAT32
    bool_val: bool = False
    int_val: int = 0
    double_val: float = 0.0
    vec_val: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    str_val: str = ""
    bytes_val: bytes = b""


@dataclass(slots=True)
class AssetRef:
    asset_id: int = 0
    kind: int = ASSET_UNKNOWN
    uri: str = ""
    sha256: bytes = b"\x00" * 32
    submesh_name: str = ""
    center_submesh: bool = False

    def empty(self) -> bool:
        return self.asset_id == 0 and not self.uri


@dataclass(slots=True)
class HandshakeRequest:
    protocol_version: int = PROTOCOL_VERSION_V2
    role: int = ROLE_STANDALONE
    requested_capabilities: int = 0
    supported_transports: int = TRANSPORT_SHM
    client_name: str = ""
    asset_root_uris: list[str] = field(default_factory=list)


@dataclass(slots=True)
class HandshakeReply:
    protocol_version: int = PROTOCOL_VERSION_V2
    accepted: int = 1
    authoritative_present: int = 0
    client_id: int = 0
    world_epoch: int = 0
    capabilities_mask: int = 0
    supported_transports: int = TRANSPORT_SHM
    gpu_uuid: bytes = b"\x00" * 16
    backend_name: str = ""
    error_message: str = ""


@dataclass(slots=True)
class AssetBlobRequest:
    asset_id: int = 0
    uri: str = ""


@dataclass(slots=True)
class AssetBlobReply:
    asset_id: int = 0
    found: int = 0
    kind: int = ASSET_UNKNOWN
    extension: str = ""
    data: bytes = b""


@dataclass(slots=True)
class SceneConfigDelta:
    has_ambient: bool = False
    ambient: tuple[float, float, float, float] = (0.4, 0.4, 0.4, 1.0)
    has_background: bool = False
    background: tuple[float, float, float, float] = (0.2, 0.2, 0.2, 1.0)
    has_sky: bool = False
    sky_enabled: int = 0
    properties: list[PropertyKV] = field(default_factory=list)


@dataclass(slots=True)
class MaterialUpsert:
    material_id: int = 0
    name: str = ""
    ambient: tuple[float, float, float, float] = (0.4, 0.4, 0.4, 1.0)
    diffuse: tuple[float, float, float, float] = (0.8, 0.8, 0.8, 1.0)
    specular: tuple[float, float, float, float] = (0.1, 0.1, 0.1, 1.0)
    emissive: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    shininess: float = 0.0
    transparency: float = 0.0
    metallic: float = 0.0
    roughness: float = 0.5
    alpha_cutoff: float = 0.5
    alpha_mode: int = ALPHA_OPAQUE
    lighting_enabled: bool = True
    depth_check_enabled: bool = True
    depth_write_enabled: bool = True
    double_sided: bool = False
    cast_shadows: bool = True
    receive_shadows: bool = True
    render_order: float = 0.0
    albedo_map: AssetRef = field(default_factory=AssetRef)
    normal_map: AssetRef = field(default_factory=AssetRef)
    roughness_map: AssetRef = field(default_factory=AssetRef)
    metalness_map: AssetRef = field(default_factory=AssetRef)
    emissive_map: AssetRef = field(default_factory=AssetRef)
    light_map: AssetRef = field(default_factory=AssetRef)
    properties: list[PropertyKV] = field(default_factory=list)


@dataclass(slots=True)
class InlineMeshData:
    mesh_id: int = 0
    positions: np.ndarray = field(default_factory=lambda: np.empty(0, dtype="<f4"))
    normals: np.ndarray = field(default_factory=lambda: np.empty(0, dtype="<f4"))
    uvs: np.ndarray = field(default_factory=lambda: np.empty(0, dtype="<f4"))
    indices: np.ndarray = field(default_factory=lambda: np.empty(0, dtype="<u4"))


@dataclass(slots=True)
class NodeUpsert:
    node_id: int = 0
    parent_id: int = 0
    entity_id: int = 0
    name: str = ""
    is_visual: bool = False
    local_pose: Pose3d = field(default_factory=Pose3d)
    local_scale: tuple[float, float, float] = (1.0, 1.0, 1.0)
    geom_kind: int = GEOM_NONE
    geom_params: tuple[float, float, float, float] = (1.0, 1.0, 1.0, 0.0)
    mesh_asset: AssetRef = field(default_factory=AssetRef)
    has_inline_mesh: bool = False
    inline_mesh: InlineMeshData = field(default_factory=InlineMeshData)
    material_id: int = 0
    visibility_flags: int = 0xFFFFFFFF
    visible: bool = True
    wireframe: bool = False
    cast_shadows: bool = True
    depth_check_enabled: bool = True
    transparency: float = 0.0
    label: int = 0
    has_temperature: bool = False
    temperature: float = 0.0
    text_value: str = ""
    properties: list[PropertyKV] = field(default_factory=list)


@dataclass(slots=True)
class TransformUpdate:
    node_id: int = 0
    parent_id: int = 0
    reparent: bool = False
    local_pose: Pose3d = field(default_factory=Pose3d)
    local_scale: tuple[float, float, float] = (1.0, 1.0, 1.0)
    linear_velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)
    angular_velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(slots=True)
class DynamicGeometryUpsert:
    geom_id: int = 0
    parent_visual_id: int = 0
    material_id: int = 0
    prim_type: int = DYN_LINES
    line_width: float = 1.0
    positions: np.ndarray = field(default_factory=lambda: np.empty(0, dtype="<f4"))
    colors: np.ndarray = field(default_factory=lambda: np.empty(0, dtype="<f4"))
    indices: np.ndarray = field(default_factory=lambda: np.empty(0, dtype="<u4"))


@dataclass(slots=True)
class VisualFlagsUpdate:
    visual_id: int = 0
    entity_id: int = 0
    mask_bits: int = 0
    visibility_mask: int = 0xFFFFFFFF
    depth_check_enabled: bool = True
    wireframe: bool = False
    visible: bool = True
    cast_shadows: bool = True
    transparency_override: float = 0.0
    material_id: int = 0


@dataclass(slots=True)
class LightUpsert:
    light_id: int = 0
    parent_id: int = 0
    name: str = ""
    kind: int = LIGHT_POINT
    local_pose: Pose3d = field(default_factory=Pose3d)
    direction: tuple[float, float, float] = (0.0, 0.0, -1.0)
    diffuse: tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0)
    specular: tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0)
    intensity: float = 1.0
    range: float = 20.0
    atten_constant: float = 1.0
    atten_linear: float = 0.0
    atten_quadratic: float = 0.0
    spot_inner_angle: float = 0.5
    spot_outer_angle: float = 0.8
    spot_falloff: float = 1.0
    cast_shadows: bool = False
    properties: list[PropertyKV] = field(default_factory=list)


@dataclass(slots=True)
class RayTableSpec:
    ray_count: int = 0
    max_returns: int = 1
    ray_dirs: np.ndarray = field(default_factory=lambda: np.empty(0, dtype="<f4"))
    ray_origins: np.ndarray = field(default_factory=lambda: np.empty(0, dtype="<f4"))
    ray_time_offsets_ns: np.ndarray = field(default_factory=lambda: np.empty(0, dtype="<i8"))


@dataclass(slots=True)
class SensorUpsert:
    sensor_id: int = 0
    parent_id: int = 0
    name: str = ""
    kind: int = SENSOR_CAMERA
    is_viewport: bool = False
    local_pose: Pose3d = field(default_factory=Pose3d)
    width: int = 640
    height: int = 480
    pixel_format: int = 0
    hfov: float = 1.0471975511965976
    near_clip: float = 0.05
    far_clip: float = 100.0
    depth_near: float = 0.0
    depth_far: float = 0.0
    visibility_mask: int = 0xFFFFFFFF
    output_mask: int = SENSOR_OUT_RGB
    h_angle_min: float = -3.141592653589793
    h_angle_max: float = 3.141592653589793
    v_angle_min: float = 0.0
    v_angle_max: float = 0.0
    h_count: int = 640
    v_count: int = 1
    range_min: float = 0.08
    range_max: float = 10.0
    has_ray_table: bool = False
    ray_table: RayTableSpec = field(default_factory=RayTableSpec)
    thermal_min_temp: float = 0.0
    thermal_max_temp: float = 0.0
    thermal_resolution: float = 0.01
    ambient_temp: float = 295.0
    segmentation_type: int = 0
    is_orthographic: bool = False
    properties: list[PropertyKV] = field(default_factory=list)


@dataclass(slots=True)
class SceneDeltaBatch:
    client_id: int = 0
    namespace_prefix: str = ""
    world_epoch: int = 0
    seq: int = 0
    sim_time: float = 0.0
    clear_namespace: bool = False
    has_scene_config: bool = False
    scene_config: SceneConfigDelta = field(default_factory=SceneConfigDelta)
    materials: list[MaterialUpsert] = field(default_factory=list)
    nodes: list[NodeUpsert] = field(default_factory=list)
    transforms: list[TransformUpdate] = field(default_factory=list)
    lights: list[LightUpsert] = field(default_factory=list)
    sensors: list[SensorUpsert] = field(default_factory=list)
    dynamic_geoms: list[DynamicGeometryUpsert] = field(default_factory=list)
    visual_flags: list[VisualFlagsUpdate] = field(default_factory=list)
    destroy_nodes: list[int] = field(default_factory=list)
    destroy_lights: list[int] = field(default_factory=list)
    destroy_sensors: list[int] = field(default_factory=list)
    destroy_materials: list[int] = field(default_factory=list)
    destroy_dynamic_geoms: list[int] = field(default_factory=list)


@dataclass(slots=True)
class SnapshotRequest:
    client_id: int = 0
    known_epoch: int = 0
    include_assets: bool = False


@dataclass(slots=True)
class SnapshotChunk:
    world_epoch: int = 0
    chunk_index: int = 0
    total_chunks: int = 1
    batch: SceneDeltaBatch = field(default_factory=SceneDeltaBatch)


@dataclass(slots=True)
class SceneMetaEntry:
    entity_id: int = 0
    visual_id: int = 0
    parent_id: int = 0
    name: str = ""
    world_pose: Pose3d = field(default_factory=Pose3d)
    aabb_min: tuple[float, float, float] = (0.0, 0.0, 0.0)
    aabb_max: tuple[float, float, float] = (0.0, 0.0, 0.0)
    is_visual: bool = True
    is_light: bool = False
    has_local_aabb: bool = False
    local_aabb_min: tuple[float, float, float] = (0.0, 0.0, 0.0)
    local_aabb_max: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(slots=True)
class SceneMetaRequest:
    client_id: int = 0
    known_epoch: int = 0
    since_seq: int = 0


@dataclass(slots=True)
class SceneMetaReply:
    world_epoch: int = 0
    latest_seq: int = 0
    authoritative_present: int = 0
    entries: list[SceneMetaEntry] = field(default_factory=list)


@dataclass(slots=True)
class RayPickRequest:
    client_id: int = 0
    camera_id: int = 0
    u: float = 0.5
    v: float = 0.5
    visibility_mask: int = 0xFFFFFFFF
    use_explicit_ray: bool = False
    ray_origin: tuple[float, float, float] = (0.0, 0.0, 0.0)
    ray_dir: tuple[float, float, float] = (1.0, 0.0, 0.0)


@dataclass(slots=True)
class RayPickReply:
    hit: int = 0
    entity_id: int = 0
    visual_id: int = 0
    hit_pos: tuple[float, float, float] = (0.0, 0.0, 0.0)
    hit_normal: tuple[float, float, float] = (0.0, 0.0, 1.0)
    distance: float = 0.0
    visual_name: str = ""


@dataclass(slots=True)
class SensorTriggerItem:
    sensor_id: int = 0
    world_pose: Pose3d = field(default_factory=Pose3d)
    output_mask: int = 0
    width: int = 0
    height: int = 0


@dataclass(slots=True)
class SensorBatchTrigger:
    client_id: int = 0
    world_epoch: int = 0
    batch_seq: int = 0
    sim_time: float = 0.0
    items: list[SensorTriggerItem] = field(default_factory=list)


# BufferKind (External Sensor Buffer Ring)
BUF_KIND_INLINE_CPU = 0
BUF_KIND_POSIX_SHM_RING = 1
BUF_KIND_IOSURFACE_RING = 2
BUF_KIND_DMA_BUF_RING = 3
BUF_KIND_CUDA_IPC_RING = 4


@dataclass(slots=True)
class ExternalBufferDescriptor:
    kind: int = BUF_KIND_INLINE_CPU
    pool_id: int = 0
    slot_index: int = 0
    generation: int = 0
    frame_seq: int = 0
    byte_offset: int = 0
    byte_length: int = 0
    width: int = 0
    height: int = 0
    stride_bytes: int = 0
    pixel_format: int = 0
    iosurface_id: int = 0
    dma_buf_fd: int = -1
    sync_timeline_val: int = 0
    pool_name: str = ""


@dataclass(slots=True)
class BoundingBoxResult:
    label: int = 0
    center: tuple[float, float, float] = (0.0, 0.0, 0.0)
    size: tuple[float, float, float] = (0.0, 0.0, 0.0)
    orientation: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)


@dataclass(slots=True)
class SensorResultItem:
    sensor_id: int = 0
    kind: int = SENSOR_CAMERA
    width: int = 0
    height: int = 0
    output_mask: int = 0
    pixel_format: int = 0
    render_ms: float = 0.0
    rgb_data: bytes = b""
    depth_data: Optional[np.ndarray] = None        # float32
    intensity_data: Optional[np.ndarray] = None    # float32
    return_index_data: bytes = b""                 # uint8
    semantic_id_data: Optional[np.ndarray] = None  # uint32
    thermal_data: Optional[np.ndarray] = None      # uint16
    rgb_buf: ExternalBufferDescriptor = field(default_factory=ExternalBufferDescriptor)
    depth_buf: ExternalBufferDescriptor = field(default_factory=ExternalBufferDescriptor)
    intensity_buf: ExternalBufferDescriptor = field(default_factory=ExternalBufferDescriptor)
    thermal_buf: ExternalBufferDescriptor = field(default_factory=ExternalBufferDescriptor)
    semantic_buf: ExternalBufferDescriptor = field(default_factory=ExternalBufferDescriptor)
    bounding_boxes: list[BoundingBoxResult] = field(default_factory=list)


@dataclass(slots=True)
class SensorBatchResult:
    world_epoch: int = 0
    batch_seq: int = 0
    sim_time: float = 0.0
    results: list[SensorResultItem] = field(default_factory=list)


@dataclass(slots=True)
class ViewportConfig:
    client_id: int = 0
    camera_id: int = 0
    width: int = 1280
    height: int = 720
    pixel_format: int = SHM_PF_RGBA8_SRGB
    requested_transport: int = TRANSPORT_SHM
    visibility_mask: int = 0xFFFFFFFF
    camera_pose: Pose3d = field(default_factory=Pose3d)
    hfov: float = 1.0471975511965976
    near_clip: float = 0.05
    far_clip: float = 1000.0
    is_orthographic: bool = False
    active: bool = True
    properties: list[PropertyKV] = field(default_factory=list)


@dataclass(slots=True)
class ViewportConfigReply:
    ok: int = 1
    camera_id: int = 0
    generation: int = 0
    width: int = 0
    height: int = 0
    pixel_format: int = 0
    active_transport: int = TRANSPORT_SHM
    shm_name: str = ""
    error_message: str = ""


@dataclass(slots=True)
class ClientDisconnect:
    client_id: int = 0
    namespace_prefix: str = ""


@dataclass(slots=True)
class RendererSettings:
    quality_tier: int = TIER_HIGH
    enabled_features: int = 0
    supported_features: int = 0
    exposure_ev: float = 9.7
    ibl_intensity: float = 1000.0
    backend_name: str = ""


@dataclass(slots=True)
class RendererSettingsRequest:
    op: int = SETTINGS_OP_GET
    quality_tier: int = TIER_HIGH
    feature_mask: int = 0
    feature_values: int = 0
    has_exposure_ev: int = 0
    exposure_ev: float = 0.0
    has_ibl_intensity: int = 0
    ibl_intensity: float = 0.0


@dataclass(slots=True)
class RendererSettingsReply:
    ok: int = 1
    error: str = ""
    current: RendererSettings = field(default_factory=RendererSettings)


# ============================================================================
# Binary Reader / Writer
# ============================================================================

_S_HDR = struct.Struct("<IHHII")
_S_U8 = struct.Struct("<B")
_S_U16 = struct.Struct("<H")
_S_U32 = struct.Struct("<I")
_S_U64 = struct.Struct("<Q")
_S_I64 = struct.Struct("<q")
_S_F32 = struct.Struct("<f")
_S_F64 = struct.Struct("<d")
_S_VEC3F = struct.Struct("<3f")
_S_VEC3D = struct.Struct("<3d")
_S_FLOAT4 = struct.Struct("<4f")
_S_POSE3D = struct.Struct("<7d")


class ByteReader:
    """Bounds-checked little-endian binary reader matching RemoteProtocol.hh."""

    __slots__ = ("_mv", "_pos", "_end")

    def __init__(self, data: bytes | memoryview) -> None:
        self._mv = memoryview(data)
        self._pos = 0
        self._end = len(self._mv)

    @property
    def remaining(self) -> int:
        return max(0, self._end - self._pos)

    def read_header(self, expected_type: int) -> bool:
        if self.remaining < MSG_HEADER_BYTES:
            return False
        magic, version, msg_type, _flags, payload_bytes = _S_HDR.unpack_from(self._mv, self._pos)
        self._pos += MSG_HEADER_BYTES
        if magic != PROTOCOL_MAGIC_V2 or version != PROTOCOL_VERSION_V2:
            return False
        if msg_type != expected_type or payload_bytes > self.remaining:
            return False
        self._end = self._pos + payload_bytes
        return True

    def _unpack(self, st: struct.Struct):
        sz = st.size
        if self._pos + sz > self._end:
            raise ValueError("EOF")
        res = st.unpack_from(self._mv, self._pos)
        self._pos += sz
        return res

    def u8(self) -> int:
        return self._unpack(_S_U8)[0]

    def b(self) -> bool:
        return self.u8() != 0

    def u16(self) -> int:
        return self._unpack(_S_U16)[0]

    def u32(self) -> int:
        return self._unpack(_S_U32)[0]

    def u64(self) -> int:
        return self._unpack(_S_U64)[0]

    def i64(self) -> int:
        return self._unpack(_S_I64)[0]

    def f32(self) -> float:
        return self._unpack(_S_F32)[0]

    def f64(self) -> float:
        return self._unpack(_S_F64)[0]

    def vec3f(self) -> tuple[float, float, float]:
        return self._unpack(_S_VEC3F)

    def vec3d(self) -> tuple[float, float, float]:
        return self._unpack(_S_VEC3D)

    def float4(self) -> tuple[float, float, float, float]:
        return self._unpack(_S_FLOAT4)

    def pose3d(self) -> Pose3d:
        px, py, pz, qx, qy, qz, qw = self._unpack(_S_POSE3D)
        return Pose3d(px, py, pz, qx, qy, qz, qw)

    def raw(self, n: int) -> bytes:
        if self._pos + n > self._end:
            raise ValueError("EOF")
        out = bytes(self._mv[self._pos : self._pos + n])
        self._pos += n
        return out

    def string(self) -> str:
        n = self.u32()
        if n > self.remaining:
            raise ValueError("EOF")
        out = bytes(self._mv[self._pos : self._pos + n]).decode("utf-8", errors="replace")
        self._pos += n
        return out

    def blob(self) -> bytes:
        n = self.u32()
        if n > self.remaining:
            raise ValueError("EOF")
        out = bytes(self._mv[self._pos : self._pos + n])
        self._pos += n
        return out

    def pod_array(self, dtype: str, itemsize: int) -> np.ndarray:
        n = self.u32()
        nbytes = n * itemsize
        if nbytes > self.remaining:
            raise ValueError("EOF")
        if n == 0:
            return np.empty(0, dtype=dtype)
        arr = np.frombuffer(self._mv[self._pos : self._pos + nbytes], dtype=dtype).copy()
        self._pos += nbytes
        return arr

    def u64_list(self) -> list[int]:
        arr = self.pod_array("<u8", 8)
        return [int(x) for x in arr]


class ByteWriter:
    """Little-endian binary writer matching RemoteProtocol.hh."""

    __slots__ = ("_buf",)

    def __init__(self, msg_type: int, flags: int = 0) -> None:
        self._buf = bytearray(MSG_HEADER_BYTES)
        _S_HDR.pack_into(self._buf, 0, PROTOCOL_MAGIC_V2, PROTOCOL_VERSION_V2, msg_type, flags, 0)

    def finish(self) -> bytes:
        payload_bytes = len(self._buf) - MSG_HEADER_BYTES
        _S_U32.pack_into(self._buf, 12, payload_bytes)
        return bytes(self._buf)

    def u8(self, v: int) -> None:
        self._buf.append(int(v) & 0xFF)

    def b(self, v: bool) -> None:
        self._buf.append(1 if v else 0)

    def u16(self, v: int) -> None:
        self._buf += _S_U16.pack(int(v) & 0xFFFF)

    def u32(self, v: int) -> None:
        self._buf += _S_U32.pack(int(v) & 0xFFFFFFFF)

    def u64(self, v: int) -> None:
        self._buf += _S_U64.pack(int(v) & 0xFFFFFFFFFFFFFFFF)

    def i64(self, v: int) -> None:
        self._buf += _S_I64.pack(int(v))

    def f32(self, v: float) -> None:
        self._buf += _S_F32.pack(float(v))

    def f64(self, v: float) -> None:
        self._buf += _S_F64.pack(float(v))

    def vec3f(self, v: tuple[float, float, float]) -> None:
        self._buf += _S_VEC3F.pack(float(v[0]), float(v[1]), float(v[2]))

    def vec3d(self, v: tuple[float, float, float]) -> None:
        self._buf += _S_VEC3D.pack(float(v[0]), float(v[1]), float(v[2]))

    def float4(self, v: tuple[float, float, float, float]) -> None:
        self._buf += _S_FLOAT4.pack(float(v[0]), float(v[1]), float(v[2]), float(v[3]))

    def pose3d(self, p: Pose3d) -> None:
        self._buf += _S_POSE3D.pack(
            float(p.px), float(p.py), float(p.pz),
            float(p.qx), float(p.qy), float(p.qz), float(p.qw),
        )

    def raw(self, data: bytes | bytearray | memoryview) -> None:
        if data:
            self._buf += data

    def string(self, s: str) -> None:
        enc = s.encode("utf-8") if s else b""
        self.u32(len(enc))
        if enc:
            self._buf += enc

    def blob(self, data: bytes | bytearray | memoryview) -> None:
        self.u32(len(data))
        if data:
            self._buf += data

    def pod_array(self, arr: Optional[np.ndarray], dtype: str) -> None:
        if arr is None or arr.size == 0:
            self.u32(0)
            return
        contig = np.ascontiguousarray(arr, dtype=dtype)
        self.u32(int(contig.size))
        self._buf += contig.tobytes()

    def u64_list(self, vals: list[int]) -> None:
        self.u32(len(vals))
        if vals:
            self._buf += np.asarray(vals, dtype="<u8").tobytes()


# ============================================================================
# Shared Helpers (PropertyKV, AssetRef, DeltaBatchBody)
# ============================================================================

def _read_prop(r: ByteReader) -> PropertyKV:
    kv = PropertyKV()
    kv.key = r.string()
    kv.type = r.u8()
    t = kv.type
    if t == PROP_BOOL:
        kv.bool_val = r.b()
    elif t == PROP_INT64:
        kv.int_val = r.i64()
    elif t == PROP_FLOAT32:
        kv.vec_val = (r.f32(), 0.0, 0.0, 0.0)
    elif t == PROP_FLOAT64:
        kv.double_val = r.f64()
    elif t == PROP_VEC2F:
        kv.vec_val = (r.f32(), r.f32(), 0.0, 0.0)
    elif t == PROP_VEC3F:
        kv.vec_val = (r.f32(), r.f32(), r.f32(), 0.0)
    elif t == PROP_VEC4F:
        kv.vec_val = r.float4()
    elif t == PROP_STRING:
        kv.str_val = r.string()
    elif t == PROP_BYTES:
        kv.bytes_val = r.blob()
    else:
        raise ValueError(f"Unknown PropertyValueType {t}")
    return kv


def _write_prop(w: ByteWriter, kv: PropertyKV) -> None:
    w.string(kv.key)
    w.u8(kv.type)
    t = kv.type
    if t == PROP_BOOL:
        w.b(kv.bool_val)
    elif t == PROP_INT64:
        w.i64(kv.int_val)
    elif t == PROP_FLOAT32:
        w.f32(kv.vec_val[0])
    elif t == PROP_FLOAT64:
        w.f64(kv.double_val)
    elif t == PROP_VEC2F:
        w.f32(kv.vec_val[0])
        w.f32(kv.vec_val[1])
    elif t == PROP_VEC3F:
        w.f32(kv.vec_val[0])
        w.f32(kv.vec_val[1])
        w.f32(kv.vec_val[2])
    elif t == PROP_VEC4F:
        w.float4(kv.vec_val)
    elif t == PROP_STRING:
        w.string(kv.str_val)
    elif t == PROP_BYTES:
        w.blob(kv.bytes_val)


def _read_props(r: ByteReader) -> list[PropertyKV]:
    n = r.u32()
    if n > 65536:
        raise ValueError("Too many props")
    return [_read_prop(r) for _ in range(n)]


def _write_props(w: ByteWriter, props: list[PropertyKV]) -> None:
    w.u32(len(props))
    for kv in props:
        _write_prop(w, kv)


def _read_asset_ref(r: ByteReader) -> AssetRef:
    return AssetRef(
        asset_id=r.u64(),
        kind=r.u8(),
        uri=r.string(),
        sha256=r.raw(32),
        submesh_name=r.string(),
        center_submesh=r.b(),
    )


def _write_asset_ref(w: ByteWriter, a: AssetRef) -> None:
    w.u64(a.asset_id)
    w.u8(a.kind)
    w.string(a.uri)
    sha = a.sha256 if len(a.sha256) == 32 else (a.sha256[:32].ljust(32, b"\x00"))
    w.raw(sha)
    w.string(a.submesh_name)
    w.b(a.center_submesh)


def _read_scene_config(r: ByteReader) -> SceneConfigDelta:
    return SceneConfigDelta(
        has_ambient=r.b(),
        ambient=r.float4(),
        has_background=r.b(),
        background=r.float4(),
        has_sky=r.b(),
        sky_enabled=r.u8(),
        properties=_read_props(r),
    )


def _write_scene_config(w: ByteWriter, c: SceneConfigDelta) -> None:
    w.b(c.has_ambient)
    w.float4(c.ambient)
    w.b(c.has_background)
    w.float4(c.background)
    w.b(c.has_sky)
    w.u8(c.sky_enabled)
    _write_props(w, c.properties)


def _read_material(r: ByteReader) -> MaterialUpsert:
    return MaterialUpsert(
        material_id=r.u64(),
        name=r.string(),
        ambient=r.float4(),
        diffuse=r.float4(),
        specular=r.float4(),
        emissive=r.float4(),
        shininess=r.f32(),
        transparency=r.f32(),
        metallic=r.f32(),
        roughness=r.f32(),
        alpha_cutoff=r.f32(),
        alpha_mode=r.u8(),
        lighting_enabled=r.b(),
        depth_check_enabled=r.b(),
        depth_write_enabled=r.b(),
        double_sided=r.b(),
        cast_shadows=r.b(),
        receive_shadows=r.b(),
        render_order=r.f32(),
        albedo_map=_read_asset_ref(r),
        normal_map=_read_asset_ref(r),
        roughness_map=_read_asset_ref(r),
        metalness_map=_read_asset_ref(r),
        emissive_map=_read_asset_ref(r),
        light_map=_read_asset_ref(r),
        properties=_read_props(r),
    )


def _write_material(w: ByteWriter, m: MaterialUpsert) -> None:
    w.u64(m.material_id)
    w.string(m.name)
    w.float4(m.ambient)
    w.float4(m.diffuse)
    w.float4(m.specular)
    w.float4(m.emissive)
    w.f32(m.shininess)
    w.f32(m.transparency)
    w.f32(m.metallic)
    w.f32(m.roughness)
    w.f32(m.alpha_cutoff)
    w.u8(m.alpha_mode)
    w.b(m.lighting_enabled)
    w.b(m.depth_check_enabled)
    w.b(m.depth_write_enabled)
    w.b(m.double_sided)
    w.b(m.cast_shadows)
    w.b(m.receive_shadows)
    w.f32(m.render_order)
    _write_asset_ref(w, m.albedo_map)
    _write_asset_ref(w, m.normal_map)
    _write_asset_ref(w, m.roughness_map)
    _write_asset_ref(w, m.metalness_map)
    _write_asset_ref(w, m.emissive_map)
    _write_asset_ref(w, m.light_map)
    _write_props(w, m.properties)


def _read_node(r: ByteReader) -> NodeUpsert:
    n = NodeUpsert()
    n.node_id = r.u64()
    n.parent_id = r.u64()
    n.entity_id = r.u64()
    n.name = r.string()
    n.is_visual = r.b()
    n.local_pose = r.pose3d()
    n.local_scale = r.vec3d()
    n.geom_kind = r.u8()
    n.geom_params = r.float4()
    n.mesh_asset = _read_asset_ref(r)
    n.has_inline_mesh = r.b()
    if n.has_inline_mesh:
        n.inline_mesh = InlineMeshData(
            mesh_id=r.u64(),
            positions=r.pod_array("<f4", 4),
            normals=r.pod_array("<f4", 4),
            uvs=r.pod_array("<f4", 4),
            indices=r.pod_array("<u4", 4),
        )
    n.material_id = r.u64()
    n.visibility_flags = r.u32()
    n.visible = r.b()
    n.wireframe = r.b()
    n.cast_shadows = r.b()
    n.depth_check_enabled = r.b()
    n.transparency = r.f32()
    n.label = r.u32()
    n.has_temperature = r.b()
    n.temperature = r.f32()
    n.text_value = r.string()
    n.properties = _read_props(r)
    return n


def _write_node(w: ByteWriter, n: NodeUpsert) -> None:
    w.u64(n.node_id)
    w.u64(n.parent_id)
    w.u64(n.entity_id)
    w.string(n.name)
    w.b(n.is_visual)
    w.pose3d(n.local_pose)
    w.vec3d(n.local_scale)
    w.u8(n.geom_kind)
    w.float4(n.geom_params)
    _write_asset_ref(w, n.mesh_asset)
    w.b(n.has_inline_mesh)
    if n.has_inline_mesh:
        w.u64(n.inline_mesh.mesh_id)
        w.pod_array(n.inline_mesh.positions, "<f4")
        w.pod_array(n.inline_mesh.normals, "<f4")
        w.pod_array(n.inline_mesh.uvs, "<f4")
        w.pod_array(n.inline_mesh.indices, "<u4")
    w.u64(n.material_id)
    w.u32(n.visibility_flags)
    w.b(n.visible)
    w.b(n.wireframe)
    w.b(n.cast_shadows)
    w.b(n.depth_check_enabled)
    w.f32(n.transparency)
    w.u32(n.label)
    w.b(n.has_temperature)
    w.f32(n.temperature)
    w.string(n.text_value)
    _write_props(w, n.properties)


def _read_transform(r: ByteReader) -> TransformUpdate:
    return TransformUpdate(
        node_id=r.u64(),
        parent_id=r.u64(),
        reparent=r.b(),
        local_pose=r.pose3d(),
        local_scale=r.vec3d(),
        linear_velocity=r.vec3f(),
        angular_velocity=r.vec3f(),
    )


def _write_transform(w: ByteWriter, t: TransformUpdate) -> None:
    w.u64(t.node_id)
    w.u64(t.parent_id)
    w.b(t.reparent)
    w.pose3d(t.local_pose)
    w.vec3d(t.local_scale)
    w.vec3f(t.linear_velocity)
    w.vec3f(t.angular_velocity)


def _read_dynamic_geom(r: ByteReader) -> DynamicGeometryUpsert:
    return DynamicGeometryUpsert(
        geom_id=r.u64(),
        parent_visual_id=r.u64(),
        material_id=r.u64(),
        prim_type=r.u8(),
        line_width=r.f32(),
        positions=r.pod_array("<f4", 4),
        colors=r.pod_array("<f4", 4),
        indices=r.pod_array("<u4", 4),
    )


def _write_dynamic_geom(w: ByteWriter, g: DynamicGeometryUpsert) -> None:
    w.u64(g.geom_id)
    w.u64(g.parent_visual_id)
    w.u64(g.material_id)
    w.u8(g.prim_type)
    w.f32(g.line_width)
    w.pod_array(g.positions, "<f4")
    w.pod_array(g.colors, "<f4")
    w.pod_array(g.indices, "<u4")


def _read_visual_flags(r: ByteReader) -> VisualFlagsUpdate:
    return VisualFlagsUpdate(
        visual_id=r.u64(),
        entity_id=r.u64(),
        mask_bits=r.u32(),
        visibility_mask=r.u32(),
        depth_check_enabled=r.b(),
        wireframe=r.b(),
        visible=r.b(),
        cast_shadows=r.b(),
        transparency_override=r.f32(),
        material_id=r.u64(),
    )


def _write_visual_flags(w: ByteWriter, f: VisualFlagsUpdate) -> None:
    w.u64(f.visual_id)
    w.u64(f.entity_id)
    w.u32(f.mask_bits)
    w.u32(f.visibility_mask)
    w.b(f.depth_check_enabled)
    w.b(f.wireframe)
    w.b(f.visible)
    w.b(f.cast_shadows)
    w.f32(f.transparency_override)
    w.u64(f.material_id)


def _read_light(r: ByteReader) -> LightUpsert:
    return LightUpsert(
        light_id=r.u64(),
        parent_id=r.u64(),
        name=r.string(),
        kind=r.u8(),
        local_pose=r.pose3d(),
        direction=r.vec3f(),
        diffuse=r.float4(),
        specular=r.float4(),
        intensity=r.f32(),
        range=r.f32(),
        atten_constant=r.f32(),
        atten_linear=r.f32(),
        atten_quadratic=r.f32(),
        spot_inner_angle=r.f32(),
        spot_outer_angle=r.f32(),
        spot_falloff=r.f32(),
        cast_shadows=r.b(),
        properties=_read_props(r),
    )


def _write_light(w: ByteWriter, l: LightUpsert) -> None:
    w.u64(l.light_id)
    w.u64(l.parent_id)
    w.string(l.name)
    w.u8(l.kind)
    w.pose3d(l.local_pose)
    w.vec3f(l.direction)
    w.float4(l.diffuse)
    w.float4(l.specular)
    w.f32(l.intensity)
    w.f32(l.range)
    w.f32(l.atten_constant)
    w.f32(l.atten_linear)
    w.f32(l.atten_quadratic)
    w.f32(l.spot_inner_angle)
    w.f32(l.spot_outer_angle)
    w.f32(l.spot_falloff)
    w.b(l.cast_shadows)
    _write_props(w, l.properties)


def _read_sensor(r: ByteReader) -> SensorUpsert:
    s = SensorUpsert()
    s.sensor_id = r.u64()
    s.parent_id = r.u64()
    s.name = r.string()
    s.kind = r.u8()
    s.is_viewport = r.b()
    s.local_pose = r.pose3d()
    s.width = r.u32()
    s.height = r.u32()
    s.pixel_format = r.u32()
    s.hfov = r.f64()
    s.near_clip = r.f64()
    s.far_clip = r.f64()
    s.depth_near = r.f64()
    s.depth_far = r.f64()
    s.visibility_mask = r.u32()
    s.output_mask = r.u32()
    s.h_angle_min = r.f64()
    s.h_angle_max = r.f64()
    s.v_angle_min = r.f64()
    s.v_angle_max = r.f64()
    s.h_count = r.u32()
    s.v_count = r.u32()
    s.range_min = r.f64()
    s.range_max = r.f64()
    s.has_ray_table = r.b()
    if s.has_ray_table:
        s.ray_table = RayTableSpec(
            ray_count=r.u32(),
            max_returns=r.u8(),
            ray_dirs=r.pod_array("<f4", 4),
            ray_origins=r.pod_array("<f4", 4),
            ray_time_offsets_ns=r.pod_array("<i8", 8),
        )
    s.thermal_min_temp = r.f32()
    s.thermal_max_temp = r.f32()
    s.thermal_resolution = r.f32()
    s.ambient_temp = r.f32()
    s.segmentation_type = r.u8()
    s.is_orthographic = r.b()
    s.properties = _read_props(r)
    return s


def _write_sensor(w: ByteWriter, s: SensorUpsert) -> None:
    w.u64(s.sensor_id)
    w.u64(s.parent_id)
    w.string(s.name)
    w.u8(s.kind)
    w.b(s.is_viewport)
    w.pose3d(s.local_pose)
    w.u32(s.width)
    w.u32(s.height)
    w.u32(s.pixel_format)
    w.f64(s.hfov)
    w.f64(s.near_clip)
    w.f64(s.far_clip)
    w.f64(s.depth_near)
    w.f64(s.depth_far)
    w.u32(s.visibility_mask)
    w.u32(s.output_mask)
    w.f64(s.h_angle_min)
    w.f64(s.h_angle_max)
    w.f64(s.v_angle_min)
    w.f64(s.v_angle_max)
    w.u32(s.h_count)
    w.u32(s.v_count)
    w.f64(s.range_min)
    w.f64(s.range_max)
    w.b(s.has_ray_table)
    if s.has_ray_table:
        w.u32(s.ray_table.ray_count)
        w.u8(s.ray_table.max_returns)
        w.pod_array(s.ray_table.ray_dirs, "<f4")
        w.pod_array(s.ray_table.ray_origins, "<f4")
        w.pod_array(s.ray_table.ray_time_offsets_ns, "<i8")
    w.f32(s.thermal_min_temp)
    w.f32(s.thermal_max_temp)
    w.f32(s.thermal_resolution)
    w.f32(s.ambient_temp)
    w.u8(s.segmentation_type)
    w.b(s.is_orthographic)
    _write_props(w, s.properties)


def _read_delta_batch_body(r: ByteReader) -> SceneDeltaBatch:
    b = SceneDeltaBatch()
    b.client_id = r.u64()
    b.namespace_prefix = r.string()
    b.world_epoch = r.u64()
    b.seq = r.u64()
    b.sim_time = r.f64()
    b.clear_namespace = r.b()
    b.has_scene_config = r.b()
    if b.has_scene_config:
        b.scene_config = _read_scene_config(r)

    n = r.u32()
    b.materials = [_read_material(r) for _ in range(n)]
    n = r.u32()
    b.nodes = [_read_node(r) for _ in range(n)]
    n = r.u32()
    b.transforms = [_read_transform(r) for _ in range(n)]
    n = r.u32()
    b.lights = [_read_light(r) for _ in range(n)]
    n = r.u32()
    b.sensors = [_read_sensor(r) for _ in range(n)]
    n = r.u32()
    b.dynamic_geoms = [_read_dynamic_geom(r) for _ in range(n)]
    n = r.u32()
    b.visual_flags = [_read_visual_flags(r) for _ in range(n)]

    b.destroy_nodes = r.u64_list()
    b.destroy_lights = r.u64_list()
    b.destroy_sensors = r.u64_list()
    b.destroy_materials = r.u64_list()
    b.destroy_dynamic_geoms = r.u64_list()
    return b


def _write_delta_batch_body(w: ByteWriter, b: SceneDeltaBatch) -> None:
    w.u64(b.client_id)
    w.string(b.namespace_prefix)
    w.u64(b.world_epoch)
    w.u64(b.seq)
    w.f64(b.sim_time)
    w.b(b.clear_namespace)
    w.b(b.has_scene_config)
    if b.has_scene_config:
        _write_scene_config(w, b.scene_config)

    w.u32(len(b.materials))
    for m in b.materials:
        _write_material(w, m)
    w.u32(len(b.nodes))
    for n in b.nodes:
        _write_node(w, n)
    w.u32(len(b.transforms))
    for t in b.transforms:
        _write_transform(w, t)
    w.u32(len(b.lights))
    for l in b.lights:
        _write_light(w, l)
    w.u32(len(b.sensors))
    for s in b.sensors:
        _write_sensor(w, s)
    w.u32(len(b.dynamic_geoms))
    for g in b.dynamic_geoms:
        _write_dynamic_geom(w, g)
    w.u32(len(b.visual_flags))
    for f in b.visual_flags:
        _write_visual_flags(w, f)

    w.u64_list(b.destroy_nodes)
    w.u64_list(b.destroy_lights)
    w.u64_list(b.destroy_sensors)
    w.u64_list(b.destroy_materials)
    w.u64_list(b.destroy_dynamic_geoms)


# ============================================================================
# Top-Level Decode / Encode Functions
# ============================================================================

def decode_handshake_request(data: bytes) -> Optional[HandshakeRequest]:
    try:
        r = ByteReader(data)
        if not r.read_header(MSG_HANDSHAKE_REQUEST):
            return None
        req = HandshakeRequest(
            protocol_version=r.u16(),
            role=r.u8(),
            requested_capabilities=r.u64(),
            supported_transports=r.u32(),
            client_name=r.string(),
        )
        n_roots = r.u32()
        req.asset_root_uris = [r.string() for _ in range(n_roots)]
        return req
    except Exception:
        return None


def encode_handshake_reply(rep: HandshakeReply) -> bytes:
    w = ByteWriter(MSG_HANDSHAKE_REPLY)
    w.u16(rep.protocol_version)
    w.u8(rep.accepted)
    w.u8(rep.authoritative_present)
    w.u64(rep.client_id)
    w.u64(rep.world_epoch)
    w.u64(rep.capabilities_mask)
    w.u32(rep.supported_transports)
    uuid = rep.gpu_uuid if len(rep.gpu_uuid) == 16 else rep.gpu_uuid[:16].ljust(16, b"\x00")
    w.raw(uuid)
    w.string(rep.backend_name)
    w.string(rep.error_message)
    return w.finish()


def decode_asset_blob_request(data: bytes) -> Optional[AssetBlobRequest]:
    try:
        r = ByteReader(data)
        if not r.read_header(MSG_ASSET_BLOB_REQUEST):
            return None
        return AssetBlobRequest(asset_id=r.u64(), uri=r.string())
    except Exception:
        return None


def encode_asset_blob_reply(rep: AssetBlobReply) -> bytes:
    w = ByteWriter(MSG_ASSET_BLOB_REPLY)
    w.u64(rep.asset_id)
    w.u8(rep.found)
    w.u8(rep.kind)
    w.string(rep.extension)
    w.blob(rep.data)
    return w.finish()


def decode_scene_delta_batch(data: bytes) -> Optional[SceneDeltaBatch]:
    try:
        r = ByteReader(data)
        if not r.read_header(MSG_SCENE_DELTA_BATCH):
            return None
        return _read_delta_batch_body(r)
    except Exception:
        return None


def decode_snapshot_request(data: bytes) -> Optional[SnapshotRequest]:
    try:
        r = ByteReader(data)
        if not r.read_header(MSG_SNAPSHOT_REQUEST):
            return None
        return SnapshotRequest(
            client_id=r.u64(),
            known_epoch=r.u64(),
            include_assets=r.b(),
        )
    except Exception:
        return None


def encode_snapshot_chunk(chunk: SnapshotChunk) -> bytes:
    w = ByteWriter(MSG_SNAPSHOT_CHUNK)
    w.u64(chunk.world_epoch)
    w.u32(chunk.chunk_index)
    w.u32(chunk.total_chunks)
    _write_delta_batch_body(w, chunk.batch)
    return w.finish()


def decode_scene_meta_request(data: bytes) -> Optional[SceneMetaRequest]:
    try:
        r = ByteReader(data)
        if not r.read_header(MSG_SCENE_META_REQUEST):
            return None
        return SceneMetaRequest(
            client_id=r.u64(),
            known_epoch=r.u64(),
            since_seq=r.u64(),
        )
    except Exception:
        return None


def encode_scene_meta_reply(rep: SceneMetaReply, include_local_aabb: bool = True) -> bytes:
    w = ByteWriter(MSG_SCENE_META_REPLY)
    w.u64(rep.world_epoch)
    w.u64(rep.latest_seq)
    w.u8(rep.authoritative_present)
    w.u32(len(rep.entries))
    for e in rep.entries:
        w.u64(e.entity_id)
        w.u64(e.visual_id)
        w.u64(e.parent_id)
        w.string(e.name)
        w.pose3d(e.world_pose)
        w.vec3d(e.aabb_min)
        w.vec3d(e.aabb_max)
        w.b(e.is_visual)
        w.b(e.is_light)
        if include_local_aabb:
            w.b(e.has_local_aabb)
            w.vec3d(e.local_aabb_min)
            w.vec3d(e.local_aabb_max)
    return w.finish()


def decode_ray_pick_request(data: bytes) -> Optional[RayPickRequest]:
    try:
        r = ByteReader(data)
        if not r.read_header(MSG_RAY_PICK_REQUEST):
            return None
        return RayPickRequest(
            client_id=r.u64(),
            camera_id=r.u64(),
            u=r.f32(),
            v=r.f32(),
            visibility_mask=r.u32(),
            use_explicit_ray=r.b(),
            ray_origin=r.vec3d(),
            ray_dir=r.vec3d(),
        )
    except Exception:
        return None


def encode_ray_pick_reply(rep: RayPickReply) -> bytes:
    w = ByteWriter(MSG_RAY_PICK_REPLY)
    w.u8(rep.hit)
    w.u64(rep.entity_id)
    w.u64(rep.visual_id)
    w.vec3d(rep.hit_pos)
    w.vec3d(rep.hit_normal)
    w.f64(rep.distance)
    w.string(rep.visual_name)
    return w.finish()


def decode_sensor_batch_trigger(data: bytes) -> Optional[SensorBatchTrigger]:
    try:
        r = ByteReader(data)
        if not r.read_header(MSG_SENSOR_BATCH_TRIGGER):
            return None
        trig = SensorBatchTrigger(
            client_id=r.u64(),
            world_epoch=r.u64(),
            batch_seq=r.u64(),
            sim_time=r.f64(),
        )
        n = r.u32()
        for _ in range(n):
            trig.items.append(
                SensorTriggerItem(
                    sensor_id=r.u64(),
                    world_pose=r.pose3d(),
                    output_mask=r.u32(),
                    width=r.u32(),
                    height=r.u32(),
                )
            )
        return trig
    except Exception:
        return None


def _write_ext_buf(w: ByteWriter, d: ExternalBufferDescriptor) -> None:
    w.u8(d.kind)
    if d.kind == BUF_KIND_INLINE_CPU:
        return
    w.u32(d.pool_id)
    w.u32(d.slot_index)
    w.u32(d.generation)
    w.u64(d.frame_seq)
    w.u64(d.byte_offset)
    w.u64(d.byte_length)
    w.u32(d.width)
    w.u32(d.height)
    w.u32(d.stride_bytes)
    w.u32(d.pixel_format)
    w.u32(d.iosurface_id)
    w.u32(int(d.dma_buf_fd) & 0xFFFFFFFF)
    w.u64(d.sync_timeline_val)
    w.string(d.pool_name)


def encode_sensor_batch_result(res: SensorBatchResult) -> bytes:
    w = ByteWriter(MSG_SENSOR_BATCH_RESULT)
    w.u64(res.world_epoch)
    w.u64(res.batch_seq)
    w.f64(res.sim_time)
    w.u32(len(res.results))
    for item in res.results:
        w.u64(item.sensor_id)
        w.u8(item.kind)
        w.u32(item.width)
        w.u32(item.height)
        w.u32(item.output_mask)
        w.u32(item.pixel_format)
        w.f32(item.render_ms)
        w.blob(item.rgb_data)
        w.pod_array(item.depth_data, "<f4")
        w.pod_array(item.intensity_data, "<f4")
        w.blob(item.return_index_data)
        w.pod_array(item.semantic_id_data, "<u4")
        w.pod_array(item.thermal_data, "<u2")
        _write_ext_buf(w, item.rgb_buf)
        _write_ext_buf(w, item.depth_buf)
        _write_ext_buf(w, item.intensity_buf)
        _write_ext_buf(w, item.thermal_buf)
        _write_ext_buf(w, item.semantic_buf)
        if (item.output_mask & SENSOR_OUT_BOUNDING_BOXES) != 0:
            bbs = item.bounding_boxes[:65536]
            w.u32(len(bbs))
            for bb in bbs:
                w.u32(int(bb.label) & 0xFFFFFFFF)
                w.f32(bb.center[0])
                w.f32(bb.center[1])
                w.f32(bb.center[2])
                w.f32(bb.size[0])
                w.f32(bb.size[1])
                w.f32(bb.size[2])
                w.f32(bb.orientation[0])
                w.f32(bb.orientation[1])
                w.f32(bb.orientation[2])
                w.f32(bb.orientation[3])
    return w.finish()


def decode_viewport_config(data: bytes) -> Optional[ViewportConfig]:
    try:
        r = ByteReader(data)
        if not r.read_header(MSG_VIEWPORT_CONFIG):
            return None
        return ViewportConfig(
            client_id=r.u64(),
            camera_id=r.u64(),
            width=r.u32(),
            height=r.u32(),
            pixel_format=r.u32(),
            requested_transport=r.u32(),
            visibility_mask=r.u32(),
            camera_pose=r.pose3d(),
            hfov=r.f64(),
            near_clip=r.f64(),
            far_clip=r.f64(),
            is_orthographic=r.b(),
            active=r.b(),
            properties=_read_props(r),
        )
    except Exception:
        return None


def encode_viewport_config_reply(rep: ViewportConfigReply) -> bytes:
    w = ByteWriter(MSG_VIEWPORT_CONFIG_REPLY)
    w.u8(rep.ok)
    w.u64(rep.camera_id)
    w.u32(rep.generation)
    w.u32(rep.width)
    w.u32(rep.height)
    w.u32(rep.pixel_format)
    w.u32(rep.active_transport)
    w.string(rep.shm_name)
    w.string(rep.error_message)
    return w.finish()


def decode_client_disconnect(data: bytes) -> Optional[ClientDisconnect]:
    try:
        r = ByteReader(data)
        if not r.read_header(MSG_CLIENT_DISCONNECT):
            return None
        return ClientDisconnect(client_id=r.u64(), namespace_prefix=r.string())
    except Exception:
        return None


def decode_renderer_settings_request(data: bytes) -> Optional[RendererSettingsRequest]:
    try:
        r = ByteReader(data)
        if not r.read_header(MSG_RENDERER_SETTINGS_REQUEST):
            return None
        return RendererSettingsRequest(
            op=r.u8(),
            quality_tier=r.u8(),
            feature_mask=r.u32(),
            feature_values=r.u32(),
            has_exposure_ev=r.u8(),
            exposure_ev=r.f32(),
            has_ibl_intensity=r.u8(),
            ibl_intensity=r.f32(),
        )
    except Exception:
        return None


def encode_renderer_settings_reply(rep: RendererSettingsReply) -> bytes:
    w = ByteWriter(MSG_RENDERER_SETTINGS_REPLY)
    w.u8(rep.ok)
    w.string(rep.error)
    c = rep.current
    w.u8(c.quality_tier)
    w.u32(c.enabled_features)
    w.u32(c.supported_features)
    w.f32(c.exposure_ev)
    w.f32(c.ibl_intensity)
    w.string(c.backend_name)
    return w.finish()
