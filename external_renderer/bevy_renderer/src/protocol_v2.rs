//! Wire Protocol v2 (`gz-rendering-remote`) little-endian binary codec.
//!
//! Matches `src/gz-rendering/remote/include/gz/rendering/remote/RemoteProtocol.hh`
//! byte-for-byte, including packet envelope headers, Zenoh key expressions,
//! `PropertyKV` typed extensions, `AssetRef`, `RayTableSpec`, and all 17 message types.

#![allow(dead_code)]

pub const PROTOCOL_MAGIC_V2: u32 = 0x475A_5232; // "GZR2"
pub const PROTOCOL_VERSION_V2: u16 = 2;
pub const MSG_HEADER_BYTES: usize = 16;

// gz::rendering::PixelFormat values (gz/rendering/PixelFormat.hh)
pub const PF_UNKNOWN: u32 = 0;
pub const PF_L8: u32 = 1;
pub const PF_R8G8B8: u32 = 2;
pub const PF_B8G8R8: u32 = 3;
pub const PF_FLOAT32_R: u32 = 8;
pub const PF_FLOAT32_RGBA: u32 = 9;
pub const PF_FLOAT32_RGB: u32 = 10;
pub const PF_L16: u32 = 11;
pub const PF_R8G8B8A8: u32 = 12;

// gz::rendering visibility flags (gz/rendering/RenderTypes.hh)
pub const GZ_VISIBILITY_ALL: u32 = 0x0FFF_FFFF;
pub const GZ_VISIBILITY_SELECTION: u32 = 0x1000_0000;
pub const GZ_VISIBILITY_GUI: u32 = 0x0000_0001;
pub const GZ_VISIBILITY_SELECTABLE: u32 = 0x0000_0002;

/// Zenoh key expressions matching `gz::rendering::remote::topics`.
pub mod topics {
    pub fn prefix(session: &str) -> String {
        let s = if session.is_empty() { "default" } else { session };
        format!("gz/render/v2/{s}")
    }

    pub fn handshake_query(session: &str) -> String {
        format!("{}/rpc/handshake", prefix(session))
    }
    pub fn snapshot_query(session: &str) -> String {
        format!("{}/rpc/snapshot", prefix(session))
    }
    pub fn scene_meta_query(session: &str) -> String {
        format!("{}/rpc/scene_meta", prefix(session))
    }
    pub fn ray_pick_query(session: &str) -> String {
        format!("{}/rpc/ray_pick", prefix(session))
    }
    pub fn sensor_batch_query(session: &str) -> String {
        format!("{}/rpc/sensor_batch", prefix(session))
    }
    pub fn asset_blob_query(session: &str) -> String {
        format!("{}/rpc/asset_blob", prefix(session))
    }
    pub fn viewport_config_query(session: &str) -> String {
        format!("{}/rpc/viewport_config", prefix(session))
    }
    pub fn renderer_settings_query(session: &str) -> String {
        format!("{}/rpc/renderer_settings", prefix(session))
    }

    pub fn scene_delta_pub(session: &str) -> String {
        format!("{}/pub/scene_delta", prefix(session))
    }
    pub fn client_disconnect_pub(session: &str) -> String {
        format!("{}/pub/client_disconnect", prefix(session))
    }
    pub fn viewport_notify_pub(session: &str, camera_id: u64) -> String {
        format!("{}/pub/viewport_notify/{camera_id}", prefix(session))
    }
    pub fn viewport_notify_wildcard(session: &str) -> String {
        format!("{}/pub/viewport_notify/*", prefix(session))
    }
}

/// Well-known `PropertyKV` keys matching `gz::rendering::remote::props`.
pub mod props {
    pub const MATERIALX_URI: &str = "materialx_uri";
    pub const USD_MATERIAL_PATH: &str = "usd_material_path";
    pub const CLEARCOAT: &str = "clearcoat";
    pub const CLEARCOAT_ROUGHNESS: &str = "clearcoat_roughness";
    pub const TRANSMISSION: &str = "transmission";
    pub const IOR: &str = "ior";
    pub const SUBSURFACE: &str = "subsurface";
    pub const ANISOTROPY: &str = "anisotropy";
    pub const SHEEN: &str = "sheen";
    pub const AO_MAP: &str = "ao_map";
    pub const HEIGHT_MAP: &str = "height_map";

    pub const AREA_WIDTH: &str = "area_width";
    pub const AREA_HEIGHT: &str = "area_height";
    pub const AREA_RADIUS: &str = "area_radius";
    pub const IES_PROFILE_URI: &str = "ies_profile_uri";
    pub const LUMINOUS_FLUX: &str = "luminous_flux";
    pub const SPREAD_ANGLE: &str = "spread_angle";
    pub const COLOR_TEMP_K: &str = "color_temp_k";

    pub const HDRI_URI: &str = "hdri_uri";
    pub const HDRI_INTENSITY: &str = "hdri_intensity";
    pub const NISHITA_SUN_ELEVATION: &str = "nishita_sun_elevation";
    pub const NISHITA_SUN_AZIMUTH: &str = "nishita_sun_azimuth";
    pub const NISHITA_TURBIDITY: &str = "nishita_turbidity";

    pub const EXPOSURE_EV: &str = "exposure_ev";
    pub const APERTURE_FSTOP: &str = "aperture_fstop";
    pub const FOCUS_DISTANCE: &str = "focus_distance";
    pub const TONEMAPPER: &str = "tonemapper";

    // Per-node sensor metadata extensions (NodeUpsert::properties)
    pub const LASER_RETRO: &str = "laser_retro";
    pub const TEMPERATURE_MAP_URI: &str = "temperature_map_uri";
    pub const TEMPERATURE_MIN: &str = "temperature_min";
    pub const TEMPERATURE_MAX: &str = "temperature_max";
    pub const TOP_LEVEL_NODE_ID: &str = "top_level_node_id";

    // Per-sensor configuration extensions (SensorUpsert::properties)
    pub const ANTI_ALIASING: &str = "anti_aliasing";
    pub const ASPECT_RATIO: &str = "aspect_ratio";
    pub const BACKGROUND_COLOR: &str = "background_color";
    pub const PROJECTION_MATRIX: &str = "projection_matrix";
    pub const THERMAL_AMBIENT_RANGE: &str = "thermal_ambient_range";
    pub const THERMAL_HEAT_SOURCE_RANGE: &str = "thermal_heat_source_range";
    pub const SEG_BACKGROUND_LABEL: &str = "seg_background_label";
    pub const SEG_BACKGROUND_COLOR: &str = "seg_background_color";
    pub const SEG_COLORED_MAP: &str = "seg_colored_map";
    pub const BBOX_TYPE: &str = "bbox_type";
    pub const LENS_TYPE: &str = "lens_type";
    pub const LENS_C1: &str = "lens_c1";
    pub const LENS_C2: &str = "lens_c2";
    pub const LENS_C3: &str = "lens_c3";
    pub const LENS_F: &str = "lens_f";
    pub const LENS_FUN: &str = "lens_fun";
    pub const LENS_CUTOFF_ANGLE: &str = "lens_cutoff_angle";
    pub const LENS_SCALE_TO_HFOV: &str = "lens_scale_to_hfov";
    pub const LENS_ENV_TEXTURE_SIZE: &str = "lens_env_texture_size";
}

#[repr(u16)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MsgType {
    HandshakeRequest = 1,
    HandshakeReply = 2,
    AssetBlobRequest = 3,
    AssetBlobReply = 4,
    SceneDeltaBatch = 5,
    SnapshotRequest = 6,
    SnapshotChunk = 7,
    SceneMetaRequest = 8,
    SceneMetaReply = 9,
    RayPickRequest = 10,
    RayPickReply = 11,
    SensorBatchTrigger = 12,
    SensorBatchResult = 13,
    ViewportConfig = 14,
    ViewportConfigReply = 15,
    ViewportFrameNotify = 16,
    ClientDisconnect = 17,
    RendererSettingsRequest = 18,
    RendererSettingsReply = 19,
}

// RendererSettingsOp values matching gz::rendering::remote::RendererSettingsOp
pub const RENDERER_OP_GET: u8 = 0;
pub const RENDERER_OP_SET_TIER: u8 = 1;
pub const RENDERER_OP_SET_FEATURES: u8 = 2;
pub const RENDERER_OP_RESET_DEFAULTS: u8 = 3;

// RendererFeatureFlags bitmask matching gz::rendering::remote::RendererFeatureFlags
pub const FEATURE_IBL: u32 = 1 << 0;
pub const FEATURE_SSAO: u32 = 1 << 1;
pub const FEATURE_BLOOM: u32 = 1 << 2;
pub const FEATURE_AGX: u32 = 1 << 3;
pub const FEATURE_SHADOWS: u32 = 1 << 4;
pub const FEATURE_MSAA: u32 = 1 << 5;
pub const FEATURE_GI: u32 = 1 << 6;
pub const FEATURE_EXPOSURE: u32 = 1 << 7;
pub const FEATURE_IBL_INTENSITY: u32 = 1 << 8;
pub const FEATURE_QUALITY_TIERS: u32 = 1 << 9;
pub const FEATURE_ALL_BEVY: u32 = FEATURE_IBL
    | FEATURE_SSAO
    | FEATURE_BLOOM
    | FEATURE_AGX
    | FEATURE_SHADOWS
    | FEATURE_MSAA
    | FEATURE_GI
    | FEATURE_EXPOSURE
    | FEATURE_IBL_INTENSITY
    | FEATURE_QUALITY_TIERS;

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ClientRole {
    Authoritative = 0,
    OverlayClient = 1,
    #[default]
    Standalone = 2,
}

impl ClientRole {
    pub fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Authoritative,
            1 => Self::OverlayClient,
            _ => Self::Standalone,
        }
    }
}

pub const TRANSPORT_SHM: u32 = 1 << 0;
pub const TRANSPORT_VIDEO: u32 = 1 << 1;
pub const TRANSPORT_GPU_ZEROCOPY: u32 = 1 << 2;
pub const TRANSPORT_INPROC: u32 = 1 << 3;

pub const CAP_RAY_TRACING: u64 = 1 << 0;
pub const CAP_RAY_TABLE: u64 = 1 << 1;
pub const CAP_MULTI_RETURN: u64 = 1 << 2;
pub const CAP_MATERIALX: u64 = 1 << 3;
pub const CAP_USD: u64 = 1 << 4;
pub const CAP_AREA_LIGHTS: u64 = 1 << 5;
pub const CAP_HDRI_SKY: u64 = 1 << 6;
pub const CAP_VIDEO_STREAM: u64 = 1 << 7;
pub const CAP_SEGMENTATION: u64 = 1 << 8;
pub const CAP_THERMAL: u64 = 1 << 9;
pub const CAP_BOUNDING_BOX: u64 = 1 << 10;
pub const CAP_WIDE_ANGLE: u64 = 1 << 11;

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum AssetKind {
    #[default]
    Unknown = 0,
    MeshGltf = 1,
    MeshUsd = 2,
    MeshCollada = 3,
    MeshObj = 4,
    MeshStl = 5,
    Texture2D = 6,
    EnvironmentHdr = 7,
    MaterialX = 8,
    IesProfile = 9,
}

impl AssetKind {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::MeshGltf,
            2 => Self::MeshUsd,
            3 => Self::MeshCollada,
            4 => Self::MeshObj,
            5 => Self::MeshStl,
            6 => Self::Texture2D,
            7 => Self::EnvironmentHdr,
            8 => Self::MaterialX,
            9 => Self::IesProfile,
            _ => Self::Unknown,
        }
    }
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PropertyValueType {
    Bool = 0,
    Int64 = 1,
    Float32 = 2,
    Float64 = 3,
    Vec2f = 4,
    Vec3f = 5,
    Vec4f = 6,
    String = 7,
    Bytes = 8,
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum GeometryKind {
    #[default]
    None = 0,
    Box = 1,
    Sphere = 2,
    Cylinder = 3,
    Capsule = 4,
    Cone = 5,
    Plane = 6,
    MeshUri = 7,
    MeshInline = 8,
    Heightmap = 9,
    Text = 10,
}

impl GeometryKind {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Box,
            2 => Self::Sphere,
            3 => Self::Cylinder,
            4 => Self::Capsule,
            5 => Self::Cone,
            6 => Self::Plane,
            7 => Self::MeshUri,
            8 => Self::MeshInline,
            9 => Self::Heightmap,
            10 => Self::Text,
            _ => Self::None,
        }
    }
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum DynamicPrimType {
    Points = 0,
    #[default]
    Lines = 1,
    LineStrip = 2,
    Triangles = 3,
    TriangleStrip = 4,
    TriangleFan = 5,
}

impl DynamicPrimType {
    pub fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Points,
            1 => Self::Lines,
            2 => Self::LineStrip,
            3 => Self::Triangles,
            4 => Self::TriangleStrip,
            5 => Self::TriangleFan,
            _ => Self::Lines,
        }
    }
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum AlphaModeV2 {
    #[default]
    Opaque = 0,
    Mask = 1,
    Blend = 2,
}

impl AlphaModeV2 {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Mask,
            2 => Self::Blend,
            _ => Self::Opaque,
        }
    }
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum LightKind {
    Directional = 0,
    #[default]
    Point = 1,
    Spot = 2,
    RectArea = 3,
    DiskArea = 4,
    SphereArea = 5,
}

impl LightKind {
    pub fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Directional,
            1 => Self::Point,
            2 => Self::Spot,
            3 => Self::RectArea,
            4 => Self::DiskArea,
            5 => Self::SphereArea,
            _ => Self::Point,
        }
    }
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum SensorKind {
    #[default]
    Camera = 0,
    DepthCamera = 1,
    RgbdCamera = 2,
    GpuRays = 3,
    ThermalCamera = 4,
    SegmentationCamera = 5,
    WideAngleCamera = 6,
    BoundingBoxCamera = 7,
}

impl SensorKind {
    pub fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::Camera,
            1 => Self::DepthCamera,
            2 => Self::RgbdCamera,
            3 => Self::GpuRays,
            4 => Self::ThermalCamera,
            5 => Self::SegmentationCamera,
            6 => Self::WideAngleCamera,
            7 => Self::BoundingBoxCamera,
            _ => Self::Camera,
        }
    }
}

pub const SENSOR_OUT_RGB: u32 = 1 << 0;
pub const SENSOR_OUT_DEPTH: u32 = 1 << 1;
pub const SENSOR_OUT_INTENSITY: u32 = 1 << 2;
pub const SENSOR_OUT_RETURN_INDEX: u32 = 1 << 3;
pub const SENSOR_OUT_SEMANTIC_ID: u32 = 1 << 4;
pub const SENSOR_OUT_THERMAL: u32 = 1 << 5;
pub const SENSOR_OUT_RGBA: u32 = 1 << 6;
pub const SENSOR_OUT_BOUNDING_BOXES: u32 = 1 << 7;

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum BoundingBoxKind {
    #[default]
    Visible2D = 0,
    Full2D = 1,
    Box3D = 2,
}

impl BoundingBoxKind {
    pub fn from_i64(v: i64) -> Self {
        match v {
            0 => Self::Visible2D,
            1 => Self::Full2D,
            2 => Self::Box3D,
            _ => Self::Visible2D,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct BoundingBoxResult {
    pub label: u32,
    pub center: [f32; 3],
    pub size: [f32; 3],
    pub orientation: [f32; 4], // (qx, qy, qz, qw)
}

pub const VISUAL_FLAG_VISIBILITY_MASK: u32 = 1 << 0;
pub const VISUAL_FLAG_DEPTH_CHECK: u32 = 1 << 1;
pub const VISUAL_FLAG_WIREFRAME: u32 = 1 << 2;
pub const VISUAL_FLAG_TRANSPARENCY: u32 = 1 << 3;
pub const VISUAL_FLAG_VISIBLE: u32 = 1 << 4;
pub const VISUAL_FLAG_CAST_SHADOWS: u32 = 1 << 5;
pub const VISUAL_FLAG_MATERIAL: u32 = 1 << 6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MsgHeaderV2 {
    pub magic: u32,
    pub version: u16,
    pub msg_type: u16,
    pub flags: u32,
    pub payload_bytes: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Vec3f {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Vec3d {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose3d {
    pub px: f64,
    pub py: f64,
    pub pz: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
    pub qw: f64,
}

impl Default for Pose3d {
    fn default() -> Self {
        Self {
            px: 0.0,
            py: 0.0,
            pz: 0.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum PropertyValue {
    Bool(bool),
    Int64(i64),
    Float32(f32),
    Float64(f64),
    Vec2f([f32; 2]),
    Vec3f([f32; 3]),
    Vec4f([f32; 4]),
    String(String),
    Bytes(Vec<u8>),
}

#[derive(Clone, Debug, PartialEq)]
pub struct PropertyKV {
    pub key: String,
    pub value: PropertyValue,
}

impl PropertyKV {
    pub fn as_f32(&self) -> Option<f32> {
        match self.value {
            PropertyValue::Float32(v) => Some(v),
            PropertyValue::Float64(v) => Some(v as f32),
            PropertyValue::Int64(v) => Some(v as f32),
            _ => None,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        match self.value {
            PropertyValue::Float64(v) => Some(v),
            PropertyValue::Float32(v) => Some(v as f64),
            PropertyValue::Int64(v) => Some(v as f64),
            _ => None,
        }
    }

    pub fn as_i64(&self) -> Option<i64> {
        match self.value {
            PropertyValue::Int64(v) => Some(v),
            PropertyValue::Float32(v) => Some(v as i64),
            PropertyValue::Float64(v) => Some(v as i64),
            PropertyValue::Bool(b) => Some(if b { 1 } else { 0 }),
            _ => None,
        }
    }

    pub fn as_vec4(&self) -> Option<[f32; 4]> {
        match self.value {
            PropertyValue::Vec4f(v) => Some(v),
            PropertyValue::Vec3f(v) => Some([v[0], v[1], v[2], 1.0]),
            _ => None,
        }
    }

    pub fn as_bytes(&self) -> Option<&[u8]> {
        match &self.value {
            PropertyValue::Bytes(b) => Some(b.as_slice()),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match &self.value {
            PropertyValue::String(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self.value {
            PropertyValue::Bool(b) => Some(b),
            PropertyValue::Int64(i) => Some(i != 0),
            _ => None,
        }
    }
}

pub fn find_prop<'a>(props: &'a [PropertyKV], key: &str) -> Option<&'a PropertyKV> {
    props.iter().rev().find(|kv| kv.key == key)
}

#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct AssetRef {
    pub asset_id: u64,
    pub kind: AssetKind,
    pub uri: String,
    pub sha256: [u8; 32],
    pub submesh_name: String,
    pub center_submesh: bool,
}

impl AssetRef {
    pub fn is_empty(&self) -> bool {
        self.asset_id == 0 && self.uri.is_empty()
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HandshakeRequest {
    pub protocol_version: u16,
    pub role: ClientRole,
    pub requested_capabilities: u64,
    pub supported_transports: u32,
    pub client_name: String,
    pub asset_root_uris: Vec<String>,
}

impl Default for HandshakeRequest {
    fn default() -> Self {
        Self {
            protocol_version: PROTOCOL_VERSION_V2,
            role: ClientRole::Standalone,
            requested_capabilities: 0,
            supported_transports: TRANSPORT_SHM,
            client_name: String::new(),
            asset_root_uris: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HandshakeReply {
    pub protocol_version: u16,
    pub accepted: u8,
    pub authoritative_present: u8,
    pub client_id: u64,
    pub world_epoch: u64,
    pub capabilities_mask: u64,
    pub supported_transports: u32,
    pub gpu_uuid: [u8; 16],
    pub backend_name: String,
    pub error_message: String,
}

impl Default for HandshakeReply {
    fn default() -> Self {
        Self {
            protocol_version: PROTOCOL_VERSION_V2,
            accepted: 1,
            authoritative_present: 0,
            client_id: 0,
            world_epoch: 0,
            capabilities_mask: 0,
            supported_transports: TRANSPORT_SHM,
            gpu_uuid: [0u8; 16],
            backend_name: String::new(),
            error_message: String::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct AssetBlobRequest {
    pub asset_id: u64,
    pub uri: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct AssetBlobReply {
    pub asset_id: u64,
    pub found: u8,
    pub kind: AssetKind,
    pub extension: String,
    pub data: Vec<u8>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SceneConfigDelta {
    pub has_ambient: bool,
    pub ambient: [f32; 4],
    pub has_background: bool,
    pub background: [f32; 4],
    pub has_sky: bool,
    pub sky_enabled: u8,
    pub properties: Vec<PropertyKV>,
}

impl Default for SceneConfigDelta {
    fn default() -> Self {
        Self {
            has_ambient: false,
            ambient: [0.4, 0.4, 0.4, 1.0],
            has_background: false,
            background: [0.2, 0.2, 0.2, 1.0],
            has_sky: false,
            sky_enabled: 0,
            properties: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct MaterialUpsert {
    pub material_id: u64,
    pub name: String,
    pub ambient: [f32; 4],
    pub diffuse: [f32; 4],
    pub specular: [f32; 4],
    pub emissive: [f32; 4],
    pub shininess: f32,
    pub transparency: f32,
    pub metallic: f32,
    pub roughness: f32,
    pub alpha_cutoff: f32,
    pub alpha_mode: AlphaModeV2,
    pub lighting_enabled: bool,
    pub depth_check_enabled: bool,
    pub depth_write_enabled: bool,
    pub double_sided: bool,
    pub cast_shadows: bool,
    pub receive_shadows: bool,
    pub render_order: f32,
    pub albedo_map: AssetRef,
    pub normal_map: AssetRef,
    pub roughness_map: AssetRef,
    pub metalness_map: AssetRef,
    pub emissive_map: AssetRef,
    pub light_map: AssetRef,
    pub properties: Vec<PropertyKV>,
}

impl Default for MaterialUpsert {
    fn default() -> Self {
        Self {
            material_id: 0,
            name: String::new(),
            ambient: [0.4, 0.4, 0.4, 1.0],
            diffuse: [0.8, 0.8, 0.8, 1.0],
            specular: [0.1, 0.1, 0.1, 1.0],
            emissive: [0.0, 0.0, 0.0, 1.0],
            shininess: 0.0,
            transparency: 0.0,
            metallic: 0.0,
            roughness: 0.5,
            alpha_cutoff: 0.5,
            alpha_mode: AlphaModeV2::Opaque,
            lighting_enabled: true,
            depth_check_enabled: true,
            depth_write_enabled: true,
            double_sided: false,
            cast_shadows: true,
            receive_shadows: true,
            render_order: 0.0,
            albedo_map: AssetRef::default(),
            normal_map: AssetRef::default(),
            roughness_map: AssetRef::default(),
            metalness_map: AssetRef::default(),
            emissive_map: AssetRef::default(),
            light_map: AssetRef::default(),
            properties: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct InlineMeshData {
    pub mesh_id: u64,
    pub positions: Vec<f32>,
    pub normals: Vec<f32>,
    pub uvs: Vec<f32>,
    pub indices: Vec<u32>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct NodeUpsert {
    pub node_id: u64,
    pub parent_id: u64,
    pub entity_id: u64,
    pub name: String,
    pub is_visual: bool,
    pub local_pose: Pose3d,
    pub local_scale: Vec3d,
    pub geom_kind: GeometryKind,
    pub geom_params: [f32; 4],
    pub mesh_asset: AssetRef,
    pub has_inline_mesh: bool,
    pub inline_mesh: InlineMeshData,
    pub material_id: u64,
    pub visibility_flags: u32,
    pub visible: bool,
    pub wireframe: bool,
    pub cast_shadows: bool,
    pub depth_check_enabled: bool,
    pub transparency: f32,
    pub label: u32,
    pub has_temperature: bool,
    pub temperature: f32,
    pub text_value: String,
    pub properties: Vec<PropertyKV>,
}

impl Default for NodeUpsert {
    fn default() -> Self {
        Self {
            node_id: 0,
            parent_id: 0,
            entity_id: 0,
            name: String::new(),
            is_visual: false,
            local_pose: Pose3d::default(),
            local_scale: Vec3d {
                x: 1.0,
                y: 1.0,
                z: 1.0,
            },
            geom_kind: GeometryKind::None,
            geom_params: [1.0, 1.0, 1.0, 0.0],
            mesh_asset: AssetRef::default(),
            has_inline_mesh: false,
            inline_mesh: InlineMeshData::default(),
            material_id: 0,
            visibility_flags: 0xFFFF_FFFF,
            visible: true,
            wireframe: false,
            cast_shadows: true,
            depth_check_enabled: true,
            transparency: 0.0,
            label: 0,
            has_temperature: false,
            temperature: 0.0,
            text_value: String::new(),
            properties: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct TransformUpdate {
    pub node_id: u64,
    pub parent_id: u64,
    pub reparent: bool,
    pub local_pose: Pose3d,
    pub local_scale: Vec3d,
    pub linear_velocity: Vec3f,
    pub angular_velocity: Vec3f,
}

impl Default for TransformUpdate {
    fn default() -> Self {
        Self {
            node_id: 0,
            parent_id: 0,
            reparent: false,
            local_pose: Pose3d::default(),
            local_scale: Vec3d {
                x: 1.0,
                y: 1.0,
                z: 1.0,
            },
            linear_velocity: Vec3f::default(),
            angular_velocity: Vec3f::default(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct DynamicGeometryUpsert {
    pub geom_id: u64,
    pub parent_visual_id: u64,
    pub material_id: u64,
    pub prim_type: DynamicPrimType,
    pub line_width: f32,
    pub positions: Vec<f32>,
    pub colors: Vec<f32>,
    pub indices: Vec<u32>,
}

impl Default for DynamicGeometryUpsert {
    fn default() -> Self {
        Self {
            geom_id: 0,
            parent_visual_id: 0,
            material_id: 0,
            prim_type: DynamicPrimType::Lines,
            line_width: 1.0,
            positions: Vec::new(),
            colors: Vec::new(),
            indices: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct VisualFlagsUpdate {
    pub visual_id: u64,
    pub entity_id: u64,
    pub mask_bits: u32,
    pub visibility_mask: u32,
    pub depth_check_enabled: bool,
    pub wireframe: bool,
    pub visible: bool,
    pub cast_shadows: bool,
    pub transparency_override: f32,
    pub material_id: u64,
}

impl Default for VisualFlagsUpdate {
    fn default() -> Self {
        Self {
            visual_id: 0,
            entity_id: 0,
            mask_bits: 0,
            visibility_mask: 0xFFFF_FFFF,
            depth_check_enabled: true,
            wireframe: false,
            visible: true,
            cast_shadows: true,
            transparency_override: 0.0,
            material_id: 0,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct LightUpsert {
    pub light_id: u64,
    pub parent_id: u64,
    pub name: String,
    pub kind: LightKind,
    pub local_pose: Pose3d,
    pub direction: Vec3f,
    pub diffuse: [f32; 4],
    pub specular: [f32; 4],
    pub intensity: f32,
    pub range: f32,
    pub atten_constant: f32,
    pub atten_linear: f32,
    pub atten_quadratic: f32,
    pub spot_inner_angle: f32,
    pub spot_outer_angle: f32,
    pub spot_falloff: f32,
    pub cast_shadows: bool,
    pub properties: Vec<PropertyKV>,
}

impl Default for LightUpsert {
    fn default() -> Self {
        Self {
            light_id: 0,
            parent_id: 0,
            name: String::new(),
            kind: LightKind::Point,
            local_pose: Pose3d::default(),
            direction: Vec3f {
                x: 0.0,
                y: 0.0,
                z: -1.0,
            },
            diffuse: [1.0, 1.0, 1.0, 1.0],
            specular: [1.0, 1.0, 1.0, 1.0],
            intensity: 1.0,
            range: 20.0,
            atten_constant: 1.0,
            atten_linear: 0.0,
            atten_quadratic: 0.0,
            spot_inner_angle: 0.5,
            spot_outer_angle: 0.8,
            spot_falloff: 1.0,
            cast_shadows: false,
            properties: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RayTableSpec {
    pub ray_count: u32,
    pub max_returns: u8,
    pub ray_dirs: Vec<f32>,
    pub ray_origins: Vec<f32>,
    pub ray_time_offsets_ns: Vec<i64>,
}

impl Default for RayTableSpec {
    fn default() -> Self {
        Self {
            ray_count: 0,
            max_returns: 1,
            ray_dirs: Vec::new(),
            ray_origins: Vec::new(),
            ray_time_offsets_ns: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct SensorUpsert {
    pub sensor_id: u64,
    pub parent_id: u64,
    pub name: String,
    pub kind: SensorKind,
    pub is_viewport: bool,
    pub local_pose: Pose3d,
    pub width: u32,
    pub height: u32,
    pub pixel_format: u32,
    pub hfov: f64,
    pub near_clip: f64,
    pub far_clip: f64,
    pub depth_near: f64,
    pub depth_far: f64,
    pub visibility_mask: u32,
    pub output_mask: u32,
    pub h_angle_min: f64,
    pub h_angle_max: f64,
    pub v_angle_min: f64,
    pub v_angle_max: f64,
    pub h_count: u32,
    pub v_count: u32,
    pub range_min: f64,
    pub range_max: f64,
    pub has_ray_table: bool,
    pub ray_table: RayTableSpec,
    pub thermal_min_temp: f32,
    pub thermal_max_temp: f32,
    pub thermal_resolution: f32,
    pub ambient_temp: f32,
    pub segmentation_type: u8,
    pub is_orthographic: bool,
    pub properties: Vec<PropertyKV>,
}

impl Default for SensorUpsert {
    fn default() -> Self {
        Self {
            sensor_id: 0,
            parent_id: 0,
            name: String::new(),
            kind: SensorKind::Camera,
            is_viewport: false,
            local_pose: Pose3d::default(),
            width: 640,
            height: 480,
            pixel_format: 0,
            hfov: 1.0471975511965976,
            near_clip: 0.05,
            far_clip: 100.0,
            depth_near: 0.0,
            depth_far: 0.0,
            visibility_mask: 0xFFFF_FFFF,
            output_mask: SENSOR_OUT_RGB,
            h_angle_min: -std::f64::consts::PI,
            h_angle_max: std::f64::consts::PI,
            v_angle_min: 0.0,
            v_angle_max: 0.0,
            h_count: 640,
            v_count: 1,
            range_min: 0.08,
            range_max: 10.0,
            has_ray_table: false,
            ray_table: RayTableSpec::default(),
            thermal_min_temp: 0.0,
            thermal_max_temp: 0.0,
            thermal_resolution: 0.01,
            ambient_temp: 295.0,
            segmentation_type: 0,
            is_orthographic: false,
            properties: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct SceneDeltaBatch {
    pub client_id: u64,
    pub namespace_prefix: String,
    pub world_epoch: u64,
    pub seq: u64,
    pub sim_time: f64,
    pub clear_namespace: bool,
    pub has_scene_config: bool,
    pub scene_config: SceneConfigDelta,
    pub materials: Vec<MaterialUpsert>,
    pub nodes: Vec<NodeUpsert>,
    pub transforms: Vec<TransformUpdate>,
    pub lights: Vec<LightUpsert>,
    pub sensors: Vec<SensorUpsert>,
    pub dynamic_geoms: Vec<DynamicGeometryUpsert>,
    pub visual_flags: Vec<VisualFlagsUpdate>,
    pub destroy_nodes: Vec<u64>,
    pub destroy_lights: Vec<u64>,
    pub destroy_sensors: Vec<u64>,
    pub destroy_materials: Vec<u64>,
    pub destroy_dynamic_geoms: Vec<u64>,
}

#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct SnapshotRequest {
    pub client_id: u64,
    pub known_epoch: u64,
    pub include_assets: bool,
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct SnapshotChunk {
    pub world_epoch: u64,
    pub chunk_index: u32,
    pub total_chunks: u32,
    pub batch: SceneDeltaBatch,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SceneMetaEntry {
    pub entity_id: u64,
    pub visual_id: u64,
    pub parent_id: u64,
    pub name: String,
    pub world_pose: Pose3d,
    pub aabb_min: Vec3d,
    pub aabb_max: Vec3d,
    pub is_visual: bool,
    pub is_light: bool,
    pub has_local_aabb: bool,
    pub local_aabb_min: Vec3d,
    pub local_aabb_max: Vec3d,
}

impl Default for SceneMetaEntry {
    fn default() -> Self {
        Self {
            entity_id: 0,
            visual_id: 0,
            parent_id: 0,
            name: String::new(),
            world_pose: Pose3d::default(),
            aabb_min: Vec3d::default(),
            aabb_max: Vec3d::default(),
            is_visual: true,
            is_light: false,
            has_local_aabb: false,
            local_aabb_min: Vec3d::default(),
            local_aabb_max: Vec3d::default(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct SceneMetaRequest {
    pub client_id: u64,
    pub known_epoch: u64,
    pub since_seq: u64,
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct SceneMetaReply {
    pub world_epoch: u64,
    pub latest_seq: u64,
    pub authoritative_present: u8,
    pub entries: Vec<SceneMetaEntry>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct RayPickRequest {
    pub client_id: u64,
    pub camera_id: u64,
    pub u: f32,
    pub v: f32,
    pub visibility_mask: u32,
    pub use_explicit_ray: bool,
    pub ray_origin: Vec3d,
    pub ray_dir: Vec3d,
}

impl Default for RayPickRequest {
    fn default() -> Self {
        Self {
            client_id: 0,
            camera_id: 0,
            u: 0.5,
            v: 0.5,
            visibility_mask: 0xFFFF_FFFF,
            use_explicit_ray: false,
            ray_origin: Vec3d::default(),
            ray_dir: Vec3d {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RayPickReply {
    pub hit: u8,
    pub entity_id: u64,
    pub visual_id: u64,
    pub hit_pos: [f64; 3],
    pub hit_normal: [f64; 3],
    pub distance: f64,
    pub visual_name: String,
}

impl Default for RayPickReply {
    fn default() -> Self {
        Self {
            hit: 0,
            entity_id: 0,
            visual_id: 0,
            hit_pos: [0.0, 0.0, 0.0],
            hit_normal: [0.0, 0.0, 1.0],
            distance: 0.0,
            visual_name: String::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct SensorTriggerItem {
    pub sensor_id: u64,
    pub world_pose: Pose3d,
    pub output_mask: u32,
    pub width: u32,
    pub height: u32,
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct SensorBatchTrigger {
    pub client_id: u64,
    pub world_epoch: u64,
    pub batch_seq: u64,
    pub sim_time: f64,
    pub items: Vec<SensorTriggerItem>,
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum BufferKind {
    #[default]
    InlineCpu = 0,
    PosixShmRing = 1,
    IosurfaceRing = 2,
    DmaBufRing = 3,
    CudaIpcRing = 4,
    SharedArrayBuffer = 5,
    InProcHeap = 6,
}

impl BufferKind {
    pub fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::PosixShmRing,
            2 => Self::IosurfaceRing,
            3 => Self::DmaBufRing,
            4 => Self::CudaIpcRing,
            5 => Self::SharedArrayBuffer,
            6 => Self::InProcHeap,
            _ => Self::InlineCpu,
        }
    }
}

/// Zero-copy external sensor plane descriptor matching
/// `gz::rendering::remote::ExternalBufferDescriptor` byte-for-byte.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExternalBufferDescriptor {
    pub kind: BufferKind,
    pub pool_id: u32,
    pub slot_index: u32,
    pub generation: u32,
    pub frame_seq: u64,
    pub byte_offset: u64,
    pub byte_length: u64,
    pub width: u32,
    pub height: u32,
    pub stride_bytes: u32,
    pub pixel_format: u32,
    pub iosurface_id: u32,
    pub dma_buf_fd: i32,
    pub sync_timeline_val: u64,
    pub pool_name: String,
}

impl Default for ExternalBufferDescriptor {
    fn default() -> Self {
        Self {
            kind: BufferKind::InlineCpu,
            pool_id: 0,
            slot_index: 0,
            generation: 0,
            frame_seq: 0,
            byte_offset: 0,
            byte_length: 0,
            width: 0,
            height: 0,
            stride_bytes: 0,
            pixel_format: 0,
            iosurface_id: 0,
            dma_buf_fd: -1,
            sync_timeline_val: 0,
            pool_name: String::new(),
        }
    }
}

impl ExternalBufferDescriptor {
    #[inline]
    pub fn is_external(&self) -> bool {
        self.kind != BufferKind::InlineCpu
    }

    #[inline]
    pub fn encoded_size(&self) -> usize {
        if self.kind == BufferKind::InlineCpu {
            1
        } else {
            73 + self.pool_name.len()
        }
    }
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct SensorResultItem {
    pub sensor_id: u64,
    pub kind: SensorKind,
    pub width: u32,
    pub height: u32,
    pub output_mask: u32,
    pub pixel_format: u32,
    pub render_ms: f32,
    pub rgb_data: Vec<u8>,
    pub depth_data: Vec<f32>,
    pub intensity_data: Vec<f32>,
    pub return_index_data: Vec<u8>,
    pub semantic_id_data: Vec<u32>,
    pub thermal_data: Vec<u16>,
    pub rgb_buf: ExternalBufferDescriptor,
    pub depth_buf: ExternalBufferDescriptor,
    pub intensity_buf: ExternalBufferDescriptor,
    pub thermal_buf: ExternalBufferDescriptor,
    pub semantic_buf: ExternalBufferDescriptor,
    pub bounding_boxes: Vec<BoundingBoxResult>,
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct SensorBatchResult {
    pub world_epoch: u64,
    pub batch_seq: u64,
    pub sim_time: f64,
    pub results: Vec<SensorResultItem>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ViewportConfig {
    pub client_id: u64,
    pub camera_id: u64,
    pub width: u32,
    pub height: u32,
    pub pixel_format: u32,
    pub requested_transport: u32,
    pub visibility_mask: u32,
    pub camera_pose: Pose3d,
    pub hfov: f64,
    pub near_clip: f64,
    pub far_clip: f64,
    pub is_orthographic: bool,
    pub active: bool,
    pub properties: Vec<PropertyKV>,
}

impl Default for ViewportConfig {
    fn default() -> Self {
        Self {
            client_id: 0,
            camera_id: 0,
            width: 1280,
            height: 720,
            pixel_format: 0,
            requested_transport: TRANSPORT_SHM,
            visibility_mask: 0xFFFF_FFFF,
            camera_pose: Pose3d::default(),
            hfov: 1.0471975511965976,
            near_clip: 0.05,
            far_clip: 1000.0,
            is_orthographic: false,
            active: true,
            properties: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ViewportConfigReply {
    pub ok: u8,
    pub camera_id: u64,
    pub generation: u32,
    pub width: u32,
    pub height: u32,
    pub pixel_format: u32,
    pub active_transport: u32,
    pub shm_name: String,
    pub error_message: String,
}

impl Default for ViewportConfigReply {
    fn default() -> Self {
        Self {
            ok: 1,
            camera_id: 0,
            generation: 0,
            width: 0,
            height: 0,
            pixel_format: 0,
            active_transport: TRANSPORT_SHM,
            shm_name: String::new(),
            error_message: String::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct ViewportFrameNotify {
    pub camera_id: u64,
    pub generation: u32,
    pub latest_slot: u32,
    pub frame_id: u64,
    pub width: u32,
    pub height: u32,
    pub pixel_format: u32,
    pub render_ms: f32,
    pub fps: f32,
    pub shm_name: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct ClientDisconnect {
    pub client_id: u64,
    pub namespace_prefix: String,
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct RendererSettings {
    pub quality_tier: u8,
    pub enabled_features: u32,
    pub supported_features: u32,
    pub exposure_ev: f32,
    pub ibl_intensity: f32,
    pub backend_name: String,
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct RendererSettingsRequest {
    pub op: u8,
    pub quality_tier: u8,
    pub feature_mask: u32,
    pub feature_values: u32,
    pub has_exposure_ev: u8,
    pub exposure_ev: f32,
    pub has_ibl_intensity: u8,
    pub ibl_intensity: f32,
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct RendererSettingsReply {
    pub ok: u8,
    pub error: String,
    pub current: RendererSettings,
}

/// Deterministic 64-bit FNV-1a hash matching `gz::rendering::remote::HashAssetUri64`.
pub fn hash_asset_uri64(uri: &str) -> u64 {
    let mut h: u64 = 14695981039346656037u64;
    for b in uri.as_bytes() {
        h ^= *b as u64;
        h = h.wrapping_mul(1099511628211u64);
    }
    if h == 0 { 1 } else { h }
}

// ============================================================================
// Little-endian ByteWriter & ByteReader
// ============================================================================

pub struct ByteWriter {
    buf: Vec<u8>,
}

impl ByteWriter {
    pub fn with_capacity(cap: usize) -> Self {
        Self {
            buf: Vec::with_capacity(cap),
        }
    }

    pub fn from_reusable_vec(mut buf: Vec<u8>, min_cap: usize) -> Self {
        buf.clear();
        if buf.capacity() < min_cap {
            buf.reserve(min_cap - buf.capacity());
        }
        Self { buf }
    }

    /// Write a u32 length prefix followed by `len` bytes initialized in-place by `f`,
    /// avoiding any intermediate `Vec` allocation or dead zero-fill.
    #[inline]
    pub fn write_bytes_with<F: FnOnce(&mut [u8])>(&mut self, len: usize, f: F) {
        self.write_u32(len as u32);
        if len == 0 {
            return;
        }
        self.buf.reserve(len);
        let start = self.buf.len();
        // Safety: we only expose the slice as `&mut [u8]` AFTER reserving and setting length,
        // and the caller writes every byte in `0..len` (all bit patterns are valid for `u8`).
        unsafe {
            self.buf.set_len(start + len);
        }
        f(&mut self.buf[start..start + len]);
    }

    pub fn begin_msg(&mut self, msg_type: MsgType, flags: u32) {
        self.buf.clear();
        self.write_u32(PROTOCOL_MAGIC_V2);
        self.write_u16(PROTOCOL_VERSION_V2);
        self.write_u16(msg_type as u16);
        self.write_u32(flags);
        self.write_u32(0); // payload_bytes placeholder
    }

    pub fn finish_msg(mut self) -> Vec<u8> {
        if self.buf.len() >= MSG_HEADER_BYTES {
            let payload_bytes = (self.buf.len() - MSG_HEADER_BYTES) as u32;
            self.buf[12..16].copy_from_slice(&payload_bytes.to_le_bytes());
        }
        self.buf
    }

    #[inline]
    pub fn write_u8(&mut self, v: u8) {
        self.buf.push(v);
    }
    #[inline]
    pub fn write_bool(&mut self, v: bool) {
        self.buf.push(if v { 1 } else { 0 });
    }
    #[inline]
    pub fn write_u16(&mut self, v: u16) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    #[inline]
    pub fn write_u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    #[inline]
    pub fn write_u64(&mut self, v: u64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    #[inline]
    pub fn write_i64(&mut self, v: i64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    #[inline]
    pub fn write_f32(&mut self, v: f32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    #[inline]
    pub fn write_f64(&mut self, v: f64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    #[inline]
    pub fn write_raw(&mut self, data: &[u8]) {
        self.buf.extend_from_slice(data);
    }
    pub fn write_string(&mut self, s: &str) {
        self.write_u32(s.len() as u32);
        self.write_raw(s.as_bytes());
    }
    pub fn write_bytes(&mut self, b: &[u8]) {
        self.write_u32(b.len() as u32);
        self.write_raw(b);
    }
    pub fn write_f32_vec(&mut self, v: &[f32]) {
        self.write_u32(v.len() as u32);
        self.write_raw(bytemuck::cast_slice(v));
    }
    #[inline]
    pub fn write_f32_raw_bytes(&mut self, count: u32, raw_le_bytes: &[u8]) {
        debug_assert_eq!(raw_le_bytes.len(), (count as usize) * 4);
        self.write_u32(count);
        self.write_raw(raw_le_bytes);
    }
    pub fn write_u16_vec(&mut self, v: &[u16]) {
        self.write_u32(v.len() as u32);
        self.write_raw(bytemuck::cast_slice(v));
    }
    pub fn write_u32_vec(&mut self, v: &[u32]) {
        self.write_u32(v.len() as u32);
        self.write_raw(bytemuck::cast_slice(v));
    }
    pub fn write_u64_vec(&mut self, v: &[u64]) {
        self.write_u32(v.len() as u32);
        self.write_raw(bytemuck::cast_slice(v));
    }
    pub fn write_i64_vec(&mut self, v: &[i64]) {
        self.write_u32(v.len() as u32);
        self.write_raw(bytemuck::cast_slice(v));
    }
    pub fn write_vec3f(&mut self, v: Vec3f) {
        self.write_f32(v.x);
        self.write_f32(v.y);
        self.write_f32(v.z);
    }
    pub fn write_vec3d(&mut self, v: Vec3d) {
        self.write_f64(v.x);
        self.write_f64(v.y);
        self.write_f64(v.z);
    }
    pub fn write_pose3d(&mut self, p: Pose3d) {
        self.write_f64(p.px);
        self.write_f64(p.py);
        self.write_f64(p.pz);
        self.write_f64(p.qx);
        self.write_f64(p.qy);
        self.write_f64(p.qz);
        self.write_f64(p.qw);
    }
    pub fn write_float4(&mut self, v: [f32; 4]) {
        for x in v {
            self.write_f32(x);
        }
    }
}

pub struct ByteReader<'a> {
    data: &'a [u8],
    pos: usize,
    limit: usize,
}

impl<'a> ByteReader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            pos: 0,
            limit: data.len(),
        }
    }

    #[inline]
    pub fn remaining(&self) -> usize {
        self.limit.saturating_sub(self.pos)
    }

    pub fn read_header(&mut self) -> Option<MsgHeaderV2> {
        let magic = self.read_u32()?;
        let version = self.read_u16()?;
        let msg_type = self.read_u16()?;
        let flags = self.read_u32()?;
        let payload_bytes = self.read_u32()?;
        if magic != PROTOCOL_MAGIC_V2
            || version != PROTOCOL_VERSION_V2
            || (payload_bytes as usize) > self.remaining()
        {
            return None;
        }
        self.limit = self.pos + payload_bytes as usize;
        Some(MsgHeaderV2 {
            magic,
            version,
            msg_type,
            flags,
            payload_bytes,
        })
    }

    #[inline]
    pub fn read_u8(&mut self) -> Option<u8> {
        if self.remaining() < 1 {
            return None;
        }
        let v = self.data[self.pos];
        self.pos += 1;
        Some(v)
    }

    #[inline]
    pub fn read_bool(&mut self) -> Option<bool> {
        Some(self.read_u8()? != 0)
    }

    #[inline]
    pub fn read_u16(&mut self) -> Option<u16> {
        if self.remaining() < 2 {
            return None;
        }
        let v = u16::from_le_bytes(self.data[self.pos..self.pos + 2].try_into().ok()?);
        self.pos += 2;
        Some(v)
    }

    #[inline]
    pub fn read_u32(&mut self) -> Option<u32> {
        if self.remaining() < 4 {
            return None;
        }
        let v = u32::from_le_bytes(self.data[self.pos..self.pos + 4].try_into().ok()?);
        self.pos += 4;
        Some(v)
    }

    #[inline]
    pub fn read_u64(&mut self) -> Option<u64> {
        if self.remaining() < 8 {
            return None;
        }
        let v = u64::from_le_bytes(self.data[self.pos..self.pos + 8].try_into().ok()?);
        self.pos += 8;
        Some(v)
    }

    #[inline]
    pub fn read_i64(&mut self) -> Option<i64> {
        if self.remaining() < 8 {
            return None;
        }
        let v = i64::from_le_bytes(self.data[self.pos..self.pos + 8].try_into().ok()?);
        self.pos += 8;
        Some(v)
    }

    #[inline]
    pub fn read_f32(&mut self) -> Option<f32> {
        Some(f32::from_bits(self.read_u32()?))
    }

    #[inline]
    pub fn read_f64(&mut self) -> Option<f64> {
        Some(f64::from_bits(self.read_u64()?))
    }

    pub fn read_raw<'b>(&mut self, dst: &'b mut [u8]) -> Option<()> {
        if self.remaining() < dst.len() {
            return None;
        }
        dst.copy_from_slice(&self.data[self.pos..self.pos + dst.len()]);
        self.pos += dst.len();
        Some(())
    }

    pub fn read_string(&mut self) -> Option<String> {
        let n = self.read_u32()? as usize;
        if n > self.remaining() {
            return None;
        }
        let s = String::from_utf8_lossy(&self.data[self.pos..self.pos + n]).into_owned();
        self.pos += n;
        Some(s)
    }

    pub fn read_bytes(&mut self) -> Option<Vec<u8>> {
        let n = self.read_u32()? as usize;
        if n > self.remaining() {
            return None;
        }
        let out = self.data[self.pos..self.pos + n].to_vec();
        self.pos += n;
        Some(out)
    }

    pub fn read_f32_vec(&mut self) -> Option<Vec<f32>> {
        let n = self.read_u32()? as usize;
        let bytes = n.checked_mul(4)?;
        if bytes > self.remaining() {
            return None;
        }
        let slice = &self.data[self.pos..self.pos + bytes];
        self.pos += bytes;
        let mut out = Vec::with_capacity(n);
        for c in slice.chunks_exact(4) {
            out.push(f32::from_le_bytes([c[0], c[1], c[2], c[3]]));
        }
        Some(out)
    }

    pub fn read_u16_vec(&mut self) -> Option<Vec<u16>> {
        let n = self.read_u32()? as usize;
        let bytes = n.checked_mul(2)?;
        if bytes > self.remaining() {
            return None;
        }
        let slice = &self.data[self.pos..self.pos + bytes];
        self.pos += bytes;
        let mut out = Vec::with_capacity(n);
        for c in slice.chunks_exact(2) {
            out.push(u16::from_le_bytes([c[0], c[1]]));
        }
        Some(out)
    }

    pub fn read_u32_vec(&mut self) -> Option<Vec<u32>> {
        let n = self.read_u32()? as usize;
        let bytes = n.checked_mul(4)?;
        if bytes > self.remaining() {
            return None;
        }
        let slice = &self.data[self.pos..self.pos + bytes];
        self.pos += bytes;
        let mut out = Vec::with_capacity(n);
        for c in slice.chunks_exact(4) {
            out.push(u32::from_le_bytes([c[0], c[1], c[2], c[3]]));
        }
        Some(out)
    }

    pub fn read_u64_vec(&mut self) -> Option<Vec<u64>> {
        let n = self.read_u32()? as usize;
        let bytes = n.checked_mul(8)?;
        if bytes > self.remaining() {
            return None;
        }
        let slice = &self.data[self.pos..self.pos + bytes];
        self.pos += bytes;
        let mut out = Vec::with_capacity(n);
        for c in slice.chunks_exact(8) {
            out.push(u64::from_le_bytes([
                c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7],
            ]));
        }
        Some(out)
    }

    pub fn read_i64_vec(&mut self) -> Option<Vec<i64>> {
        let n = self.read_u32()? as usize;
        let bytes = n.checked_mul(8)?;
        if bytes > self.remaining() {
            return None;
        }
        let slice = &self.data[self.pos..self.pos + bytes];
        self.pos += bytes;
        let mut out = Vec::with_capacity(n);
        for c in slice.chunks_exact(8) {
            out.push(i64::from_le_bytes([
                c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7],
            ]));
        }
        Some(out)
    }

    pub fn read_vec3f(&mut self) -> Option<Vec3f> {
        Some(Vec3f {
            x: self.read_f32()?,
            y: self.read_f32()?,
            z: self.read_f32()?,
        })
    }

    pub fn read_vec3d(&mut self) -> Option<Vec3d> {
        Some(Vec3d {
            x: self.read_f64()?,
            y: self.read_f64()?,
            z: self.read_f64()?,
        })
    }

    pub fn read_pose3d(&mut self) -> Option<Pose3d> {
        Some(Pose3d {
            px: self.read_f64()?,
            py: self.read_f64()?,
            pz: self.read_f64()?,
            qx: self.read_f64()?,
            qy: self.read_f64()?,
            qz: self.read_f64()?,
            qw: self.read_f64()?,
        })
    }

    pub fn read_float4(&mut self) -> Option<[f32; 4]> {
        Some([
            self.read_f32()?,
            self.read_f32()?,
            self.read_f32()?,
            self.read_f32()?,
        ])
    }
}

pub fn peek_msg_header(data: &[u8]) -> Option<MsgHeaderV2> {
    let mut r = ByteReader::new(data);
    r.read_header()
}

// ============================================================================
// Sub-struct wire helpers (exact parity with `gz::rendering::remote::wire`)
// ============================================================================

fn write_property_kv(w: &mut ByteWriter, kv: &PropertyKV) {
    w.write_string(&kv.key);
    match &kv.value {
        PropertyValue::Bool(v) => {
            w.write_u8(PropertyValueType::Bool as u8);
            w.write_bool(*v);
        }
        PropertyValue::Int64(v) => {
            w.write_u8(PropertyValueType::Int64 as u8);
            w.write_i64(*v);
        }
        PropertyValue::Float32(v) => {
            w.write_u8(PropertyValueType::Float32 as u8);
            w.write_f32(*v);
        }
        PropertyValue::Float64(v) => {
            w.write_u8(PropertyValueType::Float64 as u8);
            w.write_f64(*v);
        }
        PropertyValue::Vec2f(v) => {
            w.write_u8(PropertyValueType::Vec2f as u8);
            w.write_f32(v[0]);
            w.write_f32(v[1]);
        }
        PropertyValue::Vec3f(v) => {
            w.write_u8(PropertyValueType::Vec3f as u8);
            w.write_f32(v[0]);
            w.write_f32(v[1]);
            w.write_f32(v[2]);
        }
        PropertyValue::Vec4f(v) => {
            w.write_u8(PropertyValueType::Vec4f as u8);
            w.write_float4(*v);
        }
        PropertyValue::String(s) => {
            w.write_u8(PropertyValueType::String as u8);
            w.write_string(s);
        }
        PropertyValue::Bytes(b) => {
            w.write_u8(PropertyValueType::Bytes as u8);
            w.write_bytes(b);
        }
    }
}

fn read_property_kv(r: &mut ByteReader<'_>) -> Option<PropertyKV> {
    let key = r.read_string()?;
    let t = r.read_u8()?;
    let value = match t {
        0 => PropertyValue::Bool(r.read_bool()?),
        1 => PropertyValue::Int64(r.read_i64()?),
        2 => PropertyValue::Float32(r.read_f32()?),
        3 => PropertyValue::Float64(r.read_f64()?),
        4 => PropertyValue::Vec2f([r.read_f32()?, r.read_f32()?]),
        5 => PropertyValue::Vec3f([r.read_f32()?, r.read_f32()?, r.read_f32()?]),
        6 => PropertyValue::Vec4f(r.read_float4()?),
        7 => PropertyValue::String(r.read_string()?),
        8 => PropertyValue::Bytes(r.read_bytes()?),
        _ => return None,
    };
    Some(PropertyKV { key, value })
}

fn write_props(w: &mut ByteWriter, props: &[PropertyKV]) {
    w.write_u32(props.len() as u32);
    for kv in props {
        write_property_kv(w, kv);
    }
}

fn read_props(r: &mut ByteReader<'_>) -> Option<Vec<PropertyKV>> {
    let n = r.read_u32()?;
    if n > 65536 {
        return None;
    }
    let mut out = Vec::with_capacity(n as usize);
    for _ in 0..n {
        out.push(read_property_kv(r)?);
    }
    Some(out)
}

fn write_asset_ref(w: &mut ByteWriter, a: &AssetRef) {
    w.write_u64(a.asset_id);
    w.write_u8(a.kind as u8);
    w.write_string(&a.uri);
    w.write_raw(&a.sha256);
    w.write_string(&a.submesh_name);
    w.write_bool(a.center_submesh);
}

fn read_asset_ref(r: &mut ByteReader<'_>) -> Option<AssetRef> {
    let asset_id = r.read_u64()?;
    let kind = AssetKind::from_u8(r.read_u8()?);
    let uri = r.read_string()?;
    let mut sha256 = [0u8; 32];
    r.read_raw(&mut sha256)?;
    let submesh_name = r.read_string()?;
    let center_submesh = r.read_bool()?;
    Some(AssetRef {
        asset_id,
        kind,
        uri,
        sha256,
        submesh_name,
        center_submesh,
    })
}

fn write_scene_config(w: &mut ByteWriter, c: &SceneConfigDelta) {
    w.write_bool(c.has_ambient);
    w.write_float4(c.ambient);
    w.write_bool(c.has_background);
    w.write_float4(c.background);
    w.write_bool(c.has_sky);
    w.write_u8(c.sky_enabled);
    write_props(w, &c.properties);
}

fn read_scene_config(r: &mut ByteReader<'_>) -> Option<SceneConfigDelta> {
    Some(SceneConfigDelta {
        has_ambient: r.read_bool()?,
        ambient: r.read_float4()?,
        has_background: r.read_bool()?,
        background: r.read_float4()?,
        has_sky: r.read_bool()?,
        sky_enabled: r.read_u8()?,
        properties: read_props(r)?,
    })
}

fn write_material(w: &mut ByteWriter, m: &MaterialUpsert) {
    w.write_u64(m.material_id);
    w.write_string(&m.name);
    w.write_float4(m.ambient);
    w.write_float4(m.diffuse);
    w.write_float4(m.specular);
    w.write_float4(m.emissive);
    w.write_f32(m.shininess);
    w.write_f32(m.transparency);
    w.write_f32(m.metallic);
    w.write_f32(m.roughness);
    w.write_f32(m.alpha_cutoff);
    w.write_u8(m.alpha_mode as u8);
    w.write_bool(m.lighting_enabled);
    w.write_bool(m.depth_check_enabled);
    w.write_bool(m.depth_write_enabled);
    w.write_bool(m.double_sided);
    w.write_bool(m.cast_shadows);
    w.write_bool(m.receive_shadows);
    w.write_f32(m.render_order);
    write_asset_ref(w, &m.albedo_map);
    write_asset_ref(w, &m.normal_map);
    write_asset_ref(w, &m.roughness_map);
    write_asset_ref(w, &m.metalness_map);
    write_asset_ref(w, &m.emissive_map);
    write_asset_ref(w, &m.light_map);
    write_props(w, &m.properties);
}

fn read_material(r: &mut ByteReader<'_>) -> Option<MaterialUpsert> {
    Some(MaterialUpsert {
        material_id: r.read_u64()?,
        name: r.read_string()?,
        ambient: r.read_float4()?,
        diffuse: r.read_float4()?,
        specular: r.read_float4()?,
        emissive: r.read_float4()?,
        shininess: r.read_f32()?,
        transparency: r.read_f32()?,
        metallic: r.read_f32()?,
        roughness: r.read_f32()?,
        alpha_cutoff: r.read_f32()?,
        alpha_mode: AlphaModeV2::from_u8(r.read_u8()?),
        lighting_enabled: r.read_bool()?,
        depth_check_enabled: r.read_bool()?,
        depth_write_enabled: r.read_bool()?,
        double_sided: r.read_bool()?,
        cast_shadows: r.read_bool()?,
        receive_shadows: r.read_bool()?,
        render_order: r.read_f32()?,
        albedo_map: read_asset_ref(r)?,
        normal_map: read_asset_ref(r)?,
        roughness_map: read_asset_ref(r)?,
        metalness_map: read_asset_ref(r)?,
        emissive_map: read_asset_ref(r)?,
        light_map: read_asset_ref(r)?,
        properties: read_props(r)?,
    })
}

fn write_node(w: &mut ByteWriter, n: &NodeUpsert) {
    w.write_u64(n.node_id);
    w.write_u64(n.parent_id);
    w.write_u64(n.entity_id);
    w.write_string(&n.name);
    w.write_bool(n.is_visual);
    w.write_pose3d(n.local_pose);
    w.write_vec3d(n.local_scale);
    w.write_u8(n.geom_kind as u8);
    w.write_float4(n.geom_params);
    write_asset_ref(w, &n.mesh_asset);
    w.write_bool(n.has_inline_mesh);
    if n.has_inline_mesh {
        w.write_u64(n.inline_mesh.mesh_id);
        w.write_f32_vec(&n.inline_mesh.positions);
        w.write_f32_vec(&n.inline_mesh.normals);
        w.write_f32_vec(&n.inline_mesh.uvs);
        w.write_u32_vec(&n.inline_mesh.indices);
    }
    w.write_u64(n.material_id);
    w.write_u32(n.visibility_flags);
    w.write_bool(n.visible);
    w.write_bool(n.wireframe);
    w.write_bool(n.cast_shadows);
    w.write_bool(n.depth_check_enabled);
    w.write_f32(n.transparency);
    w.write_u32(n.label);
    w.write_bool(n.has_temperature);
    w.write_f32(n.temperature);
    w.write_string(&n.text_value);
    write_props(w, &n.properties);
}

fn read_node(r: &mut ByteReader<'_>) -> Option<NodeUpsert> {
    let node_id = r.read_u64()?;
    let parent_id = r.read_u64()?;
    let entity_id = r.read_u64()?;
    let name = r.read_string()?;
    let is_visual = r.read_bool()?;
    let local_pose = r.read_pose3d()?;
    let local_scale = r.read_vec3d()?;
    let geom_kind = GeometryKind::from_u8(r.read_u8()?);
    let geom_params = r.read_float4()?;
    let mesh_asset = read_asset_ref(r)?;
    let has_inline_mesh = r.read_bool()?;
    let inline_mesh = if has_inline_mesh {
        InlineMeshData {
            mesh_id: r.read_u64()?,
            positions: r.read_f32_vec()?,
            normals: r.read_f32_vec()?,
            uvs: r.read_f32_vec()?,
            indices: r.read_u32_vec()?,
        }
    } else {
        InlineMeshData::default()
    };
    Some(NodeUpsert {
        node_id,
        parent_id,
        entity_id,
        name,
        is_visual,
        local_pose,
        local_scale,
        geom_kind,
        geom_params,
        mesh_asset,
        has_inline_mesh,
        inline_mesh,
        material_id: r.read_u64()?,
        visibility_flags: r.read_u32()?,
        visible: r.read_bool()?,
        wireframe: r.read_bool()?,
        cast_shadows: r.read_bool()?,
        depth_check_enabled: r.read_bool()?,
        transparency: r.read_f32()?,
        label: r.read_u32()?,
        has_temperature: r.read_bool()?,
        temperature: r.read_f32()?,
        text_value: r.read_string()?,
        properties: read_props(r)?,
    })
}

fn write_transform(w: &mut ByteWriter, t: &TransformUpdate) {
    w.write_u64(t.node_id);
    w.write_u64(t.parent_id);
    w.write_bool(t.reparent);
    w.write_pose3d(t.local_pose);
    w.write_vec3d(t.local_scale);
    w.write_vec3f(t.linear_velocity);
    w.write_vec3f(t.angular_velocity);
}

fn read_transform(r: &mut ByteReader<'_>) -> Option<TransformUpdate> {
    Some(TransformUpdate {
        node_id: r.read_u64()?,
        parent_id: r.read_u64()?,
        reparent: r.read_bool()?,
        local_pose: r.read_pose3d()?,
        local_scale: r.read_vec3d()?,
        linear_velocity: r.read_vec3f()?,
        angular_velocity: r.read_vec3f()?,
    })
}

fn write_dynamic_geom(w: &mut ByteWriter, g: &DynamicGeometryUpsert) {
    w.write_u64(g.geom_id);
    w.write_u64(g.parent_visual_id);
    w.write_u64(g.material_id);
    w.write_u8(g.prim_type as u8);
    w.write_f32(g.line_width);
    w.write_f32_vec(&g.positions);
    w.write_f32_vec(&g.colors);
    w.write_u32_vec(&g.indices);
}

fn read_dynamic_geom(r: &mut ByteReader<'_>) -> Option<DynamicGeometryUpsert> {
    Some(DynamicGeometryUpsert {
        geom_id: r.read_u64()?,
        parent_visual_id: r.read_u64()?,
        material_id: r.read_u64()?,
        prim_type: DynamicPrimType::from_u8(r.read_u8()?),
        line_width: r.read_f32()?,
        positions: r.read_f32_vec()?,
        colors: r.read_f32_vec()?,
        indices: r.read_u32_vec()?,
    })
}

fn write_visual_flags(w: &mut ByteWriter, f: &VisualFlagsUpdate) {
    w.write_u64(f.visual_id);
    w.write_u64(f.entity_id);
    w.write_u32(f.mask_bits);
    w.write_u32(f.visibility_mask);
    w.write_bool(f.depth_check_enabled);
    w.write_bool(f.wireframe);
    w.write_bool(f.visible);
    w.write_bool(f.cast_shadows);
    w.write_f32(f.transparency_override);
    w.write_u64(f.material_id);
}

fn read_visual_flags(r: &mut ByteReader<'_>) -> Option<VisualFlagsUpdate> {
    Some(VisualFlagsUpdate {
        visual_id: r.read_u64()?,
        entity_id: r.read_u64()?,
        mask_bits: r.read_u32()?,
        visibility_mask: r.read_u32()?,
        depth_check_enabled: r.read_bool()?,
        wireframe: r.read_bool()?,
        visible: r.read_bool()?,
        cast_shadows: r.read_bool()?,
        transparency_override: r.read_f32()?,
        material_id: r.read_u64()?,
    })
}

fn write_light(w: &mut ByteWriter, l: &LightUpsert) {
    w.write_u64(l.light_id);
    w.write_u64(l.parent_id);
    w.write_string(&l.name);
    w.write_u8(l.kind as u8);
    w.write_pose3d(l.local_pose);
    w.write_vec3f(l.direction);
    w.write_float4(l.diffuse);
    w.write_float4(l.specular);
    w.write_f32(l.intensity);
    w.write_f32(l.range);
    w.write_f32(l.atten_constant);
    w.write_f32(l.atten_linear);
    w.write_f32(l.atten_quadratic);
    w.write_f32(l.spot_inner_angle);
    w.write_f32(l.spot_outer_angle);
    w.write_f32(l.spot_falloff);
    w.write_bool(l.cast_shadows);
    write_props(w, &l.properties);
}

fn read_light(r: &mut ByteReader<'_>) -> Option<LightUpsert> {
    Some(LightUpsert {
        light_id: r.read_u64()?,
        parent_id: r.read_u64()?,
        name: r.read_string()?,
        kind: LightKind::from_u8(r.read_u8()?),
        local_pose: r.read_pose3d()?,
        direction: r.read_vec3f()?,
        diffuse: r.read_float4()?,
        specular: r.read_float4()?,
        intensity: r.read_f32()?,
        range: r.read_f32()?,
        atten_constant: r.read_f32()?,
        atten_linear: r.read_f32()?,
        atten_quadratic: r.read_f32()?,
        spot_inner_angle: r.read_f32()?,
        spot_outer_angle: r.read_f32()?,
        spot_falloff: r.read_f32()?,
        cast_shadows: r.read_bool()?,
        properties: read_props(r)?,
    })
}

fn write_sensor(w: &mut ByteWriter, s: &SensorUpsert) {
    w.write_u64(s.sensor_id);
    w.write_u64(s.parent_id);
    w.write_string(&s.name);
    w.write_u8(s.kind as u8);
    w.write_bool(s.is_viewport);
    w.write_pose3d(s.local_pose);
    w.write_u32(s.width);
    w.write_u32(s.height);
    w.write_u32(s.pixel_format);
    w.write_f64(s.hfov);
    w.write_f64(s.near_clip);
    w.write_f64(s.far_clip);
    w.write_f64(s.depth_near);
    w.write_f64(s.depth_far);
    w.write_u32(s.visibility_mask);
    w.write_u32(s.output_mask);
    w.write_f64(s.h_angle_min);
    w.write_f64(s.h_angle_max);
    w.write_f64(s.v_angle_min);
    w.write_f64(s.v_angle_max);
    w.write_u32(s.h_count);
    w.write_u32(s.v_count);
    w.write_f64(s.range_min);
    w.write_f64(s.range_max);
    w.write_bool(s.has_ray_table);
    if s.has_ray_table {
        w.write_u32(s.ray_table.ray_count);
        w.write_u8(s.ray_table.max_returns);
        w.write_f32_vec(&s.ray_table.ray_dirs);
        w.write_f32_vec(&s.ray_table.ray_origins);
        w.write_i64_vec(&s.ray_table.ray_time_offsets_ns);
    }
    w.write_f32(s.thermal_min_temp);
    w.write_f32(s.thermal_max_temp);
    w.write_f32(s.thermal_resolution);
    w.write_f32(s.ambient_temp);
    w.write_u8(s.segmentation_type);
    w.write_bool(s.is_orthographic);
    write_props(w, &s.properties);
}

fn read_sensor(r: &mut ByteReader<'_>) -> Option<SensorUpsert> {
    let sensor_id = r.read_u64()?;
    let parent_id = r.read_u64()?;
    let name = r.read_string()?;
    let kind = SensorKind::from_u8(r.read_u8()?);
    let is_viewport = r.read_bool()?;
    let local_pose = r.read_pose3d()?;
    let width = r.read_u32()?;
    let height = r.read_u32()?;
    let pixel_format = r.read_u32()?;
    let hfov = r.read_f64()?;
    let near_clip = r.read_f64()?;
    let far_clip = r.read_f64()?;
    let depth_near = r.read_f64()?;
    let depth_far = r.read_f64()?;
    let visibility_mask = r.read_u32()?;
    let output_mask = r.read_u32()?;
    let h_angle_min = r.read_f64()?;
    let h_angle_max = r.read_f64()?;
    let v_angle_min = r.read_f64()?;
    let v_angle_max = r.read_f64()?;
    let h_count = r.read_u32()?;
    let v_count = r.read_u32()?;
    let range_min = r.read_f64()?;
    let range_max = r.read_f64()?;
    let has_ray_table = r.read_bool()?;
    let ray_table = if has_ray_table {
        RayTableSpec {
            ray_count: r.read_u32()?,
            max_returns: r.read_u8()?,
            ray_dirs: r.read_f32_vec()?,
            ray_origins: r.read_f32_vec()?,
            ray_time_offsets_ns: r.read_i64_vec()?,
        }
    } else {
        RayTableSpec::default()
    };
    Some(SensorUpsert {
        sensor_id,
        parent_id,
        name,
        kind,
        is_viewport,
        local_pose,
        width,
        height,
        pixel_format,
        hfov,
        near_clip,
        far_clip,
        depth_near,
        depth_far,
        visibility_mask,
        output_mask,
        h_angle_min,
        h_angle_max,
        v_angle_min,
        v_angle_max,
        h_count,
        v_count,
        range_min,
        range_max,
        has_ray_table,
        ray_table,
        thermal_min_temp: r.read_f32()?,
        thermal_max_temp: r.read_f32()?,
        thermal_resolution: r.read_f32()?,
        ambient_temp: r.read_f32()?,
        segmentation_type: r.read_u8()?,
        is_orthographic: r.read_bool()?,
        properties: read_props(r)?,
    })
}

fn write_delta_batch_body(w: &mut ByteWriter, b: &SceneDeltaBatch) {
    w.write_u64(b.client_id);
    w.write_string(&b.namespace_prefix);
    w.write_u64(b.world_epoch);
    w.write_u64(b.seq);
    w.write_f64(b.sim_time);
    w.write_bool(b.clear_namespace);
    w.write_bool(b.has_scene_config);
    if b.has_scene_config {
        write_scene_config(w, &b.scene_config);
    }

    w.write_u32(b.materials.len() as u32);
    for m in &b.materials {
        write_material(w, m);
    }

    w.write_u32(b.nodes.len() as u32);
    for n in &b.nodes {
        write_node(w, n);
    }

    w.write_u32(b.transforms.len() as u32);
    for t in &b.transforms {
        write_transform(w, t);
    }

    w.write_u32(b.lights.len() as u32);
    for l in &b.lights {
        write_light(w, l);
    }

    w.write_u32(b.sensors.len() as u32);
    for s in &b.sensors {
        write_sensor(w, s);
    }

    w.write_u32(b.dynamic_geoms.len() as u32);
    for g in &b.dynamic_geoms {
        write_dynamic_geom(w, g);
    }

    w.write_u32(b.visual_flags.len() as u32);
    for f in &b.visual_flags {
        write_visual_flags(w, f);
    }

    w.write_u64_vec(&b.destroy_nodes);
    w.write_u64_vec(&b.destroy_lights);
    w.write_u64_vec(&b.destroy_sensors);
    w.write_u64_vec(&b.destroy_materials);
    w.write_u64_vec(&b.destroy_dynamic_geoms);
}

fn read_delta_batch_body(r: &mut ByteReader<'_>) -> Option<SceneDeltaBatch> {
    let client_id = r.read_u64()?;
    let namespace_prefix = r.read_string()?;
    let world_epoch = r.read_u64()?;
    let seq = r.read_u64()?;
    let sim_time = r.read_f64()?;
    let clear_namespace = r.read_bool()?;
    let has_scene_config = r.read_bool()?;
    let scene_config = if has_scene_config {
        read_scene_config(r)?
    } else {
        SceneConfigDelta::default()
    };

    let n = r.read_u32()?;
    if n > 1_000_000 {
        return None;
    }
    let mut materials = Vec::with_capacity(n as usize);
    for _ in 0..n {
        materials.push(read_material(r)?);
    }

    let n = r.read_u32()?;
    if n > 1_000_000 {
        return None;
    }
    let mut nodes = Vec::with_capacity(n as usize);
    for _ in 0..n {
        nodes.push(read_node(r)?);
    }

    let n = r.read_u32()?;
    if n > 1_000_000 {
        return None;
    }
    let mut transforms = Vec::with_capacity(n as usize);
    for _ in 0..n {
        transforms.push(read_transform(r)?);
    }

    let n = r.read_u32()?;
    if n > 1_000_000 {
        return None;
    }
    let mut lights = Vec::with_capacity(n as usize);
    for _ in 0..n {
        lights.push(read_light(r)?);
    }

    let n = r.read_u32()?;
    if n > 1_000_000 {
        return None;
    }
    let mut sensors = Vec::with_capacity(n as usize);
    for _ in 0..n {
        sensors.push(read_sensor(r)?);
    }

    let n = r.read_u32()?;
    if n > 1_000_000 {
        return None;
    }
    let mut dynamic_geoms = Vec::with_capacity(n as usize);
    for _ in 0..n {
        dynamic_geoms.push(read_dynamic_geom(r)?);
    }

    let n = r.read_u32()?;
    if n > 1_000_000 {
        return None;
    }
    let mut visual_flags = Vec::with_capacity(n as usize);
    for _ in 0..n {
        visual_flags.push(read_visual_flags(r)?);
    }

    Some(SceneDeltaBatch {
        client_id,
        namespace_prefix,
        world_epoch,
        seq,
        sim_time,
        clear_namespace,
        has_scene_config,
        scene_config,
        materials,
        nodes,
        transforms,
        lights,
        sensors,
        dynamic_geoms,
        visual_flags,
        destroy_nodes: r.read_u64_vec()?,
        destroy_lights: r.read_u64_vec()?,
        destroy_sensors: r.read_u64_vec()?,
        destroy_materials: r.read_u64_vec()?,
        destroy_dynamic_geoms: r.read_u64_vec()?,
    })
}

// ============================================================================
// Top-level message Encode / Decode functions (all 17 types)
// ============================================================================

pub fn encode_handshake_request(m: &HandshakeRequest) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(128);
    w.begin_msg(MsgType::HandshakeRequest, 0);
    w.write_u16(m.protocol_version);
    w.write_u8(m.role as u8);
    w.write_u64(m.requested_capabilities);
    w.write_u32(m.supported_transports);
    w.write_string(&m.client_name);
    w.write_u32(m.asset_root_uris.len() as u32);
    for u in &m.asset_root_uris {
        w.write_string(u);
    }
    w.finish_msg()
}

pub fn decode_handshake_request(data: &[u8]) -> Option<HandshakeRequest> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::HandshakeRequest as u16 {
        return None;
    }
    let protocol_version = r.read_u16()?;
    let role = ClientRole::from_u8(r.read_u8()?);
    let requested_capabilities = r.read_u64()?;
    let supported_transports = r.read_u32()?;
    let client_name = r.read_string()?;
    let n_roots = r.read_u32()?;
    if n_roots > 4096 {
        return None;
    }
    let mut asset_root_uris = Vec::with_capacity(n_roots as usize);
    for _ in 0..n_roots {
        asset_root_uris.push(r.read_string()?);
    }
    Some(HandshakeRequest {
        protocol_version,
        role,
        requested_capabilities,
        supported_transports,
        client_name,
        asset_root_uris,
    })
}

pub fn encode_handshake_reply(m: &HandshakeReply) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(128);
    w.begin_msg(MsgType::HandshakeReply, 0);
    w.write_u16(m.protocol_version);
    w.write_u8(m.accepted);
    w.write_u8(m.authoritative_present);
    w.write_u64(m.client_id);
    w.write_u64(m.world_epoch);
    w.write_u64(m.capabilities_mask);
    w.write_u32(m.supported_transports);
    w.write_raw(&m.gpu_uuid);
    w.write_string(&m.backend_name);
    w.write_string(&m.error_message);
    w.finish_msg()
}

pub fn decode_handshake_reply(data: &[u8]) -> Option<HandshakeReply> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::HandshakeReply as u16 {
        return None;
    }
    let protocol_version = r.read_u16()?;
    let accepted = r.read_u8()?;
    let authoritative_present = r.read_u8()?;
    let client_id = r.read_u64()?;
    let world_epoch = r.read_u64()?;
    let capabilities_mask = r.read_u64()?;
    let supported_transports = r.read_u32()?;
    let mut gpu_uuid = [0u8; 16];
    r.read_raw(&mut gpu_uuid)?;
    let backend_name = r.read_string()?;
    let error_message = r.read_string()?;
    Some(HandshakeReply {
        protocol_version,
        accepted,
        authoritative_present,
        client_id,
        world_epoch,
        capabilities_mask,
        supported_transports,
        gpu_uuid,
        backend_name,
        error_message,
    })
}

pub fn encode_asset_blob_request(m: &AssetBlobRequest) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(64 + m.uri.len());
    w.begin_msg(MsgType::AssetBlobRequest, 0);
    w.write_u64(m.asset_id);
    w.write_string(&m.uri);
    w.finish_msg()
}

pub fn decode_asset_blob_request(data: &[u8]) -> Option<AssetBlobRequest> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::AssetBlobRequest as u16 {
        return None;
    }
    Some(AssetBlobRequest {
        asset_id: r.read_u64()?,
        uri: r.read_string()?,
    })
}

pub fn encode_asset_blob_reply(m: &AssetBlobReply) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(64 + m.data.len());
    w.begin_msg(MsgType::AssetBlobReply, 0);
    w.write_u64(m.asset_id);
    w.write_u8(m.found);
    w.write_u8(m.kind as u8);
    w.write_string(&m.extension);
    w.write_bytes(&m.data);
    w.finish_msg()
}

pub fn decode_asset_blob_reply(data: &[u8]) -> Option<AssetBlobReply> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::AssetBlobReply as u16 {
        return None;
    }
    Some(AssetBlobReply {
        asset_id: r.read_u64()?,
        found: r.read_u8()?,
        kind: AssetKind::from_u8(r.read_u8()?),
        extension: r.read_string()?,
        data: r.read_bytes()?,
    })
}

pub fn encode_scene_delta_batch(m: &SceneDeltaBatch) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(1024);
    w.begin_msg(MsgType::SceneDeltaBatch, 0);
    write_delta_batch_body(&mut w, m);
    w.finish_msg()
}

pub fn decode_scene_delta_batch(data: &[u8]) -> Option<SceneDeltaBatch> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::SceneDeltaBatch as u16 {
        return None;
    }
    read_delta_batch_body(&mut r)
}

pub fn encode_snapshot_request(m: &SnapshotRequest) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(48);
    w.begin_msg(MsgType::SnapshotRequest, 0);
    w.write_u64(m.client_id);
    w.write_u64(m.known_epoch);
    w.write_bool(m.include_assets);
    w.finish_msg()
}

pub fn decode_snapshot_request(data: &[u8]) -> Option<SnapshotRequest> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::SnapshotRequest as u16 {
        return None;
    }
    Some(SnapshotRequest {
        client_id: r.read_u64()?,
        known_epoch: r.read_u64()?,
        include_assets: r.read_bool()?,
    })
}

pub fn encode_snapshot_chunk(m: &SnapshotChunk) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(1024);
    w.begin_msg(MsgType::SnapshotChunk, 0);
    w.write_u64(m.world_epoch);
    w.write_u32(m.chunk_index);
    w.write_u32(m.total_chunks);
    write_delta_batch_body(&mut w, &m.batch);
    w.finish_msg()
}

pub fn decode_snapshot_chunk(data: &[u8]) -> Option<SnapshotChunk> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::SnapshotChunk as u16 {
        return None;
    }
    Some(SnapshotChunk {
        world_epoch: r.read_u64()?,
        chunk_index: r.read_u32()?,
        total_chunks: r.read_u32()?,
        batch: read_delta_batch_body(&mut r)?,
    })
}

pub fn encode_scene_meta_request(m: &SceneMetaRequest) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(48);
    w.begin_msg(MsgType::SceneMetaRequest, 0);
    w.write_u64(m.client_id);
    w.write_u64(m.known_epoch);
    w.write_u64(m.since_seq);
    w.finish_msg()
}

pub fn decode_scene_meta_request(data: &[u8]) -> Option<SceneMetaRequest> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::SceneMetaRequest as u16 {
        return None;
    }
    Some(SceneMetaRequest {
        client_id: r.read_u64()?,
        known_epoch: r.read_u64()?,
        since_seq: r.read_u64()?,
    })
}

pub fn encode_scene_meta_reply(m: &SceneMetaReply) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(256 + m.entries.len() * 176);
    w.begin_msg(MsgType::SceneMetaReply, 0);
    w.write_u64(m.world_epoch);
    w.write_u64(m.latest_seq);
    w.write_u8(m.authoritative_present);
    w.write_u32(m.entries.len() as u32);
    for e in &m.entries {
        w.write_u64(e.entity_id);
        w.write_u64(e.visual_id);
        w.write_u64(e.parent_id);
        w.write_string(&e.name);
        w.write_pose3d(e.world_pose);
        w.write_vec3d(e.aabb_min);
        w.write_vec3d(e.aabb_max);
        w.write_bool(e.is_visual);
        w.write_bool(e.is_light);
        w.write_bool(e.has_local_aabb);
        w.write_vec3d(e.local_aabb_min);
        w.write_vec3d(e.local_aabb_max);
    }
    w.finish_msg()
}

pub fn decode_scene_meta_reply(data: &[u8]) -> Option<SceneMetaReply> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::SceneMetaReply as u16 {
        return None;
    }
    let world_epoch = r.read_u64()?;
    let latest_seq = r.read_u64()?;
    let authoritative_present = r.read_u8()?;
    let n = r.read_u32()?;
    if n > 1_000_000 {
        return None;
    }
    let mut entries = Vec::with_capacity(n as usize);
    for _ in 0..n {
        entries.push(SceneMetaEntry {
            entity_id: r.read_u64()?,
            visual_id: r.read_u64()?,
            parent_id: r.read_u64()?,
            name: r.read_string()?,
            world_pose: r.read_pose3d()?,
            aabb_min: r.read_vec3d()?,
            aabb_max: r.read_vec3d()?,
            is_visual: r.read_bool()?,
            is_light: r.read_bool()?,
            has_local_aabb: r.read_bool()?,
            local_aabb_min: r.read_vec3d()?,
            local_aabb_max: r.read_vec3d()?,
        });
    }
    Some(SceneMetaReply {
        world_epoch,
        latest_seq,
        authoritative_present,
        entries,
    })
}

pub fn encode_ray_pick_request(m: &RayPickRequest) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(96);
    w.begin_msg(MsgType::RayPickRequest, 0);
    w.write_u64(m.client_id);
    w.write_u64(m.camera_id);
    w.write_f32(m.u);
    w.write_f32(m.v);
    w.write_u32(m.visibility_mask);
    w.write_bool(m.use_explicit_ray);
    w.write_vec3d(m.ray_origin);
    w.write_vec3d(m.ray_dir);
    w.finish_msg()
}

pub fn decode_ray_pick_request(data: &[u8]) -> Option<RayPickRequest> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::RayPickRequest as u16 {
        return None;
    }
    Some(RayPickRequest {
        client_id: r.read_u64()?,
        camera_id: r.read_u64()?,
        u: r.read_f32()?,
        v: r.read_f32()?,
        visibility_mask: r.read_u32()?,
        use_explicit_ray: r.read_bool()?,
        ray_origin: r.read_vec3d()?,
        ray_dir: r.read_vec3d()?,
    })
}

pub fn encode_ray_pick_reply(m: &RayPickReply) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(128);
    w.begin_msg(MsgType::RayPickReply, 0);
    w.write_u8(m.hit);
    w.write_u64(m.entity_id);
    w.write_u64(m.visual_id);
    w.write_f64(m.hit_pos[0]);
    w.write_f64(m.hit_pos[1]);
    w.write_f64(m.hit_pos[2]);
    w.write_f64(m.hit_normal[0]);
    w.write_f64(m.hit_normal[1]);
    w.write_f64(m.hit_normal[2]);
    w.write_f64(m.distance);
    w.write_string(&m.visual_name);
    w.finish_msg()
}

pub fn decode_ray_pick_reply(data: &[u8]) -> Option<RayPickReply> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::RayPickReply as u16 {
        return None;
    }
    Some(RayPickReply {
        hit: r.read_u8()?,
        entity_id: r.read_u64()?,
        visual_id: r.read_u64()?,
        hit_pos: [r.read_f64()?, r.read_f64()?, r.read_f64()?],
        hit_normal: [r.read_f64()?, r.read_f64()?, r.read_f64()?],
        distance: r.read_f64()?,
        visual_name: r.read_string()?,
    })
}

pub fn encode_sensor_batch_trigger(m: &SensorBatchTrigger) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(128 + m.items.len() * 80);
    w.begin_msg(MsgType::SensorBatchTrigger, 0);
    w.write_u64(m.client_id);
    w.write_u64(m.world_epoch);
    w.write_u64(m.batch_seq);
    w.write_f64(m.sim_time);
    w.write_u32(m.items.len() as u32);
    for it in &m.items {
        w.write_u64(it.sensor_id);
        w.write_pose3d(it.world_pose);
        w.write_u32(it.output_mask);
        w.write_u32(it.width);
        w.write_u32(it.height);
    }
    w.finish_msg()
}

pub fn decode_sensor_batch_trigger(data: &[u8]) -> Option<SensorBatchTrigger> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::SensorBatchTrigger as u16 {
        return None;
    }
    let client_id = r.read_u64()?;
    let world_epoch = r.read_u64()?;
    let batch_seq = r.read_u64()?;
    let sim_time = r.read_f64()?;
    let n = r.read_u32()?;
    if n > 65536 {
        return None;
    }
    let mut items = Vec::with_capacity(n as usize);
    for _ in 0..n {
        items.push(SensorTriggerItem {
            sensor_id: r.read_u64()?,
            world_pose: r.read_pose3d()?,
            output_mask: r.read_u32()?,
            width: r.read_u32()?,
            height: r.read_u32()?,
        });
    }
    Some(SensorBatchTrigger {
        client_id,
        world_epoch,
        batch_seq,
        sim_time,
        items,
    })
}

pub fn write_external_buffer_descriptor(w: &mut ByteWriter, d: &ExternalBufferDescriptor) {
    w.write_u8(d.kind as u8);
    if d.kind == BufferKind::InlineCpu {
        return;
    }
    w.write_u32(d.pool_id);
    w.write_u32(d.slot_index);
    w.write_u32(d.generation);
    w.write_u64(d.frame_seq);
    w.write_u64(d.byte_offset);
    w.write_u64(d.byte_length);
    w.write_u32(d.width);
    w.write_u32(d.height);
    w.write_u32(d.stride_bytes);
    w.write_u32(d.pixel_format);
    w.write_u32(d.iosurface_id);
    w.write_u32(d.dma_buf_fd as u32);
    w.write_u64(d.sync_timeline_val);
    w.write_string(&d.pool_name);
}

pub fn read_external_buffer_descriptor(r: &mut ByteReader) -> Option<ExternalBufferDescriptor> {
    let kind = BufferKind::from_u8(r.read_u8()?);
    if kind == BufferKind::InlineCpu {
        return Some(ExternalBufferDescriptor::default());
    }
    let pool_id = r.read_u32()?;
    let slot_index = r.read_u32()?;
    let generation = r.read_u32()?;
    let frame_seq = r.read_u64()?;
    let byte_offset = r.read_u64()?;
    let byte_length = r.read_u64()?;
    let width = r.read_u32()?;
    let height = r.read_u32()?;
    let stride_bytes = r.read_u32()?;
    let pixel_format = r.read_u32()?;
    let iosurface_id = r.read_u32()?;
    let dma_buf_fd = r.read_u32()? as i32;
    let sync_timeline_val = r.read_u64()?;
    let pool_name = r.read_string()?;
    Some(ExternalBufferDescriptor {
        kind,
        pool_id,
        slot_index,
        generation,
        frame_seq,
        byte_offset,
        byte_length,
        width,
        height,
        stride_bytes,
        pixel_format,
        iosurface_id,
        dma_buf_fd,
        sync_timeline_val,
        pool_name,
    })
}

pub fn encode_sensor_batch_result(m: &SensorBatchResult) -> Vec<u8> {
    let mut est = 44usize;
    for res in &m.results {
        est += 53
            + res.rgb_data.len()
            + res.depth_data.len() * 4
            + res.intensity_data.len() * 4
            + res.return_index_data.len()
            + res.semantic_id_data.len() * 4
            + res.thermal_data.len() * 2
            + res.rgb_buf.encoded_size()
            + res.depth_buf.encoded_size()
            + res.intensity_buf.encoded_size()
            + res.thermal_buf.encoded_size()
            + res.semantic_buf.encoded_size()
            + if (res.output_mask & SENSOR_OUT_BOUNDING_BOXES) != 0 {
                4 + res.bounding_boxes.len() * 44
            } else {
                0
            };
    }
    let mut w = ByteWriter::with_capacity(est);
    w.begin_msg(MsgType::SensorBatchResult, 0);
    w.write_u64(m.world_epoch);
    w.write_u64(m.batch_seq);
    w.write_f64(m.sim_time);
    w.write_u32(m.results.len() as u32);
    for res in &m.results {
        w.write_u64(res.sensor_id);
        w.write_u8(res.kind as u8);
        w.write_u32(res.width);
        w.write_u32(res.height);
        w.write_u32(res.output_mask);
        w.write_u32(res.pixel_format);
        w.write_f32(res.render_ms);
        w.write_bytes(&res.rgb_data);
        w.write_f32_vec(&res.depth_data);
        w.write_f32_vec(&res.intensity_data);
        w.write_bytes(&res.return_index_data);
        w.write_u32_vec(&res.semantic_id_data);
        w.write_u16_vec(&res.thermal_data);
        write_external_buffer_descriptor(&mut w, &res.rgb_buf);
        write_external_buffer_descriptor(&mut w, &res.depth_buf);
        write_external_buffer_descriptor(&mut w, &res.intensity_buf);
        write_external_buffer_descriptor(&mut w, &res.thermal_buf);
        write_external_buffer_descriptor(&mut w, &res.semantic_buf);
        if (res.output_mask & SENSOR_OUT_BOUNDING_BOXES) != 0 {
            w.write_u32(res.bounding_boxes.len() as u32);
            for bb in &res.bounding_boxes {
                w.write_u32(bb.label);
                w.write_f32(bb.center[0]);
                w.write_f32(bb.center[1]);
                w.write_f32(bb.center[2]);
                w.write_f32(bb.size[0]);
                w.write_f32(bb.size[1]);
                w.write_f32(bb.size[2]);
                w.write_f32(bb.orientation[0]);
                w.write_f32(bb.orientation[1]);
                w.write_f32(bb.orientation[2]);
                w.write_f32(bb.orientation[3]);
            }
        }
    }
    w.finish_msg()
}

pub fn decode_sensor_batch_result(data: &[u8]) -> Option<SensorBatchResult> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::SensorBatchResult as u16 {
        return None;
    }
    let world_epoch = r.read_u64()?;
    let batch_seq = r.read_u64()?;
    let sim_time = r.read_f64()?;
    let n = r.read_u32()?;
    if n > 65536 {
        return None;
    }
    let mut results = Vec::with_capacity(n as usize);
    for _ in 0..n {
        let sensor_id = r.read_u64()?;
        let kind = SensorKind::from_u8(r.read_u8()?);
        let width = r.read_u32()?;
        let height = r.read_u32()?;
        let output_mask = r.read_u32()?;
        let pixel_format = r.read_u32()?;
        let render_ms = r.read_f32()?;
        let rgb_data = r.read_bytes()?;
        let depth_data = r.read_f32_vec()?;
        let intensity_data = r.read_f32_vec()?;
        let return_index_data = r.read_bytes()?;
        let semantic_id_data = r.read_u32_vec()?;
        let thermal_data = r.read_u16_vec()?;
        let rgb_buf = read_external_buffer_descriptor(&mut r)?;
        let depth_buf = read_external_buffer_descriptor(&mut r)?;
        let intensity_buf = read_external_buffer_descriptor(&mut r)?;
        let thermal_buf = read_external_buffer_descriptor(&mut r)?;
        let semantic_buf = read_external_buffer_descriptor(&mut r)?;
        let bounding_boxes = if (output_mask & SENSOR_OUT_BOUNDING_BOXES) != 0 {
            let bcnt = r.read_u32()?;
            if bcnt > 65536 {
                return None;
            }
            let mut bbs = Vec::with_capacity(bcnt as usize);
            for _ in 0..bcnt {
                bbs.push(BoundingBoxResult {
                    label: r.read_u32()?,
                    center: [r.read_f32()?, r.read_f32()?, r.read_f32()?],
                    size: [r.read_f32()?, r.read_f32()?, r.read_f32()?],
                    orientation: [r.read_f32()?, r.read_f32()?, r.read_f32()?, r.read_f32()?],
                });
            }
            bbs
        } else {
            Vec::new()
        };
        results.push(SensorResultItem {
            sensor_id,
            kind,
            width,
            height,
            output_mask,
            pixel_format,
            render_ms,
            rgb_data,
            depth_data,
            intensity_data,
            return_index_data,
            semantic_id_data,
            thermal_data,
            rgb_buf,
            depth_buf,
            intensity_buf,
            thermal_buf,
            semantic_buf,
            bounding_boxes,
        });
    }
    Some(SensorBatchResult {
        world_epoch,
        batch_seq,
        sim_time,
        results,
    })
}

pub fn encode_viewport_config(m: &ViewportConfig) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(160);
    w.begin_msg(MsgType::ViewportConfig, 0);
    w.write_u64(m.client_id);
    w.write_u64(m.camera_id);
    w.write_u32(m.width);
    w.write_u32(m.height);
    w.write_u32(m.pixel_format);
    w.write_u32(m.requested_transport);
    w.write_u32(m.visibility_mask);
    w.write_pose3d(m.camera_pose);
    w.write_f64(m.hfov);
    w.write_f64(m.near_clip);
    w.write_f64(m.far_clip);
    w.write_bool(m.is_orthographic);
    w.write_bool(m.active);
    write_props(&mut w, &m.properties);
    w.finish_msg()
}

pub fn decode_viewport_config(data: &[u8]) -> Option<ViewportConfig> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::ViewportConfig as u16 {
        return None;
    }
    Some(ViewportConfig {
        client_id: r.read_u64()?,
        camera_id: r.read_u64()?,
        width: r.read_u32()?,
        height: r.read_u32()?,
        pixel_format: r.read_u32()?,
        requested_transport: r.read_u32()?,
        visibility_mask: r.read_u32()?,
        camera_pose: r.read_pose3d()?,
        hfov: r.read_f64()?,
        near_clip: r.read_f64()?,
        far_clip: r.read_f64()?,
        is_orthographic: r.read_bool()?,
        active: r.read_bool()?,
        properties: read_props(&mut r)?,
    })
}

pub fn encode_viewport_config_reply(m: &ViewportConfigReply) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(128);
    w.begin_msg(MsgType::ViewportConfigReply, 0);
    w.write_u8(m.ok);
    w.write_u64(m.camera_id);
    w.write_u32(m.generation);
    w.write_u32(m.width);
    w.write_u32(m.height);
    w.write_u32(m.pixel_format);
    w.write_u32(m.active_transport);
    w.write_string(&m.shm_name);
    w.write_string(&m.error_message);
    w.finish_msg()
}

pub fn decode_viewport_config_reply(data: &[u8]) -> Option<ViewportConfigReply> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::ViewportConfigReply as u16 {
        return None;
    }
    Some(ViewportConfigReply {
        ok: r.read_u8()?,
        camera_id: r.read_u64()?,
        generation: r.read_u32()?,
        width: r.read_u32()?,
        height: r.read_u32()?,
        pixel_format: r.read_u32()?,
        active_transport: r.read_u32()?,
        shm_name: r.read_string()?,
        error_message: r.read_string()?,
    })
}

pub fn encode_viewport_frame_notify(m: &ViewportFrameNotify) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(96);
    w.begin_msg(MsgType::ViewportFrameNotify, 0);
    w.write_u64(m.camera_id);
    w.write_u32(m.generation);
    w.write_u32(m.latest_slot);
    w.write_u64(m.frame_id);
    w.write_u32(m.width);
    w.write_u32(m.height);
    w.write_u32(m.pixel_format);
    w.write_f32(m.render_ms);
    w.write_f32(m.fps);
    w.write_string(&m.shm_name);
    w.finish_msg()
}

pub fn decode_viewport_frame_notify(data: &[u8]) -> Option<ViewportFrameNotify> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::ViewportFrameNotify as u16 {
        return None;
    }
    Some(ViewportFrameNotify {
        camera_id: r.read_u64()?,
        generation: r.read_u32()?,
        latest_slot: r.read_u32()?,
        frame_id: r.read_u64()?,
        width: r.read_u32()?,
        height: r.read_u32()?,
        pixel_format: r.read_u32()?,
        render_ms: r.read_f32()?,
        fps: r.read_f32()?,
        shm_name: r.read_string()?,
    })
}

pub fn encode_client_disconnect(m: &ClientDisconnect) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(48);
    w.begin_msg(MsgType::ClientDisconnect, 0);
    w.write_u64(m.client_id);
    w.write_string(&m.namespace_prefix);
    w.finish_msg()
}

pub fn decode_client_disconnect(data: &[u8]) -> Option<ClientDisconnect> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::ClientDisconnect as u16 {
        return None;
    }
    Some(ClientDisconnect {
        client_id: r.read_u64()?,
        namespace_prefix: r.read_string()?,
    })
}

pub fn encode_renderer_settings_request(m: &RendererSettingsRequest) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(MSG_HEADER_BYTES + 20);
    w.begin_msg(MsgType::RendererSettingsRequest, 0);
    w.write_u8(m.op);
    w.write_u8(m.quality_tier);
    w.write_u32(m.feature_mask);
    w.write_u32(m.feature_values);
    w.write_u8(m.has_exposure_ev);
    w.write_f32(m.exposure_ev);
    w.write_u8(m.has_ibl_intensity);
    w.write_f32(m.ibl_intensity);
    w.finish_msg()
}

pub fn decode_renderer_settings_request(data: &[u8]) -> Option<RendererSettingsRequest> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::RendererSettingsRequest as u16 {
        return None;
    }
    Some(RendererSettingsRequest {
        op: r.read_u8()?,
        quality_tier: r.read_u8()?,
        feature_mask: r.read_u32()?,
        feature_values: r.read_u32()?,
        has_exposure_ev: r.read_u8()?,
        exposure_ev: r.read_f32()?,
        has_ibl_intensity: r.read_u8()?,
        ibl_intensity: r.read_f32()?,
    })
}

pub fn encode_renderer_settings_reply(m: &RendererSettingsReply) -> Vec<u8> {
    let mut w = ByteWriter::with_capacity(MSG_HEADER_BYTES + 64);
    w.begin_msg(MsgType::RendererSettingsReply, 0);
    w.write_u8(m.ok);
    w.write_string(&m.error);
    w.write_u8(m.current.quality_tier);
    w.write_u32(m.current.enabled_features);
    w.write_u32(m.current.supported_features);
    w.write_f32(m.current.exposure_ev);
    w.write_f32(m.current.ibl_intensity);
    w.write_string(&m.current.backend_name);
    w.finish_msg()
}

pub fn decode_renderer_settings_reply(data: &[u8]) -> Option<RendererSettingsReply> {
    let mut r = ByteReader::new(data);
    let hdr = r.read_header()?;
    if hdr.msg_type != MsgType::RendererSettingsReply as u16 {
        return None;
    }
    Some(RendererSettingsReply {
        ok: r.read_u8()?,
        error: r.read_string()?,
        current: RendererSettings {
            quality_tier: r.read_u8()?,
            enabled_features: r.read_u32()?,
            supported_features: r.read_u32()?,
            exposure_ev: r.read_f32()?,
            ibl_intensity: r.read_f32()?,
            backend_name: r.read_string()?,
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_topics_parity() {
        assert_eq!(topics::prefix(""), "gz/render/v2/default");
        assert_eq!(topics::prefix("s1"), "gz/render/v2/s1");
        assert_eq!(topics::handshake_query("s1"), "gz/render/v2/s1/rpc/handshake");
        assert_eq!(topics::snapshot_query("s1"), "gz/render/v2/s1/rpc/snapshot");
        assert_eq!(topics::scene_meta_query("s1"), "gz/render/v2/s1/rpc/scene_meta");
        assert_eq!(topics::ray_pick_query("s1"), "gz/render/v2/s1/rpc/ray_pick");
        assert_eq!(topics::sensor_batch_query("s1"), "gz/render/v2/s1/rpc/sensor_batch");
        assert_eq!(topics::asset_blob_query("s1"), "gz/render/v2/s1/rpc/asset_blob");
        assert_eq!(topics::viewport_config_query("s1"), "gz/render/v2/s1/rpc/viewport_config");
        assert_eq!(
            topics::renderer_settings_query("s1"),
            "gz/render/v2/s1/rpc/renderer_settings"
        );
        assert_eq!(topics::scene_delta_pub("s1"), "gz/render/v2/s1/pub/scene_delta");
        assert_eq!(topics::client_disconnect_pub("s1"), "gz/render/v2/s1/pub/client_disconnect");
        assert_eq!(topics::viewport_notify_pub("s1", 77), "gz/render/v2/s1/pub/viewport_notify/77");
        assert_eq!(topics::viewport_notify_wildcard("s1"), "gz/render/v2/s1/pub/viewport_notify/*");
    }

    #[test]
    fn test_header_bytes_and_handshake_roundtrip() {
        let req = HandshakeRequest {
            protocol_version: PROTOCOL_VERSION_V2,
            role: ClientRole::Authoritative,
            requested_capabilities: CAP_RAY_TRACING | CAP_RAY_TABLE | CAP_AREA_LIGHTS,
            supported_transports: TRANSPORT_SHM,
            client_name: "gz_sim_server".into(),
            asset_root_uris: vec!["/models".into(), "file:///assets".into()],
        };
        let bytes = encode_handshake_request(&req);
        assert_eq!(&bytes[0..4], &PROTOCOL_MAGIC_V2.to_le_bytes());
        assert_eq!(&bytes[4..6], &PROTOCOL_VERSION_V2.to_le_bytes());
        assert_eq!(&bytes[6..8], &(MsgType::HandshakeRequest as u16).to_le_bytes());
        let payload_len = u32::from_le_bytes(bytes[12..16].try_into().unwrap()) as usize;
        assert_eq!(payload_len, bytes.len() - MSG_HEADER_BYTES);
        assert_eq!(decode_handshake_request(&bytes).unwrap(), req);

        let rep = HandshakeReply {
            protocol_version: PROTOCOL_VERSION_V2,
            accepted: 1,
            authoritative_present: 1,
            client_id: 42,
            world_epoch: 3,
            capabilities_mask: CAP_RAY_TRACING | CAP_RAY_TABLE | CAP_HDRI_SKY,
            supported_transports: TRANSPORT_SHM,
            gpu_uuid: [7u8; 16],
            backend_name: "gz_bevy_renderer(v2)".into(),
            error_message: String::new(),
        };
        let rep_bytes = encode_handshake_reply(&rep);
        assert_eq!(decode_handshake_reply(&rep_bytes).unwrap(), rep);
    }

    #[test]
    fn test_delta_batch_full_roundtrip() {
        let mut batch = SceneDeltaBatch {
            client_id: 2,
            namespace_prefix: "world".into(),
            world_epoch: 5,
            seq: 9,
            sim_time: 1.25,
            clear_namespace: true,
            has_scene_config: true,
            scene_config: SceneConfigDelta {
                has_ambient: true,
                ambient: [0.3, 0.35, 0.4, 1.0],
                has_background: true,
                background: [0.1, 0.2, 0.3, 1.0],
                has_sky: true,
                sky_enabled: 1,
                properties: vec![
                    PropertyKV {
                        key: props::HDRI_URI.into(),
                        value: PropertyValue::String("/tmp/sky.hdr".into()),
                    },
                    PropertyKV {
                        key: props::EXPOSURE_EV.into(),
                        value: PropertyValue::Float32(9.7),
                    },
                    PropertyKV {
                        key: "flag".into(),
                        value: PropertyValue::Bool(true),
                    },
                    PropertyKV {
                        key: "count".into(),
                        value: PropertyValue::Int64(-42),
                    },
                    PropertyKV {
                        key: "dval".into(),
                        value: PropertyValue::Float64(3.14159),
                    },
                    PropertyKV {
                        key: "v2".into(),
                        value: PropertyValue::Vec2f([1.0, 2.0]),
                    },
                    PropertyKV {
                        key: "v3".into(),
                        value: PropertyValue::Vec3f([1.0, 2.0, 3.0]),
                    },
                    PropertyKV {
                        key: "v4".into(),
                        value: PropertyValue::Vec4f([1.0, 2.0, 3.0, 4.0]),
                    },
                    PropertyKV {
                        key: "raw".into(),
                        value: PropertyValue::Bytes(vec![1, 2, 3, 4]),
                    },
                ],
            },
            ..Default::default()
        };

        let mut mat = MaterialUpsert::default();
        mat.material_id = 11;
        mat.name = "car_paint".into();
        mat.metallic = 0.8;
        mat.roughness = 0.2;
        mat.properties.push(PropertyKV {
            key: props::CLEARCOAT.into(),
            value: PropertyValue::Float32(0.9),
        });
        batch.materials.push(mat);

        let mut node = NodeUpsert::default();
        node.node_id = 21;
        node.entity_id = 100;
        node.name = "helmet".into();
        node.is_visual = true;
        node.geom_kind = GeometryKind::MeshInline;
        node.has_inline_mesh = true;
        node.inline_mesh = InlineMeshData {
            mesh_id: 99,
            positions: vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            normals: vec![0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0],
            uvs: vec![0.0, 0.0, 1.0, 0.0, 0.0, 1.0],
            indices: vec![0, 1, 2],
        };
        node.label = 7;
        node.has_temperature = true;
        node.temperature = 310.5;
        batch.nodes.push(node);

        batch.transforms.push(TransformUpdate {
            node_id: 21,
            parent_id: 0,
            reparent: false,
            local_pose: Pose3d {
                px: 1.0,
                py: 2.0,
                pz: 3.0,
                qx: 0.0,
                qy: 0.0,
                qz: 0.0,
                qw: 1.0,
            },
            local_scale: Vec3d {
                x: 1.0,
                y: 1.0,
                z: 1.0,
            },
            linear_velocity: Vec3f {
                x: 0.5,
                y: 0.0,
                z: 0.0,
            },
            angular_velocity: Vec3f {
                x: 0.0,
                y: 0.0,
                z: 0.1,
            },
        });

        let mut light = LightUpsert::default();
        light.light_id = 31;
        light.kind = LightKind::RectArea;
        light.properties.push(PropertyKV {
            key: props::AREA_WIDTH.into(),
            value: PropertyValue::Float32(2.5),
        });
        batch.lights.push(light);

        let mut sensor = SensorUpsert::default();
        sensor.sensor_id = 41;
        sensor.kind = SensorKind::GpuRays;
        sensor.has_ray_table = true;
        sensor.ray_table = RayTableSpec {
            ray_count: 2,
            max_returns: 2,
            ray_dirs: vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            ray_origins: vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.1],
            ray_time_offsets_ns: vec![0, -500_000],
        };
        batch.sensors.push(sensor);

        batch.dynamic_geoms.push(DynamicGeometryUpsert {
            geom_id: 51,
            parent_visual_id: 21,
            material_id: 0,
            prim_type: DynamicPrimType::Lines,
            line_width: 2.0,
            positions: vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            colors: vec![1.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0],
            indices: vec![0, 1],
        });

        batch.visual_flags.push(VisualFlagsUpdate {
            visual_id: 21,
            entity_id: 100,
            mask_bits: VISUAL_FLAG_TRANSPARENCY | VISUAL_FLAG_WIREFRAME,
            wireframe: true,
            transparency_override: 0.5,
            ..Default::default()
        });

        batch.destroy_nodes.push(999);
        batch.destroy_lights.push(888);
        batch.destroy_sensors.push(777);
        batch.destroy_materials.push(666);
        batch.destroy_dynamic_geoms.push(555);

        let encoded = encode_scene_delta_batch(&batch);
        assert_eq!(decode_scene_delta_batch(&encoded).unwrap(), batch);

        let chunk = SnapshotChunk {
            world_epoch: 5,
            chunk_index: 0,
            total_chunks: 1,
            batch: batch.clone(),
        };
        let chunk_bytes = encode_snapshot_chunk(&chunk);
        assert_eq!(decode_snapshot_chunk(&chunk_bytes).unwrap(), chunk);
    }

    #[test]
    fn test_all_rpc_and_notify_roundtrip() {
        let ab_req = AssetBlobRequest {
            asset_id: hash_asset_uri64("model://box/mesh.glb"),
            uri: "model://box/mesh.glb".into(),
        };
        assert_eq!(
            decode_asset_blob_request(&encode_asset_blob_request(&ab_req)).unwrap(),
            ab_req
        );

        let ab_rep = AssetBlobReply {
            asset_id: ab_req.asset_id,
            found: 1,
            kind: AssetKind::MeshGltf,
            extension: ".glb".into(),
            data: vec![0x67, 0x6C, 0x54, 0x46],
        };
        assert_eq!(
            decode_asset_blob_reply(&encode_asset_blob_reply(&ab_rep)).unwrap(),
            ab_rep
        );

        let sr = SnapshotRequest {
            client_id: 3,
            known_epoch: 1,
            include_assets: true,
        };
        assert_eq!(
            decode_snapshot_request(&encode_snapshot_request(&sr)).unwrap(),
            sr
        );

        let sm_req = SceneMetaRequest {
            client_id: 3,
            known_epoch: 1,
            since_seq: 10,
        };
        assert_eq!(
            decode_scene_meta_request(&encode_scene_meta_request(&sm_req)).unwrap(),
            sm_req
        );

        let sm_rep = SceneMetaReply {
            world_epoch: 2,
            latest_seq: 15,
            authoritative_present: 1,
            entries: vec![SceneMetaEntry {
                entity_id: 100,
                visual_id: 11,
                parent_id: 0,
                name: "target_box".into(),
                world_pose: Pose3d {
                    px: 1.0,
                    py: 2.0,
                    pz: 0.5,
                    qx: 0.0,
                    qy: 0.0,
                    qz: 0.0,
                    qw: 1.0,
                },
                aabb_min: Vec3d { x: 0.5, y: 1.5, z: 0.0 },
                aabb_max: Vec3d { x: 1.5, y: 2.5, z: 1.0 },
                is_visual: true,
                is_light: false,
                has_local_aabb: true,
                local_aabb_min: Vec3d { x: -0.5, y: -0.5, z: -0.5 },
                local_aabb_max: Vec3d { x: 0.5, y: 0.5, z: 0.5 },
            }],
        };
        assert_eq!(
            decode_scene_meta_reply(&encode_scene_meta_reply(&sm_rep)).unwrap(),
            sm_rep
        );

        let rp_req = RayPickRequest {
            client_id: 3,
            camera_id: 77,
            u: 0.25,
            v: 0.75,
            visibility_mask: GZ_VISIBILITY_ALL,
            use_explicit_ray: true,
            ray_origin: Vec3d { x: 4.0, y: 0.0, z: 0.5 },
            ray_dir: Vec3d { x: -1.0, y: 0.0, z: 0.0 },
        };
        assert_eq!(
            decode_ray_pick_request(&encode_ray_pick_request(&rp_req)).unwrap(),
            rp_req
        );

        let rp_rep = RayPickReply {
            hit: 1,
            entity_id: 100,
            visual_id: 11,
            hit_pos: [0.5, 0.0, 0.5],
            hit_normal: [1.0, 0.0, 0.0],
            distance: 3.5,
            visual_name: "target_box".into(),
        };
        assert_eq!(
            decode_ray_pick_reply(&encode_ray_pick_reply(&rp_rep)).unwrap(),
            rp_rep
        );

        let sbt = SensorBatchTrigger {
            client_id: 1,
            world_epoch: 2,
            batch_seq: 9,
            sim_time: 0.25,
            items: vec![SensorTriggerItem {
                sensor_id: 30,
                world_pose: Pose3d::default(),
                output_mask: SENSOR_OUT_RGB | SENSOR_OUT_DEPTH,
                width: 320,
                height: 240,
            }],
        };
        assert_eq!(
            decode_sensor_batch_trigger(&encode_sensor_batch_trigger(&sbt)).unwrap(),
            sbt
        );

        let sbr = SensorBatchResult {
            world_epoch: 2,
            batch_seq: 9,
            sim_time: 0.25,
            results: vec![SensorResultItem {
                sensor_id: 30,
                kind: SensorKind::GpuRays,
                width: 2,
                height: 1,
                output_mask: SENSOR_OUT_DEPTH | SENSOR_OUT_INTENSITY | SENSOR_OUT_RETURN_INDEX | SENSOR_OUT_SEMANTIC_ID,
                pixel_format: PF_FLOAT32_RGB,
                render_ms: 0.42,
                rgb_data: vec![1, 2, 3],
                depth_data: vec![1.5, f32::INFINITY],
                intensity_data: vec![0.8, 0.0],
                return_index_data: vec![0, 0],
                semantic_id_data: vec![7, 0],
                thermal_data: vec![30000, 34000],
                rgb_buf: ExternalBufferDescriptor {
                    kind: BufferKind::IosurfaceRing,
                    pool_id: 42,
                    slot_index: 2,
                    generation: 3,
                    frame_seq: 99,
                    byte_offset: 16384,
                    byte_length: 640 * 480 * 3,
                    width: 640,
                    height: 480,
                    stride_bytes: 640 * 3,
                    pixel_format: PF_R8G8B8,
                    iosurface_id: 12345,
                    dma_buf_fd: -1,
                    sync_timeline_val: 99,
                    pool_name: String::new(),
                },
                depth_buf: ExternalBufferDescriptor {
                    kind: BufferKind::PosixShmRing,
                    pool_id: 43,
                    slot_index: 1,
                    generation: 1,
                    frame_seq: 100,
                    byte_offset: 32768,
                    byte_length: 640 * 480 * 4,
                    width: 640,
                    height: 480,
                    stride_bytes: 640 * 4,
                    pixel_format: PF_FLOAT32_R,
                    iosurface_id: 0,
                    dma_buf_fd: -1,
                    sync_timeline_val: 100,
                    pool_name: "/gz_sb_deadbeef_30_1".into(),
                },
                intensity_buf: ExternalBufferDescriptor::default(),
                thermal_buf: ExternalBufferDescriptor::default(),
                semantic_buf: ExternalBufferDescriptor::default(),
                bounding_boxes: Vec::new(),
            }],
        };
        let encoded_sbr = encode_sensor_batch_result(&sbr);
        // Verify exact EncodedSize parity with RemoteProtocol.hh (1 byte InlineCpu, 73 + name bytes External)
        assert_eq!(sbr.results[0].rgb_buf.encoded_size(), 73);
        assert_eq!(
            sbr.results[0].depth_buf.encoded_size(),
            73 + "/gz_sb_deadbeef_30_1".len()
        );
        assert_eq!(sbr.results[0].intensity_buf.encoded_size(), 1);
        assert_eq!(decode_sensor_batch_result(&encoded_sbr).unwrap(), sbr);

        let vp_cfg = ViewportConfig {
            client_id: 2,
            camera_id: 77,
            width: 640,
            height: 480,
            pixel_format: 0,
            requested_transport: TRANSPORT_SHM,
            visibility_mask: 0xFFFF_FFFF,
            camera_pose: Pose3d::default(),
            hfov: 1.0472,
            near_clip: 0.05,
            far_clip: 200.0,
            is_orthographic: false,
            active: true,
            properties: vec![PropertyKV {
                key: props::EXPOSURE_EV.into(),
                value: PropertyValue::Float32(9.5),
            }],
        };
        assert_eq!(
            decode_viewport_config(&encode_viewport_config(&vp_cfg)).unwrap(),
            vp_cfg
        );

        let vp_rep = ViewportConfigReply {
            ok: 1,
            camera_id: 77,
            generation: 2,
            width: 640,
            height: 480,
            pixel_format: 0,
            active_transport: TRANSPORT_SHM,
            shm_name: "/gz_vp_1234abcd_77_2".into(),
            error_message: String::new(),
        };
        assert_eq!(
            decode_viewport_config_reply(&encode_viewport_config_reply(&vp_rep)).unwrap(),
            vp_rep
        );

        let vp_n = ViewportFrameNotify {
            camera_id: 77,
            generation: 2,
            latest_slot: 1,
            frame_id: 123,
            width: 640,
            height: 480,
            pixel_format: 0,
            render_ms: 4.5,
            fps: 60.0,
            shm_name: "/gz_vp_1234abcd_77_2".into(),
        };
        assert_eq!(
            decode_viewport_frame_notify(&encode_viewport_frame_notify(&vp_n)).unwrap(),
            vp_n
        );

        let dc = ClientDisconnect {
            client_id: 2,
            namespace_prefix: "gui/2".into(),
        };
        assert_eq!(
            decode_client_disconnect(&encode_client_disconnect(&dc)).unwrap(),
            dc
        );

        let rs_req = RendererSettingsRequest {
            op: RENDERER_OP_SET_FEATURES,
            quality_tier: 3,
            feature_mask: FEATURE_IBL | FEATURE_SSAO | FEATURE_GI,
            feature_values: FEATURE_IBL | FEATURE_GI,
            has_exposure_ev: 1,
            exposure_ev: 10.25,
            has_ibl_intensity: 1,
            ibl_intensity: 1200.0,
        };
        let rs_req_bytes = encode_renderer_settings_request(&rs_req);
        // Exact 16-byte header + 20-byte fixed payload matching RemoteProtocol.hh
        assert_eq!(rs_req_bytes.len(), MSG_HEADER_BYTES + 20);
        assert_eq!(
            &rs_req_bytes[6..8],
            &(MsgType::RendererSettingsRequest as u16).to_le_bytes()
        );
        assert_eq!(rs_req_bytes[16], RENDERER_OP_SET_FEATURES);
        assert_eq!(rs_req_bytes[17], 3);
        assert_eq!(
            u32::from_le_bytes(rs_req_bytes[18..22].try_into().unwrap()),
            FEATURE_IBL | FEATURE_SSAO | FEATURE_GI
        );
        assert_eq!(
            u32::from_le_bytes(rs_req_bytes[22..26].try_into().unwrap()),
            FEATURE_IBL | FEATURE_GI
        );
        assert_eq!(rs_req_bytes[26], 1);
        assert_eq!(
            f32::from_le_bytes(rs_req_bytes[27..31].try_into().unwrap()),
            10.25
        );
        assert_eq!(rs_req_bytes[31], 1);
        assert_eq!(
            f32::from_le_bytes(rs_req_bytes[32..36].try_into().unwrap()),
            1200.0
        );
        assert_eq!(decode_renderer_settings_request(&rs_req_bytes).unwrap(), rs_req);

        let rs_rep = RendererSettingsReply {
            ok: 1,
            error: String::new(),
            current: RendererSettings {
                quality_tier: 3,
                enabled_features: FEATURE_IBL | FEATURE_AGX | FEATURE_SHADOWS | FEATURE_GI,
                supported_features: FEATURE_ALL_BEVY,
                exposure_ev: 10.25,
                ibl_intensity: 1200.0,
                backend_name: "Bevy 0.20".into(),
            },
        };
        let rs_rep_bytes = encode_renderer_settings_reply(&rs_rep);
        assert_eq!(
            &rs_rep_bytes[6..8],
            &(MsgType::RendererSettingsReply as u16).to_le_bytes()
        );
        assert_eq!(decode_renderer_settings_reply(&rs_rep_bytes).unwrap(), rs_rep);
    }

    #[test]
    fn test_shared_array_buffer_descriptor_wire_parity() {
        assert_eq!(BufferKind::SharedArrayBuffer as u8, 5);
        assert_eq!(BufferKind::from_u8(5), BufferKind::SharedArrayBuffer);

        let desc = ExternalBufferDescriptor {
            kind: BufferKind::SharedArrayBuffer,
            pool_id: 7,
            generation: 2,
            slot_index: 1,
            frame_seq: 42,
            byte_offset: 256 + 4096 + 64,
            byte_length: 640 * 480 * 4,
            width: 640,
            height: 480,
            stride_bytes: 2560,
            pixel_format: PF_R8G8B8A8,
            iosurface_id: 0,
            dma_buf_fd: -1,
            sync_timeline_val: 0,
            pool_name: "sab:65536:524288".into(),
        };
        assert!(desc.is_external());

        let batch = SensorBatchResult {
            world_epoch: 3,
            batch_seq: 19,
            sim_time: 1.25,
            results: vec![SensorResultItem {
                sensor_id: 99,
                kind: SensorKind::RgbdCamera,
                width: 640,
                height: 480,
                output_mask: SENSOR_OUT_RGBA | SENSOR_OUT_DEPTH,
                pixel_format: PF_R8G8B8A8,
                render_ms: 2.35,
                rgb_buf: desc,
                ..Default::default()
            }],
        };
        let wire = encode_sensor_batch_result(&batch);
        let dec = decode_sensor_batch_result(&wire).expect("decode SAB SensorBatchResult");
        assert_eq!(dec, batch);
        assert_eq!(dec.results[0].rgb_buf.kind, BufferKind::SharedArrayBuffer);
        assert_eq!(dec.results[0].rgb_buf.pool_name, "sab:65536:524288");
    }

    #[test]
    fn test_inproc_heap_descriptor_wire_parity() {
        assert_eq!(BufferKind::InProcHeap as u8, 6);
        assert_eq!(BufferKind::from_u8(6), BufferKind::InProcHeap);

        let desc = ExternalBufferDescriptor {
            kind: BufferKind::InProcHeap,
            pool_id: 12,
            generation: 1,
            slot_index: 2,
            frame_seq: 99,
            byte_offset: 16384 + 2 * 65536,
            byte_length: 320 * 240 * 4,
            width: 320,
            height: 240,
            stride_bytes: 1280,
            pixel_format: PF_R8G8B8A8,
            iosurface_id: 0,
            dma_buf_fd: -1,
            sync_timeline_val: 99,
            pool_name: "inproc:12:278528".into(),
        };
        assert!(desc.is_external());

        let batch = SensorBatchResult {
            world_epoch: 1,
            batch_seq: 7,
            sim_time: 0.5,
            results: vec![SensorResultItem {
                sensor_id: 42,
                kind: SensorKind::Camera,
                width: 320,
                height: 240,
                output_mask: SENSOR_OUT_RGBA,
                pixel_format: PF_R8G8B8A8,
                render_ms: 1.1,
                rgb_buf: desc,
                ..Default::default()
            }],
        };
        let wire = encode_sensor_batch_result(&batch);
        let dec = decode_sensor_batch_result(&wire).expect("decode InProcHeap SensorBatchResult");
        assert_eq!(dec, batch);
        assert_eq!(dec.results[0].rgb_buf.kind, BufferKind::InProcHeap);
        assert_eq!(dec.results[0].rgb_buf.pool_name, "inproc:12:278528");
    }

    #[test]
    fn test_bounding_box_result_wire_roundtrip_and_compat() {
        // 1. When SENSOR_OUT_BOUNDING_BOXES is unset, 0 extra bytes are emitted (strict backward compat)
        let base_item = SensorResultItem {
            sensor_id: 50,
            kind: SensorKind::Camera,
            width: 4,
            height: 4,
            output_mask: SENSOR_OUT_RGB,
            pixel_format: PF_R8G8B8,
            ..Default::default()
        };
        let mut with_ignored_boxes = base_item.clone();
        with_ignored_boxes.bounding_boxes = vec![BoundingBoxResult {
            label: 9,
            center: [1.0, 2.0, -3.0],
            size: [0.5, 0.6, 0.7],
            orientation: [0.0, 0.0, 0.0, 1.0],
        }];
        let enc_no_flag_empty = encode_sensor_batch_result(&SensorBatchResult {
            world_epoch: 1,
            batch_seq: 1,
            sim_time: 0.1,
            results: vec![base_item.clone()],
        });
        let enc_no_flag_extra = encode_sensor_batch_result(&SensorBatchResult {
            world_epoch: 1,
            batch_seq: 1,
            sim_time: 0.1,
            results: vec![with_ignored_boxes],
        });
        assert_eq!(enc_no_flag_empty, enc_no_flag_extra);
        let dec_empty = decode_sensor_batch_result(&enc_no_flag_empty).unwrap();
        assert!(dec_empty.results[0].bounding_boxes.is_empty());

        // 2. When SENSOR_OUT_BOUNDING_BOXES is set, exact 4 + count * 44 bytes are appended
        let bbox_item = SensorResultItem {
            sensor_id: 51,
            kind: SensorKind::BoundingBoxCamera,
            width: 640,
            height: 480,
            output_mask: SENSOR_OUT_BOUNDING_BOXES,
            pixel_format: PF_UNKNOWN,
            bounding_boxes: vec![
                BoundingBoxResult {
                    label: 7,
                    center: [320.5, 240.0, 0.0],
                    size: [100.0, 80.0, 0.0],
                    orientation: [0.0, 0.0, 0.0, 1.0],
                },
                BoundingBoxResult {
                    label: 42,
                    center: [0.25, -0.5, -4.0],
                    size: [2.0, 1.0, 1.5],
                    orientation: [0.0, 0.70710677, 0.0, 0.70710677],
                },
            ],
            ..Default::default()
        };
        let empty_bbox_item = SensorResultItem {
            bounding_boxes: Vec::new(),
            ..bbox_item.clone()
        };
        let enc_two = encode_sensor_batch_result(&SensorBatchResult {
            world_epoch: 3,
            batch_seq: 12,
            sim_time: 1.5,
            results: vec![bbox_item.clone()],
        });
        let enc_zero = encode_sensor_batch_result(&SensorBatchResult {
            world_epoch: 3,
            batch_seq: 12,
            sim_time: 1.5,
            results: vec![empty_bbox_item],
        });
        assert_eq!(enc_two.len() - enc_zero.len(), 2 * 44);
        assert_eq!(enc_zero.len() - enc_no_flag_empty.len(), 4);

        let dec = decode_sensor_batch_result(&enc_two).unwrap();
        assert_eq!(dec.results.len(), 1);
        assert_eq!(dec.results[0].bounding_boxes, bbox_item.bounding_boxes);
    }
}
