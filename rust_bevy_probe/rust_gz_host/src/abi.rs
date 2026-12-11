use std::ffi::{c_char, CStr, CString};
use std::fmt;
use std::path::Path;

use libloading::Library;

/// Stable simulation entity ID matching `gz::sim::Entity` (0 = kNullEntity).
pub type GzEntityId = u64;

/// Opaque C handle owning the real `gz::sim::Server` and `BevyBridgeSystem`.
pub enum RealBridgeHandle {}

/// Entity classification constants matching `GzEntityKind` in `gz_real_bridge_abi.h`.
pub const GZ_ENTITY_OTHER: u32 = 0;
pub const GZ_ENTITY_MODEL: u32 = 1;
pub const GZ_ENTITY_LINK: u32 = 2;
pub const GZ_ENTITY_JOINT: u32 = 3;
pub const GZ_ENTITY_COLLISION: u32 = 4;
pub const GZ_ENTITY_SENSOR: u32 = 5;

/// Opt-in sensor subscription kinds matching `GzSubscriptionKind` in `gz_real_bridge_abi.h`.
pub const GZ_SUB_CONTACT: u32 = 1;
pub const GZ_SUB_JOINT_WRENCH: u32 = 2;

/// Status returned by all fallible C ABI bridge calls (`gz_real_bridge_abi.h`).
/// `code == 0` indicates OK. Non-null `error_msg` is bridge-owned and MUST NEVER be freed.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct GzStatus {
    pub code: i32,
    pub error_msg: *const c_char,
}

/// Discovered entity descriptor (32 bytes on 64-bit).
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct EntityDesc {
    pub entity: GzEntityId,
    pub parent_entity: GzEntityId,
    pub entity_kind: u32,
    pub _pad: u32,
    pub name: *const c_char,
}

/// Owned Rust copy of `EntityDesc` (no borrowing of bridge C string pointers).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OwnedEntityDesc {
    pub entity: u64,
    pub parent_entity: u64,
    pub entity_kind: u32,
    pub name: String,
}

/// Opt-in sensor subscription descriptor (16 bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SensorSubDesc {
    pub entity: u64,
    pub kind: u32,
    pub _pad: u32,
}

/// Pose delta (64 bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseDelta {
    pub entity: u64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub qw: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
}

/// 6-DOF velocity delta (56 bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VelocityDelta {
    pub entity: u64,
    pub vx: f64,
    pub vy: f64,
    pub vz: f64,
    pub wx: f64,
    pub wy: f64,
    pub wz: f64,
}

/// Multi-DOF joint slab header (24 bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JointSlabHeader {
    pub entity: u64,
    pub pos_off: u32,
    pub pos_len: u32,
    pub vel_off: u32,
    pub vel_len: u32,
}

/// Joint command delta (32 bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointCmdDelta {
    pub entity: u64,
    pub force: f64,
    pub vel: f64,
    pub has_force: u8,
    pub has_vel: u8,
    pub _pad: [u8; 6],
}

/// Opt-in joint transmitted wrench delta (56 bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WrenchDelta {
    pub entity: u64,
    pub fx: f64,
    pub fy: f64,
    pub fz: f64,
    pub tx: f64,
    pub ty: f64,
    pub tz: f64,
}

/// Opt-in contact pair header (32 bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ContactHeader {
    pub sensor_entity: u64,
    pub col1_entity: u64,
    pub col2_entity: u64,
    pub point_offset: u32,
    pub point_count: u32,
}

/// Contact point sample (104 bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactPoint {
    pub px: f64,
    pub py: f64,
    pub pz: f64,
    pub nx: f64,
    pub ny: f64,
    pub nz: f64,
    pub depth: f64,
    pub fx: f64,
    pub fy: f64,
    pub fz: f64,
    pub tx: f64,
    pub ty: f64,
    pub tz: f64,
}

/// Per-step timing telemetry returned by `gz_real_bridge_run_once` (48 bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StepStats {
    pub sim_time: f64,
    pub dt: f64,
    pub iterations: u64,
    pub cpp_extract_ns: u64,
    pub cpp_inject_ns: u64,
    pub run_once_ns: u64,
}

/// Extended creation options matching `RealBridgeOptions` in `gz_real_bridge_abi.h` (32 bytes).
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct RealBridgeOptions {
    pub struct_size: u32,
    pub strip_physics: u8,
    pub apply_commands_with_physics: u8,
    pub start_paused: u8,
    pub _pad: u8,
    pub sdf_path: *const c_char,
    pub render_engine: *const c_char,
    pub strip_plugin_substr: *const c_char,
}

/// High-level safe configuration for `RealBridgeLib::load_and_create_ex`.
#[derive(Debug, Clone)]
pub struct RealBridgeCreateConfig<'a> {
    pub sdf_path: &'a Path,
    pub render_engine: Option<&'a str>,
    pub strip_physics: bool,
    pub apply_commands_with_physics: bool,
    pub start_paused: bool,
    pub strip_plugin_substr: Option<&'a str>,
}

/// Owned Rust error copied immediately from a non-zero `GzStatus` or loader failure.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BridgeError {
    pub code: i32,
    pub message: String,
}

impl fmt::Display for BridgeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "code={} msg={}", self.code, self.message)
    }
}

impl std::error::Error for BridgeError {}

/// Immediately converts `GzStatus` into `Result<(), BridgeError>`, copying `error_msg`
/// into an owned Rust `String` without freeing the bridge-owned pointer.
pub fn check_status(status: GzStatus) -> Result<(), BridgeError> {
    if status.code == 0 {
        return Ok(());
    }
    let message = if status.error_msg.is_null() {
        format!("unknown C++ real bridge error (code {})", status.code)
    } else {
        // SAFETY: Non-null `error_msg` is a bridge-owned NUL-terminated C string valid
        // until the next call on this bridge handle. Copied immediately; never freed.
        unsafe { CStr::from_ptr(status.error_msg) }
            .to_string_lossy()
            .into_owned()
    };
    Err(BridgeError {
        code: status.code,
        message,
    })
}

type FnCreateEx =
    unsafe extern "C" fn(*const RealBridgeOptions, *mut *mut RealBridgeHandle) -> GzStatus;
type FnDestroy = unsafe extern "C" fn(*mut RealBridgeHandle);
type FnIsPaused = unsafe extern "C" fn(*mut RealBridgeHandle, *mut u8) -> GzStatus;
type FnGetEntities =
    unsafe extern "C" fn(*mut RealBridgeHandle, *mut *const EntityDesc, *mut usize) -> GzStatus;
type FnGetSubscriptions =
    unsafe extern "C" fn(*mut RealBridgeHandle, *mut *const SensorSubDesc, *mut usize) -> GzStatus;
type FnStagePoses =
    unsafe extern "C" fn(*mut RealBridgeHandle, *const PoseDelta, usize) -> GzStatus;
type FnStageVelocities =
    unsafe extern "C" fn(*mut RealBridgeHandle, *const VelocityDelta, usize) -> GzStatus;
type FnStageJointCmds =
    unsafe extern "C" fn(*mut RealBridgeHandle, *const JointCmdDelta, usize) -> GzStatus;
type FnStageWrenches =
    unsafe extern "C" fn(*mut RealBridgeHandle, *const WrenchDelta, usize) -> GzStatus;
type FnStageContacts = unsafe extern "C" fn(
    *mut RealBridgeHandle,
    *const ContactHeader,
    usize,
    *const ContactPoint,
    usize,
) -> GzStatus;
type FnRunOnce = unsafe extern "C" fn(*mut RealBridgeHandle, *mut StepStats) -> GzStatus;
type FnPullPoses =
    unsafe extern "C" fn(*mut RealBridgeHandle, *mut *const PoseDelta, *mut usize) -> GzStatus;
type FnPullVelocities =
    unsafe extern "C" fn(*mut RealBridgeHandle, *mut *const VelocityDelta, *mut usize) -> GzStatus;
type FnPullJoints = unsafe extern "C" fn(
    *mut RealBridgeHandle,
    *mut *const JointSlabHeader,
    *mut usize,
    *mut *const f64,
    *mut usize,
) -> GzStatus;
type FnPullWrenches =
    unsafe extern "C" fn(*mut RealBridgeHandle, *mut *const WrenchDelta, *mut usize) -> GzStatus;
type FnPullContacts = unsafe extern "C" fn(
    *mut RealBridgeHandle,
    *mut *const ContactHeader,
    *mut usize,
    *mut *const ContactPoint,
    *mut usize,
) -> GzStatus;

struct RealBridgeFns {
    create_ex: FnCreateEx,
    destroy: FnDestroy,
    is_paused: FnIsPaused,
    get_entities: FnGetEntities,
    get_subscriptions: FnGetSubscriptions,
    stage_poses: FnStagePoses,
    stage_velocities: FnStageVelocities,
    stage_joint_cmds: FnStageJointCmds,
    stage_wrenches: FnStageWrenches,
    stage_contacts: FnStageContacts,
    run_once: FnRunOnce,
    pull_poses: FnPullPoses,
    pull_velocities: FnPullVelocities,
    pull_joints: FnPullJoints,
    pull_wrenches: FnPullWrenches,
    pull_contacts: FnPullContacts,
}

unsafe fn resolve_symbol<T: Copy>(lib: &Library, symbol: &[u8]) -> Result<T, BridgeError> {
    let sym = lib.get::<T>(symbol).map_err(|e| BridgeError {
        code: -1,
        message: format!(
            "failed to resolve symbol '{}': {}",
            String::from_utf8_lossy(symbol).trim_end_matches('\0'),
            e
        ),
    })?;
    Ok(*sym)
}

fn to_cstring(field: &str, value: &str) -> Result<CString, BridgeError> {
    CString::new(value).map_err(|e| BridgeError {
        code: -1,
        message: format!("invalid NUL byte in '{}': {}", field, e),
    })
}

/// Safe Rust wrapper around lazily loaded `libgz_real_bevy_bridge.{dylib,so}`.
pub struct RealBridgeLib {
    lib: Option<Library>,
    fns: RealBridgeFns,
    handle: *mut RealBridgeHandle,
}

// SAFETY: `RealBridgeLib` lives in a Bevy `Resource` accessed exclusively via `ResMut`
// on strictly sequential `SimStep` systems.
unsafe impl Send for RealBridgeLib {}
unsafe impl Sync for RealBridgeLib {}

impl RealBridgeLib {
    /// Dynamically opens `libgz_real_bevy_bridge`, resolves all C ABI symbols, and
    /// initializes a real `gz::sim::Server` using `gz_real_bridge_create_ex`.
    pub fn load_and_create_ex(
        bridge_lib_path: &Path,
        cfg: &RealBridgeCreateConfig<'_>,
    ) -> Result<Self, BridgeError> {
        // SAFETY: Loading the user/probe-specified C ABI shared library.
        let lib = unsafe { Library::new(bridge_lib_path) }.map_err(|e| BridgeError {
            code: -1,
            message: format!(
                "failed to open real bridge library '{}': {}",
                bridge_lib_path.display(),
                e
            ),
        })?;

        // SAFETY: All symbol signatures match `abi/gz_real_bridge_abi.h` exactly.
        let fns = unsafe {
            RealBridgeFns {
                create_ex: resolve_symbol(&lib, b"gz_real_bridge_create_ex\0")?,
                destroy: resolve_symbol(&lib, b"gz_real_bridge_destroy\0")?,
                is_paused: resolve_symbol(&lib, b"gz_real_bridge_is_paused\0")?,
                get_entities: resolve_symbol(&lib, b"gz_real_bridge_get_entities\0")?,
                get_subscriptions: resolve_symbol(&lib, b"gz_real_bridge_get_subscriptions\0")?,
                stage_poses: resolve_symbol(&lib, b"gz_real_bridge_stage_poses\0")?,
                stage_velocities: resolve_symbol(&lib, b"gz_real_bridge_stage_velocities\0")?,
                stage_joint_cmds: resolve_symbol(&lib, b"gz_real_bridge_stage_joint_cmds\0")?,
                stage_wrenches: resolve_symbol(&lib, b"gz_real_bridge_stage_wrenches\0")?,
                stage_contacts: resolve_symbol(&lib, b"gz_real_bridge_stage_contacts\0")?,
                run_once: resolve_symbol(&lib, b"gz_real_bridge_run_once\0")?,
                pull_poses: resolve_symbol(&lib, b"gz_real_bridge_pull_poses\0")?,
                pull_velocities: resolve_symbol(&lib, b"gz_real_bridge_pull_velocities\0")?,
                pull_joints: resolve_symbol(&lib, b"gz_real_bridge_pull_joints\0")?,
                pull_wrenches: resolve_symbol(&lib, b"gz_real_bridge_pull_wrenches\0")?,
                pull_contacts: resolve_symbol(&lib, b"gz_real_bridge_pull_contacts\0")?,
            }
        };

        let sdf_str = cfg.sdf_path.to_str().ok_or_else(|| BridgeError {
            code: -1,
            message: format!("non-UTF-8 SDF path '{}'", cfg.sdf_path.display()),
        })?;
        let c_sdf = to_cstring("sdf_path", sdf_str)?;
        let c_engine = match cfg.render_engine {
            Some(e) if !e.is_empty() => Some(to_cstring("render_engine", e)?),
            _ => None,
        };
        let c_strip = match cfg.strip_plugin_substr {
            Some(s) if !s.is_empty() => Some(to_cstring("strip_plugin_substr", s)?),
            _ => None,
        };

        let opts = RealBridgeOptions {
            struct_size: std::mem::size_of::<RealBridgeOptions>() as u32,
            strip_physics: u8::from(cfg.strip_physics),
            apply_commands_with_physics: u8::from(cfg.apply_commands_with_physics),
            start_paused: u8::from(cfg.start_paused),
            _pad: 0,
            sdf_path: c_sdf.as_ptr(),
            render_engine: c_engine.as_ref().map_or(std::ptr::null(), |s| s.as_ptr()),
            strip_plugin_substr: c_strip.as_ref().map_or(std::ptr::null(), |s| s.as_ptr()),
        };

        let mut handle: *mut RealBridgeHandle = std::ptr::null_mut();
        // SAFETY: Valid options struct & out-pointer; C strings live across the call.
        let status = unsafe { (fns.create_ex)(&opts, &mut handle) };
        let create_res = check_status(status);
        if let Err(err) = create_res {
            // Keep library resident even on error if Gazebo/Zenoh initialized globals.
            std::mem::forget(lib);
            return Err(err);
        }
        if handle.is_null() {
            std::mem::forget(lib);
            return Err(BridgeError {
                code: -1,
                message: "gz_real_bridge_create_ex succeeded but returned null handle".to_string(),
            });
        }

        Ok(Self {
            lib: Some(lib),
            fns,
            handle,
        })
    }

    pub fn is_paused(&mut self) -> Result<bool, BridgeError> {
        let mut paused: u8 = 0;
        let status = unsafe { (self.fns.is_paused)(self.handle, &mut paused) };
        check_status(status)?;
        Ok(paused != 0)
    }

    pub fn get_entities(&mut self) -> Result<Vec<OwnedEntityDesc>, BridgeError> {
        let mut ptr: *const EntityDesc = std::ptr::null();
        let mut count: usize = 0;
        let status = unsafe { (self.fns.get_entities)(self.handle, &mut ptr, &mut count) };
        check_status(status)?;
        if count == 0 || ptr.is_null() {
            return Ok(Vec::new());
        }
        let slice = unsafe { std::slice::from_raw_parts(ptr, count) };
        let mut out = Vec::with_capacity(slice.len());
        for d in slice {
            let name = if d.name.is_null() {
                String::new()
            } else {
                unsafe { CStr::from_ptr(d.name) }
                    .to_string_lossy()
                    .into_owned()
            };
            out.push(OwnedEntityDesc {
                entity: d.entity,
                parent_entity: d.parent_entity,
                entity_kind: d.entity_kind,
                name,
            });
        }
        Ok(out)
    }

    pub fn get_subscriptions(&mut self) -> Result<&[SensorSubDesc], BridgeError> {
        let mut ptr: *const SensorSubDesc = std::ptr::null();
        let mut count: usize = 0;
        let status = unsafe { (self.fns.get_subscriptions)(self.handle, &mut ptr, &mut count) };
        check_status(status)?;
        if count == 0 || ptr.is_null() {
            Ok(&[])
        } else {
            Ok(unsafe { std::slice::from_raw_parts(ptr, count) })
        }
    }

    pub fn stage_poses(&mut self, deltas: &[PoseDelta]) -> Result<(), BridgeError> {
        let ptr = if deltas.is_empty() {
            std::ptr::null()
        } else {
            deltas.as_ptr()
        };
        let status = unsafe { (self.fns.stage_poses)(self.handle, ptr, deltas.len()) };
        check_status(status)
    }

    pub fn stage_velocities(&mut self, deltas: &[VelocityDelta]) -> Result<(), BridgeError> {
        let ptr = if deltas.is_empty() {
            std::ptr::null()
        } else {
            deltas.as_ptr()
        };
        let status = unsafe { (self.fns.stage_velocities)(self.handle, ptr, deltas.len()) };
        check_status(status)
    }

    pub fn stage_joint_cmds(&mut self, deltas: &[JointCmdDelta]) -> Result<(), BridgeError> {
        let ptr = if deltas.is_empty() {
            std::ptr::null()
        } else {
            deltas.as_ptr()
        };
        let status = unsafe { (self.fns.stage_joint_cmds)(self.handle, ptr, deltas.len()) };
        check_status(status)
    }

    pub fn stage_wrenches(&mut self, deltas: &[WrenchDelta]) -> Result<(), BridgeError> {
        let ptr = if deltas.is_empty() {
            std::ptr::null()
        } else {
            deltas.as_ptr()
        };
        let status = unsafe { (self.fns.stage_wrenches)(self.handle, ptr, deltas.len()) };
        check_status(status)
    }

    /// Always forwards to C++ even when `headers` is empty so Mode 2 clears
    /// `ContactSensorData` on subscribed collision entities during non-contact ticks.
    pub fn stage_contacts(
        &mut self,
        headers: &[ContactHeader],
        points: &[ContactPoint],
    ) -> Result<(), BridgeError> {
        let h_ptr = if headers.is_empty() {
            std::ptr::null()
        } else {
            headers.as_ptr()
        };
        let p_ptr = if points.is_empty() {
            std::ptr::null()
        } else {
            points.as_ptr()
        };
        let status = unsafe {
            (self.fns.stage_contacts)(
                self.handle,
                h_ptr,
                headers.len(),
                p_ptr,
                points.len(),
            )
        };
        check_status(status)
    }

    pub fn run_once(&mut self) -> Result<StepStats, BridgeError> {
        let mut stats = StepStats::default();
        let status = unsafe { (self.fns.run_once)(self.handle, &mut stats) };
        check_status(status)?;
        Ok(stats)
    }

    pub fn pull_poses(&mut self) -> Result<&[PoseDelta], BridgeError> {
        let mut ptr: *const PoseDelta = std::ptr::null();
        let mut count: usize = 0;
        let status = unsafe { (self.fns.pull_poses)(self.handle, &mut ptr, &mut count) };
        check_status(status)?;
        if count == 0 || ptr.is_null() {
            Ok(&[])
        } else {
            Ok(unsafe { std::slice::from_raw_parts(ptr, count) })
        }
    }

    pub fn pull_velocities(&mut self) -> Result<&[VelocityDelta], BridgeError> {
        let mut ptr: *const VelocityDelta = std::ptr::null();
        let mut count: usize = 0;
        let status = unsafe { (self.fns.pull_velocities)(self.handle, &mut ptr, &mut count) };
        check_status(status)?;
        if count == 0 || ptr.is_null() {
            Ok(&[])
        } else {
            Ok(unsafe { std::slice::from_raw_parts(ptr, count) })
        }
    }

    pub fn pull_joints(&mut self) -> Result<(&[JointSlabHeader], &[f64]), BridgeError> {
        let mut h_ptr: *const JointSlabHeader = std::ptr::null();
        let mut h_count: usize = 0;
        let mut v_ptr: *const f64 = std::ptr::null();
        let mut v_count: usize = 0;
        let status = unsafe {
            (self.fns.pull_joints)(
                self.handle,
                &mut h_ptr,
                &mut h_count,
                &mut v_ptr,
                &mut v_count,
            )
        };
        check_status(status)?;
        let headers = if h_count == 0 || h_ptr.is_null() {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(h_ptr, h_count) }
        };
        let values = if v_count == 0 || v_ptr.is_null() {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(v_ptr, v_count) }
        };
        Ok((headers, values))
    }

    pub fn pull_wrenches(&mut self) -> Result<&[WrenchDelta], BridgeError> {
        let mut ptr: *const WrenchDelta = std::ptr::null();
        let mut count: usize = 0;
        let status = unsafe { (self.fns.pull_wrenches)(self.handle, &mut ptr, &mut count) };
        check_status(status)?;
        if count == 0 || ptr.is_null() {
            Ok(&[])
        } else {
            Ok(unsafe { std::slice::from_raw_parts(ptr, count) })
        }
    }

    pub fn pull_contacts(&mut self) -> Result<(&[ContactHeader], &[ContactPoint]), BridgeError> {
        let mut h_ptr: *const ContactHeader = std::ptr::null();
        let mut h_count: usize = 0;
        let mut p_ptr: *const ContactPoint = std::ptr::null();
        let mut p_count: usize = 0;
        let status = unsafe {
            (self.fns.pull_contacts)(
                self.handle,
                &mut h_ptr,
                &mut h_count,
                &mut p_ptr,
                &mut p_count,
            )
        };
        check_status(status)?;
        let headers = if h_count == 0 || h_ptr.is_null() {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(h_ptr, h_count) }
        };
        let points = if p_count == 0 || p_ptr.is_null() {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(p_ptr, p_count) }
        };
        Ok((headers, points))
    }
}

impl Drop for RealBridgeLib {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            // SAFETY: Destroy the handle exactly once.
            unsafe {
                (self.fns.destroy)(self.handle);
            }
            self.handle = std::ptr::null_mut();
        }
        // Keep the C++ bridge `.dylib` resident until process exit so Gazebo/Zenoh/
        // gz-plugin static & TLS destructors never race with `dlclose`.
        if let Some(lib) = self.lib.take() {
            std::mem::forget(lib);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::mem::{align_of, size_of};

    #[test]
    fn real_abi_struct_layouts_match_c_header() {
        assert_eq!(size_of::<GzEntityId>(), 8);
        assert_eq!(size_of::<GzStatus>(), 16);
        assert_eq!(align_of::<GzStatus>(), 8);
        assert_eq!(size_of::<EntityDesc>(), 32);
        assert_eq!(align_of::<EntityDesc>(), 8);
        assert_eq!(size_of::<SensorSubDesc>(), 16);
        assert_eq!(align_of::<SensorSubDesc>(), 8);
        assert_eq!(size_of::<PoseDelta>(), 64);
        assert_eq!(align_of::<PoseDelta>(), 8);
        assert_eq!(size_of::<VelocityDelta>(), 56);
        assert_eq!(align_of::<VelocityDelta>(), 8);
        assert_eq!(size_of::<JointSlabHeader>(), 24);
        assert_eq!(align_of::<JointSlabHeader>(), 8);
        assert_eq!(size_of::<JointCmdDelta>(), 32);
        assert_eq!(align_of::<JointCmdDelta>(), 8);
        assert_eq!(size_of::<WrenchDelta>(), 56);
        assert_eq!(align_of::<WrenchDelta>(), 8);
        assert_eq!(size_of::<ContactHeader>(), 32);
        assert_eq!(align_of::<ContactHeader>(), 8);
        assert_eq!(size_of::<ContactPoint>(), 104);
        assert_eq!(align_of::<ContactPoint>(), 8);
        assert_eq!(size_of::<StepStats>(), 48);
        assert_eq!(align_of::<StepStats>(), 8);
        assert_eq!(size_of::<RealBridgeOptions>(), 32);
        assert_eq!(align_of::<RealBridgeOptions>(), 8);
    }

    #[test]
    fn check_status_copies_owned_error_string() {
        let ok = GzStatus {
            code: 0,
            error_msg: std::ptr::null(),
        };
        assert!(check_status(ok).is_ok());

        let msg = CString::new("C++ firewall error").unwrap();
        let err = check_status(GzStatus {
            code: 100,
            error_msg: msg.as_ptr(),
        })
        .unwrap_err();
        drop(msg);
        assert_eq!(err.code, 100);
        assert_eq!(err.message, "C++ firewall error");
    }

    #[test]
    fn check_status_handles_null_message() {
        let err = check_status(GzStatus {
            code: 42,
            error_msg: std::ptr::null(),
        })
        .unwrap_err();
        assert_eq!(err.code, 42);
        assert!(err.message.contains("42"));
    }
}
