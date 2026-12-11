use bevy_ecs::prelude::{Component, Resource};

/// Stable simulation entity identifier matching `gz::sim::Entity` (`uint64_t`).
/// 0 is invalid (`kNullEntity`).
#[derive(Component, Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct GzEntityId(pub u64);

/// Parent Gazebo entity ID (0 if top-level / world child).
#[derive(Component, Debug, Clone, Copy, PartialEq, Eq)]
pub struct GzParentId(pub u64);

/// Gazebo entity classification mirroring `EntityDesc::entity_kind`.
#[derive(Component, Debug, Clone, Copy, PartialEq, Eq)]
pub enum GzEntityKind {
    Other = 0,
    Model = 1,
    Link = 2,
    Joint = 3,
    Collision = 4,
    Sensor = 5,
}

use crate::abi::{
    GZ_ENTITY_COLLISION, GZ_ENTITY_JOINT, GZ_ENTITY_LINK, GZ_ENTITY_MODEL, GZ_ENTITY_OTHER,
    GZ_ENTITY_SENSOR,
};

impl GzEntityKind {
    pub fn from_u32(v: u32) -> Self {
        match v {
            GZ_ENTITY_MODEL => Self::Model,
            GZ_ENTITY_LINK => Self::Link,
            GZ_ENTITY_JOINT => Self::Joint,
            GZ_ENTITY_COLLISION => Self::Collision,
            GZ_ENTITY_SENSOR => Self::Sensor,
            GZ_ENTITY_OTHER => Self::Other,
            _ => Self::Other,
        }
    }
}

/// Human-readable Gazebo entity name.
#[derive(Component, Debug, Clone, PartialEq, Eq)]
pub struct EntityName(pub String);

/// 3D rigid pose (position + unit quaternion `(qw, qx, qy, qz)`).
#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub qw: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
}

impl Default for Pose {
    fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            qw: 1.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
        }
    }
}

/// 6-DOF velocity (linear m/s + angular rad/s).
#[derive(Component, Debug, Clone, Copy, PartialEq, Default)]
pub struct Velocity {
    pub vx: f64,
    pub vy: f64,
    pub vz: f64,
    pub wx: f64,
    pub wy: f64,
    pub wz: f64,
}

/// Multi-DOF joint state mirrored from Gazebo `JointPosition` / `JointVelocity`.
#[derive(Component, Debug, Clone, PartialEq, Default)]
pub struct JointState {
    pub positions: Vec<f64>,
    pub velocities: Vec<f64>,
}

/// Joint velocity/force command written by Rust Bevy ECS systems and staged across FFI
/// into real Gazebo `components::JointVelocityCmd` / `components::JointForceCmd`.
#[derive(Component, Debug, Clone, Copy, PartialEq, Default)]
pub struct JointCmd {
    pub force: f64,
    pub vel: f64,
    pub has_force: bool,
    pub has_vel: bool,
}

/// Opt-in transmitted wrench on an instrumented joint (`JointTransmittedWrench`).
#[derive(Component, Debug, Clone, Copy, PartialEq, Default)]
pub struct JointWrench {
    pub fx: f64,
    pub fy: f64,
    pub fz: f64,
    pub tx: f64,
    pub ty: f64,
    pub tz: f64,
}

/// Opt-in contact patch entry stored on a subscribed collision entity (`ContactSensorData`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ContactSample {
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

/// Opt-in contact pair on a subscribed collision entity.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ContactPair {
    pub col1_entity: u64,
    pub col2_entity: u64,
    pub points: Vec<ContactSample>,
}

/// Opt-in active contacts mirrored on a subscribed collision entity.
#[derive(Component, Debug, Clone, PartialEq, Default)]
pub struct ActiveContacts {
    pub pairs: Vec<ContactPair>,
}

/// Marker component for collision entities subscribed to `ContactSensorData`.
#[derive(Component, Debug, Clone, Copy, Default)]
pub struct ContactSubscribed;

/// Marker component for joint entities subscribed to `JointTransmittedWrench`.
#[derive(Component, Debug, Clone, Copy, Default)]
pub struct JointWrenchSubscribed;

/// Current simulation step state updated each tick.
#[derive(Resource, Debug, Clone, Copy, Default)]
pub struct SimStepClock {
    pub step: u64,
    pub sim_time: f64,
    pub dt: f64,
    pub iterations: u64,
    pub paused: bool,
}
