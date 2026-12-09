use bevy_ecs::prelude::{Query, Res, ResMut, Resource};

use crate::abi::GZ_ENTITY_COLLISION;
use crate::bridge::RealBridgeResource;
use crate::components::{
    ActiveContacts, ContactPair, ContactSample, ContactSubscribed, EntityName, GzEntityId,
    GzEntityKind, JointWrench, JointWrenchSubscribed, Pose, SimStepClock, Velocity,
};

/// Configuration for Mode 2 (`--mode=rust-drives-sensors`) synthetic trajectory,
/// contact patch, and joint wrench driver.
#[derive(Resource, Debug, Clone, Copy)]
pub struct DriverConfig {
    pub dt: f64,
    /// Inclusive step window `[contact_start_step, contact_end_step]` during which
    /// active contacts are injected for subscribed collision entities.
    pub contact_start_step: u64,
    pub contact_end_step: u64,
    /// Constant world-X velocity driven on DVL vehicles (m/s).
    pub dvl_world_vx: f64,
}

impl DriverConfig {
    pub fn for_total_steps(total_steps: u64) -> Self {
        let (contact_start_step, contact_end_step) = if total_steps >= 450 {
            (151, 350)
        } else {
            let start = (total_steps / 3).max(5);
            let end = ((total_steps * 2) / 3).max(start + 10).min(total_steps);
            (start, end)
        };
        Self {
            dt: 0.001,
            contact_start_step,
            contact_end_step,
            dvl_world_vx: 1.5,
        }
    }
}

/// Canonical Mode 2 synthetic wrench for a given instrumented joint scoped name.
pub fn synthetic_wrench_for_joint(name: &str) -> (f64, f64, f64, f64, f64, f64) {
    if name.contains("active") {
        (12.5, -3.25, 42.0, 1.5, -2.5, 7.75)
    } else if name.contains("static") {
        (5.0, -1.5, 18.0, 0.5, 0.75, -1.25)
    } else {
        (10.0, -2.0, 30.0, 1.0, -1.0, 4.0)
    }
}

/// Mode 2 (`--mode=rust-drives-sensors`) synthetic driver system.
///
/// Runs BEFORE `bevy_changed_reverse_scan_system` and `step_real_gazebo_system` so
/// Rust/Bevy pushes realistic poses, velocities, active/inactive contacts, and joint
/// wrenches into the real Gazebo ECM (with C++ Physics stripped) prior to unmodified
/// `Contact`, `ForceTorque`, `Sensors`, and `DopplerVelocityLogSystem` execution.
pub fn rust_driver_system(
    cfg: Res<DriverConfig>,
    clock: Res<SimStepClock>,
    bridge: Res<RealBridgeResource>,
    mut pose_vel_q: Query<(&GzEntityId, &GzEntityKind, &EntityName, &mut Pose, &mut Velocity)>,
    mut wrench_q: Query<(&EntityName, &mut JointWrench), bevy_ecs::prelude::With<JointWrenchSubscribed>>,
    mut contact_q: Query<(&GzEntityId, &mut ActiveContacts), bevy_ecs::prelude::With<ContactSubscribed>>,
) {
    let step = clock.step;
    let sim_t = step as f64 * cfg.dt;

    // 1. Find a partner collision entity (preferring ground_plane) for active contacts.
    let mut ground_col: Option<u64> = None;
    let mut fallback_col: Option<u64> = None;
    for meta in bridge.entity_meta.values() {
        if meta.entity_kind == GZ_ENTITY_COLLISION && !bridge.contact_subs.contains(&meta.entity) {
            if meta.name.contains("ground") {
                ground_col = Some(meta.entity);
                break;
            }
            if fallback_col.is_none() {
                fallback_col = Some(meta.entity);
            }
        }
    }
    let partner_col = ground_col.or(fallback_col);

    // 2. Drive opt-in contacts: silent outside [contact_start_step, contact_end_step],
    //    active ground contact patch inside the window.
    let contact_active = step >= cfg.contact_start_step && step <= cfg.contact_end_step;
    for (gz_id, mut contacts) in &mut contact_q {
        if contact_active {
            let col2 = partner_col.unwrap_or(gz_id.0);
            contacts.pairs.clear();
            contacts.pairs.push(ContactPair {
                col1_entity: gz_id.0,
                col2_entity: col2,
                points: vec![ContactSample {
                    px: 0.0,
                    py: 0.0,
                    pz: 0.0,
                    nx: 0.0,
                    ny: 0.0,
                    nz: 1.0,
                    depth: 0.015,
                    fx: 0.0,
                    fy: 0.0,
                    fz: 9.81,
                    tx: 0.0,
                    ty: 0.0,
                    tz: 0.0,
                }],
            });
        } else if !contacts.pairs.is_empty() {
            contacts.pairs.clear();
        }
    }

    // 3. Drive opt-in joint transmitted wrenches for all discovered instrumented joints.
    for (name, mut w) in &mut wrench_q {
        let (fx, fy, fz, tx, ty, tz) = synthetic_wrench_for_joint(&name.0);
        w.fx = fx;
        w.fy = fy;
        w.fz = fz;
        w.tx = tx;
        w.ty = ty;
        w.tz = tz;
    }

    // 4. Drive moving body poses & velocities:
    //    - Contact sphere model (`contact_model`) follows the descend -> rest -> lift trajectory.
    //    - DVL vehicle (`tethys` model / `base_link` / `teledyne_pathfinder_dvl`) translates
    //      smoothly along world +X at `cfg.dvl_world_vx` (1.5 m/s) above `sea_bottom` (z=-100).
    let has_dvl = bridge
        .entity_meta
        .values()
        .any(|m| m.name.contains("dvl") || m.name.contains("tethys"));

    for (gz_id, kind, name, mut pose, mut vel) in &mut pose_vel_q {
        // Contact sensor sphere motion
        if name.0 == "contact_model" && *kind == GzEntityKind::Model {
            let z = if step < cfg.contact_start_step {
                let frac = (step as f64) / (cfg.contact_start_step as f64);
                3.0 - 2.5 * frac
            } else if step <= cfg.contact_end_step {
                0.5
            } else {
                1.5
            };
            let vz = if step < cfg.contact_start_step {
                -2.5 / (cfg.contact_start_step as f64 * cfg.dt)
            } else {
                0.0
            };
            pose.z = z;
            vel.vz = vz;
        }

        // DVL AUV motion (`tethys` top-level Model; `BevyBridgeSystem::PreUpdate` propagates
        // `WorldPose`, `WorldLinearVelocity`, and `WorldAngularVelocity` down to `base_link`
        // and `teledyne_pathfinder_dvl` automatically!).
        if has_dvl && *kind == GzEntityKind::Model && name.0 == "tethys" {
            if let Some(init) = bridge.initial_poses.get(&gz_id.0) {
                pose.x = init.x + cfg.dvl_world_vx * sim_t;
                pose.y = init.y;
                pose.z = init.z;
                pose.qw = init.qw;
                pose.qx = init.qx;
                pose.qy = init.qy;
                pose.qz = init.qz;
            }
            vel.vx = cfg.dvl_world_vx;
            vel.vy = 0.0;
            vel.vz = 0.0;
            vel.wx = 0.0;
            vel.wy = 0.0;
            vel.wz = 0.0;
        }
    }
}

/// Pure-Rust synthetic step system used ONLY in `--mode=rust-only` (zero C++ bridge).
pub fn rust_only_step_system(
    mut clock: ResMut<SimStepClock>,
    mut moving_q: Query<(&GzEntityKind, &mut Pose, &mut Velocity)>,
) {
    let dt = 0.001;
    clock.dt = dt;
    clock.sim_time = clock.step as f64 * dt;
    clock.iterations = clock.step;
    for (kind, mut pose, mut vel) in &mut moving_q {
        if *kind == GzEntityKind::Model {
            // Simple damped spring toward x = 5.0
            let acc = 20.0 * (5.0 - pose.x) - 8.0 * vel.vx;
            vel.vx += acc * dt;
            pose.x += vel.vx * dt;
        }
    }
}
