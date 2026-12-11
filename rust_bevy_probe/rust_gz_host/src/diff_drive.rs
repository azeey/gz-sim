use std::f64::consts::PI;

use bevy_ecs::prelude::{Query, Res, ResMut, Resource};

use crate::bridge::{mean_us, RealBridgeResource};
use crate::components::{EntityName, GzEntityKind, JointCmd, JointState, Pose, SimStepClock};

/// Closed-loop Rust/Bevy differential-drive waypoint controller configuration & state
/// matching `src/gz-sim/examples/worlds/diff_drive.sdf` (`vehicle_blue`).
#[derive(Resource, Debug, Clone)]
pub struct DiffDriveController {
    pub model_name: String,
    pub left_joint_name: String,
    pub right_joint_name: String,
    pub wheel_separation: f64,
    pub wheel_radius: f64,
    pub waypoints: Vec<(f64, f64)>,
    pub waypoint_idx: usize,
    pub waypoints_reached: u64,
    pub waypoint_tolerance: f64,
    pub max_linear_vel: f64,
    pub max_angular_vel: f64,
    pub max_linear_accel: f64,
    pub max_angular_accel: f64,

    // Closed-loop state & telemetry
    pub prev_v: f64,
    pub prev_omega: f64,
    pub last_sim_time: f64,
    pub next_telemetry_time: f64,
    pub last_pose: (f64, f64, f64),
    pub last_cmd_wheels: (f64, f64),
    pub last_meas_wheels: (f64, f64),
    pub last_dist: f64,
    pub active: bool,
}

impl Default for DiffDriveController {
    fn default() -> Self {
        Self {
            model_name: "vehicle_blue".to_string(),
            left_joint_name: "vehicle_blue::left_wheel_joint".to_string(),
            right_joint_name: "vehicle_blue::right_wheel_joint".to_string(),
            wheel_separation: 1.25,
            wheel_radius: 0.3,
            waypoints: vec![(4.0, 0.0), (4.0, 4.0), (0.0, 4.0), (0.0, 0.0)],
            waypoint_idx: 0,
            waypoints_reached: 0,
            waypoint_tolerance: 0.35,
            max_linear_vel: 1.0,
            max_angular_vel: 1.5,
            max_linear_accel: 1.5,
            max_angular_accel: 3.0,
            prev_v: 0.0,
            prev_omega: 0.0,
            last_sim_time: -1.0,
            next_telemetry_time: 1.0,
            last_pose: (0.0, 0.0, 0.0),
            last_cmd_wheels: (0.0, 0.0),
            last_meas_wheels: (0.0, 0.0),
            last_dist: 0.0,
            active: false,
        }
    }
}

/// Extract planar yaw (rad) from a unit quaternion `(qw, qx, qy, qz)`.
pub fn quat_to_yaw(qw: f64, qx: f64, qy: f64, qz: f64) -> f64 {
    let siny_cosp = 2.0 * (qw * qz + qx * qy);
    let cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
    siny_cosp.atan2(cosy_cosp)
}

/// Wrap angle in radians into `(-pi, pi]`.
pub fn wrap_angle(mut a: f64) -> f64 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a <= -PI {
        a += 2.0 * PI;
    }
    a
}

fn rate_limit(target: f64, prev: f64, max_rate: f64, dt: f64) -> f64 {
    let max_delta = max_rate * dt;
    prev + (target - prev).clamp(-max_delta, max_delta)
}

/// Compute `(w_left, w_right)` wheel angular velocity commands (rad/s) from planar pose
/// `(x, y, yaw)` and current waypoint state.
impl DiffDriveController {
    pub fn compute_wheel_cmds(&mut self, x: f64, y: f64, yaw: f64, dt: f64, sim_time: f64) -> (f64, f64) {
        if self.waypoints.is_empty() {
            return (0.0, 0.0);
        }

        let (mut wx, mut wy) = self.waypoints[self.waypoint_idx];
        let mut dx = wx - x;
        let mut dy = wy - y;
        let mut dist = dx.hypot(dy);

        if dist < self.waypoint_tolerance {
            let reached_idx = self.waypoint_idx;
            self.waypoints_reached += 1;
            self.waypoint_idx = (self.waypoint_idx + 1) % self.waypoints.len();
            let (nx, ny) = self.waypoints[self.waypoint_idx];
            println!(
                "[rust-diff-drive] t={:.2}s REACHED wp#{} ({:.1}, {:.1}) at pose=({:.2}, {:.2}, {:.2}rad) -> next wp#{} ({:.1}, {:.1}) [total_reached={}]",
                sim_time, reached_idx, wx, wy, x, y, yaw, self.waypoint_idx, nx, ny, self.waypoints_reached
            );
            wx = nx;
            wy = ny;
            dx = wx - x;
            dy = wy - y;
            dist = dx.hypot(dy);
        }

        let target_yaw = dy.atan2(dx);
        let err_yaw = wrap_angle(target_yaw - yaw);

        let omega_des = (2.0 * err_yaw).clamp(-self.max_angular_vel, self.max_angular_vel);
        let align = if err_yaw.abs() > 1.2 {
            0.0
        } else {
            let c = err_yaw.cos().max(0.0);
            c * c
        };
        let v_des = (0.35 + dist * 0.9).min(self.max_linear_vel) * align;

        let safe_dt = dt.clamp(1e-4, 0.05);
        let v = rate_limit(v_des, self.prev_v, self.max_linear_accel, safe_dt);
        let omega = rate_limit(omega_des, self.prev_omega, self.max_angular_accel, safe_dt);

        self.prev_v = v;
        self.prev_omega = omega;
        self.last_pose = (x, y, yaw);
        self.last_dist = dist;

        // Exact `gz::sim::systems::DiffDrive` inverse kinematics (axis along +Y left):
        // w_left  = (v - omega * L/2) / R
        // w_right = (v + omega * L/2) / R
        let half_sep = 0.5 * self.wheel_separation;
        let w_left = (v - omega * half_sep) / self.wheel_radius;
        let w_right = (v + omega * half_sep) / self.wheel_radius;
        self.last_cmd_wheels = (w_left, w_right);
        (w_left, w_right)
    }
}

/// Bevy ECS system running the closed-loop differential-drive waypoint controller:
/// - Reads live `Pose` of `vehicle_blue` and live `JointState` of `left_wheel_joint` /
///   `right_wheel_joint` directly from Bevy ECS.
/// - Writes `JointCmd` velocity setpoints into Bevy ECS (staged into C++ DART physics
///   via `bevy_changed_reverse_scan_system` -> `stage_joint_cmds`).
/// - Prints concise periodic telemetry every ~1.0 sim second.
pub fn rust_diff_drive_system(
    clock: Res<SimStepClock>,
    bridge: Res<RealBridgeResource>,
    mut ctrl: ResMut<DiffDriveController>,
    model_q: Query<(&GzEntityKind, &EntityName, &Pose)>,
    mut joint_q: Query<(&GzEntityKind, &EntityName, &JointState, &mut JointCmd)>,
) {
    // 1. Read live vehicle pose from Bevy ECS.
    let mut vehicle_pose: Option<(f64, f64, f64)> = None;
    for (kind, name, pose) in &model_q {
        if *kind == GzEntityKind::Model && name.0 == ctrl.model_name {
            let yaw = quat_to_yaw(pose.qw, pose.qx, pose.qy, pose.qz);
            vehicle_pose = Some((pose.x, pose.y, yaw));
            break;
        }
    }
    let Some((x, y, yaw)) = vehicle_pose else {
        return;
    };

    // 2. Read live wheel velocities from Bevy ECS `JointState`.
    let mut meas_l = 0.0;
    let mut meas_r = 0.0;
    for (kind, name, js, _) in &joint_q {
        if *kind != GzEntityKind::Joint {
            continue;
        }
        if name.0 == ctrl.left_joint_name {
            meas_l = js.velocities.first().copied().unwrap_or(0.0);
        } else if name.0 == ctrl.right_joint_name {
            meas_r = js.velocities.first().copied().unwrap_or(0.0);
        }
    }
    ctrl.last_meas_wheels = (meas_l, meas_r);
    ctrl.active = true;

    // 3. Skip advancing acceleration ramps when paused (sim_time unchanged or paused).
    let sim_advanced = !clock.paused
        && (ctrl.last_sim_time < 0.0 || (clock.sim_time - ctrl.last_sim_time) > 1e-9);
    let (w_left, w_right) = if sim_advanced {
        let dt = if clock.dt > 0.0 { clock.dt } else { 0.001 };
        ctrl.last_sim_time = clock.sim_time;
        ctrl.compute_wheel_cmds(x, y, yaw, dt, clock.sim_time)
    } else {
        ctrl.last_cmd_wheels
    };

    // 4. Write wheel velocity commands into Bevy ECS `JointCmd` (triggers `Changed<JointCmd>`).
    for (kind, name, _, mut cmd) in &mut joint_q {
        if *kind != GzEntityKind::Joint {
            continue;
        }
        if name.0 == ctrl.left_joint_name {
            cmd.force = 0.0;
            cmd.vel = w_left;
            cmd.has_force = false;
            cmd.has_vel = true;
        } else if name.0 == ctrl.right_joint_name {
            cmd.force = 0.0;
            cmd.vel = w_right;
            cmd.has_force = false;
            cmd.has_vel = true;
        }
    }

    // 5. Concise periodic telemetry every ~1.0 sim second.
    if sim_advanced && clock.sim_time + 1e-9 >= ctrl.next_telemetry_time {
        while ctrl.next_telemetry_time <= clock.sim_time + 1e-9 {
            ctrl.next_telemetry_time += 1.0;
        }
        let (wx, wy) = ctrl.waypoints[ctrl.waypoint_idx];
        let sync_us = mean_us(&bridge.metrics.total_sync_ns);
        println!(
            "[rust-diff-drive] t={:.2}s pose=({:.2}, {:.2}, {:.2}rad) wp#{}->({:.1},{:.1}) dist={:.2}m wheel_vel=(cmd L={:.2} R={:.2} | meas L={:.2} R={:.2} rad/s) sync={:.2}us/t",
            clock.sim_time,
            x,
            y,
            yaw,
            ctrl.waypoint_idx,
            wx,
            wy,
            ctrl.last_dist,
            w_left,
            w_right,
            meas_l,
            meas_r,
            sync_us
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quat_to_yaw_and_wrap_angle_are_exact() {
        // Identity -> 0 rad
        assert!(quat_to_yaw(1.0, 0.0, 0.0, 0.0).abs() < 1e-12);
        // +90 deg around Z -> +pi/2
        let half = std::f64::consts::FRAC_PI_4;
        assert!((quat_to_yaw(half.cos(), 0.0, 0.0, half.sin()) - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        // Wrapping
        assert!((wrap_angle(3.0 * PI) - PI).abs() < 1e-12);
        assert!((wrap_angle(-3.0 * PI) - PI).abs() < 1e-12);
    }

    #[test]
    fn diff_drive_kinematics_turn_right_toward_first_waypoint_and_advance() {
        let mut ctrl = DiffDriveController::default();
        // Vehicle starts at (0, 2, yaw=0), first waypoint is (4, 0) -> to its right (negative yaw).
        let (wl, wr) = ctrl.compute_wheel_cmds(0.0, 2.0, 0.0, 0.01, 0.01);
        // Turning right (omega < 0) means left wheel must spin faster than right wheel.
        assert!(wl > wr, "expected wl ({wl}) > wr ({wr}) for right turn");
        assert!(wl > 0.0);

        // Reaching waypoint (4, 0) within tolerance advances to waypoint 1 (4, 4).
        let _ = ctrl.compute_wheel_cmds(3.9, 0.1, -0.4, 0.01, 5.0);
        assert_eq!(ctrl.waypoints_reached, 1);
        assert_eq!(ctrl.waypoint_idx, 1);
    }
}
