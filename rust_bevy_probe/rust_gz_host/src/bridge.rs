use std::collections::{HashMap, HashSet};
use std::path::Path;
use std::time::Instant;

use bevy_ecs::component::Tick;
use bevy_ecs::prelude::{
    Changed, Commands, DetectChanges, Entity, Query, Ref, Res, ResMut, Resource, World,
};
use bevy_ecs::system::SystemChangeTick;

use crate::abi::{
    BridgeError, ContactHeader, ContactPoint, JointCmdDelta, JointSlabHeader, OwnedEntityDesc,
    PoseDelta, RealBridgeCreateConfig, RealBridgeLib, SensorSubDesc, StepStats, VelocityDelta,
    WrenchDelta, GZ_SUB_CONTACT, GZ_SUB_JOINT_WRENCH,
};
use crate::components::{
    ActiveContacts, ContactPair, ContactSample, ContactSubscribed, EntityName, GzEntityId,
    GzEntityKind, GzParentId, JointCmd, JointState, JointWrench, JointWrenchSubscribed, Pose,
    SimStepClock, Velocity,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProbeMode {
    RustOnly,
    ObserveReal,
    RustDrivesSensors,
    RustDiffDrive,
}

impl ProbeMode {
    pub fn as_str(self) -> &'static str {
        match self {
            ProbeMode::RustOnly => "rust-only",
            ProbeMode::ObserveReal => "observe-real",
            ProbeMode::RustDrivesSensors => "rust-drives-sensors",
            ProbeMode::RustDiffDrive => "rust-diff-drive",
        }
    }
}

enum BridgeBackend {
    Live(RealBridgeLib),
    #[cfg(test)]
    Mock(tests::MockRealBridge),
}

impl BridgeBackend {
    fn get_entities(&mut self) -> Result<Vec<OwnedEntityDesc>, BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.get_entities(),
            #[cfg(test)]
            BridgeBackend::Mock(mock) => mock.get_entities(),
        }
    }

    fn get_subscriptions(&mut self) -> Result<&[SensorSubDesc], BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.get_subscriptions(),
            #[cfg(test)]
            BridgeBackend::Mock(mock) => mock.get_subscriptions(),
        }
    }

    fn stage_poses(&mut self, deltas: &[PoseDelta]) -> Result<(), BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.stage_poses(deltas),
            #[cfg(test)]
            BridgeBackend::Mock(mock) => mock.stage_poses(deltas),
        }
    }

    fn stage_velocities(&mut self, deltas: &[VelocityDelta]) -> Result<(), BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.stage_velocities(deltas),
            #[cfg(test)]
            BridgeBackend::Mock(mock) => mock.stage_velocities(deltas),
        }
    }

    fn stage_joint_cmds(&mut self, deltas: &[JointCmdDelta]) -> Result<(), BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.stage_joint_cmds(deltas),
            #[cfg(test)]
            BridgeBackend::Mock(mock) => mock.stage_joint_cmds(deltas),
        }
    }

    fn is_paused(&mut self) -> Result<bool, BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.is_paused(),
            #[cfg(test)]
            BridgeBackend::Mock(_) => Ok(false),
        }
    }

    fn stage_wrenches(&mut self, deltas: &[WrenchDelta]) -> Result<(), BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.stage_wrenches(deltas),
            #[cfg(test)]
            BridgeBackend::Mock(mock) => mock.stage_wrenches(deltas),
        }
    }

    fn stage_contacts(
        &mut self,
        headers: &[ContactHeader],
        points: &[ContactPoint],
    ) -> Result<(), BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.stage_contacts(headers, points),
            #[cfg(test)]
            BridgeBackend::Mock(mock) => mock.stage_contacts(headers, points),
        }
    }

    fn run_once(&mut self) -> Result<StepStats, BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.run_once(),
            #[cfg(test)]
            BridgeBackend::Mock(mock) => mock.run_once(),
        }
    }

    fn pull_poses(&mut self) -> Result<&[PoseDelta], BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.pull_poses(),
            #[cfg(test)]
            BridgeBackend::Mock(mock) => mock.pull_poses(),
        }
    }

    fn pull_velocities(&mut self) -> Result<&[VelocityDelta], BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.pull_velocities(),
            #[cfg(test)]
            BridgeBackend::Mock(mock) => mock.pull_velocities(),
        }
    }

    fn pull_joints(&mut self) -> Result<(&[JointSlabHeader], &[f64]), BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.pull_joints(),
            #[cfg(test)]
            BridgeBackend::Mock(mock) => mock.pull_joints(),
        }
    }

    fn pull_wrenches(&mut self) -> Result<&[WrenchDelta], BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.pull_wrenches(),
            #[cfg(test)]
            BridgeBackend::Mock(mock) => mock.pull_wrenches(),
        }
    }

    fn pull_contacts(&mut self) -> Result<(&[ContactHeader], &[ContactPoint]), BridgeError> {
        match self {
            BridgeBackend::Live(lib) => lib.pull_contacts(),
            #[cfg(test)]
            BridgeBackend::Mock(mock) => mock.pull_contacts(),
        }
    }
}

/// High-resolution per-stage latency and delta-count telemetry.
#[derive(Debug, Default, Clone)]
pub struct ProbeMetrics {
    pub initial_entities: usize,
    pub contact_subscriptions: usize,
    pub joint_wrench_subscriptions: usize,
    pub ticks_executed: u64,
    pub sim_time_s: f64,
    pub wall_time_s: f64,

    // Pulled dirty component counts (C++ -> Rust)
    pub total_poses_pulled: u64,
    pub total_vels_pulled: u64,
    pub total_joints_pulled: u64,
    pub total_wrenches_pulled: u64,
    pub total_contact_headers_pulled: u64,
    pub total_contact_points_pulled: u64,

    // Reverse-sync / pushed component counts (Rust -> C++)
    pub total_poses_pushed: u64,
    pub total_vels_pushed: u64,
    pub total_joint_cmds_pushed: u64,
    pub total_wrenches_pushed: u64,
    pub total_contact_headers_pushed: u64,
    pub total_contact_points_pushed: u64,

    // Per-tick nanosecond histograms
    pub cpp_extract_ns: Vec<u64>,
    pub ffi_bevy_ecs_ns: Vec<u64>,
    pub bevy_changed_scan_ns: Vec<u64>,
    pub cpp_inject_ns: Vec<u64>,
    pub run_once_ns: Vec<u64>,
    pub total_sync_ns: Vec<u64>,
}

pub fn mean_us(samples: &[u64]) -> f64 {
    if samples.is_empty() {
        return 0.0;
    }
    let sum: u128 = samples.iter().map(|&v| v as u128).sum();
    (sum as f64 / samples.len() as f64) / 1_000.0
}

pub fn p99_us(samples: &[u64]) -> f64 {
    if samples.is_empty() {
        return 0.0;
    }
    let mut sorted = samples.to_vec();
    sorted.sort_unstable();
    let len = sorted.len();
    let idx = ((len as f64 * 0.99).ceil() as usize)
        .saturating_sub(1)
        .min(len - 1);
    sorted[idx] as f64 / 1_000.0
}

impl ProbeMetrics {
    pub fn avg(&self, total: u64) -> f64 {
        if self.ticks_executed == 0 {
            0.0
        } else {
            total as f64 / self.ticks_executed as f64
        }
    }

    pub fn sync_pct_of_run_once(&self) -> f64 {
        let ro_sum: u128 = self.run_once_ns.iter().map(|&v| v as u128).sum();
        if ro_sum == 0 {
            return 0.0;
        }
        let sync_sum: u128 = self.total_sync_ns.iter().map(|&v| v as u128).sum();
        100.0 * (sync_sum as f64) / (ro_sum as f64)
    }

    pub fn rtf(&self) -> f64 {
        if self.wall_time_s <= 0.0 {
            0.0
        } else {
            self.sim_time_s / self.wall_time_s
        }
    }
}

/// Bevy `Resource` owning the lazily-loaded real Gazebo C++ bridge, entity mappings,
/// initial SDF poses, opt-in subscriptions, reused scratch buffers, and metrics.
#[derive(Resource)]
pub struct RealBridgeResource {
    backend: Option<BridgeBackend>,
    mode: ProbeMode,
    pub gz_to_entity: HashMap<u64, Entity>,
    pub entity_to_gz: HashMap<Entity, u64>,
    pub entity_meta: HashMap<u64, OwnedEntityDesc>,
    pub initial_poses: HashMap<u64, PoseDelta>,
    pub contact_subs: HashSet<u64>,
    pub wrench_subs: HashSet<u64>,

    // Reused columnar FFI scratch buffers (zero per-tick heap allocations after warmup).
    pose_stage_buf: Vec<PoseDelta>,
    vel_stage_buf: Vec<VelocityDelta>,
    joint_cmd_stage_buf: Vec<JointCmdDelta>,
    wrench_stage_buf: Vec<WrenchDelta>,
    contact_header_stage_buf: Vec<ContactHeader>,
    contact_point_stage_buf: Vec<ContactPoint>,

    // Guard suppressing Tick-1 Bevy `Added<T>` -> `Changed<T>` false positives.
    last_initial_sync_tick: Option<Tick>,

    // Captured C++ FFI error for clean shutdown.
    last_error: Option<BridgeError>,

    // Current-tick timing accumulators.
    cur_cpp_extract_ns: u64,
    cur_ffi_bevy_ecs_ns: u64,
    cur_bevy_changed_scan_ns: u64,
    cur_cpp_inject_ns: u64,
    cur_run_once_ns: u64,
    cur_tick_paused: bool,

    pub metrics: ProbeMetrics,
}

impl Default for RealBridgeResource {
    fn default() -> Self {
        Self {
            backend: None,
            mode: ProbeMode::RustOnly,
            gz_to_entity: HashMap::new(),
            entity_to_gz: HashMap::new(),
            entity_meta: HashMap::new(),
            initial_poses: HashMap::new(),
            contact_subs: HashSet::new(),
            wrench_subs: HashSet::new(),
            pose_stage_buf: Vec::new(),
            vel_stage_buf: Vec::new(),
            joint_cmd_stage_buf: Vec::new(),
            wrench_stage_buf: Vec::new(),
            contact_header_stage_buf: Vec::new(),
            contact_point_stage_buf: Vec::new(),
            last_initial_sync_tick: None,
            last_error: None,
            cur_cpp_extract_ns: 0,
            cur_ffi_bevy_ecs_ns: 0,
            cur_bevy_changed_scan_ns: 0,
            cur_cpp_inject_ns: 0,
            cur_run_once_ns: 0,
            cur_tick_paused: false,
            metrics: ProbeMetrics::default(),
        }
    }
}

const MAX_HIST_SAMPLES: usize = 4096;

fn record_hist(buf: &mut Vec<u64>, tick_idx: u64, val: u64) {
    if buf.len() < MAX_HIST_SAMPLES {
        buf.push(val);
    } else {
        buf[(tick_idx as usize) % MAX_HIST_SAMPLES] = val;
    }
}

impl RealBridgeResource {
    pub fn unloaded() -> Self {
        Self {
            mode: ProbeMode::RustOnly,
            ..Self::default()
        }
    }

    pub fn load_live_ex(
        bridge_lib_path: &Path,
        cfg: &RealBridgeCreateConfig<'_>,
        mode: ProbeMode,
    ) -> Result<Self, BridgeError> {
        let lib = RealBridgeLib::load_and_create_ex(bridge_lib_path, cfg)?;
        Ok(Self {
            backend: Some(BridgeBackend::Live(lib)),
            mode,
            ..Self::default()
        })
    }

    pub fn is_loaded(&self) -> bool {
        self.backend.is_some()
    }

    pub fn has_error(&self) -> bool {
        self.last_error.is_some()
    }

    pub fn take_error(&mut self) -> Option<BridgeError> {
        self.last_error.take()
    }

    pub fn begin_tick(&mut self) {
        self.cur_cpp_extract_ns = 0;
        self.cur_ffi_bevy_ecs_ns = 0;
        self.cur_bevy_changed_scan_ns = 0;
        self.cur_cpp_inject_ns = 0;
        self.cur_run_once_ns = 0;
        self.cur_tick_paused = false;
    }

    pub fn finish_tick(&mut self) {
        if self.is_loaded() && self.last_error.is_none() && !self.cur_tick_paused {
            let idx = self.metrics.ticks_executed;
            self.metrics.ticks_executed += 1;
            record_hist(&mut self.metrics.cpp_extract_ns, idx, self.cur_cpp_extract_ns);
            record_hist(&mut self.metrics.ffi_bevy_ecs_ns, idx, self.cur_ffi_bevy_ecs_ns);
            record_hist(
                &mut self.metrics.bevy_changed_scan_ns,
                idx,
                self.cur_bevy_changed_scan_ns,
            );
            record_hist(&mut self.metrics.cpp_inject_ns, idx, self.cur_cpp_inject_ns);
            record_hist(&mut self.metrics.run_once_ns, idx, self.cur_run_once_ns);
            let total_sync = self
                .cur_cpp_extract_ns
                .saturating_add(self.cur_ffi_bevy_ecs_ns)
                .saturating_add(self.cur_bevy_changed_scan_ns)
                .saturating_add(self.cur_cpp_inject_ns);
            record_hist(&mut self.metrics.total_sync_ns, idx, total_sync);
        }
    }
}

pub fn bridge_is_loaded(bridge: Res<RealBridgeResource>) -> bool {
    bridge.is_loaded()
}

pub fn no_bridge_error(bridge: Res<RealBridgeResource>) -> bool {
    !bridge.has_error()
}

/// Pulls the initial SDF entity snapshot, initial poses, and initial opt-in sensor
/// subscriptions from `RealBridgeResource` and spawns mirrored Bevy entities.
/// Must be called once right after `RealBridgeResource::load_live` and before Tick 1.
pub fn sync_initial_snapshot_into_world(world: &mut World) -> Result<(), BridgeError> {
    let (entities, subs, init_poses) = {
        let mut bridge = world.resource_mut::<RealBridgeResource>();
        let Some(backend) = bridge.backend.as_mut() else {
            return Ok(());
        };
        let entities = backend.get_entities()?;
        let subs = backend.get_subscriptions()?.to_vec();
        let init_poses = backend.pull_poses()?.to_vec();
        (entities, subs, init_poses)
    };

    let mut pose_map: HashMap<u64, PoseDelta> = HashMap::with_capacity(init_poses.len());
    for p in init_poses {
        pose_map.insert(p.entity, p);
    }

    let mut contact_set: HashSet<u64> = HashSet::new();
    let mut wrench_set: HashSet<u64> = HashSet::new();
    for s in &subs {
        match s.kind {
            GZ_SUB_CONTACT => {
                contact_set.insert(s.entity);
            }
            GZ_SUB_JOINT_WRENCH => {
                wrench_set.insert(s.entity);
            }
            _ => {}
        }
    }

    let mut spawned_map: Vec<(OwnedEntityDesc, Entity)> = Vec::with_capacity(entities.len());
    for desc in entities {
        let pose = pose_map
            .get(&desc.entity)
            .map(|p| Pose {
                x: p.x,
                y: p.y,
                z: p.z,
                qw: p.qw,
                qx: p.qx,
                qy: p.qy,
                qz: p.qz,
            })
            .unwrap_or_default();

        let mut ec = world.spawn((
            GzEntityId(desc.entity),
            GzParentId(desc.parent_entity),
            GzEntityKind::from_u32(desc.entity_kind),
            EntityName(desc.name.clone()),
            pose,
            Velocity::default(),
            JointState::default(),
            JointCmd::default(),
        ));

        if contact_set.contains(&desc.entity) {
            ec.insert((ContactSubscribed, ActiveContacts::default()));
        }
        if wrench_set.contains(&desc.entity) {
            ec.insert((JointWrenchSubscribed, JointWrench::default()));
        }

        let ent = ec.id();
        spawned_map.push((desc, ent));
    }

    // Stamp `last_initial_sync_tick` and advance the world change tick so Tick 1's
    // `Changed<T>` query ignores newly added, unmodified static entities.
    let init_tick = world.change_tick();
    world.increment_change_tick();

    let mut bridge = world.resource_mut::<RealBridgeResource>();
    bridge.metrics.initial_entities = spawned_map.len();
    for (desc, ent) in spawned_map {
        bridge.gz_to_entity.insert(desc.entity, ent);
        bridge.entity_to_gz.insert(ent, desc.entity);
        bridge.entity_meta.insert(desc.entity, desc);
    }
    bridge.initial_poses = pose_map;
    bridge.contact_subs = contact_set;
    bridge.wrench_subs = wrench_set;
    bridge.metrics.contact_subscriptions = bridge.contact_subs.len();
    bridge.metrics.joint_wrench_subscriptions = bridge.wrench_subs.len();
    bridge.last_initial_sync_tick = Some(init_tick);
    Ok(())
}

/// Steps real Gazebo once (`Server::RunOnce(false)`) and auto-attaches any lazily
/// discovered opt-in sensor subscriptions (e.g., `ForceTorque` creating
/// `JointTransmittedWrench` on Tick 1/2).
pub fn step_real_gazebo_system(
    mut commands: Commands,
    mut clock: ResMut<SimStepClock>,
    bridge: ResMut<RealBridgeResource>,
) {
    let bridge = bridge.into_inner();
    if bridge.last_error.is_some() {
        return;
    }
    let Some(backend) = bridge.backend.as_mut() else {
        return;
    };

    let stats = match backend.run_once() {
        Ok(s) => s,
        Err(err) => {
            bridge.last_error = Some(err);
            return;
        }
    };

    let paused_now = match backend.is_paused() {
        Ok(p) => p,
        Err(err) => {
            bridge.last_error = Some(err);
            return;
        }
    };

    let prev_sim_time = clock.sim_time;
    clock.sim_time = stats.sim_time;
    clock.dt = stats.dt;
    clock.iterations = stats.iterations;
    clock.paused = paused_now;
    bridge.cur_tick_paused = paused_now && (stats.sim_time - prev_sim_time).abs() < 1e-12;
    bridge.metrics.sim_time_s = stats.sim_time;
    bridge.cur_cpp_extract_ns = stats.cpp_extract_ns;
    bridge.cur_cpp_inject_ns = stats.cpp_inject_ns;
    bridge.cur_run_once_ns = stats.run_once_ns;

    // Auto-discover any lazily created opt-in subscriptions (typically on ticks 1..=3).
    if clock.step <= 5 || (clock.step % 100 == 0) {
        match backend.get_subscriptions() {
            Ok(subs) => {
                for s in subs {
                    match s.kind {
                        GZ_SUB_CONTACT => {
                            if bridge.contact_subs.insert(s.entity) {
                                if let Some(&ent) = bridge.gz_to_entity.get(&s.entity) {
                                    commands
                                        .entity(ent)
                                        .insert((ContactSubscribed, ActiveContacts::default()));
                                }
                            }
                        }
                        GZ_SUB_JOINT_WRENCH => {
                            if bridge.wrench_subs.insert(s.entity) {
                                if let Some(&ent) = bridge.gz_to_entity.get(&s.entity) {
                                    commands
                                        .entity(ent)
                                        .insert((JointWrenchSubscribed, JointWrench::default()));
                                }
                            }
                        }
                        _ => {}
                    }
                }
                bridge.metrics.contact_subscriptions = bridge.contact_subs.len();
                bridge.metrics.joint_wrench_subscriptions = bridge.wrench_subs.len();
            }
            Err(err) => {
                bridge.last_error = Some(err);
            }
        }
    }
}

/// Pulls ONLY dirty `Pose`, `Velocity`, `JointState`, opt-in `JointWrench`, and opt-in
/// `ActiveContacts` deltas from C++ into Bevy ECS, timing `ffi_bevy_ecs_ns`.
pub fn pull_from_gazebo_system(
    bridge: ResMut<RealBridgeResource>,
    mut pose_q: Query<&mut Pose>,
    mut vel_q: Query<&mut Velocity>,
    mut joint_q: Query<&mut JointState>,
    mut wrench_q: Query<&mut JointWrench>,
    mut contact_q: Query<&mut ActiveContacts>,
) {
    let bridge = bridge.into_inner();
    if bridge.last_error.is_some() {
        return;
    }
    let Some(backend) = bridge.backend.as_mut() else {
        return;
    };

    let t0 = Instant::now();

    // 1. Poses
    match backend.pull_poses() {
        Ok(deltas) => {
            bridge.metrics.total_poses_pulled += deltas.len() as u64;
            for d in deltas {
                if let Some(&ent) = bridge.gz_to_entity.get(&d.entity) {
                    if let Ok(mut p) = pose_q.get_mut(ent) {
                        p.x = d.x;
                        p.y = d.y;
                        p.z = d.z;
                        p.qw = d.qw;
                        p.qx = d.qx;
                        p.qy = d.qy;
                        p.qz = d.qz;
                    }
                }
            }
        }
        Err(err) => {
            bridge.last_error = Some(err);
            return;
        }
    }

    // 2. Velocities
    match backend.pull_velocities() {
        Ok(deltas) => {
            bridge.metrics.total_vels_pulled += deltas.len() as u64;
            for d in deltas {
                if let Some(&ent) = bridge.gz_to_entity.get(&d.entity) {
                    if let Ok(mut v) = vel_q.get_mut(ent) {
                        v.vx = d.vx;
                        v.vy = d.vy;
                        v.vz = d.vz;
                        v.wx = d.wx;
                        v.wy = d.wy;
                        v.wz = d.wz;
                    }
                }
            }
        }
        Err(err) => {
            bridge.last_error = Some(err);
            return;
        }
    }

    // 3. Joints (flat slab)
    match backend.pull_joints() {
        Ok((headers, values)) => {
            bridge.metrics.total_joints_pulled += headers.len() as u64;
            for h in headers {
                if let Some(&ent) = bridge.gz_to_entity.get(&h.entity) {
                    if let Ok(mut js) = joint_q.get_mut(ent) {
                        let p0 = h.pos_off as usize;
                        let p1 = p0.saturating_add(h.pos_len as usize).min(values.len());
                        js.positions.clear();
                        if p0 <= p1 {
                            js.positions.extend_from_slice(&values[p0..p1]);
                        }
                        let v0 = h.vel_off as usize;
                        let v1 = v0.saturating_add(h.vel_len as usize).min(values.len());
                        js.velocities.clear();
                        if v0 <= v1 {
                            js.velocities.extend_from_slice(&values[v0..v1]);
                        }
                    }
                }
            }
        }
        Err(err) => {
            bridge.last_error = Some(err);
            return;
        }
    }

    // 4. Opt-in Joint Wrenches
    match backend.pull_wrenches() {
        Ok(deltas) => {
            bridge.metrics.total_wrenches_pulled += deltas.len() as u64;
            for d in deltas {
                if let Some(&ent) = bridge.gz_to_entity.get(&d.entity) {
                    if let Ok(mut w) = wrench_q.get_mut(ent) {
                        w.fx = d.fx;
                        w.fy = d.fy;
                        w.fz = d.fz;
                        w.tx = d.tx;
                        w.ty = d.ty;
                        w.tz = d.tz;
                    }
                }
            }
        }
        Err(err) => {
            bridge.last_error = Some(err);
            return;
        }
    }

    // 5. Opt-in Contacts (flat ContactHeader + ContactPoint arrays)
    match backend.pull_contacts() {
        Ok((headers, points)) => {
            bridge.metrics.total_contact_headers_pulled += headers.len() as u64;
            bridge.metrics.total_contact_points_pulled += points.len() as u64;

            if !headers.is_empty() {
                // Clear existing pairs on each touched sensor entity once before appending.
                let mut cleared: HashSet<u64> = HashSet::new();
                for h in headers {
                    if let Some(&ent) = bridge.gz_to_entity.get(&h.sensor_entity) {
                        if let Ok(mut ac) = contact_q.get_mut(ent) {
                            if cleared.insert(h.sensor_entity) {
                                ac.pairs.clear();
                            }
                            let p0 = h.point_offset as usize;
                            let p1 = p0.saturating_add(h.point_count as usize).min(points.len());
                            let mut samples = Vec::with_capacity(p1.saturating_sub(p0));
                            if p0 <= p1 {
                                for pt in &points[p0..p1] {
                                    samples.push(ContactSample {
                                        px: pt.px,
                                        py: pt.py,
                                        pz: pt.pz,
                                        nx: pt.nx,
                                        ny: pt.ny,
                                        nz: pt.nz,
                                        depth: pt.depth,
                                        fx: pt.fx,
                                        fy: pt.fy,
                                        fz: pt.fz,
                                        tx: pt.tx,
                                        ty: pt.ty,
                                        tz: pt.tz,
                                    });
                                }
                            }
                            ac.pairs.push(ContactPair {
                                col1_entity: h.col1_entity,
                                col2_entity: h.col2_entity,
                                points: samples,
                            });
                        }
                    }
                }
            }
        }
        Err(err) => {
            bridge.last_error = Some(err);
            return;
        }
    }

    bridge.cur_ffi_bevy_ecs_ns += t0.elapsed().as_nanos() as u64;
}

/// Scans Bevy `Changed<T>` components (with Tick-1 `Added<T>` filtering), packs columnar
/// deltas into reused scratch buffers, and stages them across FFI to C++.
pub fn bevy_changed_reverse_scan_system(
    bridge: ResMut<RealBridgeResource>,
    ticks: SystemChangeTick,
    changed_poses: Query<(&GzEntityId, Ref<Pose>), Changed<Pose>>,
    changed_vels: Query<(&GzEntityId, Ref<Velocity>), Changed<Velocity>>,
    changed_joint_cmds: Query<(&GzEntityId, Ref<JointCmd>), Changed<JointCmd>>,
    changed_wrenches: Query<(&GzEntityId, Ref<JointWrench>), Changed<JointWrench>>,
    changed_contacts: Query<(&GzEntityId, Ref<ActiveContacts>), Changed<ActiveContacts>>,
) {
    let bridge = bridge.into_inner();
    if bridge.last_error.is_some() {
        return;
    }
    let Some(backend) = bridge.backend.as_mut() else {
        return;
    };

    let t0 = Instant::now();
    let this_run = ticks.this_run();
    let init_tick = bridge.last_initial_sync_tick;

    let is_real_change = |added: bool, last_changed: Tick| -> bool {
        if added {
            if let Some(sync_tick) = init_tick {
                if !last_changed.is_newer_than(sync_tick, this_run) {
                    return false;
                }
            }
        }
        true
    };

    let stage_kinematics = bridge.mode != ProbeMode::RustDiffDrive;

    bridge.pose_stage_buf.clear();
    if stage_kinematics {
        for (gz_id, pose) in &changed_poses {
            if !is_real_change(pose.is_added(), pose.last_changed()) {
                continue;
            }
            bridge.pose_stage_buf.push(PoseDelta {
                entity: gz_id.0,
                x: pose.x,
                y: pose.y,
                z: pose.z,
                qw: pose.qw,
                qx: pose.qx,
                qy: pose.qy,
                qz: pose.qz,
            });
        }
    }

    bridge.vel_stage_buf.clear();
    if stage_kinematics {
        for (gz_id, vel) in &changed_vels {
            if !is_real_change(vel.is_added(), vel.last_changed()) {
                continue;
            }
            bridge.vel_stage_buf.push(VelocityDelta {
                entity: gz_id.0,
                vx: vel.vx,
                vy: vel.vy,
                vz: vel.vz,
                wx: vel.wx,
                wy: vel.wy,
                wz: vel.wz,
            });
        }
    }

    bridge.joint_cmd_stage_buf.clear();
    for (gz_id, cmd) in &changed_joint_cmds {
        if !is_real_change(cmd.is_added(), cmd.last_changed()) {
            continue;
        }
        if !cmd.has_force && !cmd.has_vel {
            continue;
        }
        bridge.joint_cmd_stage_buf.push(JointCmdDelta {
            entity: gz_id.0,
            force: cmd.force,
            vel: cmd.vel,
            has_force: u8::from(cmd.has_force),
            has_vel: u8::from(cmd.has_vel),
            _pad: [0; 6],
        });
    }

    bridge.wrench_stage_buf.clear();
    for (gz_id, w) in &changed_wrenches {
        if !is_real_change(w.is_added(), w.last_changed()) {
            continue;
        }
        bridge.wrench_stage_buf.push(WrenchDelta {
            entity: gz_id.0,
            fx: w.fx,
            fy: w.fy,
            fz: w.fz,
            tx: w.tx,
            ty: w.ty,
            tz: w.tz,
        });
    }

    bridge.contact_header_stage_buf.clear();
    bridge.contact_point_stage_buf.clear();
    if stage_kinematics {
        for (gz_id, ac) in &changed_contacts {
            if !is_real_change(ac.is_added(), ac.last_changed()) {
                continue;
            }
            for pair in &ac.pairs {
                let point_offset = bridge.contact_point_stage_buf.len() as u32;
                for pt in &pair.points {
                    bridge.contact_point_stage_buf.push(ContactPoint {
                        px: pt.px,
                        py: pt.py,
                        pz: pt.pz,
                        nx: pt.nx,
                        ny: pt.ny,
                        nz: pt.nz,
                        depth: pt.depth,
                        fx: pt.fx,
                        fy: pt.fy,
                        fz: pt.fz,
                        tx: pt.tx,
                        ty: pt.ty,
                        tz: pt.tz,
                    });
                }
                bridge.contact_header_stage_buf.push(ContactHeader {
                    sensor_entity: gz_id.0,
                    col1_entity: pair.col1_entity,
                    col2_entity: pair.col2_entity,
                    point_offset,
                    point_count: pair.points.len() as u32,
                });
            }
        }
    }

    let poses_cnt = bridge.pose_stage_buf.len() as u64;
    let vels_cnt = bridge.vel_stage_buf.len() as u64;
    let jcmds_cnt = bridge.joint_cmd_stage_buf.len() as u64;
    let wrenches_cnt = bridge.wrench_stage_buf.len() as u64;
    let ch_cnt = bridge.contact_header_stage_buf.len() as u64;
    let cp_cnt = bridge.contact_point_stage_buf.len() as u64;

    if !bridge.pose_stage_buf.is_empty() {
        if let Err(err) = backend.stage_poses(&bridge.pose_stage_buf) {
            bridge.last_error = Some(err);
            return;
        }
    }
    if !bridge.vel_stage_buf.is_empty() {
        if let Err(err) = backend.stage_velocities(&bridge.vel_stage_buf) {
            bridge.last_error = Some(err);
            return;
        }
    }
    if !bridge.joint_cmd_stage_buf.is_empty() {
        if let Err(err) = backend.stage_joint_cmds(&bridge.joint_cmd_stage_buf) {
            bridge.last_error = Some(err);
            return;
        }
    }
    if !bridge.wrench_stage_buf.is_empty() {
        if let Err(err) = backend.stage_wrenches(&bridge.wrench_stage_buf) {
            bridge.last_error = Some(err);
            return;
        }
    }
    // In Mode 2, always invoke `stage_contacts` when contact subscriptions exist so C++
    // clears `ContactSensorData` during non-contact ticks.
    if !bridge.contact_header_stage_buf.is_empty()
        || (bridge.mode == ProbeMode::RustDrivesSensors && !bridge.contact_subs.is_empty())
    {
        if let Err(err) = backend.stage_contacts(
            &bridge.contact_header_stage_buf,
            &bridge.contact_point_stage_buf,
        ) {
            bridge.last_error = Some(err);
            return;
        }
    }

    bridge.metrics.total_poses_pushed += poses_cnt;
    bridge.metrics.total_vels_pushed += vels_cnt;
    bridge.metrics.total_joint_cmds_pushed += jcmds_cnt;
    bridge.metrics.total_wrenches_pushed += wrenches_cnt;
    bridge.metrics.total_contact_headers_pushed += ch_cnt;
    bridge.metrics.total_contact_points_pushed += cp_cnt;
    bridge.cur_bevy_changed_scan_ns += t0.elapsed().as_nanos() as u64;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::abi::{GZ_ENTITY_COLLISION, GZ_ENTITY_JOINT, GZ_ENTITY_LINK};
    use bevy_ecs::prelude::{IntoSystemConfigs, Schedule};

    pub(super) struct MockRealBridge {
        entities: Vec<OwnedEntityDesc>,
        subs: Vec<SensorSubDesc>,
        lazy_wrench_sub_tick: Option<(u64, u64)>,
        init_poses: Vec<PoseDelta>,
        tick: u64,
        dirty_poses: Vec<PoseDelta>,
        dirty_vels: Vec<VelocityDelta>,
        dirty_joint_headers: Vec<JointSlabHeader>,
        dirty_joint_vals: Vec<f64>,
        dirty_wrenches: Vec<WrenchDelta>,
        dirty_contact_headers: Vec<ContactHeader>,
        dirty_contact_points: Vec<ContactPoint>,
        staged_pose_counts: Vec<usize>,
        staged_wrench_counts: Vec<usize>,
        staged_contact_calls: Vec<usize>,
        fail_on_run_once: bool,
    }

    impl MockRealBridge {
        fn new(static_count: usize, fail_on_run_once: bool) -> Self {
            let mut entities = vec![
                OwnedEntityDesc {
                    entity: 1,
                    parent_entity: 0,
                    entity_kind: GZ_ENTITY_LINK,
                    name: "robot::link".into(),
                },
                OwnedEntityDesc {
                    entity: 2,
                    parent_entity: 1,
                    entity_kind: GZ_ENTITY_COLLISION,
                    name: "robot::link::col".into(),
                },
                OwnedEntityDesc {
                    entity: 3,
                    parent_entity: 0,
                    entity_kind: GZ_ENTITY_JOINT,
                    name: "robot::ft_joint".into(),
                },
            ];
            let mut init_poses = vec![PoseDelta {
                entity: 1,
                x: 0.0,
                y: 0.0,
                z: 1.0,
                qw: 1.0,
                qx: 0.0,
                qy: 0.0,
                qz: 0.0,
            }];
            for i in 0..static_count {
                let id = 100 + i as u64;
                entities.push(OwnedEntityDesc {
                    entity: id,
                    parent_entity: 0,
                    entity_kind: GZ_ENTITY_LINK,
                    name: format!("static_{}", i),
                });
                init_poses.push(PoseDelta {
                    entity: id,
                    x: i as f64,
                    y: 0.0,
                    z: 0.0,
                    qw: 1.0,
                    qx: 0.0,
                    qy: 0.0,
                    qz: 0.0,
                });
            }
            Self {
                entities,
                subs: vec![SensorSubDesc {
                    entity: 2,
                    kind: GZ_SUB_CONTACT,
                    _pad: 0,
                }],
                lazy_wrench_sub_tick: Some((2, 3)),
                init_poses,
                tick: 0,
                dirty_poses: Vec::new(),
                dirty_vels: Vec::new(),
                dirty_joint_headers: Vec::new(),
                dirty_joint_vals: Vec::new(),
                dirty_wrenches: Vec::new(),
                dirty_contact_headers: Vec::new(),
                dirty_contact_points: Vec::new(),
                staged_pose_counts: Vec::new(),
                staged_wrench_counts: Vec::new(),
                staged_contact_calls: Vec::new(),
                fail_on_run_once,
            }
        }

        pub(super) fn get_entities(&mut self) -> Result<Vec<OwnedEntityDesc>, BridgeError> {
            Ok(self.entities.clone())
        }

        pub(super) fn get_subscriptions(&mut self) -> Result<&[SensorSubDesc], BridgeError> {
            Ok(&self.subs)
        }

        pub(super) fn stage_poses(&mut self, deltas: &[PoseDelta]) -> Result<(), BridgeError> {
            self.staged_pose_counts.push(deltas.len());
            Ok(())
        }

        pub(super) fn stage_velocities(
            &mut self,
            _deltas: &[VelocityDelta],
        ) -> Result<(), BridgeError> {
            Ok(())
        }

        pub(super) fn stage_joint_cmds(
            &mut self,
            _deltas: &[JointCmdDelta],
        ) -> Result<(), BridgeError> {
            Ok(())
        }

        pub(super) fn stage_wrenches(&mut self, deltas: &[WrenchDelta]) -> Result<(), BridgeError> {
            self.staged_wrench_counts.push(deltas.len());
            Ok(())
        }

        pub(super) fn stage_contacts(
            &mut self,
            headers: &[ContactHeader],
            _points: &[ContactPoint],
        ) -> Result<(), BridgeError> {
            self.staged_contact_calls.push(headers.len());
            Ok(())
        }

        pub(super) fn run_once(&mut self) -> Result<StepStats, BridgeError> {
            if self.fail_on_run_once {
                return Err(BridgeError {
                    code: 100,
                    message: "mock C++ exception".into(),
                });
            }
            self.tick += 1;
            if let Some((t, joint_ent)) = self.lazy_wrench_sub_tick {
                if self.tick == t {
                    self.subs.push(SensorSubDesc {
                        entity: joint_ent,
                        kind: GZ_SUB_JOINT_WRENCH,
                        _pad: 0,
                    });
                }
            }
            self.dirty_poses = vec![PoseDelta {
                entity: 1,
                x: self.tick as f64 * 0.01,
                y: 0.0,
                z: 1.0,
                qw: 1.0,
                qx: 0.0,
                qy: 0.0,
                qz: 0.0,
            }];
            self.dirty_vels = vec![VelocityDelta {
                entity: 1,
                vx: 10.0,
                vy: 0.0,
                vz: 0.0,
                wx: 0.0,
                wy: 0.0,
                wz: 0.0,
            }];
            self.dirty_joint_headers = vec![JointSlabHeader {
                entity: 3,
                pos_off: 0,
                pos_len: 1,
                vel_off: 1,
                vel_len: 1,
            }];
            self.dirty_joint_vals = vec![self.tick as f64 * 0.1, 1.0];
            self.dirty_wrenches = if self.tick >= 2 {
                vec![WrenchDelta {
                    entity: 3,
                    fx: 5.0,
                    fy: 0.0,
                    fz: 10.0,
                    tx: 0.0,
                    ty: 1.0,
                    tz: 0.0,
                }]
            } else {
                Vec::new()
            };
            Ok(StepStats {
                sim_time: self.tick as f64 * 0.001,
                dt: 0.001,
                iterations: self.tick,
                cpp_extract_ns: 2000,
                cpp_inject_ns: 500,
                run_once_ns: 100_000,
            })
        }

        pub(super) fn pull_poses(&mut self) -> Result<&[PoseDelta], BridgeError> {
            if self.tick == 0 {
                Ok(&self.init_poses)
            } else {
                Ok(&self.dirty_poses)
            }
        }

        pub(super) fn pull_velocities(&mut self) -> Result<&[VelocityDelta], BridgeError> {
            Ok(&self.dirty_vels)
        }

        pub(super) fn pull_joints(&mut self) -> Result<(&[JointSlabHeader], &[f64]), BridgeError> {
            Ok((&self.dirty_joint_headers, &self.dirty_joint_vals))
        }

        pub(super) fn pull_wrenches(&mut self) -> Result<&[WrenchDelta], BridgeError> {
            Ok(&self.dirty_wrenches)
        }

        pub(super) fn pull_contacts(&mut self) -> Result<(&[ContactHeader], &[ContactPoint]), BridgeError> {
            Ok((&self.dirty_contact_headers, &self.dirty_contact_points))
        }
    }

    #[test]
    fn observe_real_tick1_filtering_and_lazy_subscription_discovery() {
        let mut world = World::new();
        world.insert_resource(SimStepClock::default());
        world.insert_resource(RealBridgeResource {
            backend: Some(BridgeBackend::Mock(MockRealBridge::new(200, false))),
            mode: ProbeMode::ObserveReal,
            ..RealBridgeResource::default()
        });

        sync_initial_snapshot_into_world(&mut world).unwrap();

        let mut schedule = Schedule::default();
        schedule.add_systems(
            (
                step_real_gazebo_system,
                pull_from_gazebo_system,
                bevy_changed_reverse_scan_system,
            )
                .chain(),
        );

        for step in 1..=10u64 {
            world.resource_mut::<SimStepClock>().step = step;
            world.resource_mut::<RealBridgeResource>().begin_tick();
            schedule.run(&mut world);
            assert!(!world.resource::<RealBridgeResource>().has_error());
            world.resource_mut::<RealBridgeResource>().finish_tick();
        }

        let bridge = world.resource::<RealBridgeResource>();
        assert_eq!(bridge.metrics.initial_entities, 203);
        assert_eq!(bridge.metrics.contact_subscriptions, 1);
        assert_eq!(bridge.metrics.joint_wrench_subscriptions, 1);
        assert_eq!(bridge.metrics.ticks_executed, 10);
        // Strictly 1 pose pushed per tick even on Tick 1 (200 idle static entities skipped!).
        assert_eq!(bridge.metrics.total_poses_pushed, 10);
        if let Some(BridgeBackend::Mock(mock)) = &bridge.backend {
            assert_eq!(mock.staged_pose_counts.len(), 10);
            assert!(mock.staged_pose_counts.iter().all(|&n| n == 1));
        } else {
            panic!("expected mock backend");
        }
    }

    #[test]
    fn error_from_run_once_sets_bridge_error_without_panicking() {
        let mut world = World::new();
        world.insert_resource(SimStepClock::default());
        world.insert_resource(RealBridgeResource {
            backend: Some(BridgeBackend::Mock(MockRealBridge::new(5, true))),
            mode: ProbeMode::ObserveReal,
            ..RealBridgeResource::default()
        });
        sync_initial_snapshot_into_world(&mut world).unwrap();

        let mut schedule = Schedule::default();
        schedule.add_systems(
            (
                step_real_gazebo_system,
                pull_from_gazebo_system,
                bevy_changed_reverse_scan_system,
            )
                .chain(),
        );
        world.resource_mut::<SimStepClock>().step = 1;
        schedule.run(&mut world);
        let err = world
            .resource_mut::<RealBridgeResource>()
            .take_error()
            .expect("expected captured bridge error");
        assert_eq!(err.code, 100);
        assert!(err.message.contains("mock C++ exception"));
    }

    #[test]
    fn mode2_driver_clears_non_contact_ticks_and_pushes_active_contacts_and_wrenches() {
        use crate::driver::{rust_driver_system, DriverConfig};

        let mut world = World::new();
        world.insert_resource(SimStepClock::default());
        world.insert_resource(DriverConfig {
            dt: 0.001,
            contact_start_step: 4,
            contact_end_step: 6,
            dvl_world_vx: 1.5,
        });
        world.insert_resource(RealBridgeResource {
            backend: Some(BridgeBackend::Mock(MockRealBridge::new(2, false))),
            mode: ProbeMode::RustDrivesSensors,
            ..RealBridgeResource::default()
        });
        sync_initial_snapshot_into_world(&mut world).unwrap();

        let mut schedule = Schedule::default();
        schedule.add_systems(
            (
                rust_driver_system,
                bevy_changed_reverse_scan_system,
                step_real_gazebo_system,
                pull_from_gazebo_system,
            )
                .chain(),
        );

        for step in 1..=8u64 {
            world.resource_mut::<SimStepClock>().step = step;
            world.resource_mut::<RealBridgeResource>().begin_tick();
            schedule.run(&mut world);
            assert!(!world.resource::<RealBridgeResource>().has_error());
            world.resource_mut::<RealBridgeResource>().finish_tick();
        }

        let bridge = world.resource::<RealBridgeResource>();
        if let Some(BridgeBackend::Mock(mock)) = &bridge.backend {
            // Steps 1..3: 0 contacts; Steps 4..6: 1 contact; Steps 7..8: 0 contacts!
            assert_eq!(mock.staged_contact_calls, vec![0, 0, 0, 1, 1, 1, 0, 0]);
            // Lazy wrench subscription discovered at end of Step 2 -> driven from Step 3..=8!
            assert_eq!(mock.staged_wrench_counts, vec![1, 1, 1, 1, 1, 1]);
        } else {
            panic!("expected mock backend");
        }
    }
}
