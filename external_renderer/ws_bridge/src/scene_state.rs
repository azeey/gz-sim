//! Compacted scene-state replay buffer for late-joining browser WebSocket tabs.
//!
//! Keeps structural creation/material/light/camera/geometry ops in deterministic
//! order, drops destroyed IDs, coalesces latest pose/scale/reparent/visual-flag
//! updates per node/light/sensor, and resets cleanly on `ClientDisconnect` or a
//! new authoritative `Handshake`.

use std::collections::{HashMap, HashSet};

use crate::protocol_v2::*;

const MAX_NAMESPACES: usize = 64;
const MAX_ENTRIES_PER_MAP: usize = 100_000;
const REPLAY_ITEMS_PER_BATCH: usize = 128;

#[derive(Clone, Debug)]
struct OrderedEntry<T> {
    order: u64,
    value: T,
}

#[derive(Clone, Debug, Default)]
pub struct NamespaceReplayState {
    pub prefix: String,
    pub client_id: u64,
    pub latest_seq: u64,
    pub sim_time: f64,
    pub has_scene_config: bool,
    pub scene_config: SceneConfigDelta,
    next_order: u64,
    materials: HashMap<u64, OrderedEntry<MaterialUpsert>>,
    nodes: HashMap<u64, OrderedEntry<NodeUpsert>>,
    lights: HashMap<u64, OrderedEntry<LightUpsert>>,
    sensors: HashMap<u64, OrderedEntry<SensorUpsert>>,
    dynamic_geoms: HashMap<u64, OrderedEntry<DynamicGeometryUpsert>>,
}

impl NamespaceReplayState {
    fn new(prefix: String) -> Self {
        Self {
            prefix,
            ..Default::default()
        }
    }

    fn alloc_order(&mut self) -> u64 {
        let o = self.next_order;
        self.next_order = self.next_order.wrapping_add(1);
        o
    }

    pub fn clear(&mut self) {
        self.has_scene_config = false;
        self.scene_config = SceneConfigDelta::default();
        self.materials.clear();
        self.nodes.clear();
        self.lights.clear();
        self.sensors.clear();
        self.dynamic_geoms.clear();
        self.next_order = 0;
    }

    pub fn is_empty(&self) -> bool {
        !self.has_scene_config
            && self.materials.is_empty()
            && self.nodes.is_empty()
            && self.lights.is_empty()
            && self.sensors.is_empty()
            && self.dynamic_geoms.is_empty()
    }

    pub fn apply_batch(&mut self, batch: &SceneDeltaBatch) {
        if batch.clear_namespace {
            self.clear();
        }
        if batch.client_id != 0 {
            self.client_id = batch.client_id;
        }
        if batch.seq > self.latest_seq || batch.clear_namespace {
            self.latest_seq = batch.seq;
        }
        self.sim_time = batch.sim_time;

        if batch.has_scene_config {
            self.has_scene_config = true;
            if batch.scene_config.has_ambient {
                self.scene_config.has_ambient = true;
                self.scene_config.ambient = batch.scene_config.ambient;
            }
            if batch.scene_config.has_background {
                self.scene_config.has_background = true;
                self.scene_config.background = batch.scene_config.background;
            }
            if batch.scene_config.has_sky {
                self.scene_config.has_sky = true;
                self.scene_config.sky_enabled = batch.scene_config.sky_enabled;
            }
            for kv in &batch.scene_config.properties {
                if let Some(existing) = self
                    .scene_config
                    .properties
                    .iter_mut()
                    .find(|p| p.key == kv.key)
                {
                    existing.value = kv.value.clone();
                } else {
                    self.scene_config.properties.push(kv.clone());
                }
            }
        }

        // Apply destroys first (consistent with Wire v2 order when replacing IDs).
        for id in &batch.destroy_dynamic_geoms {
            self.dynamic_geoms.remove(id);
        }
        for id in &batch.destroy_lights {
            self.lights.remove(id);
        }
        for id in &batch.destroy_sensors {
            self.sensors.remove(id);
        }
        for id in &batch.destroy_nodes {
            self.nodes.remove(id);
        }
        for id in &batch.destroy_materials {
            self.materials.remove(id);
        }

        // Materials
        for m in &batch.materials {
            if let Some(existing) = self.materials.get_mut(&m.material_id) {
                existing.value = m.clone();
            } else if self.materials.len() < MAX_ENTRIES_PER_MAP {
                let order = self.alloc_order();
                self.materials
                    .insert(m.material_id, OrderedEntry { order, value: m.clone() });
            }
        }

        // Nodes
        for n in &batch.nodes {
            if let Some(existing) = self.nodes.get_mut(&n.node_id) {
                existing.value = n.clone();
            } else if self.nodes.len() < MAX_ENTRIES_PER_MAP {
                let order = self.alloc_order();
                self.nodes
                    .insert(n.node_id, OrderedEntry { order, value: n.clone() });
            }
        }

        // Lights
        for l in &batch.lights {
            if let Some(existing) = self.lights.get_mut(&l.light_id) {
                existing.value = l.clone();
            } else if self.lights.len() < MAX_ENTRIES_PER_MAP {
                let order = self.alloc_order();
                self.lights
                    .insert(l.light_id, OrderedEntry { order, value: l.clone() });
            }
        }

        // Sensors
        for s in &batch.sensors {
            if let Some(existing) = self.sensors.get_mut(&s.sensor_id) {
                existing.value = s.clone();
            } else if self.sensors.len() < MAX_ENTRIES_PER_MAP {
                let order = self.alloc_order();
                self.sensors
                    .insert(s.sensor_id, OrderedEntry { order, value: s.clone() });
            }
        }

        // Dynamic geometries
        for dg in &batch.dynamic_geoms {
            if let Some(existing) = self.dynamic_geoms.get_mut(&dg.geom_id) {
                existing.value = dg.clone();
            } else if self.dynamic_geoms.len() < MAX_ENTRIES_PER_MAP {
                let order = self.alloc_order();
                self.dynamic_geoms
                    .insert(dg.geom_id, OrderedEntry { order, value: dg.clone() });
            }
        }

        // Coalesce transform updates directly onto stored nodes/lights/sensors.
        for t in &batch.transforms {
            if let Some(entry) = self.nodes.get_mut(&t.node_id) {
                entry.value.local_pose = t.local_pose;
                entry.value.local_scale = t.local_scale;
                if t.reparent {
                    entry.value.parent_id = t.parent_id;
                }
            }
            if let Some(entry) = self.lights.get_mut(&t.node_id) {
                entry.value.local_pose = t.local_pose;
                if t.reparent {
                    entry.value.parent_id = t.parent_id;
                }
            }
            if let Some(entry) = self.sensors.get_mut(&t.node_id) {
                entry.value.local_pose = t.local_pose;
                if t.reparent {
                    entry.value.parent_id = t.parent_id;
                }
            }
        }

        // Coalesce visual flag updates onto stored nodes.
        for vf in &batch.visual_flags {
            if vf.visual_id != 0 {
                if let Some(entry) = self.nodes.get_mut(&vf.visual_id) {
                    apply_visual_flags(&mut entry.value, vf);
                }
            } else if vf.entity_id != 0 {
                for entry in self.nodes.values_mut() {
                    if entry.value.entity_id == vf.entity_id {
                        apply_visual_flags(&mut entry.value, vf);
                    }
                }
            }
        }
    }

    /// Return all nodes sorted topologically (parents before children), preserving
    /// original creation order among siblings.
    fn sorted_nodes_topological(&self) -> Vec<NodeUpsert> {
        let mut by_order: Vec<(u64, u64)> = self
            .nodes
            .iter()
            .map(|(&id, e)| (e.order, id))
            .collect();
        by_order.sort_unstable_by_key(|&(ord, _)| ord);

        let mut visited: HashSet<u64> = HashSet::with_capacity(self.nodes.len());
        let mut in_stack: HashSet<u64> = HashSet::new();
        let mut out: Vec<NodeUpsert> = Vec::with_capacity(self.nodes.len());

        fn visit(
            id: u64,
            nodes: &HashMap<u64, OrderedEntry<NodeUpsert>>,
            visited: &mut HashSet<u64>,
            in_stack: &mut HashSet<u64>,
            out: &mut Vec<NodeUpsert>,
        ) {
            if visited.contains(&id) || in_stack.contains(&id) {
                return;
            }
            let Some(entry) = nodes.get(&id) else {
                return;
            };
            in_stack.insert(id);
            let pid = entry.value.parent_id;
            if pid != 0 && pid != id && nodes.contains_key(&pid) {
                visit(pid, nodes, visited, in_stack, out);
            }
            in_stack.remove(&id);
            visited.insert(id);
            out.push(entry.value.clone());
        }

        for (_, id) in by_order {
            visit(id, &self.nodes, &mut visited, &mut in_stack, &mut out);
        }
        out
    }

    fn sorted_materials(&self) -> Vec<MaterialUpsert> {
        let mut v: Vec<&OrderedEntry<MaterialUpsert>> = self.materials.values().collect();
        v.sort_unstable_by_key(|e| e.order);
        v.into_iter().map(|e| e.value.clone()).collect()
    }

    fn sorted_lights(&self) -> Vec<LightUpsert> {
        let mut v: Vec<&OrderedEntry<LightUpsert>> = self.lights.values().collect();
        v.sort_unstable_by_key(|e| e.order);
        v.into_iter().map(|e| e.value.clone()).collect()
    }

    fn sorted_sensors(&self) -> Vec<SensorUpsert> {
        let mut v: Vec<&OrderedEntry<SensorUpsert>> = self.sensors.values().collect();
        v.sort_unstable_by_key(|e| e.order);
        v.into_iter().map(|e| e.value.clone()).collect()
    }

    fn sorted_dynamic_geoms(&self) -> Vec<DynamicGeometryUpsert> {
        let mut v: Vec<&OrderedEntry<DynamicGeometryUpsert>> =
            self.dynamic_geoms.values().collect();
        v.sort_unstable_by_key(|e| e.order);
        v.into_iter().map(|e| e.value.clone()).collect()
    }

    /// Build compacted `SceneDeltaBatch`es for late-join replay or Snapshot RPC.
    pub fn build_replay_batches(&self, world_epoch: u64, max_items_per_batch: usize) -> Vec<SceneDeltaBatch> {
        let cap = max_items_per_batch.max(1);
        let mut batches: Vec<SceneDeltaBatch> = Vec::new();
        let make_batch = |clear_ns: bool| SceneDeltaBatch {
            client_id: self.client_id,
            namespace_prefix: self.prefix.clone(),
            world_epoch,
            seq: self.latest_seq,
            sim_time: self.sim_time,
            clear_namespace: clear_ns,
            ..Default::default()
        };
        let count_of = |b: &SceneDeltaBatch| {
            b.materials.len()
                + b.nodes.len()
                + b.lights.len()
                + b.sensors.len()
                + b.dynamic_geoms.len()
        };

        let mut first = make_batch(true);
        if self.has_scene_config {
            first.has_scene_config = true;
            first.scene_config = self.scene_config.clone();
        }
        batches.push(first);

        for m in self.sorted_materials() {
            if count_of(batches.last().unwrap()) >= cap {
                batches.push(make_batch(false));
            }
            batches.last_mut().unwrap().materials.push(m);
        }
        for n in self.sorted_nodes_topological() {
            if count_of(batches.last().unwrap()) >= cap {
                batches.push(make_batch(false));
            }
            batches.last_mut().unwrap().nodes.push(n);
        }
        for l in self.sorted_lights() {
            if count_of(batches.last().unwrap()) >= cap {
                batches.push(make_batch(false));
            }
            batches.last_mut().unwrap().lights.push(l);
        }
        for s in self.sorted_sensors() {
            if count_of(batches.last().unwrap()) >= cap {
                batches.push(make_batch(false));
            }
            batches.last_mut().unwrap().sensors.push(s);
        }
        for dg in self.sorted_dynamic_geoms() {
            if count_of(batches.last().unwrap()) >= cap {
                batches.push(make_batch(false));
            }
            batches.last_mut().unwrap().dynamic_geoms.push(dg);
        }

        batches
    }

    /// Compute Gazebo-frame world pose (position + quaternion) for a node by
    /// walking its parent chain.
    pub fn compute_world_pose(&self, node_id: u64) -> Pose3d {
        let mut chain: Vec<Pose3d> = Vec::new();
        let mut cur = node_id;
        let mut guard = 0usize;
        while cur != 0 && guard < 64 {
            guard += 1;
            let Some(entry) = self.nodes.get(&cur) else {
                break;
            };
            chain.push(entry.value.local_pose);
            cur = entry.value.parent_id;
        }
        let mut acc = Pose3d::default();
        for local in chain.into_iter().rev() {
            acc = compose_pose3d(acc, local);
        }
        acc
    }
}

fn apply_visual_flags(node: &mut NodeUpsert, vf: &VisualFlagsUpdate) {
    if (vf.mask_bits & VISUAL_FLAG_VISIBILITY_MASK) != 0 {
        node.visibility_flags = vf.visibility_mask;
    }
    if (vf.mask_bits & VISUAL_FLAG_DEPTH_CHECK) != 0 {
        node.depth_check_enabled = vf.depth_check_enabled;
    }
    if (vf.mask_bits & VISUAL_FLAG_WIREFRAME) != 0 {
        node.wireframe = vf.wireframe;
    }
    if (vf.mask_bits & VISUAL_FLAG_TRANSPARENCY) != 0 {
        node.transparency = vf.transparency_override;
    }
    if (vf.mask_bits & VISUAL_FLAG_VISIBLE) != 0 {
        node.visible = vf.visible;
    }
    if (vf.mask_bits & VISUAL_FLAG_CAST_SHADOWS) != 0 {
        node.cast_shadows = vf.cast_shadows;
    }
    if (vf.mask_bits & VISUAL_FLAG_MATERIAL) != 0 {
        node.material_id = vf.material_id;
    }
}

fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [ax, ay, az, aw] = a;
    let [bx, by, bz, bw] = b;
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

fn quat_rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let [qx, qy, qz, qw] = q;
    let [vx, vy, vz] = v;
    let tx = 2.0 * (qy * vz - qz * vy);
    let ty = 2.0 * (qz * vx - qx * vz);
    let tz = 2.0 * (qx * vy - qy * vx);
    [
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    ]
}

fn compose_pose3d(parent: Pose3d, child: Pose3d) -> Pose3d {
    let pq = [parent.qx, parent.qy, parent.qz, parent.qw];
    let cq = [child.qx, child.qy, child.qz, child.qw];
    let rpos = quat_rotate(pq, [child.px, child.py, child.pz]);
    let q = quat_mul(pq, cq);
    Pose3d {
        px: parent.px + rpos[0],
        py: parent.py + rpos[1],
        pz: parent.pz + rpos[2],
        qx: q[0],
        qy: q[1],
        qz: q[2],
        qw: q[3],
    }
}

fn estimate_half_extents(node: &NodeUpsert) -> [f64; 3] {
    let sx = node.local_scale.x.abs().max(1e-4);
    let sy = node.local_scale.y.abs().max(1e-4);
    let sz = node.local_scale.z.abs().max(1e-4);
    match node.geom_kind {
        GeometryKind::Box => [
            0.5 * (node.geom_params[0] as f64).abs().max(1e-4) * sx,
            0.5 * (node.geom_params[1] as f64).abs().max(1e-4) * sy,
            0.5 * (node.geom_params[2] as f64).abs().max(1e-4) * sz,
        ],
        GeometryKind::Sphere => {
            let r = (node.geom_params[0] as f64).abs().max(1e-4);
            [r * sx, r * sy, r * sz]
        }
        GeometryKind::Cylinder | GeometryKind::Cone => {
            let r = (node.geom_params[0] as f64).abs().max(1e-4);
            let h = 0.5 * (node.geom_params[1] as f64).abs().max(1e-4);
            [r * sx, r * sy, h * sz]
        }
        GeometryKind::Capsule => {
            let r = (node.geom_params[0] as f64).abs().max(1e-4);
            let h = 0.5 * (node.geom_params[1] as f64).abs().max(1e-4) + r;
            [r * sx, r * sy, h * sz]
        }
        GeometryKind::Plane => [
            0.5 * (node.geom_params[0] as f64).abs().max(1.0) * sx,
            0.5 * (node.geom_params[1] as f64).abs().max(1.0) * sy,
            0.01,
        ],
        _ => [0.5 * sx, 0.5 * sy, 0.5 * sz],
    }
}

#[derive(Clone, Debug)]
pub struct ClientRecord {
    pub client_id: u64,
    pub role: ClientRole,
    pub namespace_prefix: String,
    pub client_name: String,
}

#[derive(Debug)]
pub struct SceneReplayStore {
    pub next_client_id: u64,
    pub world_epoch: u64,
    pub authoritative_present: bool,
    pub authoritative_client_id: u64,
    pub clients: HashMap<u64, ClientRecord>,
    pub namespaces: HashMap<String, NamespaceReplayState>,
    pub cached_settings: RendererSettings,
    pub initial_settings: RendererSettings,
}

impl SceneReplayStore {
    pub fn new(initial_settings: RendererSettings) -> Self {
        Self {
            next_client_id: 1,
            world_epoch: 1,
            authoritative_present: false,
            authoritative_client_id: 0,
            clients: HashMap::new(),
            namespaces: HashMap::new(),
            cached_settings: initial_settings.clone(),
            initial_settings,
        }
    }

    /// Process a Zenoh `HandshakeRequest` immediately (never blocks `gz sim -s`).
    /// Returns `(encoded_handshake_reply, optional_reset_delta_to_broadcast_to_ws)`.
    pub fn handle_handshake(&mut self, req_bytes: &[u8]) -> (Vec<u8>, Option<Vec<u8>>) {
        let mut rep = HandshakeReply {
            protocol_version: PROTOCOL_VERSION_V2,
            accepted: 0,
            capabilities_mask: CAP_HDRI_SKY | CAP_RAY_TABLE | CAP_AREA_LIGHTS,
            supported_transports: 0,
            backend_name: "gz_remote_ws_bridge(v2)".to_string(),
            ..Default::default()
        };

        let Some(req) = decode_handshake_request(req_bytes) else {
            rep.error_message = "Malformed HandshakeRequest".to_string();
            return (encode_handshake_reply(&rep), None);
        };
        if req.protocol_version != PROTOCOL_VERSION_V2 {
            rep.error_message = format!("Unsupported protocol version: {}", req.protocol_version);
            return (encode_handshake_reply(&rep), None);
        }

        let cid = self.next_client_id;
        self.next_client_id += 1;

        let mut reset_delta: Option<Vec<u8>> = None;
        let ns_prefix = match req.role {
            ClientRole::Authoritative => {
                let had_world = self.authoritative_client_id != 0
                    || self.namespaces.contains_key("world");
                if had_world {
                    self.namespaces.remove("world");
                    self.world_epoch += 1;
                    let clear_batch = SceneDeltaBatch {
                        client_id: cid,
                        namespace_prefix: "world".to_string(),
                        world_epoch: self.world_epoch,
                        seq: 0,
                        clear_namespace: true,
                        ..Default::default()
                    };
                    reset_delta = Some(encode_scene_delta_batch(&clear_batch));
                }
                self.authoritative_client_id = cid;
                self.authoritative_present = true;
                "world".to_string()
            }
            ClientRole::OverlayClient => format!("gui/{cid}"),
            ClientRole::Standalone => {
                if self.authoritative_present {
                    format!("gui/{cid}")
                } else {
                    "world".to_string()
                }
            }
        };

        self.clients.insert(
            cid,
            ClientRecord {
                client_id: cid,
                role: req.role,
                namespace_prefix: ns_prefix.clone(),
                client_name: req.client_name,
            },
        );
        if self.namespaces.len() < MAX_NAMESPACES {
            self.namespaces
                .entry(ns_prefix.clone())
                .or_insert_with(|| NamespaceReplayState::new(ns_prefix));
        }

        rep.accepted = 1;
        rep.authoritative_present = if self.authoritative_present { 1 } else { 0 };
        rep.client_id = cid;
        rep.world_epoch = self.world_epoch;
        (encode_handshake_reply(&rep), reset_delta)
    }

    pub fn apply_scene_delta(&mut self, raw_bytes: &[u8]) -> Option<SceneDeltaBatch> {
        let batch = decode_scene_delta_batch(raw_bytes)?;
        let ns = if batch.namespace_prefix.is_empty() {
            self.clients
                .get(&batch.client_id)
                .map(|c| c.namespace_prefix.clone())
                .unwrap_or_else(|| "world".to_string())
        } else {
            batch.namespace_prefix.clone()
        };

        if !self.namespaces.contains_key(&ns) && self.namespaces.len() >= MAX_NAMESPACES {
            return Some(batch);
        }
        let state = self
            .namespaces
            .entry(ns.clone())
            .or_insert_with(|| NamespaceReplayState::new(ns));
        state.apply_batch(&batch);
        if batch.world_epoch > self.world_epoch {
            self.world_epoch = batch.world_epoch;
        }
        Some(batch)
    }

    pub fn apply_client_disconnect(&mut self, raw_bytes: &[u8]) -> Option<ClientDisconnect> {
        let dc = decode_client_disconnect(raw_bytes)?;
        let removed_client = self.clients.remove(&dc.client_id);
        let ns = if !dc.namespace_prefix.is_empty() {
            dc.namespace_prefix.clone()
        } else if let Some(ref c) = removed_client {
            c.namespace_prefix.clone()
        } else {
            String::new()
        };
        if !ns.is_empty() {
            self.namespaces.remove(&ns);
        }
        if dc.client_id == self.authoritative_client_id && dc.client_id != 0 {
            self.authoritative_client_id = 0;
            self.authoritative_present = false;
            self.namespaces.remove("world");
            self.world_epoch += 1;
        }
        Some(dc)
    }

    /// Build all compacted `SceneDeltaBatch` binary packets for a newly connected WS client.
    pub fn build_ws_replay_payloads(&self) -> Vec<Vec<u8>> {
        let mut keys: Vec<&String> = self.namespaces.keys().collect();
        keys.sort_by(|a, b| match (a.as_str() == "world", b.as_str() == "world") {
            (true, false) => std::cmp::Ordering::Less,
            (false, true) => std::cmp::Ordering::Greater,
            _ => a.cmp(b),
        });

        let mut out = Vec::new();
        for k in keys {
            if let Some(ns) = self.namespaces.get(k) {
                if ns.is_empty() {
                    continue;
                }
                for batch in ns.build_replay_batches(self.world_epoch, REPLAY_ITEMS_PER_BATCH) {
                    out.push(encode_scene_delta_batch(&batch));
                }
            }
        }
        out
    }

    /// Answer `Snapshot` RPC directly from the compacted world replay state.
    pub fn build_snapshot_chunks(&self) -> Vec<Vec<u8>> {
        let batches = if let Some(world) = self.namespaces.get("world") {
            world.build_replay_batches(self.world_epoch, 64)
        } else {
            vec![SceneDeltaBatch {
                namespace_prefix: "world".to_string(),
                world_epoch: self.world_epoch,
                seq: 0,
                clear_namespace: true,
                ..Default::default()
            }]
        };
        let total = batches.len() as u32;
        batches
            .into_iter()
            .enumerate()
            .map(|(idx, batch)| {
                encode_snapshot_chunk(&SnapshotChunk {
                    world_epoch: self.world_epoch,
                    chunk_index: idx as u32,
                    total_chunks: total,
                    batch,
                })
            })
            .collect()
    }

    /// Synthesize a valid `SceneMetaReply` fallback when no browser is connected
    /// (or when browser times out).
    pub fn build_fallback_scene_meta(&self) -> Vec<u8> {
        let mut rep = SceneMetaReply {
            world_epoch: self.world_epoch,
            latest_seq: self
                .namespaces
                .get("world")
                .map(|w| w.latest_seq)
                .unwrap_or(0),
            authoritative_present: if self.authoritative_present { 1 } else { 0 },
            entries: Vec::new(),
        };

        if let Some(world) = self.namespaces.get("world") {
            for node in world.sorted_nodes_topological() {
                let wp = world.compute_world_pose(node.node_id);
                let he = estimate_half_extents(&node);
                rep.entries.push(SceneMetaEntry {
                    entity_id: node.entity_id,
                    visual_id: node.node_id,
                    parent_id: node.parent_id,
                    name: node.name.clone(),
                    world_pose: wp,
                    aabb_min: Vec3d {
                        x: wp.px - he[0],
                        y: wp.py - he[1],
                        z: wp.pz - he[2],
                    },
                    aabb_max: Vec3d {
                        x: wp.px + he[0],
                        y: wp.py + he[1],
                        z: wp.pz + he[2],
                    },
                    is_visual: node.is_visual,
                    is_light: false,
                    has_local_aabb: true,
                    local_aabb_min: Vec3d {
                        x: -he[0],
                        y: -he[1],
                        z: -he[2],
                    },
                    local_aabb_max: Vec3d {
                        x: he[0],
                        y: he[1],
                        z: he[2],
                    },
                });
            }
            for light in world.sorted_lights() {
                rep.entries.push(SceneMetaEntry {
                    entity_id: 0,
                    visual_id: light.light_id,
                    parent_id: light.parent_id,
                    name: light.name.clone(),
                    world_pose: light.local_pose,
                    is_visual: false,
                    is_light: true,
                    ..Default::default()
                });
            }
        }
        encode_scene_meta_reply(&rep)
    }

    pub fn apply_fallback_renderer_settings(&mut self, req_bytes: &[u8]) -> Vec<u8> {
        let Some(req) = decode_renderer_settings_request(req_bytes) else {
            return encode_renderer_settings_reply(&RendererSettingsReply {
                ok: 0,
                error: "Malformed RendererSettingsRequest".to_string(),
                current: self.cached_settings.clone(),
            });
        };
        let mut ok = 1u8;
        let mut error = String::new();
        match req.op {
            RENDERER_OP_GET => {}
            RENDERER_OP_SET_TIER => {
                self.cached_settings.quality_tier = req.quality_tier.min(3);
            }
            RENDERER_OP_SET_FEATURES => {
                let mask = req.feature_mask & self.cached_settings.supported_features;
                self.cached_settings.enabled_features =
                    (self.cached_settings.enabled_features & !mask) | (req.feature_values & mask);
                if req.has_exposure_ev != 0 && req.exposure_ev.is_finite() {
                    self.cached_settings.exposure_ev = req.exposure_ev.clamp(2.0, 18.0);
                }
                if req.has_ibl_intensity != 0 && req.ibl_intensity.is_finite() {
                    self.cached_settings.ibl_intensity = req.ibl_intensity.clamp(0.0, 10_000.0);
                }
            }
            RENDERER_OP_RESET_DEFAULTS => {
                self.cached_settings = self.initial_settings.clone();
            }
            other => {
                ok = 0;
                error = format!("Unsupported RendererSettingsOp: {other}");
            }
        }
        encode_renderer_settings_reply(&RendererSettingsReply {
            ok,
            error,
            current: self.cached_settings.clone(),
        })
    }

    pub fn update_cached_settings_from_reply(&mut self, reply_bytes: &[u8]) {
        if let Some(rep) = decode_renderer_settings_reply(reply_bytes) {
            if rep.ok != 0 && !rep.current.backend_name.is_empty() {
                self.cached_settings = rep.current;
            }
        }
    }

    pub fn total_replayed_nodes(&self) -> usize {
        self.namespaces.values().map(|ns| ns.nodes.len()).sum()
    }

    /// Given a picked `entity_id` (which in `gz-sim` is typically a visual entity
    /// such as `box::box_link::box_visual`), walk up parent nodes to its parent
    /// link entity (`box::box_link`) so `ApplyLinkWrench` accepts it.
    pub fn resolve_wrench_entity_id(&self, entity_id: u64) -> u64 {
        if entity_id == 0 {
            return 0;
        }
        let Some(world) = self.namespaces.get("world") else {
            return entity_id;
        };
        // Prefer a node matching `entity_id` that carries geometry or a deeper
        // visual scoped name (`model::link::visual`).
        let start_node = world
            .nodes
            .values()
            .filter(|e| e.value.entity_id == entity_id)
            .max_by_key(|e| {
                (
                    e.value.geom_kind != GeometryKind::None,
                    e.value.name.matches("::").count(),
                )
            });
        let Some(mut cur_entry) = start_node else {
            return entity_id;
        };

        let mut resolved = entity_id;
        let mut guard = 0usize;
        while guard < 16 {
            guard += 1;
            let node = &cur_entry.value;
            let is_visual_child =
                node.geom_kind != GeometryKind::None || node.name.matches("::").count() >= 2;
            if !is_visual_child || node.parent_id == 0 {
                break;
            }
            let Some(parent_entry) = world.nodes.get(&node.parent_id) else {
                break;
            };
            if parent_entry.value.entity_id != 0 {
                resolved = parent_entry.value.entity_id;
            }
            cur_entry = parent_entry;
        }
        resolved
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_settings() -> RendererSettings {
        RendererSettings {
            quality_tier: 2,
            enabled_features: FEATURE_ALL_BEVY,
            supported_features: FEATURE_ALL_BEVY,
            exposure_ev: 9.7,
            ibl_intensity: 350.0,
            backend_name: "gz_remote_ws_bridge(v2)".to_string(),
        }
    }

    #[test]
    fn compaction_coalesces_transforms_flags_drops_destroyed_and_orders_topologically() {
        let mut store = SceneReplayStore::new(default_settings());

        // Handshake authoritative client
        let hs_req = encode_handshake_request(&HandshakeRequest {
            protocol_version: PROTOCOL_VERSION_V2,
            role: ClientRole::Authoritative,
            client_name: "gz-sim-server".into(),
            ..Default::default()
        });
        let (hs_rep_bytes, reset) = store.handle_handshake(&hs_req);
        assert!(reset.is_none());
        let hs_rep = decode_handshake_reply(&hs_rep_bytes).unwrap();
        assert_eq!(hs_rep.accepted, 1);
        assert_eq!(hs_rep.authoritative_present, 1);
        let cid = hs_rep.client_id;

        // Batch 1: child inserted BEFORE parent to test topological replay sorting,
        // plus a doomed node that will be destroyed in Batch 2.
        let b1 = SceneDeltaBatch {
            client_id: cid,
            namespace_prefix: "world".into(),
            world_epoch: hs_rep.world_epoch,
            seq: 1,
            has_scene_config: true,
            scene_config: SceneConfigDelta {
                has_ambient: true,
                ambient: [0.3, 0.3, 0.3, 1.0],
                has_sky: true,
                sky_enabled: 1,
                ..Default::default()
            },
            materials: vec![MaterialUpsert {
                material_id: 100,
                name: "red".into(),
                diffuse: [1.0, 0.0, 0.0, 1.0],
                ..Default::default()
            }],
            nodes: vec![
                NodeUpsert {
                    node_id: 20,
                    parent_id: 10,
                    entity_id: 200,
                    name: "box_visual".into(),
                    is_visual: true,
                    geom_kind: GeometryKind::Box,
                    material_id: 100,
                    ..Default::default()
                },
                NodeUpsert {
                    node_id: 10,
                    parent_id: 0,
                    entity_id: 100,
                    name: "box_link".into(),
                    is_visual: true,
                    geom_kind: GeometryKind::None,
                    ..Default::default()
                },
                NodeUpsert {
                    node_id: 30,
                    parent_id: 0,
                    entity_id: 300,
                    name: "temp_sphere".into(),
                    is_visual: true,
                    geom_kind: GeometryKind::Sphere,
                    ..Default::default()
                },
            ],
            ..Default::default()
        };
        store.apply_scene_delta(&encode_scene_delta_batch(&b1));

        // Batch 2: update pose & flags of node 20, destroy node 30.
        let b2 = SceneDeltaBatch {
            client_id: cid,
            namespace_prefix: "world".into(),
            world_epoch: hs_rep.world_epoch,
            seq: 2,
            transforms: vec![TransformUpdate {
                node_id: 20,
                local_pose: Pose3d {
                    px: 1.5,
                    py: -2.0,
                    pz: 3.0,
                    ..Default::default()
                },
                local_scale: Vec3d {
                    x: 2.0,
                    y: 2.0,
                    z: 2.0,
                },
                ..Default::default()
            }],
            visual_flags: vec![VisualFlagsUpdate {
                visual_id: 20,
                mask_bits: VISUAL_FLAG_VISIBLE | VISUAL_FLAG_WIREFRAME,
                visible: false,
                wireframe: true,
                ..Default::default()
            }],
            destroy_nodes: vec![30],
            ..Default::default()
        };
        store.apply_scene_delta(&encode_scene_delta_batch(&b2));

        // Wrench resolution maps leaf visual entity 200 -> parent link entity 100!
        assert_eq!(store.resolve_wrench_entity_id(200), 100);
        assert_eq!(store.resolve_wrench_entity_id(100), 100);

        let replay = store.build_ws_replay_payloads();
        assert_eq!(replay.len(), 1);
        let decoded = decode_scene_delta_batch(&replay[0]).unwrap();
        assert!(decoded.clear_namespace);
        assert!(decoded.has_scene_config);
        assert_eq!(decoded.scene_config.sky_enabled, 1);
        assert_eq!(decoded.materials.len(), 1);
        assert_eq!(decoded.nodes.len(), 2);
        // Topological order: parent (10) MUST come before child (20)!
        assert_eq!(decoded.nodes[0].node_id, 10);
        assert_eq!(decoded.nodes[1].node_id, 20);
        // Coalesced pose, scale, and visual flags preserved!
        assert!((decoded.nodes[1].local_pose.px - 1.5).abs() < 1e-9);
        assert!((decoded.nodes[1].local_scale.x - 2.0).abs() < 1e-9);
        assert!(!decoded.nodes[1].visible);
        assert!(decoded.nodes[1].wireframe);

        // ClientDisconnect resets world namespace cleanly
        let dc = encode_client_disconnect(&ClientDisconnect {
            client_id: cid,
            namespace_prefix: "world".into(),
        });
        store.apply_client_disconnect(&dc);
        assert!(!store.authoritative_present);
        assert!(store.build_ws_replay_payloads().is_empty());
    }

    #[test]
    fn resolve_wrench_walks_visual_container_and_leaf_to_parent_link() {
        let mut store = SceneReplayStore::new(default_settings());
        let batch = SceneDeltaBatch {
            client_id: 1,
            namespace_prefix: "world".into(),
            world_epoch: 1,
            seq: 1,
            nodes: vec![
                NodeUpsert {
                    node_id: 1,
                    parent_id: 0,
                    entity_id: 8,
                    name: "box".into(),
                    is_visual: true,
                    geom_kind: GeometryKind::None,
                    ..Default::default()
                },
                NodeUpsert {
                    node_id: 2,
                    parent_id: 1,
                    entity_id: 9,
                    name: "box::box_link".into(),
                    is_visual: true,
                    geom_kind: GeometryKind::None,
                    ..Default::default()
                },
                NodeUpsert {
                    node_id: 3,
                    parent_id: 2,
                    entity_id: 10,
                    name: "box::box_link::box_visual".into(),
                    is_visual: true,
                    geom_kind: GeometryKind::None,
                    ..Default::default()
                },
                NodeUpsert {
                    node_id: 4,
                    parent_id: 3,
                    entity_id: 10,
                    name: "box::box_link::box_visual::geom".into(),
                    is_visual: true,
                    geom_kind: GeometryKind::Box,
                    ..Default::default()
                },
            ],
            ..Default::default()
        };
        store.apply_scene_delta(&encode_scene_delta_batch(&batch));
        assert_eq!(store.resolve_wrench_entity_id(10), 9);
        assert_eq!(store.resolve_wrench_entity_id(9), 9);
        assert_eq!(store.resolve_wrench_entity_id(8), 8);
    }
}
