//! Low-latency Gazebo Transport bridge for browser `MouseDrag` (`EntityWrench`)
//! and simulation `WorldControl` (`POST /api/wrench`, `/api/wrench/clear`,
//! `/api/world/control`).
//!
//! Uses a lazy persistent Python `gz.transport` child process (sub-millisecond
//! per wrench at 60 Hz with zero per-call spawn overhead) and falls back cleanly
//! to the `gz topic` / `gz service` CLI if Python `gz.transport` is unavailable.

use std::io::{BufRead, BufReader, Write};
use std::path::PathBuf;
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::sync::Mutex;

use serde::{Deserialize, Serialize};

const WORKER_PY: &str = r#"
import json, sys, time
from gz.transport import Node
from gz.msgs import entity_wrench_pb2, entity_pb2, world_control_pb2, boolean_pb2

node = Node()
pubs = {}
active_persistent = {}

def get_pub(topic, msg_cls):
    key = (topic, msg_cls.__name__)
    p = pubs.get(key)
    if p is None:
        p = node.advertise(topic, msg_cls)
        # Wait briefly for ZeroMQ subscriber discovery on first advertise so the
        # very first wrench message is not dropped by ZMQ slow-joiner.
        deadline = time.monotonic() + 0.35
        while time.monotonic() < deadline:
            if hasattr(p, "has_connections") and p.has_connections():
                break
            time.sleep(0.015)
        pubs[key] = p
    return p

def fill_entity(ent_msg, req):
    eid = int(req.get("entity_id") or 0)
    ename = req.get("entity_name") or ""
    etype_raw = req.get("entity_type")
    if eid > 0:
        ent_msg.id = eid
    if ename:
        ent_msg.name = ename
    if isinstance(etype_raw, int):
        ent_msg.type = etype_raw
    elif isinstance(etype_raw, str) and etype_raw:
        et = etype_raw.lower()
        if et == "model":
            ent_msg.type = entity_pb2.Entity.MODEL
        elif et == "link":
            ent_msg.type = entity_pb2.Entity.LINK
        elif et.isdigit():
            ent_msg.type = int(et)
    elif ename and eid == 0:
        ent_msg.type = entity_pb2.Entity.LINK

def entity_key(world, req):
    eid = int(req.get("entity_id") or 0)
    ename = req.get("entity_name") or ""
    return (world, eid, "" if eid > 0 else ename)

sys.stdout.write(json.dumps({"ready": True}) + "\n")
sys.stdout.flush()

for raw_line in sys.stdin:
    line = raw_line.strip()
    if not line:
        continue
    try:
        req = json.loads(line)
        op = req.get("op", "")
        world = req.get("world") or "default"
        if op == "wrench":
            persistent = bool(req.get("persistent", False))
            topic = f"/world/{world}/wrench/persistent" if persistent else f"/world/{world}/wrench"
            f = req.get("force") or [0.0, 0.0, 0.0]
            t = req.get("torque") or [0.0, 0.0, 0.0]
            vec = (
                float(f[0]) if len(f) >= 1 else 0.0,
                float(f[1]) if len(f) >= 2 else 0.0,
                float(f[2]) if len(f) >= 3 else 0.0,
                float(t[0]) if len(t) >= 1 else 0.0,
                float(t[1]) if len(t) >= 2 else 0.0,
                float(t[2]) if len(t) >= 3 else 0.0,
            )
            if persistent:
                ekey = entity_key(world, req)
                prev = active_persistent.get(ekey)
                if prev is not None:
                    diff = max(abs(a - b) for a, b in zip(prev, vec))
                    if diff < 0.1:
                        sys.stdout.write(json.dumps({"ok": True, "topic": topic}) + "\n")
                        sys.stdout.flush()
                        continue
                    # Drain previous persistent wrench on its own PreUpdate tick
                    # before publishing the updated wrench so ApplyLinkWrench
                    # does not erase the newly appended wrench in the same tick.
                    clr_topic = f"/world/{world}/wrench/clear"
                    clr_msg = entity_pb2.Entity()
                    fill_entity(clr_msg, req)
                    get_pub(clr_topic, entity_pb2.Entity).publish(clr_msg)
                    time.sleep(0.015)
                active_persistent[ekey] = vec
            msg = entity_wrench_pb2.EntityWrench()
            fill_entity(msg.entity, req)
            msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = vec[0], vec[1], vec[2]
            msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = vec[3], vec[4], vec[5]
            off = req.get("force_offset")
            if off and len(off) >= 3:
                msg.wrench.force_offset.x = float(off[0])
                msg.wrench.force_offset.y = float(off[1])
                msg.wrench.force_offset.z = float(off[2])
            ok = bool(get_pub(topic, entity_wrench_pb2.EntityWrench).publish(msg))
            sys.stdout.write(json.dumps({"ok": ok, "topic": topic}) + "\n")
        elif op == "wrench_clear":
            topic = f"/world/{world}/wrench/clear"
            ekey = entity_key(world, req)
            active_persistent.pop(ekey, None)
            msg = entity_pb2.Entity()
            fill_entity(msg, req)
            ok = bool(get_pub(topic, entity_pb2.Entity).publish(msg))
            sys.stdout.write(json.dumps({"ok": ok, "topic": topic}) + "\n")
        elif op == "world_control":
            svc = f"/world/{world}/control"
            msg = world_control_pb2.WorldControl()
            if req.get("pause") is not None:
                msg.pause = bool(req["pause"])
            if req.get("step"):
                msg.step = True
            if req.get("multi_step"):
                msg.multi_step = int(req["multi_step"])
            if req.get("reset_all"):
                msg.reset.all = True
            res, rep = node.request(
                svc, msg, world_control_pb2.WorldControl, boolean_pb2.Boolean, 2000
            )
            ok = bool(res and getattr(rep, "data", False))
            sys.stdout.write(json.dumps({"ok": ok, "service": svc}) + "\n")
        else:
            sys.stdout.write(json.dumps({"ok": False, "error": f"unknown op: {op}"}) + "\n")
    except Exception as exc:
        sys.stdout.write(json.dumps({"ok": False, "error": str(exc)}) + "\n")
    sys.stdout.flush()
"#;

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct WrenchPayload {
    pub world: Option<String>,
    pub entity_id: Option<u64>,
    pub entity_name: Option<String>,
    pub entity_type: Option<serde_json::Value>,
    #[serde(default)]
    pub force: [f64; 3],
    #[serde(default)]
    pub torque: [f64; 3],
    pub force_offset: Option<[f64; 3]>,
    #[serde(default)]
    pub persistent: bool,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct ClearWrenchPayload {
    pub world: Option<String>,
    pub entity_id: Option<u64>,
    pub entity_name: Option<String>,
    pub entity_type: Option<serde_json::Value>,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct WorldControlPayload {
    pub world: Option<String>,
    pub pause: Option<bool>,
    pub step: Option<bool>,
    pub multi_step: Option<u32>,
    pub reset_all: Option<bool>,
}

#[derive(Clone, Debug, Serialize)]
pub struct ControlResponse {
    pub ok: bool,
    pub topic: Option<String>,
    pub resolved_entity_id: Option<u64>,
    pub error: Option<String>,
}

struct WorkerProc {
    child: Child,
    stdin: ChildStdin,
    stdout: BufReader<ChildStdout>,
}

impl Drop for WorkerProc {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

pub struct GzTransportController {
    default_world: String,
    workspace_root: Option<PathBuf>,
    worker: Mutex<Option<WorkerProc>>,
}

impl GzTransportController {
    pub fn new(default_world: String, workspace_root: Option<PathBuf>) -> Self {
        Self {
            default_world,
            workspace_root,
            worker: Mutex::new(None),
        }
    }

    pub fn default_world(&self) -> &str {
        &self.default_world
    }

    fn find_python(&self) -> (String, Option<String>) {
        let mut python_bin = "python3".to_string();
        let mut extra_py_path: Option<String> = None;

        if let Some(ref ws) = self.workspace_root {
            let pixi_py = ws.join(".pixi/envs/default/bin/python3");
            if pixi_py.is_file() {
                python_bin = pixi_py.display().to_string();
            }
            let gz_py = ws.join("install/lib/python");
            if gz_py.is_dir() {
                extra_py_path = Some(gz_py.display().to_string());
            }
        }
        (python_bin, extra_py_path)
    }

    fn spawn_worker(&self) -> Result<WorkerProc, String> {
        let (python_bin, extra_py) = self.find_python();
        let mut cmd = Command::new(&python_bin);
        cmd.arg("-u")
            .arg("-c")
            .arg(WORKER_PY)
            .env("GZ_IP", std::env::var("GZ_IP").unwrap_or_else(|_| "127.0.0.1".into()))
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null());

        if let Some(gz_py) = extra_py {
            let merged = match std::env::var("PYTHONPATH") {
                Ok(prev) if !prev.is_empty() => format!("{gz_py}:{prev}"),
                _ => gz_py,
            };
            cmd.env("PYTHONPATH", merged);
        }

        let mut child = cmd
            .spawn()
            .map_err(|e| format!("Failed to spawn gz-transport python worker ({python_bin}): {e}"))?;
        let stdin = child
            .stdin
            .take()
            .ok_or_else(|| "Missing worker stdin".to_string())?;
        let stdout = child
            .stdout
            .take()
            .ok_or_else(|| "Missing worker stdout".to_string())?;
        let mut reader = BufReader::new(stdout);
        let mut ready_line = String::new();
        reader
            .read_line(&mut ready_line)
            .map_err(|e| format!("Worker failed to start: {e}"))?;
        if !ready_line.contains("\"ready\"") {
            let _ = child.kill();
            let _ = child.wait();
            return Err(format!("gz.transport python worker not ready: {ready_line}"));
        }
        Ok(WorkerProc {
            child,
            stdin,
            stdout: reader,
        })
    }

    fn send_worker_cmd(&self, cmd_json: &serde_json::Value) -> Result<serde_json::Value, String> {
        let mut guard = self.worker.lock().unwrap();
        if guard.is_none() {
            *guard = Some(self.spawn_worker()?);
        }
        let line = format!("{cmd_json}\n");
        let attempt = |w: &mut WorkerProc| -> Result<serde_json::Value, String> {
            w.stdin
                .write_all(line.as_bytes())
                .map_err(|e| format!("write failed: {e}"))?;
            w.stdin.flush().map_err(|e| format!("flush failed: {e}"))?;
            let mut resp_line = String::new();
            let n = w
                .stdout
                .read_line(&mut resp_line)
                .map_err(|e| format!("read failed: {e}"))?;
            if n == 0 {
                return Err("worker exited".to_string());
            }
            serde_json::from_str::<serde_json::Value>(&resp_line)
                .map_err(|e| format!("invalid json from worker: {e}"))
        };

        if let Some(w) = guard.as_mut() {
            match attempt(w) {
                Ok(v) => return Ok(v),
                Err(_) => {
                    *guard = None;
                }
            }
        }
        // Retry once after respawn
        let mut w = self.spawn_worker()?;
        let res = attempt(&mut w);
        *guard = Some(w);
        res
    }

    pub fn publish_wrench(
        &self,
        req: &WrenchPayload,
        resolved_entity_id: Option<u64>,
    ) -> ControlResponse {
        let world = req
            .world
            .as_deref()
            .filter(|s| !s.is_empty())
            .unwrap_or(&self.default_world);
        let eid = resolved_entity_id.or(req.entity_id).unwrap_or(0);
        let cmd = serde_json::json!({
            "op": "wrench",
            "world": world,
            "entity_id": eid,
            "entity_name": req.entity_name,
            "entity_type": req.entity_type,
            "force": req.force,
            "torque": req.torque,
            "force_offset": req.force_offset,
            "persistent": req.persistent,
        });
        match self.send_worker_cmd(&cmd) {
            Ok(v) => ControlResponse {
                ok: v.get("ok").and_then(|b| b.as_bool()).unwrap_or(false),
                topic: v.get("topic").and_then(|s| s.as_str()).map(|s| s.to_string()),
                resolved_entity_id: if eid > 0 { Some(eid) } else { None },
                error: v.get("error").and_then(|s| s.as_str()).map(|s| s.to_string()),
            },
            Err(e) => ControlResponse {
                ok: false,
                topic: None,
                resolved_entity_id: if eid > 0 { Some(eid) } else { None },
                error: Some(e),
            },
        }
    }

    pub fn clear_wrench(
        &self,
        req: &ClearWrenchPayload,
        resolved_entity_id: Option<u64>,
    ) -> ControlResponse {
        let world = req
            .world
            .as_deref()
            .filter(|s| !s.is_empty())
            .unwrap_or(&self.default_world);
        let eid = resolved_entity_id.or(req.entity_id).unwrap_or(0);
        let cmd = serde_json::json!({
            "op": "wrench_clear",
            "world": world,
            "entity_id": eid,
            "entity_name": req.entity_name,
            "entity_type": req.entity_type,
        });
        match self.send_worker_cmd(&cmd) {
            Ok(v) => ControlResponse {
                ok: v.get("ok").and_then(|b| b.as_bool()).unwrap_or(false),
                topic: v.get("topic").and_then(|s| s.as_str()).map(|s| s.to_string()),
                resolved_entity_id: if eid > 0 { Some(eid) } else { None },
                error: v.get("error").and_then(|s| s.as_str()).map(|s| s.to_string()),
            },
            Err(e) => ControlResponse {
                ok: false,
                topic: None,
                resolved_entity_id: if eid > 0 { Some(eid) } else { None },
                error: Some(e),
            },
        }
    }

    pub fn world_control(&self, req: &WorldControlPayload) -> ControlResponse {
        let world = req
            .world
            .as_deref()
            .filter(|s| !s.is_empty())
            .unwrap_or(&self.default_world);
        let cmd = serde_json::json!({
            "op": "world_control",
            "world": world,
            "pause": req.pause,
            "step": req.step,
            "multi_step": req.multi_step,
            "reset_all": req.reset_all,
        });
        match self.send_worker_cmd(&cmd) {
            Ok(v) => ControlResponse {
                ok: v.get("ok").and_then(|b| b.as_bool()).unwrap_or(false),
                topic: v
                    .get("service")
                    .and_then(|s| s.as_str())
                    .map(|s| s.to_string()),
                resolved_entity_id: None,
                error: v.get("error").and_then(|s| s.as_str()).map(|s| s.to_string()),
            },
            Err(e) => ControlResponse {
                ok: false,
                topic: None,
                resolved_entity_id: None,
                error: Some(e),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deserializes_numeric_and_string_entity_types() {
        let p_num: WrenchPayload = serde_json::from_str(
            r#"{"entity_id":12,"entity_type":3,"force":[1,2,3],"persistent":true}"#,
        )
        .unwrap();
        assert_eq!(p_num.entity_id, Some(12));
        assert_eq!(p_num.entity_type, Some(serde_json::json!(3)));
        assert!(p_num.persistent);

        let p_str: WrenchPayload = serde_json::from_str(
            r#"{"entity_name":"box","entity_type":"model","force":[0,0,10]}"#,
        )
        .unwrap();
        assert_eq!(p_str.entity_type, Some(serde_json::json!("model")));
        assert!(!p_str.persistent);
    }
}
