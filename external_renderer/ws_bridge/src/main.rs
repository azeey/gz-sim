//! `gz_remote_ws_bridge`: Wire Protocol v2 Zenoh <-> WebSocket + Sandboxed HTTP
//! Asset Server + Static COOP/COEP Web Host for `gzweb` + Bevy WebGPU Wasm.

use std::collections::HashMap;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::extract::{Path as AxumPath, Query, State};
use axum::http::{HeaderMap, HeaderValue, Method, Request, StatusCode, header};
use axum::middleware::{self, Next};
use axum::response::{IntoResponse, Json, Response};
use axum::routing::{get, post};
use axum::{Router, body::Body};
use futures_util::{SinkExt, StreamExt};
use serde::{Deserialize, Serialize};
use tokio::sync::mpsc;

use gz_remote_ws_bridge::assets::{
    AssetStore, ResolveError, collect_asset_roots, resolve_under_root, serve_canonical_file,
};
use gz_remote_ws_bridge::gz_control::{
    ClearWrenchPayload, GzTransportController, WorldControlPayload, WrenchPayload,
};
use gz_remote_ws_bridge::protocol_v2::*;
use gz_remote_ws_bridge::scene_state::SceneReplayStore;
use gz_remote_ws_bridge::ws_protocol::{RpcKind, WsMsgType, decode_ws_frame, encode_ws_frame};
use gz_remote_ws_bridge::zenoh_ffi::ZenohSession;

struct CliConfig {
    bind: String,
    zenoh_endpoint: String,
    zenoh_listen: bool,
    session: String,
    world: String,
    world_dir: Option<PathBuf>,
    asset_roots: Vec<PathBuf>,
    static_dir: Option<PathBuf>,
    pkg_dir: Option<PathBuf>,
    gz_ws_port: Option<u16>,
    quality_tier: u8,
    exposure_ev: f32,
    ibl_intensity: f32,
    rpc_timeout_ms: u64,
    verbose: bool,
}

impl Default for CliConfig {
    fn default() -> Self {
        Self {
            bind: "127.0.0.1:8080".to_string(),
            zenoh_endpoint: "tcp/127.0.0.1:17447".to_string(),
            zenoh_listen: true,
            session: "default".to_string(),
            world: "default".to_string(),
            world_dir: None,
            asset_roots: Vec::new(),
            static_dir: None,
            pkg_dir: None,
            gz_ws_port: None,
            quality_tier: 2, // High
            exposure_ev: 9.7,
            ibl_intensity: 350.0,
            rpc_timeout_ms: 1500,
            verbose: false,
        }
    }
}

fn parse_quality_tier(s: &str) -> u8 {
    match s.to_ascii_lowercase().as_str() {
        "low" | "0" => 0,
        "medium" | "med" | "1" => 1,
        "high" | "2" => 2,
        "ultra" | "3" => 3,
        _ => 2,
    }
}

fn print_usage() {
    eprintln!(
        "Usage: gz_remote_ws_bridge [options]\n\
         \n\
         Options:\n\
           --bind <host:port>          HTTP/WS listen address (default: 127.0.0.1:8080)\n\
           --port <port>               HTTP/WS port on 127.0.0.1\n\
           --zenoh-endpoint <ep>       Zenoh v2 endpoint (default: tcp/127.0.0.1:17447)\n\
           --zenoh-connect             Connect to Zenoh endpoint instead of listening\n\
           --session <name>            Wire v2 session name (default: default)\n\
           --world <name>              World name for /api/info & /api/wrench defaults\n\
           --world-dir <dir>           World SDF directory added as allowed asset root\n\
           --asset-root <dir>          Allowed asset root directory (repeatable)\n\
           --static-dir <dir>          Optional static web root mounted at / (gzweb)\n\
           --pkg-dir <dir>             Optional Wasm pkg dir mounted at /pkg/\n\
           --gz-ws-port <port>         Optional gz-sim WebsocketServer port for /api/info\n\
           --quality <tier>            Initial quality tier: low|medium|high|ultra\n\
           --exposure-ev <ev>          Initial exposure EV100 (default: 9.7)\n\
           --ibl-intensity <lux>       Initial IBL intensity lux (default: 350.0)\n\
           --rpc-timeout-ms <ms>       Browser RPC forwarding timeout (default: 1500)\n\
           --verbose                   Verbose protocol logging\n\
           -h, --help                  Show this help"
    );
}

fn parse_cli() -> CliConfig {
    let mut cfg = CliConfig::default();
    let args: Vec<String> = std::env::args().collect();
    let mut i = 1usize;
    while i < args.len() {
        let flag = args[i].as_str();
        let next_val = |idx: &mut usize, name: &str| -> String {
            *idx += 1;
            if *idx >= args.len() {
                eprintln!("Error: {name} requires a value");
                std::process::exit(2);
            }
            args[*idx].clone()
        };
        match flag {
            "-h" | "--help" => {
                print_usage();
                std::process::exit(0);
            }
            "--bind" => cfg.bind = next_val(&mut i, flag),
            "--port" => {
                let p = next_val(&mut i, flag);
                cfg.bind = format!("127.0.0.1:{p}");
            }
            "--zenoh-endpoint" | "--endpoint" => cfg.zenoh_endpoint = next_val(&mut i, flag),
            "--zenoh-connect" => cfg.zenoh_listen = false,
            "--session" => cfg.session = next_val(&mut i, flag),
            "--world" => cfg.world = next_val(&mut i, flag),
            "--world-dir" => cfg.world_dir = Some(PathBuf::from(next_val(&mut i, flag))),
            "--asset-root" => cfg.asset_roots.push(PathBuf::from(next_val(&mut i, flag))),
            "--static-dir" => cfg.static_dir = Some(PathBuf::from(next_val(&mut i, flag))),
            "--pkg-dir" => cfg.pkg_dir = Some(PathBuf::from(next_val(&mut i, flag))),
            "--gz-ws-port" => {
                let v = next_val(&mut i, flag);
                cfg.gz_ws_port = v.parse::<u16>().ok();
            }
            "--quality" => cfg.quality_tier = parse_quality_tier(&next_val(&mut i, flag)),
            "--exposure-ev" => {
                if let Ok(v) = next_val(&mut i, flag).parse::<f32>() {
                    cfg.exposure_ev = v;
                }
            }
            "--ibl-intensity" => {
                if let Ok(v) = next_val(&mut i, flag).parse::<f32>() {
                    cfg.ibl_intensity = v;
                }
            }
            "--rpc-timeout-ms" => {
                if let Ok(v) = next_val(&mut i, flag).parse::<u64>() {
                    cfg.rpc_timeout_ms = v.max(50);
                }
            }
            "--verbose" => cfg.verbose = true,
            other => {
                eprintln!("Unknown argument: {other}");
                print_usage();
                std::process::exit(2);
            }
        }
        i += 1;
    }
    cfg
}

struct WsClientEntry {
    id: u64,
    tx: mpsc::UnboundedSender<Vec<u8>>,
}

struct BridgeCore {
    scene: SceneReplayStore,
    ws_clients: Vec<WsClientEntry>,
}

impl BridgeCore {
    fn new(initial_settings: RendererSettings) -> Self {
        Self {
            scene: SceneReplayStore::new(initial_settings),
            ws_clients: Vec::new(),
        }
    }

    fn broadcast_frame(&mut self, frame: Vec<u8>) {
        self.ws_clients
            .retain(|client| client.tx.send(frame.clone()).is_ok());
    }

    fn primary_ws_sender(&self) -> Option<mpsc::UnboundedSender<Vec<u8>>> {
        // Pick the most recently connected active browser tab as RPC responder.
        self.ws_clients.last().map(|c| c.tx.clone())
    }
}

struct AppState {
    session: String,
    gz_ws_port: Option<u16>,
    rpc_timeout_ms: u64,
    verbose: bool,
    core: Mutex<BridgeCore>,
    pending_rpcs: Mutex<HashMap<u32, std::sync::mpsc::SyncSender<Vec<u8>>>>,
    next_ws_client_id: AtomicU64,
    next_req_id: AtomicU32,
    assets: AssetStore,
    static_dir: Option<PathBuf>,
    pkg_dir: Option<PathBuf>,
    gz_ctrl: GzTransportController,
}

impl AppState {
    fn alloc_req_id(&self) -> u32 {
        loop {
            let v = self.next_req_id.fetch_add(1, Ordering::Relaxed);
            if v != 0 {
                return v;
            }
        }
    }

    /// Forward a Zenoh RPC request to the primary connected browser WS tab and
    /// await its binary `RpcReply` up to `timeout_ms`.
    fn forward_rpc_to_browser(
        &self,
        rpc_kind: RpcKind,
        req_bytes: &[u8],
        timeout_ms: u64,
    ) -> Option<Vec<u8>> {
        let sender = {
            let core = self.core.lock().unwrap();
            core.primary_ws_sender()
        }?;

        let req_id = self.alloc_req_id();
        let (tx, rx) = std::sync::mpsc::sync_channel::<Vec<u8>>(1);
        {
            let mut pending = self.pending_rpcs.lock().unwrap();
            pending.insert(req_id, tx);
        }

        let frame = encode_ws_frame(WsMsgType::RpcRequest, rpc_kind, req_id, req_bytes);
        if sender.send(frame).is_err() {
            let mut pending = self.pending_rpcs.lock().unwrap();
            pending.remove(&req_id);
            return None;
        }

        let res = rx.recv_timeout(Duration::from_millis(timeout_ms)).ok();
        {
            let mut pending = self.pending_rpcs.lock().unwrap();
            pending.remove(&req_id);
        }
        res
    }

    fn complete_browser_rpc_reply(&self, req_id: u32, payload: Vec<u8>) {
        let sender = {
            let mut pending = self.pending_rpcs.lock().unwrap();
            pending.remove(&req_id)
        };
        if let Some(tx) = sender {
            let _ = tx.try_send(payload);
        }
    }
}

/// Attach COOP, COEP, CORP, and permissive CORS headers on every HTTP response.
async fn coop_coep_cors_middleware(req: Request<Body>, next: Next) -> Response {
    if req.method() == Method::OPTIONS {
        let mut resp = StatusCode::NO_CONTENT.into_response();
        insert_security_headers(resp.headers_mut());
        return resp;
    }
    let mut resp = next.run(req).await;
    insert_security_headers(resp.headers_mut());
    resp
}

fn insert_security_headers(h: &mut HeaderMap) {
    h.insert(
        header::HeaderName::from_static("cross-origin-opener-policy"),
        HeaderValue::from_static("same-origin"),
    );
    h.insert(
        header::HeaderName::from_static("cross-origin-embedder-policy"),
        HeaderValue::from_static("require-corp"),
    );
    h.insert(
        header::HeaderName::from_static("cross-origin-resource-policy"),
        HeaderValue::from_static("cross-origin"),
    );
    h.insert(
        header::ACCESS_CONTROL_ALLOW_ORIGIN,
        HeaderValue::from_static("*"),
    );
    h.insert(
        header::ACCESS_CONTROL_ALLOW_METHODS,
        HeaderValue::from_static("GET, POST, HEAD, OPTIONS"),
    );
    h.insert(
        header::ACCESS_CONTROL_ALLOW_HEADERS,
        HeaderValue::from_static("Content-Type, If-None-Match"),
    );
    h.insert(
        header::ACCESS_CONTROL_EXPOSE_HEADERS,
        HeaderValue::from_static("ETag, Location, X-Resolved-Asset-Url"),
    );
}

// ============================================================================
// WebSocket Handler (`GET /ws/render/v2/{session}`)
// ============================================================================

async fn ws_render_handler(
    ws: WebSocketUpgrade,
    AxumPath(session): AxumPath<String>,
    State(state): State<Arc<AppState>>,
) -> Response {
    if session != state.session {
        return (
            StatusCode::NOT_FOUND,
            format!(
                "Unknown session '{}' (bridge active session is '{}')",
                session, state.session
            ),
        )
            .into_response();
    }
    ws.on_upgrade(move |socket| handle_ws_connection(socket, state))
}

async fn handle_ws_connection(socket: WebSocket, state: Arc<AppState>) {
    let client_id = state.next_ws_client_id.fetch_add(1, Ordering::Relaxed);
    let (tx, mut rx) = mpsc::unbounded_channel::<Vec<u8>>();

    // Atomically snapshot compacted replay batches AND register this WS client
    // under the same mutex lock so zero live deltas are missed or reordered!
    let replay_count = {
        let mut core = state.core.lock().unwrap();
        let replay_payloads = core.scene.build_ws_replay_payloads();
        let n = replay_payloads.len();
        for payload in replay_payloads {
            let frame = encode_ws_frame(WsMsgType::SceneDelta, RpcKind::None, 0, &payload);
            let _ = tx.send(frame);
        }
        core.ws_clients.push(WsClientEntry { id: client_id, tx });
        n
    };

    if state.verbose {
        eprintln!(
            "[ws-bridge] WS client #{client_id} connected (queued {replay_count} replay batch(es))"
        );
    }

    let (mut ws_sink, mut ws_stream) = socket.split();

    let send_task = tokio::spawn(async move {
        while let Some(frame) = rx.recv().await {
            if ws_sink.send(Message::Binary(frame.into())).await.is_err() {
                break;
            }
        }
    });

    while let Some(msg_res) = ws_stream.next().await {
        match msg_res {
            Ok(Message::Binary(data)) => {
                if let Some(frame) = decode_ws_frame(&data) {
                    if frame.msg_type == WsMsgType::RpcReply && frame.req_id != 0 {
                        if frame.rpc_kind == RpcKind::RendererSettings {
                            let mut core = state.core.lock().unwrap();
                            core.scene.update_cached_settings_from_reply(&frame.payload);
                        }
                        state.complete_browser_rpc_reply(frame.req_id, frame.payload);
                    }
                }
            }
            Ok(Message::Close(_)) | Err(_) => break,
            Ok(_) => {}
        }
    }

    send_task.abort();
    {
        let mut core = state.core.lock().unwrap();
        core.ws_clients.retain(|c| c.id != client_id);
    }
    if state.verbose {
        eprintln!("[ws-bridge] WS client #{client_id} disconnected");
    }
}

// ============================================================================
// HTTP Asset Server (`/assets/r/{root_idx}/{*rel_path}`, `/assets/resolve`, `/assets/manifest`)
// ============================================================================

async fn asset_by_root_handler(
    method: Method,
    AxumPath((root_idx, rel_path)): AxumPath<(usize, String)>,
    headers: HeaderMap,
    State(state): State<Arc<AppState>>,
) -> Response {
    match state.assets.resolve_by_root(root_idx, &rel_path) {
        Ok(canon) => {
            serve_canonical_file(
                canon,
                &headers,
                method == Method::HEAD,
                "public, max-age=3600",
            )
            .await
        }
        Err(ResolveError::Forbidden(msg)) => (StatusCode::FORBIDDEN, msg).into_response(),
        Err(ResolveError::NotFound(msg)) => (StatusCode::NOT_FOUND, msg).into_response(),
    }
}

#[derive(Deserialize)]
struct ResolveQuery {
    uri: String,
    mode: Option<String>,
}

async fn asset_resolve_handler(
    Query(q): Query<ResolveQuery>,
    State(state): State<Arc<AppState>>,
) -> Response {
    match state.assets.resolve_uri(&q.uri) {
        Ok(resolved) => {
            if q.mode.as_deref() == Some("json") {
                return Json(resolved).into_response();
            }
            let mut resp = (StatusCode::FOUND, "").into_response();
            if let Ok(loc) = HeaderValue::from_str(&resolved.url) {
                resp.headers_mut().insert(header::LOCATION, loc.clone());
                resp.headers_mut().insert(
                    header::HeaderName::from_static("x-resolved-asset-url"),
                    loc,
                );
            }
            resp
        }
        Err(ResolveError::Forbidden(msg)) => (StatusCode::FORBIDDEN, msg).into_response(),
        Err(ResolveError::NotFound(msg)) => (StatusCode::NOT_FOUND, msg).into_response(),
    }
}

async fn asset_manifest_handler(State(state): State<Arc<AppState>>) -> Response {
    #[derive(Serialize)]
    struct Manifest {
        roots: Vec<gz_remote_ws_bridge::assets::AssetRootInfo>,
    }
    Json(Manifest {
        roots: state.assets.manifest(),
    })
    .into_response()
}

// ============================================================================
// Static Web Hosting (`/` and `/pkg/`)
// ============================================================================

async fn serve_from_dir(
    dir_opt: Option<&Path>,
    rel_path: &str,
    headers: &HeaderMap,
    head_only: bool,
    cache_control: &'static str,
) -> Response {
    let Some(dir) = dir_opt else {
        return (StatusCode::NOT_FOUND, "Static hosting not configured").into_response();
    };
    let clean = rel_path.trim_start_matches('/');
    let effective = if clean.is_empty() { "index.html" } else { clean };
    match resolve_under_root(dir, effective) {
        Ok(canon) => serve_canonical_file(canon, headers, head_only, cache_control).await,
        Err(ResolveError::Forbidden(msg)) => (StatusCode::FORBIDDEN, msg).into_response(),
        Err(ResolveError::NotFound(_)) => {
            // Try `<effective>/index.html` if it's a subdirectory
            let sub_index = format!("{effective}/index.html");
            match resolve_under_root(dir, &sub_index) {
                Ok(canon) => serve_canonical_file(canon, headers, head_only, cache_control).await,
                Err(ResolveError::Forbidden(msg)) => (StatusCode::FORBIDDEN, msg).into_response(),
                Err(ResolveError::NotFound(msg)) => (StatusCode::NOT_FOUND, msg).into_response(),
            }
        }
    }
}

async fn pkg_file_handler(
    method: Method,
    AxumPath(rel_path): AxumPath<String>,
    headers: HeaderMap,
    State(state): State<Arc<AppState>>,
) -> Response {
    serve_from_dir(
        state.pkg_dir.as_deref(),
        &rel_path,
        &headers,
        method == Method::HEAD,
        "no-cache",
    )
    .await
}

async fn favicon_handler(
    method: Method,
    headers: HeaderMap,
    State(state): State<Arc<AppState>>,
) -> Response {
    if let Some(dir) = state.static_dir.as_deref() {
        if let Ok(canon) = resolve_under_root(dir, "favicon.ico") {
            return serve_canonical_file(
                canon,
                &headers,
                method == Method::HEAD,
                "public, max-age=3600",
            )
            .await;
        }
    }
    StatusCode::NO_CONTENT.into_response()
}

async fn static_root_handler(
    method: Method,
    headers: HeaderMap,
    State(state): State<Arc<AppState>>,
) -> Response {
    serve_from_dir(
        state.static_dir.as_deref(),
        "index.html",
        &headers,
        method == Method::HEAD,
        "no-cache",
    )
    .await
}

async fn static_file_handler(
    method: Method,
    AxumPath(rel_path): AxumPath<String>,
    headers: HeaderMap,
    State(state): State<Arc<AppState>>,
) -> Response {
    serve_from_dir(
        state.static_dir.as_deref(),
        &rel_path,
        &headers,
        method == Method::HEAD,
        "no-cache",
    )
    .await
}

// ============================================================================
// Control & Info JSON API (`/api/info`, `/api/wrench`, `/api/wrench/clear`, `/api/world/control`)
// ============================================================================

async fn api_info_handler(State(state): State<Arc<AppState>>) -> Response {
    #[derive(Serialize)]
    struct ApiInfo {
        session: String,
        world: String,
        ws_url: String,
        gz_ws_port: Option<u16>,
        connected_clients: usize,
        authoritative_present: bool,
        world_epoch: u64,
        replayed_nodes: usize,
        asset_roots: usize,
        wrench_enabled: bool,
    }
    let core = state.core.lock().unwrap();
    Json(ApiInfo {
        session: state.session.clone(),
        world: state.gz_ctrl.default_world().to_string(),
        ws_url: format!("/ws/render/v2/{}", state.session),
        gz_ws_port: state.gz_ws_port,
        connected_clients: core.ws_clients.len(),
        authoritative_present: core.scene.authoritative_present,
        world_epoch: core.scene.world_epoch,
        replayed_nodes: core.scene.total_replayed_nodes(),
        asset_roots: state.assets.roots().len(),
        wrench_enabled: true,
    })
    .into_response()
}

async fn api_wrench_handler(
    State(state): State<Arc<AppState>>,
    Json(payload): Json<WrenchPayload>,
) -> Response {
    let resolved_eid = payload.entity_id.map(|eid| {
        let core = state.core.lock().unwrap();
        core.scene.resolve_wrench_entity_id(eid)
    });
    let st = state.clone();
    let res = tokio::task::spawn_blocking(move || st.gz_ctrl.publish_wrench(&payload, resolved_eid))
        .await
        .unwrap_or_else(|e| gz_remote_ws_bridge::gz_control::ControlResponse {
            ok: false,
            topic: None,
            resolved_entity_id: resolved_eid,
            error: Some(format!("join error: {e}")),
        });
    Json(res).into_response()
}

async fn api_wrench_clear_handler(
    State(state): State<Arc<AppState>>,
    Json(payload): Json<ClearWrenchPayload>,
) -> Response {
    let resolved_eid = payload.entity_id.map(|eid| {
        let core = state.core.lock().unwrap();
        core.scene.resolve_wrench_entity_id(eid)
    });
    let st = state.clone();
    let res = tokio::task::spawn_blocking(move || st.gz_ctrl.clear_wrench(&payload, resolved_eid))
        .await
        .unwrap_or_else(|e| gz_remote_ws_bridge::gz_control::ControlResponse {
            ok: false,
            topic: None,
            resolved_entity_id: resolved_eid,
            error: Some(format!("join error: {e}")),
        });
    Json(res).into_response()
}

async fn api_world_control_handler(
    State(state): State<Arc<AppState>>,
    Json(payload): Json<WorldControlPayload>,
) -> Response {
    let st = state.clone();
    let res = tokio::task::spawn_blocking(move || st.gz_ctrl.world_control(&payload))
        .await
        .unwrap_or_else(|e| gz_remote_ws_bridge::gz_control::ControlResponse {
            ok: false,
            topic: None,
            resolved_entity_id: None,
            error: Some(format!("join error: {e}")),
        });
    Json(res).into_response()
}

// ============================================================================
// Zenoh v2 Bridge Setup
// ============================================================================

struct ZenohBridgeHandles {
    _session: ZenohSession,
    _sub_delta: gz_remote_ws_bridge::zenoh_ffi::ZenohSubscriber,
    _sub_disconnect: gz_remote_ws_bridge::zenoh_ffi::ZenohSubscriber,
    _queryables: Vec<gz_remote_ws_bridge::zenoh_ffi::ZenohQueryable>,
}

fn start_zenoh_bridge(
    endpoint: &str,
    listen_mode: bool,
    session_name: &str,
    state: Arc<AppState>,
) -> Result<ZenohBridgeHandles, String> {
    let zsess = ZenohSession::open(endpoint, listen_mode, 32 * 1024 * 1024)
        .ok_or_else(|| format!("Failed to open Zenoh session on '{endpoint}'"))?;

    // 1. Reliable Pub/Sub: scene_delta
    let (sub_delta, rx_delta) = zsess
        .declare_subscriber(&topics::scene_delta_pub(session_name))
        .ok_or_else(|| "Failed to declare scene_delta subscriber".to_string())?;
    {
        let st = state.clone();
        std::thread::Builder::new()
            .name("ws-bridge-delta".to_string())
            .spawn(move || {
                while let Ok(sample) = rx_delta.recv() {
                    let frame = encode_ws_frame(
                        WsMsgType::SceneDelta,
                        RpcKind::None,
                        0,
                        &sample.data,
                    );
                    let mut core = st.core.lock().unwrap();
                    let _ = core.scene.apply_scene_delta(&sample.data);
                    core.broadcast_frame(frame);
                }
            })
            .map_err(|e| format!("Failed to spawn delta thread: {e}"))?;
    }

    // 2. Reliable Pub/Sub: client_disconnect
    let (sub_disconnect, rx_disconnect) = zsess
        .declare_subscriber(&topics::client_disconnect_pub(session_name))
        .ok_or_else(|| "Failed to declare client_disconnect subscriber".to_string())?;
    {
        let st = state.clone();
        std::thread::Builder::new()
            .name("ws-bridge-disconnect".to_string())
            .spawn(move || {
                while let Ok(sample) = rx_disconnect.recv() {
                    let frame = encode_ws_frame(
                        WsMsgType::ClientDisconnect,
                        RpcKind::None,
                        0,
                        &sample.data,
                    );
                    let mut core = st.core.lock().unwrap();
                    let _ = core.scene.apply_client_disconnect(&sample.data);
                    core.broadcast_frame(frame);
                }
            })
            .map_err(|e| format!("Failed to spawn disconnect thread: {e}"))?;
    }

    let mut queryables = Vec::with_capacity(8);

    // 3. Queryable: Handshake (ALWAYS answered immediately — never blocks gz sim -s!)
    {
        let st = state.clone();
        let q = zsess
            .declare_queryable(&topics::handshake_query(session_name), move |req, reply| {
                let (rep_bytes, reset_delta) = {
                    let mut core = st.core.lock().unwrap();
                    let (rep, reset) = core.scene.handle_handshake(req);
                    if let Some(ref rd) = reset {
                        let frame = encode_ws_frame(WsMsgType::SceneDelta, RpcKind::None, 0, rd);
                        core.broadcast_frame(frame);
                    }
                    (rep, reset)
                };
                if st.verbose {
                    eprintln!(
                        "[ws-bridge] Handshake answered immediately (reset_world={})",
                        reset_delta.is_some()
                    );
                }
                reply(&rep_bytes, false);
            })
            .ok_or_else(|| "Failed to declare handshake queryable".to_string())?;
        queryables.push(q);
    }

    // 4. Queryable: Snapshot (answered directly from compacted replay state)
    {
        let st = state.clone();
        let q = zsess
            .declare_queryable(&topics::snapshot_query(session_name), move |_req, reply| {
                let chunks = {
                    let core = st.core.lock().unwrap();
                    core.scene.build_snapshot_chunks()
                };
                for chunk in chunks {
                    reply(&chunk, false);
                }
            })
            .ok_or_else(|| "Failed to declare snapshot queryable".to_string())?;
        queryables.push(q);
    }

    // 5. Queryable: SceneMeta (forward to browser if connected, else compacted fallback)
    {
        let st = state.clone();
        let q = zsess
            .declare_queryable(&topics::scene_meta_query(session_name), move |req, reply| {
                if let Some(rep) =
                    st.forward_rpc_to_browser(RpcKind::SceneMeta, req, st.rpc_timeout_ms)
                {
                    if decode_scene_meta_reply(&rep).is_some() {
                        reply(&rep, false);
                        return;
                    }
                }
                let fallback = {
                    let core = st.core.lock().unwrap();
                    core.scene.build_fallback_scene_meta()
                };
                reply(&fallback, false);
            })
            .ok_or_else(|| "Failed to declare scene_meta queryable".to_string())?;
        queryables.push(q);
    }

    // 6. Queryable: RayPick (forward to browser if connected, else clean miss)
    {
        let st = state.clone();
        let q = zsess
            .declare_queryable(&topics::ray_pick_query(session_name), move |req, reply| {
                if let Some(rep) =
                    st.forward_rpc_to_browser(RpcKind::RayPick, req, st.rpc_timeout_ms)
                {
                    if decode_ray_pick_reply(&rep).is_some() {
                        reply(&rep, false);
                        return;
                    }
                }
                let miss = encode_ray_pick_reply(&RayPickReply::default());
                reply(&miss, false);
            })
            .ok_or_else(|| "Failed to declare ray_pick queryable".to_string())?;
        queryables.push(q);
    }

    // 7. Queryable: SensorBatch (forward to browser if connected with bounded timeout,
    //    else immediate valid empty SensorBatchResult so gz sim -s never stalls)
    {
        let st = state.clone();
        let q = zsess
            .declare_queryable(&topics::sensor_batch_query(session_name), move |req, reply| {
                if let Some(rep) =
                    st.forward_rpc_to_browser(RpcKind::SensorBatch, req, st.rpc_timeout_ms)
                {
                    if decode_sensor_batch_result(&rep).is_some() {
                        reply(&rep, true);
                        return;
                    }
                }
                let trig = decode_sensor_batch_trigger(req).unwrap_or_default();
                let epoch = {
                    let core = st.core.lock().unwrap();
                    core.scene.world_epoch
                };
                let empty = encode_sensor_batch_result(&SensorBatchResult {
                    world_epoch: epoch,
                    batch_seq: trig.batch_seq,
                    sim_time: trig.sim_time,
                    results: Vec::new(),
                });
                reply(&empty, false);
            })
            .ok_or_else(|| "Failed to declare sensor_batch queryable".to_string())?;
        queryables.push(q);
    }

    // 8. Queryable: ViewportConfig (forward to browser if connected, else valid ack)
    {
        let st = state.clone();
        let q = zsess
            .declare_queryable(&topics::viewport_config_query(session_name), move |req, reply| {
                if let Some(rep) =
                    st.forward_rpc_to_browser(RpcKind::ViewportConfig, req, st.rpc_timeout_ms)
                {
                    if decode_viewport_config_reply(&rep).is_some() {
                        reply(&rep, false);
                        return;
                    }
                }
                let vp = decode_viewport_config(req).unwrap_or_default();
                let fallback = encode_viewport_config_reply(&ViewportConfigReply {
                    ok: 1,
                    camera_id: vp.camera_id,
                    generation: 1,
                    width: vp.width,
                    height: vp.height,
                    pixel_format: vp.pixel_format,
                    active_transport: 0,
                    shm_name: String::new(),
                    error_message: String::new(),
                });
                reply(&fallback, false);
            })
            .ok_or_else(|| "Failed to declare viewport_config queryable".to_string())?;
        queryables.push(q);
    }

    // 9. Queryable: AssetBlob (serve directly from sandboxed AssetStore if found, else forward/not-found)
    {
        let st = state.clone();
        let q = zsess
            .declare_queryable(&topics::asset_blob_query(session_name), move |req, reply| {
                let decoded = decode_asset_blob_request(req).unwrap_or_default();
                if let Ok(resolved) = st.assets.resolve_uri(&decoded.uri) {
                    if let Ok(bytes) = std::fs::read(&resolved.canonical_path) {
                        let ext = resolved
                            .canonical_path
                            .extension()
                            .and_then(|s| s.to_str())
                            .unwrap_or("")
                            .to_ascii_lowercase();
                        let kind = match ext.as_str() {
                            "glb" | "gltf" => AssetKind::MeshGltf,
                            "dae" => AssetKind::MeshCollada,
                            "obj" => AssetKind::MeshObj,
                            "stl" => AssetKind::MeshStl,
                            "hdr" | "exr" => AssetKind::EnvironmentHdr,
                            "png" | "jpg" | "jpeg" | "webp" => AssetKind::Texture2D,
                            _ => AssetKind::Unknown,
                        };
                        let rep = encode_asset_blob_reply(&AssetBlobReply {
                            asset_id: decoded.asset_id,
                            found: 1,
                            kind,
                            extension: ext,
                            data: bytes,
                        });
                        reply(&rep, true);
                        return;
                    }
                }
                if let Some(rep) =
                    st.forward_rpc_to_browser(RpcKind::AssetBlob, req, st.rpc_timeout_ms)
                {
                    if decode_asset_blob_reply(&rep).is_some() {
                        reply(&rep, true);
                        return;
                    }
                }
                let miss = encode_asset_blob_reply(&AssetBlobReply {
                    asset_id: decoded.asset_id,
                    found: 0,
                    ..Default::default()
                });
                reply(&miss, false);
            })
            .ok_or_else(|| "Failed to declare asset_blob queryable".to_string())?;
        queryables.push(q);
    }

    // 10. Queryable: RendererSettings (forward to browser if connected, else bridge cached settings)
    {
        let st = state.clone();
        let q = zsess
            .declare_queryable(
                &topics::renderer_settings_query(session_name),
                move |req, reply| {
                    if let Some(rep) = st.forward_rpc_to_browser(
                        RpcKind::RendererSettings,
                        req,
                        st.rpc_timeout_ms,
                    ) {
                        if decode_renderer_settings_reply(&rep).is_some() {
                            let mut core = st.core.lock().unwrap();
                            core.scene.update_cached_settings_from_reply(&rep);
                            reply(&rep, false);
                            return;
                        }
                    }
                    let fallback = {
                        let mut core = st.core.lock().unwrap();
                        core.scene.apply_fallback_renderer_settings(req)
                    };
                    reply(&fallback, false);
                },
            )
            .ok_or_else(|| "Failed to declare renderer_settings queryable".to_string())?;
        queryables.push(q);
    }

    Ok(ZenohBridgeHandles {
        _session: zsess,
        _sub_delta: sub_delta,
        _sub_disconnect: sub_disconnect,
        _queryables: queryables,
    })
}

fn detect_dirs() -> (Option<PathBuf>, Option<PathBuf>) {
    let exe = std::env::current_exe().ok();
    let cwd = std::env::current_dir().ok();
    let start = exe
        .as_deref()
        .and_then(|p| p.parent())
        .or(cwd.as_deref());

    let mut ext_dir: Option<PathBuf> = None;
    let mut ws_root: Option<PathBuf> = None;
    if let Some(s) = start {
        for anc in s.ancestors() {
            if ext_dir.is_none()
                && anc.file_name().and_then(|n| n.to_str()) == Some("external_renderer")
            {
                ext_dir = Some(anc.to_path_buf());
            }
            if ws_root.is_none() && anc.join("install/lib/python/gz").is_dir() {
                ws_root = Some(anc.to_path_buf());
            }
        }
    }
    if ext_dir.is_none() {
        if let Some(ref c) = cwd {
            let cand = c.join("src/gz-sim/external_renderer");
            if cand.is_dir() {
                ext_dir = Some(cand);
            }
        }
    }
    if ws_root.is_none() {
        if let Some(ref c) = cwd {
            if c.join("install/lib/python/gz").is_dir() {
                ws_root = Some(c.clone());
            }
        }
    }
    (ext_dir, ws_root)
}

#[tokio::main]
async fn main() {
    let cfg = parse_cli();
    let (ext_dir, ws_root) = detect_dirs();

    let assets = collect_asset_roots(
        &cfg.asset_roots,
        cfg.world_dir.as_deref(),
        ext_dir.as_deref(),
        ws_root.as_deref(),
    );

    let static_dir = cfg
        .static_dir
        .as_deref()
        .and_then(|p| std::fs::canonicalize(p).ok())
        .filter(|p| p.is_dir());
    let pkg_dir = cfg
        .pkg_dir
        .as_deref()
        .and_then(|p| std::fs::canonicalize(p).ok())
        .filter(|p| p.is_dir());

    let initial_settings = RendererSettings {
        quality_tier: cfg.quality_tier,
        enabled_features: FEATURE_ALL_BEVY,
        supported_features: FEATURE_ALL_BEVY,
        exposure_ev: cfg.exposure_ev,
        ibl_intensity: cfg.ibl_intensity,
        backend_name: "gz_remote_ws_bridge(v2)".to_string(),
    };

    let state = Arc::new(AppState {
        session: cfg.session.clone(),
        gz_ws_port: cfg.gz_ws_port,
        rpc_timeout_ms: cfg.rpc_timeout_ms,
        verbose: cfg.verbose,
        core: Mutex::new(BridgeCore::new(initial_settings)),
        pending_rpcs: Mutex::new(HashMap::new()),
        next_ws_client_id: AtomicU64::new(1),
        next_req_id: AtomicU32::new(1),
        assets,
        static_dir,
        pkg_dir,
        gz_ctrl: GzTransportController::new(cfg.world.clone(), ws_root),
    });

    let _zenoh_handles = match start_zenoh_bridge(
        &cfg.zenoh_endpoint,
        cfg.zenoh_listen,
        &cfg.session,
        state.clone(),
    ) {
        Ok(h) => h,
        Err(e) => {
            eprintln!("[ws-bridge] Fatal Zenoh init error: {e}");
            std::process::exit(1);
        }
    };

    let app = Router::new()
        .route("/ws/render/v2/{session}", get(ws_render_handler))
        .route(
            "/assets/r/{root_idx}/{*rel_path}",
            get(asset_by_root_handler).head(asset_by_root_handler),
        )
        .route("/assets/resolve", get(asset_resolve_handler))
        .route("/assets/manifest", get(asset_manifest_handler))
        .route("/api/info", get(api_info_handler))
        .route("/api/wrench", post(api_wrench_handler))
        .route("/api/wrench/clear", post(api_wrench_clear_handler))
        .route("/api/world/control", post(api_world_control_handler))
        .route(
            "/pkg/{*rel_path}",
            get(pkg_file_handler).head(pkg_file_handler),
        )
        .route(
            "/favicon.ico",
            get(favicon_handler).head(favicon_handler),
        )
        .route("/", get(static_root_handler).head(static_root_handler))
        .route(
            "/{*rel_path}",
            get(static_file_handler).head(static_file_handler),
        )
        .layer(middleware::from_fn(coop_coep_cors_middleware))
        .with_state(state.clone());

    let addr: SocketAddr = cfg.bind.parse().unwrap_or_else(|e| {
        eprintln!("[ws-bridge] Invalid --bind address '{}': {e}", cfg.bind);
        std::process::exit(2);
    });
    let listener = tokio::net::TcpListener::bind(addr).await.unwrap_or_else(|e| {
        eprintln!("[ws-bridge] Failed to bind HTTP/WS on {addr}: {e}");
        std::process::exit(1);
    });

    eprintln!(
        "[ws-bridge] Listening HTTP/WS on http://{addr} (session='{}', zenoh='{}' [{}], asset_roots={}, static={}, pkg={})",
        cfg.session,
        cfg.zenoh_endpoint,
        if cfg.zenoh_listen { "listen" } else { "connect" },
        state.assets.roots().len(),
        state
            .static_dir
            .as_deref()
            .map(|p| p.display().to_string())
            .unwrap_or_else(|| "none".into()),
        state
            .pkg_dir
            .as_deref()
            .map(|p| p.display().to_string())
            .unwrap_or_else(|| "none".into()),
    );

    axum::serve(listener, app)
        .with_graceful_shutdown(shutdown_signal())
        .await
        .unwrap_or_else(|e| {
            eprintln!("[ws-bridge] Server error: {e}");
            std::process::exit(1);
        });
}

async fn shutdown_signal() {
    let ctrl_c = async {
        let _ = tokio::signal::ctrl_c().await;
    };
    #[cfg(unix)]
    let terminate = async {
        if let Ok(mut sig) =
            tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
        {
            sig.recv().await;
        }
    };
    #[cfg(not(unix))]
    let terminate = std::future::pending::<()>();

    tokio::select! {
        _ = ctrl_c => {}
        _ = terminate => {}
    }
    eprintln!("[ws-bridge] Shutting down cleanly...");
}
