//! Browser WebSocket Wire Protocol v2 transport (`web_sys::WebSocket`) and
//! asynchronous HTTP asset resolution (`fetch()`) for `wasm32-unknown-unknown`.
//!
//! Matches `gz_remote_ws_bridge`'s 6-byte little-endian binary frame header:
//! `[msg_type: u8][rpc_kind: u8][req_id: u32 LE][payload: raw GZR2 bytes]`.

#![allow(dead_code)]

pub const WS_MSG_SCENE_DELTA: u8 = 1;
pub const WS_MSG_CLIENT_DISCONNECT: u8 = 2;
pub const WS_MSG_RPC_REQUEST: u8 = 3;
pub const WS_MSG_RPC_REPLY: u8 = 4;

pub const WS_RPC_NONE: u8 = 0;
pub const WS_RPC_HANDSHAKE: u8 = 1;
pub const WS_RPC_SNAPSHOT: u8 = 2;
pub const WS_RPC_SCENE_META: u8 = 3;
pub const WS_RPC_RAY_PICK: u8 = 4;
pub const WS_RPC_SENSOR_BATCH: u8 = 5;
pub const WS_RPC_VIEWPORT_CONFIG: u8 = 6;
pub const WS_RPC_ASSET_BLOB: u8 = 7;
pub const WS_RPC_RENDERER_SETTINGS: u8 = 8;

/// Received binary sample matching native `zenoh_ffi::ReceivedSample`.
#[derive(Clone, Debug)]
pub struct ReceivedSample {
    pub key: String,
    pub data: Vec<u8>,
}

/// Parse a 6-byte framed WebSocket binary packet:
/// `[msg_type: u8][rpc_kind: u8][req_id: u32 LE][payload...]`.
#[inline]
pub fn parse_ws_frame(bytes: &[u8]) -> Option<(u8, u8, u32, &[u8])> {
    if bytes.len() < 6 {
        return None;
    }
    let msg_type = bytes[0];
    let rpc_kind = bytes[1];
    let req_id = u32::from_le_bytes([bytes[2], bytes[3], bytes[4], bytes[5]]);
    Some((msg_type, rpc_kind, req_id, &bytes[6..]))
}

/// Encode a 6-byte framed WebSocket binary packet.
pub fn encode_ws_frame(msg_type: u8, rpc_kind: u8, req_id: u32, payload: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(6 + payload.len());
    out.push(msg_type);
    out.push(rpc_kind);
    out.extend_from_slice(&req_id.to_le_bytes());
    out.extend_from_slice(payload);
    out
}

/// Percent-encode a URI query parameter (RFC 3986 unreserved characters preserved).
pub fn percent_encode_uri_component(input: &str) -> String {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    let mut out = String::with_capacity(input.len() + 16);
    for &b in input.as_bytes() {
        if b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.' | b'~') {
            out.push(b as char);
        } else {
            out.push('%');
            out.push(HEX[(b >> 4) as usize] as char);
            out.push(HEX[(b & 0x0F) as usize] as char);
        }
    }
    out
}

/// Percent-decode a single query parameter value (handles `%XX` and `+`).
pub fn percent_decode_uri_component(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    let hex_val = |b: u8| -> Option<u8> {
        match b {
            b'0'..=b'9' => Some(b - b'0'),
            b'a'..=b'f' => Some(b - b'a' + 10),
            b'A'..=b'F' => Some(b - b'A' + 10),
            _ => None,
        }
    };
    while i < bytes.len() {
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            if let (Some(hi), Some(lo)) = (hex_val(bytes[i + 1]), hex_val(bytes[i + 2])) {
                out.push((hi << 4) | lo);
                i += 3;
                continue;
            }
        }
        if bytes[i] == b'+' {
            out.push(b' ');
        } else {
            out.push(bytes[i]);
        }
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// If `url` is a `/assets/resolve?uri=...` URL (relative or absolute), extract and
/// percent-decode its `uri` query parameter so static `asset-map.json` resolvers can
/// map legacy `/assets/resolve?uri=...` presets directly to `/assets/...` without HTTP 404s.
pub fn extract_resolve_uri_param(url: &str) -> Option<String> {
    let trimmed = url.trim();
    let resolve_idx = trimmed.find("/assets/resolve")?;
    let after = &trimmed[resolve_idx + "/assets/resolve".len()..];
    let query = after.strip_prefix('?')?;
    for part in query.split('&') {
        if let Some(val) = part.strip_prefix("uri=") {
            let decoded = percent_decode_uri_component(val);
            let dt = decoded.trim();
            if !dt.is_empty() {
                return Some(dt.to_string());
            }
        }
    }
    None
}

/// Extract origin (`scheme://host[:port]`) from an absolute HTTP(S) URL.
pub fn extract_url_origin(url: &str) -> Option<&str> {
    let scheme_end = url.find("://")?;
    let after_scheme = &url[scheme_end + 3..];
    match after_scheme.find('/') {
        Some(slash) => Some(&url[..scheme_end + 3 + slash]),
        None => Some(url),
    }
}

/// Turn a relative `/assets/r/...`, `blob:...`, `data:...`, or absolute `http(s)://...` URL
/// into a canonical fetchable URL anchored against `asset_base_url`.
pub fn resolve_canonical_http_url(asset_base_url: &str, url: &str) -> String {
    let u = url.trim();
    if u.starts_with("http://")
        || u.starts_with("https://")
        || u.starts_with("blob:")
        || u.starts_with("data:")
    {
        return u.to_string();
    }
    let base = asset_base_url.trim().trim_end_matches('/');
    if u.starts_with('/') {
        if let Some(origin) = extract_url_origin(base) {
            return format!("{origin}{u}");
        }
        return format!("{base}{u}");
    }
    if base.is_empty() {
        u.to_string()
    } else {
        format!("{base}/{u}")
    }
}

/// Build the bridge `/assets/resolve?uri=...` URL for any host/SDF/model/file URI.
pub fn build_asset_resolve_url(asset_base_url: &str, uri: &str, json_mode: bool) -> String {
    let trimmed = uri.trim();
    if trimmed.starts_with("http://")
        || trimmed.starts_with("https://")
        || trimmed.starts_with("blob:")
        || trimmed.starts_with("data:")
    {
        return trimmed.to_string();
    }
    if trimmed.starts_with("/assets/") {
        return resolve_canonical_http_url(asset_base_url, trimmed);
    }
    let base = asset_base_url.trim().trim_end_matches('/');
    let enc = percent_encode_uri_component(trimmed);
    let resolve_root = if base.ends_with("/assets") {
        format!("{base}/resolve")
    } else if base.is_empty() {
        "/assets/resolve".to_string()
    } else {
        format!("{base}/assets/resolve")
    };
    if json_mode {
        format!("{resolve_root}?uri={enc}&mode=json")
    } else {
        format!("{resolve_root}?uri={enc}")
    }
}

/// Minimal, zero-dependency JSON string field extractor for `{"url":"/assets/r/0/foo.glb",...}`.
pub fn extract_json_string_field(json: &str, key: &str) -> Option<String> {
    let needle = format!("\"{key}\"");
    let idx = json.find(&needle)?;
    let rest = &json[idx + needle.len()..];
    let colon = rest.find(':')?;
    let after_colon = rest[colon + 1..].trim_start();
    if !after_colon.starts_with('"') {
        return None;
    }
    let mut out = String::new();
    let mut chars = after_colon[1..].chars();
    while let Some(c) = chars.next() {
        match c {
            '"' => return Some(out),
            '\\' => {
                if let Some(esc) = chars.next() {
                    match esc {
                        '"' => out.push('"'),
                        '\\' => out.push('\\'),
                        '/' => out.push('/'),
                        'n' => out.push('\n'),
                        'r' => out.push('\r'),
                        't' => out.push('\t'),
                        other => out.push(other),
                    }
                }
            }
            other => out.push(other),
        }
    }
    None
}

// ============================================================================
// Browser WebSocket Transport & Async Fetch Asset Loader (wasm32 only)
// ============================================================================

#[cfg(target_arch = "wasm32")]
mod wasm_impl {
    use std::cell::RefCell;
    use std::collections::HashSet;
    use std::path::Path;
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
    use std::sync::{Arc, Mutex};

    use bevy::asset::io::memory::Dir as MemoryAssetDir;
    use bevy::platform::time::Instant;
    use bevy::prelude::*;
    use crossbeam_channel::{Receiver, Sender, bounded, unbounded};
    use js_sys::{ArrayBuffer, Uint8Array};
    use wasm_bindgen::JsCast;
    use wasm_bindgen::closure::Closure;
    use wasm_bindgen_futures::JsFuture;
    use web_sys::{BinaryType, MessageEvent, Request, RequestInit, RequestMode, Response, WebSocket};

    use super::*;
    use crate::remote_v2::{PendingRpc, RpcKind};
    use crate::sab_ring;

    /// Pending RPC reply waiting to be serialized back over WebSocket or `sab_control` (`msg_type=4`).
    struct PendingWsReply {
        req_id: u32,
        rpc_kind: u8,
        rx: Receiver<Vec<Vec<u8>>>,
        /// Already-received chunks still waiting to be written (e.g. if `ren_to_sim` ring was briefly full).
        queued_chunks: Vec<Vec<u8>>,
    }

    thread_local! {
        static ACTIVE_WS: RefCell<Option<WebSocket>> = const { RefCell::new(None) };
        static ACTIVE_IS_SAB: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
        static ACTIVE_PENDING_REPLIES_RX: RefCell<Option<Receiver<PendingWsReply>>> =
            const { RefCell::new(None) };
        static ACTIVE_PENDING_REPLIES: RefCell<Vec<PendingWsReply>> =
            const { RefCell::new(Vec::new()) };
    }

    pub(crate) fn rpc_kind_from_u8(v: u8) -> Option<RpcKind> {
        match v {
            WS_RPC_HANDSHAKE => Some(RpcKind::Handshake),
            WS_RPC_SNAPSHOT => Some(RpcKind::Snapshot),
            WS_RPC_SCENE_META => Some(RpcKind::SceneMeta),
            WS_RPC_RAY_PICK => Some(RpcKind::RayPick),
            WS_RPC_SENSOR_BATCH => Some(RpcKind::SensorBatch),
            WS_RPC_VIEWPORT_CONFIG => Some(RpcKind::ViewportConfig),
            WS_RPC_ASSET_BLOB => Some(RpcKind::AssetBlob),
            WS_RPC_RENDERER_SETTINGS => Some(RpcKind::RendererSettings),
            _ => None,
        }
    }

    pub(crate) fn rpc_kind_to_u8(k: RpcKind) -> u8 {
        match k {
            RpcKind::Handshake => WS_RPC_HANDSHAKE,
            RpcKind::Snapshot => WS_RPC_SNAPSHOT,
            RpcKind::SceneMeta => WS_RPC_SCENE_META,
            RpcKind::RayPick => WS_RPC_RAY_PICK,
            RpcKind::SensorBatch => WS_RPC_SENSOR_BATCH,
            RpcKind::ViewportConfig => WS_RPC_VIEWPORT_CONFIG,
            RpcKind::AssetBlob => WS_RPC_ASSET_BLOB,
            RpcKind::RendererSettings => WS_RPC_RENDERER_SETTINGS,
        }
    }

    /// Flush all ready RPC replies immediately over the active browser transport
    /// (WebSocket OR `sab_control`'s `ren_to_sim` ring + `Atomics.notify`).
    /// Safe to invoke from BOTH ECS systems and async `map_async()` microtasks!
    pub fn flush_active_transport_replies() {
        ACTIVE_PENDING_REPLIES_RX.with(|rx_cell| {
            if let Some(ref rx) = *rx_cell.borrow() {
                ACTIVE_PENDING_REPLIES.with(|list_cell| {
                    let mut list = list_cell.borrow_mut();
                    while let Ok(p) = rx.try_recv() {
                        list.push(p);
                    }
                });
            }
        });

        let is_sab = ACTIVE_IS_SAB.with(|c| c.get());
        ACTIVE_PENDING_REPLIES.with(|list_cell| {
            let mut list = list_cell.borrow_mut();
            if list.is_empty() {
                return;
            }
            let mut still_pending = Vec::new();
            for mut p in list.drain(..) {
                if p.queued_chunks.is_empty() {
                    match p.rx.try_recv() {
                        Ok(chunks) => {
                            p.queued_chunks = chunks;
                        }
                        Err(crossbeam_channel::TryRecvError::Empty) => {
                            still_pending.push(p);
                            continue;
                        }
                        Err(crossbeam_channel::TryRecvError::Disconnected) => {
                            continue;
                        }
                    }
                }
                if is_sab {
                    let mut remaining = Vec::new();
                    let mut blocked = false;
                    for chunk in p.queued_chunks.drain(..) {
                        if blocked {
                            remaining.push(chunk);
                            continue;
                        }
                        let frame =
                            encode_ws_frame(WS_MSG_RPC_REPLY, p.rpc_kind, p.req_id, &chunk);
                        if !sab_ring::sab_control_try_write_frame(&frame) {
                            blocked = true;
                            remaining.push(chunk);
                        }
                    }
                    if !remaining.is_empty() {
                        p.queued_chunks = remaining;
                        still_pending.push(p);
                    }
                } else {
                    ACTIVE_WS.with(|cell| {
                        if let Some(ref ws) = *cell.borrow() {
                            if ws.ready_state() == WebSocket::OPEN {
                                for chunk in p.queued_chunks.drain(..) {
                                    let frame = encode_ws_frame(
                                        WS_MSG_RPC_REPLY,
                                        p.rpc_kind,
                                        p.req_id,
                                        &chunk,
                                    );
                                    if let Err(err) = ws.send_with_u8_array(&frame) {
                                        warn!("[bevy-v2-web] WS reply send error: {:?}", err);
                                    }
                                }
                            }
                        }
                    });
                }
            }
            *list = still_pending;
        });
    }

    /// Browser Wire Protocol v2 transport supporting BOTH WebSocket (`ws://...`) and
    /// lock-free `SharedArrayBuffer` (`sab://local`) modes (`Send + Sync` safe for Bevy ECS).
    pub struct WebSocketTransport {
        pub ws_url: String,
        pub is_sab: bool,
        pub connected: Arc<AtomicBool>,
        pub deltas_received: Arc<AtomicU64>,
        pub reply_buf_pool: Arc<Mutex<Vec<Vec<u8>>>>,
        pub(crate) sensor_batch_rx: Receiver<PendingRpc>,
        pub(crate) ctrl_rpc_rx: Receiver<PendingRpc>,
        pub delta_rx: Receiver<ReceivedSample>,
        pub disconnect_rx: Receiver<ReceivedSample>,
        // Senders retained for SAB non-blocking polling inside `poll_incoming()`
        sensor_tx: Sender<PendingRpc>,
        ctrl_tx: Sender<PendingRpc>,
        delta_tx: Sender<ReceivedSample>,
        disconnect_tx: Sender<ReceivedSample>,
        pending_replies_tx: Sender<PendingWsReply>,
    }

    impl WebSocketTransport {
        pub fn open(_session_name: &str, endpoint: &str) -> Option<Self> {
            let is_sab = endpoint.starts_with("sab:");
            let connected = Arc::new(AtomicBool::new(is_sab && sab_ring::is_sab_control_installed()));
            let deltas_received = Arc::new(AtomicU64::new(0));
            let reply_buf_pool = Arc::new(Mutex::new(Vec::new()));

            let (sensor_tx, sensor_batch_rx) = unbounded::<PendingRpc>();
            let (ctrl_tx, ctrl_rpc_rx) = unbounded::<PendingRpc>();
            let (delta_tx, delta_rx) = unbounded::<ReceivedSample>();
            let (disconnect_tx, disconnect_rx) = unbounded::<ReceivedSample>();
            let (pending_replies_tx, pending_replies_rx) = unbounded::<PendingWsReply>();

            ACTIVE_IS_SAB.with(|c| c.set(is_sab));
            ACTIVE_PENDING_REPLIES_RX.with(|cell| {
                *cell.borrow_mut() = Some(pending_replies_rx);
            });
            ACTIVE_PENDING_REPLIES.with(|cell| {
                cell.borrow_mut().clear();
            });

            let resolved_url = if is_sab {
                info!("[bevy-v2-sab] WebSocketTransport opened in SharedArrayBuffer mode ({endpoint})");
                endpoint.to_string()
            } else {
                let resolved_ws_url = resolve_ws_url(endpoint);
                connect_websocket(
                    resolved_ws_url.clone(),
                    connected.clone(),
                    deltas_received.clone(),
                    sensor_tx.clone(),
                    ctrl_tx.clone(),
                    delta_tx.clone(),
                    disconnect_tx.clone(),
                    pending_replies_tx.clone(),
                );
                resolved_ws_url
            };

            Some(Self {
                ws_url: resolved_url,
                is_sab,
                connected,
                deltas_received,
                reply_buf_pool,
                sensor_batch_rx,
                ctrl_rpc_rx,
                delta_rx,
                disconnect_rx,
                sensor_tx,
                ctrl_tx,
                delta_tx,
                disconnect_tx,
                pending_replies_tx,
            })
        }

        /// Poll incoming frames from `sab_control`'s `sim_to_ren` ring non-blockingly
        /// (no-op in WebSocket mode where `onmessage` pushes directly into channels).
        pub fn poll_incoming(&mut self) {
            if !self.is_sab {
                return;
            }
            let ok = sab_ring::is_sab_control_installed();
            self.connected.store(ok, Ordering::Relaxed);
            if !ok {
                return;
            }
            let frames = sab_ring::sab_control_drain_incoming();
            for bytes in frames {
                let Some((msg_type, rpc_kind_u8, req_id, payload)) = parse_ws_frame(&bytes) else {
                    continue;
                };
                match msg_type {
                    WS_MSG_SCENE_DELTA => {
                        self.deltas_received.fetch_add(1, Ordering::Relaxed);
                        let _ = self.delta_tx.send(ReceivedSample {
                            key: "sab/scene/delta".to_string(),
                            data: payload.to_vec(),
                        });
                    }
                    WS_MSG_CLIENT_DISCONNECT => {
                        let _ = self.disconnect_tx.send(ReceivedSample {
                            key: "sab/client/disconnect".to_string(),
                            data: payload.to_vec(),
                        });
                    }
                    WS_MSG_RPC_REQUEST => {
                        if let Some(kind) = rpc_kind_from_u8(rpc_kind_u8) {
                            let (rtx, rrx) = bounded::<Vec<Vec<u8>>>(1);
                            let rpc = PendingRpc {
                                kind,
                                payload: payload.to_vec(),
                                reply_tx: rtx,
                                rx_at: Instant::now(),
                                is_inproc: false,
                            };
                            let target_tx = if kind == RpcKind::SensorBatch {
                                &self.sensor_tx
                            } else {
                                &self.ctrl_tx
                            };
                            if target_tx.send(rpc).is_ok() {
                                let _ = self.pending_replies_tx.send(PendingWsReply {
                                    req_id,
                                    rpc_kind: rpc_kind_u8,
                                    rx: rrx,
                                    queued_chunks: Vec::new(),
                                });
                            }
                        }
                    }
                    _ => {}
                }
            }
        }

        /// Drain any completed RPC replies and send them over WebSocket or `sab_control`.
        pub fn flush_replies(&mut self) {
            flush_active_transport_replies();
        }
    }

    fn resolve_ws_url(raw: &str) -> String {
        let trimmed = raw.trim();
        if trimmed.starts_with("ws://") || trimmed.starts_with("wss://") {
            return trimmed.to_string();
        }
        if let Some(win) = web_sys::window() {
            let loc = win.location();
            let proto = loc.protocol().unwrap_or_else(|_| "http:".into());
            let host = loc.host().unwrap_or_else(|_| "127.0.0.1:8080".into());
            let ws_proto = if proto == "https:" { "wss:" } else { "ws:" };
            let path = if trimmed.is_empty() {
                "/ws/render/v2/default"
            } else if trimmed.starts_with('/') {
                trimmed
            } else {
                "/ws/render/v2/default"
            };
            return format!("{ws_proto}//{host}{path}");
        }
        "ws://127.0.0.1:8080/ws/render/v2/default".to_string()
    }

    #[allow(clippy::too_many_arguments)]
    fn connect_websocket(
        ws_url: String,
        connected: Arc<AtomicBool>,
        deltas_received: Arc<AtomicU64>,
        sensor_tx: Sender<PendingRpc>,
        ctrl_tx: Sender<PendingRpc>,
        delta_tx: Sender<ReceivedSample>,
        disconnect_tx: Sender<ReceivedSample>,
        pending_replies_tx: Sender<PendingWsReply>,
    ) {
        let Ok(ws) = WebSocket::new(&ws_url) else {
            warn!("[bevy-v2-web] Failed to construct WebSocket for '{ws_url}'");
            return;
        };
        ws.set_binary_type(BinaryType::Arraybuffer);

        {
            let conn_open = connected.clone();
            let url_open = ws_url.clone();
            let onopen = Closure::<dyn FnMut()>::new(move || {
                conn_open.store(true, Ordering::Release);
                info!("[bevy-v2-web] WebSocket connected: {url_open}");
            });
            ws.set_onopen(Some(onopen.as_ref().unchecked_ref()));
            onopen.forget();
        }

        {
            let deltas_c = deltas_received.clone();
            let sensor_tx_c = sensor_tx.clone();
            let ctrl_tx_c = ctrl_tx.clone();
            let delta_tx_c = delta_tx.clone();
            let disc_tx_c = disconnect_tx.clone();
            let rep_tx_c = pending_replies_tx.clone();
            let onmessage = Closure::<dyn FnMut(MessageEvent)>::new(move |ev: MessageEvent| {
                let Ok(abuf) = ev.data().dyn_into::<ArrayBuffer>() else {
                    return;
                };
                let bytes = Uint8Array::new(&abuf).to_vec();
                let Some((msg_type, rpc_kind_u8, req_id, payload)) = parse_ws_frame(&bytes) else {
                    return;
                };
                match msg_type {
                    WS_MSG_SCENE_DELTA => {
                        deltas_c.fetch_add(1, Ordering::Relaxed);
                        let _ = delta_tx_c.send(ReceivedSample {
                            key: String::new(),
                            data: payload.to_vec(),
                        });
                    }
                    WS_MSG_CLIENT_DISCONNECT => {
                        let _ = disc_tx_c.send(ReceivedSample {
                            key: String::new(),
                            data: payload.to_vec(),
                        });
                    }
                    WS_MSG_RPC_REQUEST => {
                        if let Some(kind) = rpc_kind_from_u8(rpc_kind_u8) {
                            let (rtx, rrx) = bounded::<Vec<Vec<u8>>>(1);
                            let _ = rep_tx_c.send(PendingWsReply {
                                req_id,
                                rpc_kind: rpc_kind_u8,
                                rx: rrx,
                                queued_chunks: Vec::new(),
                            });
                            let rpc = PendingRpc {
                                kind,
                                payload: payload.to_vec(),
                                reply_tx: rtx,
                                rx_at: Instant::now(),
                                is_inproc: false,
                            };
                            if kind == RpcKind::SensorBatch {
                                let _ = sensor_tx_c.send(rpc);
                            } else {
                                let _ = ctrl_tx_c.send(rpc);
                            }
                        }
                    }
                    _ => {}
                }
            });
            ws.set_onmessage(Some(onmessage.as_ref().unchecked_ref()));
            onmessage.forget();
        }

        {
            let conn_close = connected.clone();
            let url_retry = ws_url.clone();
            let deltas_retry = deltas_received.clone();
            let sensor_retry = sensor_tx;
            let ctrl_retry = ctrl_tx;
            let delta_retry = delta_tx;
            let disc_retry = disconnect_tx;
            let rep_retry = pending_replies_tx;
            let onclose = Closure::<dyn FnMut()>::new(move || {
                conn_close.store(false, Ordering::Release);
                warn!("[bevy-v2-web] WebSocket closed ({url_retry}); reconnecting in 1.5s...");
                let u = url_retry.clone();
                let c = conn_close.clone();
                let d = deltas_retry.clone();
                let st = sensor_retry.clone();
                let ct = ctrl_retry.clone();
                let dt = delta_retry.clone();
                let dct = disc_retry.clone();
                let rt = rep_retry.clone();
                if let Some(win) = web_sys::window() {
                    let cb = Closure::once(move || {
                        connect_websocket(u, c, d, st, ct, dt, dct, rt);
                    });
                    let _ = win.set_timeout_with_callback_and_timeout_and_arguments_0(
                        cb.as_ref().unchecked_ref(),
                        1500,
                    );
                    cb.forget();
                }
            });
            ws.set_onclose(Some(onclose.as_ref().unchecked_ref()));
            onclose.forget();
        }

        {
            let onerror = Closure::<dyn FnMut()>::new(move || {
                warn!("[bevy-v2-web] WebSocket transport error");
            });
            ws.set_onerror(Some(onerror.as_ref().unchecked_ref()));
            onerror.forget();
        }

        ACTIVE_WS.with(|cell| {
            *cell.borrow_mut() = Some(ws);
        });
    }

    /// Completed async HTTP fetch result delivered to Bevy `Update` systems.
    pub enum WebAssetEvent {
        GltfResolved {
            uri: String,
            canonical_url: String,
        },
        MeshBytes {
            uri: String,
            final_url: String,
            bytes: Vec<u8>,
        },
        TextureBytes {
            uri: String,
            is_srgb: bool,
            bytes: Vec<u8>,
        },
        HdrBytes {
            label: String,
            bytes: Vec<u8>,
            is_startup_override: bool,
        },
    }

    /// Deduplicated asynchronous HTTP / `blob:` asset fetcher for browser Wasm.
    #[derive(Resource)]
    pub struct WebAssetQueue {
        pub asset_base_url: String,
        mem_dir: MemoryAssetDir,
        next_mem_id: Arc<AtomicU64>,
        tx: Sender<WebAssetEvent>,
        pub rx: Receiver<WebAssetEvent>,
        in_flight_gltf: HashSet<String>,
        in_flight_mesh: HashSet<String>,
        in_flight_tex: HashSet<(String, bool)>,
        ephemeral_gltf: HashSet<String>,
        ephemeral_mesh: HashSet<String>,
        ephemeral_tex: HashSet<(String, bool)>,
        in_flight_hdr: Arc<Mutex<HashSet<String>>>,
    }

    impl WebAssetQueue {
        pub fn new(asset_base_url: String, mem_dir: MemoryAssetDir) -> Self {
            let normalized = if asset_base_url.trim().is_empty() {
                web_sys::window()
                    .and_then(|w| w.location().origin().ok())
                    .unwrap_or_else(|| "http://127.0.0.1:8080".to_string())
            } else {
                let t = asset_base_url.trim();
                if t.starts_with('/') {
                    let origin = web_sys::window()
                        .and_then(|w| w.location().origin().ok())
                        .unwrap_or_else(|| "http://127.0.0.1:8080".to_string());
                    format!("{}{}", origin.trim_end_matches('/'), t.trim_end_matches('/'))
                } else {
                    t.trim_end_matches('/').to_string()
                }
            };
            let (tx, rx) = unbounded();
            Self {
                asset_base_url: normalized,
                mem_dir,
                next_mem_id: Arc::new(AtomicU64::new(1)),
                tx,
                rx,
                in_flight_gltf: HashSet::new(),
                in_flight_mesh: HashSet::new(),
                in_flight_tex: HashSet::new(),
                ephemeral_gltf: HashSet::new(),
                ephemeral_mesh: HashSet::new(),
                ephemeral_tex: HashSet::new(),
                in_flight_hdr: Arc::new(Mutex::new(HashSet::new())),
            }
        }

        /// Store raw asset bytes (e.g. a `.glb` / `.gltf` fetched from a browser `blob:` URL
        /// produced by `ZipWorldLoader`) into the registered `"mem"` `MemoryAssetReader` and
        /// return a `mem://u<id>.<ext>` asset path loadable by Bevy's native `AssetServer`.
        pub fn insert_mem_asset(&self, ext: &str, bytes: Vec<u8>) -> String {
            let id = self.next_mem_id.fetch_add(1, Ordering::Relaxed);
            let filename = format!("u{id}.{ext}");
            self.mem_dir.insert_asset(Path::new(&filename), bytes);
            format!("mem://{filename}")
        }

        /// Clear in-flight tracking for ephemeral (`blob:` / `data:`) assets on world reload
        /// so re-uploading a `.zip` with identical `model://` URIs always fetches fresh blobs.
        pub fn clear_ephemeral_cache(&mut self) {
            for u in self.ephemeral_gltf.drain() {
                self.in_flight_gltf.remove(&u);
            }
            for u in self.ephemeral_mesh.drain() {
                self.in_flight_mesh.remove(&u);
            }
            for k in self.ephemeral_tex.drain() {
                self.in_flight_tex.remove(&k);
            }
        }

        /// Ask `globalThis.__gzResolveAssetUrl(rawUri)` (backed by static `asset-map.json`
        /// on Netlify / serverless deploys) to resolve an asset URI directly to `/assets/...`
        /// or `blob:...` without invoking `/assets/resolve`.
        fn try_js_resolve_asset_url(raw_uri: &str) -> Option<String> {
            let trimmed = raw_uri.trim();
            if trimmed.is_empty() {
                return None;
            }
            let global = js_sys::global();
            let fn_val = js_sys::Reflect::get(
                &global,
                &wasm_bindgen::JsValue::from_str("__gzResolveAssetUrl"),
            )
            .ok()?;
            let func: js_sys::Function = fn_val.dyn_into().ok()?;
            let call_resolver = |candidate: &str| -> Option<String> {
                let res = func
                    .call1(&global, &wasm_bindgen::JsValue::from_str(candidate))
                    .ok()?;
                let s = res.as_string()?;
                let st = s.trim();
                if st.is_empty() {
                    None
                } else {
                    Some(st.to_string())
                }
            };
            if let Some(resolved) = call_resolver(trimmed) {
                return Some(resolved);
            }
            if let Some(inner_uri) = extract_resolve_uri_param(trimmed) {
                if let Some(resolved) = call_resolver(&inner_uri) {
                    return Some(resolved);
                }
            }
            None
        }

        /// Resolve a raw URI into `(fetch_url, is_direct_static_url)`.
        /// Checks `globalThis.__gzResolveAssetUrl` first so static Netlify builds and uploaded
        /// `.zip` `blob:` assets never touch `/assets/resolve`, then checks already-direct URLs,
        /// then falls back to `/assets/resolve?uri=...` for live `ws_bridge` / dev servers.
        fn resolve_web_asset_url(
            asset_base_url: &str,
            raw_uri: &str,
            json_mode: bool,
        ) -> (String, bool) {
            let trimmed = raw_uri.trim();
            if let Some(mapped) = Self::try_js_resolve_asset_url(trimmed) {
                return (resolve_canonical_http_url(asset_base_url, &mapped), true);
            }
            if trimmed.starts_with("blob:") || trimmed.starts_with("data:") {
                return (trimmed.to_string(), true);
            }
            if trimmed.starts_with("http://") || trimmed.starts_with("https://") {
                if !trimmed.contains("/assets/resolve") {
                    return (trimmed.to_string(), true);
                }
            } else if trimmed.starts_with("/assets/") && !trimmed.starts_with("/assets/resolve") {
                return (resolve_canonical_http_url(asset_base_url, trimmed), true);
            }
            (build_asset_resolve_url(asset_base_url, trimmed, json_mode), false)
        }

        pub fn request_gltf_resolve(&mut self, uri: &str) {
            if !self.in_flight_gltf.insert(uri.to_string()) {
                return;
            }
            let base = self.asset_base_url.clone();
            let uri_owned = uri.to_string();
            let tx = self.tx.clone();
            let (resolved_url, is_direct) = Self::resolve_web_asset_url(&base, &uri_owned, true);
            if resolved_url.starts_with("blob:") || resolved_url.starts_with("data:") {
                self.ephemeral_gltf.insert(uri_owned.clone());
                let mem_dir = self.mem_dir.clone();
                let next_mem_id = self.next_mem_id.clone();
                wasm_bindgen_futures::spawn_local(async move {
                    match fetch_bytes(&resolved_url).await {
                        Ok((_, bytes)) => {
                            let is_glb = bytes.starts_with(b"glTF")
                                || !bytes
                                    .iter()
                                    .copied()
                                    .find(|b| !b.is_ascii_whitespace())
                                    .is_some_and(|b| b == b'{');
                            let ext = if is_glb { "glb" } else { "gltf" };
                            let id = next_mem_id.fetch_add(1, Ordering::Relaxed);
                            let filename = format!("u{id}.{ext}");
                            mem_dir.insert_asset(Path::new(&filename), bytes);
                            let _ = tx.send(WebAssetEvent::GltfResolved {
                                uri: uri_owned,
                                canonical_url: format!("mem://{filename}"),
                            });
                        }
                        Err(err) => {
                            warn!(
                                "[bevy-v2-web] Failed to fetch blob glTF '{uri_owned}' ({resolved_url}): {err}"
                            );
                        }
                    }
                });
                return;
            }
            if is_direct {
                if resolved_url.contains("/__gz_virtual/") {
                    self.ephemeral_gltf.insert(uri_owned.clone());
                }
                let _ = tx.send(WebAssetEvent::GltfResolved {
                    uri: uri_owned,
                    canonical_url: resolved_url,
                });
                return;
            }
            wasm_bindgen_futures::spawn_local(async move {
                match fetch_text(&resolved_url).await {
                    Ok(body) => {
                        if let Some(rel_url) = extract_json_string_field(&body, "url") {
                            let canonical = resolve_canonical_http_url(&base, &rel_url);
                            let _ = tx.send(WebAssetEvent::GltfResolved {
                                uri: uri_owned,
                                canonical_url: canonical,
                            });
                        } else {
                            warn!(
                                "[bevy-v2-web] Asset resolve JSON missing 'url' for '{uri_owned}': {body}"
                            );
                        }
                    }
                    Err(err) => {
                        warn!("[bevy-v2-web] Failed to resolve glTF '{uri_owned}' ({resolved_url}): {err}");
                    }
                }
            });
        }

        pub fn request_mesh_bytes(&mut self, uri: &str) {
            if !self.in_flight_mesh.insert(uri.to_string()) {
                return;
            }
            let (url, _) = Self::resolve_web_asset_url(&self.asset_base_url, uri, false);
            if url.starts_with("blob:")
                || url.starts_with("data:")
                || url.contains("/__gz_virtual/")
            {
                self.ephemeral_mesh.insert(uri.to_string());
            }
            let uri_owned = uri.to_string();
            let tx = self.tx.clone();
            wasm_bindgen_futures::spawn_local(async move {
                match fetch_bytes(&url).await {
                    Ok((final_url, bytes)) => {
                        let _ = tx.send(WebAssetEvent::MeshBytes {
                            uri: uri_owned,
                            final_url,
                            bytes,
                        });
                    }
                    Err(err) => {
                        warn!("[bevy-v2-web] Failed to fetch mesh '{uri_owned}': {err}");
                    }
                }
            });
        }

        pub fn request_texture_bytes(&mut self, uri: &str, is_srgb: bool) {
            if !self.in_flight_tex.insert((uri.to_string(), is_srgb)) {
                return;
            }
            let (url, _) = Self::resolve_web_asset_url(&self.asset_base_url, uri, false);
            if url.starts_with("blob:")
                || url.starts_with("data:")
                || url.contains("/__gz_virtual/")
            {
                self.ephemeral_tex.insert((uri.to_string(), is_srgb));
            }
            let uri_owned = uri.to_string();
            let tx = self.tx.clone();
            wasm_bindgen_futures::spawn_local(async move {
                match fetch_bytes(&url).await {
                    Ok((_, bytes)) => {
                        let _ = tx.send(WebAssetEvent::TextureBytes {
                            uri: uri_owned,
                            is_srgb,
                            bytes,
                        });
                    }
                    Err(err) => {
                        warn!("[bevy-v2-web] Failed to fetch texture '{uri_owned}': {err}");
                    }
                }
            });
        }

        pub fn request_hdr_bytes(&mut self, uri_or_url: &str, is_startup_override: bool) {
            let trimmed = uri_or_url.trim();
            if trimmed.is_empty() {
                return;
            }
            if let Ok(mut g) = self.in_flight_hdr.lock() {
                if !g.insert(trimmed.to_string()) {
                    return;
                }
            }
            let (url, _) = Self::resolve_web_asset_url(&self.asset_base_url, trimmed, false);
            let label = trimmed.to_string();
            let tx = self.tx.clone();
            let in_flight = self.in_flight_hdr.clone();
            wasm_bindgen_futures::spawn_local(async move {
                let res = fetch_bytes(&url).await;
                if let Ok(mut g) = in_flight.lock() {
                    g.remove(&label);
                }
                match res {
                    Ok((_, bytes)) => {
                        let _ = tx.send(WebAssetEvent::HdrBytes {
                            label,
                            bytes,
                            is_startup_override,
                        });
                    }
                    Err(err) => {
                        warn!("[bevy-v2-web] Failed to fetch HDRI '{label}' ({url}): {err}");
                    }
                }
            });
        }
    }

    async fn fetch_response(url: &str) -> Result<Response, String> {
        let win = web_sys::window().ok_or_else(|| "no browser window".to_string())?;
        let opts = RequestInit::new();
        opts.set_method("GET");
        if !url.starts_with("blob:") && !url.starts_with("data:") {
            opts.set_mode(RequestMode::Cors);
        }
        let req = Request::new_with_str_and_init(url, &opts)
            .map_err(|e| format!("Request::new failed: {:?}", e))?;
        let resp_val = JsFuture::from(win.fetch_with_request(&req))
            .await
            .map_err(|e| format!("fetch failed: {:?}", e))?;
        let resp: Response = resp_val
            .dyn_into()
            .map_err(|_| "fetch response cast failed".to_string())?;
        if !resp.ok() {
            return Err(format!("HTTP {} for {}", resp.status(), url));
        }
        Ok(resp)
    }

    async fn fetch_text(url: &str) -> Result<String, String> {
        let resp = fetch_response(url).await?;
        let text_prom = resp.text().map_err(|e| format!("text() failed: {:?}", e))?;
        let text_val = JsFuture::from(text_prom)
            .await
            .map_err(|e| format!("text await failed: {:?}", e))?;
        text_val
            .as_string()
            .ok_or_else(|| "response text was not string".to_string())
    }

    async fn fetch_bytes(url: &str) -> Result<(String, Vec<u8>), String> {
        let resp = fetch_response(url).await?;
        let final_url = resp.url();
        let ab_prom = resp
            .array_buffer()
            .map_err(|e| format!("array_buffer() failed: {:?}", e))?;
        let ab_val = JsFuture::from(ab_prom)
            .await
            .map_err(|e| format!("array_buffer await failed: {:?}", e))?;
        let abuf: ArrayBuffer = ab_val
            .dyn_into()
            .map_err(|_| "ArrayBuffer cast failed".to_string())?;
        let bytes = Uint8Array::new(&abuf).to_vec();
        Ok((final_url, bytes))
    }
}

#[cfg(target_arch = "wasm32")]
pub use wasm_impl::*;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_ws_binary_frame_roundtrip() {
        let payload = b"GZR2\x02\x00test_payload";
        let frame = encode_ws_frame(WS_MSG_RPC_REPLY, WS_RPC_RAY_PICK, 0x1234_5678, payload);
        assert_eq!(frame.len(), 6 + payload.len());
        let (mt, rk, req_id, out) = parse_ws_frame(&frame).expect("parse frame");
        assert_eq!(mt, WS_MSG_RPC_REPLY);
        assert_eq!(rk, WS_RPC_RAY_PICK);
        assert_eq!(req_id, 0x1234_5678);
        assert_eq!(out, payload);
        assert!(parse_ws_frame(&[1, 2, 3]).is_none());
    }

    #[test]
    fn test_asset_url_encoding_and_json_resolution() {
        let url = build_asset_resolve_url(
            "http://127.0.0.1:8080",
            "model://damaged_helmet/meshes/DamagedHelmet.glb",
            true,
        );
        assert_eq!(
            url,
            "http://127.0.0.1:8080/assets/resolve?uri=model%3A%2F%2Fdamaged_helmet%2Fmeshes%2FDamagedHelmet.glb&mode=json"
        );
        let json = r#"{"url":"/assets/r/0/Sponza/Sponza.gltf","root_idx":0}"#;
        let rel = extract_json_string_field(json, "url").expect("extract url");
        assert_eq!(rel, "/assets/r/0/Sponza/Sponza.gltf");
        assert_eq!(
            resolve_canonical_http_url("http://127.0.0.1:8080/assets", &rel),
            "http://127.0.0.1:8080/assets/r/0/Sponza/Sponza.gltf"
        );
        assert_eq!(
            extract_resolve_uri_param("/assets/resolve?uri=warehouse_probe.hdr"),
            Some("warehouse_probe.hdr".to_string())
        );
        assert_eq!(
            extract_resolve_uri_param(
                "https://demo.netlify.app/assets/resolve?uri=model%3A%2F%2Fwarehouse%2Fsimple_warehouse.glb&mode=json"
            ),
            Some("model://warehouse/simple_warehouse.glb".to_string())
        );
        assert_eq!(
            extract_resolve_uri_param("/assets/warehouse/simple_warehouse.glb"),
            None
        );
        assert_eq!(
            resolve_canonical_http_url(
                "http://127.0.0.1:8080",
                "blob:http://127.0.0.1:8080/550e8400-e29b-41d4-a716-446655440000"
            ),
            "blob:http://127.0.0.1:8080/550e8400-e29b-41d4-a716-446655440000"
        );
        assert_eq!(
            build_asset_resolve_url("http://127.0.0.1:8080", "data:model/gltf-binary;base64,AAA", true),
            "data:model/gltf-binary;base64,AAA"
        );
    }
}
