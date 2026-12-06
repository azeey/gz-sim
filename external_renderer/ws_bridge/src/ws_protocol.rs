//! Binary WebSocket framing for Wire Protocol v2 (`gz_remote_ws_bridge`).
//!
//! Fixed 6-byte little-endian header:
//!   `[msg_type: u8][rpc_kind: u8][req_id: u32 LE][payload: raw GZR2 bytes]`

pub const WS_HEADER_BYTES: usize = 6;

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WsMsgType {
    /// Bridge -> Browser: raw `SceneDeltaBatch` GZR2 bytes (`rpc_kind=0`, `req_id=0`).
    SceneDelta = 1,
    /// Bridge -> Browser: raw `ClientDisconnect` GZR2 bytes (`rpc_kind=0`, `req_id=0`).
    ClientDisconnect = 2,
    /// Bridge -> Browser: raw GZR2 RPC request (`rpc_kind=1..=8`, `req_id>0`).
    RpcRequest = 3,
    /// Browser -> Bridge: raw GZR2 RPC reply (`rpc_kind=1..=8`, `req_id` matching request).
    RpcReply = 4,
}

impl WsMsgType {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::SceneDelta),
            2 => Some(Self::ClientDisconnect),
            3 => Some(Self::RpcRequest),
            4 => Some(Self::RpcReply),
            _ => None,
        }
    }
}

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RpcKind {
    None = 0,
    Handshake = 1,
    Snapshot = 2,
    SceneMeta = 3,
    RayPick = 4,
    SensorBatch = 5,
    ViewportConfig = 6,
    AssetBlob = 7,
    RendererSettings = 8,
}

impl RpcKind {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::None),
            1 => Some(Self::Handshake),
            2 => Some(Self::Snapshot),
            3 => Some(Self::SceneMeta),
            4 => Some(Self::RayPick),
            5 => Some(Self::SensorBatch),
            6 => Some(Self::ViewportConfig),
            7 => Some(Self::AssetBlob),
            8 => Some(Self::RendererSettings),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WsFrame {
    pub msg_type: WsMsgType,
    pub rpc_kind: RpcKind,
    pub req_id: u32,
    pub payload: Vec<u8>,
}

pub fn encode_ws_frame(
    msg_type: WsMsgType,
    rpc_kind: RpcKind,
    req_id: u32,
    payload: &[u8],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(WS_HEADER_BYTES + payload.len());
    out.push(msg_type as u8);
    out.push(rpc_kind as u8);
    out.extend_from_slice(&req_id.to_le_bytes());
    out.extend_from_slice(payload);
    out
}

pub fn decode_ws_frame(bytes: &[u8]) -> Option<WsFrame> {
    if bytes.len() < WS_HEADER_BYTES {
        return None;
    }
    let msg_type = WsMsgType::from_u8(bytes[0])?;
    let rpc_kind = RpcKind::from_u8(bytes[1])?;
    let req_id = u32::from_le_bytes([bytes[2], bytes[3], bytes[4], bytes[5]]);
    Some(WsFrame {
        msg_type,
        rpc_kind,
        req_id,
        payload: bytes[WS_HEADER_BYTES..].to_vec(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_ws_frame() {
        let payload = b"GZR2\x02\x00\x0a\x00test".to_vec();
        let raw = encode_ws_frame(WsMsgType::RpcRequest, RpcKind::RayPick, 0x1234_5678, &payload);
        assert_eq!(raw.len(), 6 + payload.len());
        assert_eq!(raw[0], 3);
        assert_eq!(raw[1], 4);
        assert_eq!(&raw[2..6], &[0x78, 0x56, 0x34, 0x12]);

        let dec = decode_ws_frame(&raw).expect("valid frame");
        assert_eq!(dec.msg_type, WsMsgType::RpcRequest);
        assert_eq!(dec.rpc_kind, RpcKind::RayPick);
        assert_eq!(dec.req_id, 0x1234_5678);
        assert_eq!(dec.payload, payload);
    }

    #[test]
    fn rejects_short_or_invalid_headers() {
        assert!(decode_ws_frame(&[1, 0, 0, 0, 0]).is_none());
        assert!(decode_ws_frame(&[99, 0, 0, 0, 0, 0]).is_none());
        assert!(decode_ws_frame(&[1, 99, 0, 0, 0, 0]).is_none());
    }
}
