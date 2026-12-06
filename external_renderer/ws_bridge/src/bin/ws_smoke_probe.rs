//! Zenoh Wire Protocol v2 RPC probe used by automated smoke tests to verify
//! live Handshake, SceneMeta, RayPick, and RendererSettings round-trips through
//! `gz_remote_ws_bridge`.

use gz_remote_ws_bridge::protocol_v2::*;
use gz_remote_ws_bridge::zenoh_ffi::ZenohSession;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.len() < 4 {
        eprintln!(
            "Usage: gz_remote_ws_smoke_probe <zenoh_endpoint> <session> <handshake|scene_meta|ray_pick|renderer_settings> [timeout_ms]"
        );
        std::process::exit(2);
    }
    let endpoint = &args[1];
    let session = &args[2];
    let cmd = args[3].as_str();
    let timeout_ms: u64 = args
        .get(4)
        .and_then(|s| s.parse().ok())
        .unwrap_or(3000);

    let Some(zsess) = ZenohSession::open(endpoint, false, 0) else {
        eprintln!("Failed to connect Zenoh session to {endpoint}");
        std::process::exit(1);
    };

    // Give Zenoh peer link a brief moment to complete handshake before z_get.
    std::thread::sleep(std::time::Duration::from_millis(120));

    match cmd {
        "handshake" => {
            let req = encode_handshake_request(&HandshakeRequest {
                protocol_version: PROTOCOL_VERSION_V2,
                role: ClientRole::OverlayClient,
                client_name: "ws_smoke_probe".into(),
                ..Default::default()
            });
            let reps = zsess.get(&topics::handshake_query(session), &req, timeout_ms);
            let Some(first) = reps.first() else {
                eprintln!("No HandshakeReply received");
                std::process::exit(1);
            };
            let Some(rep) = decode_handshake_reply(first) else {
                eprintln!("Malformed HandshakeReply");
                std::process::exit(1);
            };
            println!(
                "{}",
                serde_json::json!({
                    "accepted": rep.accepted,
                    "authoritative_present": rep.authoritative_present,
                    "client_id": rep.client_id,
                    "world_epoch": rep.world_epoch,
                    "backend_name": rep.backend_name,
                })
            );
            if rep.accepted != 1 {
                std::process::exit(1);
            }
        }
        "scene_meta" => {
            let req = encode_scene_meta_request(&SceneMetaRequest {
                client_id: 999,
                known_epoch: 0,
                since_seq: 0,
            });
            let reps = zsess.get(&topics::scene_meta_query(session), &req, timeout_ms);
            let Some(first) = reps.first() else {
                eprintln!("No SceneMetaReply received");
                std::process::exit(1);
            };
            let Some(rep) = decode_scene_meta_reply(first) else {
                eprintln!("Malformed SceneMetaReply");
                std::process::exit(1);
            };
            let names: Vec<&str> = rep.entries.iter().map(|e| e.name.as_str()).collect();
            println!(
                "{}",
                serde_json::json!({
                    "world_epoch": rep.world_epoch,
                    "latest_seq": rep.latest_seq,
                    "authoritative_present": rep.authoritative_present,
                    "entry_count": rep.entries.len(),
                    "sample_names": &names[..names.len().min(10)],
                })
            );
        }
        "ray_pick" => {
            let req = encode_ray_pick_request(&RayPickRequest {
                client_id: 999,
                camera_id: 1,
                u: 0.5,
                v: 0.5,
                visibility_mask: GZ_VISIBILITY_ALL,
                use_explicit_ray: false,
                ..Default::default()
            });
            let reps = zsess.get(&topics::ray_pick_query(session), &req, timeout_ms);
            let Some(first) = reps.first() else {
                eprintln!("No RayPickReply received");
                std::process::exit(1);
            };
            let Some(rep) = decode_ray_pick_reply(first) else {
                eprintln!("Malformed RayPickReply");
                std::process::exit(1);
            };
            println!(
                "{}",
                serde_json::json!({
                    "hit": rep.hit,
                    "entity_id": rep.entity_id,
                    "visual_id": rep.visual_id,
                    "distance": rep.distance,
                    "visual_name": rep.visual_name,
                    "hit_pos": rep.hit_pos,
                })
            );
        }
        "renderer_settings" => {
            let req = encode_renderer_settings_request(&RendererSettingsRequest {
                op: RENDERER_OP_SET_TIER,
                quality_tier: 3, // Ultra
                ..Default::default()
            });
            let reps = zsess.get(&topics::renderer_settings_query(session), &req, timeout_ms);
            let Some(first) = reps.first() else {
                eprintln!("No RendererSettingsReply received");
                std::process::exit(1);
            };
            let Some(rep) = decode_renderer_settings_reply(first) else {
                eprintln!("Malformed RendererSettingsReply");
                std::process::exit(1);
            };
            println!(
                "{}",
                serde_json::json!({
                    "ok": rep.ok,
                    "quality_tier": rep.current.quality_tier,
                    "exposure_ev": rep.current.exposure_ev,
                    "ibl_intensity": rep.current.ibl_intensity,
                    "backend_name": rep.current.backend_name,
                })
            );
            if rep.ok != 1 {
                std::process::exit(1);
            }
        }
        other => {
            eprintln!("Unknown probe command: {other}");
            std::process::exit(2);
        }
    }
}
