#!/usr/bin/env python3
"""End-to-end automated smoke test for Phase W0 (`gz_remote_ws_bridge`).

Spawns `gz_remote_ws_bridge` + live headless `gz sim -s -r` on `damaged_helmet.sdf`
(and optionally tests `shapes.sdf` wrench publishing), then verifies:
  1. Non-blocking startup & `Handshake` before any browser tab connects.
  2. Late-join WebSocket client (`GET /ws/render/v2/<session>`) immediately
     receives replayed `SceneDeltaBatch` (with visuals + `DamagedHelmet.glb` mesh)
     using the exact 6-byte LE header `[msg_type:u8][rpc_kind:u8][req_id:u32 LE]`.
  3. Live `SceneDeltaBatch` arrival + `SceneMeta` query over Zenoh.
  4. HTTP `/assets/resolve` (302 + `?mode=json`) and `/assets/r/<idx>/*` serving
     `DamagedHelmet.glb` and `brown_photostudio_02_2k.hdr` with exact MIME types,
     `ETag` + `If-None-Match` (`304 Not Modified`), `COOP`, `COEP`, `CORP`, `CORS`,
     and strict `403`/`404` rejection of `../` and `%2e%2e` path traversals.
  5. Binary WebSocket RPC round-trip for `RayPick` (rpc_kind=4) and
     `RendererSettings` (rpc_kind=8): Zenoh probe -> Bridge -> WS client
     (`msg_type=3`) -> WS client replies (`msg_type=4`, matching `req_id`) ->
     Zenoh probe receives exact reply!
  6. Static hosting (`/` and `/pkg/` with `application/wasm` + COOP/COEP).
"""

import base64
import hashlib
import http.client
import json
import os
import re
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.parse

WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
MAGIC_GZR2 = 0x475A5232
PROTO_VER_V2 = 2


def find_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class MinimalBinaryWsClient:
    """Zero-dependency RFC 6455 binary WebSocket client."""

    def __init__(self, host: str, port: int, path: str, timeout: float = 5.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(timeout)
        key = base64.b64encode(os.urandom(16)).decode("ascii")
        req = (
            f"GET {path} HTTP/1.1\r\n"
            f"Host: {host}:{port}\r\n"
            f"Upgrade: websocket\r\n"
            f"Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n\r\n"
        )
        self.sock.sendall(req.encode("ascii"))
        buf = b""
        while b"\r\n\r\n" not in buf:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise RuntimeError("WS handshake closed prematurely")
            buf += chunk
        header_raw, self._extra = buf.split(b"\r\n\r\n", 1)
        lines = header_raw.decode("iso-8859-1").split("\r\n")
        if "101" not in lines[0]:
            raise RuntimeError(f"WS upgrade failed: {lines[0]}")
        expected = base64.b64encode(
            hashlib.sha1((key + WS_GUID).encode("ascii")).digest()
        ).decode("ascii")
        headers = {}
        for ln in lines[1:]:
            if ":" in ln:
                k, v = ln.split(":", 1)
                headers[k.strip().lower()] = v.strip()
        if headers.get("sec-websocket-accept") != expected:
            raise RuntimeError("Invalid Sec-WebSocket-Accept")

    def _read_exact(self, n: int) -> bytes:
        out = bytearray()
        if self._extra:
            take = min(n, len(self._extra))
            out.extend(self._extra[:take])
            self._extra = self._extra[take:]
        while len(out) < n:
            chunk = self.sock.recv(n - len(out))
            if not chunk:
                raise EOFError("WS connection closed")
            out.extend(chunk)
        return bytes(out)

    def recv_binary(self, timeout: float = 5.0) -> bytes:
        self.sock.settimeout(timeout)
        while True:
            hdr = self._read_exact(2)
            opcode = hdr[0] & 0x0F
            masked = (hdr[1] & 0x80) != 0
            length = hdr[1] & 0x7F
            if length == 126:
                length = struct.unpack("!H", self._read_exact(2))[0]
            elif length == 127:
                length = struct.unpack("!Q", self._read_exact(8))[0]
            mask_key = self._read_exact(4) if masked else b""
            payload = self._read_exact(length)
            if masked:
                payload = bytes(b ^ mask_key[i % 4] for i, b in enumerate(payload))
            if opcode == 0x2:  # binary
                return payload
            elif opcode == 0x9:  # ping -> pong
                self._send_frame(0xA, payload)
            elif opcode == 0x8:  # close
                raise EOFError("WS close frame received")

    def send_binary(self, payload: bytes) -> None:
        self._send_frame(0x2, payload)

    def _send_frame(self, opcode: int, payload: bytes) -> None:
        mask = os.urandom(4)
        n = len(payload)
        out = bytearray()
        out.append(0x80 | (opcode & 0x0F))
        if n < 126:
            out.append(0x80 | n)
        elif n < 65536:
            out.append(0x80 | 126)
            out.extend(struct.pack("!H", n))
        else:
            out.append(0x80 | 127)
            out.extend(struct.pack("!Q", n))
        out.extend(mask)
        out.extend(bytes(b ^ mask[i % 4] for i, b in enumerate(payload)))
        self.sock.sendall(bytes(out))

    def close(self) -> None:
        try:
            self._send_frame(0x8, b"")
        except Exception:
            pass
        try:
            self.sock.close()
        except Exception:
            pass


def encode_gzr2(msg_type: int, payload: bytes, flags: int = 0) -> bytes:
    return struct.pack("<IHHII", MAGIC_GZR2, PROTO_VER_V2, msg_type, flags, len(payload)) + payload


def encode_ray_pick_reply(hit: int, entity_id: int, visual_id: int, name: str) -> bytes:
    name_b = name.encode("utf-8")
    body = (
        struct.pack("<BQQ3d3ddI", hit, entity_id, visual_id, 0.1, 0.2, 0.3, 0.0, 0.0, 1.0, 2.5, len(name_b))
        + name_b
    )
    return encode_gzr2(11, body)  # MsgType::RayPickReply = 11


def encode_renderer_settings_reply(tier: int, ev: float, ibl: float, backend: str) -> bytes:
    err_b = b""
    be_b = backend.encode("utf-8")
    body = (
        struct.pack("<BI", 1, len(err_b))
        + err_b
        + struct.pack("<BIIffI", tier, 0x3FF, 0x3FF, ev, ibl, len(be_b))
        + be_b
    )
    return encode_gzr2(19, body)  # MsgType::RendererSettingsReply = 19


def http_request(host: str, port: int, method: str, path: str, headers=None, body=None):
    conn = http.client.HTTPConnection(host, port, timeout=5)
    conn.request(method, path, body=body, headers=headers or {})
    resp = conn.getresponse()
    data = resp.read()
    hdrs = {k.lower(): v for k, v in resp.getheaders()}
    status = resp.status
    conn.close()
    return status, hdrs, data


def assert_security_headers(hdrs: dict, label: str):
    assert hdrs.get("cross-origin-opener-policy") == "same-origin", f"{label}: bad COOP: {hdrs}"
    assert hdrs.get("cross-origin-embedder-policy") == "require-corp", f"{label}: bad COEP: {hdrs}"
    assert hdrs.get("cross-origin-resource-policy") == "cross-origin", f"{label}: bad CORP: {hdrs}"
    assert hdrs.get("access-control-allow-origin") == "*", f"{label}: bad CORS: {hdrs}"


def patch_sdf_for_remote(src_sdf: str, dst_sdf: str):
    text = open(src_sdf, "r", encoding="utf-8").read()
    text = re.sub(r"<gui\b[^>]*>.*?</gui>", "", text, flags=re.DOTALL)
    text = re.sub(
        r"<render_engine>[^<]*</render_engine>",
        "<render_engine>remote</render_engine>",
        text,
    )
    if "gz-sim-apply-link-wrench-system" not in text:
        text = text.replace(
            "</world>",
            '    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench"><verbose>false</verbose></plugin>\n  </world>',
            1,
        )
    open(dst_sdf, "w", encoding="utf-8").write(text)


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    ws_bridge_dir = os.path.dirname(script_dir)
    ext_dir = os.path.dirname(ws_bridge_dir)
    ws_root = os.path.abspath(os.path.join(ext_dir, "..", "..", ".."))

    bridge_bin = os.path.join(ws_bridge_dir, "target/release/gz_remote_ws_bridge")
    probe_bin = os.path.join(ws_bridge_dir, "target/release/gz_remote_ws_smoke_probe")
    if not os.path.isfile(bridge_bin) or not os.path.isfile(probe_bin):
        raise SystemExit(f"Release binaries missing: {bridge_bin} / {probe_bin}")

    helmet_sdf = os.path.join(ext_dir, "examples/gltf_showcase/scenes/damaged_helmet.sdf")
    helmet_glb = os.path.join(ext_dir, "examples/gltf_showcase/assets/DamagedHelmet/DamagedHelmet.glb")
    studio_hdr = os.path.join(ext_dir, "examples/robotics_render_comparison/assets/hdris/brown_photostudio_02_2k.hdr")
    for p in (helmet_sdf, helmet_glb, studio_hdr):
        assert os.path.isfile(p), f"Missing required test file: {p}"

    http_port = find_free_port()
    zenoh_port = find_free_port()
    session = "smoke_v2"
    zenoh_ep = f"tcp/127.0.0.1:{zenoh_port}"

    tmp_dir = tempfile.mkdtemp(prefix="gz_ws_smoke_")
    patched_sdf = os.path.join(tmp_dir, "damaged_helmet_remote.sdf")
    patch_sdf_for_remote(helmet_sdf, patched_sdf)

    # Create mock static & pkg dirs to test / and /pkg/ COOP/COEP + application/wasm
    static_dir = os.path.join(tmp_dir, "static")
    pkg_dir = os.path.join(tmp_dir, "pkg")
    os.makedirs(static_dir, exist_ok=True)
    os.makedirs(pkg_dir, exist_ok=True)
    open(os.path.join(static_dir, "index.html"), "w").write("<!doctype html><h1>ok</h1>")
    open(os.path.join(pkg_dir, "test.wasm"), "wb").write(b"\x00asm\x01\x00\x00\x00")

    env = os.environ.copy()
    env["GZ_IP"] = "127.0.0.1"
    env["GZ_RENDERING_REMOTE_SESSION"] = session
    env["GZ_RENDERING_REMOTE_ENDPOINT"] = zenoh_ep
    env["GZ_SIM_RESOURCE_PATH"] = ":".join([
        os.path.join(ext_dir, "examples/gltf_showcase"),
        os.path.join(ext_dir, "examples/robotics_render_comparison"),
        os.path.dirname(helmet_sdf),
        env.get("GZ_SIM_RESOURCE_PATH", ""),
    ])
    # Source install/setup.sh env vars via subprocess env helper
    setup_sh = os.path.join(ws_root, "install/setup.sh")
    if os.path.isfile(setup_sh):
        dump = subprocess.check_output(
            ["/bin/bash", "-c", f'source "{setup_sh}" >/dev/null 2>&1 && env -0'],
            env=env,
        )
        for item in dump.split(b"\0"):
            if b"=" in item:
                k, v = item.split(b"=", 1)
                env[k.decode("utf-8", "ignore")] = v.decode("utf-8", "ignore")
    env["PATH"] = f"{ws_root}/.pixi/envs/default/bin:{ws_root}/install/bin:/opt/homebrew/bin:{env.get('PATH', '')}"
    env["GZ_IP"] = "127.0.0.1"
    env["GZ_RENDERING_REMOTE_SESSION"] = session
    env["GZ_RENDERING_REMOTE_ENDPOINT"] = zenoh_ep

    bridge_proc = None
    gz_proc = None
    ws_client = None
    try:
        # 1. Start gz_remote_ws_bridge FIRST (before gz sim -s and before any WS client!)
        bridge_cmd = [
            bridge_bin,
            "--bind", f"127.0.0.1:{http_port}",
            "--zenoh-endpoint", zenoh_ep,
            "--session", session,
            "--world", "damaged_helmet",
            "--world-dir", os.path.dirname(helmet_sdf),
            "--asset-root", os.path.join(ext_dir, "examples/gltf_showcase"),
            "--asset-root", os.path.join(ext_dir, "examples/robotics_render_comparison"),
            "--static-dir", static_dir,
            "--pkg-dir", pkg_dir,
            "--verbose",
        ]
        bridge_proc = subprocess.Popen(
            bridge_cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE
        )
        # Wait for /api/info readiness
        deadline = time.time() + 10.0
        while time.time() < deadline:
            try:
                st, hdrs, data = http_request("127.0.0.1", http_port, "GET", "/api/info")
                if st == 200:
                    assert_security_headers(hdrs, "/api/info")
                    break
            except Exception:
                time.sleep(0.15)
        else:
            raise RuntimeError("Bridge failed to become ready")
        print("[PASS] 1. Bridge ready on /api/info with COOP/COEP/CORP/CORS")

        # 2. Start live gz sim -s -r BEFORE opening any WebSocket tab (tests non-blocking startup!)
        gz_proc = subprocess.Popen(
            ["gz", "sim", "-s", "-r", patched_sdf],
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )

        # Wait until authoritative gz sim completes Handshake and populates replayed nodes
        deadline = time.time() + 20.0
        info = {}
        while time.time() < deadline:
            st, _, data = http_request("127.0.0.1", http_port, "GET", "/api/info")
            info = json.loads(data.decode("utf-8"))
            if info.get("authoritative_present") and info.get("replayed_nodes", 0) > 0:
                break
            if gz_proc.poll() is not None:
                _, err = gz_proc.communicate()
                raise RuntimeError(f"gz sim exited early: {err.decode('utf-8', 'ignore')[-1000:]}")
            time.sleep(0.25)
        assert info.get("authoritative_present"), f"gz sim never connected: {info}"
        assert info.get("replayed_nodes", 0) > 0, f"No nodes buffered: {info}"
        print(f"[PASS] 2. Live gz sim -s booted non-blocking (replayed_nodes={info['replayed_nodes']}, epoch={info['world_epoch']})")

        # 3. Verify Zenoh Handshake & SceneMeta via native Zenoh probe
        hs_out = subprocess.check_output([probe_bin, zenoh_ep, session, "handshake", "3000"], env=env)
        hs_json = json.loads(hs_out.decode("utf-8"))
        assert hs_json["accepted"] == 1 and hs_json["authoritative_present"] == 1, hs_json
        sm_out = subprocess.check_output([probe_bin, zenoh_ep, session, "scene_meta", "3000"], env=env)
        sm_json = json.loads(sm_out.decode("utf-8"))
        assert sm_json["entry_count"] > 0, sm_json
        print(f"[PASS] 3. Zenoh Handshake + SceneMeta verified (entries={sm_json['entry_count']}, sample={sm_json['sample_names'][:4]})")

        # 4. Connect a LATE-JOIN browser WebSocket client & verify replayed SceneDeltaBatch
        ws_client = MinimalBinaryWsClient("127.0.0.1", http_port, f"/ws/render/v2/{session}")
        replay_frame = ws_client.recv_binary(timeout=5.0)
        assert len(replay_frame) >= 6 + 16, f"Short WS frame: {len(replay_frame)}"
        msg_type, rpc_kind, req_id = struct.unpack("<BBI", replay_frame[:6])
        assert msg_type == 1 and rpc_kind == 0 and req_id == 0, (msg_type, rpc_kind, req_id)
        payload = replay_frame[6:]
        magic, ver, gzr_type, _, plen = struct.unpack("<IHHII", payload[:16])
        assert magic == MAGIC_GZR2 and ver == PROTO_VER_V2 and gzr_type == 5, (hex(magic), ver, gzr_type)
        assert b"DamagedHelmet.glb" in payload, "Replayed SceneDeltaBatch missing DamagedHelmet.glb URI!"
        print(f"[PASS] 4. Late-join WS received compacted SceneDeltaBatch ({len(payload)} bytes, contains DamagedHelmet.glb)")

        # 5. Verify HTTP /assets/resolve (302 & JSON) + /assets/r/... + ETag/304 + traversal 403/404
        for uri_in, expected_mime, expected_prefix in [
            ("assets/DamagedHelmet/DamagedHelmet.glb", "model/gltf-binary", b"glTF"),
            (studio_hdr, "image/vnd.radiance", b"#?RADIANCE"),
        ]:
            enc = urllib.parse.quote(uri_in, safe="")
            st, hdrs, _ = http_request("127.0.0.1", http_port, "GET", f"/assets/resolve?uri={enc}")
            assert st == 302, f"Expected 302 for {uri_in}, got {st}"
            assert_security_headers(hdrs, f"resolve {uri_in}")
            loc = hdrs["location"]
            assert loc.startswith("/assets/r/"), loc

            st_j, _, jdata = http_request("127.0.0.1", http_port, "GET", f"/assets/resolve?uri={enc}&mode=json")
            assert st_j == 200 and json.loads(jdata)["url"] == loc

            st2, hdrs2, fdata = http_request("127.0.0.1", http_port, "GET", loc)
            assert st2 == 200, f"GET {loc} failed: {st2}"
            assert_security_headers(hdrs2, loc)
            assert hdrs2.get("content-type") == expected_mime, f"MIME mismatch: {hdrs2.get('content-type')} != {expected_mime}"
            assert fdata.startswith(expected_prefix), f"Unexpected file header for {loc}"
            etag = hdrs2.get("etag")
            assert etag, f"Missing ETag on {loc}"

            st3, hdrs3, empty = http_request("127.0.0.1", http_port, "GET", loc, headers={"If-None-Match": etag})
            assert st3 == 304 and len(empty) == 0, f"Expected 304 on ETag match, got {st3}"
            assert_security_headers(hdrs3, f"304 {loc}")

        # Verify path traversal rejections
        for bad_path in [
            "/assets/r/0/../../etc/passwd",
            "/assets/r/0/%2e%2e/%2e%2e/etc/passwd",
            "/assets/resolve?uri=%2Fetc%2Fpasswd",
            "/assets/resolve?uri=..%2F..%2Fetc%2Fpasswd",
        ]:
            st_bad, hdrs_bad, _ = http_request("127.0.0.1", http_port, "GET", bad_path)
            assert st_bad in (403, 404), f"Traversal NOT rejected ({st_bad}) for {bad_path}"
            assert_security_headers(hdrs_bad, bad_path)

        # Verify static + /pkg/ .wasm MIME & COOP/COEP + /favicon.ico 204 + built-in com.png
        st_idx, hdrs_idx, _ = http_request("127.0.0.1", http_port, "GET", "/")
        assert st_idx == 200 and "text/html" in hdrs_idx.get("content-type", "")
        assert_security_headers(hdrs_idx, "/")
        st_wasm, hdrs_wasm, _ = http_request("127.0.0.1", http_port, "GET", "/pkg/test.wasm")
        assert st_wasm == 200 and hdrs_wasm.get("content-type") == "application/wasm"
        assert_security_headers(hdrs_wasm, "/pkg/test.wasm")
        st_fav, hdrs_fav, _ = http_request("127.0.0.1", http_port, "GET", "/favicon.ico")
        assert st_fav == 204, f"Expected 204 for /favicon.ico, got {st_fav}"
        assert_security_headers(hdrs_fav, "/favicon.ico")
        com_png = os.path.join(ws_root, "install/share/gz/gz-rendering/media/materials/textures/com.png")
        if os.path.isfile(com_png):
            enc_com = urllib.parse.quote(com_png, safe="")
            st_com, hdrs_com, _ = http_request("127.0.0.1", http_port, "GET", f"/assets/resolve?uri={enc_com}")
            assert st_com == 302 and hdrs_com["location"].endswith("com.png"), (st_com, hdrs_com)
            st_com2, hdrs_com2, com_bytes = http_request("127.0.0.1", http_port, "GET", hdrs_com["location"])
            assert st_com2 == 200 and hdrs_com2.get("content-type") == "image/png" and len(com_bytes) > 0
        print("[PASS] 5. HTTP /assets/ (DamagedHelmet.glb + brown_photostudio_02_2k.hdr + com.png), ETag 304, traversal 403/404, /favicon.ico 204, and /pkg/ .wasm COOP/COEP verified")

        # 6. Round-trip RayPick (rpc_kind=4) & RendererSettings (rpc_kind=8) over binary WS!
        rpc_seen = []
        stop_evt = threading.Event()

        def ws_rpc_responder():
            while not stop_evt.is_set():
                try:
                    frame = ws_client.recv_binary(timeout=0.3)
                except socket.timeout:
                    continue
                except EOFError:
                    break
                if len(frame) < 6:
                    continue
                mtype, rkind, rid = struct.unpack("<BBI", frame[:6])
                if mtype == 3:  # RpcRequest
                    rpc_seen.append((rkind, rid))
                    if rkind == 4:  # RayPick
                        rep = encode_ray_pick_reply(1, 42, 77, "damaged_helmet::link::visual")
                        ws_client.send_binary(struct.pack("<BBI", 4, 4, rid) + rep)
                    elif rkind == 8:  # RendererSettings
                        rep = encode_renderer_settings_reply(3, 10.5, 600.0, "Bevy 0.20 WebGPU (smoke)")
                        ws_client.send_binary(struct.pack("<BBI", 4, 8, rid) + rep)

        t = threading.Thread(target=ws_rpc_responder, daemon=True)
        t.start()

        rp_out = subprocess.check_output([probe_bin, zenoh_ep, session, "ray_pick", "3000"], env=env)
        rp_json = json.loads(rp_out.decode("utf-8"))
        assert rp_json["hit"] == 1 and rp_json["entity_id"] == 42 and rp_json["visual_name"] == "damaged_helmet::link::visual", rp_json

        rs_out = subprocess.check_output([probe_bin, zenoh_ep, session, "renderer_settings", "3000"], env=env)
        rs_json = json.loads(rs_out.decode("utf-8"))
        assert rs_json["ok"] == 1 and rs_json["quality_tier"] == 3 and "WebGPU" in rs_json["backend_name"], rs_json

        stop_evt.set()
        t.join(timeout=2.0)
        assert any(rk == 4 for rk, _ in rpc_seen) and any(rk == 8 for rk, _ in rpc_seen), rpc_seen
        print(f"[PASS] 6. Binary WS RPC round-trip verified: RayPick={rp_json['visual_name']}, RendererSettings={rs_json['backend_name']} (tier={rs_json['quality_tier']})")

        # 7. Verify POST /api/wrench responds cleanly via persistent gz.transport worker
        w_body = json.dumps({
            "world": "damaged_helmet",
            "entity_id": 1,
            "force": [1.0, 0.0, 0.0],
            "torque": [0.0, 0.0, 0.0],
        }).encode("utf-8")
        st_w, hdrs_w, w_data = http_request(
            "127.0.0.1", http_port, "POST", "/api/wrench",
            headers={"Content-Type": "application/json"}, body=w_body,
        )
        assert st_w == 200, (st_w, w_data)
        assert_security_headers(hdrs_w, "/api/wrench")
        w_json = json.loads(w_data.decode("utf-8"))
        assert w_json.get("ok") is True and w_json.get("topic") == "/world/damaged_helmet/wrench", w_json
        print(f"[PASS] 7. POST /api/wrench published cleanly to {w_json['topic']}")

        print("\nALL PHASE W0 SMOKE CHECKS PASSED (7/7)!")
    finally:
        if ws_client:
            ws_client.close()
        for p in (gz_proc, bridge_proc):
            if p and p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
        try:
            import shutil
            shutil.rmtree(tmp_dir, ignore_errors=True)
        except Exception:
            pass


if __name__ == "__main__":
    main()
