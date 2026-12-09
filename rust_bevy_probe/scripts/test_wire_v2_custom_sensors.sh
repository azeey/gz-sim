#!/usr/bin/env bash
# Milestone 1 (gz_rust_bevy_plan.md): Real Wire v2 Custom Rendering Audit
# Compares unmodified real Gazebo worlds using custom/rendering C++ plugins:
#   1. examples/worlds/dvl_world.sdf                  (DopplerVelocityLogSystem)
#   2. examples/worlds/optical_tactile_sensor_plugin.sdf (OpticalTactilePlugin + DepthCamera)
# across:
#   - Baseline:            --render-engine ogre2
#   - Wire v2 Embedded:    --render-engine remote + GZ_RENDERING_EMBEDDED_BACKEND=bevy
#
# Usage:
#   ./test_wire_v2_custom_sensors.sh
# Optional env overrides:
#   OT_ITERATIONS=500   (default: 500)
#   DVL_ITERATIONS=1200 (default: 1200; 1.2s sim time > 1/1Hz avoids t=0.001s ZMQ discovery race)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="${WS_ROOT:-$(cd "${SCRIPT_DIR}/../../../.." && pwd)}"
PIXI_BIN="${PIXI_BIN:-/opt/homebrew/bin/pixi}"
SETUP_ZSH="${WS_ROOT}/install/setup.zsh"
BEVY_LIB="${GZ_RENDERING_EMBEDDED_BACKEND_LIB:-${WS_ROOT}/src/gz-sim/external_renderer/bevy_renderer/target/release/libgz_bevy_renderer.dylib}"
DVL_SDF="${WS_ROOT}/src/gz-sim/examples/worlds/dvl_world.sdf"
OT_SDF="${WS_ROOT}/src/gz-sim/examples/worlds/optical_tactile_sensor_plugin.sdf"

OT_ITERATIONS="${OT_ITERATIONS:-500}"
DVL_ITERATIONS="${DVL_ITERATIONS:-1200}"

export PATH="/opt/homebrew/bin:${HOME}/.local/bin:${PATH}"
export GZ_IP="127.0.0.1"

for f in "${PIXI_BIN}" "${SETUP_ZSH}" "${BEVY_LIB}" "${DVL_SDF}" "${OT_SDF}"; do
  if [[ ! -e "${f}" ]]; then
    echo "ERROR: required path missing: ${f}" >&2
    exit 1
  fi
done

echo "=== Milestone 1: Wire v2 Custom Rendering Audit ==="
echo "Workspace:      ${WS_ROOT}"
echo "Bevy lib:       ${BEVY_LIB}"
echo "DVL SDF:        ${DVL_SDF} (iterations=${DVL_ITERATIONS})"
echo "Tactile SDF:    ${OT_SDF} (iterations=${OT_ITERATIONS})"
echo "GZ_IP:          ${GZ_IP}"
echo ""

export WS_ROOT BEVY_LIB DVL_SDF OT_SDF DVL_ITERATIONS OT_ITERATIONS SETUP_ZSH

"${PIXI_BIN}" run zsh <<'ZSH_EOF'
set -eo pipefail
source "${SETUP_ZSH}"
set -u
export GZ_IP="127.0.0.1"

python3 - "${WS_ROOT}" "${BEVY_LIB}" "${DVL_SDF}" "${OT_SDF}" "${DVL_ITERATIONS}" "${OT_ITERATIONS}" <<'PY'
import math
import os
import platform
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time

from gz.msgs.dvl_velocity_tracking_pb2 import DVLVelocityTracking
from gz.msgs.image_pb2 import Image
from gz.msgs.pointcloud_packed_pb2 import PointCloudPacked
from gz.transport import Node

ws_root, bevy_lib, dvl_sdf, ot_sdf, dvl_iters_s, ot_iters_s = sys.argv[1:7]
dvl_iters = int(dvl_iters_s)
ot_iters = int(ot_iters_s)
is_macos = platform.system() == "Darwin"

spawned_procs = []
temp_files = []


def cleanup():
    for p in list(spawned_procs):
        if p.poll() is None:
            try:
                p.terminate()
                p.wait(timeout=3)
            except Exception:
                try:
                    p.kill()
                except Exception:
                    pass
    for tf in list(temp_files):
        try:
            os.unlink(tf)
        except OSError:
            pass


def handle_sig(signum, _frame):
    cleanup()
    sys.exit(128 + signum)


signal.signal(signal.SIGINT, handle_sig)
signal.signal(signal.SIGTERM, handle_sig)

BEVY_ENV = {
    "GZ_RENDERING_EMBEDDED_BACKEND": "bevy",
    "GZ_RENDERING_EMBEDDED_BACKEND_LIB": bevy_lib,
}


def run_gz_sim(cmd, env, timeout_s=90):
    t0 = time.monotonic()
    p = subprocess.Popen(
        cmd,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    spawned_procs.append(p)
    try:
        stdout, stderr = p.communicate(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        p.kill()
        stdout, stderr = p.communicate()
        raise RuntimeError(f"gz sim timed out after {timeout_s}s: {' '.join(cmd)}")
    finally:
        if p in spawned_procs:
            spawned_procs.remove(p)
    wall_s = time.monotonic() - t0
    return p.returncode, wall_s, stdout + "\n" + stderr


def analyze_log(log, expect_remote_bevy):
    lines = log.splitlines()
    errs = [l for l in lines if "[Err]" in l]
    wrns = [l for l in lines if "[Wrn]" in l]
    ogre2_loaded = any(
        ("gz-rendering-ogre2" in l or "libgz-rendering-ogre2" in l)
        and "Loading plugin" in l
        for l in lines
    )
    remote_loaded = any(
        "Loading plugin [gz-rendering-remote]" in l for l in lines
    )
    embedded_bevy_started = any(
        "Started embedded [bevy] primary renderer on [inproc://" in l
        for l in lines
    )
    if expect_remote_bevy:
        assert not ogre2_loaded, "FAIL: gz-rendering-ogre2 was loaded in remote Bevy run!"
        assert remote_loaded, "FAIL: gz-rendering-remote was NOT loaded!"
        assert embedded_bevy_started, "FAIL: embedded Bevy InProc renderer did not start!"
    else:
        assert ogre2_loaded, "FAIL: gz-rendering-ogre2 was NOT loaded in ogre2 baseline!"
    assert len(errs) == 0, f"FAIL: {len(errs)} [Err] lines in log:\n" + "\n".join(errs[:10])
    assert len(wrns) == 0, f"FAIL: {len(wrns)} [Wrn] lines in log:\n" + "\n".join(wrns[:10])
    return {
        "ogre2_loaded": ogre2_loaded,
        "remote_loaded": remote_loaded,
        "embedded_bevy_started": embedded_bevy_started,
        "errs": len(errs),
        "wrns": len(wrns),
    }


def make_macos_ogre2_dvl_sdf(src_sdf):
    """On macOS, upstream Sensors.cc (#ifdef __APPLE__) omits CustomSensor/forceUpdate
    in Sensors::Update, causing ogre2 to deadlock when a world only has a CustomSensor
    (same reason test/integration/dvl_system.cc uses GZ_UTILS_TEST_DISABLED_ON_MAC).
    Adding an idle 8x8 camera in a temp copy triggers main-thread Ogre2 init strictly
    for the macOS baseline without modifying dvl_world.sdf. Wire v2 Embedded Bevy
    runs on the 100% unmodified dvl_world.sdf."""
    with open(src_sdf, "r", encoding="utf-8") as fh:
        content = fh.read()
    dummy = (
        "<sensor name=\"_mac_ogre2_init\" type=\"camera\">"
        "<update_rate>0.01</update_rate>"
        "<camera><image><width>8</width><height>8</height></image></camera>"
        "</sensor></link>"
    )
    patched = content.replace("</link>", dummy, 1)
    tf = tempfile.NamedTemporaryFile("w", suffix="_dvl_ogre2_mac.sdf", delete=False)
    tf.write(patched)
    tf.close()
    temp_files.append(tf.name)
    return tf.name


def run_dvl_case(label, engine, extra_env, sdf_path, iters):
    part = f"wire_v2_audit_dvl_{label}_{os.getpid()}_{int(time.time()*1000)}"
    os.environ["GZ_PARTITION"] = part
    os.environ["GZ_IP"] = "127.0.0.1"

    node = Node()
    msgs = []
    lock = threading.Lock()

    def on_dvl(msg):
        with lock:
            msgs.append(msg)

    assert node.subscribe(DVLVelocityTracking, "/dvl/velocity", on_dvl)
    time.sleep(0.3)

    env = os.environ.copy()
    env["GZ_PARTITION"] = part
    env["GZ_IP"] = "127.0.0.1"
    env.update(extra_env)

    cmd = [
        "gz", "sim", "-s", "-r", "-v", "4",
        "--iterations", str(iters),
        "--render-engine", engine,
        sdf_path,
    ]
    rc, wall_s, log = run_gz_sim(cmd, env)
    time.sleep(0.3)

    assert rc == 0, f"FAIL: DVL [{label}] exited with rc={rc}"
    log_info = analyze_log(log, expect_remote_bevy=(engine == "remote"))
    assert len(msgs) >= 1, f"FAIL: DVL [{label}] received 0 /dvl/velocity messages!"

    last = msgs[-1]
    t_s = last.header.stamp.sec + last.header.stamp.nsec * 1e-9
    beams = [(b.id, b.range.mean, b.locked) for b in last.beams]
    v = last.velocity.mean
    v_mag = math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)

    # Assertions matching gz-sim/test/integration/dvl_system_bottom_tracking.cc
    assert last.type == 2, f"FAIL: expected DVL_TYPE_PHASED_ARRAY (2), got {last.type}"
    assert last.HasField("target"), "FAIL: DVL message missing target"
    assert last.target.type == 1, f"FAIL: expected DVL_TARGET_BOTTOM (1), got {last.target.type}"
    assert len(beams) == 4, f"FAIL: expected 4 DVL beams, got {len(beams)}"
    expected_range = (20.0 - 0.16) / math.cos(math.radians(30.0))  # ~22.909m (22.77m at inner cone)
    for bid, brange, blocked in beams:
        assert blocked, f"FAIL: DVL [{label}] beam {bid} not locked!"
        assert abs(brange - expected_range) < 0.25, (
            f"FAIL: DVL [{label}] beam {bid} range={brange:.4f}m far from {expected_range:.4f}m"
        )
    assert last.HasField("velocity"), "FAIL: DVL message missing velocity"
    assert math.isfinite(v_mag) and v_mag < 0.05, (
        f"FAIL: DVL [{label}] stationary velocity too large: ({v.x}, {v.y}, {v.z})"
    )

    return {
        "label": label,
        "rc": rc,
        "wall_s": wall_s,
        "msg_count": len(msgs),
        "last_stamp_s": t_s,
        "target_type": last.target.type,
        "target_range": last.target.range.mean,
        "vel": (v.x, v.y, v.z),
        "beams": beams,
        **log_info,
    }


def run_ot_case(label, engine, extra_env, sdf_path, iters):
    part = f"wire_v2_audit_ot_{label}_{os.getpid()}_{int(time.time()*1000)}"
    os.environ["GZ_PARTITION"] = part
    os.environ["GZ_IP"] = "127.0.0.1"

    node = Node()
    nf_msgs, dc_msgs, pc_msgs = [], [], []
    lock = threading.Lock()

    def on_nf(m):
        with lock:
            nf_msgs.append(m)

    def on_dc(m):
        with lock:
            dc_msgs.append(m)

    def on_pc(m):
        with lock:
            pc_msgs.append(m)

    assert node.subscribe(Image, "/optical_tactile_plugin/normal_forces", on_nf)
    assert node.subscribe(Image, "/depth_camera", on_dc)
    assert node.subscribe(PointCloudPacked, "/depth_camera/points", on_pc)
    time.sleep(0.3)

    env = os.environ.copy()
    env["GZ_PARTITION"] = part
    env["GZ_IP"] = "127.0.0.1"
    env.update(extra_env)

    cmd = [
        "gz", "sim", "-s", "-r", "-v", "4",
        "--iterations", str(iters),
        "--render-engine", engine,
        sdf_path,
    ]
    rc, wall_s, log = run_gz_sim(cmd, env)
    time.sleep(0.3)

    assert rc == 0, f"FAIL: OpticalTactile [{label}] exited with rc={rc}"
    log_info = analyze_log(log, expect_remote_bevy=(engine == "remote"))
    assert len(nf_msgs) >= 1, f"FAIL: [{label}] received 0 /optical_tactile_plugin/normal_forces!"
    assert len(dc_msgs) >= 1, f"FAIL: [{label}] received 0 /depth_camera!"
    assert len(pc_msgs) >= 1, f"FAIL: [{label}] received 0 /depth_camera/points!"

    nf = nf_msgs[-1]
    nf_floats = struct.unpack(f"<{len(nf.data)//4}f", nf.data)
    nf_nz = [x for x in nf_floats if x != 0.0 and math.isfinite(x)]
    assert (nf.width, nf.height, nf.step, nf.pixel_format_type) == (640, 480, 7680, 13), (
        f"FAIL: [{label}] unexpected normal_forces layout: "
        f"{nf.width}x{nf.height} step={nf.step} fmt={nf.pixel_format_type}"
    )
    assert len(nf_nz) > 100, f"FAIL: [{label}] normal_forces has too few non-zero entries: {len(nf_nz)}"

    dc = dc_msgs[-1]
    dc_floats = struct.unpack(f"<{len(dc.data)//4}f", dc.data)
    dc_fin = [x for x in dc_floats if math.isfinite(x)]
    dc_ninf = sum(1 for x in dc_floats if x == float("-inf"))
    dc_pinf = sum(1 for x in dc_floats if x == float("inf"))
    assert (dc.width, dc.height, dc.step, dc.pixel_format_type) == (640, 480, 2560, 13), (
        f"FAIL: [{label}] unexpected depth_camera layout: "
        f"{dc.width}x{dc.height} step={dc.step} fmt={dc.pixel_format_type}"
    )
    assert len(dc_fin) == 640 * 480, f"FAIL: [{label}] expected all finite depths, got {len(dc_fin)}"

    pc = pc_msgs[-1]
    fields = [(f.name, f.datatype, f.offset) for f in pc.field]
    assert (pc.width, pc.height, pc.point_step) == (640, 480, 16), (
        f"FAIL: [{label}] unexpected pointcloud layout: {pc.width}x{pc.height} step={pc.point_step}"
    )
    assert fields == [("x", 6, 0), ("y", 6, 4), ("z", 6, 8), ("rgb", 6, 12)], (
        f"FAIL: [{label}] unexpected FLOAT32 pointcloud fields: {fields}"
    )
    assert len(pc.data) == 640 * 480 * 16, f"FAIL: [{label}] unexpected pointcloud byte length"

    return {
        "label": label,
        "rc": rc,
        "wall_s": wall_s,
        "nf_count": len(nf_msgs),
        "nf_shape": f"{nf.width}x{nf.height} step={nf.step} fmt=R_FLOAT32({nf.pixel_format_type})",
        "nf_nonzero": len(nf_nz),
        "nf_min": min(nf_nz),
        "nf_max": max(nf_nz),
        "dc_count": len(dc_msgs),
        "dc_finite": len(dc_fin),
        "dc_ninf": dc_ninf,
        "dc_pinf": dc_pinf,
        "dc_min": min(dc_fin),
        "dc_max": max(dc_fin),
        "dc_mean": sum(dc_fin) / len(dc_fin),
        "pc_count": len(pc_msgs),
        "pc_bytes": len(pc.data),
        "pc_fields": fields,
        **log_info,
    }


try:
    # 1. DVL World
    dvl_ogre_sdf = make_macos_ogre2_dvl_sdf(dvl_sdf) if is_macos else dvl_sdf
    if is_macos:
        print(
            "[note] macOS Ogre2 baseline uses a temp SDF init shim for dvl_world.sdf "
            "(upstream Sensors.cc #ifdef __APPLE__ CustomSensor deadlock); "
            "Wire v2 Embedded Bevy runs 100% unmodified dvl_world.sdf."
        )
    dvl_ogre = run_dvl_case("ogre2", "ogre2", {}, dvl_ogre_sdf, dvl_iters)
    dvl_bevy = run_dvl_case("bevy", "remote", BEVY_ENV, dvl_sdf, dvl_iters)

    # Cross-engine parity assertions for DVL
    assert dvl_bevy["target_type"] == dvl_ogre["target_type"]
    assert abs(dvl_bevy["target_range"] - dvl_ogre["target_range"]) < 0.20, (
        f"DVL target_range mismatch: ogre2={dvl_ogre['target_range']:.4f} vs bevy={dvl_bevy['target_range']:.4f}"
    )
    for (id_o, r_o, l_o), (id_b, r_b, l_b) in zip(dvl_ogre["beams"], dvl_bevy["beams"]):
        assert id_o == id_b and l_o == l_b == True
        assert abs(r_b - r_o) < 0.20, f"DVL beam {id_b} range diff > 0.20m: ogre2={r_o:.4f}, bevy={r_b:.4f}"

    # 2. Optical Tactile World (both on 100% unmodified SDF)
    ot_ogre = run_ot_case("ogre2", "ogre2", {}, ot_sdf, ot_iters)
    ot_bevy = run_ot_case("bevy", "remote", BEVY_ENV, ot_sdf, ot_iters)

    # Cross-engine parity assertions for OpticalTactile
    assert abs(ot_bevy["dc_mean"] - ot_ogre["dc_mean"]) < 0.005, (
        f"Depth mean mismatch: ogre2={ot_ogre['dc_mean']:.4f} vs bevy={ot_bevy['dc_mean']:.4f}"
    )
    assert abs(ot_bevy["dc_min"] - ot_ogre["dc_min"]) < 0.005
    assert abs(ot_bevy["dc_max"] - ot_ogre["dc_max"]) < 0.005
    rel_nz_diff = abs(ot_bevy["nf_nonzero"] - ot_ogre["nf_nonzero"]) / max(1, ot_ogre["nf_nonzero"])
    assert rel_nz_diff < 0.10, (
        f"normal_forces nonzero count diverged >10%: ogre2={ot_ogre['nf_nonzero']} vs bevy={ot_bevy['nf_nonzero']}"
    )

    print("\n================ SIDE-BY-SIDE PARITY SUMMARY ================")
    print("\n[1] dvl_world.sdf (/dvl/velocity, DVLVelocityTracking)")
    for r in (dvl_ogre, dvl_bevy):
        b_str = ", ".join(f"#{bid}:{rng:.4f}m({'L' if lk else 'U'})" for bid, rng, lk in r["beams"])
        vx, vy, vz = r["vel"]
        print(
            f"  {r['label']:6s} | rc={r['rc']} wall={r['wall_s']:.2f}s ogre2={str(r['ogre2_loaded']):5s} "
            f"errs={r['errs']} wrns={r['wrns']} msgs={r['msg_count']} t={r['last_stamp_s']:.3f}s\n"
            f"         | target=BOTTOM({r['target_type']}) range={r['target_range']:.4f}m "
            f"vel=({vx:+.4f},{vy:+.4f},{vz:+.4f})m/s\n"
            f"         | beams=[{b_str}]"
        )

    print("\n[2] optical_tactile_sensor_plugin.sdf (/optical_tactile_plugin/normal_forces + /depth_camera + /points)")
    for r in (ot_ogre, ot_bevy):
        print(
            f"  {r['label']:6s} | rc={r['rc']} wall={r['wall_s']:.2f}s ogre2={str(r['ogre2_loaded']):5s} "
            f"errs={r['errs']} wrns={r['wrns']}\n"
            f"         | normal_forces: {r['nf_shape']} nonzero={r['nf_nonzero']} "
            f"range=[{r['nf_min']:.6f}, {r['nf_max']:.6f}]\n"
            f"         | depth_camera:  640x480 R_FLOAT32 finite={r['dc_finite']} (-inf={r['dc_ninf']},+inf={r['dc_pinf']}) "
            f"min={r['dc_min']:.4f}m max={r['dc_max']:.4f}m mean={r['dc_mean']:.4f}m\n"
            f"         | points:        640x480 FLOAT32(x,y,z,rgb) bytes={r['pc_bytes']}"
        )

    print("\nALL WIRE V2 CUSTOM SENSOR PARITY CHECKS PASSED!")
finally:
    cleanup()
PY
ZSH_EOF
