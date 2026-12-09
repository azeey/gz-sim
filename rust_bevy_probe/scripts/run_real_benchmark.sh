#!/usr/bin/env bash
# Milestones 3 & 4 (gz_rust_bevy_plan.md):
#   - Builds cpp_real_bridge (CMake/Pixi) and rust_gz_host (100% Pure Cargo)
#   - Verifies pure-Cargo linkage (otool -L) and lazy loading (--mode=rust-only)
#   - Milestone 3: Mode 1 (--mode=observe-real) 1,000-step real overhead benchmarks
#                  across all 5 real SDF worlds vs. vanilla `gz sim -s`
#   - Milestone 4: Mode 2 (--mode=rust-drives-sensors --strip-physics) live gz-transport
#                  end-to-end verification of unmodified Contact, ForceTorque, and DVL
#                  (Wire v2 embedded Bevy, zero Ogre2 loaded)
#
# Usage:
#   ./run_real_benchmark.sh [--no-build] [--steps 1000]

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROBE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_ROOT="${WS_ROOT:-$(cd "${PROBE_DIR}/../../.." && pwd)}"
PIXI_BIN="${PIXI_BIN:-/opt/homebrew/bin/pixi}"
CARGO_BIN="${CARGO_BIN:-${HOME}/.cargo/bin/cargo}"
SETUP_ZSH="${WS_ROOT}/install/setup.zsh"

CPP_SRC="${PROBE_DIR}/cpp_real_bridge"
CPP_BUILD="${CPP_SRC}/build"
RUST_DIR="${PROBE_DIR}/rust_gz_host"
RUST_BIN="${RUST_DIR}/target/release/rust_gz_host"
BEVY_LIB="${GZ_RENDERING_EMBEDDED_BACKEND_LIB:-${WS_ROOT}/src/gz-sim/external_renderer/bevy_renderer/target/release/libgz_bevy_renderer.dylib}"

if [[ "$(uname -s)" == "Darwin" ]]; then
  BRIDGE_LIB="${CPP_BUILD}/libgz_real_bevy_bridge.dylib"
else
  BRIDGE_LIB="${CPP_BUILD}/libgz_real_bevy_bridge.so"
fi

DO_BUILD=1
BENCH_STEPS="${BENCH_STEPS:-1000}"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-build) DO_BUILD=0; shift ;;
    --steps) BENCH_STEPS="$2"; shift 2 ;;
    *) echo "Unknown arg: $1" >&2; exit 1 ;;
  esac
done

export PATH="/opt/homebrew/bin:${HOME}/.cargo/bin:${HOME}/.local/bin:${PATH}"
export GZ_IP="127.0.0.1"
export GZ_SIM_RESOURCE_PATH="${WS_ROOT}/models:${GZ_SIM_RESOURCE_PATH:-}"

if [[ "${DO_BUILD}" == "1" ]]; then
  echo "=== [1/4] Building cpp_real_bridge (CMake/Pixi) ==="
  export CPP_SRC CPP_BUILD SETUP_ZSH
  "${PIXI_BIN}" run zsh <<'ZSH_BUILD'
set -eo pipefail
source "${SETUP_ZSH}"
set -u
if [[ ! -f "${CPP_BUILD}/build.ninja" ]]; then
  cmake -S "${CPP_SRC}" -B "${CPP_BUILD}" -G Ninja -DCMAKE_BUILD_TYPE=Release
fi
cmake --build "${CPP_BUILD}"
ZSH_BUILD

  echo ""
  echo "=== [2/4] Building rust_gz_host (100% Pure Cargo) ==="
  "${CARGO_BIN}" build --release --manifest-path "${RUST_DIR}/Cargo.toml"
fi

for f in "${BRIDGE_LIB}" "${RUST_BIN}" "${BEVY_LIB}" "${SETUP_ZSH}"; do
  if [[ ! -e "${f}" ]]; then
    echo "ERROR: required path missing: ${f}" >&2
    exit 1
  fi
done

echo ""
echo "=== [3/4] Pure-Cargo Linkage & Lazy-Loading Checks ==="
if [[ "$(uname -s)" == "Darwin" ]]; then
  OTOOL_OUT="$(otool -L "${RUST_BIN}")"
  echo "${OTOOL_OUT}"
  if echo "${OTOOL_OUT}" | tail -n +2 | grep -iE "gz-|sdformat|ogre|protobuf|libc\+\+|real_bevy_bridge"; then
    echo "FAIL: rust_gz_host linked unexpected C++/Gazebo library!" >&2
    exit 1
  fi
  echo "[PASS] otool -L links ONLY Apple system libraries (0 Gazebo/C++ deps)"
fi

RUST_ONLY_OUT="$("${RUST_BIN}" --mode=rust-only --bridge-lib /nonexistent/does_not_exist.dylib --steps 1000)"
echo "${RUST_ONLY_OUT}"
echo "${RUST_ONLY_OUT}" | grep -q "C++ bridge loaded:          false" || {
  echo "FAIL: rust-only mode unexpectedly loaded bridge" >&2
  exit 1
}
echo "[PASS] --mode=rust-only succeeded with missing bridge library (lazy loading proven)"

set +e
ERR_OUT="$("${RUST_BIN}" --mode=observe-real --sdf /nonexistent/does_not_exist.sdf --bridge-lib "${BRIDGE_LIB}" --steps 5 2>&1)"
ERR_RC=$?
set -e
if [[ "${ERR_RC}" -ne 2 ]]; then
  echo "FAIL: expected exit code 2 from C++ error firewall, got ${ERR_RC}: ${ERR_OUT}" >&2
  exit 1
fi
echo "[PASS] C++ FFI error firewall caught missing SDF cleanly (exit=${ERR_RC}: ${ERR_OUT})"

echo ""
echo "=== [4/4] Running Milestone 3 (Mode 1 Benchmarks) & Milestone 4 (Mode 2 Live Verification) ==="
export WS_ROOT BRIDGE_LIB RUST_BIN BEVY_LIB SETUP_ZSH BENCH_STEPS

"${PIXI_BIN}" run zsh <<'ZSH_BENCH'
set -eo pipefail
source "${SETUP_ZSH}"
set -u
export GZ_IP="127.0.0.1"
export GZ_SIM_RESOURCE_PATH="${WS_ROOT}/models:${GZ_SIM_RESOURCE_PATH:-}"

python3 - "${WS_ROOT}" "${BRIDGE_LIB}" "${RUST_BIN}" "${BEVY_LIB}" "${BENCH_STEPS}" <<'PY'
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time

from gz.msgs.contacts_pb2 import Contacts
from gz.msgs.dvl_velocity_tracking_pb2 import DVLVelocityTracking
from gz.msgs.wrench_pb2 import Wrench
from gz.transport import Node

ws_root, bridge_lib, rust_bin, bevy_lib, bench_steps_s = sys.argv[1:6]
bench_steps = int(bench_steps_s)
pid = os.getpid()

spawned = []


def cleanup():
    for p in list(spawned):
        if p.poll() is None:
            try:
                p.terminate()
                p.wait(timeout=3)
            except Exception:
                try:
                    p.kill()
                except Exception:
                    pass


def handle_sig(signum, _frame):
    cleanup()
    sys.exit(128 + signum)


signal.signal(signal.SIGINT, handle_sig)
signal.signal(signal.SIGTERM, handle_sig)


def base_env(partition, with_bevy=False, print_libs=False):
    env = os.environ.copy()
    env["GZ_IP"] = "127.0.0.1"
    env["GZ_PARTITION"] = partition
    env["GZ_SIM_RESOURCE_PATH"] = f"{ws_root}/models:{env.get('GZ_SIM_RESOURCE_PATH', '')}"
    if with_bevy:
        env["GZ_RENDERING_EMBEDDED_BACKEND"] = "bevy"
        env["GZ_RENDERING_EMBEDDED_BACKEND_LIB"] = bevy_lib
    if print_libs:
        env["DYLD_PRINT_LIBRARIES"] = "1"
    return env


def run_proc(cmd, env, timeout_s=180):
    t0 = time.monotonic()
    p = subprocess.Popen(
        cmd,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    spawned.append(p)
    try:
        out, err = p.communicate(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        p.kill()
        out, err = p.communicate()
        raise RuntimeError(f"Command timed out ({timeout_s}s): {' '.join(cmd)}\nSTDERR:\n{err[-1000:]}")
    finally:
        if p in spawned:
            spawned.remove(p)
    wall = time.monotonic() - t0
    return p.returncode, wall, out, err


def parse_rust_summary(stdout):
    def find_re(pat, default=0.0):
        m = re.search(pat, stdout)
        return float(m.group(1)) if m else default

    d = {}
    m_steps = re.search(
        r"Steps executed:\s+(\d+)\s+\(sim_time = ([0-9.]+) s, wall = ([0-9.]+) s, RTF = ([0-9.]+)x\)",
        stdout,
    )
    if not m_steps:
        raise RuntimeError(f"Failed to parse rust_gz_host summary:\n{stdout}")
    d["steps"] = int(m_steps.group(1))
    d["sim_time"] = float(m_steps.group(2))
    d["step_wall"] = float(m_steps.group(3))
    d["step_rtf"] = float(m_steps.group(4))

    m_ent = re.search(
        r"Discovered entities:\s+(\d+)\s+\(contact_subs = (\d+), wrench_subs = (\d+)\)",
        stdout,
    )
    d["entities"] = int(m_ent.group(1)) if m_ent else 0
    d["contact_subs"] = int(m_ent.group(2)) if m_ent else 0
    d["wrench_subs"] = int(m_ent.group(3)) if m_ent else 0

    m_pull = re.search(
        r"Pulled/tick \(avg\):\s+poses=([0-9.]+), vels=([0-9.]+), joints=([0-9.]+), wrenches=([0-9.]+), contact_hdrs=([0-9.]+), contact_pts=([0-9.]+)",
        stdout,
    )
    if m_pull:
        d["poses"] = float(m_pull.group(1))
        d["vels"] = float(m_pull.group(2))
        d["joints"] = float(m_pull.group(3))
        d["wrenches"] = float(m_pull.group(4))
        d["contact_hdrs"] = float(m_pull.group(5))
        d["contact_pts"] = float(m_pull.group(6))

    for key, label in [
        ("cpp_extract", r"Stage cpp_extract \(us\):"),
        ("ffi_bevy", r"Stage ffi\+bevy_ecs \(us\):"),
        ("bevy_changed", r"Stage bevy_changed \(us\):"),
        ("cpp_inject", r"Stage cpp_inject \(us\):"),
        ("run_once", r"Stage run_once \(us\):"),
    ]:
        m = re.search(label + r"\s+mean=([0-9.]+), p99=([0-9.]+)", stdout)
        d[f"{key}_mean"] = float(m.group(1)) if m else 0.0
        d[f"{key}_p99"] = float(m.group(2)) if m else 0.0

    m_tot = re.search(
        r"Total sync \(us\):\s+mean=([0-9.]+), p99=([0-9.]+) \(([0-9.]+)% of RunOnce\)",
        stdout,
    )
    d["sync_mean"] = float(m_tot.group(1)) if m_tot else 0.0
    d["sync_p99"] = float(m_tot.group(2)) if m_tot else 0.0
    d["sync_pct"] = float(m_tot.group(3)) if m_tot else 0.0
    return d


# =============================================================================
# MILESTONE 3: Mode 1 Real Overhead Benchmarks (All 5 Real SDF Worlds)
# =============================================================================
worlds = [
    ("contact_sensor", f"{ws_root}/src/gz-sim/examples/worlds/contact_sensor.sdf", None, False),
    ("joint_transmitted_wrench_demo", f"{ws_root}/joint_transmitted_wrench_demo.sdf", None, False),
    ("panda_sanding_demo", f"{ws_root}/panda_sanding_demo.sdf", None, False),
    ("dvl_world (Wire v2 Bevy)", f"{ws_root}/src/gz-sim/examples/worlds/dvl_world.sdf", "remote", True),
    ("optical_tactile (Wire v2 Bevy)", f"{ws_root}/src/gz-sim/examples/worlds/optical_tactile_sensor_plugin.sdf", "remote", True),
]

print(f"\n--- Milestone 3: Mode 1 Overhead Benchmarks ({bench_steps} steps each) ---")
bench_rows = []
for idx, (label, sdf, engine, use_bevy) in enumerate(worlds):
    if not os.path.exists(sdf):
        raise RuntimeError(f"Missing test world SDF: {sdf}")

    # 1. Vanilla `gz sim -s -r --iterations N`
    gz_cmd = ["gz", "sim", "-s", "-r", "--iterations", str(bench_steps)]
    if engine:
        gz_cmd += ["--render-engine", engine]
    gz_cmd.append(sdf)
    part_gz = f"rust_bevy_m3_gz_{pid}_{idx}"
    rc_gz, wall_gz, out_gz, err_gz = run_proc(gz_cmd, base_env(part_gz, with_bevy=use_bevy))
    if rc_gz != 0:
        raise RuntimeError(f"Vanilla gz sim failed on {label} (rc={rc_gz}):\n{err_gz[-1200:]}")

    # 2. `rust_gz_host --mode=observe-real`
    rust_cmd = [
        rust_bin,
        "--mode=observe-real",
        "--sdf", sdf,
        "--bridge-lib", bridge_lib,
        "--steps", str(bench_steps),
    ]
    if engine:
        rust_cmd += ["--render-engine", engine]
    part_rs = f"rust_bevy_m3_rs_{pid}_{idx}"
    rc_rs, wall_rs, out_rs, err_rs = run_proc(rust_cmd, base_env(part_rs, with_bevy=use_bevy))
    if rc_rs != 0:
        raise RuntimeError(f"rust_gz_host Mode 1 failed on {label} (rc={rc_rs}):\nSTDOUT:\n{out_rs}\nSTDERR:\n{err_rs[-1200:]}")

    stats = parse_rust_summary(out_rs)
    sim_t = stats["sim_time"]
    gz_proc_rtf = sim_t / wall_gz if wall_gz > 0 else 0.0
    rs_proc_rtf = sim_t / wall_rs if wall_rs > 0 else 0.0
    bench_rows.append((label, wall_gz, gz_proc_rtf, wall_rs, rs_proc_rtf, stats))
    print(
        f"  [{label}] gz_sim_wall={wall_gz:.3f}s ({gz_proc_rtf:.2f}x) | "
        f"rust_host_wall={wall_rs:.3f}s (loop={stats['step_wall']:.3f}s, {stats['step_rtf']:.2f}x) | "
        f"sync={stats['sync_mean']:.2f}us mean / {stats['sync_p99']:.2f}us p99 ({stats['sync_pct']:.2f}% of RunOnce)"
    )

print("\n### Mode 1 Table A: Wall Time, RTF & Changed Components/Tick")
print("| World | Entities | gz sim Wall (RTF) | rust_gz_host Wall (Loop RTF) | Poses/t | Vels/t | Joints/t | Wrenches/t | Contact Hdr/Pt |")
print("|---|---:|---:|---:|---:|---:|---:|---:|---:|")
for label, wall_gz, gz_rtf, wall_rs, _rs_rtf, s in bench_rows:
    print(
        f"| {label} | {s['entities']} | {wall_gz:.3f}s ({gz_rtf:.2f}x) | "
        f"{wall_rs:.3f}s ({s['step_rtf']:.2f}x) | "
        f"{s['poses']:.2f} | {s['vels']:.2f} | {s['joints']:.2f} | "
        f"{s['wrenches']:.2f} | {s['contact_hdrs']:.2f}/{s['contact_pts']:.2f} |"
    )

print("\n### Mode 1 Table B: Per-Stage Sync Latency (mean / p99 us/tick)")
print("| World | cpp_extract | ffi+bevy_ecs | bevy_changed | cpp_inject | Total Sync | RunOnce | Sync % |")
print("|---|---:|---:|---:|---:|---:|---:|---:|")
for label, _wg, _gr, _wr, _rr, s in bench_rows:
    print(
        f"| {label} | {s['cpp_extract_mean']:.2f}/{s['cpp_extract_p99']:.2f} | "
        f"{s['ffi_bevy_mean']:.2f}/{s['ffi_bevy_p99']:.2f} | "
        f"{s['bevy_changed_mean']:.2f}/{s['bevy_changed_p99']:.2f} | "
        f"{s['cpp_inject_mean']:.2f}/{s['cpp_inject_p99']:.2f} | "
        f"{s['sync_mean']:.2f}/{s['sync_p99']:.2f} | "
        f"{s['run_once_mean']:.2f}/{s['run_once_p99']:.2f} | "
        f"{s['sync_pct']:.2f}% |"
    )

# =============================================================================
# MILESTONE 4: Mode 2 End-to-End Unmodified C++ Plugin Verification
# =============================================================================
print("\n--- Milestone 4: Mode 2 End-to-End Verification (--mode=rust-drives-sensors) ---")


def subscribe_and_run(partition, topic_specs, cmd, env, timeout_s=120):
    """Subscribe to gz-transport topics on `partition` BEFORE spawning `cmd`."""
    os.environ["GZ_PARTITION"] = partition
    os.environ["GZ_IP"] = "127.0.0.1"
    node = Node()
    received = {t: [] for t, _ in topic_specs}
    lock = threading.Lock()

    for topic, msg_cls in topic_specs:
        def make_cb(t_name):
            def _cb(msg):
                with lock:
                    received[t_name].append(msg)
            return _cb

        ok = node.subscribe(msg_cls, topic, make_cb(topic))
        if not ok:
            raise RuntimeError(f"Failed to subscribe to {topic}")

    time.sleep(0.15)
    rc, wall, out, err = run_proc(cmd, env, timeout_s=timeout_s)
    time.sleep(0.15)
    return rc, wall, out, err, received


# 4.1 Contact sensor (`contact_sensor.sdf`, 500 steps, active window 151..=350)
part_c = f"rust_bevy_m4_contact_{pid}"
c_cmd = [
    rust_bin,
    "--mode=rust-drives-sensors",
    "--strip-physics",
    "--sdf", f"{ws_root}/src/gz-sim/examples/worlds/contact_sensor.sdf",
    "--bridge-lib", bridge_lib,
    "--steps", "500",
]
rc, wall, out, err, rec_c = subscribe_and_run(
    part_c,
    [("/contact_example", Contacts)],
    c_cmd,
    base_env(part_c),
)
if rc != 0:
    raise RuntimeError(f"Mode 2 contact_sensor failed (rc={rc}):\n{out}\n{err[-1000:]}")
c_msgs = rec_c["/contact_example"]
if len(c_msgs) < 5:
    raise RuntimeError(f"Mode 2 contact_sensor received too few /contact_example msgs: {len(c_msgs)}\n{out}")

pre_msgs = []
post_msgs = []
active_ok = 0
for m in c_msgs:
    t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
    if t < 0.145:
        pre_msgs.append(t)
    elif t > 0.355:
        post_msgs.append(t)
    else:
        assert len(m.contact) >= 1, "Empty contact message"
        c0 = m.contact[0]
        assert len(c0.depth) >= 1 and abs(c0.depth[0] - 0.015) < 1e-3, f"Bad depth: {list(c0.depth)}"
        assert len(c0.normal) >= 1 and abs(c0.normal[0].z - 1.0) < 1e-3, f"Bad normal: {c0.normal[0]}"
        assert len(c0.wrench) >= 1 and abs(c0.wrench[0].body_1_wrench.force.z - 9.81) < 1e-2, f"Bad force: {c0.wrench[0]}"
        active_ok += 1

if pre_msgs or post_msgs or active_ok < 5:
    raise RuntimeError(
        f"Mode 2 contact_sensor silence/window check failed: active_ok={active_ok}, pre={pre_msgs}, post={post_msgs}"
    )
print(
    f"[PASS] Mode 2 contact_sensor.sdf: {active_ok} active /contact_example msgs in [0.15s..0.35s] "
    f"(depth=0.015, nz=1.0, fz=9.81N), 0 pre-contact msgs, 0 post-contact msgs"
)

# 4.2 Force/Torque sensor (`joint_transmitted_wrench_demo.sdf`, 300 steps)
part_ft = f"rust_bevy_m4_ft_{pid}"
ft_cmd = [
    rust_bin,
    "--mode=rust-drives-sensors",
    "--strip-physics",
    "--sdf", f"{ws_root}/joint_transmitted_wrench_demo.sdf",
    "--bridge-lib", bridge_lib,
    "--steps", "300",
]
rc, wall, out, err, rec_ft = subscribe_and_run(
    part_ft,
    [
        ("/active_gyro/inner_gimbal_ft", Wrench),
        ("/static_gyro/inner_gimbal_ft", Wrench),
    ],
    ft_cmd,
    base_env(part_ft),
)
if rc != 0:
    raise RuntimeError(f"Mode 2 joint_transmitted_wrench_demo failed (rc={rc}):\n{out}\n{err[-1000:]}")
act_msgs = rec_ft["/active_gyro/inner_gimbal_ft"]
sta_msgs = rec_ft["/static_gyro/inner_gimbal_ft"]
if len(act_msgs) < 5 or len(sta_msgs) < 5:
    raise RuntimeError(
        f"Mode 2 ForceTorque received too few msgs: active={len(act_msgs)}, static={len(sta_msgs)}\n{out}"
    )
# Check last message matches Rust-pushed wrench magnitudes (accounting for parent_to_child sign convention)
a_last = act_msgs[-1]
s_last = sta_msgs[-1]
af = (a_last.force.x, a_last.force.y, a_last.force.z)
at = (a_last.torque.x, a_last.torque.y, a_last.torque.z)
sf = (s_last.force.x, s_last.force.y, s_last.force.z)
st = (s_last.torque.x, s_last.torque.y, s_last.torque.z)
exp_af = (12.5, -3.25, 42.0)
exp_at = (1.5, -2.5, 7.75)
exp_sf = (5.0, -1.5, 18.0)
exp_st = (0.5, 0.75, -1.25)

def matches_signed(got, exp, tol=1e-3):
    pos = all(abs(g - e) < tol for g, e in zip(got, exp))
    neg = all(abs(g + e) < tol for g, e in zip(got, exp))
    return pos or neg

if not (matches_signed(af, exp_af) and matches_signed(at, exp_at)):
    raise RuntimeError(f"Active F/T mismatch: got F={af}, T={at}, expected +/- F={exp_af}, T={exp_at}")
if not (matches_signed(sf, exp_sf) and matches_signed(st, exp_st)):
    raise RuntimeError(f"Static F/T mismatch: got F={sf}, T={st}, expected +/- F={exp_sf}, T={exp_st}")
print(
    f"[PASS] Mode 2 joint_transmitted_wrench_demo.sdf: active={len(act_msgs)} msgs "
    f"(F={af}, T={at}), static={len(sta_msgs)} msgs (F={sf}, T={st})"
)

# 4.3 DVL sensor over Wire v2 Embedded Bevy (`dvl_world.sdf`, 1200 steps, 0 Ogre2 loaded)
part_dvl = f"rust_bevy_m4_dvl_{pid}"
dvl_cmd = [
    rust_bin,
    "--mode=rust-drives-sensors",
    "--strip-physics",
    "--render-engine", "remote",
    "--sdf", f"{ws_root}/src/gz-sim/examples/worlds/dvl_world.sdf",
    "--bridge-lib", bridge_lib,
    "--steps", "1200",
]
rc, wall, out, err, rec_dvl = subscribe_and_run(
    part_dvl,
    [("/dvl/velocity", DVLVelocityTracking)],
    dvl_cmd,
    base_env(part_dvl, with_bevy=True, print_libs=True),
)
if rc != 0:
    raise RuntimeError(f"Mode 2 dvl_world failed (rc={rc}):\n{out}\n{err[-1500:]}")
ogre_loaded = "libgz-rendering-ogre" in err.lower()
if ogre_loaded:
    raise RuntimeError("Mode 2 dvl_world unexpectedly loaded Ogre2 library!")
dvl_msgs = rec_dvl["/dvl/velocity"]
if len(dvl_msgs) < 1:
    raise RuntimeError(f"Mode 2 dvl_world received 0 /dvl/velocity messages!\n{out}")
d_last = dvl_msgs[-1]
vx_m = d_last.velocity.mean.x
vy_m = d_last.velocity.mean.y
vz_m = d_last.velocity.mean.z
speed_m = math.sqrt(vx_m * vx_m + vy_m * vy_m + vz_m * vz_m)
locked = sum(1 for b in d_last.beams if b.locked)
ranges = [round(b.range.mean, 4) for b in d_last.beams]
if d_last.target.type != 1 or locked != 4 or abs(speed_m - 1.5) > 0.1:
    raise RuntimeError(
        f"Mode 2 DVL mismatch: target={d_last.target.type}, locked={locked}/4, "
        f"v=({vx_m:.4f},{vy_m:.4f},{vz_m:.4f}) speed={speed_m:.4f}, ranges={ranges}"
    )
print(
    f"[PASS] Mode 2 dvl_world.sdf (Wire v2 Bevy, ogre2_loaded=False): {len(dvl_msgs)} /dvl/velocity msgs, "
    f"target=BOTTOM(1), locked={locked}/4, ranges={ranges}, "
    f"v=({vx_m:.4f}, {vy_m:.4f}, {vz_m:.4f}) m/s (speed={speed_m:.4f} vs 1.5000 driven)"
)

print("\n[ALL PASS] Milestones 3 & 4 real-Gazebo Rust/Bevy probe verification succeeded!")
PY
ZSH_BENCH
