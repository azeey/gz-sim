#!/usr/bin/env python3
"""Apples-to-apples steady-state 1280x720 single-camera FPS benchmark:
Ogre2 (No GI, VCT 32^3, VCT 64^3) vs Filament (parity, medium, high, ultra)
on both Warehouse (indoor, 16 lights / 12 shadowed) and Jetty (outdoor harbor).
"""
import os, re, signal, subprocess, sys, time

STUDY = "/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/study"
JETTY = "/Users/addisuzt/ws/rotary/scratch/jetty_study"
BENCH = os.path.join(STUDY, "bench")
os.makedirs(BENCH, exist_ok=True)
PIXI = "/opt/homebrew/bin/pixi"
MANIFEST = "/Users/addisuzt/ws/rotary/pixi.toml"


def build_bench_worlds():
    # 1. Warehouse single-camera bench world (1280x720, save=false, rtf=0, update_rate=1000)
    wh = open(os.path.join(STUDY, "warehouse_photoreal_gui.sdf")).read()
    wh = wh.replace("<real_time_factor>1</real_time_factor>", "<real_time_factor>0</real_time_factor>")
    cam_xml = """    <model name="bench_cam">
      <static>true</static>
      <pose>7.4 -9.2 4.55 0.0 0.21 2.22</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <topic>/bench_cam</topic>
          <camera>
            <horizontal_fov>1.24</horizontal_fov>
            <image><width>1280</width><height>720</height><anti_aliasing>4</anti_aliasing></image>
            <clip><near>0.05</near><far>200</far></clip>
          </camera>
          <always_on>1</always_on><update_rate>1000</update_rate>
        </sensor>
      </link>
    </model>
  </world>"""
    wh_base = wh.replace("  </world>", cam_xml)
    open(os.path.join(BENCH, "wh_filament.sdf"), "w").write(wh_base)
    wh_ogre = wh_base.replace("<render_engine>filament</render_engine>", "<render_engine>ogre2</render_engine>")
    open(os.path.join(BENCH, "wh_ogre_nogi.sdf"), "w").write(wh_ogre)

    for res_n, cons in [(32, "true"), (64, "false")]:
        vct = f"""<render_engine>ogre2</render_engine>
      <global_illumination type="vct">
        <enabled>true</enabled>
        <high_quality>true</high_quality>
        <resolution>{res_n} {res_n} {res_n}</resolution>
        <octant_count>1 1 1</octant_count>
        <conserve_memory>{cons}</conserve_memory>
        <thin_wall_counter>0.5</thin_wall_counter>
        <anisotropic>true</anisotropic>
        <bounce_count>12</bounce_count>
        <debug_vis_mode>none</debug_vis_mode>
      </global_illumination>"""
        open(os.path.join(BENCH, f"wh_ogre_vct{res_n}.sdf"), "w").write(
            wh_ogre.replace("<render_engine>ogre2</render_engine>", vct, 1)
        )

    # 2. Jetty single-camera bench world (1280x720, save=false, rtf=0, update_rate=1000)
    jt = open(os.path.join(JETTY, "jetty_photoreal.sdf")).read()
    jt = re.sub(r"<real_time_factor>[^<]+</real_time_factor>", "<real_time_factor>0</real_time_factor>", jt)
    jt = re.sub(r"<model name=\"cam_[^\"]+\">.*?</model>", "", jt, flags=re.S)
    jt_cam = """    <model name="bench_cam">
      <static>true</static>
      <pose>-6 0 6 0 0.5 0</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <topic>/bench_cam</topic>
          <camera>
            <horizontal_fov>1.0472</horizontal_fov>
            <image><width>1280</width><height>720</height><anti_aliasing>4</anti_aliasing></image>
            <clip><near>0.05</near><far>300</far></clip>
          </camera>
          <always_on>1</always_on><update_rate>1000</update_rate>
        </sensor>
      </link>
    </model>
  </world>"""
    jt_base = jt.replace("</world>", jt_cam)
    open(os.path.join(BENCH, "jetty_bench.sdf"), "w").write(jt_base)
    jt_ogre = jt_base.replace("<render_engine>filament</render_engine>", "<render_engine>ogre2</render_engine>")
    open(os.path.join(BENCH, "jetty_ogre_nogi.sdf"), "w").write(jt_ogre)
    vct64 = """<render_engine>ogre2</render_engine>
      <global_illumination type="vct">
        <enabled>true</enabled>
        <high_quality>true</high_quality>
        <resolution>64 64 64</resolution>
        <octant_count>1 1 1</octant_count>
        <conserve_memory>false</conserve_memory>
        <thin_wall_counter>0.5</thin_wall_counter>
        <anisotropic>true</anisotropic>
        <bounce_count>12</bounce_count>
        <debug_vis_mode>none</debug_vis_mode>
      </global_illumination>"""
    open(os.path.join(BENCH, "jetty_ogre_vct64.sdf"), "w").write(
        jt_ogre.replace("<render_engine>ogre2</render_engine>", vct64, 1)
    )
    print("Prepared benchmark SDFs in", BENCH)


def measure_fps(label, engine, world, extra_env, warmup=20, samples=80):
    env = os.environ.copy()
    env["GZ_IP"] = "127.0.0.1"
    env.update(extra_env)

    # Start subscriber that prints lightweight header-only or topic info; use gz topic -e
    # Wait: gz topic -e prints huge base64 data! Better: measure via gz topic -f (frequency) or parse "width: 1280" in binary stream!
    sub = subprocess.Popen(
        [PIXI, "run", "--manifest-path", MANIFEST, "gz", "topic", "-e", "-t", "/bench_cam"],
        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, env=env, bufsize=1024 * 64,
    )
    time.sleep(0.6)

    log_path = os.path.join(BENCH, f"{label}.log")
    logf = open(log_path, "wb")
    total_iters = warmup + samples + 30
    sim = subprocess.Popen(
        [PIXI, "run", "--manifest-path", MANIFEST, "gz", "sim", "-s", "-r", "-v", "2",
         "--iterations", str(total_iters), "--render-engine-server", engine, world],
        stdout=logf, stderr=subprocess.STDOUT, env=env,
    )

    frame_times = []
    t_start = time.perf_counter()
    try:
        while len(frame_times) < warmup + samples:
            line = sub.stdout.readline()
            if not line:
                break
            if b"width: 1280" in line:
                frame_times.append(time.perf_counter())
            if time.perf_counter() - t_start > 90.0:
                break
    finally:
        sub.terminate()
        sim.terminate()
        try:
            sub.wait(timeout=3)
        except Exception:
            sub.kill()
        try:
            sim.wait(timeout=5)
        except Exception:
            sim.kill()
        logf.close()

    # Parse Filament GPU frame time if logged
    gpu_ms = None
    log_txt = open(log_path, errors="ignore").read()
    ft = [float(x) for x in re.findall(r"FilamentFrameTime.*ms=([0-9.]+)", log_txt)]
    if len(ft) > warmup:
        steady = ft[warmup:]
        steady.sort()
        gpu_ms = steady[len(steady) // 2]

    if len(frame_times) >= warmup + 10:
        dts = [frame_times[i] - frame_times[i - 1] for i in range(warmup + 1, len(frame_times))]
        n = len(dts)
        total_dt = frame_times[-1] - frame_times[warmup]
        avg_ms = (total_dt / n) * 1000.0
        dts_s = sorted(dts)
        med_ms = dts_s[n // 2] * 1000.0
        fps = n / total_dt
        gstr = f"  gpu_med={gpu_ms:5.1f} ms" if gpu_ms is not None else ""
        print(f"{label:28s} | n={n:3d} | e2e_avg={avg_ms:6.2f} ms | e2e_med={med_ms:6.2f} ms | FPS={fps:5.1f}{gstr}", flush=True)
    else:
        print(f"{label:28s} | ONLY {len(frame_times)} frames received!", flush=True)


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--prep":
        build_bench_worlds()
        sys.exit(0)

    wh_res = os.path.join(STUDY, "upgraded_models")
    wh_fil_common = {
        "GZ_SIM_RESOURCE_PATH": wh_res,
        "GZ_FILAMENT_TONEMAPPER": "aces",
        "GZ_FILAMENT_EXPOSURE": "0.98",
        "GZ_FILAMENT_IBL_HDR": os.path.join(STUDY, "warehouse_probe.hdr"),
        "GZ_FILAMENT_IBL_INTENSITY": "0.78",
        "GZ_FILAMENT_SPOT_BULB_RADIUS": "0.45",
        "GZ_FILAMENT_PENUMBRA_SCALE": "1.4",
        "GZ_FILAMENT_BLOOM_STRENGTH": "0.07",
        "GZ_FILAMENT_SENSOR_TONEMAP": "1",
        "GZ_FILAMENT_LOG_FRAMETIME": "1",
    }

    print("=== WAREHOUSE (1280x720, 16 lights / 12 shadowed, single camera, save=off) ===", flush=True)
    measure_fps("WH_ogre2_noGI",         "ogre2",    os.path.join(BENCH, "wh_ogre_nogi.sdf"),  {"GZ_SIM_RESOURCE_PATH": wh_res})
    measure_fps("WH_ogre2_vct32",        "ogre2",    os.path.join(BENCH, "wh_ogre_vct32.sdf"), {"GZ_SIM_RESOURCE_PATH": wh_res})
    measure_fps("WH_ogre2_vct64",        "ogre2",    os.path.join(BENCH, "wh_ogre_vct64.sdf"), {"GZ_SIM_RESOURCE_PATH": wh_res})
    measure_fps("WH_filament_parity",    "filament", os.path.join(BENCH, "wh_filament.sdf"),   {**wh_fil_common, "GZ_FILAMENT_QUALITY_PRESET": "parity", "GZ_FILAMENT_SSR": "0"})
    measure_fps("WH_filament_medium",    "filament", os.path.join(BENCH, "wh_filament.sdf"),   {**wh_fil_common, "GZ_FILAMENT_QUALITY_PRESET": "medium", "GZ_FILAMENT_SSR": "0"})
    measure_fps("WH_filament_high",      "filament", os.path.join(BENCH, "wh_filament.sdf"),   {**wh_fil_common, "GZ_FILAMENT_QUALITY_PRESET": "high",   "GZ_FILAMENT_SSR": "0"})
    measure_fps("WH_filament_ultra_noSSR","filament",os.path.join(BENCH, "wh_filament.sdf"),   {**wh_fil_common, "GZ_FILAMENT_QUALITY_PRESET": "ultra",  "GZ_FILAMENT_SSR": "0"})
    measure_fps("WH_filament_ultra_SSR", "filament", os.path.join(BENCH, "wh_filament.sdf"),   {**wh_fil_common, "GZ_FILAMENT_QUALITY_PRESET": "ultra",  "GZ_FILAMENT_SSR": "1"})

    jt_res = (
        f"{JETTY}/models:"
        "/Users/addisuzt/ws/pixi-rolling/install/share/jetty_demo/models/:"
        "/Users/addisuzt/ws/pixi-rolling/install/share/jetty_demo/worlds/:"
        "/Users/addisuzt/ws/pixi-rolling/install/share"
    )
    jt_fil_common = {
        "GZ_SIM_RESOURCE_PATH": jt_res,
        "GZ_FILAMENT_TONEMAPPER": "agx_punchy",
        "GZ_FILAMENT_IBL_HDR": "/Users/addisuzt/ws/rotary/scratch/filament/third_party/environments/parking_garage_2k.hdr",
        "GZ_FILAMENT_IBL_INTENSITY": "0.80",
        "GZ_FILAMENT_FOG_DENSITY": "0.0025",
        "GZ_FILAMENT_FOG_DISTANCE": "8.0",
        "GZ_FILAMENT_FOG_OPACITY": "0.25",
        "GZ_FILAMENT_SENSOR_TONEMAP": "1",
        "GZ_FILAMENT_LOG_FRAMETIME": "1",
    }

    print("\n=== JETTY WORLD (1280x720, single camera, save=off) ===", flush=True)
    measure_fps("JT_ogre2_noGI",         "ogre2",    os.path.join(BENCH, "jetty_ogre_nogi.sdf"),  {"GZ_SIM_RESOURCE_PATH": jt_res})
    measure_fps("JT_ogre2_vct64",        "ogre2",    os.path.join(BENCH, "jetty_ogre_vct64.sdf"), {"GZ_SIM_RESOURCE_PATH": jt_res})
    measure_fps("JT_filament_parity",    "filament", os.path.join(BENCH, "jetty_bench.sdf"),      {"GZ_SIM_RESOURCE_PATH": jt_res, "GZ_FILAMENT_QUALITY_PRESET": "parity", "GZ_FILAMENT_SENSOR_TONEMAP": "1", "GZ_FILAMENT_LOG_FRAMETIME": "1"})
    measure_fps("JT_filament_medium",    "filament", os.path.join(BENCH, "jetty_bench.sdf"),      {**jt_fil_common, "GZ_FILAMENT_QUALITY_PRESET": "medium"})
    measure_fps("JT_filament_high",      "filament", os.path.join(BENCH, "jetty_bench.sdf"),      {**jt_fil_common, "GZ_FILAMENT_QUALITY_PRESET": "high"})
    measure_fps("JT_filament_ultra_SSR", "filament", os.path.join(BENCH, "jetty_bench.sdf"),      {**jt_fil_common, "GZ_FILAMENT_QUALITY_PRESET": "ultra"})
    measure_fps("JT_filament_ultra_noSSR","filament",os.path.join(BENCH, "jetty_bench.sdf"),      {**jt_fil_common, "GZ_FILAMENT_QUALITY_PRESET": "ultra", "GZ_FILAMENT_SSR": "0"})
