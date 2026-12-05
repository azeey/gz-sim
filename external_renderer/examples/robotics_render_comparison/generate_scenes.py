#!/usr/bin/env python3
"""Generate 4 multi-asset robotics comparison SDF scenes + scenes.json manifest.
Every scene uses standard Gazebo SDF 1.9 + glTF 2.0 (.glb/.gltf) assets so the
exact same unmodified geometry, poses, lights, camera, and HDRI are rendered in
Ogre2 (main), Filament (filament-gltfio), Bevy 0.19, and Blender 5.0 Cycles.
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
EXT_DIR = ROOT.parent.parent
ASSETS = ROOT / "assets"
SCENES = ROOT / "scenes"
SCENES.mkdir(parents=True, exist_ok=True)
UPGRADED = EXT_DIR / "warehouse_case_study" / "study" / "upgraded_models"
WH_HDR = EXT_DIR / "warehouse_case_study" / "study" / "warehouse_probe.hdr"

PI_2 = "1.5707963"


def gltf_model_xml(name, uri, pose, scale=(1, 1, 1), y_up=True, vis_pose=None):
    if vis_pose is None:
        vp = f"0 0 0 {PI_2} 0 0" if y_up else "0 0 0 0 0 0"
    else:
        vp = vis_pose
    sx, sy, sz = scale
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
        <visual name="visual">
          <pose>{vp}</pose>
          <geometry>
            <mesh>
              <uri>{uri}</uri>
              <scale>{sx} {sy} {sz}</scale>
            </mesh>
          </geometry>
        </visual>
      </link>
    </model>"""


def include_xml(name, uri, pose="0 0 0 0 0 0"):
    return f"""    <include>
      <static>true</static>
      <name>{name}</name>
      <uri>{uri}</uri>
      <pose>{pose}</pose>
    </include>"""


def camera_sensor_xml(pose, hfov, save_dir):
    return f"""    <model name="eval_camera">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <topic>/eval_camera</topic>
          <always_on>1</always_on>
          <update_rate>30</update_rate>
          <camera>
            <horizontal_fov>{hfov}</horizontal_fov>
            <image>
              <width>1280</width>
              <height>720</height>
              <anti_aliasing>4</anti_aliasing>
            </image>
            <clip><near>0.05</near><far>200</far></clip>
            <save enabled="true"><path>{save_dir}</path></save>
          </camera>
        </sensor>
      </link>
    </model>"""


def wrap_world(world_name, ambient, bg, has_sky, lights_xml, models_xml, cam_pose, hfov):
    sky_tag = "\n      <sky></sky>" if has_sky else ""
    tmp_dir = f"/tmp/gz_cmp_frames_{world_name}"
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="{world_name}">
    <physics name="fast" type="ignored">
      <max_step_size>0.01</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>

    <scene>
      <ambient>{ambient}</ambient>
      <background>{bg}</background>
      <grid>false</grid>{sky_tag}
    </scene>

{lights_xml}

{models_xml}

{camera_sensor_xml(cam_pose, hfov, tmp_dir)}
  </world>
</sdf>
"""


def ph(name):
    return str(ASSETS / "polyhaven" / name / f"{name}.gltf")


def spot_xml(name, pose, intensity, inner, outer, rng=36, color="0.98 0.99 1.0 1", direction="0 0 -1", shadows=True):
    cs = "true" if shadows else "false"
    return f"""    <light type="spot" name="{name}">
      <pose>{pose}</pose>
      <diffuse>{color}</diffuse>
      <specular>{color}</specular>
      <intensity>{intensity}</intensity>
      <attenuation><range>{rng}</range><constant>0.0</constant><linear>0.0</linear><quadratic>1.0</quadratic></attenuation>
      <direction>{direction}</direction>
      <spot><inner_angle>{inner}</inner_angle><outer_angle>{outer}</outer_angle><falloff>1.0</falloff></spot>
      <cast_shadows>{cs}</cast_shadows>
      <visualize>false</visualize>
    </light>"""


def dir_xml(name, direction, intensity, color="1.0 0.97 0.92 1", shadows=True):
    cs = "true" if shadows else "false"
    return f"""    <light type="directional" name="{name}">
      <pose>0 0 10 0 0 0</pose>
      <diffuse>{color}</diffuse>
      <specular>{color}</specular>
      <intensity>{intensity}</intensity>
      <direction>{direction}</direction>
      <cast_shadows>{cs}</cast_shadows>
      <visualize>false</visualize>
    </light>"""


# =============================================================================
# Scene 1: Warehouse & Intralogistics (multi-asset)
# =============================================================================
s1_lights = "\n".join([
    spot_xml("hall_w0", "-3.4 -4.5 5.76 0 0 0", 38.0, 2.10, 2.80, 42),
    spot_xml("hall_e0", "3.4 -4.5 5.76 0 0 0",  38.0, 2.10, 2.80, 42),
    spot_xml("hall_w1", "-3.4 4.0 5.76 0 0 0",  38.0, 2.10, 2.80, 42),
    spot_xml("hall_e1", "3.4 4.0 5.76 0 0 0",   38.0, 2.10, 2.80, 42),
    spot_xml("hall_w2", "-3.4 12.2 5.76 0 0 0", 36.0, 2.05, 2.75, 42),
    spot_xml("hall_e2", "3.4 12.2 5.76 0 0 0",  36.0, 2.05, 2.75, 42),
    spot_xml("zone_workcell", "-1.92 -0.8 5.75 0 0 0", 30.0, 1.35, 2.25, 34),
    spot_xml("zone_forklift", "3.6 -1.8 5.75 0 0 0",   30.0, 1.35, 2.25, 34),
    spot_xml("zone_racks_sw", "-6.73 -2.0 5.75 0 0 0", 28.0, 1.35, 2.20, 34),
    spot_xml("zone_pushcart", "-5.8 13.6 5.75 0 0 0",  26.0, 1.35, 2.20, 34),
])
s1_models = "\n".join([
    include_xml("warehouse", "model://warehouse"),
    include_xml("warehouse_table", "model://thor_table", "-1.0 -1.5 1.19 0 0 1.5708"),
    include_xml("ur10_robot", "model://ur10", "-1.0 -2.14 1.19 0 0 1.5708"),
    include_xml("blue_cube_0", "model://blue_block", "-0.80 -1.30 1.2135 0 0 0.2"),
    include_xml("red_cube_1",  "model://red_block",  "-1.20 -1.30 1.2135 0 0 -0.4"),
    include_xml("red_cube_2",  "model://red_block",  "-0.80 -1.70 1.2135 0 0 0.6"),
    include_xml("blue_cube_3", "model://blue_block", "-1.20 -1.70 1.2135 0 0 0.1"),
    include_xml("blue_cube_4", "model://blue_block", "-1.00 -1.50 1.2135 0 0 0.8"),
    include_xml("red_cube_5",  "model://red_block",  "-0.90 -1.50 1.2135 0 0 -0.2"),
    include_xml("red_cube_6",  "model://red_block",  "-1.10 -1.50 1.2135 0 0 0.3"),
    include_xml("dingo_robot", "model://dingo_d", "-3.3 -2.5 0.05 0 0 0.35"),
    include_xml("obstacle_box_0", "model://cardboard_box", "-2.4 -0.35 0.0 0 0 0.32"),
    include_xml("obstacle_box_1", "model://cardboard_box", "0.45 -0.85 0.0 0 0 -0.48"),
])
s1_cam = "7.4 -9.2 4.55 0.0 0.21 2.22"
s1_hfov = 1.24

# =============================================================================
# Scene 2: Tabletop Kitchen Manipulation (12 distinct assets)
# =============================================================================
s2_lights = "\n".join([
    dir_xml("window_sun", "-0.55 0.45 -0.70", 1.8, "1.0 0.96 0.90 1", True),
    spot_xml("kitchen_overhead", "0.1 0.3 3.2 0 0 0", 18.0, 1.1, 2.0, 16, "1.0 0.97 0.93 1"),
])
s2_models = "\n".join([
    gltf_model_xml("kitchen_room", str(ASSETS / "rooms/kitchen_room.glb"), "0 0 0 0 0 0"),
    # WoodenTable_03 local Y is height (0.83m), X is width (1.33m), Z is depth (0.56m)
    gltf_model_xml("kitchen_table", ph("WoodenTable_03"), "0.0 0.50 0.0 0 0 0", scale=(1.30, 1.0, 1.45)),
    include_xml("ur10_robot", "model://ur10", "-0.54 0.54 0.83 0 0 0.25"),
    gltf_model_xml("commercial_fridge", str(ASSETS / "khronos/CommercialRefrigerator/CommercialRefrigerator.glb"), "1.52 1.92 0.0 0 0 -0.45"),
    gltf_model_xml("dining_chair", ph("dining_chair_02"), "1.32 -0.05 0.0 0 0 -1.35"),
    gltf_model_xml("brass_pot", ph("brass_pot_02"), "0.38 0.68 0.83 0 0 0.4"),
    gltf_model_xml("wooden_plate", ph("carved_wooden_plate"), "0.04 0.30 0.83 0 0 0.2"),
    gltf_model_xml("apple", ph("food_apple_01"), "0.00 0.27 0.855 0 0 0.3"),
    gltf_model_xml("avocado", ph("food_avocado_01"), "0.10 0.32 0.855 0 0 -0.5"),
    gltf_model_xml("bananas", ph("bananas"), "0.42 0.30 0.852 0 0 0.6", scale=(0.55, 0.55, 0.55)),
    gltf_model_xml("cleaner_spray", ph("all_purpose_cleaner"), "-0.12 0.72 0.83 0 0 -0.4"),
    gltf_model_xml("bleach_bottle", ph("bleach_bottle"), "0.08 0.74 0.83 0 0 0.3"),
    gltf_model_xml("ceramic_vase", ph("antique_ceramic_vase_01"), "0.68 0.66 0.83 0 0 0.0"),
])
s2_cam = "1.78 -2.18 1.68 0.0 0.20 2.15"
s2_hfov = 1.02

# =============================================================================
# Scene 3: Outdoor Urban Courtyard Delivery (Sponza + Dingo + street props)
# =============================================================================
s3_lights = "\n".join([
    dir_xml("outdoor_sun", "-0.22 0.10 -0.97", 3.8, "1.0 0.96 0.88 1", True),
])
s3_models = "\n".join([
    gltf_model_xml("sponza_courtyard", str(ASSETS / "khronos/Sponza/Sponza.gltf"), "0 0 0 0 0 0"),
    include_xml("dingo_delivery", "model://dingo_d", "1.1 0.15 0.05 0 0 -0.35"),
    include_xml("parcel_0", "model://cardboard_box", "-0.75 0.95 0.0 0 0 0.42"),
    include_xml("parcel_1", "model://cardboard_box", "-1.65 -1.15 0.0 0 0 -0.28"),
    gltf_model_xml("barrier_left",  ph("concrete_road_barrier"), "-2.6 1.65 0.0 0 0 1.48"),
    gltf_model_xml("barrier_right", ph("concrete_road_barrier"), "-2.6 -1.65 0.0 0 0 1.66"),
    gltf_model_xml("fire_hydrant", ph("fire_hydrant"), "2.3 2.15 0.0 0 0 -1.57"),
    gltf_model_xml("trash_can", ph("metal_trash_can"), "-0.8 2.55 0.0 0 0 0.0"),
    gltf_model_xml("delivery_crate", ph("CheeseBox_01"), "1.65 -1.45 0.0 0 0 0.5", scale=(2.5, 2.5, 2.5)),
])
s3_cam = "6.8 -0.85 1.95 0.0 0.02 2.96"
s3_hfov = 1.08

# =============================================================================
# Scene 4: Industrial Inspection & Workshop (14 distinct assets)
# =============================================================================
s4_lights = "\n".join([
    # Placed at the open bulb mouth of overhead_lamp (hanging_industrial_lamp bottom is at 4.45 - 1.33 = 3.12m)
    spot_xml("shop_lamp_main", "0.0 1.8 3.08 0 0 0", 36.0, 1.35, 2.25, 26, "1.0 0.97 0.92 1"),
    spot_xml("shop_lamp_bench", "-1.6 2.2 4.1 0 0 0", 32.0, 1.25, 2.15, 24, "0.96 0.98 1.0 1"),
])
s4_models = "\n".join([
    gltf_model_xml("workshop_room", str(ASSETS / "rooms/workshop_room.glb"), "0 0 0 0 0 0"),
    # WoodenTable_03 local Y is height (0.83m); scale X/Z only so tabletop stays at Z=0.83m
    gltf_model_xml("workbench", ph("WoodenTable_03"), "-1.15 2.40 0.0 0 0 0", scale=(1.30, 1.0, 1.40)),
    include_xml("ur10_inspector", "model://ur10", "-1.65 2.45 0.83 0 0 0.15"),
    gltf_model_xml("bench_vice", ph("bench_vice_01"), "-0.48 2.04 0.83 0 0 0.0"),
    gltf_model_xml("cordless_drill", ph("Drill_01"), "-0.92 2.22 0.83 0 0 0.65"),
    gltf_model_xml("metal_toolbox", ph("metal_toolbox"), "-0.62 2.58 0.83 0 0 -0.25"),
    gltf_model_xml("ammo_box", ph("ammo_box"), "-1.22 2.15 0.83 0 0 0.35"),
    include_xml("dingo_inspector", "model://dingo_d", "0.52 0.55 0.05 0 0 2.35"),
    gltf_model_xml("storage_cart", ph("industrial_storage_cart"), "1.65 3.35 0.0 0 0 -0.28"),
    gltf_model_xml("barrel_1", ph("Barrel_01"), "-3.35 1.35 0.0 0 0 0.4"),
    gltf_model_xml("barrel_2", ph("Barrel_02"), "-3.55 2.12 0.0 0 0 -0.8"),
    gltf_model_xml("barrel_3", ph("barrel_03"), "-2.72 2.22 0.0 0 0 1.2"),
    gltf_model_xml("tool_chest", ph("metal_tool_chest"), "-3.50 3.35 0.0 0 0 0.3"),
    gltf_model_xml("wall_shelf", ph("Shelf_01"), "-0.1 4.72 0.0 0 0 0.0"),
    gltf_model_xml("hand_truck", ph("hand_truck"), "-2.85 0.45 0.0 0 0 0.95"),
    gltf_model_xml("fire_extinguisher", ph("korean_fire_extinguisher_01"), "-4.35 0.70 0.0 0 0 1.57"),
    gltf_model_xml("overhead_lamp", ph("hanging_industrial_lamp"), "0.0 1.8 4.45 0 0 0"),
])
s4_cam = "3.55 -2.45 2.05 0.0 0.18 2.32"
s4_hfov = 1.06

scenes = [
    {
        "id": "01_warehouse_intralogistics",
        "title": "Warehouse & Intralogistics",
        "subtitle": "Multi-asset hall + UR10 + Dingo + ThorLabs table + forklifts + boxes",
        "sdf": str(SCENES / "01_warehouse_intralogistics.sdf"),
        "hdr": str(WH_HDR),
        "has_sky": False,
        "filament_ibl_intensity": 0.18,
        "filament_exposure": 1.02,
        "blender_hdr_strength": 0.45,
        "camera_pose": s1_cam,
        "hfov": s1_hfov,
        "xml": wrap_world("warehouse_intralogistics", "0.03 0.035 0.04 1", "0.02 0.02 0.025 1", False, s1_lights, s1_models, s1_cam, s1_hfov),
    },
    {
        "id": "02_tabletop_kitchen_manipulation",
        "title": "Tabletop Kitchen Manipulation",
        "subtitle": "UR10 + wood counter + glass refrigerator + cookware, bottles & fruit",
        "sdf": str(SCENES / "02_tabletop_kitchen_manipulation.sdf"),
        "hdr": str(ASSETS / "hdris/brown_photostudio_02_2k.hdr"),
        "has_sky": True,
        "filament_ibl_intensity": 0.90,
        "filament_exposure": 1.00,
        "blender_hdr_strength": 1.0,
        "camera_pose": s2_cam,
        "hfov": s2_hfov,
        "xml": wrap_world("tabletop_kitchen_manipulation", "0.25 0.24 0.23 1", "0.18 0.17 0.16 1", True, s2_lights, s2_models, s2_cam, s2_hfov),
    },
    {
        "id": "03_outdoor_urban_delivery",
        "title": "Outdoor Urban Delivery",
        "subtitle": "Sunlit Sponza courtyard + Dingo AMR + concrete barriers, hydrant & parcels",
        "sdf": str(SCENES / "03_outdoor_urban_delivery.sdf"),
        "hdr": str(ASSETS / "hdris/autumn_field_puresky_2k.hdr"),
        "has_sky": True,
        "filament_ibl_intensity": 0.11,
        "filament_exposure": 1.15,
        "blender_hdr_strength": 2.2,
        "camera_pose": s3_cam,
        "hfov": s3_hfov,
        "xml": wrap_world("outdoor_urban_delivery", "0.35 0.38 0.44 1", "0.52 0.68 0.88 1", True, s3_lights, s3_models, s3_cam, s3_hfov),
    },
    {
        "id": "04_industrial_workshop_inspection",
        "title": "Industrial Inspection & Workshop",
        "subtitle": "Dingo + UR10 workbench + steel drums, tool chest, vice, drill & brick bay",
        "sdf": str(SCENES / "04_industrial_workshop_inspection.sdf"),
        "hdr": str(ASSETS / "hdris/aircraft_workshop_01_2k.hdr"),
        "has_sky": True,
        "filament_ibl_intensity": 0.75,
        "filament_exposure": 1.00,
        "blender_hdr_strength": 0.9,
        "camera_pose": s4_cam,
        "hfov": s4_hfov,
        "xml": wrap_world("industrial_workshop_inspection", "0.18 0.19 0.20 1", "0.12 0.13 0.14 1", True, s4_lights, s4_models, s4_cam, s4_hfov),
    },
]

# Angular diameter given to SDF directional lights (SDF has no field for it). Shared by
# the Cycles reference and Bevy so that sun shadows are equally soft in both.
SUN_ANGLE_DEG = 1.8

# Bevy is driven with the same physical quantities as Cycles in every scene, so nothing
# here is tuned per scene:
#   * Exposure::BLENDER (EV100 = 9.7) is Blender's default exposure,
#   * at that exposure 1000 cd/m^2 of environment radiance matches a Cycles world strength of 1,
#   * the display transform is Blender's own AgX, baked into a lookup table by
#     tonemap/make_blender_agx_lut.py (Bevy's built-in AgX is an older, paler formulation),
#   * bloom is off, as the Cycles renders have no glare, and
#   * the sun disc is sampled for its penumbra, like a path tracer does.
BEVY_EXPOSURE_EV = 9.7
BEVY_NITS_PER_WORLD_STRENGTH = 1000.0
BEVY_TONEMAP_LUT = ROOT / "tonemap" / "blender_agx_for_bevy.cube"
BEVY_SUN_SHADOW_SAMPLES = 5
for sc in scenes:
    sc["sun_angle_deg"] = SUN_ANGLE_DEG
    sc["bevy_exposure_ev"] = BEVY_EXPOSURE_EV
    sc["bevy_env_intensity"] = BEVY_NITS_PER_WORLD_STRENGTH * sc["blender_hdr_strength"]
    sc["bevy_gi"] = "on"
    sc["bevy_bloom"] = "off"
    sc["bevy_tonemap_lut"] = str(BEVY_TONEMAP_LUT)
    sc["bevy_sun_shadow_samples"] = BEVY_SUN_SHADOW_SAMPLES

manifest = []
for sc in scenes:
    Path(sc["sdf"]).write_text(sc["xml"], encoding="utf-8")
    manifest.append({k: v for k, v in sc.items() if k != "xml"})
    print(f"Wrote {sc['sdf']}")

(SCENES / "scenes.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
print(f"Wrote {SCENES / 'scenes.json'} ({len(manifest)} scenes)")
