#!/usr/bin/env python3
import math
import os

STUDY = "/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/study"

# =============================================================================
# 1. PHYSICAL INVERSE-SQUARE (STOCK FILAMENT) WAREHOUSE LIGHTING RIG
#    Stock Filament uses true physical 1/d^2 attenuation (candela = pi*intensity)
#    with smooth range windowing and smooth quadratic spot-cone falloff.
#    - 16 hooded high-bay fixture spotlights at exact fixture coordinates
#      (X in [-6.73, -1.92, 3.12, 7.65], Y in [-7.45, 0.15, 7.45, 16.34], Z=5.79):
#      perimeter fixtures (1.4 m from north/east walls) use tighter downward
#      hoods (inner=0.85, outer=1.38 rad) to cast grounded floor pools & shadows
#      without wall-proximity 1/d^2 scalloping; interior fixtures use 1.35/2.25.
#    - 6 broad unshadowed overhead room fills along the hall interior (Z=5.82 m,
#      inner=2.76, outer=3.12 rad) replicate NVIDIA Isaac Sim's 15 m x 25 m
#      overhead RectLight: washing the white brick & golden yellow walls smoothly
#      across the hall while cutting off cleanly right at fixture height (Z~5.5 m)
#      to produce Isaac Sim's dark burnt-orange upper wall band & dark charcoal
#      ceiling trusses!
# =============================================================================
xs = [-6.73, -1.92, 3.12, 7.65]
ys = [-7.45,  0.15, 7.45, 16.34]

lights_xml = []
for iy, y in enumerate(ys):
    for ix, x in enumerate(xs):
        perimeter = (iy == 3 or ix == 3)
        inten = 19.0 if perimeter else 22.0
        inner = 0.85 if perimeter else 1.35
        outer = 1.38 if perimeter else 2.25
        lights_xml.append(f"""    <light type="spot" name="lamp_{ix}_{iy}">
      <pose>{x:.2f} {y:.2f} 5.79 0 0 0</pose>
      <diffuse>0.98 0.99 1.00 1</diffuse>
      <specular>0.98 0.99 1.00 1</specular>
      <intensity>{inten:.2f}</intensity>
      <attenuation>
        <range>40</range>
        <constant>0.0</constant>
        <linear>0.0</linear>
        <quadratic>1.0</quadratic>
      </attenuation>
      <direction>0 0 -1</direction>
      <spot>
        <inner_angle>{inner:.2f}</inner_angle>
        <outer_angle>{outer:.2f}</outer_angle>
        <falloff>1.0</falloff>
      </spot>
      <cast_shadows>true</cast_shadows>
      <visualize>false</visualize>
    </light>""")

# 6 broad SHADOW-CASTING overhead fills replicating Isaac Sim's 15m x 25m RectLight
# at Z = 5.82 m: outer_angle=2.98 rad (85.4 deg half-angle) keeps ~7x sharper shadow
# texel density than 3.12 rad while still washing the golden-yellow & white-brick
# walls smoothly right up to fixture height with zero scallops!
for fy_i, fy in enumerate([-4.5, 4.0, 12.2]):
    for fx_i, fx in enumerate([-3.4, 3.4]):
        lights_xml.append(f"""    <light type="spot" name="rect_fill_{fx_i}_{fy_i}">
      <pose>{fx:.2f} {fy:.2f} 5.82 0 0 0</pose>
      <diffuse>0.99 0.98 0.96 1</diffuse>
      <specular>0.99 0.98 0.96 1</specular>
      <intensity>33.00</intensity>
      <attenuation>
        <range>45</range>
        <constant>0.0</constant>
        <linear>0.0</linear>
        <quadratic>1.0</quadratic>
      </attenuation>
      <direction>0 0 -1</direction>
      <spot>
        <inner_angle>2.62</inner_angle>
        <outer_angle>2.98</outer_angle>
        <falloff>1.0</falloff>
      </spot>
      <cast_shadows>true</cast_shadows>
      <visualize>false</visualize>
    </light>""")

lights_block = "\n".join(lights_xml)

entities_block = """    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        </collision>
      </link>
    </model>

    <include>
      <static>true</static>
      <name>warehouse</name>
      <uri>model://warehouse</uri>
    </include>

    <include>
      <static>true</static>
      <name>warehouse_table</name>
      <uri>model://thor_table</uri>
      <pose>-1.0 -1.5 1.19 0 0 1.5708</pose>
    </include>

    <include>
      <static>true</static>
      <name>ur10_robot</name>
      <uri>model://ur10</uri>
      <pose>-1.0 -2.14 1.19 0 0 1.5708</pose>
    </include>

    <include><static>true</static><name>blue_cube_0</name><uri>model://blue_block</uri><pose>-0.80 -1.30 1.2135 0 0 0.2</pose></include>
    <include><static>true</static><name>red_cube_1</name><uri>model://red_block</uri><pose>-1.20 -1.30 1.2135 0 0 -0.4</pose></include>
    <include><static>true</static><name>red_cube_2</name><uri>model://red_block</uri><pose>-0.80 -1.70 1.2135 0 0 0.6</pose></include>
    <include><static>true</static><name>blue_cube_3</name><uri>model://blue_block</uri><pose>-1.20 -1.70 1.2135 0 0 0.1</pose></include>
    <include><static>true</static><name>blue_cube_4</name><uri>model://blue_block</uri><pose>-1.00 -1.50 1.2135 0 0 0.8</pose></include>
    <include><static>true</static><name>red_cube_5</name><uri>model://red_block</uri><pose>-0.90 -1.50 1.2135 0 0 -0.2</pose></include>
    <include><static>true</static><name>red_cube_6</name><uri>model://red_block</uri><pose>-1.10 -1.50 1.2135 0 0 0.3</pose></include>

    <include>
      <static>true</static>
      <name>dingo_robot</name>
      <uri>model://dingo_d</uri>
      <pose>-3.3 -2.5 0.05 0 0 0.35</pose>
    </include>

    <include>
      <static>true</static>
      <name>obstacle_box_0</name>
      <uri>model://cardboard_box</uri>
      <pose>-2.4 -0.35 0.0 0 0 0.32</pose>
    </include>

    <include>
      <static>true</static>
      <name>obstacle_box_1</name>
      <uri>model://cardboard_box</uri>
      <pose>0.45 -0.85 0.0 0 0 -0.48</pose>
    </include>"""


def world_wrap(extra_models, ambient="0.05 0.055 0.06"):
    return f"""<?xml version="1.0" ?>
<sdf version="1.11">
  <world name="warehouse">
    <gz:policies>
      <include_gui_default_plugins>true</include_gui_default_plugins>
    </gz:policies>

    <physics name="fast" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1</real_time_factor>
    </physics>

    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>filament</engine>
        <scene>scene</scene>
        <camera_clip><near>0.05</near><far>200</far></camera_clip>
        <horizontal_fov>71</horizontal_fov>
        <camera_pose>7.4 -9.2 4.55 0.0 0.21 2.22</camera_pose>
      </plugin>
    </gui>

    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>filament</render_engine>
    </plugin>

    <scene>
      <ambient>{ambient}</ambient>
      <background>0.80 0.86 0.94</background>
      <grid>false</grid>
    </scene>

{lights_block}

{entities_block}

{extra_models}
  </world>
</sdf>
"""


def make_cam(name, pose, hfov=1.08):
    return f"""    <model name="cam_{name}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <topic>/cam_{name}</topic>
          <camera>
            <horizontal_fov>{hfov}</horizontal_fov>
            <image><width>1280</width><height>720</height><anti_aliasing>4</anti_aliasing></image>
            <clip><near>0.05</near><far>200</far></clip>
            <save enabled="true"><path>{STUDY}/tmp_{name}</path></save>
          </camera>
          <always_on>1</always_on><update_rate>20</update_rate>
        </sensor>
      </link>
    </model>"""


# 4 cameras matching Isaac Sim reference + O3DE ref1/ref2/ref3 directly!
study_cams = "\n\n".join([
    # 1. Matches Isaac Sim reference (media_1795040025305_69e62dae.jpg): 2 full rack bays left, pushcart & white brick back wall, right wall/column & dark ceiling trusses
    make_cam("isaac",     "7.2 -1.2 2.60 0.0 0.04 2.04", hfov=1.24),
    # 2. Matches O3DE ref3.jpg: wide hall overview with both forklifts, ThorTable, UR10, boxes, Dingo, racks, yellow walls & lamps
    make_cam("o3de_wide", "7.4 -9.2 4.55 0.0 0.21 2.22",  hfov=1.24),
    # 3. Matches O3DE ref2.jpg: elevated workstation view showing ThorTable, UR10, cubes, boxes, Dingo, back forklift & broad floor pools
    make_cam("demo",      "1.8 -5.8 4.15 0.0 0.48 2.28",  hfov=1.10),
    # 4. Matches O3DE ref1.jpg: low hero view with foreground forklift right, ThorTable+UR10 left, racks & glowing walls behind
    make_cam("hero",      "4.8 -5.4 1.60 0.0 -0.02 2.30", hfov=1.08),
])

open(os.path.join(STUDY, "warehouse_photoreal.sdf"), "w").write(world_wrap(study_cams))
open(os.path.join(STUDY, "warehouse_photoreal_gui.sdf"), "w").write(world_wrap(""))
print("Wrote warehouse_photoreal.sdf and warehouse_photoreal_gui.sdf")

# 3. 6-face cubemap probe capture world (center of open warehouse hall at (0.5, 2.5, 2.6))
faces = [
    ("px", 0.0, 0.0, 0.0),
    ("nx", 0.0, 0.0, math.pi),
    ("py", 0.0, 0.0, math.pi / 2.0),
    ("ny", 0.0, 0.0, -math.pi / 2.0),
    ("pz", 0.0, -math.pi / 2.0, 0.0),
    ("nz", 0.0, math.pi / 2.0, 0.0),
]
probe_cams = []
for fn, r, p, y in faces:
    probe_cams.append(f"""    <model name="probe_{fn}">
      <static>true</static>
      <pose>0.5 2.5 2.6 {r:.6f} {p:.6f} {y:.6f}</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <topic>/probe_{fn}</topic>
          <camera>
            <horizontal_fov>1.5707963</horizontal_fov>
            <image><width>512</width><height>512</height><anti_aliasing>4</anti_aliasing></image>
            <clip><near>0.1</near><far>100</far></clip>
            <save enabled="true"><path>{STUDY}/tmp_probe/{fn}</path></save>
          </camera>
          <always_on>1</always_on><update_rate>20</update_rate>
        </sensor>
      </link>
    </model>""")

open(os.path.join(STUDY, "warehouse_probe_capture.sdf"), "w").write(
    world_wrap("\n".join(probe_cams), ambient="0.05 0.055 0.06")
)
print("Wrote warehouse_probe_capture.sdf")
