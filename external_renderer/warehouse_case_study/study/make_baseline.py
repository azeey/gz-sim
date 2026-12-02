#!/usr/bin/env python3
import os

STUDY = "/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/study"
ORIG_WORLD = "/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/gazebo_simple_warehouse/worlds/warehouse.sdf"
os.makedirs(STUDY, exist_ok=True)

src = open(ORIG_WORLD).read()

# Add the exact demo entities spawned by warehouse_simulation_script.py
# (table at -1.0, -1.5, 1.19 yaw pi/2; ur10 at -1.0, -2.14, 1.19 yaw pi/2;
#  7 red/blue cubes on the table; dingo_d approaching; 2 cardboard boxes)
demo_entities = """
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
    </include>

    <!-- Exact GUI camera pose from warehouse.sdf -->
    <model name="cam_demo">
      <static>true</static>
      <pose>1.8 -6.2 4.26 0.0 0.57 2.0745</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <topic>/cam_demo</topic>
          <camera>
            <horizontal_fov>1.0472</horizontal_fov>
            <image><width>1280</width><height>720</height><anti_aliasing>4</anti_aliasing></image>
            <clip><near>0.05</near><far>200</far></clip>
            <save enabled="true"><path>/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/study/tmp_demo</path></save>
          </camera>
          <always_on>1</always_on>
          <update_rate>20</update_rate>
        </sensor>
      </link>
    </model>

    <!-- Eye-level hero shot showing ThorTable, UR10, blocks, Dingo, Forklift, racks & ceiling lamps -->
    <model name="cam_hero">
      <static>true</static>
      <pose>1.35 -4.45 1.80 0.0 0.08 2.28</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <topic>/cam_hero</topic>
          <camera>
            <horizontal_fov>1.0472</horizontal_fov>
            <image><width>1280</width><height>720</height><anti_aliasing>4</anti_aliasing></image>
            <clip><near>0.05</near><far>200</far></clip>
            <save enabled="true"><path>/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/study/tmp_hero</path></save>
          </camera>
          <always_on>1</always_on>
          <update_rate>20</update_rate>
        </sensor>
      </link>
    </model>

    <model name="cam_forklift">
      <static>true</static>
      <pose>-3.6 -6.8 1.90 0.0 0.05 0.78</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <topic>/cam_forklift</topic>
          <camera>
            <horizontal_fov>1.0472</horizontal_fov>
            <image><width>1280</width><height>720</height><anti_aliasing>4</anti_aliasing></image>
            <clip><near>0.05</near><far>200</far></clip>
            <save enabled="true"><path>/Users/addisuzt/ws/rotary/scratch/warehouse_case_study/study/tmp_forklift</path></save>
          </camera>
          <always_on>1</always_on>
          <update_rate>20</update_rate>
        </sensor>
      </link>
    </model>
  </world>"""

open(os.path.join(STUDY, "warehouse_baseline.sdf"), "w").write(src.replace("</world>", demo_entities))
print("Wrote warehouse_baseline.sdf")
