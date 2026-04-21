#!/usr/bin/env python3
import random

def generate():
    sdf_content = """<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="golf_world">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>

    <scene><ambient>0.85 0.85 0.85 1</ambient><background>0.75 0.85 1 1</background><shadows>true</shadows></scene>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 20 0 0 0</pose><diffuse>1 1 1 1</diffuse><specular>0.5 0.5 0.5 1</specular><direction>-0.4 0.2 -1</direction></light>

    <model name="ground_plane"><static>true</static><link name="link">
      <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>
      <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
      <material><ambient>0.1 0.45 0.1 1</ambient><diffuse>0.15 0.65 0.15 1</diffuse></material></visual>
    </link></model>

    <model name="wall_n"><static>true</static><pose>10 0 0.5 0 0 0</pose><link name="link"><collision name="collision"><geometry><box><size>1 20 1</size></box></geometry></collision><visual name="visual"><geometry><box><size>1 20 1</size></box></geometry><material><ambient>0.3 0.3 0.3 1</ambient></material></visual></link></model>
    <model name="wall_s"><static>true</static><pose>-10 0 0.5 0 0 0</pose><link name="link"><collision name="collision"><geometry><box><size>1 20 1</size></box></geometry></collision><visual name="visual"><geometry><box><size>1 20 1</size></box></geometry><material><ambient>0.3 0.3 0.3 1</ambient></material></visual></link></model>
    <model name="wall_e"><static>true</static><pose>0 10 0.5 0 0 1.57</pose><link name="link"><collision name="collision"><geometry><box><size>1 20 1</size></box></geometry></collision><visual name="visual"><geometry><box><size>1 20 1</size></box></geometry><material><ambient>0.3 0.3 0.3 1</ambient></material></visual></link></model>
    <model name="wall_w"><static>true</static><pose>0 -10 0.5 0 0 1.57</pose><link name="link"><collision name="collision"><geometry><box><size>1 20 1</size></box></geometry></collision><visual name="visual"><geometry><box><size>1 20 1</size></box></geometry><material><ambient>0.3 0.3 0.3 1</ambient></material></visual></link></model>
"""

    # Reduced to 10 obstacles to fit the smaller map better
    for i in range(10):
        x, y = get_random_pos()
        sdf_content += f"""
    <model name="obs_{i}"><static>true</static><pose>{x} {y} 0.5 0 0 0</pose><link name="link">
      <collision name="collision"><geometry><box><size>1 1 1</size></box></geometry></collision>
      <visual name="visual"><geometry><box><size>1 1 1</size></box></geometry><material><ambient>0.7 0 0 1</ambient><diffuse>1 0 0 1</diffuse></material></visual>
    </link></model>"""

    for i in range(15):
        x, y = get_random_pos()
        sdf_content += f"""
    <model name="ball_{i}"><pose>{x} {y} 0.08 0 0 0</pose><link name="link">
      <collision name="collision"><geometry><sphere><radius>0.08</radius></sphere></geometry></collision>
      <visual name="visual"><geometry><sphere><radius>0.08</radius></sphere></geometry><material><ambient>1 0.45 0 1</ambient><diffuse>1 0.55 0 1</diffuse></material></visual>
    </link></model>"""

    sdf_content += "\n  </world>\n</sdf>"
    
    with open('../worlds/golf_world.sdf', 'w') as f:
        f.write(sdf_content)
    print("Generated 20x20 golf_world.sdf!")

def get_random_pos():
    while True:
        # Spawn limits moved in to 9 meters
        x = random.uniform(-9, 9)
        y = random.uniform(-9, 9)
        if -2 < x < 2 and -2 < y < 2:
            continue 
        return round(x, 2), round(y, 2)

if __name__ == '__main__':
    generate()
