"""Generate the Gazebo (SDF) retail-store world from retail_scene.yaml.

Run standalone to inspect the result:
    ros2 run ur5e_retail_gazebo generate_world /tmp/retail.sdf
"""
import sys
from typing import List

from .scene import Box, Item, Scene, load_scene


def _f(values) -> str:
    return ' '.join(f'{v:.4f}' for v in values)


def _material(rgba) -> str:
    return (f'<material><ambient>{_f(rgba)}</ambient><diffuse>{_f(rgba)}</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular></material>')


def _static_model(name: str, boxes: List[Box]) -> str:
    parts = []
    for b in boxes:
        geom = f'<geometry><box><size>{_f(b.size)}</size></box></geometry>'
        parts.append(
            f'      <collision name="{b.name}_col"><pose>{_f(b.xyz)} 0 0 0</pose>{geom}</collision>\n'
            f'      <visual name="{b.name}_vis"><pose>{_f(b.xyz)} 0 0 0</pose>{geom}'
            f'{_material(b.rgba)}</visual>')
    body = '\n'.join(parts)
    return (f'  <model name="{name}">\n    <static>true</static>\n'
            f'    <link name="link">\n{body}\n    </link>\n  </model>\n')


def _item_model(it: Item) -> str:
    m = it.mass
    if it.shape == 'box':
        sx, sy, sz = it.dims
        geom = f'<geometry><box><size>{_f(it.dims)}</size></box></geometry>'
        ixx, iyy, izz = m / 12 * (sy**2 + sz**2), m / 12 * (sx**2 + sz**2), m / 12 * (sx**2 + sy**2)
    else:
        r, length = it.dims
        geom = (f'<geometry><cylinder><radius>{r:.4f}</radius>'
                f'<length>{length:.4f}</length></cylinder></geometry>')
        ixx = iyy = m / 12 * (3 * r**2 + length**2)
        izz = m * r**2 / 2
    friction = ('<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction>'
                '<contact><ode><kp>1e5</kp><kd>10</kd></ode></contact></surface>')
    return (
        f'  <model name="{it.name}">\n'
        f'    <pose>{_f(it.xyz)} 0 0 0</pose>\n'
        f'    <link name="link">\n'
        f'      <inertial><mass>{m:.4f}</mass><inertia><ixx>{ixx:.6f}</ixx><iyy>{iyy:.6f}</iyy>'
        f'<izz>{izz:.6f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>\n'
        f'      <collision name="col">{geom}{friction}</collision>\n'
        f'      <visual name="vis">{geom}{_material(it.rgba)}</visual>\n'
        f'    </link>\n  </model>\n')


WORLD_HEADER = """<?xml version="1.0"?>
<!-- AUTO-GENERATED from retail_scene.yaml by ur5e_retail_gazebo/world_generator.py.
     Edit the YAML, not this file. -->
<sdf version="1.9">
<world name="retail_store">
  <physics name="1ms" type="ignored">
    <max_step_size>0.001</max_step_size>
    <real_time_factor>1.0</real_time_factor>
  </physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
    <render_engine>ogre2</render_engine>
  </plugin>
  <gravity>0 0 -9.8</gravity>
  <scene>
    <ambient>0.55 0.55 0.55 1</ambient>
    <background>0.78 0.84 0.90 1</background>
    <shadows>true</shadows>
  </scene>
  <light type="directional" name="sun">
    <cast_shadows>true</cast_shadows>
    <pose>0 0 10 0 0 0</pose>
    <diffuse>0.85 0.85 0.85 1</diffuse>
    <specular>0.2 0.2 0.2 1</specular>
    <direction>-0.4 0.2 -0.9</direction>
  </light>
  <light type="point" name="store_light">
    <cast_shadows>false</cast_shadows>
    <pose>0.2 0 2.2 0 0 0</pose>
    <diffuse>0.5 0.5 0.5 1</diffuse>
    <specular>0.1 0.1 0.1 1</specular>
    <attenuation><range>6</range><constant>0.6</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation>
  </light>
  <model name="ground_plane">
    <static>true</static>
    <link name="link">
      <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>
      <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
        <material><ambient>0.7 0.7 0.68 1</ambient><diffuse>0.7 0.7 0.68 1</diffuse><specular>0.05 0.05 0.05 1</specular></material>
      </visual>
    </link>
  </model>
"""


def _camera_model(cam) -> str:
    """Static RGB-D camera. Images are stamped with frame 'camera_optical_frame'."""
    return f"""  <model name="shelf_camera">
    <static>true</static>
    <pose>{_f(cam.xyz)} {_f(cam.rpy)}</pose>
    <link name="link">
      <visual name="body"><geometry><box><size>0.04 0.12 0.04</size></box></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>
      <visual name="lens"><pose>0.021 0 0 0 1.5708 0</pose>
        <geometry><cylinder><radius>0.012</radius><length>0.004</length></cylinder></geometry>
        <material><ambient>0.2 0.3 0.6 1</ambient><diffuse>0.2 0.3 0.6 1</diffuse></material></visual>
      <sensor name="rgbd" type="rgbd_camera">
        <topic>{cam.topic}</topic>
        <gz_frame_id>camera_optical_frame</gz_frame_id>
        <always_on>true</always_on>
        <update_rate>{cam.update_rate}</update_rate>
        <camera>
          <horizontal_fov>{cam.hfov}</horizontal_fov>
          <image><width>{cam.width}</width><height>{cam.height}</height><format>R8G8B8</format></image>
          <clip><near>0.1</near><far>4.0</far></clip>
          <depth_camera><clip><near>0.1</near><far>4.0</far></clip></depth_camera>
        </camera>
      </sensor>
    </link>
  </model>
"""


def generate_world_sdf(scene: Scene) -> str:
    out = [WORLD_HEADER]
    for name, boxes in scene.static_models.items():
        out.append(_static_model(name, boxes))
    if scene.camera is not None:
        out.append(_camera_model(scene.camera))
    for it in scene.items:
        out.append(_item_model(it))
    out.append('</world>\n</sdf>\n')
    return ''.join(out)


def write_world(path: str, scene_file: str = None) -> str:
    sdf = generate_world_sdf(load_scene(scene_file))
    with open(path, 'w') as f:
        f.write(sdf)
    return path


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/ur5e_retail_world.sdf'
    scene_file = sys.argv[2] if len(sys.argv) > 2 else None
    print('wrote', write_world(out, scene_file))


if __name__ == '__main__':
    main()
