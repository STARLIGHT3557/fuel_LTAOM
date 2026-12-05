#!/usr/bin/env python3
"""Generate the model, bridge extrinsics and bundled world in a local runtime dir."""
import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import jinja2
import numpy as np
import yaml


def rotation(rpy):
    r, p, y = np.radians(rpy)
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def load_sensor(path):
    sensor = yaml.safe_load(Path(path).read_text())
    for key in ('position', 'rpy_degrees'):
        values = np.asarray(sensor[key], dtype=float)
        if values.shape != (3,) or not np.isfinite(values).all():
            raise ValueError(f'{key} requires three finite values')
    for key in ('update_rate', 'min_range', 'mapping_min_range', 'max_range', 'min_elevation', 'max_elevation'):
        if not math.isfinite(float(sensor[key])):
            raise ValueError(f'{key} must be finite')
    if not (sensor['update_rate'] > 0 and 0 <= sensor['min_range'] < sensor['max_range']):
        raise ValueError('invalid scan rate or range')
    if not sensor['min_range'] <= sensor['mapping_min_range'] < sensor['max_range']:
        raise ValueError('invalid mapping minimum range')
    if not (-math.pi / 2 <= sensor['min_elevation'] < sensor['max_elevation'] <= math.pi / 2):
        raise ValueError('invalid elevation limits')
    for key in ('samples_per_scan', 'point_stride'):
        if type(sensor[key]) is not int or sensor[key] <= 0:
            raise ValueError(f'{key} must be a positive integer')
    if not sensor['frame'] or sensor['frame'].startswith('/') or not sensor['topic'].startswith('/'):
        raise ValueError('use a nonempty relative frame and an absolute cloud topic')
    return sensor


def sensor_config(sensor):
    xyz = list(map(float, sensor['position']))
    rpy = list(map(float, np.radians(sensor['rpy_degrees'])))
    mount = dict(zip(('lidar_x', 'lidar_y', 'lidar_z'), xyz))
    mount.update(zip(('lidar_roll', 'lidar_pitch', 'lidar_yaw'), rpy))
    return dict(mount, cloud_frame=sensor['frame'], cloud_translation=xyz,
                cloud_rotation=rotation(sensor['rpy_degrees']).reshape(-1).tolist(),
                min_range=float(sensor['mapping_min_range']),
                perception_utils=dict(mount, lidar_360=True,
                                      lidar_min_elevation=sensor['min_elevation'],
                                      lidar_max_elevation=sensor['max_elevation']))


def prepare_model(px4_root, sensor, csv):
    gazebo = px4_root / 'Tools/sitl_gazebo'
    template = gazebo / 'models/iris/iris.sdf.jinja'
    environment = jinja2.Environment(loader=jinja2.FileSystemLoader(str(gazebo)))
    model_text = environment.get_template(str(template.relative_to(gazebo))).render(
        mavlink_tcp_port=4560, mavlink_udp_port=14560, serial_enabled=0,
        serial_device='/dev/ttyACM0', serial_baudrate=921600, mavlink_id=1,
        cam_component_id=100, gst_udp_port=5600, video_uri=5600,
        mavlink_cam_udp_port=14530, hil_mode=0, ros_version=1, np=np, rospack=None)
    root = ET.fromstring(model_text)
    model = root.find('model')
    model.set('name', 'iris_mid360')
    link = ET.SubElement(model, 'link', name='mid360_link')
    pose = list(sensor['position']) + list(np.radians(sensor['rpy_degrees']))
    ET.SubElement(link, 'pose').text = ' '.join(map(str, pose))
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'mass').text = '0.001'
    inertia = ET.SubElement(inertial, 'inertia')
    for axis in ('ixx', 'iyy', 'izz'):
        ET.SubElement(inertia, axis).text = '1e-6'
    visual = ET.SubElement(link, 'visual', name='mid360_visual')
    ET.SubElement(ET.SubElement(visual, 'geometry'), 'cylinder')
    cylinder = visual.find('geometry/cylinder')
    ET.SubElement(cylinder, 'radius').text = '0.035'
    ET.SubElement(cylinder, 'length').text = '0.05'
    # No LiDAR collision box: it would occlude its own rays.
    laser = ET.SubElement(link, 'sensor', name='mid360_sensor', type='ray')
    ET.SubElement(laser, 'pose').text = '0 0 0 0 0 0'
    ET.SubElement(laser, 'always_on').text = 'true'
    ET.SubElement(laser, 'update_rate').text = str(sensor['update_rate'])
    ET.SubElement(laser, 'visualize').text = 'false'
    ray = ET.fromstring('''<ray><scan>
      <horizontal><samples>2</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>6.283185307179586</max_angle></horizontal>
      <vertical><samples>2</samples><resolution>1</resolution><min_angle>-0.122173</min_angle><max_angle>0.907571</max_angle></vertical>
      </scan><range><min>0</min><max>40</max><resolution>0.002</resolution></range></ray>''')
    ray.find('range/min').text = str(sensor['min_range'])
    ray.find('range/max').text = str(sensor['max_range'])
    laser.append(ray)
    plugin = ET.SubElement(laser, 'plugin', name='fuel_mid360', filename='libfuel_mid360_gazebo.so')
    # RayPlugin and the custom ODE shape also consume their ray definition here.
    plugin.append(ET.fromstring(ET.tostring(ray)))
    for key, value in dict(csv_file_name=str(csv), ros_topic=sensor['topic'],
                           frameName=sensor['frame'], samples=sensor['samples_per_scan'],
                           downsample=sensor['point_stride'],
                           min_elevation=sensor['min_elevation'],
                           max_elevation=sensor['max_elevation']).items():
        ET.SubElement(plugin, key).text = str(value)
    joint = ET.SubElement(model, 'joint', name='mid360_joint', type='fixed')
    ET.SubElement(joint, 'parent').text = 'base_link'
    ET.SubElement(joint, 'child').text = 'mid360_link'
    return ET.ElementTree(root)


def prepare_world(worlds_dir, scene):
    source = worlds_dir / (scene + '.world')
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    # indoor2 contains one model:/// URI; use Gazebo's model:// scheme.
    for uri in world.iter('uri'):
        if uri.text and uri.text.startswith('model:///'):
            uri.text = 'model://' + uri.text[len('model:///'):]
    # Saved state can override spawn poses; a non-static ceiling falls on the UAV.
    for tag in ('state', 'gui'):
        for element in world.findall(tag):
            world.remove(element)
    for model in world.findall('model'):
        if model.get('name') == 'arrow_red':
            world.remove(model)
        elif model.get('name') == 'ceiling':
            static = model.find('static')
            if static is None:
                static = ET.SubElement(model, 'static')
            static.text = 'true'
    for physics in world.findall('physics'):
        world.remove(physics)
    physics = ET.SubElement(world, 'physics', name='fuel_ode', type='ode')
    ET.SubElement(physics, 'max_step_size').text = '0.004'
    ET.SubElement(physics, 'real_time_update_rate').text = '250'
    ET.SubElement(physics, 'real_time_factor').text = '1'
    return tree


def main():
    package = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--px4-root', required=True, type=Path)
    parser.add_argument('--worlds-dir', type=Path, default=package.parents[1] / 'worlds')
    parser.add_argument('--output-dir', required=True, type=Path)
    parser.add_argument('--sensor-config', type=Path, default=package / 'config/sensor.yaml')
    parser.add_argument('--scene', choices=['indoor2', 'indoor3', 'indoor4'], default='indoor4')
    args = parser.parse_args()
    sensor = load_sensor(args.sensor_config)
    csv = package / 'scan_mode/mid360.csv'
    if not csv.is_file():
        parser.error(f'missing MID360 scan CSV: {csv}')
    # Prepare all inputs before writing any runtime files.
    model = prepare_model(args.px4_root, sensor, csv)
    world = prepare_world(args.worlds_dir, args.scene)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    model.write(args.output_dir / 'iris_mid360.sdf', encoding='unicode', xml_declaration=True)
    world.write(args.output_dir / 'scene.world', encoding='unicode', xml_declaration=True)
    (args.output_dir / 'sensor.yaml').write_text(yaml.safe_dump(sensor_config(sensor), sort_keys=False))
    # Topic/frame are supplied from the same sensor config as the generated model.
    (args.output_dir / 'inputs.yaml').write_text(yaml.safe_dump(
        dict(cloud_topic=sensor['topic'], lidar_frame=sensor['frame'])))
    print(f'Prepared simulation {args.scene}, MID360 pitch={sensor["rpy_degrees"][1]} deg, hits only')


if __name__ == '__main__':
    main()
