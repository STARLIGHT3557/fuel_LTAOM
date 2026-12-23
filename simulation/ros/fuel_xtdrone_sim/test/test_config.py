#!/usr/bin/env python3
"""Verify physical mounting and mapping/FOV extrinsics share one convention."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
WORKSPACE = PACKAGE.parents[2]
SIMULATION = PACKAGE.parents[1]


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


sim = module('simulation', PACKAGE / 'scripts/prepare_simulation.py')
real = module('realflight', WORKSPACE / 'src/fuel_bridge/scripts/prepare_realflight.py')


class SimulationConfigTest(unittest.TestCase):
    def setUp(self):
        self.sensor = sim.load_sensor(PACKAGE / 'config/sensor.yaml')

    def test_mount_matches_real_aircraft_rotation(self):
        config = yaml.safe_load((WORKSPACE / 'src/realflight_modules/faster-lio/faster-lio/config/mid360.yaml').read_text())
        actual = real.derive(config)['perception_utils']
        expected = sim.sensor_config(self.sensor)['perception_utils']
        for key in ('lidar_roll', 'lidar_pitch', 'lidar_yaw'):
            self.assertAlmostEqual(actual[key], expected[key])
        forward = sim.rotation(self.sensor['rpy_degrees']) @ np.array([1, 0, 0])
        self.assertLess(forward[2], 0)  # +X points down, not up.

    def test_raw_lidar_cloud_and_ray_origin_share_extrinsics(self):
        config = sim.sensor_config(self.sensor)
        r = np.array(config['cloud_rotation']).reshape(3, 3)
        t = np.array(config['cloud_translation'])
        fov = config['perception_utils']
        np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-12)
        np.testing.assert_allclose(t, [fov['lidar_x'], fov['lidar_y'], fov['lidar_z']])
        # A forward ground hit must map to the horizontal world ground once.
        point = np.array([4, 0, -1.23])
        local = r.T @ (point - t)
        np.testing.assert_allclose(r @ local + t, point, atol=1e-12)
        self.assertGreater(np.linalg.norm(r @ (r @ local + t) + t - point), 0.5)

    def test_sensor_rejects_invalid_parameters(self):
        for key, bad in [('point_stride', 0), ('max_range', -1), ('rpy_degrees', [0, float('nan'), 0])]:
            config = dict(self.sensor, **{key: bad})
            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / 'sensor.yaml'
                path.write_text(yaml.safe_dump(config))
                with self.assertRaises(ValueError):
                    sim.load_sensor(path)

    def test_model_mount_is_applied_once_and_has_no_mapping_stream(self):
        import os
        px4 = Path(os.environ.get('PX4_ROOT', str(Path.home() / 'PX4-Autopilot')))
        tree = sim.prepare_model(px4, self.sensor, PACKAGE / 'scan_mode/mid360.csv')
        link = tree.getroot().find("model/link[@name='mid360_link']")
        physical_pose = list(map(float, link.findtext('pose').split()))
        self.assertAlmostEqual(physical_pose[4], np.pi / 12)
        self.assertEqual(link.findtext('sensor/pose'), '0 0 0 0 0 0')
        self.assertIsNone(link.find('collision'))
        self.assertIsNone(link.find('sensor/plugin/mapping_topic'))

    def test_world_retains_obstacles_and_fixes_ceiling(self):
        import os
        for scene in ('indoor2', 'indoor3', 'indoor4'):
            with self.subTest(scene=scene):
                original = ET.parse(SIMULATION / 'worlds' / (scene + '.world'))
                tree = sim.prepare_world(SIMULATION / 'worlds', scene)
                world = tree.getroot().find('world')
                self.assertIsNone(world.find('state'))
                self.assertEqual(world.findtext("model[@name='ceiling']/static"), 'true')
                self.assertEqual(len(original.findall('.//collision')), len(tree.findall('.//collision')))
                self.assertEqual(world.find('physics').get('type'), 'ode')

    def test_indoor4_exploration_bounds_stay_within_maze_extent(self):
        launch = ET.parse(PACKAGE / 'launch/simulation.launch').getroot()
        args = {arg.get('name'): arg.get('default') for arg in launch.findall('arg')}
        self.assertIn("'indoor4': -15.0", args['box_min_x'])
        self.assertIn("'indoor4': 14.0", args['box_max_x'])
        self.assertIn("'indoor4': -15.0", args['box_min_y'])
        self.assertIn("'indoor4': 13.0", args['box_max_y'])

    def test_simulation_defaults_to_two_meters_per_second(self):
        launch = ET.parse(PACKAGE / 'launch/simulation.launch').getroot()
        args = {arg.get('name'): arg.get('default') for arg in launch.findall('arg')}
        self.assertEqual(args['max_vel'], '2.0')
        self.assertEqual(args['max_acc'], '1.0')
        run_script = (SIMULATION / 'run.sh').read_text()
        self.assertIn('simulation_max_vel=2.0', run_script)
        self.assertIn('simulation_max_acc=1.0', run_script)

    def test_simulation_uses_full_mid360_horizontal_fov(self):
        launch = ET.parse(PACKAGE / 'launch/simulation.launch').getroot()
        view_arg = launch.find("arg[@name='view_config']")
        self.assertEqual(view_arg.get('default'), '$(find fuel_xtdrone_sim)/config/view_crop.yaml')
        fuel_include = launch.find("include[@file=\"$(find fuel_bridge)/launch/fuel.launch\"]")
        forwarded_args = {arg.get('name'): arg.get('value') for arg in fuel_include.findall('arg')}
        self.assertEqual(forwarded_args['view_config'], '$(arg view_config)')
        config = yaml.safe_load((PACKAGE / 'config/view_crop.yaml').read_text())
        self.assertFalse(config['view_crop']['enabled'])
        self.assertEqual(config['view_crop']['horizontal_fov_deg'], 360.0)

    def test_dense_pcd_accumulator_owns_merged_map_and_uses_raw_cloud(self):
        launch = ET.parse(PACKAGE / 'launch/simulation.launch').getroot()
        args = {arg.get('name'): arg.get('default') for arg in launch.findall('arg')}
        self.assertEqual(args['dense_pcd_enabled'], 'true')
        self.assertEqual(args['clear_miss_threshold'], '5')
        self.assertEqual(args['skip_known_cloud'], 'true')
        self.assertEqual(args['skip_known_cloud_stride'], '1')
        node = launch.find("node[@name='dense_pcd_accumulator']")
        self.assertIsNotNone(node)
        self.assertEqual(node.get('type'), 'dense_pcd_accumulator.py')
        self.assertEqual(node.find("param[@name='cloud_topic']").get('value'),
                         '$(arg cloud_topic)')
        self.assertEqual(node.find("param[@name='odom_topic']").get('value'),
                         '$(arg effective_odom_topic)')
        self.assertEqual(node.find("param[@name='pcd_path']").get('value'),
                         '$(arg map_prior_dir)/map_prior/merged_map.pcd')
        self.assertEqual(node.find("param[@name='occ_map_path']").get('value'),
                         '$(arg map_prior_dir)/map_prior/occ_map.bin')
        self.assertEqual(node.find("param[@name='voxel_leaf']").get('value'),
                         '$(arg dense_pcd_voxel_leaf)')
        self.assertEqual(node.find("param[@name='skip_known_cloud']").get('value'),
                         '$(arg skip_known_cloud)')
        self.assertEqual(args['dense_pcd_voxel_leaf'], '0.1')
        self.assertEqual(args['dense_pcd_compact_max_points'], '10000000')
        fuel_include = launch.find(
            "include[@file=\"$(find fuel_bridge)/launch/fuel.launch\"]")
        forwarded_args = {arg.get('name'): arg.get('value')
                          for arg in fuel_include.findall('arg')}
        self.assertIn("dense_pcd_enabled", forwarded_args['pcd_save_path'])
        self.assertIn("dense_pcd_enabled", forwarded_args['pcd_load_path'])

    def test_simulation_uses_voxel_aligned_obstacle_inflation_override(self):
        launch = ET.parse(PACKAGE / 'launch/simulation.launch').getroot()
        exploration_arg = launch.find("arg[@name='exploration_config']")
        self.assertEqual(exploration_arg.get('default'),
                         '$(find fuel_xtdrone_sim)/config/exploration.yaml')
        fuel_include = launch.find("include[@file=\"$(find fuel_bridge)/launch/fuel.launch\"]")
        forwarded_args = {arg.get('name'): arg.get('value') for arg in fuel_include.findall('arg')}
        self.assertEqual(forwarded_args['exploration_config'], '$(arg exploration_config)')

        fuel_launch = ET.parse(WORKSPACE / 'src/fuel_bridge/launch/fuel.launch').getroot()
        fuel_args = {arg.get('name'): arg.get('default') for arg in fuel_launch.findall('arg')}
        self.assertEqual(fuel_args['battery_enabled'], 'true')
        self.assertIsNotNone(fuel_launch.find(
            ".//rosparam[@ns='exploration_node'][@file='$(arg exploration_config)']"))
        config = yaml.safe_load((PACKAGE / 'config/exploration.yaml').read_text())
        self.assertEqual(config['sdf_map']['resolution'], 0.2)
        self.assertEqual(config['sdf_map']['obstacles_inflation'], 0.6)
        self.assertEqual(config['sdf_map']['max_ray_length'], 10.0)
        self.assertEqual(config['perception_utils']['max_dist'], 10.0)
        self.assertEqual(config['frontier']['min_candidate_clearance'], 0.5)
        exploration = yaml.safe_load(
            (WORKSPACE / 'src/fuel_bridge/config/exploration.yaml').read_text())
        self.assertEqual(exploration['frontier']['min_candidate_clearance'], 0.5)

    def test_map_reuse_is_opt_in_and_wired_through_simulation_launch(self):
        simulation_launch = ET.parse(PACKAGE / 'launch/simulation.launch').getroot()
        sim_args = {arg.get('name'): arg.get('default') for arg in simulation_launch.findall('arg')}
        self.assertEqual(sim_args['max_vel'], '2.0')
        self.assertEqual(sim_args['max_acc'], '1.0')
        self.assertEqual(sim_args['session'], 'fresh')
        self.assertEqual(sim_args['ltaom_session'], '$(arg session)')
        self.assertEqual(sim_args['ltaom_enabled'], 'false')
        self.assertEqual(sim_args['ltaom_localize'], 'false')
        run_script = (SIMULATION / 'run.sh').read_text()
        self.assertIn('simulation_max_vel=2.0', run_script)
        self.assertIn('simulation_max_acc=1.0', run_script)
        self.assertIn('save|load) simulation_ltaom_enabled=true', run_script)
        self.assertIn('fresh) simulation_ltaom_enabled=false', run_script)
        self.assertIn('"$simulation_session" == load', run_script)
        self.assertIn('simulation_fuel_world_frame="$simulation_ltaom_world_frame"', run_script)
        self.assertIn('simulation_odom_topic=/ltaom/odom_aligned', run_script)
        self.assertIn('fuel_world_frame:="$simulation_fuel_world_frame"', run_script)
        self.assertIn('odom_topic:="$simulation_odom_topic"', run_script)
        self.assertEqual(sim_args['fuel_world_frame'], 'map')
        self.assertEqual(sim_args['odom_topic'], '/iris_0/mavros/local_position/odom')
        scene_node = simulation_launch.find(
            "node[@name='fuel_xtdrone_simulation_scene']")
        self.assertIsNotNone(scene_node)
        self.assertEqual(scene_node.find("param[@name='frame_id']").get('value'),
                         '$(arg fuel_world_frame)')
        self.assertEqual(sim_args['map_prior_dir'], '$(arg runtime_dir)/maps')
        fuel_include = simulation_launch.find("include[@file=\"$(find fuel_bridge)/launch/fuel.launch\"]")
        forwarded_args = {arg.get('name'): arg.get('value') for arg in fuel_include.findall('arg')}
        self.assertEqual(forwarded_args['session'], '$(arg session)')
        self.assertEqual(forwarded_args['map_prior_dir'], '$(arg map_prior_dir)')
        self.assertEqual(forwarded_args['map_ground_height'], '-1.0')
        self.assertEqual(forwarded_args['virtual_ceil_height'], '3.5')
        self.assertEqual(forwarded_args['battery_enabled'], 'false')
        ltaom_include = simulation_launch.find(
            "include[@file=\"$(find fuel_bridge)/launch/ltaom_backend.launch\"]")
        ltaom_args = {arg.get('name'): arg.get('value') for arg in ltaom_include.findall('arg')}
        self.assertEqual(ltaom_args['session'], '$(arg ltaom_session)')
        self.assertEqual(ltaom_args['cloud_topic'], '/fuel/cloud_localization')
        self.assertEqual(ltaom_args['stop_after_localization'], 'false')
        self.assertEqual(ltaom_args['freeze_correction_after_localization'], 'false')
        self.assertIn('/laserMapping/odometry', ltaom_args['raw_odom_topic'])
        self.assertIn('/laserMapping/odometry_body', ltaom_args['body_odom_topic'])
        self.assertEqual(ltaom_args['prior_aligned_start'], '$(arg ltaom_localize)')
        self.assertEqual(ltaom_args['output_from_lio'], '$(arg lio_enabled)')
        self.assertEqual(forwarded_args['clear_miss_threshold'],
                         '$(arg clear_miss_threshold)')
        self.assertEqual(forwarded_args['skip_known_cloud'],
                         '$(arg skip_known_cloud)')
        self.assertEqual(forwarded_args['skip_known_cloud_stride'],
                         '$(arg skip_known_cloud_stride)')
        self.assertIn("0.75 if arg('ltaom_localize')", ltaom_args['prior_lc_max_translation'])
        self.assertIn("0.5 if arg('ltaom_localize')", ltaom_args['prior_lc_min_z'])
        self.assertEqual(forwarded_args['require_localization'], '$(arg ltaom_localize)')
        self.assertEqual(forwarded_args['publish_localization_cloud'], '$(arg ltaom_enabled)')

        ltaom_launch = ET.parse(WORKSPACE / 'src/fuel_bridge/launch/ltaom_backend.launch').getroot()
        adapter = ltaom_launch.find("node[@name='ltaom_odom_adapter']")
        freeze = adapter.find("param[@name='freeze_correction_after_localization']")
        self.assertEqual(freeze.get('value'),
                         '$(arg freeze_correction_after_localization)')
        self.assertIsNotNone(
            adapter.find("param[@name='max_inflight_translation']"))
        self.assertIsNotNone(
            adapter.find("param[@name='max_inflight_rotation']"))
        ltaom_args = {arg.get('name'): arg.get('default') for arg in ltaom_launch.findall('arg')}
        self.assertEqual(ltaom_args['freeze_correction_after_localization'], 'false')
        self.assertEqual(ltaom_args['max_inflight_translation'], '0.2')
        self.assertEqual(ltaom_args['max_inflight_rotation'], '0.0872664626')
        self.assertEqual(ltaom_args['prior_aligned_start'], 'false')
        self.assertEqual(ltaom_args['prior_lc_max_translation'], '1.0')
        self.assertEqual(ltaom_args['prior_lc_max_rotation'], '0.34906585')
        self.assertEqual(ltaom_args['prior_lc_min_z'], '-1.0e9')
        self.assertEqual(ltaom_args['output_from_lio'], 'false')
        self.assertEqual(
            adapter.find("param[@name='output_from_lio']").get('value'),
            '$(arg output_from_lio)')
        self.assertEqual(
            adapter.find("param[@name='assume_aligned_start']").get('value'),
            '$(arg prior_aligned_start)')
        self.assertIsNotNone(ltaom_launch.find("param[@name='PriorAlignedStart']"))
        self.assertIsNotNone(ltaom_launch.find("param[@name='PriorLcMaxTranslation']"))
        self.assertIsNotNone(ltaom_launch.find("param[@name='PriorLcMaxRotation']"))
        self.assertIsNotNone(ltaom_launch.find("param[@name='PriorLcMinZ']"))
        self.assertIsNone(ltaom_launch.find("node[@name='ltaom_localization_supervisor']"))

        fuel_launch = ET.parse(WORKSPACE / 'src/fuel_bridge/launch/fuel.launch').getroot()
        fuel_args = {arg.get('name'): arg.get('default') for arg in fuel_launch.findall('arg')}
        self.assertEqual(fuel_args['session'], 'fresh')
        self.assertEqual(fuel_args['map_ground_height'], '-70.0')
        self.assertIsNotNone(fuel_launch.find(
            ".//param[@name='exploration_node/sdf_map/ground_height']"))
        self.assertIn("'load': arg('map_prior_dir') + '/map_prior/occ_map.bin'",
                      fuel_args['map_load_path'])
        self.assertIn("'save': arg('map_prior_dir') + '/map_prior/occ_map.bin'",
                      fuel_args['map_save_path'])
        self.assertIn("'load': arg('map_prior_dir') + '/map_prior/merged_map.pcd'",
                      fuel_args['pcd_load_path'])
        self.assertIsNotNone(fuel_launch.find(".//param[@name='exploration_node/map_ros/pcd_save_path']"))
        self.assertEqual(fuel_args['clear_miss_threshold'], '1')
        self.assertEqual(fuel_args['skip_known_cloud'], 'false')
        self.assertEqual(fuel_args['skip_known_cloud_stride'], '1')
        self.assertIsNotNone(fuel_launch.find(
            ".//param[@name='exploration_node/sdf_map/clear_miss_threshold']"))
        self.assertIsNotNone(fuel_launch.find(
            ".//param[@name='exploration_node/map_ros/skip_known_cloud']"))
        self.assertIsNotNone(fuel_launch.find(
            ".//param[@name='exploration_node/map_ros/skip_known_cloud_stride']"))
        self.assertIsNotNone(fuel_launch.find(".//param[@name='multisession/map_save_topic']"))
        self.assertIsNotNone(fuel_launch.find(".//param[@name='session']"))

    def test_ltaom_loop_overlap_threshold_is_conservative(self):
        config = yaml.safe_load(
            (WORKSPACE / 'src/loop_optimization/launch/loopopt_config_avia.yaml').read_text())
        self.assertEqual(config['OverlapScoreThr'], 0.3)

    def test_offline_pcd_viewer_publishes_to_preconfigured_rviz_topic(self):
        launch = ET.parse(PACKAGE / 'launch/pcd_viewer.launch').getroot()
        self.assertEqual(launch.find("param[@name='use_sim_time']").get('value'), 'false')
        publisher = launch.find("node[@name='saved_pcd_publisher']")
        self.assertEqual(publisher.get('pkg'), 'pcl_ros')
        self.assertEqual(publisher.get('type'), 'pcd_to_pointcloud')
        self.assertEqual(publisher.find("param[@name='frame_id']").get('value'), 'map')
        self.assertEqual(publisher.find("remap[@from='cloud_pcd']").get('to'),
                         '/saved_map/points')

        config = (PACKAGE / 'config/pcd_view.rviz').read_text()
        self.assertIn('Fixed Frame: map', config)
        self.assertIn('Topic: /saved_map/points', config)

    def test_simulation_rviz_matches_reference_layout(self):
        config = (WORKSPACE / 'src/fuel_bridge/config/fuel.rviz').read_text()
        self.assertIn('Fixed Frame: world', config)
        self.assertIn('Topic: /sdf_map/occupancy_all', config)
        self.assertIn('Topic: /fuel/cloud_hits_world', config)


if __name__ == '__main__':
    unittest.main()
