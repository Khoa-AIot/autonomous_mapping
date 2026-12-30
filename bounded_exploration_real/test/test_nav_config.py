import unittest
from pathlib import Path

from bounded_exploration_real.nav_config import (
    FILTER_INFO_TOPIC, GOAL_XY_TOLERANCE, GOAL_YAW_TOLERANCE, MAPPING_MAX_ANGULAR_SPEED,
    MAPPING_MAX_LINEAR_SPEED,
    adapt_nav2_config, circumradius, load_footprint)

_EXTERNAL_YUMI_CONFIG = Path(__file__).resolve().parents[3] / 'yumi_robot_pkg' / 'config'
YUMI_CONFIG = (_EXTERNAL_YUMI_CONFIG if _EXTERNAL_YUMI_CONFIG.is_dir()
               else Path(__file__).resolve().parents[2] / 'yumi_exploration_sim' / 'config')


class YumiNavConfigTest(unittest.TestCase):
    def setUp(self):
        self.footprint = load_footprint(YUMI_CONFIG / 'yumi_geometry.yaml')

    def test_footprint_is_yumi_body(self):
        xs = [x for x, _ in self.footprint]
        ys = [y for _, y in self.footprint]
        self.assertAlmostEqual(max(xs) - min(xs), 1.03)
        self.assertAlmostEqual(max(ys) - min(ys), 0.60)
        self.assertAlmostEqual(circumradius(self.footprint), 0.5961, places=3)

    def test_rpp_config_routes_live_mask_and_velocity_through_monitor(self):
        config = adapt_nav2_config(YUMI_CONFIG / 'nav2_gostraight.yaml', self.footprint)
        for name in ('local_costmap', 'global_costmap'):
            params = config[name][name]['ros__parameters']
            self.assertEqual(params['filters'], ['keepout_filter'])
            self.assertEqual(params['keepout_filter']['filter_info_topic'], FILTER_INFO_TOPIC)
            self.assertEqual(params['obstacle_layer']['scan']['topic'], '/merged')
            self.assertIn('0.515, 0.300', params['footprint'])
            self.assertAlmostEqual(params['inflation_layer']['inflation_radius'], 0.61)
        follow = config['controller_server']['ros__parameters']['FollowPath']
        self.assertIn('RegulatedPurePursuit', follow['plugin'])
        self.assertEqual(follow['desired_linear_vel'], MAPPING_MAX_LINEAR_SPEED)
        self.assertNotIn('vx_max', follow)
        self.assertNotIn('critics', follow)
        self.assertFalse(follow['allow_reversing'])
        self.assertEqual(config['velocity_smoother']['ros__parameters']['max_velocity'],
                         [MAPPING_MAX_LINEAR_SPEED, 0., MAPPING_MAX_ANGULAR_SPEED])
        self.assertEqual(follow['rotate_to_heading_angular_vel'], MAPPING_MAX_ANGULAR_SPEED)
        # Only the BackUp recovery may reverse, slowly; RPP never does.
        self.assertEqual(config['velocity_smoother']['ros__parameters']['min_velocity'][0], -0.10)
        self.assertEqual(follow['rotate_to_heading_min_angle'], 0.6)
        self.assertEqual(config['controller_server']['ros__parameters']['controller_frequency'], 10.0)
        self.assertFalse(follow['allow_reversing'])
        self.assertTrue(follow['use_rotate_to_heading'])
        rev = adapt_nav2_config(YUMI_CONFIG / 'nav2_gostraight.yaml', self.footprint,
                                allow_reversing=True)
        rev_follow = rev['controller_server']['ros__parameters']['FollowPath']
        self.assertTrue(rev_follow['allow_reversing'])
        self.assertFalse(rev_follow['use_rotate_to_heading'])   # RPP rejects both true
        self.assertNotIn('default_nav_to_pose_bt_xml', config['bt_navigator']['ros__parameters'])
        bt_cfg = adapt_nav2_config(YUMI_CONFIG / 'nav2_gostraight.yaml', self.footprint,
                                   recovery_bt_xml='/x/backup_first.xml')
        self.assertEqual(bt_cfg['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'],
                         '/x/backup_first.xml')
        xml = (Path(__file__).resolve().parents[1] / 'behavior_trees' /
               'navigate_to_pose_backup_first.xml').read_text()
        self.assertLess(xml.index('<BackUp'), xml.index('<Spin'))
        for name in ('local_costmap', 'global_costmap'):
            layer = config[name][name]['ros__parameters']['inflation_layer']
            self.assertEqual(layer['cost_scaling_factor'], 1.0)
        self.assertEqual(follow['inflation_cost_scaling_factor'], 1.0)
        redirected = adapt_nav2_config(YUMI_CONFIG / 'nav2_gostraight.yaml', self.footprint,
                                       static_map_topic='/map_nav')
        self.assertEqual(redirected['global_costmap']['global_costmap']['ros__parameters']
                         ['static_layer']['map_topic'], '/map_nav')
        self.assertNotIn('map_topic', config['global_costmap']['global_costmap']['ros__parameters']
                         .get('static_layer', {}))
        monitor = config['collision_monitor']['ros__parameters']
        self.assertEqual(monitor['cmd_vel_in_topic'], '/cmd_vel_smoothed')
        self.assertEqual(monitor['cmd_vel_out_topic'], '/cmd_vel_sources/navigation')
        checker = config['controller_server']['ros__parameters']['goal_checker']
        self.assertEqual(checker['xy_goal_tolerance'], GOAL_XY_TOLERANCE)
        self.assertEqual(checker['yaw_goal_tolerance'], GOAL_YAW_TOLERANCE)
        self.assertNotIn('bt_search_directories', config['bt_navigator']['ros__parameters'])
        grid = config['planner_server']['ros__parameters']['GridBased']
        self.assertTrue(grid['allow_unknown'])
        self.assertEqual(grid['tolerance'], 0.5)

    def test_mppi_config_still_supported(self):
        config = adapt_nav2_config(YUMI_CONFIG / 'nav2_params.yaml', self.footprint)
        follow = config['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual(follow['vx_max'], MAPPING_MAX_LINEAR_SPEED)
        self.assertEqual(follow['critics'].count('VelocityDeadbandCritic'), 1)

    def test_camera_rejected_on_yumi(self):
        with self.assertRaises(ValueError):
            adapt_nav2_config(YUMI_CONFIG / 'nav2_gostraight.yaml', self.footprint, use_camera=True)


if __name__ == '__main__':
    unittest.main()
