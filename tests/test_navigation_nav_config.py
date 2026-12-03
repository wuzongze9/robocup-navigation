"""Navigation profiles must agree with the deployed TF and velocity guard."""
import sys,unittest
from pathlib import Path
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'robot_ws/src/robocup_navigation'))
from robocup_navigation.teleop_policy import NAV_LIMITS
from robocup_navigation.processes import package_root

class NavigationConfigurationTests(unittest.TestCase):
    def test_both_navigation_entries_have_matching_odometry_and_bounded_optimizer(self):
        for name in ('nav2_competition.yaml','nav2_depth.yaml'):
            with self.subTest(profile=name):
                cfg=yaml.safe_load((package_root()/'config'/name).read_text(encoding='utf-8'))
                self.assertEqual(cfg['behavior_server']['ros__parameters']['global_frame'],'odom_combined')
                self.assertEqual(cfg['local_costmap']['local_costmap']['ros__parameters']['global_frame'],'odom_combined')
                self.assertEqual(cfg['amcl']['ros__parameters']['odom_frame_id'],'odom_combined')
                self.assertGreaterEqual(cfg['bt_navigator']['ros__parameters']['default_server_timeout'],500)
                control=cfg['controller_server']['ros__parameters']
                model=control['FollowPath']
                self.assertAlmostEqual(control['controller_frequency']*model['model_dt'],1)
                self.assertAlmostEqual(model['time_steps']*model['model_dt'],2.8)
                self.assertLessEqual(model['batch_size']*model['time_steps'],28000)
                self.assertEqual(model['vx_max'],NAV_LIMITS['x'])
                self.assertEqual(model['vy_max'],NAV_LIMITS['y'])
                self.assertEqual(model['wz_max'],NAV_LIMITS['yaw'])
    def test_regular_launch_uses_the_maintained_profile(self):
        source=(package_root()/'launch/navigation.launch.py').read_text(encoding='utf-8')
        self.assertIn("os.path.join(own, 'config', 'nav2_competition.yaml')",source)
