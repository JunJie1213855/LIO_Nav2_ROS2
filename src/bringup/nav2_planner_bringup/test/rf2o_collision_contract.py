"""Cross-package contracts required by the Humble RF2O simulation chain."""
import ast
import subprocess
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import yaml


class CollisionContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = Path(get_package_share_directory('get_urdf'))
        cls.nav = Path(get_package_share_directory('nav2_planner_bringup'))
        cls.robot = ET.parse(cls.sim / 'model/diff_robot_2d_laser_odom.urdf')
        cls.config = yaml.safe_load((cls.nav / 'config/nav2_2d_exploration_params.yaml').read_text())

    def test_humble_recovery_uses_costmap_frame(self):
        local = self.config['local_costmap']['local_costmap']['ros__parameters']
        behavior = self.config['behavior_server']['ros__parameters']
        self.assertEqual(behavior['global_frame'], local['global_frame'])
        self.assertEqual(local['global_frame'], 'odom')
        controller = self.config['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual(controller['plugin'], 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController')
        self.assertTrue(controller['use_collision_detection'])
        self.assertNotIn('static_layer', local['plugins'])
        self.assertIn('static_layer', self.config['global_costmap']['global_costmap']['ros__parameters']['plugins'])

    def test_sensor_survives_sdf_fixed_joint_reduction(self):
        urdf = self.sim / 'model/diff_robot_2d_laser_odom.urdf'
        result = subprocess.run(['gz', 'sdf', '-p', str(urdf)], check=True,
                                capture_output=True, text=True, timeout=10)
        sdf = ET.fromstring(result.stdout)
        sensor = sdf.find(".//link[@name='laser']/sensor[@name='laser_2d']")
        self.assertIsNotNone(sensor, 'Laser was lumped back into the chassis link')
        self.assertEqual(sensor.get('type'), 'ray')
        self.assertAlmostEqual(float(sensor.findtext('ray/range/min')), 0.05)
        self.assertGreater(float(sensor.findtext('ray/noise/stddev')), 0.0)

    def test_nav_footprint_encloses_real_chassis_with_margin(self):
        box = self.robot.find("link[@name='base_link']/collision/geometry/box")
        length, width, _ = map(float, box.get('size').split())
        local = self.config['local_costmap']['local_costmap']['ros__parameters']
        polygon = ast.literal_eval(local['footprint'])
        self.assertAlmostEqual(max(x for x, _ in polygon), length / 2)
        self.assertAlmostEqual(min(x for x, _ in polygon), -length / 2)
        self.assertAlmostEqual(max(y for _, y in polygon), width / 2)
        self.assertGreaterEqual(local['footprint_padding'], 0.01)


if __name__ == '__main__':
    unittest.main()
