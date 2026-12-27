"""Visualization crop and ROS-message regressions; no simulator required."""

import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from geometry_msgs.msg import Transform
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


spec = importlib.util.spec_from_file_location(
    'lidar_display', Path(__file__).parents[1] / 'launch' / 'lidar_display.py')
display = importlib.util.module_from_spec(spec)
spec.loader.exec_module(display)


class DisplayTest(unittest.TestCase):
    def test_mujoco_and_rviz_display_dimensions_match(self):
        root = Path(__file__).parents[1]
        config = yaml.safe_load((root / 'config/pineapple/terrain_perception.yaml').read_text())
        settings = config['lidar_display']['ros__parameters']
        model = ET.parse(root / 'description/urdf/robots/pineapple/pineapple.ros2_control.xacro')
        params = {p.attrib['name']: p.text for p in model.findall('.//sensor/param')}
        crop = [float(v) for v in params['viewer_crop_boxes'].split()]
        self.assertAlmostEqual(settings['half_extent'] * 2, 3 * .4888)
        self.assertEqual(crop, [-settings['half_extent'], -settings['half_extent'], -1,
                                settings['half_extent'], settings['half_extent'], 1])
        self.assertEqual(float(params['viewer_voxel']), settings['voxel'])

    def test_square_boundary_and_vertical_crop(self):
        points = np.array([[.7332, -.7332, 1], [.734, 0, 0],
                           [0, 0, -1.001], [np.nan, 0, 0]])
        result = display.select_points(points, np.zeros(3), 0, .7332, .05)
        np.testing.assert_allclose(result, points[:1])

    def test_heading_and_translation(self):
        center = np.array([10, 20, 1])
        points = center + [[.6, .6, 0], [.8, 0, 0]]
        result = display.select_points(points, center, math.pi / 4, .7332, .05)
        np.testing.assert_allclose(result, points[1:])

    def test_voxel_keeps_first_return_and_order(self):
        points = np.array([[.101, 0, 0], [.12, 0, 0], [-.001, 0, 0], [0, 0, 0]])
        result = display.select_points(points, np.zeros(3), 0, .7332, .05)
        np.testing.assert_allclose(result, points[[0, 2, 3]])

    def test_empty(self):
        self.assertEqual(display.select_points(
            np.empty((0, 3)), np.zeros(3), 0, .7332, .05).shape, (0, 3))

    def test_message_transform_and_display_topic_payload(self):
        sensor, base = Transform(), Transform()
        sensor.rotation.w = base.rotation.w = 1.0
        sensor.translation.x = 1.0
        base.translation.x = 1.0
        fake = SimpleNamespace(world='odom', base='base_link', half_extent=.7332, voxel=.05,
                               publisher=Mock(), tf=Mock())
        fake.publisher.get_subscription_count.return_value = 1
        fake.tf.lookup_transform.side_effect = [SimpleNamespace(transform=sensor),
                                               SimpleNamespace(transform=base)]
        cloud = point_cloud2.create_cloud_xyz32(Header(frame_id='mid360_link'),
                                               np.array([[.1, 0, 0], [2, 0, 0]], dtype=np.float32))
        original = bytes(cloud.data)
        display.LidarDisplay.on_cloud(fake, cloud)
        result = fake.publisher.publish.call_args.args[0]
        self.assertEqual(result.header.frame_id, 'odom')
        self.assertEqual(result.width, 1)
        np.testing.assert_allclose(point_cloud2.read_points(result)['x'], [1.1])
        self.assertEqual(bytes(cloud.data), original)

    def test_no_subscriber_skips_transforms(self):
        fake = SimpleNamespace(publisher=Mock(), tf=Mock())
        fake.publisher.get_subscription_count.return_value = 0
        display.LidarDisplay.on_cloud(fake, None)
        fake.tf.lookup_transform.assert_not_called()


if __name__ == '__main__':
    unittest.main()
