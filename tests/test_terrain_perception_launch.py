"""Check that mapping sources and executables belong to this package."""

import importlib.util
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


ROOT = Path(__file__).resolve().parents[1]


class TerrainPerceptionLaunchTest(unittest.TestCase):
    def description(self):
        spec = importlib.util.spec_from_file_location(
            'terrain_launch', ROOT / 'launch/terrain_perception.launch.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module.generate_launch_description()

    def context(self, description, rviz):
        context = LaunchContext()
        context.launch_configurations.update(
            config_file=str(ROOT / 'config/pineapple/terrain_perception.yaml'), rviz=rviz)
        for action in description.entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        return context

    def test_all_nodes_belong_to_local_package(self):
        description = self.description()
        nodes = [a for a in description.entities if isinstance(a, Node)]
        self.assertEqual(len(nodes), 3)
        for node in nodes:
            self.assertEqual(node.node_package, 'legged_robot_mpc_controller')

    def test_local_sources_and_manifest_dependencies(self):
        manifest = ET.parse(ROOT / 'package.xml')
        dependencies = {item.text for item in manifest.getroot().findall('depend')}
        self.assertTrue({'libopencv-dev', 'sensor_msgs', 'tf2_eigen'} <= dependencies)
        for source in ('ElevationMapper.cpp', 'MapProcessing.cpp', 'PlaneSegmentation.cpp',
                       'ros_conversions.cpp', 'elevation_mapping_node.cpp', 'plane_segmentation_node.cpp'):
            self.assertTrue((ROOT / 'src/perception' / source).is_file())

    def test_display_filter_only_enabled_with_rviz(self):
        description = self.description()
        display = next(a for a in description.entities if isinstance(a, Node) and a.condition)
        self.assertFalse(display.condition.evaluate(self.context(description, 'false')))
        self.assertTrue(display.condition.evaluate(self.context(description, 'true')))


if __name__ == '__main__':
    unittest.main()
