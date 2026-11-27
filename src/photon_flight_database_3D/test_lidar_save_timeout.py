import importlib.util
import unittest
from pathlib import Path

from launch import LaunchContext
from launch.utilities import perform_substitutions
from launch_ros.actions import Node


class LidarSaveTimeoutTest(unittest.TestCase):
    def test_capture_launches_configure_recorder_timeout(self):
        src = Path(__file__).resolve().parents[1]
        launch_files = (
            src / 'photon_flight_database_3D/launch/flight_capture.launch.py',
            src / '*_bringup/launchdrone_pix.py',
        )
        for path in launch_files:
            with self.subTest(path=path):
                spec = importlib.util.spec_from_file_location('capture_launch', path)
                module = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(module)
                entities = module.generate_launch_description().entities
                argument = next(
                    entity for entity in entities
                    if getattr(entity, 'name', None) == 'lidar_save_timeout'
                )
                recorder = entities[-1]
                self.assertIsInstance(recorder, Node)
                context = LaunchContext()
                self.assertEqual(
                    perform_substitutions(context, argument.default_value), '600')
                context.launch_configurations['lidar_save_timeout'] = '1800'
                self.assertEqual(
                    perform_substitutions(context, recorder.sigterm_timeout), '1800')


if __name__ == '__main__':
    unittest.main()
