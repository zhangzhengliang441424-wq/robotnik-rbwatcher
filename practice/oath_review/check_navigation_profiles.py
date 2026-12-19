"""Check generated Jazzy launch profiles without changing or starting ROS nodes.

Run inside the prepared fleet container with its ROS and workspace setup.bash sourced.
"""
import os
import runpy
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory as share

FLEET = Path(share('station_fleet'))
PROFILE = runpy.run_path(str(FLEET / 'launch/navigation.launch.py'))['make_profile']


def profile(robot, settings, truth, arrival):
    with TemporaryDirectory(prefix='profile-check-') as temp:
        root = Path(temp)
        PROFILE(root, robot, settings, share, long_routes=True, truth_map_tf=truth, arrival_check=arrival)

        def parameters(name):
            path, = root.glob(f'share/robotnik_simulation_*/config/{name}.yaml')
            return yaml.safe_load(path.read_text())['/**'][name]['ros__parameters']

        return (parameters('amcl').get('tf_broadcast', True), parameters('planner_server'),
                parameters('controller_server'))


class NavigationProfiles(unittest.TestCase):
    def test_localization_does_not_change_nav2_acceptance(self):
        self.assertNotEqual(os.environ.get('RB_SIM_ODOM'), '1', 'Use the fleet container, not task8')
        for robot, settings in yaml.safe_load((FLEET / 'config/station.yaml').read_text())['robots'].items():
            with self.subTest(robot=robot):
                profiles = {}
                for arrival in ('position', 'pose'):
                    tf_on, planner, controller = profile(robot, settings, False, arrival)
                    self.assertTrue(tf_on)
                    self.assertEqual(profile(robot, settings, True, arrival), (False, planner, controller))
                    goal = controller['general_goal_checker']
                    position = arrival == 'position'
                    self.assertEqual(goal['xy_goal_tolerance'], 0.30 if position else 0.20)
                    self.assertEqual(planner['GridBased']['tolerance'], 0.15 if position else 0.)
                    if position:
                        self.assertEqual(goal['plugin'], 'nav2_controller::PositionGoalChecker')
                        self.assertNotIn('yaw_goal_tolerance', goal)
                    else:
                        self.assertEqual(goal['yaw_goal_tolerance'], 0.18)
                        self.assertNotEqual(goal['plugin'], 'nav2_controller::PositionGoalChecker')
                    profiles[arrival] = planner, controller
                for truth, arrival in ((True, 'position'), (False, 'pose')):
                    self.assertEqual(profile(robot, settings, truth, 'auto'), (not truth, *profiles[arrival]))


if __name__ == '__main__':
    unittest.main()
