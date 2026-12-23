"""Shared targets select a named view. Nothing here opens a vehicle link."""
import json
import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

from batch_plan import BatchPlan
from check_live import audit
from gazebo.trial import bridge_command
from lab import execute, parser_for_lab, setup
from model_air import ModelAircraft
from oath_rviz_viz import build_status_specs
from session import Experiment
from shared_goal import SharedGoal


class SharedGoalTests(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)

    def args(self, *args):
        return parser_for_lab().parse_args([*args, '--out', str(self.folder / 'experiment')])

    def test_select_before_start_preserves_ground_tasks_and_does_not_dispatch(self):
        args = self.args('run', 'paired')
        _, plan = setup(args)
        with Experiment(args, plan=plan, source='model', executor=ModelAircraft) as run:
            self.assertEqual(run.snapshot()['shared_goal']['site'], 'N08')
            for data in ({'xy': [0., -4.], 'frame': 'map'}, {'xy': [0., 0.], 'frame': 'robot_map'},
                         {'xy': [0., float('nan')], 'frame': 'robot_map'}, {'task': 'G08', 'z': 9},
                         {'task': 'N08'}):
                with self.assertRaises(ValueError):
                    run.command('select_target', data)
            state = run.command('select_target', dict(frame='robot_map', xy=[.2, -4.1]))
            self.assertTrue(state['paused'])
            self.assertEqual(state['shared_goal']['site'], 'N01')
            self.assertEqual(set(run.fleet.tasks), {'G08', 'L01'})
            self.assertFalse(run.fleet.active)
            self.assertIsNone(run.air.job)
            markers = [m for m in build_status_specs(state)['tasks'] if m.ns == 'goal_views']
            self.assertEqual([m.text for m in markers], ['G08/N08', 'L01/N01'])
            self.assertIn('L01 + N01', build_status_specs(state)['hud'][0].text)
            run.command('start', {})
            run.command('pause', {})
            with self.assertRaises(ValueError):
                run.command('select_target', dict(task='G08'))
            state = run.command('resume', {})
            self.assertTrue(state['shared_goal']['locked'])
            self.assertEqual(set(state['tasks']), {'G08', 'L01', 'AIR_L01'})
            self.assertEqual(state['tasks']['AIR_L01']['pickup'], plan.sites['N01'].xy)
            self.assertEqual(state['tasks']['L01']['priority'], 'high')
            self.assertEqual(sum(e['event'] == 'shared_goal' for e in run.fleet.events), 1)

    def test_running_display_keeps_routing_arrows_and_stable_status_bar(self):
        source = Path(__file__).resolve().parents[3] / 'docs/results/localization/truth/status.json'
        status = json.loads(source.read_text())
        final = build_status_specs(status)
        self.assertIn('DONE', final['hud'][1].text)
        anchor = final['hud'][1].pose_xyz
        status['paused'] = False
        for task, robot in [('G08', 'robot'), ('L01', 'robot_2'), ('AIR_L01', 'uav_1')]:
            status['tasks'][task]['state'] = 'executing'
            status['robots'][robot]['active'] = [task, 'test-' + task]
        status['robots']['uav_1'].update(phase='outbound', xy=[1., 0.], z=11.)
        layers = build_status_specs(status)
        self.assertEqual(layers['hud'][1].pose_xyz, anchor)
        self.assertIn('RUNNING', layers['hud'][1].text)
        self.assertIn('L01 + N01', layers['hud'][1].text)
        self.assertIn('0/3 done', layers['hud'][2].text)
        self.assertIn('UAV outbound 11.0m', layers['hud'][2].text)
        self.assertEqual({m.text for m in layers['tasks'] if m.text}, {'G08', 'L01', 'N01'})
        self.assertEqual({m.text for m in layers['robots'] if m.text}, {'robot', 'robot_2', 'uav_1'})
        self.assertEqual([m.ns for m in layers['assignments']], ['assignment_arrows'] * 3)
        status['robots']['uav_1']['phase'] = 'unknown'
        self.assertNotIn('11.0m', build_status_specs(status)['hud'][2].text)

    def test_invalid_pairing_and_field_selection_are_rejected(self):
        args = self.args('run', 'paired')
        scenario, plan = setup(args)
        with Experiment(args, plan=plan, source='model', executor=ModelAircraft) as run:
            with self.assertRaises(ValueError):
                scenario.shared_goal.check(run.fleet, replace(plan, profile='field'))
            with self.assertRaises(ValueError):
                SharedGoal('G08', {'G08': 'unknown'}).check(run.fleet, plan)
            wrong_site = replace(plan.sites['N08'], equipment='different')
            with self.assertRaises(ValueError):
                scenario.shared_goal.check(run.fleet, replace(plan, sites={**plan.sites, 'N08': wrong_site}))
            # Two candidates within the click radius must not silently select one.
            run.fleet.tasks['G08'] = replace(run.fleet.tasks['G08'], pickup=(.1, -4.))
            with self.assertRaises(ValueError):
                run.command('select_target', dict(frame='robot_map', xy=[0., -4.]))
        with self.assertRaises(ValueError):
            setup(self.args('run', 'review', '--target', 'G08'))
        with self.assertRaises(ValueError):
            BatchPlan.load(self.args('batch', 'paired', '--target', 'typo'))

    def test_gazebo_and_batch_keep_explicit_target(self):
        args = self.args('run', 'paired', '--target', 'L01', '--backend', 'gazebo')
        _, plan = setup(args)
        command = bridge_command(args, 'raw', plan)
        self.assertEqual(command[command.index('--target') + 1], 'L01')
        batch = BatchPlan.load(self.args('batch', 'paired', '--target', 'L01'))
        self.assertEqual(batch.describe()['cases'][0]['target'], 'L01')

    def test_changed_goal_cannot_pass_offline_verification(self):
        out = execute(self.args('run', 'paired', '--target', 'L01'), quiet=True)
        audit(out, expected=['G08', 'L01', 'AIR_L01'], write=False)
        config = json.loads((out / 'run.json').read_text())
        config['shared_goal']['site'] = 'N08'
        (out / 'run.json').write_text(json.dumps(config))
        with self.assertRaisesRegex(ValueError, 'Shared goal'):
            audit(out, write=False)
