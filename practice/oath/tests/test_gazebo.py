"""The tests run no containers, connect to no vehicles and read only archived simulation data."""
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

from check_live import audit
from gazebo.lifecycle import LABEL, FleetWorld, owner
from gazebo.trial import bridge_command, completed
from lab import parser_for_lab, setup
from program import Program

HERE = Path(__file__).resolve().parents[1]
SAMPLE = HERE.parents[1] / 'docs/results/gazebo-review'


class WorkshopTests(unittest.TestCase):
    def test_owner_matches_unique_label_and_full_id_only(self):
        def info(label, cid):
            return SimpleNamespace(returncode=0, stdout=json.dumps([{'Config': {'Labels': {LABEL: label}},
                                                                    'Id': cid}]))
        cid = 'e' * 64
        replies = [info('previous', cid), info('mine', 'short'), info('mine', cid), SimpleNamespace(returncode=1)]
        with patch('gazebo.lifecycle.subprocess.run', side_effect=replies):
            self.assertIsNone(owner('docker', 'mine'))
            self.assertIsNone(owner('docker', 'mine'))
            self.assertEqual(owner('docker', 'mine'), cid)
            self.assertIsNone(owner('docker', 'mine'))

    def test_both_runners_cannot_stop_unrelated_fleets(self):
        world = FleetWorld('docker')
        with patch('gazebo.lifecycle.inspect_fleet', return_value={'Config': {'Labels': {}}}), \
                patch('gazebo.lifecycle.subprocess.run') as runner:
            for start in (world.start, world.start_and_wait):
                with self.assertRaisesRegex(RuntimeError, '已有 rb-fleet'):
                    start(['truth_map_tf:=true'])
                world.close()
            runner.assert_not_called()
        with patch('gazebo.lifecycle.inspect_fleet', return_value=None), \
                patch('gazebo.lifecycle.subprocess.run') as runner, \
                patch('gazebo.lifecycle.owner', side_effect=['a' * 64, None]):
            runner.return_value = SimpleNamespace(returncode=0, stdout='', stderr='')
            world.start([])
            self.assertIn('RB_TRIAL_TOKEN', runner.call_args.kwargs['env'])
            world.close()  # Someone else now has the name.
            runner.assert_called_once()

    def test_cleanup_uses_immutable_id_once(self):
        world = FleetWorld('docker')
        world.token = 'mine'
        with patch('gazebo.lifecycle.owner', side_effect=['a' * 64, 'a' * 64, None]), \
                patch('gazebo.lifecycle.sleep') as wait, \
                patch('gazebo.lifecycle.subprocess.run') as runner:
            world.close()
            world.close()
            runner.assert_called_once()
            wait.assert_called_once_with(.5)
            self.assertEqual(runner.call_args.args[0], ['docker', 'stop', 'a' * 64])

    def test_scenario_selects_world_and_keeps_overrides(self):
        for name, expected in [('ground', 'oath'), ('air-ground', 'oath-gz')]:
            args = parser_for_lab().parse_args(['run', name, '--backend', 'gazebo', '--seed', '57',
                                                '--max-batch', '2', '--mode', 'oath_scarcity'])
            _, plan = setup(args)
            self.assertEqual(plan and plan.profile, 'gazebo' if name == 'air-ground' else None)
            command = bridge_command(args, 'trial', plan)
            self.assertEqual(command[2], expected)
            for key, value in (('--seed', '57'), ('--max-batch', '2'), ('--mode', 'oath_scarcity')):
                self.assertEqual(command[command.index(key) + 1], value)

    def test_program_waits_for_post_completion_decisions(self):
        state = dict(metrics=dict(finish_s=17.), algorithm=dict(decisions=9))
        self.assertEqual(completed(state, None), (False, 9))
        state['algorithm']['decisions'] += 2
        self.assertEqual(completed(state, 9), (True, 9))
        state['metrics']['finish_s'] = None
        self.assertEqual(completed(state, 9), (False, None))

    def test_camera_program_uses_actual_rgb_and_aerial_frame_from_archive(self):
        audit(SAMPLE, write=False)
        status = json.loads((SAMPLE / 'status.json').read_text())
        state = dict(api_version=1, flight=status['flight'], tasks={'G08': {}},
                     evidence={'G08': str(SAMPLE / status['evidence']['G08'])})
        with TemporaryDirectory() as path:
            program = Program(HERE / 'programs/image_review.py', Path(path))
            try:
                first = program.request(state)['data']
                self.assertEqual((first['id'], first['priority']), ('A08', 'normal'))
                state['tasks']['A08'] = first
                state['evidence']['A08'] = str(SAMPLE / status['evidence']['A08'])
                second = program.request(state)['data']
                self.assertEqual((second['review_of'], second['priority']), ('A08', 'high'))
                state['tasks']['R08'] = second
                self.assertIsNone(program.request(state))
            finally:
                program.close()
            self.assertIn('frame.png contrast=', (Path(path) / 'algorithm.log').read_text())
