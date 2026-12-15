"""Do not conclude an experiment before a slow simulator is available."""
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

from air.worker import record_simulator
from check_live import audit, read_manifest
from demo import Replay
from program import Program
from records import RunRecord

HERE = Path(__file__).resolve().parents[1]


class StartTests(unittest.TestCase):
    def replay(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        experiment = SimpleNamespace(air=True, source='replay', output=Path(directory.name),
                                     ground=set(), command=Mock())
        return Replay(experiment)

    @patch('demo.sleep')
    def test_sitl_waits_at_zero_until_ready(self, sleep):
        replay = self.replay()
        timeline = [dict(robots=dict(uav_1=dict(phase='idle', ready=flag))) for flag in (False, False, True)]
        with patch.object(replay, 'step', side_effect=timeline) as step:
            replay.start()
        self.assertEqual([call.args for call in step.call_args_list], [(0.,)] * 3)
        self.assertEqual(sleep.call_count, 2)
        replay.run.command.assert_called_once_with('start', {})

    def test_missing_flight_process_cannot_begin(self):
        replay = self.replay()
        bad = dict(phase='unknown', ready=False, reason='flight process disconnected')
        with patch.object(replay, 'step', return_value=dict(robots=dict(uav_1=bad))):
            with self.assertRaisesRegex(RuntimeError, 'flight process disconnected'):
                replay.start()
        replay.run.command.assert_not_called()

    def test_running_firmware_is_part_of_comparison_and_audit(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            files = ['bin/px4', 'etc/init.d-posix/airframes/10040_sihsim_quadx']
            for name in files:
                path = root / name
                path.parent.mkdir(parents=True)
                path.write_bytes(b'test')
            run = RunRecord(root / 'run', 'replay')
            run.config = dict(flight='sitl')
            output = run.output / 'flight'
            output.mkdir()
            digest = record_simulator(root, 'sitl', output)
            run.bind_simulator(digest)
            self.assertEqual(read_manifest(run.output, {})[0]['simulator_sha256'], digest)
            with self.assertRaisesRegex(ValueError, 'runtime changed'):
                run.bind_simulator('wrong')
            info = output / 'simulator.json'
            modified = json.loads(info.read_text())
            modified['sha256']['bin/px4'] = '0' * 64
            info.write_text(json.dumps(modified))
            with self.assertRaisesRegex(ValueError, 'fingerprint mismatch'):
                read_manifest(run.output, {})

    def test_exact_expected_tasks_can_include_generated_reviews(self):
        sample = HERE.parents[1] / 'docs/results/gazebo-review'
        expected = ['G08', 'L01', 'A08', 'R08']
        self.assertEqual(audit(sample, expected=expected, write=False)['completed'], 4)
        for wrong in (expected[:-1], expected + ['another_flight'], expected + ['G08']):
            with self.assertRaises(ValueError):
                audit(sample, expected=wrong, write=False)

    def test_example_never_uses_a_simulation_default_on_a_field_profile(self):
        with TemporaryDirectory() as folder:
            program = Program(HERE / 'programs/single_view.py', Path(folder))
            state = dict(api_version=1, robots=dict(uav_1=dict(ready=True, phase='idle')), tasks={},
                         flight=dict(profile='field', sites={'N08': {}, 'surveyed': {}}))
            try:
                self.assertIsNone(program.request(state))
                state['flight']['permit'] = 'unknown'
                self.assertIsNone(program.request(state))
                state['flight']['permit'] = 'surveyed'
                self.assertEqual(program.request(state)['data']['site'], 'surveyed')
                state['tasks']['one_view'] = dict(kind=3)
                self.assertIsNone(program.request(state))
            finally:
                program.close()
