"""Cross-check allocation, execution, audit and comparison through the public lab API."""
import json
import time
import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from allocation_api import AllocationError, cost_table, validate_routes
from archive import archive
from check_live import audit
from comparison import measure
from lab import execute, parser_for_lab, setup
from model_air import ModelAircraft
from scenario import Scenario
from session import Experiment
from station_config import make_fleet
from trace_map import assemble

AIR_FIRST = Path(__file__).resolve().parents[2] / 'algorithms/air_first.py'


class PlatformTests(unittest.TestCase):
    def setUp(self):
        root = TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.root = Path(root.name)

    def args(self, case, label, *extra):
        # This directory deliberately has no upstream Python files.
        return parser_for_lab().parse_args(['run', case, '--out', str(self.root / label),
                                            '--upstream', str(self.root / 'missing'), *map(str, extra)])

    def test_same_goal_different_evidence_identical_controls(self):
        runs = [execute(self.args('choice', 'car', '--mode', 'dijkstra_nearest'), quiet=True),
                execute(self.args('choice', 'air', '--allocator', AIR_FIRST), quiet=True)]
        car, air = map(measure, runs)
        self.assertEqual(car['group'], air['group'])
        self.assertEqual((car['sorties'], air['sorties']), (0, 1))
        self.assertEqual((car['completed'], air['completed']), (2, 2))
        self.assertIn('G08,3,completed,uav_1', (runs[1] / 'checked-tasks.csv').read_text())
        self.assertEqual(assemble(runs[1])['tasks']['G08'], [-4.71, -3.0])
        for run in runs:
            self.assertIsNone(json.loads((run / 'run.json').read_text())['upstream'])
        state = json.loads((runs[1] / 'status.json').read_text())
        state['alternatives']['G08']['site'] = 'N01'
        (runs[1] / 'status.json').write_text(json.dumps(state))
        with self.assertRaisesRegex(ValueError, 'catalog'):
            audit(runs[1])

    def test_five_simultaneous_leases_and_per_aircraft_receipts(self):
        run = execute(self.args('multi', 'five', '--mode', 'dijkstra_nearest'), quiet=True)
        events = [json.loads(line) for line in (run / 'events.jsonl').read_text().splitlines()]
        initial = [e for e in events if e['sim_s'] == 0 and e['event'] == 'executing']
        self.assertEqual({e['robot'] for e in initial}, {'robot', 'robot_2', 'robot_3', 'uav_1', 'uav_2'})
        self.assertEqual(len({e['token'] for e in initial}), 5)
        bundle = self.root / 'archive'
        archive(run, bundle)
        report = audit(bundle, require_concurrent=True, write=False)
        self.assertEqual({f['robot'] for f in report['flights']}, {'uav_1', 'uav_2'})
        self.assertEqual(set(assemble(run)['tracks']), {'robot', 'robot_2', 'robot_3'})
        receipt = next(e for e in events if e['event'] == 'succeeded' and e['robot'] == 'uav_2')
        path = run / receipt['evidence']
        payload = json.loads(path.read_text())
        self.assertEqual(payload['robot'], 'uav_2')
        from model_air import check_model
        from types import SimpleNamespace
        from air.plan import FlightPlan
        plan = FlightPlan.load(run / 'flight-plan.json', 'sitl')
        task = SimpleNamespace(**json.loads((run / 'status.json').read_text())['tasks'][receipt['task']])
        with self.assertRaisesRegex(ValueError, 'receipt'):
            check_model(path, receipt['token'], task, plan, 'uav_1')

    def test_one_goal_one_owner_and_interrupted_ground_can_switch_to_air(self):
        args = self.args('choice', 'switch', '--mode', 'dijkstra_nearest')
        _, plan = setup(args)
        fleet = make_fleet(args, plan)
        fleet.paused = False
        tasks, free, _ = fleet.candidates()
        costs = cost_table(fleet, tasks, free)
        self.assertIsNone(costs['uav_1']['first_s']['L01'])
        self.assertAlmostEqual(costs['uav_1']['first_s']['G08'], plan.estimate(plan.sites['N08'].xy))
        with self.assertRaisesRegex(AllocationError, 'Duplicate'):
            validate_routes(fleet, {'robot': ['G08'], 'uav_1': ['G08']}, tasks, free)
        fleet.allocate()
        job = fleet.next_job('robot')
        fleet.set_online('robot', False)
        self.assertIsNone(fleet.candidates())
        fleet.finish('robot', job['token'], 'interrupted')
        fleet.allocate()
        retry = fleet.next_job('uav_1')
        self.assertEqual(retry['task']['site'], 'N08')
        self.assertNotEqual(job['token'], retry['token'])
        self.assertFalse(fleet.finish('robot', job['token'], 'succeeded', 'stale'))

    def test_reject_unsupported_rosters_and_lidar_substitution(self):
        for backend in ('sitl', 'gazebo'):
            with self.assertRaisesRegex(ValueError, 'model'):
                Scenario.load('multi').check_backend(backend)
        args = self.args('choice', 'invalid', '--mode', 'dijkstra_nearest')
        scene, plan = setup(args)
        args.scenario = replace(scene, alternatives=(('L01', 'N01'),))
        with self.assertRaisesRegex(ValueError, 'RGB'):
            make_fleet(args, plan)

    def test_model_offline_aircraft_releases_only_after_cancel_receipt(self):
        scene = Scenario.load('choice')
        config = self.root / 'outage.yaml'
        config.write_text(scene.file.read_text().replace('scenes/portable.yaml', str(scene.scene))
                          .replace('../oath/fixtures/station-coop.csv', str(scene.sites))
                          .replace('events: []', 'events: [{at: 2, operation: offline, data: {robot: uav_1}}]'))
        run = execute(self.args(str(config), 'outage', '--allocator', AIR_FIRST), quiet=True)
        self.assertEqual(audit(run)['completed'], 2)
        events = [json.loads(line) for line in (run / 'events.jsonl').read_text().splitlines()]
        actions = [(e['event'], e['robot']) for e in events if e.get('task') == 'G08' and 'token' in e]
        self.assertEqual(actions, [('executing', 'uav_1'), ('interrupted', 'uav_1'),
                                   ('executing', 'robot'), ('succeeded', 'robot')])

    def test_shared_budget_fails_closed(self):
        for external in (True, False):
            with self.subTest(external=external):
                path = self.root / 'slow.py'
                path.write_text('import time\ndef allocate(s):\n    time.sleep(.25)\n    return {}\n')
                flags = ['--allocator', path] if external else ['--mode', 'dijkstra_nearest']
                args = self.args('choice', str(external), '--decision-timeout', '.1', *flags)
                _, plan = setup(args)
                with Experiment(args, plan=plan, source='model', executor=ModelAircraft) as run:
                    fleet = run.fleet
                    fleet.paused = False
                    original = fleet.allocator.propose

                    def slow(*values):
                        if not external:
                            time.sleep(.15)
                        return original(*values)

                    with patch.object(fleet.allocator, 'propose', side_effect=slow):
                        with self.assertRaisesRegex(AllocationError, 'timed out'):
                            fleet.allocate()
                    self.assertTrue(fleet.paused)
                    self.assertFalse(any(fleet.queues.values()))
                    self.assertTrue(fleet.events[-1]['timed_out'])
                    self.assertEqual(fleet.events[-1]['budget_s'], .1)

    def test_external_solver_can_use_more_than_two_seconds(self):
        plugin = self.root / 'slow_valid.py'
        plugin.write_text('import time\ndef allocate(s):\n    time.sleep(2.2)\n'
                          '    return {"robot":["G08"],"robot_2":["L01"]}\n')
        run = execute(self.args('choice', 'long', '--allocator', plugin, '--decision-timeout', '5'), quiet=True)
        row = measure(run)
        self.assertEqual(row['allocation_budget_s'], 5.)
        self.assertGreater(row['max_decision_ms'], 2000.)

    def test_oath_plugins_run_without_upstream_checkout(self):
        alg_dir = Path(__file__).resolve().parents[2] / 'algorithms'
        for case in ('choice', 'multi'):
            for name in ('oath', 'oath_scarcity'):
                with self.subTest(case=case, plugin=name):
                    run = execute(self.args(case, f'{case}-{name}', '--allocator', alg_dir / f'{name}.py',
                                            '--decision-timeout', '0'), quiet=True)
                    config = json.loads((run / 'run.json').read_text())
                    self.assertIsNone(config['upstream'])
                    self.assertIsNone(config['allocation_budget_s'])
                    self.assertEqual(audit(run, write=False)['completed'], 2 if case == 'choice' else 10)

    def test_alternative_task_falls_back_to_ground_after_single_air_failure(self):
        args = self.args('choice', 'air-fail-fallback', '--allocator', AIR_FIRST)
        _, plan = setup(args)
        with Experiment(args, plan=plan, source='model', executor=ModelAircraft) as run:
            fleet = run.fleet
            fleet.paused = False
            fleet.allocate()
            air_job = fleet.next_job('uav_1')
            self.assertIsNotNone(air_job)
            self.assertEqual(air_job['task']['id'], 'G08')
            car_job = fleet.next_job('robot_2')
            fleet.finish('robot_2', car_job['token'], 'succeeded', 'car-lidar')
            fleet.finish('uav_1', air_job['token'], 'failed')
            self.assertEqual(fleet.status['G08'], 'pending')
            fleet.allocate()
            self.assertIsNone(fleet.next_job('uav_1'))
            retry = fleet.next_job('robot')
            self.assertIsNotNone(retry)
            self.assertEqual(retry['task']['id'], 'G08')
            fleet.finish('robot', retry['token'], 'succeeded', 'car-rgb')
            self.assertEqual(fleet.status['G08'], 'completed')

    def test_scheduled_set_priority_does_not_break_comparison(self):
        from comparison import compare
        scene = Scenario.load('choice')
        config = self.root / 'priority-race.yaml'
        config.write_text(scene.file.read_text().replace('scenes/portable.yaml', str(scene.scene))
                          .replace('../oath/fixtures/station-coop.csv', str(scene.sites))
                          .replace('events: []',
                                   'events: [{at: 12, operation: set_priority, data: {id: G08, priority: high}}]'))
        fast = execute(self.args(str(config), 'fast', '--mode', 'dijkstra_nearest'), quiet=True)
        slow = execute(self.args(str(config), 'slow', '--allocator', AIR_FIRST), quiet=True)
        fast_ev = [json.loads(line) for line in (fast / 'events.jsonl').read_text().splitlines()]
        slow_ev = [json.loads(line) for line in (slow / 'events.jsonl').read_text().splitlines()]
        self.assertEqual([e['result'] for e in fast_ev if e['event'] == 'scheduled'], ['skipped_non_pending'])
        self.assertEqual([e['result'] for e in slow_ev if e['event'] == 'scheduled'], ['skipped_non_pending'])
        fast_m, slow_m = measure(fast), measure(slow)
        self.assertEqual(fast_m['group'], slow_m['group'])
        # Verify differing final priority on a scheduled set_priority target still yields identical group.
        slow_state = json.loads((slow / 'status.json').read_text())
        slow_state['tasks']['G08']['priority'] = 'high'
        slow_state['alternatives']['G08']['priority'] = 'high'
        (slow / 'status.json').write_text(json.dumps(slow_state))
        self.assertEqual(measure(fast)['group'], measure(slow)['group'])
        compare([fast, slow], self.root / 'compared')
        self.assertTrue((self.root / 'compared/summary.csv').is_file())

    def test_lab_check_is_read_only_by_default(self):
        from lab import main as lab_main
        from unittest.mock import patch
        import sys
        run = execute(self.args('choice', 'readonly', '--mode', 'dijkstra_nearest'), quiet=True)
        self.assertFalse((run / 'audit.json').exists())
        self.assertFalse((run / 'checked-tasks.csv').exists())
        with patch.object(sys, 'argv', ['lab.py', 'check', str(run)]):
            lab_main()
        self.assertFalse((run / 'audit.json').exists())
        self.assertFalse((run / 'checked-tasks.csv').exists())
        with patch.object(sys, 'argv', ['lab.py', 'check', str(run), '--write']):
            lab_main()
        self.assertTrue((run / 'audit.json').is_file())
        self.assertTrue((run / 'checked-tasks.csv').is_file())
