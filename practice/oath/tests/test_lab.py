"""Fast validation of the experiment API, with a small graph for policy failure tests."""
import json
import signal
import time
import unittest
from contextlib import redirect_stdout
from dataclasses import replace
from io import StringIO
from math import dist
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import mock

from air.plan import AIRCRAFT, FlightPlan
from allocation_api import AllocationError, ExternalAllocator, cost_table
from archive import archive
from check_live import audit
from comparison import compare
from core import Robot
from inspection import ALLOCATION_MODES, InspectionFleet
from lab import execute, parser_for_lab, plan_only, setup, trace
from model_air import ModelAircraft
from program import Program, install, proposal, resolve
from routing import SortieRouting
from scenario import Scenario
from session import Experiment
from station_config import AerialVisit, Visit, parse_visit

HERE = Path(__file__).resolve().parents[1]
PLAN = FlightPlan.load(HERE / 'fixtures/air-sitl.json', 'sitl')
OATH_PLUGIN = HERE.parent / 'algorithms/oath.py'
OATH_SCARCITY_PLUGIN = HERE.parent / 'algorithms/oath_scarcity.py'


class TestGraph:
    revision = 0

    @staticmethod
    def point_allowed(xy):
        return max(map(abs, xy)) < 10

    def connectors(self, xy):
        if xy == PLAN.sites['N08'].xy:
            raise AssertionError('Aerial position entered the ground road network')
        return [(0, 0.)]

    def add_task_anchor(self, xy):
        self.connectors(xy)

    def distance(self, first, second):
        self.connectors(first)
        self.connectors(second)
        return dist(first, second)

    robot_distance = distance


def fleet(mode='dijkstra_nearest', batch=2):
    robots = [Robot('r', (0., 0.), (1, 0, 0), speed=.5),
              Robot('s', (0., -1.), (1, 1, 0), speed=.25),
              Robot(AIRCRAFT, PLAN.home, (0, 0, 1), speed=PLAN.speed)]
    tasks = [Visit('n', 1, (1., 0.)), Visit('x', 2, (1., 1.)), Visit('y', 1, (4., 2.)),
             AerialVisit('a', 3, PLAN.sites['N08'].xy, site='N08', height_m=PLAN.height)]
    result = InspectionFleet(TestGraph(), robots, tasks, None, batch, mode,
                             routing={3: SortieRouting(PLAN)})
    result.paused = False
    return result


class LabTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def test_all_modes_separate_mobility_and_preserve_tokens(self):
        for label, plugin in [*( (m, None) for m in ALLOCATION_MODES ),
                              ('oath', OATH_PLUGIN), ('oath_scarcity', OATH_SCARCITY_PLUGIN)]:
            with self.subTest(mode=label):
                f = fleet('dijkstra_nearest' if plugin else label)
                if plugin:
                    folder = self.root / f'plugin-{label}'
                    folder.mkdir()
                    alloc = ExternalAllocator(plugin, folder, 5., lambda: dict(f.snapshot(), api_version=1))
                    self.addCleanup(alloc.close)
                    f.allocator = alloc
                f.allocate()
                job = f.next_job(AIRCRAFT)
                self.assertEqual(job['task']['id'], 'a')
                self.assertFalse(f.queues[AIRCRAFT])
                self.assertFalse(f.finish(AIRCRAFT, 'old', 'succeeded', 'sample'))
                self.assertIsNone(f.next_job(AIRCRAFT))
                with self.assertRaises(ValueError):
                    f.finish(AIRCRAFT, job['token'], 'succeeded')
                f.finish(AIRCRAFT, job['token'], 'failed')
                f.allocate()
                self.assertEqual(f.status['a'], 'failed')
                self.assertIsNone(f.next_job(AIRCRAFT))

    def test_clearances_named_views_and_dependencies(self):
        f = fleet()
        base = dict(id='b', type='aerial', site='N08')
        for patch in (dict(xy=[1, 0]), dict(site='free'), dict(z=3), dict(review_of='n'),
                      dict(id='../test'), dict(site=None)):
            with self.assertRaises(ValueError):
                parse_visit(dict(base, **patch), f, PLAN)
        with self.assertRaises(ValueError):
            parse_visit(base, f)
        with self.assertRaises(ValueError):
            parse_visit(dict(id='k', type='normal', xy=[100., 1.]), f, PLAN)
        f.status['n'] = 'completed'
        t = parse_visit(dict(base, review_of='n'), f, PLAN)
        self.assertEqual(t.pickup, PLAN.sites['N08'].xy)
        self.assertEqual(t.review_of, 'n')

    def test_cost_api_includes_time_limits_and_cross_domain_nulls(self):
        f = fleet()
        tasks, free, _ = f.candidates()
        costs = cost_table(f, tasks, free)
        self.assertEqual(costs[AIRCRAFT]['limit'], 1)
        self.assertIsNone(costs[AIRCRAFT]['first_s']['n'])
        self.assertIsNone(costs['r']['first_s']['a'])
        self.assertIsNone(costs['r']['first_s']['x'])
        self.assertEqual(costs['r']['first_s']['n'], 2.)
        self.assertAlmostEqual(costs['s']['next_s']['y']['x'], dist((4, 2), (1, 1)) / .25)
        self.assertEqual(costs['r']['reach_s']['n'], 2.)
        self.assertIsNone(costs['r']['reach_s']['a'])
        self.assertIsNotNone(costs['r']['reach_s']['x'])
        json.dumps(costs, allow_nan=False)

    def allocator(self, source, duration=1.):
        folder = self.root / str(time.monotonic_ns())
        folder.mkdir()
        file = folder / 'src.py'
        file.write_text('def allocate(snapshot):\n    ' + source + '\n')
        allocator = ExternalAllocator(file, folder, duration, lambda: {'api_version': 1})
        self.addCleanup(allocator.close)
        return allocator

    def test_large_ipc_frame_exceeds_old_128kib_limit(self):
        alloc = self.allocator("return {'size': len(snapshot['blob'])}")
        big = {'blob': 'x' * (256 * 1024)}
        self.assertEqual(alloc.request(big), {'size': 256 * 1024})

    def test_external_controls_order_without_calling_cwa(self):
        f = fleet()
        f.allocator = self.allocator("return {'r': ['y', 'n'], 'uav_1': ['a']}")
        f.allocate()
        self.assertEqual(f.queues['r'], ['y', 'n'])
        self.assertEqual(f.next_job('r')['task']['id'], 'y')
        self.assertEqual(f.latest['bids'], [])

    def test_invalid_foreign_plans_are_rejected_atomically(self):
        for routes in ({'r': ['n'], 's': ['n']}, {'r': ['x']}, {'uav_1': ['a', 'a']},
                       {'s': ['y'], 'r': ['invented']}, {'other': []}, ['n']):
            with self.subTest(routes=routes):
                f = fleet()
                f.allocator = self.allocator(f'return {routes!r}')
                with self.assertRaises(AllocationError):
                    f.allocate()
                self.assertTrue(f.paused)
                self.assertFalse(f.active)
                self.assertFalse(any(f.queues.values()))
                self.assertTrue(set(f.status.values()) == {'pending'})

    def test_stalled_algorithm_pauses_scheduler_without_losing_existing_lease(self):
        f = fleet()
        f.allocate(available={'r'})
        token = f.next_job('r')['token']
        f.allocator = self.allocator('import time; time.sleep(10)', .1)
        with self.assertRaises(AllocationError):
            f.allocate()
        self.assertEqual(f.active['r'][1], token)
        self.assertTrue(f.finish('r', token, 'succeeded', 'evidence'))

    def test_install_is_immutable_and_does_not_execute_code(self):
        f = self.root / 'student.py'
        f.write_text("raise RuntimeError('not run at install')\ndef decide(snapshot): return None\n")
        digest = install(f, self.root)
        self.assertEqual(digest, install(f, self.root))
        f.write_text("def decide(snapshot): return None\n")
        self.assertNotEqual(digest, install(f, self.root))
        old = self.root / (digest + '.py')
        old.chmod(0o600)
        old.write_text(f.read_text())
        with self.assertRaises(ValueError):
            resolve(digest, self.root)

    def test_planner_owns_shutdown_of_both_callback_processes(self):
        source = self.root / 'student.py'
        source.write_text('def decide(snapshot): return None\ndef allocate(snapshot): return {}\n')
        for module, options, result in ((Program, {}, None), (ExternalAllocator, {'snapshot': dict}, {})):
            plugin = module(source, self.root, 1., **options)
            try:
                plugin.proc.send_signal(signal.SIGINT)
                self.assertEqual(plugin.request({}), result)
            finally:
                plugin.close()
            self.assertIsNotNone(plugin.proc.poll())
            self.assertNotIn('Traceback', (self.root / f'{plugin.filename}.log').read_text())

    def test_program_stale_decision_and_disallowed_commands(self):
        f = self.root / 'student.py'
        f.write_text("def decide(snapshot): return {'operation':'set_priority', 'data':{'id':'n','priority':'high'}}")
        program = Program(f, self.root, 1.)
        self.addCleanup(program.close)
        self.assertIsNone(program.poll(1, dict))
        deadline = time.monotonic() + 1.
        while not program.count and time.monotonic() < deadline:
            self.assertIsNone(program.poll(2, dict))
            time.sleep(.005)
        self.assertEqual(program.count, 1)
        for op in ('step', 'start', 'release', 'arm', 'write_code'):
            with self.assertRaises(ValueError):
                proposal(dict(operation=op, data={}))

    def args(self, cmd, case, label, *extra):
        return parser_for_lab().parse_args([cmd, case, '--out', str(self.root / label), *extra])

    def test_review_chain_and_tampered_audit(self):
        args = self.args('run', 'review', 'chain', '--program', str(HERE / 'programs/ground_air_review.py'))
        run = execute(args, quiet=True)
        report = audit(run, require_concurrent=True)
        self.assertEqual(report['completed'], 4)
        self.assertEqual(report['flights'][0]['profile'], 'model')
        status = json.loads((run / 'status.json').read_text())
        self.assertEqual(status['tasks']['R08']['review_of'], 'A08')
        self.assertEqual(status['tasks']['A08']['review_of'], 'G08')
        path = run / status['evidence']['A08']
        path.write_text(path.read_text().replace('"landed": true', '"landed": false'))
        with self.assertRaises(ValueError):
            audit(run)

    def test_dry_plan_cannot_dispatch(self):
        args = self.args('plan', 'air-ground', 'preview')
        with redirect_stdout(StringIO()):
            plan_only(args)
        decision = json.loads((args.out / 'decision.json').read_text())
        self.assertEqual(len(decision['output']['batches']), 3)
        self.assertNotIn('executing', (args.out / 'events.jsonl').read_text())
        self.assertFalse((args.out / 'flight').exists())

    def test_preview_uses_backend_cost_without_starting_a_simulator(self):
        seconds = {}
        for backend in ('sitl', 'gazebo'):
            args = self.args('plan', 'air-ground', 'preview-' + backend, '--backend', backend)
            with redirect_stdout(StringIO()):
                plan_only(args)
            decision = json.loads((args.out / 'decision.json').read_text())
            seconds[backend] = decision['input']['costs'][AIRCRAFT]['first_s']['A08']
            self.assertEqual(decision['input']['flight']['profile'], backend)
            self.assertEqual(decision['input']['source'], 'preview')
            self.assertNotIn('executing', (args.out / 'events.jsonl').read_text())
            self.assertFalse((args.out / 'flight').exists())
        self.assertAlmostEqual(seconds['gazebo'] - seconds['sitl'], 14.)

    def test_archive_survives_move_and_detects_tampering(self):
        args = self.args('run', 'review', 'portable', '--program', str(HERE / 'programs/ground_air_review.py'))
        run = execute(args, quiet=True)
        bundle = archive(run, self.root / 'copy')
        run.rename(self.root / 'moved')
        self.assertEqual(audit(bundle)['completed'], 4)
        text = StringIO()
        with redirect_stdout(text):
            trace(bundle)
        self.assertIn('根据 G08 的证据发起复检', text.getvalue())
        self.assertIn('根据 A08 的证据发起复检', text.getvalue())
        with self.assertRaises(ValueError):
            archive(bundle, bundle / 'recursion')
        site = bundle / 'targets.csv'
        site.write_text(site.read_text() + 'x,normal,0,0\n')
        with self.assertRaisesRegex(ValueError, 'Archived file changed'):
            audit(bundle)

    def test_configuration_changed_after_run(self):
        args = self.args('run', 'ground', 'controls', '--max-batch', '2')
        run = execute(args, quiet=True)
        config = json.loads((run / 'run.json').read_text())
        self.assertEqual(config['max_batch'], 2)
        self.assertEqual(len(config['software']['code_sha256']), 64)
        state = json.loads((run / 'status.json').read_text())
        evidence = run / next(iter(state['evidence'].values()))
        data = evidence.read_bytes()
        evidence.write_bytes(data + b' ')
        with self.assertRaisesRegex(ValueError, 'Evidence digest'):
            audit(run)
        evidence.write_bytes(data)
        (run / 'station.yaml').write_bytes(b'{}')
        with self.assertRaisesRegex(ValueError, 'Changed experiment input'):
            audit(run)

    def test_platform_clock_and_hash_cannot_change(self):
        args = self.args('run', 'ground', 'platform')
        setup(args)
        with Experiment(args) as experiment:
            data = dict(robots={k: dict(xy=r.xy, ready=True, online=True)
                                for k, r in experiment.fleet.robots.items()}, results={}, pose_sim_s=0.)
            digest = experiment.record.config['hashes']['station']
            for profile in (dict(station_sha256=digest, simulation=False),
                            dict(station_sha256='other', simulation=True)):
                with self.assertRaises(ValueError):
                    experiment.step(dict(data, platform=profile))
            data['platform'] = dict(station_sha256=digest, simulation=True, truth_map_tf=True)
            experiment.step(data)
            with self.assertRaisesRegex(ValueError, 'platform changed'):
                experiment.step(dict(data, platform=dict(data['platform'], truth_map_tf=False)))

    def test_comparison_groups_by_image_and_keeps_legacy_runs_readable(self):
        runs = []
        for label in ('a', 'b'):
            args = self.args('run', 'ground', label)
            args.fleet_image_sha256 = label * 64
            runs.append(execute(args, quiet=True))
        manifest = runs[0] / 'run.json'
        config = json.loads(manifest.read_text())
        self.assertEqual(config['software']['fleet_image_sha256'], 'a' * 64)
        with self.assertRaisesRegex(ValueError, '镜像'):
            compare(runs, self.root / 'different')
        config['software']['fleet_image_sha256'] = 'jazzy-cyclone'
        manifest.write_text(json.dumps(config))
        with self.assertRaisesRegex(ValueError, 'image ID'):
            audit(runs[0])
        del config['software']['fleet_image_sha256']
        manifest.write_text(json.dumps(config))
        audit(runs[0])
        with self.assertRaisesRegex(ValueError, '镜像'):
            compare(runs, self.root / 'unknown')

    def test_different_seeds_not_compared(self):
        runs = [execute(self.args('run', 'ground', str(n), '--seed', str(n)), quiet=True)
                for n in (42, 43)]
        with self.assertRaises(ValueError):
            compare(runs, self.root / 'invalid')

    def joint_session(self):
        args = self.args('run', 'review', 'joint')
        _, plan = setup(args)
        aircraft = mock.Mock()
        run = Experiment(args, plan=replace(plan, profile='field'), source='field',
                         connection=SimpleNamespace(permit='N08'), executor=lambda *_: aircraft)
        self.addCleanup(run.close)
        run.command('start', {})
        frame = dict(robots={k: dict(xy=run.fleet.robots[k].xy, ready=True, online=True)
                             for k in run.ground}, results={}, pose_sim_s=0.,
                     platform=dict(station_sha256=run.record.config['hashes']['station'], simulation=False))
        return run, aircraft, frame

    def test_joint_ground_waits_for_positive_landed_state_before_any_sortie(self):
        run, aircraft, frame = self.joint_session()
        for info in [dict(ready=False, phase='unknown', worker_disconnected=True),
                     dict(ready=False, phase='idle'),  # no complete telemetry yet
                     dict(ready=False, phase='idle', armed=True, grounded=False),
                     dict(ready=True, phase='idle', xy=run.plan.home, armed=True, grounded=False),
                     dict(ready=False, phase='locked', armed=False, grounded=False)]:
            aircraft.observe.return_value = info
            result = run.step(frame)
            self.assertEqual(result['commands'], [])
            self.assertTrue(result['snapshot']['field_interlock']['ground_hold'])
            self.assertFalse(run.fleet.active)
        aircraft.observe.return_value = dict(ready=False, phase='locked', armed=False, grounded=True)
        result = run.step(frame)
        self.assertFalse(result['snapshot']['field_interlock']['ground_hold'])
        self.assertEqual({cmd['robot'] for cmd in result['commands']}, run.ground)

    def test_joint_rechecks_after_allocation_before_releasing_any_ground_queue(self):
        run, aircraft, frame = self.joint_session()
        landed = dict(ready=False, phase='idle', armed=False, grounded=True)
        flying = dict(ready=True, phase='idle', armed=True, grounded=False, xy=run.plan.home)
        aircraft.observe.side_effect = [landed, flying, flying, flying, landed, landed]
        for _ in range(2):
            result = run.step(frame)
            self.assertEqual(result['commands'], [])
            self.assertTrue(result['snapshot']['field_interlock']['ground_hold'])
            self.assertFalse(run.fleet.active)
            self.assertEqual(sum(map(len, run.fleet.queues.values())), 2)
        self.assertEqual(len(run.step(frame)['commands']), 2)

    def test_joint_does_not_release_sortie_if_handoff_lost_during_allocation(self):
        run, aircraft, frame = self.joint_session()
        run.propose('add_task', dict(id='one_view', type='aerial', site='N08'))
        aircraft.observe.side_effect = [
            dict(ready=True, phase='idle', armed=True, grounded=False, xy=run.plan.home),
            dict(ready=False, phase='unknown', worker_disconnected=True)]
        self.assertEqual(run.step(frame)['commands'], [])
        self.assertFalse(run.fleet.active)
        self.assertEqual(run.fleet.queues[AIRCRAFT], ['one_view'])
        aircraft.dispatch.assert_called_once_with(None)

    def test_joint_link_loss_cancels_vehicle_leases_then_requires_ack_and_resume(self):
        run, aircraft, frame = self.joint_session()
        landed = dict(ready=False, phase='idle', armed=False, grounded=True)
        aircraft.observe.return_value = landed
        moving = run.step(frame)['commands']
        self.assertEqual(len(moving), 2)
        active = run.fleet.active.copy()
        aircraft.observe.return_value = dict(ready=False, phase='unknown', worker_disconnected=True)
        stopping = run.step(frame)
        self.assertEqual(stopping['commands'], [dict(operation='cancel', robot=c['robot'], token=c['token'])
                                                for c in moving])
        self.assertTrue(stopping['snapshot']['paused'])
        self.assertTrue(stopping['snapshot']['field_interlock']['requires_resume'])
        self.assertEqual(run.fleet.active, active)
        for cmd in moving:
            with self.assertRaisesRegex(ValueError, 'Confirm ground stops'):
                run.command('resume', {})
            frame['results'][cmd['token']] = dict(robot=cmd['robot'], outcome='canceled', evidence='')
            run.step(frame)
        self.assertFalse(run.fleet.active)
        with self.assertRaisesRegex(ValueError, 'Confirm ground stops'):
            run.command('start', {})
        aircraft.observe.return_value = landed
        self.assertEqual(run.step(frame)['commands'], [])
        self.assertEqual(sum(e['event'] == 'field_stop' for e in run.fleet.events), 1)
        run.command('resume', {})
        restarted = run.step(frame)
        self.assertFalse(restarted['snapshot']['field_interlock']['requires_resume'])
        self.assertEqual(len(restarted['commands']), 2)
        self.assertTrue({cmd['token'] for cmd in restarted['commands']}.isdisjoint(frame['results']))

    def test_field_program_cannot_release_a_ground_job_and_sortie_in_the_same_tick(self):
        run, aircraft, frame = self.joint_session()
        plan = run.plan
        aircraft.observe.return_value = dict(ready=True, xy=plan.home, phase='idle', armed=True, grounded=False)
        # The ground bridge can report a pose even if this scheduler disabled the car.
        run.fleet.set_online('robot', False)
        run.observe(frame, 0.)
        self.assertNotIn(AIRCRAFT, run.ready)
        run.fleet.set_online('robot', True)
        original = frame['robots']['robot']['xy']
        frame['robots']['robot']['xy'] = plan.home
        run.observe(frame, 0.)
        self.assertNotIn(AIRCRAFT, run.ready)
        frame['robots']['robot']['xy'] = original

        def add_view():
            run.propose('add_task', dict(id='one_view', type='aerial', site='N08'))

        with mock.patch.object(run, 'decide', side_effect=add_view):
            self.assertEqual(run.step(frame)['commands'], [])
        self.assertEqual(set(run.fleet.active), {AIRCRAFT})
        self.assertEqual(aircraft.dispatch.call_args.args[0]['site'], 'N08')
        aircraft.observe.return_value = dict(ready=False, phase='unknown')
        self.assertEqual(run.step(frame)['commands'], [])
        self.assertEqual(set(run.fleet.active), {AIRCRAFT})

    def test_synthetic_air_result_from_ground_bridge_is_ignored(self):
        args = self.args('run', 'air-ground', 'spoof')
        _, plan = setup(args)
        with Experiment(args, plan=plan, source='model', executor=ModelAircraft) as run:
            run.command('start', {})
            frame = dict(robots={k: dict(xy=run.fleet.robots[k].xy, ready=True, online=True)
                                 for k in run.ground}, results={}, pose_sim_s=0.)
            commands = run.step(frame)['commands']
            self.assertTrue(all(c['robot'] != AIRCRAFT for c in commands))
            label, token = run.fleet.active[AIRCRAFT]
            frame['results'][token] = dict(robot=AIRCRAFT, outcome='succeeded', evidence='fake')
            run.step(frame)
            self.assertEqual(run.fleet.active[AIRCRAFT], (label, token))
            frame['robots'][AIRCRAFT] = {'xy': [0, 0], 'ready': True, 'online': True}
            with self.assertRaises(ValueError):
                run.step(frame)

    def test_scenario_preserves_event_order(self):
        scenario = Scenario.load('air-ground')
        self.assertEqual([e['at'] for e in scenario.events], [0, 2, 4, 8, 10])
        bad = self.root / 'bad.yaml'
        bad.write_text(scenario.file.read_text().replace('scenes/substation.yaml', str(scenario.scene))
                       .replace('at: 4', 'at: 1'))
        with self.assertRaises(ValueError):
            Scenario.load(bad)
