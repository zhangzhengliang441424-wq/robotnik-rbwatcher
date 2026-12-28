"""Device-free tests for the Python API, local socket, ownership and flight logs."""
import json
import os
import sys
import unittest
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from subprocess import run
from tempfile import TemporaryDirectory
from threading import Thread
from types import SimpleNamespace
from unittest.mock import Mock, patch

from practice.drone import Drone, DroneError
from practice.drone.__main__ import flight
from practice.drone.air.plan import AIRCRAFT, FlightPlan
from practice.drone.client import ROOT
from practice.drone.console import Mission, listener, serve
from practice.drone.records import prepare
from practice.drone.runtime import PLANS, output, simulation

PLAN = PLANS / 'air-gazebo.json'


class ConsoleTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        stream = redirect_stdout(StringIO())
        stream.__enter__()
        self.addCleanup(stream.__exit__, None, None, None)
        self.executor = Mock()
        self.executor.observe.return_value = dict(profile='gazebo', phase='idle', ready=True,
                                                  armed=False, grounded=True, reason='')
        plan = FlightPlan.load(PLAN, 'gazebo')
        self.mission = Mission(plan, self.root, self.executor)

    def test_import_and_inspection_without_ros_mavlink_or_solver(self):
        code = ("from practice.drone import Drone; import sys; "
                "assert not {'rclpy','pymavlink','scipy','sklearn','numpy','session','inspection'} & sys.modules.keys()")
        run([sys.executable, '-S', '-c', code], cwd=ROOT, check=True)
        result = run([sys.executable, '-S', '-m', 'practice.drone', 'sites', '--json'], cwd=ROOT,
                     capture_output=True, check=True, text=True)
        data = json.loads(result.stdout)
        self.assertEqual(data['sites']['N08']['height_m'], 11)
        self.assertEqual(data['profile'], 'gazebo')

    def test_simulation_socket_does_not_accept_manual_control_or_physical_devices(self):
        self.mission.poll()
        for data in ([], {'action': 'arm'}, {'action': 'goto', 'x': 2},
                     {'action': 'visit', 'site': 'N08', 'serial': 'anything'},
                     {'action': 'visit', 'site': '../N08'}, {'action': 'visit', 'site': 'N02'}):
            with self.assertRaises(ValueError):
                self.mission.handle(data)
        self.assertIsNone(self.mission.active)
        self.assertFalse((self.root / 'events.jsonl').exists())
        with self.assertRaisesRegex(ValueError, '仿真'):
            serve(None, SimpleNamespace(plan=SimpleNamespace(profile='field')))

    def test_clients_receive_the_same_token_and_cannot_take_over(self):
        self.mission.poll()
        token = self.mission.submit('N08')['token']
        for command in (dict(action='visit', site='N01'), dict(action='stop'),
                        dict(action='cancel', token='other'), dict(action='result', token='other')):
            with self.assertRaises(ValueError):
                self.mission.handle(command)
        for _ in range(2):
            self.mission.handle(dict(action='cancel', token=token))
        self.mission.poll()
        self.assertEqual(self.executor.dispatch.call_args.args[0]['operation'], 'cancel')
        self.assertIsNone(self.mission.handle(dict(action='result', token=token)))
        self.executor.observe.return_value.update(phase='locked', ready=False,
                                                  result=dict(token=token, robot=AIRCRAFT, outcome='failed',
                                                              reason='operator cancellation'))
        self.mission.poll()
        self.mission.poll()
        self.assertEqual(self.mission.handle(dict(action='result', token=token))['outcome'], 'failed')
        rows = (self.root / 'events.jsonl').read_text().splitlines()
        self.assertEqual([json.loads(row)['event'] for row in rows], ['submitted', 'cancel', 'finished'])
        self.assertEqual(self.mission.handle({'action': 'status'})['completed'], 0)

    def test_no_receipt_inferred_from_broken_or_stale_feed(self):
        self.mission.poll()
        token = self.mission.submit('N08')['token']
        self.executor.observe.return_value.update(result=dict(robot=AIRCRAFT, token='previous', outcome='succeeded'))
        self.mission.poll()
        self.assertEqual(self.mission.active['token'], token)
        self.executor.observe.return_value.update(worker_disconnected=True)
        with self.assertRaisesRegex(RuntimeError, '断开'):
            self.mission.poll()
        self.assertEqual(self.mission.results, {})

    def test_print_current_flight_phase_once(self):
        def report(token, on_update):
            self.assertEqual(token, 'flight01')
            for phase in ('climb', 'climb', 'return', 'landing'):
                on_update(dict(phase=phase))
            return dict(outcome='succeeded')

        client = Mock()
        client.submit.return_value = 'flight01'
        client.wait.side_effect = report
        with redirect_stdout(StringIO()) as output:
            flight(client, SimpleNamespace(site='N08', no_wait=False))
        self.assertEqual([line for line in output.getvalue().splitlines() if line.startswith('飞行阶段')],
                         ['飞行阶段 爬升', '飞行阶段 返航', '飞行阶段 降落'])

    def test_wait_timeout_does_not_cancel_or_resubmit(self):
        client = Drone(self.root / 'socket')
        with patch.object(client, '_request', return_value=None) as call, \
                patch('practice.drone.client.monotonic', side_effect=[1., 4.]):
            with self.assertRaises(TimeoutError):
                client.wait('existing', timeout=2.)
            call.assert_called_once_with('result', token='existing')
        for invalid in (-1, float('inf'), float('nan'), True):
            with self.assertRaises(ValueError):
                client.wait_ready(invalid)

    def test_private_listener_is_exclusive_and_usable_without_a_planner(self):
        endpoint = self.root / 'owner/control.sock'
        client = Drone(endpoint)
        with listener(endpoint) as channel:
            self.assertEqual(endpoint.parent.stat().st_mode & 0o777, 0o700)
            with self.assertRaisesRegex(RuntimeError, '已有'):
                with listener(endpoint):
                    self.fail('acquired the same console twice')
            worker = Thread(target=serve, args=(channel, self.mission), daemon=True)
            worker.start()
            try:
                self.assertEqual(client.wait_ready(3.)['profile'], 'gazebo')
                with self.assertRaises(DroneError):
                    client.submit('INVALID')
                self.assertTrue(client.status()['ready'])
                client.stop()
            finally:
                self.mission.stopping = True
                worker.join(timeout=2.)
            self.assertFalse(worker.is_alive())
        self.assertFalse(endpoint.exists())

    def test_non_socket_and_insecure_parent_are_not_replaced(self):
        target = self.root / 'ordinary-file'
        target.write_text('keep me')
        with self.assertRaises(OSError):
            with listener(target):
                self.fail('replaced a file')
        self.assertEqual(target.read_text(), 'keep me')
        shared = self.root / 'shared'
        shared.mkdir()
        os.chmod(shared, 0o755)
        with self.assertRaises(ValueError):
            with listener(shared / 'socket'):
                self.fail('accepted a shared directory')

    def test_simulator_and_records_do_not_reuse_arbitrary_paths(self):
        for name in ('../../other', '.run', '/', 'space name'):
            with self.assertRaises(ValueError):
                output(name)
        folder = self.root / 'original'
        plan = FlightPlan.load(PLAN, 'gazebo')
        prepare(folder, PLAN, plan, 'a' * 64)
        with self.assertRaises(FileExistsError):
            prepare(folder, PLAN, plan, 'b' * 64)
        self.assertEqual(json.loads((folder / 'session.json').read_text())['fleet_image_sha256'], 'a' * 64)
        with self.assertRaises(ValueError):
            with simulation(SimpleNamespace(backend='sitl', attach=True, gui=False)):
                self.fail('SIH should not attach to a scene')
