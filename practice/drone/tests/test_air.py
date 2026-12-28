"""Flight tests use synthetic telemetry and a local pseudo-terminal, never a vehicle."""
import json
import os
import select
import tempfile
import unittest
from collections import deque
from contextlib import redirect_stdout
from dataclasses import replace
from io import BytesIO, StringIO
from math import dist
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from air.diagnostics import StreamWindow
from air.evidence import Capture, verify_proof, write_proof
from air.flight import Flight
from air.link import Link, serial_link
from air.plan import AIRCRAFT, FlightPlan
from air.preflight import check_camera, status
from air.telemetry import (
    ACTIVE,
    HOLD,
    IN_AIR,
    LAND,
    OFFBOARD,
    ON_GROUND,
    STANDBY,
    State,
)
from air.worker import Connection, Controller
from air.world import Camera, World
from PIL import Image
from pymavlink.dialects.v20 import common as mav

HERE = Path(__file__).resolve().parents[1]
FIXTURE = HERE / 'plans/air-sitl.json'
GPS = (32., 118.)


def initial(field=False):
    return State(HOLD, field, ACTIVE if field else STANDBY, IN_AIR if field else ON_GROUND,
                 (0., 0., -4. if field else 0.), (0., 0., 0.), (0., 0., 0.), GPS, GPS,
                 83, True, True, 12000)


def request(token='test01'):
    return dict(operation='execute', robot=AIRCRAFT, site='N08', task='A08', token=token)


class FlightTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.plan = FlightPlan.load(FIXTURE, 'sitl')
        self.field = replace(self.plan, profile='field', home_gps=GPS)

    def load(self, **patch):
        path = self.folder / 'test.json'
        path.write_text(json.dumps(dict(json.loads(FIXTURE.read_text()), **patch)))
        return FlightPlan.load(path, 'sitl')

    def test_frames_roundtrip_and_sign(self):
        for yaw in (0, 34., -60., 90., 180.):
            plan = replace(self.plan, yaw_deg=yaw)
            ned = plan.to_ned((1., -1.), 4., (7., -9., 3.))
            self.assertLess(dist(plan.from_ned(ned, (7., -9., 3.)), (1., -1., 4.)), 1e-9)
        self.assertEqual(self.plan.to_ned((1., -1.), 4., (0., 0., 0.)), (-2., 4., -4.))

    def test_reject_bad_plan_and_unsafe_entire_leg(self):
        site = dict(id='view', xy=[5, 1], equipment='unit')
        for change in (dict(height_m=True), dict(radius_m=float('inf')), dict(height_m=6),
                       dict(sites=[site, site]), dict(sites=[]), dict(sites=[dict(site, xy=[40, 1])]),
                       dict(sites=[site], keepouts=[dict(xy=[1., 1.], radius_m=.2)]),
                       dict(frame='odom'), dict(extra='unknown'), dict(profile='field')):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.load(**change)
        for path in (FIXTURE, HERE / 'plans/air-field.template.json'):
            with self.assertRaises(ValueError):
                FlightPlan.load(path, 'field')

    def test_field_plan_offline_has_no_serial_side_effects(self):
        path = self.folder / 'test-field.json'
        path.write_text(json.dumps(dict(json.loads(FIXTURE.read_text()), profile='field', home_wgs84=GPS)))
        args = SimpleNamespace(air_plan=path, serial=None, seconds=10.)
        output = StringIO()
        with mock.patch('air.preflight.serial_link') as link, redirect_stdout(output):
            status(args)
            report = json.loads(output.getvalue())
            self.assertEqual(report['check'], 'plan_only')
            self.assertEqual(report['views'][1]['target_ned_relative_to_home_m'], [-2., 4., -4.])
            self.assertNotIn('home_wgs84', report)
            for invalid in (None, FIXTURE, HERE / 'plans/air-field.template.json'):
                args.air_plan = invalid
                with self.assertRaises(ValueError):
                    status(args)
            link.assert_not_called()

    def test_camera_probe_does_not_open_a_flight_link_or_keep_the_image(self):
        saved = []
        sample = next((HERE.parents[1] / 'docs/results/gazebo-review/flight').glob('*/frame.png'))

        def camera(_device, output):
            capture = Capture(None, output)
            capture.file.write_bytes(sample.read_bytes())
            saved.append(capture.file)
            return capture

        with self.assertRaises(ValueError):
            check_camera(FIXTURE)
        with mock.patch('air.preflight.camera_device', return_value='dummy'), \
                mock.patch('air.preflight.Capture', side_effect=camera), \
                mock.patch('air.preflight.serial_link') as link, redirect_stdout(StringIO()) as output:
            status(SimpleNamespace(seconds=10, serial=None, camera='dummy', air_plan=None))
            self.assertEqual(json.loads(output.getvalue()), dict(check='camera_only', width=640, height=480,
                                                                 frame_saved=False))
            link.assert_not_called()
        self.assertFalse(saved[0].exists())

    def test_handoff_requires_pilot_correct_home_and_good_health(self):
        state = initial(True)
        self.assertEqual(state.readiness(self.field), '')
        for patch in (dict(mode=OFFBOARD), dict(gps_home=(30., 118.)), dict(problem='stale'),
                      dict(gps_position=(32., 119.)), dict(armed=False), dict(landed=ON_GROUND),
                      dict(velocity=(1., 0., 0.)), dict(ned=(0., 0., 0.)), dict(battery=39),
                      dict(estimation_ok=False), dict(system=5)):
            with self.subTest(patch=patch), self.assertRaises(ValueError):
                Flight(self.field, 'N08', replace(state, **patch), 0.)
        with self.assertRaises(ValueError):
            Connection(sitl=HERE, serial='dummy').validate(self.plan)
        with self.assertRaises(ValueError):
            Connection().validate(self.field)

    def test_no_field_arm_or_reentry_after_pilot_takeover(self):
        state = initial(True)
        flight = Flight(self.field, 'N08', state, 0.)
        commands = [flight.tick(state, i / 20).command for i in range(1, 33)]
        self.assertEqual([c for c in commands if c], ['offboard'])
        active = replace(state, mode=OFFBOARD)
        out = flight.tick(active, 1.65)
        self.assertIsNone(out.command)
        self.assertEqual(flight.phase, 'outbound')
        self.assertIsNone(flight.tick(state, 1.70).target)
        self.assertEqual(flight.phase, 'handoff')
        self.assertIsNone(flight.tick(active, 1.75).target)
        self.assertIsNone(flight.outcome)
        stream = BytesIO()
        link = Link(stream, 1)
        for command in ('arm', 'reset_sitl'):
            with self.assertRaises(ValueError):
                link.send(None, command, 0)
        self.assertFalse(stream.getvalue())

    def test_discontinuity_and_stale_link_do_not_fabricate_outcome(self):
        state = initial(True)
        for change in (None, replace(state, problem='stale GPS'), replace(state, system=5),
                       replace(state, boot_ms=100), replace(state, ned=(0., 3., -4.)),
                       replace(state, home=(1., 0., 0.))):
            flight = Flight(self.field, 'N08', state, 0.)
            output = flight.tick(change, .05)
            self.assertIsNone(output.command)
            self.assertIsNone(output.target)
            self.assertEqual(flight.phase, 'handoff')
            self.assertIsNone(flight.outcome)
        for dt, rejection in ((.5, ''), (.05, 'denied')):
            flight = Flight(self.field, 'N08', state, 0.)
            self.assertIsNone(flight.tick(state, dt, rejected=rejection).target)
            self.assertEqual(flight.phase, 'handoff')

    def follow(self, *, cancelled=False, camera=True, field=True, battery=80, jump=False):
        # Perfect position tracking is a fixture to exercise state transitions, not a physics test.
        plan = self.field if field else self.plan
        state = initial(field)
        flight = Flight(plan, 'N08', state, 0.)
        commands, capture = [], None
        for i in range(1, 1200):
            t = i / 20.
            state = replace(state, boot_ms=12000 + i * 50)
            if flight.phase == 'outbound' and t > 3.:
                state = replace(state, battery=battery)
            output = flight.tick(state, t, cancel='test cancel' if cancelled and t > 3. else '',
                                 capture_result=capture)
            if output.command:
                commands.append(output.command)
            if output.command == 'offboard':
                state = replace(state, mode=OFFBOARD)
            elif output.command == 'arm':
                state = replace(state, armed=True, system=ACTIVE)
            elif output.command == 'land':
                self.assertIsNone(flight.outcome)
                state = replace(state, mode=LAND)
            if output.target and state.armed:
                if flight.phase == 'climb':
                    z = max(output.target[2], state.ned[2] - .1)
                    state = replace(state, ned=(0., 0., z), landed=IN_AIR)
                else:
                    state = replace(state, ned=output.target, landed=IN_AIR)
            if output.capture:
                self.assertIsNone(flight.outcome)
                self.assertLessEqual(dist(state.ned, flight.view), .55)
                capture = camera
            if flight.land_seen:
                if not jump and state.ned[2] < -.1:
                    state = replace(state, ned=(*state.ned[:2], state.ned[2] + .1))
                else:
                    state = replace(state, armed=False, system=STANDBY, landed=ON_GROUND, ned=(0., 0., 0.))
            if flight.outcome:
                return flight, commands, state, t
        self.fail(f'Missing terminal receipt in {flight.phase}')

    def test_sitl_arm_climb_dwell_and_confirmed_landing(self):
        flight, commands, state, now = self.follow(field=False)
        self.assertEqual(commands, ['offboard', 'arm', 'land'])
        self.assertEqual(flight.outcome, 'succeeded')
        path = write_proof(self.folder, request(), flight, state, now)
        self.assertTrue(verify_proof(path, 'test01', 'A08', 'sitl', plan=self.plan)['landed'])
        for token, task, profile in (('old', 'A08', 'sitl'), ('test01', 'A07', 'sitl'),
                                     ('test01', 'A08', 'field')):
            with self.assertRaises(ValueError):
                verify_proof(path, token, task, profile)

    def test_gazebo_uses_workshop_plan_and_never_accepts_a_serial_device(self):
        file = HERE / 'plans/air-gazebo.json'
        plan = FlightPlan.load(file, 'gazebo')
        Connection(gazebo='podman').validate(plan)
        for connection in (Connection(gazebo='docker', serial='device'), Connection(sitl=HERE),
                           Connection(gazebo='docker', sitl=HERE), Connection(gazebo='unknown')):
            with self.assertRaises(ValueError):
                connection.validate(plan)
        for changes in (dict(height_m=4), dict(home_xy=[2, 1]), dict(map_yaw_deg=13)):
            modified = self.folder / 'flight.json'
            modified.write_text(json.dumps(dict(json.loads(file.read_text()), **changes)))
            with self.assertRaises(ValueError):
                FlightPlan.load(modified, 'gazebo')
        with self.assertRaises(ValueError):
            Link(BytesIO(), 1).gazebo_station(9.)

    def test_gazebo_frame_requires_new_stamp_and_nearby_pose(self):
        world = World.__new__(World)
        world.clock, world.poses = 5.25, deque([(4., (-4., -3., 11.))])
        frame = SimpleNamespace(pixel_format_type=3, width=16, height=16, step=48, data=bytes(768))
        camera = Camera(world, self.folder, 5.)
        world.frame = 5., frame
        self.assertIsNone(camera.poll())
        world.frame = 5.2, frame
        self.assertIsNone(camera.poll())
        world.poses.append((5.21, (-4.7, -3., 11.)))
        self.assertTrue(camera.poll())
        self.assertEqual(camera.sample['truth_xyz'], (-4.7, -3., 11.))
        self.assertTrue(camera.file.is_file())

    def test_wrong_actual_position_or_reused_camera_proof_rejected(self):
        self.plan = FlightPlan.load(HERE / 'plans/air-gazebo.json', 'gazebo')
        flight, _, state, now = self.follow(field=False)
        self.assertEqual(flight.outcome, 'succeeded')
        obs = flight.observation
        obs.update(truth_xyz=obs['xyz'], dwell_end_sim_s=obs['elapsed_s'] - .1,
                   frame_sim_s=obs['elapsed_s'])
        Image.new('RGB', (24, 24)).save(self.folder / 'frame.png')
        world = SimpleNamespace(position=lambda t: (*self.plan.home, 0.))
        proof = Path(write_proof(self.folder, request(), flight, state, now, world=world))
        original = json.loads(proof.read_text())
        for change in (dict(truth_xyz=[0, 0, 11]), dict(frame_sim_s=obs['dwell_end_sim_s']),
                       dict(frame_sim_s=obs['elapsed_s'] + 1)):
            proof.write_text(json.dumps(dict(original, observation=dict(obs, **change))))
            with self.assertRaises(ValueError):
                verify_proof(proof, 'test01', 'A08', 'gazebo', plan=self.plan)

    def test_field_requires_frame_and_rejects_tampering(self):
        flight, commands, state, now = self.follow()
        self.assertEqual(commands, ['offboard', 'land'])
        self.assertEqual(flight.outcome, 'succeeded')
        with self.assertRaises(FileNotFoundError):
            write_proof(self.folder, request(), flight, state, now)
        image = self.folder / 'frame.png'
        Image.new('RGB', (64, 32)).save(image)
        path = write_proof(self.folder, request(), flight, state, now)
        verify_proof(path, 'test01', 'A08', 'field', plan=self.field)
        Image.new('RGB', (64, 32), 'green').save(image)
        with self.assertRaises(ValueError):
            verify_proof(path, 'test01', 'A08', 'field', plan=self.field)

    def test_cancellation_low_battery_and_missed_frame_do_not_complete(self):
        for kwargs in (dict(cancelled=True), dict(camera=False), dict(camera=None), dict(battery=25), dict(jump=True)):
            with self.subTest(kwargs=kwargs):
                flight, commands, _, _ = self.follow(**kwargs)
                self.assertEqual(commands, ['offboard', 'land'])
                self.assertEqual(flight.outcome, 'failed')
                self.assertTrue(flight.reason)

    def test_worker_confirms_ground_only_with_fresh_disarmed_and_landed_telemetry(self):
        pilot = Controller(self.field, Connection(permit='N08'), self.folder, Link(BytesIO(), 1))
        landed = replace(initial(True), armed=False, landed=ON_GROUND)
        self.assertTrue(pilot.status(landed, 1.)['grounded'])
        for state in (None, replace(landed, problem='stale HEARTBEAT'),
                      replace(landed, armed=True), replace(landed, landed=IN_AIR)):
            self.assertFalse(pilot.status(state, 2.).get('grounded'))

    def test_reordered_leases_and_consumed_field_permit(self):
        state = initial(True)
        link = Link(BytesIO(), 1)
        pilot = Controller(self.field, Connection(permit='N08'), self.folder, link)
        pilot.expires = 100.
        pilot.ready(state, 1.)
        pilot.command(request(), state, 3.)
        pilot.command(request('second'), state, 3.1)
        self.assertEqual(pilot.job['token'], 'test01')
        pilot.command(dict(request('stale'), operation='cancel'), state, 3.2)
        self.assertFalse(pilot.cancel)
        pilot.terminal(request(), 'succeeded', evidence='proof')
        pilot.command(request(), state, 3.3)
        self.assertIsNone(pilot.flight)
        self.assertIn('consumed', pilot.ready(state, 5.))
        other = Controller(self.field, Connection(permit='N01'), self.folder, link)
        other.command(request(), state, 2.)
        self.assertIn('unapproved', other.result['reason'])

    def test_cancel_before_execution_and_expired_permit(self):
        pilot = Controller(self.field, Connection(permit='N08'), self.folder, Link(BytesIO(), 1))
        pilot.expires = 1.
        self.assertIn('expired', pilot.ready(initial(True), 2.))
        pilot.command(dict(request(), operation='cancel'), initial(True), 3.)
        pilot.command(request(), initial(True), 4.)
        self.assertEqual(pilot.result['outcome'], 'failed')
        self.assertIsNone(pilot.flight)


class WireTests(unittest.TestCase):
    @staticmethod
    def packet(system=1, boot=12000, flags=55, *, armed=False, mode=HOLD,
               landed=ON_GROUND, ned=(0., 0., 0.)):
        stream = BytesIO()
        tx = mav.MAVLink(stream, srcSystem=system, srcComponent=1)
        tx.heartbeat_send(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_PX4, 128 if armed else 0,
                          mode[0] << 16 | mode[1] << 24, ACTIVE if armed else STANDBY)
        tx.home_position_send(320000000, 1180000000, 0, 0., 0., 0., (1, 0, 0, 0), 0., 0., 0.)
        tx.gps_raw_int_send(0, 3, 320000000, 1180000000, 0, 20, 50, 0, 0, 15)
        tx.global_position_int_send(boot, 320000000, 1180000000, 0, 0, 0, 0, 0, 0)
        tx.extended_sys_state_send(0, landed)
        tx.estimator_status_send(0, flags, 0., 0., 0., 0., 0., 0., .32, .45)
        tx.sys_status_send(0, 0, 1 << 28, 0, 16500, 10, 88, 0, 0, 0, 0, 0, 0)
        tx.local_position_ned_send(boot, *ned, 0., 0., 0.)
        return stream.getvalue()

    def test_passive_window_keeps_earlier_gaps_without_counting_the_same_poll_twice(self):
        window = StreamWindow(10.)
        window.sample({'LOCAL_POSITION_NED': 10.1})
        window.sample({'LOCAL_POSITION_NED': 10.1})
        window.sample({'LOCAL_POSITION_NED': 11.1})
        report = window.summary(11.2, {'LOCAL_POSITION_NED': 11.1}, None)
        local = report['streams']['LOCAL_POSITION_NED']
        self.assertEqual(local['updates_seen'], 2)
        self.assertEqual(local['max_silence_s'], 1.)
        self.assertTrue(local['exceeded_limit'])
        self.assertTrue(local['fresh_at_end'])
        self.assertIn('HEARTBEAT', report['missing'])
        self.assertFalse(report['complete_at_end'])
        self.assertIsNone(report['streams']['HOME_POSITION']['first_s'])

    def test_passive_status_saves_a_location_free_report_even_when_the_link_is_incomplete(self):
        for missing in (True, False):
            with self.subTest(missing=missing), tempfile.TemporaryDirectory() as folder:
                self.check_passive_report(Path(folder) / 'bench.json', missing)

    def check_passive_report(self, dest, missing):
        args = SimpleNamespace(air_plan=None, serial='/dev/test', system=1, baud=115200, seconds=1., report=dest)
        wire, output = BytesIO(), StringIO()
        clock = 0.

        def feed(delay):
            nonlocal clock
            clock += delay
            if not missing:
                wire.seek(0)
                wire.write(self.packet(boot=12000 + int(clock * 1000)))
                wire.seek(0)

        feed(0.)
        with (mock.patch('air.preflight.serial_link') as device, redirect_stdout(output),
              mock.patch('air.preflight.sleep', side_effect=feed),
              mock.patch('air.preflight.monotonic', side_effect=lambda: clock)):
            device.return_value.__enter__.return_value = Link(wire, 1)
            if missing:
                with self.assertRaisesRegex(RuntimeError, 'telemetry'):
                    status(args)
            else:
                status(args)
            before = dest.read_bytes()
            text = output.getvalue()
            report = json.loads(text)
            self.assertEqual(report, json.loads(before))
            self.assertEqual(report['complete_at_end'], not missing)
            self.assertEqual(len(report['missing']), 8 if missing else 0)
            for sensitive in ('gps_home', 'gps_position', 'ned"', '/dev/test', '118.0'):
                self.assertNotIn(sensitive, text)
            with self.assertRaisesRegex(ValueError, 'new path'):
                status(args)
            self.assertEqual(dest.read_bytes(), before)
            device.assert_called_once()

    def test_passive_report_does_not_print_location_when_port_disconnects(self):
        with tempfile.TemporaryDirectory() as folder:
            dest = Path(folder) / 'interrupted.json'
            args = SimpleNamespace(air_plan=None, serial='/dev/test', system=1, baud=115200, seconds=1., report=dest)
            with mock.patch('air.preflight.serial_link') as device, redirect_stdout(StringIO()) as output:
                link = device.return_value.__enter__.return_value
                link.telemetry.times = {}
                link.read.side_effect = OSError('private path /dev/test')
                with self.assertRaisesRegex(RuntimeError, 'telemetry'):
                    status(args)
            report = json.loads(dest.read_text())
            self.assertFalse(report['complete_at_end'])
            self.assertEqual(report['telemetry_problem'], 'serial read failed')
            self.assertNotIn('/dev/test', output.getvalue())

    def test_pty_decodes_px4_without_writing_and_ignores_other_systems(self):
        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        with serial_link(os.ttyname(slave), 1, 115200) as link:
            os.write(master, self.packet(system=2))
            self.assertTrue(select.select([link.stream.fileno()], [], [], 1.)[0])
            self.assertIsNone(link.read(1.))
            os.write(master, self.packet())
            self.assertTrue(select.select([link.stream.fileno()], [], [], 1.)[0])
            state = link.read(1.1)
            self.assertEqual(state.readiness(FlightPlan.load(FIXTURE, 'sitl')), '')
            self.assertFalse(select.select([master], [], [], .02)[0])
            self.assertIn('LOCAL_POSITION_NED', link.read(1.6).problem)
            os.write(master, self.packet(boot=11999))
            self.assertTrue(select.select([link.stream.fileno()], [], [], 1.)[0])
            self.assertIn('LOCAL_POSITION_NED', link.read(1.7).problem)

    def test_serial_handoff_sends_only_permitted_commands_and_locks_after_one_visit(self):
        """A PTY contrasts wire-level output with synthetic pilot and camera feedback."""
        plan = replace(FlightPlan.load(FIXTURE, 'sitl'), profile='field', home_gps=GPS)
        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        # Exercise the same serial framing and Controller as a field link. No physical device.
        stream = mav.MAVLink(None)
        mode, ned, armed = HOLD, (0., 0., -4.), True
        commands, targets = [], []
        sample = next((HERE.parents[1] / 'docs/results/gazebo-review/flight').glob('*/frame.png'))

        def camera(device, output):
            capture = Capture(None, output)
            capture.file.write_bytes(sample.read_bytes())
            return capture

        with tempfile.TemporaryDirectory() as folder, serial_link(os.ttyname(slave), 1, 115200) as link, \
                mock.patch('air.worker.Capture', side_effect=camera) as frames:
            pilot = Controller(plan, Connection(permit='N08'), Path(folder), link)
            for tick in range(700):
                now = tick / 20.
                if mode == LAND:
                    ned = (*ned[:2], min(0., ned[2] + .05))
                    armed = ned[2] < 0
                packet = self.packet(boot=12000 + 50 * tick, mode=mode, armed=armed, ned=ned,
                                     landed=IN_AIR if armed else ON_GROUND)
                self.assertEqual(os.write(master, packet), len(packet))
                self.assertTrue(select.select([slave], [], [], .5)[0])
                state = link.read(now)
                if tick == 22:
                    pilot.command(request(), state, now)
                pilot.advance(state, now)
                info = pilot.status(state, now)
                if pilot.result:
                    break
                while select.select([master], [], [], 0.)[0]:
                    for msg in stream.parse_buffer(os.read(master, 4096)) or ():
                        if msg.get_type() == 'SET_POSITION_TARGET_LOCAL_NED':
                            self.assertEqual(msg.coordinate_frame, mav.MAV_FRAME_LOCAL_NED)
                            targets.append((msg.x, msg.y, msg.z))
                            ned = targets[-1]  # Ideal tracking, not simulated real-world dynamics.
                        elif msg.get_type() == 'COMMAND_LONG':
                            commands.append(msg.command)
                            if msg.command == mav.MAV_CMD_DO_SET_MODE:
                                mode = OFFBOARD
                            elif msg.command == mav.MAV_CMD_NAV_LAND:
                                mode = LAND
                        else:
                            self.assertEqual(msg.get_type(), 'HEARTBEAT')
            self.assertEqual(commands, [mav.MAV_CMD_DO_SET_MODE, mav.MAV_CMD_NAV_LAND])
            self.assertGreater(len(targets), 100)
            self.assertTrue(any(dist(xyz, (-4., -1.71, -4.)) < .05 for xyz in targets))
            frames.assert_called_once()
            self.assertEqual(info['phase'], 'locked')
            self.assertEqual(pilot.result['outcome'], 'succeeded')
            verify_proof(pilot.result['evidence'], 'test01', 'A08', 'field', plan=plan)
            pilot.command(request('unexpected'), state, now + .1)
            self.assertIsNone(pilot.flight)
            self.assertFalse(select.select([master], [], [], .01)[0])

    def test_interrupted_serial_write_is_not_retried_or_reported_as_success(self):
        from serial import SerialTimeoutException

        stream = mock.Mock()
        stream.write.side_effect = SerialTimeoutException('Write timeout')
        link = Link(stream, 1)
        with self.assertRaises(SerialTimeoutException):
            link.send((0., 0., -4.), 'offboard', 12000)
        stream.write.assert_called_once()
        self.assertIsNone(link.pending)

    def test_invalid_estimate_and_reboot_never_mark_ready(self):
        link = Link(BytesIO(self.packet(flags=0)), 1)
        self.assertFalse(link.read(1.).estimation_ok)
        link.stream = BytesIO(self.packet(boot=100))
        self.assertIsNone(link.read(2.))

    def test_rejected_command_requires_matching_sender_and_target(self):
        stream = BytesIO()
        link = Link(stream, 1)
        link.send(None, 'offboard', 11000)
        for source, target, rejected in ((5, 245, False), (1, 244, False), (1, 245, True)):
            packet = BytesIO()
            tx = mav.MAVLink(packet, srcSystem=source, srcComponent=1)
            tx.command_ack_send(mav.MAV_CMD_DO_SET_MODE, mav.MAV_RESULT_DENIED,
                                0, 0, target, mav.MAV_COMP_ID_ONBOARD_COMPUTER)
            link.stream = BytesIO(packet.getvalue())
            link.read(1.)
            self.assertEqual(bool(link.rejection), rejected)

    def test_command_ack_in_progress_keeps_pending_until_terminal_ack(self):
        link = Link(BytesIO(), 1)
        link.send(None, 'offboard', 11000)
        pending_cmd = link.pending
        packet = BytesIO()
        tx = mav.MAVLink(packet, srcSystem=1, srcComponent=1)
        tx.command_ack_send(mav.MAV_CMD_DO_SET_MODE, mav.MAV_RESULT_IN_PROGRESS,
                            0, 0, 245, mav.MAV_COMP_ID_ONBOARD_COMPUTER)
        link.stream = BytesIO(packet.getvalue())
        link.read(1.)
        self.assertEqual(link.pending, pending_cmd)
        self.assertFalse(link.rejection)
        packet = BytesIO()
        tx = mav.MAVLink(packet, srcSystem=1, srcComponent=1)
        tx.command_ack_send(mav.MAV_CMD_DO_SET_MODE, mav.MAV_RESULT_TEMPORARILY_REJECTED,
                            0, 0, 245, mav.MAV_COMP_ID_ONBOARD_COMPUTER)
        link.stream = BytesIO(packet.getvalue())
        link.read(1.05)
        self.assertIsNone(link.pending)
        self.assertIn('rejected', link.rejection)

    def test_landing_phase_enforces_flight_deadline(self):
        plan = FlightPlan.load(FIXTURE, 'sitl')
        state = initial(False)
        flight = Flight(plan, 'N08', state, 0.)
        flight.phase = 'landing'
        flight.entered = 10.
        flight.land_seen = True
        flight.deadline = 12.
        flight.previous = 11.9
        flight.last_position = (0., 0., -2.)
        flying = replace(state, mode=LAND, armed=True, system=ACTIVE, landed=IN_AIR,
                         ned=(0., 0., -2.), boot_ms=12100)
        out = flight.tick(flying, 12.0)
        self.assertIsNone(out.target)
        self.assertIsNone(out.command)
        self.assertEqual(flight.phase, 'handoff')
        self.assertIn('deadline', flight.reason)

    def test_gazebo_camera_rejects_frame_newer_than_worker_now(self):
        with tempfile.TemporaryDirectory() as folder:
            world = World.__new__(World)
            world.clock = 5.30
            world.poses = deque([(5.20, (-4.7, -3., 11.))])
            frame = SimpleNamespace(pixel_format_type=3, width=16, height=16, step=48, data=bytes(768))
            world.frame = (5.20, frame)
            camera = Camera(world, Path(folder), 5.0)
            self.assertIsNone(camera.poll(now=5.15))
            self.assertTrue(camera.poll(now=5.20))
            self.assertEqual(camera.sample['frame_sim_s'], 5.20)

    def test_world_snapshot_clock_tracks_monotonic_sim_time(self):
        import threading
        world = World.__new__(World)
        world._lock = threading.Lock()
        world.clock = 1.0
        world.last_tick = 10.0
        world._time(SimpleNamespace(sim=SimpleNamespace(sec=2, nsec=500_000_000)))
        clock, tick = world.snapshot_clock()
        self.assertEqual(clock, 2.5)
        self.assertGreaterEqual(tick, 10.0)
        world._time(SimpleNamespace(sim=SimpleNamespace(sec=2, nsec=0)))
        self.assertEqual(world.snapshot_clock()[0], 2.5)
