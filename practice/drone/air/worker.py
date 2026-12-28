"""PX4 link owner. Run at 20 Hz in a separate process, outside ROS and the MILP."""
import json
import math
import signal
import traceback
from dataclasses import dataclass
from hashlib import file_digest, sha256
from pathlib import Path
from time import monotonic, sleep

from .evidence import Capture, camera_device, write_proof
from .flight import Flight
from .link import serial_link, sitl_link
from .plan import AIRCRAFT, FlightPlan, identifier


@dataclass(frozen=True)
class Connection:
    sitl: Path | None = None
    gazebo: str | None = None
    serial: str | None = None
    system: int = 1
    baud: int = 921600
    camera: str | None = None
    permit: str | None = None
    permit_seconds: float = 90.

    def validate(self, plan):
        if plan.profile in ('sitl', 'gazebo'):
            if self.serial or self.camera or self.permit:
                raise ValueError('SITL cannot use hardware settings')
            if plan.profile == 'sitl' and (self.gazebo or not self.sitl):
                raise ValueError('SIH requires a local build')
            if plan.profile == 'gazebo' and (self.sitl or self.gazebo not in ('docker', 'podman')):
                raise ValueError('Gazebo requires the workshop container')
        elif (plan.profile != 'field' or self.sitl or self.gazebo or not self.serial or not self.camera
              or self.permit not in plan.sites):
            raise ValueError('Field visits require an exclusive serial link, camera and one approved site')
        elif not (1 <= self.system <= 244 and self.baud in (57600, 115200, 230400, 460800, 921600)
                  and 5 <= self.permit_seconds <= 120):
            raise ValueError('Invalid field serial settings or handoff window')
        else:
            camera_device(self.camera)


def record_simulator(build, profile, directory):
    """Identify the executable and simulation inputs actually mounted on the flight worker."""
    build = Path(build)
    airframes = {'gazebo': '4014_gz_x500_mono_cam_down', 'sitl': '10040_sihsim_quadx'}
    files = ['bin/px4', 'etc/init.d-posix/airframes/' + airframes[profile]]
    record = dict(profile=profile, sha256={})
    if profile == 'gazebo':
        record['px4_commit'], record['models_commit'] = (build / 'revision').read_text().splitlines()
        files.extend('models/' + model + '/model.sdf'
                     for model in ('x500', 'x500_base'))
        rig = Path(__file__).resolve().parents[1] / 'gazebo/x500_cameras.sdf'
        record['sha256']['gazebo/x500_cameras.sdf'] = sha256(rig.read_bytes()).hexdigest()
    for name in files:
        with (build / name).open('rb') as stream:
            record['sha256'][name] = file_digest(stream, 'sha256').hexdigest()
    content = (json.dumps(record, sort_keys=True, indent=2) + '\n').encode()
    with (directory / 'simulator.json').open('xb') as stream:
        stream.write(content)
    return sha256(content).hexdigest()


def transmit(sock, data):
    try:
        sock.send(json.dumps(data, allow_nan=False).encode())
    except BlockingIOError:
        pass  # Latest status and unacknowledged leases are retried on the next tick.


def receive(sock):
    while True:
        try:
            data = sock.recv(65536)
        except BlockingIOError:
            return
        if not data:
            raise EOFError('control channel closed')
        yield json.loads(data)


class Controller:
    def __init__(self, plan, connection, directory, link, world=None):
        self.world = world
        self.plan, self.connection, self.directory, self.link = plan, connection, directory, link
        self.job = self.flight = self.result = self.capture = None
        self.seen = set()
        self.locked = ''
        self.cancel = ''
        self.stable_since = None
        self.reference = None
        self.expires = monotonic() + connection.permit_seconds if plan.profile == 'field' else math.inf

    def ready(self, state, now):
        if not self.flight and not self.locked and now > self.expires:
            self.locked = 'field handoff window expired'
        error = self.locked or ('waiting for telemetry' if state is None else state.readiness(self.plan))
        if (not error and not self.flight and self.reference is not None
                and math.dist(state.ned, self.reference) > 1.5):
            error = 'outside original launch area'
        if self.world and not error and not self.flight:
            error = self.world.ready(self.plan)
        if error or self.flight:
            self.stable_since = None
            return error or 'active'
        if self.stable_since is None:
            self.stable_since = now
        return '' if now - self.stable_since >= 1. else 'preflight'

    def terminal(self, request, outcome, reason='', evidence=''):
        self.seen.add(request['token'])
        self.result = dict(token=request['token'], robot=AIRCRAFT, outcome=outcome,
                           evidence=evidence, reason=reason)
        if outcome != 'succeeded' or self.plan.profile == 'field':
            self.locked = reason or 'one-shot field permit consumed'
        self.job = self.flight = None
        self.cancel = ''
        self.stable_since = None

    def command(self, request, state, now):
        token = identifier(request['token'])
        if token in self.seen:
            return
        if self.job and token != self.job['token']:
            return  # Never replace an active or unknown lease.
        if request['operation'] == 'cancel':
            if self.job:
                self.cancel = 'operator cancellation'
            else:
                self.terminal(request, 'failed', 'cancelled before dispatch')
        elif request['operation'] == 'execute' and not self.flight:
            if (request.get('site') not in self.plan.sites
                    or (self.plan.profile == 'field' and self.connection.permit != request['site'])):
                self.terminal(request, 'failed', 'unapproved site')
                return
            error = self.ready(state, now)
            if error:
                self.terminal(request, 'failed', error)
                return
            self.folder = self.directory / token
            self.folder.mkdir()
            self.flight = Flight(self.plan, request['site'], state, now, reference=self.reference)
            self.reference = self.flight.reference
            self.job, self.result = request, None
            self.link.rejection = ''

    def advance(self, state, now):
        flight = self.flight
        if not flight:
            return
        if now > self.expires and flight.phase in ('prime', 'switch'):
            self.cancel = 'field handoff window expired'
        try:
            answer = (self.capture.poll(now) if self.world else self.capture.poll()) if self.capture else None
        except (OSError, ValueError):
            answer = False  # A camera error must not interrupt the return and landing loop.
        action = flight.tick(state, now, cancel=self.cancel, rejected=self.link.rejection,
                             capture_result=answer)
        if action.target or action.command:
            self.link.send(action.target, action.command, state.boot_ms)
        if action.capture:
            try:
                if self.world:
                    from .world import Camera
                    self.capture = Camera(self.world, self.folder, now)
                else:
                    self.capture = Capture(self.connection.camera, self.folder)
            except OSError:
                self.cancel = 'camera unavailable'
        if self.capture and flight.phase != 'capture':
            if self.world and flight.observation:
                flight.observation.update(self.capture.sample)
            self.capture.close()
            self.capture = None
        if flight.outcome:
            evidence = ''
            if flight.outcome == 'succeeded':
                try:
                    evidence = write_proof(self.folder, self.job, flight, state, now, world=self.world)
                except (OSError, ValueError) as exc:
                    flight.outcome, flight.reason = 'failed', f'evidence error: {exc}'
            self.terminal(self.job, flight.outcome, flight.reason, evidence)
            if self.plan.profile in ('sitl', 'gazebo') and not self.locked and state.grounded:
                # PX4 may leave the disarmed SITL instance in Offboard after LAND.
                # Restore simulated Hold to allow a separate preflight for another task.
                self.link.send(None, 'reset_sitl', state.boot_ms)

    def status(self, state, now):
        error = self.ready(state, now)
        flight = self.flight
        info = dict(time=now, phase=flight.phase if flight else 'locked' if self.locked else 'idle',
                    ready=not error, reason=flight.reason if flight else error, result=self.result,
                    token=self.job and self.job['token'], profile=self.plan.profile)
        if self.plan.profile == 'field' and not self.locked and not flight:
            info['permit_remaining_s'] = max(0., self.expires - now)
        if state is not None and not state.problem:
            ref = self.reference or state.home
            x, y, z = self.plan.from_ned(state.ned, ref)
            info.update(xy=[x, y], z=z, boot_ms=state.boot_ms, battery_pct=state.battery, grounded=state.grounded,
                        mode=state.mode, armed=state.armed, landed_state=state.landed,
                        ned=state.ned, speed_m_s=state.speed if math.isfinite(state.speed) else None)
        elif flight:
            info['reason'] = state.problem if state else 'no fresh position'
        return info


def run(channel, plan: FlightPlan, connection, directory):
    """Only the parent process can hold this private Unix socket pair."""
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    channel.setblocking(False)
    directory = Path(directory)
    trace = directory / 'telemetry.jsonl'
    connection.validate(plan)
    world = simulator = None
    if plan.profile == 'gazebo':
        simulator = record_simulator('/opt/rb-px4', plan.profile, directory)
        from .world import World
        world = World()
        session = sitl_link('/opt/rb-px4', directory / 'gazebo', gazebo=True)
    elif plan.profile == 'sitl':
        simulator = record_simulator(connection.sitl, plan.profile, directory)
        session = sitl_link(connection.sitl, directory / 'sih')
    else:
        session = serial_link(connection.serial, connection.system, connection.baud)
    try:
        with session as link, trace.open('x', buffering=1) as log:
            pilot = Controller(plan, connection, directory, link, world)
            last_contact = -math.inf
            last_status, last_sim_status, previous = 0., -math.inf, None
            while True:
                # A busy scene may run far below real time. Keep IPC/watchdog on wall time.
                wall = monotonic()
                if world:
                    now, last_tick = world.snapshot_clock()
                    if wall - last_tick > 30.:
                        raise RuntimeError('No Gazebo clock for 30 s. Check fleet px4:=true')
                else:
                    now = wall
                state = link.read(now)
                if not stopping:
                    try:
                        for message in receive(channel):
                            if not 0 <= monotonic() - message['time'] <= 1.5:
                                continue
                            last_contact = wall
                            if message.get('command'):
                                pilot.command(message['command'], state, now)
                    except (EOFError, OSError):
                        stopping = True
                if stopping and not pilot.flight:
                    break
                if world and not stopping and wall - last_contact < 2.:
                    link.gazebo_station(now)
                if pilot.flight and (stopping or wall - last_contact > 6.):
                    pilot.cancel = 'planner watchdog'
                pilot.advance(state, now)
                info = pilot.status(state, now)
                if simulator:
                    info['simulator_sha256'] = simulator
                if world:
                    info.update(time=wall, sim_s=now, truth_xyz=world.position(now))
                key = info['phase'], info['token'], info.get('armed'), info.get('landed_state')
                if wall - last_status >= .19 or (world and now - last_sim_status >= .2) or key != previous:
                    log.write(json.dumps(info, allow_nan=False) + '\n')
                    if not stopping:
                        try:
                            transmit(channel, info)
                        except OSError:
                            stopping = True
                    last_status, last_sim_status, previous = wall, now, key
                if stopping and pilot.flight and now > pilot.flight.deadline + 25.:
                    break  # PX4 / the pilot retains control. No terminal receipt is fabricated.
                sleep(max(0., .05 - (monotonic() - wall)))
    except Exception:
        (directory / 'error.log').write_text(traceback.format_exc())
        raise
    finally:
        if world:
            world.close()
        channel.close()
