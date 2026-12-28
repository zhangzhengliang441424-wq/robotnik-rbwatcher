"""One exclusive serial link, or a connected loopback socket to our own SITL process."""
import os
import signal
import socket
import subprocess
from contextlib import contextmanager
from pathlib import Path
from time import monotonic

from pymavlink.dialects.v20 import common as mav

from .telemetry import Telemetry

INSTANCE = 7
COMMANDS = {'offboard': mav.MAV_CMD_DO_SET_MODE, 'arm': mav.MAV_CMD_COMPONENT_ARM_DISARM,
            'land': mav.MAV_CMD_NAV_LAND, 'reset_sitl': mav.MAV_CMD_DO_SET_MODE}


class Link:
    def __init__(self, stream, system, *, simulator=None):
        self.stream = stream
        self.simulator = simulator
        self.system = system
        self.telemetry = Telemetry(system)
        self.wire = mav.MAVLink(self, srcSystem=245, srcComponent=mav.MAV_COMP_ID_ONBOARD_COMPUTER)
        self.wire.robust_parsing = True
        self.pending = None
        self.rejection = ''
        self.last_heartbeat = 0.
        self.station = None
        self.station_seen = -1.

    def write(self, data):
        if self.simulator:
            if self.simulator.poll() is not None:
                raise OSError('PX4 SITL exited')
            return self.stream.send(data)
        if self.stream.write(data) != len(data):
            raise OSError('Short MAVLink serial write')

    def read(self, now):
        if self.simulator and self.simulator.poll() is not None:
            raise OSError('PX4 SITL exited. See px4.log')
        for _ in range(128):
            try:
                data = self.stream.recv(8192) if self.simulator else self.stream.read(8192)
            except BlockingIOError:
                break
            if not data:
                break
            for msg in self.wire.parse_buffer(data) or ():
                if msg.get_srcSystem() != self.system or msg.get_srcComponent() != 1:
                    continue
                if (msg.get_type() == 'COMMAND_ACK' and msg.command == self.pending
                        and msg.target_system in (0, self.wire.srcSystem)
                        and msg.target_component in (0, self.wire.srcComponent)):
                    if msg.result != mav.MAV_RESULT_IN_PROGRESS:
                        if msg.result != mav.MAV_RESULT_ACCEPTED:
                            self.rejection = f'PX4 rejected command {msg.command}, result {msg.result}'
                        self.pending = None
                self.telemetry.accept(msg, now)
        return self.telemetry.snapshot(now)

    def gazebo_station(self, now):
        """Report the simulation console's presence only while it is actually polling."""
        if self.simulator is None:
            raise ValueError('Simulation ground station unavailable on a physical link')
        if 'HEARTBEAT' not in self.telemetry.messages:
            return  # The isolated instance has not opened its UDP socket yet.
        if self.station is None:
            self.station = mav.MAVLink(self, srcSystem=244, srcComponent=mav.MAV_COMP_ID_MISSIONPLANNER)
        if now - self.station_seen >= .8:
            self.station.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID,
                                        0, 0, mav.MAV_STATE_ACTIVE)
            self.station_seen = now

    def send(self, target, command, boot_ms):
        if target is not None:
            now = monotonic()
            if now - self.last_heartbeat > .8:
                self.wire.heartbeat_send(mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID,
                                         0, 0, mav.MAV_STATE_ACTIVE)
                self.last_heartbeat = now
            # Position only. Do not impose attitude, acceleration or yaw.
            self.wire.set_position_target_local_ned_send(
                boot_ms, self.system, 1, mav.MAV_FRAME_LOCAL_NED, 0x0DF8, *target, 0, 0, 0, 0, 0, 0, 0, 0)
        if command:
            if command in ('arm', 'reset_sitl') and self.simulator is None:
                raise ValueError('Arming is restricted to the spawned SITL process')
            nan = float('nan')
            params = {'offboard': (1, 6, 0, 0, 0, 0, 0),
                      'arm': (1, 0, 0, 0, 0, 0, 0),
                      'reset_sitl': (1, 4, 3, 0, 0, 0, 0),
                      'land': (0, 0, 0, nan, nan, nan, 0)}
            self.pending = COMMANDS[command]
            self.wire.command_long_send(self.system, 1, self.pending, 0, *params[command])


@contextmanager
def serial_link(device, system, baud):
    import serial
    path = Path(device).resolve(strict=True)
    if not path.is_char_device() or not str(path).startswith('/dev/'):
        raise ValueError('Use a directly connected PX4 serial device')
    if not 1 <= system <= 244:
        raise ValueError('Expected PX4 system ID 1..244')
    with serial.Serial(str(path), baud, timeout=0, write_timeout=.04, exclusive=True) as stream:
        yield Link(stream, system)


@contextmanager
def sitl_link(build, directory, *, gazebo=False):
    """Run a fresh, isolated PX4 instance. Never arm an arbitrary UDP peer."""
    build = Path(build).resolve()
    binary = build / 'bin/px4'
    if not (binary.is_file() and (build / 'etc/init.d-posix/airframes/10040_sihsim_quadx').is_file()):
        raise ValueError(f'Expected a PX4 SITL build in {build}')
    if gazebo and not (build / 'bin/px4-gz_bridge').exists():
        raise ValueError('Expected a Gazebo-enabled PX4 build')
    directory.mkdir(parents=True, exist_ok=False)
    localhost = '127.0.0.1'
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as link, (directory / 'px4.log').open('xb') as log:
        # Bind without SO_REUSEADDR and require both ends of the selected instance to be free.
        link.bind((localhost, 14540 + INSTANCE))
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind((localhost, 14580 + INSTANCE))
        link.connect((localhost, 14580 + INSTANCE))
        link.setblocking(False)
        env = {key: value for key, value in os.environ.items() if not key.startswith('PX4_')}
        env.update(PX4_SIM_MODEL='sihsim_quadx', PX4_PARAM_COM_OBL_RC_ACT='4')
        if gazebo:
            env.update(PX4_SIM_MODEL='gz_x500_mono_cam_down', PX4_GZ_MODEL_NAME='uav_1',
                       PX4_GZ_STANDALONE='1', PX4_GZ_WORLD='default')
        proc = subprocess.Popen([str(binary), '-d', '-i', str(INSTANCE), str(build / 'etc')],
                                cwd=directory, env=env,
                                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        try:
            yield Link(link, INSTANCE + 1, simulator=proc)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
