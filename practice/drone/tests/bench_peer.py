"""Synthetic MAVLink peer for the dedicated PX4 and optional joint tests only."""
import os
import select
from importlib import import_module
from pathlib import Path
from time import monotonic
from unittest.mock import patch

from air.evidence import Capture
from air.telemetry import HOLD, IN_AIR, LAND, OFFBOARD, ON_GROUND
from PIL import Image
from pymavlink.dialects.v20 import common as mav
from test_air import WireTests


def camera(device, directory):
    assert device == 'test-camera'
    result = Capture(None, directory)
    Image.new('RGB', (64, 48), (22, 121, 147)).save(result.file)
    return result


def flight_worker(channel, plan, connection, directory):
    # The real executor spawns a separate interpreter. Patch its camera only in this test.
    assert Path(connection.serial).parent == Path('/dev/pts')
    worker = import_module(type(connection).__module__)
    with patch.object(worker, 'camera_device', return_value='test-camera'), patch.object(worker, 'Capture', camera):
        worker.run(channel, plan, connection, directory)


def simulate(proc, master, peer=None):
    stream = mav.MAVLink(None)
    mode, ned, armed = HOLD, (0., 0., -4.), True
    commands, targets = [], []
    start = monotonic()
    while proc.is_alive():
        if peer and peer.done():
            peer.result()
            proc.terminate()  # serve() handles SIGTERM and closes the private socket.
            peer = None
        elapsed = monotonic() - start
        if elapsed > 65:
            raise TimeoutError('Synthetic companion check timed out')
        if mode == LAND:
            ned = (*ned[:2], min(0., ned[2] + .05))
            armed = ned[2] < 0.
        packet = WireTests.packet(boot=12000 + int(1000 * elapsed), mode=mode, armed=armed,
                                  ned=ned, landed=IN_AIR if armed else ON_GROUND)
        # Before the worker opens its slave the pseudo-terminal may fill up.
        if select.select([], [master], [], 0)[1]:
            os.write(master, packet)
        while select.select([master], [], [], 0)[0]:
            for message in stream.parse_buffer(os.read(master, 4096)) or ():
                if message.get_type() == 'COMMAND_LONG':
                    assert (message.target_system, message.target_component) == (1, 1)
                    commands.append(message.command)
                    if message.command == mav.MAV_CMD_DO_SET_MODE:
                        assert (message.param1, message.param2, message.param3) == (1, 6, 0)
                        mode = OFFBOARD
                    elif message.command == mav.MAV_CMD_NAV_LAND:
                        mode = LAND
                    else:
                        raise ValueError(f'Unexpected command {message.command}')
                elif message.get_type() == 'SET_POSITION_TARGET_LOCAL_NED':
                    assert (message.target_system, message.target_component) == (1, 1)
                    assert message.coordinate_frame == mav.MAV_FRAME_LOCAL_NED
                    assert message.type_mask == 0x0DF8
                    ned = (message.x, message.y, message.z)
                    targets.append(ned)
                else:
                    assert message.get_type() == 'HEARTBEAT'
        proc.join(timeout=.05)
    assert proc.exitcode == 0, proc.exitcode
    assert len(targets) > 100
    assert commands == [mav.MAV_CMD_DO_SET_MODE, mav.MAV_CMD_NAV_LAND]
    assert any(abs(n + 2) < .05 and abs(e - 4) < .05 and abs(d + 4) < .05 for n, e, d in targets)
    return commands, len(targets)
