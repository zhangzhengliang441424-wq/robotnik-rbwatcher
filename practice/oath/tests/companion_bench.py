"""A synthetic companion integration check. No real serial or video device arguments.

Only the camera source is substituted inside the companion. The test controls a new
pseudo-terminal, mirrors requested positions and emulates the pilot's initial hover.
Delete the synthetic field evidence with the temporary directory after verifying it.
"""
import json
import os
import select
import sys
import tty
from contextlib import ExitStack, redirect_stdout
from hashlib import sha256
from multiprocessing import get_context
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic
from unittest.mock import patch

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))

import companion  # noqa: E402
from air.evidence import Capture  # noqa: E402
from air.telemetry import HOLD, IN_AIR, LAND, OFFBOARD, ON_GROUND  # noqa: E402
from air.worker import run  # noqa: E402
from check_live import audit  # noqa: E402
from prepare_station import CACHE  # noqa: E402
from pymavlink.dialects.v20 import common as mav  # noqa: E402
from test_air import FIXTURE, GPS, WireTests  # noqa: E402

PROGRAM = HERE / 'programs/single_view.py'
ALLOCATOR = HERE.parent / 'algorithms/matching.py'
SAMPLE = HERE.parents[1] / 'docs/results/gazebo-review/flight'


def camera(device, directory):
    assert device == 'test-camera'
    result = Capture(None, directory)
    result.file.write_bytes(next(SAMPLE.glob('*/frame.png')).read_bytes())
    return result


def flight_worker(channel, plan, connection, directory):
    # The real executor spawns a separate interpreter. Patch its camera only in this test.
    assert Path(connection.serial).parent == Path('/dev/pts')
    with patch('air.worker.camera_device', return_value='test-camera'), patch('air.worker.Capture', camera):
        run(channel, plan, connection, directory)


def companion_process(folder, terminal):
    assert Path(terminal).parent == Path('/dev/pts')
    args = ['companion.py', 'field', '--upstream', os.getenv('OATH_UPSTREAM', str(CACHE)),
            '--air-plan', str(folder / 'plan.json'), '--serial', terminal, '--baud', '115200',
            '--permit-site', 'N01', '--camera', 'test-camera', '--out', str(folder / 'trial'),
            '--program', str(PROGRAM), '--allocator', str(ALLOCATOR)]
    with ExitStack() as stack:
        stack.enter_context(redirect_stdout(sys.stderr))
        stack.enter_context(patch.object(sys, 'argv', args))
        stack.enter_context(patch('companion.camera_device', return_value='test-camera'))
        stack.enter_context(patch('companion.Capture', camera))
        stack.enter_context(patch('air.worker.camera_device', return_value='test-camera'))
        stack.enter_context(patch('air.executor.run', flight_worker))
        companion.main()


def simulate(proc, master):
    stream = mav.MAVLink(None)
    mode, ned, armed = HOLD, (0., 0., -4.), True
    commands, targets = [], []
    start = monotonic()
    while proc.is_alive():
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


def main():
    if len(sys.argv) != 1 or not __debug__:
        raise SystemExit('Run the synthetic bench without arguments or Python optimization')
    print('合成遥测和模拟相机测试，无真实飞行器。', file=sys.stderr, flush=True)
    with TemporaryDirectory(prefix='synthetic-companion-') as temp, ExitStack() as resources:
        folder = Path(temp)
        plan = dict(json.loads(FIXTURE.read_text()), profile='field', home_wgs84=GPS)
        (folder / 'plan.json').write_text(json.dumps(plan))
        master, slave = os.openpty()
        resources.callback(os.close, master)
        resources.callback(os.close, slave)
        tty.setraw(slave)
        os.set_blocking(master, False)
        child = get_context('spawn').Process(target=companion_process, args=(folder, os.ttyname(slave)))
        child.start()
        try:
            commands, targets = simulate(child, master)
        finally:
            if child.is_alive():
                child.terminate()
                child.join(timeout=5)
            if child.is_alive():
                child.kill()
            child.join()
            child.close()
        trial = folder / 'trial'
        report = audit(trial, expected=['one_view'], write=False)
        manifest = json.loads((trial / 'run.json').read_text())
        assert report['completed'] == 1 and report['flights'][0]['site'] == 'N01'
        assert manifest['program_sha256'] == sha256(PROGRAM.read_bytes()).hexdigest()
        assert manifest['allocator_sha256'] == sha256(ALLOCATOR.read_bytes()).hexdigest()
        assert json.loads((trial / 'status.json').read_text())['robots']['uav_1']['phase'] == 'locked'
        print(json.dumps(dict(source='synthetic PTY, substituted camera, ideal tracking',
                              physical_aircraft=False, completed=1, site='N01',
                              mavlink_commands=commands, setpoints=targets,
                              program_sha256=manifest['program_sha256'],
                              allocator_sha256=manifest['allocator_sha256'])))


if __name__ == '__main__':
    main()
