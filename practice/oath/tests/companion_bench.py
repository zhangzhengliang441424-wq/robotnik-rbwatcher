"""A synthetic companion integration check. No real serial or video device arguments.

With --joint, an in-process test peer substitutes for the ROS adapter and copies
ground samples from a simulation archive. The test controls a new
pseudo-terminal, mirrors requested positions and emulates the pilot's initial hover.
Delete the synthetic field evidence with the temporary directory after verifying it.
"""
import json
import os
import sys
import tty
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, redirect_stdout
from hashlib import sha256
from multiprocessing import get_context
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from unittest.mock import patch

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "drone/tests"))

import companion  # noqa: E402
from bench_peer import camera, flight_worker, simulate  # noqa: E402
from check_live import audit  # noqa: E402
from prepare_station import CACHE  # noqa: E402
from test_air import FIXTURE, GPS  # noqa: E402

PROGRAM = HERE / 'programs/single_view.py'
ALLOCATOR = HERE.parent / 'algorithms/matching.py'


def companion_process(folder, terminal, joint):
    assert Path(terminal).parent == Path('/dev/pts')
    args = ['companion.py', 'field', '--upstream', os.getenv('OATH_UPSTREAM', str(CACHE)),
            '--air-plan', str(folder / 'plan.json'), '--serial', terminal, '--baud', '115200',
            '--permit-site', 'N01', '--camera', 'test-camera', '--out', str(folder / 'trial'),
            '--program', str(PROGRAM), '--allocator', str(ALLOCATOR)]
    if joint:
        args.extend(['--map', str(CACHE / 'occupancy.npz'), '--sites', str(HERE / 'fixtures/station-coop.csv'),
                     '--socket', str(folder / 'station.sock')])
    with ExitStack() as stack:
        stack.enter_context(redirect_stdout(sys.stderr))
        stack.enter_context(patch.object(sys, 'argv', args))
        stack.enter_context(patch('air.preflight.camera_device', return_value='test-camera'))
        stack.enter_context(patch('air.preflight.Capture', camera))
        stack.enter_context(patch('air.worker.camera_device', return_value='test-camera'))
        stack.enter_context(patch('air.executor.run', flight_worker))
        companion.main()


def main():
    if sys.argv[1:] not in ([], ['--joint']) or not __debug__:
        raise SystemExit('Use only --joint or no arguments, without Python optimization')
    joint = bool(sys.argv[1:])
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
        child = get_context('spawn').Process(target=companion_process, args=(folder, os.ttyname(slave), joint))
        peer = None
        stop = Event()
        if joint:
            from joint_peer import ground_peer
            pool = resources.enter_context(ThreadPoolExecutor(max_workers=1))
            peer = pool.submit(ground_peer, folder, stop)
        child.start()
        try:
            commands, targets = simulate(child, master, peer)
            if peer:
                peer.result(timeout=1.)
        finally:
            stop.set()
            if child.is_alive():
                child.terminate()
                child.join(timeout=5)
            if child.is_alive():
                child.kill()
            child.join()
            child.close()
        trial = folder / 'trial'
        expected = ['one_view', 'G08', 'L01'] if joint else ['one_view']
        report = audit(trial, expected=expected, write=False)
        manifest = json.loads((trial / 'run.json').read_text())
        assert report['completed'] == len(expected) and report['flights'][0]['site'] == 'N01'
        events = [json.loads(line) for line in (trial / 'events.jsonl').read_text().splitlines()]
        order = [e['task'] for e in events if e['event'] == 'executing']
        assert order[0] == 'one_view' and len(order) == len(expected)
        negative_checks = []
        if joint:
            from joint_peer import verify_interlock_log
            verify_interlock_log(trial, events)
            negative_checks = ['missing_ground_release', 'overlapping_ground_and_air_leases']
        assert manifest['program_sha256'] == sha256(PROGRAM.read_bytes()).hexdigest()
        assert manifest['allocator_sha256'] == sha256(ALLOCATOR.read_bytes()).hexdigest()
        assert json.loads((trial / 'status.json').read_text())['robots']['uav_1']['phase'] == 'locked'
        print(json.dumps(dict(source='synthetic PTY, substituted camera, ideal tracking',
                              physical_aircraft=False, completed=len(order), site='N01',
                              synthetic_ground_peer=joint, dispatch_order=order, rejected=negative_checks,
                              mavlink_commands=commands, setpoints=targets,
                              program_sha256=manifest['program_sha256'],
                              allocator_sha256=manifest['allocator_sha256'])))


if __name__ == '__main__':
    main()
