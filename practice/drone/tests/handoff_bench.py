"""One local PTY handoff test. No arguments, physical device, real camera, site or planner."""
import json
import os
import sys
import tty
from contextlib import ExitStack, redirect_stdout
from multiprocessing import get_context
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
sys.path.insert(0, str(HERE.parent))

from bench_peer import camera, flight_worker, simulate  # noqa: E402
from test_air import FIXTURE, GPS  # noqa: E402

from practice.drone.__main__ import main as drone_main  # noqa: E402
from practice.drone.records import check  # noqa: E402


def trial(folder, device):
    assert Path(device).parent == Path('/dev/pts')
    args = ['drone', 'handoff', '--serial', device, '--baud', '115200', '--camera', 'test-camera',
            '--permit-site', 'N01', '--air-plan', str(folder / 'plan.json'), '--name', 'temporary']
    with ExitStack() as mocks:
        mocks.enter_context(redirect_stdout(sys.stderr))
        mocks.enter_context(patch('practice.drone.runtime.RESULTS', folder))
        mocks.enter_context(patch('practice.drone.air.preflight.camera_device', return_value='test-camera'))
        mocks.enter_context(patch('practice.drone.air.preflight.Capture', camera))
        mocks.enter_context(patch('practice.drone.air.worker.camera_device', return_value='test-camera'))
        mocks.enter_context(patch('practice.drone.air.executor.run', flight_worker))
        mocks.enter_context(patch.object(sys, 'argv', args))
        drone_main()


def main():
    if sys.argv[1:] or not __debug__:
        raise SystemExit('Synthetic test accepts no arguments and needs Python assertions enabled')
    with TemporaryDirectory(prefix='drone-bench-') as tmp, ExitStack() as resources:
        folder = Path(tmp)
        plan = dict(json.loads(FIXTURE.read_text()), profile='field', home_wgs84=GPS)
        (folder / 'plan.json').write_text(json.dumps(plan))
        master, slave = os.openpty()
        resources.callback(os.close, master)
        resources.callback(os.close, slave)
        tty.setraw(slave)
        os.set_blocking(master, False)
        process = get_context('spawn').Process(target=trial, args=(folder, os.ttyname(slave)))
        process.start()
        try:
            commands, count = simulate(process, master)
        finally:
            if process.is_alive():
                process.terminate()
                process.join(timeout=5.)
            if process.is_alive():
                process.kill()
            process.join()
            process.close()
        report = check(folder / 'temporary', ['N01'])
        assert report['profile'] == 'field' and report['completed'] == 1
        print(json.dumps(dict(source='synthetic MAVLink PTY with ideal tracking and substituted camera',
                              physical_aircraft=False, entry='drone handoff', site='N01', setpoints=count,
                              commands=commands, completed=report['completed']), indent=2))


if __name__ == '__main__':
    main()
