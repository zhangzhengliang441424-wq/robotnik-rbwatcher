"""Emulate the private ROS adapter on a new local socket. No external devices."""
import json
import shutil
import socket
from hashlib import sha256
from time import monotonic

from prepare_station import ROOT
from station_config import CONFIG, load_robots


def request(address, operation, **data):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(6.)
        client.connect(str(address))
        client.sendall((json.dumps(dict(operation=operation, data=data)) + '\n').encode())
        with client.makefile('rb') as stream:
            response = json.loads(stream.readline(1_000_000))
        if not response['success']:
            raise RuntimeError(response['error'])
        return response['result']


def ground_peer(folder, stop):
    """Exercise actual planning and token validation using two synthetic ground adapters."""
    address = folder / 'station.sock'
    output = folder / 'trial'
    samples = ROOT / 'docs/results/paired-selection/samples'
    platform = dict(simulation=False, station_sha256=sha256(CONFIG.read_bytes()).hexdigest())
    robots = {r.id: dict(xy=r.xy, online=True, ready=True) for r in load_robots(CONFIG, True)}
    results = {}
    deadline = monotonic() + 55
    while not address.exists():
        if stop.wait(.05) or monotonic() > deadline:
            raise TimeoutError('Joint station did not start')
    state = request(address, 'start')
    assert set(state['tasks']) == {'G08', 'L01'}
    held = False
    while monotonic() < deadline and not stop.wait(.15):
        response = request(address, 'step', robots=robots, results=results,
                           platform=platform, pose_sim_s=monotonic())
        state = response['snapshot']
        aircraft = state['robots']['uav_1']
        gate = state['field_interlock']
        if aircraft.get('armed'):
            assert gate['ground_hold'] and not response['commands']
            held = True
        for command in response['commands']:
            assert held and aircraft['phase'] == 'locked' and aircraft['grounded']
            assert not gate['ground_hold'] and state['tasks']['one_view']['state'] == 'completed'
            token, name = command['token'], command['robot']
            assert command['operation'] == 'execute' and token not in results
            suffix = {'rgb': 'png', 'lidar': 'pcd'}[command['skill']]
            target = output / 'samples' / ('oath_' + token) / ('synthetic.' + suffix)
            target.parent.mkdir(parents=True)
            shutil.copyfile(next(samples.glob('*/*.' + suffix)), target)
            robots[name]['xy'] = command['xy']
            results[token] = dict(robot=name, outcome='succeeded', evidence=str(target.relative_to(output)))
        if all(item['state'] == 'completed' for item in state['tasks'].values()):
            assert held and len(results) == 2
            request(address, 'pause')
            return
    raise TimeoutError('Joint station did not finish')


def verify_interlock_log(trial, events):
    """A complete set of samples alone must not pass the field overlap checks."""
    from check_live import audit

    log = trial / 'events.jsonl'
    original = log.read_bytes()
    without_release = [e for e in events if e['event'] != 'ground_hold']
    overlap = events.copy()
    completed = next(i for i, e in enumerate(overlap) if e['event'] == 'succeeded')
    first_car = next(i for i, e in enumerate(overlap)
                     if e['event'] == 'executing' and e['robot'] != 'uav_1')
    overlap.insert(completed, overlap.pop(first_car))
    try:
        for corrupted, message in [(without_release, 'without a confirmed ground release'),
                                   (overlap, 'Overlapping field flight')]:
            log.write_text(''.join(json.dumps(item) + '\n' for item in corrupted))
            try:
                audit(trial, write=False)
            except ValueError as exc:
                assert message in str(exc), str(exc)
            else:
                raise AssertionError('Accepted invalid joint execution history')
    finally:
        log.write_bytes(original)
