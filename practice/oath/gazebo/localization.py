"""Time-aligned, read-only ground pose diagnostics shared by the workshop and the lab."""
import csv
import json
import os
import signal
import subprocess
from contextlib import contextmanager, suppress
from math import fsum, hypot
from pathlib import Path
from statistics import median, quantiles
from time import monotonic, sleep

from .lifecycle import ROOT

ROBOTS = ('robot', 'robot_2')
MAX_ALIGNMENT_S = .20


def summarize_localization(run, events, elapsed_sim_s=None):
    """Compare aligned estimates and integrate observed Gazebo motion during the mission."""
    starts = [event['sim_s'] for event in events if event['event'] == 'executing']
    stops = [event['sim_s'] for event in events
             if event['event'] in ('succeeded', 'failed', 'interrupted')]
    if not starts or (not stops and elapsed_sim_s is None):
        return {}
    start = min(starts)
    stop = start + elapsed_sim_s if elapsed_sim_s is not None else max(stops)
    with (run / 'localization.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    report = {}
    for name in ROBOTS:
        samples = [row for row in rows if row['robot'] == name
                   and start <= float(row['sim_s']) <= stop]
        aligned = [float(row['error_m']) for row in samples
                   if abs(float(row['sim_s']) - float(row['tf_sim_s'])) <= MAX_ALIGNMENT_S]
        pairs = list(zip(samples, samples[1:]))
        motion = fsum(hypot(float(a['truth_x']) - float(b['truth_x']),
                            float(a['truth_y']) - float(b['truth_y'])) for a, b in pairs)
        report[name] = dict(gazebo_distance_m=round(motion, 8), samples=len(samples),
                            amcl_updates=len({row['amcl_sim_s'] for row in samples if row.get('amcl_sim_s')}),
                            aligned_samples=len(aligned),
                            max_sample_gap_s=max(
                                (float(b['sim_s']) - float(a['sim_s']) for a, b in pairs),
                                default=None),
                            median_error_m=median(aligned) if aligned else None,
                            p95_error_m=(quantiles(aligned, n=20, method='inclusive')[-1]
                                         if len(aligned) > 1 else None),
                            max_error_m=max(aligned, default=None))
    return report


def write_attempt_positions(run, tasks, events):
    """Attach the nearest Gazebo pose to each terminal execution event."""
    with (run / 'localization.csv').open() as stream:
        poses = {name: [] for name in ROBOTS}
        for row in csv.DictReader(stream):
            poses[row['robot']].append(row)
    starts = {event['token']: event['sim_s'] for event in events if event['event'] == 'executing'}
    with (run / 'attempt_positions.csv').open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(('task', 'robot', 'outcome', 'token', 'start_sim_s', 'end_sim_s',
                         'sample_sim_s', 'sample_age_s', 'goal_x', 'goal_y',
                         'gazebo_x', 'gazebo_y', 'distance_to_goal_m', 'tf_error_m'))
        for event in events:
            if event['event'] not in ('succeeded', 'failed', 'interrupted'):
                continue
            task, robot, stamp = event['task'], event['robot'], event['sim_s']
            if robot not in poses:  # Aerial observations have their own PX4 proof.
                continue
            goal = tasks[task]['pickup']
            position = min(poses[robot], key=lambda row: abs(float(row['sim_s']) - stamp),
                           default=None)
            fields = [task, robot, event['event'], event['token'], starts[event['token']], stamp]
            if position is None or abs(float(position['sim_s']) - stamp) > MAX_ALIGNMENT_S:
                writer.writerow([*fields, '', '', *goal, '', '', '', ''])
                continue
            actual = float(position['truth_x']), float(position['truth_y'])
            aligned = abs(float(position['sim_s']) - float(position['tf_sim_s'])) <= MAX_ALIGNMENT_S
            writer.writerow([*fields, position['sim_s'], abs(float(position['sim_s']) - stamp),
                             *goal, *actual, hypot(actual[0] - goal[0], actual[1] - goal[1]),
                             position['error_m'] if aligned else ''])


def require_platform(platform, localization, air, arrival):
    """Reject a reused or misconfigured TF source before giving the planner control."""
    expected = dict(simulation=True, truth_map_tf=localization == 'truth', long_routes=True, px4=bool(air))
    expected['arrival_check'] = arrival
    if any(type(platform.get(k)) is not type(v) or platform[k] != v for k, v in expected.items()):
        raise RuntimeError(f'地面定位或世界配置不匹配。期待 {expected}，实际 {platform}')


def observed(path, localization):
    if not path.is_file():
        return False
    with path.open() as stream:
        robots = {row['robot'] for row in csv.DictReader(stream)
                  if row.get('error_m') and (localization == 'truth' or row.get('amcl_sim_s'))}
    return robots == set(ROBOTS)


@contextmanager
def pose_probe(world, raw, log, localization):
    """Collect truth alongside the map estimates, never as planner input."""
    identifier = world.require_owner()
    directory = Path('/practice') / raw.relative_to(ROOT / 'practice')
    poses = raw / 'localization.csv'
    stop = raw / '.stop-observer'
    command = [world.engine, 'exec', identifier, 'bash', '-ec',
               'source /practice/fleet_ws/install/setup.bash; '
               'exec python3 /practice/oath/amcl_pose_probe.py "$1" --stop-file "$2"',
               'observer', str(directory / poses.name), str(directory / stop.name)]
    proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = monotonic() + 45
        while not observed(poses, localization):
            if proc.poll() is not None or monotonic() > deadline:
                raise RuntimeError(f'两车定位观测未就绪，见 {log.name}')
            sleep(.25)
        yield proc
    finally:
        stop.touch()
        try:
            proc.wait(timeout=12)
        except subprocess.TimeoutExpired:
            with suppress(ProcessLookupError):
                os.killpg(proc.pid, signal.SIGTERM)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                with suppress(ProcessLookupError):
                    os.killpg(proc.pid, signal.SIGKILL)
                with suppress(subprocess.TimeoutExpired):
                    proc.wait(timeout=5)
        stop.unlink(missing_ok=True)
    if proc.returncode:
        raise RuntimeError(f'定位观测进程异常退出，见 {log.name}')


def position_summary(raw, events, localization):
    return dict(localization=localization, max_alignment_s=MAX_ALIGNMENT_S,
                robots=summarize_localization(raw, events))


def report_positions(raw, localization):
    events = [json.loads(line) for line in (raw / 'events.jsonl').read_text().splitlines()]
    state = json.loads((raw / 'status.json').read_text())
    summary = position_summary(raw, events, localization)
    write_attempt_positions(raw, state['tasks'], events)
    (raw / 'localization.json').write_text(json.dumps(summary, indent=2, allow_nan=False) + '\n')
    return summary
