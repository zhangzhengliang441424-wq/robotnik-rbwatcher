"""Run a cold-start Gazebo AMCL trial and collect localization and inspection evidence."""
import argparse
import csv
import json
from math import hypot
import os
from pathlib import Path
import shutil
from statistics import median, quantiles
import subprocess
import sys
from time import monotonic, sleep

REPO = Path(__file__).resolve().parents[2]
PRACTICE = REPO / 'practice'
sys.path.insert(0, str(PRACTICE / 'oath_review'))
from run_gazebo_mode import (
    DEFAULT_MAP, DEFAULT_SITES, ENGINE, run_cmd, start_fleet_and_wait, stop_fleet, terminate_process_group,
)
from summarize_gazebo_bench import summarize_mode
from inspection import ALLOCATION_MODES

TERMINAL = {'completed', 'failed', 'blocked', 'impossible'}
ROBOTS = ('robot', 'robot_2')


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
                   if abs(float(row['sim_s']) - float(row['tf_sim_s'])) <= .20]
        pairs = list(zip(samples, samples[1:]))
        motion = sum(hypot(float(a['truth_x']) - float(b['truth_x']),
                           float(a['truth_y']) - float(b['truth_y'])) for a, b in pairs)
        report[name] = dict(gazebo_distance_m=motion, samples=len(samples),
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
        writer = csv.writer(stream)
        writer.writerow(('task', 'robot', 'outcome', 'token', 'start_sim_s', 'end_sim_s',
                         'sample_sim_s', 'sample_age_s', 'goal_x', 'goal_y',
                         'gazebo_x', 'gazebo_y', 'distance_to_goal_m', 'tf_error_m'))
        for event in events:
            if event['event'] not in ('succeeded', 'failed', 'interrupted'):
                continue
            task, robot, stamp = event['task'], event['robot'], event['sim_s']
            goal = tasks[task]['pickup']
            position = min(poses[robot], key=lambda row: abs(float(row['sim_s']) - stamp),
                           default=None)
            fields = [task, robot, event['event'], event['token'], starts[event['token']], stamp]
            if position is None or abs(float(position['sim_s']) - stamp) > .20:
                writer.writerow([*fields, '', '', *goal, '', '', '', ''])
                continue
            actual = float(position['truth_x']), float(position['truth_y'])
            writer.writerow([*fields, position['sim_s'], abs(float(position['sim_s']) - stamp),
                             *goal, *actual, hypot(actual[0] - goal[0], actual[1] - goal[1]),
                             position['error_m']])


def checked(command, log, timeout=30):
    result = run_cmd(command, timeout=timeout)
    log.write_text(result.stdout + result.stderr)
    result.check_returncode()
    return result.stdout


def run_trial(args):
    output = args.out.resolve()
    probe_path = Path('/practice') / (output / 'localization.csv').relative_to(PRACTICE)
    output.mkdir(parents=True, exist_ok=False)
    profile = (['truth_map_tf:=true', 'long_routes:=true', 'rviz:=false'] if args.demo
               else ['truth_map_tf:=false', 'long_routes:=true'])
    if args.headless:
        profile.extend(['gui:=false', 'rviz:=false'])
    (output / 'trial.json').write_text(json.dumps(dict(
        mode=args.mode, sites=str(args.sites.resolve()), map=str(args.map.resolve()),
        profile=profile, max_batch=1, timeout_wall_s=args.timeout,
        nav_timeout_sim_s=args.nav_timeout), indent=2) + '\n')
    before = set((PRACTICE / 'results').glob('oath-live-*'))
    state, run_dir, bridge, probe = {}, None, None, None
    started = None
    outcome, error = 'startup_error', None
    try:
        ready, attempt = start_fleet_and_wait(profile)
        (output / 'platform-ready.txt').write_text(ready)
        print(f'两台车导航已就绪（启动次数 {attempt}）。', flush=True)
        config = '''source /practice/fleet_ws/install/setup.bash
ros2 node list
for robot in robot robot_2; do
    ros2 param get "/$robot/amcl" tf_broadcast || exit
done
'''
        status = checked([ENGINE, 'exec', 'rb-fleet', 'bash', '-lc', config],
                         output / 'localization-config.txt', timeout=40)
        if args.demo and (status.count('Boolean value is: False') != 2
                          or not all(f'/{name}_map_truth' in status for name in ROBOTS)):
            raise RuntimeError('Expected Gazebo map TF publishers for the classroom demo')
        if not args.demo and (status.count('Boolean value is: True') != 2 or '_map_truth' in status):
            raise RuntimeError('Expected AMCL TF broadcasts and zero truth TF publishers')
        with (output / 'pose-probe.log').open('w') as log:
            probe = subprocess.Popen(
                [ENGINE, 'exec', 'rb-fleet', 'bash', '-lc',
                 'source /practice/fleet_ws/install/setup.bash; '
                 'exec python3 /practice/oath/amcl_pose_probe.py "$1"', 'probe', str(probe_path)],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        env = os.environ | {'OATH_SITES': str(args.sites.resolve()), 'OATH_MAP': str(args.map.resolve())}
        with (output / 'bridge.log').open('w') as log:
            bridge = subprocess.Popen(['bash', 'robotnik.sh', 'oath', '--mode', args.mode,
                                       '--max-batch', '1', '--nav-timeout', str(args.nav_timeout)],
                                      cwd=REPO, env=env, stdout=log, stderr=subprocess.STDOUT,
                                      start_new_session=True)
        deadline = monotonic() + 85
        while monotonic() < deadline:
            if bridge.poll() is not None or probe.poll() is not None:
                raise RuntimeError('Bridge or pose observer exited during startup')
            candidates = set((PRACTICE / 'results').glob('oath-live-*')) - before
            if len(candidates) > 1:
                raise RuntimeError('More than one live experiment started')
            if candidates:
                run_dir = next(iter(candidates))
            if run_dir and (run_dir / 'status.json').exists() and (output / 'localization.csv').exists():
                with (output / 'localization.csv').open() as stream:
                    observed = {row['robot'] for row in csv.DictReader(stream) if args.demo or row.get('amcl_sim_s')}
                if observed == {'robot', 'robot_2'}:
                    break
            sleep(1)
        else:
            raise TimeoutError('AMCL samples or OATH status did not arrive')
        if args.demo:
            import yaml
            layout = yaml.safe_load((PRACTICE / 'oath_review/oath_viz.rviz').read_text())
            view = layout['Visualization Manager']['Views']['Current']
            if args.sites.name == 'station-obstacle-showcase.csv':
                view.update(X=13.5, Y=-18.5, Scale=16.)
            else:
                view.update(X=0., Y=-1., Scale=36.)
            (output / 'demo.rviz').write_text(yaml.safe_dump(layout, sort_keys=False))
            for label, command in (
                    ('markers', 'exec python3 /practice/oath_review/oath_rviz_viz.py'),
                    ('rviz', 'exec rviz2 -t "OATH 双车巡检" -d "$1" --ros-args -p use_sim_time:=true')):
                checked([ENGINE, 'exec', '-d', 'rb-fleet', 'bash', '-lc',
                         'source /practice/fleet_ws/install/setup.bash; ' + command,
                         'demo', str(probe_path.parent / 'demo.rviz')], output / f'{label}.log')
            # Allow the RViz marker observer to receive Round-1 clusters before mission start.
            sleep(1.5)
            print('地图窗口「OATH 双车巡检」显示任务点和两台车的路线。', flush=True)
        raw = checked(['bash', 'robotnik.sh', 'oathctl', 'start'], output / 'operator-start.txt')
        if 'success=True' not in raw:
            raise RuntimeError('OATH start request was rejected')
        started = monotonic()
        next_log = 0
        print(f'Mission started. Raw run {run_dir.name}', flush=True)
        outcome = 'timeout'
        while monotonic() < started + args.timeout:
            if bridge.poll() is not None or probe.poll() is not None:
                outcome = 'process_error'
                raise RuntimeError('Bridge or pose observer exited during trial')
            state = json.loads((run_dir / 'status.json').read_text())
            counts = state['metrics']['task_counts']
            if monotonic() >= next_log:
                if args.demo:
                    print(f"巡检进度 {counts.get('completed', 0)} / {len(state['tasks'])}", flush=True)
                else:
                    print(f"round={state['round']} sim={state['metrics']['sim_seconds']:.1f}s {counts}", flush=True)
                next_log = monotonic() + 18
            if set(counts) <= TERMINAL and all(not r['active'] and not r['queue']
                                               for r in state['robots'].values()):
                outcome = 'terminal'
                break
            sleep(1)
    except (Exception, KeyboardInterrupt) as exc:
        error = f'{type(exc).__name__}: {exc}'
        (output / 'error.txt').write_text(error + '\n')
    finally:
        try:
            commands = [('gazebo-nav2.log', [ENGINE, 'logs', 'rb-fleet'])]
            if bridge and bridge.poll() is None and started is not None:
                commands[:0] = [(f'operator-{op}.txt', ['bash', 'robotnik.sh', 'oathctl', op])
                                for op in ('pause', 'release')]
            for filename, command in commands:
                try:
                    result = run_cmd(command, timeout=22)
                    (output / filename).write_text(result.stdout + result.stderr)
                except subprocess.TimeoutExpired as exc:
                    (output / filename).write_text(str(exc) + '\n')
        finally:
            if probe:
                terminate_process_group(probe)
            if bridge:
                terminate_process_group(bridge)
            stop_fleet()

    if not run_dir or not (run_dir / 'status.json').exists():
        raise RuntimeError(error or outcome)
    for name in ('events.jsonl', 'status.json', 'trajectory.csv'):
        shutil.copy2(run_dir / name, output / name)
    state = json.loads((output / 'status.json').read_text())
    blocked = [tid for tid, task in state['tasks'].items() if task['state'] == 'blocked']
    failed = [tid for tid, task in state['tasks'].items() if task['state'] == 'failed']
    if outcome == 'terminal':
        check = run_cmd([sys.executable, str(PRACTICE / 'oath/check_live.py'), str(run_dir),
                         '--blocked', *blocked, '--failed', *failed], timeout=40)
        (output / 'verification.log').write_text(check.stdout + check.stderr)
        if check.returncode:
            outcome = 'verification_error'
    samples = output / 'samples'
    samples.mkdir()
    events = [json.loads(line) for line in (output / 'events.jsonl').read_text().splitlines()]
    has_poses = (output / 'localization.csv').is_file()
    if has_poses:
        write_attempt_positions(output, state['tasks'], events)
    for event in events:
        if event['event'] == 'succeeded':
            source = PRACTICE / Path(event['evidence']).relative_to('/practice')
            shutil.copy2(source, samples / (event['task'] + source.suffix))
    label = f'{args.mode}_demo_truth' if args.demo and args.mode != 'oath' else ('oath_demo_truth' if args.demo else f'{args.mode}_amcl' if args.mode != 'oath' else 'oath_amcl')
    summary = summarize_mode(label, run_dir)
    elapsed = None if outcome == 'terminal' else summary['makespan_sim_s']
    summary.update(outcome=outcome, error=error, failed_tasks=failed, blocked_task_ids=blocked,
                   snapped_dispatches=sum(e['event'] == 'graph_snap' for e in events),
                   localization=summarize_localization(output, events, elapsed) if has_poses else {})
    summary['passed'] = outcome == 'terminal' and summary['completed_tasks'] == summary['total_tasks']
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    if args.demo:
        print(f"本轮完成 {summary['completed_tasks']} / {summary['total_tasks']} 个任务。", flush=True)
    else:
        print(json.dumps(summary, indent=2), flush=True)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    display = parser.add_mutually_exclusive_group()
    display.add_argument('--demo', action='store_true', help='Open the live OATH inspection map using truth TF')
    display.add_argument('--headless', action='store_true', help='Run AMCL without Gazebo GUI or RViz')
    parser.add_argument('--mode', choices=ALLOCATION_MODES, default='oath')
    parser.add_argument('--sites', type=Path, default=Path(os.getenv('OATH_SITES', DEFAULT_SITES)))
    parser.add_argument('--map', type=Path, default=Path(os.getenv('OATH_MAP', DEFAULT_MAP)))
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=420)
    parser.add_argument('--nav-timeout', type=float, default=420)
    args = parser.parse_args()
    if not args.sites.is_file() or not args.map.is_file():
        parser.error(f'找不到点位 {args.sites} 或地图 {args.map}。请先运行 bash robotnik.sh oath-setup')
    if not args.out.resolve().is_relative_to(PRACTICE):
        parser.error('结果目录需在共享的 practice/ 内，如 practice/results/amcl-01')
    if args.timeout <= 0 or args.nav_timeout <= 0:
        parser.error('Timeouts must be positive')
    return 0 if run_trial(args)['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
