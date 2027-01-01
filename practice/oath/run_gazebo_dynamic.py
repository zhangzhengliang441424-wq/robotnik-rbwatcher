"""Run identical simulation-clock events on the three Gazebo allocators."""
import argparse
import csv
import json
from math import hypot
import os
from pathlib import Path
import subprocess
import sys
from time import monotonic, sleep

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'oath_review'))
from run_gazebo_mode import (DEFAULT_ENV_PY, DEFAULT_SITES, ENGINE,
                             REPO_ROOT, RESULTS_DIR, run_cmd,
                             start_fleet_and_wait, stop_fleet, terminate_process_group)
DEFAULT_MAP = REPO_ROOT / '.run/oath/occupancy.npz'
from summarize_gazebo_bench import summarize_mode

from policies import BASELINE_MODES, MODE_CHOICES
TERMINAL = {'completed', 'failed', 'blocked', 'impossible'}
COSTMAP_PROBE = """
import json
from math import floor
import rclpy
from rclpy.node import Node
from nav2_msgs.srv import GetCostmap
rclpy.init()
node = Node('audit_dynamic_obstacle')
counts = {}
for robot in ('robot', 'robot_2'):
    path = f'/{robot}/global_costmap/get_obstacle_layer'
    client = node.create_client(GetCostmap, path)
    if not client.wait_for_service(timeout_sec=1):
        continue
    future = client.call_async(GetCostmap.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=2)
    if not future.done():
        continue
    costmap = future.result().map
    meta = costmap.metadata
    i = floor((X - meta.origin.position.x) / meta.resolution)
    j = floor((Y - meta.origin.position.y) / meta.resolution)
    rad = int(0.4 / meta.resolution)
    cells = [int(costmap.data[row * meta.size_x + col])
             for row in range(max(0, j-rad), min(meta.size_y, j+rad+1))
             for col in range(max(0, i-rad), min(meta.size_x, i+rad+1))]
    counts[robot] = cells.count(254)
print(json.dumps(counts))
node.destroy_node()
rclpy.shutdown()
"""


def ctl(log, op, payload=None):
    command = ['bash', 'robotnik.sh', 'sim-ctl', op]
    if payload is not None:
        command.append(json.dumps(payload))
    result = run_cmd(command, timeout=25)
    with log.open('a', encoding='utf-8') as stream:
        stream.write(result.stdout + result.stderr + '\n')
    if result.returncode or 'success=True' not in result.stdout:
        raise RuntimeError(f'{op} rejected: {result.stdout} {result.stderr}')


def state(folder):
    return json.loads((folder / 'status.json').read_text(encoding='utf-8'))


def parse_costmaps(stdout):
    for line in reversed(stdout.splitlines()):
        if not line.lstrip().startswith('{'):
            continue
        try:
            report = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(report, dict) and set(report) == {'robot', 'robot_2'} and all(
                type(v) is int and v >= 0 for v in report.values()):
            return report
    raise ValueError('No valid dual-robot costmap report in command output')


def observe_costmaps(folder, xy, phase):
    script = f'X, Y = {float(xy[0])}, {float(xy[1])}\n' + COSTMAP_PROBE
    cmd = [ENGINE, 'exec', 'rb-fleet', 'bash', '-lc',
           f"source /practice/fleet_ws/install/setup.bash; python3 - <<'PROBE'\n{script}\nPROBE"]
    query = run_cmd(cmd, timeout=12)
    (folder / f'costmap-{phase}.log').write_text(query.stdout + query.stderr, encoding='utf-8')
    query.check_returncode()
    result = parse_costmaps(query.stdout)
    (folder / f'costmap-{phase}.json').write_text(json.dumps(result) + '\n')
    return result


def run_mode(mode, timeline, options):
    profile = ['truth_map_tf:=true', *(['gui:=false', 'rviz:=false'] if options.headless else [])]
    ready, attempts = start_fleet_and_wait(profile)
    before = set(RESULTS_DIR.glob('oath-live-*'))
    trace = options.out / f'{mode}-bridge.log'
    env = dict(os.environ, OATH_SITES=str(options.sites.resolve()), OATH_MAP=str(options.map.resolve()))
    with trace.open('w') as stream:
        bridge = subprocess.Popen(
            ['bash', 'robotnik.sh', 'sim', '--mode', mode, '--max-batch', '1'],
            cwd=REPO_ROOT, env=env, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = monotonic() + 70
        while monotonic() < deadline and bridge.poll() is None:
            paths = sorted(set(RESULTS_DIR.glob('oath-live-*')) - before)
            if paths and (paths[-1] / 'status.json').exists():
                folder = paths[-1]
                break
            sleep(.6)
        else:
            raise RuntimeError(f'Could not start bridge: {trace}')
        (folder / 'platform-ready.txt').write_text(ready)
        operators = folder / 'operator-events.log'
        controls = []
        obstacle = next((e['payload']['xy'] for e in timeline
                         if e['operation'] == 'inject_obstacle'), None)
        before_cost = observe_costmaps(folder, obstacle, 'before') if obstacle else {}
        ctl(operators, 'start')
        print(f'[{mode}] {folder.name}, startup attempts={attempts}', flush=True)
        deadline = monotonic() + options.timeout
        last_note = -30
        after_cost = None
        last_costmap_probe = -1e9
        while monotonic() < deadline:
            snap = state(folder)
            sim = snap['metrics']['sim_seconds']
            if len(controls) < len(timeline):
                event = timeline[len(controls)]
                if sim >= event['at']:
                    requested_at = sim
                    ctl(operators, event['operation'], event['payload'])
                    controls.append(dict(**event, requested_at=requested_at,
                                         acknowledged_at=state(folder)['metrics']['sim_seconds']))
                    (folder / 'scheduled-events.json').write_text(json.dumps(controls, indent=2) + '\n')
                    print(f'[{mode}] {event["operation"]} at {sim:.1f}s', flush=True)
            if obstacle and after_cost is None and sim >= timeline[-1]['at'] + 2:
                after_cost = observe_costmaps(folder, obstacle, 'after')
                last_costmap_probe = sim
            elif (obstacle and after_cost is not None and sum(after_cost.values()) == 0
                  and sim - last_costmap_probe >= 4.0
                  and snap.get('robots')
                  and min(hypot(r['xy'][0] - obstacle[0], r['xy'][1] - obstacle[1])
                          for r in snap['robots'].values()) <= 5.0):
                probe_now = observe_costmaps(folder, obstacle, 'after')
                after_cost = {k: max(after_cost.get(k, 0), probe_now.get(k, 0))
                              for k in ('robot', 'robot_2')}
                (folder / 'costmap-after.json').write_text(json.dumps(after_cost) + '\n')
                last_costmap_probe = sim
            if sim - last_note >= 30:
                print(f'[{mode}] {sim:.1f}s {snap["metrics"]["task_counts"]}', flush=True)
                last_note = sim
            if (len(controls) == len(timeline)
                    and all(t['state'] in TERMINAL for t in snap['tasks'].values())
                    and all(not r['active'] and not r['queue'] for r in snap['robots'].values())):
                break
            sleep(.4)
        else:
            raise TimeoutError(f'[{mode}] {options.timeout}s timeout, inspect {folder}')
        if obstacle and (after_cost is None or sum(after_cost.values()) == 0):
            probe_now = observe_costmaps(folder, obstacle, 'after')
            base = after_cost or {}
            after_cost = {k: max(base.get(k, 0), probe_now.get(k, 0))
                          for k in ('robot', 'robot_2')}
            (folder / 'costmap-after.json').write_text(json.dumps(after_cost) + '\n')
        ctl(operators, 'pause')
        ctl(operators, 'release')
        terminal = state(folder)['tasks']
        cmd = [str(DEFAULT_ENV_PY), str(REPO_ROOT / 'practice/oath/check_live.py'), str(folder)]
        for key in ('failed', 'blocked'):
            labels = [label for label, task in terminal.items() if task['state'] == key]
            if labels:
                cmd.extend(['--' + key, *labels])
        checks = run_cmd(cmd, timeout=30)
        (folder / 'verification.log').write_text(checks.stdout + checks.stderr)
        checks.check_returncode()
        report = summarize_mode(mode, folder)
        report.update(start_attempts=attempts, dynamic_events=len(controls),
                      costmap_hits_before=sum(before_cost.values()),
                      costmap_hits_after=sum((after_cost or {}).values()))
        (folder / 'dynamic-report.json').write_text(json.dumps(report, indent=2) + '\n')
        print(f'[{mode}] {report["completed_tasks"]}/{report["total_tasks"]} '
              f'in {report["makespan_sim_s"]:.1f}s', flush=True)
        return report
    finally:
        logs = run_cmd([ENGINE, 'logs', 'rb-fleet'], timeout=20)
        (options.out / f'{mode}-ros.log').write_text(logs.stdout + logs.stderr)
        terminate_process_group(bridge)
        stop_fleet()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--map', type=Path, default=DEFAULT_MAP)
    parser.add_argument('--sites', type=Path, default=DEFAULT_SITES)
    scenario = parser.add_mutually_exclusive_group()
    scenario.add_argument('--timeline', type=Path, default=Path(__file__).parent / 'fixtures/dynamic-events.json')
    scenario.add_argument('--static', action='store_true', help='Run without timed interventions')
    parser.add_argument('--mode', choices=MODE_CHOICES, action='append')
    parser.add_argument('--timeout', type=int, default=300)
    parser.add_argument('--headless', action='store_true')
    options = parser.parse_args()
    options.out = options.out.resolve()
    options.out.mkdir(parents=True, exist_ok=False)
    modes = options.mode or MODE_CHOICES[:3]
    timeline = [] if options.static else json.loads(options.timeline.read_text())
    (options.out / 'timeline.json').write_text(json.dumps(timeline, indent=2) + '\n')
    results = []
    for mode in modes:
        results.append(run_mode(mode, timeline, options))
        report_name = 'gazebo_static_benchmark.csv' if options.static else 'gazebo_dynamic_benchmark.csv'
        with (options.out / report_name).open('w', newline='') as stream:
            table = csv.DictWriter(stream, fieldnames=list(results[0]))
            table.writeheader()
            table.writerows(results)


if __name__ == '__main__':
    main()
