"""Audit exclusive dispatch, terminal results and evidence, including interrupted visits."""
import argparse
import csv
import json
from collections import Counter
from hashlib import sha256
from math import dist
from pathlib import Path
from types import SimpleNamespace

from air.evidence import verify_proof
from air.plan import AERIAL, AIRCRAFT, FlightPlan, identifier
from model_air import check_model
from records import artifact, check_ground
from records import check_sample as check_sample


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_manifest(run, state):
    file = run / 'run.json'
    manifest = json.loads(file.read_text()) if file.exists() else {}
    for key, name in (('program', 'algorithm.py'), ('allocator', 'allocator.py')):
        expected = manifest.get(key + '_sha256')
        if expected:
            require(sha256((run / name).read_bytes()).hexdigest() == expected, f'Changed {name}')
    plan = None
    if 'flight' in state:
        profile = state['flight']['profile']
        plan = FlightPlan.load(run / 'flight-plan.json', 'sitl' if profile == 'model' else profile)
        require(plan.digest == state['flight']['plan_sha256'] == manifest['hashes']['air_plan'],
                'Flight plan digest mismatch')
        require(profile == manifest['flight'], 'Flight profile mismatch')
    return manifest, plan


def audit(run, blocked=(), failed=(), *, require_concurrent=False):
    run = Path(run).resolve()
    state = json.loads((run / 'status.json').read_text())
    manifest, plan = read_manifest(run, state)
    source = state.get('source', 'ros')
    require(manifest.get('source', source) == source, 'Run source mismatch')
    require(not state.get('allocation_error') and not state.get('algorithm', {}).get('error'),
            'A program reported an error')
    events = [json.loads(line) for line in (run / 'events.jsonl').read_text().splitlines()]
    active, completed = {}, {}
    tokens, flights = set(), []
    async_dispatches = 0
    counts = Counter()
    tasks = state['tasks']
    for event in events:
        kind = event['event']
        if kind not in ('executing', 'succeeded', 'failed', 'interrupted'):
            continue
        counts[kind] += 1
        robot, label, token = event['robot'], event['task'], identifier(event['token'])
        task = SimpleNamespace(**tasks[label])
        if kind == 'executing':
            require(robot not in active and token not in tokens and label not in completed
                    and all(other[0] != label for other in active.values()), 'Overlapping task or token')
            capability = state['robots'][robot]['capability']
            require(1 <= task.kind <= len(capability) and capability[task.kind - 1] == 1,
                    f'Invalid capability for {robot} and {label}')
            require((task.kind == AERIAL) == (robot == AIRCRAFT), 'Ground/air dispatch mismatch')
            if getattr(task, 'review_of', None):
                require(task.review_of in completed, 'Review before verified source task')
            async_dispatches += bool(active)
            active[robot] = (label, token)
            tokens.add(token)
            continue
        require(active.pop(robot, None) == (label, token), 'Mismatched terminal receipt')
        if kind != 'succeeded':
            continue
        evidence = event['evidence']
        if 'evidence' in state:
            require(state['evidence'].get(label) == evidence, 'Status and receipt evidence differ')
        if task.kind == AERIAL:
            require(plan is not None, 'Missing flight plan')
            path = artifact(run, evidence)
            if source == 'model':
                info = check_model(path, token, task, plan)
            else:
                require(path == run / 'flight' / token / 'observation.json', 'Unexpected receipt path')
                info = verify_proof(path, token, label, plan.profile, plan=plan, visit=task)
            flights.append(dict(task=label, profile=info['profile'], site=info['site'],
                                planned_m=2 * (dist(task.pickup, plan.home) + plan.height),
                                duration_s=info['duration_s'],
                                estimated_error_m=info.get('observation', {}).get('error_m')))
            if plan.profile == 'gazebo':
                flights[-1]['truth_error_m'] = dist(info['observation']['truth_xyz'], info['goal_xyz'])
                flights[-1]['frame_sha256'] = info['frame_sha256']
        else:
            check_ground(run, evidence, task, token, source)
        completed[label] = event
    require(not active and not any(r['active'] for r in state['robots'].values()), 'Unclosed lease')
    require(not require_concurrent or async_dispatches > 0, 'Concurrent dispatch was expected')
    exceptions = dict.fromkeys(blocked, 'blocked') | dict.fromkeys(failed, 'failed')
    require(exceptions.keys() <= tasks.keys() and set(completed) == tasks.keys() - exceptions.keys(),
            'Missing or unexpected task completion')
    for label, task in tasks.items():
        require(task['state'] == exceptions.get(label, 'completed'), f'Unexpected final state for {label}')
    with (run / 'checked-tasks.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['task', 'type', 'state', 'robot', 'completion_sim_s', 'evidence'])
        for label, task in tasks.items():
            event = completed.get(label, {})
            writer.writerow([label, task['kind'], task['state'], event.get('robot', ''),
                             event.get('sim_s', ''), event.get('evidence', '')])
    report = dict(tasks=len(tasks), completed=len(completed), blocked=list(blocked), failed=list(failed),
                  concurrent_dispatches=async_dispatches, event_counts=dict(counts), source=source,
                  flights=flights)
    (run / 'audit.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--blocked', nargs='*', default=[])
    parser.add_argument('--failed', nargs='*', default=[])
    parser.add_argument('--require-concurrent', action='store_true')
    args = parser.parse_args()
    print(json.dumps(audit(args.run, args.blocked, args.failed,
                           require_concurrent=args.require_concurrent), indent=2))


if __name__ == '__main__':
    main()
