"""Audit exclusive dispatch, terminal results and evidence, including interrupted visits."""
import argparse
import csv
import json
import re
from collections import Counter
from hashlib import sha256
from math import dist
from pathlib import Path
from types import SimpleNamespace

from air.evidence import verify_proof
from air.plan import AERIAL, AIRCRAFT, FlightPlan, identifier
from gazebo.localization import position_summary
from model_air import check_model
from records import INPUT_FILES, artifact, check_ground
from records import check_sample as check_sample
from shared_goal import verify_selection
from decision_budget import allocation_limit


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_manifest(run, state):
    file = run / 'run.json'
    manifest = json.loads(file.read_text()) if file.exists() else {}
    for key, name in (('program', 'algorithm.py'), ('allocator', 'allocator.py'), ('estimator', 'estimator.py')):
        expected = manifest.get(key + '_sha256')
        if expected:
            require(sha256((run / name).read_bytes()).hexdigest() == expected, f'Changed {name}')
    if manifest.get('version') == 2:
        recorded = manifest.get('software', {})
        if 'fleet_image_sha256' in recorded:
            image = recorded['fleet_image_sha256']
            require(isinstance(image, str) and re.fullmatch('[0-9a-f]{64}', image),
                    'Invalid fleet image ID')
        for key, expected in manifest['hashes'].items():
            actual = sha256((run / INPUT_FILES[key]).read_bytes()).hexdigest()
            require(actual == expected, 'Changed experiment input ' + key)
        require(state['mode'] == manifest['mode'] and state['seed'] == manifest['seed'],
                'Mode or seed differs from the experiment manifest')
    simulator = manifest.get('simulator_sha256')
    runtime = run / 'flight/simulator.json'
    if simulator or runtime.exists():
        require(sha256(runtime.read_bytes()).hexdigest() == simulator, 'PX4 runtime fingerprint mismatch')
    plan = None
    if 'flight' in state:
        profile = state['flight']['profile']
        plan = FlightPlan.load(run / 'flight-plan.json', 'sitl' if profile == 'model' else profile)
        require(plan.digest == state['flight']['plan_sha256'] == manifest['hashes']['air_plan'],
                'Flight plan digest mismatch')
        require(profile == manifest['flight'], 'Flight profile mismatch')
    return manifest, plan


def audit(run, blocked=(), failed=(), *, require_concurrent=False, expected=None, write=True):
    run = Path(run).resolve()
    if (run / 'archive.json').is_file():
        hashes = json.loads((run / 'archive.json').read_text())['sha256']
        for name, file_digest in hashes.items():
            path = (run / name).resolve()
            require(path.is_relative_to(run) and sha256(path.read_bytes()).hexdigest() == file_digest,
                    f'Archived file changed: {name}')
    state = json.loads((run / 'status.json').read_text())
    manifest, plan = read_manifest(run, state)
    source = state.get('source', 'ros')
    require(manifest.get('source', source) == source, 'Run source mismatch')
    field = source == 'field'
    require(field == bool(plan and plan.profile == 'field'), 'Field plan and source mismatch')
    require(not state.get('allocation_error') and not state.get('algorithm', {}).get('error')
            and not state.get('estimator', {}).get('error'),
            'A program reported an error')
    if manifest.get('estimator'):
        est_state = state.get('estimator') or {}
        require(est_state.get('kind') == manifest['estimator']
                and est_state.get('sha256') == manifest.get('estimator_sha256'),
                'Estimator metadata differs from the experiment manifest')
    events = [json.loads(line) for line in (run / 'events.jsonl').read_text().splitlines()]
    verify_selection(manifest, state, events, plan)
    active, completed = {}, {}
    tokens, flights = set(), []
    async_dispatches = 0
    counts = Counter()
    tasks = state['tasks']
    aircraft = {name for name, r in state['robots'].items() if r['mobility'] == 'air'}
    variants = state.get('alternatives', {})
    if 'roadmap' in manifest:
        import yaml
        scene = yaml.safe_load((run / 'scene.yaml').read_text()) if 'scene' in manifest['hashes'] else {}
        scenario = yaml.safe_load((run / 'scenario.yaml').read_text()) if 'scenario' in manifest['hashes'] else {}
        expected_air = scene.get('aircraft', [AIRCRAFT] if plan else [])
        require(aircraft == set(expected_air) and (source == 'model' or not aircraft or aircraft == {AIRCRAFT}),
                'Aircraft roster differs from configuration')
        if 'station' in manifest['hashes']:
            station = yaml.safe_load((run / 'station.yaml').read_text())
            require(set(state['robots']) - aircraft == set(station['robots']),
                    'Ground roster differs from configuration')
        expected_roadmap = scene.get('roadmap', 'upstream' if manifest.get('upstream') else 'native')
        require(manifest['roadmap'] == expected_roadmap, 'Unexpected roadmap')
        require({k: v['site'] for k, v in variants.items()} == scenario.get('alternatives', {}),
                'Alternative observation catalog changed')
        for key, view in variants.items():
            site = plan.sites[view['site']]
            require(tasks[key]['priority'] == view['priority'] and tasks[key]['kind'] == 1 and view['kind'] == AERIAL and key == view['id']
                    and tuple(view['pickup']) == site.xy and view['height_m'] == plan.height
                    and tasks[key]['equipment'] == view['equipment'] == site.equipment,
                    'Observation does not match the inspection goal')
        budget = manifest['allocation_budget_s']
        require(budget == allocation_limit(manifest['decision_timeout_s'], source),
                'Allocation budget mismatch')
        for event in events:
            if event['event'] in ('allocation', 'allocation_idle'):
                if budget is None:
                    require(event['budget_s'] is None and event['decision_s'] >= 0,
                            'Invalid decision time or budget')
                else:
                    require(event['budget_s'] == budget and 0 <= event['decision_s'] <= budget,
                            'Invalid decision time or budget')
    require(bool(tasks), 'No tasks in this run')
    if expected is not None:
        labels = set(expected)
        require(len(labels) == len(expected), 'Repeated expected task ID')
        require(tasks.keys() == labels, f'任务集合不符合预期。缺少 {sorted(labels - tasks.keys())}，'
                f'额外 {sorted(tasks.keys() - labels)}')
    # Field dispatch requires a positive disarm/landing report before either
    # vehicle can start. A concurrent flight is allowed only in simulation.
    ground_held = True
    for event in events:
        kind = event['event']
        if field and kind == 'ground_hold':
            ground_held = event.get('blocked') is not False
        if kind not in ('executing', 'succeeded', 'failed', 'interrupted'):
            continue
        counts[kind] += 1
        robot, label, token = event['robot'], event['task'], identifier(event['token'])
        concrete = variants.get(label, tasks[label]) if robot in aircraft else tasks[label]
        task = SimpleNamespace(**concrete)
        if kind == 'executing':
            if field:
                require(not active if robot == AIRCRAFT else AIRCRAFT not in active,
                        'Overlapping field flight and ground leases')
                require(robot == AIRCRAFT or not ground_held,
                        'Field vehicle dispatched without a confirmed ground release')
            require(robot not in active and token not in tokens and label not in completed
                    and all(other[0] != label for other in active.values()), 'Overlapping task or token')
            capability = state['robots'][robot]['capability']
            require(1 <= task.kind <= len(capability) and capability[task.kind - 1] == 1,
                    f'Invalid capability for {robot} and {label}')
            require((task.kind == AERIAL) == (robot in aircraft), 'Ground/air dispatch mismatch')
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
        if manifest.get('version') == 2:
            require(event.get('sha256') == sha256(artifact(run, evidence).read_bytes()).hexdigest(),
                    f'Evidence digest mismatch for {label}')
        if 'evidence' in state:
            require(state['evidence'].get(label) == evidence, 'Status and receipt evidence differ')
        if task.kind == AERIAL:
            require(plan is not None, 'Missing flight plan')
            path = artifact(run, evidence)
            if source == 'model':
                info = check_model(path, token, task, plan, robot)
            else:
                require(path == run / 'flight' / token / 'observation.json', 'Unexpected receipt path')
                info = verify_proof(path, token, label, plan.profile, plan=plan, visit=task)
            flights.append(dict(task=label, robot=robot, profile=info['profile'], site=info['site'],
                                planned_m=2 * (dist(task.pickup, plan.home) + plan.height),
                                duration_s=info['duration_s'],
                                estimated_error_m=info.get('observation', {}).get('error_m')))
            if plan.profile == 'gazebo':
                flights[-1]['truth_error_m'] = dist(info['observation']['truth_xyz'], info['goal_xyz'])
                flights[-1]['frame_sha256'] = info['frame_sha256']
        else:
            check_ground(run, evidence, task, token, source)
        completed[label] = event
    if 'completed_by' in state:
        require(state['completed_by'] == {k: e['robot'] for k, e in completed.items()},
                'Completion owner differs from the evidence')
    require(not active and not any(r['active'] for r in state['robots'].values()), 'Unclosed lease')
    require(not require_concurrent or async_dispatches > 0, 'Concurrent dispatch was expected')
    exceptions = dict.fromkeys(blocked, 'blocked') | dict.fromkeys(failed, 'failed')
    require(exceptions.keys() <= tasks.keys() and set(completed) == tasks.keys() - exceptions.keys(),
            'Missing or unexpected task completion')
    for label, task in tasks.items():
        require(task['state'] == exceptions.get(label, 'completed'), f'Unexpected final state for {label}')
    report = dict(tasks=len(tasks), completed=len(completed), blocked=list(blocked), failed=list(failed),
                  concurrent_dispatches=async_dispatches, event_counts=dict(counts), source=source,
                  flights=flights)
    if (run / 'localization.json').is_file():
        platform = manifest.get('platform', {})
        require(source == 'ros' and platform.get('simulation') is True
                and type(platform.get('truth_map_tf')) is bool, 'Missing simulation localization profile')
        actual = 'truth' if platform['truth_map_tf'] else 'amcl'
        summary = position_summary(run, events, actual)
        require(summary == json.loads((run / 'localization.json').read_text()),
                'Localization metrics do not match the recorded poses and platform')
        report['localization'] = summary
    if not write:
        return report
    with (run / 'checked-tasks.csv').open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['task', 'type', 'state', 'robot', 'completion_sim_s', 'evidence'])
        for label, task in tasks.items():
            event = completed.get(label, {})
            kind = variants.get(label, task)['kind'] if event.get('robot') in aircraft else task['kind']
            writer.writerow([label, kind, task['state'], event.get('robot', ''),
                             event.get('sim_s', ''), event.get('evidence', '')])
    (run / 'audit.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--blocked', nargs='*', default=[])
    parser.add_argument('--failed', nargs='*', default=[])
    parser.add_argument('--require-concurrent', action='store_true')
    parser.add_argument('--expect', nargs='+', help='Require exactly these task IDs, including generated visits')
    args = parser.parse_args()
    print(json.dumps(audit(args.run, args.blocked, args.failed,
                           require_concurrent=args.require_concurrent, expected=args.expect), indent=2))


if __name__ == '__main__':
    main()
