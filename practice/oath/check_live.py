"""Check terminal execution tokens and sensor artifacts of one Gazebo experiment."""
import argparse
import csv
from collections import Counter
import json
from pathlib import Path

import numpy as np
from PIL import Image


def check_sample(path, kind):
    if kind == 1:
        with Image.open(path) as image:
            image.load()
            assert image.format == 'PNG' and image.width > 0 and image.height > 0
    else:
        header, payload = path.read_bytes().split(b'DATA binary\n', 1)
        counts = [int(line.split()[1]) for line in header.splitlines() if line.startswith(b'POINTS ')]
        assert len(counts) == 1 and counts[0] > 0 and len(payload) == counts[0] * 12
        assert np.isfinite(np.frombuffer(payload, dtype='<f4')).all()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--blocked', nargs='*', default=[])
    parser.add_argument('--failed', nargs='*', default=[])
    args = parser.parse_args()
    practice = Path(__file__).resolve().parents[1]
    state = json.loads((args.run / 'status.json').read_text())
    events = [json.loads(line) for line in (args.run / 'events.jsonl').read_text().splitlines()]
    active, completed = {}, {}
    term_tokens = set()
    async_dispatches = 0
    task_counts = Counter()
    for event in events:
        kind = event['event']
        if kind == 'executing':
            robot, task, token = event['robot'], event['task'], event['token']
            assert robot not in active and token not in term_tokens and task not in completed
            assert not any(other[0] == task for other in active.values())
            if state['tasks'][task]['kind'] == 2:
                assert robot == 'robot_2'
            async_dispatches += bool(active)
            active[robot] = (task, token)
            task_counts[kind] += 1
        elif kind in ('succeeded', 'failed', 'interrupted'):
            robot, task, token = event['robot'], event['task'], event['token']
            assert active.pop(robot) == (task, token)
            assert token not in term_tokens
            term_tokens.add(token)
            task_counts[kind] += 1
            if kind == 'succeeded':
                assert task not in completed
                path = practice / Path(event['evidence']).relative_to('/practice')
                check_sample(path, state['tasks'][task]['kind'])
                completed[task] = event
    assert not active and async_dispatches
    exceptions = dict.fromkeys(args.blocked, 'blocked') | dict.fromkeys(args.failed, 'failed')
    assert exceptions.keys() <= state['tasks'].keys()
    assert set(completed) == set(state['tasks']) - exceptions.keys()
    for label, task in state['tasks'].items():
        assert task['state'] == exceptions.get(label, 'completed')
    with (args.run / 'checked-tasks.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['task', 'type', 'state', 'robot', 'completion_sim_s', 'evidence'])
        for label, task in state['tasks'].items():
            event = completed.get(label, {})
            writer.writerow([label, task['kind'], task['state'], event.get('robot', ''),
                             event.get('sim_s', ''), event.get('evidence', '')])
    report = dict(tasks=len(state['tasks']), completed=len(completed), blocked=args.blocked,
                  failed=args.failed, concurrent_dispatches=async_dispatches, event_counts=dict(task_counts))
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
