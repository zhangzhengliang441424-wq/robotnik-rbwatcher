"""Measure scarcity ablation on the independent 12-site event simulator."""
import argparse
import csv
import json
from pathlib import Path
import sys
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'oath_review'))
import benchmark_station as benchmark
from inspection import ALLOCATION_MODES, InspectionFleet
from summarize_gazebo_bench import summarize_mode


def measure(upstream, grid, tasks, mode):
    ordinary_by_generalist = []
    assignment_order = []

    class ObservedFleet(InspectionFleet):
        def finish(self, name, token, outcome, evidence=''):
            label, _ = self.active.get(name, ('', ''))
            accepted = super().finish(name, token, outcome, evidence)
            if accepted and outcome == 'succeeded':
                task = self.tasks[label]
                assignment_order.append(dict(robot=name, task=label, kind=task.kind))
                if name == 'robot_2' and task.kind == 1:
                    ordinary_by_generalist.append(label)
            return accepted

    with patch.object(benchmark, 'InspectionFleet', ObservedFleet):
        metrics = benchmark.run_single(upstream, grid, tasks, scenario='static',
                                       label=mode, mode=mode, batch_size=1)
    assert metrics['completed_tasks'] == len(tasks) and len(assignment_order) == len(tasks)
    metrics['generalist_ordinary_tasks'] = len(ordinary_by_generalist)
    metrics['generalist_ordinary_ids'] = ' '.join(ordinary_by_generalist)
    return metrics, assignment_order



def csv_rows(path):
    with path.open(newline='', encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


def merge_live(experiment, baseline_static, baseline_dynamic):
    for scenario, filename, reference in (
            ('static', 'gazebo_static_benchmark.csv', baseline_static),
            ('dynamic', 'gazebo_dynamic_benchmark.csv', baseline_dynamic)):
        archived = csv_rows(reference)
        latest = csv_rows(experiment / f'gazebo-{scenario}' / filename)
        rows = []
        for record in [*archived, *latest]:
            mode = record['mode']
            folder = benchmark.REPO_ROOT / record['run_dir']
            audit = summarize_mode(mode, folder)
            expected = 8 if scenario == 'static' else 9
            assert audit['recorded_mode'] == mode
            assert audit['completed_tasks'] == audit['evidence_verified_count'] == expected
            assert audit['all_evidence_verified'] and audit['execution_failures'] == 0
            assert not audit['traj_cross_check_max_diff_m']
            status = json.loads((folder / 'status.json').read_text())
            events = [json.loads(line) for line in (folder / 'events.jsonl').read_text().splitlines()]
            ordinary = [event['task'] for event in events
                        if event['event'] == 'succeeded' and event['robot'] == 'robot_2'
                        and status['tasks'][event['task']]['kind'] == 1]
            updates = dict(generalist_ordinary_tasks=len(ordinary),
                           generalist_ordinary_ids=' '.join(ordinary))
            rows.append(dict(record, **audit, **updates))
        assert [row['mode'] for row in rows] == list(ALLOCATION_MODES)
        columns = list(dict.fromkeys(key for row in rows for key in row))
        with (experiment / filename).open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=columns)
            writer.writeheader()
            writer.writerows(rows)
        print(f'{scenario}: reconciled all {len(rows)} modes and their physical evidence')

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--upstream', type=Path, default=benchmark.DEFAULT_UPSTREAM)
    parser.add_argument('--roadmap-dir', type=Path, default=benchmark.DEFAULT_ROADMAP_DIR)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--live-baselines', nargs=2, type=Path, metavar=('STATIC_CSV', 'DYNAMIC_CSV'),
                        help='Reconcile archived baselines with new live runs in the output directory')
    args = parser.parse_args()
    if args.live_baselines:
        merge_live(args.out, *args.live_baselines)
        return
    args.out.mkdir(parents=True, exist_ok=False)
    tasks, grid = benchmark.load_station_inputs(args.roadmap_dir)
    rows, selections = [], {}
    for mode in ALLOCATION_MODES:
        metrics, selections[mode] = measure(args.upstream, grid, tasks, mode)
        rows.append(metrics)
        print(f'{mode}: {metrics["completed_tasks"]}/{len(tasks)} '
              f'{metrics["makespan_s"]}s, fast idle {metrics["idle_robot_s"]}s, '
              f'generalist ordinary {metrics["generalist_ordinary_tasks"]}', flush=True)
    with (args.out / 'offline_12site.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (args.out / 'offline_execution_order.json').write_text(json.dumps(selections, indent=2) + '\n')


if __name__ == '__main__':
    main()
