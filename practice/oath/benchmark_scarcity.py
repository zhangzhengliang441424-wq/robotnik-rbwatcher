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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--upstream', type=Path, default=benchmark.DEFAULT_UPSTREAM)
    parser.add_argument('--roadmap-dir', type=Path, default=benchmark.DEFAULT_ROADMAP_DIR)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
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
