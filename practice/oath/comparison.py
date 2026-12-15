"""Audited result comparisons. A failed run stays visible and cannot win a ranking."""
from argparse import Namespace
import csv
from hashlib import sha256
import json
from pathlib import Path
from statistics import mean

from check_live import audit
from program import resolve
from scenario import Scenario


def fingerprint(data):
    raw = json.dumps(data, sort_keys=True, allow_nan=False).encode()
    return sha256(raw).hexdigest()[:16]


def measure(directory):
    run = Path(directory).resolve()
    report = audit(run)
    state = json.loads((run / 'status.json').read_text())
    config = json.loads((run / 'run.json').read_text())
    metrics = state['metrics']
    events = [json.loads(line) for line in (run / 'events.jsonl').read_text().splitlines()]
    durations = [e['duration_s'] * 1000 for e in events if e['event'] == 'allocation']
    if not durations:
        raise ValueError('No allocation rounds')
    controls = {k: config[k] for k in ('source', 'seed', 'hashes', 'max_batch', 'program_sha256', 'flight')}
    controls['tasks'] = {name: {k: v for k, v in t.items() if k != 'state'}
                         for name, t in state['tasks'].items()}
    method = config.get('allocator_sha256') or config['mode']
    return dict(scenario=config.get('scenario') or 'custom', seed=config['seed'], backend=config['source'],
                group=fingerprint(controls), algorithm=method, verified=True, completed=report['completed'],
                total=report['tasks'], sim_s=round(metrics['sim_seconds'], 4),
                ground_m=round(sum(metrics['distance_m'].values()), 4),
                sorties=len(report['flights']),
                air_planned_m=round(sum(f['planned_m'] for f in report['flights']), 4),
                interruptions=report['event_counts'].get('interrupted', 0),
                failures=metrics['execution_failures'], reassignments=metrics['reassignments'],
                rounds=len(durations), mean_allocation_ms=round(mean(durations), 4),
                max_allocation_ms=round(max(durations), 4), run=run.name, error='')


def save(rows, folder):
    fields = list(dict.fromkeys(key for row in rows for key in row))
    temp = folder / 'summary.csv.tmp'
    with temp.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    temp.replace(folder / 'summary.csv')
    (folder / 'summary.json').write_text(json.dumps(rows, indent=2, ensure_ascii=False) + '\n')


def compare(runs, folder):
    if len(set(p.resolve() for p in runs)) < 2:
        raise ValueError('至少选择两个不同的实验目录')
    rows = [measure(run) for run in runs]
    if len({row['group'] for row in rows}) != 1:
        raise ValueError('场景、种子、批量上限、任务、程序或执行环境不一致，不能直接比较')
    folder.mkdir(parents=True, exist_ok=False)
    save(rows, folder)
    for row in rows:
        print(describe(row))
    print('对照表', folder / 'summary.csv')


def describe(row):
    name = row['algorithm'][:18]
    return (f"{row['scenario']}  seed={row['seed']}  {name}  "
            f"{row['completed']}/{row['total']}  {row['sim_s']} s  "
            f"地面 {row['ground_m']} m  空中 {row['sorties']} 架次")


def batch(args, execute, default_output):
    """Run the Cartesian product, checkpoint after each trial and return failure if any row fails."""
    folder = (args.out or default_output).resolve()
    methods = [(mode, None) for mode in args.modes]
    methods.extend(('external', path) for path in args.allocator)
    identities = [resolve(p)[0] if p else m for m, p in methods]
    scenarios = [Scenario.load(name) for name in args.cases]
    for values in (identities, args.seeds, [s.name for s in scenarios]):
        if len(values) != len(set(values)):
            raise ValueError('批次中存在重复的算法、种子或场景名')
    if args.backend == 'sitl' and any(s.flight is None for s in scenarios):
        raise ValueError('PX4 软件在环只适用于空地场景')
    folder.mkdir(parents=True, exist_ok=False)
    print('批量实验', folder, flush=True)
    rows = []
    for scenario in scenarios:
        for seed in args.seeds:
            for (mode, allocator), identity in zip(methods, identities):
                path = folder / f'{scenario.name}-{seed}-{identity[:16]}'
                trial = Namespace(command='run', case=scenario.file, seed=seed, out=path,
                                  program=args.program, upstream=args.upstream, backend=args.backend,
                                  allocator=allocator, mode=mode if not allocator else 'oath',
                                  step=False, decision_timeout=args.decision_timeout, nav_timeout=420.)
                try:
                    row = measure(execute(trial, quiet=True))
                    print(describe(row), flush=True)
                except (ValueError, OSError, RuntimeError, TypeError, KeyError) as exc:
                    row = dict(scenario=scenario.name, seed=seed, algorithm=identity,
                               verified=False, run=path.name, error=str(exc)[:500])
                    print('未通过', path.name, row['error'], flush=True)
                rows.append(row)
                save(rows, folder)
    print('结果', folder / 'summary.csv')
    if not all(r['verified'] for r in rows):
        raise RuntimeError('存在未通过核验的实验，已保留记录')
