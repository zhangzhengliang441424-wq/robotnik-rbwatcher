"""Audited result comparisons. A failed run stays visible and cannot win a ranking."""
import csv
import json
import subprocess
from argparse import Namespace
from hashlib import sha256
from pathlib import Path
from statistics import mean, stdev

from batch_plan import BatchPlan
from check_live import audit
from reporting import render


def fingerprint(data):
    raw = json.dumps(data, sort_keys=True, allow_nan=False).encode()
    return sha256(raw).hexdigest()[:16]


def measure(directory, *, write=None):
    run = Path(directory).resolve()
    if write is None:
        write = not (run / 'archive.json').is_file()
    report = audit(run, write=write)
    state = json.loads((run / 'status.json').read_text())
    config = json.loads((run / 'run.json').read_text())
    metrics = state['metrics']
    events = [json.loads(line) for line in (run / 'events.jsonl').read_text().splitlines()]
    durations = [e['duration_s'] * 1000 for e in events if e['event'] == 'allocation']
    decisions = [e['decision_s'] * 1000 for e in events
                 if e['event'] in ('allocation', 'allocation_idle') and 'decision_s' in e]
    if not durations:
        raise ValueError('No allocation rounds')
    scheduled_priority = {
        e['data']['id'] for e in events
        if e.get('event') == 'scheduled' and e.get('operation') == 'set_priority'
    }
    controls = {k: config[k] for k in ('source', 'seed', 'hashes', 'max_batch', 'program_sha256', 'flight')}
    controls.update({k: config.get(k) for k in ('platform', 'nav_timeout_s', 'decision_timeout_s', 'upstream')})
    controls['roadmap'] = config.get('roadmap', 'upstream')
    controls['world'] = config.get('world', controls['roadmap'])
    if controls['roadmap'] == 'native':
        # CWA belongs to the external OATH plugin, not the shared world.
        controls.pop('upstream')
    controls['allocation_budget_s'] = config.get('allocation_budget_s')
    controls['alternatives'] = {
        name: {k: v for k, v in view.items() if not (name in scheduled_priority and k == 'priority')}
        for name, view in state.get('alternatives', {}).items()
    }
    controls['simulator_sha256'] = config.get('simulator_sha256')
    if 'shared_goal' in config:
        controls['shared_goal'] = config['shared_goal']
    controls['software'] = {k: v for k, v in config.get('software', {}).items() if k != 'commit'}
    controls['tasks'] = {
        name: {k: v for k, v in t.items() if k != 'state' and not (name in scheduled_priority and k == 'priority')}
        for name, t in state['tasks'].items()
    }
    cohort = fingerprint({k: v for k, v in controls.items() if k != 'seed'})
    base_method = config.get('allocator_sha256') or config['mode']
    est_kind = config.get('estimator')
    est_id = config.get('estimator_sha256') or est_kind
    method = base_method if (not est_id or est_id == 'euclidean') else f'{base_method}@{est_id}'
    prep_ms = sum(e['preprocess_s'] * 1000 for e in events
                  if e.get('event') == 'estimator_prepared' and 'preprocess_s' in e)
    query_ms = [e['estimator_query_s'] * 1000 for e in events
                if e.get('event') in ('allocation', 'allocation_idle') and 'estimator_query_s' in e]
    runtime = {}
    if 'localization' in report:
        stats = report['localization']
        cars = list(stats['robots'].values())
        errors = [r['p95_error_m'] for r in cars if r['p95_error_m'] is not None]
        runtime.update(localization=stats['localization'],
                       arrival_check=config['platform'].get('arrival_check'),
                       gazebo_ground_m=round(sum(r['gazebo_distance_m'] for r in cars), 4),
                       worst_ground_p95_m=round(max(errors), 4) if len(errors) == len(cars) and cars else None,
                       aligned_samples=sum(r['aligned_samples'] for r in cars))
    if 'fleet_image_sha256' in controls['software']:
        runtime['fleet_image_sha256'] = controls['software']['fleet_image_sha256']
    return dict(scenario=config.get('scenario') or 'custom', seed=config['seed'], backend=config['source'],
                group=fingerprint(controls), cohort=cohort, flight=config['flight'], algorithm=method,
                estimator=est_id or '', estimator_name=config.get('estimator_name') or est_kind or '',
                estimator_preprocess_ms=round(prep_ms, 4),
                mean_estimator_query_ms=round(mean(query_ms), 4) if query_ms else 0.0,
                verified=True, completed=report['completed'],
                total=report['tasks'], sim_s=round(metrics['sim_seconds'], 4),
                ground_m=round(sum(metrics['distance_m'].values()), 4),
                wall_s=round(metrics['wall_seconds'], 4), sorties=len(report['flights']),
                flight_s=round(sum(f['duration_s'] for f in report['flights']), 4),
                air_planned_m=round(sum(f['planned_m'] for f in report['flights']), 4),
                interruptions=report['event_counts'].get('interrupted', 0),
                failures=metrics['execution_failures'], reassignments=metrics['reassignments'],
                allocation_budget_s=config.get('allocation_budget_s'),
                decisions=len(decisions), mean_decision_ms=round(mean(decisions), 4) if decisions else None,
                max_decision_ms=round(max(decisions), 4) if decisions else None,
                rounds=len(durations), mean_allocation_ms=round(mean(durations), 4),
                max_allocation_ms=round(max(durations), 4), run=run.name, error='', **runtime)


def save(rows, folder):
    fields = list(dict.fromkeys(key for row in rows for key in row))
    temp = folder / 'summary.csv.tmp'
    with temp.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    temp.replace(folder / 'summary.csv')
    (folder / 'summary.json').write_text(json.dumps(rows, indent=2, ensure_ascii=False) + '\n')


def summarize_seeds(rows, folder):
    """Only matched seeds from complete comparisons contribute to the descriptive statistics."""
    by_scene = {}
    for row in rows:
        by_scene.setdefault(row['scenario'], []).append(row)
    summaries = []
    for scenario, trials in by_scene.items():
        methods = sorted({r['algorithm'] for r in trials})
        seeds = sorted({r['seed'] for r in trials})
        valid = []
        for seed in seeds:
            sample = [r for r in trials if r['seed'] == seed]
            if (all(r['verified'] for r in sample)
                    and sorted(r['algorithm'] for r in sample) == methods
                    and len({r['group'] for r in sample}) == 1):
                valid.extend(sample)
        # A task program can generate different tasks for different seeds.
        for cohort in sorted({r['cohort'] for r in valid}):
            for method in methods:
                run = [r for r in valid if r['cohort'] == cohort and r['algorithm'] == method]
                row = dict(scenario=scenario, cohort=cohort, algorithm=method, n=len(run),
                           seeds=' '.join(str(r['seed']) for r in run), requested_seeds=len(seeds))
                for key in ('sim_s', 'ground_m', 'flight_s'):
                    values = [r[key] for r in run]
                    row[key + '_mean'] = round(mean(values), 4)
                    row[key + '_sd'] = round(stdev(values), 4) if len(run) > 1 else ''
                summaries.append(row)
    if summaries:
        with (folder / 'by-method.csv').open('w', newline='') as stream:
            table = csv.DictWriter(stream, fieldnames=list(summaries[0]))
            table.writeheader()
            table.writerows(summaries)
    return summaries


def compare(runs, folder):
    if len(runs) < 2 or len(set(p.resolve() for p in runs)) != len(runs):
        raise ValueError('至少选择两个不同的实验目录')
    rows = [measure(run, write=False) for run in runs]
    if len({row.get('fleet_image_sha256') for row in rows}) != 1:
        raise ValueError('仿真容器镜像不同或只有部分实验记录了镜像 ID，请核对 run.json 中的 software.fleet_image_sha256')
    if len({row['group'] for row in rows}) != 1:
        raise ValueError('场景、种子、批量上限、任务、程序或执行环境不一致，不能直接比较')
    folder.mkdir(parents=True, exist_ok=False)
    save(rows, folder)
    render(rows, runs, folder)
    for row in rows:
        print(describe(row))
    print('对照表', folder / 'summary.csv', '网页报告', folder / 'report.html')


def describe(row):
    name = row.get('module') or row['algorithm'][:18]
    est = f" [{row['estimator_name']}]" if row.get('estimator_name') and '+' not in name else ''
    return (f"{row['scenario']}  seed={row['seed']}  {name}{est}  "
            f"{row['completed']}/{row['total']}  {row['sim_s']} s  "
            f"地面 {row['ground_m']} m  空中 {row['sorties']} 架次")


def batch(args, execute, default_output):
    """Run the Cartesian product, checkpoint after each trial and return failure if any row fails."""
    plan = BatchPlan.load(args)
    if args.dry_run:
        plan.preview()
        return
    folder = (args.out or default_output).resolve()
    folder.mkdir(parents=True, exist_ok=False)
    (folder / 'batch.json').write_text(json.dumps(plan.describe(), indent=2, ensure_ascii=False) + '\n')
    print('批量实验', folder, flush=True)
    rows = []
    for scenario in plan.cases:
        for seed in plan.seeds:
            for est_kind, est_path, est_id, est_name in plan.estimators:
                for mode, allocator, alloc_id in plan.methods:
                    identity = alloc_id if est_id == 'euclidean' else f'{alloc_id}@{est_id}'
                    if len(plan.estimators) == 1 and est_id == 'euclidean':
                        path = folder / f'{scenario.name}-{seed}-{alloc_id[:16]}'
                    else:
                        path = folder / f'{scenario.name}-{seed}-{est_name}-{est_id[:8]}-{alloc_id[:12]}'
                    trial = Namespace(command='run', case=scenario.file, seed=seed, out=path,
                                      program=args.program, upstream=args.upstream, backend=plan.backend,
                                      allocator=allocator, mode=mode if not allocator else 'nearest',
                                      estimator=est_path or est_kind,
                                      step=False, decision_timeout=args.decision_timeout, nav_timeout=420.,
                                      max_batch=plan.max_batch, localization=plan.localization,
                                      arrival=plan.arrival, target=plan.target)
                    try:
                        result = execute(trial, quiet=True)
                        row = measure(result)
                        config = json.loads((result / 'run.json').read_text())
                        expected_est_sha = est_id if est_kind == 'external' else None
                        if (row['algorithm'] != identity or config.get('program_sha256') != plan.program_digest
                                or config.get('estimator_sha256') != expected_est_sha):
                            raise ValueError('运行期间算法、预处理或任务程序发生变化，请固定版本后重试')
                        base_label = (Path(allocator).stem if len(str(allocator)) != 64 else '已安装算法') if allocator else mode
                        if est_id != 'euclidean':
                            row['module'] = f'{base_label} + {est_name}'
                        elif allocator:
                            row['module'] = base_label
                        print(describe(row), flush=True)
                    except (ValueError, OSError, RuntimeError, TypeError, KeyError, subprocess.SubprocessError) as exc:
                        row = dict(scenario=scenario.name, seed=seed, algorithm=identity,
                                   estimator=est_id, estimator_name=est_name,
                                   verified=False, run=path.name, error=str(exc)[:500])
                        events = path / 'events.jsonl'
                        if events.is_file():
                            for line in events.read_text().splitlines():
                                try:
                                    event = json.loads(line)
                                except ValueError:
                                    continue
                                if event.get('event') == 'allocator_error':
                                    row.update(allocation_budget_s=event.get('budget_s'),
                                               decision_timeout=event.get('timed_out'),
                                               failed_decision_s=event.get('decision_s'))
                        print('未通过', path.name, row['error'], flush=True)
                    rows.append(row)
                    save(rows, folder)
    summaries = summarize_seeds(rows, folder)
    render(rows, [folder / row['run'] for row in rows], folder, summaries)
    print('结果', folder / 'summary.csv', '网页报告', folder / 'report.html')
    if not all(r['verified'] for r in rows):
        raise RuntimeError('存在未通过核验的实验，已保留记录')
