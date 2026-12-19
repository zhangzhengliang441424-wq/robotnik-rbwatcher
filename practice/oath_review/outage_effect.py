"""Paired, descriptive analysis for practice/experiments/batches/outage.yaml.

Read the exported batch plan and verified summaries. Never execute archived user code.
Positive deltas mean the outage condition took longer or drove farther.
"""
import argparse
import csv
import json
import sys
from itertools import product
from math import isfinite
from pathlib import Path
from statistics import mean, stdev

ONLINE, OUTAGE = 'always-online', 'air-ground'


def summarize(plan, rows):
    seeds = plan['seeds']
    methods = [method['id'] for method in plan['methods']]
    cases = [case['name'] for case in plan['cases']]
    expected = set(product(cases, methods, seeds))
    if (plan['backend'] != 'model' or cases != [ONLINE, OUTAGE] or plan['program_sha256']
            or any(case['max_batch'] != 1 for case in plan['cases'])
            or not expected or len(expected) != plan['trials']):
        raise ValueError('Expected an offline outage batch with identical work and single-task dispatch')
    samples, groups, cohorts = {}, {}, {}
    for row in rows:
        case, method, seed = key = (row['scenario'], row['algorithm'], int(row['seed']))
        if key not in expected or key in samples:
            raise ValueError(f'Unexpected or repeated trial {key}')
        if (row['verified'] != 'True' or row['backend'] != 'model' or row['flight'] != 'model'
                or row['completed'] != '11' or row['total'] != '11' or row['sorties'] != '2'
                or not all(isfinite(float(row[k])) and float(row[k]) >= 0 for k in ('sim_s', 'ground_m'))):
            raise ValueError(f'Check the failed or incomplete trial {key}')
        if (groups.setdefault((case, seed), row['group']) != row['group']
                or cohorts.setdefault(case, row['cohort']) != row['cohort']):
            raise ValueError(f'Changed controls within scenario {case}')
        samples[key] = row
    if samples.keys() != expected:
        raise ValueError(f'Missing trials {sorted(expected - samples.keys())}')
    for method in methods:
        changes, distances = [], []
        for seed in seeds:
            before, after = (samples[case, method, seed] for case in (ONLINE, OUTAGE))
            changes.append(float(after['sim_s']) - float(before['sim_s']))
            distances.append(float(after['ground_m']) - float(before['ground_m']))
        yield dict(algorithm=method, pairs=len(seeds), slower=sum(x > 0 for x in changes),
                   tied=changes.count(0), faster=sum(x < 0 for x in changes),
                   mean_delta_s=round(mean(changes), 4),
                   sd_delta_s=round(stdev(changes), 4) if len(changes) > 1 else '',
                   mean_delta_ground_m=round(mean(distances), 4))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, help='Directory containing batch.json and summary.csv')
    folder = parser.parse_args().folder
    plan = json.loads((folder / 'batch.json').read_text())
    with (folder / 'summary.csv').open(newline='') as stream:
        results = list(summarize(plan, csv.DictReader(stream)))
    output = csv.DictWriter(sys.stdout, fieldnames=list(results[0]), lineterminator='\n')
    output.writeheader()
    output.writerows(results)


if __name__ == '__main__':
    main()
