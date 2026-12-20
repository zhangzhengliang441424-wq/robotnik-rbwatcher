"""Paired, descriptive analysis for practice/experiments/batches/outage.yaml.

Read the exported batch plan and verified summaries. Never execute archived user code.
Positive deltas mean the outage condition took longer or drove farther.
"""
import argparse
import csv
import json
import sys
from itertools import product
from math import ceil, floor, isfinite
from pathlib import Path
from statistics import mean, stdev
from xml.etree.ElementTree import Element, SubElement, indent, tostring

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


def oath_chart(rows):
    """Render signed per-seed changes from an already validated outage comparison."""
    times = {(r['scenario'], int(r['seed'])): float(r['sim_s']) for r in rows if r['algorithm'] == 'oath'}
    if not times:
        raise ValueError('The chart requires the OATH method')
    seeds = sorted(s for case, s in times if case == ONLINE)
    changes = [times[OUTAGE, s] - times[ONLINE, s] for s in seeds]
    low = min(-10, floor(min(changes) / 10) * 10)
    high = max(10, ceil(max(changes) / 10) * 10)
    width = max(760, 134 + 56 * len(seeds))
    step = (width - 130) / len(seeds)
    ink, muted, slower, faster = '#132d42', '#4b6272', '#275c9c', '#007969'
    title = '二号车离线 6 秒，OATH 的完工时间怎样变化？'
    svg = Element('svg', xmlns='http://www.w3.org/2000/svg', width=str(width), height='560',
                  viewBox=f'0 0 {width} 560', role='img')
    SubElement(svg, 'title').text = title
    SubElement(svg, 'desc').text = '每个路网种子下，中断减去全程在线的任务用时，单位为秒。'
    SubElement(svg, 'rect', width='100%', height='100%', fill='white')
    group = SubElement(svg, 'g', {'font-family': 'Noto Sans CJK SC, Microsoft YaHei, sans-serif'})

    def label(x, y, text, size=16, color=muted, weight=400, anchor='start'):
        SubElement(group, 'text', {'x': f'{x:.1f}', 'y': f'{y:.1f}', 'fill': color, 'font-size': str(size),
                                   'font-weight': str(weight), 'text-anchor': anchor}).text = text

    def level(value):
        return 135 + (high - value) * 309 / (high - low)

    label(38, 48, title, 26, ink, 700)
    label(39, 84, '中断组用时减去全程在线组用时，单位为秒。正值表示变慢，负值表示变快。', 17)
    for tick in range(low, high + 1, 10):
        y = level(tick)
        SubElement(group, 'path', d=f'M 88 {y:.1f} H {width - 40}',
                   stroke='#cddae1' if tick else ink)
        label(72, y + 6, f'{tick:+d}' if tick else '0', anchor='end')
    for index, (seed, delta) in enumerate(zip(seeds, changes, strict=True)):
        x = 88 + (index + .5) * step
        color = slower if delta > 0 else faster if delta < 0 else muted
        y, zero = level(delta), level(0)
        bar = SubElement(group, 'rect', x=f'{x - 15:.1f}', y=f'{min(y, zero):.1f}',
                         width='30', height=f'{abs(y - zero):.1f}', fill=color)
        SubElement(bar, 'title').text = f'种子 {seed}　{times[ONLINE, seed]:g} 秒 → {times[OUTAGE, seed]:g} 秒'
        label(x, y - 10 if delta >= 0 else y + 23, f'{delta:+g}' if delta else '0', 15, color, 700, 'middle')
        label(x, 497, str(seed), 16, ink, anchor='middle')
    label(width / 2, 536, '路网种子', 17, anchor='middle')
    indent(svg)
    return tostring(svg, encoding='unicode') + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, help='Directory containing batch.json and summary.csv')
    parser.add_argument('--svg', type=Path, help='Save the OATH comparison to a new SVG file')
    args = parser.parse_args()
    folder = args.folder
    plan = json.loads((folder / 'batch.json').read_text())
    with (folder / 'summary.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    results = list(summarize(plan, rows))
    if args.svg:
        chart = oath_chart(rows)
        with args.svg.open('x', encoding='utf-8') as stream:
            stream.write(chart)
    output = csv.DictWriter(sys.stdout, fieldnames=list(results[0]), lineterminator='\n')
    output.writeheader()
    output.writerows(results)


if __name__ == '__main__':
    main()
