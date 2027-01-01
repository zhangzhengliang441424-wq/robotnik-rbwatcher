"""Export an offline map of simulation samples. No runtime plugins, ROS or device access."""
import csv
import json
from hashlib import sha256
from math import ceil, floor, isfinite
from pathlib import Path

import numpy as np
from air.plan import AIRCRAFT
from check_live import audit
from prepare_station import CACHE
from records import artifact
from reporting import METHODS, SCENARIOS, VEHICLES


def background(folder, digest, bounds):
    """Only plot the same robot_map grid used by this run. Encode occupied cells by row."""
    grid = folder / 'occupancy.npz'
    if not grid.exists():
        grid = CACHE / grid.name  # Original format only logged the map's checksum.
    if not grid.is_file() or sha256(grid.read_bytes()).hexdigest() != digest:
        return None
    with np.load(grid, allow_pickle=False) as saved:
        ox, oy, angle = map(float, saved['origin'])
        resolution = float(saved['resolution'])
        if angle or resolution <= 0 or str(saved['frame']) != 'robot_map':
            return None
        cells = saved['occupancy']
    left, bottom, right, top = bounds
    x0, y0 = max(0, floor((left - ox) / resolution)), max(0, floor((bottom - oy) / resolution))
    x1, y1 = max(0, ceil((right - ox) / resolution)), max(0, ceil((top - oy) / resolution))
    spans = []
    for j, row in enumerate(cells[y0:y1, x0:x1]):
        edges = np.flatnonzero(np.diff(np.r_[False, row >= 50, False]))
        spans.extend([j, int(a), int(b - a)] for a, b in edges.reshape(-1, 2))
    return [ox + x0 * resolution, oy + y0 * resolution, resolution, spans]


def read_tracks(folder, state, start, end):
    tracks = {key: {} for key, r in state['robots'].items() if key != AIRCRAFT and r.get('mobility') != 'air'}
    trajectory = folder / 'trajectory.csv'
    if not trajectory.is_file():
        raise ValueError('缺少 trajectory.csv，请使用原始实验目录。便携归档可用 lab trace 做文字回放')
    with trajectory.open() as stream:
        for row in csv.DictReader(stream):
            t = round((float(row['sim_s']) - start) * 1000)
            if t <= end:
                tracks[row['robot']][t] = [round(float(row[k]), 3) for k in ('x', 'y')]
    if state.get('flight', {}).get('profile') == 'gazebo':
        tracks[AIRCRAFT] = {}
        with (folder / 'flight/telemetry.jsonl').open() as stream:
            for line in stream:
                row = json.loads(line)
                xyz = row.get('truth_xyz')
                if xyz is not None and row.get('profile') == 'gazebo':
                    t = round((row['sim_s'] - start) * 1000)
                    if t <= end:
                        tracks[AIRCRAFT][t] = [*(round(x, 3) for x in xyz), row['phase']]
    samples = {}
    for name, series in tracks.items():
        if not series or max(series) < 0:
            raise ValueError(f'{name} 缺少实验过程的坐标')
        # Keep the last known point at start. Do not turn preflight or postflight motion into a route.
        first = max((t for t in series if t <= 0), default=0)
        samples[name] = [[t, *series[t]] for t in sorted(series) if t >= first]
    return samples


def assemble(folder):
    state = json.loads((folder / 'status.json').read_text())
    config = json.loads((folder / 'run.json').read_text())
    if state.get('source') not in ('model', 'ros', 'replay') or state.get('flight', {}).get('profile') == 'field':
        raise ValueError('地图导出仅支持仿真记录')
    audit(folder, write=False)
    metrics = state['metrics']
    start = metrics.get('start_s')
    if start is None or not isfinite(start) or metrics.get('finish_s') is None:
        raise ValueError('需要已完成的实验和明确的起止时间')
    end = round(metrics['sim_seconds'] * 1000)
    tracks = read_tracks(folder, state, start, end)
    events = []
    with (folder / 'events.jsonl').open() as stream:
        for line in stream:
            event = json.loads(line)
            kind = event['event']
            t = max(0, round((event['sim_s'] - start) * 1000))
            name, task = event.get('robot'), event.get('task')
            if kind in ('executing', 'interrupted', 'succeeded', 'failed', 'offline', 'online', 'added'):
                events.append([t, kind, name, task])
            elif kind == 'priority':
                level = {'normal': '普通', 'high': '高', 'low': '低'}[event['priority']]
                events.append([t, 'priority', None, f'{task} → {level}'])
            elif kind == 'map_updated':
                events.append([t, 'map', None, str(event['revision'])])
            if kind == 'succeeded' and name == AIRCRAFT and AIRCRAFT in tracks:
                proof = json.loads(artifact(folder, event['evidence']).read_text())
                stamp = proof['observation']['frame_sim_s']
                events.append([round((stamp - start) * 1000), 'frame', name, task])
    events.sort(key=lambda e: e[0])
    tasks = {k: v['pickup'] for k, v in state['tasks'].items()}
    for _, kind, name, label in events:
        if (kind == 'succeeded' and label in state.get('alternatives', {})
                and state['robots'][name]['mobility'] == 'air'):
            tasks[label] = state['alternatives'][label]['pickup']
    points = list(tasks.values()) + [p[1:3] for series in tracks.values() for p in series]
    x, y = zip(*points)
    if not all(isfinite(v) for v in (*x, *y)) or end <= 0:
        raise ValueError('需要有效的实验时长与地图坐标')
    bounds = [floor(min(x) - 1.4), floor(min(y) - 1.), ceil(max(x) + 1.4), ceil(max(y) + 1.)]
    scenario = config.get('scenario') or '自定义巡检'
    alloc_name = (state.get('allocator') or {}).get('name')
    est_name = (state.get('estimator') or {}).get('name')
    method = METHODS.get(state['mode'], alloc_name or '独立分配器')
    if est_name:
        method = f'{method} [{est_name}]'
    return dict(title=SCENARIOS.get(scenario, scenario), method=method,
                seed=state['seed'], source=state['source'], names={k: VEHICLES.get(k, k) for k in state['robots']},
                end=end, tracks=tracks, events=events, tasks=tasks, bounds=bounds,
                map=background(folder, config['hashes'].get('map'), bounds))


def export_map(folder, destination):
    if destination.suffix.lower() != '.html':
        raise ValueError('指定一个新的 .html 文件')
    data = json.dumps(assemble(folder.resolve()), ensure_ascii=False, separators=(',', ':'), allow_nan=False)
    # The JSON data element must never end early, even for custom task and scene names.
    data = data.replace('<', r'\u003c').replace('>', r'\u003e').replace('&', r'\u0026')
    page = Path(__file__).with_name('trace_map.html').read_text().replace('__TRACE_JSON__', data)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open('x') as stream:
        stream.write(page)
    return destination
