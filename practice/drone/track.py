"""Export real Gazebo samples, with PX4 estimates alongside for algorithm evaluation."""
import csv
import json
from math import ceil, floor, isfinite
from typing import NamedTuple
from xml.sax.saxutils import escape

INK, LIGHT, GRID = '#173247', '#526c80', '#dbe5ec'
COLORS = ('#087971', '#385bbb', '#9e417c', '#ad510c')


class Sample(NamedTuple):
    sim_s: float
    elapsed_s: float
    phase: str
    x_m: float
    y_m: float
    z_m: float
    truth_x_m: float
    truth_y_m: float
    truth_z_m: float
    battery_pct: int
    armed: int


def samples(source, audit):
    """Keep phase changes and at most one other sample per 0.1 s. No interpolation."""
    if audit['profile'] != 'gazebo':
        raise ValueError('只有 Gazebo 原始会话同时包含仿真时钟、位置真值和图像')
    flights = {f['token']: json.loads((source / f['evidence']).read_text()) for f in audit['flights']}
    tracks = {token: [] for token in flights}
    with (source / 'flight/telemetry.jsonl').open() as stream:
        for line in stream:
            state = json.loads(line)
            token = state['token'] or (state.get('result') or {}).get('token')
            if token not in flights:
                continue
            track, proof = tracks[token], flights[token]
            phase, stamp = state['phase'], state['sim_s']
            if track and track[-1].phase == 'idle':
                continue
            elapsed = round(stamp - proof['start_sim_s'], 6)
            if (not 0 <= elapsed <= proof['duration_s'] + 1e-5 or
                    (track and stamp < track[-1].sim_s)):
                raise ValueError('遥测中的仿真时间与回执不符')
            if track and phase == track[-1].phase and stamp - track[-1].sim_s < .1:
                continue
            if not state.get('truth_xyz') or not state.get('xy'):
                continue
            xyz = [*state['xy'], state['z'], *state['truth_xyz']]
            if len(xyz) != 6 or not all(map(isfinite, xyz)):
                raise ValueError('位置数据无效')
            track.append(Sample(stamp, elapsed, phase, *(round(x, 5) for x in xyz),
                                state['battery_pct'], int(state['armed'])))
    output = []
    for token, proof in flights.items():
        track = tracks[token]
        if (not track or track[0].elapsed_s > .5 or track[-1].phase != 'idle' or track[-1].armed
                or abs(track[-1].elapsed_s - proof['duration_s']) > .001
                or any(b.sim_s - a.sim_s > .5 for a, b in zip(track, track[1:]))):
            raise ValueError('轨迹不完整或存在超过 0.5 仿真秒的空档，可去掉 --track 仅保存回执')
        output.append((proof, track))
    return output


def chart(tracks):
    """A shared-scale plan view and one altitude profile per sortie, without a plot dependency."""
    height = 140 + 184 * max(2, len(tracks))
    art = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1024 {height}" width="1024" height="{height}">',
           '<title>PX4 X500 · 变电站飞行轨迹与拍照时刻</title>',
           '<rect width="100%" height="100%" fill="#f7fafc"/>',
           '<g font-family="Noto Sans CJK SC,Microsoft YaHei,sans-serif">']

    def text(x, y, content, size=14, color=LIGHT, anchor='start', weight=400):
        art.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" font-weight="{weight}" '
                   f'fill="{color}" text-anchor="{anchor}">{escape(str(content))}</text>')

    def line(x1, y1, x2, y2, color=GRID):
        art.append(f'<path d="M{x1:.1f} {y1:.1f}L{x2:.1f} {y2:.1f}" stroke="{color}" fill="none"/>')

    def dot(x, y, color, radius=6):
        art.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{radius}" fill="{color}" stroke="white" stroke-width="2"/>')

    def path(points, color):
        coords = ' '.join(f'{x:.1f},{y:.1f}' for x, y in points)
        art.append(f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-linejoin="round" '
                   'stroke-width="3" stroke-linecap="round"/>')

    text(32, 41, '变电站巡检   /   PX4 X500', 24, INK, weight=700)
    text(992, 40, 'Gazebo 真值    ·    robot_map    ·    仿真时间', anchor='end')
    line(32, 63, 992, 63)
    text(32, 95, '俯视轨迹', 17, INK, weight=700)
    text(434, 95, 'X 向东   /   Y 向北    (m)', anchor='end')
    text(492, 95, '高度随时间变化', 17, INK, weight=700)
    text(992, 95, '橙线标出下视相机取图时刻', anchor='end')
    home = tracks[0][0]['home_xy']
    points = [home, *((r.truth_x_m, r.truth_y_m) for _, rows in tracks for r in rows)]
    xs, ys = zip(*points)
    span = max(max(xs) - min(xs), max(ys) - min(ys))
    step = max(1, ceil(span / 7))
    width = ceil(span / step) + 2
    scale = 332 / (width * step)
    x0 = floor((min(xs) + max(xs)) / (2 * step) - width / 2) * step
    y0 = floor((min(ys) + max(ys)) / (2 * step) - width / 2) * step

    def xy(x, y):
        return 78 + (x - x0) * scale, 456 - (y - y0) * scale

    for i in range(width + 1):
        x, y = xy(x0 + i * step, y0 + i * step)
        line(x, 124, x, 456)
        line(78, y, 410, y)
        text(x, 479, x0 + i * step, anchor='middle')
        text(64, y + 5, y0 + i * step, anchor='end')
    peak = ceil(max(r.truth_z_m for _, rows in tracks for r in rows))
    for index, (proof, rows) in enumerate(tracks):
        color = COLORS[index % len(COLORS)]
        obs = proof['observation']
        shot = obs['frame_sim_s'] - proof['start_sim_s']
        duration = proof['duration_s']
        path((xy(r.truth_x_m, r.truth_y_m) for r in rows), color)
        tx, ty = xy(*obs['truth_xyz'][:2])
        dot(tx, ty, color)
        if len(tracks) <= 2 and len(proof['site']) <= 8:
            text(tx, ty + 24, proof['site'], 14, color, 'middle', 700)
        y = 140 + index * 184
        dot(500, y - 5, color)
        name = proof['site']
        text(515, y, f'{index + 1:02d}   {name[:13]}', 16, color, weight=700)
        text(992, y, f'拍照 {shot:.2f} s  ·  往返 {duration:.2f} s', 15, INK, 'end')
        for z in (0, peak):
            h = y + 118 - 91 * z / peak
            line(546, h, 992, h)
            text(535, h + 5, f'{z} m', anchor='end')
        for n in range(5):
            x = 546 + 446 * n / 4
            text(x, y + 143, f'{duration * n / 4:.1f} s', 13, anchor='end' if n == 4 else 'middle')
        sx = 546 + 446 * shot / duration
        path(((546 + 446 * r.elapsed_s / duration, y + 118 - 91 * r.truth_z_m / peak) for r in rows), color)
        line(sx, y + 17, sx, y + 118, '#d76d1e')
        nearest = min(rows, key=lambda r: abs(r.elapsed_s - shot))
        dot(sx, y + 118 - 91 * nearest.truth_z_m / peak, '#d76d1e', 5)
    hx, hy = xy(*home)
    dot(hx, hy, INK, 8)
    text(hx + 12, hy - 10, '起降点', 14, INK, weight=700)
    return '\n'.join([*art, '</g></svg>', ''])


def export(target, tracks):
    with (target / 'track.csv').open('x', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(('flight', 'site', 'token', *Sample._fields))
        for index, (proof, rows) in enumerate(tracks, 1):
            for row in rows:
                writer.writerow((index, proof['site'], proof['token'], *row))
    with (target / 'track.svg').open('x') as stream:
        stream.write(chart(tracks))
