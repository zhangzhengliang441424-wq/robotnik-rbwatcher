"""Build and validate the Halton graph on a captured ROS OccupancyGrid."""
import argparse
import csv
import json
from math import dist
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.ndimage import distance_transform_edt, label
from shapely.affinity import affine_transform
from shapely.geometry import LineString, Point, box
from shapely.ops import unary_union
from shapely.prepared import prep

from core import Roadmap, upstream_defs


class StationRoadmap(Roadmap):
    def __init__(self, source, occupancy, resolution, origin, anchors, radius, samples, *, seed=42):
        x, y, yaw = origin
        rotation = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
        offset = np.array([x, y])
        anchors_grid = (np.asarray(anchors) - offset) @ rotation / resolution
        cols, rows = np.floor(anchors_grid).astype(int).T
        free = occupancy == 0
        self.free_cells = free
        self.grid_origin = offset
        self.grid_rotation = rotation
        self.resolution = resolution
        clear = distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1] * resolution
        # Cell centers include a half-diagonal correction for the whole traversed cell.
        safe = clear >= radius + np.sqrt(2) * resolution
        components, _ = label(safe)
        if (np.any(cols < 0) or np.any(rows < 0) or np.any(cols >= safe.shape[1])
                or np.any(rows >= safe.shape[0])):
            raise ValueError('A target lies outside the occupancy grid')
        labels = components[rows, cols]
        if labels[0] == 0 or np.any(labels != labels[0]):
            raise ValueError('Targets lack a common clearance-safe component')
        allowed = components == labels[0]
        run_boxes = []
        for row, line in enumerate(allowed):
            transitions = np.flatnonzero(np.diff(np.r_[False, line, False]))
            run_boxes.extend(box(left, row, right, row + 1)
                             for left, right in zip(transitions[::2], transitions[1::2]))
        area = unary_union(run_boxes).buffer(-1e-6)
        transform = [*(rotation * resolution).ravel(), *offset]
        self.radius = radius
        self.obstacles = []
        self.allowed = prep(affine_transform(area, transform))
        if source is None:
            from portable_graph import sample_cells
            samples_grid = sample_cells(allowed, area.bounds, samples, seed)
        else:
            seq, probability = upstream_defs(source / 'Adaptive_Halton.py', 'halton_sequence',
                                             'density_probability')
            xmin, ymin, xmax, ymax = area.bounds
            cap = samples * 15
            points_grid = np.column_stack((xmin + seq(cap, 2) * (xmax - xmin),
                                          ymin + seq(cap, 3) * (ymax - ymin)))
            cells = np.floor(points_grid).astype(int)
            rng = np.random.RandomState(seed)
            samples_grid = []
            for point, (col, row) in zip(points_grid, cells):
                if allowed[row, col] and rng.rand() < probability(
                        clear[row, col], radius, radius + .2, .5, .2):
                    samples_grid.append(point)
                    if len(samples_grid) == samples:
                        break
        if len(samples_grid) != samples:
            raise ValueError('Insufficient collision-free sample points')
        points = np.asarray(samples_grid) * resolution @ rotation.T + offset
        self._build(source, [tuple(p) for p in points] + anchors, None)

    def _restrict(self, polygon):
        self.allowed = prep(self.allowed.context.difference(polygon.buffer(self.radius)))

    def point_allowed(self, xy):
        return self.allowed.covers(Point(xy))

    def visible(self, first, second):
        return self.allowed.covers(LineString((first, second)))

    def recovery_visible(self, first, second):
        """Permit clearance-margin recovery through known free cells only."""
        line = LineString((first, second))
        if any(line.intersects(obstacle) for obstacle in self.obstacles):
            return False
        grid_line = LineString((np.asarray((first, second)) - self.grid_origin)
                               @ self.grid_rotation / self.resolution)
        left, bottom, right, top = map(int, np.floor(grid_line.bounds))
        height, width = self.free_cells.shape
        if left < 0 or bottom < 0 or right >= width or top >= height:
            return False
        # This window is bounded by the recovery radius. Union free runs so
        # the exact segment cannot skip a thin occupied or unknown cell.
        runs = []
        for row in range(bottom, top + 1):
            cells = self.free_cells[row, left:right + 1]
            edges = np.flatnonzero(np.diff(np.r_[False, cells, False])) + left
            runs.extend(box(a, row, b, row + 1) for a, b in zip(edges[::2], edges[1::2]))
        return unary_union(runs).covers(grid_line)


def main():
    from run import write_csv

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    parser.add_argument('tasks', type=Path)
    parser.add_argument('upstream', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--radius', type=float, default=.40)
    parser.add_argument('--samples', type=int, default=2400)
    args = parser.parse_args()
    if args.radius <= 0 or args.samples < 3:
        parser.error('radius must be positive and samples must be at least 3')
    source = args.upstream / 'lmco/ltl_automaton_planner/ltl_automaton_planner'
    with args.tasks.open() as stream:
        tasks = {row['task']: (float(row['x']), float(row['y'])) for row in csv.DictReader(stream)}
    started = perf_counter()
    with np.load(args.snapshot) as snapshot:
        graph = StationRoadmap(source, snapshot['occupancy'], float(snapshot['resolution']),
                               snapshot['origin'], list(tasks.values()), args.radius, args.samples)
    obstacle_s = perf_counter() - started
    matrix = np.asarray([[graph.distance(a, b) for b in tasks.values()] for a in tasks.values()])
    direct = np.asarray([[dist(a, b) for b in tasks.values()] for a in tasks.values()])
    if not np.isfinite(matrix).all() or np.any(matrix < direct - 1e-7):
        raise RuntimeError('Invalid station Halton distance matrix')
    assert all(graph.visible(graph.points[a], graph.points[b]) for a, b in graph.edges)
    # Exercise off-vertex attachments as used for a robot or cluster centroid.
    first = next(iter(tasks.values()))
    near = next((float(first[0] + dx), float(first[1] + dy))
                for dx, dy in ((.01, 0), (-.01, 0), (0, .01), (0, -.01))
                if graph.point_allowed((first[0] + dx, first[1] + dy)))
    assert near not in graph.index and np.isfinite(graph.distance(near, first))
    args.out.mkdir(parents=True, exist_ok=True)
    write_csv(args.out / 'station-halton-distance.csv', ['source', *tasks], [
        [label, *row] for label, row in zip(tasks, matrix)])
    write_csv(args.out / 'station-halton-points.csv', ['node', 'x', 'y'],
              [(i, *p) for i, p in enumerate(graph.points)])
    write_csv(args.out / 'station-halton-edges.csv', ['from_node', 'to_node', 'length_m'],
              [(a, b, dist(graph.points[a], graph.points[b])) for a, b in graph.edges])
    result = dict(vertices=len(graph.points), safe_edges=len(graph.edges), targets=len(tasks),
                  radius_m=args.radius, graph_wall_s=obstacle_s,
                  max_distance_minus_euclidean_m=float(np.max(matrix - direct)))
    (args.out / 'station-halton-result.json').write_text(json.dumps(result, indent=2) + '\n')
    print(result)


if __name__ == '__main__':
    main()
