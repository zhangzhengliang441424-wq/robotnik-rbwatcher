"""Independent OATH allocator. No ROS or simulator imports."""
import ast
from dataclasses import dataclass
from functools import lru_cache
from math import dist, inf, isfinite

import numpy as np
from scipy.spatial import Delaunay
from shapely.geometry import LineString, Point
from shapely.ops import unary_union

UPSTREAM_COMMIT = 'e92537df9adab63200cdb9e55116c73e2df90c23'


@lru_cache(maxsize=None)
def upstream_defs(path, *names):
    """Load pure definitions from upstream scripts that execute I/O on import."""
    tree = ast.parse(path.read_text(), filename=str(path))
    definitions = [node for node in tree.body
                   if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and node.name in names]
    assert {node.name for node in definitions} == set(names)
    import heapq
    import math
    env = {'np': np, 'Point': Point, 'heapq': heapq, 'math': math}
    exec(compile(ast.Module(definitions, []), path, 'exec'), env)
    return tuple(env[name] for name in names)


@dataclass(frozen=True)
class Task:
    id: str
    kind: int
    pickup: tuple
    delivery: tuple | None = None
    delivery_id: str = ""
    priority: str = "normal"


@dataclass(frozen=True)
class Robot:
    id: str
    xy: tuple
    capability: tuple
    capacity: int = 3
    speed: float = 1.0


class Roadmap:
    def __init__(self, source, lines, anchors, size=20, samples=1000, clearance=0.1):
        halton = upstream_defs(source / 'Adaptive_Halton.py', 'rejection_sampling',
                               'halton_sequence', 'point_to_lines_distance',
                               'density_probability')[0]
        points = [(p.x, p.y) for p in halton(samples, lines, size, .3, .4, .5, .2)]
        self.obstacles = [line.buffer(clearance, cap_style='square') for line in lines]
        self._build(source, points + list(anchors), unary_union(self.obstacles))

    def _build(self, source, points, blocked):
        self.revision = 0
        self.points = list(dict.fromkeys(points))
        self.blocked = blocked
        self.index = {point: index for index, point in enumerate(self.points)}
        self.graph = {index: [] for index in range(len(self.points))}
        self.edges = []
        examined = set()
        for triangle in Delaunay(self.points).simplices:
            for i, a in enumerate(triangle):
                b = triangle[(i + 1) % 3]
                pair = tuple(sorted((int(a), int(b))))
                if pair in examined:
                    continue
                examined.add(pair)
                if self.visible(self.points[a], self.points[b]):
                    length = dist(self.points[a], self.points[b])
                    self.graph[a].append((b, length))
                    self.graph[b].append((a, length))
                    self.edges.append(pair)
        if source is None:
            from portable_graph import shortest_paths
            self.shortest = shortest_paths
        else:
            self.shortest = upstream_defs(source / 'multi_source_dijkstra.py',
                                          'dijkstra_sparse_with_prev')[0]
        self.distances_from = lru_cache(maxsize=2048)(self._distances_from)
        self.connectors = lru_cache(maxsize=1024)(self._connectors)
        self.recovery_start = lru_cache(maxsize=1024)(self._recovery_start)
        self.distance = lru_cache(maxsize=8192)(self._distance)

    def _clear_caches(self):
        self.distances_from.cache_clear()
        self.connectors.cache_clear()
        self.recovery_start.cache_clear()
        self.distance.cache_clear()

    def add_task_anchor(self, xy):
        if not self.point_allowed(xy):
            return False
        if xy in self.index:
            return bool(self.graph[self.index[xy]])
        links = self.connectors(xy)
        if not links:
            return False
        new = len(self.points)
        self.index[xy] = new
        self.points.append(xy)
        self.graph[new] = list(links)
        for vertex, length in links:
            self.graph[vertex].append((new, length))
            self.edges.append((vertex, new))
        self.revision += 1
        self._clear_caches()
        return True

    def add_obstacle(self, polygon):
        if polygon.geom_type != 'Polygon' or polygon.is_empty or not polygon.is_valid:
            raise ValueError('Obstacle must be a valid polygon')
        self.obstacles.append(polygon)
        self._restrict(polygon)
        self.edges = [(a, b) for a, b in self.edges if self.visible(self.points[a], self.points[b])]
        self.graph = {index: [] for index in range(len(self.points))}
        for a, b in self.edges:
            length = dist(self.points[a], self.points[b])
            self.graph[a].append((b, length))
            self.graph[b].append((a, length))
        self.revision += 1
        self._clear_caches()

    def _restrict(self, polygon):
        self.blocked = self.blocked.union(polygon)

    def visible(self, first, second):
        return not LineString((first, second)).intersects(self.blocked)

    def point_allowed(self, xy):
        return not self.blocked.covers(Point(xy))

    def _distances_from(self, vertex):
        return self.shortest(self.graph, vertex)[0]

    def _connectors(self, xy):
        if not self.point_allowed(xy):
            return []
        if xy in self.index:
            return [(self.index[xy], 0)] if self.graph[self.index[xy]] else []
        nearest = sorted(self.index, key=lambda point: dist(xy, point))
        connected = []
        for point in nearest:
            vertex = self.index[point]
            if self.graph[vertex] and self.visible(xy, point):
                connected.append((vertex, dist(xy, point)))
                if len(connected) == 8:
                    break
        return connected

    def recovery_visible(self, first, second):
        """Default geometry has no separate raw free space to recover through."""
        return self.visible(first, second)

    def _recovery_start(self, xy, max_radius=0.8):
        """Find a connected vertex for a robot start, retaining the approach cost."""
        candidates = sorted((length, vertex) for vertex, edges in self.graph.items()
                            if edges and (length := dist(xy, self.points[vertex])) <= max_radius)
        for length, vertex in candidates:
            if self.recovery_visible(xy, self.points[vertex]):
                return vertex, length
        return None

    def robot_distance(self, first, second):
        if self.connectors(first):
            return self.distance(first, second)
        start = self.recovery_start(first)
        if start is None:
            return inf
        vertex, approach = start
        return min((approach + self.distances_from(vertex)[b] + cost
                    for b, cost in self.connectors(second)), default=inf)

    def center_anchor(self, center):
        if self.connectors(center):
            return center
        # The arithmetic centroid may be inside a wall. Represent it by its
        # nearest vertex with at least one navigable edge.
        return min((p for p in self.points if self.graph[self.index[p]]),
                   key=lambda p: dist(center, p))

    def _distance(self, first, second):
        if first == second:
            return 0.0 if self.connectors(first) else inf
        return min((cost_a + self.distances_from(a)[b] + cost_b
                    for a, cost_a in self.connectors(first)
                    for b, cost_b in self.connectors(second)), default=inf)


def solve_mapd(robot, tasks, distance, batch_size):
    """Select a bounded batch and solve an open pickup–delivery path."""
    tasks = [task for task in tasks
             if 1 <= task.kind <= len(robot.capability) and robot.capability[task.kind - 1] == 1
             and isfinite(distance(robot.xy, task.pickup))
             and isfinite(distance(task.pickup, task.delivery))]
    if not tasks:
        return [], inf
    if not isfinite(robot.speed) or robot.speed <= 0 or batch_size < 1:
        raise ValueError('Speed and batch size must be positive')
    count = len(tasks)
    start, end = 0, 2 * count + 1
    visits = list(range(1, end))
    picks = range(1, count + 1)
    xy = [robot.xy] + [task.pickup for task in tasks] + [task.delivery for task in tasks]
    arcs = {}
    for i in [start, *visits]:
        for j in [*visits, end]:
            if i != j and (i, j) != (start, end):
                leg = 0.0 if j == end else distance(xy[i], xy[j]) / robot.speed
                if isfinite(leg):
                    arcs[i, j] = leg
    # ROS inspection uses SciPy/HiGHS. Only the offline pickup-delivery model needs Gurobi.
    import gurobipy as gp
    with gp.Model('oath_mapd') as model:
        model.Params.OutputFlag = 0
        model.Params.Threads = 1
        model.Params.MIPGap = 0
        edge = model.addVars(list(arcs), vtype=gp.GRB.BINARY)
        chosen = model.addVars(picks, vtype=gp.GRB.BINARY)
        order = model.addVars(visits, lb=1, ub=len(visits))
        load = model.addVars(range(end + 1), lb=0, ub=robot.capacity,
                             vtype=gp.GRB.INTEGER)
        model.addConstr(load[start] == 0)
        model.addConstr(load[end] == 0)
        model.addConstr(edge.sum(start, '*') == 1)
        model.addConstr(edge.sum('*', end) == 1)
        model.addConstr(chosen.sum() >= 1)
        model.addConstr(chosen.sum() <= batch_size)
        for i in visits:
            pair = i if i <= count else i - count
            model.addConstr(edge.sum('*', i) == chosen[pair])
            model.addConstr(edge.sum(i, '*') == chosen[pair])
        for i in picks:
            model.addConstr(order[i] + 1 <= order[i + count] + end * (1 - chosen[i]))
        for i, j in arcs:
            if i != start and j != end:
                model.addConstr(order[i] + 1 <= order[j] + end * (1 - edge[i, j]))
            increment = 0 if j == end else (1 if j <= count else -1)
            model.addGenConstrIndicator(edge[i, j], True, load[j] - load[i] == increment)
        model.ModelSense = gp.GRB.MINIMIZE
        model.setObjectiveN(-chosen.sum(), 0, priority=2, abstol=0, reltol=0)
        cost = gp.quicksum(length * edge[arc] for arc, length in arcs.items())
        model.setObjectiveN(cost, 1, priority=1)
        model.optimize()
        if model.Status != gp.GRB.OPTIMAL:
            raise RuntimeError(f'Gurobi MAPD status {model.Status}, robot={robot.id}')
        successors = {i: j for i, j in arcs if edge[i, j].X > 0.5}
        route = []
        node = successors[start]
        while node != end:
            pickup = node <= count
            task = tasks[node - 1 if pickup else node - count - 1]
            route.append(('pickup' if pickup else 'delivery', task.id))
            node = successors[node]
        return route, cost.getValue()


def validate_mapd(robot, tasks, route, distance):
    """Validate solver output independently of its model and variable values."""
    held, done = set(), set()
    length = 0.0
    position = robot.xy
    peak = 0
    for action, label in route:
        task = tasks[label]
        if action == 'pickup':
            assert robot.capability[task.kind - 1] == 1 and label not in (held | done)
            held.add(label)
            target = task.pickup
        else:
            assert action == 'delivery' and label in held
            held.remove(label)
            done.add(label)
            target = task.delivery
        peak = max(peak, len(held))
        assert peak <= robot.capacity
        length += distance(position, target)
        position = target
    assert not held and done and isfinite(length)
    return done, length, peak, position
