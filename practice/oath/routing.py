"""Ground graph and closed aerial sorties expose distinct costs to a common auction."""
from math import dist, inf, isfinite

import numpy as np
from decision_budget import remaining
from scipy.optimize import Bounds, LinearConstraint, milp
from sklearn.cluster import AgglomerativeClustering

PRIORITY = {'low': 1, 'normal': 2, 'high': 4}


def compatible(robot, task):
    return 1 <= task.kind <= len(robot.capability) and robot.capability[task.kind - 1] == 1


def inspection_route(robot, tasks, distance, cap, *, start_distance=None):
    """Select an open sequence of compatible visits using HiGHS MILP."""
    start_distance = distance if start_distance is None else start_distance
    tasks = [task for task in tasks if compatible(robot, task)
             and isfinite(start_distance(robot.xy, task.pickup))]
    n = len(tasks)
    if not n:
        return [], 0.0
    if not isfinite(robot.speed) or robot.speed <= 0 or cap < 1:
        raise ValueError('Speed and batch size must be positive')
    locations = [robot.xy, *(task.pickup for task in tasks)]
    end = n + 1
    def travel_time(i, j):
        if j == end:
            return 0.0
        metric = distance if i else start_distance
        return metric(locations[i], locations[j]) / robot.speed

    arcs = [(i, j, travel_time(i, j))
            for i in range(n + 1) for j in range(1, n + 2)
            if i != j and (i, j) != (0, end)]
    arcs = [arc for arc in arcs if isfinite(arc[2])]
    chosen = len(arcs)
    order = chosen + n
    size = order + n
    rows, lower, upper = [], [], []

    def add(coefficients, lo, hi):
        row = np.zeros(size)
        for idx, value in coefficients.items():
            row[idx] = value
        rows.append(row)
        lower.append(lo)
        upper.append(hi)

    add({a: 1 for a, (i, _, _) in enumerate(arcs) if i == 0}, 1, 1)
    add({a: 1 for a, (_, j, _) in enumerate(arcs) if j == end}, 1, 1)
    add({i: 1 for i in range(chosen, order)}, 1, cap)
    for i in range(1, n + 1):
        add({a: 1 for a, (start, _, _) in enumerate(arcs) if start == i}
            | {chosen + i - 1: -1}, 0, 0)
        add({a: 1 for a, (_, stop, _) in enumerate(arcs) if stop == i}
            | {chosen + i - 1: -1}, 0, 0)
    for a, (i, j, _) in enumerate(arcs):
        if i and j != end:
            add({a: n, order + i - 1: 1, order + j - 1: -1}, -inf, n - 1)
    bounds = Bounds([0] * order + [1] * n, [1] * order + [n] * n)
    integrality = [1] * order + [0] * n
    # One high-priority visit has precedence over any number of lower priorities.
    weights = [(n + 1) ** list(PRIORITY).index(task.priority) for task in tasks]
    benefit = np.array([0] * chosen + weights + [0] * n)

    def optimize(objective):
        answer = milp(objective, integrality=integrality,
                      bounds=bounds, constraints=LinearConstraint(rows, lower, upper),
                      options={'mip_rel_gap': 0.0, 'time_limit': remaining(10.)})
        if answer.status == 1:
            raise TimeoutError(f'Inspection MILP timed out: {answer.message}')
        if not answer.success:
            raise RuntimeError(f'Inspection MILP: {answer.message}')
        return answer

    first = optimize(-benefit)
    best = round(-first.fun)
    add({i: benefit[i] for i in range(chosen, order)}, best, best)
    costs = np.array([arc[2] for arc in arcs] + [0] * (2 * n))
    route = optimize(costs)
    next_node = {i: j for a, (i, j, _) in enumerate(arcs) if route.x[a] > .5}
    labels = []
    current = next_node[0]
    while current != end:
        labels.append(tasks[current - 1].id)
        current = next_node[current]
    return labels, float(route.fun)


class GroundRouting:
    name = 'ground'
    attempt_limit = 3

    def __init__(self, graph):
        self.graph = graph

    def start(self, xy):
        direct = bool(self.graph.connectors(xy))
        return direct, None if direct else self.graph.recovery_start(xy)

    def reachable(self, robot, task):
        return isfinite(self.graph.robot_distance(robot.xy, task.pickup))

    def anchor(self, task):
        self.graph.add_task_anchor(task.pickup)

    def cost(self, robot, xy, euclidean=False):
        distance = dist(robot.xy, xy) if euclidean else self.graph.robot_distance(robot.xy, xy)
        return distance, distance / robot.speed

    def limit(self, batch_size):
        return batch_size

    def leg_time(self, robot, first, second):
        return self.graph.distance(first.pickup, second.pickup) / robot.speed

    def route(self, robot, tasks, cap):
        return inspection_route(robot, tasks, self.graph.distance, cap,
                                start_distance=self.graph.robot_distance)

    def groups(self, tasks, fleet_size, available, scarcity):
        # Partition before clustering so infinity never reaches sklearn.
        remaining = tasks[:]
        groups = []
        count = max(4, fleet_size + 1)
        while remaining:
            root = remaining[0]
            component = [task for task in remaining if (not scarcity or task.kind == root.kind)
                         and isfinite(self.graph.distance(root.pickup, task.pickup))]
            if not component:
                raise RuntimeError('Reachable task has no roadmap connection')
            included = {task.id for task in component}
            remaining = [task for task in remaining if task.id not in included]
            matrix = np.asarray([[self.graph.distance(a.pickup, b.pickup) for b in component]
                                 for a in component])
            k = min(len(component), max(available, round(count * len(component) / len(tasks))))
            labels = (AgglomerativeClustering(n_clusters=k, metric='precomputed', linkage='average')
                      .fit_predict(matrix) if len(component) > 1 else [0])
            groups.extend([[task for task, t in zip(component, labels) if t == index]
                           for index in range(k)])
        return groups


class SortieRouting:
    """One named view per lease. No snapping to ground vertices or ground heatmap."""
    name = 'air'
    attempt_limit = 1  # No automatic relaunch after an aerial failure.

    def __init__(self, plan):
        self.plan = plan

    def start(self, xy):
        return True, None  # The flight controller checks physical readiness independently.

    def reachable(self, robot, task):
        view = self.plan.sites.get(getattr(task, 'site', ''))
        return view is not None and view.xy == task.pickup

    def anchor(self, task):
        pass  # The surveyed catalog is immutable.

    def cost(self, robot, xy, euclidean=False):
        length = 2 * (self.plan.height + dist(self.plan.home, xy))
        return length, self.plan.estimate(xy)

    def limit(self, batch_size):
        return 1

    def leg_time(self, robot, first, second):
        return inf

    def route(self, robot, tasks, cap):
        if len(tasks) != 1:
            raise ValueError('One observation per sortie')
        return [tasks[0].id], self.plan.estimate(tasks[0].pickup)

    def groups(self, tasks, fleet_size, available, scarcity):
        return [[task] for task in tasks]
