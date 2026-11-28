"""OATH allocation and asynchronous task ownership for inspection visits."""
from dataclasses import asdict, replace
from math import inf, isfinite
from time import perf_counter
from uuid import uuid4

import numpy as np
from scipy.optimize import Bounds, LinearConstraint, milp
from sklearn.cluster import AgglomerativeClustering

from core import upstream_defs

PRIORITY = {'low': 1, 'normal': 2, 'high': 4}
BASELINE_MODES = ('euclid_nearest', 'dijkstra_nearest', 'oath')
CLUSTER_MODES = ('oath', 'oath_scarcity')
ALLOCATION_MODES = (*BASELINE_MODES, 'oath_scarcity')
SCARCITY_BID_FACTOR = 4.0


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
                      options={'mip_rel_gap': 0.0, 'time_limit': 10})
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


class InspectionFleet:
    """Single-owner event processor. A lease stays held until terminal execution feedback."""
    def __init__(self, graph, robots, tasks, upstream_node, batch_size=1, mode='oath'):
        self.graph = graph
        self.robots = {robot.id: robot for robot in robots}
        self.tasks = {}
        self.status = {}
        self.queues = {name: [] for name in self.robots}
        self.active = {}
        self.online = dict.fromkeys(self.robots, True)
        self.attempts = {}
        self.failed_robots = {}
        self.batch_size = batch_size
        if mode not in ALLOCATION_MODES:
            raise ValueError('Unknown allocation mode')
        self.mode = mode
        self.auction, = upstream_defs(upstream_node, 'CWA')
        self.paused = True
        self.round = 0
        self.latest = {}
        self.events = []
        for task in tasks:
            self.add_task(task)

    def add_task(self, task):
        if not task.id or task.id in self.tasks or task.priority not in PRIORITY:
            raise ValueError('Task ID must be unique and priority must be valid')
        if task.delivery is not None or not all(isfinite(x) for x in task.pickup):
            raise ValueError('Expected a pure inspection task and finite coordinates')
        exists = any(compatible(robot, task) for robot in self.robots.values())
        self.tasks[task.id] = task
        self.status[task.id] = 'pending' if exists else 'impossible'
        self.attempts[task.id] = 0
        self.failed_robots[task.id] = set()
        self.events.append(dict(event='added', task=task.id, status=self.status[task.id]))

    def set_priority(self, label, priority):
        if self.status.get(label) not in ('pending', 'blocked') or priority not in PRIORITY:
            raise ValueError('Expected a valid priority and a pending task')
        self.tasks[label] = replace(self.tasks[label], priority=priority)
        self.events.append(dict(event='priority', task=label, priority=priority))

    def set_online(self, name, online):
        self.online[name] = online
        if not online:
            self.release_queue(name)
        self.events.append(dict(event='online' if online else 'offline', robot=name))

    def release_queue(self, name):
        for label in self.queues[name]:
            self.status[label] = 'pending'
        self.queues[name].clear()

    def geometry_changed(self):
        for name in self.robots:
            self.release_queue(name)
        self.events.append(dict(event='map_updated', revision=self.graph.revision))

    def reachable(self, robot, task):
        return compatible(robot, task) and isfinite(self.graph.robot_distance(robot.xy, task.pickup))

    def eligible(self, robot, task):
        if not self.reachable(robot, task):
            return False
        failures = self.failed_robots[task.id]
        return robot.id not in failures or not any(
            self.online[name] and name not in failures and self.reachable(other, task)
            for name, other in self.robots.items())

    def allocate(self, available=None):
        if self.paused:
            return
        robots = [robot for name, robot in self.robots.items() if self.online[name]]
        free = [robot for robot in robots if robot.id not in self.active and not self.queues[robot.id]
                and (available is None or robot.id in available)]
        if not free:
            return
        started = perf_counter()
        reachable = []
        for label, status in self.status.items():
            if status not in ('pending', 'blocked'):
                continue
            task = self.tasks[label]
            feasible = any(self.eligible(robot, task) for robot in robots)
            self.status[label] = 'pending' if feasible else 'blocked'
            if feasible:
                self.graph.add_task_anchor(task.pickup)
                reachable.append(task)
        free = [robot for robot in free if self.graph.connectors(robot.xy)
                or self.graph.recovery_start(robot.xy) is not None]
        reachable = [task for task in reachable if any(self.eligible(robot, task) for robot in free)]
        if not reachable:
            return
        if self.mode in CLUSTER_MODES:
            groups, bids, winners = self.cluster_and_bid(reachable, free)
        else:
            groups, bids, winners = self.nearest(reachable, free)
        batches = []
        for robot, index in winners:
            selected = [task for task in groups[index] if self.eligible(robot, task)]
            route, travel_time = inspection_route(
                robot, selected, self.graph.distance,
                self.batch_size if self.mode in CLUSTER_MODES else 1,
                start_distance=self.graph.robot_distance)
            if route and not self.graph.connectors(robot.xy):
                vertex, approach = self.graph.recovery_start(robot.xy)
                self.events.append(dict(event='graph_snap', robot=robot.id, xy=robot.xy,
                                        vertex=self.graph.points[vertex], snap_distance_m=approach,
                                        round=self.round + 1))
            if not route:
                continue
            self.queues[robot.id].extend(route)
            for label in route:
                assert self.status[label] == 'pending'
                self.status[label] = 'assigned'
            batches.append(dict(robot=robot.id, tasks=route, estimated_seconds=travel_time))
        if not batches:
            return
        self.round += 1
        elapsed = perf_counter() - started
        self.latest = dict(round=self.round, bids=bids, batches=batches, duration_s=elapsed)
        self.events.append(dict(event='allocation', **self.latest))

    def nearest(self, reachable, free):
        pairs = [(-PRIORITY[task.priority],
                   (np.linalg.norm(np.subtract(robot.xy, task.pickup))
                    if self.mode == 'euclid_nearest' else self.graph.robot_distance(robot.xy, task.pickup))
                   / robot.speed, index, robot.id)
                 for index, task in enumerate(reachable) for robot in free if self.eligible(robot, task)]
        assigned_tasks, assigned_robots = set(), set()
        winners = []
        for _, _, index, name in sorted(pairs):
            if index not in assigned_tasks and name not in assigned_robots:
                winners.append((self.robots[name], index))
                assigned_robots.add(name)
                assigned_tasks.add(index)
        return [[task] for task in reachable], [], winners

    def pending_skill_supply(self):
        online = [robot for name, robot in self.robots.items() if self.online[name]]
        return {label: {robot.id for robot in online if self.eligible(robot, task)}
                for label, task in self.tasks.items() if self.status[label] == 'pending'}

    def cluster_and_bid(self, tasks, free):
        # Cluster each connected component separately. Infinity never reaches sklearn.
        scarcity = self.mode == 'oath_scarcity'
        supply = self.pending_skill_supply() if scarcity else {}
        protected = {robot.id: {self.tasks[label].kind for label, suppliers in supply.items()
                                if suppliers == {robot.id}} for robot in free}
        remaining = tasks[:]
        groups = []
        count = max(4, len(self.robots) + 1)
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
            k = min(len(component), max(len(free), round(count * len(component) / len(tasks))))
            labels = (AgglomerativeClustering(n_clusters=k, metric='precomputed', linkage='average')
                      .fit_predict(matrix) if len(component) > 1 else [0])
            groups.extend([[task for task, t in zip(component, labels) if t == index]
                           for index in range(k)])
        scores = [[] for _ in free]
        bids = []
        kinds = len(free[0].capability)
        tiers = [[] for _ in free]
        for index, group in enumerate(groups):
            centroid = np.mean([task.pickup for task in group], axis=0)
            center = min(group, key=lambda task: np.linalg.norm(task.pickup - centroid)).pickup
            counts = np.bincount([task.kind - 1 for task in group], minlength=kinds)
            psi = (counts + .001) / (sum(counts) + kinds * .001)
            for bidder, robot in enumerate(free):
                choice = [task for task in group if self.eligible(robot, task)]
                capability_mass = sum(robot.capability)
                gamma = (np.dot(psi, np.asarray(robot.capability) / capability_mass)
                         if capability_mass else 0.)
                highest = max((PRIORITY[task.priority] for task in choice), default=0)
                distance = self.graph.robot_distance(robot.xy, center)
                score = ((distance / robot.speed + 1e-6) / gamma
                         / (highest / PRIORITY['normal'])
                         if gamma and highest and isfinite(distance) else 0.0)
                # Protect a sole qualified supplier only while its exclusive work is
                # pending and another online vehicle can cover these ordinary tasks.
                penalty = (SCARCITY_BID_FACTOR if scarcity and choice and protected[robot.id]
                           and group[0].kind not in protected[robot.id]
                           and all(supply[task.id] - {robot.id} for task in choice) else 1.0)
                score *= penalty
                scores[bidder].append(score)
                tiers[bidder].append(highest if score > 0 else 0)
                bid = dict(robot=robot.id, cluster=index, tasks=[task.id for task in group],
                           center=center, psi=psi.tolist(), gamma=float(gamma),
                           score=float(score), distance=distance if isfinite(distance) else None)
                if scarcity:
                    bid.update(kind=group[0].kind, scarcity_factor=penalty,
                               reserved_kinds=sorted(protected[robot.id]))
                bids.append(bid)
        # Give high-priority work the first auction. Both the losing bidders and
        # the other clusters remain eligible in the next tier of the same round.
        available = list(range(len(free)))
        remaining_clusters = list(range(len(groups)))
        winners = []
        for tier in reversed(PRIORITY.values()):
            stage = [[scores[r][k] if tiers[r][k] == tier else 0.
                      for k in remaining_clusters] for r in available]
            pairs, _ = self.auction().initial_cluster_assignment(
                stage, ['normal'] * len(available), ['normal'] * len(remaining_clusters))
            claimed_robots, claimed_clusters = set(), set()
            for r, k in pairs:
                bidder, cluster = available[r], remaining_clusters[k]
                winners.append((free[bidder], cluster))
                claimed_robots.add(bidder)
                claimed_clusters.add(cluster)
            available = [r for r in available if r not in claimed_robots]
            remaining_clusters = [k for k in remaining_clusters if k not in claimed_clusters]
        return groups, bids, winners

    def next_job(self, name):
        if self.paused or not self.online[name] or name in self.active or not self.queues[name]:
            return None
        label = self.queues[name].pop(0)
        token = uuid4().hex
        self.active[name] = (label, token)
        self.status[label] = 'executing'
        self.events.append(dict(event='executing', robot=name, task=label, token=token))
        return dict(task=asdict(self.tasks[label]), token=token)

    def finish(self, name, token, outcome, evidence=''):
        label, active_token = self.active.get(name, ('', ''))
        if token != active_token or not label:
            return False
        if outcome == 'succeeded' and not evidence:
            raise ValueError('Inspection success requires captured evidence')
        del self.active[name]
        if outcome == 'succeeded':
            self.status[label] = 'completed'
        else:
            self.release_queue(name)
            if outcome == 'interrupted':
                self.status[label] = 'pending'
            else:
                self.attempts[label] += 1
                self.failed_robots[label].add(name)
                if not any(compatible(r, self.tasks[label]) and r.id not in self.failed_robots[label]
                           for r in self.robots.values()):
                    self.failed_robots[label].clear()
                self.status[label] = 'failed' if self.attempts[label] >= 3 else 'pending'
        self.events.append(dict(event=outcome, robot=name, task=label, token=token, evidence=evidence))
        return True

    def snapshot(self):
        robots = {}
        for key, robot in self.robots.items():
            direct = bool(self.graph.connectors(robot.xy))
            snap = None if direct else self.graph.recovery_start(robot.xy)
            robots[key] = dict(**asdict(robot), online=self.online[key],
                               queue=self.queues[key], active=self.active.get(key),
                               graph_start=direct, graph_snapped=snap is not None,
                               snap_distance_m=None if snap is None else snap[1])
        return dict(round=self.round, mode=self.mode, paused=self.paused, revision=self.graph.revision,
                    tasks={key: dict(**asdict(task), state=self.status[key]) for key, task in self.tasks.items()},
                    robots=robots, allocation=self.latest)
