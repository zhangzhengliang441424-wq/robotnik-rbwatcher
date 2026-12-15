"""OATH allocation and asynchronous task ownership for inspection visits."""
from dataclasses import asdict, replace
from math import inf, isfinite
from time import perf_counter
from uuid import uuid4

import numpy as np

from core import upstream_defs

from routing import PRIORITY, GroundRouting, compatible, inspection_route as inspection_route

BASELINE_MODES = ('euclid_nearest', 'dijkstra_nearest', 'oath')
CLUSTER_MODES = ('oath', 'oath_scarcity')
ALLOCATION_MODES = (*BASELINE_MODES, 'oath_scarcity')
SCARCITY_BID_FACTOR = 4.0


class InspectionFleet:
    """Single-owner event processor. A lease stays held until terminal execution feedback."""
    def __init__(self, graph, robots, tasks, upstream_node, batch_size=1, mode='oath', *, routing=None):
        self.graph = graph
        robots = list(robots)
        self.robots = {robot.id: robot for robot in robots}
        if not robots or len(self.robots) != len(robots) or batch_size < 1:
            raise ValueError('Expected distinct vehicles and a positive batch size')
        if any(not isfinite(r.speed) or r.speed <= 0 or not any(r.capability)
               or len(r.capability) != len(robots[0].capability)
               or not set(r.capability) <= {0, 1} for r in robots):
            raise ValueError('Expected positive speeds and consistent binary capabilities')
        self.ground = GroundRouting(graph)
        self.routing = dict(routing or {})
        self.models = {}
        for robot in robots:
            models = {self.routing.get(k, self.ground)
                      for k, enabled in enumerate(robot.capability, 1) if enabled}
            if len(models) != 1:
                raise ValueError('One mobility model per vehicle is required')
            self.models[robot.id] = models.pop()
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
        if name not in self.robots:
            raise ValueError('Unknown vehicle')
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
            if self.models[name] is self.ground:
                self.release_queue(name)
        self.events.append(dict(event='map_updated', revision=self.graph.revision))

    def reachable(self, robot, task):
        return compatible(robot, task) and self.models[robot.id].reachable(robot, task)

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
                self.routing.get(task.kind, self.ground).anchor(task)
                reachable.append(task)
        if not reachable:
            return
        free = [r for r in free if any(compatible(r, task) for task in reachable)]
        starts = {robot.id: self.models[robot.id].start(robot.xy) for robot in free}
        free = [r for r in free if starts[r.id][0] or starts[r.id][1] is not None]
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
            cap = self.batch_size if self.mode in CLUSTER_MODES else 1
            route, travel_time = self.models[robot.id].route(robot, selected, cap)
            if route and starts[robot.id][1] is not None:
                vertex, approach = starts[robot.id][1]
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
                   self.models[robot.id].cost(robot, task.pickup, self.mode == 'euclid_nearest')[1],
                   index, robot.id)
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
        groups = []
        for model in dict.fromkeys(self.models.values()):
            subset = [t for t in tasks if self.routing.get(t.kind, self.ground) is model]
            if subset:
                groups.extend(model.groups(subset, sum(m is model for m in self.models.values()),
                                           sum(self.models[r.id] is model for r in free), scarcity))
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
                distance, eta = self.models[robot.id].cost(robot, center) if choice else (inf, inf)
                score = ((eta + 1e-6) / gamma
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
            if not available or not remaining_clusters:
                break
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

    def finish(self, name, token, outcome, evidence='', reason=''):
        label, active_token = self.active.get(name, ('', ''))
        if token != active_token or not label:
            return False
        if outcome not in ('failed', 'succeeded', 'interrupted'):
            raise ValueError('Unknown terminal outcome')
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
                limit = self.models[name].attempt_limit
                self.status[label] = 'failed' if self.attempts[label] >= limit else 'pending'
        self.events.append(dict(event=outcome, robot=name, task=label, token=token, evidence=evidence,
                                reason=reason))
        return True

    def snapshot(self):
        robots = {}
        for key, robot in self.robots.items():
            model = self.models[key]
            direct, snap = model.start(robot.xy)
            robots[key] = dict(**asdict(robot), online=self.online[key],
                               queue=self.queues[key].copy(), active=self.active.get(key),
                               mobility=model.name, graph_start=direct and model is self.ground,
                               graph_snapped=snap is not None,
                               snap_distance_m=None if snap is None else snap[1])
        return dict(round=self.round, mode=self.mode, paused=self.paused,
                    revision=getattr(self.graph, 'revision', 0),
                    tasks={key: dict(**asdict(task), state=self.status[key]) for key, task in self.tasks.items()},
                    robots=robots, allocation=self.latest)
