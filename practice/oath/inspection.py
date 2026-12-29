"""OATH allocation and asynchronous task ownership for inspection visits."""
from dataclasses import asdict, replace
from math import isfinite
from time import perf_counter
from uuid import uuid4

import policies
from decision_budget import decision_budget
from allocation_api import AllocationError, validate_routes
from policies import ALLOCATION_MODES as ALLOCATION_MODES
from policies import BASELINE_MODES as BASELINE_MODES
from routing import PRIORITY, GroundRouting, compatible
from routing import inspection_route as inspection_route


class InspectionFleet:
    """Single-owner event processor. A lease stays held until terminal execution feedback."""
    def __init__(self, graph, robots, tasks, upstream_node=None, batch_size=1, mode='dijkstra_nearest', *,
                 routing=None, estimator=None):
        self.graph = graph
        self.world = graph
        self.estimator = estimator
        robots = list(robots)
        self.robots = {robot.id: robot for robot in robots}
        if not robots or len(self.robots) != len(robots) or batch_size < 1:
            raise ValueError('Expected distinct vehicles and a positive batch size')
        if any(not isfinite(r.speed) or r.speed <= 0 or not any(r.capability)
               or len(r.capability) != len(robots[0].capability)
               or not set(r.capability) <= {0, 1} for r in robots):
            raise ValueError('Expected positive speeds and consistent binary capabilities')
        self.ground = GroundRouting(graph, estimator)
        self.routing = dict(routing or {})
        self.models = {}
        for robot in robots:
            models = {self.routing.get(k, self.ground)
                      for k, enabled in enumerate(robot.capability, 1) if enabled}
            if len(models) != 1:
                raise ValueError('One mobility model per vehicle is required')
            self.models[robot.id] = models.pop()
        self.alternatives = {}
        self.decision_timeout = None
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
        self.allocator = policies
        self.paused = True
        self.round = 0
        self.latest = {}
        self.events = []
        for task in tasks:
            self.add_task(task)

    def set_estimator(self, estimator):
        self.estimator = estimator
        self.ground.estimator = estimator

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
        if self.estimator is not None:
            self.estimator.clear_round_cache()
        self.events.append(dict(event='map_updated', revision=self.graph.revision))

    def visit(self, name, task):
        """Resolve a logical goal to exactly one feasible observation per mobility."""
        if task.id in self.alternatives and self.models[name] is not self.ground:
            return replace(self.alternatives[task.id], priority=task.priority)
        return task

    def reachable(self, robot, task):
        task = self.visit(robot.id, task)
        return compatible(robot, task) and self.models[robot.id].reachable(robot, task)

    def eligible(self, robot, task):
        if not self.reachable(robot, task):
            return False
        failures = self.failed_robots[task.id]
        if self.models[robot.id].attempt_limit <= 1 and robot.id in failures:
            return False
        return robot.id not in failures or not any(
            self.online[name] and name not in failures and self.reachable(other, task)
            for name, other in self.robots.items())

    def candidates(self, available=None):
        if self.paused:
            return
        robots = [robot for name, robot in self.robots.items() if self.online[name]]
        free = [robot for robot in robots if robot.id not in self.active and not self.queues[robot.id]
                and (available is None or robot.id in available)]
        if not free:
            return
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
        free = [r for r in free if any(compatible(r, self.visit(r.id, task)) for task in reachable)]
        starts = {robot.id: self.models[robot.id].start(robot.xy) for robot in free}
        free = [r for r in free if starts[r.id][0] or starts[r.id][1] is not None]
        reachable = [task for task in reachable if any(self.eligible(robot, task) for robot in free)]
        if not reachable:
            return
        return reachable, free, starts

    def allocate(self, available=None):
        started = perf_counter()
        candidates = self.candidates(available)
        if not candidates:
            return
        reachable, free, starts = candidates
        decision_start = perf_counter()
        query_s = 0.0
        try:
            with decision_budget(self.decision_timeout):
                if self.estimator is not None:
                    ground_free = [r for r in free if self.models[r.id] is self.ground]
                    ground_tasks = [t for t in reachable if self.routing.get(t.kind, self.ground) is self.ground]
                    if ground_free and ground_tasks:
                        query_s = self.estimator.query(self.graph, ground_free, ground_tasks)
                    else:
                        self.estimator.clear_round_cache()
                decision_start = perf_counter()
                routes, bids = self.allocator.propose(self, reachable, free)
                duration = perf_counter() - decision_start
            batches = validate_routes(self, routes, reachable, free)
        except (AllocationError, TimeoutError, RuntimeError) as exc:
            # A rejected plan is atomic. Never silently fall back to a different algorithm.
            self.paused = True
            self.events.append(dict(event='allocator_error', reason=str(exc),
                                    decision_s=perf_counter() - decision_start,
                                    estimator_query_s=query_s,
                                    budget_s=self.decision_timeout, timed_out=isinstance(exc, TimeoutError)))
            if isinstance(exc, AllocationError):
                raise
            raise AllocationError(str(exc)) from exc
        for batch in batches:
            name, route = batch['robot'], batch['tasks']
            if starts[name][1] is not None:
                vertex, approach = starts[name][1]
                point = (self.graph.node_point(vertex) if hasattr(self.graph, 'node_point')
                         else self.graph.points[vertex])
                self.events.append(dict(event='graph_snap', robot=name, xy=self.robots[name].xy,
                                        vertex=point, snap_distance_m=approach,
                                        round=self.round + 1))
            self.queues[name].extend(route)
            for label in route:
                self.status[label] = 'assigned'
        if not batches:
            self.events.append(dict(event='allocation_idle', decision_s=duration,
                                    estimator_query_s=query_s, budget_s=self.decision_timeout))
            return
        self.round += 1
        elapsed = perf_counter() - started
        self.latest = dict(round=self.round, bids=bids, batches=batches, duration_s=elapsed,
                           decision_s=duration, estimator_query_s=query_s,
                           budget_s=self.decision_timeout)
        self.events.append(dict(event='allocation', **self.latest))

    def next_job(self, name):
        if self.paused or not self.online[name] or name in self.active or not self.queues[name]:
            return None
        label = self.queues[name].pop(0)
        token = uuid4().hex
        self.active[name] = (label, token)
        self.status[label] = 'executing'
        self.events.append(dict(event='executing', robot=name, task=label, token=token))
        return dict(task=asdict(self.visit(name, self.tasks[label])), token=token)

    def finish(self, name, token, outcome, evidence='', reason='', *, digest=None):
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
                compatible_robots = [r for r in self.robots.values()
                                     if compatible(r, self.visit(r.id, self.tasks[label]))]
                if not any(r.id not in self.failed_robots[label] for r in compatible_robots):
                    self.failed_robots[label] = {
                        r for r in self.failed_robots[label]
                        if self.models[r].attempt_limit <= 1
                    }
                limit = max((self.models[r.id].attempt_limit for r in compatible_robots),
                            default=self.models[name].attempt_limit)
                still_possible = any(
                    not (self.models[r.id].attempt_limit <= 1 and r.id in self.failed_robots[label])
                    for r in compatible_robots
                )
                self.status[label] = 'failed' if self.attempts[label] >= limit or not still_possible else 'pending'
        self.events.append(dict(event=outcome, robot=name, task=label, token=token, evidence=evidence,
                                reason=reason, sha256=digest))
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
                    alternatives={key: asdict(replace(view, priority=self.tasks[key].priority))
                                  for key, view in self.alternatives.items()},
                    robots=robots, allocation=self.latest)
