"""The allocator chooses ordered visits. The platform keeps ownership of execution."""
import json
from math import isfinite

from program import LocalModule


class AllocationError(ValueError):
    """No queue or active token may be changed on rejection."""


def validate_routes(fleet, routes, reachable, free):
    if not isinstance(routes, dict):
        raise AllocationError('Expected {vehicle_id: [visit_id, ...]}')
    vehicles = {r.id: r for r in free}
    tasks = {t.id: t for t in reachable}
    seen, batches = set(), []
    for name, labels in routes.items():
        if name not in vehicles or not isinstance(labels, list):
            raise AllocationError(f'Invalid or unavailable vehicle {name}')
        robot, model = vehicles[name], fleet.models[name]
        if not 1 <= len(labels) <= model.limit(fleet.batch_size):
            raise AllocationError(f'Invalid route length for {name}')
        previous, eta = None, 0.
        for label in labels:
            if not isinstance(label, str) or label in seen or label not in tasks:
                raise AllocationError(f'Duplicate or unavailable task {label}')
            task = fleet.visit(name, tasks[label])
            if not fleet.eligible(robot, task):
                raise AllocationError(f'Ineligible assignment {name} -> {label}')
            eta += (model.cost(robot, task.pickup)[1] if previous is None
                    else model.leg_time(robot, previous, task))
            if not isfinite(eta):
                raise AllocationError(f'Unreachable leg to {label}')
            previous = task
            seen.add(label)
        batches.append(dict(robot=name, tasks=labels.copy(), estimated_seconds=eta))
    return batches


def cost_table(fleet, tasks, free):
    """Use JSON null for incompatible or unreachable pairs. Every finite cost is in seconds."""
    costs = {}
    for robot in free:
        model = fleet.models[robot.id]
        first, legs, reach = {}, {}, {}
        limit = model.limit(fleet.batch_size)
        for t in tasks:
            valid = fleet.eligible(robot, t)
            first_visit = fleet.visit(robot.id, t)
            first[t.id] = model.cost(robot, first_visit.pickup)[1] if valid else None
            if model is fleet.ground:
                if fleet.routing.get(t.kind, fleet.ground) is fleet.ground:
                    duration = model.cost(robot, t.pickup)[1]
                    reach[t.id] = duration if isfinite(duration) else None
                else:
                    reach[t.id] = None
            else:
                reach[t.id] = first[t.id]
            if valid and limit > 1:
                legs[t.id] = {}
                for other in tasks:
                    if other != t and fleet.eligible(robot, other):
                        other_visit = fleet.visit(robot.id, other)
                        duration = model.leg_time(robot, first_visit, other_visit)
                        legs[t.id][other.id] = duration if isfinite(duration) else None
        costs[robot.id] = dict(limit=limit, first_s=first, next_s=legs, reach_s=reach)
    return costs


def planning_context(fleet, tasks, free):
    """Public planning view for allocators without exposing live graph or fleet objects."""
    ground_tasks = [t for t in tasks if fleet.routing.get(t.kind, fleet.ground) is fleet.ground]
    distances = {}
    for a in ground_tasks:
        row = {}
        for b in ground_tasks:
            if a.id == b.id:
                row[b.id] = 0.0
            else:
                d = fleet.graph.distance(a.pickup, b.pickup)
                row[b.id] = d if isfinite(d) else None
        distances[a.id] = row
    online = [robot for name, robot in fleet.robots.items() if fleet.online[name]]
    supply = {
        label: sorted(robot.id for robot in online if fleet.eligible(robot, task))
        for label, task in fleet.tasks.items()
        if fleet.status[label] == 'pending'
    }
    return dict(eligible_tasks=[t.id for t in tasks],
                costs=cost_table(fleet, tasks, free),
                task_distances_m=distances,
                pending_suppliers=supply)


class ExternalAllocator(LocalModule):
    entry = 'allocate'
    filename = 'allocator'

    def __init__(self, path, directory, timeout, snapshot):
        self.snapshot = snapshot
        self.directory = directory
        super().__init__(path, directory, timeout)

    def propose(self, fleet, tasks, free):
        state = self.snapshot()
        state.update(planning_context(fleet, tasks, free))
        try:
            routes = self.request(state)
            with (self.directory / 'allocations.jsonl').open('a') as stream:
                stream.write(json.dumps(dict(input=state, output=routes), allow_nan=False) + '\n')
            return routes, []
        except TimeoutError as exc:
            self.error = 'Allocator stopped. Decision timed out'
            self.close()
            raise TimeoutError(self.error) from exc
        except (ValueError, OSError, RuntimeError) as exc:
            self.error = str(exc)
            self.close()
            raise AllocationError(f'Allocator stopped. {exc}') from exc
