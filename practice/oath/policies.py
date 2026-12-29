"""Built-in kernel allocation baselines. Optional algorithms live under practice/algorithms/."""
from pathlib import Path

from routing import PRIORITY

ROOT = Path(__file__).resolve().parents[2]
BASELINE_MODES = ('euclid_nearest', 'dijkstra_nearest')
ALLOCATION_MODES = ('nearest', 'euclid_nearest', 'dijkstra_nearest')
PLUGIN_ALIASES = {
    'oath': ROOT / 'practice/algorithms/oath.py',
    'oath_scarcity': ROOT / 'practice/algorithms/oath_scarcity.py',
}
MODE_CHOICES = (*ALLOCATION_MODES, *PLUGIN_ALIASES)


def resolve_allocator_mode(mode, allocator=None):
    """Map legacy CLI names onto external plugins using the public allocate(snapshot) API."""
    if allocator:
        return 'nearest', allocator
    if mode in PLUGIN_ALIASES:
        return 'nearest', str(PLUGIN_ALIASES[mode])
    return mode, None


def nearest(fleet, reachable, free):
    pairs = []
    for index, task in enumerate(reachable):
        for robot in free:
            if not fleet.eligible(robot, task):
                continue
            visit = fleet.visit(robot.id, task)
            model = fleet.models[robot.id]
            est = model.cost(robot, visit.pickup, fleet.mode == 'euclid_nearest', task=visit)[1]
            if not (est == est and est < float('inf')):
                est = model.world_cost(robot, visit.pickup)[1]
            pairs.append((-PRIORITY[task.priority], est, index, robot.id))
    assigned_tasks, assigned_robots = set(), set()
    winners = []
    for _, _, index, name in sorted(pairs):
        if index not in assigned_tasks and name not in assigned_robots:
            winners.append((fleet.robots[name], index))
            assigned_robots.add(name)
            assigned_tasks.add(index)
    return [[task] for task in reachable], [], winners


def propose(fleet, tasks, free):
    groups, bids, winners = nearest(fleet, tasks, free)
    routes = {}
    for robot, index in winners:
        selected = [fleet.visit(robot.id, t) for t in groups[index] if fleet.eligible(robot, t)]
        route, _ = fleet.models[robot.id].route(robot, selected, 1)
        if route:
            routes[robot.id] = route
    return routes, bids
