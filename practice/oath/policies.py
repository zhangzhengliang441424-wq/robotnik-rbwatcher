"""Built-in kernel allocation baselines. Optional algorithms live under practice/algorithms/."""
from pathlib import Path

from routing import PRIORITY

ROOT = Path(__file__).resolve().parents[2]
BASELINE_MODES = ('euclid_nearest', 'dijkstra_nearest')
ALLOCATION_MODES = ('euclid_nearest', 'dijkstra_nearest')
PLUGIN_ALIASES = {
    'oath': ROOT / 'practice/algorithms/oath.py',
    'oath_scarcity': ROOT / 'practice/algorithms/oath_scarcity.py',
}
MODE_CHOICES = (*ALLOCATION_MODES, *PLUGIN_ALIASES)


def resolve_allocator_mode(mode, allocator=None):
    """Map legacy CLI names onto external plugins using the public allocate(snapshot) API."""
    if allocator:
        return 'dijkstra_nearest', allocator
    if mode in PLUGIN_ALIASES:
        return 'dijkstra_nearest', str(PLUGIN_ALIASES[mode])
    return mode, None


def nearest(fleet, reachable, free):
    pairs = [(-PRIORITY[task.priority],
               fleet.models[robot.id].cost(robot, fleet.visit(robot.id, task).pickup, fleet.mode == 'euclid_nearest')[1],
               index, robot.id)
             for index, task in enumerate(reachable) for robot in free if fleet.eligible(robot, task)]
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
