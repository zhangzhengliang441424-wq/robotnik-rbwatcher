"""Built-in allocation algorithms. Only OATH requires the upstream CWA definition."""
from oath_policy import SCARCITY_BID_FACTOR as SCARCITY_BID_FACTOR
from oath_policy import cluster_and_bid
from routing import PRIORITY

BASELINE_MODES = ('euclid_nearest', 'dijkstra_nearest', 'oath')
CLUSTER_MODES = ('oath', 'oath_scarcity')
ALLOCATION_MODES = (*BASELINE_MODES, 'oath_scarcity')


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
    if fleet.mode in CLUSTER_MODES:
        groups, bids, winners = cluster_and_bid(fleet, tasks, free)
    else:
        groups, bids, winners = nearest(fleet, tasks, free)
    routes = {}
    for robot, index in winners:
        selected = [fleet.visit(robot.id, t) for t in groups[index] if fleet.eligible(robot, t)]
        cap = fleet.batch_size if fleet.mode in CLUSTER_MODES else 1
        route, _ = fleet.models[robot.id].route(robot, selected, cap)
        if route:
            routes[robot.id] = route
    return routes, bids
