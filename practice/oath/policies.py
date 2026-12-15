"""Built-in allocation algorithms. Only OATH requires the upstream CWA definition."""
from math import inf, isfinite

import numpy as np

from core import upstream_defs
from routing import PRIORITY

BASELINE_MODES = ('euclid_nearest', 'dijkstra_nearest', 'oath')
CLUSTER_MODES = ('oath', 'oath_scarcity')
ALLOCATION_MODES = (*BASELINE_MODES, 'oath_scarcity')
SCARCITY_BID_FACTOR = 4.0


def nearest(fleet, reachable, free):
    pairs = [(-PRIORITY[task.priority],
               fleet.models[robot.id].cost(robot, task.pickup, fleet.mode == 'euclid_nearest')[1],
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

def pending_skill_supply(fleet):
    online = [robot for name, robot in fleet.robots.items() if fleet.online[name]]
    return {label: {robot.id for robot in online if fleet.eligible(robot, task)}
            for label, task in fleet.tasks.items() if fleet.status[label] == 'pending'}

def cluster_and_bid(fleet, tasks, free):
    # Cluster each connected component separately. Infinity never reaches sklearn.
    auction, = upstream_defs(fleet.upstream_node, 'CWA')
    scarcity = fleet.mode == 'oath_scarcity'
    supply = pending_skill_supply(fleet) if scarcity else {}
    protected = {robot.id: {fleet.tasks[label].kind for label, suppliers in supply.items()
                            if suppliers == {robot.id}} for robot in free}
    groups = []
    for model in dict.fromkeys(fleet.models.values()):
        subset = [t for t in tasks if fleet.routing.get(t.kind, fleet.ground) is model]
        if subset:
            groups.extend(model.groups(subset, sum(m is model for m in fleet.models.values()),
                                       sum(fleet.models[r.id] is model for r in free), scarcity))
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
            choice = [task for task in group if fleet.eligible(robot, task)]
            capability_mass = sum(robot.capability)
            gamma = (np.dot(psi, np.asarray(robot.capability) / capability_mass)
                     if capability_mass else 0.)
            highest = max((PRIORITY[task.priority] for task in choice), default=0)
            distance, eta = fleet.models[robot.id].cost(robot, center) if choice else (inf, inf)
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
        pairs, _ = auction().initial_cluster_assignment(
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


def propose(fleet, tasks, free):
    if fleet.mode in CLUSTER_MODES:
        groups, bids, winners = cluster_and_bid(fleet, tasks, free)
    else:
        groups, bids, winners = nearest(fleet, tasks, free)
    routes = {}
    for robot, index in winners:
        selected = [t for t in groups[index] if fleet.eligible(robot, t)]
        cap = fleet.batch_size if fleet.mode in CLUSTER_MODES else 1
        route, _ = fleet.models[robot.id].route(robot, selected, cap)
        if route:
            routes[robot.id] = route
    return routes, bids
