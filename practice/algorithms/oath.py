"""Self-contained OATH clustered-auction allocator plugin (no upstream checkout required)."""
from math import inf

import numpy as np
from scipy.optimize import Bounds, LinearConstraint, milp
from sklearn.cluster import AgglomerativeClustering

SCARCITY = False
SCARCITY_BID_FACTOR = 4.0
PRIORITY = {'low': 1, 'normal': 2, 'high': 4}
PRIORITY_ORDER = list(PRIORITY)


class _CWA:
    """Consensus-based auction (lower positive score wins; 0 means invalid bid)."""

    def select_cluster(self, scores_list, y, robot_index):
        robot_scores = scores_list[robot_index]
        valid_indices = [
            idx for idx, (score, y_value) in enumerate(zip(robot_scores, y))
            if score > 0 and (y_value == 0 or score < y_value)
        ]
        if not valid_indices:
            return -1
        best_cluster_index = min(valid_indices, key=lambda idx: robot_scores[idx])
        y[best_cluster_index] = robot_scores[best_cluster_index]
        return best_cluster_index

    def conflict_resolve(self, cluster_index, assigned_clusters, x):
        for robot, assigned_cluster in assigned_clusters:
            if assigned_cluster == cluster_index:
                x[robot][cluster_index] = 0
                assigned_clusters.remove((robot, assigned_cluster))
                break
        return x, assigned_clusters

    def initial_cluster_assignment(self, scores_list):
        cluster_count = len(scores_list[0]) if scores_list else 0
        num_robots = len(scores_list)
        x = [[0] * cluster_count for _ in range(num_robots)]
        y = [0] * cluster_count
        assigned_clusters = []
        unassigned_robots = set()
        max_iters = max(1, num_robots * (cluster_count + 1) * 2)
        iters = 0
        while any(sum(row) == 0 and r not in unassigned_robots for r, row in enumerate(x)) and iters < max_iters:
            iters += 1
            for robot_index in range(num_robots):
                if robot_index in unassigned_robots:
                    continue
                if sum(x[robot_index]) == 0:
                    cluster_index = self.select_cluster(scores_list, y, robot_index)
                    if cluster_index != -1:
                        x, assigned_clusters = self.conflict_resolve(
                            cluster_index, assigned_clusters, x
                        )
                        x[robot_index][cluster_index] = 1
                        assigned_clusters.append((robot_index, cluster_index))
                    else:
                        unassigned_robots.add(robot_index)
        return assigned_clusters, sorted(unassigned_robots)


def _route(selected, tasks, robot_costs):
    limit = robot_costs['limit']
    first_s = robot_costs['first_s']
    next_s = robot_costs.get('next_s', {})
    selected = [tid for tid in selected if first_s.get(tid) is not None]
    n = len(selected)
    if not n:
        return []
    if limit == 1 or n == 1:
        return [min(selected, key=lambda tid: (-PRIORITY[tasks[tid]['priority']], first_s[tid]))]

    end = n + 1
    arcs = []
    for i in range(n + 1):
        for j in range(1, n + 2):
            if i == j or (i, j) == (0, end):
                continue
            if j == end:
                cost = 0.0
            elif i == 0:
                cost = first_s.get(selected[j - 1])
            else:
                cost = next_s.get(selected[i - 1], {}).get(selected[j - 1])
            if cost is not None:
                arcs.append((i, j, float(cost)))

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
    add({i: 1 for i in range(chosen, order)}, 1, limit)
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
    weights = [(n + 1) ** PRIORITY_ORDER.index(tasks[tid]['priority']) for tid in selected]
    benefit = np.array([0] * chosen + weights + [0] * n)
    constraints = LinearConstraint(rows, lower, upper)

    def optimize(objective):
        answer = milp(objective, integrality=integrality, bounds=bounds,
                      constraints=constraints, options={'mip_rel_gap': 0.0})
        if answer.status == 1:
            raise TimeoutError(f'Inspection MILP timed out: {answer.message}')
        if not answer.success:
            raise RuntimeError(f'Inspection MILP: {answer.message}')
        return answer

    first = optimize(-benefit)
    best = round(-first.fun)
    add({i: benefit[i] for i in range(chosen, order)}, best, best)
    constraints = LinearConstraint(rows, lower, upper)
    travel = np.array([arc[2] for arc in arcs] + [0] * (2 * n))
    result = optimize(travel)
    next_node = {i: j for a, (i, j, _) in enumerate(arcs) if result.x[a] > 0.5}
    route = []
    current = next_node[0]
    while current != end:
        route.append(selected[current - 1])
        current = next_node[current]
    return route


def _cluster_ground(ground_tasks, tasks, dist_m, ground_fleet, ground_free):
    remaining = ground_tasks[:]
    groups = []
    count = max(4, ground_fleet + 1)
    while remaining:
        root = remaining[0]
        component = [
            tid for tid in remaining
            if (not SCARCITY or tasks[tid]['kind'] == tasks[root]['kind'])
            and dist_m[root].get(tid) is not None
        ]
        if not component:
            raise RuntimeError('Reachable task has no roadmap connection')
        included = set(component)
        remaining = [tid for tid in remaining if tid not in included]
        matrix = np.asarray([[float(dist_m[a][b]) for b in component] for a in component], dtype=float)
        k = min(len(component), max(1, ground_free, round(count * len(component) / len(ground_tasks))))
        labels = (AgglomerativeClustering(n_clusters=k, metric='precomputed', linkage='average')
                  .fit_predict(matrix) if len(component) > 1 else [0])
        groups.extend([[tid for tid, tag in zip(component, labels) if tag == index] for index in range(k)])
    return groups


def allocate(snapshot):
    if snapshot.get('api_version') != 1:
        raise ValueError('Unsupported inspection platform API')
    eligible = list(snapshot['eligible_tasks'])
    tasks = snapshot['tasks']
    robots = snapshot['robots']
    costs = snapshot['costs']
    alternatives = snapshot.get('alternatives', {})
    dist_m = snapshot.get('task_distances_m', {})
    supply = snapshot.get('pending_suppliers', {})
    free = list(costs)
    if not eligible or not free:
        return {}

    groups = [[tid] for tid in eligible if tid in alternatives]
    ground_tasks = [tid for tid in eligible if tid not in alternatives and tid in dist_m]
    if ground_tasks:
        ground_fleet = sum(1 for r in robots.values() if r['mobility'] == 'ground')
        ground_free = sum(1 for name in free if robots[name]['mobility'] == 'ground')
        groups.extend(_cluster_ground(ground_tasks, tasks, dist_m, ground_fleet, ground_free))
    groups.extend([tid] for tid in eligible if tid not in alternatives and tid not in dist_m)

    kinds = len(robots[free[0]]['capability'])
    protected = {}
    if SCARCITY:
        for name in free:
            air = robots[name]['mobility'] == 'air'
            protected[name] = {
                alternatives[tid]['kind'] if (tid in alternatives and air) else tasks[tid]['kind']
                for tid, suppliers in supply.items()
                if suppliers == [name]
            }

    scores = [[] for _ in free]
    tiers = [[] for _ in free]
    for group in groups:
        centroid = np.mean([tasks[tid]['pickup'] for tid in group], axis=0)
        center_id = min(group, key=lambda tid: np.linalg.norm(np.asarray(tasks[tid]['pickup']) - centroid))
        counts = np.bincount([tasks[tid]['kind'] - 1 for tid in group], minlength=kinds)
        psi = (counts + 0.001) / (sum(counts) + kinds * 0.001)
        for bidder, name in enumerate(free):
            robot = robots[name]
            air = robot['mobility'] == 'air'
            first_s = costs[name]['first_s']
            choice = [tid for tid in group if first_s.get(tid) is not None]
            if group[0] in alternatives:
                vkind = alternatives[group[0]]['kind'] if air else tasks[group[0]]['kind']
                r_counts = np.bincount([vkind - 1], minlength=kinds)
                r_psi = (r_counts + 0.001) / (1 + kinds * 0.001)
                eta = first_s.get(group[0]) if choice else None
            else:
                r_psi = psi
                if air:
                    eta = first_s.get(group[0]) if choice else None
                else:
                    eta = costs[name].get('reach_s', first_s).get(center_id) if choice else None
            cap = robot['capability']
            cap_mass = sum(cap)
            gamma = float(np.dot(r_psi, np.asarray(cap) / cap_mass)) if cap_mass else 0.0
            highest = max((PRIORITY[tasks[tid]['priority']] for tid in choice), default=0)
            score = ((eta + 1e-6) / gamma / (highest / PRIORITY['normal'])
                     if gamma and highest and eta is not None else 0.0)
            if SCARCITY and choice:
                first_kind = alternatives[choice[0]]['kind'] if (choice[0] in alternatives and air) else tasks[choice[0]]['kind']
                if (protected[name] and first_kind not in protected[name]
                        and all(set(supply.get(tid, [])) - {name} for tid in choice)):
                    score *= SCARCITY_BID_FACTOR
            scores[bidder].append(score)
            tiers[bidder].append(highest if score > 0 else 0)

    available = list(range(len(free)))
    remaining_clusters = list(range(len(groups)))
    winners = []
    auction = _CWA()
    for tier in reversed(PRIORITY.values()):
        if not available or not remaining_clusters:
            break
        stage = [[scores[r][k] if tiers[r][k] == tier else 0.0
                  for k in remaining_clusters] for r in available]
        pairs, _ = auction.initial_cluster_assignment(stage)
        claimed_robots, claimed_clusters = set(), set()
        for r, k in pairs:
            bidder, cluster = available[r], remaining_clusters[k]
            winners.append((free[bidder], cluster))
            claimed_robots.add(bidder)
            claimed_clusters.add(cluster)
        available = [r for r in available if r not in claimed_robots]
        remaining_clusters = [k for k in remaining_clusters if k not in claimed_clusters]

    routes = {}
    for name, cluster in winners:
        route = _route(groups[cluster], tasks, costs[name])
        if route:
            routes[name] = route
    return routes
