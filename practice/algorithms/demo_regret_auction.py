"""Self-contained Priority-First Regret-2 + Scarcity-Protection allocator demo plugin.

Implements the platform's public ``allocate(snapshot)`` API (``api_version == 1``)
and demonstrates raw occupancy-grid passthrough via ``snapshot['map']``.
"""
from math import inf

import numpy as np

PRIORITY_TIERS = ('high', 'normal', 'low')
SCARCITY_PENALTY = 2.5

_MAP_CACHE = {}


def _inspect_raw_map(snapshot):
    """Read and cache basic occupancy stats once per map SHA-256 (demonstrates raw passthrough)."""
    meta = snapshot.get('map')
    if not meta or not meta.get('path'):
        return None
    digest = meta.get('sha256') or meta['path']
    if digest not in _MAP_CACHE:
        with np.load(meta['path'], allow_pickle=False) as snap:
            occ = snap['occupancy']
            _MAP_CACHE[digest] = (tuple(int(v) for v in occ.shape), float(np.mean(occ == 0)))
    return _MAP_CACHE[digest]


def _visit_kind(tid, rid, tasks, robots, alternatives):
    if tid in alternatives and robots[rid]['mobility'] == 'air':
        return alternatives[tid]['kind']
    return tasks[tid]['kind']


def _effective_cost(raw_s, rid, tid, tasks, robots, alternatives, protected, supply):
    cost = float(raw_s)
    if protected.get(rid):
        kind = _visit_kind(tid, rid, tasks, robots, alternatives)
        other_online = set(supply.get(tid, [])) - {rid}
        if kind not in protected[rid] and other_online:
            cost *= SCARCITY_PENALTY
    return cost


def allocate(snapshot):
    if snapshot.get('api_version') != 1:
        raise ValueError('Unsupported inspection platform API')

    _inspect_raw_map(snapshot)

    eligible = list(snapshot['eligible_tasks'])
    costs = snapshot['costs']
    tasks = snapshot['tasks']
    robots = snapshot['robots']
    supply = snapshot.get('pending_suppliers', {})
    alternatives = snapshot.get('alternatives', {})

    free_robots = sorted(costs)
    if not eligible or not free_robots:
        return {}

    # Protect task kinds for which a free robot is the sole online supplier.
    protected = {}
    for rid in free_robots:
        protected[rid] = {
            _visit_kind(tid, rid, tasks, robots, alternatives)
            for tid, suppliers in supply.items()
            if suppliers == [rid]
        }

    unassigned = set(eligible)
    available_robots = set(free_robots)
    routes = {}

    # Phase 1: Assign one task per robot using Priority-First Regret-2 insertion.
    for tier in PRIORITY_TIERS:
        while available_robots:
            tier_tasks = sorted(tid for tid in unassigned if tasks[tid]['priority'] == tier)
            if not tier_tasks:
                break
            best_choice = None
            for tid in tier_tasks:
                bids = []
                for rid in sorted(available_robots):
                    raw = costs[rid]['first_s'].get(tid)
                    if raw is None:
                        continue
                    eff = _effective_cost(raw, rid, tid, tasks, robots, alternatives, protected, supply)
                    bids.append((eff, float(raw), rid))
                if not bids:
                    continue
                bids.sort()
                best_eff, _, best_rid = bids[0]
                regret = (bids[1][0] - best_eff) if len(bids) > 1 else inf
                # Prefer highest regret, then lowest effective cost, then deterministic IDs.
                rank = (-regret, best_eff, tid, best_rid)
                if best_choice is None or rank < best_choice[0]:
                    best_choice = (rank, best_rid, tid)
            if best_choice is None:
                break
            _, chosen_rid, chosen_tid = best_choice
            routes[chosen_rid] = [chosen_tid]
            unassigned.remove(chosen_tid)
            available_robots.remove(chosen_rid)

    # Phase 2: Greedily extend routes when max_batch > 1 using next_s.
    if unassigned:
        tier_order = {name: idx for idx, name in enumerate(PRIORITY_TIERS)}
        for rid in sorted(routes):
            limit = int(costs[rid].get('limit', 1))
            if limit <= len(routes[rid]):
                continue
            next_s = costs[rid].get('next_s', {})
            while len(routes[rid]) < limit and unassigned:
                prev_tid = routes[rid][-1]
                leg_table = next_s.get(prev_tid, {})
                candidates = []
                for tid in sorted(unassigned):
                    step_s = leg_table.get(tid)
                    if step_s is None:
                        continue
                    # Do not steal a task that only another still-free robot can execute.
                    suppliers = supply.get(tid, [])
                    if len(suppliers) == 1 and suppliers[0] in available_robots:
                        continue
                    eff = _effective_cost(step_s, rid, tid, tasks, robots, alternatives, protected, supply)
                    candidates.append((tier_order[tasks[tid]['priority']], eff, tid))
                if not candidates:
                    break
                candidates.sort()
                chosen_tid = candidates[0][2]
                routes[rid].append(chosen_tid)
                unassigned.remove(chosen_tid)

    return routes
