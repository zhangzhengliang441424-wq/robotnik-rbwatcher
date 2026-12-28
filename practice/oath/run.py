"""Run the frozen author pipeline and the paper-oriented MAPD implementation."""
import argparse
import ast
import csv
from dataclasses import replace
import heapq
import json
from itertools import combinations
from math import dist, isclose, isfinite
from pathlib import Path
import subprocess
from time import perf_counter

import numpy as np
import yaml

from core import (UPSTREAM_COMMIT, Roadmap, Robot, Task, solve_mapd,
                  upstream_defs, validate_mapd)


def load_scenario(config, scenario):
    data = yaml.safe_load(config.read_text())
    types = {label: int(key.removeprefix('type').removesuffix('_labels'))
             for key, values in data.items() if key.startswith('type') and key.endswith('_labels')
             for label in values}
    deliveries = {label: tuple(map(float, xy.split(',')))
                  for xy, label in data['delivery_points'].items()}
    pairs = {label: delivery for delivery, labels in data['task_to_delivery'].items()
             for label in labels}
    tasks = {
        label: Task(label, types[label], tuple(map(float, xy.split(','))),
                    deliveries[pairs[label]], pairs[label])
        for xy, label in data['task_points'].items()
    }
    robots = [Robot(name, tuple(map(float, xy.split(','))),
                    tuple(data['robot_capabilities'][name]))
              for name, xy in data['robot_positions'].items()]
    if scenario == 'two':
        # Derive the test locations and delivery pairs from the authors' same
        # map. Alternate quadrants to obtain 8 ordinary and 4 special tasks.
        normal = ['bb', 'cb', 'bc', 'cc', 'bd', 'cd', 'be', 'ce']
        special = ['db', 'dc', 'dd', 'de']
        tasks = {label: replace(tasks[label], kind=1 if label in normal else 2)
                 for label in normal + special}
        robots = [Robot('A', robots[0].xy, (1, 0), 1),
                  Robot('B', robots[1].xy, (1, 1), 1)]
    return tasks, robots


def write_csv(path, header, rows):
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def render(path, graph, tasks, robots, clusters=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    fig, ax = plt.subplots(figsize=(8, 8), layout='constrained')
    ax.add_collection(LineCollection([(graph.points[a], graph.points[b]) for a, b in graph.edges],
                                    colors='#b6cce0', linewidths=0.4))
    points = np.asarray(graph.points)
    ax.scatter(*points.T, s=4, color='#527dad', alpha=.7)
    for obstacle in graph.obstacles:
        ax.fill(*obstacle.exterior.xy, color='#4b505b', alpha=.8)
    palette = plt.get_cmap('tab10')
    for cluster, members in enumerate(clusters or [list(tasks)]):
        for label in members:
            task = tasks[label]
            ax.scatter(*task.pickup, c=[palette(cluster)], s=34, marker='o', zorder=4)
            ax.annotate(label, task.pickup, xytext=(3, 3), textcoords='offset points', fontsize=8)
    for xy in sorted({task.delivery for task in tasks.values()}):
        ax.scatter(*xy, c='#148875', marker='s', s=65, zorder=3)
    for robot in robots:
        ax.scatter(*robot.xy, c='#232b36', marker='^', s=85, zorder=3)
    ax.set(xlim=(0, 20), ylim=(0, 20), aspect='equal', xlabel='x', ylabel='y',
           title='Initial task clusters' if clusters else 'Adaptive Halton roadmap')
    fig.savefig(path, dpi=160)
    plt.close(fig)


def author_plan(solver, robot, selected):
    deliveries = {task.delivery_id: task.delivery for task in selected}
    pickups, _, nodes, cost = solver.plan_cluster_tasks(
        robot.xy, [task.pickup for task in selected], [task.id for task in selected],
        list(deliveries.values()), list(deliveries),
        {task.id: task.delivery_id for task in selected}, robot.capacity)
    pending = {task.id: task.delivery_id for task in selected if task.id in pickups}
    route = []
    for node in nodes:
        if node in pending:
            route.append(('pickup', node))
        elif node in deliveries:
            route.extend(('delivery', label) for label, target in pending.items() if target == node)
    assert set(pickups) == {label for action, label in route if action == 'pickup'}
    return route, float(cost)


def simulate(package, graph, tasks, robots, mode, out, max_batch):
    from importlib import import_module
    import sys
    sys.path.insert(0, str(package.parent))
    previous_bytecode_setting = sys.dont_write_bytecode
    sys.dont_write_bytecode = True
    try:
        clusterer_class = import_module(f'{package.name}.CostMapClusterer').CostMapClusterer
        solver_class = import_module(f'{package.name}.MILP').ClusterTaskPlanner
    finally:
        sys.dont_write_bytecode = previous_bytecode_setting
        sys.path.pop(0)
    source = package / 'nodes/taskassign_cluster_node.py'
    auction, = upstream_defs(source, 'CWA')
    # Read the exact constants from the pinned TaskAssignNode definition.
    node = next(item for item in ast.parse(source.read_text()).body
                if isinstance(item, ast.ClassDef) and item.name == 'TaskAssignNode')
    constants = {item.targets[0].id: item.value.value for item in node.body
                 if isinstance(item, ast.Assign)
                 and isinstance(item.value, ast.Constant)}
    theta, epsilon = constants['THETA'], constants['EPSILON']
    ids = list(tasks)
    graph_distance = graph.distance
    pickup_distance = np.array([[graph_distance(tasks[a].pickup, tasks[b].pickup)
                                 for b in ids] for a in ids])
    if not np.isfinite(pickup_distance).all():
        raise ValueError('Disconnected pickups in benchmark configuration')
    author_distance = np.round(pickup_distance, 3)
    write_csv(out / 'upstream_solver_distances.csv', ['from', 'to', 'distance'],
              [(a, b, author_distance[i, j]) for (i, a), (j, b) in combinations(enumerate(ids), 2)])
    author_solver = solver_class(str(out / 'upstream_solver_distances.csv'))
    # Use the upstream cluster method on a precomputed, validated matrix.
    clusterer = clusterer_class.__new__(clusterer_class)
    clusterer.num_clusters = max(4, len(robots) + 1) if mode == "paper" else 4
    clusterer.task_points = ids
    clusterer.task_coords = [tasks[label].pickup for label in ids]
    clusterer.distance_matrix = author_distance if mode == 'upstream' else pickup_distance
    positions = {task.pickup: task.id for task in tasks.values()}
    available = {robot.id: robot for robot in robots}
    preferences = {robot.id: np.asarray(robot.capability) / sum(robot.capability) for robot in robots}
    if len(set(positions)) != len(ids):
        raise ValueError('The upstream cluster interface requires distinct pickup coordinates')
    pending = set(ids)
    active = []
    completed = set()
    bid_rows, rounds, plans, events = [], [], [], []
    round_no, now = 0, 0.0
    while pending or active:
        finished = []
        while active and active[0][0] <= now:
            _, robot_id, labels, new_robot = heapq.heappop(active)
            assert completed.isdisjoint(labels)
            completed.update(labels)
            available[robot_id] = new_robot
            finished.append(robot_id)
            events.append((now, robot_id, 'finished', ' '.join(sorted(labels))))
        if pending and available:
            round_no += 1
            started = perf_counter()
            order = [label for label in ids if label in pending]
            centers, groups = clusterer.cluster(order, [tasks[label].pickup for label in order])
            members = [[positions[xy] for xy in group] for group in groups]
            if round_no == 1:
                first_clusters = members
            anchors = [graph.center_anchor(center) for center in centers] if mode == 'paper' else centers
            counts = [np.bincount([tasks[label].kind - 1 for label in group],
                                  minlength=len(robots[0].capability)) for group in members]
            ratios = [(vector + theta) / (sum(vector) + len(vector) * theta) for vector in counts]
            bidders = sorted(available)
            scores = []
            for name in bidders:
                robot = available[name]
                scores.append([])
                for cluster, group in enumerate(members):
                    gamma = float(np.dot(ratios[cluster], preferences[name]))
                    metric = graph_distance if mode == 'paper' else dist
                    delta = metric(robot.xy, anchors[cluster])
                    compatible = any(robot.capability[tasks[label].kind - 1] == 1 for label in group)
                    score = (delta / robot.speed + epsilon) / gamma if compatible and gamma and isfinite(delta) else 0.0
                    scores[-1].append(score)
                    bid_rows.append((round_no, name, cluster, ' '.join(group),
                                     json.dumps(counts[cluster].tolist()), json.dumps(ratios[cluster].tolist()),
                                     *centers[cluster], *anchors[cluster], delta, gamma, score, compatible))
            winners, _ = auction().initial_cluster_assignment(
                scores, ['normal'] * len(bidders), ['normal'] * len(members))
            before = sorted(pending)
            allocation_s = perf_counter() - started
            for bidder, cluster in winners:
                name = bidders[bidder]
                robot = available[name]
                eligible = [tasks[label] for label in members[cluster]
                            if robot.capability[tasks[label].kind - 1] == 1]
                if not eligible:
                    continue
                started = perf_counter()
                route, cost = (solve_mapd(robot, eligible, graph_distance, max_batch)
                               if mode == 'paper' else author_plan(author_solver, robot, eligible))
                elapsed = perf_counter() - started
                if not route:
                    continue
                picked, length, peak, xy = validate_mapd(robot, tasks, route, graph_distance)
                if mode == 'paper':
                    assert isclose(cost, length / robot.speed, rel_tol=1e-7)
                assert picked <= pending
                pending.difference_update(picked)
                del available[name]
                finish = now + length / robot.speed
                heapq.heappush(active, (finish, name, picked, replace(robot, xy=xy)))
                events.append((now, name, 'assigned', ' '.join(sorted(picked))))
                plans.append((round_no, name, cluster, ' '.join(sorted(picked)),
                              json.dumps(route), cost, length, peak, elapsed, now, finish))
            rounds.append((round_no, now, ' '.join(finished), ' '.join(bidders),
                           ' '.join(before), ' '.join(sorted(pending)),
                           ' '.join(sorted(item[1] for item in active)), allocation_s))
        if not active:
            if pending:
                raise RuntimeError(f'No feasible assignment for {sorted(pending)}')
            break
        now = active[0][0]
    assert completed == set(ids)
    render(out / 'clusters.png', graph, tasks, robots, first_clusters)
    write_csv(out / 'bids.csv', ['round', 'robot', 'cluster', 'members', 'N', 'psi', 'center_x', 'center_y',
                                 'anchor_x', 'anchor_y', 'delta', 'gamma', 'score', 'compatible'], bid_rows)
    write_csv(out / 'rounds.csv', ['round', 'virtual_time', 'finished_robots', 'bidders',
                                   'pending_before', 'pending_after', 'active', 'allocation_wall_s'], rounds)
    write_csv(out / 'assignments.csv', ['round', 'robot', 'cluster', 'chosen', 'route', 'milp_cost',
                                         'roadmap_distance', 'peak_load', 'solver_wall_s',
                                         'virtual_start', 'virtual_finish'], plans)
    write_csv(out / 'events.csv', ['virtual_time', 'robot', 'event', 'tasks'], events)
    return dict(theta=theta, epsilon=epsilon, max_batch=max_batch, tasks=len(ids), completed=len(completed), rounds=len(rounds), plans=len(plans),
                batches_over_load_capacity=sum(len(plan[3].split()) >
                    next(r.capacity for r in robots if r.id == plan[1]) for plan in plans),
                virtual_makespan=now, allocation_wall_s=sum(row[-1] for row in rounds),
                solver_wall_s=sum(row[8] for row in plans))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--upstream', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--scenario', choices=['official', 'two'], required=True)
    parser.add_argument('--mode', choices=['upstream', 'paper'], required=True)
    parser.add_argument('--max-batch', type=int, default=3, help='Paper-mode task lock limit')
    args = parser.parse_args()
    if args.max_batch < 1:
        parser.error('--max-batch must be positive')
    reference = args.upstream.resolve()
    commit = subprocess.check_output(['git', '-C', reference, 'rev-parse', 'HEAD'], text=True).strip()
    if commit != UPSTREAM_COMMIT or subprocess.check_output(
            ['git', '-C', reference, 'diff', '--name-only', 'HEAD'], text=True):
        parser.error(f'Use the clean upstream commit {UPSTREAM_COMMIT}')
    root = reference / 'lmco/ltl_automaton_planner'
    package = root / 'ltl_automaton_planner'
    tasks, robots = load_scenario(root / 'config/Task_Points.yaml', args.scenario)
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    started = perf_counter()
    from shapely.geometry import LineString
    walls = yaml.safe_load((root / 'config/wall.yaml').read_text())
    lines = list(map(LineString, walls['lines']))
    anchors = {task.pickup for task in tasks.values()} | {task.delivery for task in tasks.values()}
    anchors |= {robot.xy for robot in robots}
    graph = Roadmap(package, lines, sorted(anchors))
    roadmap_s = perf_counter() - started
    labels = {task.id: task.pickup for task in tasks.values()}
    labels.update({task.delivery_id: task.delivery for task in tasks.values()})
    labels.update({robot.id: robot.xy for robot in robots})
    write_csv(out / 'distances.csv', ['source', *labels], [
        [first, *(graph.distance(point, other) for other in labels.values())]
        for first, point in labels.items()])
    write_csv(out / 'capabilities.csv', ['robot', 'capacity', 'U', 'zeta'],
              [(r.id, r.capacity, json.dumps(r.capability),
                json.dumps([item / sum(r.capability) for item in r.capability])) for r in robots])
    write_csv(out / 'roadmap_points.csv', ['node', 'x', 'y'],
              [(i, *point) for i, point in enumerate(graph.points)])
    write_csv(out / 'roadmap_edges.csv', ['from_node', 'to_node', 'length'],
              [(a, b, dist(graph.points[a], graph.points[b])) for a, b in graph.edges])
    assert all(graph.visible(graph.points[a], graph.points[b]) for a, b in graph.edges)
    render(out / 'halton.png', graph, tasks, robots)
    result = simulate(package, graph, tasks, robots, args.mode, out, max_batch=args.max_batch)
    result.update(commit=commit, scenario=args.scenario, mode=args.mode,
                  vertices=len(graph.points), edges=len(graph.edges), roadmap_wall_s=roadmap_s)
    (out / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2), flush=True)


if __name__ == '__main__':
    main()
