"""Exercise event invariants, scarcity plugin behavior, and real station-map cache invalidation."""
import argparse
import csv
from contextlib import contextmanager
from math import dist, inf, isfinite
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from shapely.geometry import box

from allocation_api import ExternalAllocator
from core import Robot, Task
from inspection import InspectionFleet, inspection_route
from station_roadmap import StationRoadmap

ROOT = Path(__file__).resolve().parents[2]
OATH_PLUGIN = ROOT / 'practice/algorithms/oath.py'
OATH_SCARCITY_PLUGIN = ROOT / 'practice/algorithms/oath_scarcity.py'


@contextmanager
def with_plugin(fleet, plugin_path):
    with TemporaryDirectory() as tmp:
        alloc = ExternalAllocator(plugin_path, Path(tmp), 10.0,
                                  lambda: dict(fleet.snapshot(), api_version=1))
        fleet.allocator = alloc
        try:
            yield fleet
        finally:
            alloc.close()


def check_scarcity(graph, robots, tasks):
    fleet = InspectionFleet(graph, robots, tasks, mode='dijkstra_nearest')
    with with_plugin(fleet, OATH_SCARCITY_PLUGIN):
        fleet.paused = False
        fleet.allocate()
        first = fleet.next_job('robot')
        second = fleet.next_job('robot_2')
        assert first['task']['kind'] == 1 and second['task']['kind'] == 2

    # Run a separate scenario with exactly one special task. Complete B's
    # special lease while A is still busy and let allocation clear naturally.
    ordinary_tasks = [task for task in tasks if task.kind == 1]
    one_special = next(task for task in tasks if task.id == second['task']['id'])
    finishing_fleet = InspectionFleet(graph, robots, [*ordinary_tasks, one_special],
                                      mode='dijkstra_nearest')
    with with_plugin(finishing_fleet, OATH_SCARCITY_PLUGIN):
        finishing_fleet.paused = False
        finishing_fleet.allocate()
        assert finishing_fleet.next_job('robot')['task']['kind'] == 1
        special = finishing_fleet.next_job('robot_2')
        assert special['task']['kind'] == 2
        assert finishing_fleet.finish('robot_2', special['token'], 'succeeded', 'test fixture')
        finishing_fleet.allocate()
        assert finishing_fleet.next_job('robot_2')['task']['kind'] == 1

    # Simulate a pending exclusive task while only B remains.
    # The ordinary high-priority task still goes to B immediately.
    offline = InspectionFleet(graph, robots, tasks, mode='dijkstra_nearest')
    with with_plugin(offline, OATH_SCARCITY_PLUGIN):
        offline.paused = False
        offline.set_online('robot', False)
        ordinary = next(task for task in tasks if task.kind == 1)
        offline.set_priority(ordinary.id, 'high')
        offline.allocate()
        assert offline.next_job('robot_2')['task']['id'] == ordinary.id
        assert any(task.kind == 2 and offline.status[task.id] == 'pending' for task in tasks)

    # Online but disconnected fast robot also gives B an unpenalized fallback.
    unreachable = [Robot('robot', (1e4, 1e4), (1, 0), speed=.5), robots[1]]
    fallback = InspectionFleet(graph, unreachable, tasks, mode='dijkstra_nearest')
    with with_plugin(fallback, OATH_SCARCITY_PLUGIN):
        fallback.paused = False
        fallback.set_priority(ordinary.id, 'high')
        fallback.allocate()
        assert fallback.next_job('robot_2')['task']['id'] == ordinary.id
    print('Scarcity protection, homogeneous clusters, release, offline and unreachable fallback passed')


def check_recovery(source):
    resolution = .05
    occupancy = np.zeros((100, 100), dtype=np.int8)
    occupancy[:, :20] = 100
    occupancy[:, 80:] = -1
    occupancy[60, 49:51] = 100
    goal = (2.0, 2.0)
    graph = StationRoadmap(source, occupancy, resolution, (0., 0., 0.), [goal], .40, 400)
    start = (1.2, 2.0)
    assert not graph.point_allowed(start) and not graph.connectors(start)
    assert graph.distance(start, goal) == inf
    assert graph.robot_distance(goal, start) == inf
    assert not graph.recovery_visible((2.475, 2.8), (2.475, 3.2))
    vertex, approach = graph.recovery_start(start)
    assert approach == dist(start, graph.points[vertex]) and 0 < approach <= .8
    assert np.isclose(graph.robot_distance(start, goal),
                      approach + graph.distance(graph.points[vertex], goal))
    assert graph.recovery_start(start, max_radius=approach / 2) is None
    assert graph.recovery_start((1.2, 2.0), max_radius=0) is None
    for invalid in ((.975, 2.0), (4.025, 2.0), (-1.0, 2.0), (10., 10.)):
        assert graph.recovery_start(invalid) is None
        assert not isfinite(graph.robot_distance(invalid, goal))
    fleet = InspectionFleet(graph, [Robot('A', start, (1, 0), speed=.5)],
                            [Task('target', 1, goal)], mode='dijkstra_nearest')
    status = fleet.snapshot()['robots']['A']
    assert not status['graph_start'] and status['graph_snapped'] and status['snap_distance_m'] == approach
    fleet.paused = False
    fleet.allocate()
    assert fleet.next_job('A')['task']['id'] == 'target'
    assert np.isclose(fleet.latest['batches'][0]['estimated_seconds'],
                      graph.robot_distance(start, goal) / .5)
    assert any(e['event'] == 'graph_snap' and e['robot'] == 'A' for e in fleet.events)
    graph.add_obstacle(box(1.15, 1.95, 1.25, 2.05))
    assert graph.recovery_start(start) is None and graph.robot_distance(start, goal) == inf
    print('Robot-only recovery charges the approach and rejects occupied, unknown, far and blocked starts')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('evidence', type=Path)
    parser.add_argument('upstream', type=Path, nargs='?', default=None)
    args = parser.parse_args()
    source = (args.upstream / 'lmco/ltl_automaton_planner/ltl_automaton_planner') if args.upstream else None
    check_recovery(source)
    with (args.evidence / 'targets.csv').open() as stream:
        tasks = [Task(row['task'], 2 if row['type'] == 'special' else 1,
                      (float(row['x']), float(row['y']))) for row in csv.DictReader(stream)]
    points = [task.pickup for task in tasks]
    with np.load(args.evidence / 'occupancy.npz') as snapshot:
        graph = StationRoadmap(source, snapshot['occupancy'], float(snapshot['resolution']),
                               snapshot['origin'], points, .40, 2400)
    robots = [Robot('robot', (0., 0.), (1, 0), speed=.50),
              Robot('robot_2', (0., -2.), (1, 1), speed=.25)]
    check_scarcity(graph, robots, tasks)
    assert graph.distance(points[0], points[1]) < inf
    x, y = points[0]
    graph.add_obstacle(box(x - .2, y - .2, x + .2, y + .2))
    assert graph.distance(points[0], points[1]) == inf
    assert not graph.connectors(points[0]) and not graph.point_allowed(points[0])
    assert all(graph.visible(graph.points[a], graph.points[b]) for a, b in graph.edges)
    anchor = (points[1][0] + .1, points[1][1])
    assert graph.add_task_anchor(anchor) and graph.distance(anchor, points[1]) < inf
    print('Obstacle invalidated cached distances and eligibility; online anchor connected')

    robots = [Robot('A', points[2], (1, 0), speed=.50),
              Robot('B', points[3], (1, 1), speed=.25)]
    tasks = [Task('blocked', 1, points[0]), Task('special', 2, points[3]),
             Task('plain', 1, points[2]), Task('incompatible', 3, points[5])]
    fleet = InspectionFleet(graph, robots, tasks, mode='dijkstra_nearest')
    with with_plugin(fleet, OATH_PLUGIN):
        fleet.paused = False
        fleet.allocate()
        a, b = fleet.next_job('A'), fleet.next_job('B')
        assert a['task']['id'] == 'plain' and b['task']['id'] == 'special'
        assert fleet.status['blocked'] == 'blocked' and fleet.status['incompatible'] == 'impossible'
        fleet.add_task(Task('new', 1, anchor))
        fleet.set_priority('new', 'high')
        assert not fleet.finish('A', 'wrong token', 'failed')
        fleet.set_online('A', False)
        assert fleet.active['A'][1] == a['token']
        assert fleet.finish('A', a['token'], 'interrupted')
        assert not fleet.finish('A', a['token'], 'interrupted')
        assert fleet.finish('B', b['token'], 'succeeded', 'test fixture')
        fleet.allocate()
        retry = fleet.next_job('B')
        assert retry['task']['id'] == 'new'
        fleet.finish('B', retry['token'], 'succeeded', 'test fixture')
        fleet.allocate()
        claim = fleet.next_job('B')
        assert claim['task']['id'] == 'plain'
        # A is offline. B can retry a failed attempt under the same task ID with a new token.
        for expected in ('pending', 'pending', 'failed'):
            assert fleet.finish('B', claim['token'], 'failed')
            assert fleet.status['plain'] == expected
            fleet.allocate()
            next_claim = fleet.next_job('B')
            if expected == 'failed':
                assert next_claim is None
            else:
                assert next_claim['token'] != claim['token']
            claim = next_claim
    _, cost = inspection_route(robots[1], [Task('vehicle', 1, points[2])], graph.distance, 1)
    assert np.isclose(cost, graph.distance(robots[1].xy, points[2]) / .25)
    stranded = InspectionFleet(
        graph, [Robot('A', points[0], (1, 0)), robots[1]],
        [Task('ordinary', 1, points[4]), Task('special', 2, points[3], priority='high')],
        mode='dijkstra_nearest')
    with with_plugin(stranded, OATH_PLUGIN):
        stranded.paused = False
        stranded.allocate()
        assert stranded.next_job('B')['task']['id'] == 'special'
        assert not stranded.snapshot()['robots']['A']['graph_start']
        count = stranded.round
        for _ in range(5):
            stranded.allocate()
        assert stranded.round == count and stranded.status['ordinary'] == 'pending'
    print('Async tasks, priority, takeover, bounded retry, and no stranded empty rounds passed')

    from run_gazebo_dynamic import parse_costmaps
    probe_stdout = 'startup log\n{"robot":0,"robot_2":37}\n{malformed\ntrailing warning'
    assert parse_costmaps(probe_stdout) == {'robot': 0, 'robot_2': 37}
    print('Costmap JSON remains readable with trailing warnings')


if __name__ == '__main__':
    main()
