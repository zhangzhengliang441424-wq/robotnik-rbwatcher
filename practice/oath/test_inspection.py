"""Exercise event invariants and real station-map cache invalidation."""
import argparse
import csv
from math import inf
from pathlib import Path

import numpy as np
from shapely.geometry import box

from core import Robot, Task
from inspection import InspectionFleet, inspection_route
from station_roadmap import StationRoadmap


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('evidence', type=Path)
    parser.add_argument('upstream', type=Path)
    args = parser.parse_args()
    source = args.upstream / 'lmco/ltl_automaton_planner/ltl_automaton_planner'
    with (args.evidence / 'targets.csv').open() as stream:
        points = [(float(row['x']), float(row['y'])) for row in csv.DictReader(stream)]
    with np.load(args.evidence / 'occupancy.npz') as snapshot:
        graph = StationRoadmap(source, snapshot['occupancy'], float(snapshot['resolution']),
                               snapshot['origin'], points, .40, 2400)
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
    fleet = InspectionFleet(graph, robots, tasks, source / 'nodes/taskassign_cluster_node.py')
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
        source / 'nodes/taskassign_cluster_node.py')
    stranded.paused = False
    stranded.allocate()
    assert stranded.next_job('B')['task']['id'] == 'special'
    assert not stranded.snapshot()['robots']['A']['graph_start']
    count = stranded.round
    for _ in range(5):
        stranded.allocate()
    assert stranded.round == count and stranded.status['ordinary'] == 'pending'
    print('Async tasks, priority, takeover, bounded retry, and no stranded empty rounds passed')


if __name__ == '__main__':
    main()
