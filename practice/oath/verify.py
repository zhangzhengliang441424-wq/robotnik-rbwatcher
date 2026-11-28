"""Validate phase-one recorded artifacts using the original map and inputs."""
import argparse
import csv
import json
from math import isclose
from pathlib import Path

import numpy as np

from run import load_scenario


def read(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def verify(out, reference):
    config = reference / 'lmco/ltl_automaton_planner/config/Task_Points.yaml'
    official_table = config.parent.parent / 'ltl_automaton_planner/multi_source_dijkstra_distances.csv'
    expected = {frozenset((row['from'], row['to'])): float(row['distance'])
                for row in read(official_table)}
    variants = ('official-upstream', 'official-paper', 'two-paper')
    for variant in variants:
        folder = out / variant
        result = json.loads((folder / 'result.json').read_text())
        theta, epsilon = result['theta'], result['epsilon']
        tasks, robots = load_scenario(config, result['scenario'])
        caps = {robot.id: robot for robot in robots}
        matrix_rows = read(folder / 'distances.csv')
        keys = [row['source'] for row in matrix_rows]
        matrix = np.asarray([[float(row[label]) for label in keys] for row in matrix_rows])
        assert np.isfinite(matrix).all() and np.allclose(matrix, matrix.T)
        assert np.count_nonzero(np.diagonal(matrix)) == 0
        if result['scenario'] == 'official':
            actual = {frozenset((row['from'], row['to'])): float(row['distance'])
                      for row in read(folder / 'upstream_solver_distances.csv')}
            assert actual == expected
        for bid in read(folder / 'bids.csv'):
            counts = np.asarray(json.loads(bid['N']))
            psi = np.asarray(json.loads(bid['psi']))
            cap = np.asarray(caps[bid['robot']].capability)
            gamma = float(bid['gamma'])
            assert np.array_equal(counts, np.bincount(
                [tasks[label].kind - 1 for label in bid['members'].split()], minlength=len(cap)))
            assert np.allclose(psi, (counts + theta) / (sum(counts) + len(counts) * theta))
            assert isclose(gamma, np.dot(psi, cap / sum(cap)))
            score = float(bid['score'])
            if np.dot(counts, cap) == 0:
                assert not score
            else:
                assert isclose(score, (float(bid['delta']) / caps[bid['robot']].speed + epsilon) / gamma)
        pending = set(tasks)
        over_capacity = 0
        for assignment in read(folder / 'assignments.csv'):
            robot = caps[assignment['robot']]
            carried, delivered = set(), set()
            route = json.loads(assignment['route'])
            peak = 0
            for action, label in route:
                if action == 'pickup':
                    assert label in pending and robot.capability[tasks[label].kind - 1] == 1
                    pending.remove(label)
                    carried.add(label)
                else:
                    assert action == 'delivery'
                    carried.remove(label)
                    delivered.add(label)
                peak = max(peak, len(carried))
                assert peak <= robot.capacity
            assert not carried and delivered == set(assignment['chosen'].split())
            assert peak == int(assignment['peak_load'])
            if result['mode'] == 'paper':
                assert len(delivered) <= result['max_batch']
            over_capacity += len(delivered) > robot.capacity
        assert not pending and result['completed'] == len(tasks)
        rounds = read(folder / 'rounds.csv')
        assert any(len(r['bidders'].split()) == 1 and len(r['active'].split()) >= 2
                   and float(r['virtual_time']) > 0 for r in rounds)
        print(f'{variant}: {len(tasks)} completed, {len(rounds)} rounds, '
              f'{over_capacity} batches exceed peak load by sequential deliveries')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', type=Path)
    parser.add_argument('upstream', type=Path)
    args = parser.parse_args()
    verify(args.results, args.upstream)
