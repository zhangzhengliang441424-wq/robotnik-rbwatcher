"""Station graph primitives for experiments without the reference OATH checkout."""
from heapq import heappop, heappush
from math import inf

import numpy as np
from scipy.stats import qmc


def sample_cells(allowed, bounds, count, seed):
    """Uniform scrambled Halton sampling within the connected clearance mask."""
    left, bottom, right, top = bounds
    sequence = qmc.Halton(d=2, scramble=True, seed=seed)
    points = qmc.scale(sequence.random(count * 30), (left, bottom), (right, top))
    cols, rows = np.floor(points).astype(int).T
    return points[allowed[rows, cols]][:count]


def shortest_paths(graph, start):
    costs, previous = [inf] * len(graph), [None] * len(graph)
    costs[start] = 0.
    queue = [(0., start)]
    while queue:
        cost, vertex = heappop(queue)
        if cost > costs[vertex]:
            continue
        for neighbor, weight in graph[vertex]:
            candidate = cost + weight
            if candidate < costs[neighbor]:
                costs[neighbor] = candidate
                previous[neighbor] = vertex
                heappush(queue, (candidate, neighbor))
    return costs, previous
