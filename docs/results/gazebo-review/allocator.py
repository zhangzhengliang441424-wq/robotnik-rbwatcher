"""Independent one-step minimum-time matching example. No ROS, OATH or PX4 imports."""
from scipy.optimize import linear_sum_assignment


def allocate(snapshot):
    if snapshot['api_version'] != 1:
        raise ValueError('Unsupported inspection platform API')
    robots = sorted(snapshot['costs'])
    tasks = sorted(snapshot['eligible_tasks'])
    costs = [snapshot['costs'][name]['first_s'] for name in robots]
    # One dummy column per vehicle makes partial assignments feasible.
    # Prioritize cardinality, then priority class, then total estimated travel time.
    size = min(len(robots), len(tasks))
    scale = 1 + size * max((v for row in costs for v in row.values() if v is not None), default=0.)
    penalty = {'high': 0, 'normal': size + 1, 'low': size + 2}
    idle = (size + 1) * (size + 3) * scale
    matrix = []
    for row in costs:
        scores = [row[t] + penalty[snapshot['tasks'][t]['priority']] * scale
                  if row[t] is not None else float('inf') for t in tasks]
        matrix.append(scores + [idle] * len(robots))
    rows, columns = linear_sum_assignment(matrix)
    return {robots[i]: [tasks[j]] for i, j in zip(rows, columns) if j < len(tasks)}
