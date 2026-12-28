"""Prefer a feasible aircraft for interchangeable goals, then minimize each first leg."""
def allocate(snapshot):
    remaining = set(snapshot['eligible_tasks'])
    robots = snapshot['robots']
    routes = {}
    for name in sorted(snapshot['costs'], key=lambda k: (robots[k]['mobility'] != 'air', k)):
        costs = snapshot['costs'][name]['first_s']
        valid = [key for key in remaining if costs[key] is not None]
        if valid:
            target = min(valid, key=lambda k: (costs[k], k))
            routes[name] = [target]
            remaining.remove(target)
    return routes
