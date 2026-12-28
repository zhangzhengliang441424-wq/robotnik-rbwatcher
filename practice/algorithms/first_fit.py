"""Small teaching baseline. In ID order each free vehicle takes its first feasible task."""


def allocate(snapshot):
    if snapshot['api_version'] != 1:
        raise ValueError('Unsupported platform API')
    remaining = list(snapshot['eligible_tasks'])
    routes = {}
    for name in sorted(snapshot['costs']):
        first = snapshot['costs'][name]['first_s']
        for task in remaining:
            if first[task] is not None:
                routes[name] = [task]
                remaining.remove(task)
                break
    return routes
