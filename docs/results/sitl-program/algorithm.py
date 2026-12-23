"""A one-visit task program for the companion. Only the operator selects the field site."""


def decide(snapshot):
    if snapshot['api_version'] != 1:
        raise ValueError('Unsupported inspection platform API')
    aircraft = snapshot['robots'].get('uav_1')
    plan = snapshot.get('flight')
    if not aircraft or not plan or not aircraft['ready'] or aircraft['phase'] != 'idle':
        return None
    if any(t['kind'] == 3 for t in snapshot['tasks'].values()):
        return None
    # Simulation exercises an example view. A field visit has no default or fallback.
    if plan['profile'] == 'field':
        site = plan.get('permit')
    elif plan['profile'] in ('model', 'sitl', 'gazebo'):
        site = 'N08'
    else:
        return None
    if not site or site not in plan['sites']:
        return None
    return {'operation': 'add_task',
            'data': {'id': 'one_view', 'type': 'aerial', 'site': site}}
