"""Example algorithm for station-coop.csv. Use with the station model, SIH or Gazebo."""
import json
from pathlib import Path


def decide(snapshot):
    """Return one task proposal, or None to wait for the next observation."""
    if snapshot['api_version'] != 1 or snapshot.get('flight', {}).get('profile') not in ('sitl', 'gazebo', 'model'):
        return
    tasks, proofs = snapshot['tasks'], snapshot['evidence']
    # Replace this rule with your image model. proofs['G08'] is a PNG in ROS,
    # or an explicitly marked route receipt in the kinematic replay.
    if 'G08' in proofs and 'A08' not in tasks:
        site = snapshot['flight']['sites'].get('N08')
        if site and site['equipment'] == tasks['G08']['equipment']:
            return {'operation': 'add_task',
                    'data': {'id': 'A08', 'type': 'aerial', 'site': 'N08',
                             'priority': 'high', 'review_of': 'G08'}}
    if 'A08' in proofs and 'R08' not in tasks:
        report = json.loads(Path(proofs['A08']).read_text())
        if report['landed'] and report['site'] == 'N08' and report['review_of'] == 'G08':
            # A different, known ground viewpoint on the same equipment.
            return {'operation': 'add_task',
                    'data': {'id': 'R08', 'type': 'special', 'xy': [-3.8, -5.8],
                             'priority': 'high', 'review_of': 'A08'}}
