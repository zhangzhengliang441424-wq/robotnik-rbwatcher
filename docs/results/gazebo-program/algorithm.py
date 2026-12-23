"""Gazebo-only example. Use sensor files after each verified visit. No control API here."""
import json
from pathlib import Path

from PIL import Image, ImageStat


def priority(path):
    # A teaching heuristic, not a calibrated image-quality or equipment-fault detector.
    with Image.open(path) as frame:
        contrast = ImageStat.Stat(frame.convert('L')).stddev[0]
    value = 'high' if contrast < 45. else 'normal'
    print(f'{path.name} contrast={contrast:.2f} review_priority={value}', flush=True)
    return value


def decide(snapshot):
    if snapshot['api_version'] != 1 or snapshot.get('flight', {}).get('profile') != 'gazebo':
        raise ValueError('Use the review scenario with the shared Gazebo camera')
    done, tasks = snapshot['evidence'], snapshot['tasks']
    if 'G08' in done and 'A08' not in tasks:
        return {'operation': 'add_task',
                'data': {'id': 'A08', 'type': 'aerial', 'site': 'N08', 'review_of': 'G08',
                         'priority': priority(Path(done['G08']))}}
    if 'A08' in done and 'R08' not in tasks:
        proof = Path(done['A08'])
        observation = json.loads(proof.read_text())
        if observation['review_of'] == 'G08' and observation['site'] == 'N08' and observation['landed']:
            return {'operation': 'add_task',
                    'data': {'id': 'R08', 'type': 'special', 'xy': [-3.8, -5.8],
                             'review_of': 'A08', 'priority': priority(proof.with_name('frame.png'))}}
    return None
