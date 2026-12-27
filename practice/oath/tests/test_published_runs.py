"""Keep the published trials independently checkable after an ordinary git clone."""
import json
import unittest

from check_live import audit
from prepare_station import ROOT

REVIEW = ('G08', 'L01', 'A08', 'R08')
PAIRED = ('G08', 'L01', 'AIR_L01')
DYNAMIC = (*(f'P{i:02}' for i in range(1, 9)), 'D01', 'A01', 'A08')
TRIALS = {
    'gazebo-review': REVIEW,
    'gazebo-program': REVIEW,
    'gazebo-dynamic': DYNAMIC,
    'sitl-program': ('G08', 'L01', 'one_view'),
    'localization/truth': PAIRED,
    'localization/amcl': PAIRED,
    'paired-selection': PAIRED,
}


class PublishedRuns(unittest.TestCase):
    def test_portable_trials_and_recorded_outcomes(self):
        results = ROOT / 'docs/results'
        for name, labels in TRIALS.items():
            with self.subTest(trial=name):
                folder = results / name
                self.assertTrue((folder / 'archive.json').is_file())
                actual = audit(folder, expected=labels, require_concurrent=True, write=False)
                saved = json.loads((folder / 'audit.json').read_text())
                for key in ('source', 'tasks', 'completed', 'event_counts', 'concurrent_dispatches', 'flights'):
                    self.assertEqual(actual[key], saved[key])
                self.assertEqual(actual['completed'], len(labels))
                self.assertEqual(actual['event_counts'].get('interrupted', 0), int(name == 'gazebo-dynamic'))
                profile = 'sitl' if name == 'sitl-program' else 'gazebo'
                self.assertEqual([flight['profile'] for flight in actual['flights']],
                                 [profile] * (2 if name == 'gazebo-dynamic' else 1))
