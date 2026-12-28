"""A map is a view of past simulation samples, never a second source of task completion."""
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from lab import execute, parser_for_lab
from trace_map import assemble, background, export_map, read_tracks


class TraceMapTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)

    def test_model_does_not_invent_aircraft_positions(self):
        args = parser_for_lab().parse_args(['run', 'air-ground', '--out', str(self.folder / 'model')])
        folder = execute(args, quiet=True)
        data = assemble(folder)
        self.assertEqual(set(data['tracks']), {'robot', 'robot_2'})
        self.assertIn('uav_1', data['names'])
        self.assertIn([2000, 'offline', 'robot_2', None], data['events'])
        self.assertTrue(any(e[1:] ==['interrupted', 'robot_2', 'P06'] for e in data['events']))
        self.assertFalse(any(e[1] == 'frame' for e in data['events']))
        self.assertEqual(data['events'][-1][0], data['end'])
        self.assertTrue(data['map'][3])
        self.assertIsNone(background(folder, 'unmatched', data['bounds']))
        self.assertFalse((folder / 'audit.json').exists())

    def test_time_origin_and_ground_truth_instead_of_estimated_position(self):
        (self.folder / 'trajectory.csv').write_text(
            'sim_s,robot,x,y\n8,robot,0,0\n9,robot,0,1\n10.5,robot,1,1\n12,robot,2,2\n')
        flight = self.folder / 'flight'
        flight.mkdir()
        with (flight / 'telemetry.jsonl').open('w') as log:
            for stamp, pos in [(10., None), (10.2, [4, 2, 3.125]), (12., [0, 0, 0])]:
                log.write(json.dumps(dict(sim_s=stamp, phase='outbound', profile='gazebo',
                                          xy=[1, 1], z=8, truth_xyz=pos)) + '\n')
        state = dict(flight={'profile': 'gazebo'}, robots={'robot': {}, 'uav_1': {}})
        series = read_tracks(self.folder, state, 10, 1000)
        self.assertEqual(series['robot'], [[-1000, 0., 1.], [500, 1., 1.]])
        self.assertEqual(series['uav_1'], [[200, 4., 2., 3.125, 'outbound']])

    def test_reject_field_and_missing_trace(self):
        (self.folder / 'status.json').write_text('{"source":"field"}')
        (self.folder / 'run.json').write_text('{}')
        with self.assertRaisesRegex(ValueError, '仿真'):
            assemble(self.folder)
        with self.assertRaisesRegex(ValueError, '原始实验'):
            read_tracks(self.folder, {'robots': {}}, 0, 1000)

    def test_labels_stay_inert_and_export_does_not_overwrite(self):
        out = self.folder / 'sample.html'
        fake = dict(title='</script><b>abc</b>&')
        with patch('trace_map.assemble', return_value=fake):
            export_map(self.folder, out)
            with self.assertRaises(FileExistsError):
                export_map(self.folder, out)
            with self.assertRaises(ValueError):
                export_map(self.folder, self.folder / 'status.json')
        text = out.read_text()
        self.assertNotIn(fake['title'], text)
        self.assertIn(r'\u003c/script\u003e', text)
        self.assertNotIn('__TRACE_JSON__', text)
