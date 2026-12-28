"""Read the published PX4 records directly. No simulator, flight hardware or task planner."""
import csv
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

from practice.drone.client import ROOT
from practice.drone.records import archive, check
from practice.drone.track import samples

STATION = ROOT / 'docs/results/drone-station'
SIH = ROOT / 'docs/results/drone-sih'


class ArchiveTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.directory = self.root / 'copy'

    def test_published_px4_runs_have_distinct_sensors(self):
        station = check(STATION, ['N08', 'N01'])
        self.assertEqual(station, json.loads((STATION / 'audit.json').read_text()))
        self.assertEqual([flight['armed'] for flight in station['flights']], [False, False])
        self.assertEqual(len({flight['frame'] for flight in station['flights']}), 2)
        sih = check(SIH, ['N01'])
        self.assertNotIn('frame', sih['flights'][0])
        with self.assertRaises(ValueError):
            archive(SIH, self.directory, track=True)
        self.assertFalse(self.directory.exists())

    def test_check_rejects_changed_image_or_summary(self):
        audit = archive(STATION, self.directory)
        summary = self.directory / 'audit.json'
        summary.write_text('{}')
        with self.assertRaisesRegex(ValueError, '摘要'):
            check(self.directory)
        summary.write_text(json.dumps(audit))
        image = self.directory / audit['flights'][0]['frame']
        with image.open('ab') as stream:
            stream.write(b'changed')
        with self.assertRaisesRegex(ValueError, 'hash mismatch'):
            check(self.directory)

    def test_no_success_from_wrong_order_or_incomplete_receipt(self):
        archive(STATION, self.directory)
        with self.assertRaisesRegex(ValueError, '顺序'):
            check(self.directory, ['N01', 'N08'])
        events = self.directory / 'events.jsonl'
        rows = events.read_text().splitlines()
        for modified in (rows[:-1], [rows[0], *rows], [rows[0], rows[3]], [*rows, *rows]):
            events.write_text('\n'.join(modified) + '\n')
            with self.assertRaises(ValueError):
                check(self.directory)

    def test_portable_track_recreates_published_plot(self):
        audit = archive(STATION, self.directory)
        trace = self.directory / 'flight/telemetry.jsonl'
        with (STATION / 'track.csv').open() as source, trace.open('x') as dest:
            for item in csv.DictReader(source):
                proof = audit['flights'][int(item['flight']) - 1]
                self.assertEqual((proof['site'], proof['token']), (item['site'], item['token']))
                record = dict(token=proof['token'], phase=item['phase'], sim_s=float(item['sim_s']),
                              battery_pct=int(item['battery_pct']), armed=bool(int(item['armed'])),
                              xy=[float(item[k]) for k in ('x_m', 'y_m')], z=float(item['z_m']),
                              truth_xyz=[float(item[f'truth_{axis}_m']) for axis in 'xyz'])
                if item['phase'] == 'idle':
                    record.update(token=None, result=dict(token=proof['token']))
                dest.write(json.dumps(record) + '\n')
        target = self.root / 'plot'
        archive(self.directory, target, track=True)
        ElementTree.parse(target / 'track.svg')
        for file in ('track.svg', 'track.csv'):
            self.assertEqual((target / file).read_bytes(), (STATION / file).read_bytes())
        rows = trace.read_text().splitlines()
        trace.write_text('\n'.join(rows[:10] + rows[22:]))
        with self.assertRaisesRegex(ValueError, '空档'):
            samples(self.directory, audit)

    def test_two_ground_robots_and_x500_on_the_same_clock(self):
        for name in ('ros-ground', 'ros-airborne'):
            report = json.loads((STATION / f'{name}.json').read_text())
            for topic in ('/robot/robotnik_base_control/odom', '/robot_2/robotnik_base_control/odom',
                          '/uav_1/camera/image_raw', '/uav_1/ground_truth/pose'):
                self.assertGreaterEqual(report['received'][topic], 3)
            times = list(report['last_sim_s'].values())
            self.assertLess(max(times) - min(times), .5)
            pose = report['samples']['/uav_1/ground_truth/pose']
            self.assertEqual(pose['frame'], 'robot_map')
            self.assertAlmostEqual(pose['xyz'][2], 0 if name == 'ros-ground' else 11, delta=.5)
