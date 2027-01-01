"""Tests for neutral deterministic GridNavigation, pluggable estimators, and raw map passthrough."""
import csv
import json
import unittest
from math import dist, inf, isfinite
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from shapely.geometry import box

from archive import archive
from check_live import audit
from comparison import batch, measure
from gazebo.trial import bridge_command
from grid_world import GridNavigation
from lab import execute, parser_for_lab, setup
from model_air import ModelAircraft
from prepare_station import CACHE, ROOT
from program import install
from session import Experiment

MATCHING = ROOT / 'practice/algorithms/matching.py'
OATH_ALLOC = ROOT / 'practice/algorithms/oath.py'
HALTON_EST = ROOT / 'practice/estimators/halton_oath.py'
DEMO_REGRET = ROOT / 'practice/algorithms/demo_regret_auction.py'
DEMO_CLEARANCE = ROOT / 'practice/estimators/demo_clearance_astar.py'


class EstimatorAndGridWorldTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def args(self, *cli):
        return parser_for_lab().parse_args([*map(str, cli)])

    def test_grid_world_recovery_visibility_and_obstacle(self):
        res = 0.05
        occ = np.zeros((100, 100), dtype=np.int8)
        occ[:, :20] = 100
        occ[:, 80:] = -1
        occ[60, 49:51] = 100
        goal = (2.0, 2.0)
        world = GridNavigation(occ, res, (0., 0., 0.), [goal], 0.40)
        start = (1.2, 2.0)
        self.assertFalse(world.point_allowed(start))
        self.assertEqual(world.connectors(start), [])
        self.assertEqual(world.distance(start, goal), inf)
        self.assertFalse(world.recovery_visible((2.475, 2.8), (2.475, 3.2)))
        rec = world.recovery_start(start)
        self.assertIsNotNone(rec)
        vertex, approach = rec
        self.assertGreater(approach, 0.0)
        self.assertLessEqual(approach, 0.8)
        self.assertAlmostEqual(world.robot_distance(start, goal),
                               approach + world.distance(world.node_point(vertex), goal), places=6)
        self.assertIsNone(world.recovery_start(start, max_radius=approach / 2))
        for invalid in ((0.975, 2.0), (4.025, 2.0), (-1.0, 2.0), (10.0, 10.0)):
            self.assertIsNone(world.recovery_start(invalid))
            self.assertFalse(isfinite(world.robot_distance(invalid, goal)))
        path = world.shortest_path(start, goal)
        self.assertEqual(path[-1], goal)
        world.add_obstacle(box(1.15, 1.95, 1.25, 2.05))
        self.assertIsNone(world.recovery_start(start))
        self.assertEqual(world.robot_distance(start, goal), inf)

    def test_grid_world_is_deterministic_on_station_map(self):
        with np.load(CACHE / 'occupancy.npz', allow_pickle=False) as snap:
            occ, res, origin = snap['occupancy'], float(snap['resolution']), snap['origin']
        with (ROOT / 'practice/oath/fixtures/station-eight.csv').open() as stream:
            pts = [(float(r['x']), float(r['y'])) for r in csv.DictReader(stream)]
        g1 = GridNavigation(occ, res, origin, pts, 0.40, map_path=CACHE / 'occupancy.npz')
        g2 = GridNavigation(occ, res, origin, pts, 0.40, map_path=CACHE / 'occupancy.npz')
        for a in pts[:4]:
            for b in pts[:4]:
                d1, d2 = g1.distance(a, b), g2.distance(a, b)
                self.assertEqual(d1, d2)
                self.assertGreaterEqual(d1, dist(a, b) - 1e-7)
                if a != b:
                    path = g1.shortest_path(a, b)
                    prev = a
                    for wp in path:
                        self.assertTrue(g1.visible(prev, wp))
                        prev = wp
                    self.assertEqual(prev, b)

    def test_default_euclidean_estimator_and_raw_map_passthrough(self):
        plugin = self.root / 'map_reader.py'
        plugin.write_text(
            'import numpy as np\n'
            'def allocate(s):\n'
            '    assert s["api_version"] == 1\n'
            '    assert s["estimator"]["name"] == "euclidean"\n'
            '    assert s["costs"] == s["euclidean_costs"]\n'
            '    meta = s["map"]\n'
            '    with np.load(meta["path"], allow_pickle=False) as snap:\n'
            '        assert snap["occupancy"].ndim == 2\n'
            '        assert float(snap["resolution"]) == meta["resolution"]\n'
            '    out = {}\n'
            '    used = set()\n'
            '    for r, tbl in s["costs"].items():\n'
            '        cands = [(v, t) for t, v in tbl["first_s"].items() if v is not None and t not in used]\n'
            '        if cands:\n'
            '            tid = min(cands)[1]\n'
            '            out[r] = [tid]\n'
            '            used.add(tid)\n'
            '    return out\n'
        )
        run42 = execute(self.args('run', 'choice', '--allocator', plugin, '--seed', '42',
                                  '--out', self.root / 'seed42'), quiet=True)
        run99 = execute(self.args('run', 'choice', '--allocator', plugin, '--seed', '99',
                                  '--out', self.root / 'seed99'), quiet=True)
        m42, m99 = measure(run42), measure(run99)
        self.assertEqual(m42['estimator_name'], 'euclidean')
        self.assertEqual(m42['estimator_preprocess_ms'], 0.0)
        # Neutral deterministic grid execution world must not jitter with seed.
        self.assertEqual(m42['sim_s'], m99['sim_s'])
        self.assertEqual(m42['ground_m'], m99['ground_m'])
        manifest = json.loads((run42 / 'run.json').read_text())
        self.assertEqual(manifest['world'], 'grid')
        self.assertEqual(manifest['estimator'], 'euclidean')
        self.assertIsNone(manifest['estimator_sha256'])

    def test_orthogonal_ablation_batch_across_euclidean_grid_and_halton_oath(self):
        out = self.root / 'ablation'
        args = self.args('batch', 'choice', '--out', out,
                         '--estimators', 'euclidean', 'grid', 'halton_oath',
                         '--allocator', MATCHING, '--allocator', OATH_ALLOC,
                         '--seeds', '42')
        batch(args, execute, out)
        rows = json.loads((out / 'summary.json').read_text())
        self.assertEqual(len(rows), 6)
        self.assertTrue(all(r['verified'] for r in rows))
        # All 6 (estimator x allocator) pairs share the exact same neutral world controls!
        self.assertEqual(len({r['group'] for r in rows}), 1)
        by_est = {r['estimator_name']: r for r in rows}
        self.assertEqual(set(by_est), {'euclidean', 'grid', 'halton_oath'})
        self.assertEqual(by_est['euclidean']['estimator_preprocess_ms'], 0.0)
        self.assertGreater(by_est['grid']['estimator_preprocess_ms'], 0.0)
        self.assertGreater(by_est['halton_oath']['estimator_preprocess_ms'], 0.0)
        report_html = (out / 'report.html').read_text()
        self.assertIn('预处理 / 毫秒', report_html)
        self.assertIn('halton_oath', report_html)

    def test_external_estimator_archive_tamper_and_obstacle_rebuild(self):
        args = self.args('run', 'choice', '--estimator', 'halton_oath',
                         '--allocator', OATH_ALLOC, '--out', self.root / 'halton-run')
        run = execute(args, quiet=True)
        bundle = self.root / 'halton-archive'
        archive(run, bundle)
        self.assertTrue((bundle / 'estimator.py').is_file())
        self.assertEqual(audit(bundle, write=False)['completed'], 2)
        # Tampering with archived estimator.py must fail audit.
        (bundle / 'estimator.py').chmod(0o644)
        (bundle / 'estimator.py').write_text('# tampered\n')
        with self.assertRaisesRegex(ValueError, 'Archived file changed|Changed estimator.py'):
            audit(bundle, write=False)

        # Verify dynamic obstacle updates estimator roadmap revision cleanly.
        obs_args = self.args('run', 'ground', '--estimator', 'halton_oath',
                             '--out', self.root / 'obs-run')
        _, plan = setup(obs_args)
        with Experiment(obs_args, plan=plan, source='model', executor=ModelAircraft) as exp:
            before = exp.command('roadmap', {})
            self.assertGreaterEqual(len(before['nodes']), 2400)
            self.assertGreater(len(before['edges']), 1000)
            target = next(iter(exp.fleet.tasks.values())).pickup
            exp.command('inject_obstacle', {'xy': list(target), 'size': [0.4, 0.4], 'name': 'blk'})
            after = exp.command('roadmap', {})
            self.assertEqual(after['revision'], 1)
            self.assertLess(len(after['edges']), len(before['edges']))

    def test_install_estimator_by_sha256_and_gazebo_bridge_forward(self):
        digest = install(HALTON_EST, self.root / 'installed')
        self.assertEqual(len(digest), 64)
        for est in ('euclidean', 'grid', 'halton_oath'):
            gz_args = self.args('run', 'air-ground', '--backend', 'gazebo', '--estimator', est,
                                '--allocator', MATCHING)
            _, plan = setup(gz_args)
            cmd = bridge_command(gz_args, 'trial', plan)
            self.assertIn('--estimator', cmd)
            self.assertEqual(cmd[cmd.index('--estimator') + 1], est)

    def test_neutral_and_clearance_estimators_emit_empty_roadmap(self):
        for spec, expected_name in ((None, 'euclidean'), ('grid', 'grid'), (DEMO_CLEARANCE, 'demo_clearance_astar')):
            with self.subTest(estimator=expected_name):
                extra = () if spec is None else ('--estimator', spec)
                args = self.args('run', 'choice', '--out', self.root / f'roadmap-{expected_name}', *extra)
                _, plan = setup(args)
                with Experiment(args, plan=plan, source='model', executor=ModelAircraft) as exp:
                    roadmap = exp.command('roadmap', {})
                self.assertEqual(roadmap['nodes'], [])
                self.assertEqual(roadmap['edges'], [])
                self.assertEqual(roadmap['estimator'], expected_name)

    def test_demo_plugins_expose_stems_and_pass_audit(self):
        inspect_args = self.args('run', 'choice', '--estimator', DEMO_CLEARANCE,
                                 '--allocator', DEMO_REGRET, '--out', self.root / 'demo-inspect')
        _, plan = setup(inspect_args)
        with Experiment(inspect_args, plan=plan, source='model', executor=ModelAircraft) as exp:
            self.assertEqual(exp.allocator.status()['name'], 'demo_regret_auction')
            snap = exp.snapshot()
            self.assertEqual(snap['allocator']['name'], 'demo_regret_auction')
            self.assertEqual(snap['estimator']['name'], 'demo_clearance_astar')

        run = execute(self.args('run', 'choice', '--estimator', DEMO_CLEARANCE,
                                '--allocator', DEMO_REGRET, '--out', self.root / 'demo-run'), quiet=True)
        status = json.loads((run / 'status.json').read_text())
        self.assertEqual(status['allocator']['name'], 'demo_regret_auction')
        self.assertEqual(status['estimator']['name'], 'demo_clearance_astar')
        self.assertEqual(audit(run, write=False)['completed'], 2)
        metrics = measure(run)
        self.assertEqual(metrics['estimator_name'], 'demo_clearance_astar')
        self.assertGreater(metrics['estimator_preprocess_ms'], 0.0)
