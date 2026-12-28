"""Batch declarations are data. A preview has no file, program or flight side effects."""
import unittest
from contextlib import redirect_stdout
from dataclasses import replace
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock

from batch_plan import BatchPlan
from comparison import batch
from lab import parser_for_lab
from scenario import EXPERIMENTS

EXAMPLE = EXPERIMENTS / 'batches/three.yaml'


class BatchPlanTests(unittest.TestCase):
    def args(self, *args):
        return parser_for_lab().parse_args(['batch', *map(str, args)])

    def test_file_and_old_flags_describe_the_same_12_trials(self):
        plan = BatchPlan.load(self.args('--config', EXAMPLE))
        oath_plugin = EXPERIMENTS.parent / 'algorithms/oath.py'
        explicit = BatchPlan.load(self.args('ground', 'air-ground', '--modes', 'euclid_nearest', 'dijkstra_nearest',
                                            '--allocator', oath_plugin, '--seeds', 42, 43))
        self.assertEqual(plan, explicit)
        self.assertEqual(plan.describe()['trials'], 12)
        self.assertEqual(plan.describe()['decision_timeout_s'], 5.)
        self.assertEqual(len(plan.describe()['software']['code_sha256']), 64)
        self.assertEqual(BatchPlan.load(self.args('ground')).seeds, (42,))
        self.assertEqual([m[0] for m in BatchPlan.load(self.args('ground')).methods],
                         ['euclid_nearest', 'dijkstra_nearest'])

    def test_allocator_only_batch_does_not_inject_baseline_modes(self):
        with TemporaryDirectory() as path:
            a = Path(path) / 'a.py'
            b = Path(path) / 'b.py'
            a.write_text('def allocate(snapshot): return {}\n')
            b.write_text('def allocate(snapshot): return {"robot": []}\n')
            plan = BatchPlan.load(self.args('choice', '--allocator', a, '--allocator', b))
            self.assertEqual([m[0] for m in plan.methods], ['external', 'external'])
            self.assertEqual(plan.describe()['trials'], 2)

    def test_zero_decision_timeout_allowed_only_on_model_backend(self):
        plan = BatchPlan.load(self.args('choice', '--decision-timeout', '0'))
        self.assertEqual(plan.decision_timeout, 0.)
        self.assertEqual(plan.describe()['decision_timeout_s'], 0.)
        for backend in ('sitl', 'gazebo'):
            with self.subTest(backend=backend), self.assertRaises(ValueError):
                BatchPlan.load(self.args('air-ground', '--backend', backend, '--decision-timeout', '0'))

    def test_outage_experiment_changes_only_vehicle_availability(self):
        plan = BatchPlan.load(self.args('--config', EXPERIMENTS / 'batches/outage.yaml'))
        self.assertEqual(plan.describe()['trials'], 120)
        normal, interrupted = plan.cases
        changes = [e for e in interrupted.events if e['operation'] in ('offline', 'online')]
        self.assertEqual(changes, [
            dict(at=2, operation='offline', data=dict(robot='robot_2')),
            dict(at=8, operation='online', data=dict(robot='robot_2')),
        ])
        common = tuple(e for e in interrupted.events if e not in changes)
        self.assertEqual(replace(interrupted, name=normal.name, file=normal.file, events=common), normal)

    def test_gazebo_localization_in_file_and_overrides(self):
        self.assertIsNone(BatchPlan.load(self.args('ground')).localization)
        self.assertEqual(BatchPlan.load(self.args('ground', '--backend', 'gazebo')).localization, 'truth')
        self.assertEqual(BatchPlan.load(self.args('ground', '--backend', 'gazebo')).arrival, 'position')
        with self.assertRaisesRegex(ValueError, 'Gazebo'):
            BatchPlan.load(self.args('ground', '--arrival', 'pose'))
        with TemporaryDirectory() as path:
            config = Path(path) / 'bench.yaml'
            text = (f'version: 1\ncases: [{EXPERIMENTS / "ground.yaml"}]\nmodes: [oath]\n'
                    'seeds: [42]\nbackend: gazebo\nlocalization: amcl\narrival: pose\n')
            config.write_text(text)
            plan = BatchPlan.load(self.args('--config', config))
            self.assertEqual(plan.describe()['localization'], 'amcl')
            self.assertEqual(plan.describe()['arrival'], 'pose')
            override = BatchPlan.load(self.args('--config', config, '--localization', 'truth', '--arrival', 'position'))
            self.assertEqual(override.arrival, 'position')
            self.assertEqual(override.localization, 'truth')
            with self.assertRaisesRegex(ValueError, 'Gazebo'):
                BatchPlan.load(self.args('--config', config, '--backend', 'model'))
            config.write_text(text.replace('pose', 'typo'))
            with self.assertRaisesRegex(ValueError, 'Gazebo'):
                BatchPlan.load(self.args('--config', config))
            config.write_text(text.replace('amcl', 'typo'))
            with self.assertRaisesRegex(ValueError, 'Gazebo'):
                BatchPlan.load(self.args('--config', config))

    def test_preview_overrides_file_and_never_imports_plugin(self):
        with TemporaryDirectory() as path:
            allocator = Path(path) / 'mock.py'
            allocator.write_text("raise RuntimeError('do not import')\ndef allocate(snapshot): return {}")
            args = self.args('--config', EXAMPLE, '--backend', 'gazebo', '--seeds', 59,
                             '--modes', 'oath', '--max-batch', 2, '--allocator', allocator, '--dry-run')
            plan = BatchPlan.load(args)
            self.assertEqual((plan.seeds, plan.backend, plan.max_batch), ((59,), 'gazebo', 2))
            self.assertEqual(plan.describe()['trials'], 4)
            execute, out, stream = Mock(), Path(path) / 'never', StringIO()
            with redirect_stdout(stream):
                batch(args, execute, out)
            self.assertIn('共 4 轮', stream.getvalue())
            self.assertIn('mock', stream.getvalue())
            execute.assert_not_called()
            self.assertFalse(out.exists())
            with self.assertRaisesRegex(ValueError, 'decide'):
                BatchPlan.load(self.args('ground', '--program', allocator))

    def test_reject_mixed_or_ambiguous_inputs(self):
        for args in [(), ('ground', '--config', EXAMPLE), ('ground', 'ground'),
                     ('ground', '--seeds', 0, 0), ('ground', '--seeds', -1),
                     ('ground', '--backend', 'sitl'), ('ground', '--max-batch', 0)]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                BatchPlan.load(self.args(*args))

    def test_reject_invalid_or_executable_config(self):
        with TemporaryDirectory() as folder:
            file = Path(folder) / 'trial.yaml'
            for extra in ('seeds: [7]', 'program: module.py', 'backend: field', 'max_batch: true'):
                file.write_text('version: 1\ncases: [ground]\nmodes: [oath]\nseeds: [42]\n' + extra)
                with self.subTest(extra=extra), self.assertRaises(ValueError):
                    BatchPlan.load(self.args('--config', file))
