"""The tests run no containers, connect to no vehicles and read only archived simulation data."""
import csv
import json
import unittest
from pathlib import Path
from shutil import copytree, ignore_patterns
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

from check_live import audit
from comparison import measure
from gazebo.lifecycle import LABEL, FleetWorld, fleet_image_id, owner
from gazebo.localization import observed, report_positions, require_platform
from gazebo.trial import bridge_command, completed
from lab import parser_for_lab, setup
from program import Program

HERE = Path(__file__).resolve().parents[1]
SAMPLE = HERE.parents[1] / 'docs/results/gazebo-review'


class WorkshopTests(unittest.TestCase):
    def test_fleet_image_uses_running_image_not_mutable_tag_or_container_id(self):
        tag = 'localhost/liang-rbwatcher:jazzy-cyclone'
        image = 'a3' * 32
        for engine, value in (('docker', 'sha256:' + image), ('podman', image)):
            info = dict(Image=value, Id='b' * 64, Config={'Image': tag})
            with patch('gazebo.lifecycle.inspect_fleet', return_value=info):
                self.assertEqual(fleet_image_id(engine), image)
        for entry in (None, {}, dict(Image=tag), dict(Image=image[:12]), dict(Image=41)):
            with patch('gazebo.lifecycle.inspect_fleet', return_value=entry):
                with self.assertRaisesRegex(RuntimeError, '镜像'):
                    fleet_image_id('docker')

    def test_owner_matches_unique_label_and_full_id_only(self):
        def info(label, cid):
            return SimpleNamespace(returncode=0, stdout=json.dumps([{'Config': {'Labels': {LABEL: label}},
                                                                    'Id': cid}]))
        cid = 'e' * 64
        replies = [info('previous', cid), info('mine', 'short'), info('mine', cid), SimpleNamespace(returncode=1)]
        with patch('gazebo.lifecycle.subprocess.run', side_effect=replies):
            self.assertIsNone(owner('docker', 'mine'))
            self.assertIsNone(owner('docker', 'mine'))
            self.assertEqual(owner('docker', 'mine'), cid)
            self.assertIsNone(owner('docker', 'mine'))

    def test_both_runners_cannot_stop_unrelated_fleets(self):
        world = FleetWorld('docker')
        with patch('gazebo.lifecycle.inspect_fleet', return_value={'Config': {'Labels': {}}}), \
                patch('gazebo.lifecycle.subprocess.run') as runner:
            for start in (world.start, world.start_and_wait):
                with self.assertRaisesRegex(RuntimeError, '已有 rb-fleet'):
                    start(['truth_map_tf:=true'])
                world.close()
            runner.assert_not_called()
        with patch('gazebo.lifecycle.inspect_fleet', return_value=None), \
                patch('gazebo.lifecycle.subprocess.run') as runner, \
                patch('gazebo.lifecycle.owner', side_effect=['a' * 64, None]):
            runner.return_value = SimpleNamespace(returncode=0, stdout='', stderr='')
            world.start([])
            self.assertIn('RB_TRIAL_TOKEN', runner.call_args.kwargs['env'])
            world.close()  # Someone else now has the name.
            runner.assert_called_once()

    def test_cleanup_uses_immutable_id_once(self):
        world = FleetWorld('docker')
        world.token = 'mine'
        with patch('gazebo.lifecycle.owner', side_effect=['a' * 64, 'a' * 64, None]), \
                patch('gazebo.lifecycle.sleep') as wait, \
                patch('gazebo.lifecycle.subprocess.run') as runner:
            world.close()
            world.close()
            runner.assert_called_once()
            wait.assert_called_once_with(.5)
            self.assertEqual(runner.call_args.args[0], ['docker', 'stop', 'a' * 64])

    def test_scenario_selects_world_and_keeps_overrides(self):
        for name, expected in [('ground', 'oath'), ('air-ground', 'oath-gz')]:
            args = parser_for_lab().parse_args(['run', name, '--backend', 'gazebo', '--seed', '57',
                                                '--max-batch', '2', '--mode', 'oath_scarcity'])
            _, plan = setup(args)
            self.assertEqual(plan and plan.profile, 'gazebo' if name == 'air-ground' else None)
            command = bridge_command(args, 'trial', plan)
            self.assertEqual(command[2], expected)
            for key, value in (('--seed', '57'), ('--max-batch', '2')):
                self.assertEqual(command[command.index(key) + 1], value)
            self.assertIn('--allocator', command)
            self.assertTrue(command[command.index('--allocator') + 1].endswith('practice/algorithms/oath_scarcity.py'))
        args = parser_for_lab().parse_args(['run', 'ground', '--backend', 'gazebo', '--mode', 'dijkstra_nearest'])
        _, plan = setup(args)
        command = bridge_command(args, 'trial', plan)
        self.assertEqual(command[command.index('--mode') + 1], 'dijkstra_nearest')

    def test_ground_localization_requires_matching_simulation_before_start(self):
        args = parser_for_lab().parse_args(['run', 'ground', '--localization', 'amcl'])
        with self.assertRaisesRegex(ValueError, 'Gazebo'):
            setup(args)
        for name, air in [('ground', False), ('air-ground', True)]:
            args = parser_for_lab().parse_args(['run', name, '--backend', 'gazebo', '--localization', 'amcl'])
            _, plan = setup(args)
            platform = dict(simulation=True, truth_map_tf=False, long_routes=True, px4=air, arrival_check="position")
            self.assertEqual(args.arrival, "position")
            require_platform(platform, args.localization, plan, args.arrival)
            for key in platform:
                with self.subTest(key=key, air=air), self.assertRaisesRegex(RuntimeError, '配置不匹配'):
                    require_platform({**platform, key: not platform[key]}, args.localization, plan, args.arrival)
            with self.assertRaises(RuntimeError):
                require_platform(platform, 'truth', plan, args.arrival)
            with self.assertRaises(RuntimeError):
                require_platform(platform, args.localization, plan, 'pose')
            with self.assertRaises(RuntimeError):
                require_platform({**platform, 'px4': int(air)}, args.localization, plan, args.arrival)

    def test_ground_probe_aligns_samples_and_excludes_aircraft(self):
        with TemporaryDirectory() as path:
            raw = Path(path)
            samples = raw / 'localization.csv'
            samples.write_text('sim_s,robot,truth_x,truth_y,tf_sim_s,error_m,amcl_sim_s\n'
                               '1,robot,0,0,1,.2,.9\n2,robot,3,4,2,.4,1.9\n'
                               '3,robot,3,4,1,200,2.9\n1,robot_2,0,0,1,.1,\n')
            self.assertTrue(observed(samples, 'truth'))
            self.assertFalse(observed(samples, 'amcl'))
            with samples.open('a') as stream:
                stream.write('2,robot_2,0,0,2,.1,1.9\n')
            self.assertTrue(observed(samples, 'amcl'))
            events = [dict(robot=r, task=t, token=t, event=e, sim_s=s)
                      for r, t in [('robot', 'G08'), ('uav_1', 'A08')]
                      for e, s in [('executing', 1.), ('succeeded', 3.)]]
            (raw / 'events.jsonl').write_text('\n'.join(map(json.dumps, events)))
            (raw / 'status.json').write_text(json.dumps(dict(tasks=dict(G08=dict(pickup=[3., 5.])))))
            report = report_positions(raw, 'amcl')
            self.assertEqual(report, json.loads((raw / 'localization.json').read_text()))
            robot = report['robots']['robot']
            self.assertEqual(robot['gazebo_distance_m'], 5.)
            self.assertEqual(robot['aligned_samples'], 2)
            self.assertEqual(robot['max_error_m'], .4)
            self.assertEqual(robot['amcl_updates'], 3)
            with (raw / 'attempt_positions.csv').open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual([row['task'] for row in rows], ['G08'])
            self.assertEqual(rows[0]['distance_to_goal_m'], '1.0')
            self.assertEqual(rows[0]['tf_error_m'], '')

    def test_audit_recomputes_pose_metrics_and_confirms_tf_mode(self):
        with TemporaryDirectory() as path:
            raw = Path(path) / 'raw'
            copytree(SAMPLE, raw, ignore=ignore_patterns('archive.json'))
            config = json.loads((raw / 'run.json').read_text())
            config['platform'] = dict(simulation=True, truth_map_tf=False)
            config.setdefault('software', {})['fleet_image_sha256'] = '2' * 64
            (raw / 'run.json').write_text(json.dumps(config))
            samples = raw / 'localization.csv'
            samples.write_text('sim_s,robot,truth_x,truth_y,tf_sim_s,error_m,amcl_sim_s\n'
                               '60,robot,0,0,60,.2,60\n61,robot,3,4,61,.4,61\n'
                               '60,robot_2,1,0,60,.2,60\n')
            summary = report_positions(raw, 'amcl')
            self.assertEqual(audit(raw, write=False)['localization'], summary)
            row = measure(raw)
            self.assertEqual((row['localization'], row['fleet_image_sha256']), ('amcl', '2' * 64))
            report_positions(raw, 'truth')
            with self.assertRaisesRegex(ValueError, 'Localization'):
                audit(raw, write=False)
            report_positions(raw, 'amcl')
            samples.write_text(samples.read_text().replace('61,.4', '61,.8'))
            with self.assertRaisesRegex(ValueError, 'Localization'):
                audit(raw, write=False)

    def test_program_waits_for_post_completion_decisions(self):
        state = dict(metrics=dict(finish_s=17.), algorithm=dict(decisions=9))
        self.assertEqual(completed(state, None), (False, 9))
        state['algorithm']['decisions'] += 2
        self.assertEqual(completed(state, 9), (True, 9))
        state['metrics']['finish_s'] = None
        self.assertEqual(completed(state, 9), (False, None))

    def test_camera_program_uses_actual_rgb_and_aerial_frame_from_archive(self):
        audit(SAMPLE, write=False)
        status = json.loads((SAMPLE / 'status.json').read_text())
        state = dict(api_version=1, flight=status['flight'], tasks={'G08': {}},
                     evidence={'G08': str(SAMPLE / status['evidence']['G08'])})
        with TemporaryDirectory() as path:
            program = Program(HERE / 'programs/image_review.py', Path(path))
            try:
                first = program.request(state)['data']
                self.assertEqual((first['id'], first['priority']), ('A08', 'normal'))
                state['tasks']['A08'] = first
                state['evidence']['A08'] = str(SAMPLE / status['evidence']['A08'])
                second = program.request(state)['data']
                self.assertEqual((second['review_of'], second['priority']), ('A08', 'high'))
                state['tasks']['R08'] = second
                self.assertIsNone(program.request(state))
            finally:
                program.close()
            self.assertIn('frame.png contrast=', (Path(path) / 'algorithm.log').read_text())
