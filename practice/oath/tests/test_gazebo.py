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
        for name, expected in [('ground', 'sim'), ('air-ground', 'sim-gz')]:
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

    def test_fleet_world_normalizes_engine_name(self):
        with patch('gazebo.lifecycle.shutil.which', side_effect=lambda name: '/usr/bin/docker' if name == 'docker' else None):
            self.assertEqual(FleetWorld().engine, 'docker')
        self.assertEqual(FleetWorld('/usr/bin/podman').engine, 'podman')
        self.assertEqual(FleetWorld('docker').engine, 'docker')

    def test_gui_flag_only_allowed_on_gazebo_backend(self):
        for backend in ('model', 'sitl'):
            args = parser_for_lab().parse_args(['run', 'choice', '--backend', backend, '--gui'])
            with self.assertRaisesRegex(ValueError, '--gui'):
                setup(args)
        default_gz = parser_for_lab().parse_args(['run', 'choice', '--backend', 'gazebo'])
        self.assertFalse(default_gz.gui)
        setup(default_gz)
        gui_gz = parser_for_lab().parse_args(['run', 'choice', '--backend', 'gazebo', '--gui'])
        self.assertTrue(gui_gz.gui)
        setup(gui_gz)

    def test_dispatcher_cancel_result_race_and_uncertain_send(self):
        import importlib.machinery
        import importlib.util
        import sys
        from types import ModuleType
        from unittest.mock import Mock

        goal_status = SimpleNamespace(STATUS_CANCELED=5, STATUS_ABORTED=6, STATUS_SUCCEEDED=4)
        fake_rclpy = ModuleType('rclpy')
        fake_rclpy_action = ModuleType('rclpy.action')
        fake_rclpy_action.ActionClient = object
        fake_rclpy_node = ModuleType('rclpy.node')
        fake_rclpy_node.Node = object
        fake_rclpy_qos = ModuleType('rclpy.qos')
        fake_rclpy_qos.qos_profile_sensor_data = object()
        fake_rclpy_time = ModuleType('rclpy.time')
        fake_rclpy_time.Time = object
        fake_action_msgs = ModuleType('action_msgs')
        fake_action_msgs_msg = ModuleType('action_msgs.msg')
        fake_action_msgs_msg.GoalStatus = goal_status
        fake_ament = ModuleType('ament_index_python')
        fake_pkgs = ModuleType('ament_index_python.packages')
        fake_pkgs.get_package_share_directory = lambda _: ''
        fake_nav2 = ModuleType('nav2_msgs')
        fake_nav2_action = ModuleType('nav2_msgs.action')
        fake_nav2_action.NavigateToPose = object
        fake_sensor = ModuleType('sensor_msgs')
        fake_sensor_msg = ModuleType('sensor_msgs.msg')
        fake_sensor_msg.Image = object
        fake_sensor_msg.PointCloud2 = object
        fake_sf = ModuleType('station_fleet')
        fake_sf_srv = ModuleType('station_fleet.srv')
        fake_sf_srv.ManageTask = object
        fake_sf_srv.OathCommand = object
        fake_std = ModuleType('std_srvs')
        fake_std_srv = ModuleType('std_srvs.srv')
        fake_std_srv.SetBool = object
        fake_std_srv.Trigger = object
        fake_lc = ModuleType('lifecycle_msgs')
        fake_lc_srv = ModuleType('lifecycle_msgs.srv')
        fake_lc_srv.GetState = object
        fake_tf2 = ModuleType('tf2_ros')
        fake_tf2.Buffer = object
        fake_tf2.TransformException = Exception
        fake_tf2.TransformListener = object
        fake_alloc = ModuleType('allocation')
        fake_alloc.choose_robot = lambda *a: None
        fake_ev = ModuleType('evidence')
        fake_ev.save_sample = lambda *a: None
        stubs = {
            'allocation': fake_alloc, 'evidence': fake_ev,
            'rclpy': fake_rclpy, 'rclpy.action': fake_rclpy_action, 'rclpy.node': fake_rclpy_node,
            'rclpy.qos': fake_rclpy_qos, 'rclpy.time': fake_rclpy_time,
            'action_msgs': fake_action_msgs, 'action_msgs.msg': fake_action_msgs_msg,
            'ament_index_python': fake_ament, 'ament_index_python.packages': fake_pkgs,
            'nav2_msgs': fake_nav2, 'nav2_msgs.action': fake_nav2_action,
            'sensor_msgs': fake_sensor, 'sensor_msgs.msg': fake_sensor_msg,
            'station_fleet': fake_sf, 'station_fleet.srv': fake_sf_srv,
            'std_srvs': fake_std, 'std_srvs.srv': fake_std_srv,
            'lifecycle_msgs': fake_lc, 'lifecycle_msgs.srv': fake_lc_srv,
            'tf2_ros': fake_tf2,
        }
        path = HERE.parent / 'fleet_ws/src/station_fleet/scripts/dispatcher'
        with patch.dict(sys.modules, stubs):
            loader = importlib.machinery.SourceFileLoader('dispatcher_test', str(path))
            spec = importlib.util.spec_from_loader(loader.name, loader)
            mod = importlib.util.module_from_spec(spec)
            loader.exec_module(mod)

        node = mod.Dispatcher.__new__(mod.Dispatcher)
        node.jobs = {}
        node.tasks = {'v1': {'skill': 'visit'}, 'c1': {'skill': 'rgb'}}
        node.oath_lease = 'a' * 32
        node.oath_results = {}
        node.robots = {'robot': {'oath_skills': ['normal']}}
        node.get_logger = lambda: Mock()
        finished = []
        node.finish = lambda job, outcome: finished.append((job.task, outcome))
        node.uncertain = Mock()

        callbacks = []
        handle = Mock()
        cancel_future = Mock()
        cancel_future.add_done_callback.side_effect = callbacks.append
        handle.cancel_goal_async.return_value = cancel_future
        job = mod.Job(robot='robot', task='v1', state='moving', handle=handle)
        node.jobs['robot'] = job
        node.stop_job(job)
        self.assertTrue(job.cancel_requested)
        self.assertEqual(job.state, 'canceling')
        callbacks[0](SimpleNamespace(result=lambda: SimpleNamespace(goals_canceling=[])))
        self.assertEqual(job.state, 'canceling')
        node.on_result(job, SimpleNamespace(result=lambda: SimpleNamespace(status=goal_status.STATUS_SUCCEEDED)))
        self.assertEqual(finished, [('v1', 'canceled (already arrived)')])

        # Verify oath_execution does not report uncertain send as success=True.
        node.dispatch = lambda task_id, robot, external=True: (False, 'send failed')
        req = SimpleNamespace(operation='execute', payload_json=json.dumps({
            'lease': 'a' * 32, 'robot': 'robot', 'token': 'b' * 32, 'skill': 'rgb', 'xy': [1.0, 2.0]
        }))
        res = SimpleNamespace(success=False, message='')
        node.oath_execution(req, res)
        self.assertFalse(res.success)
        self.assertEqual(res.message, 'send failed')
        # Duplicate execute while job is unknown must also return success=False.
        node.jobs['robot'] = mod.Job(robot='robot', task='oath_' + 'b' * 32, state='unknown')
        res2 = SimpleNamespace(success=False, message='')
        node.oath_execution(req, res2)
        self.assertFalse(res2.success)
        self.assertIn('unknown', res2.message)

    def test_oath_station_timeouts_cancel_dedup_and_obstacle_rollback(self):
        import importlib.machinery
        import importlib.util
        import sys
        from types import ModuleType
        from unittest.mock import Mock

        fake_rclpy = ModuleType('rclpy')
        fake_rclpy_clock = ModuleType('rclpy.clock')
        fake_rclpy_clock.Clock = object
        fake_rclpy_clock.ClockType = SimpleNamespace(STEADY_TIME=0)
        fake_rclpy_node = ModuleType('rclpy.node')
        fake_rclpy_node.Node = object
        fake_rclpy_qos = ModuleType('rclpy.qos')
        fake_rclpy_qos.DurabilityPolicy = SimpleNamespace(TRANSIENT_LOCAL=0)
        fake_rclpy_qos.QoSProfile = object
        fake_geom = ModuleType('geometry_msgs')
        fake_geom_msg = ModuleType('geometry_msgs.msg')
        fake_geom_msg.PointStamped = object
        fake_nav = ModuleType('nav_msgs')
        fake_nav_msg = ModuleType('nav_msgs.msg')
        fake_nav_msg.Path = object
        fake_sf = ModuleType('station_fleet')
        fake_sf_srv = ModuleType('station_fleet.srv')
        fake_sf_srv.OathCommand = SimpleNamespace(Request=lambda **kw: SimpleNamespace(**kw))
        fake_std = ModuleType('std_msgs')
        fake_std_msg = ModuleType('std_msgs.msg')
        fake_std_msg.String = lambda data='': SimpleNamespace(data=data)
        stubs = {
            'rclpy': fake_rclpy, 'rclpy.clock': fake_rclpy_clock, 'rclpy.node': fake_rclpy_node,
            'rclpy.qos': fake_rclpy_qos, 'geometry_msgs': fake_geom, 'geometry_msgs.msg': fake_geom_msg,
            'nav_msgs': fake_nav, 'nav_msgs.msg': fake_nav_msg,
            'station_fleet': fake_sf, 'station_fleet.srv': fake_sf_srv,
            'std_msgs': fake_std, 'std_msgs.msg': fake_std_msg,
        }
        path = HERE.parent / 'fleet_ws/src/oath_fleet_planner/scripts/oath_station'
        with patch.dict(sys.modules, stubs):
            loader = importlib.machinery.SourceFileLoader('oath_station_test', str(path))
            spec = importlib.util.spec_from_loader(loader.name, loader)
            mod = importlib.util.module_from_spec(spec)
            loader.exec_module(mod)

        node = mod.Station.__new__(mod.Station)
        node.lease = 'lease1'
        node.held = True
        node.simulation = True
        node.releasing = False
        node.release_future = None
        node.pending = None
        node.inflight = {}
        node.sent = set()
        node.canceled = set()
        node.paths = {}
        node.revision = 1
        node.last = {'revision': 1, 'robots': {'robot': {'xy': [0, 0], 'active': False}}, 'paused': True}
        node.state_pub = Mock()
        node.graph_pub = Mock()
        node.get_logger = lambda: Mock()
        node.execution_client = Mock()
        node.execution_client.service_is_ready.return_value = True

        # 1. Pending timeout clears self.pending and removes pending request.
        stuck = Mock()
        stuck.done.return_value = False
        node.pending = mod.FutureOperation('snapshot', stuck, deadline=1.0)
        with patch.object(mod, 'monotonic', return_value=2.0):
            with self.assertRaisesRegex(RuntimeError, 'Timed out'):
                node.step()
        self.assertIsNone(node.pending)
        node.execution_client.remove_pending_request.assert_called_once_with(stuck)

        # 2. Exception in inflight future.result() cleans up self.inflight.
        done_resp = SimpleNamespace(success=True, message='{}')
        node.pending = mod.FutureOperation('snapshot', SimpleNamespace(done=lambda: True, result=lambda: done_resp), 10.0)
        bad_future = Mock()
        bad_future.done.return_value = True
        bad_future.result.side_effect = RuntimeError('dds failure')
        node.inflight['tok1'] = mod.FutureOperation('cancel', bad_future, 10.0)
        cancel_done = SimpleNamespace(done=lambda: True, result=lambda: SimpleNamespace(success=True, message=''))
        node.inflight['tok2'] = mod.FutureOperation('cancel', cancel_done, 10.0)
        node.call_host = Mock(return_value={
            'snapshot': node.last,
            'commands': [{'operation': 'cancel', 'token': 'tok2'}],
        })
        with patch.object(mod, 'monotonic', return_value=2.0):
            node.step()
        self.assertNotIn('tok1', node.inflight)
        self.assertNotIn('tok2', node.inflight)
        self.assertIn('tok2', node.canceled)
        node.execution_client.call_async.assert_not_called()

        # 3. Obstacle host rejection triggers remove_obstacle rollback.
        node.spawn_obstacle = Mock(return_value='oath_barrier_test')
        node.remove_obstacle = Mock()
        node.call_host = Mock(side_effect=ValueError('blocked'))
        req = SimpleNamespace(operation='inject_obstacle', payload_json=json.dumps({'xy': [5, 5], 'size': [1, 1]}))
        res = SimpleNamespace(success=False, message='')
        node.command(req, res)
        self.assertFalse(res.success)
        node.remove_obstacle.assert_called_once_with('oath_barrier_test')

        # 4. Released callback exception resets self.releasing = False.
        node.releasing = True
        node.release_future = mod.FutureOperation('release', Mock(), 10.0)
        err_future = Mock()
        err_future.result.side_effect = RuntimeError('lost')
        node.released(err_future)
        self.assertFalse(node.releasing)
        self.assertIsNone(node.release_future)

        # 5. Half-diagonal clearance rejects corner encroachment.
        node.last = {'robots': {'robot': {'xy': [2.2, 2.2]}}}
        with self.assertRaisesRegex(ValueError, 'too close'):
            node.spawn_obstacle = mod.Station.spawn_obstacle.__get__(node)
            node.spawn_obstacle({'xy': [0, 0], 'size': [4, 4]})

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
