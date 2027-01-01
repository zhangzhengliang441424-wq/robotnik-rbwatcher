"""One owner of inspection state. All execution backends return token-bound results."""
from collections import deque
from dataclasses import asdict, replace
from hashlib import sha256
from math import dist
from pathlib import Path
from uuid import uuid4

from air.evidence import verify_proof
from air.interlock import JointInterlock
from air.plan import AERIAL, AIRCRAFT, MARGIN, identifier, number, pair
from allocation_api import AllocationError, ExternalAllocator
from decision_budget import allocation_limit
from estimators import DEFAULT_ESTIMATOR, make_estimator
from grid_world import GridNavigation
from program import API_VERSION, Program, proposal
from records import RunRecord, artifact, check_ground
from scenario import Timeline
from shapely.geometry import LineString, Point, box
from station_config import SENSORS, make_fleet, parse_visit


class Experiment:
    def __init__(self, args, *, plan=None, connection=None, source='ros', executor=None):
        self.args, self.plan, self.source = args, plan, source
        self.program = self.allocator = self.estimator = None
        self.executors = {}
        self.telemetry = {}
        self.trails = {}
        self.allocation_error = ''
        self.permit = connection.permit if connection else None
        self.initialize(args.out)
        try:
            if self.fleet.graph is not None and isinstance(self.fleet.graph, GridNavigation):
                spec = getattr(args, 'estimator', None) or DEFAULT_ESTIMATOR
                self.estimator = make_estimator(spec, self.output, self.fleet.decision_timeout)
                self.fleet.set_estimator(self.estimator)
            if args.program:
                self.program = Program(args.program, self.output, args.decision_timeout)
            if args.allocator:
                local_map = self.output / 'occupancy.npz'
                self.allocator = ExternalAllocator(
                    args.allocator, self.output, self.fleet.decision_timeout,
                    self.algorithm_input, map_path=local_map if getattr(args, 'map', None) else None,
                )
                self.fleet.allocator = self.allocator
                self.fleet.mode = 'external'
            self.record.manifest(args, plan, self.program, self.allocator, estimator=self.estimator,
                                 world='grid' if isinstance(self.fleet.graph, GridNavigation) else 'roadmap')
            if self.estimator is not None:
                self.sync_estimator()
            if plan:
                if executor is None:
                    from air.executor import AirExecutor
                    executor = AirExecutor
                for name in self.aircraft:
                    self.executors[name] = executor(plan, connection, self.output)
                    self.telemetry[name] = {}
                    self.trails[name] = deque(maxlen=100)
            self.save()
        except BaseException:
            self.close()
            raise

    def initialize(self, directory):
        self.fleet = make_fleet(self.args, self.plan, estimator=False)
        scenario = getattr(self.args, 'scenario', None)
        self.aircraft = tuple(name for name, model in self.fleet.models.items()
                              if model is not self.fleet.ground)
        if self.plan and self.source != 'model' and self.aircraft != (AIRCRAFT,):
            raise ValueError('One PX4 executor per live station is required')
        if self.fleet.alternatives and (self.source == 'field' or self.plan.profile == 'field'):
            raise ValueError('Alternative views are simulation-only')
        self.fleet.decision_timeout = allocation_limit(self.args.decision_timeout, self.source)
        self.timeline = Timeline(scenario)
        self.goals = scenario.shared_goal if scenario else None
        self.target = getattr(self.args, 'target', None)
        self.selection_locked = False
        if self.goals and self.source == 'field':
            raise ValueError('Shared map goals are restricted to simulation')
        if scenario:
            scenario.check(self.fleet, self.plan)
        self.record = RunRecord(directory, self.source)
        self.output = self.record.output
        self.obstacles, self.sent, self.replanning = [], {}, {}
        self.ground = set(self.fleet.robots).difference(self.aircraft)
        self.ready = set()
        self.interlock = (JointInterlock(self.ground, self.plan.home)
                          if self.plan and self.plan.profile == 'field' and self.ground else None)

    def sync_estimator(self):
        if self.estimator is None or self.fleet.graph is None:
            return
        anchors = [
            t.pickup for t in self.fleet.tasks.values()
            if self.fleet.routing.get(t.kind, self.fleet.ground) is self.fleet.ground
        ]
        local_map = self.output / 'occupancy.npz'
        map_path = local_map if local_map.is_file() else getattr(self.fleet.graph, 'map_path', None)
        elapsed, summary = self.estimator.prepare(
            self.fleet.graph, anchors, self.obstacles, self.args.seed, map_path=map_path,
        )
        self.fleet.events.append(dict(
            event='estimator_prepared',
            estimator=self.estimator.kind,
            estimator_name=self.estimator.name,
            sha256=self.estimator.digest,
            revision=self.fleet.graph.revision,
            preprocess_s=elapsed,
            summary=summary,
        ))

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        if self.program:
            self.program.close()
        if self.allocator:
            self.allocator.close()
        if self.estimator:
            self.estimator.close()
        for executor in self.executors.values():
            executor.close()
        self.executors.clear()

    @property
    def air(self):
        """Compatibility access for the single-aircraft PX4 entry points."""
        return self.executors.get(AIRCRAFT)

    @property
    def air_info(self):
        return self.telemetry.get(AIRCRAFT, {})

    def snapshot(self):
        state = self.fleet.snapshot()
        state.update(seed=self.args.seed, obstacles=self.obstacles, metrics=self.record.metrics(self.fleet),
                     source=self.source, evidence=self.record.proofs.copy(),
                     world='grid' if isinstance(self.fleet.graph, GridNavigation) else 'roadmap')
        state['completed_by'] = {label: self.record.last_execution[label] for label in self.record.proofs}
        for name, robot in state['robots'].items():
            robot['ready'] = name in self.ready and robot['online']
        if self.plan:
            state['flight'] = dict(profile='model' if self.source == 'model' else self.plan.profile, plan_sha256=self.plan.digest,
                                   home_xy=self.plan.home, height_m=self.plan.height,
                                   radius_m=self.plan.radius, keepouts=self.plan.keepouts,
                                   permit=self.permit,
                                   sites={k: asdict(v) for k, v in self.plan.sites.items()})
            for name, info in self.telemetry.items():
                robot = state['robots'][name]
                robot.update({k: v for k, v in info.items()
                              if k not in ('time', 'result', 'token', 'ready')})
                robot.setdefault('phase', 'unknown')
                robot['trail_xyz'] = list(self.trails[name])
        if self.interlock:
            state['field_interlock'] = self.interlock.status()
        if self.goals:
            state['shared_goal'] = dict(**self.goals.describe(self.target), views=self.goals.views,
                                        locked=self.selection_locked)
        if self.program:
            state['algorithm'] = self.program.status()
        if self.allocator:
            state['allocator'] = self.allocator.status()
        if self.estimator:
            state['estimator'] = self.estimator.status()
        if self.allocation_error:
            state['allocation_error'] = self.allocation_error
        return state

    def save(self, *, track=False):
        snapshot = self.snapshot()
        self.record.persist(self.fleet, snapshot, track=track)
        return snapshot

    def command(self, operation, data):
        if not isinstance(data, dict):
            raise ValueError('Expected an object payload')
        fleet = self.fleet
        if operation == 'step':
            return self.step(data)
        if operation == 'status':
            return self.snapshot()
        if operation == 'roadmap':
            graph = fleet.graph
            if self.estimator is not None:
                nodes = self.estimator.nodes
                edges = self.estimator.edges
                est_name = self.estimator.name
            else:
                nodes = graph.points if graph else []
                edges = graph.edges if graph else []
                est_name = None
            return dict(nodes=list(nodes), edges=list(edges),
                        estimator=est_name,
                        revision=getattr(graph, 'revision', 0), frame='robot_map', obstacles=self.obstacles)
        if operation == 'select_target':
            if not self.goals or self.selection_locked or not fleet.paused or self.source == 'field':
                raise ValueError('只能在协同选点仿真首次开始前修改目标')
            self.target = self.goals.resolve(data, fleet)
            fleet.events.append(dict(event='target_selected', **self.goals.describe(self.target)))
        elif operation in ('start', 'resume', 'pause'):
            if self.allocation_error and operation != 'pause':
                raise ValueError('Restart with a valid allocator')
            if self.interlock and operation != 'pause':
                self.interlock.resume(fleet, self.ready)
            if self.goals and not self.selection_locked and operation != 'pause':
                self.goals.activate(self, self.target)
                self.selection_locked = True
            fleet.paused = operation == 'pause'
            fleet.events.append(dict(event=operation))
        elif operation in ('add_task', 'set_priority', 'cancel_visit', 'offline', 'online', 'fail_task'):
            self.apply_change(operation, data)
        elif operation == 'inject_obstacle':
            self.inject_obstacle(data)
        elif operation == 'reset':
            if fleet.active or self.obstacles or self.plan or self.program or self.allocator or (
                    self.estimator and self.estimator.kind == 'external'):
                raise ValueError('Reset requires an idle ground run without obstacles or a program')
            mode = data.get('mode', fleet.mode)
            old = self.args.mode
            self.args.mode = mode
            try:
                self.initialize(self.output.parent / ('oath-reset-' + uuid4().hex[:10]))
                if self.fleet.graph is not None and isinstance(self.fleet.graph, GridNavigation):
                    spec = getattr(self.args, 'estimator', None) or DEFAULT_ESTIMATOR
                    self.estimator = make_estimator(spec, self.output, self.fleet.decision_timeout)
                    self.fleet.set_estimator(self.estimator)
            except Exception:
                self.args.mode = old
                raise
            self.record.manifest(self.args, None, None, estimator=self.estimator,
                                 world='grid' if isinstance(self.fleet.graph, GridNavigation) else 'roadmap')
            if self.estimator is not None:
                self.sync_estimator()
        else:
            raise ValueError('Unknown operation')
        return self.save()

    def apply_change(self, operation, data):
        fleet = self.fleet
        if operation in ('add_task', 'set_priority', 'cancel_visit'):
            self.propose(operation, data)
        elif operation in ('offline', 'online', 'fail_task'):
            name = data['robot']
            if name not in fleet.robots:
                raise ValueError('Unknown robot')
            if operation != 'fail_task':
                fleet.set_online(name, operation == 'online')
            if operation in ('offline', 'fail_task') and name in fleet.active:
                self.replanning[name] = 'interrupted' if operation == 'offline' else 'failed'

    def propose(self, operation, data):
        fleet = self.fleet
        if operation == 'add_task':
            task = parse_visit(data, fleet, self.plan, self.permit)
            if task.kind == AERIAL and self.plan.profile == 'field' and any(
                    visit.kind == AERIAL for visit in fleet.tasks.values()):
                raise ValueError('One visit per local field authorization')
            fleet.add_task(task)
            self.record.added(task.id)
        elif operation == 'set_priority' and set(data) == {'id', 'priority'}:
            fleet.set_priority(identifier(data['id']), data['priority'])
        elif operation == 'cancel_visit' and set(data) == {'robot', 'id'}:
            name, label = data['robot'], identifier(data['id'])
            if name not in fleet.active or fleet.active[name][0] != label:
                raise ValueError('Task no longer active on this vehicle')
            self.replanning[name] = 'failed'
            fleet.events.append(dict(event='cancel_requested', task=label, robot=name))
        else:
            raise ValueError('Unsupported proposal')

    def inject_obstacle(self, data):
        if not self.fleet.graph or (self.plan and self.plan.profile == 'field'):
            raise ValueError('Obstacle injection is for the simulated station only')
        x, y = pair(data['xy'])
        width, length = pair(data['size'])
        if not (.1 <= width <= 6 and .1 <= length <= 6):
            raise ValueError('Invalid obstacle dimensions')
        polygon = box(x - width/2, y - length/2, x + width/2, y + length/2)
        if self.plan and polygon.distance(Point(self.plan.home)) <= MARGIN:
            raise ValueError('Keep the launch and landing area clear')
        self.fleet.graph.add_obstacle(polygon)
        self.fleet.geometry_changed()
        self.obstacles.append(dict(xy=[x, y], size=[width, length], name=data.get('name', '')))
        if self.estimator is not None:
            self.sync_estimator()
        for name, (label, _) in self.fleet.active.items():
            if name in self.ground:
                path = data.get('paths', {}).get(name, [])
                if (not self.fleet.graph.point_allowed(self.fleet.tasks[label].pickup)
                        or (len(path) > 1 and LineString(path).intersects(polygon.buffer(.4)))):
                    self.replanning[name] = 'interrupted'

    def algorithm_input(self):
        state = self.snapshot()
        state.pop('allocation', None)
        # Do not let a research policy use Gazebo's privileged position feedback.
        for robot in state['robots'].values():
            robot.pop('truth_xyz', None)
        state.update(api_version=API_VERSION, pose_sim_s=self.record.last_sim,
                     elapsed_s=self.record.metrics(self.fleet)['sim_seconds'],
                     evidence={k: str(artifact(self.output, v)) for k, v in self.record.proofs.items()})
        if self.fleet.graph is not None and hasattr(self.fleet.graph, 'map_metadata'):
            local_map = self.output / 'occupancy.npz'
            state['map'] = self.fleet.graph.map_metadata(
                path_override=local_map if local_map.is_file() else None,
            )
        return state

    def decide(self):
        if not self.program or self.program.error:
            return
        fleet, program = self.fleet, self.program
        try:
            if self.source in ('model', 'preview'):
                action = None if fleet.paused else proposal(program.request(self.algorithm_input()))
            else:
                action = program.poll(len(fleet.events), self.algorithm_input, not fleet.paused)
            if action:
                self.propose(action['operation'], action['data'])
                fleet.events.append(dict(event='algorithm', sha256=program.digest, **action))
        except (ValueError, KeyError, TypeError, OSError, RuntimeError, OverflowError) as exc:
            program.error = str(exc)[:512]
            program.close()
            fleet.events.append(dict(event='algorithm_error', sha256=program.digest, reason=program.error))

    def observe(self, data, sim):
        robots, fleet = data['robots'], self.fleet
        if self.ground and ('platform' in data or self.source == 'field'):
            self.record.bind_platform(data.get('platform'))
        if set(robots) != self.ground or not isinstance(data['results'], dict):
            raise ValueError('The ground bridge must report exactly the configured ground vehicles')
        positions = {name: pair(info['xy']) for name, info in robots.items() if info['xy'] is not None}
        ready = {name for name, info in robots.items()
                 if name in positions and info['ready'] is True and info['online'] is True}
        for name, xy in positions.items():
            self.record.ground(name, xy, sim, fleet)
            fleet.robots[name] = replace(fleet.robots[name], xy=xy)
        for name, executor in self.executors.items():
            info = self.telemetry[name] = executor.observe()
            trail = self.trails[name]
            if 'simulator_sha256' in info:
                self.record.bind_simulator(info['simulator_sha256'])
            if 'xy' in info and 'z' in info and info.get('token'):
                sample = (*info['xy'], info['z'])
                if not trail or dist(trail[-1], sample) > .1:
                    trail.append(sample)
            if 'xy' in info:
                fleet.robots[name] = replace(fleet.robots[name], xy=pair(info['xy']))
                if info['ready']:
                    ready.add(name)
            if self.interlock:
                self.interlock.observe(fleet, info, ready, positions)
        self.ready = ready

    def settle(self, results, sim):
        for name, (label, token) in list(self.fleet.active.items()):
            air = name in self.executors
            result = self.telemetry[name].get('result') if air else results.get(token)
            if not result or (air and result['token'] != token):
                if not air and sim - self.sent[token] > self.args.nav_timeout:
                    self.replanning.setdefault(name, 'failed')
                continue
            if result['robot'] != name:
                raise ValueError('Result and leased vehicle differ')
            reason = result.get('reason', '')
            task = self.fleet.visit(name, self.fleet.tasks[label])
            status, evidence = result['outcome'], result['evidence']
            digest = None
            # Only the virtual executor can acknowledge a simulated offline
            # event without involving a flight controller or a real aircraft.
            if air and self.source != 'model':
                outcome = 'failed'
            else:
                outcome = self.replanning.get(name, 'failed')
            if (status == 'succeeded' if air else status.startswith('succeeded')):
                try:
                    if air and self.source == 'model':
                        from model_air import check_model
                        check_model(artifact(self.output, evidence), token, task, self.plan, name)
                    elif air:
                        expected = self.output / 'flight' / token / 'observation.json'
                        path = (artifact(self.output, evidence) if self.plan.profile == 'gazebo'
                                else Path(evidence).resolve())
                        if path != expected:
                            raise ValueError('Unexpected observation file')
                        verify_proof(expected, token, label, self.plan.profile, plan=self.plan, visit=task)
                        evidence = str(expected.relative_to(self.output))
                    else:
                        check_ground(self.output, evidence, task, token, self.source)
                    digest = sha256(artifact(self.output, evidence).read_bytes()).hexdigest()
                    outcome = 'succeeded'
                except (OSError, ValueError, IndexError, KeyError, TypeError) as exc:
                    reason, evidence = f'Invalid evidence: {exc}', ''
            self.record.terminal(label, outcome, evidence)
            self.fleet.finish(name, token, outcome, evidence,
                              reason or (status if outcome != 'succeeded' else ''), digest=digest)
            self.sent.pop(token)
            self.replanning.pop(name, None)

    def dispatch(self, sim):
        fleet = self.fleet
        if self.interlock:
            self.interlock.before_dispatch(fleet, self.ready, self.replanning)
        if self.ready:
            try:
                fleet.allocate(available=self.ready)
            except AllocationError as exc:
                self.allocation_error = str(exc)
                # Continue servicing active leases even if the experimental algorithm fails.
        if self.interlock and self.ready:
            # A user allocator may take seconds. Check the worker again before
            # releasing queued jobs, even if no lease existed before allocation.
            self.telemetry[AIRCRAFT] = self.air.observe()
            self.interlock.filter_motion(fleet, self.air_info, self.ready)
            self.interlock.before_dispatch(fleet, self.ready, self.replanning)
        for name in sorted(self.ready):
            job = fleet.next_job(name)
            if job:
                self.sent[job['token']] = sim
                self.record.dispatched(name, job['task']['id'])
        commands, sorties = [], {}
        for name, (label, token) in fleet.active.items():
            task = fleet.visit(name, fleet.tasks[label])
            cancel = name in self.replanning
            command = dict(operation='cancel' if cancel else 'execute', robot=name, token=token)
            if name in self.executors:
                info = self.telemetry[name]
                sorties[name] = dict(**command, task=label, site=task.site, review_of=task.review_of)
                if info.get('token') != token and info.get('phase') == 'idle':
                    self.trails[name].clear()
            else:
                if not cancel:
                    command.update(skill=SENSORS[task.kind], xy=task.pickup)
                commands.append(command)
        for name, executor in self.executors.items():
            executor.dispatch(sorties.get(name))
        return commands

    def update(self, data):
        sim = number(data['pose_sim_s'], 0, 1e11, 'pose time')
        self.observe(data, sim)
        self.record.begin(self.fleet, sim)
        self.settle(data['results'], sim)
        self.timeline.advance(self)
        self.decide()
        return sim

    def step(self, data):
        sim = self.update(data)
        commands = self.dispatch(sim)
        if self.timeline.done:
            self.record.end(self.fleet)
        return dict(commands=commands, snapshot=self.save(track=True))
