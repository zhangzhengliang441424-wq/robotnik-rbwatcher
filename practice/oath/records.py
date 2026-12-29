"""Run log and ground metrics. Flight time is measured separately on the companion."""
import csv
import json
import platform
import subprocess
from hashlib import sha256
from importlib.metadata import PackageNotFoundError, version
from math import dist
from pathlib import Path
from time import monotonic

import numpy as np
from core import UPSTREAM_COMMIT
from PIL import Image
from decision_budget import allocation_limit
from prepare_station import ROOT

INPUT_FILES = {'map': 'occupancy.npz', 'station': 'station.yaml', 'sites': 'targets.csv',
               'air_plan': 'flight-plan.json', 'scene': 'scene.yaml', 'scenario': 'scenario.yaml'}


def software():
    """Record local code and numerical dependencies without leaking paths or environment variables."""
    metadata = {'python': platform.python_version()}
    for dist_name in ('numpy', 'scipy', 'scikit-learn', 'shapely', 'pymavlink', 'Pillow', 'PyYAML'):
        try:
            metadata[dist_name] = version(dist_name)
        except PackageNotFoundError:
            continue
    digest = sha256()
    for pattern in ('practice/oath/*.py', 'practice/oath/air/*.py', 'practice/oath/gazebo/*.py',
                    'practice/oath/gazebo/build.sh', 'practice/oath/px4-revisions.txt',
                    'practice/drone/ros_sensors.py', 'practice/drone/gazebo/x500_cameras.sdf',
                    'patches/workshop/*.patch', 'containers/*.Containerfile',
                    'practice/fleet_ws/src/*/scripts/*', 'practice/fleet_ws/src/*/launch/*.py', 'robotnik.sh'):
        for source in sorted(ROOT.glob(pattern)):
            if source.is_file() and source.suffix != '.pyc':
                digest.update(str(source.relative_to(ROOT)).encode() + b'\0' + sha256(source.read_bytes()).digest())
    metadata['code_sha256'] = digest.hexdigest()
    try:
        head = subprocess.run(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'], text=True,
                              capture_output=True, timeout=2, check=True)
        metadata['commit'] = head.stdout.strip()
    except (OSError, subprocess.SubprocessError):
        metadata['commit'] = None
    return metadata


def artifact(run, name):
    """Map a container artifact or run-local relative path without escaping the data tree."""
    path = Path(name)
    if path.is_absolute():
        base = ROOT / 'practice/results'
        if path.is_relative_to(base):
            path = path.relative_to(base)
        else:
            path = path.relative_to('/practice/results')
    else:
        base = run
    resolved = (base / path).resolve()
    if not resolved.is_relative_to(base.resolve()):
        raise ValueError('Evidence outside experiment directory')
    return resolved


def check_sample(path, kind):
    if kind == 1:
        with Image.open(path) as image:
            image.load()
            if image.format != 'PNG' or min(image.size) <= 0:
                raise ValueError('Invalid RGB sample')
    elif kind == 2:
        header, payload = path.read_bytes().split(b'DATA binary\n', 1)
        counts = [int(line.split()[1]) for line in header.splitlines() if line.startswith(b'POINTS ')]
        if (len(counts) != 1 or counts[0] <= 0 or len(payload) != counts[0] * 12
                or not np.isfinite(np.frombuffer(payload, dtype='<f4')).all()):
            raise ValueError('Invalid binary XYZ sample')
    else:
        raise ValueError('Unknown ground skill')


def check_ground(run, name, task, token, source):
    path = artifact(run, name)
    if source in ('replay', 'model'):
        data = json.loads(path.read_text())
        if (data.get('simulated') is not True or data['token'] != token
                or data['task'] != task.id or dist(data['xy'], task.pickup) > 1e-6):
            raise ValueError('Invalid replay receipt')
    else:
        if path.parent.name != 'oath_' + token:
            raise ValueError('Ground evidence and execution token differ')
        check_sample(path, task.kind)
    return path


class RunRecord:
    def __init__(self, output, source):
        self.output = output.resolve()
        self.output.mkdir(parents=True, exist_ok=False)
        self.source = source
        self.last_sim = self.started_sim = self.started_wall = None
        self.finished_sim = self.finished_wall = None
        self.track, self.distance, self.idle = {}, {}, {}
        self.waiting, self.first_assignment = {}, {}
        self.last_execution, self.last_failure, self.proofs = {}, {}, {}
        self.reassignments = self.interrupt_reassignments = self.peer_reassignments = 0
        self.execution_failures = self.event_cursor = 0

    def manifest(self, args, plan, program, allocator=None, *, estimator=None, world='grid'):
        hashes = {}
        scenario = getattr(args, 'scenario', None)
        for key, filename in INPUT_FILES.items():
            if key in ('scene', 'scenario'):
                if not scenario:
                    continue
                path = scenario.scene if key == 'scene' else scenario.file
            else:
                path = getattr(args, key, None)
            if path and (key != 'station' or args.sites):
                content = path.read_bytes()
                hashes[key] = sha256(content).hexdigest()
                if key == 'air_plan' and hashes[key] != plan.digest:
                    raise ValueError('Plan changed during startup')
                (self.output / filename).write_bytes(content)
        self.config = dict(version=2, upstream=UPSTREAM_COMMIT, source=self.source, software=software(),
                           scenario=scenario.name if scenario else None, hashes=hashes,
                           mode='external' if allocator else args.mode, max_batch=args.max_batch,
                           decision_timeout_s=args.decision_timeout, nav_timeout_s=args.nav_timeout,
                           seed=args.seed, allocator_sha256=allocator.digest if allocator else None,
                           program_sha256=program.digest if program else None,
                           world=world,
                           estimator=estimator.kind if estimator else None,
                           estimator_name=estimator.name if estimator else None,
                           estimator_sha256=estimator.digest if estimator else None,
                           flight=('model' if self.source == 'model' else plan.profile) if plan else None)
        self.config['allocation_budget_s'] = allocation_limit(args.decision_timeout, self.source)
        self.config['roadmap'] = scenario.roadmap if scenario else 'native'
        self.config['upstream'] = UPSTREAM_COMMIT if self.config['roadmap'] == 'upstream' else None
        if image_id := getattr(args, 'fleet_image_sha256', None):
            self.config['software']['fleet_image_sha256'] = image_id
        self.write_manifest()

    def write_manifest(self):
        partial = self.output / 'run.json.tmp'
        partial.write_text(json.dumps(self.config, indent=2, allow_nan=False) + '\n')
        partial.replace(self.output / 'run.json')

    def bind_simulator(self, digest):
        if 'simulator_sha256' in self.config:
            if digest != self.config['simulator_sha256']:
                raise ValueError('PX4 runtime changed during execution')
            return
        content = (self.output / 'flight/simulator.json').read_bytes()
        if sha256(content).hexdigest() != digest or json.loads(content)['profile'] != self.config['flight']:
            raise ValueError('Simulator identity does not match the running flight profile')
        self.config['simulator_sha256'] = digest
        self.write_manifest()

    def bind_platform(self, platform_info):
        if 'platform' in self.config:
            if platform_info != self.config['platform']:
                raise ValueError('Execution platform changed while the run was active')
            return
        if not isinstance(platform_info, dict):
            raise ValueError('Missing ROS platform description')
        if platform_info.get('station_sha256') != self.config['hashes']['station']:
            raise ValueError('Dispatcher and planner station.yaml differ')
        if (self.source == 'field') != (platform_info.get('simulation') is False):
            raise ValueError('Simulation clock and requested execution profile differ')
        if self.config['flight'] == 'gazebo' and not platform_info.get('px4'):
            raise ValueError('Start the shared Gazebo world with px4:=true')
        self.config['platform'] = platform_info
        self.write_manifest()

    def ground(self, name, position, sim, fleet):
        if self.started_sim is not None and self.finished_sim is None:
            if name in self.track:
                self.distance[name] = self.distance.get(name, 0.) + dist(self.track[name], position)
            if self.last_sim is not None and name not in fleet.active and fleet.online[name]:
                self.idle[name] = self.idle.get(name, 0.) + max(0., sim - self.last_sim)
        self.track[name] = position

    def begin(self, fleet, sim):
        self.last_sim = sim
        if not fleet.paused and self.started_sim is None:
            self.started_sim, self.started_wall = sim, monotonic()
            self.waiting.update(dict.fromkeys(fleet.tasks, sim))

    def added(self, label):
        self.finished_sim = self.finished_wall = None
        if self.last_sim is not None:
            self.waiting[label] = self.last_sim

    def dispatched(self, name, label):
        previous = self.last_execution.get(label)
        if previous is not None:
            self.reassignments += 1
            self.interrupt_reassignments += self.last_failure.pop(label, '') == 'interrupted'
            self.peer_reassignments += previous != name
        self.last_execution[label] = name
        self.first_assignment.setdefault(label, self.last_sim - self.waiting.get(label, self.last_sim))

    def terminal(self, label, outcome, evidence):
        self.execution_failures += outcome == 'failed'
        if outcome != 'succeeded':
            self.last_failure[label] = outcome
        else:
            self.proofs[label] = evidence

    def end(self, fleet):
        if (self.started_sim is not None and self.finished_sim is None
                and set(fleet.status.values()) <= {'completed', 'failed', 'impossible'}):
            self.finished_sim, self.finished_wall = self.last_sim, monotonic()

    def metrics(self, fleet):
        sim = self.finished_sim if self.finished_sim is not None else self.last_sim
        wall = self.finished_wall if self.finished_wall is not None else monotonic()
        return dict(distance_m=self.distance, idle_seconds=self.idle,
                    start_s=self.started_sim, finish_s=self.finished_sim,
                    sim_seconds=0 if self.started_sim is None else sim - self.started_sim,
                    wall_seconds=0 if self.started_wall is None else wall - self.started_wall,
                    special_wait_seconds={label: sec for label, sec in self.first_assignment.items()
                                          if fleet.tasks[label].kind == 2},
                    reassignments=self.reassignments,
                    interrupt_reassignments=self.interrupt_reassignments,
                    peer_reassignments=self.peer_reassignments,
                    execution_failures=self.execution_failures,
                    task_counts={state: list(fleet.status.values()).count(state)
                                 for state in set(fleet.status.values())})

    def persist(self, fleet, snapshot, *, track=False):
        events = fleet.events[self.event_cursor:]
        if events and self.last_sim is not None:
            with (self.output / 'events.jsonl').open('a') as stream:
                for event in events:
                    stream.write(json.dumps(dict(sim_s=self.last_sim, **event), allow_nan=False) + '\n')
            self.event_cursor += len(events)
        if track and self.track:
            with (self.output / 'trajectory.csv').open('a') as stream:
                writer = csv.writer(stream)
                if stream.tell() == 0:
                    writer.writerow(['sim_s', 'robot', 'x', 'y'])
                writer.writerows((self.last_sim, name, *pos) for name, pos in self.track.items())
        target = self.output / 'status.json'
        temp = target.with_suffix('.tmp')
        temp.write_text(json.dumps(snapshot, indent=2, allow_nan=False) + '\n')
        temp.replace(target)
