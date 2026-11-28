"""Host OATH solver bridge for the ROS 2 station adapter."""
import argparse
import csv
import json
from dataclasses import replace
from pathlib import Path
import re
import socketserver
from time import monotonic
from uuid import uuid4

import numpy as np
from shapely.geometry import LineString, box

from core import Robot, Task
from inspection import InspectionFleet
from station_roadmap import StationRoadmap


def point(raw):
    x, y = map(float, raw)
    if not np.isfinite((x, y)).all():
        raise ValueError('Coordinates must be finite')
    return x, y


class Experiment:
    def __init__(self, args):
        self.args = args
        self.source = args.upstream / 'lmco/ltl_automaton_planner/ltl_automaton_planner'
        with args.sites.open() as stream:
            rows = list(csv.DictReader(stream))
        self.tasks = [Task(row['task'], 2 if row['type'] == 'special' else 1,
                           (float(row['x']), float(row['y']))) for row in rows]
        self.output = args.out
        self.output.mkdir(parents=True, exist_ok=False)
        self.make_fleet(args.mode)
        self.last_sim = None
        self.track = {}
        self.distance = {}
        self.idle = {}
        self.replanning = {}
        self.sent = {}
        self.started_sim = None
        self.started_wall = None
        self.finished_sim = None
        self.finished_wall = None
        self.waiting = {}
        self.first_assignment = {}
        self.last_execution = {}
        self.last_failure = {}
        self.reassignments = 0
        self.interrupt_reassignments = 0
        self.peer_reassignments = 0
        self.execution_failures = 0
        self.event_cursor = 0

    def make_fleet(self, mode):
        robots = [Robot('robot', (0., 0.), (1, 0), speed=.5),
                  Robot('robot_2', (0., -2.), (1, 1), speed=.25)]
        with np.load(self.args.map) as snap:
            graph = StationRoadmap(self.source, snap['occupancy'], float(snap['resolution']),
                                   snap['origin'], [task.pickup for task in self.tasks], .40, 2400)
        self.fleet = InspectionFleet(graph, robots, self.tasks,
                                     self.source / 'nodes/taskassign_cluster_node.py',
                                     self.args.max_batch, mode)
        self.obstacles = []

    def command(self, operation, data):
        fleet = self.fleet
        if operation == 'step':
            return self.step(data)
        if operation == 'start' or operation == 'resume':
            fleet.paused = False
        elif operation == 'pause':
            fleet.paused = True
        elif operation == 'add_task':
            label = data['id']
            kind = {'normal': 1, 'special': 2}[data['type']]
            if not re.fullmatch(r'[a-zA-Z0-9_-]{1,50}', label):
                raise ValueError('Invalid task ID')
            xy = point(data['xy'])
            if not fleet.graph.point_allowed(xy):
                raise ValueError('Task point fails map clearance')
            fleet.add_task(Task(label, kind, xy, priority=data.get('priority', 'normal')))
            self.finished_sim = self.finished_wall = None
            if self.last_sim is not None:
                self.waiting[label] = self.last_sim
        elif operation == 'set_priority':
            fleet.set_priority(data['id'], data['priority'])
        elif operation in ('offline', 'online', 'fail_task'):
            name = data['robot']
            if name not in fleet.robots:
                raise ValueError('Unknown robot')
            if operation != 'fail_task':
                fleet.set_online(name, operation == 'online')
            if operation in ('offline', 'fail_task') and name in fleet.active:
                self.replanning[name] = 'interrupted' if operation == 'offline' else 'failed'
        elif operation == 'inject_obstacle':
            x, y = point(data['xy'])
            width, length = point(data['size'])
            if not (0.1 <= width <= 6 and 0.1 <= length <= 6):
                raise ValueError('Invalid obstacle dimensions')
            polygon = box(x - width/2, y - length/2, x + width/2, y + length/2)
            fleet.graph.add_obstacle(polygon)
            fleet.geometry_changed()
            self.obstacles.append(dict(xy=[x, y], size=[width, length], name=data.get('name', '')))
            for name, (label, _) in fleet.active.items():
                path = data.get('paths', {}).get(name, [])
                if (not fleet.graph.point_allowed(fleet.tasks[label].pickup)
                        or (len(path) > 1 and LineString(path).intersects(polygon.buffer(.4)))):
                    self.replanning[name] = 'interrupted'
        elif operation == 'reset':
            if fleet.active:
                raise ValueError('Wait for active tasks to finish')
            if self.obstacles:
                raise ValueError('Reset world to remove physical obstacles')
            self.fleet.paused = True
            self.new_run(data.get('mode', fleet.mode))
        elif operation == 'roadmap':
            return dict(nodes=fleet.graph.points, edges=fleet.graph.edges, revision=fleet.graph.revision,
                        frame='robot_map', obstacles=self.obstacles)
        elif operation != 'status':
            raise ValueError('Unknown operation')
        return self.snapshot()

    def new_run(self, mode):
        self.output = self.output.parent / ('oath-reset-' + uuid4().hex[:10])
        self.output.mkdir()
        self.event_cursor = 0
        self.started_sim = self.started_wall = self.last_sim = None
        self.finished_sim = self.finished_wall = None
        self.waiting.clear()
        self.first_assignment.clear()
        self.last_execution.clear()
        self.last_failure.clear()
        self.reassignments = self.interrupt_reassignments = self.peer_reassignments = 0
        self.execution_failures = 0
        self.track.clear()
        self.distance.clear()
        self.idle.clear()
        self.replanning.clear()
        self.sent.clear()
        self.make_fleet(mode)

    def snapshot(self):
        return dict(**self.fleet.snapshot(), obstacles=self.obstacles, metrics=self.metrics())

    def metrics(self):
        elapsed_sim = self.finished_sim if self.finished_sim is not None else self.last_sim
        elapsed_wall = self.finished_wall if self.finished_wall is not None else monotonic()
        return dict(distance_m=self.distance, idle_seconds=self.idle,
                    sim_seconds=0 if self.started_sim is None else elapsed_sim - self.started_sim,
                    wall_seconds=0 if self.started_wall is None else elapsed_wall - self.started_wall,
                    special_wait_seconds={label: sec for label, sec in self.first_assignment.items()
                                          if self.fleet.tasks[label].kind == 2},
                    reassignments=self.reassignments,
                    interrupt_reassignments=self.interrupt_reassignments,
                    peer_reassignments=self.peer_reassignments,
                    execution_failures=self.execution_failures,
                    task_counts={state: list(self.fleet.status.values()).count(state)
                                 for state in set(self.fleet.status.values())})

    def step(self, data):
        fleet = self.fleet
        sim = data['pose_sim_s']
        for name, info in data['robots'].items():
            xy = info['xy']
            if xy is not None:
                position = point(xy)
                if self.started_sim is not None and self.finished_sim is None:
                    if name in self.track:
                        self.distance[name] = self.distance.get(name, 0.) + float(
                            np.linalg.norm(np.subtract(self.track[name], position)))
                    if self.last_sim is not None and name not in fleet.active and fleet.online[name]:
                        self.idle[name] = self.idle.get(name, 0.) + max(0., sim - self.last_sim)
                self.track[name] = position
                fleet.robots[name] = replace(fleet.robots[name], xy=position)
        self.last_sim = sim
        if not fleet.paused and self.started_sim is None:
            self.started_sim, self.started_wall = sim, monotonic()
            self.waiting.update(dict.fromkeys(fleet.tasks, sim))
        for name, (label, token) in list(fleet.active.items()):
            record = data['results'].get(token)
            if record is None:
                if sim - self.sent[token] > self.args.nav_timeout:
                    self.replanning.setdefault(name, 'failed')
                continue
            if record['robot'] != name:
                raise ValueError('Execution result does not match leased robot')
            status = record['outcome']
            outcome = ('succeeded' if status.startswith('succeeded') else
                       self.replanning.get(name, 'failed'))
            self.execution_failures += outcome == 'failed'
            if outcome != 'succeeded':
                self.last_failure[label] = outcome
            fleet.finish(name, token, outcome, record['evidence'])
            self.sent.pop(token)
            self.replanning.pop(name, None)
        ready = {name for name, info in data['robots'].items()
                 if info['xy'] is not None and info['ready'] and info['online']}
        if ready:
            fleet.allocate(available=ready)
        for name in sorted(ready):
            job = fleet.next_job(name)
            if job:
                self.sent[job['token']] = sim
                label = job['task']['id']
                previous_vehicle = self.last_execution.get(label)
                if previous_vehicle is not None:
                    self.reassignments += 1
                    self.interrupt_reassignments += self.last_failure.pop(label, '') == 'interrupted'
                    self.peer_reassignments += previous_vehicle != name
                self.last_execution[label] = name
                self.first_assignment.setdefault(label, sim - self.waiting.get(label, sim))
        commands = []
        for robot, (label, token) in fleet.active.items():
            if robot in self.replanning:
                # The executor records a canceled token even before its first dispatch.
                commands.append(dict(operation='cancel', robot=robot, token=token))
            else:
                task = fleet.tasks[label]
                commands.append(dict(operation='execute', robot=robot, token=token,
                                     skill='lidar' if task.kind == 2 else 'rgb', xy=task.pickup))
        if (self.started_sim is not None and self.finished_sim is None
                and set(fleet.status.values()) <= {'completed', 'failed', 'impossible'}):
            self.finished_sim, self.finished_wall = sim, monotonic()
        self.persist(sim)
        return dict(commands=commands, snapshot=self.snapshot())

    def persist(self, sim):
        events = self.fleet.events[self.event_cursor:]
        if events:
            with (self.output / 'events.jsonl').open('a') as stream:
                for event in events:
                    stream.write(json.dumps(dict(sim_s=sim, **event), allow_nan=False) + '\n')
            self.event_cursor += len(events)
        with (self.output / 'trajectory.csv').open('a') as stream:
            writer = csv.writer(stream)
            if stream.tell() == 0:
                writer.writerow(['sim_s', 'robot', 'x', 'y'])
            writer.writerows((sim, name, *pos) for name, pos in self.track.items())
        target = self.output / 'status.json'
        temp = target.with_suffix('.tmp')
        temp.write_text(json.dumps(self.snapshot(), indent=2, allow_nan=False) + '\n')
        temp.replace(target)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('upstream', 'map', 'sites', 'out'):
        parser.add_argument('--' + name, type=Path, required=True)
    parser.add_argument('--socket', required=True)
    parser.add_argument('--max-batch', type=int, default=1)
    parser.add_argument('--mode', choices=['oath', 'euclid_nearest', 'dijkstra_nearest'], default='oath')
    parser.add_argument('--nav-timeout', type=float, default=420)
    args = parser.parse_args()
    if args.max_batch < 1 or args.nav_timeout <= 0:
        parser.error('Batch size and timeout must be positive')
    experiment = Experiment(args)

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            try:
                request = json.loads(self.rfile.readline(1000000))
                answer = experiment.command(request['operation'], request.get('data', {}))
                response = dict(success=True, result=answer)
            except (ValueError, KeyError, TypeError, RuntimeError) as exc:
                response = dict(success=False, error=str(exc))
            self.wfile.write((json.dumps(response, allow_nan=False) + '\n').encode())

    with socketserver.UnixStreamServer(args.socket, Handler) as server:
        print(f'OATH planner ready, experiment directory {args.out}', flush=True)
        server.serve_forever()


if __name__ == '__main__':
    main()
