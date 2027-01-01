"""ROS-free air/ground replay. Ground robots follow graph edges, PX4 runs actual SIH."""
import argparse
import json
from math import dist, isfinite
from pathlib import Path
from time import monotonic, sleep

from air.plan import AIRCRAFT
from live import session_args, sitl_options, validate
from prepare_station import ROOT
from session import Experiment

HERE = Path(__file__).resolve().parent


def route(graph, start, goal):
    if hasattr(graph, 'shortest_path'):
        return graph.shortest_path(start, goal)
    target = graph.index[goal]
    costs, previous = graph.shortest(graph.graph, target)
    total, current = min((length + costs[v], v) for v, length in graph.connectors(start))
    if not isfinite(total):
        raise ValueError('No route in the replay graph')
    path = [graph.points[current]]
    while current != target:
        current = previous[current]
        path.append(graph.points[current])
    return path


def move(position, path, distance):
    while path:
        gap = dist(position, path[0])
        if gap > distance:
            return tuple(a + (b - a) * distance / gap for a, b in zip(position, path[0]))
        distance -= gap
        position = path.pop(0)
    return position


class Replay:
    def __init__(self, experiment):
        self.run = experiment
        self.positions = {k: experiment.fleet.robots[k].xy for k in sorted(experiment.ground)}
        self.results, self.jobs = {}, {}
        self.time = 0.
        (experiment.output / 'replay').mkdir()

    def start(self, timeout=120.):
        """Keep the experiment paused until the simulator can accept the first bid."""
        if self.run.air and self.run.source == 'replay':
            deadline = monotonic() + timeout
            while True:
                aircraft = self.step(0.)['robots'][AIRCRAFT]
                if aircraft['ready']:
                    break
                reason = aircraft.get('reason') or aircraft.get('phase')
                if (monotonic() >= deadline or aircraft['phase'] == 'locked'
                        or reason in ('flight process disconnected', 'flight process exited')):
                    raise RuntimeError(f'PX4 自检未通过，实验尚未开始。{reason}')
                sleep(.12)
        self.run.command('start', {})

    def step(self, dt):
        self.time += dt
        if self.run.source == 'model':
            for executor in self.run.executors.values():
                executor.advance(dt)
        fleet = self.run.fleet
        for name, (token, path) in list(self.jobs.items()):
            xy = move(self.positions[name], path, dt * fleet.robots[name].speed)
            self.positions[name] = xy
            if not path:
                label, active = fleet.active[name]
                if token != active:
                    raise RuntimeError('Replay lost its execution lease')
                file = Path('replay', token + '.json')
                payload = dict(task=label, token=token, simulated=True, xy=xy, sim_s=self.time)
                (self.run.output / file).write_text(json.dumps(payload) + '\n')
                self.results[token] = dict(robot=name, outcome='succeeded', evidence=str(file))
                del self.jobs[name]
        data = dict(robots={k: dict(xy=xy, ready=True, online=True) for k, xy in self.positions.items()},
                    results=self.results, pose_sim_s=self.time)
        frame = self.run.step(data)
        air = frame['snapshot']['robots'].get(AIRCRAFT, {})
        if air.get('worker_disconnected'):
            raise RuntimeError(f"PX4 执行进程已断开，任务未确认。{air['reason']}，见 {self.run.output / 'flight'}")
        for cmd in frame['commands']:
            name, token = cmd['robot'], cmd['token']
            if cmd['operation'] == 'cancel':
                self.jobs.pop(name, None)
                self.results[token] = dict(robot=name, outcome='cancelled', evidence='')
            elif name not in self.jobs:
                self.jobs[name] = token, route(fleet.graph, self.positions[name], cmd['xy'])
        return frame['snapshot']


def run(args):
    validate(args)
    if not .1 <= args.ground_rate <= 20 or not 1 <= args.timeout <= 3600:
        raise ValueError('Invalid replay rate or timeout')
    with Experiment(args, source='replay', **sitl_options(args)) as experiment:
        print(experiment.output, flush=True)
        replay = Replay(experiment)
        replay.start()
        until = monotonic() + args.timeout
        previous = None
        settled = None
        last = monotonic()
        while monotonic() < until:
            now = monotonic()
            state = replay.step((now - last) * args.ground_rate)
            last = now
            air = state['robots'][AIRCRAFT]
            algorithm = state['algorithm']
            summary = (air['phase'], dict(experiment.fleet.status))
            if previous != summary:
                print(f"t={args.timeout - until + now:.1f}s", *summary, flush=True)
                previous = summary
            if state.get('allocation_error') or state.get('estimator', {}).get('error'):
                raise RuntimeError(state.get('allocation_error') or state['estimator']['error'])
            if algorithm['error'] or 'failed' in experiment.fleet.status.values() or air['phase'] == 'locked':
                raise RuntimeError(algorithm['error'] or air['reason'] or 'Replay failed')
            if set(experiment.fleet.status.values()) == {'completed'}:
                if settled is None:
                    settled = algorithm['decisions']
                if algorithm['decisions'] >= settled + 2:
                    if args.program == str(HERE / 'programs/ground_air_review.py') and not (
                            {'G08', 'A08', 'R08'} <= experiment.record.proofs.keys()):
                        raise RuntimeError('Demonstration did not complete the review chain')
                    print('Completed', experiment.output, flush=True)
                    return
            else:
                settled = None
            sleep(.1)
        raise TimeoutError(f"Replay timed out. Last flight state {experiment.air_info}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    session_args(parser)
    parser.add_argument('--map', type=Path, default=ROOT / '.run/oath/occupancy.npz')
    parser.add_argument('--sites', type=Path, default=HERE / 'fixtures/station-coop.csv')
    parser.add_argument('--px4-sitl', type=Path, default=ROOT / '.run/PX4-Autopilot/build/px4_sitl_default')
    parser.add_argument('--ground-rate', type=float, default=2.)
    parser.add_argument('--timeout', type=float, default=200.)
    parser.set_defaults(air_plan=HERE / 'fixtures/air-sitl.json', program=str(HERE / 'programs/ground_air_review.py'))
    run(parser.parse_args())


if __name__ == '__main__':
    main()
