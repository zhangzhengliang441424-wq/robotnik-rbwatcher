"""Unix-socket transport between ROS 2 and the host OATH session."""
import argparse
import json
import os
import re
import signal
import socketserver
from math import isfinite
from pathlib import Path

from air.plan import FlightPlan
from estimators import BUILTIN_ESTIMATORS, DEFAULT_ESTIMATOR, ESTIMATOR_ALIASES
from policies import MODE_CHOICES, resolve_allocator_mode
from session import Experiment
from station_config import CONFIG


def session_args(parser, *, required=True):
    parser.add_argument('--upstream', type=Path, required=required)
    parser.add_argument('--out', type=Path, required=required)
    if required:
        parser.add_argument('--station', type=Path, default=CONFIG)
        parser.add_argument('--air-plan', type=Path)
    parser.add_argument('--max-batch', type=int, default=1 if required else None,
                        help='每台设备每轮最多分得几项任务，场景模式默认读取 YAML')
    method = parser.add_mutually_exclusive_group()
    method.add_argument('--mode', choices=MODE_CHOICES, default='dijkstra_nearest')
    method.add_argument('--allocator', help='Python allocate(snapshot) module or installed SHA-256')
    parser.add_argument('--estimator', default=DEFAULT_ESTIMATOR,
                        help='地图预处理/距离估计器：euclidean（默认）、grid、halton_oath 或自定义 estimate(request) 插件/SHA-256')
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--nav-timeout', type=float, default=420.)
    parser.add_argument('--program', help='Trusted local Python file or installed SHA-256 digest')
    parser.add_argument('--decision-timeout', type=float, default=5.)


def validate(args):
    if not 0 <= args.seed < 2**32:
        raise ValueError('Seed must be an unsigned 32-bit integer')
    live_engine = bool(getattr(args, 'fleet_engine', None) or getattr(args, 'gazebo_engine', None))
    unlimited = (args.decision_timeout == 0 and getattr(args, 'backend', 'model') == 'model' and not live_engine)
    if (not 1 <= args.max_batch <= 50 or not isfinite(args.nav_timeout) or args.nav_timeout <= 0
            or (not unlimited and not .1 <= args.decision_timeout <= 60.)):
        raise ValueError('Invalid batch size, navigation or decision timeout')
    if (getattr(args, 'backend', None) == 'gazebo' or live_engine) and args.decision_timeout > 5:
        raise ValueError('Gazebo decision budget exceeds the 5 s bridge limit')
    # The launcher may change directories to keep the Unix socket below sun_path limits.
    base = Path(os.environ.get('OATH_CALLER_DIR', '.')).resolve()
    for key in ('map', 'sites', 'station', 'upstream', 'out', 'air_plan', 'px4_sitl'):
        value = getattr(args, key, None)
        if value:
            setattr(args, key, base / value)
    for name in ('program', 'allocator'):
        value = getattr(args, name, None)
        if value and not re.fullmatch('[0-9a-f]{64}', str(value)):
            setattr(args, name, str(base / value))
    est = getattr(args, 'estimator', None)
    if (est and est not in BUILTIN_ESTIMATORS and est not in ESTIMATOR_ALIASES
            and not re.fullmatch('[0-9a-f]{64}', str(est))):
        args.estimator = str(base / est)


def sitl_options(args):
    engine = getattr(args, 'gazebo_engine', None)
    if bool(args.px4_sitl or engine) != bool(args.air_plan):
        raise ValueError('Select an air scene and its matching simulator together')
    if not args.air_plan:
        return {}
    from air.worker import Connection
    if engine:
        plan = FlightPlan.load(args.air_plan, 'gazebo')
        return dict(plan=plan, connection=Connection(gazebo=engine))
    plan = FlightPlan.load(args.air_plan, 'sitl')
    return dict(plan=plan, connection=Connection(sitl=args.px4_sitl))


def serve(experiment, address):
    class Handler(socketserver.StreamRequestHandler):
        timeout = 8.

        def handle(self):
            try:
                line = self.rfile.readline(1_000_000)
                if not line.endswith(b'\n'):
                    raise ValueError('Incomplete or oversized request')
                request = json.loads(line)
                if not isinstance(request, dict):
                    raise ValueError('Expected an object')
                answer = experiment.command(request['operation'], request.get('data', {}))
                response = dict(success=True, result=answer)
            except (ValueError, KeyError, TypeError, RuntimeError, OverflowError, OSError) as exc:
                response = dict(success=False, error=str(exc))
            self.wfile.write((json.dumps(response, allow_nan=False) + '\n').encode())

    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    with socketserver.UnixStreamServer(address, Handler) as server:
        os.chmod(address, 0o600)
        server.timeout = .3
        print(f'OATH planner ready, experiment directory {experiment.output}', flush=True)
        try:
            while not stopping:
                server.handle_request()
        finally:
            Path(address).unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    session_args(parser)
    for name in ('map', 'sites'):
        parser.add_argument('--' + name, type=Path, required=True)
    parser.add_argument('--socket', required=True)
    parser.add_argument('--fleet-engine', choices=['podman', 'docker'], help=argparse.SUPPRESS)
    backend = parser.add_mutually_exclusive_group()
    backend.add_argument('--px4-sitl', type=Path)
    backend.add_argument('--gazebo-engine', choices=['podman', 'docker'])
    parser.add_argument('--scenario')
    parser.add_argument('--target', help='Shared ground task ID in an enabled simulation scenario')
    parser.set_defaults(max_batch=None)
    args = parser.parse_args()
    if args.scenario:
        from scenario import Scenario
        path = Path(os.environ.get('OATH_CALLER_DIR', '.')) / args.scenario
        Scenario.load(path if path.is_file() else args.scenario).configure(args)
    elif args.target is not None:
        parser.error('--target requires a shared-goal scenario')
    elif args.max_batch is None:
        args.max_batch = 1
    validate(args)
    if args.fleet_engine and args.gazebo_engine and args.fleet_engine != args.gazebo_engine:
        parser.error('地面与空中执行器必须使用同一个仿真容器')
    if engine := args.fleet_engine or args.gazebo_engine:
        from gazebo.lifecycle import fleet_image_id
        args.fleet_image_sha256 = fleet_image_id(engine)
    args.mode, args.allocator = resolve_allocator_mode(args.mode, args.allocator)
    with Experiment(args, **sitl_options(args)) as experiment:
        serve(experiment, args.socket)


if __name__ == '__main__':
    main()
