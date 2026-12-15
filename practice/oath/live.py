"""Unix-socket transport between ROS 2 and the host OATH session."""
import argparse
import json
from math import isfinite
import os
from pathlib import Path
import signal
import socketserver

from air.plan import FlightPlan
from inspection import ALLOCATION_MODES
from session import Experiment
from station_config import CONFIG


def session_args(parser):
    parser.add_argument('--upstream', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--station', type=Path, default=CONFIG)
    parser.add_argument('--max-batch', type=int, default=1)
    parser.add_argument('--mode', choices=ALLOCATION_MODES, default='oath')
    parser.add_argument('--nav-timeout', type=float, default=420.)
    parser.add_argument('--program', help='Trusted local Python file or installed SHA-256 digest')
    parser.add_argument('--decision-timeout', type=float, default=5.)
    parser.add_argument('--air-plan', type=Path)


def validate(args):
    if (args.max_batch < 1 or not isfinite(args.nav_timeout) or args.nav_timeout <= 0
            or not .1 <= args.decision_timeout <= 60.):
        raise ValueError('Invalid batch size, navigation or decision timeout')
    # The launcher may change directories to keep the Unix socket below sun_path limits.
    base = Path(os.environ.get('OATH_CALLER_DIR', '.')).resolve()
    for key in ('map', 'sites', 'station', 'upstream', 'out', 'air_plan', 'px4_sitl'):
        value = getattr(args, key, None)
        if value:
            setattr(args, key, base / value)
    if args.program and len(args.program) != 64:
        args.program = str(base / args.program)


def sitl_options(args):
    if bool(args.px4_sitl) != bool(args.air_plan):
        raise ValueError('Specify --px4-sitl and --air-plan together')
    if not args.air_plan:
        return {}
    from air.worker import Connection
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
    parser.add_argument('--px4-sitl', type=Path)
    args = parser.parse_args()
    validate(args)
    with Experiment(args, **sitl_options(args)) as experiment:
        serve(experiment, args.socket)


if __name__ == '__main__':
    main()
