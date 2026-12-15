"""Linux companion entry points. Status is read-only. Field control is local and one-shot."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import signal
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from air.evidence import Capture, frame_digest
from air.link import serial_link
from air.plan import AIRCRAFT, FlightPlan
from air.worker import Connection
from live import serve, session_args, validate
from session import Experiment


def status(args):
    """Read onboard MAVLink only. No heartbeat, command or stream-rate changes."""
    if not 1 <= args.seconds <= 120:
        raise ValueError('Observation window must be 1..120 seconds')
    with serial_link(args.serial, args.system, args.baud) as link:
        until = monotonic() + args.seconds
        last = 0.
        state = None
        while monotonic() < until:
            now = monotonic()
            state = link.read(now)
            if now - last >= 1.:
                if state and not state.problem:
                    report = asdict(state)
                else:
                    missing = sorted(link.telemetry.AGES.keys() - link.telemetry.messages.keys())
                    report = dict(missing=missing, error=state.problem if state else 'waiting for telemetry')
                print(json.dumps(report, allow_nan=False), flush=True)
                last = now
            sleep(.05)
        if not state or state.problem:
            raise RuntimeError('No complete fresh PX4 telemetry at end of observation')


def check_camera(camera):
    with TemporaryDirectory(prefix='oath-check-') as path:
        sample = Capture(camera, Path(path))
        try:
            until = monotonic() + 5.
            while monotonic() < until:
                if sample.poll() is True:
                    frame_digest(sample.file)
                    return
                sleep(.1)
            raise ValueError('V4L2 preflight failed')
        finally:
            sample.close()


def standalone(experiment):
    def interrupt(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    if not experiment.program:
        experiment.command('add_task', dict(id='field_visit', type='aerial', site=experiment.permit))
    experiment.command('start', {})
    start, previous = monotonic(), None
    while True:
        now = monotonic()
        state = experiment.step(dict(robots={}, results={}, pose_sim_s=now - start))['snapshot']
        aircraft = state['robots'][AIRCRAFT]
        current = aircraft['phase'], aircraft.get('reason')
        if current != previous:
            print(*current, flush=True)
            previous = current
        if state.get('algorithm', {}).get('error'):
            raise RuntimeError(state['algorithm']['error'])
        if 'completed' in experiment.fleet.status.values():
            print('Confirmed landing and observation', experiment.output)
            return
        if aircraft['phase'] == 'locked' or now - start > 10 and aircraft['phase'] == 'unknown':
            raise RuntimeError(f"Check aircraft and pilot control. {current}")
        if aircraft['phase'] == 'handoff' and not aircraft.get('armed', True):
            print('Awaiting terminal flight status', flush=True)
        sleep(.15)


def field(args):
    validate(args)
    plan = FlightPlan.load(args.air_plan, 'field')
    if bool(args.socket) != bool(args.map) or bool(args.socket) != bool(args.sites):
        raise ValueError('Joint ROS operation requires --socket, --map and --sites together')
    connection = Connection(serial=args.serial, system=args.system, baud=args.baud,
                            camera=args.camera, permit=args.permit_site, permit_seconds=args.permit_seconds)
    connection.validate(plan)
    check_camera(args.camera)
    with Experiment(args, plan=plan, connection=connection, source='field') as experiment:
        print(f'Local one-shot authorization for {args.permit_site}, plan {plan.digest}', flush=True)
        if args.socket:
            serve(experiment, args.socket)
        else:
            standalone(experiment)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    monitor = sub.add_parser('status', help='Read-only telemetry')
    monitor.add_argument('--seconds', type=float, default=10.)
    active = sub.add_parser('field', help='Accept one piloted handoff at a surveyed site')
    for command in (monitor, active):
        command.add_argument('--serial', required=True)
        command.add_argument('--baud', type=int, default=921600)
        command.add_argument('--system', type=int, default=1)
    session_args(active)
    active.add_argument('--camera', required=True)
    active.add_argument('--permit-site', required=True)
    active.add_argument('--permit-seconds', type=float, default=90.)
    active.add_argument('--socket', help='Private local path for the joint ROS station only')
    active.add_argument('--map', type=Path)
    active.add_argument('--sites', type=Path)
    args = parser.parse_args()
    if args.command == 'status':
        status(args)
    elif not args.air_plan:
        parser.error('Field operation requires a separately surveyed --air-plan')
    else:
        field(args)


if __name__ == '__main__':
    main()
