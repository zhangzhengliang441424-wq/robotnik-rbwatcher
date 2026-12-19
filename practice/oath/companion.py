"""Linux companion entry points. Status is read-only. Field control is local and one-shot."""
import argparse
import json
import signal
from dataclasses import asdict
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic, sleep

from air.diagnostics import StreamWindow
from air.evidence import Capture, camera_device, frame_digest
from air.link import serial_link
from air.plan import AIRCRAFT, FlightPlan
from air.worker import Connection
from live import serve, session_args, validate
from PIL import Image
from session import Experiment


def plan_summary(plan):
    """Check a field file without opening hardware or exposing surveyed GPS coordinates."""
    return dict(check='plan_only', profile=plan.profile, sha256=plan.digest,
                frame='robot_map', height_m=plan.height,
                views=[dict(site=s.name, equipment=s.equipment,
                            target_ned_relative_to_home_m=[round(v, 4) for v in
                                                           plan.to_ned(s.xy, plan.height, (0, 0, 0))])
                       for s in plan.sites.values()])


def status(args):
    """Read onboard MAVLink only. No heartbeat, command or stream-rate changes."""
    if not 1 <= args.seconds <= 120:
        raise ValueError('Observation window must be 1..120 seconds')
    destination = getattr(args, 'report', None)
    if destination and not args.serial:
        raise ValueError('--report requires a passive --serial check')
    if destination and destination.exists():
        raise ValueError('Choose a new path for the serial report')
    plan = FlightPlan.load(args.air_plan, 'field') if args.air_plan else None
    if plan and not destination:
        print(json.dumps(plan_summary(plan), allow_nan=False), flush=True)
    camera = getattr(args, 'camera', None)
    if camera:
        print(json.dumps(check_camera(camera)), flush=True)
    if not args.serial:
        if not plan and not camera:
            raise ValueError('Specify --serial, --camera or --air-plan to select a check')
        return
    with serial_link(args.serial, args.system, args.baud) as link:
        started = monotonic()
        window = StreamWindow(started) if destination else None
        until = started + args.seconds
        last = 0.
        read_error = False
        while monotonic() < until:
            now = monotonic()
            try:
                state = link.read(now)
            except OSError:
                if not window:
                    raise
                read_error = True
                break
            if window:
                window.sample(link.telemetry.times)
            elif now - last >= 1.:
                if state and not state.problem:
                    report = asdict(state)
                    if plan:
                        report['handoff_blocker'] = state.readiness(plan) or None
                else:
                    missing = sorted(link.telemetry.AGES.keys() - link.telemetry.messages.keys())
                    report = dict(missing=missing, error=state.problem if state else 'waiting for telemetry')
                print(json.dumps(report, allow_nan=False), flush=True)
                last = now
            sleep(.05)
        end = monotonic()
        state = None if read_error else link.telemetry.snapshot(end)
        if window:
            summary = window.summary(end, link.telemetry.times, state, plan)
            if read_error:
                summary['telemetry_problem'] = 'serial read failed'
            with destination.open('x') as stream:
                stream.write(json.dumps(summary, indent=2, allow_nan=False) + '\n')
            print(json.dumps(summary, allow_nan=False), flush=True)
        if not state or state.problem:
            raise RuntimeError('No complete fresh PX4 telemetry at end of observation')


def check_camera(camera):
    with TemporaryDirectory(prefix='oath-check-') as path:
        sample = Capture(camera_device(camera), Path(path))
        try:
            until = monotonic() + 5.
            while monotonic() < until:
                if sample.poll() is True:
                    frame_digest(sample.file)
                    with Image.open(sample.file) as image:
                        return dict(check='camera_only', width=image.width, height=image.height, frame_saved=False)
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
        if aircraft.get('worker_disconnected'):
            raise RuntimeError(f'飞行进程已断开，无法确认降落。请飞手立即确认接管和机载保护。'
                               f'诊断目录 {experiment.output / "flight"}')
        error = state.get('allocation_error') or state.get('algorithm', {}).get('error')
        if error:
            raise RuntimeError(error)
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
    monitor.add_argument('--report', type=Path,
                         help='Save stream timing to a new JSON file instead of printing live GPS and poses')
    monitor.add_argument('--camera', help='Read and validate one local V4L2 frame, then discard it')
    monitor.add_argument('--air-plan', type=Path,
                         help='Validate a field plan offline. Add --serial for read-only telemetry')
    active = sub.add_parser('field', help='Accept one piloted handoff at a surveyed site')
    for command in (monitor, active):
        command.add_argument('--serial', required=command is active)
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
        try:
            status(args)
        except (ValueError, OSError, RuntimeError) as exc:
            parser.error(str(exc))
    elif not args.air_plan:
        parser.error('Field operation requires a separately surveyed --air-plan')
    else:
        field(args)


if __name__ == '__main__':
    main()
