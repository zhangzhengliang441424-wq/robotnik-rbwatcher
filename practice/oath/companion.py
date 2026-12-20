"""Linux companion entry points. Status is read-only. Field control is local and one-shot."""
import argparse
import signal
from pathlib import Path
from time import monotonic, sleep

from air.plan import AIRCRAFT, FlightPlan
from air.preflight import check_camera as check_camera
from air.preflight import plan_summary as plan_summary
from air.preflight import status as status
from air.worker import Connection
from live import serve, session_args, validate
from session import Experiment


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
