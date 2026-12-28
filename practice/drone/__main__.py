"""Start the station and operate PX4 independently of an allocation algorithm."""
import argparse
import json
import subprocess
import sys
from pathlib import Path

from .air.plan import FlightPlan
from .client import Drone
from .display import PHASES, show_sites, show_status
from .records import archive, check, sites
from .runtime import PLANS, handoff, start


def parser():
    root = argparse.ArgumentParser(prog='bash robotnik.sh drone',
                                   description='变电站无人机。先 setup、sites、start，再在另一个终端 status 和 fly。')
    sub = root.add_subparsers(dest='command', required=True)
    sub.add_parser('setup', help='准备专用环境，默认 Gazebo。可选 --sitl 或 --host')
    tests = sub.add_parser('test', help='无人机接口和飞控检查，不连接任何实体设备')
    tests.add_argument('--bench', action='store_true', help='追加虚拟串口、模拟相机和一次性飞控交接检查')
    views = sub.add_parser('sites', help='离线查看停机点和允许的观察点')
    run = sub.add_parser('start', help='前台启动仿真和飞控，等待你的程序发任务')
    for command in (views, run):
        command.add_argument('--backend', choices=['gazebo', 'sitl'], default='gazebo')
        command.add_argument('--plan', type=Path, help='自定义仿真点位文件')
    run.add_argument('--name', help='practice/results 下的新目录名')
    display = run.add_mutually_exclusive_group()
    display.add_argument('--gui', action='store_true', help='在本机显示 Gazebo 和 RViz')
    display.add_argument('--attach', action='store_true', help='使用手动启动的 px4:=true 场景，退出时保留场景')
    status = sub.add_parser('status', help='当前飞控与任务状态')
    wait = sub.add_parser('ready', help='等待稳定的飞行前检查')
    wait.add_argument('--timeout', type=float, default=300.)
    for command in (views, status, wait):
        command.add_argument('--json', action='store_true', help='输出机器可读的完整数据')
    visit = sub.add_parser('fly', help='仿真单次往返，等待取图和返航回执')
    visit.add_argument('site', help='例如 N08')
    visit.add_argument('--no-wait', action='store_true', help='只提交，打印任务编号')
    for action, description in [('cancel', '按编号请求取消'), ('result', '按编号取回结果')]:
        sub.add_parser(action, help=description).add_argument('token')
    sub.add_parser('stop', help='关闭空闲的仿真飞控，保留已有的外部场景')
    verify = sub.add_parser('check', help='离线核对回执、着陆和相机图像')
    verify.add_argument('directory', type=Path)
    verify.add_argument('--expect', nargs='+', help='按顺序列出预期观察点')
    copy = sub.add_parser('archive', help='只打包成功的仿真证据，不含大体积 PX4 日志')
    copy.add_argument('directory', type=Path)
    copy.add_argument('--out', required=True, type=Path)
    copy.add_argument('--track', action='store_true', help='为原始 Gazebo 会话另存位置数据 CSV 和轨迹图 SVG')
    monitor = sub.add_parser('monitor', help='现场只读检查，可单独验证计划、相机或串口')
    monitor.add_argument('--seconds', type=float, default=10.)
    monitor.add_argument('--report', type=Path)
    active = sub.add_parser('handoff', help='实机专用，飞手起飞后接受一次指定点交接。使用前阅读 docs/PX4.md')
    for command in (monitor, active):
        command.add_argument('--air-plan', type=Path, required=command is active)
        command.add_argument('--serial', required=command is active)
        command.add_argument('--camera', required=command is active)
        command.add_argument('--baud', type=int, default=921600)
        command.add_argument('--system', type=int, default=1)
    active.add_argument('--permit-site', required=True)
    active.add_argument('--permit-seconds', type=float, default=90.)
    active.add_argument('--name')
    return root


def flight(client, args):
    token = client.submit(args.site)
    print('任务编号', token, flush=True)
    if args.no_wait:
        return
    previous = None

    def report(state):
        nonlocal previous
        if state['phase'] != previous:
            previous = state['phase']
            print('飞行阶段', PHASES.get(previous, previous), flush=True)

    try:
        result = client.wait(token, on_update=report)
    except KeyboardInterrupt:
        print('命令行已中断。任务仍由飞控管理，使用 drone status 确认，取消请用 drone cancel', token)
        raise
    print_data(result)
    if result['outcome'] != 'succeeded':
        raise RuntimeError('飞行任务未成功')


def print_data(data):
    print(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), flush=True)


def main():
    args = parser().parse_args()
    client = Drone()
    command = args.command
    if command == 'sites':
        plan = FlightPlan.load(args.plan or PLANS / f'air-{args.backend}.json', args.backend)
        if args.json:
            print_data(dict(profile=plan.profile, frame='robot_map', home_xy=plan.home, sites=sites(plan)))
        else:
            show_sites(plan)
    elif command == 'start':
        start(args)
    elif command == 'status':
        (print_data if args.json else show_status)(client.status())
    elif command == 'ready':
        if not 0 < args.timeout <= 1800:
            raise ValueError('等待时间应在 0 至 1800 秒内')
        (print_data if args.json else show_status)(client.wait_ready(args.timeout))
    elif command == 'fly':
        flight(client, args)
    elif command == 'result':
        print_data(client.result(args.token))
    elif command == 'cancel':
        print(client.cancel(args.token))
    elif command == 'stop':
        print(client.stop())
    elif command == 'check':
        print_data(check(args.directory, args.expect))
    elif command == 'archive':
        print_data(archive(args.directory, args.out, track=args.track))
    elif command == 'test':
        from .verify import verify
        verify(args.bench)
    elif command == 'monitor':
        from .air.preflight import status
        status(args)
    elif command == 'handoff':
        print_data(handoff(args))
    elif command == 'setup':
        print('请在仓库根目录使用 bash robotnik.sh drone setup')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
    except (OSError, ValueError, RuntimeError, KeyError, TypeError, subprocess.SubprocessError) as exc:
        print('无人机操作未完成，' + str(exc), file=sys.stderr)
        raise SystemExit(1) from None
