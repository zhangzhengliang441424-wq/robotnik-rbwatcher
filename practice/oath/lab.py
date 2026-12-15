"""分步学习和批量复现共用的变电站实验入口。不会连接实机。"""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
from uuid import uuid4

from air.plan import FlightPlan
from allocation_api import cost_table
from demo import Replay
from inspection import ALLOCATION_MODES, BASELINE_MODES
from live import session_args, validate
from model_air import ModelAircraft
from prepare_station import CACHE, ROOT
from scenario import EXPERIMENTS, Scenario
from session import Experiment
from station_config import make_fleet

SKILLS = {1: '拍照', 2: '激光扫描', 3: '空中观测'}
MATCHING = ROOT / 'practice/algorithms/matching.py'


def output_name(command):
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    return ROOT / 'practice/results' / f'{command}-{stamp}-{uuid4().hex[:6]}'


def setup(args):
    scenario = Scenario.load(args.case)
    scenario.configure(args)
    args.upstream = args.upstream or Path(os.getenv('OATH_UPSTREAM', CACHE))
    args.out = args.out or output_name(args.command)
    validate(args)
    plan = FlightPlan.load(args.air_plan, 'sitl') if args.air_plan else None
    return scenario, plan


def inspect_case(args):
    scenario, plan = setup(args)
    fleet = make_fleet(args, plan)
    scenario.check(fleet, plan)
    print(f'场景 {scenario.name}    地图 robot_map    种子 {args.seed}')
    print(f'路网有 {len(fleet.graph.points)} 个点和 {len(fleet.graph.edges)} 条边')
    for name, robot in fleet.robots.items():
        skills = [SKILLS[n] for n, bit in enumerate(robot.capability, 1) if bit]
        print(f'  {name} 在 {robot.xy}，速度 {robot.speed} m/s，可执行 {"、".join(skills)}')
    print(f'开局任务来自 {scenario.sites.name}')
    for t in fleet.tasks.values():
        print(f'  {t.id}  {SKILLS[t.kind]}  {t.pickup}')
    if plan:
        print(f'空中观测点 {", ".join(plan.sites)}，高度 {plan.height} m，单架次往返')
    print('定时事件' if scenario.events else '无定时事件')
    for event in scenario.events:
        print(f"  +{event['at']:g}s  {event['operation']}  {event['data']}")
    print('已检查输入，没有启动执行器或派单。')


def plan_only(args):
    _, plan = setup(args)
    with Experiment(args, plan=plan, source='model', executor=ModelAircraft) as run:
        run.command('start', {})
        fleet = run.fleet
        robots = {k: dict(xy=fleet.robots[k].xy, ready=True, online=True) for k in sorted(run.ground)}
        run.update(dict(robots=robots, results={}, pose_sim_s=0.))
        candidates = fleet.candidates(run.ready)
        if not candidates:
            raise ValueError('首轮没有处于就绪状态的可执行任务')
        tasks, free, _ = candidates
        view = run.algorithm_input()
        view.update(eligible_tasks=[t.id for t in tasks], costs=cost_table(fleet, tasks, free))
        print('从当前位置完成首项任务的预计移动时间，单位为秒。横线表示该设备不能接单。')
        print('任务'.ljust(9), *(r.id.rjust(10) for r in free))
        for task in tasks:
            values = [view['costs'][r.id]['first_s'][task.id] for r in free]
            print(task.id.ljust(10), *(f'{v:10.2f}' if v is not None else '—'.rjust(10) for v in values))
        fleet.allocate(run.ready)
        for batch in fleet.latest.get('batches', []):
            print(f"  {batch['robot']} → {' → '.join(batch['tasks'])}，估计 {batch['estimated_seconds']:.2f} 秒")
        run.save()
        file = run.output / 'decision.json'
        file.write_text(json.dumps(dict(input=view, output=fleet.latest), indent=2, allow_nan=False) + '\n')
        print('仅预览分配，未发出执行命令。输入、竞价与结果保存在', file)


def describe(events, now):
    lines = []
    for event in events:
        kind = event['event']
        if kind in ('offline', 'online'):
            lines.append(event['robot'] + (' 下线' if kind == 'offline' else ' 恢复'))
        if kind in ('executing', 'succeeded', 'failed', 'interrupted'):
            verb = {'executing': '接到', 'succeeded': '完成', 'failed': '失败', 'interrupted': '中断'}[kind]
            lines.append(f"{event['robot']} {verb} {event['task']}")
        if kind == 'added':
            lines.append('新增 ' + event['task'])
    if lines:
        print(f'{now:7.2f}s  ' + '，'.join(lines), flush=True)
    return bool(lines)


def execute(args, *, quiet=False):
    scenario, plan = setup(args)
    virtual = args.backend == 'model'
    if virtual:
        options = dict(plan=plan, source='model', executor=ModelAircraft)
    else:
        if args.step or not plan:
            raise ValueError('PX4 在环需要空地场景，单步暂停只用于离线模型')
        from air.worker import Connection
        build = Path(os.getenv('OATH_PX4_BUILD', ROOT / '.run/PX4-Autopilot/build/px4_sitl_default'))
        options = dict(plan=plan, source='replay', connection=Connection(sitl=build))
    with Experiment(args, **options) as experiment:
        if not quiet:
            print('离线运动学模型' if virtual else '地面回放与 PX4 软件在环', experiment.output, flush=True)
        loop(experiment, args, quiet)
        if not quiet:
            print('实验记录', experiment.output)
        return experiment.output


def loop(experiment, args, quiet):
    from time import monotonic, sleep
    replay = Replay(experiment)
    experiment.command('start', {})
    fleet, scenario = experiment.fleet, args.scenario
    cursor, complete_count = 0, None
    last = monotonic()
    dt = 0.
    while replay.time <= scenario.horizon:
        snapshot = replay.step(dt)
        if not quiet and describe(fleet.events[cursor:], replay.time) and args.step:
            choice = input('回车推进到下一次变化，输入 c 连续运行，q 停止预演 > ').lower()
            if choice == 'q':
                raise KeyboardInterrupt
            if choice == 'c':
                args.step = False
        cursor = len(fleet.events)
        error = snapshot.get('allocation_error') or snapshot.get('algorithm', {}).get('error')
        if error:
            raise RuntimeError(error)
        if experiment.timeline.done and set(fleet.status.values()) <= {'completed', 'failed', 'impossible'}:
            if not experiment.program:
                return
            if complete_count is None:
                complete_count = experiment.program.count
            elif experiment.program.count >= complete_count + 2:
                return
        else:
            complete_count = None
        if args.backend == 'model':
            dt = scenario.tick
        else:
            sleep(.12)
            now = monotonic()
            dt, last = now - last, now
    raise TimeoutError(f'到达实验时限 {scenario.horizon} s，检查未完成任务和设备就绪状态')


def parser_for_lab():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('list', help='查看示例场景与内置算法')
    for cmd, help_text in (('inspect', '查看环境与时间表'), ('plan', '预览首轮分配，不发执行命令'),
                           ('run', '执行一轮实验，可按事件单步推进')):
        p = sub.add_parser(cmd, help=help_text)
        p.add_argument('case', help='示例名或自定义 YAML 文件')
        session_args(p, required=False)
        if cmd == 'run':
            p.add_argument('--step', action='store_true', help='每次任务变化后暂停，仅离线模型')
            p.add_argument('--backend', choices=['model', 'sitl'], default='model')
    batch = sub.add_parser('batch', help='批量对照，可组合多个场景、算法和种子')
    batch.add_argument('cases', nargs='+')
    batch.add_argument('--modes', nargs='+', choices=ALLOCATION_MODES, default=list(BASELINE_MODES))
    batch.add_argument('--allocator', action='append', default=[], help='可多次添加独立算法')
    batch.add_argument('--seeds', nargs='+', type=int, default=[42])
    batch.add_argument('--program')
    batch.add_argument('--out', type=Path)
    batch.add_argument('--upstream', type=Path)
    batch.add_argument('--decision-timeout', type=float, default=5.)
    batch.add_argument('--backend', choices=['model', 'sitl'], default='model')
    check = sub.add_parser('check', help='核验单轮任务、令牌和证据')
    check.add_argument('folder', type=Path)
    compare = sub.add_parser('compare', help='核验并比较已有的同条件实验')
    compare.add_argument('runs', type=Path, nargs='+')
    compare.add_argument('--out', type=Path)
    return parser


def main():
    args = parser_for_lab().parse_args()
    if args.command == 'list':
        print('场景', ', '.join(p.stem for p in sorted(EXPERIMENTS.glob('*.yaml'))))
        print('内置分配算法', ', '.join(ALLOCATION_MODES))
        print('独立分配算法示例', MATCHING)
    elif args.command == 'inspect':
        inspect_case(args)
    elif args.command == 'plan':
        plan_only(args)
    elif args.command == 'run':
        execute(args)
    elif args.command == 'check':
        from check_live import audit
        print(json.dumps(audit(args.folder), indent=2, ensure_ascii=False))
    elif args.command == 'batch':
        from comparison import batch
        batch(args, execute, output_name('batch'))
    elif args.command == 'compare':
        from comparison import compare
        compare(args.runs, args.out or output_name('compare'))


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit('已停止。请保留本轮目录以便复查。')
    except (ValueError, OSError, KeyError, TypeError, RuntimeError) as exc:
        raise SystemExit(f'实验未完成。{exc}') from exc
