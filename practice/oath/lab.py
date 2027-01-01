"""分步学习和批量复现共用的变电站实验入口。不会连接实机。"""
import argparse
import json
import os
import subprocess
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

from air.plan import FlightPlan
from allocation_api import planning_context
from batch_plan import ARRIVALS, BACKENDS, LOCALIZATIONS, gazebo_options
from demo import Replay
from estimators import BUILTIN_ESTIMATORS, DEFAULT_ESTIMATOR, ESTIMATOR_ALIASES
from grid_world import GridNavigation
from live import session_args, validate
from model_air import ModelAircraft
from policies import ALLOCATION_MODES, MODE_CHOICES, PLUGIN_ALIASES, resolve_allocator_mode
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
    if args.command != 'inspect':
        args.mode, args.allocator = resolve_allocator_mode(args.mode, getattr(args, 'allocator', None))
    args.upstream = args.upstream or Path(os.getenv('OATH_UPSTREAM', CACHE))
    args.out = args.out or output_name(args.command)
    validate(args)
    backend = getattr(args, 'backend', None)
    args.localization, args.arrival = gazebo_options(backend, args)
    if getattr(args, 'gui', False) and backend != 'gazebo':
        raise ValueError('--gui 仅用于 --backend gazebo')
    scenario.check_backend(backend or 'model')
    gazebo = backend == 'gazebo'
    if gazebo:
        if scenario.flight and not scenario.gazebo:
            raise ValueError('空地场景需要 air_gazebo 飞行计划')
        args.air_plan = scenario.gazebo
    if backend == 'sitl' and not scenario.flight:
        raise ValueError('PX4 软件在环只适用于空地场景')
    plan = FlightPlan.load(args.air_plan, 'gazebo' if gazebo else 'sitl') if args.air_plan else None
    return scenario, plan


def inspect_case(args):
    scenario, plan = setup(args)
    fleet = make_fleet(args, plan, estimator=False)
    scenario.check(fleet, plan)
    print(f'场景 {scenario.name}    地图 robot_map    种子 {args.seed}')
    if isinstance(fleet.graph, GridNavigation):
        print(f'执行世界 grid（确定性安全占据栅格，步幅 {fleet.graph.stride}，节点 {len(fleet.graph._coarse_xy)}）')
    else:
        print(f'路网有 {len(fleet.graph.points)} 个点和 {len(fleet.graph.edges)} 条边')
    print(f'地图预处理/距离估计器 {getattr(args, "estimator", DEFAULT_ESTIMATOR)}')
    print(f'每轮每车最多 {args.max_batch} 项，离线步长 {scenario.tick:g} 秒，时限 {scenario.horizon:g} 秒')
    for name, robot in fleet.robots.items():
        skills = [SKILLS[n] for n, bit in enumerate(robot.capability, 1) if bit]
        print(f'  {name} 在 {robot.xy}，速度 {robot.speed} m/s，可执行 {"、".join(skills)}')
    for key, site in scenario.alternatives:
        print(f'任选一种方式完成 {key}，地面拍照或航拍 {site}')
    print(f'开局任务来自 {scenario.sites.name}')
    for t in fleet.tasks.values():
        print(f'  {t.id}  {SKILLS[t.kind]}  {t.pickup}')
    if scenario.shared_goal:
        for task, site in scenario.shared_goal.views.items():
            suffix = '（本轮选择）' if args.target == task else ''
            print(f'协同目标 {task} → {site}　{fleet.tasks[task].equipment}{suffix}')
    if plan:
        print(f'空中观测点 {", ".join(plan.sites)}，模型与独立飞控高度 {plan.height:g} m，单架次往返')
        if scenario.gazebo:
            shared = FlightPlan.load(scenario.gazebo, 'gazebo')
            print(f'共用 Gazebo 世界的航高为 {shared.height:g} m，使用 {scenario.gazebo.name}')
    print('定时事件' if scenario.events else '无定时事件')
    for event in scenario.events:
        print(f"  +{event['at']:g}s  {event['operation']}  {event['data']}")
    print('已检查输入，没有启动执行器或派单。')


class PreviewAircraft:
    """An idle launch pad for a first-round bid. No flight process or dispatch method."""
    def __init__(self, plan, connection, output):
        if plan.profile not in ('sitl', 'gazebo') or connection is not None:
            raise ValueError('仅可预览仿真飞行计划')
        self.home = plan.home

    def observe(self):
        return dict(phase='idle', xy=self.home, z=0., ready=True, token=None, result=None)

    def close(self):
        pass


def plan_only(args):
    _, plan = setup(args)
    if plan:
        print(f'按 {args.backend} 的飞行计划预览，观察点高度 {plan.height:g} m。')
    source = 'model' if args.backend == 'model' else 'preview'
    with Experiment(args, plan=plan, source=source, executor=PreviewAircraft) as run:
        run.command('start', {})
        fleet = run.fleet
        robots = {k: dict(xy=fleet.robots[k].xy, ready=True, online=True) for k in sorted(run.ground)}
        run.update(dict(robots=robots, results={}, pose_sim_s=0.))
        if run.program and run.program.error:
            raise RuntimeError(run.program.error)
        candidates = fleet.candidates(run.ready)
        if not candidates:
            raise ValueError('首轮没有处于就绪状态的可执行任务')
        tasks, free, _ = candidates
        if fleet.estimator is not None:
            ground_free = [r for r in free if fleet.models[r.id] is fleet.ground]
            ground_tasks = [t for t in tasks if fleet.routing.get(t.kind, fleet.ground) is fleet.ground]
            if ground_free and ground_tasks:
                fleet.estimator.query(fleet.graph, ground_free, ground_tasks)
            est = fleet.estimator.status()
            print(f"地图预处理/距离估计器 {est['name']}（预处理 {est['preprocess_ms']:.2f} ms）")
        view = run.algorithm_input()
        local_map = run.output / 'occupancy.npz'
        view.update(planning_context(fleet, tasks, free, map_path=local_map if local_map.is_file() else None))
        print('从当前位置到首项任务的预计移动时间，单位为秒。无人机计往返，横线表示无法接单。')
        print('下表展示当前估计器代价；原始占据栅格与欧氏代价均已透传给外部分配器。')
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
        if kind == 'allocation':
            items = [f"{b['robot']} → {' → '.join(b['tasks'])}（预计 {b['estimated_seconds']:.1f} 秒）"
                     for b in event['batches']]
            lines.append(f"第 {event['round']} 轮分配　" + '，'.join(items))
        if kind == 'shared_goal':
            lines.append(f"协同目标 {event['task']}，生成 {event['aerial']} 在 {event['site']} 观测")
        if kind == 'priority':
            lines.append(f"{event['task']} 优先级改为 {event['priority']}")
        if kind == 'algorithm' and event['operation'] == 'add_task':
            origin = event['data'].get('review_of', '')
            lines.append('程序根据 ' + origin + ' 的证据发起复检' if origin else '程序追加任务')
        if kind in ('offline', 'online'):
            lines.append(event['robot'] + (' 下线' if kind == 'offline' else ' 恢复'))
        if kind in ('executing', 'succeeded', 'failed', 'interrupted'):
            verb = {'executing': '接到', 'succeeded': '完成', 'failed': '失败', 'interrupted': '中断'}[kind]
            lines.append(f"{event['robot']} {verb} {event['task']}")
        if kind == 'added':
            lines.append('新增 ' + event['task'])
        if kind == 'scheduled' and event['result'] != 'applied':
            lines.append(f"跳过已派发任务的定时变化 {event['operation']}")
        if kind in ('failed', 'interrupted', 'algorithm_error', 'allocator_error') and event.get('reason'):
            lines.append(event['reason'])
    if lines:
        print(f'{now:7.2f}s  ' + '，'.join(lines), flush=True)
    return bool(lines)


def trace(folder, step=False):
    """Read a saved event stream. No policy code, flight process or ROS bridge is started."""
    from itertools import groupby

    status = json.loads((folder / 'status.json').read_text())
    start = status['metrics'].get('start_s')
    events = [json.loads(line) for line in (folder / 'events.jsonl').read_text().splitlines()]
    if start is None:
        start = next((e['sim_s'] for e in events if e['event'] == 'executing'), 0.)
    alloc_name = (status.get('allocator') or {}).get('name') or status['mode']
    est_name = (status.get('estimator') or {}).get('name')
    method_label = f'{alloc_name} [{est_name}]' if est_name else alloc_name
    print(f"只读回放　{method_label}　时间从实验开始计算")
    for stamp, group in groupby(events, key=lambda event: max(0., event['sim_s'] - start)):
        if describe(group, stamp) and step:
            answer = input('回车看下一步，输入 c 连续查看，q 退出 > ').lower()
            if answer == 'q':
                return
            step = answer != 'c'
    print('记录末尾的任务状态', status['metrics']['task_counts'])


def execute(args, *, quiet=False):
    scenario, plan = setup(args)
    if args.backend == 'gazebo':
        from gazebo.trial import trial
        return trial(args, plan, quiet=quiet)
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
            from check_live import audit
            print('实验记录', experiment.output)
            report = audit(experiment.output)
            print(f"通过核验 {report['completed']}/{report['tasks']}，可用 lab trace 回看派单顺序。")
        return experiment.output


def loop(experiment, args, quiet):
    from time import monotonic, sleep
    replay = Replay(experiment)
    if args.backend == 'sitl' and not quiet:
        print('正在等待 PX4 自检，实验计时尚未开始。', flush=True)
    replay.start()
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
        error = (snapshot.get('allocation_error') or snapshot.get('algorithm', {}).get('error')
                 or snapshot.get('estimator', {}).get('error'))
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
    target_help = '选择协同目标的地面任务编号，例如 paired --target L01'
    arrival_help = 'Gazebo 地面到点标准。position 只看位置（默认），pose 还检查朝向'
    localization_help = 'Gazebo 地面定位。truth 使用仿真真值（默认），amcl 使用激光和里程计估计位置'
    for cmd, help_text in (('inspect', '查看环境与时间表'), ('plan', '预览首轮分配，不发执行命令'),
                           ('run', '执行一轮实验，可按事件单步推进')):
        p = sub.add_parser(cmd, help=help_text)
        p.add_argument('case', help='示例名或自定义 YAML 文件')
        p.add_argument('--target', help=target_help)
        if cmd == 'inspect':
            p.add_argument('--upstream', type=Path)
            p.add_argument('--seed', type=int, default=42)
            p.add_argument('--estimator', default=DEFAULT_ESTIMATOR)
            p.set_defaults(out=None, mode='nearest', nav_timeout=420., decision_timeout=5.)
        else:
            session_args(p, required=False)
            p.add_argument('--backend', choices=BACKENDS, default='model',
                           help='选择执行环境。plan 只读取对应配置，不启动仿真')
        if cmd == 'run':
            p.add_argument('--step', action='store_true', help='每次任务变化后暂停，仅离线模型')
            p.add_argument('--gui', action='store_true', help='本地桌面运行 Gazebo 后端时打开 Gazebo 与 RViz 窗口')
            p.add_argument('--localization', choices=LOCALIZATIONS, help=localization_help)
            p.add_argument('--arrival', choices=ARRIVALS, help=arrival_help)
    batch = sub.add_parser('batch', help='批量对照，可组合多个场景、预处理估计器、算法和种子')
    batch.add_argument('cases', nargs='*', help='一个或多个场景名，也可改用 --config')
    batch.add_argument('--config', type=Path, help='批次 YAML。命令行指定的种子、预处理、算法、后端和派单上限优先')
    batch.add_argument('--dry-run', action='store_true', help='预览轮数与实验条件，不启动执行器')
    batch.add_argument('--modes', nargs='+', choices=MODE_CHOICES)
    batch.add_argument('--allocator', action='append', default=[], help='可多次添加独立算法')
    batch.add_argument('--estimators', nargs='+',
                       help='一个或多个地图预处理/距离估计器（默认 euclidean，可选 grid / halton_oath / 自定义 .py）')
    batch.add_argument('--seeds', nargs='+', type=int)
    batch.add_argument('--max-batch', type=int, help='覆盖每轮每车任务上限，默认读取各场景 YAML')
    batch.add_argument('--program')
    batch.add_argument('--target', help=target_help)
    batch.add_argument('--out', type=Path)
    batch.add_argument('--upstream', type=Path)
    batch.add_argument('--decision-timeout', type=float, default=5.,
                       help='单轮分配墙钟预算（秒）；离线模型可设为 0 关闭')
    batch.add_argument('--backend', choices=BACKENDS)
    batch.add_argument('--localization', choices=LOCALIZATIONS, help=localization_help)
    batch.add_argument('--arrival', choices=ARRIVALS, help=arrival_help)
    replay = sub.add_parser('trace', help='按派单顺序只读回看已保存的实验')
    replay.add_argument('folder', type=Path)
    view = replay.add_mutually_exclusive_group()
    view.add_argument('--step', action='store_true', help='逐次查看任务变化')
    view.add_argument('--html', type=Path, help='从已完成的原始仿真日志导出离线轨迹地图，指定新 .html 文件')
    archive = sub.add_parser('archive', help='把本轮配置、代码快照和采样证据保存到可移动目录')
    archive.add_argument('folder', type=Path)
    archive.add_argument('--out', type=Path, required=True)
    check = sub.add_parser('check', help='核验单轮任务、令牌和证据（默认只读）')
    check.add_argument('folder', type=Path)
    check.add_argument('--expect', nargs='+', help='核对完整任务编号，包括预期由算法追加的任务')
    check.add_argument('--write', action='store_true', help='同时写出或更新 audit.json 与 checked-tasks.csv')
    compare = sub.add_parser('compare', help='核验并比较已有的同条件实验')
    compare.add_argument('runs', type=Path, nargs='+')
    compare.add_argument('--out', type=Path)
    return parser


def main():
    args = parser_for_lab().parse_args()
    if args.command == 'list':
        print('场景', ', '.join(p.stem for p in sorted(EXPERIMENTS.glob('*.yaml'))))
        print('内置地图预处理/估计器', ', '.join(BUILTIN_ESTIMATORS), f'（默认 {DEFAULT_ESTIMATOR}）')
        print('可选预处理插件', ', '.join(p.name for p in sorted((ROOT / 'practice/estimators').glob('*.py'))))
        print('预处理兼容别名', ', '.join(ESTIMATOR_ALIASES))
        print('内置分配算法', ', '.join(ALLOCATION_MODES))
        print('可选分配插件', ', '.join(p.name for p in sorted((ROOT / 'practice/algorithms').glob('*.py'))))
        print('兼容别名（映射到外部分配器）', ', '.join(PLUGIN_ALIASES))
        print('独立分配算法示例', MATCHING)
        print('三算法批次示例', EXPERIMENTS / 'batches/three.yaml')
    elif args.command == 'inspect':
        inspect_case(args)
    elif args.command == 'plan':
        plan_only(args)
    elif args.command == 'run':
        execute(args)
    elif args.command == 'trace':
        if args.html:
            from trace_map import export_map
            print('轨迹回放', export_map(args.folder, args.html))
        else:
            trace(args.folder, args.step)
    elif args.command == 'archive':
        from archive import archive
        print('已核验并归档', archive(args.folder, args.out))
    elif args.command == 'check':
        from check_live import audit
        print(json.dumps(audit(args.folder, expected=args.expect, write=args.write), indent=2, ensure_ascii=False))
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
    except (ValueError, OSError, KeyError, TypeError, RuntimeError, subprocess.SubprocessError) as exc:
        raise SystemExit(f'实验未完成。{exc}') from exc
