"""Cold-start one dedicated workshop world per trial. Keep the interactive CLI independent."""
import json
import os
import signal
import subprocess
import sys
from contextlib import suppress
from time import monotonic, sleep
from uuid import uuid4

from archive import archive
from prepare_station import ROOT
from station_config import make_fleet

from .lifecycle import SHELL, FleetWorld
from .localization import pose_probe, report_positions, require_platform


def control(world, operation, log):
    world.require_owner()
    command = [*SHELL, 'sim-ctl', operation]
    result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, timeout=35)
    log.write(result.stdout + result.stderr)
    log.flush()
    if result.returncode or 'success=True' not in result.stdout:
        raise RuntimeError(f'执行 {" ".join(command[:3])} 失败，见 {log.name}')


def bridge_command(args, raw, air):
    command = [*SHELL, 'sim-gz' if air else 'sim', '--scenario', str(args.scenario.file),
               '--out', str(raw), '--max-batch', str(args.max_batch), '--seed', str(args.seed),
               '--decision-timeout', str(args.decision_timeout), '--nav-timeout', str(args.nav_timeout)]
    command.extend(['--allocator', args.allocator] if args.allocator else ['--mode', args.mode])
    if getattr(args, 'estimator', None):
        command.extend(['--estimator', str(args.estimator)])
    if args.program:
        command.extend(['--program', args.program])
    if args.target:
        command.extend(['--target', args.target])
    return command


def observe(proc, raw, deadline, log):
    while monotonic() < deadline:
        if proc.poll() is not None:
            raise RuntimeError(f'执行器提前退出，见 {log.name}')
        try:
            state = json.loads((raw / 'status.json').read_text())
        except FileNotFoundError:
            sleep(.4)
            continue
        if state.get('robots', {}).get('uav_1', {}).get('worker_disconnected'):
            raise RuntimeError(f'PX4 执行进程已断开，任务未确认。见 {raw / "flight"}')
        error = (state.get('allocation_error') or state.get('algorithm', {}).get('error')
                 or state.get('estimator', {}).get('error'))
        if error:
            raise RuntimeError(error)
        if state.get('source') != 'ros' or state.get('flight', {}).get('profile') not in (None, 'gazebo'):
            raise RuntimeError('仅允许专用 Gazebo 仿真')
        yield state
        sleep(.4)
    raise TimeoutError(f'仿真等待超时，见 {log.name} 和 {raw}')


def completed(state, seen):
    """Leave an idle task generator two more decisions to propose a dependent visit."""
    if state['metrics'].get('finish_s') is None:
        return False, None
    if 'algorithm' not in state:
        return True, None
    count = state['algorithm']['decisions']
    return (seen is not None and count >= seen + 2), (count if seen is None else seen)


def drive(args, proc, raw, log, quiet, world):
    for state in observe(proc, raw, monotonic() + 300, log):
        if state['robots'] and all(r['ready'] for r in state['robots'].values()):
            break
    platform = json.loads((raw / 'run.json').read_text()).get('platform', {})
    require_platform(platform, args.localization, args.air_plan, args.arrival)
    with pose_probe(world, raw, log, args.localization) as observer:
        if args.target and state.get('shared_goal', {}).get('task') != args.target:
            raise RuntimeError('实际协同目标与本轮实验配置不一致')
        control(world, 'start', log)
        follow(args, proc, raw, log, quiet, observer)
        control(world, 'pause', log)
        control(world, 'release', log)


def follow(args, proc, raw, log, quiet, observer):
    previous = seen = None
    horizon = args.scenario.horizon
    for state in observe(proc, raw, monotonic() + max(600., horizon * 15), log):
        if observer.poll() is not None:
            raise RuntimeError(f'定位观测已停止，见 {log.name}')
        metrics = state['metrics']
        note = (state['round'], metrics['task_counts'], state['robots'].get('uav_1', {}).get('phase'))
        if not quiet and note != previous:
            print(f"{metrics['sim_seconds']:7.2f}s　分配轮次 {note[0]}　{note[1]}　{note[2] or ''}", flush=True)
            previous = note
        done, seen = completed(state, seen)
        if done:
            break
        if metrics['sim_seconds'] >= horizon:
            raise TimeoutError(f'达到场景时限，见 {raw}')
        if state['robots'].get('uav_1', {}).get('phase') == 'locked':
            raise RuntimeError(f'飞行执行器已锁定，见 {raw}/flight')


def trial(args, plan, *, quiet=False):
    if args.step:
        raise ValueError('单步只用于离线模型。请在 Gazebo 结束后用 lab trace --step 回放结果')
    scenario, out = args.scenario, args.out.resolve()
    if out.exists():
        raise FileExistsError(f'实验目录已存在 {out}')
    scenario.check(make_fleet(args, plan, estimator=False), plan)
    world = FleetWorld()
    out.parent.mkdir(parents=True, exist_ok=True)
    raw = ROOT / 'practice/results' / ('oath-live-' + uuid4().hex)
    truth = 'true' if args.localization == 'truth' else 'false'
    gui = 'true' if getattr(args, 'gui', False) else 'false'
    flags = [f'truth_map_tf:={truth}', f'arrival_check:={args.arrival}',
             'long_routes:=true', f'gui:={gui}', f'rviz:={gui}']
    if plan:
        flags.append('px4:=true')
    env = dict(os.environ, OATH_UPSTREAM=str(args.upstream), OATH_PYTHON=os.path.abspath(sys.executable),
               OATH_RECORD_TRUTH='0')
    print(f'Gazebo 独立冷启动，地面定位 {args.localization}，到点规则 {args.arrival}，原始记录', raw, flush=True)
    with (out.parent / (out.name + '.log')).open('x') as log:
        proc = None
        try:
            world.start(flags, env=env, log=log)
            proc = subprocess.Popen(bridge_command(args, raw, plan), cwd=ROOT, env=env, stdout=log,
                                    stderr=subprocess.STDOUT, start_new_session=True)
            drive(args, proc, raw, log, quiet, world)
        finally:
            if proc and proc.poll() is None:
                with suppress(ProcessLookupError):
                    os.killpg(proc.pid, signal.SIGINT)
            try:
                world.close()
            finally:
                if proc:
                    try:
                        proc.wait(timeout=30)
                    except subprocess.TimeoutExpired:
                        with suppress(ProcessLookupError):
                            os.killpg(proc.pid, signal.SIGTERM)
                        try:
                            proc.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            with suppress(ProcessLookupError):
                                os.killpg(proc.pid, signal.SIGKILL)
                            with suppress(subprocess.TimeoutExpired):
                                proc.wait(timeout=5)
    if args.target:
        goal = json.loads((raw / 'run.json').read_text()).get('shared_goal')
        if goal != scenario.shared_goal.describe(args.target):
            raise RuntimeError(f'实际协同目标与计划不同，保留原始记录 {raw}')
    summary = report_positions(raw, args.localization)
    if not quiet:
        for name, values in summary['robots'].items():
            p95 = values['p95_error_m']
            error = '对齐样本不足' if p95 is None else f'定位误差 P95 为 {p95:.3f} m'
            print(f"{name}　Gazebo 行驶 {values['gazebo_distance_m']:.2f} m，{error}")
    result = archive(raw, out)
    print('已核验并归档', result, flush=True)
    return result
