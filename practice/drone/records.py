"""Small, portable flight records. No planner state or absolute host path is necessary."""
import json
import re
import shutil
import subprocess
from hashlib import sha256
from math import dist
from pathlib import Path

from .air.plan import AIRCRAFT, FlightPlan, identifier
from .client import ROOT


def digest(file):
    return sha256(file.read_bytes()).hexdigest()


def write(file, data):
    with file.open('x') as stream:
        stream.write(json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2) + '\n')


def sites(plan):
    return {name: dict(equipment=view.equipment, xy=list(view.xy), height_m=plan.height,
                       estimated_s=round(plan.estimate(view.xy), 2))
            for name, view in plan.sites.items()}


def prepare(folder, original, plan, image=None):
    folder.mkdir(mode=0o700, parents=True, exist_ok=False)
    target = folder / 'flight-plan.json'
    shutil.copyfile(original, target)
    if digest(target) != plan.digest:
        raise ValueError('飞行计划在加载时发生变化')
    try:
        commit = subprocess.check_output(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'],
                                         stderr=subprocess.DEVNULL, timeout=3, text=True).strip()
    except (OSError, subprocess.SubprocessError):
        commit = None
    sources = Path(__file__).resolve().parent
    fingerprint = sha256()
    for source in sorted(sources.rglob('*.py')):
        if source.relative_to(sources).parts[0] not in ('examples', 'tests'):
            fingerprint.update(str(source.relative_to(sources)).encode() + b'\0' + source.read_bytes())
    write(folder / 'session.json', dict(version=1, profile=plan.profile, robot=AIRCRAFT,
                                       plan_sha256=plan.digest, fleet_image_sha256=image, commit=commit,
                                       drone_code_sha256=fingerprint.hexdigest()))


def verify_visit(folder, plan, request):
    """Resolve by token inside the session directory, never by a path supplied by a client."""
    from .air.evidence import verify_proof
    token = identifier(request['token'])
    if not re.fullmatch('[a-f0-9]{32}', token) or request['task'] != 'view_' + token:
        raise ValueError('飞行回执编号错误')
    target = folder / 'flight' / token / 'observation.json'
    if not target.resolve().is_relative_to(folder.resolve()):
        raise ValueError('回执路径不在本轮目录中')
    info = verify_proof(target, token, request['task'], plan.profile, plan=plan)
    if info['site'] != request['site'] or info['review_of'] is not None:
        raise ValueError('取图回执与已提交点位不同')
    result = dict(token=token, task=request['task'], site=info['site'], outcome='succeeded',
                  duration_s=round(info['duration_s'], 4), error_m=round(info['observation']['error_m'], 5),
                  evidence=target.relative_to(folder).as_posix(), sha256=digest(target),
                  landed=info['landed'], armed=info['armed'])
    if plan.profile == 'gazebo':
        result['truth_error_m'] = round(dist(info['observation']['truth_xyz'], info['goal_xyz']), 5)
    if info['frame_sha256']:
        result['frame'] = target.with_name('frame.png').relative_to(folder).as_posix()
    return result


def check(folder, expected=None):
    folder = Path(folder).resolve()
    session = json.loads((folder / 'session.json').read_text())
    profile = session['profile']
    plan = FlightPlan.load(folder / 'flight-plan.json', profile)
    if session['robot'] != AIRCRAFT or session['version'] != 1 or session['plan_sha256'] != plan.digest:
        raise ValueError('会话与飞行计划不一致')
    if profile == 'gazebo' and not re.fullmatch('[0-9a-f]{64}', session.get('fleet_image_sha256') or ''):
        raise ValueError('缺少 Gazebo 镜像 ID')
    simulator = folder / 'flight/simulator.json'
    if profile != 'field' and json.loads(simulator.read_text())['profile'] != profile:
        raise ValueError('仿真器与任务类型不一致')
    rows = [json.loads(line) for line in (folder / 'events.jsonl').read_text().splitlines()]
    active, finished, seen = None, [], set()
    for row in rows:
        action = row['event']
        if action == 'submitted':
            if active or row['token'] in seen or row['site'] not in plan.sites:
                raise ValueError('重叠、重复或未知点位的飞行任务')
            seen.add(row['token'])
            active = row
        elif action in ('cancel', 'finished'):
            if not active or active['token'] != row['token'] or active['site'] != row['site']:
                raise ValueError('任务与回执不匹配')
            if action == 'cancel':
                raise ValueError('包含已请求取消的飞行')
            if row['outcome'] != 'succeeded':
                raise ValueError(f"本轮存在飞行失败，{row.get('reason', '')}")
            verified = verify_visit(folder, plan, active)
            if profile != 'field':
                verified['simulator_sha256'] = digest(simulator)
            if verified != {k: v for k, v in row.items() if k != 'event'}:
                raise ValueError('保存的飞行结果与原始证据不同')
            finished.append(verified)
            active = None
        else:
            raise ValueError('未知的无人机事件')
    if not finished or active:
        raise ValueError('没有完成飞行或仍有未确认任务')
    if expected and [s['site'] for s in finished] != list(expected):
        raise ValueError('实测观察点与指定顺序不同')
    audit = dict(profile=profile, completed=len(finished), flights=finished)
    summary = folder / 'audit.json'
    if summary.exists() and json.loads(summary.read_text()) != audit:
        raise ValueError('归档摘要与逐项核验结果不同')
    return audit


def archive(source, target, *, track=False):
    """Copy the receipts and images of a successful simulation, excluding verbose PX4 logs."""
    source, target = Path(source).resolve(), Path(target).resolve()
    audit = check(source)
    if audit['profile'] == 'field':
        raise ValueError('现场记录应在本地管理，不能作为仿真实验归档')
    if track:
        from .track import export, samples
        tracks = samples(source, audit)
    files = ['flight-plan.json', 'session.json', 'events.jsonl', 'flight/simulator.json']
    for flight in audit['flights']:
        files.append(flight['evidence'])
        if flight.get('frame'):
            files.append(flight['frame'])
    target.mkdir(mode=0o700, parents=True, exist_ok=False)
    for file in files:
        (target / file).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source / file, target / file)
    if check(target) != audit:
        raise ValueError('复制时会话发生变化，请停止飞行后重新归档')
    if track:
        export(target, tracks)
    write(target / 'audit.json', audit)
    return audit
