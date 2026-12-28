"""Independent simulated PX4 sessions and an explicit, one-use physical handoff."""
import shutil
import signal
import subprocess
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
from time import monotonic, sleep
from uuid import uuid4

from .air.plan import FlightPlan, identifier
from .client import ENDPOINT, ROOT
from .records import prepare

PLANS = Path(__file__).resolve().parent / 'plans'
RESULTS = ROOT / 'practice/results'


def output(name=None):
    if name:
        name = identifier(name)
    else:
        name = datetime.now(timezone.utc).strftime('drone-%Y%m%dT%H%M%SZ-') + uuid4().hex[:8]
    folder = RESULTS / name
    if folder.exists() or folder.is_symlink():
        raise ValueError('本轮目录已存在，请换一个新的 --name')
    return folder


def wait_for_scene(engine, container, check, timeout=300.):
    # Only the PX4 world topics are prerequisites. The two cars can be stationary.
    end = monotonic() + timeout
    while monotonic() < end:
        if check() != container:
            raise RuntimeError('仿真容器已经变化，停止接入')
        result = subprocess.run([engine, 'exec', container, 'bash', '-ec',
                                 'source /opt/ros/jazzy/setup.bash; timeout 6 gz topic -l'],
                                capture_output=True, text=True, timeout=15)
        topics = result.stdout.splitlines()
        if '/world/default/clock' in topics and '/world/default/pose/info' in topics:
            return
        sleep(1.)
    raise TimeoutError('等待变电站 Gazebo 时钟与位姿超时，请查本轮 launch.log')


@contextmanager
def simulation(args):
    from .air.worker import Connection
    if args.backend == 'sitl':
        if args.attach or args.gui:
            raise ValueError('独立 PX4 软件在环不使用 Gazebo 窗口和 --attach')
        sitl = ROOT / '.run/PX4-Autopilot/build/px4_sitl_default'
        if not (sitl / 'bin/px4').is_file():
            raise ValueError('请先执行 bash robotnik.sh drone setup --sitl')
        yield Connection(sitl=sitl), None
        return
    from .gazebo.lifecycle import FleetWorld, fleet_image_id, inspect_fleet
    from .gazebo.runtime import verify
    runtime = ROOT / '.run/px4-gazebo'
    verify(runtime)
    engine = 'podman' if shutil.which('podman') else 'docker'
    if not shutil.which(engine):
        raise RuntimeError('需要 Podman 或 Docker')
    world = FleetWorld(engine)

    def attached_id():
        info = inspect_fleet(engine) or {}
        if not info.get('State', {}).get('Running') or (info.get('Config', {}).get('Labels') or {}).get(
                'org.robotnik.oath.trial'):
            raise RuntimeError('需要手动启动且空闲的 fleet 场景，不能接管批跑中的容器')
        return info.get('Id') or info.get('ID')

    try:
        if args.attach:
            if args.gui:
                raise ValueError('已有场景沿用原来的显示设置')
            check = attached_id
        else:
            gui = 'true' if args.gui else 'false'
            print('正在启动变电站、双车与 X500。车辆保持待命', flush=True)
            world.start(['px4:=true', 'long_routes:=true', f'gui:={gui}', f'rviz:={gui}'])
            check = world.require_owner
        container = check()
        if not container:
            raise ValueError('无法确认仿真容器')
        mounted = subprocess.run([engine, 'exec', container, 'cat', '/opt/rb-px4/revision'],
                                 timeout=10, capture_output=True)
        if mounted.returncode or mounted.stdout != (runtime / 'revision').read_bytes():
            raise ValueError('该 fleet 场景未挂载匹配的 PX4 包，请使用 px4:=true')
        print('等待 Gazebo 发布时钟和模型位姿', flush=True)
        wait_for_scene(engine, container, check)
        if check() != container:
            raise RuntimeError('等待时仿真容器发生变化')
        yield Connection(gazebo=engine), fleet_image_id(engine)
    finally:
        world.close()  # Only a labelled container created by this invocation can be stopped.


def _stop(*_):
    raise KeyboardInterrupt


def start(args):
    from .air.executor import AirExecutor
    from .console import Mission, listener, serve
    original = args.plan or PLANS / f'air-{args.backend}.json'
    plan = FlightPlan.load(original, args.backend)
    folder = output(args.name)
    signal.signal(signal.SIGTERM, _stop)
    with listener(ENDPOINT) as server:
        with simulation(args) as (connection, image):
            prepare(folder, original, plan, image)
            print('本轮目录', folder.relative_to(ROOT), flush=True)
            with AirExecutor(plan, connection, folder) as executor:
                serve(server, Mission(plan, folder, executor))


def handoff(args):
    """No simulation socket. Accept just the approved site after PX4 confirms piloted Hold."""
    from .air.executor import AirExecutor
    from .air.worker import Connection
    from .console import Mission
    plan = FlightPlan.load(args.air_plan, 'field')
    link = Connection(serial=args.serial, camera=args.camera, permit=args.permit_site, system=args.system,
                      baud=args.baud, permit_seconds=args.permit_seconds)
    link.validate(plan)
    from .air.preflight import check_camera
    check_camera(args.camera)
    folder = output(args.name)
    prepare(folder, args.air_plan, plan)
    print('实机单点许可。等待飞手在指定交接位置悬停，由飞控确认状态。不会自动解锁', flush=True)
    signal.signal(signal.SIGTERM, _stop)
    with AirExecutor(plan, link, folder) as executor:
        mission = Mission(plan, folder, executor)
        deadline = monotonic() + link.permit_seconds
        while not mission.results:
            mission.poll()
            if not mission.active and not mission.results:
                if monotonic() >= deadline or mission.state['phase'] == 'locked':
                    raise RuntimeError('未交接，许可失效')
                if mission.state['ready']:
                    mission.submit(link.permit)
            sleep(.08)
        result = next(iter(mission.results.values()))
        if result['outcome'] != 'succeeded':
            raise RuntimeError('实机任务未确认成功，飞手应核对控制权和实际位置')
    return result
