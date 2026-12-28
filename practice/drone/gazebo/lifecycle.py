"""A private, fresh workshop for one batch experiment. Interactive fleets are never reused."""
import json
import os
import re
import shutil
import subprocess
from pathlib import Path
from time import monotonic, sleep
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[3]
LABEL = 'org.robotnik.oath.trial'
SHELL = ['bash', 'robotnik.sh']


def inspect_fleet(engine):
    result = subprocess.run([engine, 'inspect', '--type', 'container', 'rb-fleet'],
                            capture_output=True, text=True, timeout=12)
    if result.returncode:
        return None
    return json.loads(result.stdout)[0]


def fleet_image_id(engine):
    """Use the image of the actual container, even if its local tag has moved."""
    info = inspect_fleet(engine)
    image = (info or {}).get('Image')
    match = isinstance(image, str) and re.fullmatch(r'(?:sha256:)?([0-9a-f]{64})', image)
    if not match:
        raise RuntimeError('无法核对 rb-fleet 所用镜像的完整 ID，请确认容器正在运行')
    return match.group(1)


def owner(engine, token):
    """Return only the immutable ID of the simulation started by this invocation."""
    info = inspect_fleet(engine)
    if not info or not token:
        return None
    labels = info['Config'].get('Labels') or {}
    identifier = info.get('Id') or info.get('ID') or ''
    if labels.get(LABEL) == token and re.fullmatch('[a-f0-9]{64}', identifier):
        return identifier
    return None


class FleetWorld:
    """Use the same ownership rules for the original three modes and lab run/batch."""
    def __init__(self, engine=None):
        if engine is None:
            self.engine = 'podman' if shutil.which('podman') else 'docker' if shutil.which('docker') else None
        elif engine not in ('podman', 'docker') and Path(engine).name in ('podman', 'docker'):
            self.engine = Path(engine).name
        else:
            self.engine = engine
        self.token = None

    def start(self, flags, *, env=None, log=None):
        if not self.engine:
            raise RuntimeError('需要 Podman 或 Docker')
        if self.token or inspect_fleet(self.engine):
            raise RuntimeError('已有 rb-fleet。先结束已有实验或改用交互入口，本轮不会占用它')
        self.token = uuid4().hex
        try:
            result = subprocess.run([*SHELL, 'start', 'fleet', *flags], cwd=ROOT, timeout=300,
                                    env=dict(os.environ if env is None else env, RB_TRIAL_TOKEN=self.token),
                                    capture_output=True, text=True)
            message = result.stdout + result.stderr
            if log:
                log.write(message)
                log.flush()
            if result.returncode:
                raise RuntimeError(f'仿真未启动。{message[-1200:]}')
            self.require_owner()
        except BaseException:
            self.close()
            raise

    def require_owner(self):
        identifier = owner(self.engine, self.token)
        if not identifier:
            raise RuntimeError('无法确认本轮容器归属，不发送任务')
        return identifier

    def close(self):
        if not self.token:
            return
        identifier = owner(self.engine, self.token)
        if identifier:
            # A different session might have acquired the name in the meantime.
            subprocess.run([self.engine, 'stop', identifier], check=True, timeout=90, capture_output=True)
            # --rm can still be deleting a large writable layer after stop has returned.
            deadline = monotonic() + 120
            while owner(self.engine, self.token) == identifier:
                if monotonic() >= deadline:
                    raise TimeoutError('仿真已停止，但容器名称仍被本次实验占用。请检查容器引擎')
                sleep(.5)
        self.token = None

    def start_and_wait(self, profile_args, ready_timeout=180):
        """Legacy benchmarks allow a second fresh start if Nav2 cannot initialize."""
        for attempt in (1, 2):
            self.start(profile_args)
            try:
                deadline = monotonic() + ready_timeout
                while monotonic() < deadline and owner(self.engine, self.token):
                    result = subprocess.run([*SHELL, 'status', 'fleet'], cwd=ROOT, timeout=20,
                                            capture_output=True, text=True)
                    status = result.stdout + result.stderr
                    if status.count('nav=True') == 2 and 'rb-fleet 运行中' in status:
                        return status, attempt
                    sleep(2.)
            except BaseException:
                self.close()
                raise
            self.close()
        raise RuntimeError('Gazebo fleet did not reach 2x nav=True after cold-start retry')
