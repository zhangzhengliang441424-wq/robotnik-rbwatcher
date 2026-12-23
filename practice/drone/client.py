"""Python client for the local simulation console. Each call uses a short, bounded request."""
import json
import socket
from math import isfinite
from pathlib import Path
from time import monotonic, sleep

ROOT = Path(__file__).resolve().parents[2]
ENDPOINT = ROOT / '.run/drone/console.sock'


class DroneError(RuntimeError):
    pass


def deadline(seconds):
    if not isinstance(seconds, (int, float)) or isinstance(seconds, bool) or not isfinite(seconds) or seconds <= 0:
        raise ValueError('等待秒数必须为正的有限值')
    return monotonic() + seconds


class Drone:
    """One simulated aircraft. Each submission is a named observation and a return to the pad."""

    def __init__(self, endpoint=ENDPOINT):
        self.endpoint = Path(endpoint)

    def _request(self, action, **fields):
        request = json.dumps(dict(action=action, **fields), allow_nan=False).encode()
        if len(request) > 2048:
            raise ValueError('请求超长')
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as link:
            link.settimeout(3.)
            try:
                link.connect(str(self.endpoint))
                link.sendall(request)
                response = link.recv(65536)
            except OSError as exc:
                raise DroneError('无法连接本地仿真飞控，请检查 drone start 所在终端。若刚发出任务，请先查询状态') from exc
        if not response:
            raise DroneError('仿真服务断开，请检查飞行记录再决定是否重试')
        reply = json.loads(response)
        if 'error' in reply:
            raise DroneError(reply['error'])
        return reply['value']

    def status(self):
        return self._request('status')

    def wait_ready(self, timeout=300.):
        until = deadline(timeout)
        while True:
            try:
                state = self.status()
            except DroneError as exc:
                # A starting world has reserved the endpoint but does not accept commands yet.
                if isinstance(exc.__cause__, ConnectionRefusedError) and monotonic() < until:
                    sleep(.25)
                    continue
                raise
            if state['ready']:
                return state
            if state.get('active') or state['phase'] == 'locked':
                raise DroneError(state.get('reason') or '已有飞行任务，不能抢占')
            if monotonic() >= until:
                raise TimeoutError('无人机尚未就绪，' + state.get('reason', ''))
            sleep(.25)

    def submit(self, site):
        """Return a unique receipt ID. A busy aircraft refuses a second assignment."""
        return self._request('visit', site=site)['token']

    def result(self, token):
        """Return None while active. Once finished the matching receipt is stable."""
        return self._request('result', token=token)

    def wait(self, token, timeout=1200., on_update=None):
        """A client timeout never resubmits a task or claims a landing."""
        until = deadline(timeout)
        while True:
            result = self.result(token)
            if result is not None:
                return result
            if on_update:
                on_update(self.status())
            if monotonic() >= until:
                raise TimeoutError(f'仍在等待 {token}。用 drone status 确认飞机状态，不要重复派单')
            sleep(.25)

    def visit(self, site, *, timeout=1200., on_update=None):
        until = deadline(timeout)
        self.wait_ready(timeout=min(300., timeout))
        if monotonic() >= until:
            raise TimeoutError('等待就绪超时，未提交任务')
        token = self.submit(site)
        return self.wait(token, max(.001, until - monotonic()), on_update)

    def cancel(self, token):
        """Request a controlled cancellation for this task only. Use wait() to obtain its receipt."""
        return self._request('cancel', token=token)

    def stop(self):
        """Only the idle simulation console can be stopped."""
        return self._request('stop')
