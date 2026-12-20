"""The local simulation console owns an AirExecutor, never a physical serial port."""
import fcntl
import json
import os
import socket
import stat
from contextlib import contextmanager
from uuid import uuid4

from .air.plan import AIRCRAFT, identifier
from .records import digest, sites, verify_visit


class Mission:
    """One task at a time. The client never writes raw position, mode or arm commands."""

    def __init__(self, plan, folder, executor):
        self.plan, self.folder, self.executor = plan, folder, executor
        self.active = None
        self.results = {}
        self.state = dict(phase='starting', ready=False, reason='等待飞控状态')
        self.stopping = False
        self.last_display = None
        self.simulator = None

    def log(self, event, **fields):
        with (self.folder / 'events.jsonl').open('a') as stream:
            stream.write(json.dumps(dict(event=event, **fields), allow_nan=False) + '\n')

    def poll(self):
        info = self.executor.observe()
        if info.get('worker_disconnected') or info.get('profile') != self.plan.profile:
            raise RuntimeError('飞控进程已断开或类型发生变化，任务状态未知，保留现场记录')
        if info.get('simulator_sha256'):
            if self.simulator is None:
                self.simulator = digest(self.folder / 'flight/simulator.json')
            if self.simulator != info['simulator_sha256']:
                raise ValueError('PX4 运行文件与记录不同')
        self.state = info
        current = info.get('result')
        if current and self.active and self.active['token'] == current['token']:
            self.finish(current)
        # The independent executor owns the control loop. This heartbeat only renews the job.
        self.executor.dispatch(self.active)
        display = info['phase'], info.get('ready'), info.get('armed')
        if display != self.last_display:
            self.last_display = display
            print('飞控', info['phase'], '可提交观察点' if info['ready'] else info.get('reason', ''), flush=True)

    def finish(self, current):
        job = self.active
        if current['robot'] != AIRCRAFT:
            raise ValueError('返回了其他设备的回执')
        if current['outcome'] == 'succeeded' and job['operation'] != 'cancel':
            result = verify_visit(self.folder, self.plan, job)
            if self.plan.profile != 'field':
                if not self.simulator:
                    raise ValueError('缺少飞控运行记录')
                result['simulator_sha256'] = self.simulator
        else:
            result = dict(token=job['token'], task=job['task'], site=job['site'], outcome='failed',
                          reason=current.get('reason') or '取消后未计成功')
        self.log('finished', **result)
        self.results[job['token']] = result
        self.active = None
        print('回执', job['site'], result['outcome'], result.get('evidence', result.get('reason')), flush=True)

    def submit(self, site):
        identifier(site)
        if site not in self.plan.sites:
            raise ValueError('未知观察点，先查看 drone sites 或 drone status')
        if self.active or self.stopping or not self.state['ready']:
            raise ValueError(self.state.get('reason') or '飞控忙或尚未就绪，先执行 drone status')
        token = uuid4().hex
        self.active = dict(robot=AIRCRAFT, operation='execute', site=site, task='view_' + token, token=token)
        self.log('submitted', token=token, site=site, task=self.active['task'])
        print('接受任务', token, site, flush=True)
        return dict(token=token, site=site)

    def handle(self, message):
        if not isinstance(message, dict):
            raise ValueError('需要一个请求对象')
        action = message.get('action')
        fields = {'status': set(), 'stop': set(), 'visit': {'site'}, 'cancel': {'token'}, 'result': {'token'}}
        if not isinstance(action, str) or action not in fields or set(message) != fields[action] | {'action'}:
            raise ValueError('只接受预设点位、查询、取消和空闲停止操作')
        if action == 'status':
            state = {k: v for k, v in self.state.items() if k not in ('time', 'result')}
            state.update(ready=bool(self.state['ready'] and not self.active and not self.stopping),
                         active=self.active, completed=sum(r['outcome'] == 'succeeded' for r in self.results.values()),
                         sites=sites(self.plan), directory=self.folder.name,
                         last_result=self.results[next(reversed(self.results))] if self.results else None)
            return state
        if action == 'visit':
            return self.submit(message['site'])
        if action == 'stop':
            if self.active or self.state.get('armed') or self.state.get('phase') not in ('idle', 'locked'):
                raise ValueError('飞控尚未空闲，请查询状态。有任务时先按编号取消并等待回执')
            self.stopping = True
            return '正在关闭本次无人机服务'
        token = identifier(message['token'])
        if action == 'result' and token in self.results:
            return self.results[token]
        if not self.active or self.active['token'] != token:
            raise ValueError('编号与当前飞行任务不匹配')
        if action == 'cancel':
            if self.active['operation'] != 'cancel':
                self.log('cancel', token=token, site=self.active['site'])
                self.active['operation'] = 'cancel'
            return '已请求取消，等待飞控回执'
        return None


@contextmanager
def listener(endpoint):
    parent = endpoint.parent
    parent.mkdir(parents=True, mode=0o700, exist_ok=True)
    info = parent.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise ValueError('无人机服务目录必须是当前用户的私有目录')
    with (parent / 'console.lock').open('a') as lease:
        try:
            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('当前工作区已有无人机服务，使用 drone status 查看状态') from exc
        if endpoint.is_socket() and not endpoint.is_symlink():
            endpoint.unlink()  # Stale socket left by a previous owner of this lock.
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as server:
            server.bind(str(endpoint))
            try:
                server.listen(8)
                server.settimeout(.08)
                yield server
            finally:
                if endpoint.is_socket() and not endpoint.is_symlink():
                    endpoint.unlink()


def serve(server, mission):
    if mission.plan.profile not in ('sitl', 'gazebo'):
        raise ValueError('本地编程接口只用于仿真')
    print('服务已启动。另开终端执行 bash robotnik.sh drone status', flush=True)
    while not mission.stopping:
        mission.poll()
        try:
            peer, _ = server.accept()
        except TimeoutError:
            continue
        with peer:
            peer.settimeout(.08)
            try:
                data = peer.recv(2049)
                if len(data) > 2048:
                    raise ValueError('请求超长')
                result = dict(value=mission.handle(json.loads(data)))
            except (ValueError, RecursionError) as exc:
                result = dict(error=str(exc))
            except OSError:
                continue
            try:
                peer.sendall(json.dumps(result, allow_nan=False).encode())
            except OSError:
                pass  # Missing a client reply never cancels, completes or duplicates a visit.
