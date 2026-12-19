"""Nonblocking planner-side adapter for the isolated flight process."""
import socket
from multiprocessing import get_context
from time import monotonic

from .plan import AIRCRAFT
from .worker import receive, run, transmit


class AirExecutor:
    def __init__(self, plan, connection, output):
        connection.validate(plan)
        self.plan = plan
        self.permit = connection.permit
        self.directory = (output / 'flight').resolve()
        self.directory.mkdir(parents=True)
        if connection.gazebo:
            from .container import GazeboProcess
            self.proc = GazeboProcess(connection.gazebo, self.directory.parent, plan.digest)
            self.sock = self.proc.socket
        else:
            self.sock, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            self.proc = get_context('spawn').Process(name='px4-executor', target=run,
                                                    args=(child, plan, connection, self.directory))
            self.proc.start()
            child.close()
        self.sock.setblocking(False)
        self.last = {}

    def observe(self):
        try:
            for item in receive(self.sock):
                self.last = item
        except (EOFError, OSError):
            return self.unknown('flight process disconnected', disconnected=True)
        if not self.proc.is_alive():
            return self.unknown('flight process exited', disconnected=True)
        if not self.last or monotonic() - self.last['time'] > 1.0:
            return self.unknown('awaiting fresh flight status')
        return self.last.copy()

    def unknown(self, reason, *, disconnected=False):
        # No lease completion can be inferred from a broken socket or a missing status.
        return dict(phase='unknown', profile=self.plan.profile, ready=False, reason=reason,
                    worker_disconnected=disconnected)

    def dispatch(self, command):
        if command and command['robot'] != AIRCRAFT:
            raise ValueError('Wrong flight command recipient')
        try:
            transmit(self.sock, dict(time=monotonic(), command=command))
        except OSError:
            pass  # Observe returns unknown and the scheduler retains ownership.

    def close(self):
        self.sock.close()
        self.proc.join(timeout=720 if self.plan.profile == 'gazebo' else 140)
        if self.proc.is_alive():
            raise RuntimeError('Flight worker still active. Pilot must verify landing.')
        self.proc.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
