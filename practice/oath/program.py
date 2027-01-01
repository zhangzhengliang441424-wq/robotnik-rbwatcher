"""Install and run trusted local allocation and task programs on the companion computer."""
import argparse
import ast
import json
import re
import signal
import socket
import struct
import subprocess
import sys
from hashlib import sha256
from pathlib import Path
from time import monotonic

ROOT = Path(__file__).resolve().parents[2]
PROGRAMS = ROOT / '.run/programs'
MAX_INPUT = 16 * 1024 * 1024
MAX_OUTPUT = 1 * 1024 * 1024
_HEADER = struct.Struct('>I')
API_VERSION = 1


def _send_frame(sock, payload):
    sock.sendall(_HEADER.pack(len(payload)) + payload)


def _recv_exact(sock, size):
    data = bytearray()
    while len(data) < size:
        chunk = sock.recv(size - len(data))
        if not chunk:
            if not data:
                return b''
            raise EOFError('Truncated frame')
        data.extend(chunk)
    return bytes(data)


def _recv_frame(sock, max_size):
    header = _recv_exact(sock, _HEADER.size)
    if not header:
        return b''
    (length,) = _HEADER.unpack(header)
    if length > max_size:
        raise ValueError(f'Frame exceeds limit ({length} > {max_size} bytes)')
    if length == 0:
        return b''
    payload = _recv_exact(sock, length)
    if len(payload) < length:
        raise EOFError('Truncated frame payload')
    return payload


def source_bytes(path, entry=None):
    code = path.read_bytes()
    if len(code) > 1_000_000:
        raise ValueError('Program exceeds 1 MB')
    try:
        tree = ast.parse(code, filename=str(path))
        compile(tree, str(path), 'exec')
    except SyntaxError as exc:
        raise ValueError(f'{path.name} line {exc.lineno}: {exc.msg}') from exc
    functions = {node.name for node in tree.body if isinstance(node, ast.FunctionDef)}
    if entry and entry not in functions:
        raise ValueError(f'{path.name} requires a top-level function {entry}(...)')
    if not functions.intersection(('decide', 'allocate', 'estimate')):
        raise ValueError('Define a top-level function decide(snapshot), allocate(snapshot) or estimate(request)')
    return code


def install(path, root=PROGRAMS):
    """Content addressed. Installation validates syntax without executing the program."""
    code = source_bytes(path)
    digest = sha256(code).hexdigest()
    root.mkdir(parents=True, exist_ok=True)
    target = root / f'{digest}.py'
    try:
        with target.open('xb') as stream:
            stream.write(code)
        target.chmod(0o444)
    except FileExistsError:
        if target.read_bytes() != code:
            raise ValueError('Installed program was modified')
    return digest


def resolve(program, root=PROGRAMS, *, entry=None):
    key = str(program)
    if re.fullmatch('[0-9a-f]{64}', key):
        code = source_bytes(root / f'{key}.py', entry)
        if sha256(code).hexdigest() != key:
            raise ValueError('Installed program hash mismatch')
        return key, code
    code = source_bytes(Path(program), entry)
    return sha256(code).hexdigest(), code


def worker(fd, path, digest, entry):
    """The program may keep an in-memory model between observations."""
    # A Gazebo trial stops the whole process group with SIGINT. The planner owns
    # coordinated shutdown, including this worker's socket, TERM and bounded wait.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    with socket.socket(fileno=fd) as channel:
        channel.set_inheritable(False)
        code = Path(path).read_bytes()
        if sha256(code).hexdigest() != digest:
            raise ValueError('Program snapshot changed')
        scope = {'__name__': 'oath_user', '__file__': path}
        exec(compile(code, path, 'exec'), scope)
        callback = scope[entry]
        if not callable(callback):
            raise TypeError(f'Invalid entry point {entry}')
        _send_frame(channel, b'ready')
        while packet := _recv_frame(channel, MAX_INPUT):
            answer = callback(json.loads(packet))
            data = json.dumps(answer, allow_nan=False).encode()
            if len(data) > MAX_OUTPUT:
                raise ValueError(f'Program output exceeds {MAX_OUTPUT} bytes')
            _send_frame(channel, data)


class LocalModule:
    """Trusted code only. Process separation does not provide a security sandbox."""
    entry = 'decide'
    filename = 'algorithm'

    def __init__(self, program, directory, timeout=3.):
        self.digest, code = resolve(program, entry=self.entry)
        self.name = 'installed' if re.fullmatch('[0-9a-f]{64}', str(program)) else Path(str(program)).stem
        path = directory / f'{self.filename}.py'
        with path.open('xb') as stream:
            stream.write(code)
        path.chmod(0o444)
        self.sock, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
        self._rx_buf = bytearray()
        with child, (directory / f'{self.filename}.log').open('xb') as log:
            self.proc = subprocess.Popen(
                [sys.executable, '-I', '-u', __file__, '_worker', str(child.fileno()), str(path.resolve()),
                 self.digest, self.entry], stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                pass_fds=(child.fileno(),), cwd=directory)
        self.timeout = timeout
        self.pending = None
        self.next_run = 0.
        self.count = 0
        self.error = ''
        try:
            self.sock.settimeout(30.)
            if _recv_frame(self.sock, 64) != b'ready':
                raise ValueError(f'Failed to load {self.entry}(). See {self.filename}.log')
            self.sock.setblocking(False)
        except BaseException:
            self.close()
            raise

    def status(self):
        return dict(name=self.name, sha256=self.digest, api_version=API_VERSION, decisions=self.count,
                    pending=self.pending is not None, error=self.error)

    def close(self):
        self.sock.close()
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(.3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self.pending = None

    def request(self, snapshot, *, timeout=None, use_budget=True):
        """Bounded synchronous inference for allocation, preprocessing or reproducible virtual time."""
        from decision_budget import remaining
        packet = json.dumps(snapshot, allow_nan=False).encode()
        if len(packet) > MAX_INPUT:
            raise ValueError(f'Algorithm input exceeds {MAX_INPUT} bytes')
        base = self.timeout if timeout is None else timeout
        default = None if (base is None or base <= 0) else base
        limit = remaining(default) if use_budget else default
        if default is None:
            effective = limit
        elif limit is None:
            effective = default
        else:
            effective = min(default, limit)
        try:
            self.sock.settimeout(effective)
            _send_frame(self.sock, packet)
            response = _recv_frame(self.sock, MAX_OUTPUT)
        except EOFError as exc:
            raise RuntimeError(f'Program disconnected. See {self.filename}.log') from exc
        finally:
            self.sock.setblocking(False)
        if not response:
            raise RuntimeError(f'Program disconnected. See {self.filename}.log')
        self.count += 1
        return json.loads(response)


def proposal(action):
    if action is not None and (not isinstance(action, dict)
            or set(action) != {'operation', 'data'}
            or action['operation'] not in ('add_task', 'set_priority', 'cancel_visit')
            or not isinstance(action['data'], dict)):
        raise ValueError('Expected one supported task proposal or None')
    return action


class Program(LocalModule):
    """In live sessions task generation is non-blocking, one decision at a time."""

    def poll(self, revision, snapshot, enabled=True):
        now = monotonic()
        if self.error:
            return
        if self.proc.poll() is not None:
            raise RuntimeError('Algorithm exited. Inspect algorithm.log')
        if self.pending:
            sent, original = self.pending
            if self.timeout and self.timeout > 0 and now - sent > self.timeout:
                raise TimeoutError('Decision timed out')
            try:
                while True:
                    chunk = self.sock.recv(65536)
                    if not chunk:
                        raise RuntimeError('Algorithm disconnected. Inspect algorithm.log')
                    self._rx_buf.extend(chunk)
            except BlockingIOError:
                pass
            if len(self._rx_buf) < _HEADER.size:
                return
            (frame_len,) = _HEADER.unpack_from(self._rx_buf, 0)
            if frame_len > MAX_OUTPUT:
                raise ValueError(f'Program output exceeds {MAX_OUTPUT} bytes')
            total = _HEADER.size + frame_len
            if len(self._rx_buf) < total:
                return
            response = bytes(self._rx_buf[_HEADER.size:total])
            del self._rx_buf[:total]
            self.pending = None
            self.count += 1
            if enabled and revision == original:
                return proposal(json.loads(response))
        if enabled and now >= self.next_run:
            packet = json.dumps(snapshot(), allow_nan=False).encode()
            if len(packet) > MAX_INPUT:
                raise ValueError(f'Algorithm input exceeds {MAX_INPUT} bytes')
            try:
                self.sock.settimeout(self.timeout if (self.timeout and self.timeout > 0) else 5.)
                _send_frame(self.sock, packet)
            finally:
                self.sock.setblocking(False)
            self.pending = (now, revision)
            self.next_run = now + .5


def main():
    if len(sys.argv) == 6 and sys.argv[1] == '_worker':
        worker(int(sys.argv[2]), sys.argv[3], sys.argv[4], sys.argv[5])
        return
    parser = argparse.ArgumentParser(description=__doc__)
    subs = parser.add_subparsers(dest='command', required=True)
    subs.add_parser('install').add_argument('path', type=Path)
    subs.add_parser('list')
    args = parser.parse_args()
    if args.command == 'install':
        print(install(args.path))
    else:
        for path in sorted(PROGRAMS.glob('*.py')):
            print(resolve(path.stem)[0])


if __name__ == '__main__':
    main()
