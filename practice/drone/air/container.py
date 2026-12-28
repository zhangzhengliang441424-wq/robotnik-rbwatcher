"""Run only the Gazebo vehicle adapter next to the simulation. No exposed TCP ports."""
import os
import socket
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic

from .plan import FlightPlan
from .worker import Connection, run

ENTER = """source /opt/ros/jazzy/setup.bash
export PYTHONPATH="/opt/rb-px4/python:$PYTHONPATH"
exec python3 -m air.container "$@"
"""


class GazeboProcess:
    def __init__(self, engine, output, digest):
        if engine not in ('docker', 'podman'):
            raise ValueError('Expected the workshop container engine')
        practice = Path(__file__).resolve().parents[2]
        run_name = output.relative_to(practice / 'results')
        if len(run_name.parts) != 1:
            raise ValueError('Gazebo needs an experiment directly under practice/results')
        with TemporaryDirectory(dir=practice, prefix='.oath-') as td, \
                socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as server:
            stub = Path(td).name + '/air.sock'
            server.bind(str(practice / stub))
            server.listen(1)
            server.settimeout(.25)
            cmd = [engine, 'exec', '-w', '/practice/drone', 'rb-fleet', 'bash', '-ec', ENTER, 'drone',
                   engine, '/practice/' + stub, '/practice/results/' + run_name.name, digest]
            self.process = subprocess.Popen(cmd, stdin=subprocess.DEVNULL)
            deadline = monotonic() + 35.
            while True:
                try:
                    self.socket, _ = server.accept()
                    break
                except TimeoutError:
                    if self.process.poll() is not None or monotonic() > deadline:
                        if self.process.poll() is None:
                            self.process.terminate()
                            try:
                                self.process.wait(timeout=5)
                            except subprocess.TimeoutExpired:
                                self.process.kill()
                                self.process.wait(timeout=5)
                        raise RuntimeError('Cannot start the Gazebo worker inside rb-fleet')

    def is_alive(self):
        return self.process.poll() is None

    def join(self, timeout):
        try:
            self.process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            pass

    def close(self):
        if self.process.returncode:
            raise RuntimeError('Gazebo worker failed. See flight/error.log and flight/gazebo/px4.log')


def main(engine, address, directory, digest):
    if os.getenv('RB_MODE') != 'fleet' or os.getenv('GZ_PARTITION') != 'rb-fleet':
        raise RuntimeError('Only run this worker inside the isolated fleet container')
    output = Path(directory)
    plan = FlightPlan.load(output / 'flight-plan.json', 'gazebo')
    if plan.digest != digest:
        raise ValueError('Flight plan changed at handoff')
    os.umask(0o022)
    (output / 'flight/revision').write_bytes(Path('/opt/rb-px4/revision').read_bytes())
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as channel:
        channel.connect(address)
        run(channel, plan, Connection(gazebo=engine), output / 'flight')


if __name__ == '__main__':
    main(*sys.argv[1:])
