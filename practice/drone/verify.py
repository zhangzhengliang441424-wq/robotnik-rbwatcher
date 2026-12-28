"""Run only PX4 and console checks. Optional serial tests use a fresh pseudo-terminal."""
import os
import subprocess
import sys
from pathlib import Path

from .client import ROOT


def verify(bench=False):
    tests = Path(__file__).resolve().parent / 'tests'
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(ROOT), str(tests.parent)]), PYTHONDONTWRITEBYTECODE='1')
    subprocess.run([sys.executable, '-m', 'unittest', 'discover', '-s', str(tests), '-v'],
                   cwd=ROOT, env=env, check=True)
    if bench:
        subprocess.run([sys.executable, str(tests / 'handoff_bench.py')], cwd=ROOT, env=env, check=True)
