"""Thin host command router. Each experiment belongs to its own Python module."""
import os
import runpy
import sys
from pathlib import Path
from uuid import uuid4

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def main():
    action = sys.argv[1]
    output = ROOT / 'practice/results' / (action + '-' + uuid4().hex[:12])
    session = ['--upstream', os.getenv('OATH_UPSTREAM', str(ROOT / '.run/oath')), '--out', str(output)]
    build = os.getenv('OATH_PX4_BUILD', str(ROOT / '.run/PX4-Autopilot/build/px4_sitl_default'))
    commands = {
        'lab': ('lab.py', []),
        'algorithm': ('program.py', []),
        'air-demo': ('demo.py', [*session, '--px4-sitl', build]),
        'air-field': ('companion.py', ['field', *session]),
        'air-status': ('companion.py', ['status']),
        'test': ('tests/run.py', session),
        'oath-test': ('tests/run.py', session),
    }
    script, defaults = commands[action]
    target = HERE / script
    sys.argv = [str(target), *defaults, *sys.argv[2:]]
    runpy.run_path(str(target), run_name='__main__')


if __name__ == '__main__':
    main()
