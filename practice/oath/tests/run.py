"""Offline regression runner, plus an optional local PX4 simulation. No serial devices."""
import argparse
import os
import shutil
import subprocess
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from prepare_station import CACHE, ROOT  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--upstream', type=Path, default=CACHE,
                        help='Directory containing occupancy.npz (and optional OATH upstream checkout)')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--sitl', action='store_true')
    parser.add_argument('--bench', action='store_true',
                        help='Use a synthetic PTY and a substituted camera for one companion visit')
    args = parser.parse_args()
    upstream, out = args.upstream.resolve(), args.out.resolve()
    grid_file = upstream / 'occupancy.npz'
    if not grid_file.is_file():
        grid_file = CACHE / 'occupancy.npz'
    if not grid_file.is_file():
        raise FileNotFoundError(f'Missing occupancy.npz in {upstream} or {CACHE}. Run bash robotnik.sh oath-setup.')
    out.mkdir(parents=True, exist_ok=False)
    os.environ['OATH_UPSTREAM'] = str(upstream)
    sys.path.insert(0, str(HERE.parent / 'oath_review'))
    suite = unittest.defaultTestLoader.discover(str(HERE / 'tests'))
    if not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful():
        raise SystemExit(1)

    def run(*cmd):
        subprocess.run([sys.executable, *map(str, cmd)], cwd=ROOT, check=True)

    for name in ('station-eight', 'station-twelve-offline'):
        fixture = out / name
        fixture.mkdir()
        shutil.copyfile(grid_file, fixture / 'occupancy.npz')
        shutil.copyfile(HERE / 'fixtures' / (name + '.csv'), fixture / 'targets.csv')
    run(HERE / 'test_inspection.py', out / 'station-eight')
    run(HERE.parent / 'oath_review/test_rviz_viz.py', '--export', out / 'rviz-input.json',
        '--out', out / 'rviz.json')
    run(HERE.parent / 'oath_review/test_oath_dynamic.py', '--roadmap-dir',
        out / 'station-twelve-offline', '--out', out / 'dynamic.json')
    run(HERE / 'lab.py', 'batch', 'ground', 'air-ground', '--out', out / 'comparison',
        '--modes', 'euclid_nearest', 'dijkstra_nearest',
        '--allocator', HERE.parent / 'algorithms/oath.py',
        '--allocator', HERE.parent / 'algorithms/oath_scarcity.py',
        '--allocator', HERE.parent / 'algorithms/matching.py')
    if args.sitl:
        run(HERE / 'lab.py', 'run', 'review', '--backend', 'sitl', '--out', out / 'sitl',
            '--program', HERE / 'programs/ground_air_review.py')
        run(HERE / 'check_live.py', out / 'sitl', '--require-concurrent',
            '--expect', 'G08', 'L01', 'A08', 'R08')
    if args.bench:
        for filename, options in [('companion-bench.json', []), ('joint-bench.json', ['--joint'])]:
            with (out / filename).open('x') as stream:
                subprocess.run([sys.executable, HERE / 'tests/companion_bench.py', *options],
                               cwd=ROOT, check=True, stdout=stream)
    print('Regression results', out)


if __name__ == '__main__':
    main()
