"""Create a local, hash-checked offline station fixture without ROS or a solver license."""
import argparse
from hashlib import sha256
from io import BytesIO
from pathlib import Path
from urllib.request import urlopen

import numpy as np
from PIL import Image

from core import UPSTREAM_COMMIT

ROOT = Path(__file__).resolve().parents[2]
CACHE = ROOT / '.run/oath'
PACKAGE = 'lmco/ltl_automaton_planner/ltl_automaton_planner'
RAW = 'https://raw.githubusercontent.com'
MAP_REVISION = '952e23d81aa5fc1dd433ce26cb1030f75139d33a'
MAP_DIR = 'common/robotnik_simulation_localization/maps/demo_map'
SOURCES = {
    'Adaptive_Halton.py': 'c8269b614e86ecc3ab76c1a00f0efc8a126631715cab447af264a2afb6c6c4b7',
    'multi_source_dijkstra.py': 'b1f33b885271d16e663faf886f0a41bec37367f58c8e1cbf85b617dcd7da540e',
    'nodes/taskassign_cluster_node.py': '99b55d52eb19e8fc090b149c6735c4a1f1810b712d3e6ca47e2ed1205580bec8',
}
MAP_HASH = '223fb1b53bc3875995240d3b285712dd6246117d32f4641e974f24c3b6fe291b'


def check(path, digest):
    content = path.read_bytes()
    if sha256(content).hexdigest() != digest:
        raise ValueError(f'Unexpected content in {path}. Check the pinned revision and local edits.')
    return content


def fetch(path, url, digest):
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        with urlopen(url, timeout=40) as response:
            data = response.read(2_000_000)
        if sha256(data).hexdigest() != digest:
            raise ValueError(f'SHA-256 mismatch for {url}')
        with path.open('xb') as output:
            output.write(data)
    return check(path, digest)


def verify_sources(upstream):
    for name, digest in SOURCES.items():
        check(upstream / PACKAGE / name, digest)


def verify_auction(upstream):
    name = 'nodes/taskassign_cluster_node.py'
    check(upstream / PACKAGE / name, SOURCES[name])


def prepare(directory, *, map_only=False):
    # Only the three definitions used for inspection. Leave full reference clones untouched.
    for name, digest in (() if map_only else SOURCES.items()):
        fetch(directory / PACKAGE / name,
              f'{RAW}/NancyLi02/OATH_Planner/{UPSTREAM_COMMIT}/{PACKAGE}/{name}', digest)
    pgm = fetch(directory / 'demo_map.pgm',
                f'{RAW}/RobotnikAutomation/robotnik_simulation/{MAP_REVISION}/{MAP_DIR}/demo_map.pgm',
                MAP_HASH)
    # Pinned demo_map.yaml: trinary, negate=0, levels 0/205/254. Grid rows increase northward.
    with Image.open(BytesIO(pgm)) as image:
        pixels = np.flipud(np.asarray(image))
        grid = np.where(pixels == 254, 0, np.where(pixels == 0, 100, -1)).astype(np.int8)
    # Same translation as navigation.launch.py and the float32 resolution on OccupancyGrid.
    origin = [-29.371 + 19., -60.367 - 6., 0.]
    target = directory / 'occupancy.npz'
    if target.exists():
        with np.load(target) as saved:
            if not (np.array_equal(saved['occupancy'], grid)
                    and np.array_equal(saved['origin'], origin)
                    and saved['resolution'] == np.float32(.05)
                    and saved['frame'] == 'robot_map'):
                raise ValueError(f'Unexpected grid in {target}. Use a separate cache.')
    else:
        with target.open('xb') as stream:
            np.savez_compressed(stream, occupancy=grid, resolution=float(np.float32(.05)),
                                origin=origin, frame='robot_map', source=MAP_REVISION)
    return target


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=CACHE)
    parser.add_argument('--map-only', action='store_true')
    args = parser.parse_args()
    print('Offline map (no live Nav2 probe):', prepare(args.out, map_only=args.map_only))
