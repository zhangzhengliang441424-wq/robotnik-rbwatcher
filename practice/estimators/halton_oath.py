"""Self-contained OATH Adaptive Halton + Delaunay + Dijkstra map-preprocessing plugin."""
from math import dist, floor, hypot, inf, isfinite

import numpy as np
from scipy.ndimage import distance_transform_edt, label
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import Delaunay
from shapely.geometry import LineString, Point, box

SAMPLES = 2400
RECOVERY_RADIUS_M = 0.8
MAX_CONNECTORS = 8

_STATE = {}


def _halton_1d(count, base):
    """Exact Van der Corput sequence in the given prime base."""
    indices = np.arange(1, count + 1, dtype=np.int64)
    out = np.zeros(count, dtype=np.float64)
    factor = 1.0 / base
    while np.any(indices > 0):
        out += (indices % base) * factor
        indices //= base
        factor /= base
    return out


def _density_probability(clearance, r_min, r_mid, p_near=0.5, p_far=0.2):
    """OATH adaptive obstacle-proximity acceptance probability."""
    if clearance < r_min:
        return 0.0
    if clearance <= r_mid:
        return p_near
    decay = np.exp(-2.0 * (clearance - r_mid))
    return p_far + (p_near - p_far) * float(decay)


def _supercover(r0, c0, r1, c1):
    dr, dc = r1 - r0, c1 - c0
    steps = max(1, int(np.ceil(hypot(dr, dc) * 4.0)))
    t = np.linspace(0.0, 1.0, steps + 1)
    rs = np.floor(r0 + dr * t).astype(np.int32)
    cs = np.floor(c0 + dc * t).astype(np.int32)
    diag = (rs[1:] != rs[:-1]) & (cs[1:] != cs[:-1])
    if np.any(diag):
        return (
            np.concatenate((rs, rs[:-1][diag], rs[1:][diag])),
            np.concatenate((cs, cs[1:][diag], cs[:-1][diag])),
        )
    return rs, cs


class _HaltonRoadmap:
    def __init__(self, map_info, anchors, obstacles, seed):
        with np.load(map_info['path'], allow_pickle=False) as snap:
            occ = np.ascontiguousarray(snap['occupancy'], dtype=np.int8)
            self.resolution = float(snap['resolution'])
            ox, oy, yaw = map(float, snap['origin'])
        self.grid_origin = np.array([ox, oy], dtype=float)
        self.grid_rotation = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]], dtype=float)
        self.radius = float(map_info.get('robot_radius_m', 0.40))
        self.free_cells = occ == 0
        clear = distance_transform_edt(np.pad(self.free_cells, 1))[1:-1, 1:-1] * self.resolution
        safe = clear >= self.radius + np.sqrt(2.0) * self.resolution
        components, _ = label(safe)
        h, w = safe.shape
        anchors_arr = np.asarray(anchors, dtype=float)
        anchors_grid = (anchors_arr - self.grid_origin) @ self.grid_rotation / self.resolution
        cols, rows = np.floor(anchors_grid).astype(int).T
        if np.any(cols < 0) or np.any(rows < 0) or np.any(cols >= w) or np.any(rows >= h):
            raise ValueError('Anchor lies outside the occupancy grid')
        labels = components[rows, cols]
        if labels[0] == 0 or np.any(labels != labels[0]):
            raise ValueError('Anchors lack a common clearance-safe component')
        self.allowed_cells = (components == labels[0]).copy()
        self.obstacles = []
        self.obstacle_specs = []
        self.obstacle_buffers = []
        self._apply_obstacles(obstacles)

        ys, xs = np.nonzero(self.allowed_cells)
        xmin, xmax = float(xs.min()), float(xs.max() + 1)
        ymin, ymax = float(ys.min()), float(ys.max() + 1)
        target_samples = min(SAMPLES, max(32, int(len(ys) * 0.5)))
        cap = target_samples * 15
        hx = xmin + _halton_1d(cap, 2) * (xmax - xmin)
        hy = ymin + _halton_1d(cap, 3) * (ymax - ymin)
        rng = np.random.RandomState(int(seed) & 0xFFFFFFFF)
        sampled_grid = []
        for gx, gy in zip(hx, hy):
            col, row = int(floor(gx)), int(floor(gy))
            if 0 <= row < h and 0 <= col < w and self.allowed_cells[row, col]:
                if rng.rand() < _density_probability(clear[row, col], self.radius, self.radius + 0.2):
                    sampled_grid.append((gx, gy))
                    if len(sampled_grid) == target_samples:
                        break
        if len(sampled_grid) < target_samples:
            # Deterministic fallback fill if a small grid rejected too many adaptive draws.
            order = rng.permutation(len(ys))
            for idx in order:
                sampled_grid.append((float(xs[idx]) + 0.5, float(ys[idx]) + 0.5))
                if len(sampled_grid) == target_samples:
                    break
        sampled_world = np.asarray(sampled_grid, dtype=float) * self.resolution @ self.grid_rotation.T + self.grid_origin
        pts = [tuple(map(float, p)) for p in sampled_world] + [tuple(map(float, p)) for p in anchors]
        self.points = list(dict.fromkeys(pts))
        self.points_arr = np.asarray(self.points, dtype=float)
        self.index = {p: i for i, p in enumerate(self.points)}
        self.edges = []
        examined = set()
        for tri in Delaunay(self.points_arr).simplices:
            for k in range(3):
                a, b = int(tri[k]), int(tri[(k + 1) % 3])
                pair = (a, b) if a < b else (b, a)
                if pair in examined:
                    continue
                examined.add(pair)
                if self.visible(self.points[pair[0]], self.points[pair[1]]):
                    self.edges.append(pair)
        self._rebuild_csr()

    def _to_grid(self, xy):
        col, row = (np.asarray(xy, dtype=float) - self.grid_origin) @ self.grid_rotation / self.resolution
        return float(row), float(col)

    def _to_world(self, row, col):
        world = np.array([col, row], dtype=float) * self.resolution @ self.grid_rotation.T + self.grid_origin
        return float(world[0]), float(world[1])

    def _apply_obstacles(self, obstacles):
        h, w = self.allowed_cells.shape
        for item in obstacles[len(self.obstacles):]:
            x, y = map(float, item['xy'])
            width, length = map(float, item['size'])
            poly = box(x - width / 2.0, y - length / 2.0, x + width / 2.0, y + length / 2.0)
            buf = poly.buffer(self.radius)
            self.obstacles.append(poly)
            self.obstacle_specs.append(((x, y), (width, length)))
            self.obstacle_buffers.append(buf)
            minx, miny, maxx, maxy = buf.bounds
            corners = np.array([[minx, miny], [minx, maxy], [maxx, miny], [maxx, maxy]], dtype=float)
            gc = (corners - self.grid_origin) @ self.grid_rotation / self.resolution
            c_lo = max(0, int(floor(gc[:, 0].min())) - 1)
            c_hi = min(w - 1, int(np.ceil(gc[:, 0].max())) + 1)
            r_lo = max(0, int(floor(gc[:, 1].min())) - 1)
            r_hi = min(h - 1, int(np.ceil(gc[:, 1].max())) + 1)
            half = 0.5 * self.resolution
            for r in range(r_lo, r_hi + 1):
                for c in range(c_lo, c_hi + 1):
                    if not self.allowed_cells[r, c]:
                        continue
                    wx, wy = self._to_world(r + 0.5, c + 0.5)
                    if buf.intersects(box(wx - half, wy - half, wx + half, wy + half)):
                        self.allowed_cells[r, c] = False

    def update_obstacles(self, obstacles):
        if len(obstacles) == len(self.obstacles):
            return
        self._apply_obstacles(obstacles)
        self.edges = [(a, b) for a, b in self.edges if self.visible(self.points[a], self.points[b])]
        self._rebuild_csr()

    def _rebuild_csr(self):
        n = len(self.points)
        if self.edges:
            arr = np.asarray(self.edges, dtype=np.int32)
            a, b = arr[:, 0], arr[:, 1]
            diff = self.points_arr[a] - self.points_arr[b]
            w = np.hypot(diff[:, 0], diff[:, 1])
            src = np.concatenate((a, b))
            dst = np.concatenate((b, a))
            wt = np.concatenate((w, w))
            self._csr = coo_matrix((wt, (src, dst)), shape=(n, n)).tocsr()
        else:
            self._csr = coo_matrix((n, n), dtype=np.float64).tocsr()
        self._degree = np.diff(self._csr.indptr)
        self._dist_cache = {}
        self._conn_cache = {}
        self._rec_cache = {}

    def point_allowed(self, xy):
        row, col = self._to_grid(xy)
        r, c = int(floor(row)), int(floor(col))
        h, w = self.allowed_cells.shape
        if r < 0 or c < 0 or r >= h or c >= w or not self.allowed_cells[r, c]:
            return False
        if self.obstacle_buffers:
            pt = Point(xy)
            if any(buf.covers(pt) for buf in self.obstacle_buffers):
                return False
        return True

    def visible(self, first, second):
        if not (self.point_allowed(first) and self.point_allowed(second)):
            return False
        if self.obstacle_buffers:
            seg = LineString((first, second))
            if any(seg.intersects(buf) for buf in self.obstacle_buffers):
                return False
        r0, c0 = self._to_grid(first)
        r1, c1 = self._to_grid(second)
        rs, cs = _supercover(r0, c0, r1, c1)
        h, w = self.allowed_cells.shape
        if np.any(rs < 0) or np.any(cs < 0) or np.any(rs >= h) or np.any(cs >= w):
            return False
        return bool(np.all(self.allowed_cells[rs, cs]))

    def recovery_visible(self, first, second):
        if self.obstacles:
            seg = LineString((first, second))
            if any(seg.intersects(obs) for obs in self.obstacles):
                return False
        r0, c0 = self._to_grid(first)
        r1, c1 = self._to_grid(second)
        rs, cs = _supercover(r0, c0, r1, c1)
        h, w = self.free_cells.shape
        if np.any(rs < 0) or np.any(cs < 0) or np.any(rs >= h) or np.any(cs >= w):
            return False
        return bool(np.all(self.free_cells[rs, cs]))

    def _dijkstra(self, vertex):
        if vertex not in self._dist_cache:
            self._dist_cache[vertex] = dijkstra(self._csr, directed=False, indices=int(vertex))
        return self._dist_cache[vertex]

    def connectors(self, xy):
        key = (float(xy[0]), float(xy[1]))
        if key in self._conn_cache:
            return self._conn_cache[key]
        if not self.point_allowed(key):
            self._conn_cache[key] = []
            return []
        if key in self.index:
            v = self.index[key]
            res = [(v, 0.0)] if self._degree[v] > 0 else []
            self._conn_cache[key] = res
            return res
        d = np.hypot(self.points_arr[:, 0] - key[0], self.points_arr[:, 1] - key[1])
        order = np.argsort(d)
        found = []
        for idx in order:
            v = int(idx)
            if self._degree[v] > 0 and self.visible(key, self.points[v]):
                found.append((v, float(d[v])))
                if len(found) == MAX_CONNECTORS:
                    break
        self._conn_cache[key] = found
        return found

    def recovery_start(self, xy):
        key = (float(xy[0]), float(xy[1]))
        if key in self._rec_cache:
            return self._rec_cache[key]
        row, col = self._to_grid(key)
        r, c = int(floor(row)), int(floor(col))
        h, w = self.free_cells.shape
        if r < 0 or c < 0 or r >= h or c >= w or not self.free_cells[r, c]:
            self._rec_cache[key] = None
            return None
        d = np.hypot(self.points_arr[:, 0] - key[0], self.points_arr[:, 1] - key[1])
        within = np.flatnonzero((d <= RECOVERY_RADIUS_M) & (self._degree > 0))
        order = within[np.argsort(d[within])]
        for idx in order:
            v = int(idx)
            if self.recovery_visible(key, self.points[v]):
                self._rec_cache[key] = (v, float(d[v]))
                return self._rec_cache[key]
        self._rec_cache[key] = None
        return None

    def distance(self, first, second):
        a = (float(first[0]), float(first[1]))
        b = (float(second[0]), float(second[1]))
        if a == b:
            return 0.0 if self.connectors(a) else inf
        ca, cb = self.connectors(a), self.connectors(b)
        if not ca or not cb:
            return inf
        best = inf
        for vb, db in cb:
            dists = self._dijkstra(vb)
            for va, da in ca:
                cand = da + float(dists[va]) + db
                if cand < best:
                    best = cand
        return best

    def robot_distance(self, first, second):
        a = (float(first[0]), float(first[1]))
        b = (float(second[0]), float(second[1]))
        if self.connectors(a):
            return self.distance(a, b)
        rec = self.recovery_start(a)
        if rec is None:
            return inf
        va, approach = rec
        cb = self.connectors(b)
        if not cb:
            return inf
        best = inf
        for vb, db in cb:
            dists = self._dijkstra(vb)
            cand = approach + float(dists[va]) + db
            if cand < best:
                best = cand
        return best


def estimate(request):
    if request.get('api_version') != 1:
        raise ValueError('Unsupported estimator API version')
    action = request['action']
    if action == 'prepare':
        map_info = request['map']
        key = (
            map_info.get('sha256') or map_info['path'],
            float(map_info.get('robot_radius_m', 0.40)),
            int(request['seed']),
            tuple(map(tuple, request['anchors'])),
        )
        obstacles = request.get('obstacles', [])
        specs = [
            (tuple(map(float, item['xy'])), tuple(map(float, item['size'])))
            for item in obstacles
        ]
        prev = _STATE.get('roadmap')
        if (_STATE.get('key') == key and prev is not None
                and len(specs) >= len(prev.obstacle_specs)
                and specs[:len(prev.obstacle_specs)] == prev.obstacle_specs):
            roadmap = prev
            roadmap.update_obstacles(obstacles)
        else:
            roadmap = _HaltonRoadmap(map_info, request['anchors'], obstacles, request['seed'])
            _STATE['key'] = key
            _STATE['roadmap'] = roadmap
        _STATE['revision'] = request.get('revision', 0)
        return {
            'ok': True,
            'summary': {'vertices': len(roadmap.points), 'edges': len(roadmap.edges)},
            'nodes': [[round(x, 4), round(y, 4)] for x, y in roadmap.points],
            'edges': [[a, b] for a, b in roadmap.edges],
        }
    if action == 'query':
        roadmap = _STATE.get('roadmap')
        if roadmap is None:
            raise RuntimeError('Estimator queried before prepare')
        robots = request['robots']
        tasks = request['tasks']
        robot_to_task = {}
        for rname, rinfo in robots.items():
            rxy = rinfo['xy']
            row = {}
            for tid, tinfo in tasks.items():
                d = roadmap.robot_distance(rxy, tinfo['xy'])
                row[tid] = float(d) if isfinite(d) else None
            robot_to_task[rname] = row
        tids = list(tasks)
        task_to_task = {tid: {} for tid in tids}
        for i, a in enumerate(tids):
            task_to_task[a][a] = 0.0
            for j in range(i + 1, len(tids)):
                b = tids[j]
                d = roadmap.distance(tasks[a]['xy'], tasks[b]['xy'])
                val = float(d) if isfinite(d) else None
                task_to_task[a][b] = val
                task_to_task[b][a] = val
        return {'robot_to_task_m': robot_to_task, 'task_to_task_m': task_to_task}
    raise ValueError(f'Unknown estimator action {action}')
