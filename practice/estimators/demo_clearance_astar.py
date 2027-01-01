"""Self-contained deterministic clearance-weighted 8-connected coarse-grid estimator.

Implements the platform's public ``estimate(request)`` API (``api_version == 1``)
with zero random sampling and zero Halton roadmap points (``nodes: []``, ``edges: []``).
"""
from math import dist, floor, hypot, inf, isfinite

import numpy as np
from scipy.ndimage import distance_transform_edt, label
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from shapely.geometry import LineString, Point, box

STRIDE = 4
RECOVERY_RADIUS_M = 0.8
CLEARANCE_PENALTY = 0.15

_STATE = {}


def _supercover(r0, c0, r1, c1):
    """Exact grid supercover between two floating-point cell coordinates."""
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


class _ClearanceGrid:
    def __init__(self, map_info, anchors, obstacles):
        with np.load(map_info['path'], allow_pickle=False) as snap:
            occ = np.ascontiguousarray(snap['occupancy'], dtype=np.int8)
            self.resolution = float(snap['resolution'])
            ox, oy, yaw = map(float, snap['origin'])
        self.grid_origin = np.array([ox, oy], dtype=float)
        self.grid_rotation = np.array(
            [[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]],
            dtype=float,
        )
        self.radius = float(map_info.get('robot_radius_m', 0.40))
        self.free_cells = occ == 0
        self.clearance = distance_transform_edt(np.pad(self.free_cells, 1))[1:-1, 1:-1] * self.resolution
        safe = self.clearance >= self.radius + np.sqrt(2.0) * self.resolution
        components, _ = label(safe)
        h, w = safe.shape

        anchors_arr = np.asarray(anchors, dtype=float)
        if anchors_arr.size == 0:
            raise ValueError('At least one anchor is required')
        if anchors_arr.ndim != 2 or anchors_arr.shape[1] != 2:
            raise ValueError('Anchors must be 2D coordinates')
        anchors_grid = (anchors_arr - self.grid_origin) @ self.grid_rotation / self.resolution
        cols, rows = np.floor(anchors_grid).astype(int).T
        if np.any(cols < 0) or np.any(rows < 0) or np.any(cols >= w) or np.any(rows >= h):
            raise ValueError('Anchor lies outside the occupancy grid')
        labels = components[rows, cols]
        if labels[0] == 0 or np.any(labels != labels[0]):
            raise ValueError('Anchors lack a common clearance-safe component')

        self.allowed_cells = (components == labels[0]).copy()
        self.stride = max(1, min(STRIDE, h, w))
        self.obstacles = []
        self.obstacle_specs = []
        self.obstacle_buffers = []
        self._apply_obstacles(obstacles)
        self._build_graph()

    def _to_grid(self, xy):
        col, row = (np.asarray(xy, dtype=float) - self.grid_origin) @ self.grid_rotation / self.resolution
        return float(row), float(col)

    def _to_world(self, row, col):
        world = np.array([col, row], dtype=float) * self.resolution @ self.grid_rotation.T + self.grid_origin
        return float(world[0]), float(world[1])

    def _apply_obstacles(self, obstacles):
        h, w = self.allowed_cells.shape
        changed = False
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
            changed = True
        return changed

    def update_obstacles(self, obstacles):
        if len(obstacles) == len(self.obstacles):
            return
        if self._apply_obstacles(obstacles):
            self._build_graph()

    def _build_graph(self):
        h, w = self.allowed_cells.shape
        s = self.stride
        rows_fine = np.arange(0, h, s, dtype=np.int32)
        cols_fine = np.arange(0, w, s, dtype=np.int32)
        sub = self.allowed_cells[np.ix_(rows_fine, cols_fine)]
        ch, cw = sub.shape
        self._coarse_index = np.full((ch, cw), -1, dtype=np.int32)
        cy, cx = np.nonzero(sub)
        n = len(cy)
        self._coarse_index[cy, cx] = np.arange(n, dtype=np.int32)
        coarse_rc = np.column_stack((rows_fine[cy], cols_fine[cx]))
        fine_centers = np.column_stack((coarse_rc[:, 1] + 0.5, coarse_rc[:, 0] + 0.5))
        world_pts = fine_centers * self.resolution @ self.grid_rotation.T + self.grid_origin
        self._coarse_xy = [tuple(map(float, p)) for p in world_pts]
        node_clear = self.clearance[coarse_rc[:, 0], coarse_rc[:, 1]]

        step_m = self.resolution * s
        moves = [(0, 1), (1, 0), (1, 1), (1, -1)]
        src_l, dst_l, wt_l = [], [], []
        allowed = self.allowed_cells
        for dr, dc in moves:
            if ch <= dr or cw <= abs(dc):
                continue
            r0 = slice(0, ch - dr)
            r1 = slice(dr, ch)
            c0 = slice(max(0, -dc), cw - max(0, dc))
            c1 = slice(max(0, dc), cw - max(0, -dc))
            a = self._coarse_index[r0, c0]
            b = self._coarse_index[r1, c1]
            valid = (a >= 0) & (b >= 0)
            if not np.any(valid):
                continue
            fr0 = rows_fine[r0][:, None]
            fc0 = cols_fine[c0][None, :]
            steps = max(abs(dr), abs(dc)) * s * 2
            for step in range(1, steps):
                frac = step / steps
                fr = np.floor(fr0 + 0.5 + dr * s * frac).astype(np.int32)
                fc = np.floor(fc0 + 0.5 + dc * s * frac).astype(np.int32)
                valid &= allowed[fr, fc]
            if dr and dc:
                valid &= (self._coarse_index[r0, c1] >= 0) & (self._coarse_index[r1, c0] >= 0)
            u = a[valid]
            v = b[valid]
            if len(u):
                mid_clear = 0.5 * (node_clear[u] + node_clear[v])
                margin = np.maximum(0.05, mid_clear - self.radius)
                wt = step_m * hypot(dr, dc) * (1.0 + CLEARANCE_PENALTY / margin)
                src_l.extend((u, v))
                dst_l.extend((v, u))
                wt_l.extend((wt, wt))

        if src_l:
            self._csr = coo_matrix(
                (np.concatenate(wt_l), (np.concatenate(src_l), np.concatenate(dst_l))),
                shape=(n, n),
            ).tocsr()
        else:
            self._csr = coo_matrix((n, n), dtype=np.float64).tocsr()
        self._node_degree = np.diff(self._csr.indptr)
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

    def _dijkstra(self, node_id):
        if node_id not in self._dist_cache:
            self._dist_cache[node_id] = dijkstra(self._csr, directed=False, indices=int(node_id))
        return self._dist_cache[node_id]

    def connectors(self, xy):
        key = (float(xy[0]), float(xy[1]))
        if key in self._conn_cache:
            return self._conn_cache[key]
        if not self.point_allowed(key):
            self._conn_cache[key] = []
            return []
        row, col = self._to_grid(key)
        cr = int(round((row - 0.5) / self.stride))
        cc = int(round((col - 0.5) / self.stride))
        ch, cw = self._coarse_index.shape
        for radius in (2, 4, 8):
            r_lo, r_hi = max(0, cr - radius), min(ch - 1, cr + radius)
            c_lo, c_hi = max(0, cc - radius), min(cw - 1, cc + radius)
            block = self._coarse_index[r_lo:r_hi + 1, c_lo:c_hi + 1]
            nodes = block[block >= 0]
            if not len(nodes):
                continue
            scored = sorted(
                (dist(key, self._coarse_xy[int(v)]), int(v))
                for v in nodes if self._node_degree[int(v)] > 0
            )
            for length, v in scored:
                if self.visible(key, self._coarse_xy[v]):
                    self._conn_cache[key] = [(v, length)]
                    return self._conn_cache[key]
        self._conn_cache[key] = []
        return []

    def recovery_start(self, xy):
        key = (float(xy[0]), float(xy[1]))
        if key in self._rec_cache:
            return self._rec_cache[key]
        row, col = self._to_grid(key)
        r_raw, c_raw = int(floor(row)), int(floor(col))
        h, w = self.free_cells.shape
        if r_raw < 0 or c_raw < 0 or r_raw >= h or c_raw >= w or not self.free_cells[r_raw, c_raw]:
            self._rec_cache[key] = None
            return None
        if self.obstacles and any(obs.covers(Point(key)) for obs in self.obstacles):
            self._rec_cache[key] = None
            return None
        step_m = self.resolution * self.stride
        span = int(np.ceil(RECOVERY_RADIUS_M / step_m)) + 1
        cr = int(round((row - 0.5) / self.stride))
        cc = int(round((col - 0.5) / self.stride))
        ch, cw = self._coarse_index.shape
        r_lo, r_hi = max(0, cr - span), min(ch - 1, cr + span)
        c_lo, c_hi = max(0, cc - span), min(cw - 1, cc + span)
        if r_lo > r_hi or c_lo > c_hi:
            self._rec_cache[key] = None
            return None
        block = self._coarse_index[r_lo:r_hi + 1, c_lo:c_hi + 1]
        nodes = block[block >= 0]
        candidates = sorted(
            (length, int(v)) for v in nodes
            if self._node_degree[int(v)] > 0 and (length := dist(key, self._coarse_xy[int(v)])) <= RECOVERY_RADIUS_M
        )
        for length, v in candidates:
            if self.recovery_visible(key, self._coarse_xy[v]):
                self._rec_cache[key] = (v, length)
                return self._rec_cache[key]
        self._rec_cache[key] = None
        return None

    def distance(self, first, second):
        a = (float(first[0]), float(first[1]))
        b = (float(second[0]), float(second[1]))
        if a == b:
            return 0.0 if self.connectors(a) else inf
        if not (self.point_allowed(a) and self.point_allowed(b)):
            return inf
        if dist(a, b) <= 2.0 * self.resolution * self.stride and self.visible(a, b):
            return dist(a, b)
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
        if not self.point_allowed(b):
            return inf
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
            tuple(map(tuple, request['anchors'])),
        )
        obstacles = request.get('obstacles', [])
        specs = [
            (tuple(map(float, item['xy'])), tuple(map(float, item['size'])))
            for item in obstacles
        ]
        prev = _STATE.get('grid')
        if (_STATE.get('key') == key and prev is not None
                and len(specs) >= len(prev.obstacle_specs)
                and specs[:len(prev.obstacle_specs)] == prev.obstacle_specs):
            grid = prev
            grid.update_obstacles(obstacles)
        else:
            grid = _ClearanceGrid(map_info, request['anchors'], obstacles)
            _STATE['key'] = key
            _STATE['grid'] = grid
        _STATE['revision'] = request.get('revision', 0)
        return {
            'ok': True,
            'summary': {
                'mode': 'clearance_grid_8conn',
                'coarse_cells': len(grid._coarse_xy),
                'step_m': round(grid.resolution * grid.stride, 3),
            },
            'nodes': [],
            'edges': [],
        }
    if action == 'query':
        grid = _STATE.get('grid')
        if grid is None:
            raise RuntimeError('Estimator queried before prepare')
        robots = request['robots']
        tasks = request['tasks']
        robot_to_task = {}
        for rname, rinfo in robots.items():
            rxy = rinfo['xy']
            row = {}
            for tid, tinfo in tasks.items():
                d = grid.robot_distance(rxy, tinfo['xy'])
                row[tid] = float(d) if isfinite(d) else None
            robot_to_task[rname] = row
        tids = list(tasks)
        task_to_task = {tid: {} for tid in tids}
        for i, a in enumerate(tids):
            task_to_task[a][a] = 0.0
            for j in range(i + 1, len(tids)):
                b = tids[j]
                d = grid.distance(tasks[a]['xy'], tasks[b]['xy'])
                val = float(d) if isfinite(d) else None
                task_to_task[a][b] = val
                task_to_task[b][a] = val
        return {'robot_to_task_m': robot_to_task, 'task_to_task_m': task_to_task}
    raise ValueError(f'Unknown estimator action {action}')
