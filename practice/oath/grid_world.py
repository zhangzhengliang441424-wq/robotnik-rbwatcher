"""Deterministic clearance-safe occupancy-grid ground navigation (algorithm-neutral)."""
from functools import lru_cache
from hashlib import sha256
from math import dist, floor, hypot, inf, isfinite
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, label
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from shapely.geometry import LineString, Point, box


@lru_cache(maxsize=8)
def _base_clearance(grid_digest, shape, resolution, raw_bytes):
    occupancy = np.frombuffer(raw_bytes, dtype=np.int8).reshape(shape)
    free = occupancy == 0
    clear = distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1] * resolution
    free.setflags(write=False)
    clear.setflags(write=False)
    return free, clear


def _supercover_cells(r0, c0, r1, c1):
    """Exact grid supercover between two floating-point cell coordinates."""
    dr = r1 - r0
    dc = c1 - c0
    steps = max(1, int(np.ceil(hypot(dr, dc) * 4.0)))
    t = np.linspace(0.0, 1.0, steps + 1)
    rs = np.floor(r0 + dr * t).astype(np.int32)
    cs = np.floor(c0 + dc * t).astype(np.int32)
    # Include exact endpoints and orthogonal corners whenever diagonal step jumps both axes.
    out_r = [rs]
    out_c = [cs]
    diag = (rs[1:] != rs[:-1]) & (cs[1:] != cs[:-1])
    if np.any(diag):
        out_r.extend((rs[:-1][diag], rs[1:][diag]))
        out_c.extend((cs[1:][diag], cs[:-1][diag]))
    return np.concatenate(out_r), np.concatenate(out_c)


class GridNavigation:
    """Algorithm-neutral deterministic navigation world built directly on occupancy.npz."""

    points = ()
    edges = ()

    def __init__(self, occupancy, resolution, origin, anchors, radius=0.40, *,
                 map_path=None, map_sha256=None, frame='robot_map'):
        occ = np.ascontiguousarray(occupancy, dtype=np.int8)
        self.resolution = float(resolution)
        x, y, yaw = map(float, origin)
        self.origin = (x, y, yaw)
        self.grid_origin = np.array([x, y], dtype=float)
        self.grid_rotation = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]], dtype=float)
        self.radius = float(radius)
        self.frame = str(frame)
        self.map_path = Path(map_path).resolve() if map_path else None
        raw = occ.tobytes()
        digest = sha256(raw).hexdigest()
        self.map_sha256 = map_sha256 or (
            sha256(self.map_path.read_bytes()).hexdigest() if self.map_path and self.map_path.is_file() else digest
        )
        self.free_cells, clear = _base_clearance(digest, occ.shape, self.resolution, raw)
        safe = clear >= self.radius + np.sqrt(2.0) * self.resolution
        components, _ = label(safe)
        height, width = safe.shape
        if not anchors:
            raise ValueError('At least one anchor is required to select the navigable component')
        anchors_grid = (np.asarray(anchors, dtype=float) - self.grid_origin) @ self.grid_rotation / self.resolution
        cols, rows = np.floor(anchors_grid).astype(int).T
        if (np.any(cols < 0) or np.any(rows < 0) or np.any(cols >= width) or np.any(rows >= height)):
            raise ValueError('A target lies outside the occupancy grid')
        labels = components[rows, cols]
        if labels[0] == 0 or np.any(labels != labels[0]):
            raise ValueError('Targets lack a common clearance-safe component')
        self.base_allowed = components == labels[0]
        self.allowed_cells = self.base_allowed.copy()
        self.obstacles = []
        self._obstacle_buffers = []
        self.revision = 0
        self.stride = self._choose_stride(int(self.allowed_cells.sum()), self.resolution)
        self._build_graph()

    @staticmethod
    def _choose_stride(safe_cell_count, resolution):
        if safe_cell_count > 250_000:
            return max(1, min(3, int(round(0.15 / resolution))))
        if safe_cell_count > 40_000:
            return max(1, min(2, int(round(0.10 / resolution))))
        return 1

    def _to_grid(self, xy):
        col, row = (np.asarray(xy, dtype=float) - self.grid_origin) @ self.grid_rotation / self.resolution
        return float(row), float(col)

    def _to_world(self, row, col):
        world = np.array([col, row], dtype=float) * self.resolution @ self.grid_rotation.T + self.grid_origin
        return float(world[0]), float(world[1])

    def map_metadata(self, path_override=None):
        path = Path(path_override).resolve() if path_override else self.map_path
        return dict(
            path=str(path) if path else None,
            frame=self.frame,
            resolution=self.resolution,
            origin=list(self.origin),
            robot_radius_m=self.radius,
            sha256=self.map_sha256,
        )

    def _build_graph(self):
        h, w = self.allowed_cells.shape
        s = self.stride
        # Coarse cell center at fine coordinates (r*s + 0.5, c*s + 0.5)
        rows_fine = np.arange(0, h, s, dtype=np.int32)
        cols_fine = np.arange(0, w, s, dtype=np.int32)
        sub = self.allowed_cells[np.ix_(rows_fine, cols_fine)]
        ch, cw = sub.shape
        self._coarse_index = np.full((ch, cw), -1, dtype=np.int32)
        cy, cx = np.nonzero(sub)
        n = len(cy)
        self._coarse_index[cy, cx] = np.arange(n, dtype=np.int32)
        self._coarse_rc = np.column_stack((rows_fine[cy], cols_fine[cx]))
        fine_centers = np.column_stack((self._coarse_rc[:, 1] + 0.5, self._coarse_rc[:, 0] + 0.5))
        world_pts = fine_centers * self.resolution @ self.grid_rotation.T + self.grid_origin
        self._coarse_xy = [tuple(map(float, p)) for p in world_pts]

        step_m = self.resolution * s
        moves = [(0, 1), (1, 0), (1, 1), (1, -1), (1, 2), (2, 1), (1, -2), (2, -1)]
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
            # Vectorized fine-cell collision verification along each segment so no edge clips an obstacle.
            fr0 = rows_fine[r0][:, None]
            fc0 = cols_fine[c0][None, :]
            steps = max(abs(dr), abs(dc)) * s * 2
            for step in range(1, steps):
                frac = step / steps
                fr = np.floor(fr0 + 0.5 + dr * s * frac).astype(np.int32)
                fc = np.floor(fc0 + 0.5 + dc * s * frac).astype(np.int32)
                valid &= allowed[fr, fc]
            if dr and dc:
                # Also prevent diagonal corner-cutting at coarse granularity.
                if abs(dr) == 1 and abs(dc) == 1:
                    valid &= (self._coarse_index[r0, c1] >= 0) & (self._coarse_index[r1, c0] >= 0)
            u = a[valid]
            v = b[valid]
            if len(u):
                wt = np.full(len(u), step_m * hypot(dr, dc), dtype=np.float64)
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
        self._dijkstra_cache = lru_cache(maxsize=512)(self._solve_dijkstra)
        self.connectors = lru_cache(maxsize=2048)(self._connectors)
        self.recovery_start = lru_cache(maxsize=1024)(self._recovery_start)
        self.distance = lru_cache(maxsize=8192)(self._distance)

    def _clear_caches(self):
        self._dijkstra_cache.cache_clear()
        self.connectors.cache_clear()
        self.recovery_start.cache_clear()
        self.distance.cache_clear()

    def _solve_dijkstra(self, node_id):
        dists, preds = dijkstra(self._csr, directed=False, indices=int(node_id), return_predecessors=True)
        return dists, preds

    def add_obstacle(self, polygon):
        if polygon.geom_type != 'Polygon' or polygon.is_empty or not polygon.is_valid:
            raise ValueError('Obstacle must be a valid polygon')
        buffered = polygon.buffer(self.radius)
        self.obstacles.append(polygon)
        self._obstacle_buffers.append(buffered)
        # Rasterize buffered polygon conservatively onto allowed_cells.
        minx, miny, maxx, maxy = buffered.bounds
        corners = np.array([[minx, miny], [minx, maxy], [maxx, miny], [maxx, maxy]], dtype=float)
        grid_corners = (corners - self.grid_origin) @ self.grid_rotation / self.resolution
        h, w = self.allowed_cells.shape
        c_lo = max(0, int(floor(grid_corners[:, 0].min())) - 1)
        c_hi = min(w - 1, int(np.ceil(grid_corners[:, 0].max())) + 1)
        r_lo = max(0, int(floor(grid_corners[:, 1].min())) - 1)
        r_hi = min(h - 1, int(np.ceil(grid_corners[:, 1].max())) + 1)
        if r_lo <= r_hi and c_lo <= c_hi:
            half = 0.5 * self.resolution
            for r in range(r_lo, r_hi + 1):
                for c in range(c_lo, c_hi + 1):
                    if not self.allowed_cells[r, c]:
                        continue
                    wx, wy = self._to_world(r + 0.5, c + 0.5)
                    if buffered.intersects(box(wx - half, wy - half, wx + half, wy + half)):
                        self.allowed_cells[r, c] = False
        self.revision += 1
        self._build_graph()

    def point_allowed(self, xy):
        row, col = self._to_grid(xy)
        r, c = int(floor(row)), int(floor(col))
        h, w = self.allowed_cells.shape
        if r < 0 or c < 0 or r >= h or c >= w or not self.allowed_cells[r, c]:
            return False
        if self._obstacle_buffers:
            pt = Point(xy)
            if any(buf.covers(pt) for buf in self._obstacle_buffers):
                return False
        return True

    def visible(self, first, second):
        if not (self.point_allowed(first) and self.point_allowed(second)):
            return False
        if self._obstacle_buffers:
            seg = LineString((first, second))
            if any(seg.intersects(buf) for buf in self._obstacle_buffers):
                return False
        r0, c0 = self._to_grid(first)
        r1, c1 = self._to_grid(second)
        rs, cs = _supercover_cells(r0, c0, r1, c1)
        h, w = self.allowed_cells.shape
        if np.any(rs < 0) or np.any(cs < 0) or np.any(rs >= h) or np.any(cs >= w):
            return False
        return bool(np.all(self.allowed_cells[rs, cs]))

    def recovery_visible(self, first, second):
        """Permit clearance-margin recovery through known free cells only."""
        if self.obstacles:
            line = LineString((first, second))
            if any(line.intersects(obs) for obs in self.obstacles):
                return False
        r0, c0 = self._to_grid(first)
        r1, c1 = self._to_grid(second)
        rs, cs = _supercover_cells(r0, c0, r1, c1)
        h, w = self.free_cells.shape
        if np.any(rs < 0) or np.any(cs < 0) or np.any(rs >= h) or np.any(cs >= w):
            return False
        return bool(np.all(self.free_cells[rs, cs]))

    def node_point(self, node_id):
        return self._coarse_xy[int(node_id)]

    def _connectors(self, xy):
        if not self.point_allowed(xy):
            return []
        row, col = self._to_grid(xy)
        cr = int(round((row - 0.5) / self.stride))
        cc = int(round((col - 0.5) / self.stride))
        ch, cw = self._coarse_index.shape
        candidates = []
        for radius in (2, 4, 8):
            r_lo, r_hi = max(0, cr - radius), min(ch - 1, cr + radius)
            c_lo, c_hi = max(0, cc - radius), min(cw - 1, cc + radius)
            block = self._coarse_index[r_lo:r_hi + 1, c_lo:c_hi + 1]
            nodes = block[block >= 0]
            if not len(nodes):
                continue
            scored = sorted(
                (dist(xy, self._coarse_xy[int(v)]), int(v))
                for v in nodes if self._node_degree[int(v)] > 0
            )
            for length, v in scored:
                if self.visible(xy, self._coarse_xy[v]):
                    return [(v, length)]
        return candidates

    def _recovery_start(self, xy, max_radius=0.8):
        if max_radius <= 0:
            return None
        row, col = self._to_grid(xy)
        r_raw, c_raw = int(floor(row)), int(floor(col))
        h, w = self.free_cells.shape
        if r_raw < 0 or c_raw < 0 or r_raw >= h or c_raw >= w or not self.free_cells[r_raw, c_raw]:
            return None
        if self.obstacles and any(obs.covers(Point(xy)) for obs in self.obstacles):
            return None
        step_m = self.resolution * self.stride
        span = int(np.ceil(max_radius / step_m)) + 1
        cr = int(round((row - 0.5) / self.stride))
        cc = int(round((col - 0.5) / self.stride))
        ch, cw = self._coarse_index.shape
        r_lo, r_hi = max(0, cr - span), min(ch - 1, cr + span)
        c_lo, c_hi = max(0, cc - span), min(cw - 1, cc + span)
        if r_lo > r_hi or c_lo > c_hi:
            return None
        block = self._coarse_index[r_lo:r_hi + 1, c_lo:c_hi + 1]
        nodes = block[block >= 0]
        candidates = sorted(
            (length, int(v)) for v in nodes
            if self._node_degree[int(v)] > 0 and (length := dist(xy, self._coarse_xy[int(v)])) <= max_radius
        )
        for length, v in candidates:
            if self.recovery_visible(xy, self._coarse_xy[v]):
                return v, length
        return None

    def add_task_anchor(self, xy):
        return bool(self.connectors(xy))

    def _distance(self, first, second):
        if first == second:
            return 0.0 if self.connectors(first) else inf
        if not (self.point_allowed(first) and self.point_allowed(second)):
            return inf
        if self.visible(first, second):
            return dist(first, second)
        starts = self.connectors(first)
        goals = self.connectors(second)
        if not starts or not goals:
            return inf
        best = inf
        for b, cost_b in goals:
            dists, _ = self._dijkstra_cache(b)
            for a, cost_a in starts:
                cand = cost_a + float(dists[a]) + cost_b
                if cand < best:
                    best = cand
        return best

    def robot_distance(self, first, second):
        if self.connectors(first):
            return self.distance(first, second)
        start = self.recovery_start(first)
        if start is None:
            return inf
        vertex, approach = start
        return approach + self.distance(self._coarse_xy[vertex], second)

    def _smooth_path(self, waypoints):
        """Greedy line-of-sight string-pulling on the exact 5 cm clearance mask."""
        if len(waypoints) <= 2:
            return waypoints
        smoothed = [waypoints[0]]
        idx = 0
        last = len(waypoints) - 1
        while idx < last:
            chosen = idx + 1
            for probe in range(last, idx + 1, -1):
                if self.visible(waypoints[idx], waypoints[probe]):
                    chosen = probe
                    break
            smoothed.append(waypoints[chosen])
            idx = chosen
        return smoothed

    def shortest_path(self, start, goal):
        """Return a collision-free waypoint list from start to goal (excluding start)."""
        if not self.point_allowed(goal):
            raise ValueError('Goal fails map clearance')
        if dist(start, goal) <= 1e-9:
            return [goal]
        direct = bool(self.connectors(start))
        if direct and self.visible(start, goal):
            return [goal]
        goals = self.connectors(goal)
        if not goals:
            raise ValueError('No route in the navigation grid')
        if direct:
            starts = self.connectors(start)
            prefix = []
        else:
            rec = self.recovery_start(start)
            if rec is None:
                raise ValueError('Start position cannot connect to the navigation grid')
            starts = [rec]
            prefix = [self._coarse_xy[rec[0]]]
        best = (inf, None, None, None)
        for b, cost_b in goals:
            dists, preds = self._dijkstra_cache(b)
            for a, cost_a in starts:
                total = cost_a + float(dists[a]) + cost_b
                if total < best[0]:
                    best = (total, a, b, preds)
        if not isfinite(best[0]):
            raise ValueError('No route in the navigation grid')
        _, current, target, preds = best
        chain = [self._coarse_xy[current]]
        while current != target:
            nxt = int(preds[current])
            if nxt < 0:
                raise ValueError('Disconnected navigation grid predecessor chain')
            current = nxt
            chain.append(self._coarse_xy[current])
        if direct:
            waypoints = self._smooth_path([start, *chain, goal])[1:]
        else:
            tail = self._smooth_path([*chain, goal])
            waypoints = prefix + tail[1:] if tail[0] == prefix[0] else prefix + tail
        return waypoints
