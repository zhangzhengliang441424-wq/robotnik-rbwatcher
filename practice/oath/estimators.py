"""Pluggable map preprocessing and ground-distance estimator layer."""
import re
from math import dist, inf, isfinite
from pathlib import Path
from time import perf_counter

import numpy as np
from grid_world import GridNavigation
from prepare_station import ROOT
from program import API_VERSION, LocalModule, resolve

DEFAULT_ESTIMATOR = 'euclidean'
BUILTIN_ESTIMATORS = ('euclidean', 'grid')
ESTIMATOR_ALIASES = {
    'halton_oath': ROOT / 'practice/estimators/halton_oath.py',
}


def resolve_estimator_spec(spec=None):
    """Return (kind, source_or_none, id_or_sha, display_name) without executing user code."""
    raw = DEFAULT_ESTIMATOR if not spec else str(spec)
    if raw in BUILTIN_ESTIMATORS:
        return raw, None, raw, raw
    if raw in ESTIMATOR_ALIASES:
        path = str(ESTIMATOR_ALIASES[raw])
        digest, _ = resolve(path, entry='estimate')
        return 'external', path, digest, raw
    digest, _ = resolve(raw, entry='estimate')
    display = '已安装预处理' if re.fullmatch('[0-9a-f]{64}', raw) else Path(raw).stem
    return 'external', raw, digest, display


class BaseEstimator:
    kind = 'base'
    name = 'base'
    digest = None

    def __init__(self, name=None):
        self.name = name or self.kind
        self.preprocess_s = 0.0
        self.query_s_total = 0.0
        self.queries = 0
        self.last_query_s = 0.0
        self.revision = -1
        self.summary = {}
        self.nodes = ()
        self.edges = ()
        self.error = ''
        self._robot_to_task = {}
        self._task_to_task = {}

    def prepare(self, world, anchors, obstacles, seed, *, map_path=None):
        self.revision = getattr(world, 'revision', 0)
        return 0.0, {}

    def query(self, world, robots, tasks):
        raise NotImplementedError

    def clear_round_cache(self):
        self._robot_to_task = {}
        self._task_to_task = {}

    def cached_robot_distance(self, robot_id, task_id):
        return self._robot_to_task.get(robot_id, {}).get(task_id, inf)

    def cached_task_distance(self, first_id, second_id):
        if first_id == second_id:
            return 0.0
        return self._task_to_task.get(first_id, {}).get(second_id, inf)

    def robot_distance(self, robot, task_or_xy):
        tid = getattr(task_or_xy, 'id', None)
        if tid is not None and robot.id in self._robot_to_task and tid in self._robot_to_task[robot.id]:
            return self._robot_to_task[robot.id][tid]
        xy = task_or_xy.pickup if hasattr(task_or_xy, 'pickup') else task_or_xy
        return self._fallback_robot_distance(robot.xy, xy)

    def task_distance(self, first, second):
        fid, sid = getattr(first, 'id', None), getattr(second, 'id', None)
        if fid is not None and sid is not None:
            if fid == sid:
                return 0.0
            if fid in self._task_to_task and sid in self._task_to_task[fid]:
                return self._task_to_task[fid][sid]
        a = first.pickup if hasattr(first, 'pickup') else first
        b = second.pickup if hasattr(second, 'pickup') else second
        return self._fallback_task_distance(a, b)

    def _fallback_robot_distance(self, first_xy, second_xy):
        return dist(first_xy, second_xy)

    def _fallback_task_distance(self, first_xy, second_xy):
        return dist(first_xy, second_xy)

    def status(self):
        mean_ms = round((self.query_s_total / self.queries) * 1000.0, 4) if self.queries else 0.0
        return dict(
            kind=self.kind,
            name=self.name,
            sha256=self.digest,
            preprocess_ms=round(self.preprocess_s * 1000.0, 4),
            queries=self.queries,
            mean_query_ms=mean_ms,
            revision=self.revision,
            summary=self.summary,
            error=self.error,
        )

    def close(self):
        pass


class EuclideanEstimator(BaseEstimator):
    """Zero-preprocessing neutral straight-line distance estimator (default)."""

    kind = 'euclidean'

    def __init__(self):
        super().__init__('euclidean')

    def prepare(self, world, anchors, obstacles, seed, *, map_path=None):
        self.revision = getattr(world, 'revision', 0)
        self.summary = {'mode': 'euclidean', 'preprocess': 'none'}
        return 0.0, self.summary

    def query(self, world, robots, tasks):
        started = perf_counter()
        r2t = {}
        for robot in robots:
            row = {}
            for task in tasks:
                row[task.id] = dist(robot.xy, task.pickup)
            r2t[robot.id] = row
        t2t = {t.id: {} for t in tasks}
        for i, a in enumerate(tasks):
            t2t[a.id][a.id] = 0.0
            for j in range(i + 1, len(tasks)):
                b = tasks[j]
                d = dist(a.pickup, b.pickup)
                t2t[a.id][b.id] = d
                t2t[b.id][a.id] = d
        elapsed = perf_counter() - started
        self._robot_to_task = r2t
        self._task_to_task = t2t
        self.last_query_s = elapsed
        self.query_s_total += elapsed
        self.queries += 1
        return elapsed


class GridEstimator(BaseEstimator):
    """Deterministic clearance-safe occupancy-grid shortest-path estimator."""

    kind = 'grid'

    def __init__(self):
        super().__init__('grid')
        self._nav = None
        self._obstacle_count = 0

    def prepare(self, world, anchors, obstacles, seed, *, map_path=None):
        started = perf_counter()
        if isinstance(world, GridNavigation) and (map_path or world.map_path):
            source = Path(map_path or world.map_path)
            if self._nav is None:
                with np.load(source, allow_pickle=False) as snap:
                    self._nav = GridNavigation(
                        snap['occupancy'], float(snap['resolution']), snap['origin'],
                        anchors, world.radius, map_path=source, frame=world.frame,
                    )
                self._obstacle_count = 0
            if len(world.obstacles) > self._obstacle_count:
                for poly in world.obstacles[self._obstacle_count:]:
                    self._nav.add_obstacle(poly)
                self._obstacle_count = len(world.obstacles)
            self.summary = {
                'stride': self._nav.stride,
                'coarse_nodes': len(self._nav._coarse_xy),
            }
        else:
            self._nav = world
            self.summary = {'mode': 'world_fallback'}
        elapsed = perf_counter() - started
        self.preprocess_s += elapsed
        self.revision = getattr(world, 'revision', 0)
        return elapsed, self.summary

    def _fallback_robot_distance(self, first_xy, second_xy):
        return self._nav.robot_distance(first_xy, second_xy) if self._nav else dist(first_xy, second_xy)

    def _fallback_task_distance(self, first_xy, second_xy):
        return self._nav.distance(first_xy, second_xy) if self._nav else dist(first_xy, second_xy)

    def query(self, world, robots, tasks):
        nav = self._nav or world
        started = perf_counter()
        r2t = {}
        for robot in robots:
            row = {}
            for task in tasks:
                row[task.id] = nav.robot_distance(robot.xy, task.pickup)
            r2t[robot.id] = row
        t2t = {t.id: {} for t in tasks}
        for i, a in enumerate(tasks):
            t2t[a.id][a.id] = 0.0
            for j in range(i + 1, len(tasks)):
                b = tasks[j]
                d = nav.distance(a.pickup, b.pickup)
                t2t[a.id][b.id] = d
                t2t[b.id][a.id] = d
        elapsed = perf_counter() - started
        self._robot_to_task = r2t
        self._task_to_task = t2t
        self.last_query_s = elapsed
        self.query_s_total += elapsed
        self.queries += 1
        return elapsed


def _parse_distance(value):
    if value is None:
        return inf
    if type(value) not in (int, float) or not isfinite(value) or value < 0:
        raise ValueError(f'Invalid estimator distance {value!r}')
    return float(value)


class ExternalEstimator(BaseEstimator):
    """Persistent isolated subprocess plugin implementing estimate(request)."""

    kind = 'external'

    def __init__(self, path, directory, timeout=5.0, *, name=None, prepare_timeout=60.0):
        super().__init__(name or Path(str(path)).stem)
        self._module = _EstimatorModule(path, directory, timeout)
        self.digest = self._module.digest
        self.prepare_timeout = prepare_timeout

    def prepare(self, world, anchors, obstacles, seed, *, map_path=None):
        started = perf_counter()
        meta = world.map_metadata(path_override=map_path) if hasattr(world, 'map_metadata') else None
        if not meta or not meta.get('path'):
            self.error = 'External estimator requires a backing occupancy.npz map file'
            self.close()
            raise ValueError(self.error)
        payload = {
            'api_version': API_VERSION,
            'action': 'prepare',
            'revision': getattr(world, 'revision', 0),
            'seed': int(seed),
            'map': meta,
            'anchors': [list(a) for a in anchors],
            'obstacles': [dict(xy=list(o['xy']), size=list(o['size']), name=o.get('name', ''))
                          for o in obstacles],
        }
        try:
            answer = self._module.request(payload, timeout=self.prepare_timeout, use_budget=False)
        except Exception as exc:
            self.error = str(exc)
            self.close()
            raise RuntimeError(f'Estimator prepare failed: {exc}') from exc
        if not isinstance(answer, dict) or answer.get('ok') is False:
            self.error = str(answer.get('error') if isinstance(answer, dict) and answer.get('error')
                             else 'Invalid estimator prepare response')
            self.close()
            raise ValueError(self.error)
        nodes = answer.get('nodes') or ()
        edges = answer.get('edges') or ()
        if not isinstance(nodes, (list, tuple)) or not isinstance(edges, (list, tuple)):
            self.error = 'Estimator prepare nodes and edges must be sequences'
            self.close()
            raise ValueError(self.error)
        elapsed = perf_counter() - started
        self.preprocess_s += elapsed
        self.revision = getattr(world, 'revision', 0)
        self.summary = answer.get('summary') if isinstance(answer.get('summary'), dict) else {}
        self.nodes = nodes
        self.edges = edges
        return elapsed, self.summary

    def query(self, world, robots, tasks):
        started = perf_counter()
        payload = {
            'api_version': API_VERSION,
            'action': 'query',
            'revision': getattr(world, 'revision', 0),
            'robots': {r.id: {'xy': list(r.xy), 'speed': float(r.speed)} for r in robots},
            'tasks': {t.id: {'xy': list(t.pickup)} for t in tasks},
        }
        try:
            answer = self._module.request(payload)
        except TimeoutError as exc:
            self.error = 'Estimator stopped. Query timed out'
            self.close()
            raise TimeoutError(self.error) from exc
        except Exception as exc:
            self.error = str(exc)
            self.close()
            raise RuntimeError(f'Estimator query failed: {exc}') from exc
        try:
            if not isinstance(answer, dict):
                raise ValueError('Estimator query must return an object')
            raw_r2t = answer.get('robot_to_task_m')
            raw_t2t = answer.get('task_to_task_m')
            if not isinstance(raw_r2t, dict) or not isinstance(raw_t2t, dict):
                raise ValueError('Estimator query must include robot_to_task_m and task_to_task_m')
            r2t = {}
            for robot in robots:
                src = raw_r2t.get(robot.id)
                if not isinstance(src, dict):
                    raise ValueError(f'Missing estimator robot distances for {robot.id}')
                r2t[robot.id] = {t.id: _parse_distance(src.get(t.id)) for t in tasks}
            t2t = {}
            for a in tasks:
                src = raw_t2t.get(a.id)
                if not isinstance(src, dict):
                    raise ValueError(f'Missing estimator task distances for {a.id}')
                t2t[a.id] = {b.id: (0.0 if a.id == b.id else _parse_distance(src.get(b.id))) for b in tasks}
        except (ValueError, KeyError, TypeError) as exc:
            self.error = str(exc)
            self.close()
            raise RuntimeError(f'Invalid estimator query response: {exc}') from exc
        elapsed = perf_counter() - started
        self._robot_to_task = r2t
        self._task_to_task = t2t
        self.last_query_s = elapsed
        self.query_s_total += elapsed
        self.queries += 1
        return elapsed

    def close(self):
        self._module.close()


class _EstimatorModule(LocalModule):
    entry = 'estimate'
    filename = 'estimator'


def make_estimator(spec, directory=None, timeout=5.0):
    kind, source, _, display = resolve_estimator_spec(spec)
    if kind == 'euclidean':
        return EuclideanEstimator()
    if kind == 'grid':
        return GridEstimator()
    if directory is None:
        raise ValueError('External estimator requires a run directory')
    return ExternalEstimator(source, directory, timeout, name=display)
