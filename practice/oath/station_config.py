"""Validated station inputs shared by the ROS adapter, the replay and the companion."""
import csv
from dataclasses import dataclass

import numpy as np
import yaml
from air.plan import AERIAL, AIRCRAFT, identifier, number, pair
from core import Robot, Task
from estimators import BUILTIN_ESTIMATORS, DEFAULT_ESTIMATOR, make_estimator
from grid_world import GridNavigation
from inspection import InspectionFleet
from prepare_station import PACKAGE, ROOT, verify_sources
from routing import SortieRouting
from station_roadmap import StationRoadmap

CONFIG = ROOT / 'practice/fleet_ws/src/station_fleet/config/station.yaml'
GROUND = {'normal': 1, 'special': 2}
SENSORS = {1: 'rgb', 2: 'lidar'}


@dataclass(frozen=True, kw_only=True)
class Visit(Task):
    equipment: str | None = None
    review_of: str | None = None


@dataclass(frozen=True, kw_only=True)
class AerialVisit(Visit):
    site: str
    height_m: float


def load_sites(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        rows = list(csv.DictReader(stream))
    tasks = []
    for row in rows:
        if row['type'] not in GROUND:
            raise ValueError(f"Unknown ground task type {row['type']}")
        tasks.append(Visit(identifier(row['task']), GROUND[row['type']],
                           pair([float(row['x']), float(row['y'])]),
                           equipment=identifier(row['equipment']) if row.get('equipment') else None))
    if not tasks or len({t.id for t in tasks}) != len(tasks):
        raise ValueError('Expected non-empty CSV with unique ground task IDs')
    return tasks


def load_robots(path, air):
    config = yaml.safe_load(path.read_text())['robots']
    robots = []
    for name, spec in config.items():
        skills = spec.get('capabilities', spec.get('oath_skills'))
        if not isinstance(skills, list) or not skills or not set(skills) <= GROUND.keys() or name == AIRCRAFT:
            raise ValueError('Invalid ground capability or reserved vehicle name')
        mask = tuple(int(key in skills) for key in GROUND) + ((0,) if air else ())
        robots.append(Robot(identifier(name), pair(spec['initial_xy']), mask,
                            speed=number(spec['speed'], .01, 5., 'ground speed')))
    return robots


def make_fleet(args, plan=None, *, estimator=None):
    scenario = getattr(args, 'scenario', None)
    use_upstream = bool(scenario and scenario.roadmap == 'upstream')
    if use_upstream:
        verify_sources(args.upstream)
    graph, robots, tasks, routing = None, [], [], {}
    if args.sites:
        robots = load_robots(args.station, plan is not None)
        tasks = load_sites(args.sites)
        with np.load(args.map, allow_pickle=False) as snap:
            if 'frame' in snap and str(snap['frame']) != 'robot_map':
                raise ValueError('Expected the aligned robot_map occupancy grid')
            if use_upstream:
                graph = StationRoadmap(args.upstream / PACKAGE, snap['occupancy'], float(snap['resolution']),
                                       snap['origin'], [t.pickup for t in tasks], .40, 2400,
                                       seed=args.seed)
            else:
                graph = GridNavigation(snap['occupancy'], float(snap['resolution']),
                                       snap['origin'], [t.pickup for t in tasks], .40,
                                       map_path=args.map, frame='robot_map')
    if plan:
        routing[AERIAL] = SortieRouting(plan)
        names = scenario.aircraft if scenario else (AIRCRAFT,)
        robots.extend(Robot(name, plan.home, (0, 0, 1), capacity=1, speed=plan.speed)
                      for name in names)
    if estimator is False:
        estimator = None
    elif estimator is None and not use_upstream and graph is not None:
        spec = getattr(args, 'estimator', None) or DEFAULT_ESTIMATOR
        if spec in BUILTIN_ESTIMATORS:
            estimator = make_estimator(spec)
            estimator.prepare(graph, [t.pickup for t in tasks], [], getattr(args, 'seed', 42), map_path=args.map)
    fleet = InspectionFleet(graph, robots, tasks, None, args.max_batch, args.mode,
                            routing=routing, estimator=estimator)
    if scenario:
        for label, site in scenario.alternatives:
            ground = fleet.tasks.get(label)
            view = parse_visit(dict(id=label, type='aerial', site=site), fleet, plan)
            if (not ground or ground.kind != GROUND['normal'] or not ground.equipment
                    or ground.equipment != view.equipment):
                raise ValueError(f'{label} requires an RGB task and a view of the same equipment')
            fleet.alternatives[label] = view
            if fleet.status[label] == 'impossible':
                fleet.status[label] = 'pending'
                fleet.events.append(dict(event='alternative_available', task=label, site=site))
    return fleet


def parse_visit(data, fleet, plan=None, permit=None):
    """Resolve an air request from a named site only. Ignore no extra motion fields."""
    label, kind = identifier(data['id']), data['type']
    parent = data.get('review_of')
    if parent is not None:
        if fleet.status.get(identifier(parent)) != 'completed':
            raise ValueError('Only a completed inspection can be reviewed')
        equipment = fleet.tasks[parent].equipment
    else:
        equipment = None
    common = {'id', 'type', 'priority', 'review_of'}
    priority = data.get('priority', 'normal')
    if kind == 'aerial':
        if not plan or set(data) - common - {'site'}:
            raise ValueError('Aerial visits require an enabled flight plan and a named site only')
        site = plan.sites.get(identifier(data['site']))
        if not site or (plan.profile == 'field' and site.name != permit):
            raise ValueError('Unapproved flight site')
        if equipment and equipment != site.equipment:
            raise ValueError('Review and source equipment differ')
        return AerialVisit(label, AERIAL, site.xy, priority=priority, equipment=site.equipment,
                           site=site.name, review_of=parent, height_m=plan.height)
    if not fleet.graph or kind not in GROUND or set(data) - common - {'xy'}:
        raise ValueError('Expected an enabled ground visit with xy')
    xy = pair(data['xy'])
    if not fleet.graph.point_allowed(xy):
        raise ValueError('Task point fails map clearance')
    return Visit(label, GROUND[kind], xy, priority=priority, review_of=parent, equipment=equipment)
