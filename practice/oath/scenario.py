"""A versioned scenario describes a scene and a task timeline, never an allocator."""
from dataclasses import dataclass
from pathlib import Path

import yaml
from air.plan import AIRCRAFT, identifier, number
from prepare_station import ROOT
from shared_goal import SharedGoal
from station_config import parse_visit

EXPERIMENTS = ROOT / 'practice/experiments'
SCHEMA = {'version', 'name', 'scene', 'tasks', 'events', 'max_batch', 'tick_s', 'horizon_s'}


class StrictLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        data = super().construct_mapping(node, deep=deep)
        if len(data) != len(node.value):
            raise ValueError('Repeated YAML key')
        return data


def document(path, required, optional=()):
    try:
        data = yaml.load(path.read_text(), Loader=StrictLoader)
    except yaml.YAMLError as exc:
        raise ValueError(f'Invalid YAML in {path}: {exc}') from exc
    if not isinstance(data, dict) or not required <= set(data) <= required.union(optional):
        raise ValueError(f'{path} must include {sorted(required)}, optional {sorted(optional)}')
    return data


@dataclass(frozen=True)
class Scenario:
    file: Path
    name: str
    scene: Path
    grid: Path
    station: Path
    sites: Path
    flight: Path | None
    gazebo: Path | None
    events: tuple
    batch: int
    tick: float
    horizon: float
    shared_goal: SharedGoal | None = None
    aircraft: tuple = ()
    roadmap: str = 'upstream'
    alternatives: tuple = ()

    @classmethod
    def load(cls, name):
        source = Path(name)
        if not source.is_file():
            source = EXPERIMENTS / (identifier(str(name)) + '.yaml')
        source = source.resolve()
        data = document(source, SCHEMA, {'shared_goal', 'alternatives'})
        shared = SharedGoal.load(data['shared_goal']) if 'shared_goal' in data else None
        scene = (source.parent / data['scene']).resolve()
        cfg = document(scene, {'map', 'fleet', 'air', 'frame'}, ('air_gazebo', 'aircraft', 'roadmap'))
        aircraft = cfg.get('aircraft', [AIRCRAFT] if cfg['air'] else [])
        if (not isinstance(aircraft, list) or bool(aircraft) != bool(cfg['air'])
                or len({identifier(k) for k in aircraft}) != len(aircraft)):
            raise ValueError('Expected distinct aircraft IDs and a matching air plan')
        roadmap = cfg.get('roadmap', 'upstream')
        if roadmap not in ('upstream', 'native'):
            raise ValueError('Expected roadmap: native or upstream')
        alternatives = data.get('alternatives', {})
        if not isinstance(alternatives, dict) or (alternatives and (not aircraft or shared)):
            raise ValueError('Alternatives need a flight plan and cannot be combined with shared_goal')
        alternatives = tuple((identifier(k), identifier(v)) for k, v in alternatives.items())
        if type(data['version']) is not int or data['version'] != 1 or cfg['frame'] != 'robot_map':
            raise ValueError('Only version 1 scenarios in robot_map are supported')
        batch = data['max_batch']
        if type(batch) is not int or not 1 <= batch <= 50:
            raise ValueError('max_batch must be an integer in 1..50')
        tick = number(data['tick_s'], .05, 5., 'tick_s')
        horizon = number(data['horizon_s'], tick, 86400., 'horizon_s')
        if not isinstance(data['events'], list):
            raise ValueError('events must be a list')
        previous = 0.
        for event in data['events']:
            if (not isinstance(event, dict) or set(event) != {'at', 'operation', 'data'}
                    or event['operation'] not in ('add_task', 'offline', 'online', 'set_priority')
                    or not isinstance(event['data'], dict)):
                raise ValueError('Expected an ordered timeline of task or availability changes')
            previous = number(event['at'], previous, horizon, 'event time')
        return cls(source, identifier(data['name']), scene, (scene.parent / cfg['map']).resolve(),
                   (scene.parent / cfg['fleet']).resolve(), (source.parent / data['tasks']).resolve(),
                   (scene.parent / cfg['air']).resolve() if cfg['air'] is not None else None,
                   (scene.parent / cfg['air_gazebo']).resolve() if cfg.get('air_gazebo') else None,
                   tuple(data['events']), batch, tick, horizon, shared,
                   tuple(aircraft), roadmap, alternatives)

    def check_backend(self, backend):
        if backend != 'model' and self.aircraft and self.aircraft != (AIRCRAFT,):
            raise ValueError('Multiple or renamed aircraft require the model backend')
        if backend == 'gazebo':
            from station_config import CONFIG
            if self.station.read_bytes() != CONFIG.read_bytes():
                raise ValueError('Gazebo requires the installed two-vehicle station configuration')

    def selected(self, target):
        if self.shared_goal:
            return self.shared_goal.select(target if target is not None else self.shared_goal.default)
        if target is not None:
            raise ValueError('此场景没有 shared_goal。可先试试 paired')
        return None

    def configure(self, args):
        args.scenario = self
        args.target = self.selected(getattr(args, 'target', None))
        args.map, args.station, args.sites = self.grid, self.station, self.sites
        if getattr(args, 'max_batch', None) is None:
            args.max_batch = self.batch
        args.air_plan = self.gazebo if getattr(args, 'gazebo_engine', None) else self.flight

    def check(self, fleet, plan):
        labels = set(fleet.tasks)
        reserved = set()
        if self.shared_goal:
            self.shared_goal.check(fleet, plan)
            reserved = {self.shared_goal.air_id(k) for k in self.shared_goal.views}
        for event in self.events:
            data = event['data']
            if event['operation'] == 'add_task':
                if 'review_of' in data:
                    raise ValueError('Use decide(snapshot) for evidence-dependent reviews')
                task = parse_visit(data, fleet, plan)
                if task.id in labels or task.id in reserved or task.priority not in ('low', 'normal', 'high'):
                    raise ValueError(f'Invalid or repeated scheduled visit {task.id}')
                labels.add(task.id)
            elif event['operation'] == 'set_priority':
                if (set(data) != {'id', 'priority'} or data['id'] not in labels
                        or data['priority'] not in ('low', 'normal', 'high')):
                    raise ValueError('Invalid scheduled priority')
            elif set(data) != {'robot'} or data['robot'] not in fleet.robots:
                raise ValueError('Unknown scheduled vehicle')


class Timeline:
    def __init__(self, scenario):
        self.events = scenario.events if scenario else ()
        self.index = 0

    @property
    def done(self):
        return self.index >= len(self.events)

    def advance(self, experiment):
        clock = experiment.record
        if clock.started_sim is None or experiment.fleet.paused:
            return
        elapsed = clock.last_sim - clock.started_sim
        while not self.done and self.events[self.index]['at'] <= elapsed + 1e-8:
            event = self.events[self.index]
            op, data = event['operation'], event['data']
            if op == 'set_priority' and experiment.fleet.status[data['id']] not in ('pending', 'blocked'):
                result = 'skipped_non_pending'
            else:
                experiment.apply_change(op, data)
                result = 'applied'
            experiment.fleet.events.append(dict(event='scheduled', **event, result=result))
            self.index += 1
