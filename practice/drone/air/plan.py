"""Named, surveyed, out-and-back observation legs in robot_map (metres)."""
import json
import re
from dataclasses import dataclass
from hashlib import sha256
from math import cos, dist, isfinite, radians, sin
from pathlib import Path

AIRCRAFT = 'uav_1'
AERIAL = 3
MARGIN = 2.0  # metres, including tracking error. Field corridors need a separate site survey.


def number(value, low, high, name):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not isfinite(value) or not low <= value <= high):
        raise ValueError(f'{name} must be a finite number in [{low}, {high}]')
    return float(value)


def pair(value, name='xy'):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError(f'{name} must contain exactly two numbers')
    return tuple(number(v, -1e5, 1e5, name) for v in value)


def identifier(label):
    if not isinstance(label, str) or not re.fullmatch(r'[a-zA-Z0-9_-]{1,50}', label):
        raise ValueError('Expected an alphanumeric identifier with at most 50 characters')
    return label


def segment_distance(point, a, b):
    """Euclidean distance to the entire segment, including both endpoints."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    d2 = dx * dx + dy * dy
    if not d2:
        return dist(point, a)
    t = ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / d2
    t = max(0., min(t, 1.))
    return dist(point, (a[0] + t * dx, a[1] + t * dy))


@dataclass(frozen=True)
class View:
    name: str
    xy: tuple
    equipment: str


@dataclass(frozen=True)
class FlightPlan:
    profile: str
    home: tuple
    yaw_deg: float
    height: float
    radius: float
    ceiling: float
    speed: float
    dwell: float
    min_battery: float
    keepouts: tuple
    sites: dict
    home_gps: tuple | None
    digest: str

    @classmethod
    def load(cls, path, expected):
        content = Path(path).read_bytes()
        raw = json.loads(content, object_pairs_hook=_unique)
        fields = {'profile', 'frame', 'home_xy', 'map_yaw_deg', 'height_m', 'radius_m',
                  'ceiling_m', 'speed_m_s', 'dwell_s', 'min_battery_pct', 'keepouts', 'sites'}
        if expected == 'field':
            fields.add('home_wgs84')
        if not isinstance(raw, dict) or set(raw) != fields:
            raise ValueError(f'Plan must contain exactly {sorted(fields)}')
        if expected not in ('sitl', 'gazebo', 'field') or raw['profile'] != expected or raw['frame'] != 'robot_map':
            raise ValueError('Wrong flight profile or frame')
        gps = None
        if expected == 'field':
            lat, lon = pair(raw['home_wgs84'], 'home_wgs84')
            gps = (number(lat, -85, 85, 'latitude'), number(lon, -180, 180, 'longitude'))
        home = pair(raw['home_xy'])
        radius = number(raw['radius_m'], 4, 50, 'radius_m')
        ceiling = number(raw['ceiling_m'], 5, 25, 'ceiling_m')
        height = number(raw['height_m'], 3, ceiling - MARGIN, 'height_m')
        if expected == 'gazebo' and (home != (-3., 1.) or raw['map_yaw_deg'] != 0 or height < 11.):
            raise ValueError('Use the workshop pad, ENU alignment and at least 11 m transit height')
        if not isinstance(raw['keepouts'], list) or not isinstance(raw['sites'], list):
            raise ValueError('Keepouts and sites must be lists')
        keepouts = []
        for area in raw['keepouts']:
            if not isinstance(area, dict) or set(area) != {'xy', 'radius_m'}:
                raise ValueError('Invalid exclusion zone')
            keepouts.append((pair(area['xy']), number(area['radius_m'], .1, 1e4, 'radius_m')))
        sites = {}
        for item in raw['sites']:
            if not isinstance(item, dict) or set(item) != {'id', 'xy', 'equipment'}:
                raise ValueError('Invalid view definition')
            site = View(identifier(item['id']), pair(item['xy']), identifier(item['equipment']))
            if site.name in sites or not 1. <= dist(site.xy, home) <= radius - MARGIN:
                raise ValueError(f'Invalid distance or repeated site: {site.name}')
            if any(segment_distance(center, home, site.xy) <= r + MARGIN for center, r in keepouts):
                raise ValueError(f'Flight segment intersects a keepout: {site.name}')
            sites[site.name] = site
        if not sites:
            raise ValueError('At least one surveyed site is required')
        return cls(expected, home, number(raw['map_yaw_deg'], -180, 180, 'map_yaw_deg'),
                   height, radius, ceiling, number(raw['speed_m_s'], .3, 2., 'speed_m_s'),
                   number(raw['dwell_s'], 1., 10., 'dwell_s'),
                   number(raw['min_battery_pct'], 40, 100, 'min_battery_pct'),
                   tuple(keepouts), sites, gps, sha256(content).hexdigest())

    def to_ned(self, xy, z, reference):
        """robot_map +X is yaw_deg counterclockwise from east. PX4 Z is down."""
        a = radians(self.yaw_deg)
        x, y = xy[0] - self.home[0], xy[1] - self.home[1]
        return (reference[0] + x * sin(a) + y * cos(a),
                reference[1] + x * cos(a) - y * sin(a), reference[2] - z)

    def from_ned(self, ned, reference):
        a = radians(self.yaw_deg)
        north, east = ned[0] - reference[0], ned[1] - reference[1]
        return (self.home[0] + east * cos(a) + north * sin(a),
                self.home[1] - east * sin(a) + north * cos(a), reference[2] - ned[2])

    def within_corridor(self, xyz, site):
        xy = xyz[:2]
        return (all(isfinite(v) for v in xyz) and -1. <= xyz[2] <= self.ceiling
                and dist(xy, self.home) <= self.radius
                and segment_distance(xy, self.home, site.xy) <= MARGIN
                and all(dist(xy, pt) > r for pt, r in self.keepouts))

    def estimate(self, xy):
        # Nominal time, excluding stabilization, preflight and PX4 mode transitions.
        return 2 * dist(self.home, xy) / self.speed + 2 * self.height + self.dwell


def _unique(items):
    result = dict(items)
    if len(result) != len(items):
        raise ValueError('Duplicate JSON key')
    return result
