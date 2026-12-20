"""PX4 observability and flight gates. All freshness decisions use a local steady clock."""
from dataclasses import dataclass
from math import cos, dist, hypot, isfinite, radians

# PX4_CUSTOM_MAIN_MODE_AUTO / PX4_CUSTOM_SUB_MODE_AUTO_LOITER and AUTO_LAND
HOLD = (4, 3)
LAND = (4, 6)
OFFBOARD = (6, 0)
ON_GROUND, IN_AIR = 1, 2
STANDBY, ACTIVE = 3, 4


@dataclass(frozen=True)
class State:
    mode: tuple
    armed: bool
    system: int
    landed: int
    ned: tuple
    velocity: tuple
    home: tuple
    gps_home: tuple
    gps_position: tuple
    battery: int
    estimation_ok: bool
    prearm_ok: bool
    boot_ms: int
    problem: str = ''

    @property
    def speed(self):
        return hypot(*self.velocity)

    @property
    def grounded(self):
        return not self.problem and self.landed == ON_GROUND and not self.armed

    def readiness(self, plan):
        if self.problem:
            return self.problem
        if not self.estimation_ok or self.speed > .35:
            return 'waiting for stable position'
        if not plan.min_battery <= self.battery <= 100:
            return 'battery not ready'
        if self.mode != HOLD:
            return 'PX4 Hold required'
        if plan.profile in ('sitl', 'gazebo'):
            if self.boot_ms < 10000 or not self.grounded or self.system != STANDBY or not self.prearm_ok:
                return 'waiting for PX4 preflight'
        else:
            if self.system != ACTIVE or not self.armed or self.landed != IN_AIR:
                return 'pilot must take off and hover in Hold'
            if (gps_distance(self.gps_home, plan.home_gps) > 1.5
                    or gps_distance(self.gps_position, plan.home_gps) > 1.5
                    or dist(self.ned, plan.to_ned(plan.home, plan.height, self.home)) > .65):
                return 'surveyed home or handoff hover mismatch'
        return ''


def gps_distance(first, second):
    """Local tangent-plane consistency check over the small inspection cylinder."""
    return hypot(radians(first[0] - second[0]),
                 radians(first[1] - second[1]) * cos(radians(second[0]))) * 6371000


class Telemetry:
    # The onboard MAVLink stream provides these messages at different rates.
    AGES = {'HEARTBEAT': 2.2, 'LOCAL_POSITION_NED': .45, 'SYS_STATUS': 2.,
            'EXTENDED_SYS_STATE': 1.5, 'GPS_RAW_INT': 1.5, 'ESTIMATOR_STATUS': 2.2,
            'HOME_POSITION': 5., 'GLOBAL_POSITION_INT': 1.}

    def __init__(self, system):
        self.system = system
        self.times = {}
        self.messages = {}

    def accept(self, msg, now):
        if msg.get_srcSystem() != self.system or msg.get_srcComponent() != 1:
            return
        kind = msg.get_type()
        if kind not in self.AGES:
            return
        if kind == 'LOCAL_POSITION_NED' and kind in self.messages:
            previous = self.messages[kind].time_boot_ms
            if msg.time_boot_ms <= previous:
                if previous - msg.time_boot_ms > 1000:
                    self.times.clear()
                    self.messages.clear()
                return
        self.messages[kind] = msg
        self.times[kind] = now

    def snapshot(self, now):
        stale = [kind for kind, age in self.AGES.items()
                 if kind not in self.times or now - self.times[kind] > age]
        if self.AGES.keys() - self.messages.keys():
            return None
        m = self.messages
        hb, local, home = m['HEARTBEAT'], m['LOCAL_POSITION_NED'], m['HOME_POSITION']
        sys, gps, est = m['SYS_STATUS'], m['GPS_RAW_INT'], m['ESTIMATOR_STATUS']
        pos = m['GLOBAL_POSITION_INT']
        ned = (local.x, local.y, local.z)
        speed = (local.vx, local.vy, local.vz)
        reference = (home.x, home.y, home.z)
        error = 'stale ' + ','.join(stale) if stale else ''
        if hb.autopilot != 12 or hb.type not in (2, 13, 14, 15, 29, 35):
            error = 'expected PX4 multicopter'
        if (not all(isfinite(v) for v in (*ned, *speed, *reference))
                or not (-900000000 <= pos.lat <= 900000000 and -1800000000 <= pos.lon <= 1800000000)
                or not (-900000000 <= home.latitude <= 900000000 and -1800000000 <= home.longitude <= 1800000000)):
            error = 'invalid position data'
        # Attitude, horizontal and vertical velocity, absolute horizontal and vertical position.
        flags = 1 | 2 | 4 | 16 | 32
        healthy = (gps.fix_type >= 3 and (est.flags & flags) == flags
                   and not est.flags & (1024 | 2048)
                   and 0 < est.pos_horiz_accuracy <= 1.0 and 0 < est.pos_vert_accuracy <= 1.5)
        return State(((hb.custom_mode >> 16) & 255, hb.custom_mode >> 24),
                     bool(hb.base_mode & 128), hb.system_status, m['EXTENDED_SYS_STATE'].landed_state,
                     ned, speed, reference, (home.latitude / 1e7, home.longitude / 1e7),
                     (pos.lat / 1e7, pos.lon / 1e7), sys.battery_remaining,
                     healthy, bool(sys.onboard_control_sensors_health & (1 << 28)),
                     local.time_boot_ms, error)
