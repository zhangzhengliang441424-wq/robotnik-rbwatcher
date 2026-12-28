"""One mission, one lease. Pure state machine, clocked independently of ROS time."""
from dataclasses import dataclass
from math import dist

from .telemetry import ACTIVE, HOLD, IN_AIR, LAND, OFFBOARD, STANDBY, gps_distance


@dataclass(frozen=True)
class Output:
    target: tuple | None = None
    command: str | None = None
    capture: bool = False


class Flight:
    """Pilot override, link loss or invalid navigation permanently relinquishes control."""

    def __init__(self, plan, site, initial, now, *, reference=None):
        error = initial.readiness(plan)
        if error:
            raise ValueError(error)
        self.plan, self.site = plan, plan.sites[site]
        self.reference = (reference or initial.ned) if plan.profile in ('sitl', 'gazebo') else initial.home
        self.initial = initial
        self.hover = plan.to_ned(plan.home, plan.height, self.reference)
        self.view = plan.to_ned(self.site.xy, plan.height, self.reference)
        self.target = initial.ned
        self.phase = 'prime'
        self.entered = self.start = self.previous = now
        self.deadline = now + 2 * plan.estimate(self.site.xy) + 45.
        self.stable = None
        self.stopped = None
        self.observation = None
        self.reason = ''
        self.outcome = None
        self.last_boot = initial.boot_ms
        self.last_position = initial.ned
        self.airborne = initial.landed == IN_AIR
        self.land_seen = False

    def transition(self, phase, now):
        self.phase, self.entered, self.stable = phase, now, None

    def yield_control(self, reason, now):
        # Never switch back to Offboard after the pilot or a PX4 failsafe has taken control.
        self.reason = reason
        self.transition('handoff', now)
        return Output()

    def _at(self, state, target, now, dwell):
        if state.landed != IN_AIR or dist(state.ned, target) > .55 or state.speed > .35:
            self.stable = None
            return False
        if self.stable is None:
            self.stable = now
        return now - self.stable >= dwell

    def _move(self, goal, dt):
        gap = dist(goal, self.target)
        if gap:
            step = min(1., self.plan.speed * dt / gap)
            self.target = tuple(a + (b - a) * step for a, b in zip(self.target, goal))

    def _terminal(self, state, now):
        # Acknowledging LAND or losing telemetry is not a terminal result.
        # PX4 reports MAV_STATE_UNINIT after disarm when the next Offboard
        # preflight is not ready. The land detector and arming bit are independent.
        if state is None or not state.grounded or state.system not in (0, STANDBY):
            self.stopped = None
            return
        if self.stopped is None:
            self.stopped = now
        if now - self.stopped < 1.:
            return
        if (self.phase == 'landing' and not self.reason and self.observation and self.airborne and self.land_seen
                and dist(state.ned[:2], self.reference[:2]) <= 1.5
                and abs(state.ned[2] - self.reference[2]) <= 1.5 and state.estimation_ok):
            self.outcome = 'succeeded'
        else:
            self.reason = self.reason or 'no confirmed observation and landing at home'
            self.outcome = 'failed'
        self.transition('terminal', now)

    def tick(self, state, now, *, cancel='', rejected='', capture_result=None):
        dt = now - self.previous
        self.previous = now
        if self.outcome:
            return Output()
        if self.phase == 'handoff':
            self._terminal(state, now)
            return Output()
        if state is None or state.problem or dt > .4 or dt < 0:
            return self.yield_control((state and state.problem) or 'telemetry or control cycle lost', now)
        if rejected:
            return self.yield_control(rejected, now)
        if state.boot_ms < self.last_boot or dist(self.last_position, state.ned) > 1.5:
            return self.yield_control('PX4 time or position discontinuity', now)
        self.last_boot, self.last_position = state.boot_ms, state.ned
        if self.phase == 'landing':
            if state.armed and state.mode == LAND:
                self.land_seen = True
            if state.armed and (state.system != ACTIVE or not state.estimation_ok):
                self.reason = self.reason or 'health degraded during landing'
            if cancel:
                self.reason = self.reason or cancel
            if state.mode not in (OFFBOARD, LAND) and state.armed:
                return self.yield_control('pilot or PX4 changed mode during landing', now)
            if now - self.entered > 3 and state.mode != LAND and state.armed:
                return self.yield_control('LAND mode not confirmed', now)
            self._terminal(state, now)
            if not self.outcome and now >= self.deadline:
                return self.yield_control(self.reason or 'landing deadline exceeded', now)
            return Output()
        if now >= self.deadline:
            return self.yield_control('flight deadline exceeded', now)
        if not state.estimation_ok or state.system not in (STANDBY, ACTIVE):
            return self.yield_control('PX4 or estimator unhealthy', now)
        if self.plan.profile == 'field' and (gps_distance(state.gps_home, self.plan.home_gps) > 1.5
                                              or dist(state.home, self.reference) > .75):
            return self.yield_control('PX4 home changed', now)
        xyz = self.plan.from_ned(state.ned, self.reference)
        if not self.plan.within_corridor(xyz, self.site):
            return self.yield_control('outside cleared flight corridor', now)
        if not 0 <= state.battery <= 100:
            return self.yield_control('no valid battery reading', now)
        if state.battery <= 30:
            cancel = 'battery reserve'
        elapsed = now - self.entered
        if self.phase == 'prime':
            if cancel or state.readiness(self.plan):
                return self.yield_control(cancel or 'handoff conditions changed', now)
            if elapsed >= 1.6:
                self.transition('switch', now)
                return Output(self.target, 'offboard')
            return Output(self.target)
        if self.phase == 'switch':
            if cancel or elapsed > 4. or state.mode not in (HOLD, OFFBOARD):
                return self.yield_control(cancel or 'Offboard not confirmed', now)
            if state.mode != OFFBOARD:
                return Output(self.target)
            if self.plan.profile in ('sitl', 'gazebo'):
                if state.armed or not state.grounded or state.battery < self.plan.min_battery:
                    return self.yield_control('unexpected pre-arm state', now)
                self.transition('arming', now)
                return Output(self.target, 'arm')
            self.transition('outbound', now)
            self.target = self.hover
        if state.mode != OFFBOARD:
            return self.yield_control('pilot or PX4 changed mode', now)
        if self.phase == 'arming':
            if cancel or elapsed > 5.:
                return self.yield_control(cancel or 'arming not confirmed', now)
            if not state.armed:
                return Output(self.target)
            self.transition('climb', now)
            self.target = self.hover
        if not state.armed:
            return self.yield_control('unexpected disarm', now)
        if state.landed == IN_AIR:
            self.airborne = True
        if self.phase != 'climb' and (not self.airborne or state.landed != IN_AIR):
            return self.yield_control('in-air state lost', now)
        if self.phase != 'climb' and abs(xyz[2] - self.plan.height) > 1.3:
            return self.yield_control('altitude outside transit band', now)
        if cancel and not self.reason:
            self.reason = cancel
            if self.phase == 'climb':
                return self._land(now)
            self.transition('return', now)
        if self.phase == 'climb':
            if self._at(state, self.hover, now, .7):
                self.transition('outbound', now)
        elif self.phase == 'outbound':
            self._move(self.view, dt)
            if self._at(state, self.view, now, self.plan.dwell):
                self.transition('capture', now)
                return Output(self.target, capture=True)
        elif self.phase == 'capture':
            if dist(state.ned, self.view) > .65 or state.speed > .5:
                self.reason = 'moved during observation'
            elif capture_result is False or elapsed > 6.:
                self.reason = 'camera failure or timeout'
            elif capture_result is True:
                self.observation = dict(xyz=xyz, ned=state.ned, speed_m_s=state.speed,
                                        battery_pct=state.battery, boot_ms=state.boot_ms,
                                        error_m=dist(state.ned, self.view), elapsed_s=now - self.start)
            if self.reason or self.observation:
                self.transition('return', now)
        elif self.phase == 'return':
            self._move(self.hover, dt)
            if self._at(state, self.hover, now, 1.):
                return self._land(now)
        return Output(self.target)

    def _land(self, now):
        self.transition('landing', now)
        return Output(command='land')
