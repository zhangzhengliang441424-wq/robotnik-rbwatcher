"""Mutual exclusion for a real aircraft and the vehicles under the same scheduler."""
from math import dist

from .plan import AIRCRAFT, MARGIN


class JointInterlock:
    """A piloted aircraft may already be flying before it has a scheduler lease."""

    def __init__(self, ground, home):
        self.ground = ground
        self.home = home
        self.hold = 'waiting for confirmed disarm and landing'
        self.waiting_for_resume = False

    def observe(self, fleet, info, ready, positions):
        # Compute the air gate before filtering the vehicles out of the dispatch set.
        if (self.ground - ready or self.ground & fleet.active.keys()
                or not all(fleet.online[name] for name in self.ground)
                or any(dist(xy, self.home) <= MARGIN + 1 for xy in positions.values())):
            ready.discard(AIRCRAFT)

        self.filter_motion(fleet, info, ready)

    def filter_motion(self, fleet, info, ready):
        # Only remove permissions. Restoring them requires a new full observation.
        if not info.get('ready'):
            ready.discard(AIRCRAFT)
        if AIRCRAFT in fleet.active:
            reason = 'aircraft task active'
        elif info.get('ready') or info.get('armed'):
            reason = 'aircraft armed or awaiting handoff'
        elif info.get('grounded') is not True or info.get('phase') not in ('idle', 'locked'):
            reason = 'waiting for confirmed disarm and landing'
        else:
            reason = ''
        if reason != self.hold:
            fleet.events.append(dict(event='ground_hold', reason=reason, blocked=bool(reason)))
        self.hold = reason
        if self.hold:
            ready.difference_update(self.ground)

    def before_dispatch(self, fleet, ready, replanning):
        # Recheck after the timeline, task program and terminal acknowledgements.
        if not all(fleet.online[name] for name in self.ground):
            ready.discard(AIRCRAFT)
        if not self.hold:
            return
        ready.difference_update(self.ground)
        moving = self.ground & fleet.active.keys()
        if not moving:
            return
        ready.discard(AIRCRAFT)
        if not self.waiting_for_resume:
            fleet.events.append(dict(event='field_stop', reason=self.hold, robots=sorted(moving)))
        fleet.paused = self.waiting_for_resume = True
        for name in moving:
            # Retain each lease until its adapter acknowledges a terminal result.
            replanning.setdefault(name, 'interrupted')

    def resume(self, fleet, ready):
        if self.waiting_for_resume:
            if self.ground & fleet.active.keys() or (self.hold and AIRCRAFT not in ready):
                raise ValueError('Confirm ground stops and fresh aircraft state before resuming')
            self.waiting_for_resume = False

    def status(self):
        return dict(ground_hold=self.hold, requires_resume=self.waiting_for_resume)
