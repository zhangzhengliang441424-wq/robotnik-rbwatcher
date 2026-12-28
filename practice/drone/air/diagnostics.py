"""Passive arrival timing for the companion bench check. No raw frames or locations."""
from .telemetry import Telemetry


class StreamWindow:
    """Observe the latest accepted timestamp per poll. A poll can contain multiple frames."""
    def __init__(self, start):
        self.start = start
        self.updates = dict.fromkeys(Telemetry.AGES, 0)
        self.previous = {}
        self.gaps = dict.fromkeys(Telemetry.AGES, 0.)
        self.first = {}

    def sample(self, times):
        for key, stamp in times.items():
            if key not in self.updates or stamp <= self.previous.get(key, -1.):
                continue
            self.first.setdefault(key, stamp)
            self.gaps[key] = max(self.gaps[key], stamp - self.previous.get(key, self.start))
            self.previous[key] = stamp
            self.updates[key] += 1

    def summary(self, now, times, state, plan=None):
        streams = {}
        for key, limit in Telemetry.AGES.items():
            silence = max(self.gaps[key], now - self.previous.get(key, self.start))
            age = now - times[key] if key in times else None
            streams[key] = dict(updates_seen=self.updates[key], limit_s=limit,
                                first_s=round(self.first[key] - self.start, 4) if key in self.first else None,
                                max_silence_s=round(silence, 4), exceeded_limit=silence > limit,
                                final_age_s=round(age, 4) if age is not None else None,
                                fresh_at_end=age is not None and 0. <= age <= limit)
        return dict(version=1, check='passive_serial', observed_s=round(now - self.start, 4),
                    streams=streams, missing=[k for k, v in streams.items() if not v['updates_seen']],
                    complete_at_end=bool(state and not state.problem),
                    telemetry_problem=state.problem if state else 'incomplete telemetry',
                    plan_sha256=plan.digest if plan else None,
                    handoff_blocker=(state.readiness(plan) or None) if plan and state else None)
