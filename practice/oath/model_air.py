"""Virtual-time, constant-speed sortie model for comparing allocation policies."""
import json
from math import dist
from pathlib import Path

from air.plan import AIRCRAFT


def check_model(path, token, task, plan, robot=AIRCRAFT):
    report = json.loads(path.read_text())
    if (report.get('robot', AIRCRAFT) != robot or report['profile'] != 'model' or report['simulated'] is not True or report['token'] != token
            or report['task'] != task.id or report['site'] != task.site or report['landed'] is not True
            or report['review_of'] != task.review_of or report['plan_sha256'] != plan.digest
            or report['goal_xyz'] != [*task.pickup, plan.height]
            or abs(report['duration_s'] - plan.estimate(task.pickup)) > 1e-6):
        raise ValueError('Invalid simulated aerial receipt')
    return report


class ModelAircraft:
    """Use exactly the same one-sortie cost as the bidding model. Never opens a link."""
    def __init__(self, plan, connection, output):
        if plan.profile != 'sitl' or connection is not None:
            raise ValueError('The virtual model accepts simulation data only')
        self.plan, self.output = plan, output
        self.job = self.result = None
        self.seen = set()
        self.phase, self.xy, self.z = 'idle', plan.home, 0.
        self.elapsed = 0.

    def dispatch(self, command):
        if not command or command['token'] in self.seen:
            return
        if command['operation'] == 'cancel':
            self.finish(command, 'failed')
        elif not self.job:
            self.job, self.elapsed, self.result = command, 0., None
            self.phase = 'climb'

    def finish(self, command, outcome, evidence=''):
        self.seen.add(command['token'])
        self.result = dict(token=command['token'], robot=command['robot'], outcome=outcome,
                           evidence=evidence, reason='' if evidence else 'model cancellation')
        self.job, self.phase, self.xy, self.z = None, 'idle', self.plan.home, 0.

    def advance(self, dt):
        if not self.job:
            return
        self.elapsed += dt
        plan, job = self.plan, self.job
        goal, h = plan.sites[job['site']].xy, plan.height
        leg = dist(goal, plan.home) / plan.speed
        duration, t = plan.estimate(goal), self.elapsed
        if t >= duration:
            path = Path('replay', job['token'] + '.json')
            report = dict(profile='model', simulated=True, robot=job['robot'], task=job['task'], site=job['site'],
                          token=job['token'], review_of=job.get('review_of'), plan_sha256=plan.digest,
                          duration_s=duration, goal_xyz=[*goal, h], landed=True)
            (self.output / path).write_text(json.dumps(report) + '\n')
            self.finish(job, 'succeeded', str(path))
            return
        if t < h:
            self.phase = 'climb'
        elif t < h + leg:
            self.phase = 'outbound'
        elif t < h + leg + plan.dwell:
            self.phase = 'capture'
        elif t < duration - h:
            self.phase = 'return'
        else:
            self.phase = 'landing'
        s = min(t, duration - t)
        self.z = min(s, h)
        fraction = min(1., max(0., (s - h) / leg))
        self.xy = tuple(a + (b - a) * fraction for a, b in zip(plan.home, goal))

    def observe(self):
        return dict(profile='model', phase=self.phase, xy=self.xy, z=self.z, result=self.result,
                    ready=self.job is None, reason='', token=self.job and self.job['token'])

    def close(self):
        pass
