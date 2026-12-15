"""A fresh camera sample for field visits, telemetry-only observations for SIH."""
from hashlib import sha256
import json
from math import dist, isfinite
from pathlib import Path
import subprocess

from PIL import Image

from .plan import AIRCRAFT


class Capture:
    def __init__(self, device, directory):
        self.file = directory / 'frame.png'
        self.proc = None
        if device:
            # Open the device only after the dwell. No previous or buffered application frame.
            self.proc = subprocess.Popen(
                ['ffmpeg', '-nostdin', '-loglevel', 'error', '-f', 'v4l2', '-i', device,
                 '-frames:v', '1', '-n', str(self.file)], stdin=subprocess.DEVNULL)

    def poll(self):
        if not self.proc:
            return True
        if self.proc.poll() is None:
            return None
        return self.proc.returncode == 0 and self.file.is_file() and self.file.stat().st_size > 0

    def close(self):
        if self.proc and self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()


def frame_digest(path):
    with Image.open(path) as image:
        image.load()
        if image.format != 'PNG' or min(image.size) < 16:
            raise ValueError('Invalid camera frame')
    return sha256(path.read_bytes()).hexdigest()


def write_proof(directory, request, flight, state, now):
    plan = flight.plan
    info = dict(version=1, profile=plan.profile, robot=AIRCRAFT, task=request['task'],
                token=request['token'], site=flight.site.name, equipment=flight.site.equipment,
                review_of=request.get('review_of'), plan_sha256=plan.digest,
                goal_xyz=[*flight.site.xy, plan.height], observation=flight.observation,
                home_xy=plan.home, landed_xyz=plan.from_ned(state.ned, flight.reference),
                landed=state.grounded, armed=state.armed, land_mode_seen=flight.land_seen,
                duration_s=now - flight.start, end_boot_ms=state.boot_ms, frame_sha256=None)
    if plan.profile == 'field':
        info['frame_sha256'] = frame_digest(directory / 'frame.png')
    file = directory / 'observation.json'
    with file.open('x') as stream:
        json.dump(info, stream, indent=2, allow_nan=False)
        stream.write('\n')
    verify_proof(file, request['token'], request['task'], plan.profile)
    return str(file)


def verify_proof(file, token, task, profile, *, plan=None, visit=None):
    file = Path(file)
    info = json.loads(file.read_text())
    obs = info['observation']
    if plan:
        site = plan.sites[info['site']]
        if (plan.digest != info['plan_sha256'] or info['equipment'] != site.equipment
                or info['home_xy'] != list(plan.home)
                or info['goal_xyz'] != [*site.xy, plan.height]):
            raise ValueError('Flight proof and approved plan differ')
    if visit and (info['site'] != visit.site or info['review_of'] != visit.review_of):
        raise ValueError('Flight proof and assigned visit differ')
    if (profile not in ('sitl', 'field') or info['profile'] != profile
            or info['token'] != token or info['task'] != task or info['robot'] != AIRCRAFT
            or info['landed'] is not True or info['armed'] is not False or not info['land_mode_seen']
            or info['version'] != 1 or len(info['landed_xyz']) != 3 or len(info['home_xy']) != 2
            or len(obs['xyz']) != 3 or len(info['goal_xyz']) != 3
            or not all(isfinite(v) for v in (*obs['xyz'], *info['landed_xyz']))
            or not 0 < obs['boot_ms'] < info['end_boot_ms']
            or not 0 < obs['elapsed_s'] < info['duration_s']
            or not 0 <= obs['speed_m_s'] <= .5
            or not dist(obs['xyz'], info['goal_xyz']) <= .65
            or not abs(dist(obs['xyz'], info['goal_xyz']) - obs['error_m']) < 1e-6
            or not abs(info['landed_xyz'][2]) <= 1.5
            or not dist(info['home_xy'], info['landed_xyz'][:2]) <= 1.5):
        raise ValueError('Flight proof failed identity, arrival or landing checks')
    if profile == 'field' and frame_digest(file.parent / 'frame.png') != info['frame_sha256']:
        raise ValueError('Camera frame hash mismatch')
    return info
