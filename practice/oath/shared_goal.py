"""Select one equipment inspection, keeping ground and aerial motion targets separate."""
from dataclasses import dataclass
from math import dist

from air.plan import AERIAL, identifier, pair

CLICK_RADIUS_M = .75


@dataclass(frozen=True)
class SharedGoal:
    default: str
    views: dict

    @classmethod
    def load(cls, spec):
        if not isinstance(spec, dict) or set(spec) != {'default', 'views'} or not isinstance(spec['views'], dict):
            raise ValueError('shared_goal 需要 default 和 views')
        goals = cls(identifier(spec['default']), {identifier(k): identifier(v) for k, v in spec['views'].items()})
        goals.select(goals.default)
        return goals

    def select(self, task):
        if identifier(task) not in self.views:
            raise ValueError(f'未配置这个协同目标。请选择 {", ".join(self.views)}')
        return task

    def check(self, fleet, plan):
        if not plan or plan.profile not in ('sitl', 'gazebo'):
            raise ValueError('地图选点仅用于配置了飞行计划的仿真场景')
        for task, site in self.views.items():
            ground = fleet.tasks.get(task)
            view = plan.sites.get(site)
            if (not ground or ground.kind == AERIAL or not view or not ground.equipment
                    or ground.equipment != view.equipment):
                raise ValueError(f'地面任务 {task} 和观察点 {site} 必须属于同一设备')
            if self.air_id(task) in fleet.tasks:
                raise ValueError('协同航拍任务编号与初始任务重复')

    @staticmethod
    def air_id(task):
        return identifier('AIR_' + task)

    def resolve(self, data, fleet):
        if set(data) == {'task'}:
            return self.select(data['task'])
        if set(data) != {'frame', 'xy'} or data['frame'] != 'robot_map':
            raise ValueError('请选择任务编号或 robot_map 中的点')
        xy = pair(data['xy'])
        matches = [name for name in self.views if dist(fleet.tasks[name].pickup, xy) <= CLICK_RADIUS_M]
        if len(matches) != 1:
            raise ValueError('点击位置附近没有唯一的协同目标，请直接选择任务编号')
        return matches[0]

    def describe(self, task):
        return dict(task=task, site=self.views[task], aerial=self.air_id(task))

    def activate(self, experiment, task):
        # Both tasks are planned by the normal allocator. No raw pose enters the flight interface.
        goal = self.describe(task)
        if experiment.fleet.status.get(task) not in ('pending', 'blocked'):
            raise ValueError('协同目标需要尚未派发的地面任务')
        experiment.propose('add_task', dict(id=goal['aerial'], type='aerial', site=goal['site'], priority='high'))
        experiment.fleet.set_priority(task, 'high')
        experiment.fleet.events.append(dict(event='shared_goal', **goal))
        experiment.record.config['shared_goal'] = goal
        experiment.record.write_manifest()


def verify_selection(manifest, state, events, plan):
    """Verify which observation was requested, independently of who won the allocation."""
    requested = manifest.get('shared_goal')
    selection = state.get('shared_goal')
    activated = [e for e in events if e['event'] == 'shared_goal']
    if requested is None and selection is None and not activated:
        return
    if (not requested or not selection or not selection.get('locked') or len(activated) != 1
            or not plan or plan.profile == 'field' or set(requested) != {'task', 'site', 'aerial'}
            or any(selection.get(k) != v or activated[0].get(k) != v for k, v in requested.items())):
        raise ValueError('Shared goal selection differs from its acceptance event')
    task, site = requested['task'], requested['site']
    ground = state['tasks'].get(task)
    aerial = state['tasks'].get(requested['aerial'])
    if (not ground or not aerial or requested['aerial'] != SharedGoal.air_id(task)
            or selection['views'].get(task) != site or site not in plan.sites
            or ground['kind'] == AERIAL or aerial['kind'] != AERIAL or aerial.get('site') != site
            or ground.get('equipment') != plan.sites[site].equipment
            or aerial.get('equipment') != ground['equipment']):
        raise ValueError('Shared goal does not match the recorded equipment and observation site')
