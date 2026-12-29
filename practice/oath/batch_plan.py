"""Describe a comparison before starting a simulator or executing a user's code."""
from dataclasses import dataclass
from math import isfinite
from pathlib import Path

from air.plan import FlightPlan
from estimators import BUILTIN_ESTIMATORS, DEFAULT_ESTIMATOR, ESTIMATOR_ALIASES, resolve_estimator_spec
from policies import BASELINE_MODES, MODE_CHOICES, PLUGIN_ALIASES
from program import resolve
from records import software
from scenario import Scenario, document

BACKENDS = ('model', 'sitl', 'gazebo')
LOCALIZATIONS = ('truth', 'amcl')
ARRIVALS = ('position', 'pose')
YAML_ESTIMATORS = (*BUILTIN_ESTIMATORS, *ESTIMATOR_ALIASES)


def gazebo_options(backend, args, config=None):
    """Resolve both switches independently, with the same defaults for run and batch."""
    def setting(key, choices):
        cli = getattr(args, key, None)
        value = cli if cli is not None else (config or {}).get(key)
        if value is not None and (backend != 'gazebo' or value not in choices):
            raise ValueError(f'{key} 只能在 Gazebo 选择 {" 或 ".join(choices)}')
        return (value or choices[0]) if backend == 'gazebo' else None

    return setting('localization', LOCALIZATIONS), setting('arrival', ARRIVALS)


@dataclass(frozen=True)
class BatchPlan:
    cases: tuple
    methods: tuple
    seeds: tuple
    backend: str
    max_batch: int | None
    program_digest: str | None
    localization: str | None
    arrival: str | None
    target: str | None
    decision_timeout: float = 5.
    estimators: tuple = ((DEFAULT_ESTIMATOR, None, DEFAULT_ESTIMATOR, DEFAULT_ESTIMATOR),)

    @classmethod
    def load(cls, args):
        config, cases = {}, args.cases
        if bool(args.config) == bool(cases):
            raise ValueError('请指定场景列表或 --config 批次文件，两者选一个')
        if args.config:
            config = document(args.config, {'version', 'cases', 'modes', 'seeds'},
                              {'backend', 'max_batch', 'localization', 'arrival', 'target', 'estimators'})
            if type(config['version']) is not int or config['version'] != 1:
                raise ValueError('批次文件版本必须为 1')
            cases = config['cases']
            if not isinstance(cases, list) or not cases or not all(isinstance(c, str) and c for c in cases):
                raise ValueError('cases 必须是非空场景路径列表')
            cases = [(args.config.resolve().parent / c).resolve() for c in cases]
        if args.modes is not None:
            modes = args.modes
        elif args.config:
            modes = config.get('modes', [])
        elif args.allocator:
            modes = []
        else:
            modes = list(BASELINE_MODES)
        cli_estimators = getattr(args, 'estimators', None)
        if cli_estimators is not None:
            raw_estimators = list(cli_estimators)
        elif args.config and 'estimators' in config:
            raw_estimators = config['estimators']
            if not isinstance(raw_estimators, list) or not raw_estimators or any(
                    e not in YAML_ESTIMATORS for e in raw_estimators):
                raise ValueError(f'批次文件 estimators 只能使用内置名称或别名 {YAML_ESTIMATORS}')
        else:
            raw_estimators = [DEFAULT_ESTIMATOR]
        seeds = args.seeds if args.seeds is not None else config.get('seeds', [42])
        backend = args.backend or config.get('backend', 'model')
        localization, arrival = gazebo_options(backend, args, config)
        limit = args.max_batch if args.max_batch is not None else config.get('max_batch')
        if not isinstance(modes, list) or any(m not in MODE_CHOICES for m in modes):
            raise ValueError(f'未知分配算法，可用 {MODE_CHOICES}')
        if not isinstance(seeds, list) or not seeds or any(type(s) is not int or not 0 <= s < 2**32 for s in seeds):
            raise ValueError('种子必须是非空列表，取值范围 0 到 4294967295')
        if backend not in BACKENDS or limit is not None and (type(limit) is not int or not 1 <= limit <= 50):
            raise ValueError('执行环境或每台车的任务上限不正确')
        unlimited = (backend == 'model' and args.decision_timeout == 0)
        if not isfinite(args.decision_timeout) or (not unlimited and not .1 <= args.decision_timeout <= 60.):
            raise ValueError('程序决策时限必须为 0.1 到 60 秒（离线模型可设 0 关闭）')
        if backend == 'gazebo' and args.decision_timeout > 5:
            raise ValueError('Gazebo decision budget exceeds the 5 s bridge limit')
        scenarios = tuple(Scenario.load(path) for path in cases)
        target = args.target if args.target is not None else config.get('target')
        for case in scenarios:
            case.selected(target)
            case.check_backend(backend)
            if backend == 'sitl' and not case.flight:
                raise ValueError('PX4 软件在环只适用于空地场景')
            if backend == 'gazebo' and case.flight and not case.gazebo:
                raise ValueError('空地场景需要 air_gazebo 飞行计划')
            if case.flight:
                if backend == 'gazebo':
                    FlightPlan.load(case.gazebo, 'gazebo')
                else:
                    FlightPlan.load(case.flight, 'sitl')
            for path in (case.grid, case.station, case.sites):
                if not path.is_file():
                    raise ValueError(f'找不到输入 {path}')
        # Python modules must be passed explicitly (or via legacy alias). Reading YAML never imports a plugin.
        methods = []
        for mode in modes:
            if mode in PLUGIN_ALIASES:
                plugin = str(PLUGIN_ALIASES[mode])
                methods.append(('external', plugin, resolve(plugin, entry='allocate')[0]))
            else:
                methods.append((mode, None, mode))
        methods.extend(('external', p, resolve(p, entry='allocate')[0]) for p in args.allocator)
        if not methods:
            raise ValueError('请至少选择一种分配算法')
        estimators = tuple(resolve_estimator_spec(spec) for spec in raw_estimators)
        if not estimators:
            raise ValueError('请至少选择一种地图预处理/距离估计器')
        for values in ([m[2] for m in methods], [e[2] for e in estimators], seeds, [s.name for s in scenarios]):
            if len(set(values)) != len(values):
                raise ValueError('批次中存在重复的算法、预处理估计器、种子或场景名')
        program = resolve(args.program, entry='decide')[0] if args.program else None
        return cls(scenarios, tuple(methods), tuple(seeds), backend, limit, program, localization, arrival, target,
                   args.decision_timeout, estimators)

    def describe(self):
        meta = software()
        return dict(version=1, backend=self.backend, localization=self.localization, arrival=self.arrival,
                    seeds=self.seeds, decision_timeout_s=self.decision_timeout,
                    program_sha256=self.program_digest,
                    software=dict(commit=meta['commit'], code_sha256=meta['code_sha256']),
                    cases=[dict(name=s.name, max_batch=self.max_batch or s.batch,
                                roadmap=s.roadmap, target=s.selected(self.target)) for s in self.cases],
                    estimators=[dict(name=display, kind=kind, id=digest)
                                for kind, _, digest, display in self.estimators],
                    methods=[dict(name=Path(p).stem if p and len(str(p)) != 64 else m, id=digest)
                             for m, p, digest in self.methods],
                    trials=len(self.methods) * len(self.estimators) * len(self.seeds) * len(self.cases))

    def preview(self):
        spec = self.describe()
        print(f'执行环境 {self.backend}，{len(self.cases)} 个场景 × {len(self.estimators)} 种预处理'
              f' × {len(self.methods)} 种分配算法 × {len(self.seeds)} 个种子，共 {spec["trials"]} 轮')
        if self.localization:
            print('地面定位', self.localization, '到点规则', self.arrival)
        print('种子', *self.seeds)
        if self.program_digest:
            print('任务程序 SHA-256', self.program_digest)
        for case, settings in zip(self.cases, spec['cases']):
            print(f"{case.name}　初始任务 {case.sites.name}　定时事件 {len(case.events)} 项"
                  f"　每轮每台最多 {settings['max_batch']} 项")
            if settings['target']:
                print('协同目标', settings['target'], '→', case.shared_goal.views[settings['target']])
        for est in spec['estimators']:
            suffix = '' if est['name'] == est['id'] else '　SHA-256 ' + est['id']
            print('预处理', est['name'] + suffix)
        for method in spec['methods']:
            suffix = '' if method['name'] == method['id'] else '　SHA-256 ' + method['id']
            print('分配器', method['name'] + suffix)
        print('仅预览批次。没有运行算法、启动仿真或创建实验目录。')
