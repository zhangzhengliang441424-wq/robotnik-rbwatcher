"""Human-readable status for the two-terminal walkthrough."""
from .records import sites

PHASES = {'idle': '待命', 'prime': '准备控制链路', 'switch': '切换飞行模式', 'arming': '仿真解锁',
          'climb': '爬升', 'outbound': '前往观察点', 'capture': '取图', 'return': '返航', 'landing': '降落',
          'locked': '任务已锁定', 'handoff': '交还控制权', 'unknown': '等待飞控数据'}


def show_status(state):
    phase = PHASES.get(state['phase'], state['phase'])
    ready = '可接收任务' if state['ready'] else '暂不可接收任务'
    print(f"uav_1  {state['profile']}  {phase}  {ready}")
    if state.get('xy') is not None:
        x, y = state['xy']
        print(f"位置估计 ({x:.2f}, {y:.2f}) m   高度 {state['z']:.2f} m   电量 {state['battery_pct']}%")
        print('落地并上锁' if state['grounded'] else '尚未同时确认落地和上锁')
    if state.get('reason'):
        print('飞控提示', state['reason'])
    if state.get('active'):
        print('执行中', state['active']['site'], state['active']['token'])
    elif state.get('last_result'):
        last = state['last_result']
        print('上一项', last['site'], last['outcome'], last['token'])
    print('可选点位', ', '.join(state['sites']))
    print('记录目录', 'practice/results/' + state['directory'])


def show_sites(plan):
    print(f'{plan.profile}   robot_map 坐标系   停机点 {plan.home} m')
    print('点位   (X, Y) m         高度 m   预计往返 s   设备')
    for name, view in sites(plan).items():
        print(f"{name:6} {str(tuple(view['xy'])):16} {view['height_m']:6.1f} "
              f"  {view['estimated_s']:11.2f}   {view['equipment']}")
    print('仅查看计划，未发出飞行命令。估时不包含启动和飞控检查。')
