"""Run from the project root: python3 -m practice.drone.examples.inspect_station N08"""
import argparse
from pathlib import Path

from practice.drone import Drone, DroneError


def choose_site(state, requested):
    """Replace just this decision with a method from your next experiment."""
    if requested not in state['sites']:
        raise ValueError(f"可选观察点为 {list(state['sites'])}")
    return requested


def main():
    parser = argparse.ArgumentParser(description='在已启动的模拟无人机上完成一次观察并返航')
    parser.add_argument('site', help='从 drone sites 选择一个具名点，例如 N08')
    args = parser.parse_args()

    drone = Drone()
    state = drone.wait_ready()
    site = choose_site(state, args.site)
    print('任务目录', state['directory'], '观察点', site, state['sites'][site], flush=True)
    token = drone.submit(site)
    print('已接受请求', token, flush=True)

    previous = None

    def show_progress(sample):
        nonlocal previous
        if sample['phase'] != previous:
            previous = sample['phase']
            print('阶段', previous, '位置', sample.get('xy'), '高度', sample.get('z'), flush=True)

    receipt = drone.wait(token, on_update=show_progress)
    if receipt['outcome'] != 'succeeded':
        raise DroneError(receipt.get('reason', '任务未完成'))
    session = Path('practice/results') / state['directory']
    print('落地回执', session / receipt['evidence'])
    if 'frame' in receipt:
        # Your image processing code can read this file here.
        print('下视图像', session / receipt['frame'])


if __name__ == '__main__':
    try:
        main()
    except (DroneError, ValueError, TimeoutError) as exc:
        raise SystemExit(str(exc)) from None
