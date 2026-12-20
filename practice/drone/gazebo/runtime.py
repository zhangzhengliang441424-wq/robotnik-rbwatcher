"""Cheap, read-only checks before reusing a local PX4 Gazebo package."""
import os
import sys
from pathlib import Path

REVISIONS = Path(__file__).resolve().parents[1] / 'px4-revisions.txt'
MODELS = ('x500', 'x500_base', 'x500_mono_cam_down', 'mono_cam')
FILES = ('etc/init.d-posix/airframes/4014_gz_x500_mono_cam_down',
         'python/PIL/Image.py', 'python/pymavlink/dialects/v20/common.py',
         *(f'models/{model}/model.sdf' for model in MODELS))


def verify(root):
    if (root / 'revision').read_text().splitlines() != REVISIONS.read_text().splitlines():
        raise ValueError('PX4 或 Gazebo 模型版本与平台不一致')
    for name in ('bin/px4', 'bin/px4-gz_bridge'):
        path = root / name
        if not path.is_file() or not os.access(path, os.X_OK) or not path.stat().st_size:
            raise ValueError(f'缺少可执行文件 {path}')
    for name in FILES:
        path = root / name
        if not path.is_file() or not path.stat().st_size:
            raise ValueError(f'缺少运行文件 {path}')


if __name__ == '__main__':
    try:
        verify(Path(sys.argv[1]))
    except (OSError, ValueError) as error:
        raise SystemExit(f'PX4 仿真包检查失败，{error}') from error
