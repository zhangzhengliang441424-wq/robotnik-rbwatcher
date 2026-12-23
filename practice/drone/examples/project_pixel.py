"""Example perception algorithm. Project a pixel of an archived Gazebo image onto a known plane."""
import argparse
import json
from hashlib import sha256
from math import isclose, isfinite
from pathlib import Path

from PIL import Image

from practice.drone.records import check


def match_frame(folder, report, token=None):
    """Find the exact Gazebo exposure in ROS 2 by simulation stamp AND decoded RGB pixels."""
    directory = Path(folder)
    audit = check(directory)
    flights = [f for f in audit['flights'] if token is None or f['token'] == token]
    if audit['profile'] != 'gazebo' or len(flights) != 1:
        raise ValueError('请提供单次 Gazebo 记录。多架次时用 --token 指明其中一次')
    flight = flights[0]
    proof = json.loads((directory / flight['evidence']).read_text())
    stamp = proof['observation']['frame_sim_s']
    calibration = report['samples']['/uav_1/camera/camera_info']
    with Image.open(directory / flight['frame']) as image:
        if image.size != (calibration['width'], calibration['height']) or image.mode != 'RGB':
            raise ValueError('图片尺寸或编码与相机不匹配')
        pixels = sha256(image.tobytes()).hexdigest()
    frames = [frame for frame in report['synchronized'] if abs(frame['sim_s'] - stamp) < 1e-7
              and frame.get('rgb8_sha256') == pixels]
    if len(frames) != 1:
        raise ValueError('没有找到唯一匹配的 ROS 2 时间戳和图像内容，确认采集窗口包含取图时刻')
    return calibration, frames[0]


def pixel_on_plane(calibration, frame, pixel, plane_z=0.):
    """Pinhole projection for this undistorted simulation only. Never use the result as a command."""
    u, v = pixel
    fx, skew, cx, off, fy, cy, a, b, c = calibration['k']
    x, y, z = frame['camera_xyz']
    qx, qy, qz, qw = frame['rotation_xyzw']
    if not all(map(isfinite, (*pixel, *calibration['k'], *frame['camera_xyz'], *frame['rotation_xyzw'], plane_z))):
        raise ValueError('坐标必须为有限值')
    if (not 0 <= u < calibration['width'] or not 0 <= v < calibration['height']
            or fx <= 0 or fy <= 0 or (skew, off, a, b, c) != (0, 0, 0, 0, 1)
            or calibration['d'] != [0.] * 5 or not isclose(qx * qx + qy * qy + qz * qz + qw * qw, 1., abs_tol=1e-5)):
        raise ValueError('需要有效像素、无畸变针孔相机和单位四元数')
    # Optical ray (right, down, forward) rotated into robot_map at the exposure time.
    rx, ry = (u - cx) / fx, (v - cy) / fy
    tx, ty, tz = 2 * (qy - qz * ry), 2 * (qz * rx - qx), 2 * (qx * ry - qy * rx)
    dx = rx + qw * tx + qy * tz - qz * ty
    dy = ry + qw * ty + qz * tx - qx * tz
    dz = 1 + qw * tz + qx * ty - qy * tx
    if dz >= -1e-6 or z <= plane_z:
        raise ValueError('视线不与相机下方的指定平面相交')
    scale = (plane_z - z) / dz
    return x + dx * scale, y + dy * scale, plane_z


def main():
    parser = argparse.ArgumentParser(description='仅对离线 Gazebo 数据估计像素在指定平面上的地图位置')
    parser.add_argument('directory', type=Path)
    parser.add_argument('--report', type=Path, help='ros_probe.py 的输出，默认读取归档内的 ros-camera.json')
    parser.add_argument('--token')
    parser.add_argument('--pixel', type=float, nargs=2, metavar=('U', 'V'), required=True)
    parser.add_argument('--plane-z', type=float, default=0., help='已知平面在 robot_map 中的高度，单位米')
    args = parser.parse_args()
    report = json.loads((args.report or args.directory / 'ros-camera.json').read_text())
    calibration, frame = match_frame(args.directory, report, args.token)
    xyz = pixel_on_plane(calibration, frame, args.pixel, args.plane_z)
    print(json.dumps(dict(frame='robot_map', sim_s=frame['sim_s'], pixel=args.pixel,
                          xyz_m=[round(value, 4) for value in xyz]), indent=2, allow_nan=False))


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, KeyError, TypeError) as exc:
        raise SystemExit(str(exc)) from None
