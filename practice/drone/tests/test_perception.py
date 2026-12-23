"""Geometric checks of the X500 camera and a synchronized frame, without ROS."""
import json
import unittest
from hashlib import sha256
from math import dist
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from xml.etree import ElementTree as ET

from PIL import Image

from practice.drone.client import ROOT
from practice.drone.examples.project_pixel import match_frame, pixel_on_plane
from practice.drone.ros_sensors import BASE, DEPTH, MODEL, RIG, mounts, valid_image

DATA = ROOT / 'docs/results/drone-camera'


class CameraTests(unittest.TestCase):
    def setUp(self):
        self.report = json.loads((DATA / 'ros-camera.json').read_text())

    def test_mounts_follow_the_chassis_and_both_cameras_have_fixed_joints(self):
        model = ET.parse(RIG).find('model')
        self.assertEqual(model.get('name'), 'uav_1')
        self.assertEqual(model.findtext('include/uri'), 'model://x500')
        with TemporaryDirectory() as tmp:
            models = Path(tmp)
            base = models / 'x500_base/model.sdf'
            base.parent.mkdir()
            base.write_text('<sdf><model><pose>0 0 .24 0 0 0</pose></model></sdf>')
            chassis, down, depth = mounts(models)
            self.assertEqual(chassis[:3], (MODEL, BASE, (0., 0., .24)))
            self.assertEqual(down[:3], (BASE, 'uav_1/camera_link', (0., 0., -.14)))
            self.assertAlmostEqual(down[3][1], 2 ** -.5)
            self.assertEqual(depth, (BASE, 'uav_1/depth_camera_link', (.13, 0., -.065), (0., 0., 0., 1.)))
            for mount in (down, depth):
                child = mount[1].split('/')[-1]
                joint = model.find(f"joint[child='{child}']")
                self.assertEqual((joint.get('type'), joint.findtext('parent')), ('fixed', 'base_link'))
            bad = models / 'bad.sdf'
            bad.write_text(RIG.read_text().replace('relative_to="base_link"', 'relative_to="__model__"'))
            with self.assertRaises(ValueError):
                mounts(models, bad)
            base.write_text('<sdf><model><pose>0 0 .24 0 0 1</pose></model></sdf>')
            with self.assertRaises(ValueError):
                mounts(models)

    def test_post_meets_both_the_chassis_and_the_down_camera_housing(self):
        vehicle = ET.parse(RIG)
        link = vehicle.find("./model/link[@name='depth_camera_link']")
        post = link.find("visual[@name='camera_post']")
        front = list(map(float, link.findtext('pose').split()))
        offset = list(map(float, post.findtext('pose').split()))
        down = list(map(float, vehicle.findtext("./model/link[@name='camera_link']/pose").split()))
        x, y, z = (a + b for a, b in zip(front[:3], offset[:3]))
        height = float(post.findtext('geometry/box/size').split()[2])
        self.assertAlmostEqual(x, down[0])
        self.assertAlmostEqual(y, down[1])
        # Center plate underside at -7.6 mm. The inspection housing is 20 mm thick.
        self.assertGreaterEqual(z + height / 2, -.0076)
        self.assertLessEqual(z - height / 2, down[2] + .01)
        self.assertGreater(z - height / 2, down[2])

    def test_dual_camera_calibration_scene(self):
        folder = ROOT / 'docs/results/x500-cameras'
        sensor = ET.parse(RIG).find("./model/link[@name='camera_link']/sensor[@name='imager']")
        self.assertEqual(sensor.get('type'), 'camera')
        for name, photo in [('report.json', 'down.png'), ('raised.json', 'raised-down.png')]:
            report = json.loads((folder / name).read_text())
            with Image.open(folder / photo) as image:
                digest = sha256(image.tobytes()).hexdigest()
            self.assertEqual(len(report['synchronized']), 5)
            self.assertEqual(len(report['depth_synchronized']), 5)
            for frame in report['synchronized']:
                self.assertEqual(frame['rgb8_sha256'], digest)
                self.assertLess(frame['optical_axis_z'], -.99)
                self.assertGreater(frame['camera_xyz'][2], float(sensor.findtext('camera/clip/near')))
            for frame in report['depth_synchronized']:
                self.assertAlmostEqual(frame['center_m'], 3., places=4)
                self.assertAlmostEqual(frame['optical_axis_z'], 0., places=4)

    def test_depth_sensor_topic_and_packed_float_data(self):
        sensor = ET.parse(RIG).find("./model/link/sensor[@type='depth_camera']")
        self.assertEqual(sensor.findtext('topic'), DEPTH)
        self.assertEqual(sensor.findtext('update_rate'), '5')
        self.assertEqual(sensor.findtext('camera/image/width'), '640')
        self.assertEqual(sensor.findtext('camera/image/height'), '480')
        for encoding, fmt, size in [('32FC1', 13, 4), ('rgb8', 3, 3)]:
            frame = SimpleNamespace(width=2, height=2, step=2 * size, data=bytes(4 * size), pixel_format_type=fmt)
            self.assertTrue(valid_image(frame, encoding))
            self.assertFalse(valid_image(frame, 'rgb8' if fmt == 13 else '32FC1'))
            frame.data = frame.data[:-1]
            self.assertFalse(valid_image(frame, encoding))
            frame.step += 1
            frame.data = bytes(2 * frame.step)
            self.assertFalse(valid_image(frame, encoding))

    def test_completed_flight_matches_a_single_ros_frame_and_two_map_landmarks(self):
        calibration, frame = match_frame(DATA, self.report)
        self.assertEqual(len(self.report['synchronized']), 135)
        self.assertAlmostEqual(frame['sim_s'], 35.2)
        self.assertLess(frame['optical_axis_z'], -.99)
        # Manual pixel picks on a single fixed rendering. Not a localization performance metric.
        for pixel, reference in [((295, 267), (0., 0., 0.)), ((344, 267), (0., -2., 0.))]:
            self.assertLess(dist(pixel_on_plane(calibration, frame, pixel), reference), .10)

    def test_same_pixels_at_a_different_time_are_not_accepted(self):
        _, frame = match_frame(DATA, self.report)
        frame['sim_s'] += .2
        with self.assertRaisesRegex(ValueError, '时间戳'):
            match_frame(DATA, self.report)
        frame['sim_s'] -= .2
        frame['rgb8_sha256'] = '0' * 64
        with self.assertRaisesRegex(ValueError, '图像内容'):
            match_frame(DATA, self.report)

    def test_projection_rejects_invalid_pixels_lenses_and_planes(self):
        calibration, frame = match_frame(DATA, self.report)
        for pixel in [(-1, 14), (0, 480), (640, 30), (float('nan'), 0)]:
            with self.assertRaises(ValueError):
                pixel_on_plane(calibration, frame, pixel)
        with self.assertRaises(ValueError):
            pixel_on_plane(calibration, frame, (1, 2), frame['camera_xyz'][2])
        with self.assertRaises(ValueError):
            pixel_on_plane(dict(calibration, d=[1] * 5), frame, (1, 2))
        with self.assertRaises(ValueError):
            pixel_on_plane(calibration, dict(frame, rotation_xyzw=[0, 0, 0, 1]), (1, 2))
