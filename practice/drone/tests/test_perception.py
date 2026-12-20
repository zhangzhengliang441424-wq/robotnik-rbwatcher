"""Geometric checks of the X500 camera and a synchronized frame, without ROS."""
import json
import unittest
from math import dist
from pathlib import Path
from tempfile import TemporaryDirectory

from practice.drone.client import ROOT
from practice.drone.examples.project_pixel import match_frame, pixel_on_plane
from practice.drone.ros_sensors import camera_mount

DATA = ROOT / 'docs/results/drone-camera'


class CameraTests(unittest.TestCase):
    def setUp(self):
        self.report = json.loads((DATA / 'ros-camera.json').read_text())

    def test_sdf_mount_uses_actual_pose_and_validates_axes(self):
        with TemporaryDirectory() as tmp:
            models = Path(tmp)
            camera = models / 'x500_mono_cam_down/model.sdf'
            camera.parent.mkdir()
            sdf = ('<sdf><model><include><uri>model://mono_cam</uri><pose>0 0 .10 0 1.5707 0</pose>'
                   '</include></model></sdf>')
            camera.write_text(sdf)
            xyz, rotation = camera_mount(models)
            self.assertEqual(xyz, (0., 0., .1))
            self.assertAlmostEqual(rotation[1], .707073, places=5)
            camera.write_text(sdf.replace('1.5707 0', '1.5707 0.5'))
            with self.assertRaises(ValueError):
                camera_mount(models)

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
