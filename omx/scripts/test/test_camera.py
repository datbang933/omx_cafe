"""Camera settings in configs/sets.yaml (SPEC-100 REQ-STA-014, 016)."""
import os
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import camera  # noqa: E402

FULL = '''sets:
  left: {leader_port: a, follower_port: b}
cameras:
  top:
    device: /dev/v4l/by-id/<camera>-video-index0
    format: MJPG
    width: 640
    height: 480
    fps: 30
    controls:
      auto_exposure: 1
      exposure_time_absolute: 150
      white_balance_automatic: 0
      focus_automatic_continuous: unsupported
  side:
    device: /dev/v4l/by-id/<camera2>-video-index0
    format: 미정
    width: 0
    height: 0
    fps: 30
    controls: {}
'''

FMT = """Format Video Capture:
\tWidth/Height      : 640/480
\tPixel Format      : 'MJPG' (Motion-JPEG)
\tField             : None
"""
PARM = """Streaming Parameters Video Capture:
\tCapabilities     : timeperframe
\tFrames per second: 30.000 (30/1)
"""
CTRLS = """auto_exposure: 1
exposure_time_absolute: 150
white_balance_automatic: 0
"""


def load(text):
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False, encoding='utf-8') as f:
        f.write(text)
    try:
        return camera.load(f.name)
    finally:
        os.unlink(f.name)


class SettingsTest(unittest.TestCase):

    def test_tc_sta_014_01_settings_and_unsupported_items(self):
        """TC-STA-014-01: both files read; unsupported items are left out of applying and reported apart."""
        cameras = load(FULL)
        top, side = cameras['top'], cameras['side']
        self.assertEqual((top.format, top.width, top.height, top.fps), ('MJPG', 640, 480, 30.0))
        self.assertEqual(top.controls, {'auto_exposure': 1, 'exposure_time_absolute': 150,
                                        'white_balance_automatic': 0})
        self.assertEqual(top.unsupported, ['focus_automatic_continuous'])
        self.assertEqual(side.undecided(), ['format', 'width', 'height'])
        self.assertEqual(side.controls, {})
        self.assertEqual(camera.compare(top, camera.parse_format(FMT), camera.parse_fps(PARM),
                                        camera.parse_controls(CTRLS)), [])
        wrong = camera.parse_controls(CTRLS.replace('150', '300'))
        problems = camera.compare(top, ('YUYV', 640, 360), 15.0, wrong)
        self.assertEqual(len(problems), 4)
        self.assertTrue(any(p.startswith('exposure_time_absolute 300') for p in problems))

    def test_old_string_form(self):
        cameras = load('sets: {}\ncameras:\n  top: /dev/v4l/by-id/<camera>-video-index0\n')
        self.assertEqual(cameras['top'].undecided(), ['format', 'width', 'height', 'fps'])
        self.assertEqual(cameras['top'].controls, {})

    def test_refuses_bad_values(self):
        for text in ('cameras:\n  top: {device: /dev/x, format: H264}\n',
                     'cameras:\n  top: {device: /dev/x, fps: fast}\n',
                     'cameras:\n  top: {device: /dev/x, width: -640}\n',
                     'cameras:\n  top: {device: /dev/x, controls: {exposure_time_absolute: high}}\n',
                     'cameras:\n  top: {format: MJPG}\n'):
            with self.subTest(text=text), self.assertRaises(ValueError):
                load(text)

    def test_ros_args(self):
        top = load(FULL)['top']
        args = top.ros_args(base_params=None)
        self.assertIn('video_device:=/dev/v4l/by-id/<camera>-video-index0', args)
        self.assertIn('pixel_format:=mjpeg2rgb', args)
        self.assertIn('image_raw/compressed:=/top/image_raw/compressed', args)
        self.assertIn('__node:=top_camera', args)
        self.assertNotIn('--params-file', args)
        side = load(FULL)['side'].ros_args(base_params=None)
        self.assertFalse(any(a.startswith('image_width') or a.startswith('pixel_format') for a in side))



class LateSettings(unittest.TestCase):
    """B1: right after start the camera still reports its own default until the node has set it."""

    def check(self, late_reads, image=True, late_after_image=0):
        clock = [0.0]
        state = {'reads': 0, 'late': late_reads}

        def v4l2(device, *args):
            if args[0] == '--get-fmt-video':
                state['reads'] += 1
                late = state['reads'] <= state['late']
                return 0, FMT.replace('640/480', '1920/1080') if late else FMT
            if args[0] == '--get-parm':
                return 0, PARM
            return 0, CTRLS if args[0].startswith('--get-ctrl') else ''

        def wait_image(name):
            state['late'] = state['reads'] + late_after_image
            return image
        with mock.patch.object(camera, 'v4l2', v4l2), mock.patch.object(camera, 'wait_image', wait_image), \
                mock.patch.object(camera.time, 'monotonic', lambda: clock[0]), \
                mock.patch.object(camera.time, 'sleep', lambda s: clock.__setitem__(0, clock[0] + s)):
            return camera.cmd_check(load(FULL)['top']), clock[0]

    def test_waits_for_late_settings(self):
        self.assertEqual(self.check(0), (0, 0.0))
        code, waited = self.check(4)
        self.assertEqual((code, waited), (0, 2.0))
        self.assertEqual(self.check(0, late_after_image=3)[0], 0)       # changed once the node opened it

    def test_still_fails_when_it_never_matches(self):
        code, waited = self.check(10 ** 6)
        self.assertEqual(code, 1)
        self.assertLessEqual(waited, camera.SETTLE_WAIT + camera.SETTLE_STEP)
        self.assertEqual(self.check(0, late_after_image=10 ** 6)[0], 1)
        self.assertEqual(self.check(0, image=False)[0], 1)


if __name__ == '__main__':
    unittest.main()
