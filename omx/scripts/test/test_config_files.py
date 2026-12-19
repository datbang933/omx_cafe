import os
import subprocess
import sys
import tempfile
import unittest

import yaml

SCRIPTS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, SCRIPTS)

from config_tool import cyclo_config  # noqa: E402
from identify_boards import CAMERA_ROLES, camera_devices, merge, read_old, write  # noqa: E402

SETS = {'left': ('/dev/l-leader', '/dev/l-follower'), 'right': ('/dev/r-leader', '/dev/r-follower')}


class PortsRewrite(unittest.TestCase):
    """TC-STA-015-01: ./omx ports keeps camera settings and data_dir and moves to top/wrist."""

    def test_keeps_settings_and_data_dir(self):
        old = {'cameras': {'top': {'device': '/dev/old-top', 'fps': 30, 'controls': {'focus_automatic_continuous': 0}}},
               'data_dir': '/srv/omx-data'}
        data = merge(old, SETS, {'top': '/dev/new-top', 'wrist': '/dev/new-wrist'})
        self.assertEqual(data['cameras']['top'], {'device': '/dev/new-top', 'fps': 30,
                                                  'controls': {'focus_automatic_continuous': 0}})
        self.assertEqual(data['cameras']['wrist'], {'device': '/dev/new-wrist'})
        self.assertEqual(data['data_dir'], '/srv/omx-data')
        self.assertEqual(data['sets']['right'], {'leader_port': '/dev/r-leader', 'follower_port': '/dev/r-follower'})

    def test_gripper_map_follows_leader_board(self):
        # the boards were swapped between the sets: the calibration moves with the leader board
        cal = {'leader': [0.193, -2.313], 'follower': [-0.1, 1.0]}
        old = {'sets': {'left': {'leader_port': '/dev/r-leader', 'follower_port': '/dev/x', 'leader_gripper_map': cal},
                        'right': {'leader_port': '/dev/gone', 'follower_port': '/dev/y', 'leader_gripper_map': {}}}}
        data = merge(old, SETS, {})
        self.assertEqual(data['sets']['right']['leader_gripper_map'], cal)
        self.assertNotIn('leader_gripper_map', data['sets']['left'])

    def test_old_numbered_cameras_are_replaced(self):
        data = merge({'cameras': {'camera1': '/dev/a', 'camera2': '/dev/b'}}, SETS, {'top': '/dev/a', 'wrist': '/dev/b'})
        self.assertEqual(list(data['cameras']), ['top', 'wrist'])

    def test_same_camera_for_two_roles_names_both(self):
        import identify_boards
        from unittest import mock
        with mock.patch.object(identify_boards, 'camera_devices', return_value=[('/dev/a', 'a'), ('/dev/b', 'b')]), \
                mock.patch('builtins.input', side_effect=['1', '1']), mock.patch('builtins.print'):
            with self.assertRaises(SystemExit) as raised:
                identify_boards.choose_cameras()
        self.assertEqual(str(raised.exception), '한 카메라를 top와(과) wrist에 함께 쓸 수 없습니다.')

    def test_roles_are_top_and_wrist(self):
        self.assertEqual([name for name, _ in CAMERA_ROLES], ['top', 'wrist'])

    def test_unasked_cameras_are_kept(self):
        old = {'cameras': {'top': {'device': '/dev/t', 'fps': 30}, 'wrist': {'device': '/dev/w', 'format': 'MJPG'},
                           'extra': {'device': '/dev/x', 'fps': 15}}}
        self.assertEqual(merge(old, SETS, {})['cameras'], old['cameras'])

    def test_new_wrist_device_keeps_its_settings(self):
        old = {'cameras': {'top': {'device': '/dev/t', 'fps': 30},
                           'wrist': {'device': '/dev/w', 'format': 'MJPG', 'controls': {'exposure_auto': 1}},
                           'extra': {'device': '/dev/x'}}}
        cameras = merge(old, SETS, {'wrist': '/dev/w2'})['cameras']
        self.assertEqual(cameras['wrist'], {'device': '/dev/w2', 'format': 'MJPG', 'controls': {'exposure_auto': 1}})
        self.assertEqual(cameras['top'], old['cameras']['top'])
        self.assertEqual(cameras['extra'], old['cameras']['extra'])

    def test_no_cameras(self):
        self.assertNotIn('cameras', merge({}, SETS, {}))

    def test_skipped_roles_keep_old_entries(self):
        old = {'cameras': {'top': {'device': '/dev/t', 'controls': {'exposure_auto': 1}}, 'wrist': '/dev/w'}}
        self.assertEqual(merge(old, SETS, {})['cameras'],
                         {'top': {'device': '/dev/t', 'controls': {'exposure_auto': 1}}, 'wrist': {'device': '/dev/w'}})
        self.assertEqual(merge(old, SETS, {'wrist': '/dev/w2'})['cameras']['wrist'], {'device': '/dev/w2'})

    def test_unreadable_old_file_starts_fresh(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'sets.yaml')
            with open(path, 'w', encoding='utf-8') as f:
                f.write('sets: [unclosed\n')
            self.assertEqual(read_old(path), {})
            write(path, SETS, {'top': '/dev/t'})
            with open(path, encoding='utf-8') as f:
                self.assertEqual(yaml.safe_load(f)['cameras'], {'top': {'device': '/dev/t'}})

    def test_write_reads_back(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'sets.yaml')
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump({'data_dir': '/srv/omx-data'}, f)
            write(path, SETS, {'top': '/dev/t'})
            with open(path, encoding='utf-8') as f:
                data = yaml.safe_load(f)
        self.assertEqual(data['data_dir'], '/srv/omx-data')
        self.assertEqual(data['cameras'], {'top': {'device': '/dev/t'}})


class CamerasCommand(unittest.TestCase):
    """config_tool cameras reads both the old string form and the new device form."""

    def cameras(self, content):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'sets.yaml')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(content)
            out = subprocess.run([sys.executable, os.path.join(SCRIPTS, 'config_tool.py'), '--file', path, 'cameras'],
                                 capture_output=True, text=True, check=True).stdout
        return out.split('\n')[:-1]

    def test_both_forms(self):
        content = ('sets:\n  left: {leader_port: a, follower_port: b}\n'
                   'cameras:\n  top: {device: /dev/t, fps: 30}\n  wrist: /dev/w\n  spare: {fps: 30}\n')
        self.assertEqual(self.cameras(content), ['top /dev/t', 'wrist /dev/w'])

    def test_cyclo_images_default_to_top_and_wrist(self):
        images = cyclo_config('left', {})['orchestrator']['ros__parameters']['omx_left']['observation']['images']
        self.assertEqual(list(images), ['top', 'wrist'])


def run_tool(content, *args, files=None):
    """Run config_tool with a sets.yaml holding content; returns (exit code, stdout, stderr)."""
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'sets.yaml')
        if content is not None:
            with open(path, 'w', encoding='utf-8') as f:
                f.write(content.replace('<tmp>', d))
        extra = []
        for name, text in (files or {}).items():
            with open(os.path.join(d, name), 'w', encoding='utf-8') as f:
                f.write(text)
            extra = ['--guard-file', os.path.join(d, name)]
        result = subprocess.run(
            [sys.executable, os.path.join(SCRIPTS, 'config_tool.py'), '--file', path, *args, *extra],
            capture_output=True, text=True)
        return result.returncode, result.stdout.replace(d, '<tmp>'), result.stderr


TWO_SETS = 'sets:\n  left: {leader_port: a, follower_port: b}\n  right: {leader_port: c, follower_port: d}\n'
GUARD = 'sets:\n  left: {base: [-150, 0, 0], yaw: 90}\n  right: {base: [150, 0, 0], yaw: 90}\n'


class SetsFile(unittest.TestCase):
    """SPEC-000 6: a missing sets.yaml and one without sets are told apart, both point to ./omx ports."""

    def test_missing_and_empty_are_told_apart(self):
        code, _, missing = run_tool(None, 'sets')
        self.assertEqual(code, 1)
        self.assertIn('없습니다', missing)
        code, _, empty = run_tool('sets: {}\n', 'sets')
        self.assertEqual(code, 1)
        self.assertIn('세트가 하나도 없습니다', empty)
        self.assertNotEqual(missing, empty)
        for text in (missing, empty):
            self.assertIn('./omx ports', text)

    def test_data_dir(self):
        code, out, _ = run_tool(TWO_SETS + 'data_dir: <tmp>/data\n', 'data-dir')
        self.assertEqual((code, out.strip()), (0, '<tmp>/data'))
        code, _, err = run_tool(TWO_SETS, 'data-dir')
        self.assertEqual(code, 1)
        self.assertIn('data_dir', err)
        code, _, err = run_tool(TWO_SETS + 'data_dir: relative/data\n', 'data-dir')
        self.assertEqual(code, 1)
        self.assertIn('절대 경로', err)


class GuardCheck(unittest.TestCase):
    """REQ-STA-006: ./omx start checks guard.yaml for the sets before it looks for any device."""

    def test_good_file(self):
        self.assertEqual(run_tool(TWO_SETS, 'guard-check', files={'guard.yaml': GUARD})[0], 0)

    def test_refused_files(self):
        cases = {
            'missing set': 'sets:\n  left: {base: [-150, 0, 0], yaw: 90}\n',
            'stop wider': 'clearance: 10\nstop_clearance: 20\n' + GUARD,
            'not finite': 'clearance: .nan\n' + GUARD,
        }
        for name, text in cases.items():
            with self.subTest(name=name):
                code, _, err = run_tool(TWO_SETS, 'guard-check', files={'guard.yaml': text})
                self.assertEqual(code, 1)
                self.assertIn('충돌 방지 설정을 쓸 수 없습니다', err)
        self.assertEqual(run_tool(TWO_SETS, 'guard-check', files={'guard.yaml': 'clearance: 15\nstop_clearance: 15\n' + GUARD})[0], 0)

    def test_no_file(self):
        code, _, err = run_tool(TWO_SETS, 'guard-check', '--guard-file', '/nonexistent/guard.yaml')
        self.assertEqual(code, 1)
        self.assertIn('not found', err)



class SameModelCameras(unittest.TestCase):
    """Two cameras of one model share a by-id name; ./omx ports must still list both (by USB port)."""

    def test_twins_listed_by_port_others_by_id(self):
        real = {
            '/i/usb-Laptop_Cam-video-index0': '/dev/video0',
            '/i/usb-Jieli_USB_Composite_Device-video-index0': '/dev/video8',  # udev kept one of the two
            '/p/pci-0-usb-0:11:1.0-video-index0': '/dev/video0',
            '/p/pci-0-usb-0:8.3:1.0-video-index0': '/dev/video4',
            '/p/pci-0-usb-0:7.3:1.0-video-index0': '/dev/video8',
            '/p/pci-0-usbv2-0:7.3:1.0-video-index0': '/dev/video8',
        }
        models = {'/dev/video0': 'Laptop', '/dev/video4': 'HCAM0', '/dev/video8': 'HCAM0'}
        out = camera_devices(
            by_id=[k for k in real if k.startswith('/i/')], by_path=[k for k in real if k.startswith('/p/')],
            realpath=real.get, model=models.get)
        links = [link for link, _ in out]
        self.assertEqual(links, ['/i/usb-Laptop_Cam-video-index0',
                                 '/p/pci-0-usb-0:8.3:1.0-video-index0',
                                 '/p/pci-0-usb-0:7.3:1.0-video-index0'])
        self.assertIn('USB 포트 0:8.3', out[1][1])

if __name__ == '__main__':
    unittest.main()
