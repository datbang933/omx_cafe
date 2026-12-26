#!/usr/bin/env python3
"""Camera settings from configs/sets.yaml: start arguments, applying controls, reading them back.

Runs inside the robot container. A camera entry looks like:

    cameras:
      top:
        device: /dev/v4l/by-id/<camera>-video-index0
        format: MJPG          # or YUYV
        width: 640
        height: 480
        fps: 30
        controls:             # V4L2 control names, as v4l2-ctl --list-ctrls shows them
          auto_exposure: 1
          exposure_time_absolute: 150
          focus_automatic_continuous: unsupported

A setting that is missing, 0 or 미정 is not decided yet and is left to the
camera. A control marked unsupported is not applied and is reported apart
from controls that failed.
"""
import argparse
import os
import re
import subprocess
import sys
import time

import yaml

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SETS_FILE = os.path.join(REPO, 'configs', 'sets.yaml')
PIXEL_FORMATS = {'MJPG': 'mjpeg2rgb', 'YUYV': 'yuyv2rgb'}
# The upstream camera launch starts from this file; undecided settings keep its values.
BASE_PARAMS = '/opt/ros/jazzy/share/usb_cam/config/params_1.yaml'
UNSUPPORTED = 'unsupported'
UNDECIDED = (None, '', 0, '미정')
IMAGE_WAIT = 10.0
# A camera node just started sets the format a moment later; until then the camera reports its own
# default (1920x1080). Settings that differ are applied and read again for this long.
SETTLE_WAIT = 5.0
SETTLE_STEP = 0.5


class Camera:

    def __init__(self, name, entry):
        if isinstance(entry, str):
            entry = {'device': entry}
        if not isinstance(entry, dict) or not entry.get('device'):
            raise ValueError(f'카메라 {name}: device 가 없습니다.')
        self.name = name
        self.device = str(entry['device'])
        self.format = self._decided(entry.get('format'))
        if self.format is not None:
            self.format = str(self.format).upper()
            if self.format not in PIXEL_FORMATS:
                raise ValueError(f'카메라 {name}: format 은 {", ".join(PIXEL_FORMATS)} 중 하나여야 합니다: {self.format}')
        self.width = self._number(name, 'width', entry.get('width'), int)
        self.height = self._number(name, 'height', entry.get('height'), int)
        self.fps = self._number(name, 'fps', entry.get('fps'), float)
        controls = entry.get('controls') or {}
        if not isinstance(controls, dict):
            raise ValueError(f'카메라 {name}: controls 는 이름: 값 목록이어야 합니다.')
        self.controls, self.unsupported = {}, []
        for key, value in controls.items():
            if str(value).strip().lower() == UNSUPPORTED:
                self.unsupported.append(str(key))
            elif value is None or str(value).strip() in ('', '미정'):
                continue
            else:
                try:
                    self.controls[str(key)] = int(value)
                except (TypeError, ValueError):
                    raise ValueError(f'카메라 {name}: controls.{key} 는 정수나 unsupported 여야 합니다: {value}') from None

    @staticmethod
    def _decided(value):
        return None if value in UNDECIDED else value

    @staticmethod
    def _number(name, key, value, kind):
        if value in UNDECIDED:
            return None
        try:
            number = kind(value)
        except (TypeError, ValueError):
            raise ValueError(f'카메라 {name}: {key} 는 수여야 합니다: {value}') from None
        if number <= 0 and key in ('width', 'height', 'fps'):
            raise ValueError(f'카메라 {name}: {key} 는 0보다 커야 합니다: {value}')
        return number

    def undecided(self):
        names = [k for k, v in (('format', self.format), ('width', self.width),
                                ('height', self.height), ('fps', self.fps)) if v is None]
        return names

    def ros_args(self, base_params=BASE_PARAMS):
        """usb_cam_node_exe arguments for this camera."""
        args = ['--ros-args']
        if base_params and os.path.isfile(base_params):
            args += ['--params-file', base_params]
        # by-id/by-path links are relative (../../videoN); usb_cam resolves them wrongly, so pass the real device.
        args += ['-p', f'video_device:={os.path.realpath(self.device)}', '-p', f'camera_name:={self.name}',
                '-p', f'frame_id:={self.name}',
                '-r', f'image_raw:=/{self.name}/image_raw',
                '-r', f'image_raw/compressed:=/{self.name}/image_raw/compressed',
                '-r', f'image_raw/compressedDepth:=/{self.name}/image_raw/compressedDepth',
                '-r', f'image_raw/theora:=/{self.name}/image_raw/theora',
                '-r', f'camera_info:=/{self.name}/camera_info',
                '-r', f'__node:={self.name}_camera']
        if self.format is not None:
            args += ['-p', f'pixel_format:={PIXEL_FORMATS[self.format]}']
        if self.width is not None:
            args += ['-p', f'image_width:={self.width}']
        if self.height is not None:
            args += ['-p', f'image_height:={self.height}']
        if self.fps is not None:
            args += ['-p', f'framerate:={self.fps}']
        return args


def load(path=SETS_FILE):
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    cameras = data.get('cameras') or {}
    if not isinstance(cameras, dict):
        raise ValueError('configs/sets.yaml 의 cameras 는 이름: 설정 목록이어야 합니다.')
    return {name: Camera(name, entry) for name, entry in cameras.items()}


def parse_format(text):
    """(pixel format, width, height) from v4l2-ctl --get-fmt-video."""
    pixel = re.search(r"Pixel Format\s*:\s*'(\w+)'", text)
    size = re.search(r'Width/Height\s*:\s*(\d+)\s*/\s*(\d+)', text)
    return (pixel.group(1) if pixel else None,
            int(size.group(1)) if size else None, int(size.group(2)) if size else None)


def parse_fps(text):
    """Frames per second from v4l2-ctl --get-parm."""
    match = re.search(r'Frames per second\s*:\s*([0-9.]+)', text)
    return float(match.group(1)) if match else None


def parse_controls(text):
    """{name: value} from v4l2-ctl --get-ctrl=a,b."""
    return {m.group(1): int(m.group(2)) for m in re.finditer(r'^(\w+):\s*(-?\d+)', text, re.M)}


def compare(camera, fmt, fps, controls):
    """Problems between the settings and what the camera reports, as text lines."""
    problems = []
    pixel, width, height = fmt
    if camera.format is not None and pixel != camera.format:
        problems.append(f'format {pixel} (설정 {camera.format})')
    if camera.width is not None and width != camera.width:
        problems.append(f'width {width} (설정 {camera.width})')
    if camera.height is not None and height != camera.height:
        problems.append(f'height {height} (설정 {camera.height})')
    if camera.fps is not None and (fps is None or abs(fps - camera.fps) > 0.01):
        problems.append(f'fps {fps} (설정 {camera.fps:g})')
    for name, value in camera.controls.items():
        if controls.get(name) != value:
            problems.append(f'{name} {controls.get(name)} (설정 {value})')
    return problems


def v4l2(device, *args):
    result = subprocess.run(['v4l2-ctl', '-d', device, *args], capture_output=True, text=True)
    return result.returncode, result.stdout + result.stderr


def apply_and_read(camera):
    """(controls that could not be applied, settings that read back differently), as text lines."""
    failed = []
    for name, value in camera.controls.items():
        code, out = v4l2(camera.device, f'--set-ctrl={name}={value}')
        if code != 0:
            failed.append(f'{name}={value}: {out.strip().splitlines()[-1] if out.strip() else code}')
    _, fmt = v4l2(camera.device, '--get-fmt-video')
    _, parm = v4l2(camera.device, '--get-parm')
    controls = {}
    if camera.controls:
        _, out = v4l2(camera.device, '--get-ctrl=' + ','.join(camera.controls))
        controls = parse_controls(out)
    return failed, compare(camera, parse_format(fmt), parse_fps(parm), controls)


def settle(camera, wait=SETTLE_WAIT, step=SETTLE_STEP):
    """apply_and_read until nothing differs or wait seconds have passed. Returns the last result."""
    end = time.monotonic() + wait
    while True:
        failed, problems = apply_and_read(camera)
        if not (failed or problems) or time.monotonic() >= end:
            return failed, problems
        time.sleep(step)


def cmd_check(camera):
    """Apply the controls, read every setting back and wait for an image. Exit 1 on any problem.

    Read again after the image: before it, the camera may still show the format of an earlier run."""
    failed, problems = settle(camera)
    image = wait_image(camera.name)
    if image and not (failed or problems):
        failed, problems = settle(camera)
    if camera.unsupported:
        print(f'  카메라 {camera.name}: 지원하지 않는 항목(적용하지 않음): {", ".join(camera.unsupported)}')
    if camera.undecided():
        print(f'  카메라 {camera.name}: 아직 정하지 않은 값은 카메라 기본값으로 둡니다: {", ".join(camera.undecided())}')
    if failed:
        print(f'  카메라 {camera.name}: 적용하지 못한 항목: {"; ".join(failed)}', file=sys.stderr)
    if problems:
        print(f'  카메라 {camera.name}: 다시 읽은 값이 설정과 다릅니다: {"; ".join(problems)}', file=sys.stderr)
    if not image:
        print(f'  카메라 {camera.name}: {IMAGE_WAIT:.0f}초 안에 영상이 오지 않았습니다.', file=sys.stderr)
        return 1
    return 1 if failed or problems else 0


def wait_image(name):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    rclpy.init()
    node = rclpy.create_node(f'{name}_camera_check')
    got = []
    node.create_subscription(
        CompressedImage, f'/{name}/image_raw/compressed', lambda m: got.append(1), qos_profile_sensor_data)
    end = time.monotonic() + IMAGE_WAIT
    while not got and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()
    return bool(got)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--file', default=SETS_FILE)
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('list')
    sub.add_parser('ros-args').add_argument('name')
    sub.add_parser('check').add_argument('name')
    args = parser.parse_args()
    try:
        cameras = load(args.file)
    except (OSError, ValueError) as error:
        print(error, file=sys.stderr)
        return 1
    if args.command == 'list':
        for camera in cameras.values():
            print(camera.name, camera.device)
        return 0
    if args.name not in cameras:
        print(f'카메라 {args.name} 이(가) configs/sets.yaml 에 없습니다.', file=sys.stderr)
        return 1
    if args.command == 'ros-args':
        print(' '.join(cameras[args.name].ros_args()))
        return 0
    return cmd_check(cameras[args.name])


if __name__ == '__main__':
    sys.exit(main())
