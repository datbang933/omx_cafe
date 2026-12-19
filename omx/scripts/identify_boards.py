#!/usr/bin/env python3
"""Find which OpenRB-150 board is which arm and write configs/sets.yaml.

Runs inside the robot container while no robot program is running.
Sends only DYNAMIXEL READ instructions. Never writes to a motor.
"""
import argparse
import glob
import os
import re
import select
import sys
import termios
import time

import yaml

from config_tool import CAMERA_ROLES

BOARDS = '/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_*'
CAMERAS = '/dev/v4l/by-id/*-video-index0'
CAMERA_PATHS = '/dev/v4l/by-path/*-video-index0'
LEADER_IDS = range(1, 7)
FOLLOWER_IDS = range(11, 17)
POSITION = (132, 4)
MOVED = 0.08  # rad


def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def open_port(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = 0
    a[1] = 0
    a[2] = termios.CS8 | termios.CLOCAL | termios.CREAD
    a[3] = 0
    a[4] = termios.B1000000
    a[5] = termios.B1000000
    a[6][termios.VMIN] = 0
    a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def read_register(fd, dxl_id, address, length, timeout=0.05):
    body = bytes([0xFF, 0xFF, 0xFD, 0x00, dxl_id, 7, 0, 0x02,
                  address & 0xFF, address >> 8, length & 0xFF, length >> 8])
    crc = crc16(body)
    termios.tcflush(fd, termios.TCIFLUSH)
    os.write(fd, body + bytes([crc & 0xFF, crc >> 8]))
    want = 11 + length
    buf = b''
    end = time.monotonic() + timeout
    while len(buf) < want:
        left = end - time.monotonic()
        if left <= 0:
            return None
        ready, _, _ = select.select([fd], [], [], left)
        if ready:
            buf += os.read(fd, 64)
            start = buf.find(b'\xff\xff\xfd\x00')
            if start > 0:
                buf = buf[start:]
    packet = buf[:want]
    if packet[:4] != b'\xff\xff\xfd\x00' or packet[4] != dxl_id or packet[7] != 0x55:
        return None
    if crc16(packet[:-2]) != (packet[-2] | packet[-1] << 8):
        return None
    return int.from_bytes(packet[9:9 + length], 'little', signed=True)


def positions(port, ids):
    """Joint angles (rad) of the motors that answer on one board."""
    fd = open_port(port)
    try:
        result = {}
        for dxl_id in ids:
            raw = read_register(fd, dxl_id, *POSITION)
            if raw is not None:
                result[dxl_id] = (raw - 2048) * 0.0015339808
        return result
    finally:
        os.close(fd)


def classify(ports):
    leaders, followers = [], []
    for port in ports:
        if len(positions(port, LEADER_IDS)) >= 5:
            leaders.append(port)
        elif len(positions(port, FOLLOWER_IDS)) >= 5:
            followers.append(port)
        else:
            print(f'  응답 없음: {os.path.basename(port)} (전원과 케이블을 확인하세요)')
    return leaders, followers


def moved_board(ports, ids, before):
    best, best_change = None, 0.0
    for port in ports:
        now = positions(port, ids)
        change = max(
            (abs(now[i] - before[port][i]) for i in now if i in before[port]), default=0.0)
        if change > best_change:
            best, best_change = port, change
    return best if best_change >= MOVED else None


def pair_sets(names, leaders, followers):
    sets = {}
    leaders, followers = list(leaders), list(followers)
    for index, name in enumerate(names):
        if len(leaders) == 1 and len(followers) == 1 and index == len(names) - 1:
            sets[name] = (leaders[0], followers[0])
            break
        while True:
            before_l = {p: positions(p, LEADER_IDS) for p in leaders}
            before_f = {p: positions(p, FOLLOWER_IDS) for p in followers}
            input(f"\n'{name}' 세트의 리더와 팔로워를 손으로 조금씩 움직인 뒤 Enter를 누르세요. ")
            leader = moved_board(leaders, LEADER_IDS, before_l)
            follower = moved_board(followers, FOLLOWER_IDS, before_f)
            if leader and follower:
                break
            missing = '리더' if not leader else '팔로워'
            print(f'  {missing}가 움직인 것을 찾지 못했습니다. 관절을 더 크게 움직여 주세요.')
        sets[name] = (leader, follower)
        leaders.remove(leader)
        followers.remove(follower)
        print(f"  '{name}' 세트를 찾았습니다.")
    return sets


def camera_devices(by_id=None, by_path=None, realpath=os.path.realpath, model=None):
    """One (link, label) per physical camera, in device order.

    Cameras of the same model often share one by-id name (no serial number), so
    udev keeps a single by-id link and the other cameras vanish from that list.
    A camera whose model appears more than once is therefore named by its by-path
    link (the USB port), which stays valid while it stays in the same port.
    Other cameras keep their by-id link.
    """
    by_id = sorted(glob.glob(CAMERAS)) if by_id is None else by_id
    by_path = sorted(glob.glob(CAMERA_PATHS)) if by_path is None else by_path
    model = model or _camera_model
    id_of = {realpath(link): link for link in by_id}
    path_of = {}
    for link in by_path:
        if '-usbv2-' not in os.path.basename(link):  # the same port under a second name
            path_of.setdefault(realpath(link), link)
    devs = sorted(set(id_of) | set(path_of), key=lambda d: (len(d), d))
    models = {d: model(d) for d in devs}
    out = []
    for dev in devs:
        twin = sum(1 for m in models.values() if m == models[dev]) > 1
        if dev in id_of and not twin:
            out.append((id_of[dev], os.path.basename(id_of[dev])))
        elif dev in path_of:
            port = os.path.basename(path_of[dev]).split('-usb-')[-1].split(':1.0')[0]
            out.append((path_of[dev], f'{models[dev]} (USB 포트 {port}, {os.path.basename(dev)})'))
        else:
            out.append((id_of[dev], os.path.basename(id_of[dev])))
    return out


def _camera_model(dev):
    try:
        with open(f'/sys/class/video4linux/{os.path.basename(dev)}/name', encoding='utf-8') as f:
            return ' '.join(f.read().split())
    except OSError:
        return os.path.basename(dev)


def choose_cameras():
    entries = camera_devices()
    devices = [link for link, _ in entries]
    cameras = {}
    if not devices:
        return cameras
    print('\n카메라:')
    for number, (_, label) in enumerate(entries, 1):
        print(f'  {number}. {label}')
    for name, role in CAMERA_ROLES:
        answer = input(f'{role}({name})의 번호 (지금 설정을 그대로 두려면 Enter): ').strip()
        if not answer:
            continue
        if not answer.isdigit() or not 1 <= int(answer) <= len(devices):
            sys.exit(f'카메라 번호는 1부터 {len(devices)} 사이여야 합니다.')
        device = devices[int(answer) - 1]
        if device in cameras.values():
            used = next(n for n, d in cameras.items() if d == device)
            sys.exit(f'한 카메라를 {used}와(과) {name}에 함께 쓸 수 없습니다.')
        cameras[name] = device
    return cameras


def merge(old, sets, cameras):
    """New sets and camera devices. A camera role left unanswered keeps its old entry, and so
    does a camera not in CAMERA_ROLES; data_dir and each camera's settings carry over."""
    data = {'sets': {name: {'leader_port': leader, 'follower_port': follower}
                     for name, (leader, follower) in sets.items()}}
    # leader_gripper_map is measured on the leader board, so it follows that board to its new set.
    old_sets = old.get('sets') if isinstance(old.get('sets'), dict) else {}
    map_of = {e.get('leader_port'): e['leader_gripper_map'] for e in old_sets.values()
              if isinstance(e, dict) and 'leader_gripper_map' in e}
    for entry in data['sets'].values():
        if entry['leader_port'] in map_of:
            entry['leader_gripper_map'] = map_of[entry['leader_port']]
    old_cameras = old.get('cameras') if isinstance(old.get('cameras'), dict) else {}
    roles = [name for name, _ in CAMERA_ROLES]
    merged = {}
    for name in roles + [n for n in old_cameras if n not in roles]:
        entry = old_cameras.get(name)
        entry = {'device': entry} if isinstance(entry, str) else dict(entry) if isinstance(entry, dict) else None
        if name in cameras:
            settings = {k: v for k, v in (entry or {}).items() if k != 'device'}
            merged[name] = {'device': cameras[name], **settings}
        elif entry and entry.get('device'):
            # An entry not asked about stays, unless its device was just given to an asked role
            # (an old camera1/camera2 file moving to the role names).
            if name in roles or entry['device'] not in cameras.values():
                merged[name] = entry
    if merged:
        data['cameras'] = merged
    if old.get('data_dir'):
        data['data_dir'] = old['data_dir']
    return data


def read_old(path):
    if not os.path.isfile(path):
        return {}
    try:
        with open(path, encoding='utf-8') as f:
            old = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as error:
        print(f'기존 {os.path.basename(path)}을(를) 읽지 못해 새로 씁니다: {error}')
        return {}
    return old if isinstance(old, dict) else {}


def write(path, sets, cameras):
    old = read_old(path)
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(merge(old, sets, cameras), f, sort_keys=False, default_flow_style=False, allow_unicode=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', required=True)
    args = parser.parse_args()

    ports = sorted(glob.glob(BOARDS))
    if not ports:
        sys.exit('보드가 보이지 않습니다. USB 케이블과 팔로워 12 V 전원을 확인하세요.')
    leaders, followers = classify(ports)
    print(f'리더 {len(leaders)}대, 팔로워 {len(followers)}대를 찾았습니다.')
    count = min(len(leaders), len(followers))
    if count == 0:
        sys.exit('리더와 팔로워가 한 대씩은 있어야 합니다.')

    default = ['left', 'right'][:count] if count <= 2 else [f'set{i + 1}' for i in range(count)]
    answer = input(f'세트 이름 {count}개를 공백으로 구분해 입력하세요 [{" ".join(default)}]: ').split()
    names = answer or default
    if len(names) != count or len(set(names)) != count:
        sys.exit(f'이름은 서로 다른 {count}개여야 합니다.')
    if any(not re.match(r'^[a-z][a-z0-9_]*$', n) or n == 'leader' for n in names):
        sys.exit('이름은 영어 소문자로 시작하고 소문자, 숫자, 밑줄만 쓸 수 있습니다.')

    sets = pair_sets(names, leaders, followers)
    cameras = choose_cameras()
    write(args.out, sets, cameras)
    print(f'\n저장했습니다: {len(sets)}세트, 카메라 {len(cameras)}대')


if __name__ == '__main__':
    main()
