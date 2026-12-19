#!/usr/bin/env python3
"""Read configs/sets.yaml for the omx script. Runs inside the robot container."""
import argparse
import os
import sys

import yaml

REPO = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
DEFAULT_FILE = os.path.join(REPO, 'configs', 'sets.yaml')
GUARD_FILE = os.path.join(REPO, 'configs', 'guard.yaml')
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
# The cameras ./omx ports asks for, as (name in sets.yaml, description shown to the user).
# One arm: one top camera and one wrist camera. Two arms will need one wrist name per set
# (left_wrist, right_wrist); change only this list.
CAMERA_ROLES = (('top', '위에서 내려다보는 카메라'), ('wrist', '그리퍼에 달린 손목 카메라'))


def fail(message):
    print(message, file=sys.stderr)
    sys.exit(1)


def load(path):
    name = os.path.relpath(path, REPO) if path.startswith(REPO + os.sep) else path
    if not os.path.isfile(path):
        fail(f'{name} 이 없습니다. ./omx ports 로 보드를 찾아 만드세요.')
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict) or not isinstance(data.get('sets'), dict) or not data['sets']:
        fail(f'{name} 에 세트가 하나도 없습니다. ./omx ports 로 보드를 찾아 적으세요.')
    return data


def data_dir(data):
    """The data_dir folder, created if missing; fails when it is not set or not writable."""
    value = data.get('data_dir')
    if not isinstance(value, str) or not value.strip():
        fail('configs/sets.yaml 에 data_dir 이 없습니다. 저장소 밖의 데이터 폴더 경로를 적으세요.')
    path = os.path.expanduser(value.strip())
    if not os.path.isabs(path):
        fail(f'data_dir 은 절대 경로여야 합니다: {value}')
    if os.path.realpath(path) == REPO or os.path.realpath(path).startswith(REPO + os.sep):
        fail(f'data_dir 은 저장소 밖이어야 합니다: {value}')
    try:
        os.makedirs(path, exist_ok=True)
    except OSError as error:
        fail(f'data_dir 을 만들 수 없습니다: {value} ({error.strerror})')
    if not os.access(path, os.W_OK | os.X_OK):
        fail(f'data_dir 에 쓸 수 없습니다: {value}')
    return path


def guard_check(path, names):
    """Fail unless the collision guard can run for these sets with this guard.yaml."""
    sys.path.insert(0, os.path.join(REPO, 'omx_collision_guard'))
    from omx_collision_guard.layout import load as load_layout
    try:
        load_layout(path, names)
    except ValueError as error:
        fail(f'충돌 방지 설정을 쓸 수 없습니다: {error}')


def select(data, names):
    unknown = [n for n in names if n not in data['sets']]
    if unknown:
        fail(f'Unknown set: {" ".join(unknown)}. Sets: {" ".join(data["sets"])}')
    return names or list(data['sets'])


def cyclo_config(set_name, cameras):
    """One set as its own robot type. The action topic is the policy topic, not the follower input:
    the policy gate (policy_gate.py --set) checks each target before it reaches the follower, and
    while the leader drives the follower policy_record_relay.py copies its commands there to be recorded.
    """
    sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
    from policy_gate import policy_topic
    robot_type = f'omx_{set_name}'
    images = {
        name: {
            'topic': f'/{name}/image_raw/compressed',
            'msg_type': 'sensor_msgs/msg/CompressedImage',
        }
        for name in (cameras or [name for name, _ in CAMERA_ROLES])
    }
    section = {
        'robot_name': f'OMX {set_name}',
        'urdf_path': 'urdf/omx_f.urdf',
        'observation': {
            'images': images,
            'state': {
                'arm': {
                    'topic': f'/{set_name}/joint_states',
                    'msg_type': 'sensor_msgs/msg/JointState',
                    'joint_names': list(JOINTS),
                },
            },
        },
        'action': {
            'arm': {
                'topic': policy_topic(set_name),
                'msg_type': 'trajectory_msgs/msg/JointTrajectory',
                'joint_names': list(JOINTS),
            },
        },
        'recording': {'extra_topics': ['/tf']},
    }
    return {'orchestrator': {'ros__parameters': {robot_type: section}}}


def cyclo_dual_config(cameras):
    """omx_dual: both followers as one robot type, through the joint name relay (SPEC-300 4.1, 4.2)."""
    sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
    from dual_arm import ARMS, cyclo_dual_config as build
    from dual_relay import EVENTS, action_topic, command_input, state_input, state_output
    # The relay's inputs are recorded too, so each episode can be checked against them.
    extra = ['/tf', EVENTS] + [state_input(a) for a in ARMS] + [command_input(a) for a in ARMS]
    try:
        return build(
            ARMS, list(cameras) or None,
            state_topics={arm: state_output(arm) for arm in ARMS},
            action_topics={arm: action_topic(arm) for arm in ARMS},
            extra_topics=extra)
    except ValueError as error:
        fail(f'omx_dual 설정을 만들 수 없습니다: {error}')


def dual_check(path, set_name=None, sets_file=DEFAULT_FILE):
    """Fail unless configs/dual_arm.yaml can be used by the policy gate and ./omx pose.

    set_name: check it for the one-set gate (policy_gate.py --set) instead of omx_dual.
    """
    sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
    from policy_gate import gate_arms, load_config
    try:
        load_config(path, gate_arms(set_name, sets_file)[0])
    except ValueError as error:
        fail(f'configs/dual_arm.yaml 을 쓸 수 없습니다: {error}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--file', default=DEFAULT_FILE)
    sub = parser.add_subparsers(dest='command', required=True)
    for name in ('sets', 'ports'):
        sub.add_parser(name).add_argument('names', nargs='*')
    sub.add_parser('cameras')
    sub.add_parser('cyclo-config').add_argument('set')
    sub.add_parser('cyclo-dual-config')
    check = sub.add_parser('dual-check')
    check.add_argument('--dual-file', default=os.path.join(REPO, 'configs', 'dual_arm.yaml'))
    check.add_argument('--set', default=None, help='check for the one-set policy gate of this set')
    sub.add_parser('data-dir').add_argument(
        '--raw', action='store_true', help='print the configured path without checking it here')
    guard = sub.add_parser('guard-check')
    guard.add_argument('names', nargs='*')
    guard.add_argument('--guard-file', default=GUARD_FILE)
    args = parser.parse_args()

    data = load(args.file)
    cameras = data.get('cameras') or {}
    if args.command == 'sets':
        print('\n'.join(select(data, args.names)))
    elif args.command == 'ports':
        for name in select(data, args.names):
            entry = data['sets'][name]
            print(name, entry['leader_port'], entry['follower_port'])
    elif args.command == 'cameras':
        for name, entry in cameras.items():
            device = entry.get('device') if isinstance(entry, dict) else entry
            if device:
                print(name, device)
    elif args.command == 'data-dir':
        if args.raw:
            value = data.get('data_dir')
            if not isinstance(value, str) or not value.strip():
                fail('configs/sets.yaml 에 data_dir 이 없습니다.')
            print(value.strip())
        else:
            print(data_dir(data))
    elif args.command == 'guard-check':
        guard_check(args.guard_file, select(data, args.names))
    elif args.command == 'cyclo-dual-config':
        yaml.safe_dump(cyclo_dual_config(cameras), sys.stdout, sort_keys=False, default_flow_style=False)
    elif args.command == 'dual-check':
        if args.set is not None:
            select(data, [args.set])
        dual_check(args.dual_file, args.set, args.file)
    elif args.command == 'cyclo-config':
        select(data, [args.set])
        yaml.safe_dump(
            cyclo_config(args.set, cameras), sys.stdout,
            sort_keys=False, default_flow_style=False)


if __name__ == '__main__':
    main()
