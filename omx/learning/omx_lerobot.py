#!/usr/bin/env python3
"""OMX(한 팔 omx_<세트> 또는 양팔 omx_dual)와 LeRobot 데이터셋·정책 사이의 순수 로직.

양팔 관절 순서는 scripts/dual_arm.py 의 DUAL_JOINTS(왼팔 6 + 오른팔 6)를 그대로 쓴다.
한 팔은 Cyclo 한 팔 설정(scripts/config_tool.py cyclo_config)처럼 joint1..gripper_joint_1 6개다.
세트 이름과 카메라 이름은 코드에 박지 않고 configs/sets.yaml(없으면 sets.example.yaml)을 따른다.
LeRobot·torch 없이 불러올 수 있어야 한다(단위 시험과 ROS 노드가 함께 쓴다).
"""

from __future__ import annotations

import math
import os
import sys
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field

_REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if os.path.join(_REPO, 'scripts') not in sys.path:
    sys.path.insert(0, os.path.join(_REPO, 'scripts'))

from dual_arm import ARMS, CAMERAS, DUAL_JOINTS, JOINTS, order_arm_values  # noqa: E402

STATE_KEY = 'observation.state'
ACTION_KEY = 'action'
# Cyclo 변환기(to_lerobot_v30)가 쓰는 카메라 키. 예전 형식(observation.images.<카메라>)도 받는다.
IMAGE_KEYS: dict[str, str] = {cam: f'observation.images.rgb.{cam}' for cam in CAMERAS}
LEGACY_IMAGE_KEYS: dict[str, str] = {cam: f'observation.images.{cam}' for cam in CAMERAS}
ROBOT_IMAGE_KEYS: frozenset[str] = frozenset(IMAGE_KEYS.values()) | frozenset(LEGACY_IMAGE_KEYS.values())
DOF = len(DUAL_JOINTS)  # 12

# 과제 지시문. VLA는 이 문장을 언어 입력으로 받는다. 녹화(Cyclo Task Instruction)와 같게 쓴다.
# T1, T2는 양팔(omx_dual), ICE는 한 팔. ICE 문장은 기획안 D7(2026-12-19, 아직 사용자 결정 전)이다.
TASKS: dict[str, str] = {
    'T1': 'fold the towel in half with both arms',
    'T2': 'fold the towel in half with both arms, then fold it in thirds',
    'ICE': 'put the ice in the cup',
}
# 한 팔 과제. make_synthetic_dataset.py가 이 과제면 한 팔 데이터셋을 만든다.
SINGLE_ARM_TASKS: frozenset[str] = frozenset({'ICE'})

DUAL_ROBOT_TYPE = 'omx_dual'
SETS_FILE = os.path.join(_REPO, 'configs', 'sets.yaml')
SETS_EXAMPLE_FILE = os.path.join(_REPO, 'configs', 'sets.example.yaml')


@dataclass(frozen=True)
class Layout:
    """데이터셋 하나가 담는 팔과 카메라. state/action 벡터는 arms 순서로 팔마다 JOINTS 6개."""

    robot_type: str
    # 접두어를 붙인 성분 이름에 쓰는 팔 이름. 한 팔이면 세트 이름(sets.yaml), 양팔이면 left/right.
    arms: tuple[str, ...]
    cameras: tuple[str, ...]

    @property
    def dof(self) -> int:
        return len(self.arms) * len(JOINTS)

    def feature_names(self) -> list[str]:
        """접두어를 붙인 성분 이름(<팔>_<관절>)."""
        return [f'{arm}_{joint}' for arm in self.arms for joint in JOINTS]

    def accepted_names(self) -> list[list[str]]:
        """받아들이는 성분 이름 목록. Cyclo는 접두어 없이 팔별 joint_names를 이어 적는다."""
        return [self.feature_names(), list(JOINTS) * len(self.arms)]

    def image_keys(self) -> dict[str, str]:
        return {cam: f'observation.images.rgb.{cam}' for cam in self.cameras}

    def robot_image_keys(self) -> frozenset[str]:
        """로봇 카메라의 데이터셋·모델 키. Cyclo 형식(rgb.)과 예전 형식(observation.images.<카메라>) 모두."""
        return frozenset(f'observation.images.rgb.{c}' for c in self.cameras) | frozenset(
            f'observation.images.{c}' for c in self.cameras)

    def gripper_indices(self) -> list[int]:
        return [i for i, n in enumerate(self.feature_names()) if 'gripper' in n]

    def arm_joint_indices(self) -> list[int]:
        """그리퍼를 뺀 팔 관절 성분의 위치."""
        return [i for i, n in enumerate(self.feature_names()) if 'gripper' not in n]


DUAL_LAYOUT = Layout(DUAL_ROBOT_TYPE, tuple(ARMS), tuple(CAMERAS))


def single_layout(set_name: str, cameras: Sequence[str]) -> Layout:
    """한 팔 세트의 Layout. robot_type은 Cyclo 한 팔 설정과 같은 omx_<세트>."""
    if not set_name or not isinstance(set_name, str):
        raise ValueError('세트 이름이 비어 있습니다.')
    cams = tuple(cameras)
    if not cams:
        raise ValueError('카메라가 하나도 없습니다.')
    return Layout(f'omx_{set_name}', (set_name,), cams)


@dataclass(frozen=True)
class SetsInfo:
    """configs/sets.yaml에서 학습에 필요한 것만: 세트 이름과 카메라 이름(파일에 적힌 순서)."""

    path: str
    sets: tuple[str, ...]
    cameras: tuple[str, ...] = field(default=())


def load_sets(path: str | None = None) -> SetsInfo:
    """sets.yaml을 읽는다. path가 없으면 configs/sets.yaml, 그것도 없으면 sets.example.yaml."""
    import yaml

    if path is None:
        path = SETS_FILE if os.path.isfile(SETS_FILE) else SETS_EXAMPLE_FILE
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    sets = data.get('sets') if isinstance(data, dict) else None
    if not isinstance(sets, dict) or not sets:
        raise ValueError(f'{path}에 세트가 없습니다.')
    cams = data.get('cameras') or {}
    if not isinstance(cams, dict):
        raise ValueError(f'{path}의 cameras가 이름: 설정 형식이 아닙니다.')
    return SetsInfo(path, tuple(str(s) for s in sets), tuple(str(c) for c in cams))


def _state_dim(info: Mapping[str, object]) -> int:
    feats = info.get('features') or {}
    state = feats.get(STATE_KEY) if isinstance(feats, Mapping) else None
    if not isinstance(state, Mapping):
        raise ValueError(f'데이터셋에 {STATE_KEY}가 없습니다.')
    shape = list(state.get('shape') or [])
    return int(shape[0]) if shape else len(state.get('names') or [])


def layout_for_dataset(info: Mapping[str, object], sets: SetsInfo, set_name: str | None = None) -> Layout:
    """데이터셋 meta/info.json에 맞는 Layout. 차원 12나 robot_type omx_dual이면 양팔, 6이면 한 팔.

    한 팔 세트 이름은 set_name(인자) > robot_type omx_<세트> > sets.yaml에 세트가 하나뿐일 때 그 세트 순으로 정한다.
    한 팔 카메라는 sets.yaml의 cameras 이름을 쓴다.
    """
    dim = _state_dim(info)
    robot_type = str(info.get('robot_type') or '')
    if robot_type == DUAL_ROBOT_TYPE or dim == DUAL_LAYOUT.dof:
        if set_name:
            raise ValueError(f'양팔 데이터셋(robot_type {robot_type}, {dim}차원)에는 --set을 쓰지 않습니다.')
        return DUAL_LAYOUT
    if dim != len(JOINTS):
        raise ValueError(f'{STATE_KEY} 차원 {dim}은 한 팔({len(JOINTS)})도 양팔({DUAL_LAYOUT.dof})도 아닙니다.')
    if not set_name:
        from_type = robot_type[len('omx_'):] if robot_type.startswith('omx_') else ''
        if from_type in sets.sets:
            set_name = from_type
        elif len(sets.sets) == 1:
            set_name = sets.sets[0]
        else:
            raise ValueError(f'한 팔 데이터셋(robot_type {robot_type or "없음"})의 세트를 정할 수 없습니다. '
                             f'--set으로 고르세요({", ".join(sets.sets)}, {sets.path}).')
    elif set_name not in sets.sets:
        raise ValueError(f'세트 {set_name}이(가) {sets.path}에 없습니다({", ".join(sets.sets)}).')
    return single_layout(set_name, sets.cameras)


def layout_for_dim(dim: int, robot_type: str = '', set_name: str | None = None,
                   sets_file: str | None = None) -> Layout:
    """행동(또는 상태) 차원으로 Layout을 정한다. 12(또는 robot_type omx_dual)면 양팔, 6이면 한 팔.

    sets.yaml은 한 팔일 때만 읽는다(양팔 경로는 sets.yaml과 상관없이 그대로 돈다).
    모델 폴더처럼 데이터셋 info.json이 없을 때(export_cyclo.py) 쓴다.
    """
    info = {'robot_type': robot_type, 'features': {STATE_KEY: {'shape': [int(dim)]}}}
    return dataset_layout(info, set_name, sets_file)


def dataset_layout(info: Mapping[str, object], set_name: str | None = None,
                   sets_file: str | None = None) -> Layout:
    """layout_for_dataset과 같다. 다만 sets.yaml은 한 팔 데이터셋일 때만 읽는다."""
    if _state_dim(info) == len(JOINTS) and str(info.get('robot_type') or '') != DUAL_ROBOT_TYPE:
        return layout_for_dataset(info, load_sets(sets_file), set_name)
    return layout_for_dataset(info, SetsInfo('(양팔이라 읽지 않음)', ()), set_name)


@dataclass(frozen=True)
class Preset:
    """lerobot-train 정책 설정의 출발값. 12 GB GPU(RTX 5070 Ti Laptop)에서 고른 값이다."""

    policy_type: str
    batch_size: int
    steps: int
    extra: tuple[str, ...] = ()
    pretrained: str | None = None
    # 'path': --policy.path=<사전학습>(체크포인트 설정을 그대로 씀, SmolVLA).
    # 'pretrained_path': --policy.type=<종류> --policy.pretrained_path=<사전학습>(설정은 데이터셋에서, 가중치만 불러옴).
    #   LeRobot docs/source/pi05.mdx의 미세조정 예와 같은 방식.
    pretrained_arg: str = 'path'
    # Cyclo manifest.yaml의 requires_instruction. 데이터셋에 과제 문장이 있어야 한다.
    requires_instruction: bool = False


PRESETS: dict[str, Preset] = {
    # 모방학습 기준선. 한 팔 체험(single-arm-il)과 같은 chunk 50.
    'act': Preset('act', batch_size=16, steps=60000, extra=(
        '--policy.chunk_size=50', '--policy.n_action_steps=50')),
    # 확산 정책. ACT와 같은 데이터에서 비교하는 대안(PLAN.md 4단계 대안).
    'diffusion': Preset('diffusion', batch_size=16, steps=80000),
    # VLA. 사전학습 SmolVLA(약 450M)를 미세조정한다. 12 GB에서 batch 16이 들어간다(실측으로 다시 정한다).
    'smolvla': Preset('smolvla', batch_size=16, steps=30000, pretrained='lerobot/smolvla_base', extra=(
        '--policy.chunk_size=50', '--policy.n_action_steps=50'), requires_instruction=True),
    # VLA π0.5. 사전학습 lerobot/pi05_base(LeRobot 0.6.1 docs/source/pi05.mdx, policies/pretrained.py의 base_model)를
    # 미세조정한다. 메모리 절약: gradient checkpointing + bfloat16(둘 다 PI05Config에 있는 인자).
    # 12 GB에서는 들어가지 않을 것으로 본다(기획 0절). 배치 32·3만 스텝은 LeRobot 문서 예(batch 32)와
    # PI05Config.scheduler_decay_steps(30,000)에 맞춘 출발값이다. 학습할 GPU(Thor 등)에서 재고 다시 정한다.
    'pi05': Preset('pi05', batch_size=32, steps=30000, pretrained='lerobot/pi05_base', pretrained_arg='pretrained_path',
                   extra=('--policy.gradient_checkpointing=true', '--policy.dtype=bfloat16',
                          '--policy.chunk_size=50', '--policy.n_action_steps=50'),
                   requires_instruction=True),
}


def dual_feature_names() -> list[str]:
    """데이터셋 state/action 벡터의 성분 이름. Cyclo 변환 결과의 순서와 같아야 한다."""
    return list(DUAL_JOINTS)


def check_feature_names(names: Sequence[str], key: str, layout: Layout = DUAL_LAYOUT) -> None:
    """데이터셋 메타의 성분 이름이 layout 순서(기본 양팔 DUAL_JOINTS)와 같은지 본다. 다르면 학습하지 않는다."""
    names = list(names)
    # Cyclo가 접두어 없이 팔별 묶음으로 적는 경우도 받는다: joint1..gripper_joint_1을 팔 수만큼.
    if any(names == ok for ok in layout.accepted_names()):
        return
    raise ValueError(f'{key}의 성분 이름이 {layout.robot_type} 순서와 다릅니다.\n'
                     f'  받음: {names}\n  기대: {layout.feature_names()} 또는 {list(JOINTS) * len(layout.arms)}')


def observation_state(
    left: tuple[Sequence[str], Sequence[float]],
    right: tuple[Sequence[str], Sequence[float]],
) -> list[float]:
    """두 팔의 JointState(이름, 값)를 12차원 관측 상태로 만든다."""
    return order_arm_values(left[0], left[1], arm='left') + order_arm_values(right[0], right[1], arm='right')


def split_action(action: Sequence[float], layout: Layout = DUAL_LAYOUT) -> dict[str, list[float]]:
    """행동 벡터(양팔 12, 한 팔 6)를 팔별 6개 관절 목표로 나눈다. 수가 아니거나 유한하지 않으면 거부한다."""
    values = [float(v) for v in action]
    if len(values) != layout.dof:
        raise ValueError(f'행동 차원이 {layout.dof}가 아니라 {len(values)}입니다.')
    names = layout.feature_names()
    bad = [names[i] for i, v in enumerate(values) if not math.isfinite(v)]
    if bad:
        raise ValueError(f'유한하지 않은 행동 값: {", ".join(bad)}')
    n = len(JOINTS)
    return {arm: values[i * n:(i + 1) * n] for i, arm in enumerate(layout.arms)}


def train_command(
    preset_name: str,
    dataset_root: str,
    output_dir: str,
    *,
    repo_id: str = 'local/omx_dual',
    steps: int | None = None,
    batch_size: int | None = None,
    extra: Sequence[str] = (),
    wandb: bool = False,
) -> list[str]:
    """lerobot-train 명령 인자를 만든다."""
    if preset_name not in PRESETS:
        raise ValueError(f'알 수 없는 정책: {preset_name} (허용: {", ".join(PRESETS)})')
    p = PRESETS[preset_name]
    cmd = ['lerobot-train', f'--dataset.repo_id={repo_id}', f'--dataset.root={dataset_root}']
    if p.pretrained and p.pretrained_arg == 'pretrained_path':
        cmd += [f'--policy.type={p.policy_type}', f'--policy.pretrained_path={p.pretrained}']
    elif p.pretrained:
        cmd.append(f'--policy.path={p.pretrained}')
    else:
        cmd.append(f'--policy.type={p.policy_type}')
    cmd += [
        '--policy.device=cuda', '--policy.push_to_hub=false', f'--wandb.enable={str(wandb).lower()}',
        f'--batch_size={batch_size or p.batch_size}', f'--steps={steps or p.steps}',
        '--save_freq=5000', '--log_freq=200',
        f'--output_dir={output_dir}', f'--job_name={os.path.basename(output_dir.rstrip("/"))}',
    ]
    cmd += list(p.extra) + list(extra)
    return cmd


def image_keys_for(features: Mapping[str, object], cameras: Sequence[str] = CAMERAS) -> list[str]:
    """데이터셋 특징 중 카메라 키. cameras 순서(기본 양팔 top, side). Cyclo 형식(rgb.)을 먼저 찾는다."""
    out = []
    for c in cameras:
        for key in (f'observation.images.rgb.{c}', f'observation.images.{c}'):
            if key in features:
                out.append(key)
                break
    return out
