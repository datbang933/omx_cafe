#!/usr/bin/env python3
"""omx_dual와 LeRobot 데이터셋·정책 사이의 순수 로직.

관절 순서는 scripts/dual_arm.py 의 DUAL_JOINTS(왼팔 6 + 오른팔 6)를 그대로 쓴다.
LeRobot·torch 없이 불러올 수 있어야 한다(단위 시험과 ROS 노드가 함께 쓴다).
"""

from __future__ import annotations

import math
import os
import sys
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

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
TASKS: dict[str, str] = {
    'T1': 'fold the towel in half with both arms',
    'T2': 'fold the towel in half with both arms, then fold it in thirds',
}


@dataclass(frozen=True)
class Preset:
    """lerobot-train 정책 설정의 출발값. 12 GB GPU(RTX 5070 Ti Laptop)에서 고른 값이다."""

    policy_type: str
    batch_size: int
    steps: int
    extra: tuple[str, ...] = ()
    pretrained: str | None = None


PRESETS: dict[str, Preset] = {
    # 모방학습 기준선. 한 팔 체험(single-arm-il)과 같은 chunk 50.
    'act': Preset('act', batch_size=16, steps=60000, extra=(
        '--policy.chunk_size=50', '--policy.n_action_steps=50')),
    # 확산 정책. ACT와 같은 데이터에서 비교하는 대안(PLAN.md 4단계 대안).
    'diffusion': Preset('diffusion', batch_size=16, steps=80000),
    # VLA. 사전학습 SmolVLA(약 450M)를 미세조정한다. 12 GB에서 batch 16이 들어간다(실측으로 다시 정한다).
    'smolvla': Preset('smolvla', batch_size=16, steps=30000, pretrained='lerobot/smolvla_base', extra=(
        '--policy.chunk_size=50', '--policy.n_action_steps=50')),
}


def dual_feature_names() -> list[str]:
    """데이터셋 state/action 벡터의 성분 이름. Cyclo 변환 결과의 순서와 같아야 한다."""
    return list(DUAL_JOINTS)


def check_feature_names(names: Sequence[str], key: str) -> None:
    """데이터셋 메타의 성분 이름이 DUAL_JOINTS 순서와 같은지 본다. 다르면 학습하지 않는다."""
    names = list(names)
    expected = dual_feature_names()
    if names == expected:
        return
    # Cyclo가 접두어 없이 팔별 묶음으로 적는 경우: joint1..gripper_joint_1 두 번.
    if names == list(JOINTS) * 2:
        return
    raise ValueError(f'{key}의 성분 이름이 omx_dual 순서와 다릅니다.\n  받음: {names}\n  기대: {expected}')


def observation_state(
    left: tuple[Sequence[str], Sequence[float]],
    right: tuple[Sequence[str], Sequence[float]],
) -> list[float]:
    """두 팔의 JointState(이름, 값)를 12차원 관측 상태로 만든다."""
    return order_arm_values(left[0], left[1], arm='left') + order_arm_values(right[0], right[1], arm='right')


def split_action(action: Sequence[float]) -> dict[str, list[float]]:
    """12차원 행동을 팔별 6개 관절 목표로 나눈다. 수가 아니거나 유한하지 않으면 거부한다."""
    values = [float(v) for v in action]
    if len(values) != DOF:
        raise ValueError(f'행동 차원이 {DOF}가 아니라 {len(values)}입니다.')
    bad = [DUAL_JOINTS[i] for i, v in enumerate(values) if not math.isfinite(v)]
    if bad:
        raise ValueError(f'유한하지 않은 행동 값: {", ".join(bad)}')
    n = len(JOINTS)
    return {arm: values[i * n:(i + 1) * n] for i, arm in enumerate(ARMS)}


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
    if p.pretrained:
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


def image_keys_for(features: Mapping[str, object]) -> list[str]:
    """데이터셋 특징 중 카메라 키. top, side 순서. Cyclo 형식(rgb.)을 먼저 찾는다."""
    out = []
    for c in CAMERAS:
        for key in (IMAGE_KEYS[c], LEGACY_IMAGE_KEYS[c]):
            if key in features:
                out.append(key)
                break
    return out
