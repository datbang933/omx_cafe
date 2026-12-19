#!/usr/bin/env python3
"""학습한 체크포인트를 Cyclo Intelligence가 추론할 수 있는 형태로 내보낸다.

Cyclo의 LeRobot 실행부는 모델 입력 키 observation.images.<카메라>가 모두 로봇 카메라(top, side)와
맞아야 추론을 시작한다(robot_client/camera_mapping.py). SmolVLA처럼 사전학습 모델의 카메라 이름
(camera1, camera2)에 맞춰 rename_map으로 학습한 체크포인트는 이 키를 되돌려야 한다.
신경망 가중치는 키 이름과 상관없고 카메라 순서만 같으면 되므로, 다음만 바꾼다.

- config.json: 입력 특징의 카메라 키를 되돌리고 쓰지 않는 카메라 키(camera3 등)를 뺀다. 상태 모양을 실제 차원으로 적는다.
- policy_preprocessor.json: 이름 바꾸기 단계의 rename_map을 비운다. 정규화 단계의 특징 키를 되돌린다.
- 정규화 통계(safetensors): 키를 되돌린다.

ACT처럼 이름을 바꾸지 않은 체크포인트는 검사만 하고 그대로 복사한다.
내보낸 뒤 offline_eval.py --seed 로 원본과 같은 행동이 나오는지 비교한다.

    learning/.venv/bin/python learning/export_cyclo.py --model <.../pretrained_model> --output <Cyclo 모델 폴더>/<이름>
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from omx_lerobot import CAMERAS, DOF, ROBOT_IMAGE_KEYS, STATE_KEY  # noqa: E402

IMAGE_PREFIX = 'observation.images.'


def rename_plan(pre: dict) -> dict[str, str]:
    """전처리기에 저장된 rename_map을 거꾸로 해 {학습 키: 로봇 키}를 만든다."""
    plan: dict[str, str] = {}
    for step in pre.get('steps', []):
        if step.get('registry_name') == 'rename_observations_processor':
            for src, dst in (step.get('config', {}).get('rename_map') or {}).items():
                plan[dst] = src
    return plan


def convert_features(features: dict, plan: dict[str, str]) -> dict:
    out = {}
    for key, val in features.items():
        if key.startswith(IMAGE_PREFIX):
            if key in plan:
                out[plan[key]] = val
            elif key in ROBOT_IMAGE_KEYS:
                out[key] = val
            # 학습에 쓰지 않은 카메라 키(camera3, empty_camera_*)는 뺀다.
        else:
            out[key] = val
    return out


def check_exported(config: dict) -> None:
    feats = config.get('input_features', {})
    cams = {k for k in feats if k.startswith(IMAGE_PREFIX)}
    extra = cams - ROBOT_IMAGE_KEYS
    if extra:
        raise SystemExit(f'로봇 카메라({", ".join(CAMERAS)})와 맞지 않는 모델 카메라 키가 남았습니다: {sorted(extra)}')
    if not cams:
        raise SystemExit('모델에 카메라 입력이 없습니다.')
    if int(config.get('empty_cameras', 0) or 0) > 0:
        raise SystemExit('empty_cameras가 0이 아닙니다. Cyclo는 빈 카메라 키를 로봇 카메라와 맞추지 못한다. '
                         'train.py(빈 카메라 없이)로 다시 학습한다.')
    out = config.get('output_features', {}).get('action', {}).get('shape')
    if out and list(out) != [DOF]:
        raise SystemExit(f'행동 차원이 {DOF}가 아닙니다: {out}')


def export(src: str, dst: str, overwrite: bool = False) -> dict[str, str]:
    from safetensors.torch import load_file, save_file

    if not os.path.isfile(os.path.join(src, 'config.json')):
        raise SystemExit(f'pretrained_model 폴더가 아닙니다(config.json 없음): {src}')
    if os.path.exists(dst):
        if not overwrite:
            raise SystemExit(f'{dst}가 이미 있습니다. --overwrite로 덮어쓴다.')
        shutil.rmtree(dst)
    shutil.copytree(src, dst)

    pre_path = os.path.join(dst, 'policy_preprocessor.json')
    with open(pre_path, encoding='utf-8') as f:
        pre = json.load(f)
    plan = rename_plan(pre)

    cfg_path = os.path.join(dst, 'config.json')
    with open(cfg_path, encoding='utf-8') as f:
        config = json.load(f)
    config['input_features'] = convert_features(config.get('input_features', {}), plan)

    for step in pre.get('steps', []):
        conf = step.get('config', {})
        if step.get('registry_name') == 'rename_observations_processor':
            conf['rename_map'] = {}
        if 'features' in conf and isinstance(conf['features'], dict):
            conf['features'] = convert_features(conf['features'], plan)
        state_file = step.get('state_file')
        if state_file:
            path = os.path.join(dst, state_file)
            tensors = load_file(path)
            renamed = {}
            for k, v in tensors.items():
                for old, new in plan.items():
                    if k.startswith(old + '.'):
                        k = new + k[len(old):]
                        break
                renamed[k] = v
            save_file(renamed, path)
            mean = renamed.get(f'{STATE_KEY}.mean')
            if mean is not None:
                dim = int(mean.shape[-1])
                for feats in (config['input_features'], conf.get('features', {})):
                    if STATE_KEY in feats:
                        feats[STATE_KEY]['shape'] = [dim]

    check_exported(config)
    with open(cfg_path, 'w', encoding='utf-8') as f:
        json.dump(config, f, indent=4)
    with open(pre_path, 'w', encoding='utf-8') as f:
        json.dump(pre, f, indent=2)
    return plan


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model', required=True, help='학습 결과의 pretrained_model 폴더')
    ap.add_argument('--output', required=True, help='내보낼 폴더(Cyclo의 docker/workspace/model/lerobot/ 아래)')
    ap.add_argument('--overwrite', action='store_true')
    a = ap.parse_args(argv)
    plan = export(a.model, a.output, a.overwrite)
    if plan:
        print('카메라 키를 되돌렸습니다: ' + ', '.join(f'{k} → {v}' for k, v in plan.items()))
    else:
        print('이름을 바꾼 카메라가 없어 검사만 하고 복사했습니다.')
    print(f'내보냄: {a.output}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
