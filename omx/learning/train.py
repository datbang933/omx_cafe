#!/usr/bin/env python3
"""omx_dual 데이터셋으로 ACT(모방학습), Diffusion, SmolVLA(VLA)를 학습한다.

학습 전에 데이터셋 메타의 state/action 성분 이름이 omx_dual 순서(왼팔 6 + 오른팔 6)인지 검사한다.

    learning/.venv/bin/python learning/train.py act --dataset <LeRobot v3.0 폴더> --output <모델 폴더>
    learning/.venv/bin/python learning/train.py smolvla --dataset ... --output ... --steps 20000
    learning/.venv/bin/python learning/train.py act ... --dry-run     # 명령만 보인다
    learning/.venv/bin/python learning/train.py act ... -- --policy.dim_model=256   # 그 밖의 인자는 -- 뒤에
"""

from __future__ import annotations

import argparse
import json
import os
import shlex
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from omx_lerobot import ACTION_KEY, PRESETS, STATE_KEY, check_feature_names, image_keys_for, train_command  # noqa: E402

# SmolVLA 사전학습 모델의 카메라 이름(camera1~3)에 우리 카메라를 맞춘다. camera3은 비워 두고 빈 카메라도 넣지 않는다:
# Cyclo는 모델의 카메라 키가 모두 로봇 카메라와 맞아야 하므로, 학습 뒤 export_cyclo.py가 이름만 top/side로 되돌린다.
SMOLVLA_CAMERA = {'top': 'observation.images.camera1', 'side': 'observation.images.camera2'}


def smolvla_rename(cams: list[str]) -> dict[str, str]:
    """데이터셋 카메라 키 -> SmolVLA 사전학습 카메라 키. top은 camera1, side는 camera2."""
    return {key: SMOLVLA_CAMERA[key.rsplit('.', 1)[-1]] for key in cams}


def check_dataset(root: str) -> dict:
    info_path = os.path.join(root, 'meta', 'info.json')
    if not os.path.isfile(info_path):
        raise SystemExit(f'LeRobot v3.0 데이터셋이 아닙니다(meta/info.json 없음): {root}')
    with open(info_path, encoding='utf-8') as f:
        info = json.load(f)
    if info.get('codebase_version') != 'v3.0':
        raise SystemExit(f'데이터셋 형식이 v3.0이 아닙니다: {info.get("codebase_version")}')
    feats = info['features']
    for key in (STATE_KEY, ACTION_KEY):
        if key not in feats:
            raise SystemExit(f'데이터셋에 {key}가 없습니다.')
        try:
            check_feature_names(feats[key].get('names') or [], key)
        except ValueError as exc:
            raise SystemExit(str(exc)) from exc
    cams = image_keys_for(feats)
    if not cams:
        raise SystemExit('데이터셋에 top / side 카메라(observation.images.rgb.top 등)가 없습니다.')
    print(f'데이터셋: 에피소드 {info["total_episodes"]}개, {info["total_frames"]}프레임, {info["fps"]} fps, '
          f'카메라 {", ".join(c.rsplit(".", 1)[-1] for c in cams)}')
    return info


def main(argv=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    passthrough: list[str] = []
    if '--' in argv:
        i = argv.index('--')
        argv, passthrough = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('policy', choices=sorted(PRESETS))
    ap.add_argument('--dataset', required=True, help='LeRobot v3.0 데이터셋 폴더(Cyclo 변환 결과 또는 시험용)')
    ap.add_argument('--output', required=True, help='학습 결과 폴더. 이미 있으면 lerobot-train이 거부한다')
    ap.add_argument('--steps', type=int)
    ap.add_argument('--batch-size', type=int)
    ap.add_argument('--wandb', action='store_true', help='Weights & Biases에 학습 곡선을 남긴다')
    ap.add_argument('--val-episodes', type=int, default=0,
                    help='마지막 N개 에피소드를 학습에서 빼 둔다(offline_eval.py가 이것으로 평가한다)')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args(argv)

    info = check_dataset(a.dataset)
    extra = list(passthrough)
    if a.val_episodes:
        total = int(info['total_episodes'])
        if not 0 < a.val_episodes < total:
            raise SystemExit(f'--val-episodes는 1 이상 {total - 1} 이하여야 합니다.')
        extra = [f'--dataset.episodes={list(range(total - a.val_episodes))}'.replace(' ', '')] + extra
    if a.policy == 'smolvla':
        cams = image_keys_for(info['features'])
        rename = smolvla_rename(cams)
        extra = [f'--rename_map={json.dumps(rename)}', '--policy.empty_cameras=0'] + extra
    cmd = train_command(a.policy, os.path.abspath(a.dataset), os.path.abspath(a.output),
                        steps=a.steps, batch_size=a.batch_size, extra=extra, wandb=a.wandb)
    bindir = os.path.dirname(sys.executable)
    cmd[0] = os.path.join(bindir, cmd[0]) if os.path.exists(os.path.join(bindir, cmd[0])) else cmd[0]
    print('$ ' + ' '.join(shlex.quote(c) for c in cmd), flush=True)
    if a.dry_run:
        return 0
    return subprocess.call(cmd)


if __name__ == '__main__':
    raise SystemExit(main())
