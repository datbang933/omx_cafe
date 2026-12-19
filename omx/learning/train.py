#!/usr/bin/env python3
"""OMX 데이터셋으로 ACT(모방학습), Diffusion, SmolVLA·π0.5(VLA)를 학습한다.

양팔(omx_dual, 12관절)과 한 팔(omx_<세트>, 6관절)을 데이터셋 meta/info.json으로 가려 낸다.
한 팔의 세트·카메라 이름은 configs/sets.yaml(없으면 sets.example.yaml)을 따르고, --set으로 고를 수 있다.
학습 전에 데이터셋 메타의 state/action 성분 이름이 그 순서인지 검사한다.

    learning/.venv/bin/python learning/train.py act --dataset <LeRobot v3.0 폴더> --output <모델 폴더>
    learning/.venv/bin/python learning/train.py smolvla --dataset ... --output ... --steps 20000
    learning/.venv/bin/python learning/train.py act ... --dry-run     # 명령만 보인다
    learning/.venv/bin/python learning/train.py act ... -- --policy.dim_model=256   # 그 밖의 인자는 -- 뒤에
    learning/.venv/bin/python learning/train.py pi05 --dataset <한 팔 데이터셋> --output ... --dry-run
"""

from __future__ import annotations

import argparse
import json
import os
import shlex
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from omx_lerobot import (  # noqa: E402
    ACTION_KEY,
    Layout,
    PRESETS,
    STATE_KEY,
    check_feature_names,
    image_keys_for,
    layout_for_dataset,
    load_sets,
    train_command,
)

# SmolVLA 사전학습 모델의 카메라 이름(camera1~3)에 우리 카메라를 맞춘다. camera3은 비워 두고 빈 카메라도 넣지 않는다:
# Cyclo는 모델의 카메라 키가 모두 로봇 카메라와 맞아야 하므로, 학습 뒤 export_cyclo.py가 이름만 top/side로 되돌린다.
# 한 팔의 손목 카메라(wrist)는 양팔의 옆 카메라(side) 자리(camera2)에 둔다.
SMOLVLA_CAMERA = {'top': 'observation.images.camera1', 'side': 'observation.images.camera2',
                  'wrist': 'observation.images.camera2'}
# π0.5 미세조정은 --policy.type=pi05로 데이터셋의 카메라 키를 그대로 쓴다(rename_map 없음).
# 그래서 체크포인트의 카메라 키가 로봇 카메라(top, wrist)와 같아 Cyclo가 바로 맞춘다.


def smolvla_rename(cams: list[str]) -> dict[str, str]:
    """데이터셋 카메라 키 -> SmolVLA 사전학습 카메라 키. top은 camera1, side·wrist는 camera2."""
    out = {key: SMOLVLA_CAMERA[key.rsplit('.', 1)[-1]] for key in cams}
    if len(set(out.values())) != len(out):
        raise SystemExit(f'SmolVLA 카메라 자리가 겹칩니다: {out}')
    return out


def dataset_tasks(root: str) -> list[str] | None:
    """meta/tasks.parquet의 과제 문장. 파일이 없거나 pandas가 없으면 None(읽지 못함)."""
    path = os.path.join(root, 'meta', 'tasks.parquet')
    if not os.path.isfile(path):
        return None
    try:
        import pandas as pd
    except ImportError:
        return None
    df = pd.read_parquet(path)
    return [str(t) for t in (df['task'] if 'task' in df.columns else df.index)]


def has_quantile_stats(root: str) -> bool | None:
    """meta/stats.json의 state/action에 q01·q99가 있는지. 파일이 없으면 None."""
    path = os.path.join(root, 'meta', 'stats.json')
    if not os.path.isfile(path):
        return None
    with open(path, encoding='utf-8') as f:
        stats = json.load(f)
    return all(q in (stats.get(k) or {}) for k in (STATE_KEY, ACTION_KEY) for q in ('q01', 'q99'))


def check_dataset(root: str, set_name: str | None = None, sets_file: str | None = None) -> tuple[dict, Layout]:
    info_path = os.path.join(root, 'meta', 'info.json')
    if not os.path.isfile(info_path):
        raise SystemExit(f'LeRobot v3.0 데이터셋이 아닙니다(meta/info.json 없음): {root}')
    with open(info_path, encoding='utf-8') as f:
        info = json.load(f)
    if info.get('codebase_version') != 'v3.0':
        raise SystemExit(f'데이터셋 형식이 v3.0이 아닙니다: {info.get("codebase_version")}')
    feats = info['features']
    try:
        sets = load_sets(sets_file)
        layout = layout_for_dataset(info, sets, set_name)
    except (OSError, ValueError) as exc:
        raise SystemExit(str(exc)) from exc
    for key in (STATE_KEY, ACTION_KEY):
        if key not in feats:
            raise SystemExit(f'데이터셋에 {key}가 없습니다.')
        try:
            check_feature_names(feats[key].get('names') or [], key, layout)
        except ValueError as exc:
            raise SystemExit(str(exc)) from exc
    cams = image_keys_for(feats, layout.cameras)
    if not cams:
        raise SystemExit(f'데이터셋에 {" / ".join(layout.cameras)} 카메라(observation.images.rgb.<카메라>)가 없습니다.')
    missing = [c for c in layout.cameras if not any(k.rsplit('.', 1)[-1] == c for k in cams)]
    if missing:
        print(f'주의: 데이터셋에 카메라 {", ".join(missing)}가 없습니다. 있는 카메라로만 학습합니다.', flush=True)
    print(f'데이터셋: {layout.robot_type}({layout.dof}관절), 에피소드 {info["total_episodes"]}개, '
          f'{info["total_frames"]}프레임, {info["fps"]} fps, 카메라 {", ".join(c.rsplit(".", 1)[-1] for c in cams)}')
    return info, layout


def check_vla_dataset(root: str, info: dict, policy: str, passthrough: list[str]) -> None:
    """언어 지시가 필요한 정책(Cyclo requires_instruction)과 π0.5의 분위수 정규화에 데이터셋이 맞는지 본다."""
    preset = PRESETS[policy]
    if preset.requires_instruction:
        if int(info.get('total_tasks') or 0) < 1:
            raise SystemExit(f'{policy}는 언어 지시(과제 문장)가 필요한데 데이터셋에 과제가 없습니다(total_tasks 0). '
                             'Cyclo 녹화 때 Task Instruction을 적었는지 확인하세요.')
        tasks = dataset_tasks(root)
        if tasks is None:
            print('주의: 과제 문장(meta/tasks.parquet)을 읽지 못했습니다(파일 또는 pandas 없음).', flush=True)
        elif not [t for t in tasks if t.strip()]:
            raise SystemExit(f'{policy}는 언어 지시(과제 문장)가 필요한데 meta/tasks.parquet에 문장이 없습니다.')
        else:
            print(f'과제 문장: {" | ".join(tasks)}', flush=True)
    if policy == 'pi05' and not any(a.startswith('--policy.normalization_mapping') for a in passthrough):
        if has_quantile_stats(root) is False:
            raise SystemExit(
                'π0.5는 state/action을 분위수(q01, q99)로 정규화하는데 meta/stats.json에 분위수가 없습니다.\n'
                '  LeRobot의 src/lerobot/scripts/augment_dataset_quantile_stats.py로 더하거나,\n'
                '  -- --policy.normalization_mapping='
                '\'{"ACTION": "MEAN_STD", "STATE": "MEAN_STD", "VISUAL": "IDENTITY"}\' 를 붙이세요.')


def main(argv=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    passthrough: list[str] = []
    if '--' in argv:
        i = argv.index('--')
        argv, passthrough = argv[:i], argv[i + 1:]
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('policy', choices=sorted(PRESETS))
    ap.add_argument('--dataset', required=True, help='LeRobot v3.0 데이터셋 폴더(Cyclo 변환 결과 또는 시험용)')
    ap.add_argument('--set', help='한 팔 데이터셋의 세트 이름(sets.yaml). 없으면 데이터셋 robot_type omx_<세트>, '
                                  '그것도 없으면 sets.yaml에 하나뿐인 세트')
    ap.add_argument('--sets-file', help='sets.yaml 경로(기본 configs/sets.yaml, 없으면 sets.example.yaml)')
    ap.add_argument('--output', required=True, help='학습 결과 폴더. 이미 있으면 lerobot-train이 거부한다')
    ap.add_argument('--steps', type=int)
    ap.add_argument('--batch-size', type=int)
    ap.add_argument('--wandb', action='store_true', help='Weights & Biases에 학습 곡선을 남긴다')
    ap.add_argument('--val-episodes', type=int, default=0,
                    help='마지막 N개 에피소드를 학습에서 빼 둔다(offline_eval.py가 이것으로 평가한다)')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args(argv)

    info, layout = check_dataset(a.dataset, a.set, a.sets_file)
    check_vla_dataset(a.dataset, info, a.policy, passthrough)
    extra = list(passthrough)
    if a.val_episodes:
        total = int(info['total_episodes'])
        if not 0 < a.val_episodes < total:
            raise SystemExit(f'--val-episodes는 1 이상 {total - 1} 이하여야 합니다.')
        extra = [f'--dataset.episodes={list(range(total - a.val_episodes))}'.replace(' ', '')] + extra
    if a.policy == 'smolvla':
        cams = image_keys_for(info['features'], layout.cameras)
        rename = smolvla_rename(cams)
        extra = [f'--rename_map={json.dumps(rename)}', '--policy.empty_cameras=0'] + extra
    cmd = train_command(a.policy, os.path.abspath(a.dataset), os.path.abspath(a.output),
                        repo_id=f'local/{layout.robot_type}', steps=a.steps, batch_size=a.batch_size,
                        extra=extra, wandb=a.wandb)
    bindir = os.path.dirname(sys.executable)
    cmd[0] = os.path.join(bindir, cmd[0]) if os.path.exists(os.path.join(bindir, cmd[0])) else cmd[0]
    print('$ ' + ' '.join(shlex.quote(c) for c in cmd), flush=True)
    if a.dry_run:
        return 0
    return subprocess.call(cmd)


if __name__ == '__main__':
    raise SystemExit(main())
