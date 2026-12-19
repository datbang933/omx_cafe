#!/usr/bin/env python3
"""학습한 정책을 데이터셋 에피소드에 열린 고리(open-loop)로 돌려 시연 행동과 비교한다.

실제 팔 없이 할 수 있는 첫 확인이다. 추론 노드(policy_node.py)와 같은 경로
(전처리 → select_action → 후처리)를 쓰므로, 관절 순서·정규화·카메라 이름 맞추기가 틀리면 여기서 드러난다.
성공률을 대신하지 않는다. 오차가 작아도 실제 팔에서는 실패할 수 있다(PLAN.md 3단계 9번에서 확인).

    learning/.venv/bin/python learning/offline_eval.py --model <.../checkpoints/last/pretrained_model> \
        --dataset <데이터셋 폴더> [--episodes 36 37 38 39]

에피소드를 주지 않으면 train_config.json에서 학습에 쓰지 않은 에피소드(train.py --val-episodes)를 고른다.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from omx_lerobot import ACTION_KEY, DUAL_JOINTS, ROBOT_IMAGE_KEYS, STATE_KEY  # noqa: E402


def held_out_episodes(model_dir: str, total: int) -> list[int]:
    path = os.path.join(model_dir, 'train_config.json')
    if not os.path.isfile(path):
        return []
    with open(path, encoding='utf-8') as f:
        used = json.load(f).get('dataset', {}).get('episodes')
    if not used:
        return []
    return [e for e in range(total) if e not in set(used)]


def summarize(errors: np.ndarray) -> dict[str, float]:
    """errors: (프레임, 12) 절댓값 오차 rad. 팔 관절은 도, 그리퍼는 rad 그대로."""
    out = {}
    for i, name in enumerate(DUAL_JOINTS):
        v = float(errors[:, i].mean())
        out[name] = v if 'gripper' in name else math.degrees(v)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model', required=True, help='pretrained_model 폴더')
    ap.add_argument('--dataset', required=True)
    ap.add_argument('--episodes', type=int, nargs='*')
    ap.add_argument('--device', default='cuda')
    ap.add_argument('--json', help='결과를 JSON으로 저장할 파일')
    ap.add_argument('--seed', type=int, help='에피소드마다 난수를 고정한다(SmolVLA 등 샘플링 정책의 비교용)')
    ap.add_argument('--save-pred', help='예측 행동(프레임 x 12)을 .npy로 저장한다(export_cyclo.py 전후 비교용)')
    ap.add_argument('--n-action-steps', type=int,
                    help='행동 묶음에서 실제로 쓰는 개수를 바꾼다. 1이면 매 프레임 새 관측으로 다시 예측한다(ACT 등)')
    a = ap.parse_args(argv)

    import torch
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset, LeRobotDatasetMetadata
    from lerobot.policies.factory import get_policy_class, make_pre_post_processors

    meta = LeRobotDatasetMetadata('local/omx_dual', root=a.dataset)
    episodes = a.episodes or held_out_episodes(a.model, meta.total_episodes)
    if not episodes:
        raise SystemExit('평가할 에피소드가 없습니다. --episodes로 주거나 train.py --val-episodes로 학습한다.')

    cfg = PreTrainedConfig.from_pretrained(a.model)
    cfg.device = a.device
    if a.n_action_steps:
        if not hasattr(cfg, 'n_action_steps'):
            raise SystemExit(f'{cfg.type} 정책에는 n_action_steps가 없습니다.')
        cfg.n_action_steps = a.n_action_steps
    policy = get_policy_class(cfg.type).from_pretrained(a.model, config=cfg).to(a.device).eval()
    pre, post = make_pre_post_processors(cfg, pretrained_path=a.model,
                                         preprocessor_overrides={'device_processor': {'device': a.device}})
    ds = LeRobotDataset('local/omx_dual', root=a.dataset, episodes=episodes)
    print(f'정책 {cfg.type}, 평가 에피소드 {episodes}, {len(ds)}프레임')

    all_err, latencies, per_ep, preds, base_err = [], [], {}, [], []
    current = None
    ep_err: list[np.ndarray] = []
    for idx in range(len(ds)):
        item = ds[idx]
        ep = int(item['episode_index'])
        if ep != current:
            if ep_err:
                per_ep[current] = float(np.degrees(np.mean(ep_err)))
            current, ep_err = ep, []
            policy.reset()
            if a.seed is not None:
                torch.manual_seed(a.seed + ep)
        obs = {STATE_KEY: item[STATE_KEY], 'task': item['task']}
        for key in ROBOT_IMAGE_KEYS:
            if key in item:
                obs[key] = item[key]
        t0 = time.perf_counter()
        with torch.inference_mode():
            action = post(policy.select_action(pre(obs)))
        if a.device.startswith('cuda'):
            torch.cuda.synchronize()
        latencies.append(time.perf_counter() - t0)
        pred = action.squeeze(0).float().cpu().numpy()
        preds.append(pred)
        err = np.abs(pred - item[ACTION_KEY].numpy())
        base_err.append(np.abs(item[STATE_KEY].numpy() - item[ACTION_KEY].numpy()))
        all_err.append(err)
        ep_err.append(err[[0, 1, 2, 3, 4, 6, 7, 8, 9, 10]].mean())
    if ep_err:
        per_ep[current] = float(np.degrees(np.mean(ep_err)))

    errors = np.stack(all_err)
    joints = summarize(errors)
    arm = [v for k, v in joints.items() if 'gripper' not in k]
    lat = np.array(latencies) * 1000
    chunk_calls = lat[lat > 3 * np.median(lat)] if len(lat) > 10 else lat
    arm_idx = [i for i, n in enumerate(DUAL_JOINTS) if 'gripper' not in n]
    baseline = float(np.degrees(np.stack(base_err)[:, arm_idx].mean()))
    result = {
        'policy': cfg.type, 'episodes': episodes, 'frames': int(len(errors)),
        'arm_joint_mae_deg': float(np.mean(arm)),
        'baseline_hold_state_arm_mae_deg': baseline,
        'gripper_mae': float(np.mean([joints['left_gripper_joint_1'], joints['right_gripper_joint_1']])),
        'per_joint': joints, 'per_episode_arm_mae_deg': per_ep,
        'latency_ms': {'median_step': float(np.median(lat)), 'max': float(lat.max()),
                       'chunk_inference_mean': float(chunk_calls.mean()) if len(chunk_calls) else None},
    }
    print(f'팔 관절 평균 오차 {result["arm_joint_mae_deg"]:.2f}°, 그리퍼 평균 오차 {result["gripper_mae"]:.3f}')
    print(f'  기준선(지금 관절 상태를 그대로 행동으로): {baseline:.2f}°. 정책이 이보다 크게 낮지 않으면 '
          '관측을 써서 배운 것이 아니다(열린 고리 평가라 묶음 끝으로 갈수록 정책 쪽이 불리하다)')
    for name, v in joints.items():
        print(f'  {name:24s} {v:7.3f}{"" if "gripper" in name else "°"}')
    print('에피소드별 팔 관절 오차(°): ' + ', '.join(f'{e}: {v:.2f}' for e, v in per_ep.items()))
    print(f'추론 지연: 보통 {result["latency_ms"]["median_step"]:.1f} ms, 최대 {result["latency_ms"]["max"]:.1f} ms '
          f'(chunk를 새로 계산하는 호출 평균 {result["latency_ms"]["chunk_inference_mean"] or 0:.1f} ms)')
    if a.save_pred:
        np.save(a.save_pred, np.stack(preds))
    if a.json:
        with open(a.json, 'w', encoding='utf-8') as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
