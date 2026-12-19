#!/usr/bin/env python3
"""LeRobot v3.0 데이터셋의 카메라 영상을 작은 크기로 다시 만든 복사본을 만든다.

학습 시간은 대부분 영상 크기로 정해진다(ACT, RTX 5070 Ti Laptop: 640×480 두 대 2.4 step/s,
320×240 두 대 약 9 step/s). 원본은 그대로 두고 --output에 새 데이터셋을 쓴다.
관절 값, 행동, 시각(timestamp), 프레임 수는 바꾸지 않는다. 영상의 프레임 시각(pts)을 그대로 옮긴다.

추론할 때 카메라 영상도 같은 크기여야 한다. configs/sets.yaml의 카메라 width/height를 맞춘다.

    learning/.venv/bin/python learning/resize_dataset.py --dataset <원본> --output <새 폴더> --width 320 --height 240
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import shutil
import sys
import time

IMAGE_PREFIX = 'observation.images.'


def resized_info(info: dict, width: int, height: int) -> dict:
    """info.json의 영상 특징 크기를 바꾼 사본."""
    out = json.loads(json.dumps(info))
    for key, feat in out['features'].items():
        if key.startswith(IMAGE_PREFIX) and feat.get('dtype') == 'video':
            names = feat.get('names') or ['channels', 'height', 'width']
            dims = {'channels': 3, 'height': height, 'width': width}
            feat['shape'] = [dims[n] for n in names]
            vinfo = feat.setdefault('info', {})
            vinfo['video.height'], vinfo['video.width'] = height, width
            vinfo['video.codec'], vinfo['video.pix_fmt'] = 'h264', 'yuv420p'
    return out


def reencode(src: str, dst: str, width: int, height: int, crf: int, gop: int) -> int:
    import av

    with av.open(src) as cin, av.open(dst, 'w') as cout:
        sin = cin.streams.video[0]
        sout = cout.add_stream('libx264', rate=sin.average_rate)
        sout.width, sout.height, sout.pix_fmt = width, height, 'yuv420p'
        sout.time_base = sin.time_base
        # 작은 GOP: 학습 중 임의 프레임을 빨리 찾게 한다(LeRobot 기본 인코딩과 같은 생각).
        sout.options = {'crf': str(crf), 'g': str(gop), 'bf': '0', 'preset': 'veryfast'}
        n = 0
        for frame in cin.decode(sin):
            small = frame.reformat(width=width, height=height, format='yuv420p', interpolation='AREA')
            small.pts, small.time_base = frame.pts, frame.time_base
            for packet in sout.encode(small):
                cout.mux(packet)
            n += 1
        for packet in sout.encode():
            cout.mux(packet)
    return n


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dataset', required=True)
    ap.add_argument('--output', required=True)
    ap.add_argument('--width', type=int, default=320)
    ap.add_argument('--height', type=int, default=240)
    ap.add_argument('--crf', type=int, default=20)
    ap.add_argument('--gop', type=int, default=2)
    a = ap.parse_args(argv)

    src, dst = os.path.abspath(a.dataset), os.path.abspath(a.output)
    info_path = os.path.join(src, 'meta', 'info.json')
    if not os.path.isfile(info_path):
        raise SystemExit(f'LeRobot 데이터셋이 아닙니다(meta/info.json 없음): {src}')
    if os.path.exists(dst):
        raise SystemExit(f'이미 있습니다: {dst}')
    with open(info_path, encoding='utf-8') as f:
        info = json.load(f)
    if info.get('codebase_version') != 'v3.0':
        raise SystemExit(f'v3.0 데이터셋만 받습니다: {info.get("codebase_version")}')

    # 영상(와 Cyclo 변환 캐시)을 빼고 복사한다. 영상은 아래에서 새로 만든다.
    shutil.copytree(src, dst, ignore=lambda d, names: [n for n in names if n.endswith(('.mp4', '.mp4.cache.json'))])
    with open(os.path.join(dst, 'meta', 'info.json'), 'w', encoding='utf-8') as f:
        json.dump(resized_info(info, a.width, a.height), f, indent=4, ensure_ascii=False)

    videos = sorted(glob.glob(os.path.join(src, 'videos', '**', '*.mp4'), recursive=True))
    t0 = time.time()
    for i, path in enumerate(videos, 1):
        out = os.path.join(dst, os.path.relpath(path, src))
        os.makedirs(os.path.dirname(out), exist_ok=True)
        n = reencode(path, out, a.width, a.height, a.crf, a.gop)
        print(f'[{i}/{len(videos)}] {os.path.relpath(path, src)}: {n}프레임 ({time.time() - t0:.0f}초)', flush=True)
    print(f'완료: {dst} ({a.width}×{a.height})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
