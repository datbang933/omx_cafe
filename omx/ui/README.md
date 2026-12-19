# OMX 조작판

팔을 켜고 끄고, 카메라와 관절을 실시간으로 보며 시연을 녹화하고, 변환·학습한 모델을 실행하는 브라우저 화면이다. 팔이 연결된 PC에서 연다.

```bash
./omx panel
```

`http://localhost:7070`이 열린다. 데스크톱이 없으면 주소를 직접 연다. 터미널에서 Ctrl + C로 조작판을 꺼도 켜 둔 팔과 학습 작업은 그대로다.

녹화와 추론은 Cyclo Intelligence가 하고, 조작판은 Cyclo 화면이 부르는 것과 같은 서비스를 부른다. 녹화 원본, 변환 데이터, 모델은 Cyclo 화면에서 만든 것과 같다. 한 번에 한 곳에서만 조작한다. 조작판으로 켜면 Cyclo 화면을 자동으로 열지 않고, 위쪽 **Cyclo 화면** 링크로 열 수 있다.

```
켜기(리더로 조종, Cyclo 켜기) → 녹화 → 학습 탭: 녹화 원본 변환 → 학습 → (평가·내보내기)
→ 모두 끄기 → 켜기(팔로워만, Cyclo 켜기) → 자세 start → 추론: worker 켜기 → 3D 시뮬레이션 → 실제 팔
```

## 조종

| 영역 | 내용 |
|---|---|
| 위쪽 표시 | 로봇 컨테이너, Zenoh, 팔 제어 프로그램 수, 카메라 수, 충돌 방지, 모터 상태 기록, 정책 명령 관문, 보드 수 |
| 카메라 | `configs/sets.yaml`의 카메라(`top`, `side`) 영상. 1초 넘게 새 그림이 없으면 `멈춤`으로 바뀐다 |
| 팔 | 세트마다 팔로워·리더 관절 값(도, 그리퍼는 rad)과 차이. 0.5 rad보다 먼 관절은 노란색이다(리더를 연결하는 기준). 리더 그리퍼는 값의 범위가 달라 차이를 보이지 않는다. 관절 상태가 0.5초 넘게 끊기면 `끊김` |
| 충돌 방지 | 두 팔 사이 간격(mm)과 팔로워마다 `따라감` 또는 `세움` |
| 모터 상태 | 최고 온도, 최저 전압, 경보. 기록이 3초 넘게 끊기면 `기록 끊김 · 구동을 멈추세요` |
| 사건 | 충돌 방지 판정, 모터 경보, 정책 명령 관문 상태 |

버튼은 `./omx`를 그대로 실행하고 출력을 **출력** 칸에 보인다. 터미널의 확인 질문은 브라우저 확인 창으로 대신하고 `-y`로 넘긴다.

| 버튼 | 실행하는 명령 |
|---|---|
| 켜기 | `./omx start <세트> -y` + 고른 옵션. 리더로 조종 / 팔로워만(`--no-leader`), 충돌 방지(두 세트일 때 `--guard`, 끄면 `--no-guard`), Cyclo(녹화·추론)(끄면 `--no-ui`), 모터 상태 기록(끄면 `--no-monitor`) |
| 카메라만 켜기 | `./omx cameras`. 팔 없이 카메라 위치를 맞출 때. 그 뒤 켜기를 누르면 카메라를 다시 켠다 |
| 관절 값 읽기 | `./omx joints --once`. 팔이 꺼져 있을 때만 |
| 자세 | `./omx pose <이름> -y`. 두 세트를 팔로워만·충돌 방지로 켠 뒤 |
| 모두 끄기 | `./omx stop -y`. 실행 중인 명령이 있으면 먼저 Ctrl + C를 보내고 끝나기를 기다린다. 녹화 중인 에피소드는 저장되지 않는다 |
| 중단 (Ctrl + C) | 실행 중인 명령에 터미널의 Ctrl + C와 같은 신호를 보낸다 |

켜는 도중 "리더를 팔로워와 같은 모양으로 접어 주세요"가 나오면 카메라 아래에 크게 보인다. 실패했을 때 조작판이 스스로 `./omx stop`을 하지는 않는다. 팔로워가 들려 있으면 손으로 받치고 **모두 끄기**를 누른다.

한 번에 명령 하나만 실행한다. `./omx ports`, `./omx guard`, `./omx monitor`처럼 터미널 입력이 필요한 명령은 터미널에서 한다.

## 녹화

리더로 조종하고 Cyclo를 켠 상태에서 카메라 아래 **녹화** 칸을 쓴다.

| 칸 | 뜻 |
|---|---|
| 로봇 종류 | 켠 세트에 맞는 것만 나온다. 두 세트면 `omx_dual`(두 팔을 한 정책으로), 한 세트면 `omx_left`처럼 |
| 과제 번호, 과제 이름 | 녹화 원본 폴더 `rosbag2/Task_<번호>_<이름>_MCAP`. 같은 번호·이름으로 녹화하면 그 폴더에 이어서 쌓인다 |
| 지시문 | 에피소드에 붙는 문장. VLA(SmolVLA)는 녹화와 추론의 문장이 같아야 하므로 `learning/omx_lerobot.py`의 `TASKS` 문장을 고른다 |
| 에피소드 길이 | 0이 아니면 그 초가 지나면 조작판 서버가 저장한다(브라우저 탭이 숨어 있어도) |
| 시작 전 대기 | 녹화 시작을 누른 뒤 카메라 위에 숫자를 세고 시작한다 |

- **녹화 시작**(Space)과 **저장**(Space): 두 손이 리더에 있을 때는 Space와 Esc를 보내는 발판 스위치를 쓴다. 저장 직후 Cyclo가 영상을 마무리하는 동안에는 다음 시작이 몇 초 기다린다.
- **취소**(Esc): 녹화 중인 에피소드를 저장하지 않는다. 시작 전 대기 중이면 시작을 그만둔다.
- 저장하면 Cyclo가 새로 만든 에피소드 폴더 번호와 길이, 그동안의 충돌 방지 사건 수가 목록에 남는다. 충돌 방지를 끄고 녹화했으면 `충돌 방지 꺼짐`, 화면 중계가 없어 셀 수 없었으면 `사건 모름`으로 적고 `사건 없음`으로 세지 않는다(SPEC-300 REQ-DUA-014).
- **버리기**: 저장한 에피소드를 지운다(`DISCARD_EPISODE`). 그 폴더가 있어야 하고, 지운 뒤 그 번호 하나만 사라졌는지 확인한다. Cyclo가 다른 과제에 있으면 이 과제로 맞춘 뒤 지운다. 충돌 방지가 팔을 세우거나 멈춘 에피소드는 `세움·정지 · 버리기`로 표시되고 사유 기본값이 `guard_hold`다.
- 이번 묶음의 저장·버림 수, `사유:건수`, 시연 시간, 거부만 있었던 시연 수는 `docs/demo_log.csv`의 한 줄(SPEC-400 REQ-REC-009)에 옮겨 적는다. 묶음은 과제마다 `workspace/omx_ui/sessions/<원본 이름>.json`에 남아 조작판을 다시 켜도 이어진다. **새 묶음**은 지금 묶음을 보관하고 새로 센다.
- 녹화 중에 모두 끄기를 하면 그 에피소드는 저장되지 않고, 같은 과제의 다음 녹화가 그 번호를 쓴다.
- 녹화 중에는 카메라에 빨간 테두리가 생기고, Cyclo가 받는 카메라별 주기(Hz)와 끊김이 상태 줄에 나온다.

## 추론

팔로워만 켜고 Cyclo를 켠 상태에서 **추론** 칸을 쓴다. 두 세트면 먼저 충돌 방지를 켜고(`--guard`) **자세 start**로 두 팔을 시작 자세로 옮긴다. `omx_dual`은 Cyclo의 Slow Start를 쓰지 않는다.

1. **worker 켜기**: Cyclo의 LeRobot 추론 컨테이너를 켠다. 켜기만 하고 이미지를 빌드하거나 받지 않는다.
2. 모델(학습 탭에서 만든 체크포인트나 내보낸 모델), 정책(ACT, SmolVLA 등), 지시문(VLA면 녹화 때 문장)을 고른다.
3. **3D 시뮬레이션**으로 먼저 시작한다. 팔로 명령을 보내지 않는다.
4. **실제 팔**은 확인 창을 거친다. 두 세트면 모델의 목표가 정책 명령 관문(`configs/dual_arm.yaml`)의 관절 범위와 이동량 제한을 거쳐 팔로워로 간다.
5. **정지**는 모델을 GPU에 둔 채 명령만 멈추고, **재개**로 이어 간다. **모델 내리기**는 멈추고 GPU에서 내린다.

## 학습

`learning/`의 도구를 Cyclo LeRobot worker 이미지(`robotis/lerobot-zenoh`) 컨테이너 `omx_learn`에서 실행한다. 데이터셋과 모델은 Cyclo 작업 폴더(`~/cyclo_intelligence/docker/workspace`, 컨테이너 안 `/workspace`)에 둔다. 이미지가 없으면 `./omx setup`의 안내대로 `GPU_ARCH`를 주고 빌드한다.

| 작업 | 실행하는 명령 | 결과 |
|---|---|---|
| 학습 | `learning/train.py <정책> --dataset … --output /workspace/model/lerobot/<이름>` | 진행률, 남은 시간, 손실 곡선 |
| 평가 | `learning/offline_eval.py --model <체크포인트> --dataset … --seed 0` | 관절별 오차와 기준선 |
| 내보내기 | `learning/export_cyclo.py --model <체크포인트> --output /workspace/model/lerobot/<이름>` | Cyclo 추론용 모델 |
| 시험용 데이터 | `learning/make_synthetic_dataset.py --root /workspace/lerobot/<이름>` | 팔 없이 경로를 확인하는 데이터셋 |

- **녹화 원본** 표의 **변환**은 Cyclo 변환(`CONVERT_MP4`)으로 `lerobot/<원본 이름>_lerobot_v30`을 만든다. 에피소드를 더 녹화한 뒤 **다시 변환**하면 새로 만든다. 변환 fps의 기본은 Cyclo 화면과 같은 15다.
- 데이터셋 목록은 `lerobot/`, `dataset/` 아래의 LeRobot v3.0 데이터셋이다. 관절 이름 순서가 `omx_dual`과 다르면 고를 수 없다.
- 학습한 모델은 조종 탭의 추론 칸에 나온다. SmolVLA는 먼저 내보낸다.
- 학습 작업은 한 번에 하나다. 조작판을 껐다 켜도 작업 기록에서 이어 본다. 기록은 `workspace/omx_ui/jobs/`에 있다.
- **학습 작업 중단**은 Ctrl + C를 보낸다. 40초 안에 끝나지 않으면 컨테이너를 멈춘다.
- Cyclo의 LeRobot worker가 켜져 있거나 팔로워만 켠 상태면, 시작 전에 GPU를 함께 쓴다고 묻는다.

## 설정

| 환경 변수 | 기본 | 뜻 |
|---|---|---|
| `OMX_PANEL_PORT` | 7070 | 조작판 포트 |
| `OMX_PANEL_HOST` | 127.0.0.1 | 다른 PC에서 열려면 `0.0.0.0`. 그 주소에 닿는 누구나 팔을 켜고 끌 수 있다 |
| `OMX_PANEL_BRIDGE_PORT` | 7071 | 로봇 컨테이너 안 화면 중계 포트 |
| `OMX_PANEL_CYCLO_PORT` | 7072 | Cyclo 컨테이너 안 녹화·추론 중계 포트 |
| `OMX_LEARN_IMAGE` | `robotis/lerobot-zenoh:1.4.2-amd64` | 학습 이미지 |

Cyclo는 7080, 7082, 7085, 7090, 7100을 쓴다. 다른 PC에서 볼 때는 `OMX_PANEL_HOST`를 바꾸기보다 SSH 터널을 쓴다: `ssh -L 7070:localhost:7070 <팔이 연결된 PC>`.

## 구조

```
브라우저 ── ui/server.py (호스트, 표준 라이브러리 + PyYAML)
              ├─ ./omx start / stop / pose / joints / cameras
              ├─ docker run omx_learn … learning/*.py
              ├─ 127.0.0.1:7071 ── scripts/ui_bridge.py (로봇 컨테이너, rclpy)
              │                      구독만 한다: /<세트>/joint_states, /<세트>/leader/joint_states,
              │                      /<카메라>/image_raw/compressed, /collision_guard/state·events,
              │                      /dxl_monitor/status·alarm, /policy_gate/state, /omx_pose/active
              ├─ 127.0.0.1:7072 ── scripts/cyclo_agent.py (Cyclo 컨테이너, rclpy)
              │                      /task/command, /get_robot_types, /set_robot_type 을 부르고
              │                      /data/recording/status, /task/inference_status, /data/status 를 구독한다
              └─ 127.0.0.1:7100 ── Cyclo 관리 API (LeRobot worker 상태·켜기, 정책 목록)
```

녹화·추론 중계는 Cyclo가 켜져 있는 동안 조작판이 켜고, 조작판을 켤 때마다 새로 만든 토큰이 있는 요청만 받는다. 화면에 보이는 녹화·추론 상태는 Cyclo가 내는 상태 토픽에서 읽는다. 답이 제때 오지 않은 요청은 실패가 아니라 결과를 모르는 것으로 알린다.

화면 중계는 Zenoh가 켜져 있는 동안 조작판이 켜고, Zenoh가 바뀌거나 꺼지면 다시 켜거나 끈다. 아무것도 발행하지 않고 서비스도 부르지 않는다. 카메라 장치를 직접 열지 않고 `usb_cam`이 내는 JPEG를 그대로 넘기므로 녹화와 겹치지 않는다. 두 중계 모두 `./omx stop`과 조작판 종료 때 함께 꺼진다.

시험: `python3 -m unittest discover -s ui/test`
