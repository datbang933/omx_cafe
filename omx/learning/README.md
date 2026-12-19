# 양팔 수건 개기 학습: 모방학습(ACT)과 VLA(SmolVLA)

`omx_dual`(왼팔 6 + 오른팔 6 관절, 카메라 `top`·`side`)로 녹화한 시연을 학습해, Cyclo Intelligence에서 추론할 수 있는 모델을 만든다.
녹화와 추론은 저장소의 기존 경로를 그대로 쓴다(`PLAN.md` 3.4절 A 경로).

```
리더 시연 ─ Cyclo 녹화(omx_dual) ─ LeRobot v3.0 변환 ─┐
                                                      ├─ train.py (ACT / SmolVLA) ─ offline_eval.py ─ export_cyclo.py
시험용 시연 ─ make_synthetic_dataset.py ──────────────┘                                                    │
                                                                                                           ▼
            팔로워 ◀─ 충돌 방지 ◀─ 정책 명령 관문(policy_gate.py) ◀─ Cyclo 추론(lerobot:act / lerobot:smolvla)
```

| 정책 | 종류 | 언어 지시 | RTX 5070 Ti Laptop 12 GB, LeRobot 0.6.1(Cyclo 커밋)에서 잰 값 (시험용 데이터, 영상 320×240 두 대) |
|---|---|---|---|
| `act` | 모방학습. 처음부터 학습(52M) | 쓰지 않음 | 배치 16: 약 2.0 GB, 9.3 step/s(20,000스텝 약 36분) |
| `smolvla` | VLA. `lerobot/smolvla_base`(450M)에서 미세조정, 학습하는 파라미터 100M | 씀(`TASKS`) | 배치 16: 약 4.5 GB, 2.2 step/s(6,000스텝 약 46분) |
| `diffusion` | 모방학습 대안(`PLAN.md` 4단계 대안) | 쓰지 않음 | 재지 않음 |
| `pi05` | VLA π0.5. `lerobot/pi05_base`에서 미세조정(`--policy.type=pi05 --policy.pretrained_path=...`) | 씀(`TASKS`) | 재지 않음. 12 GB에는 들어가지 않을 것으로 본다. Thor 등 큰 메모리 GPU에서 잰다 |

Cyclo는 `pi0`, `xvla` 등도 추론한다. 12 GB로는 Pi0 계열 전체 미세조정이 어렵다. `pi05` 프리셋은 학습 명령만 만들어 두었고, 학습은 다른 GPU에서 한다(`docs/plan/2026-12-19-ice-to-cup-pi05.md` T1, P4).

## 한 팔 (omx_<세트>, 6관절)

`train.py`는 데이터셋 `meta/info.json`으로 한 팔과 양팔을 가린다.

- state 차원 12 또는 `robot_type` `omx_dual`: 양팔. 아래 절차 그대로.
- state 차원 6: 한 팔. 세트 이름은 다음 순서로 정한다.
  1. `--set <세트>`
  2. 데이터셋 `robot_type`이 `omx_<세트>`이고 그 세트가 `configs/sets.yaml`에 있을 때
  3. `configs/sets.yaml`에 세트가 하나뿐일 때 그 세트
  - `sets.yaml`이 없으면 `sets.example.yaml`을 읽는다. 다른 파일은 `--sets-file`로 준다.
- 한 팔 성분 이름: `joint1` … `joint5`, `gripper_joint_1` 순서(Cyclo 한 팔 변환 결과). `<세트>_joint1` … 도 받는다. 순서가 다르면 학습하지 않는다.
- 한 팔 카메라: `sets.yaml`의 `cameras` 이름(지금 `top`, `wrist`). 데이터셋 키는 `observation.images.rgb.<카메라>`.

시험용 한 팔 데이터셋(얼음 모형을 집어 고정된 컵에 넣는 궤적, 위·손목 카메라 그림):

```bash
learning/.venv/bin/python learning/make_synthetic_dataset.py --root <저장소 밖 폴더>/omx_ice_synth --episodes 20 --task ICE
learning/.venv/bin/python learning/train.py act  --dataset <저장소 밖 폴더>/omx_ice_synth --output <모델 폴더>/act_ice  --dry-run
learning/.venv/bin/python learning/train.py pi05 --dataset <저장소 밖 폴더>/omx_ice_synth --output <모델 폴더>/pi05_ice --dry-run
```

- 과제 `ICE`의 문장은 `put the ice in the cup`이다. 기획안 D7이고 아직 사용자 결정 전이다. Cyclo 녹화 Task Instruction과 같게 쓴다.
- 얼음 자리는 에피소드마다 10 × 10 cm 안에서 흩뜨린다. 관절 값은 근사 역기구학 값이라 **실제 팔로 보내지 않는다.**

### π0.5 (`pi05`)

- 명령: `--policy.type=pi05 --policy.pretrained_path=lerobot/pi05_base --policy.gradient_checkpointing=true --policy.dtype=bfloat16`, chunk 50.
  - LeRobot 0.6.1 `docs/source/pi05.mdx`의 미세조정 예를 따랐다.
  - `rename_map`을 쓰지 않는다. 체크포인트의 카메라 키가 데이터셋 키(`top`, `wrist`) 그대로라 Cyclo가 바로 맞춘다.
- 기본 배치 32, 30,000 스텝. 문서 예의 배치와 `PI05Config.scheduler_decay_steps`에 맞춘 출발값이다. 학습할 GPU에서 재고 다시 정한다.
- 학습 전에 두 가지를 본다.
  - 과제 문장: `total_tasks`가 0이면 멈춘다. Cyclo `manifest.yaml`에서 `pi05`는 `requires_instruction: true`다.
  - 분위수 통계: π0.5는 state/action을 분위수(q01, q99)로 정규화한다. `meta/stats.json`에 없으면 멈춘다.
    - **Cyclo 변환 결과에는 분위수가 없다**(2026-12-19, `Task_1_towel_t1_*` 확인). 학습 전에 LeRobot의 `src/lerobot/scripts/augment_dataset_quantile_stats.py`로 더한다.
    - 또는 `-- --policy.normalization_mapping='{"ACTION": "MEAN_STD", "STATE": "MEAN_STD", "VISUAL": "IDENTITY"}'`를 붙인다.
    - `make_synthetic_dataset.py` 결과에는 분위수가 있다(LeRobot이 만든다).
- 토크나이저 `google/paligemma-3b-pt-224`를 Hugging Face에서 받는다(`processor_pi05.py`). 처음 받을 때 접근 허락과 토큰이 필요할 수 있다.

### 한 팔 내보내기·평가·관문

- `export_cyclo.py`: 모델의 행동 차원(`config.json`의 `output_features.action.shape`)으로 가린다. 6이면 한 팔이고, 모델 카메라 키가 `sets.yaml`의 `cameras`와 맞아야 한다. 세트는 `--set` > 학습 데이터셋 이름(`train_config.json`의 `local/omx_<세트>`) > `sets.yaml`에 하나뿐인 세트 순으로 정한다. `--sets-file`도 받는다.
- `offline_eval.py`: 데이터셋 `meta/info.json`으로 가린다(`train.py`와 같은 규칙, `--set`, `--sets-file`). 모델 행동 차원이 데이터셋과 다르면 멈춘다. 결과의 관절 이름은 `<세트>_joint1` … 이다.
- `ui/server.py` 데이터셋 목록, `scripts/model_archive.py`(과제 `ICE`)도 한 팔 데이터셋을 받는다. 한 팔의 카메라 순서는 따지지 않고 `sets.yaml`의 카메라와 같은 이름인지만 본다.
- 정책 명령 관문 `scripts/policy_gate.py`의 `PolicyGate(arms=(<세트>,), cameras=<sets.yaml 카메라>)`가 6차원 행동을 검사한다(범위 밖 `reject`/`clamp`, 이동량 상한, 시간 초과, 정지). `submit_vector`는 길이가 틀린 행동을 거부한다.
  - **실제 실행 경로에는 아직 끼우지 않았다.** 한 팔 Cyclo 설정(`scripts/config_tool.py cyclo_config`)은 정책 행동을 바로 `/<세트>/leader/joint_trajectory`로 보낸다. 그 사이에 관문을 두려면 정책이 낼 새 토픽 이름이 필요하다. `docs/interfaces.md`에서 정한 뒤 `GateNode`와 `./omx`(지금은 두 세트일 때만 관문을 켬)를 고친다.

시험용 한 팔 데이터셋으로 확인한 흐름(CPU, 2026-12-19):

```bash
learning/.venv/bin/python learning/train.py act --dataset <폴더>/omx_ice_synth --output <폴더>/act_ice \
  --steps 10 --batch-size 2 --val-episodes 2 -- --policy.device=cpu --num_workers=0
learning/.venv/bin/python learning/export_cyclo.py --model <폴더>/act_ice/checkpoints/last/pretrained_model --output <폴더>/act_ice_cyclo
learning/.venv/bin/python learning/offline_eval.py --model <폴더>/act_ice_cyclo --dataset <폴더>/omx_ice_synth --device cpu --seed 0
```

## 설치 (학습 PC 한 번)

Cyclo의 LeRobot 실행부와 **같은 LeRobot 커밋**으로 학습해야 체크포인트를 그대로 읽는다. 지금 Cyclo `main`은 ROBOTIS fork `lerobot-cyclo`의 `83405ab`(0.6.1)을 쓴다. Cyclo를 올리면 `cyclo_intelligence/cyclo_brain/policy/lerobot/lerobot`의 커밋을 확인하고 같게 맞춘다.

```bash
cd learning
uv venv .venv --python 3.12
VIRTUAL_ENV=.venv uv pip install \
  "lerobot[smolvla,pi,dataset,training] @ git+https://github.com/ROBOTIS-GIT/lerobot-cyclo@83405ab5059297d34faff105bd95690c75953a1a"
```

RTX 50 계열(sm_120)은 torch 2.11 + CUDA 12.8 휠에서 동작을 확인했다. Cyclo의 LeRobot 컨테이너(`docker exec lerobot_server lerobot-train ...`) 안에서 학습해도 된다. 그때는 `train.py --dry-run`이 보이는 인자를 그대로 쓴다.

## 1. 데이터

실제 시연: Cyclo 웹 화면에서 `omx_dual`로 녹화하고 Data Tools > Convert Dataset으로 v3.0으로 바꾼다. Task Instruction은 `omx_lerobot.py`의 `TASKS` 문장을 그대로 쓴다(T1: `fold the towel in half with both arms`). VLA는 이 문장을 입력으로 받으므로 녹화와 추론의 문장이 같아야 한다. 충돌 방지가 세운 시연은 학습 전에 뺀다(`PLAN.md` 3.4절).

시험용 시연(팔 없이 파이프라인 확인용):

```bash
learning/.venv/bin/python learning/make_synthetic_dataset.py --root <저장소 밖 폴더>/omx_dual_synth_t1 --episodes 40 --task T1
```

`PLAN.md` 3.5절 배치에서 두 팔이 먼 변을 당겨 반 접고(T1), T2면 한 팔씩 3단으로 접는 궤적과 위·옆 카메라 그림을 만든다. 수건 자리를 에피소드마다 ±20 mm, ±15 mm 흩뜨려 정책이 영상을 보게 한다. 관절 값은 근사 역기구학 값이라 **실제 팔로 보내지 않는다**. 관절 범위가 관문의 `limits` 안인지는 단위 시험이 본다.

## 2. 학습

```bash
learning/.venv/bin/python learning/train.py act     --dataset <데이터셋> --output <모델 폴더>/act_t1     --val-episodes 4
learning/.venv/bin/python learning/train.py smolvla --dataset <데이터셋> --output <모델 폴더>/smolvla_t1 --val-episodes 4
```

- 학습 전에 데이터셋의 state/action 성분 이름이 `left_joint1` … `right_gripper_joint_1` 순서인지 검사한다. 다르면 학습하지 않는다.
- `--val-episodes N`: 마지막 N개 에피소드를 학습에서 빼 둔다. `offline_eval.py`가 이것으로 평가한다.
- 기본 스텝: ACT 60,000, SmolVLA 30,000. `--steps`, `--batch-size`로 바꾸고, 그 밖의 `lerobot-train` 인자는 `--` 뒤에 붙인다.
- SmolVLA는 사전학습 모델의 카메라 이름(`camera1`, `camera2`)에 `top`, `side`를 맞춰 학습한다(`rename_map`). 빈 카메라는 넣지 않는다.
- 영상 크기가 학습 시간을 정한다. 640×480 두 대는 ACT 배치 16에서 2.4 step/s, 320×240으로 줄이면 배치 8에서 16 step/s다. 녹화는 640×480 그대로 하고 학습 전에 줄인 복사본을 만든다(30초 안팎). 추론 때 Cyclo가 같은 크기로 줄이게 한다(5절).
  ```bash
  learning/.venv/bin/python learning/resize_dataset.py --dataset <데이터셋> --output <데이터셋>_320x240 --width 320 --height 240
  ```
- 망친 에피소드는 `-- --dataset.episodes=[0,1,...]`로 빼고 학습한다(이때 `--val-episodes`는 쓰지 않고 평가 에피소드를 목록에서 뺀다).
- 중단된 학습 이어 하기: `learning/.venv/bin/lerobot-train --config_path=<모델 폴더>/checkpoints/last/pretrained_model/train_config.json --resume=true`

## 3. 오프라인 평가

```bash
learning/.venv/bin/python learning/offline_eval.py --model <모델 폴더>/checkpoints/last/pretrained_model --dataset <데이터셋> --seed 0
```

`--n-action-steps 1`이면 매 프레임 새 관측으로 다시 예측한다(행동 묶음 끝으로 갈수록 오차가 커지는 열린 고리 효과를 뺀다).

학습에 쓰지 않은 에피소드를 Cyclo와 같은 경로(저장된 전처리 → `select_action` → 후처리)로 돌려, 관절별 평균 오차(°), 그리퍼 오차, 행동 묶음 계산 시간을 보인다. 관절 순서·정규화·카메라 이름이 틀리면 여기서 드러난다. 열린 고리 오차라 성공률을 대신하지 않는다.

현재 관절 상태를 그대로 행동으로 내는 기준선을 함께 보인다. 시험용 데이터(행동이 상태보다 3프레임 앞섬)에서는 ACT 2.52°, SmolVLA 2.42°, 기준선 2.25°였다. 즉 이 평가는 코드 경로가 맞는지를 보일 뿐 정책이 잘 배웠는지를 보이지 않는다. 정책의 품질은 실제 시연과 실제 팔 평가(`PLAN.md` 3단계 9번)로 판단한다.

## 4. Cyclo로 내보내기

```bash
learning/.venv/bin/python learning/export_cyclo.py \
  --model <모델 폴더>/checkpoints/last/pretrained_model \
  --output <cyclo_intelligence>/docker/workspace/model/lerobot/smolvla_t1
```

Cyclo는 모델의 카메라 키가 모두 로봇 카메라(`top`, `side`)와 맞아야 추론을 시작한다. SmolVLA 체크포인트의 `camera1`, `camera2`를 `top`, `side`로 되돌리고 쓰지 않는 `camera3`을 뺀다(가중치는 그대로). ACT는 검사만 하고 복사한다. 내보낸 뒤 같은 `--seed`로 `offline_eval.py --save-pred`를 원본과 내보낸 모델에 돌려 예측이 같은지 본다.

## 5. 실제 팔 추론

`single-arm-il/README.md`의 추론 절차를 양팔로 한다. 정책 명령은 관문을 거치고, `--guard`로 켜면 충돌 방지도 거친다.

1. `./omx start --no-leader --guard` (두 세트, 팔로워만, 충돌 방지 켬), `./omx pose start`로 시작 자세(`./omx pose`는 충돌 방지를 켰을 때만 된다)
2. 웹 화면에서 `omx_dual`, Set Robot Type, Inference
3. Model `ACT` 또는 `SmolVLA`, Policy Path `/workspace/model/lerobot/<내보낸 폴더>`. SmolVLA는 Task Instruction에 녹화 때와 같은 문장
4. 3D Sim Deploy로 먼저 보고, Real Robot Deploy는 관문의 이동량 제한을 켠 채 Slow Start로

조작판(`./omx panel`)의 추론 영역에서도 같은 순서로 한다(worker 켜기 → 모델·정책 → 3D 시뮬레이션 → 실제 팔).

### 줄인 영상으로 학습한 ACT

Cyclo는 카메라 영상(640×480)을 그대로 모델에 넣는다. `<cyclo_intelligence>/cyclo_brain/policy/lerobot/configs/inference_inputs/act.yaml`을 다음으로 바꾸면 LOAD할 때 체크포인트 크기로 줄인다(`resize_dataset.py`와 같은 area 축소). 카메라 크기로 학습한 ACT에는 아무것도 바뀌지 않는다. Cyclo 저장소의 파일이라 Cyclo를 다시 받으면 다시 적는다.

```yaml
preprocessing:
  images:
    - resize:
        size: checkpoint
        backend: opencv
        interpolation: area
```

### 관절 범위 밖 행동

리더 시연의 2·3번 관절 목표는 팔로워가 갈 수 없는 곳(쉬는 자세의 모터 한계 너머)까지 간다. 녹화 때 팔로워는 한계에서 멈춰 있었다. 이것을 배운 정책도 같은 값을 내므로 `configs/dual_arm.yaml`에 `out_of_range: clamp`를 두어 관문이 범위 끝으로 잘라 보내게 한다(기본 `reject`는 그 스텝을 버려 팔이 멈칫거린다). `limits`는 시연에서 팔로워가 실제로 닿은 범위로 정한다.

### LeRobot worker 이미지

추론에는 `robotis/lerobot-zenoh:1.4.2-amd64`가 있어야 한다. RTX 50 계열은 `GPU_ARCH=blackwell`로 빌드한다(`cd <cyclo_intelligence> && GPU_ARCH=blackwell ./docker/container.sh build-policy lerobot`, 약 15분, 47 GB). Docker Compose v5에서는 이 명령이 `--allow=network.host`를 물으며 멈춘다. 그때는 같은 인자로 `docker buildx build --network host --allow network.host --load -f cyclo_brain/policy/lerobot/Dockerfile.amd64 -t robotis/lerobot-zenoh:1.4.2-amd64 --build-arg GPU_ARCH=blackwell ...`를 직접 실행한다(`container.sh`의 `prepare_lerobot_build_metadata`가 만드는 `--build-arg`도 함께 준다).

### 첫 결과 (2026-12-05)

`towel_t1` 시연 50개(20초, 15 fps) 중 48개(11, 27번은 접은 뒤 사람이 다시 펼쳐 뺌), 320×240, ACT 배치 8, 40,000스텝(약 41분). 평가 에피소드 46~49 오프라인 오차: 묶음 예측 7.5°, 매 프레임 예측 3.3°, 기준선 1.8°. 실제 팔에서 반 접기 추론에 성공했다.

## 남은 확인

- 한 팔 모델을 실제 팔로 보낼 때 관문을 어디에 끼울지(아래 「한 팔 내보내기·평가·관문」). 토픽 이름이 걸려 있어 `docs/interfaces.md`에서 먼저 정한다.
- `scripts/model_archive.py`는 양팔 영상 순서를 `top`, `side`로 고정해 검사한다. 실제 Cyclo 변환 결과 `Task_1_towel_t1_*`는 `side`, `top` 순서라 보관 폴더를 만들지 못한다(2026-12-19 확인, P1b 전부터 그랬다).
- Cyclo 변환 결과의 state/action 성분 이름이 `left_joint1` … 인지(실제 녹화 첫 에피소드, `PLAN.md` 3단계 6번)
- 학습 해상도(Cyclo 녹화 영상 크기)에서 SmolVLA 배치와 속도, ACT와 SmolVLA의 실제 팔 성공률 비교(4단계)
- Cyclo 안에서 내보낸 SmolVLA를 LOAD하고 `top`·`side` 매칭이 되는지(이 PC에는 Cyclo가 아직 없다)

## 파일

| 파일 | 내용 |
|---|---|
| `omx_lerobot.py` | 한 팔·양팔 구성(`Layout`), sets.yaml 읽기, 특징 이름, 관절 순서 검사, 행동 나누기, 지시문, 정책별 학습 출발값 |
| `make_synthetic_dataset.py` | 시험용 양팔 수건 개기(T1, T2) / 한 팔 얼음 → 컵(ICE) 데이터셋 |
| `train.py` | 데이터셋 검사 + `lerobot-train` |
| `offline_eval.py` | 학습에 쓰지 않은 에피소드로 열린 고리 평가 |
| `export_cyclo.py` | Cyclo 추론용 체크포인트 내보내기 |
| `resize_dataset.py` | 영상을 줄인 데이터셋 복사본(학습 시간 단축) |
| `test/test_learning.py` | 단위 시험 (`python3 -m unittest learning/test/test_learning.py`) |
