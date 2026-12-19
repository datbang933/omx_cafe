# 한 팔 모방학습 체험 기록 (OMX 한 세트, ACT)

omx-knot(Cyclo Intelligence) 방식으로 한 팔(리더 1 + 팔로워 1)에서 녹화, 변환, 학습, 추론까지 해 본 기록이다.
양팔로 가기 전에 전체 흐름과 막히는 곳을 확인하려는 목적이다. 실제로 겪은 것만 적었다.

## 환경

- Ubuntu 24.04 노트북, NVIDIA RTX 4050 Laptop (VRAM 6 GB), 드라이버 580.x
- Docker Engine 29, NVIDIA Container Toolkit 1.20
- Cyclo Intelligence 1.5.1, LeRobot 워커 이미지 `robotis/lerobot-zenoh:1.4.2-amd64`
- 세트 이름 `left` (웹 화면 로봇 종류 `omx_left`), 카메라 1대(`camera1`, 팔 위에서 내려다보는 구도)

## 순서

| 단계 | 한 일 |
|---|---|
| 1. Docker | `scripts/install_docker.sh` (공식 apt 방식) 실행 후 로그아웃/로그인 |
| 2. 소프트웨어 | `./omx setup` (이미지 약 49 GB), `./omx ports` |
| 3. 녹화 | `./omx start left` 후 웹 화면 Record. Task Num `1`, Task Name `pick_place`, 지시문 영어 한 줄 |
| 4. 변환 | 웹 화면 Data Tools > Convert Dataset, 폴더 `Task_1_pick_place_MCAP` |
| 5. 학습 준비 | `scripts/install_nvidia_toolkit.sh` 후 `./docker/container.sh start-lerobot` (첫 실행은 이미지 빌드, 약 10분 이상) |
| 6. 학습 | 아래 명령 |
| 7. 추론 | `./omx start left --no-leader`, 웹 화면 Inference |

### 녹화

- 에피소드 번호는 Record Start를 누를 때마다 자동으로 올라간다. 같은 작업이면 Task Num을 바꾸지 않는다.
- 저장 위치: `~/cyclo_intelligence/docker/workspace/rosbag2/Task_1_pick_place_MCAP/<에피소드>/`
- 정상 여부는 영상 폴더(`videos/<n>_0/camera1.mp4`) 유무와 `episode_info.json`의 `transcoding_status`가 `done`인지로 봤다.
  카메라가 죽어 있을 때 녹화된 에피소드는 영상 폴더가 없었고 학습 데이터에서 지웠다. 번호에 빈 칸이 생겨도 변환은 문제없었다.
- 20개 녹화. 처음 몇 개는 40초로 길었고, 이후 7~13초로 맞췄다.

### 변환 결과

`~/cyclo_intelligence/docker/workspace/lerobot/Task_1_pick_place_MCAP_lerobot_v30`
에피소드 20개, 3,434프레임, 15 fps.

### 학습

공식 예시는 `steps=60000`, `batch_size=8`이다. 6 GB GPU에서 `batch_size=8`은 메모리 오류 없이 돌았다(약 2.5 GB 사용, 4.2 step/s).
데이터가 적어서 20000스텝으로 줄였다.

```bash
docker exec lerobot_server lerobot-train \
  --dataset.repo_id=local/pick_place \
  --dataset.root=/workspace/lerobot/Task_1_pick_place_MCAP_lerobot_v30 \
  --policy.type=act --policy.chunk_size=50 --policy.n_action_steps=50 \
  --policy.device=cuda --policy.push_to_hub=false --wandb.enable=false \
  --batch_size=8 --steps=20000 --save_freq=5000 --log_freq=200 \
  --output_dir=/workspace/model/lerobot/act_pick_place --job_name=act_pick_place
```

학습 손실: 200스텝 6.751, 5000스텝 0.354, 10000스텝 0.164, 15000스텝 0.119, 20000스텝 0.094.
손실이 낮아도 실제 동작은 별개이므로 추론으로 확인해야 한다.

중간에 노트북이 꺼졌을 때는 마지막 체크포인트에서 이어서 학습했다.

```bash
docker exec lerobot_server lerobot-train \
  --config_path=/workspace/model/lerobot/act_pick_place/checkpoints/last/pretrained_model/train_config.json \
  --resume=true
```

### 추론

1. `./omx start left --no-leader` (팔로워만 켠다. 시작 자세로 가지 않는다)
2. 웹 화면에서 `omx_left` 선택, Set Robot Type, Inference
3. Model `ACT`, LeRobot Docker `Running`, Policy Path
   `/workspace/model/lerobot/act_pick_place/checkpoints/020000/pretrained_model`
4. 3D Sim Deploy로 먼저 확인하고, 괜찮으면 Real Robot Deploy에서 Slow Start를 켠다.

## 겪은 문제와 처리

### 1. 카메라 노드가 시작하자마자 죽는다

`./omx`가 넘기는 `/dev/v4l/by-id/...` 경로는 상대 심볼릭 링크라서 `usb_cam`이 `/dev/../../video2`로 잘못 해석하고
장치를 못 찾는다. `start_cameras`에서 `readlink -f`로 실제 장치(`/dev/video2`)를 넘기면 해결된다.

```bash
device="$(rexec readlink -f "$device")"
```

### 2. 카메라가 중간에 죽는다

CPU가 포화되면 MJPEG 프레임이 깨지고 `usb_cam`이 `Invalid v4l2 format`으로 종료한다. 웹 화면 Topic Monitor에서
`/camera1/image_raw/compressed`가 빨간색이 된다. 브라우저 탭과 3D 패널을 줄이고 카메라 노드를 다시 켰다.
녹화 중에 이 일이 생기면 그 에피소드는 버린다. 자동 재시작은 하지 않았다.

### 3. `./omx ui`가 Cyclo를 이중으로 띄우다 실패한다

증상: `Cyclo Intelligence가 시작되지 않아 세트 설정을 지웠습니다`가 나오고 `omx_left` 설정 파일이 지워진다.
Cyclo 안에 이전 프로세스(`policy_runtime`, `cyclo_data_node`)가 남아 락(`Policy Runtime is already running`)을
쥐고 있어서, 새로 뜬 쪽이 죽고 스크립트가 실패로 판단한다. 실제로는 Cyclo가 이미 떠 있는 경우도 있었다.

수동 복구 절차:

```bash
# 1) 설정 파일 복원 (configs/omx_left_config.example.yaml 참고) 후 등록
cp omx_left_config.yaml ~/cyclo_intelligence/shared/shared/robot_configs/
docker exec cyclo_intelligence bash -ic 'cd /root/ros2_ws && colcon build --symlink-install --paths src/cyclo_intelligence/shared'
# 2) 남은 프로세스 정리
docker exec cyclo_intelligence sh -c 'pkill -INT -f "ros2 launch orchestrator"; sleep 8; pkill -9 -f "ros2 launch orchestrator"; pkill -9 -f main_runtime; pkill -9 -f orchestrator_node; pkill -9 -f cyclo_data_node; pkill -9 -f service_bag_recorder; pkill -9 -f web_video_server; pkill -9 -f rosbridge'
# 3) 한 번만 시작
docker exec -d cyclo_intelligence bash -ic 'mkdir -p /tmp/omx; echo $$ > /tmp/omx/cyclo.pid; exec ros2 launch orchestrator cyclo_intelligence_bringup.launch.py > /tmp/omx/cyclo.log 2>&1'
```

시작 후 로그에 `Available robot types`에 `omx_left`가 있고 `cyclo_data node ready.`가 나오면 정상이다.
근본 수정(종료 시 남은 프로세스 정리, 실패 판정 조건)은 아직 하지 않았다.

### 3-1. 컨테이너를 재시작하면 학습 컨테이너가 꺼진다

재부팅 후에는 `./docker/container.sh start-lerobot`를 다시 해야 한다.

### 4. NVIDIA 런타임이 없으면 학습 컨테이너가 시작되지 않는다

`unknown or invalid runtime name: nvidia`. `scripts/install_nvidia_toolkit.sh`로 설치하면 된다.
Docker가 재시작되므로 팔을 먼저 끄고 한다. 설치 중 이미지 빌드가 돌고 있으면 끝난 뒤에 한다.

### 5. 노트북 뚜껑

학습 중 뚜껑을 닫으려면 절전을 꺼야 한다. 이동 중 배터리로 돌리면 정상 종료될 수 있다(실제로 한 번 학습이 중단됐다).
어댑터를 연결하고 하는 것이 안전하다.

```bash
gsettings set org.gnome.settings-daemon.plugins.power lid-close-ac-action 'nothing'
gsettings set org.gnome.settings-daemon.plugins.power lid-close-battery-action 'nothing'
# 끝나면 'suspend'로 되돌린다
```

## 로봇 없이 확인한 것

`OMX_MOCK=1 ./omx start left --no-leader --no-ui -y`로 가상 팔로워를 켜고, 카메라는 내장 웹캠을 `camera1`로 올리면
`/left/joint_states`와 `/camera1/image_raw/compressed`가 생기고 웹 화면이 `omx_left`를 인식한다.
이 상태에서 3D Sim Deploy가 끝까지 도는지는 확인하지 못했다.

## 아직 안 한 것

- 학습한 모델의 실제 추론 결과(성공률)는 이 문서에 없다.
- VLA는 하지 않았다. ACT는 단일 작업 정책이고 VLA와 다르다. 6 GB GPU로는 큰 VLA 미세조정이 어렵다고 보지만 실측하지 않았다.
- 양팔로 확장할 때 한 팔 데이터셋(관절 6개)은 양팔 협응 학습에 재사용할 수 없다.
