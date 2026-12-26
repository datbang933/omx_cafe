# cafe / omx: OMX 파트

> [omx-dual-arm](https://github.com/konor123/omx-dual-arm) 브랜치 `dhlee`(3f79f0f)에서 가져온 bring-up이다. 한 세트로 시작하고, 세트를 `left`/`right` 둘로 적으면 양팔 기능이 그대로 켜진다.
> 아래 원래 설명에서 `git clone … omx-dual-arm`은 이 저장소의 `omx/` 폴더로 읽는다. 컨테이너 안 경로는 `/opt/cafe-omx`다.


ROBOTIS OMX 두 세트(리더 2대, 팔로워 2대)를 한 PC에서 함께 구동하고, 모방학습 웹 화면(Cyclo Intelligence)까지 명령 하나로 켠다.

## 필요한 것

- Ubuntu 22.04 또는 24.04를 직접 설치한 PC와 조립한 OMX. 팔과 카메라는 [Hardware Setup](https://docs.robotis.com/docs/systems/omx/quick_start_guide/setup_hardware)대로 연결한다.
- [Docker Engine](https://docs.docker.com/engine/install/ubuntu/) 24 이상과 Git. Docker는 [sudo 없이](https://docs.docker.com/engine/install/linux-postinstall/#manage-docker-as-a-non-root-user) 쓸 수 있어야 한다.
- 디스크 여유 50 GB 이상. 내려받는 두 이미지가 약 49 GB를 차지한다.
- 학습과 추론에는 NVIDIA 그래픽 카드(메모리 6 GB 이상)와 RAM 16 GB 이상이 필요하다. 녹화까지는 그래픽 카드가 없어도 된다.

## 처음 한 번

```bash
git clone https://github.com/konor123/omx-dual-arm
cd omx-dual-arm
./omx setup
./omx ports
```

`./omx setup`은 로봇 소프트웨어(`open_manipulator`)와 Cyclo Intelligence를 받고 두 컨테이너를 시작한다. 도중에 비밀번호를 물으면 입력한다. 내려받는 양이 많아 시간이 걸린다. RTX 50 시리즈처럼 Blackwell 세대 그래픽 카드가 있으면 `GPU_ARCH=blackwell`로 Cyclo 컨테이너를 만든다. 웹 화면에서 빌드하는 학습 모델 이미지가 이 값을 써야 그 카드에서 돈다. 터미널에서 모델 이미지를 빌드할 때도 `GPU_ARCH=blackwell ./docker/container.sh build-policy lerobot`처럼 같은 값을 준다.

`./omx ports`는 어느 보드가 어느 팔인지 찾는다. 화면의 안내대로 한 세트씩 리더와 팔로워를 손으로 조금 움직이면 된다. 이어서 위에서 내려다보는 카메라(`top`)와 그리퍼에 달린 손목 카메라(`wrist`)의 번호를 고른다. 번호 대신 Enter를 누르면 그 카메라는 지금 설정을 그대로 둔다. 결과는 `configs/sets.yaml`에 적힌다. 다시 실행해도 그 파일에 적어 둔 카메라 설정, 묻지 않은 다른 카메라 항목, `data_dir`는 지우지 않는다. 묻는 카메라 목록은 `scripts/config_tool.py`의 `CAMERA_ROLES` 한 곳에 있다. 정한 세트 이름은 팔에 라벨로 붙여 둔다. 케이블을 다른 PC에 옮겨 꽂거나 팔을 바꾸면 다시 실행한다.

## 켜기

```bash
./omx start
```

팔로워가 스스로 움직인다. 팔로워 주변을 비우고, 팔로워의 12 V 플러그를 손이 닿는 곳에 둔 뒤 실행한다. 급할 때는 플러그를 뽑는다.

1. Zenoh와 카메라가 켜진다. 카메라 설정이 늦게 들어가는 동안 최대 5초 다시 읽고, 그래도 `sets.yaml`과 다르면 팔을 켜지 않고 끝난다.
2. 팔로워가 켜진다. 켜는 모든 팔로워의 1번 관절(베이스)이 작업 방향에서 ±90° 안인지 먼저 본다. 하나라도 벗어나거나 값을 읽지 못하면 어느 팔도 움직이지 않고 모든 팔을 끈 뒤 끝난다. 화면에 어느 세트의 어느 팔인지와 읽은 값이 나온다.
3. 팔로워가 시작 자세로 움직인다(약 10초). 베이스 관절은 있던 자리에 둔다. 세트가 둘 이상이면 한 세트씩 차례로 움직인다. 한 세트가 30초 안에 시작 자세를 끝내지 못하면 그 세트와 뒤 세트의 리더를 켜지 않고 멈춘다. 1번 관절 밖의 관절과 그리퍼가 모두 0에서 0.15 rad 안인 자세로 켜면 생길 수 있다. 팔로워를 손으로 받치고 `./omx stop`을 실행한 뒤, 팔을 다른 자세로 내려놓고 다시 켠다.
4. 리더가 켜진다. 이때는 아직 팔로워와 연결되지 않는다.
5. 리더를 팔로워와 같은 모양으로 접는다. 다섯 관절이 모두 0.5 rad 안으로 가까워지면 리더와 팔로워의 1번 관절을 한 번 더 보고 연결한다. 그때부터 팔로워가 리더를 따라간다. 아직 먼 관절과 차이가 화면에 나온다. 이 검사에 걸리면 리더를 잇지 않는다. 팔로워는 시작 자세로 들려 있으니 손으로 받치고 `./omx stop`을 실행한다.
6. 웹 화면이 열린다. 로봇 종류에서 `omx_left`처럼 쓸 세트를 고르고 **Set Robot Type**을 누른 뒤, 왼쪽 메뉴에서 **Record**를 누른다. 카메라 화면이 보이고 Topic Monitor의 점이 모두 초록색이면 준비된 것이다.

켜는 도중에 Ctrl + C로 그만두거나 오류가 나면, 팔로워가 아직 움직이지 않았을 때는 팔을 끈다. 팔로워가 시작 자세로 움직이기 시작한 뒤에는 떨어지지 않게 힘을 둔 채 멈춘다. 그때는 팔로워를 손으로 받치고 `./omx stop`을 실행한다. 확인 질문에 답하지 못하는 환경(입력이 끊긴 경우)에서는 시작하지 않는다.

`--no-leader`로 켤 때도 같은 1번 관절 검사를 통과해야 준비됐다고 알리고 웹 화면을 연다.

팔이 켜지면 모터 상태 기록(온도, 부하·전류, 하드웨어 오류, 공급 전압)도 켜진다. 팔을 구동하는 동안에는 다른 터미널에서 `./omx monitor`를 띄워 둔다. 60 °C 이상, 하드웨어 오류, 읽기 실패, 기록 끊김이 생기면 크게 알린다. 알림이 나오면 PLAN.md 2단계의 즉시 멈추는 기준대로 사람이 멈춘다. 구동 중인 기록은 `~/open_manipulator/docker/workspace/omx-data/monitor/`에 쌓이고(파일 이름은 켠 시각, UTC), `./omx stop` 때 `configs/sets.yaml`의 `data_dir` 아래 `monitor/`로 복사된다. 켜져 있는 동안에는 `data_dir`에 새 파일이 없는 것이 정상이다. 가상 하드웨어에는 모터 상태가 없어 기록을 켜지 않는다. `./omx start --no-monitor`는 기록을 켜지 않는다. 기록이 제어 주기에 주는 영향을 잴 때만 쓴다.

한 세트만 켜려면 이름을 붙인다.

```bash
./omx start left
```

### 그리퍼 맞추기

리더 그리퍼와 팔로워 그리퍼는 움직이는 폭이 달라, 리더를 끝까지 닫아도 팔로워가 덜 닫히거나 팔로워가 기계적 끝을 계속 밀 수 있다. `configs/sets.yaml`의 세트에 `leader_gripper_map`을 적으면 리더가 보내는 그리퍼 명령을 선형으로 옮긴다(`scripts/gripper_map.py`).

```yaml
    leader_gripper_map:
      leader: [0.193, -2.313]   # 리더 joint_states 그리퍼 값 [끝까지 닫음, 끝까지 엶]
      follower: [-0.10, 1.0]    # 팔로워 그리퍼 명령 [닫힘, 열림]
```

1. 맵 없이 그 세트를 켜고, 리더 그리퍼를 끝까지 닫은 채와 끝까지 연 채로 `/<세트>/leader/joint_states`의 `gripper_joint_1` 값을 읽어 `leader`에 적는다.
2. 팔로워는 값이 클수록 열린다. `follower`의 닫힘은 손가락이 맞닿는 값(이 팔은 −0.106)보다 조금 크게, 열림은 upstream의 열림 1.0으로 둔다. 기계적 끝보다 바깥을 명령하면 그 끝에 닿은 동안 모터가 계속 밀어 뜨거워진다. 천을 집으면 두께만큼의 위치 차로 쥐는 힘이 생긴다.
3. 다시 켜고 두 끝에서 팔로워 명령이 `follower`의 두 값이 되는지 본다.

맵은 리더 보드에 딸린 값이라 `./omx ports`를 다시 해도 그 보드를 따라간다. 녹화되는 행동도 맵을 거친 명령이므로, 바꾸면 그 전 시연과 그 뒤 시연의 그리퍼 값이 달라진다. 시연을 모으기 전에 정한다. 맵에는 upstream 명령 브로드캐스터에 `scales` 파라미터를 더하는 패치(`patches/open_manipulator/`)가 필요하고, `./omx setup`이 적용·빌드한다. 패치 없이 맵이 있으면 `./omx start`가 팔을 켜지 않는다.

리더를 움직였는데 다른 세트의 팔로워가 따라오면 `./omx stop` 뒤에 `./omx ports`를 다시 실행한다.

## 끄기

```bash
./omx stop
```

프로그램을 끄면 팔로워에 힘이 풀린다. 먼저 팔로워 그리퍼를 테이블에 내려놓는다.

정책 명령 관문, 웹 화면, 모터 상태 기록, 카메라, 팔 프로그램, Zenoh 순으로 끈다. 관문의 기록은 `data_dir` 아래 `gate/`로 복사된다. 15초 안에 끝나지 않은 로봇 프로세스(팔 제어, 연결 가드, 충돌 방지, 관절 이름 중계, 정책 명령 관문, 카메라)가 있으면 그 이름을 보이고 종료 코드 1로 끝난다. 그때는 `./omx status`로 확인한다.

## 관절 값 보기

```bash
./omx joints
```

팔 프로그램이 꺼져 있을 때만 쓴다. 네 팔의 관절 값을 모터가 보낸 정수 그대로와 rad, 도로 보이고, 1번 관절이 ±90° 안인지, 보드별 공급 전압을 0.2초마다 새로 보인다. 팔로워는 `configs/guard.yaml`이 있으면 작업대에서 가리키는 방향도 보인다. 모터에 쓰지 않고 읽기만 한다. Ctrl + C로 끝낸다. 도는 동안에는 `./omx start`와 `./omx ports`가 거부한다(같은 보드를 두 프로그램이 열지 않는다). 1번 관절 값은 한 바퀴 안으로 접지 않으므로, 한 바퀴 어긋난 베이스는 360° 가까운 값으로 보인다.

## 충돌 방지

충돌 방지는 기본으로 꺼져 있다. `./omx start`로 두 세트 이상을 켜면 리더(또는 정책) 명령이 팔로워로 바로 가고, `configs/guard.yaml`도 보지 않는다. 시작할 때 `충돌 방지: 꺼짐 (기본)`을 알리고 한 번 확인을 받으며(`-y`로 생략), 두 팔이 부딪혀도 아무것도 막지 않는다. 이때는 `./omx pose`를 쓸 수 없고, 시작 자세 경로도 검사하지 않는다. 1번 관절 검사와 연결 가드는 그대로 돈다. `--no-guard`도 받는다(기본과 같다).

`./omx start --guard`로 두 세트 이상을 켜면 충돌 방지(`omx_collision_guard`)가 함께 켜지고 `./omx start`가 `충돌 방지: 켜짐`을 출력한다. 이때는 `configs/guard.yaml`이 있어야 한다. 이 파일이 없거나 켜는 세트가 빠졌거나 값이 맞지 않으면(`stop_clearance`가 `clearance`보다 큼, 수가 아니거나 유한하지 않음) `./omx start`가 보드를 찾기 전에 끝나고 어느 팔도 켜지 않는다. 아래는 충돌 방지를 켰을 때의 동작이다.

1. 팔로워로 가는 명령(리더, 웹 화면의 모델 추론, 다른 프로그램)은 모두 충돌 방지를 거친다. 팔로워가 지금 자세에서 그 명령까지 가는 동안 다른 팔로워와 `clearance`보다 가까워지면 그 명령을 보내지 않고 팔로워를 그 자리에 세운다. 다른 팔로워가 가고 있는 자세까지 함께 따진다.
2. 선 팔로워는 리더를 팔로워 자세 가까이(관절마다 0.5 rad 안) 되돌리면 다시 따라간다. 연결할 때와 같은 기준이라 팔로워가 튀지 않는다.
3. 두 팔이 이미 `clearance`보다 가까우면 간격을 줄이지 않는 명령만 따른다. 떼어 놓는 쪽으로 움직이면 따라가고, 그 밖에는 팔로워가 그 자리에 머문다.
4. 시작 자세는 한 세트씩 움직이고, 움직이기 전에 그 길을 검사한다. 다른 팔로워에 가까워지는 길이면 그 세트와 뒤 세트는 시작 자세로 움직이지 않고 `./omx start`가 멈춘다. `./omx stop` 뒤에 팔을 손으로 떼어 놓고 다시 켠다.
5. 명령을 거치지 않는 움직임(시작 자세)도 지켜본다. 두 팔이 `stop_clearance`보다 가까워지려 하면 모든 팔로워를 그 자리에 세운다. 아주 느린 움직임은 간격이 `stop_clearance`보다 `drift`만큼 더 줄었을 때 세운다.
6. 관절 상태가 끊겼거나, 수가 아닌 값이 왔거나, 1번 관절이 ±90° 밖인 팔로워에는 명령을 보내지 않는다. 다른 팔로워의 명령은 그 팔로워의 자세를 넣어 계속 검사한다.
7. `./omx start`의 1번 관절 검사는 충돌 방지가 모든 팔로워의 유효한 관절 상태를 받고 있을 때만 통과한다.
8. 켜져 있는 동안 충돌 방지 프로그램이 끝나면 팔로워는 새 명령을 받지 않는다. launch가 두 팔로워에 지금 자세를 보내고 진행 중인 궤적 액션을 취소한 뒤, 1초 동안 멈춰 있으면 `stop confirmed`, 아니면 `stop not confirmed`를 남긴다. 그때는 팔로워를 손으로 받치고 `./omx stop`을 실행한다. `./omx stop`으로 끌 때는 이 정지가 돌지 않는다.

녹화는 리더가 보낸 명령을 행동으로 저장한다. 팔로워가 선 적이 있는 시연은 버린다.

### configs/guard.yaml

`configs/guard.example.yaml`을 복사해 실제 배치에 맞게 고친다. 예시는 두 팔을 300 mm 떨어뜨려 나란히 놓고 같은 방향으로 일하게 한 배치다. 길이는 mm, 각도는 도다. 모든 세트가 작업대 위의 같은 좌표를 쓴다.

| 키 | 뜻 |
|---|---|
| `clearance` | 이보다 가까워지는 명령은 보내지 않는다. 기본 20 |
| `stop_clearance` | 두 팔이 이보다 가까워지려 하면 모두 세운다. 기본 10 |
| `lookahead` | 지금 속도로 몇 초 앞까지 내다볼지(초). 0\~1. 기본 0.15 |
| `velocity_deadband` | 0.1초 동안 이보다 덜 움직인 관절은 멈춘 것으로 본다(도). 0\~5. 기본 0.3. 팔이 서 있는데 잡음 때문에 모두 서면 올린다 |
| `drift` | 아주 느린 접근은 간격이 `stop_clearance`보다 이만큼 더 줄었을 때 세운다. `stop_clearance`보다 작아야 한다. 기본 3 |
| `sets.<세트>.base` | 베이스 회전축(1번 관절 축)이 작업대와 만나는 점 `[x, y, z]` |
| `sets.<세트>.yaw` | 1번 관절 값이 0일 때 팔이 뻗는 방향. x축에서 시계 반대 방향으로 잰다. 베이스를 반대로 고정해 1번 관절이 약 −π일 때 작업 방향을 보면, 작업 방향에 180을 더한다 |
| `sets.<세트>.holds` | 그리퍼에 든 물체. 빠뜨린 물체는 검사하지 않는다 |

간격은 팔을 감싸는 캡슐 사이에서 잰다. 캡슐은 공식 OMX-F 3D 모델의 모든 점을 1 mm 안팎의 여유로 감싼다.

`holds`의 좌표는 손목 기준이다. 원점은 4번 관절 축, x는 그리퍼 끝 방향, z는 5번 관절이 0일 때 그리퍼의 위쪽이다. 5번 관절을 돌리면 함께 돈다.

| 모양 | 쓰는 법 |
|---|---|
| `capsule: {from: [x, y, z], to: [x, y, z], radius: r}` | 원기둥(컵 등)은 `from`과 `to`를 양 끝 면의 중심에, `radius`를 원기둥 반지름으로 둔다 |
| `sphere: {center: [x, y, z], radius: r}` | 공 |
| `bowl: {center: [x, y, z], rim_radius: r, depth: d}` | 오목한 그릇. `center`는 테두리 원의 중심이고 그릇은 손목 z 쪽으로 열린다 |

### 확인

```bash
./omx guard
```

팔이 꺼진 상태에서 실행한다. 팔로워 12 V 전원은 켜 둔다. 모터에 쓰지 않고 읽기만 한다. 팔로워마다 팔이 가리키는 방향과 그리퍼 끝의 작업대 좌표, 두 팔 사이에서 가장 가까운 곳과 간격이 나온다.

1. 팔로워 하나를 손으로 움직여 그리퍼 끝을 작업대의 알고 있는 점에 댄다. 화면의 좌표가 그 점과 10 mm 안에서 맞아야 한다.
2. 두 팔로워의 그리퍼를 맞댄다. 간격이 0 mm 가까이 나와야 한다.
3. 맞지 않으면 `base`와 `yaw`를 고친다.

켜져 있는 동안의 상태는 `./omx status`에 나온다. `/collision_guard/gap`(두 팔 사이 간격, m)과 `/collision_guard/state` 토픽으로도 볼 수 있다. `/collision_guard/state`는 0.5초마다 나오는 JSON이다.

```json
{"gap_m": 0.162, "followers": {"left": {"mode": "follow", "has_state": true, "joint1_ok": true, "last_state_time": 1796371732.05}, "right": {"mode": "held", "has_state": false, "joint1_ok": true, "last_state_time": 1796371733.61}}}
```

`mode`는 `follow`(명령을 따름)나 `held`(세움), `has_state`는 유효한 관절 상태를 받고 있는지, `joint1_ok`는 최근 1번 관절이 ±90° 안인지(상태가 없으면 `null`), `last_state_time`은 마지막 유효한 상태의 ROS 시각(초)이다.

충돌 방지는 판정이 날 때마다 `/collision_guard/events`에 JSON 한 건을 바로 낸다. 로그는 세트마다 1초에 한 줄로 묶이지만 사건은 묶이지 않는다.

```json
{"time": 1796371732.05, "arms": ["left"], "kind": "reject", "reason": "left finger would hit right forearm"}
```

`kind`는 `reject`(명령을 넘기지 않음), `hold`(그 자리에 세움), `stop`(두 팔 모두 멈춤. `arms`에 두 세트)이다. 거부하면서 세웠으면 두 건이 나온다.

한 세트만 켜면 충돌 방지는 꺼진다. 꺼진 팔의 위치를 알 수 없어서다.

## 녹화, 학습, 추론

공식 [Imitation Learning](https://docs.robotis.com/docs/systems/omx/imitation_learning/setup) 문서의 순서를 그대로 따르고, 아래 부분만 바꿔서 한다.

| 공식 문서 | 이 저장소 |
|---|---|
| Setup 1\~3번 (Cyclo Intelligence 설치와 시작) | `./omx setup` |
| Setup 4번 (터미널 네 개: Zenoh, 팔, 카메라, Cyclo Intelligence) | `./omx start left` |
| 웹 화면에서 `omx_f` 선택 | `omx_left`처럼 켠 세트를 선택 |
| Training 2번 (팔 끄기) | `./omx stop` |
| Inference 1번 (리더 없이 전부 켜기) | `./omx start left --no-leader` |

1. **녹화**: `./omx start left`로 켜고 [Recording](https://docs.robotis.com/docs/systems/omx/imitation_learning/data_recording)을 따른다. 데이터셋 변환도 같은 문서에 있다.
2. **학습**: `./omx stop`으로 끄고 [Training](https://docs.robotis.com/docs/systems/omx/imitation_learning/model_training)의 1번(그래픽 카드 확인), 3번(AI 프로그램 시작), 4번(학습)을 따른다.
3. **추론**: `configs/dual_arm.example.yaml`을 `configs/dual_arm.yaml`로 복사해 값을 확인하고(한 팔도 이 파일을 쓴다), `./omx start left --no-leader`로 팔로워만 켜고 [Inference](https://docs.robotis.com/docs/systems/omx/imitation_learning/model_inference)의 2번부터 따른다. 팔로워는 시작 자세로 가지 않고 있던 자세에서 힘만 들어간다. 새 모델은 실제 팔보다 먼저 3D Sim Deploy로 확인한다.
   - 정책은 `/left/policy/joint_trajectory`로 낸다. Cyclo 컨테이너의 정책 명령 관문(`policy_gate.py --set left`)이 관절 범위·스텝당 이동량을 검사해 `/left/leader/joint_trajectory`로 넘긴다. 관절 상태, `sets.yaml`의 카메라 영상, 모터 상태 기록이 끊기면 팔을 멈추고 추론에 STOP을 보낸다. 모터 상태 기록이 없으면(`--no-monitor`, 세트 이름이 `left`·`right`가 아님) 관문은 목표를 보내지 않는다.
   - 리더로 켜면(`--no-leader` 없이) 관문은 켜지지 않고, `policy_record_relay.py`가 리더 명령을 `/left/policy/joint_trajectory`로 복사해 녹화한다. 리더를 켠 채 추론하면 정책 목표는 팔로워에 닿지 않는다.

### 두 팔을 한 정책으로 (omx_dual)

주의: 양팔(`omx_dual`)·학습 경로(`scripts/dual_arm.py`, `policy_gate.py`, `model_archive.py`, `learning/`)는 아직 카메라 이름이 `top`/`side`로 고정되어 있다. 한 팔의 `top`/`wrist`와 맞지 않는다.

세트 이름이 `left`, `right`이면 웹 화면에 두 팔을 한 로봇으로 묶은 `omx_dual`이 함께 등록된다. 상태와 행동은 각각 12개(왼팔 6개 다음 오른팔 6개)이고, 관절 이름은 `left_joint1` … `right_gripper_joint_1`이다. 관절 이름 중계(`scripts/dual_relay.py`)가 두 팔의 같은 이름을 팔별 이름으로 바꿔 `/omx_dual/<세트>/...`에 낸다.

1. **녹화**: `./omx start`로 두 세트를 켜고 웹 화면에서 `omx_dual`을 고른다. 행동은 리더 목표(충돌 방지를 켰으면 충돌 방지에 들어가기 전의 값), 상태는 팔로워의 실제 값이다. 충돌 방지를 켰으면 충돌 방지 사건(`/collision_guard/events`)도, 그리고 중계 전의 원본 토픽도 에피소드에 함께 기록된다.
2. **추론**: `configs/dual_arm.example.yaml`을 `configs/dual_arm.yaml`로 복사해 값을 확인하고 `./omx start --no-leader --guard`로 켠다(`./omx pose`를 쓰려면 `--guard`가 있어야 한다). 정책 명령 관문(`scripts/policy_gate.py`)이 Cyclo 컨테이너에서 켜진다. 모델의 목표는 관문(두 팔 짝짓기, 관절 범위, 스텝당 이동량)을 거쳐 팔로워로 가고, 충돌 방지를 켰으면 충돌 방지도 거친다. 충돌 방지가 팔을 세우거나 두 팔을 멈추면, 모터 경보·상태 끊김이나 관절 상태·영상이 끊기면 관문이 두 팔을 멈추고 추론에 STOP을 보낸다. 다시 하려면 웹 화면에서 추론을 다시 시작한다. 정지가 확인되지 않으면 관문은 `./omx stop` 때까지 목표를 막는다.
3. 추론을 시작하기 전에 `./omx pose start`로 두 팔을 시작 자세로 옮긴다. Cyclo의 시작 자세 맞추기(`initial_pose_sync`)는 쓰지 않는다.

`configs/dual_arm.yaml`의 값은 모두 출발값이다. 가상 하드웨어 추론과 실제 팔의 첫 실행에서 정한다(SPEC-300 3절). 처음 실제 팔에서 모델을 돌릴 때는 스텝당 이동량을 줄인 채 시작한다.

## 에피소드 자세

```bash
./omx pose start    # 또는 end, wait
```

`./omx start --no-leader --guard`로 두 세트를 켠 뒤 쓴다. 충돌 방지 없이 켰으면 거부한다. `configs/poses.yaml`의 자세(도 단위, 세트마다 6개 값)로 두 팔로워를 한 팔씩 옮긴다. 리더가 연결돼 있거나, 다른 프로그램이 팔로워 명령을 보내고 있거나, 정책이 팔을 움직이는 중이거나, 1번 관절 검사를 통과하지 못했거나, 충돌 방지가 준비되지 않았으면 어느 팔도 움직이지 않는다. 실제 팔이면 움직이기 전에 확인을 묻고, 60초 안에 Enter가 없으면 그만둔다(`-y`로 생략). 다른 `./omx pose`가 돌고 있으면 시작하지 않고, `./omx pose`를 Ctrl + C로 끊거나 `./omx stop`을 실행하면 컨테이너 안의 자세 명령도 끝난다. 첫 팔이 도착해야 둘째 팔을 옮기고, 충돌 방지가 거부하거나 시간 안에 도착하지 않으면 그 자리에서 멈추고 사유를 알린다. 속도와 도착 허용 오차는 `configs/dual_arm.yaml`의 `pose`다.

```yaml
poses:
  start:
    left: [0, -60, 60, 60, 0, 30]     # joint1 … joint5, gripper_joint_1 (도)
    right: [0, -60, 60, 60, 0, 30]
  end: ...
  wait: ...
```

## 저수준 도구 (한 팔)

고수준 계획(Claude)이 부르는 팔·그리퍼 명령이다(`docs/plan/2026-12-21-rua-pick-place.md` R2). 결과는 JSON 한 줄, 실패는 `error`(code, reason, detail)와 종료 코드로 돌려준다.

```bash
./omx skill state                  # 관절 값, 손끝 위치(mm), 그리퍼(측정·마지막 명령), 작업대 면 z, 손가락 최저점, 관문 상태
./omx skill look                   # 카메라마다 최신 영상을 파일로 (팔 안 움직임)
./omx skill move_to 200 0 40       # 손끝을 베이스 좌표 (x, y, z) mm로. --pitch 90(수직, 기본) --yaw 도 | --roll rad
./omx skill move_by 0 0 -10        # 지금 손끝에서 상대 이동. 한 번에 최대 30 mm
./omx skill move_joints 0 0.2 0.3 1.2 0   # joint1~5 rad, 그리퍼는 그대로
./omx skill open | close | grip 0.5      # grip: 0 = 닫힘, 1 = 열림
./omx skill home
./omx skill park --speed 0.15      # 끄기 전에: 그리퍼 닫기 → 위로 → 접은 자세. --speed 는 모든 움직이는 명령에
./omx skill move_to 200 0 40 --dry-run   # 보내지 않고 궤적과 검사 결과만
```

**park는 고치는 중이라 쓰지 않는다(2026-12-26 첫 실제 park에서 joint4가 걸림). 팔로워를 손으로 받치고 `./omx stop`.** 리더 없이 켠 팔로워는 끄는 순간 힘이 빠져 처진다. 낮은 자리에서 끄면 그리퍼가 작업대에 닿는다(R3에서 벌어진 그리퍼가 카펫에 처박힘).
- `park`: 그리퍼를 닫고(`park.close_gripper`, 쥔 물체는 쥔 채), 손끝을 작업대 면 위 `park.lift_mm`까지 곧장 올린 뒤(이미 높으면 생략, 못 올리면 `home`), `park.q_rad`로 접는다. 접은 자세는 꺼진 쉬는 자세(joint2 -1.80, joint3 1.73, joint4 1.59) 바로 옆이라 꺼도 약 0.1 rad만 내려앉는다. 이미 park(쉬는 자세 포함)면 아무것도 보내지 않는다.
- park 끝점은 작업 공간 상자를 보지 않는다. 경로의 관절 한계·작업대 검사는 그대로이고, 팔·손가락은 베이스 좌표 z `park.floor_mm` 위(팔이 선 면)여야 한다. 접은 자세는 `model.py` 캡슐로 손과 몸통이 겹치므로(쉬는 자세 59.6 mm, park 48.6 mm), 겹침은 경로 끝에서만 생겨 park 쪽으로만 늘어야 하고 `park.max_self_overlap_mm`을 넘지 않아야 한다(쉬는 자세에서 나올 때 규칙의 반대).
- joint4가 `move.joint4_max_rad`(1.85)를 넘는 명령은 팔을 움직이는 모든 도구에서 거부한다(`joint4`). `home`(1.92)과 손끝 z 약 130~140 mm를 넘는 수직 자세도 해당한다. 더 높이 가려면 `--pitch`를 줄인다. 그리퍼 명령은 팔을 움직이지 않아 제외다.
- `./omx stop`: 리더 없이 켰으면 팔로워가 park(joint2~4가 `park.tolerance_rad` 안)인지 읽어 보고, 아니면 경고를 보인 뒤 확인을 받는다. 막지는 않는다(비상 정지). 리더 모드는 전과 같다.

**처짐 보정 (`correct`, move_to·move_by):** 도착 뒤 팔이 멈추기를 기다려(`correct.settle_s`) 측정 관절의 손끝(FK)과 목표의 차이를 잰다. `correct.threshold_mm`(3 mm)보다 크면 보내는 목표를 그 차이만큼 반대로 옮겨 다시 보낸다(최대 `correct.max_rounds` 2번). 한 번 옮길 양이 `correct.max_step_mm`(20 mm)를 넘으면 보내지 않는다. 옮긴 목표도 상자·관절 한계·경로 검사를 다시 거치고, 거부되면 보내지 않는다. 결과 JSON의 `correction`: `error_before_mm`, `error_after_mm`, `rounds`, `status`(ok, max_rounds, too_large, refused, off), `history`. 끄려면 `correct.enabled: false` 또는 `--no-correct`.
- **이 보정은 관절이 무게로 덜 가는 것(관절 추종 처짐)만 고친다.** 측정 관절 값으로 계산한 손끝을 목표에 맞추므로, 모델과 실제 팔의 차이(관절 0점, 링크 길이, 팔이 선 높이)는 보이지 않고 고쳐지지 않는다. R3 P1에서 자로 잰 손끝은 FK보다 앞으로 약 14 mm, 아래로 약 13 mm 더 나가 있었다. 이 차이는 R4 카메라 보정이나 높이 실측으로 따로 다룬다.
- 보정 뒤 `move_by`는 옮긴 목표가 아니라 원래 목표에서 잰다(지난 명령의 `goal_mm`을 `/tmp/omx/skill_<세트>.json`에 둔다).
- 도착 판정은 전처럼 관절 rad(`arrive.tolerance_rad`)로 한다. 결과에 손끝 오차 `tcp_error_mm`, `tcp_error_xyz_mm`도 적는다(보고만).

**출발 자세와 그리퍼 유지 (R2c):** 명령마다 지난 명령(`/tmp/omx/skill_<세트>.json`, `./omx start`가 지움)과 지금 측정값으로 출발 자세를 정한다.
- 그리퍼: 지난 명령 뒤 그리퍼가 손으로 움직여지지 않았으면(측정값이 그때와 `arrive.gripper_tolerance_rad` 안) **늘 마지막 그리퍼 명령(open·close·grip 결과)에서 출발하고 그 값을 유지한다.** 그래서 큐브를 쥔 채(명령 -0.10, 측정 0.3) move_to·move_by·보정·park를 해도 도구가 보내는 그리퍼 값은 -0.10 그대로다. 지난 명령이 없거나 그 뒤 그리퍼가 움직였으면 측정값. 결과 JSON `gripper_from`(last_command | measured), `state`의 `gripper_command`.
- 팔 관절: 지난 명령 뒤 팔이 그대로이고(측정값이 그때와 `arrive.tolerance_rad`/2 안) 측정값이 지난 명령의 `arrive.tolerance_rad` 안이면 지난 명령에서 출발한다(`start_from: last_command`). 처짐(높은 자세 0.03~0.05 rad) 때문에 예전 허용 0.025로는 거의 늘 측정값에서 출발했고, 그러면 팔이 먼저 처짐만큼 더 내려앉았다. 도착한 명령은 정의상 이 허용 안이다.
- 그리퍼 명령(open·close·grip)은 팔을 그대로 둔다. 다만 쉬는 자세처럼 관절이 관문 한계 밖(0.1 rad 안)이면 팔 목표를 가장 가까운 한계로 잘라 보낸다(`arm_clipped`, 쉬는 자세 joint3 1.729 → 1.65). 관문이 한계 밖 목표를 버리기 때문이다. 그리퍼 명령의 경로 검사는 "시작보다 어떤 값도 나빠지지 않을 것"이다(쉬는 자세는 모델상 손·몸통이 이미 겹쳐 있어 끝 자세 검사를 통과할 수 없다). 시작이 깨끗하면 보통 검사와 같다.
- **관문 새 시도 시작점 (R2d):** 명령 사이를 1 s(`gate.idle_gap_s`) 넘게 쉬면 관문은 새 시도를 시작한다. R2d 전에는 새 시도의 첫 목표를 늘 측정값에서부터 `max_step`씩 옮겨, 큐브를 쥔 채면 처음 약 0.2 s 동안 관문 출력 그리퍼가 측정값(0.28)에서 -0.10으로 내려오고(쥔 힘이 풀림) 팔도 처진 자리 쪽으로 잠깐 명령됐다. 이제 `configs/dual_arm.yaml`에 `resume` 절이 있으면, 팔로워 측정값이 지난 시도의 마지막 관문 출력 근처일 때 **지난 출력에서** 시작한다(팔로워는 그 값을 아직 명령으로 쥐고 있으므로 새로 보내는 것이 없다).
  - 관절 1~5가 모두 `resume.arm_rad`(예시 0.08) 안이어야 팔이 지난 출력에서 시작한다. 그때 그리퍼는 `gripper_rad`(0.08) 안이거나, 명령보다 `gripper_held_rad`(0.6)까지 **더 열려 있으면**(물체에 막혀 닫히지 못함 = 쥐고 있음) 지난 출력에서. OMX 그리퍼는 값이 작을수록 닫힌다.
  - 지난 출력이 없거나, `max_age_s`(300 s)보다 오래됐거나, 관절 범위 밖이거나, 팔이 허용값 밖으로 움직였으면 측정값에서(예전과 같음). 관문 정지(모터 경보·입력 끊김·충돌 방지), 운전자 확인, `./omx pose` 뒤에는 지난 출력을 잊는다.
  - 어느 쪽으로 시작했는지 시도 기록(`policy_gate_trials.jsonl`)의 `start_from`(`arm`, `gripper`, `why`: near | gripper_held | no_last_output | old | arm_moved | gripper_moved | last_output_out_of_range | no_resume_config, `diff`, `age_s`)과 관문 로그에 남는다.
  - 범위 검사(reject/clamp), 메시지당 이동량 한도, 정지·늦은 메시지 처리는 그대로다. 두 세트·양팔(omx_dual)은 팔마다 따로 정한다.
  - `resume` 절은 선택이다. **없으면 예전처럼 늘 측정값에서 시작한다.** `configs/dual_arm.example.yaml`에 예시 값이 있다. 이 PC의 `dual_arm.yaml`에는 넣었다(R2e).

**접은 자리에서 시작하기 (R2e):** 켜기 전에(팔이 꺼진 상태) 팔을 아래 모양으로 두고 `./omx joints --once`로 팔로워 값을 본다.

| 관절 | 값 | 눈으로 |
|---|---|---|
| joint2 | -103° ~ -97° | 위팔이 뒤로 누워 있되 팔꿈치 축이 어깨 축보다 1.5~2.5 cm 높다 |
| joint3 | +86° ~ +94° | 팔뚝이 앞쪽으로 살짝 들려 있다(손목이 팔꿈치보다 2~3 cm 높다) |
| joint4 | +97° 이하 | 손끝이 바로 아래나 조금 앞을 본다. 몸통 쪽으로 접히지 않는다 |
| 그리퍼 | 닫힘 | 손가락이 맞닿아 있다. 벌어져 있으면 접힌 자리에서 `close`가 대부분 거부된다 |

- 관절 한계 밖 0.1 rad(약 6°)까지는 한계로 되돌리며 시작한다. 더 나가 있으면 거부하고 어느 관절을 어느 쪽으로 몇 도 옮길지 알린다.
- 이미 손·몸통 모델이 겹친 채 시작할 때만, 겹침이 시작보다 `start_overlap.slack_mm`(0.5 mm, 상한 1 mm)까지 깊어지는 것을 허용한다. 명령을 이어도 쌓이지 않는다. 관절 한계와 작업대 검사에는 여유가 없다.
- 그리퍼가 관문 하한(-0.11)보다 더 닫힌 채 시작하면 팔 명령도 닫힘 명령(-0.10)을 보낸다.

**높이:** 모든 z는 베이스 좌표다. `state`와 움직인 결과에 `table_z_mm`(작업대 면 z), `finger_low_mm`(실리콘 끝까지 본 손가락 최저점 z), `finger_above_table_mm`(작업대 면 위 높이), `state`에는 `box_z_mm`(손끝 목표 z 범위, 이 PC 10~200)도 있다. 에이전트 지침의 높이도 이 값에서 계산한다([에이전트 README](agent/README.md)).

- 세트가 하나면 그 세트, 여럿이면 `--set <세트>`. 좌표는 그 세트 팔의 베이스 좌표(`scripts/arm_ik.py`)다.
- 팔을 움직이는 명령은 `./omx start <세트> --no-leader`로 켠 뒤에만 된다. 목표는 `/<세트>/policy/joint_trajectory`로 나가 정책 명령 관문을 거친다. 관문이 꺼져 있거나(리더 모드) 막혀 있거나, 다른 프로그램이 같은 팔에 명령을 보내면 아무것도 보내지 않고 실패한다.
- 보내기 전에 검사한다: 목표 손끝이 작업 공간 상자 안인지, 관절 한계(`configs/dual_arm.yaml`), 이동 경로 중간 자세마다 팔과 손가락 포락이 작업대 면 위에 있는지와 손이 몸통에 닿지 않는지. 관절 속도는 `move.joint_speed`를 넘지 않게 시간을 맞춘다. 궤적 뒤 `arrive.timeout_s` 안에 도착하지 않으면 실패다. 닫는 그리퍼가 물체에 막혀 멈추면 `gripper_blocked: true`로 성공이다.
- 안전 값은 `configs/skill.example.yaml`(바꾸려면 `configs/skill.yaml`로 복사). 모두 출발값이다. 이 PC의 `configs/skill.yaml`은 `table.z_mm: 0`이다: 팔 받침의 13 mm 판은 모델 `link0`에 들어 있어 판 바닥, 곧 카펫 면이 베이스 z 0이다. 상자 z(작업대 면 위 10~200 mm)와 팔·손가락 여유(면 위 3 mm)는 이 값을 따른다. 손가락 높이는 그리퍼 축에서 실리콘 끝까지 70 mm(실측)로 본다. 닫힌 손가락 끝이 손끝 점보다 약 7.5 mm 낮아 수직 집기는 손끝 z 약 10.4 mm부터 통과한다.
- 종료 코드: 0 성공, 1 안전 검사 거부(안 보냄), 2 인자·설정 오류, 3 준비 안 됨(관문·관절 상태·다른 명령; 안 움직임), 4 보내는 중 실패(관문 정지, 도착 못 함).
- `look` 사진은 로봇 컨테이너의 `/workspace/omx-data/look/`에 저장되고, `host_path`가 이 PC의 경로다.
- ROS 기록은 로봇 컨테이너의 `/tmp/omx/skill.log`.

## 가르친 자세 재생 (R4a)

리더로 팔로워를 몰아 자세 여섯 개를 저장하고, 리더 없이 그대로 다시 보낸다. 큐브와 컵은 표시한 자리에 둔다. 두 번 켜야 한다.

1. `./omx start left --no-ui` 로 리더와 함께 켠다. 다른 터미널에서 `./omx teach`.
2. 안내대로 자세를 잡고 멈춘 채 Enter. 순서: `above_cube`(벌림) → `at_cube`(벌림) → `grasp`(쥠) → `lift`(쥠) → `above_cup`(쥠) → `release`(벌림).
3. `lift`는 컵보다 높게. 컵 위에서는 집게를 수직으로 세우지 말고 손끝을 앞으로 조금 기울인다(joint4를 1.85 아래로).
4. "재생이 거부됩니다"가 나오면 고쳐 잡고 다시 Enter. 하나만 다시 가르칠 때는 `./omx teach lift`.
5. `./omx replay --dry-run` 으로 경로를 검사한다. 보내지 않는다.
6. 팔로워를 손으로 받치고 `./omx stop`. 팔을 [접은 자리](#저수준-도구-한-팔)로 두고 `./omx start left --no-leader --no-ui`.
7. `./omx replay --dry-run` 을 한 번 더 한 뒤 `./omx replay`. **팔로워가 스스로 움직인다.** 처음 한 번은 큐브 없이 한다.
8. 끝나면 큐브 위에서 멈춘다. 큐브를 다시 놓고 `./omx replay` 를 되풀이한다. 끌 때는 손으로 받치고 `./omx stop`.

- **joint4는 막아 주지 못한다.** 리더 모드에서는 리더 명령이 관문 없이 팔로워로 바로 간다. 1.75부터 `teach`가 소리와 글로 알리기만 하므로, 알림이 나오면 손끝을 앞·위로 들어 되돌린다.
- 일부만: `./omx replay --to at_cube`(거기서 멈춤), `--from <지금 멈춰 있는 자세>`. 속도 `--speed`(기본 0.15 rad/s, 상한 `move.joint_speed`).
- 보내는 것은 저장한 **명령값**, 도착 비교는 저장한 **측정값**이다. 그리퍼 명령만 관문 한계로 자른다. 하나라도 실패하면 그 자리에서 멈춘다(재시도 없음). 쥔 자세에서 집게가 쥔 측정값과 명령의 중간보다 더 닫히면 "비어 있는 것 같습니다"로 알리고 계속한다.
- 보내기 전 검사: 관절 한계, joint4, 손·몸통 겹침, 작업대, 이동 중간이 두 끝보다 `replay.path_dip_mm` 넘게 낮아지는지(`grasp`만은 `at_cube` 자리에서 팔을 세워 두고 닫을 때의 최저점이 그보다 낮으면 거기까지 허용), 컵 자리(`above_cup` 아래)를 낮게 지나는지. 큐브와 그 밖의 물건은 모른다.
- 파일: `~/open_manipulator/docker/workspace/omx-data/taught/<세트>.json`, 바뀐 이전 값 `<세트>.history.jsonl`, 재생 기록 `<세트>.replay.jsonl`. 이 팔과 놓은 자리에만 맞는 값이라 git 밖에 둔다. ROS 기록은 컨테이너의 `/tmp/omx/teach_replay.log`. 인자가 틀렸거나 프로그램이 죽으면 `./omx`가 이 기록의 마지막 몇 줄을 보여 준다.

## 큐브 찾아 집기 (R4b)

위 카메라 사진에서 큐브를 찾아, 가르친 자리들로 맞춘 식으로 집는 자세를 계산한다. 들기·컵 위는 `./omx teach`의 `lift`, `above_cup`을 쓴다. 놓기는 `above_cup`에서 팔을 세운 채 집게만 `pick.open_by_rad`만큼 더 벌리고, 대기 자세로 돌아간 뒤 원래대로 벌린다(`configs/skill.yaml`의 `pick.release: taught`로 바꾸면 가르친 `release`로 가는 옛 방식). 컵 자리는 고정이다. 손이 컵 가운데에서 벗어나 있으면 다시 가르치지 않고 `pick.above_cup_offset_mm`(베이스 x, y, z mm)로 `above_cup`을 옮겨 쓴다(시작할 때 옮긴 값을 보여 주고 기록의 `above_cup`에 남긴다. `./omx replay`에는 안 쓴다).

1. `./omx start <세트> --no-ui` 로 리더와 함께 켜고 `./omx teach`(위 절)를 먼저 끝낸다.
2. `./omx cube teach`. 자리 9곳을 차례로 안내한다. 자리마다 Enter 네 번: 팔을 비키고 **사진** → 큐브 위(벌림) → 큐브 옆(벌림) → 쥠.
   - 큐브는 하나만, 모든 자리에서 같은 방향(매트 줄무늬와 나란히)으로. 컵 가운데에서 14 cm 넘게 떨어뜨리고 앞뒤·좌우로 펼친다. 바깥 자리들이 집을 수 있는 범위다.
   - 자리 1에서 사진 찍을 때의 팔 자세가 `cube pick`의 **대기 자세**가 된다. 큐브 자리를 가리지 않고 컵보다 높고 컵에서 떨어진 곳으로 한다.
   - `b` 앞 단계, `s` 건너뜀, `q` 그만(이어서 하려면 다시 `./omx cube teach`). 하나만 다시 `./omx cube teach 5`, 지우기 `--delete 5`, 전부 `--delete all`.
3. `./omx cube fit`. 한 자리씩 빼고 맞춘 오차(mm), 튀는 자리, 컵까지 가는 길이 거부되는 자리를 보여 준다. 튀는 자리만 다시 가르친다.
4. 팔로워를 손으로 받치고 `./omx stop`, 접은 자리로 두고 `./omx start <세트> --no-leader --no-ui`.
5. 큐브를 범위 안 새 자리에 놓고 `./omx cube pick --dry-run`(보내지 않음), 이어서 `./omx cube pick`. **팔로워가 스스로 움직인다.** 대기 자세로 비킨 뒤 사진을 찍고, 끝나면 대기 자세로 돌아온다.

6. 여러 개(그림: [큐브 놓는 법](../docs/cube-layout.md)): `./omx cube pick --count 2 --dry-run`, 이어서 `./omx cube pick --count 2`(최대 6, 한 층에 흩어 놓은 큐브). 큐브마다 새 사진을 찍고, 옆 큐브와 가장 여유 있는 것부터 넣는다(필요 8 mm). 가르친 방향(0°)으로 집을 수 있는 큐브가 없을 때만 **집게를 90° 돌려** 집는다. 그때는 손을 수직으로 세우고, 집은 뒤 35 mm 곧게 올린 다음 되돌린다. 순서와 방향은 움직이기 전에 나온다. 가르친 범위 안에 가운데끼리 5 cm 넘게 떼어 놓는다. 안 되는 배치면 움직이지 않고 어느 큐브를 몇 cm 옮길지 알려 준다. 컵 밖의 큐브 수가 다르거나, 컵이 밀렸거나, 하나라도 실패하면 멈추고 몇 개 넣었는지 알린다.
   - 90° 첫 시험: 큐브 하나만 (125, 270)쯤에 놓고 `./omx cube pick --turn 90 --dry-run`, 이어서 `./omx cube pick --turn 90`. 손목 카메라가 컵 반대쪽으로 간다(`--turn -90`은 컵 쪽). 케이블이 당기는지 본다. `--turn`이 없으면 큐브 하나는 늘 0°로 집는다.
   - 나눠 넣기: `./omx cube pick --count 6 --take 2`, 이어서 `./omx cube pick --count rest --take 2`. 남은 큐브가 기록한 자리에서 5 mm 넘게 벗어나 있으면 거부한다.
   - 위로 쌓은 두 개: `./omx cube pick --stacked 2 --dry-run`, 이어서 `./omx cube pick --stacked 2`. 위 큐브를 23 mm 높은 자리에서 집어 곧게 올려 넣고, 새 사진으로 아래 큐브를 다시 찾아 넣는다. 더미는 하나만, 가르친 범위 안쪽에(가장자리에서 1 cm 넘게) 놓는다.
   - 더미 여러 개: `./omx cube pick --piles 2`(더미 1~3개, 모두 2단. 1단이면 `--high 1`). `--take N`이면 N개만 넣고 끝내고, 이어서 `--piles rest`로 남은 더미에서 계속한다. 놓는 자리는 [큐브 놓는 법](../docs/cube-layout.md). `--json`은 마지막 줄에 결과 한 줄을 쓰고, 같은 내용이 `omx-data/taught/<세트>.pick_result.json`에 남는다: `placed`(넣은 수), `unsure`(놓았지만 확인 못 한 수), `left`, `piles`(자리와 남은 단수), `error`. 더미를 손으로 다시 쌓았으면 `rest`를 쓰지 않는다(단수는 사진으로 알 수 없다).
   - 모든 집기는 놓기 전후의 컵 안 사진을 비교한다. 분명히 그대로면 멈추고, 애매하거나 컵을 못 찾으면 주의만 한다. 늘었는지 줄었는지는 구별하지 못하니 실행 중에 컵에 손대지 않는다.
7. 쌓기: `./omx cube stack --dry-run`, 이어서 `./omx cube stack`. 매트 위 큐브 **정확히 2개** 중 하나를 다른 하나 위에 놓는다. **팔에서 멀어지는 방향으로 가운데끼리 약 5 cm**(좌우 2 cm 안), 파란 선 한가운데 쪽에, 줄무늬와 나란히 놓는다. 어느 것을 집을지는 두 방향을 다 계산해 예상 어긋남이 작은 쪽으로 고른다. 받칠 큐브 바로 위에서 실제 처짐을 재고 마지막 8 mm를 천천히 내려 놓는다. 컵이 사진에 없으면 컵 검사를 생략하므로, 안내가 나오면 정말 없는지 눈으로 본다. 값은 `configs/skill.yaml`의 `stack` 절(필수), 기록은 `<세트>.stack.jsonl`. 실패하면 재시도 없이 멈춘다.

- 거부: 큐브가 0개나 2개 이상(`--count`를 주면 그 수가 아닐 때), 가르친 범위 밖, 가르칠 때보다 15° 넘게 돌아감, 카메라가 3 px 넘게 움직임, 컵이 마지막으로 가르친 자리의 사진보다 `pick.cup_moved_px`(8 px, 약 7 mm) 넘게 벗어남(어느 쪽으로 옮길지 알려 준다. 컵을 못 찾으면 경고만), `replay`의 모든 검사. 빈 집게이거나 도착하지 않으면 그 자리에서 멈춘다(재시도 없음).
- 끝나면 사진을 한 번 더 찍어 컵이 밀린 거리(px)를 알려 주고 기록의 `cup`에 남긴다. 자리를 하나만 다시 가르치면 컵 기준도 그때 사진으로 바뀌니, 컵이 `above_cup`을 가르칠 때 자리에 있는지 보고 한다.
- 파일: `omx-data/taught/<세트>.cube.json`, 사진 `<세트>.cube/`, 집기 기록 `<세트>.pick.jsonl`. ROS 기록은 컨테이너의 `/tmp/omx/cube_map.log`.

## 에이전트 실행부 (Claude API)

Claude 에이전트(계획·동작·평가·회고)가 위 저수준 도구를 불러 작업을 한다(`docs/plan/2026-12-21-rua-pick-place.md` A0). 설치, **API 키 넣기**(키 값은 채팅에 붙이지 않는다), 실행, 기록은 [agent/README.md](agent/README.md). 설정은 `configs/agent.example.yaml`(바꾸려면 `configs/agent.yaml`로 복사).

```bash
omx/agent/.venv/bin/python omx/agent/rua_agent.py run --profile R8a   # 저장소 루트에서, ./omx start <세트> --no-leader 뒤
```

시험: `python3 -m pytest -q scripts/test omx_collision_guard/test ui/test learning/test agent/test`

## 조작판

```bash
./omx panel
```

`http://localhost:7070`에서 켜기·끄기·자세 이동을 버튼으로 하고, 카메라 영상, 팔로워·리더 관절 값, 충돌 방지 간격, 모터 상태를 실시간으로 본다. 같은 화면에서 Cyclo로 시연을 녹화하고(Space로 시작·저장, 에피소드 버리기), 학습 탭에서 녹화 원본을 LeRobot v3.0으로 변환해 `learning/`의 학습, 오프라인 평가, Cyclo 내보내기를 실행하고, 조종 탭에서 학습한 모델로 추론한다(3D 시뮬레이션, 실제 팔). 버튼은 `./omx`와 Cyclo 화면이 부르는 서비스를 그대로 쓴다. 자세한 내용은 [ui/README.md](ui/README.md).

## 명령

| 명령 | 하는 일 |
|---|---|
| `./omx setup` | 소프트웨어를 받고 컨테이너를 시작한다 |
| `./omx ports` | 보드와 카메라를 찾아 `configs/sets.yaml`에 적는다 |
| `./omx start [세트...]` | Zenoh, 카메라, 팔, 모터 상태 기록을 켜고 웹 화면을 연다. `--no-leader`는 리더 없이 팔로워만 켜고, `--guard`는 두 세트일 때 충돌 방지를 켜고(기본은 꺼짐), `--no-ui`는 웹 화면을 생략하고, `--no-monitor`는 모터 상태 기록을 켜지 않는다 |
| `./omx stop` | 전부 끈다. 리더 없이 켰으면 팔로워를 손으로 받친다(park 자세가 아니면 경고 뒤 확인) |
| `./omx status` | 지금 무엇이 켜져 있는지 보여 준다 |
| `./omx ui` | 웹 화면만 다시 연다 |
| `./omx guard` | 팔이 꺼진 상태에서 팔로워의 위치와 두 팔 사이 간격을 보여 준다 |
| `./omx monitor` | 모터 상태 기록을 지켜본다. 주기마다 한 줄을 보이고 경보와 기록 끊김을 크게 알린다 |
| `./omx joints [세트...]` | 팔이 꺼진 상태에서 네 팔의 관절 값, 1번 관절 판정, 공급 전압을 읽기만 해서 보여 준다. `--once`는 한 번만 읽는다 |
| `./omx pose <이름>` | 두 팔로워를 `configs/poses.yaml`의 자세로 한 팔씩 옮긴다. `--no-leader --guard`로 켠 뒤 쓴다 |
| `./omx skill <명령>` | 한 팔 저수준 도구(state, look, move_to, move_by, move_joints, open, close, grip, home, park). JSON 한 줄. 움직이는 명령은 `--no-leader`로 켠 뒤 ([저수준 도구](#저수준-도구-한-팔)) |
| `./omx teach [이름]` | 리더로 가르친 자세를 저장한다. 읽기만 한다 ([가르친 자세 재생](#가르친-자세-재생-r4a)) |
| `./omx cube teach\|fit\|pick\|stack` | 카메라로 큐브 자리를 찾아 집기: 자리 가르치기(읽기만), 맞춤 오차, 집기와 쌓기(팔이 움직인다) ([큐브 찾아 집기](#큐브-찾아-집기-r4b)) |
| `./omx replay` | 가르친 자세를 팔로워 혼자 재생한다. `--no-leader`로 켠 뒤. `--dry-run`은 검사만 |
| `./omx cafeos <명령>` | CafeOS의 명령을 받아 얼음을 넣고 결과를 돌려주는 노드. 기본은 가짜 팔 ([cafeos/README.md](cafeos/README.md)) |
| `./omx cameras` | 팔 없이 Zenoh와 카메라만 켠다. 카메라 위치를 맞출 때 쓰고, 그 뒤 `./omx start`는 카메라를 다시 켠다 |
| `./omx panel` | 브라우저 조작판(`http://localhost:7070`)을 연다. 녹화·변환·학습·추론까지 한다 ([ui/README.md](ui/README.md)) |

웹 화면 주소는 `http://localhost:7080`이다.

## 이름

세트 이름이 `left`일 때의 이름이다. 다른 세트도 같은 구조다.

| 대상 | 이름 |
|---|---|
| 팔로워 관절 상태 | `/left/joint_states` |
| 팔로워 궤적 액션 | `/left/arm_controller/follow_joint_trajectory` |
| 리더 관절 상태 | `/left/leader/joint_states` |
| 리더가 팔로워에 보내는 궤적 (리더 없이 켜면 정책 명령 관문이 보냄) | `/left/leader/joint_trajectory` |
| 행동: 녹화 때 리더 명령(복사), 추론 때 정책 목표 (`omx_left`의 action) | `/left/policy/joint_trajectory` |
| 충돌 방지를 거친 궤적(충돌 방지가 켜졌을 때 팔로워 입력) | `/left/arm_controller/joint_trajectory` |
| 카메라 영상 (`sets.yaml`의 `cameras:` 이름) | `/top/image_raw/compressed`, `/wrist/image_raw/compressed` |
| 팔로워 TF 프레임 접두어 | `left_` |
| 리더 TF 프레임 접두어 | `left_leader_` |
| 웹 화면의 로봇 종류 | `omx_left` |

두 세트 `left`, `right`를 함께 쓸 때의 이름이다.

| 대상 | 이름 |
|---|---|
| 웹 화면의 로봇 종류 | `omx_dual` |
| 팔별 이름의 관절 상태 (중계) | `/omx_dual/left/joint_states`, `/omx_dual/right/joint_states` |
| 행동: 녹화 때 리더 목표(중계), 추론 때 정책 목표 | `/omx_dual/left/joint_trajectory`, `/omx_dual/right/joint_trajectory` |
| 충돌 방지 사건 (JSON: `time`, `arms`, `kind` = `reject`·`hold`·`stop`, `reason`) | `/collision_guard/events` |
| 정책 명령 관문 상태 (JSON: `active`, `stopping`, `blocked`, `trial`) | `/policy_gate/state` |
| 추론 STOP 서비스 | `/policy/inference_command` |

## launch 인자

`./omx start`는 로봇 컨테이너 안에서 `launch/omx_dual_ai.launch.py`를 실행한다. 직접 실행할 때 쓸 수 있는 인자다.

| 인자 | 기본값 | 뜻 |
|---|---|---|
| `sets` | 전체 | 켤 세트 이름(쉼표로 구분) |
| `leader` | `true` | `false`면 팔로워만 켜고 시작 자세도 실행하지 않는다 |
| `move_base` | `false` | `true`면 시작 자세에서 베이스 관절도 0으로 움직인다 |
| `connect_max_diff` | `0.5` | 연결을 허용하는 리더와 팔로워의 관절 차이(rad) |
| `connect_timeout` | `600` | 리더가 맞춰지기를 기다리는 시간(초). 지나면 연결하지 않는다 |
| `start_pose_timeout` | `30` | 팔로워 하나의 시작 자세에 주는 시간(초). 지나면 시작 자세를 끝내지 못한 것으로 보고 리더를 켜지 않는다 |
| `use_mock_hardware` | `false` | `true`면 팔 없이 가상 하드웨어로 켠다 |
| `guard` | `true` | 충돌 방지. 두 세트 이상을 켜면 돌고, `guard_file`이 없거나 맞지 않으면 장치를 찾기 전에 시작하지 않는다. `false`는 끈다. `./omx start`는 두 세트일 때 이 값을 늘 넘기며, 기본은 `false`, `--guard`면 `true`다. `auto`(파일이 있을 때만 켬)는 `use_mock_hardware:=true`일 때만 받는다 |
| `guard_file` | `configs/guard.yaml` | 충돌 방지 설정 |
| `mock_initial` | 없음 | 시험용. 가상 하드웨어의 관절이 시작하는 값. `left/follower/joint1=1.75,right/leader/joint1=-1.75`처럼 쓴다. `use_mock_hardware:=true`일 때만 받는다. `./omx start`는 가상 하드웨어에서 환경 변수 `OMX_MOCK_INITIAL`을 이 인자로 넘긴다. 정하지 않으면 가상 팔로워의 `gripper_joint_1`은 0.3에서 시작한다(시작 자세 목표가 모두 0이라 0에서 시작하면 시작 자세가 끝나지 않을 수 있다) |

`open_manipulator_bringup`의 `omx_ai.launch.py`와 동시에 실행하지 않는다. 같은 포트를 두 프로그램이 열게 된다.
