# omx/cafeos: CafeOS와 잇는 노드

CafeOS가 "얼음 넣어"라고 하면 로봇팔에 컵을 부탁하고, 얼음을 넣고, 넣은 양을 돌려준다. 형식은 공용 저장소 [cafe_interfaces](https://github.com/cafeOS-robotics/cafe_interfaces)의 것을 그대로 쓴다(`ea05274`로 시험).

**기본은 가짜 팔이라 아무것도 움직이지 않는다.** 실제 팔은 `--real`로 켜고 확인 문구를 입력해야 쓴다. `--real`은 아직 실제 팔로 시험하지 않았다.

## 처음 한 번

```bash
cd ~/cafe/omx
./omx cafeos setup      # 공용 저장소를 ~/cafe_ws 에 받아 빌드
./omx cafeos test       # 시험. 팔 없이 약 20초
```

## 가짜 팔로 주문 한 건 해 보기

터미널 1 (CafeOS, 로봇팔, 핑키는 가짜)
```bash
./omx cafeos env ros2 launch cafe_common fake.launch.py omx:=false
```
터미널 2 (OMX)
```bash
./omx cafeos start
```
터미널 3
```bash
./omx cafeos ice 3 2                              # 2단 더미 3개를 쌓았다고 알림
./omx cafeos env ros2 run cafe_common fake_kiosk  # 주문
./omx cafeos status                               # 남은 얼음
```
지금 레시피(100 g)로는 주문이 `HOLD AMOUNT_OUT_OF_RANGE`로 끝난다. 우리는 실제로 넣은 60 g을 보고하고, 가짜 CafeOS는 ±10%를 벗어나면 멈추기 때문이다. 레시피의 얼음이 60 g이면 `DONE`까지 간다.

## 실제 팔로 켜기

1. 큐브를 쌓고([놓는 법](../../docs/cube-layout.md)) `./omx start <세트> --no-leader --no-ui`.
2. `./omx cafeos start --real --set <세트>`. 주의를 읽고 문구를 입력한다. **그 뒤로는 CafeOS의 명령만으로 팔이 움직인다.**
3. 팔이 대기 자세가 아니라고 나오면 컵을 치우고 `./omx cafeos ready`. **팔이 움직인다.** 컵과 큐브를 피해 가지 않는다.
4. `./omx cafeos ice <더미 수> <단>`. 모두 같은 단으로 쌓는다.
5. 끌 때 Ctrl + C. 한 번이면 지금 큐브를 넣고 멈추고, 두 번이면 그 자리에서 바로 멈춘다(큐브를 쥐고 있을 수 있음). 급하면 12 V 플러그를 뽑는다.

다른 PC의 CafeOS와 이으려면 `start`와 `env` 앞에 `CAFE_NET=1`을 붙인다. 그러면 팀 도메인 67을 쓴다. 없으면 이 PC 안에서만, 다른 번호(57)로 통한다.

## 얼음 양

`configs/cafeos.yaml`의 `cubes_for_g` 표로 g을 개수로 바꾼다. 표에 없는 양은 `round(g / 30)`. 3개 이상이나 0개가 되면 거절한다. 돌려주는 `used`는 늘 **실제로 넣은 개수 × 30 g**이다.

## 하는 순서

- **ADD:** 얼음이 충분한가 → 팔이 켜져 있고 비켜나 있는가 → 로봇팔에 컵 요청 → 사진으로 컵과 큐브 확인 → 하나씩 넣기 → 대기 자세 → `used`.
- **CLEAR:** 대기 자세면 바로 완료. 아니면 가짜 팔은 비키고, 실제 팔은 `ARM_NOT_CLEAR`로 실패한다(컵을 피하는 길 검사가 없어 사람이 보고 비킨다). 작업과 작업 사이에는 움직이지 않는다.
- **취소:** 쥔 큐브를 넣고 대기 자세로 돌아온 뒤 `CANCELLED`(실제 팔은 최대 약 50초). 컵을 기다리는 중이면 바로.
- **같은 `task_id`:** 움직이지 않고 이전 결과를 돌려준다. 파일에 남기므로 노드를 다시 켜도 같다.

## 오류

실패하면 `ERROR`가 되어 새 작업을 받지 않는다. 다시 켜도 그대로다. 컵과 팔을 보고 나서 이 순서로 푼다.

```bash
./omx cafeos status       # 까닭, 넣은 개수
./omx cafeos ice 3 2      # "확실하지 않음"이면 다시 쌓고 알린다
./omx cafeos ready        # 팔이 대기 자세가 아니면 (팔이 움직인다)
./omx cafeos reset
```

| 코드 | 뜻 |
|---|---|
| `ICE_EMPTY` | 얼음이 모자라다. 컵을 부르기 전에 알린다 |
| `ICE_UNKNOWN` | 앞의 실패로 남은 얼음을 모른다. `ice`로 알린다 |
| `CUP_NOT_FOUND` | 컵이 없거나 가르친 자리에서 벗어났다 |
| `PICK_REFUSED` | 큐브 자리나 수가 맞지 않아 움직이지 않았다 |
| `GRIP_FAILED` | 큐브를 못 쥐었거나 놓쳤다 |
| `PLACE_UNCONFIRMED` | 놓았지만 컵에 들어갔는지 확인하지 못했다 |
| `ARM_NOT_READY` | 팔이나 관문이 꺼졌거나 다른 프로그램이 쓰고 있다 |
| `ARM_NOT_CLEAR` | 팔이 대기 자세가 아니다 |
| `ARM_STOPPED`, `ARM_TIMEOUT` | 움직이다 멈췄다, 너무 오래 걸려 멈췄다 |
| `QTY_NOT_SUPPORTED`, `UNSUPPORTED_MATERIAL` | 1~2개로 바꿀 수 없는 양, 얼음이 아닌 재료 |
| `UNSUPPORTED_TASK` | `BRING`, `DECORATE`, 컵이 아닌 것의 `CLEAR` |
| `CANCELLED` | 취소됨. 넣은 개수는 `detail` |
| `INTERRUPTED` | 작업 도중 노드가 꺼졌다. 몇 개 넣었는지 모른다 |
| `RECORD_FAILED` | 기록을 못 써서 시작하지 않았다(디스크) |

공용 코드가 내는 것도 있다: `ROBOT_BUSY`, `ROBOT_ERROR`, `TASK_ID_CONFLICT`, `REQUEST_TIMEOUT`, `CAFEOS_NOT_FOUND`, 로봇팔이 돌려준 코드.

## 통신

노드는 컨테이너가 아니라 **이 PC**에서 돈다. 팔 내부는 컨테이너 안에서 Zenoh, 도메인 30으로 따로 돌고 `./omx`로만 부르므로, CafeOS 쪽에는 팔 토픽이 보이지 않는다. CafeOS와는 Fast DDS(`rmw_fastrtps_cpp`), `ROS_DOMAIN_ID` 67로 정했다(2026-12-26).

| | 도메인 | 범위 |
|---|---|---|
| `CAFE_NET=1` (팀과 연결) | 67 | 네트워크 전체 |
| 없음 (혼자 시험) | 57 | 이 PC 안 |
| `test` | 67이 아닌 번호만. `CAFE_NET`이 있어도 같다 | 이 PC 안 |

셸의 `ROS_DOMAIN_ID`(이 PC는 98)는 쓰지 않는다. 꼭 다른 번호가 필요하면 `CAFE_DOMAIN_ID`로 준다. 혼자 시험할 때 67을 주면 거절한다: 가짜 명령이 팀의 실제 로봇에 가면 안 된다. `start`와 `env`는 실제로 쓰는 번호를 보여 준다. 번호는 `run.sh` 맨 위에만 있다.

기록: `~/cafe-data/omx/cafeos/`의 `fake/`, `real/<세트>/`. `history.jsonl`은 작업, `state.json`은 남은 얼음과 오류.

파일: `cafeos_node.py` 노드, `cafeos_arm.py` 가짜 팔과 실제 팔(`./omx cube pick`), `cafeos_store.py` 기록, `cafeos_rules.py` 설정과 개수, `cafeos_ask.py`·`cafeos_control.py` 사람 명령, `run.sh` 켜기.
