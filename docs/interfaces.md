# 파트 사이 인터페이스

다른 파트(전체 통제, 두산 E0509, Pinky Pro)와 맞출 것. 정하지 않은 것은 "미정"과 함께 누구와 정할지 적는다.

## CafeOS와 주고받는 것 (공용 저장소 cafe_interfaces v0.2 초안, 2026-12-26 확인)

출처: https://github.com/cafeOS-robotics/cafe_interfaces (`ea05274`). 형식은 그 저장소에서만 고치고 여기에는 OMX가 쓰는 것만 적는다. 내용은 모두 JSON 문자열.

| 이름 | 종류 | OMX가 하는 일 |
|---|---|---|
| `/cafe/omx/task` (`cafe_interfaces/action/JsonTask`) | 액션 서버 | `ADD`(얼음 넣기), `CLEAR`(컵에서 비켜나기), `BRING`, `DECORATE` |
| `/cafe/request` (같은 형식) | 액션 클라이언트 | 로봇팔에 컵 요청 `BRING CUP LOC-ASSIST-01` |
| `/cafe/omx/status` (`std_msgs/String`) | 발행, 1초마다와 바뀔 때 | `IDLE` / `BUSY` / `ERROR` |

흐름: CafeOS `ADD` → OMX가 컵 요청 → 컵 도착 → 얼음 넣기 → 결과 `{"success": true, "used": [{"material": "MAT-010", "qty": 60, "unit": "g"}]}` → 나중에 `CLEAR` → 비켜난 뒤 완료.

**정해야 할 것**

| 항목 | 지금 | 누구와 |
|---|---|---|
| 얼음 양 | 레시피는 한 잔 100 g(딸기라떼 80 g), 우리는 큐브 2개 = **60 g**. 가짜 CafeOS는 ±10%를 벗어나면 멈춘다. 레시피를 60 g으로 바꾸자고 제안 | CafeOS, 레시피 담당 |
| 얼음 적게(0.5배) | 60 g이면 큐브 1개(30 g)로 맞는다. 100 g이면 50 g이라 안 맞는다 | 같음 |
| 컵 놓는 자리 `LOC-ASSIST-01` | OMX가 가르친 컵 자리에서 **약 7 mm 안**이어야 한다. 실제 좌표와 받침 유무 미정 | 로봇팔(두산) 담당 |
| 얼음 채우기 | 다 쓰면 누가 어디에 놓는지 미정. 지금은 사람이 정한 자리에 놓는다 | CafeOS |
| 통신 방식 | OMX는 Zenoh(rmw_zenoh), 공용 저장소는 정하지 않음. RMW와 `ROS_DOMAIN_ID`가 같아야 한다 | CafeOS |
| `BRING`을 OMX가 받을 때, `DECORATE` | 하지 않음(미지원으로 실패를 돌려줌) | CafeOS |

## OMX가 지금 쓰는 ROS 2 이름 (세트 이름 left 기준)

| 이름 | 종류 | 내용 |
|---|---|---|
| `/left/joint_states` | sensor_msgs/JointState | 팔로워 관절 (joint1~5, gripper_joint_1) |
| `/left/leader/joint_trajectory` | trajectory_msgs/JointTrajectory | 리더가 보내는 목표 |
| `/top/image_raw/compressed` | sensor_msgs/CompressedImage | 위 카메라 |
| `/wrist/image_raw/compressed` | sensor_msgs/CompressedImage | 손목 카메라 |

카메라는 `top`(위에서 내려다봄)과 `wrist`(그리퍼 손목) 두 대로 정함(2026-12-19). 두 팔로 늘리면 손목 카메라가 둘이 되어 세트별 이름(예: `left_wrist`)이 필요하다: 미정 (OMX 내부, 두 팔 확장 때). 다른 파트가 OMX 카메라 영상을 쓸지: 미정 (전체 통제 담당과).

통신은 Zenoh(rmw_zenoh). 다른 파트와 같은 방식을 쓸지: 미정 (전체 통제 담당과).

## 미정

- pick and place 명령을 누가 어떤 형식으로 보내는지 (서비스 / 액션 / 토픽)
- 좌표계와 물건 위치를 주는 쪽
- 작업 완료·실패를 알리는 방법
- 언어 명령 문장: π0.5는 문장(예: `"put the ice in the cup"`)을 입력으로 받는다. 전체 통제가 문장을 보낼지, 작업 ID를 보내고 OMX가 문장으로 바꿀지 미정 (전체 통제 담당과). 근거: plan/2026-12-19-ice-to-cup-pi05.md
- 컵과 얼음을 작업대에 누가 놓는지(Pinky Pro가 컵을 가져오는가): 미정 (전체 통제, Pinky Pro 담당과)
- 학습 정책은 스스로 끝났다고 알리지 않는다. 완료 판정(시간 제한 / 카메라 판정)을 OMX가 할지 미정 (전체 통제 담당과)
- 정책(학습 모델) 행동 토픽: **`/<세트>/policy/joint_trajectory`** (trajectory_msgs/JointTrajectory), 한 팔에서는 `/left/policy/joint_trajectory`. 2026-12-19 사용자 확정. 정책 명령 관문이 범위 검사 후 `/<세트>/leader/joint_trajectory`로 넘긴다. 전체 통제 담당에게 공유 필요(정책을 켜고 끄는 방법은 미정). 근거: plan/2026-12-19-ice-to-cup-pi05.md P1c
  - 주의(P1c 구현): 리더로 녹화할 때는 이 토픽에 **정책이 아니라 리더 명령**이 흐른다(`policy_record_relay.py`가 복사. Cyclo가 녹화와 추론에 같은 행동 토픽을 쓰기 때문). 정책 추론은 `./omx start <세트> --no-leader`일 때만 관문을 거쳐 팔로워로 간다. 전체 통제가 이 토픽을 "정책 출력"으로 읽으면 안 된다. 전체 통제 담당에게 알릴 것.
- RUA 방식(plan/2026-12-21-rua-pick-place.md): 고수준 Claude Code(판단·계획)가 저수준 도구(팔 관절·그리퍼: `state`, `move_to`, `move_joints`, `open`/`close`/`grip`, `home`)와 감각 도구(`look`, `locate`)를 부른다. 전체 통제가 OMX에 무엇을 보낼지(자연어 "큐브를 컵에 넣어" / 작업 ID / 저수준 도구 직접) 미정 (전체 통제 담당과). 도구 입출력은 R2 뒤에 여기 적는다.
- 좌표계: OMX 내부는 세트 베이스 기준(mm, 한 팔). 원점 = 1번 관절 축과 팔이 선 면의 교점, x = joint1이 0일 때 팔이 향하는 쪽, y = 왼쪽, z = 위(`omx/scripts/arm_ik.py`, R1). 전체 통제·두산·Pinky Pro와 공통 작업대 좌표계를 쓸지 미정 (전체 통제 담당과).

## RUA 저수준 도구 (OMX 내부, 2026-12-21 R2 구현, 실제 팔 미검증)

명령 `./omx skill <명령> ... [--set <세트>] [--dry-run]`, 출력 JSON 한 줄(`ok`, `cmd`, `set`, `dry_run`, `exit`, 실패 시 `error{code, reason, detail}`). 좌표는 위 "좌표계"의 세트 베이스 mm.

| 명령 | 입력 | 팔 |
|---|---|---|
| state | 없음 → 관절, 손끝 mm, 그리퍼, 관문 상태 | 없음 |
| look | 없음 → 카메라별 사진 경로 | 없음 |
| move_to | X Y Z mm, `--pitch`(기본 90 = 위에서 수직), `--yaw`/`--roll`, `--speed` | 있음 |
| move_by | DX DY DZ mm (한 번 30 mm 이하) | 있음 |
| move_joints | Q1..Q5 rad | 있음 |
| open / close / grip F | F 0(닫힘)~1(열림) | 그리퍼 |
| home | 없음 (손끝 180, 0, 150 mm) | 있음 |

- 종료 코드: 0 성공, 1 안전 검사 거부, 2 인자·설정 오류, 3 준비 안 됨(관문 꺼짐·막힘 등, 안 움직임), 4 보내는 중 실패.
- 발행 `/<세트>/policy/joint_trajectory` → 관문 → `/<세트>/leader/joint_trajectory`. `./omx start <세트> --no-leader`일 때만 동작.
- 전체 통제에 이 도구들을 그대로 보일지, "큐브를 컵에 넣어" 같은 작업 하나만 보일지: 미정 (전체 통제 담당과). 기획 제안: 밖에는 작업 단위만, 이 도구는 OMX 안의 고수준(Claude)만 쓴다.
