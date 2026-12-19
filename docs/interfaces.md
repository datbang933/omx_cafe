# 파트 사이 인터페이스

다른 파트(전체 통제, 두산 E0509, Pinky Pro)와 맞출 것. 정하지 않은 것은 "미정"과 함께 누구와 정할지 적는다.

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
