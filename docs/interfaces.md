# 파트 사이 인터페이스

다른 파트(전체 통제, 두산 E0509, Pinky Pro)와 맞출 것. 정하지 않은 것은 "미정"과 함께 누구와 정할지 적는다.

## OMX가 지금 쓰는 ROS 2 이름 (세트 이름 left 기준)

| 이름 | 종류 | 내용 |
|---|---|---|
| `/left/joint_states` | sensor_msgs/JointState | 팔로워 관절 (joint1~5, gripper_joint_1) |
| `/left/leader/joint_trajectory` | trajectory_msgs/JointTrajectory | 리더가 보내는 목표 |
| `/top/image_raw/compressed` | sensor_msgs/CompressedImage | 위 카메라 |
| `/wrist/image_raw/compressed` | sensor_msgs/CompressedImage | 손목 카메라 |

통신은 Zenoh(rmw_zenoh). 다른 파트와 같은 방식을 쓸지: 미정 (전체 통제 담당과).

## 미정

- pick and place 명령을 누가 어떤 형식으로 보내는지 (서비스 / 액션 / 토픽)
- 좌표계와 물건 위치를 주는 쪽
- 작업 완료·실패를 알리는 방법
