# 세션 정리 2026-12-19 ~ 2026-12-21 (planner)

다른 PC에서 이어서 작업하려고 쓴 정리다. 2026-12-21 22시에 썼다. 그대로 옮긴 대화는 `docs/worklog/2026-12-19.md`, `docs/worklog/2026-12-21.md`, `docs/HANDOFF.md` 6절, 노션 `작업 기록 YYYY-MM-DD`에 있다.

**처음 읽을 순서:** 이 파일 → `docs/HANDOFF.md` 3절 → `docs/plan/2026-12-21-rua-pick-place.md` → `omx/README.md`의 「저수준 도구」 → `omx/agent/README.md`.

## 1. 무엇을 하고 있나

- 목표: OMX 한 팔로 **스테인레스 큐브를 플라스틱 컵에 넣는다.**
  - 큐브는 카페에서 얼음 대신 쓰는 실물이다. 한 변 23 mm, 100 g으로 산정한다.
  - 컵은 입구 90 mm, 높이 135 mm다.
- 방식 흐름
  1. 처음에는 π0.5 미세조정으로 하려 했다(2026-12-19, `docs/plan/2026-12-19-ice-to-cup-pi05.md`).
     - P1, P1b, P1c(한 팔 학습·관문 경로)까지 코드를 끝냈다.
     - T1(Thor에서 학습 시험)에서 멈췄다. google/paligemma-3b-pt-224가 gated라 접근 허락이 필요하다. 지금은 보류 중이다.
  2. 2026-12-21에 **RUA 방식으로 바꿨다**(`docs/plan/2026-12-21-rua-pick-place.md`).
     - **고수준**은 Claude Opus(Claude API)가 맡는다. 판단과 계획이고, 사진을 보고 큐브·컵 위치를 짚는다.
     - **저수준**은 `./omx skill`이 맡는다. 역기구학으로 팔 관절과 그리퍼를 움직인다.
     - π1, π\*0.6, π0.7 논문의 역할(계획, 동작, 가치·평가, 회고)을 Claude 에이전트들로 나눴다.
  3. 사용자 결정 두 가지
     - 실행 방식은 (가) Claude API다.
     - **Claude가 팔을 움직일 때 시도마다 묻지 않는다.**

## 2. 끝낸 것 (시험: `cd omx && python3 -m pytest -q scripts/test omx_collision_guard/test ui/test learning/test agent/test`)

| 단계 | 내용 | 확인 |
|---|---|---|
| bring-up 1~4 | 카메라 이름 top·wrist, 보드 읽기·전압, 카메라 MJPG 640×480 30 fps, 리더 추종 | 4단계는 2026-12-21에 2회, 관절 6개 모두 같은 방향, 오류 0 |
| P1·P1b·P1c | 한 팔 학습 경로, 내보내기·평가, 정책 관문 `/left/policy/joint_trajectory` | 시험 250개 |
| R1 | `omx/scripts/arm_ik.py`: 손끝 좌표(mm) → 관절, 범위 지도 `docs/plan/img/2026-12-21-r1-reach-map.png` | 시험 |
| R2 | `omx/scripts/arm_skill.py`, `./omx skill`(state/look/move_to/move_by/move_joints/open/close/grip/home), 안전 상자, 관문 경유 | 시험 |
| A0 | `omx/agent/`: 에이전트 실행부(check/run/reflect), 프롬프트, 가짜 Claude·가짜 팔 | 시험 329개, SDK 시험 39개 |
| **R3** | **리더 없이 실제 팔 첫 이동**: 높이 100 mm 5곳 × 2바퀴 | **10/10 도착**, 관문 범위 거부 0, 모터 오류 0, 최고 43 °C |
| R2b | `./omx skill park`(끄는 자세 j 0,−1.78,1.62,1.59,0 그리퍼 닫힘), 작업대 −13 mm, 처짐 보정(도착 뒤 손끝 오차만큼 최대 2번 다시), `./omx stop`이 park 아니면 경고 | 시험 354개, 가짜 처짐 팔 보정 뒤 5/5 1.5 mm 안. **실제 팔 park는 아직** |

## 3. R3에서 알게 된 것 (실제 팔, 2026-12-21)

- **처짐:** 높이 100 mm 자세에서 joint2와 joint3가 명령보다 0.03~0.05 rad 처진다.
  - 팔이 읽은 관절 값(FK)으로 계산한 손끝이 8~14 mm 낮다.
  - 낮은 자세(15~30 mm)에서는 2~3 mm다.
  - 같은 점에 두 번 가면 차이가 약 1 mm라 반복성이 좋다. 그래서 소프트웨어로 보정할 수 있다.
  - 도착 기준 0.05 rad에 거의 붙어 있다(0.0496이 4번).
- **설치 높이:** 팔 베이스가 **두께 13 mm 3D 프린트 판(OA-26051)** 위에 있다.
  - 판과 작업 공간은 모두 카펫 위다.
  - 따라서 작업 면은 베이스 기준 **z = −13 mm**다(`configs/skill.yaml`의 `table.z_mm: -13`).
- **사용자가 P1을 자로 쟀다(목표 200, 0, 100).** 실측은 앞 210, 옆 0, 손가락 끝 높이 85 mm(카펫에서)였다.
  - FK와 비교하면 앞으로 약 14 mm, 아래로 약 13 mm 어긋나 있다. 처짐만으로는 설명되지 않는다.
  - 어깨(joint2) 0점 차이 같은 모델 차이가 의심된다.
  - 손으로 잰 한 점이라 아직 확정하지 않았다. **다음 "높이 실측" 단계에서 확인한다.**
- **사고:** 마지막 낮은 자세 (180, 0, 15)에서 `./omx stop`을 하자, 힘이 빠지면서 벌어진 그리퍼가 카펫에 처박혔다.
  - 파손은 없었고, 그리퍼는 정상으로 닫힌다.
  - 원인: 위의 높이 차이 때문에 실제로는 카펫 위 약 6 mm였고, 끄면 1 cm쯤 내려앉는다.
  - 대책
    - 끄기 전에 반드시 `park`(접은 자세)로 간다.
    - park가 아닌 자세에서 stop하면 경고한다. 이것이 R2b다.
- **관절 한계:** 꺼진 쉬는 자세에서 joint3가 1.729 rad로, 관문 상한 1.62보다 바깥이다.
  - 그래서 `configs/dual_arm.yaml`의 joint3 상한을 **1.65**로 바꿨다. 모터 상한 1.675보다 안쪽이다.
  - 이 파일은 이 팔에 맞춘 값이고, 커밋한다(사용자 결정).
- **관문:** 시도를 시작할 때 '초기 입력 대기 중' 거부가 나온다. 정상이며 도구는 무시한다. `out_of_range`는 RUA에서 reject로 유지한다.
- 끌 때 `policy_gate.py`에서 `rcl_shutdown already called` traceback이 난다. 기록은 온전하다. 작은 후속 작업 B2로 남긴다.
- **실제 팔 시험 때 쓴 신호 방식:** 사람이 `touch /tmp/r3_next`를 실행하면 developer가 다음 동작을 한다. 사람 손이 팔 근처에 있을 때 움직이지 않게 하려는 것이다.

## 4. 다음 할 일 (순서)

1. R2b 완료(코드). 첫 실제 park는 `--speed 0.15`로, 사용자가 12 V 플러그 옆에서 지켜볼 때 한다. 바뀐 `arm_skill.py`가 컨테이너에 들어가도록 `./omx start`를 다시 해야 한다.
   - R2c(코드, R6 전): 처짐 때문에 쥔 채 옮길 때 그리퍼 명령이 풀릴 수 있다. 지침의 높이 수치를 −13 mm 기준으로 바꾼다.
2. **높이 실측(팔 움직임, 사용자 허락 필요, OMX가 있는 PC에서만)**
   - 그리퍼를 닫고, 높은 곳에서 `move_by`로 5 mm씩 천천히 내린다.
   - 손가락이 카펫에 닿는 순간 사용자가 신호를 준다. 그때 FK 높이를 −13 mm와 비교한다. 3곳에서 한다.
   - 차이가 일정하면 0점 보정값을 정한다.
3. **R4·R5 위 카메라 보정**(팔 움직임): 큐브를 9곳에 놓고 사진 픽셀을 팔 좌표로 바꾸는 값을 정한다. 이때 앞쪽 14 mm 차이도 다시 본다.
4. **API 키**: 사용자가 mrod 조직 가입 승인을 기다리는 중이다.
   - console.anthropic.com에 로그인해 대시보드가 보이면 승인된 것이다.
   - 키는 `~/.config/cafe-anthropic/api_key`(폴더 700, 파일 600)에 둔다. 넣는 명령은 `omx/agent/README.md`에 있다.
   - **채팅에 키를 붙이지 않는다.** hook이 대화를 기록한다.
   - 키가 생기면 팔 없이 `--skill-dry-run`으로 첫 호출을 1회 한다.
5. R8a(Opus가 판단 → 실제 팔), R8b, R8c, R9는 계획 문서에 있다.

## 5. OMX 없는 PC(집)에서 할 수 있는 것

- 저장소 받기: `git clone git@github.com:datbang933/omx_cafe.git`. 그 PC의 SSH 키를 GitHub에 등록해야 한다.
- 시험 돌리기
  - 시스템 python에 pytest, numpy, PyYAML이 있으면 위 시험 명령의 일부가 돈다.
  - ROS가 필요한 시험은 skip된다.
- 에이전트(A0)를 가짜 팔로 돌리기
  - `omx/agent/README.md`를 따른다. uv로 py3.12 venv를 `omx/agent/.venv`에 만든다. 이 폴더는 git에 없다.
  - SDK 시험은 `env -u PYTHONPATH agent/.venv/bin/python -m pytest -q agent/test`로 돌린다.
- API 키가 생기면 실제 Claude로 계획·판단만 시험한다(팔 없이).
  - 다만 **작업대 사진이 아직 없다.** OMX PC에서 위 카메라로 큐브·컵 사진을 찍어 두는 것이 다음 할 일 후보다.
- 프롬프트(`omx/agent/prompts/`) 다듬기와 논문 읽기(π1, π\*0.6, π0.7)
- **집 PC에서 하면 안 되는 것:** `./omx start` 같은 팔 명령. 장치가 없다. `configs/sets.yaml`은 이 PC 전용이라 git에 없다.
- Claude Code는 `claude --agent planner`로 연다. "집에서 RUA 공부할 거야"라고 하면 이 파일과 HANDOFF를 읽고 이어 간다.
  - `.claude/` 안의 hook과 agent 정의도 git에 있다.
  - 노션 동기화는 `~/.config/cafe-notion/`(토큰)가 있는 PC에서만 된다. 집 PC에는 없으니, 기록은 HANDOFF 6절과 `docs/worklog/`에만 남는다.

## 6. 사용자 결정 모음 (이번 세션)

- 정책 토픽은 `/left/policy/joint_trajectory`이고, 세트 이름은 임시로 `left`다.
- Thor(`mrod@100.87.151.16`, 이 PC 키로 접속)
  - 쓰는 동안 다른 컨테이너 9개를 꺼도 되고, 끝나면 다시 켠다.
  - 다시 켜는 명령: `docker start xr_db surion-vllm tts stt && docker start surion-rag frontend unity-gateway xr_app xr_infer`
- 리더 전원(USB 허브, 최저 3.3~3.5 V)은 오류 0이라 그대로 쓴다.
- RUA는 Claude API (가) 방식이고, 시도마다 묻지 않는다.
- R3에서 측정은 P1만 했다. 이번 방식에서 위치 실측이 왜 필요한지 설명했다: 좌표로 명령하기 때문이다. 이전 ACT는 관절을 따라 했다.
- 설정 파일 `dual_arm.yaml`과 `skill.yaml`을 커밋한다.
- 2026-12-21 커밋과 push는 사용자 요청으로 Claude가 했다. 평소 규칙은 사용자가 push한다.

## 7. 남은 질문·보류

- π0.5: PaliGemma 약관 동의와 받는 방법. Thor의 yolo-test-server를 그대로 둘지.
- 리더 joint2가 팔로워 하한(−1.868 rad) 아래로 내려가는 문제. 녹화 전에 처리한다.
- `leader_gripper_map`을 아직 재지 않았다.
- 컵을 장애물로 넣을지, 도착 허용 0.05 rad를 바꿀지(R2b 보정 결과를 보고 정한다)
- B1: `./omx start`의 카메라 확인 시점 경쟁. B2: 종료 traceback.
- 이 노트북을 강의장에 둘지는 사용자가 이 과장에게 확인한다.
