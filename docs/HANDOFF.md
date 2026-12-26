# 인계: 무엇을 만드는가 (2026-12-19)

이 문서는 이 저장소를 처음 여는 세션(사람 또는 Claude)이 먼저 읽는다.

## 1. 전체 그림

- **카페 로봇 시스템**을 팀이 파트별로 나눠 만들고, 나중에 합친다.
  - **OMX: dhlee 담당, 이 PC, 이 저장소의 `omx/`**
  - 전체 통제 시스템: 다른 팀원
  - 두산 E0509, Pinky Pro: 또 다른 팀원
- 방식: 한 번에 다 만들지 않는다. 작게 시작해서 **기능을 하나씩 붙여 가며** 점진적으로 개발한다.
- 합칠 때를 위해, 다른 파트와 닿는 것(명령 형식, 토픽 이름, 좌표계, 상태 보고)은 `docs/interfaces.md`에 모은다.

## 2. OMX 파트에서 만들 것

1. **첫 목표: OMX 한 팔로 pick and place.**
2. 그 전에 bring-up(팔 켜기, 리더-팔로워 연결, 카메라)이 이 저장소에서 그대로 도는지 확인한다.
3. **나중에 두 팔로 늘릴 수 있다.** 한 팔에만 맞는 결정을 하면 그렇다고 적는다. 세트 이름을 코드에 박지 말고 `configs/sets.yaml`을 따른다.

### 아직 정하지 않은 것 (기획에서 사용자에게 물어 정한다)

- 무엇을 어디에서 어디로 옮기는가
  - 2026-12-19 위 카메라에 보인 물건: 투명 컵, 흰 주사위, 딸기 모형. 실제 작업 대상인지는 모른다.
- 방법
  - 모방학습(ACT 등, 리더로 시범)
  - 좌표·역기구학 기반 동작
  - 둘의 조합
- 성공 기준: 몇 번 중 몇 번, 허용 위치 오차
- 전체 통제 시스템에서 명령을 어떻게 받고, 결과를 어떻게 돌려주는가
- 세트 이름 `left`가 맞는가 (임시로 정함)

## 3. 지금 상태

- **코드:** `omx/`는 이전 프로젝트 [omx-dual-arm](https://github.com/konor123/omx-dual-arm) 브랜치 `dhlee` 3f79f0f에서 가져왔다.
  - 양팔·한 팔 모두 되는 구조를 그대로 두었다.
  - 컨테이너 안 경로는 `/opt/cafe-omx`.
  - 테스트 372개 통과(2026-12-26): `cd omx && python3 -m pytest -q scripts/test omx_collision_guard/test ui/test learning/test agent/test`
- **첫 작업(2026-12-19 결정):** 한 팔로 스테인레스 큐브(카페 얼음 대용, 한 변 23 mm·100 g, 컵 입구 90 mm·높이 135 mm(2026-12-21 사용자))를 플라스틱 컵에 넣기, π0.5 미세조정으로 시도. 계획: `docs/plan/2026-12-19-ice-to-cup-pi05.md`.
  - P1(한 팔 학습 경로)·P1b(한 팔 내보내기·평가·관문 로직) 완료, 시험 237개.
  - P1c 완료(시험 250개): 정책 `/left/policy/joint_trajectory` → 관문 → `/left/leader/joint_trajectory`. 관문은 `./omx start left --no-leader`일 때만 켜진다. 리더가 있을 때는 중계가 리더 명령을 정책 토픽으로 복사한다(녹화용). 실제 팔로는 아직 안 돌려 봄.
  - Thor(`mrod@100.87.151.16`): 이 PC 키로 접속 됨. 메모리 122 GB 중 58 GB를 다른 서비스(vLLM, RAG, STT/TTS, XR 등 9개 컨테이너)가 씀. 사용자 결정: Thor를 쓰는 동안 9개를 꺼도 되고, 끝나면 9개를 다시 켠다(끄기 전에 다시 켜는 방법을 기록).
- **방향 바뀜(2026-12-21):** π0.5는 T1에서 멈춤(PaliGemma 접근 대기). **지금은 RUA 방식**: 고수준 Claude(판단·계획, Claude API) + 저수준 팔 관절·그리퍼(`./omx skill`). 계획 `docs/plan/2026-12-21-rua-pick-place.md`. R1(역기구학 `arm_ik.py`), R2(`./omx skill`), A0(에이전트 실행부 `omx/agent/`, 가짜 Claude로만 시험) 완료. 큐브 23 mm·100 g, 컵 입구 90 mm·높이 135 mm. Claude가 팔을 움직일 때 시도마다 묻지 않기로 사용자 결정.
- **세션 정리(2026-12-21, 다른 PC에서 이어 갈 때 먼저 읽기):** `docs/worklog/2026-12-21-session-summary.md`. 집 PC(OMX 없음)에서는 팔 명령 없이 에이전트·프롬프트·시험만.
- **팔 끄기(2026-12-26부터):** 손으로 받치고 `./omx stop`(`park`는 고칠 때까지 쓰지 않는다). 낮은 자세에서 바로 끄면 그리퍼가 작업대에 처박힌다. 작업 면(카펫)은 베이스 기준 **z = 0**(2026-12-26 정정: 13 mm 판은 모델에 이미 들어 있다. 옛 −13은 잘못).
- **지금 (2026-12-26 15시대, 아래 목록보다 새 내용):** R4b 실제 집기 **3/3 성공**. top 카메라로 큐브를 찾아 컵에 넣는다(`./omx cube teach`, `fit`, `pick`; `omx/README.md` 「큐브 찾아 집기」). 관절 값으로 계산한 손끝은 실제보다 11~17 mm 이상 높아 리더 시범으로 맞췄다. top 카메라, 팔 받침, 컵 자리를 움직이면 다시 가르친다. **`park`는 쓰지 않는다**(joint4가 약 1.88 rad에서 걸림): 손으로 받치고 `./omx stop`. 컵 밀림은 고침(1 mm). 남은 일: 자리를 바꿔 10회(지금 3/3) → 큐브 두 개 → API 키 → R8a.
- **다음 세션 (2026-12-26 토요일, 사용자가 이 노트북을 다시 씀) 할 일.** 사용자가 "이어서 진행해줘"라고 하면:
  1. (bring-up 4단계는 2026-12-21 완료.)
  2. API 키: mrod 조직 가입 승인 대기(사용자가 console.anthropic.com에 로그인해 대시보드가 보이면 승인됨). 키는 `~/.config/cafe-anthropic/api_key`(600), 넣는 명령은 `omx/agent/README.md`. 키 생기면 팔 없이 `--skill-dry-run`으로 첫 호출 1회.
  3. R3 완료(2026-12-21: 리더 없이 10/10 도착, 높이 100 mm에서 처짐 8~14 mm, 반복성 약 1 mm). R2b 완료(park, 처짐 보정, 실제 팔은 아직). R2c(쥔 채 옮길 때 그리퍼 유지, 지침 높이)·R2d(관문 새 시도를 지난 출력에서 시작, `dual_arm.yaml`에 `resume` 절 넣음)·R2e(접힌 자리에서 시작, 카메라 늦은 설정 기다리기; 켜기 전 팔 모양은 `omx/README.md` 「접은 자리에서 시작하기」) 코드 완료(2026-12-26, 시험 408개). R3d(2026-12-26): ID 13 나사가 헐거웠고 조인 뒤 손가락 끝 73→85 mm(바로잡은 계산 92). R3e(면 z 0, 손가락 70 mm) 코드 완료, 시험 413개. 다음 **R3b 다시: z 25 두 곳에서 손가락 끝 높이 재기 + 첫 실제 park(느리게, 허락 받고)** → R4·R5(카메라 보정) → R8a. R3에서 쓴 신호 방식: 사람이 `touch /tmp/r3_next`로 다음 동작 허락.
- **하드웨어 (2026-12-19 확인):** 한 세트만 연결돼 있고, 모두 USB 허브 하나에 꽂혀 있다.
  - 리더 보드 `AF278552…`, 팔로워 보드 `FDC73ADC…`. 모터 ID로 구분했다(리더 1~6, 팔로워 11~16).
  - 카메라 `top` = SNAP U2. 위에서 작업대를 내려다본다.
  - 카메라 `wrist` = Innomaker U20CAM. 그리퍼에 달린 손목 카메라다.
  - 모두 by-id 경로로 `omx/configs/sets.yaml`에 적었다. 이 파일은 PC 전용이라 git에 넣지 않는다.
- **bring-up 확인(2026-12-19, `docs/plan/2026-12-19-bringup-verify.md`):**
  - 1단계 카메라 이름 top + wrist(코드) 완료. 3단계 카메라 MJPG 640×480 30 fps 통과, 값은 `sets.yaml`.
  - 2단계 보드 읽기 통과. 리더 공급 전압이 낮다(구동 중 중앙값 4.3 V, 최저 3.3 V, XL330 하한 3.7 V). 이전 프로젝트는 같은 허브 연결로 더 낮았는데(최저 3.0 V) 수건 ACT에 성공했고, 오늘 리더 통신·하드웨어 오류 0건이라 허용. 리더 오류가 나면 전원 분리를 시험한다.
  - 4단계 완료(2026-12-21): 리더 추종 3회, 관절 6개 모두 같은 방향, 오류 0. 리더 joint2가 팔로워 하한(−1.868 rad)보다 내려가면 팔로워가 안 따라옴(녹화 전 처리 필요).
- **작업 기록:** hook이 이 문서 6절과 `docs/worklog/`, 노션(`작업 기록 YYYY-MM-DD`, 토큰은 `~/.config/cafe-notion/`)에 남긴다.
- **아직 안 한 것:**
  - 새 보드의 그리퍼 맞춤값(`leader_gripper_map`) 재기
- **git (2026-12-19):** 원격 `origin` = `git@github.com:datbang933/omx_cafe.git`(SSH 키 등록됨, push 가능), 커밋 이메일 `datbang933@gmail.com`. `331f3c4`까지 push함.

## 4. 이전 프로젝트에서 알게 된 것

출처: omx-dual-arm, 양팔로 수건 반 접기.

- 소프트웨어 구성: 컨테이너 `open_manipulator`(ROS 2 Jazzy), `cyclo_intelligence`(녹화·변환·추론 웹 화면 http://localhost:7080), `lerobot_server`(학습·추론 worker). 통신은 Zenoh.
- 모방학습 흐름: Cyclo로 녹화 → LeRobot v3.0 변환 → `omx/learning/train.py`로 ACT 학습 → Cyclo에서 추론.
- ACT 결과
  - 데이터: 48개 시범, 영상을 320×240으로 줄여 학습(`learning/resize_dataset.py`).
  - 학습: batch 8, 40k step, RTX 5070 Ti Laptop에서 약 41분.
  - 실제 팔로 반 접기에 성공했다.
- 데이터와 모델(공개)
  - https://huggingface.co/datasets/dustin1533/omx_dual_towel_t1
  - https://huggingface.co/dustin1533/act_towel_t1
- 줄인 영상으로 학습한 모델은 추론할 때도 줄여야 한다.
  - `~/cyclo_intelligence/cyclo_brain/policy/lerobot/configs/inference_inputs/act.yaml`에 resize를 넣어 두었다.
  - 이 수정은 로컬에만 있다. Cyclo를 다시 받으면 사라진다.
- LeRobot worker 이미지는 이 PC GPU(Blackwell)에 맞게 `GPU_ARCH=blackwell`로 빌드했다.
- 녹화한 리더 목표값이 팔로워 관절 범위를 넘을 수 있다. 정책 관문(policy gate)의 `out_of_range: clamp`로 한계까지 자른다.
- 에피소드는 15초 정도가 적당했다. 20초는 끝에 남는 시간이 길었다.

## 5. 일하는 방식

- `claude --agent planner`(빨강)로 연다.
  - planner는 `docs/plan/`에 단계를 쓰고, 구현은 developer(파랑)에게 맡긴다.
  - 단계마다 실제 팔에서 확인할 결과 하나와 완료 기준을 둔다.
- **팔로워를 움직이는 명령은 사용자 허락을 받고 실행한다.**
- 사용자와는 한국어로 이야기한다.
- 커밋은 요청이 있을 때만 하고, `user.name=dhlee`로 한다.
  - Claude는 GitHub에 push할 권한이 없다. 사용자가 직접 push한다.
- 이전 저장소 `/home/st/omx/omx-dual-arm`은 고치지 않는다.
  - 그 저장소의 `dhlee` 브랜치에 `main`을 합치지 않는다.

## 6. 작업 기록 (자동)

<!-- .claude/hooks/handoff_log.py가 프롬프트마다 자동으로 붙인다. 1~5절은 사람이 쓰고 hook은 건드리지 않는다. -->

이전 기록: `docs/worklog/` (날짜별, 오래된 블록부터 옮김)

### 2026-12-26 16:04 프롬프트

```text
리더 쪽 3, 높이 4
```

### 2026-12-26 16:04 작업

````markdown
정확히 이해했습니다. **놓는 자리를 팔로워 쪽으로 2 cm 옮기겠습니다.** 손목(ID 14)이 걸리지 않는 높이로 맞추고 있습니다.

3 cm가 아니라 2 cm로 하는 이유는, 사진으로 어림한 값은 그보다 덜 치우쳤다고 나오기 때문입니다. 둘 사이로 잡으면 어느 쪽이 맞더라도 컵 안에 들어갑니다. 한 번 해 보고 남은 만큼 더 맞추겠습니다.

지금 두 가지가 동시에 진행 중입니다.
- 놓는 자리 보정
- 큐브 두 개를 차례로 넣는 프로그램

**하실 일은 없습니다.** 팔이 오래 버티고 있으니, 기다리는 동안 팔로워를 손으로 받치고 꺼 두시면 좋겠습니다.
```bash
cd ~/cafe/omx && ./omx stop
```
컵 속 큐브는 꺼내 두시고, 큐브 두 개를 준비해 주세요. 다 되면 놓을 자리와 켜는 방법을 알려 드리겠습니다.
````

변경 파일 (`git status --short`)

```text
 M README.md
 M docs/HANDOFF.md
 M docs/ROADMAP.md
 M docs/plan/2026-12-21-rua-pick-place.md
 M docs/worklog/2026-12-21.md
 M omx/README.md
 M omx/agent/README.md
 M omx/agent/agent_config.py
 M omx/agent/prompts/common.md
 M omx/agent/prompts/planner.md
 M omx/agent/prompts/single.md
 M omx/agent/rua_agent.py
 M omx/agent/skill_tools.py
 M omx/agent/test/test_agent.py
 M omx/configs/agent.example.yaml
 M omx/configs/dual_arm.example.yaml
 M omx/configs/dual_arm.yaml
 M omx/configs/skill.example.yaml
 M omx/configs/skill.yaml
 M omx/omx
 M omx/scripts/arm_skill.py
 M omx/scripts/camera.py
 M omx/scripts/policy_gate.py
 M omx/scripts/test/test_arm_skill.py
 M omx/scripts/test/test_arm_skill_park.py
 M omx/scripts/test/test_camera.py
?? docs/worklog/2026-12-26.md
?? omx/scripts/cube_map.py
?? omx/scripts/teach_replay.py
?? omx/scripts/test/data/
?? omx/scripts/test/test_arm_skill_r2c.py
?? omx/scripts/test/test_arm_skill_r2e.py
?? omx/scripts/test/test_cube_map.py
?? omx/scripts/test/test_policy_gate_resume.py
?? omx/scripts/test/test_teach_replay.py
```

### 2026-12-26 16:05 에이전트 보고

```markdown
`pick.above_cup_offset_mm`를 [15, 0, 10]에서 **[15, -20, 10]**(길이 26.9 mm)으로 바꿨습니다. 첫 후보가 검사를 모두 통과해 z는 낮추지 않았습니다. 호스트 계산만 했고 실제 팔로는 확인하지 않았습니다.

**경로 계산**

가르친 6곳, 접은 자리에서 대기 자세로 가는 길, 큐브 (142,282)와 (140,257)의 전체 경로가 통과합니다. 검사 기준은 바꾸지 않았습니다.

| | 전 [15, 0, 10] | 지금 [15, -20, 10] |
|---|---|---|
| joint4 명령 (상한 1.85) | 1.8500 | 1.8499 |
| 손 기울기 | -3.3° | -2.0° |
| 컵 검사 여유 | 2.6 mm | 2.2 mm |

- joint4는 전과 같이 상한에 붙어 있습니다.
- z를 낮추면 컵 검사 여유가 늘어납니다. z 5면 5.2 mm이고, z 0이면 8.6 mm에 above_cup의 joint4가 1.817입니다. 큐브를 더 낮은 데서 놓고 싶을 때 쓸 수 있습니다.

**0.10 rad 벌릴 때 손가락** (3회째 실제 도착 자세를 같은 만큼 옮겨 계산, 컵 가운데 x 161~169)
- **y 120~150:** 손가락의 먼 끝이 컵 가운데에서 24~42 mm로, 입구 반지름 45 mm 안입니다.
- **y 155:** 44~46 mm입니다. 가장 나쁜 (169,155)에서 1 mm 넘습니다.
- **높이:** 손가락 최저 높이는 모델로 177 mm이고 3회째는 176 mm였습니다. 사용자가 본 "입구보다 약 4 cm 위"가 맞다면 이번에도 입구 위라 컵에 닿지 않습니다.

**큐브가 들어갈 여유**
- 집는 점에서 컵 가운데까지는, 사용자가 본 값(y 약 122)이 맞으면 약 6~15 mm입니다.
- 사진 어림 중 가장 먼 (169,155)가 맞으면 26 mm입니다. 여기에 큐브 모서리 16 mm를 더하면 42 mm로, 가정한 컵 안쪽 반지름 약 42 mm와 같아 여유가 없습니다.
- 다음 집기에서는 집게가 컵 가운데에서 어느 쪽으로 얼마나 벗어났는지 다시 봐 주세요.

**시험:** `scripts/test` 307 passed, 2 skipped. 이 값에 기대는 시험은 없었습니다.

**합칠 때 주의:** `cube pick --count` 작업의 scratch 복사본(`/tmp/claude-1000/s/559225931169/scratchpad/two`)은 이 변경 전에 만든 것입니다. 거기의 `skill.yaml`을 통째로 덮어쓰면 값이 [15, 0, 10]으로 돌아갑니다. 합친 뒤 이 줄을 확인하세요. 단계 문서도 끝에 절을 하나 붙였으니 마찬가지입니다.

팔 명령, 컨테이너 복사, 가르친 자료 수정, 커밋은 하지 않았습니다.

바꾼 파일:
- `/home/st/cafe/omx/configs/skill.yaml` (90행 값과 주석)
- `/home/st/cafe/docs/plan/2026-12-21-rua-pick-place.md` (끝에 짧은 절)

계산 스크립트: `/tmp/claude-1000/s/559225931169/scratchpad/off.py`
```

### 2026-12-26 16:05 작업

```markdown
놓는 자리 보정은 끝났습니다. 팔로워 쪽으로 2 cm 옮겼고, 경로 검사도 모두 통과했습니다.

두 개 넣기 프로그램은 아직 만드는 중입니다. 다 되면 바로 알려 드리겠습니다.

그때까지는 하실 일이 없습니다.
```

변경 파일 (`git status --short`)

```text
 M README.md
 M docs/HANDOFF.md
 M docs/ROADMAP.md
 M docs/plan/2026-12-21-rua-pick-place.md
 M docs/worklog/2026-12-21.md
 M omx/README.md
 M omx/agent/README.md
 M omx/agent/agent_config.py
 M omx/agent/prompts/common.md
 M omx/agent/prompts/planner.md
 M omx/agent/prompts/single.md
 M omx/agent/rua_agent.py
 M omx/agent/skill_tools.py
 M omx/agent/test/test_agent.py
 M omx/configs/agent.example.yaml
 M omx/configs/dual_arm.example.yaml
 M omx/configs/dual_arm.yaml
 M omx/configs/skill.example.yaml
 M omx/configs/skill.yaml
 M omx/omx
 M omx/scripts/arm_skill.py
 M omx/scripts/camera.py
 M omx/scripts/policy_gate.py
 M omx/scripts/test/test_arm_skill.py
 M omx/scripts/test/test_arm_skill_park.py
 M omx/scripts/test/test_camera.py
?? docs/worklog/2026-12-26.md
?? omx/scripts/cube_map.py
?? omx/scripts/teach_replay.py
?? omx/scripts/test/data/
?? omx/scripts/test/test_arm_skill_r2c.py
?? omx/scripts/test/test_arm_skill_r2e.py
?? omx/scripts/test/test_cube_map.py
?? omx/scripts/test/test_policy_gate_resume.py
?? omx/scripts/test/test_teach_replay.py
```

### 2026-12-26 16:06 프롬프트

```text
지금 잘 되니까 일단 git commit과 푸시하고  그리고 작업일지 갱신도 계속하는 거지?
```
