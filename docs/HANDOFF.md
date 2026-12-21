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
  - 테스트 354개 통과(2026-12-21): `cd omx && python3 -m pytest -q scripts/test omx_collision_guard/test ui/test learning/test agent/test`
- **첫 작업(2026-12-19 결정):** 한 팔로 스테인레스 큐브(카페 얼음 대용, 한 변 23 mm·100 g, 컵 입구 90 mm·높이 135 mm(2026-12-21 사용자))를 플라스틱 컵에 넣기, π0.5 미세조정으로 시도. 계획: `docs/plan/2026-12-19-ice-to-cup-pi05.md`.
  - P1(한 팔 학습 경로)·P1b(한 팔 내보내기·평가·관문 로직) 완료, 시험 237개.
  - P1c 완료(시험 250개): 정책 `/left/policy/joint_trajectory` → 관문 → `/left/leader/joint_trajectory`. 관문은 `./omx start left --no-leader`일 때만 켜진다. 리더가 있을 때는 중계가 리더 명령을 정책 토픽으로 복사한다(녹화용). 실제 팔로는 아직 안 돌려 봄.
  - Thor(`mrod@100.87.151.16`): 이 PC 키로 접속 됨. 메모리 122 GB 중 58 GB를 다른 서비스(vLLM, RAG, STT/TTS, XR 등 9개 컨테이너)가 씀. 사용자 결정: Thor를 쓰는 동안 9개를 꺼도 되고, 끝나면 9개를 다시 켠다(끄기 전에 다시 켜는 방법을 기록).
- **방향 바뀜(2026-12-21):** π0.5는 T1에서 멈춤(PaliGemma 접근 대기). **지금은 RUA 방식**: 고수준 Claude(판단·계획, Claude API) + 저수준 팔 관절·그리퍼(`./omx skill`). 계획 `docs/plan/2026-12-21-rua-pick-place.md`. R1(역기구학 `arm_ik.py`), R2(`./omx skill`), A0(에이전트 실행부 `omx/agent/`, 가짜 Claude로만 시험) 완료. 큐브 23 mm·100 g, 컵 입구 90 mm·높이 135 mm. Claude가 팔을 움직일 때 시도마다 묻지 않기로 사용자 결정.
- **세션 정리(2026-12-21, 다른 PC에서 이어 갈 때 먼저 읽기):** `docs/worklog/2026-12-21-session-summary.md`. 집 PC(OMX 없음)에서는 팔 명령 없이 에이전트·프롬프트·시험만.
- **팔 끄기 순서(2026-12-21 사고 뒤):** `./omx skill park` → `./omx stop`. 낮은 자세에서 바로 끄면 그리퍼가 작업대에 처박힌다. 작업 면은 베이스 기준 z = −13 mm(13 mm 판 위 설치).
- **다음 세션 (2026-12-26 토요일, 사용자가 이 노트북을 다시 씀) 할 일.** 사용자가 "이어서 진행해줘"라고 하면:
  1. (bring-up 4단계는 2026-12-21 완료.)
  2. API 키: mrod 조직 가입 승인 대기(사용자가 console.anthropic.com에 로그인해 대시보드가 보이면 승인됨). 키는 `~/.config/cafe-anthropic/api_key`(600), 넣는 명령은 `omx/agent/README.md`. 키 생기면 팔 없이 `--skill-dry-run`으로 첫 호출 1회.
  3. R3 완료(2026-12-21: 리더 없이 10/10 도착, 높이 100 mm에서 처짐 8~14 mm, 반복성 약 1 mm). R2b 완료(park, 처짐 보정, 작업대 −13 mm, 실제 팔은 아직). 다음 **높이 실측 + 첫 실제 park(느리게, 허락 받고)** → R2c(코드: 쥔 채 옮길 때 그리퍼 유지, 지침 높이) → R4·R5(카메라 보정) → R8a. R3에서 쓴 신호 방식: 사람이 `touch /tmp/r3_next`로 다음 동작 허락.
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

### 2026-12-21 21:57 프롬프트

```text
응 계속 @docs/HANDOFF.md 와 노션이 일지 기록하고 있지?
```

### 2026-12-21 21:57 작업

```markdown
네, 두 곳 모두 자동으로 기록되고 있습니다. 읽기만 해서 확인했습니다.

| 어디에 | 확인한 것 |
|---|---|
| `docs/HANDOFF.md` 6절 | 프롬프트와 제 답변이 자동으로 붙고 있습니다. 방금 21:53, 21:54 블록까지 들어가 있습니다. 오래된 블록은 `docs/worklog/` 날짜별 파일로 옮겨집니다. |
| 노션 | 오늘 페이지 `작업 기록 2026-12-21`이 있고, 마지막으로 보낸 시각이 **21:57:02**입니다. |

- 이 일은 hook(`.claude/hooks/handoff_log.py`, `notion_sync.py`)이 프롬프트마다 저절로 합니다. 따로 하실 일은 없습니다.
- 다만 hook은 대화를 그대로 받아 적기만 합니다. "지금 어디까지 왔는지"를 정리한 HANDOFF 3절은 제가 단계가 끝날 때 고칩니다. R3 완료는 이미 고쳐 두었고, R2b와 오늘 일을 마칠 때 커밋하기 전에 한 번 더 고치겠습니다.
- 그래서 집 PC에서 저장소를 받으면, 오늘 대화 기록(6절과 `docs/worklog/2026-12-21.md`)과 정리된 상태(3절)를 모두 볼 수 있습니다.

R2b는 아직 진행 중입니다(예시 설정 파일을 쓰는 중). 22:12까지 끝나면 커밋하고 push하겠습니다. 끝나지 않으면 완성된 부분만 커밋해서 push하겠습니다.
```

변경 파일 (`git status --short`)

```text
 M docs/HANDOFF.md
 M docs/ROADMAP.md
 M docs/interfaces.md
 M docs/plan/2026-12-19-bringup-verify.md
 M docs/plan/2026-12-19-ice-to-cup-pi05.md
 M docs/worklog/2026-12-19.md
 M omx/README.md
 M omx/omx
?? docs/plan/2026-12-21-rua-pick-place.md
?? docs/plan/img/
?? docs/worklog/2026-12-21.md
?? omx/agent/
?? omx/configs/agent.example.yaml
?? omx/configs/dual_arm.yaml
?? omx/configs/skill.example.yaml
?? omx/scripts/arm_ik.py
?? omx/scripts/arm_skill.py
?? omx/scripts/test/test_arm_ik.py
?? omx/scripts/test/test_arm_skill.py
```

### 2026-12-21 22:02 프롬프트

```text
그럼 이 프로젝트 푸시할 때 다른 pc에서도 이어서 작업할 수 있게 이 세션 내용을 자세하게 적어서 푸시해.
```

### 2026-12-21 22:03 작업

```markdown
이 세션 내용을 다른 PC에서 이어 갈 수 있게 정리해 두었습니다. 아직 커밋과 push는 하지 않았습니다. R2b가 아직 돌고 있어서, 끝나면 같이 올리겠습니다.

**새 파일:** `docs/worklog/2026-12-21-session-summary.md`
1. **무엇을 하고 있나:** 큐브를 컵에 넣기. π0.5에서 RUA로 바꾼 이유와 사용자 결정을 적었습니다.
2. **끝낸 것:** bring-up 1~4, P1~P1c, R1·R2·A0, R3(10번 중 10번 도착)를 시험 결과와 함께 표로 정리했습니다.
3. **R3에서 알게 된 것**
   - 높은 자세에서 손끝이 8~14 mm 처집니다.
   - 13 mm 판 때문에 작업 면이 −13 mm입니다.
   - P1 실측 결과 앞으로 14 mm, 아래로 13 mm 어긋나 어깨 0점 차이가 의심됩니다.
   - 그리퍼가 카펫에 처박힌 원인과 대책을 적었습니다.
   - 팔꿈치 한계는 1.65로 바꿨고, 신호 방식(`touch /tmp/r3_next`)도 기록했습니다.
4. **다음 할 일 순서:** R2b 확인 → 높이 실측 → 카메라 보정 → API 키 → R8
5. **집 PC(OMX 없음)에서 할 수 있는 것과 하면 안 되는 것**
   - 저장소 받는 방법, 시험과 에이전트 돌리는 방법을 적었습니다.
   - 노션 기록은 토큰이 있는 이 PC에서만 된다는 점도 적었습니다.
6. **사용자 결정 모음, 남은 질문**

**`docs/HANDOFF.md` 3절에 더한 것**
- 다른 PC에서 이어 갈 때는 위 파일을 먼저 읽으라는 안내
- **팔 끄기 순서: `./omx skill park` → `./omx stop`**, 작업 면 −13 mm

## 집 PC에서 시작하는 법
1. `git clone git@github.com:datbang933/omx_cafe.git`를 실행합니다. 집 PC의 SSH 키가 GitHub에 등록돼 있어야 합니다.
2. 저장소 폴더에서 `claude --agent planner`를 엽니다.
3. "집에서 RUA 공부할 거야, 이어서 해줘"라고 하시면 됩니다.

R2b가 끝나면 시험을 다시 돌려 확인하고, R2b 결과를 정리 파일에 반영한 뒤 바로 커밋하고 push하겠습니다. 22:12까지 끝나지 않으면 그때까지 완성된 부분만 올리겠습니다.
```

변경 파일 (`git status --short`)

```text
 M docs/HANDOFF.md
 M docs/ROADMAP.md
 M docs/interfaces.md
 M docs/plan/2026-12-19-bringup-verify.md
 M docs/plan/2026-12-19-ice-to-cup-pi05.md
 M docs/worklog/2026-12-19.md
 M omx/README.md
 M omx/omx
?? docs/plan/2026-12-21-rua-pick-place.md
?? docs/plan/img/
?? docs/worklog/2026-12-21-session-summary.md
?? docs/worklog/2026-12-21.md
?? omx/agent/
?? omx/configs/agent.example.yaml
?? omx/configs/dual_arm.yaml
?? omx/configs/skill.example.yaml
?? omx/configs/skill.yaml
?? omx/scripts/arm_ik.py
?? omx/scripts/arm_skill.py
?? omx/scripts/test/test_arm_ik.py
?? omx/scripts/test/test_arm_skill.py
?? omx/scripts/test/test_arm_skill_park.py
```

### 2026-12-21 22:05 에이전트 보고

```markdown
R2b 구현을 끝냈습니다. 완료 기준은 모두 통과했고, 커밋하지 않았습니다. 실제 팔은 켜지 않았고 모터 레지스터에도 쓰지 않았습니다. 시작 전과 끝에 `./omx status`를 확인했고, 두 번 모두 팔 제어 프로그램 0개, Zenoh 꺼짐, 관문 꺼짐이었습니다. 결과는 단계 문서 「결과 > R2b」에 적었습니다.

## 먼저 정해 주실 것: park의 자기 겹침 검사
지시는 "경로의 자기 겹침 검사는 그대로"였는데, 그대로 적용하면 쉬는 자세 근처에 park를 둘 수 없습니다.
- `model.py` 캡슐로 보면 joint2 −1.78, joint3 1.55~1.62 근처는 joint4를 어떻게 바꿔도 손과 몸통이 2.5~48 mm 겹칩니다. 꺼진 쉬는 자세는 59.6 mm 겹칩니다.
- 겹침 없이 통과하는 가장 가까운 자세는 joint3 약 1.0(손끝 높이 약 150 mm)입니다. 여기서 끄면 아래팔이 0.7 rad 떨어집니다.
- 그래서 접는 경로에만 R2의 "쉬는 자세에서 나올 때" 규칙을 거꾸로 썼습니다(`check_fold`).
  - 겹침은 경로 끝에서만 생기고, park 쪽으로만 늘어야 합니다. 한 번 생기면 사라지면 안 됩니다.
  - 캡슐 쌍이 바뀌며 겹침 값이 조금 출렁입니다. 닫힌 그리퍼 0.1 mm, 연 그리퍼는 최대 4.1 mm로 재서 5 mm까지 허용했습니다.
  - park에서 겹침은 `max_self_overlap_mm` 50 이하여야 합니다.
  - 관절 한계·작업대 검사는 경로 전체에 그대로 둡니다. 거기에 팔·손가락이 베이스 좌표 z 5 mm 위(판 면)여야 한다는 조건을 더했습니다.
- 이 규칙을 받아들일지 정해 주셔야 합니다.

## park 값과 근거
`park.q_rad: [0.0, -1.78, 1.62, 1.59, 0.0]`, 그리퍼는 닫힘(−0.10)입니다.
- 꺼진 자세(j2 −1.80, j3 1.73, j4 1.59)에서 관문 한계(j2 ≥ −1.81, j3 ≤ 1.65) 안쪽으로 0.03씩 둔 값입니다. j4는 꺼진 자세 그대로입니다.
- 끄면 j3가 약 0.11, j2가 약 0.02 rad 더 내려앉습니다. 모델 손끝은 (57.6, −1.6, 21.0)에서 쉬는 자세 (48.3, −0.4, 3.3)으로, 약 18 mm 아래로 갑니다.
- 손가락 최저점은 판 면 위 14.6 mm입니다.
- 순서는 그리퍼 닫기(`close_gripper`) → 손끝을 작업대 위 120 mm(z 107)까지 곧장 위로 → 접기입니다.
  - 이미 높으면 들기를 생략하고, 위로 갈 수 없으면 `home`으로 올립니다.
  - 이미 park이면(j2~j4가 0.15 rad 안, 쉬는 자세 포함) 아무것도 보내지 않습니다.

## 완료 기준 결과
1. **단위 시험** `/home/st/cafe/omx/scripts/test/test_arm_skill_park.py`: **25 passed.**
   - park 경로 검사.
   - stop 경고: 가짜 `docker`로 `./omx stop`을 실제로 실행했습니다. park가 아니면 경고와 `./omx skill park --set <세트>` 안내가 나오고 확인 질문에서 멈춥니다. park이면 경고가 없습니다. 리더 모드 문구는 그대로이고, 세트가 둘이면 세트마다 확인합니다.
   - table.z_mm −13: 상자 z는 −3~187입니다. 상자 바닥을 0으로 낮춰도, 닫힌 손가락이 −10(−13 + 여유 3) 아래로 가는 z −8 목표는 `surface`로 거부됩니다.
   - 보정: 1회, 2회, `max_rounds`, 상한 초과(`too_large`, 보내지 않음), 보정 목표가 상자 밖(187 → 191, `refused`/`box`, 보내지 않음), 끔, 보정 뒤 `move_by`가 원래 목표에서 재기.
2. **팔 없이 R2 방식으로 보정 뒤 5/5 (3 mm 안), park 1회 도착.**
   - 구성: 실제 Zenoh 라우터, 실제 `policy_gate.py --set arm_a`, 가짜 팔로워입니다. 가짜 팔로워의 j2·j3는 R3에서 잰 오차를 명령 손끝에서 가까운 R3 점일수록 크게 가중해(역제곱) 섞어 처지게 했습니다.

   | 점 | 보정 전 오차 (mm) | 보정 후 오차 (mm) | 보정 횟수 |
   |---|---|---|---|
   | P1 | 9.6 | 0.7 | 1 |
   | P2 | 10.1 | 0.5 | 1 |
   | P3 | 8.6 | 0.6 | 1 |
   | P4 | 14.5 | 1.5 | 1 |
   | P5 | 10.2 | 0.5 | 1 |

   - 이어서 `move_by 0 0 -20`은 보정 전 10.1 mm, 후 0.7 mm였습니다.
   - `park`는 닫기 2.97 s → 들기 1.06 s → 접기 10.27 s로 모두 도착했고 `at_park: true`였습니다. 다시 `park`를 부르면 `already_parked`로 아무것도 보내지 않습니다.
   - 관문 기록: 통과 5,199개, 거부 101개입니다. 거부는 모두 `초기 입력 대기 중`이고, 범위 거부·clamp는 0입니다.
   - 띄운 노드는 PID로 직접 껐고, 컨테이너의 `/tmp/r2btest`도 지웠습니다. 기록은 `/tmp/claude-1000/s/559225931169/scratchpad/r2b/`에 있습니다.
3. **omx 전체 시험: 354 passed, 3 skipped** (이전 329).
4. README 갱신했습니다. 끄기 순서 "park → stop"과 보정의 한계를 적었습니다.

## 바꾼 파일
- `/home/st/cafe/omx/scripts/arm_skill.py`
  - `park` 명령과 처짐 보정(`run_corrected`).
  - 도착 뒤 팔이 멈추기를 기다리는 단계(settle)와 결과의 `tcp_error_mm`, `tcp_error_xyz_mm`.
  - `state`에 `at_park` 판정.
  - `--no-correct` 옵션, 저장 파일에 `goal_mm`.
- `/home/st/cafe/omx/configs/skill.example.yaml`: `park`, `correct` 절 추가.
- `/home/st/cafe/omx/configs/skill.yaml` (새 파일): 예시 그대로에 `table.z_mm: -13`만 바꿨습니다. 나머지가 예시와 같은지 시험으로 확인했습니다.
  - **git에서 빠지지 않습니다.** `?? omx/configs/skill.yaml`로 보이고, `dual_arm.yaml`과 같은 처지입니다.
- `/home/st/cafe/omx/omx`: `./omx stop`이 `LEADER=0`이면 `SETS`의 세트마다 park인지 보고, 아니면 경고한 뒤 기존 확인 질문을 받습니다. 막지는 않습니다.
- `/home/st/cafe/omx/scripts/test/test_arm_skill_park.py` (새 파일)
- `/home/st/cafe/omx/README.md`
- `/home/st/cafe/docs/plan/2026-12-21-rua-pick-place.md`: 「결과 > R2b」

## 한 팔에만 맞는 결정
- park 값과 작업대 높이는 세트 하나의 베이스 기준입니다. 두 팔이면 `skill.yaml`의 `sets: <세트>:`로 세트마다 덮어씁니다.
- 두 팔이 서로의 park 경로에 들어오는지는 보지 않습니다.

## 남은 위험
1. **park는 실제 팔로 돌려 보지 않았습니다.** "모델상 쉬는 자세보다 덜 겹치니 닿지 않을 것"이라는 추정입니다. 첫 실제 park는 `--speed 0.15`로 느리게 하고, 사람이 12 V 플러그 옆에서 봐야 합니다.
2. **처짐 때문에 "지난 명령에서 출발" 규칙이 거의 쓰이지 않습니다.** R2부터 있던 문제이고, 고치지 않았습니다(범위 밖).
   - `choose_start`는 측정이 명령의 0.025 rad 안일 때만 지난 명령으로 출발하는데, 높은 자세의 처짐은 0.03~0.05 rad입니다. 가짜 시험에서도 `move_by`가 `start_from: measured`였습니다.
   - 그래서 큐브를 쥔 채 팔을 옮기면 그리퍼가 측정값으로 명령돼 쥔 힘이 풀릴 수 있습니다. R6 전에 고쳐야 합니다.
3. 보정은 관절 추종 처짐만 고칩니다. R3 P1 자 측정에서 본 앞 14 mm, 아래 13 mm 차이는 그대로 남습니다.
4. 13 mm 판의 크기를 모릅니다. 판 면을 z 0으로 보고 `park.floor_mm` 5만 지킵니다.
5. 이번 변경 뒤 `./omx start`를 하지 않았으면 컨테이너의 `arm_skill.py`가 옛 복사본입니다. 그러면 `./omx stop`이 park 판정을 얻지 못해 늘 경고합니다. 또 `./omx stop`은 확인 질문 전에 관절 상태를 최대 8 s 읽습니다.
6. 에이전트 지침(`agent/prompts/common.md`)의 집기 높이 출발값(z 12~15)은 아직 작업대 0 기준입니다. move_to의 z가 베이스 좌표라는 설명도 없습니다. 고치지 않았습니다(범위 밖).

## planner에게 넘길 질문
- 위 자기 겹침 규칙을 받아들일지.
- `choose_start` 허용값을 R6 전에 고칠 단계로 둘지.
- `skill.yaml`·`dual_arm.yaml`을 git에 넣을지.
- 에이전트 지침의 높이 수치를 −13 기준으로 고칠 단계를 둘지.
```
