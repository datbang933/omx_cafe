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
- **지금 (2026-12-26 15시대, 아래 목록보다 새 내용):** R4b 실제 집기 **큐브 5/5 성공**(두 개 연속 포함, 놓는 법 `docs/cube-layout.md`). top 카메라로 큐브를 찾아 컵에 넣는다(`./omx cube teach`, `fit`, `pick`; `omx/README.md` 「큐브 찾아 집기」). 관절 값으로 계산한 손끝은 실제보다 11~17 mm 이상 높아 리더 시범으로 맞췄다. top 카메라, 팔 받침, 컵 자리를 움직이면 다시 가르친다. **`park`는 쓰지 않는다**(joint4가 약 1.88 rad에서 걸림): 손으로 받치고 `./omx stop`. 컵 밀림은 고침(1 mm). 남은 일: 자리를 바꿔 10개(지금 5/5) → API 키 → R8a.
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

### 2026-12-26 16:21 프롬프트

```text
놨어 확인하고 컵에 넣어봐
```

### 2026-12-26 16:21 작업

```markdown
두 큐브를 앞뒤로 놓으신 건 맞는데, **둘 다 팔에 너무 가깝습니다.** 가까운 큐브는 집게에 가려서 카메라에 안 보입니다. 팔은 아직 움직이지 않았고, 컵 자리는 좋습니다.

**두 큐브를 모두 팔에서 멀어지는 쪽으로 8 cm** 옮겨 주세요. 좌우 위치와 큐브끼리의 방향은 지금 그대로 두면 됩니다.

쉽게 하시려면 이렇게 하세요.
1. **먼 쪽 큐브**를 먼저 8 cm 더 멀리 옮깁니다.
2. **가까운 큐브**를, 먼 쪽 큐브에서 팔 쪽으로 **6~7 cm** 떨어진 곳에 놓습니다.

손을 치우고 **"놨어"**라고 해 주시면, 검사하고 통과하면 바로 두 개를 넣겠습니다.
```

변경 파일 (`git status --short`)

```text
 M ../docs/HANDOFF.md
 M ../docs/plan/2026-12-21-rua-pick-place.md
 M ../docs/worklog/2026-12-26.md
 M README.md
 M omx
 M scripts/cube_map.py
 M scripts/test/test_cube_map.py
```

### 2026-12-26 16:22 프롬프트

```text
1번으로만 옮겨서 놨어
```

### 2026-12-26 16:22 작업

```markdown
**먼 쪽 큐브는 좋습니다. 그대로 두세요.** 이제 하나만 더 옮기시면 됩니다.

팔 바로 앞에 남아 있는 **가까운 큐브**가 아직 집게에 가려 안 보입니다. 이 큐브를 **팔에서 멀어지는 쪽으로 7 cm** 옮겨 주세요. 방금 옮긴 큐브에서 **팔 쪽으로 6 cm** 떨어진 자리입니다.

손을 치우고 **"놨어"**라고 해 주시면, 검사 후 바로 시작합니다.
```

변경 파일 (`git status --short`)

```text
 M ../docs/HANDOFF.md
 M ../docs/plan/2026-12-21-rua-pick-place.md
 M ../docs/worklog/2026-12-26.md
 M README.md
 M omx
 M scripts/cube_map.py
 M scripts/test/test_cube_map.py
```

### 2026-12-26 16:23 프롬프트

```text
놨어
```

### 2026-12-26 16:23 작업

```markdown
거의 다 됐습니다. 두 큐브가 다 보이는데, 집게가 옆 큐브를 스칠 만큼 가까워서 멈췄습니다.

**먼 쪽 큐브만** 이렇게 옮겨 주세요.
- **컵 반대쪽으로 2 cm**
- **팔에서 멀어지는 쪽으로 1 cm**

가까운 쪽 큐브는 그대로 두세요. 손을 치우고 **"놨어"**라고 해 주시면, 검사 후 바로 시작합니다.

조금씩 여러 번 옮기시게 해서 죄송합니다. 이 자리가 맞으면 테이프로 표시해 두시면 다음부터는 바로 됩니다.
```

변경 파일 (`git status --short`)

```text
 M ../docs/HANDOFF.md
 M ../docs/plan/2026-12-21-rua-pick-place.md
 M ../docs/worklog/2026-12-26.md
 M README.md
 M omx
 M scripts/cube_map.py
 M scripts/test/test_cube_map.py
```

### 2026-12-26 16:23 프롬프트

```text
놨어
```

### 2026-12-26 16:23 작업

```markdown
곧 가까운 큐브부터 집습니다. 첫 번째를 넣고 돌아온 뒤 **잠깐 멈추는 것은 사진을 다시 찍는 것**이니 그대로 두세요.

놓는 순간 **집게가 컵 가운데에 있는지**만 봐 주세요. 이상하면 12 V를 뽑으시면 됩니다.
```

변경 파일 (`git status --short`)

```text
 M ../docs/HANDOFF.md
 M ../docs/plan/2026-12-21-rua-pick-place.md
 M ../docs/worklog/2026-12-26.md
 M README.md
 M omx
 M scripts/cube_map.py
 M scripts/test/test_cube_map.py
```

### 2026-12-26 16:26 프롬프트

```text
둘 다 컵에 들어갔어. 큐브를 어떻게 배치해야 하는지 그것 까지 정리해서 커밋 푸시 해줘.
```

### 2026-12-26 16:26 에이전트 보고

```markdown
**결과: 큐브 두 개 모두 컵에 들어갔습니다.** `./omx cube pick --count 2 --set left`를 한 번 실행했고 종료 코드는 0입니다. 실패한 구간이나 재시도는 없었습니다. 첫 사진부터 마지막 사진까지 약 1분 43초 걸렸습니다. 팔은 대기 자세에서 힘을 준 채 멈춰 있습니다.

| | 큐브 1 (150,241) | 큐브 2 (119,312) |
|---|---|---|
| 성공 | 예 | 예 |
| 쥠 (`gripper_empty`, grasp·lift·above_cup) | 모두 false | 모두 false |
| 쥔 뒤 그리퍼 위치 (명령 −0.11 rad) | 0.058 → 0.048 rad | 0.060 rad 유지 |
| 도착 최대 오차 | joint3 +0.023 rad | joint3 +0.024 rad |
| 컵 밀림 | 왼쪽 1, 위 1 px (약 1 mm) | 아래 1 px (약 1 mm) |

- 큐브 1을 집을 때 큐브 2와의 최소 거리는 계산값으로 19 mm(lift)였습니다. 큐브 1을 넣은 뒤 큐브 2의 인식 위치는 (119,311)에서 (119,312)로, 사실상 그대로였습니다.

**컵 안 위치** (위 사진 기준. 컵 바닥 중심을 약 (301,196)으로 눈으로 잡은 어림값이고, 1 px은 약 1 mm)
- 큐브 1을 넣은 직후: 약 (305,196). 가운데에서 오른쪽으로 약 4 px이라 거의 가운데입니다.
- 두 개를 넣은 뒤: 하나는 (311,191)로 오른쪽 10·위 5 px, 다른 하나는 (288,205)로 왼쪽 13·아래 9 px입니다. 둘 다 컵 안 바닥 쪽에 나란히 있습니다.
- 큐브 1이 있던 자리에서 둘로 갈라졌으니 큐브 2가 큐브 1을 밀어낸 것으로 보입니다. 어느 쪽이 큐브 2인지는 사진으로 구분되지 않아, 큐브 2가 떨어진 지점은 모릅니다.

**모니터** (07:23:50~07:25:49 UTC, 1초 간격이라 짧은 피크는 놓칠 수 있음)
- 최고 온도: joint2 43 °C (joint1 42, joint3 40, 그리퍼 31, joint4 26)
- joint4 전류: −36~+16 mA
- 최대 부하: joint2 −48.9 %, joint3 −31.3 %. 그리퍼 전류는 최대 −439 mA입니다.
- 하드웨어 오류 0, 통신 실패 0. 최저 전압은 joint1~3 11.1 V, joint4~그리퍼 5.5 V입니다.

**확인하지 못한 것:** `./omx skill look`은 한 번 실행했고 top·wrist 사진이 저장됐지만, 화면 출력이 나오지 않아 종료 코드는 모릅니다. 같은 호출에 묶은 다른 명령의 출력도 일부 빠졌습니다. 원인은 모르고, 1회 지시라 다시 실행하지 않았습니다. wrist 사진은 열어 보지 않았습니다.

**사진**
- 최종 top: /home/st/open_manipulator/docker/workspace/omx-data/look/20261226-072542-393_top.jpg
- 최종 wrist: /home/st/open_manipulator/docker/workspace/omx-data/look/20261226-072542-393_wrist.jpg
- 큐브 1 전/후: /home/st/open_manipulator/docker/workspace/omx-data/taught/left.cube/pick_20261226-072355.jpg, /home/st/open_manipulator/docker/workspace/omx-data/taught/left.cube/pick_20261226-072355_after.jpg
- 큐브 2 전/후: /home/st/open_manipulator/docker/workspace/omx-data/taught/left.cube/pick_20261226-072450.jpg, /home/st/open_manipulator/docker/workspace/omx-data/taught/left.cube/pick_20261226-072450_after.jpg

**기록**
- /home/st/open_manipulator/docker/workspace/omx-data/taught/left.pick.jsonl (마지막 두 줄)
- /home/st/open_manipulator/docker/workspace/omx-data/monitor/2026-12-26T06-52-53.042969+00-00.csv

다른 팔 명령, 프로젝트 파일 수정, 커밋은 하지 않았습니다.
```
