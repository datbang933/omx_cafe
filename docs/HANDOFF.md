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
- **지금 (2026-12-26 15시대, 아래 목록보다 새 내용):** R4b 실제 집기 **큐브 7/7 성공**(쌓인 두 개 포함. 큐브 실측 30 g, 놓는 법 `docs/cube-layout.md`). top 카메라로 큐브를 찾아 컵에 넣는다(`./omx cube teach`, `fit`, `pick`; `omx/README.md` 「큐브 찾아 집기」). 관절 값으로 계산한 손끝은 실제보다 11~17 mm 이상 높아 리더 시범으로 맞췄다. top 카메라, 팔 받침, 컵 자리를 움직이면 다시 가르친다. **`park`는 쓰지 않는다**(joint4가 약 1.88 rad에서 걸림): 손으로 받치고 `./omx stop`. 컵 밀림은 고침(1 mm). 남은 일: 자리를 바꿔 10개(지금 5/5) → API 키 → R8a.
- **팀 저장소(2026-12-26):** [cafe-auto-delivery-ari](https://github.com/devjunsang/cafe-auto-delivery-ari)(비공개) `pickup_omx/`에 `omx/` 사본, `Docs/이대형/`에 HTML 작업 기록. 원본은 이 저장소이고, 올릴 때 다시 복사한다. worklog와 HANDOFF는 올리지 않는다. 사용자는 OMX만 담당한다(아리 아님).
- **CafeOS 연결(I1, 2026-12-26):** `omx/cafeos/`(`./omx cafeos`). 가짜 팔로 주문 1건이 끝까지 감(시험 63개). `--real`은 실제 팔로 미시험. 처음 한 번 `./omx cafeos setup` 필요(아직 안 함). 한 잔에 큐브 2개(60 g)로 팀에 이야기했으나 공용 레시피는 아직 100 g이라 지금은 `HOLD`로 끝난다. 정할 것: `docs/interfaces.md`.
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

### 2026-12-26 17:35 프롬프트

```text
아니 그렇게 작업 공간이 협소해? 만기가 제안한 거처럼 큐브가 비선형적으로 흩어져 있으면 하나씩 집는게 좋을거 같은데 다른 큐브 집게  간섭 때문에 못 집으면 집게 마지막 조인트를 90도 돌려서 집는 방법으로 하면 안될까? 첫번째 문제는 도대체 집을 수있는 공간을 얼마나 좁은지 6개 못 두는지 확인하고 되면 그렇게 하는게 좋을거 같아.
```

### 2026-12-26 17:39 프롬프트

```text
https://github.com/devjunsang/cafe-auto-delivery-ari/tree/main/coffee_maker_doosan/cafe_interfaces에 다가 올리래 2가지 푸시해줘.
```

### 2026-12-26 17:40 작업

```markdown
**푸시했습니다.** `cafe-auto-delivery-ari`의 main에 올라갔습니다(`c4e6a7d`). `coffee_maker_doosan/cafe_interfaces/README.md`에 **Fast DDS**와 **`ROS_DOMAIN_ID=67`** 두 가지를 적었고, 혼자 시험할 때는 67을 쓰지 말라는 주의도 함께 넣었습니다.

**담당자에게 하나만 전해 주세요.** 이 폴더는 `cafeOS-robotics/cafe_interfaces`의 사본입니다. 원본에도 같은 내용을 넣지 않으면, 다음에 원본을 다시 복사할 때 이번 수정이 사라집니다.

## 큐브 6개: 말씀하신 방법이 맞습니다
아직 계산 중이고, 지금까지 나온 결과입니다.

**1. 공간은 좁지 않습니다.** 좁았던 것은 제가 가르쳐 달라고 한 자리의 범위였습니다.

| | 넓이 |
|---|---|
| 지금 가르친 범위 | 약 61 cm² |
| 팔이 실제로 집을 수 있는 범위 | **약 233 cm² (4배 가까이)**, 대략 가로 19 × 세로 18 cm |

**2. 집게 90도 돌리기도 됩니다.** 마지막 관절이 충분히 돌아가고, 효과도 큽니다. 큐브 6개를 가운데끼리 4 cm 넘게 아무렇게나 흩어 놓은 84가지 배치로 비교했습니다.

| | 6개 모두 집을 수 있는 배치 |
|---|---|
| 지금처럼 한 방향으로만 | 84개 중 2개 |
| **90도 돌리기 포함** | **84개 중 33개** |

간격을 5 cm, 6 cm로 넓힌 경우를 계산하고 있는데, 더 좋아질 것으로 예상합니다.

## 바꾸는 방향
- 쌓지 않고 **한 층에 흩어 놓은 6개를 하나씩** 집습니다.
- 옆 큐브에 걸리면 90도 돌려서 집습니다.
- 범위를 넓히려면 리더로 **바깥쪽 몇 곳을 더 가르쳐야** 합니다. 넓은 범위는 아직 계산값이라 실제 팔로 확인이 필요합니다.

아까 말씀드린 더미 2개 시험은 하지 않겠습니다. 계산이 끝나면 **몇 cm씩 띄우면 되는지**와 **더 가르칠 자리**를 그림으로 드리겠습니다. 지금은 하실 일이 없고, 팔로워가 1시간 반 넘게 켜져 있으니 **손으로 받치고** `./omx stop`으로 꺼 주세요.
```

변경 파일 (`git status --short`)

```text
 M README.md
 M docs/HANDOFF.md
 M docs/ROADMAP.md
 M docs/cube-layout.md
 M docs/interfaces.md
 M docs/plan/2026-12-21-rua-pick-place.md
 M docs/worklog/2026-12-26.md
 M omx/README.md
 M omx/omx
 M omx/scripts/cube_map.py
 M omx/scripts/test/test_cube_map.py
?? docs/img/three_piles_layout.jpg
?? docs/img/two_piles_layout.jpg
?? omx/cafeos/
?? omx/configs/cafeos.yaml
```

### 2026-12-26 17:45 에이전트 보고

```markdown
두 가지 모두 고쳤고 시험이 통과한다. 도중에 찾은 노드 종료 버그 하나도 고쳤다(요청 밖). 팔은 움직이지 않았고, 67번에 노드를 띄우지 않았고, 커밋도 하지 않았다.

**1. 도메인 번호 (`run.sh`)**

| | 도메인 | 범위 |
|---|---|---|
| `CAFE_NET=1` | 67 | 네트워크 전체 |
| 없음 | 57 | 이 PC 안 |
| `test` | 57로 켜고, ROS 시험은 59와 71번부터 | 이 PC 안. `CAFE_NET`과 `CAFE_DOMAIN_ID`는 무시 |

- 셸의 `ROS_DOMAIN_ID`는 쓰지 않는다. 다른 번호는 `CAFE_DOMAIN_ID`(0~101)로만 준다. `CAFE_NET` 없이 67을 주면 거절한다.
- 코드에서 두 번호는 `run.sh` 맨 위에만 있다. 시험에는 규약 확인용으로 67을 따로 적었다.
- `start`, `env`, `test`는 실제로 쓰는 번호를 보여 준다. `env`는 명령 출력에 섞이지 않게 stderr로 낸다.
- **기존 문제:** ROS 시험이 61번부터 하나씩 올려 써서 67도 거쳐 갔다(이 PC 안에서만). 71번부터 쓰게 바꿨다.
- 셸 값이 98, 67, 빈 값일 때를 시험으로 남겼다. 가짜 `python3`로 값만 확인한다.
- 도움말과 `omx/cafeos/README.md`도 맞췄다.

**2. 폴더 전체를 건너뛰던 문제**
- **원인:** ROS의 pytest 플러그인(`launch_testing`)이 폴더를 훑을 때 시험 파일을 미리 import한다. 그래서 한 파일의 건너뛰기가 폴더 전체로 번졌다.
- **수정:** `test/conftest.py`를 새로 넣어 이 폴더는 일반 pytest 방식으로 모은다. 검사는 줄이지 않았다.

**3. 요청 밖 수정: 노드 종료 버그 (`cafeos_node.py`)**
- 첫 `./omx cafeos test`가 1 failed, 74 passed였다. Ctrl+C로 끌 때 노드가 종료 코드 -6(`terminate called without an active exception`)으로 죽었다.
- 가짜 팔로 켜고 끄기를 반복하니 80번 중 17번 났다. 이번 도메인 수정이 아니라 원래 종료 코드의 문제다.
- ROS 스레드가 끝나기를 기다리게(최대 5초) 고친 뒤에는 50번 중 0번이다.

**최종 결과**
- `CAFE_WS=... ./omx cafeos test`: 75 passed. 3번 연속 같고, `CAFE_NET=1`을 붙여도 같다.
- ROS가 source된 셸에서 공용 패키지 없이: 56 passed, 1 skipped. ROS 변수를 뺀 셸도 같다.
- 기존 시험 폴더와 `cafeos/test`를 한 번에: 557 passed, 4 skipped. 3번 수정 전에 돌린 값이고, 다른 developer가 고치던 파일이 들어 있다.

**알아둘 것:** `CAFE_NET=1`은 `start`와 `env` 양쪽에 똑같이 붙여야 서로 보인다.

**파일:** `/home/st/cafe/omx/cafeos/`의 `run.sh`, `cafeos_node.py`, `README.md`, `test/conftest.py`(새 파일), `test/test_cafeos_units.py`, `test/test_cafeos_ros.py`
```

### 2026-12-26 17:46 작업

```markdown
**계산이 끝났습니다. 큐브 6개를 한 층에 흩어 놓고 하나씩 집을 수 있습니다.** 아직은 계산 결과이고, 실제 팔로는 확인하지 않았습니다.

그림은 `/home/st/Downloads/six_cubes_preview.jpg`입니다. **파란 선이 지금 가르친 범위, 초록이 팔이 집을 수 있는 범위**입니다.

## 얼마나 띄우면 되나
무작위 배치에서 6개를 모두 집을 수 있는 비율입니다.

| 큐브 가운데끼리 최소 간격 | 한 방향만 | 90도 돌리기 포함 |
|---|---|---|
| 4 cm | 2% | 39% |
| 5 cm | 4% | 69% |
| **6 cm** | 21% | **88%** |

- **6 cm 이상 띄우고 엇갈리게** 놓으면 됩니다. 2줄 × 3칸으로 반듯하게 놓으면 7 cm쯤 띄워도 잘 안 됩니다. 말씀하신 대로 흩어 놓는 쪽이 낫습니다.
- 그림의 1~6번 배치는 큐브마다 6 mm까지 어긋나게 해도 **28번 중 28번** 통과했습니다. 한 방향으로만 집으면 28번 중 9번이라, 90도 돌리기가 꼭 필요합니다.

## 진행 순서
1. **90도로 돌려 집는 프로그램:** 지금 만들고 있습니다.
2. **큐브 하나를 90도로 집어 보기:** 지금 가르친 범위 안에서 할 수 있을 것으로 봅니다.
3. **리더로 바깥 자리 몇 곳 더 가르치기:** 최대 6곳이고, 줄일 수 있는지 계산하고 있습니다.
4. **6개 모두 넣기**

지금은 5시 50분쯤이라 7시까지 2번은 해 볼 만하고, 3번과 4번은 다음으로 넘어갈 수도 있습니다.

CafeOS 연결 프로그램은 팀과 연결할 때(`CAFE_NET=1`) 67번을 쓰고, 혼자 시험할 때는 57번을 쓰도록 고쳤습니다. 끌 때 가끔 오류로 죽던 문제도 함께 고쳤습니다.

## 지금 하실 일
**팔로워가 아직 켜져 있습니다.** 손으로 받치고 `./omx stop`으로 꺼서 쉬게 해 주세요. 프로그램이 되면 90도 시험용 큐브를 놓을 자리와 함께 알려 드리겠습니다.
```

변경 파일 (`git status --short`)

```text
 M README.md
 M docs/HANDOFF.md
 M docs/ROADMAP.md
 M docs/cube-layout.md
 M docs/interfaces.md
 M docs/plan/2026-12-21-rua-pick-place.md
 M docs/worklog/2026-12-26.md
 M omx/README.md
 M omx/omx
 M omx/scripts/cube_map.py
 M omx/scripts/test/test_cube_map.py
?? docs/img/three_piles_layout.jpg
?? docs/img/two_piles_layout.jpg
?? omx/cafeos/
?? omx/configs/cafeos.yaml
```

### 2026-12-26 18:04 프롬프트

```text
껐어. 계산 끝나면 그림으로 알려줘. 그리고 https://github.com/devjunsang/cafe-auto-delivery-ari.git에 다가 작업한 걸 올려야 할 거 같아. 주요 내용은 https://github.com/devjunsang/cafe-auto-delivery-ari/tree/main/pickup_omx에 다가 올리고 https://github.com/devjunsang/cafe-auto-delivery-ari/tree/main/Docs/%EC%9D%B4%EB%8C%80%ED%98%95에다가 작업 기록을 html로 올리길 바라네 그리고 나는 OMX 만 담당하고 있어. 아리가 아니라
```

### 2026-12-26 18:05 프롬프트

```text
내 개인 깃허브에도 올릴 수 있어? 커밋 푸시 말이야.
```
