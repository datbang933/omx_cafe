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
  - 테스트 250개 통과(2026-12-19): `cd omx && python3 -m pytest -q scripts/test omx_collision_guard/test ui/test learning/test`
- **첫 작업(2026-12-19 결정):** 한 팔로 스테인레스 큐브(카페 얼음 대용, 약 100 g 추정, 크기·무게 측정 대기)를 플라스틱 컵에 넣기, π0.5 미세조정으로 시도. 계획: `docs/plan/2026-12-19-ice-to-cup-pi05.md`.
  - P1(한 팔 학습 경로)·P1b(한 팔 내보내기·평가·관문 로직) 완료, 시험 237개.
  - P1c 완료(시험 250개): 정책 `/left/policy/joint_trajectory` → 관문 → `/left/leader/joint_trajectory`. 관문은 `./omx start left --no-leader`일 때만 켜진다. 리더가 있을 때는 중계가 리더 명령을 정책 토픽으로 복사한다(녹화용). 실제 팔로는 아직 안 돌려 봄.
  - Thor(`mrod@100.87.151.16`): 이 PC 키로 접속 됨. 메모리 122 GB 중 58 GB를 다른 서비스(vLLM, RAG, STT/TTS, XR 등 9개 컨테이너)가 씀. 사용자 결정: Thor를 쓰는 동안 9개를 꺼도 되고, 끝나면 9개를 다시 켠다(끄기 전에 다시 켜는 방법을 기록).
- **다음 세션 (2026-12-21 월요일) 할 일.** 사용자가 "월요일에 뭐 하면 돼?"라고 물으면 이 목록으로 답하고, 1번부터 허락을 묻는다.
  1. **bring-up 4단계 남은 2회 [팔 움직임, 약 30분].** 사용자가 팔 옆에 있고 팔로워 12 V 플러그를 손 닿는 곳에 둔다.
     - 순서: `./omx start left` → 팔로워가 시작 자세로 약 10초 움직임 → 사용자가 리더를 팔로워 모양에 맞추면 추종 시작 → 관절 1~5·그리퍼를 하나씩 움직여 방향 확인 → 리더로 그리퍼를 테이블에 내려놓고 `./omx stop`. 2회, 그중 1회는 5분 이상 조작하며 모터 상태 기록.
     - P1c로 바뀐 launch(녹화용 중계 `policy_record_relay.py`)가 함께 켜지는지, 리더 추종이 그대로 되는지도 본다.
     - 이 움직임을 그대로 설명하고 허락을 받은 뒤 developer에게 맡긴다. 기준: `docs/plan/2026-12-19-bringup-verify.md` 4단계.
  2. **T1: Thor에서 π0.5 학습 시험 [팔 없음].** 사용자 허락 받음: Thor의 컨테이너 9개를 쓰는 동안 끄고 끝나면 다시 켠다. 끄기 전에 다시 켜는 방법부터 기록. 기준: `docs/plan/2026-12-19-ice-to-cup-pi05.md` T1.
  3. **사용자에게 받을 것:** 스테인레스 큐브 한 변 길이·무게.
  4. 1번이 끝나면 P2(시범 녹화 50개) 준비: 큐브 놓을 범위, 컵 자리, 조명 고정, 그리퍼 맞춤값(`leader_gripper_map`) 재기.
- **하드웨어 (2026-12-19 확인):** 한 세트만 연결돼 있고, 모두 USB 허브 하나에 꽂혀 있다.
  - 리더 보드 `AF278552…`, 팔로워 보드 `FDC73ADC…`. 모터 ID로 구분했다(리더 1~6, 팔로워 11~16).
  - 카메라 `top` = SNAP U2. 위에서 작업대를 내려다본다.
  - 카메라 `wrist` = Innomaker U20CAM. 그리퍼에 달린 손목 카메라다.
  - 모두 by-id 경로로 `omx/configs/sets.yaml`에 적었다. 이 파일은 PC 전용이라 git에 넣지 않는다.
- **bring-up 확인(2026-12-19, `docs/plan/2026-12-19-bringup-verify.md`):**
  - 1단계 카메라 이름 top + wrist(코드) 완료. 3단계 카메라 MJPG 640×480 30 fps 통과, 값은 `sets.yaml`.
  - 2단계 보드 읽기 통과. 리더 공급 전압이 낮다(구동 중 중앙값 4.3 V, 최저 3.3 V, XL330 하한 3.7 V). 이전 프로젝트는 같은 허브 연결로 더 낮았는데(최저 3.0 V) 수건 ACT에 성공했고, 오늘 리더 통신·하드웨어 오류 0건이라 허용. 리더 오류가 나면 전원 분리를 시험한다.
  - 4단계 첫 구동: 사용자가 `./omx start left`로 켜서 리더 추종 1회 성공(14:17~17:54), 모터 기록 끊김·오류 0건, 최고 49 °C. 남은 것: 2회 더, 관절별 방향, joints 대조. 사용자 허락 대기.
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

### 2026-12-19 18:35 작업

```markdown
15분이면 팔은 오늘 움직이지 않는 게 낫습니다. bring-up 4단계는 2번 반복하고 그중 한 번을 5분 넘게 조작해야 해서, 준비와 정리까지 30분 정도 걸립니다. 중간에 끊기면 팔로워를 안전하게 내려놓기도 어렵습니다. 그래서 4단계는 다음에 하겠습니다.

## 오늘 남은 15분
- **P1c(관문 연결, 코드만):** developer가 아직 작업 중입니다. 팔은 켜지 않는 작업이라 그대로 두셔도 됩니다. 15분 안에 끝나면 결과를 확인해서 알려 드리겠습니다.
- **해 주시면 좋은 것 (선택):**
  1. 스테인레스 큐브 한 변 길이 재기 (자로 1분이면 됩니다)
  2. Thor의 다른 서비스(vLLM, 음성, XR 등)를 학습하는 동안 잠시 꺼도 되는지 알려 주기
- **커밋:** 오늘 바뀐 문서와 코드를 커밋할지 말씀해 주세요. 요청이 없으면 하지 않습니다.

## 다음 세션을 위해 적어 둔 것
HANDOFF 3절에 오늘 상태와 다음에 할 순서를 적었습니다.
1. P1c 결과 확인 (기획 문서 「결과 > P1c」)
2. 사용자 허락을 받고 bring-up 4단계 남은 2회 진행 (팔이 움직이므로 30분 정도 잡기)
3. Thor 사용 범위 답에 따라 T1(Thor에서 π0.5 학습 시험)
```

변경 파일 (`git status --short`)

```text
 M docs/HANDOFF.md
 M docs/ROADMAP.md
 M docs/interfaces.md
 M docs/plan/2026-12-19-bringup-verify.md
 M docs/plan/2026-12-19-ice-to-cup-pi05.md
 M docs/worklog/2026-12-19.md
 M omx/launch/omx_dual_ai.launch.py
 M omx/learning/README.md
 M omx/omx
 M omx/scripts/config_tool.py
 M omx/scripts/policy_gate.py
 M omx/scripts/test/test_model_archive.py
 M omx/ui/test/test_server.py
?? omx/scripts/policy_record_relay.py
?? omx/scripts/test/test_one_arm_gate_path.py
```

### 2026-12-19 18:37 프롬프트

```text
커밋해 줘. 그리고 thor 대답할께 컨테이너 9개는 여기서 thor 사용하는 동안 안 돌아가도 되는 거야. 껏다가 끝나고 다시 9개 키면 될 거 같아. 질문 2는 월요일에 할께. 아 그리고 @docs/HANDOFF.md 랑 노션이 작업일지 남기는 거지?
```

### 2026-12-19 18:38 작업

```markdown
커밋 2개를 만들었습니다. push는 하지 않았으니 직접 해 주세요.

## 커밋
| 커밋 | 내용 |
|---|---|
| `cbc8bc1` | P1b(한 팔 모델 내보내기·평가·관문)에서 남아 있던 시험 2개와 학습 README |
| `9180b06` | 문서: 기획·ROADMAP·interfaces·HANDOFF·작업 기록 |

**P1c 파일은 커밋하지 않았습니다.** developer가 아직 고치는 중이라 반쯤 된 코드가 들어갈 수 있어서입니다. 해당 파일은 `omx/omx`, `policy_gate.py`, `config_tool.py`, launch 파일, 새 파일 2개입니다. 끝나고 시험까지 확인한 뒤 다음에 따로 커밋하겠습니다.

## Thor: 결정을 기록했습니다
- 이 프로젝트가 Thor를 쓰는 동안 컨테이너 9개를 끄고, 끝나면 9개를 다시 켭니다.
- 끄기 전에 컨테이너마다 다시 켜는 방법(실행 방식, 설정)을 먼저 읽어서 기획 문서에 적습니다.
- 다시 켠 뒤 9개가 모두 정상으로 올라왔는지 확인합니다. 하나라도 안 켜지면 바로 알려 드립니다.
- 오늘은 시간이 없어 Thor는 건드리지 않았습니다.

## 질문 2
월요일로 HANDOFF에 적었습니다. 그때 다시 허락을 여쭙고 진행하겠습니다.

## 작업일지
네, 두 곳에 남습니다.
- **`docs/HANDOFF.md` 6절:** hook이 프롬프트와 제 답변을 자동으로 붙입니다. 300줄이 넘으면 오래된 것부터 `docs/worklog/날짜.md`로 옮깁니다.
- **노션:** 같은 내용이 `작업 기록 2026-12-19` 페이지에 들어갑니다.

HANDOFF 1~5절은 hook이 건드리지 않고, 사람(또는 planner)이 직접 씁니다. 지금 상태와 다음 할 일은 3절에 있습니다.

월요일에는 P1c 결과 확인, bring-up 4단계(허락 뒤), T1(Thor) 순서로 이어 가면 됩니다. 큐브 크기와 무게는 재시는 대로 알려 주세요.
```

변경 파일 (`git status --short`)

```text
 M omx/README.md
 M omx/launch/omx_dual_ai.launch.py
 M omx/learning/README.md
 M omx/omx
 M omx/scripts/config_tool.py
 M omx/scripts/policy_gate.py
?? omx/scripts/policy_record_relay.py
?? omx/scripts/test/test_one_arm_gate_path.py
```

### 2026-12-19 18:39 에이전트 보고

```markdown
P1c 구현을 마쳤습니다. 완료 기준 4개를 모두 통과했고, 커밋은 하지 않았습니다. 팔·모터·보드는 건드리지 않았습니다. 시작 전에 `./omx status`로 팔 제어 프로그램 0개를 확인했고, `/left/leader/joint_trajectory`의 구독자도 0개였습니다.

먼저 정해 주실 것이 있습니다. 녹화 중에는 `/<세트>/policy/joint_trajectory`에 정책이 아니라 리더 명령이 흐릅니다(아래 2번 참고). 이걸 `docs/interfaces.md`에 적어 전체 통제 담당에게 알릴지 planner가 정해야 합니다. 저는 그 문서를 고치지 않았습니다.

## 완료 기준 결과
1. **팔 없이 100개 보내기** (2026-12-19 18:37, Cyclo 컨테이너)
   - 관문만 띄웠습니다. 설정은 시험용 `sets.yaml`(left, 카메라 top·wrist)과 `dual_arm.example.yaml` 복사본에 `out_of_range: clamp`를 켠 것입니다.
   - 관문이 목표를 내보내려면 입력이 살아 있어야 해서 가짜 입력을 같이 보냈습니다. 관절 상태 100 Hz, 영상 30 Hz, 모터 상태 20 Hz입니다.
   - 정책 메시지 100개를 25 Hz로 보냈습니다. 결과는 세 가지입니다.
     - **범위 안 70개 → 70개 나감.** 70개 모두 보낸 값과 비트까지 같습니다.
     - **범위 밖 15개 → 15개 나감.** joint1 1.70~1.76이 상한 1.5708로 잘렸고, 나머지 관절은 보낸 값 그대로입니다.
     - **차원이 틀린 15개 → 0개 나감.** 5관절, 7관절, 이름 6·값 5, 이름 6·값 7, 12관절을 섞었습니다.
   - 관문 기록: accepted 85, rejected 16. 거부 16은 시도를 여는 첫 메시지 1개와 차원 틀림 15개입니다.
   - 시도를 여는 첫 메시지는 관문 설계상 늘 거부됩니다(입력을 다시 읽음). 그래서 100개와 따로 보냈고, 그때 나간 것은 0개입니다.
   - 띄운 관문은 PID로 직접 껐고, 컨테이너의 `/tmp/p1c`도 지웠습니다. 기록은 `/tmp/claude-1000/s/559225931169/scratchpad/p1c/gate.log`, `/tmp/claude-1000/s/559225931169/scratchpad/p1c/trials.jsonl`에 있고, 시험 스크립트는 `/tmp/claude-1000/s/559225931169/scratchpad/p1c/fake_policy.py`입니다.
   - 새 녹화 중계도 관문을 끈 상태에서 같은 방법으로 확인했습니다. 리더 토픽 20개 → 정책 토픽 20개, 값과 관절 이름이 같았습니다.
2. **단위 시험:** `/home/st/cafe/omx/scripts/test/test_one_arm_gate_path.py` 13개 통과. 한 팔 `cyclo_config`의 행동 토픽이 `/left/policy/joint_trajectory`이고, 다른 세트 이름도 `/<세트>/policy/...`가 됩니다.
3. **omx 전체 시험:** 250 passed, 2 skipped (이전 237).
4. **양팔 회귀:** 같은 left·right 설정으로 바꾸기 전후를 비교했습니다.
   - `cyclo-dual-config` 출력, `load_config` 결과가 같고 `dual-check`도 통과합니다.
   - 양팔 관문의 토픽이 이전 상수와 같음을 단위 시험으로 확인했습니다.
   - 달라진 것 하나: 양팔 PC에서 함께 등록되는 한 팔 로봇 종류 `omx_left`·`omx_right`의 행동 토픽도 새 이름이 됩니다. 의도한 변경입니다.

## 리더 추종과 정책 추론 나누기
`--no-leader`를 썼는지로 나눴습니다.

- **리더를 켤 때:** 관문을 켜지 않으니 리더 토픽은 막히지 않습니다. 대신 launch가 세트마다 `policy_record_relay.py`를 켜서 리더 명령을 정책 토픽으로 복사합니다.
  - 이 복사가 필요한 이유: Cyclo는 행동 토픽 하나를 녹화와 추론에 같이 씁니다(`schema.py get_action_groups`). 토픽만 바꾸면 P2 녹화에 행동이 비게 됩니다.
  - 양팔(omx_dual)이 이미 쓰는 방식과 같은 구조입니다.
- **`--no-leader`일 때:** 세트가 하나면 한 팔 관문(`policy_gate.py --set <세트>`), left·right 두 세트면 기존 양팔 관문을 켭니다. 그 밖의 여러 세트는 관문을 켜지 않고 경고만 냅니다.
- 리더를 켠 채 추론하면 정책 목표는 아무 데도 가지 않습니다. 전에는 리더 토픽으로 바로 가서 리더와 다퉜습니다.

## 바꾼 파일
- `/home/st/cafe/omx/scripts/policy_gate.py`: 토픽 함수(`policy_topic`, `command_topic`, `gate_topics`), `gate_arms`, 한 세트를 받는 `GateNode`, `--set`·`--sets-file` 인자
- `/home/st/cafe/omx/scripts/config_tool.py`: 한 팔 행동 토픽, `dual-check --set`
- `/home/st/cafe/omx/scripts/policy_record_relay.py` (새 파일)
- `/home/st/cafe/omx/launch/omx_dual_ai.launch.py`: 리더가 있을 때 세트마다 중계를 켬
- `/home/st/cafe/omx/omx`: 한 세트 관문 켜기, `ROBOT_PROCS`와 status에 중계 추가
- `/home/st/cafe/omx/scripts/test/test_one_arm_gate_path.py` (새 파일)
- `/home/st/cafe/omx/README.md`, `/home/st/cafe/omx/learning/README.md`
- `/home/st/cafe/docs/plan/2026-12-19-ice-to-cup-pi05.md`: 「결과」에 P1c를 적음

ROADMAP과 HANDOFF의 「지금 상태」는 planner 몫으로 남겼습니다.

## 한 팔에만 맞는 결정
- 한 팔 관문도 설정 파일 `configs/dual_arm.yaml`을 이름 그대로 씁니다.
- 관문이 끊김을 지켜보는 카메라는 `sets.yaml`의 `cameras` 전체입니다.

## 남은 위험
- **실제 팔로는 돌려 보지 않았습니다.** 실제 launch 안의 중계와 `./omx start left --no-leader`의 관문 켜기가 그렇습니다(팔 구동 금지라서). launch 함수는 robot 컨테이너에서 불러 만들어지는 명령만 확인했습니다.
- **이 PC에 `configs/dual_arm.yaml`이 없습니다.** 추론 전에 예시를 복사하고 한계값을 확인해야 `--no-leader`가 시작됩니다. 리더 시범으로 학습하면 `out_of_range: clamp`가 필요할 수 있습니다(이전 프로젝트 경험).
- **세트 이름이 `left`·`right`가 아니면 관문이 계속 닫혀 있습니다.** 관문은 모터 상태 기록이 있어야 목표를 보내는데, `./omx`는 그 두 이름일 때만 기록을 켭니다. 안전한 쪽으로 막히는 것입니다.
- **시도마다 첫 정책 메시지 1개가 버려집니다.**
- **중계와 관문이 동시에 돌면 고리가 생깁니다.** 정책 토픽과 리더 토픽이 서로 이어지기 때문입니다. 지금은 `--no-leader`로만 갈라 놓았고, 서로를 검사하지는 않습니다.
```

### 2026-12-19 18:40 프롬프트

```text
P1b(한 팔 모델 내보내기·평가·관문) 이건 뭐지 일반인 수준으로 쉽게 설명해줘.
```

### 2026-12-19 18:40 작업

```markdown
P1b가 무엇인지 먼저 쉽게 설명하고, 그 사이 끝난 P1c 결과를 이어서 말씀드리겠습니다.

## P1b 쉬운 설명
로봇에게 "큐브를 컵에 넣기"를 가르치는 과정을 요리 학원에 비유하겠습니다.

1. **시범 녹화 (P2):** 사람이 리더 팔을 잡고 직접 50번 해 보입니다. 학원에서 선생님이 시범을 보이는 것과 같습니다.
2. **학습 (P4):** 컴퓨터가 그 영상과 팔 움직임을 보고 따라 하는 법을 익힙니다. 이렇게 익힌 결과물이 "모델"입니다.
3. **P1b가 준비한 세 가지:**
   - **내보내기:** 다 배운 모델을 실제 로봇 실행 프로그램(Cyclo)이 읽을 수 있는 형태로 포장합니다. 배운 사람이 수료증을 받아 실제 주방에 배치되는 것과 같습니다.
   - **평가:** 실제 팔을 움직이기 전에, 따로 남겨 둔 시범 영상을 모델에게 보여 주고 "너라면 어떻게 움직일래?"라고 묻습니다. 그 답을 사람의 실제 움직임과 비교해 몇 도나 틀리는지 점수를 냅니다. 실전 전에 보는 필기시험입니다.
   - **관문:** 모델이 팔에 명령을 보내기 직전에 서는 안전 검문소입니다. 팔이 갈 수 없는 각도면 갈 수 있는 끝까지만 보내고, 숫자 개수가 이상한 명령은 아예 막습니다.

원래 코드는 두 팔(관절 12개)용이었습니다. P1b는 이 세 가지를 한 팔(관절 6개)에서도 되게 고친 것입니다. 아직 진짜 시범이 없어서, 가짜 연습 데이터로 세 가지가 모두 도는지만 확인했습니다.

## P1c: 끝났고 커밋했습니다 (`36c55f9`)
P1b에서 검문소(관문)를 만들어 두었지만, 실제 길목에는 아직 세우지 않은 상태였습니다. P1c에서 그 길목에 세웠습니다.
- 이제 모델의 명령은 `/left/policy/joint_trajectory`로 나가서 관문을 거친 뒤에만 팔로워에게 갑니다.
- 팔 없이 가짜 명령 100개로 시험했습니다.
  - 정상 명령 70개는 70개 모두 그대로 통과했습니다.
  - 범위를 넘는 명령 15개는 15개 모두 한계까지 잘려서 통과했습니다.
  - 형식이 틀린 명령 15개는 하나도 통과하지 못했습니다.
- 제가 시험을 다시 돌려 250개 통과(2개 건너뜀)를 확인했습니다. P1b 뒤에는 237개였습니다.
- 커밋만 했고 push는 하지 않았습니다. 직접 push해 주세요.

## 월요일에 알아 두실 것
1. **4단계는 바뀐 프로그램으로 돕니다.** 녹화할 때 리더 명령을 같은 토픽에 복사해 주는 "중계"가 추가됐습니다. 그래서 `./omx start left`를 하면 이 중계도 함께 켜집니다. 4단계에서 리더 추종이 예전처럼 되는지 함께 확인하겠습니다.
2. **관문은 리더 없이 켤 때만 작동합니다.** 리더를 쓰는 동안에는 관문이 꺼져 있고, 모델로 팔을 움직이는 `./omx start left --no-leader`일 때만 켜집니다. 실제 팔로는 아직 한 번도 돌려 보지 않았습니다.
3. **전체 통제 담당에게 알릴 것:** 녹화하는 동안에는 `/left/policy/joint_trajectory`에 모델 명령이 아니라 리더 명령이 흐릅니다. 이 내용을 `docs/interfaces.md`에 주의로 적었습니다.

ROADMAP과 HANDOFF 3절에 오늘 상태를 반영했습니다. 월요일에는 bring-up 4단계(허락 뒤)부터 시작하고, 이어서 Thor 학습 시험(T1)을 진행하겠습니다.
```

변경 파일 (`git status --short`)

```text
(변경 없음)
```

### 2026-12-19 18:43 프롬프트

```text
push 어떻게 하면 되지? 그리고 월요일에 와서 뭐하면 되? 하고 물어보는 되게 해줘.
```
