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
  - 테스트 222개 통과(2026-12-19): `cd omx && python3 -m pytest -q scripts/test omx_collision_guard/test ui/test learning/test`
- **첫 작업(2026-12-19 결정):** 한 팔로 스테인레스 큐브(카페 얼음 대용)를 컵에 넣기, π0.5 미세조정으로 시도. 계획: `docs/plan/2026-12-19-ice-to-cup-pi05.md`. P1(한 팔 학습 경로) 완료. 학습은 사용자의 Thor(`mrod@100.87.151.16`, SSH 키 설정 대기)에서 해 볼 예정.
- **하드웨어 (2026-12-19 확인):** 한 세트만 연결돼 있고, 모두 USB 허브 하나에 꽂혀 있다.
  - 리더 보드 `AF278552…`, 팔로워 보드 `FDC73ADC…`. 모터 ID로 구분했다(리더 1~6, 팔로워 11~16).
  - 카메라 `top` = SNAP U2. 위에서 작업대를 내려다본다.
  - 카메라 `wrist` = Innomaker U20CAM. 그리퍼에 달린 손목 카메라다.
  - 모두 by-id 경로로 `omx/configs/sets.yaml`에 적었다. 이 파일은 PC 전용이라 git에 넣지 않는다.
- **bring-up 확인(2026-12-19, `docs/plan/2026-12-19-bringup-verify.md`):**
  - 1단계 카메라 이름 top + wrist(코드) 완료. 3단계 카메라 MJPG 640×480 30 fps 통과, 값은 `sets.yaml`.
  - 2단계 보드 읽기 통과. **리더 공급 전압 미달: 정지 4.4~4.5 V, 구동 중 최저 3.3 V(XL330 사양 하한 3.7 V 아래).** 리더를 PC 포트나 전원 있는 허브로 옮기는 조치를 사용자에게 요청 중.
  - 4단계 첫 구동: 사용자가 `./omx start left`로 켜서 리더 추종 1회 성공(14:17~17:54), 모터 기록 끊김·오류 0건, 최고 49 °C. 남은 것: 2회 더, 관절별 방향, joints 대조. 리더 전원 해결 뒤.
- **작업 기록:** hook이 이 문서 6절과 `docs/worklog/`, 노션(`작업 기록 YYYY-MM-DD`, 토큰은 `~/.config/cafe-notion/`)에 남긴다.
- **아직 안 한 것:**
  - 새 보드의 그리퍼 맞춤값(`leader_gripper_map`) 재기
  - GitHub 원격 저장소 연결, 커밋 이메일 (지금까지 바뀐 파일은 커밋 전)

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

### 2026-12-19 18:09 작업

```markdown
bring-up 2·3단계 결과가 왔는데, 먼저 말씀드릴 것이 있습니다. **이 PC에서 planner 세션 두 개가 같은 일을 동시에 하고 있었습니다.**

## 두 세션이 겹침
- `claude --agent planner`가 두 개 떠 있습니다. 하나는 약 3시간 40분 전에, 하나는 약 20분 전에 켜졌습니다.
- 다른 세션도 bring-up 2·3단계를 맡겨서 이미 결과를 적어 두었습니다(17:55, 18:06). 제가 맡긴 developer도 같은 일을 했습니다.
- 두 쪽이 카메라를 번갈아 켜고 끈 흔적이 있습니다. 제 쪽 3단계는 그 사이 `./omx cameras`가 실패해 멈췄습니다. 실패 원인이 그 충돌인지, 아래 브라우저 때문인지는 가리지 못했습니다.
- 서로 다른 결과가 섞이지 않게, 3단계 판정은 다른 세션의 "통과" 기록을 따르기로 문서에 적었습니다. ROADMAP도 다른 세션이 고친 내용을 그대로 두었습니다.
- **세션 하나만 남겨 주세요.** 이 세션을 계속 쓰실 거면 다른 창을 닫으시면 됩니다. 저쪽을 쓰실 거면 이 세션을 닫으셔도 됩니다. 문서는 모두 같은 파일에 있습니다.

## bring-up 결과 (두 세션 결과를 합친 것)
| 단계 | 결과 |
|---|---|
| 2. 보드 읽기 | 3번 모두 읽힘. 1번 관절 ±10° 안, 하드웨어 오류 0 |
| 2. 전압 | **리더에 문제 있음.** 아래 참고 |
| 3. 카메라 | 두 대가 함께 30 fps (60초씩 3번). 손목 영상에 그리퍼 손가락이 보이는지는 직접 확인해 주셔야 함 |

**리더 전압이 모자랍니다.** 이것이 가장 중요한 결과입니다.
- 리더 모터(XL330)는 3.7~6.0 V에서 쓰도록 되어 있습니다(ROBOTIS e-Manual).
- 멈춰 있을 때는 4.4 V였습니다.
- 오전에 3시간 36분 동안 팔을 켜 두었을 때 기록에서는 최저 3.3 V까지 떨어졌습니다. 3.7 V 아래로 내려간 기록이 0.68%입니다. 오류는 0건이었습니다.
- 리더는 USB로 전원을 받습니다. 그래서 허브에 카메라 두 대와 함께 꽂혀 있는 것이 원인일 수 있습니다. 확인된 원인은 아닙니다.
- 앞으로 시범 50개를 녹화하는 동안 리더 값이 튀면 데이터가 나빠집니다. 그래서 녹화 전에 이것부터 해결해야 합니다.

**팔로워 손목 쪽 모터(ID 14~16)도 확인이 필요합니다.** 6.0~6.1 V로 읽혀서 사양 상한 6.0 V에 걸칩니다. 0.1 V 단위로만 읽혀서 실제로 넘었는지는 알 수 없습니다. 멀티미터로 재거나 ROBOTIS 보드 자료로 확인해야 합니다.

## 해 주실 것
1. **planner 세션을 하나로 정리**해 주세요.
2. **Brave 브라우저에서 카메라를 쓰는 탭을 닫아** 주세요. 지금 Brave가 위 카메라(`/dev/video4`)를 잡고 있어서 `./omx`가 카메라를 켜지 못합니다.
3. **리더 전원:** 전원 어댑터가 따로 있는 USB 허브가 있나요? 없다면 리더 USB만 PC 본체 포트에 바로 꽂아 볼 수 있을까요? 어느 쪽이든 케이블은 직접 옮겨 주셔야 합니다. 그 뒤 리더를 켜고 손으로 움직이면서 전압을 다시 재는 단계를 기획하겠습니다. 리더가 팔로워를 움직이므로 그때 다시 허락을 여쭙겠습니다.
4. 앞서 부탁드린 Thor SSH 키, 큐브 크기·무게, 컵 재질도 기다리고 있습니다.

P1b(한 팔 모델 내보내기·평가·관문, 코드만)는 계속 진행 중입니다. 그 developer에게는 카메라와 보드를 건드리지 말라고 해 두었습니다.
```

변경 파일 (`git status --short`)

```text
 M ../.gitignore
 M ../docs/HANDOFF.md
 M ../docs/ROADMAP.md
 M ../docs/interfaces.md
 M README.md
 M configs/sets.example.yaml
 M learning/README.md
 M learning/make_synthetic_dataset.py
 M learning/omx_lerobot.py
 M learning/test/test_learning.py
 M learning/train.py
 M scripts/config_tool.py
 M scripts/identify_boards.py
 M scripts/test/test_config_files.py
?? ../.claude/hooks/
?? ../.claude/settings.json
?? ../docs/plan/
?? ../docs/worklog/
```

### 2026-12-19 18:11 프롬프트

```text
다른 planner 세션에서 이어 작업해도 되는 거야?
```

### 2026-12-19 18:12 작업

```markdown
네, 다른 planner 세션에서 이어서 작업해도 됩니다. 그런데 확인해 보니 **이미 다른 planner 세션이 동시에 돌고 있습니다.**

## 다른 세션이 이미 하고 있는 것
- 첫 작업을 정했습니다. **한 팔로 스테인레스 큐브(얼음 대용)를 컵에 넣기, π0.5 시도**입니다. 계획은 `docs/plan/2026-12-19-ice-to-cup-pi05.md`에 있습니다.
- P1(한 팔 학습 경로)을 마쳤습니다. 시험은 222개 통과로 적혀 있습니다.
- 그쪽 developer가 `omx/learning/`, `policy_gate.py`, `ui/server.py`를 고쳤습니다.
- 그 세션은 HANDOFF.md 3절과 ROADMAP도 직접 고쳤습니다.
- 학습은 Thor에서 할 예정이고, SSH 키 설정을 기다리는 중입니다.

제가 여러 번 여쭸던 "pick and place로 옮길 물건"은 그 세션에서 이미 정해진 것이었습니다.

## 다른 세션으로 넘어가도 되는 이유
새 세션은 이 대화를 기억하지 못하지만, 필요한 것은 모두 파일에 있습니다.
- `docs/HANDOFF.md`: 먼저 읽는 요약. 방금 3절의 오래된 내용("실제 팔 아직 안 켜 봄")을 지우고, bring-up 결과와 리더 전압 문제를 적었습니다.
- `docs/ROADMAP.md`, `docs/plan/*.md`: 단계별 목표, 완료 기준, 결과
- `docs/worklog/`, 노션: 프롬프트와 작업 원문 기록(hook이 자동으로 남김)

## 두 세션을 동시에 쓸 때의 위험
1. **팔 제어가 겹칠 수 있습니다.** 한 세션이 팔을 켠 채로 다른 세션이 `./omx stop`을 부르면 팔이 떨어집니다. 팔을 움직이는 단계는 한 세션에서만 하세요.
2. **같은 파일을 동시에 고칠 수 있습니다.** ROADMAP, HANDOFF 3절, `sets.yaml`, `omx/` 코드가 그렇습니다. 지금까지는 겹친 곳이 없었지만, 양쪽 developer가 같은 파일을 고치면 서로 덮어씁니다.
3. **기록이 섞입니다.** 두 세션의 기록이 worklog와 노션에 시간순으로 섞여 들어갑니다. 잃는 것은 없지만 읽기가 불편합니다.

## 권하는 방법
- **앞으로는 한 세션만 쓰기를 권합니다.** 다른 세션이 더 앞선 작업(얼음 넣기)을 하고 있으니, 그쪽으로 모으고 이 세션은 닫으시면 됩니다.
- 넘어가시면 그 세션에 이렇게 말해 주세요. "HANDOFF.md 3절과 `docs/plan/2026-12-19-bringup-verify.md` 결과 읽어. 리더 전원 문제부터." 그쪽 계획에도 "P2~는 bring-up 뒤"라고 되어 있어서 바로 이어집니다.
- 지금까지 바뀐 파일(이 세션과 다른 세션 것 모두)은 아직 커밋하지 않았습니다. 세션을 정리하기 전에 한 번 커밋해 두는 것을 권합니다. 커밋하라고 하시면 하겠습니다. 이메일은 아직 정하지 않으셨으니 그때 알려 주세요.
```

변경 파일 (`git status --short`)

```text
 M .gitignore
 M docs/HANDOFF.md
 M docs/ROADMAP.md
 M docs/interfaces.md
 M omx/README.md
 M omx/configs/sets.example.yaml
 M omx/learning/README.md
 M omx/learning/export_cyclo.py
 M omx/learning/make_synthetic_dataset.py
 M omx/learning/offline_eval.py
 M omx/learning/omx_lerobot.py
 M omx/learning/test/test_learning.py
 M omx/learning/train.py
 M omx/scripts/config_tool.py
 M omx/scripts/identify_boards.py
 M omx/scripts/model_archive.py
 M omx/scripts/policy_gate.py
 M omx/scripts/test/test_config_files.py
 M omx/ui/server.py
?? .claude/hooks/
?? .claude/settings.json
?? docs/plan/
?? docs/worklog/
```

### 2026-12-19 18:13 프롬프트

```text
그래 커밋해 적절하게 코멘트 해서
```
