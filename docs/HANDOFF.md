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
- **첫 작업(2026-12-19 결정):** 한 팔로 스테인레스 큐브(카페 얼음 대용, 약 100 g 추정, 크기·무게 측정 대기)를 플라스틱 컵에 넣기, π0.5 미세조정으로 시도. 계획: `docs/plan/2026-12-19-ice-to-cup-pi05.md`.
  - P1(한 팔 학습 경로)·P1b(한 팔 내보내기·평가·관문 로직) 완료, 시험 237개.
  - P1c(관문을 실행 경로에: `/left/policy/joint_trajectory` → 관문 → `/left/leader/joint_trajectory`, 토픽 사용자 확정) 2026-12-19 저녁 developer에게 맡김. 끝났는지는 plan 문서 「결과 > P1c」로 확인.
  - Thor(`mrod@100.87.151.16`): 이 PC 키로 접속 됨. 메모리 122 GB 중 58 GB를 다른 서비스(vLLM, RAG, STT/TTS, XR 등 9개 컨테이너)가 씀. 사용자 결정: Thor를 쓰는 동안 9개를 꺼도 되고, 끝나면 9개를 다시 켠다(끄기 전에 다시 켜는 방법을 기록).
- **다음 세션 시작 순서:** (1) P1c 결과 확인 (2) bring-up 4단계 남은 2회는 사용자가 월요일에 하기로 함, 그때 허락을 받고 진행(팔 움직임, 30분 정도) (3) T1(Thor). 큐브 크기·무게는 사용자 측정 대기.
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

### 2026-12-19 18:30 프롬프트

```text
토픽 이름 /left/policy/joint_trajectory로 해



<pasted_content id="a28f">
st@ka:~/cafe/omx$ ssh-keygen -t ed25519
Generating public/private ed25519 key pair.
Enter file in which to save the key (/home/st/.ssh/id_ed25519): 
/home/st/.ssh/id_ed25519 already exists.
Overwrite (y/n)? y
Enter passphrase (empty for no passphrase): 
</pasted_content id="a28f">


허브는 컴퓨터 usb로 전원 받아 통신되는 거 같아.
```

### 2026-12-19 18:31 작업

````markdown
**잠깐, ssh-keygen 창에서 Enter를 누르지 말고 Ctrl+C로 취소해 주세요.**

## SSH 키: 덮어쓰면 GitHub push가 끊깁니다
- 이 PC에는 이미 SSH 키 `~/.ssh/id_ed25519`가 있습니다. 오늘 18:21에 만들어졌습니다.
- HANDOFF 3절에 따르면 이 키가 GitHub(`datbang933/omx_cafe`)에 push용으로 등록돼 있습니다.
- 확인해 보니 `ssh-keygen`은 아직 암호를 묻는 단계에서 기다리고 있고, 기존 키는 그대로 남아 있습니다. 여기서 Enter를 누르면 새 키로 덮어써져서, GitHub에 새 키를 다시 등록하기 전까지 push가 안 됩니다.
- 키를 새로 만들 필요가 없습니다. 있는 키를 Thor에 그대로 등록하면 됩니다.

```bash
# ssh-keygen 창에서 Ctrl+C 로 취소한 뒤
ssh-copy-id mrod@100.87.151.16
```
이미 Enter를 눌러 덮어쓰셨다면 알려 주세요. GitHub에 새 공개 키를 다시 등록하는 방법을 안내하겠습니다.

## 토픽 이름 확정, P1c 시작
- `/left/policy/joint_trajectory`로 정해서 `docs/interfaces.md`에 확정으로 적었습니다. 코드에서는 세트 이름을 따르는 `/<세트>/policy/joint_trajectory`입니다. 이 이름은 나중에 전체 통제 담당에게도 알려야 합니다.
- P1c(관문을 실제 실행 경로에 연결)를 developer에게 맡겼습니다.
  - 팔 제어 프로그램을 켜지 않고, 통신(Zenoh)과 관문 노드만 띄워서 가짜 행동 100개로 확인합니다.
  - 시작 전에 팔 제어 프로그램이 0개인지 확인하고, 아니면 멈추라고 해 두었습니다.

## 허브 전원
어댑터 없이 PC USB에서 전원을 받는 허브라는 점을 기록했습니다.
- 리더, 카메라 2대, 팔로워 보드 통신이 PC 포트 하나의 전류를 나눠 씁니다. 리더 전압이 처지는 이유로 가장 그럴듯하지만 확인된 것은 아닙니다.
- 앞서 정한 대로 지금 연결로 진행합니다. 리더에서 오류가 한 번이라도 나면 리더만 PC 포트로 옮깁니다.

## 아직 답을 기다리는 것
bring-up 4단계 남은 2회는 팔로워가 움직이는 단계라 허락이 필요합니다. 움직임은 이전 답변에 적은 대로입니다.
- 팔로워가 스스로 시작 자세로 약 10초 움직입니다.
- 사용자가 리더를 움직이면 팔로워가 따라갑니다. 관절 1~5와 그리퍼를 하나씩 움직입니다.
- 끄기 전에 리더로 팔로워 그리퍼를 테이블에 내려놓고 `./omx stop`을 실행합니다.
- 이것을 2번 합니다. 그중 한 번은 5분 이상 조작하며 모터 상태를 기록합니다.

P1c는 통신만 쓰는 시험이라 팔을 켜지 않아도 됩니다. 4단계도 같은 PC의 통신을 쓰므로, P1c가 끝난 뒤에 시작하겠습니다.

P1c가 끝난 뒤, 팔 옆에 계신 상태에서 팔로워를 2번 켜고(`./omx start left`) 리더로 움직인 뒤 끄는(`./omx stop`) 것을 developer에게 맡겨도 될까요?
````

변경 파일 (`git status --short`)

```text
 M docs/HANDOFF.md
 M docs/ROADMAP.md
 M docs/interfaces.md
 M docs/plan/2026-12-19-bringup-verify.md
 M docs/plan/2026-12-19-ice-to-cup-pi05.md
 M docs/worklog/2026-12-19.md
 M omx/learning/README.md
 M omx/scripts/test/test_model_archive.py
 M omx/ui/test/test_server.py
```

### 2026-12-19 18:34 프롬프트

```text
뭐 하면되는 거라고? 이해 못했어. 



<pasted_content id="a28f">
st@ka:~/cafe/omx$ ssh-copy-id mrod@100.87.151.16
/usr/bin/ssh-copy-id: INFO: attempting to log in with the new key(s), to filter out any that are already installed
/usr/bin/ssh-copy-id: INFO: 1 key(s) remain to be installed -- if you are prompted now it is to install the new keys
mrod@100.87.151.16's password: 

Number of key(s) added: 1

Now try logging into the machine, with:   "ssh 'mrod@100.87.151.16'"
and check to make sure that only the key(s) you wanted were added.

st@ka:~/cafe/omx$ 
</pasted_content id="a28f">


이건 이렇게 했어.
```

### 2026-12-19 18:35 프롬프트

```text
이제 오늘 일은 15분 밖에 못하니까 참고해줘.
```

### 2026-12-19 18:35 작업

```markdown
Thor 접속은 잘 됐습니다. 걱정했던 키 덮어쓰기도 일어나지 않았습니다. 지금 해 주실 일은 아래 두 가지 질문에 답해 주시는 것뿐입니다.

## 확인한 것
- **SSH 키:** 기존 키(18:21에 만든 GitHub용 키)가 그대로 있습니다. 그 키가 Thor에 등록돼서 GitHub push도 그대로 됩니다.
- **Thor 사양 (읽기만 함):**
  - 메모리 122 GB, 디스크 여유 492 GB
  - Ubuntu 24.04, JetPack R39
- **Thor에서 이미 다른 프로그램이 31시간째 돌고 있습니다.**
  - vLLM, RAG, 음성 인식(STT), 음성 합성(TTS), XR 앱 등 컨테이너 9개입니다.
  - 이 프로그램들이 메모리를 58 GB 쓰고 있어서, 남은 메모리는 약 64 GB입니다.
  - π0.5 학습은 메모리를 많이 씁니다. 남은 64 GB로 될지는 실제로 돌려 봐야 압니다. 넘치면 이 서비스들이 멈추거나 학습이 실패할 수 있습니다.
  - 그래서 Thor에는 아직 아무것도 설치하거나 켜지 않았습니다.

## 질문 1. Thor의 다른 프로그램
1. 이 서비스들은 누가 쓰는 건가요? 다른 팀원이나 다른 프로젝트가 쓰고 있나요?
2. π0.5 학습을 돌리는 동안(몇 시간) 이 서비스들을 잠시 꺼도 되나요?
   - **끌 수 있으면:** 학습 때만 끄고, 끝나면 다시 켜는 방식으로 하겠습니다.
   - **끌 수 없으면:** 남은 메모리 안에서 학습이 되는지 먼저 짧게 시험하고, 안 되면 다른 방법을 찾겠습니다.

## 질문 2. bring-up 4단계 허락
지난 답변의 마지막 질문입니다. 이번에는 팔로워가 실제로 움직이기 때문에 허락을 여쭙는 것입니다. 하실 일은 다음과 같습니다.
1. 팔 옆에 계시고, 팔로워 12 V 플러그를 손 닿는 곳에 둡니다.
2. 제가 `./omx start left`로 팔을 켜면, 팔로워가 혼자 시작 자세로 약 10초 움직입니다.
3. 리더를 팔로워와 비슷한 모양으로 맞추면 팔로워가 리더를 따라옵니다. 그러면 제 안내에 따라 리더 관절을 하나씩 움직여 주세요.
4. 끝나면 리더로 팔로워 그리퍼를 테이블에 내려놓습니다. 그 뒤 제가 `./omx stop`으로 끕니다.
5. 이것을 2번 합니다.

지금은 팔은 켜지 않는 코드 작업(P1c)이 돌고 있어서, 4단계는 그게 끝난 뒤에 시작합니다.

P1c가 끝난 뒤, 팔 옆에 계신 상태에서 위 순서대로 팔로워를 2번 켜고 끄는 것을 진행해도 될까요?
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
```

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
