# omx/agent: RUA 에이전트 실행부

Claude(Anthropic API, 도구 호출)가 한 팔의 저수준 도구 `./omx skill`을 불러 작업("스테인레스 큐브를 컵에 넣어")을 하는 프로그램이다. 기획: `docs/plan/2026-12-21-rua-pick-place.md` 3절, A0.

| 역할 | 하는 일 | π 논문에서 |
|---|---|---|
| single | 혼자 계획·동작·판단 | (기준선) |
| planner | 계획·기억·다음 하위 작업 (`set_subtask`, `finish`) | π1 작업 수준 추론 |
| actor | 하위 작업 하나를 저수준 명령 하나씩 | π1 동작 수준 추론 |
| evaluator | 전후 사진 → 진행도 0~1, 성공/실패, 이유 (다른 대화) | 가치 함수(π1, π\*0.6) |
| reflector | 경험 기록 → 지침 고침 제안 (자동으로 고치지 않음) | RECAP·코칭 |

프로필(`configs/agent.example.yaml`의 `profiles`): `R8a` single, `R8b` single + evaluator, `R8c` planner + actor + evaluator, `R8c-fast` 동작만 Sonnet, `R9` 지침을 고친 뒤 다시. 지침은 `prompts/*.md`(공통 `common.md` + 역할별).

### 지침의 숫자 (R2c)

지침에는 높이·크기 숫자를 박지 않고 `{자리}`로 둔다. 실행부가 채운다(`agent_config.skill_values`).
- 작업대 면 z, 상자: `configs/skill.yaml`(없으면 예시)의 `table.z_mm`, `box`. 이 PC는 `table.z_mm: 0`(카펫 면 = 베이스 z 0).
- 물체 크기와 높이 규칙: `configs/agent.example.yaml`의 `objects`(큐브 23 mm, 컵 입구 90 mm·높이 135 mm, 컵 거리 130~170 mm), `heights`(작업대 면에서 잰 출발값).
- **지침의 z는 모두 베이스 좌표(move_to의 z)로 바꿔 넣는다.** 작업대 면 위 h → z = `table.z_mm` + h. 이 PC 값:

| 자리 | 계산 | 이 PC (z, mm) |
|---|---|---|
| `{grasp_z}` 집기 | 면 + `grasp_above_table_mm` 12~15 | 12~15 |
| `{approach_z}` 큐브 위에서 열기 | 면 + 60~80 | 60~80 |
| `{lift_z}` 쥔 뒤 들기 | 면 + 80 | 80 |
| `{cup_rim_z}` 컵 입구 | 면 + 컵 높이 135 | 135 |
| `{release_z}` 놓기 | 입구 + `rim_clearance_mm` 10 + 집기 높이 12, 폭 20 (쥔 큐브의 아래면은 손끝보다 집기 높이만큼 아래) | 157~177 |
| `{travel_z}` 컵 근처 수평 이동 | 입구 + 35 | 170 |
| `{box_z_base}` 손끝 목표 범위 | 면 + 10~200 | 10~200 |

- Claude는 `state` 결과에서도 같은 값을 본다: `table_z_mm`, `box_z_mm`, `finger_low_mm`, `finger_above_table_mm`, `gripper_command`.
- 쥔 뒤의 move_to·move_by는 그리퍼를 마지막 명령(close) 그대로 둔다(`omx/README.md` 「출발 자세와 그리퍼 유지」).
- 시험 `test_prompts_fill_every_placeholder_and_use_base_z`가 모든 역할 지침에 채워지지 않은 `{자리}`가 없는지, `test_heights_follow_the_table`이 작업대 높이 0과 -20에서 계산과 상자 범위를 본다.

## 설치 (한 번)

anthropic SDK는 시스템 python에 넣지 않고 이 폴더의 venv에만 넣는다(`.venv/`는 git에 안 들어감).

```bash
cd ~/cafe/omx/agent
uv venv .venv --python 3.12
VIRTUAL_ENV=.venv uv pip install -r requirements.txt
```

## 키 넣기 (사용자가 직접, 한 번)

키는 저장소 밖 `~/.config/cafe-anthropic/api_key`에 둔다. **키 값을 채팅(Claude Code 포함)이나 저장소, 기록에 붙이지 않는다.** 아래 명령은 키를 화면이나 셸 기록에 남기지 않는다(입력할 때 보이지 않음).

```bash
mkdir -p ~/.config/cafe-anthropic && chmod 700 ~/.config/cafe-anthropic
( umask 077; read -rs -p 'Anthropic API key: ' k; echo; printf '%s\n' "$k" > ~/.config/cafe-anthropic/api_key; unset k )
chmod 600 ~/.config/cafe-anthropic/api_key
omx/agent/.venv/bin/python omx/agent/rua_agent.py check --profile R8a     # 키 파일 검사만, API는 부르지 않음
```

- 키는 Claude Console(https://platform.claude.com)의 API Keys에서 만든다. 사용료가 든다.
- 파일 권한이 600이 아니거나, 폴더가 700이 아니거나, 링크·빈 파일이면 실행부가 시작하지 않는다(종료 2).
- 실행부는 키를 이 파일에서만 읽는다(`ANTHROPIC_API_KEY` 환경 변수나 `ant auth login`은 쓰지 않음). 기록을 쓸 때 키 문자열이 들어가면 `[REDACTED]`로 바꾼다.

## 실행

명령은 저장소 루트(`~/cafe`)에서. 팔을 움직이려면 먼저 `./omx start <세트> --no-leader`(사람이 팔 옆에서, 허락 뒤).

```bash
PY=omx/agent/.venv/bin/python
$PY omx/agent/rua_agent.py run --profile R8a                 # 한 시도. 결과 한 줄(JSON), 종료 0 성공 / 1 실패 / 3 멈춤 / 130 Ctrl+C
$PY omx/agent/rua_agent.py run --profile R8b --trials 10 --ask-human   # 시도마다 사람 판정을 물어 기록에 넣음
$PY omx/agent/rua_agent.py run --profile R8a --skill-dry-run # ./omx skill --dry-run: 검사만 하고 팔에 안 보냄
$PY omx/agent/rua_agent.py reflect --runs ~/cafe-agent-runs  # 회고: 제안을 <runs>/reflections/<시각>.md 로
```

- `--set <세트>`: 없으면 설정의 `set`, 그것도 없으면 `configs/sets.yaml`의 하나뿐인 세트.
- `--task "문장"`: 작업 문장을 바꾼다.
- 키·팔 없이 흐름만 보기: `--fake-claude <대본.json> --fake-tools` (대본 형식은 `llm.py` FakeBackend, 예는 `test/test_agent.py`).

## 안전

- 저수준 도구가 작업 공간·관절 한계·속도·경로·관문을 지킨다(`./omx skill`, R2). 실행부는 그 위에 아래를 더한다.
- 도구 종료 코드 1~4는 에이전트에게 그대로(오류 결과로) 알린다. 0이 아닌 결과가 `max_consecutive_failures`(3)번 연속이면 시도를 멈춘다(입력 오류 포함).
- 시도마다 상한: 도구 호출 수, Claude 호출 수, 시간(`limits`). 넘으면 다음 호출·도구를 시작하지 않는다. 한 차례에 도구 하나만 실행한다.
- Ctrl+C: 실행 중인 `./omx skill`에 SIGINT를 한 번 보내(그 trap이 컨테이너 안 도구를 멈춤) `interrupt_wait_s` 동안 기다리고, 더 아무것도 시작하지 않는다. 기록은 남는다. 두 번 누르면 기다리지 않고 `./omx`를 죽이므로 컨테이너 안 도구가 남을 수 있다(그때 `./omx stop`).
- 시작할 때 `state`·`look`이 안 되면(관문 꺼짐 등) Claude를 부르기 전에 멈춘다.

## 경험 기록

`record_dir`(기본 `~/cafe-agent-runs`)/`<시각>_<프로필>/trial.json`과 `img/`(Claude에게 보낸 줄인 사진). 단계마다 다시 쓴다.

- `steps`: Claude 호출(역할, 모델, 새로 보낸 입력 요약과 사진 경로, 출력 글·도구 호출, stop_reason, 토큰, 시간)과 도구 실행(명령, 종료 코드, JSON 결과, 시간, 저장한 사진).
- `claims`(에이전트의 finish), `evaluations`(평가), `subtasks`(R8c), `outcome`(status success/failure/stopped, 누가 정했는지), `human`(사람 판정·메모), `totals`(호출 수, 토큰).
- 사진 데이터(base64)와 키는 넣지 않는다.

## 시험

```bash
cd ~/cafe/omx
python3 -m pytest -q agent/test                       # 시스템 python (SDK 없이, 가짜 Claude·가짜 도구)
env -u PYTHONPATH agent/.venv/bin/python -m pytest -q agent/test   # SDK 요청 모양 시험까지(로컬 가짜 서버, 실제 API 아님)
```
