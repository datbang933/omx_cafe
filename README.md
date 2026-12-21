# cafe

카페 로봇 시스템. 파트별로 만들고 나중에 합친다.

| 폴더 | 파트 | 담당 |
|---|---|---|
| `omx/` | ROBOTIS OMX (지금은 한 팔 pick and place, 나중에 두 팔) | dhlee |
| (예정) | 전체 통제 시스템 | |
| (예정) | 두산 E0509 | |
| (예정) | Pinky Pro | |

- 기획 문서: `docs/plan/`, 단계 목록: `docs/ROADMAP.md`
- 다른 파트와 맞출 이름(토픽, 서비스, 좌표계): `docs/interfaces.md`

## 진행 상황: OMX 한 팔 pick and place (RUA)

목표: Claude Opus(고수준: 판단·계획)와 `./omx skill`(저수준: 팔 관절·그리퍼)로 스테인레스 큐브(23 mm)를 컵(입구 90 mm)에 넣기, 10회 중 8회 성공.
자세한 단계·완료 기준: [`docs/plan/2026-12-21-rua-pick-place.md`](docs/plan/2026-12-21-rua-pick-place.md) · 전체 기록: [`docs/ROADMAP.md`](docs/ROADMAP.md)

**진행: 14단계 중 5단계 완료 (36%)** — 2026-12-21 기준. 단계 수로 센 값이라 남은 시간과 비례하지 않는다(뒤 단계일수록 실제 팔 시험이 길다).

| # | 단계 | 하는 일 | 팔 | 상태 |
|---|---|---|---|---|
| 1 | R1 | 좌표(mm) → 관절 값 계산(역기구학), 닿는 범위 지도 | – | ✅ 완료 |
| 2 | R2 | 저수준 명령 `./omx skill` (move_to, open, close 등), 안전 검사 | – | ✅ 완료 |
| 3 | A0 | 에이전트 실행부 `omx/agent/` (가짜 Claude·가짜 팔로 시험) | – | ✅ 완료 |
| 4 | R3 | 리더 없이 좌표 명령으로 실제 팔 움직이기 | 구동 | ✅ 완료 (10/10 도착) |
| 5 | R2b | 끄는 자세 `park`, 처짐 보정, 작업대 높이 −13 mm | – | ✅ 완료 (코드) |
| 6 | 높이 실측 | 계산 높이와 실제 높이 맞추기, 첫 실제 park | 구동 | ⏳ 다음 |
| 7 | R2c | 쥔 채 옮길 때 그리퍼 유지, Claude 지침 높이 수정 | – | ⬜ |
| 8 | R4 | 위 카메라 보정 (사진 위치 → 팔 좌표) | 구동 | ⬜ |
| 9 | R5 | `locate`: 사진에서 큐브·컵 위치 찾기 | 카메라만 | ⬜ |
| 10 | API | Claude API 첫 호출 (팔 없이 dry-run) | – | ⬜ API 키 대기 |
| 11 | R8a | Opus 하나가 처음부터 끝까지 큐브를 컵에 넣기, 10회 | 구동 | ⬜ |
| 12 | R8b | 평가 에이전트 추가, 10회 비교 | 구동 | ⬜ |
| 13 | R8c | 계획·동작 에이전트 분리, 10회 비교 | 구동 | ⬜ |
| 14 | R9 | 경험 기록·회고로 지침 고친 뒤 10회 | 구동 | ⬜ |

- 앞서 끝낸 것: bring-up 1~4단계(카메라·보드·리더 추종), π0.5 경로 P1~P1c(보류 중, [plan](docs/plan/2026-12-19-ice-to-cup-pi05.md)).
- 단계를 끝내면 이 표와 진행 숫자(완료 수 / 14)를 고친다. 단계가 늘거나 줄면 분모도 고친다.

## OMX 빠른 시작

```bash
cd omx
./omx start left      # 팔로워가 움직인다. 주변을 비우고 12 V 플러그를 손 닿는 곳에
./omx skill park      # 리더 없이 켰을 때: 끄기 전에 접은 자세로
./omx stop
```

보드와 카메라 설정은 `omx/configs/sets.yaml`(PC마다 다름, git에 넣지 않음). 새 PC에서는 `./omx ports`로 만든다.

## Claude Code 에이전트

`.claude/agents/`
- `planner` (빨강): 기획. 문서만 쓰고, 구현은 developer에게 맡긴다.
- `developer` (파랑): 구현과 시험.

`claude --agent planner`로 열면 planner가 기획하고 developer를 불러 구현시킨다.
