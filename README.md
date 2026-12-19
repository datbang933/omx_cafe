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

## OMX 빠른 시작

```bash
cd omx
./omx start left      # 팔로워가 움직인다. 주변을 비우고 12 V 플러그를 손 닿는 곳에
./omx stop
```

보드와 카메라 설정은 `omx/configs/sets.yaml`(PC마다 다름, git에 넣지 않음). 새 PC에서는 `./omx ports`로 만든다.

## Claude Code 에이전트

`.claude/agents/`
- `planner` (빨강): 기획. 문서만 쓰고, 구현은 developer에게 맡긴다.
- `developer` (파랑): 구현과 시험.

`claude --agent planner`로 열면 planner가 기획하고 developer를 불러 구현시킨다.
