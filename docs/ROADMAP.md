# ROADMAP

| 날짜 | 단계 | 상태 |
|---|---|---|
| 2026-12-19 | omx-dual-arm(dhlee)에서 OMX bring-up 가져오기, 현재 보드·카메라로 설정 | 완료 (실제 팔 켜기는 아직) |
| 2026-12-19 | OMX 한 팔 pick and place: 얼음 모형을 컵에 넣기, π0.5 시도 ([plan](plan/2026-12-19-ice-to-cup-pi05.md)) | P1 완료(시험 222개), P1b·P1c 완료(시험 250개, 정책 토픽 `/left/policy/joint_trajectory`), T1 멈춤: Thor 환경·데이터 준비됨, PaliGemma 토크나이저 접근 허락 대기, P2~는 RUA 우선으로 보류 |
| 2026-12-19 | 작업 기록 hook(HANDOFF.md)과 git 로컬 설정 ([plan](plan/2026-12-19-handoff-hook-git.md)) | 완료 (원격·이메일 미정) |
| 2026-12-19 | 이전 PLAN.md·TODOs.md 검토, 가져올 것 정리 ([plan](plan/2026-12-19-prev-plan-review.md)) | 완료 |
| 2026-12-19 | bring-up 확인 1단계: 카메라 이름 top + wrist ([plan](plan/2026-12-19-bringup-verify.md)) | 완료 |
| 2026-12-19 | bring-up 확인 2단계: 보드 읽기·공급 전압 (읽기 전용) | 통과 (리더 전압 낮음은 이전 프로젝트 기록과 비교해 허용, 오류 나면 조치) |
| 2026-12-19 | bring-up 확인 3단계: 카메라 두 대 설정 | 통과 (손목 영상 사용자 확인 남음) |
| 2026-12-21 | bring-up 확인 4단계: 첫 구동·추종·모터 상태 기록 [구동] | 완료 (3회, 관절 6개 같은 방향, joints 대조는 R3로) |
| 2026-12-19 | 작업 기록 큐: 300줄 넘으면 docs/worklog/로 ([plan](plan/2026-12-19-handoff-hook-git.md) 3절) | 완료 |
| 2026-12-19 | 노션 작업일지 동기화 ([plan](plan/2026-12-19-handoff-hook-git.md) 4절) | 완료 (실제 프롬프트 3회 3회 반영) |
| 2026-12-21 | RUA 방식 pick and place: 고수준(Claude Code, 판단·계획) + 저수준(팔 관절·그리퍼) ([plan](plan/2026-12-21-rua-pick-place.md)) | R1·R2·A0·R3·R2b·R2c·R2d·**R4b 실제 집기 큐브 7/7 성공(쌓인 두 개 포함)(2026-12-26, 카메라로 큐브를 찾아 컵에 넣음; 목표 10회 중 8회)**. R3b(자로 높이 맞추기)는 그만두고 R4a·R4b(리더 시범)로 대신. R2e·R3e 코드 완료(시험 413개; R3e는 작업 면 z 0·손가락 70 mm; `dual_arm.yaml`에 `resume` 넣음; R2e는 격자 일부 자세 거부 남음), 다음 R3b 높이 실측+첫 실제 park [구동] → R4, API 키는 mrod 조직 승인 대기 |
| 2026-12-26 | CafeOS 연결 노드 I1: 얼음 넣기 명령을 받고 결과를 돌려줌 ([plan](plan/2026-12-21-rua-pick-place.md), [interfaces](interfaces.md)) | 코드 완료(가짜 팔, 시험 63개). 실제 팔 미시험, 레시피 60 g·시간 제한·도메인은 팀과 정할 것 |
| 2026-12-26 | U3 흩어진 큐브 6개, 집게 90도 돌리기 ([plan](plan/2026-12-21-rua-pick-place.md), [놓는 법](cube-layout.md)) | 코드 완료(시험 567개, 가짜 팔 6/6). 실제 팔 미시험. 다음 90도 첫 시험, 자리 7~9 가르치기 [구동] |
