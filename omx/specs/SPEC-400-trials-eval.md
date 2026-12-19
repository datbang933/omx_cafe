# SPEC-400 trials-eval

- 버전: v0.3
- 근거: PLAN.md 1절, 2절, 3.3·3.5절, 1단계 11번, 2단계, 3단계 7·9번과 완료 기준, 4단계, 5단계, 5절, 6단계
- REQ 영역: REC

## 변경 이력

| 버전 | 날짜 | 내용 |
|---|---|---|
| v0.1 | 2026-12-04 | 과제 정의서, 2단계 측정·모터 기록, 3\~5단계 평가·시연·모델 기록, 판정 규칙, 결과 요약 |
| v0.3 | 2026-12-05 | 수건을 300 × 215 mm로 정함(PLAN.md 1절): 다 갠 목표 100 × 107.5 mm, 판정 틀 140 × 147.5 mm와 60 × 67.5 mm, 틀 중심 (0, 203.75) mm |
| v0.2 | 2026-12-04 | `docs/templates/` 양식 추가(검사 대상 제외), `note` 빈 칸 허용 및 세부 검증 일관성(모터 시작·끝 시각 쌍, `reject_only_demos` 상한, `not_reached` 어긋남 `na`, `summary --models` 옵션) 명확화 |

## 1. 목적·범위

기본 목표(PLAN.md 1절, 2\~5단계, 5절)의 과제 정의서(`docs/task-definition.md`), 2단계 측정 기록(`docs/towel_trials.csv`, `docs/towel_trials_motors.csv`), 3\~5단계 시연 누적·모델 목록·평가 기록(`docs/demo_log.csv`, `eval/models.csv`, `eval/*.csv`), 판정 규칙, 실패 분류, 결과 요약(`scripts/eval_summary.py`)을 정한다.

7단계(도전 목표 C0\~C3의 상태 정규화 평가와 판정)는 이 명세에서 다루지 않고 `SPEC-700`에서 정한다. 2단계 2번의 던지기 착지 측정과 5단계 2번의 조건별 평가는 기본 목표 단계에서 수행하므로 이 명세의 기록 형식에 포함한다.

## 2. 입력·출력

| 항목 | 위치 | git | 내용 |
|---|---|---|---|
| 과제 정의서 | `docs/task-definition.md` | 넣음 | 조건, 자세, 정리 절차, 판정 틀, 기준 사진 경로, 버전 |
| 기준 사진 | `docs/reference/` | 넣음 | 위 카메라 기준 사진, 성공·실패 기준 사진 10장 |
| 2단계 측정 기록 | `docs/towel_trials.csv` | 넣음 | 2단계 측정과 시험의 시도별 기록 |
| 2단계 모터 기록 | `docs/towel_trials_motors.csv` | 넣음 | 2단계 시도의 세트·팔·관절별 관측 최대, 시작·끝 온도, 최저 공급 전압(`SPEC-200 REQ-MON-010`) |
| 시연 누적 기록 | `docs/demo_log.csv` | 넣음 | 3·4단계 녹화 묶음별 시연 수, 버린 수, 시간, 누적 기록 |
| 모델 목록 | `eval/models.csv` | 넣음 | 3·4단계 라운드별 모델, 학습 시연 수, 저장 위치, 평가 파일 |
| 평가 기록 | `eval/<stage>-<task>-r<round>-<condition>-<YYYY-MM-DD>.csv` | 넣음 | 3·4·5단계 정책 평가의 시도별 기록 |
| 기록 양식 | `docs/templates/*.csv` | 넣음 | `towel_trials.csv`, `towel_trials_motors.csv`, `demo_log.csv`, `models.csv`, `eval.csv`의 머리줄만 둔 복사 용 양식. 기록 파일이 아니므로 `validate`와 `TC-SYS-010-01`의 저장소 기록 CSV 검사 대상에서 뺀다 |
| 영상·사진 원본 | `data_dir` 아래 | 넣지 않음 | 위·옆·발표용 카메라 영상 원본, 시도 끝 위 카메라 사진(기록에는 `data_dir` 기준 상대 경로만 적음) |
| 검증·요약 출력 | `scripts/eval_summary.py` 표준 출력·종료 코드 | — | 형식 검증 오류 보고(종료 코드 1) 또는 조건·버전별 요약 표 |

## 3. 파라미터(단위·기본값·근거)

| 키 | 기본값 | 근거 |
|---|---|---|
| `trial_time_limit_s` | 90 s | PLAN.md 1절. 기본 목표 평가 1회 제한 시간 |
| `teleop_full_time_limit_s` | 60 s | PLAN.md 2단계 완료 기준. 사람 리더 전체 순서 1회 제한 시간 |
| `half_fold_release_gap_mm` | 50 mm | PLAN.md 1절. 반 접기 판정 프레임의 그리퍼 이격 거리 |
| `half_fold_tol_mm` | 15 mm (출발값) | PLAN.md 1절. 반 접기 양 끝 모서리 평면 거리 허용 오차 |
| `trifold_tol_mm` | 15 mm (출발값) | PLAN.md 1절·4단계 3번. 3단 접기 목표선(X +50, X −50 mm) 허용 오차 |
| `final_outer_box_mm` | 140 × 147.5 mm (출발값) | PLAN.md 1절. 목표 100 × 107.5 mm에 사방 20 mm를 더한 바깥 틀 |
| `final_inner_box_mm` | 60 × 67.5 mm (출발값) | PLAN.md 1절. 목표 100 × 107.5 mm에서 사방 20 mm를 뺀 안쪽 틀 |
| `final_box_center_mm` | (0, 203.75) mm (출발값) | PLAN.md 3.5절 다 갠 수건 자리(X −50\~50, Y 150\~257.5 mm) |
| `wilson_z` | 1.959963984540054 (95%) | PLAN.md 5단계 3번. 21/30이면 약 52.1\~83.3% |
| `stage2_half_pass` | 16 / 20 | PLAN.md 2단계 완료 기준. 사람 리더 반 접기 |
| `stage2_full_pass` | 8 / 10 | PLAN.md 2단계 완료 기준. 사람 리더 전체 순서 |
| `stage4_gate_pass` | 14 / 20 (70%) | PLAN.md 4단계 다음 과제 진입 기준 |
| `stage5_final_pass` | 21 / 30 (70%) | PLAN.md 1절·5단계 최종 평가 성공 기준 |
| `stage5_ood_trials` | 조건별 각 10회 | PLAN.md 5단계 2번(학습 범위 밖 배치, 새 수건, 조명 변경) |
| 실측 후 판정 틀·허용 범위·시작 자세·쉬는 주기 | 미정(2단계 1·2·6·8번) | PLAN.md 1절, 2단계 8번 |

## 4. 동작

### 4.1 과제 정의서

- REQ-REC-001: 2단계 8번에서 통과한 조건으로 `docs/task-definition.md`를 작성해 저장소에 둔다(PLAN.md 2단계 8번). 다음 항목을 모두 적는다.
  1. 문서 버전(예: `v1.0`)과 변경 이력
  2. 수건의 치수(가로, 세로, 한 겹 두께, 가장자리 단의 두께), 무게(g), 재질, 색, 개수(3장 이상)
  3. 매트(재질, 두께, 색, 고정 방법, 결 관리)
  4. 잡는 방법과 잡는 깊이(변에서 안쪽 거리, 모서리에서 안쪽 거리, 손가락 끝 덧대기 유무)
  5. 작업대 배치 좌표(팔로워·리더 베이스, 펼친·반 접은·다 갠 수건 자리, 매트, 위·옆 카메라, D455 거치 자리)
  6. 접는 순서(반 접기 → 3단 접기 왼쪽·오른쪽)
  7. 두 팔의 에피소드 시작 자세(수건을 내려놓거나 던질 때 팔에 걸리지 않는 자세), 끝 자세, 기다리는 자세의 관절 값(`configs/poses.yaml`과 일치)
  8. 수건을 놓는 방식과 높이(두 모서리를 잡고 펼쳐 표시한 자리에 한 번에 내려놓고 다듬지 않으며, 허용 범위 밖이거나 귀퉁이가 접히면 들어서 다시 내려놓음)
  9. 시작 배치와 그 허용 범위(2단계 2번의 내려놓기 30회 흩어짐으로 정하되, 7단계 2번에서 팔이 닿는 것을 계산한 범위를 넘지 않음)
  10. 시도 사이의 정리 절차(다 갠 수건 걷기, 매트 결 맞추기, 수건 내려놓기)와 쉬는 주기(2단계 6번의 시도당 온도 상승으로 정함)
  11. 판정 기준과 판정 틀의 치수(실측한 수건 기준으로 다시 잡은 값)
  12. 위 카메라 기준 사진과 성공·실패의 기준이 되는 사진 10장의 저장소 상대 경로(`docs/reference/` 아래)
- REQ-REC-002: 수건, 매트, 잡는 방법, 시작 배치, 판정 틀, 시작 자세가 바뀌면 `docs/task-definition.md`의 버전을 올리고 변경 이력에 적는다. 시연 누적 기록(`docs/demo_log.csv`), 모델 목록(`eval/models.csv`), 평가 기록(`eval/*.csv`)의 모든 행에는 사용한 과제 정의서 버전(`task_def_ver`)을 적는다.

### 4.2 2단계 측정 기록

- REQ-REC-003: 2단계의 모든 측정과 시험(매트 비교, 내려놓기 30회, 던지기 각 30회, 잡기 10회씩, 반 접기 20회, 3단 접기 20회, 전체 순서 10회)은 `docs/towel_trials.csv`에 시도마다 한 줄씩 적는다(PLAN.md 2단계 2\~6번, 2단계 끝). 공통 형식은 `SPEC-000 REQ-SYS-002`·`REQ-SYS-010`을 따른다.

| 열 이름 | 단위 | 허용 값 | 내용 |
|---|---|---|---|
| `trial_id` | — | 파일 내 유일 ASCII 문자열 | 시도 식별자(예: `s2-001`). 모터 기록과 연결하는 키 |
| `time` | ISO 8601 | 시간대 포함 시각 | 시도 시작 시각(`SPEC-000 REQ-SYS-010`) |
| `towel` | — | 문자열 | 사용한 수건 식별자(예: `towel_a`) |
| `mat` | — | 문자열 | 사용한 매트 식별자(예: `fleece`, `eva`) |
| `grasp_method` | — | `top_pinch`, `top_pinch_pad`, `under_slide`, `hand`, `na` | 잡는 방법(내려놓기·던지기는 `na`) |
| `action` | — | `hand_drag`, `place_drop`, `toss_drop`, `grasp_lift`, `half_fold`, `trifold`, `full_fold` | 시험 동작(PLAN.md 2단계 2\~6번) |
| `success` | — | `1`, `0`, `na` | 성패(내려놓기·던지기 분포 측정 등 성패를 매기지 않는 시험은 `na`) |
| `edge_err_left_mm` | mm | 0 이상 실수, 빈 칸, `na` | 반 접기 왼쪽 끝 모서리 어긋남 |
| `edge_err_right_mm` | mm | 0 이상 실수, 빈 칸, `na` | 반 접기 오른쪽 끝 모서리 어긋남 |
| `drag_mm` | mm | 0 이상 실수, 빈 칸, `na` | 바닥 쪽 수건이 끌려간 거리 |
| `duration_s` | s | 0 이상 실수, 빈 칸, `na` | 시도에 걸린 시간 |
| `prep_s` | s | 0 이상 실수, 빈 칸, `na` | 다음 시연을 준비하는 데 걸린 시간(2단계 6번) |
| `center_dx_mm` | mm | 실수, 빈 칸, `na` | 수건 중심 X 어긋남(2단계 2번 내려놓기·던지기) |
| `center_dy_mm` | mm | 실수, 빈 칸, `na` | 수건 중심 Y 어긋남(2단계 2번 내려놓기·던지기) |
| `angle_err_deg` | deg | 실수, 빈 칸, `na` | 긴 변 각도 어긋남(2단계 2번 내려놓기·던지기) |
| `fold_or_wrinkle` | — | `0`, `1`, `na` | 귀퉁이 접힘이나 주름 여부(2단계 2번 내려놓기 30회) |
| `landing_class` | — | `C1`, `C2`, `C3`, `na` | 던지기 착지 상태(`C1` 펼친 채, `C2` 귀퉁이 접힘·반쯤 접힘, `C3` 뭉친 채) |
| `max_temp_c` | °C | 실수, 빈 칸, `na` | 그 시도의 전체 모터 관측 최대 온도(`SPEC-200 REQ-MON-010`) |
| `max_load_pct` | % | 0 이상 실수, 빈 칸, `na` | 그 시도의 팔로워 XL430 관측 최대 부하 크기 |
| `max_current_ma` | mA | 0 이상 실수, 빈 칸, `na` | 그 시도의 팔로워 XL330 관측 최대 전류 크기 |
| `error` | — | `none`, `hw_error`, `comm_error`, `overheat`, `guard_stop`, `mat_snag`, `arm_contact`, `towel_jam`, `other` | 오류 종류(없으면 `none`) |
| `video_file` | — | `data_dir` 기준 상대 경로, 빈 칸, `na` | 영상 파일 경로 |
| `note` | — | 문자열, 빈 칸 | 메모(3단 접기 비틀림, 잡은 점 바깥 자락 말림, 잡는 깊이 15/30 mm, 던지는 방식 등) |

- REQ-REC-004: 2단계 [구동] 시도의 관절별 모터 상태 요약은 `docs/towel_trials_motors.csv`에 기록한다(`SPEC-200 REQ-MON-010` 출력과 일치). 한 시도에서 켠 팔의 관절마다 한 줄을 적는다.

| 열 이름 | 단위 | 허용 값 | 내용 |
|---|---|---|---|
| `trial_id` | — | `docs/towel_trials.csv`에 있는 문자열 | 시도 식별자 |
| `set` | — | `left`, `right` | 세트 이름(`SPEC-000 REQ-SYS-003`) |
| `arm` | — | `follower`, `leader` | 리더인지 팔로워인지 |
| `joint` | — | `joint1`, `joint2`, `joint3`, `joint4`, `joint5`, `gripper_joint_1` | 관절 이름(`SPEC-000` 3절) |
| `start_temp_c` | °C | 실수, 빈 칸 | 시도 구간의 처음 유효 표본의 온도(시도당 온도 상승 계산용, PLAN.md 2단계 6번) |
| `start_temp_time` | ISO 8601 | 시간대 포함 시각, 빈 칸 | 그 표본의 시각 |
| `end_temp_c` | °C | 실수, 빈 칸 | 시도 구간의 마지막 유효 표본의 온도 |
| `end_temp_time` | ISO 8601 | 시간대 포함 시각, 빈 칸 | 그 표본의 시각 |
| `max_temp_c` | °C | 실수, 빈 칸 | 관측 최대 온도 |
| `max_load_pct` | % | 0 이상 실수, 빈 칸, `na` | 팔로워 XL430(`joint1`\~`joint3`)의 관측 최대 부하 크기. 그 밖은 `na` |
| `max_current_ma` | mA | 0 이상 실수, 빈 칸, `na` | 팔로워 XL330(`joint4`\~`gripper_joint_1`)의 관측 최대 전류 크기. 그 밖은 `na` |
| `min_voltage_v` | V | 실수, 빈 칸 | 최저 공급 전압 |
| `error_periods` | — | 0 이상 정수 | 그 시도 동안 그 모터에서 오류가 있었던 주기 수(하드웨어 오류 상태 ≠ 0 또는 읽기 실패) |

- REQ-REC-005: `docs/towel_trials_motors.csv`의 모든 `trial_id`는 `docs/towel_trials.csv`에 있어야 하며, 같은 `(trial_id, set, arm, joint)` 조합은 중복하지 않는다. 2단계 2번의 던지기(`toss_drop`) 기록은 7단계와 5절의 참고 자료이며 기본 목표의 조건 판정에 쓰지 않는다(PLAN.md 2단계 2번).

### 4.3 3\~5단계 평가 기록

- REQ-REC-006: 3·4·5단계의 정책 평가는 묶음마다 `eval/<stage>-<task>-r<round>-<condition>-<YYYY-MM-DD>.csv`에 저장하고 시도마다 한 줄씩 적는다. 실패한 시도를 포함해 모든 시도를 지우지 않고 남긴다(PLAN.md 4단계 3번, 5단계 1번, 5절). 4단계에서 모델을 고르는 데 쓴 20회 평가와 5단계 1번의 30회 연속 평가, 5단계 2번의 세 조건별 각 10회 평가는 서로 다른 파일에 따로 기록한다.

| 열 이름 | 단위 | 허용 값 | 내용 |
|---|---|---|---|
| `trial_id` | — | 파일 내 유일 문자열 | 시도 식별자(예: `001`, `002`) |
| `time` | ISO 8601 | 시간대 포함 시각 | 시도 시작 시각 |
| `task_def_ver` | — | 문자열 | 사용한 `docs/task-definition.md` 버전 |
| `stage` | — | `3`, `4`, `5` | 계획 단계 |
| `task` | — | `T1`, `T2` | 과제(`T1` 반 접기, `T2` 전체 순서) |
| `round` | — | 1 이상 정수 | 모델 라운드 번호(5단계는 선정한 모델의 라운드 번호) |
| `model` | — | `eval/models.csv`의 `model` | 평가한 모델 이름 |
| `towel` | — | 문자열 | 사용한 수건 식별자(예: `towel_a`, `towel_b`, `towel_c`, `new_1`) |
| `condition` | — | `default`, `ood_pose`, `new_towel`, `lighting` | 평가 조건(`default` 기본, `ood_pose` 학습 범위 밖 배치, `new_towel` 새 수건, `lighting` 조명 변경) |
| `start_dx_mm` | mm | 실수, 빈 칸 | 시작 배치 중심 X 어긋남(위 카메라 기준 사진과 겹쳐 잰 값) |
| `start_dy_mm` | mm | 실수, 빈 칸 | 시작 배치 중심 Y 어긋남 |
| `start_dtheta_deg` | deg | 실수, 빈 칸 | 시작 배치 긴 변 각도 어긋남 |
| `half_fold` | — | `pass`, `fail`, `not_reached` | 반 접기 통과 여부(`T1`, `T2` 모두 필수) |
| `trifold_left` | — | `pass`, `fail`, `not_reached`, `na` | 3단 접기 왼쪽 통과 여부(`T1`은 `na`) |
| `trifold_right` | — | `pass`, `fail`, `not_reached`, `na` | 3단 접기 오른쪽 통과 여부(`T1`은 `na`) |
| `final_shape` | — | `pass`, `fail`, `not_reached`, `na` | 다 갠 모양 통과 여부(`T1`은 `na`) |
| `edge_err_left_mm` | mm | 0 이상 실수, 빈 칸, `na` | 반 접기 왼쪽 끝 모서리 어긋남(`not_reached`면 `na`) |
| `edge_err_right_mm` | mm | 0 이상 실수, 빈 칸, `na` | 반 접기 오른쪽 끝 모서리 어긋남(`not_reached`면 `na`) |
| `trifold_left_err_mm` | mm | 0 이상 실수, 빈 칸, `na` | 3단 접기 왼쪽 목표선(`X +50`) 어긋남(`T1`이나 `not_reached`면 `na`) |
| `trifold_right_err_mm` | mm | 0 이상 실수, 빈 칸, `na` | 3단 접기 오른쪽 목표선(`X −50`) 어긋남(`T1`이나 `not_reached`면 `na`) |
| `success` | — | `1`, `0` | 시도 전체 성패(`1` 성공, `0` 실패) |
| `fail_category` | — | 아래 13개 값 중 하나 | `success = 1`이면 `none`, `success = 0`이면 실패 유형 |
| `duration_s` | s | 0 이상 실수 | 시도 소요 시간 |
| `guard_reject_count` | — | 0 이상 정수, 빈 칸 | 종류가 `reject`인 충돌 방지 사건 수(`SPEC-300 REQ-DUA-013`). 사건 기록을 확보하지 못했으면 빈 칸 |
| `guard_hold_count` | — | 0 이상 정수, 빈 칸 | 종류가 `hold`인 사건 수. 확보하지 못했으면 빈 칸 |
| `guard_stop_count` | — | 0 이상 정수, 빈 칸 | 종류가 `stop`인 사건 수. 확보하지 못했으면 빈 칸 |
| `max_temp_c` | °C | 실수, 빈 칸 | 모터 관측 최대 온도(`SPEC-200 REQ-MON-010`) |
| `max_load_pct` | % | 0 이상 실수, 빈 칸 | 팔로워 XL430 관측 최대 부하 크기 |
| `max_current_ma` | mA | 0 이상 실수, 빈 칸 | 팔로워 XL330 관측 최대 전류 크기 |
| `video_top` | — | `data_dir` 기준 상대 경로 | 위 카메라 영상 파일(실패 포함 전부 저장) |
| `video_side` | — | `data_dir` 기준 상대 경로, 빈 칸 | 옆 카메라 영상 파일 |
| `end_photo_top` | — | `data_dir` 기준 상대 경로, 빈 칸 | 시도 끝 위 카메라 사진(5단계 1번 필수, 3·4단계 선택) |
| `train_excluded` | — | `1` | 평가에 쓴 시도는 학습 데이터에 넣지 않는다는 표시 |
| `note` | — | 문자열, 빈 칸 | 메모 |

`fail_category`의 허용 값은 `none`과 다음 12개 실패 분류다(PLAN.md 4단계 3번, 1절).

| `fail_category` | 뜻 | 근거 |
|---|---|---|
| `grasp_miss` | 잡기 실패 | PLAN.md 4단계 3번 |
| `single_layer_grasp` | 한 겹만 잡음 | PLAN.md 4단계 3번 |
| `drop_in_transit` | 옮기다 놓침 | PLAN.md 4단계 3번 |
| `misaligned` | 어긋남 | PLAN.md 4단계 3번 |
| `drag_on_place` | 내려놓다 끌림 | PLAN.md 4단계 3번 |
| `trifold_unfold` | 3단 접기에서 풀림 | PLAN.md 4단계 3번 |
| `timeout` | 시간 초과(90 s 넘김) | PLAN.md 1절, 4단계 3번 |
| `guard_stop` | 충돌 방지가 팔을 세우거나 정지시킴 | PLAN.md 1절 |
| `motor_error` | 모터 과열·오류로 멈춤 | PLAN.md 1절 |
| `human_intervention` | 사람이 손댐 | PLAN.md 1절 |
| `out_of_mat` | 수건이 매트 밖으로 나감 | PLAN.md 1절 |
| `shape_or_unclear` | 겹 뒤집힘, 말려 올라감, 판정 불가 | PLAN.md 1절 |

- REQ-REC-007: 평가 기록의 모든 행은 `train_excluded = 1`이어야 한다. 평가에 쓴 시도는 어떤 라운드의 학습 데이터셋에도 넣지 않는다(PLAN.md 4단계 3번).
- REQ-REC-008: 4·5단계 평가와 5단계 2번의 `ood_pose`에서는 위 카메라 영상을 실패한 시도를 포함해 전부 `data_dir` 아래에 남기고 `video_top`에 상대 경로를 적는다. 5단계 1번의 30회 평가에서는 시도마다 끝난 모습을 위 카메라로 찍어 `end_photo_top`에 적는다(PLAN.md 4단계 3번, 5단계 1·2번). 발표용 카메라는 위·옆 카메라 화면 밖에 고정하고 조명을 바꾸지 않은 채 시연과 평가를 찍는다(PLAN.md 1단계 11번, 5절).

### 4.4 시연 누적 기록

- REQ-REC-009: 3단계 7번과 4단계 1·4번에서 시연을 녹화할 때마다 녹화 묶음당 한 줄을 `docs/demo_log.csv`에 적는다(PLAN.md 4단계 1번, 5절). 실패한 시연과 충돌 방지가 팔로워를 세운 시연은 저장하지 않고 버린 수와 사유에 적는다. `T1`의 시연은 `T2`에 섞지 않고 과제별로 따로 누적한다. `cum_demos`와 `cum_time_s`는 `task`별로 누적하며 `task_def_ver`가 바뀌어도 이어서 센다. `cum_time_s`는 ±0.001 s 안에서 맞으면 일치로 본다. `discarded_demos`가 0이면 `discard_reasons`는 `none`이고, 1 이상이면 `사유:건수` 쌍의 건수 합이 `discarded_demos`와 같다.

| 열 이름 | 단위 | 허용 값 | 내용 |
|---|---|---|---|
| `time` | ISO 8601 | 시간대 포함 시각 | 녹화 묶음 종료 시각 |
| `task_def_ver` | — | 문자열 | 사용한 `docs/task-definition.md` 버전 |
| `stage` | — | `3`, `4` | 계획 단계 |
| `task` | — | `T1`, `T2` | 과제 |
| `round` | — | 1 이상 정수 | 모델 라운드 번호 |
| `saved_demos` | — | 0 이상 정수 | 이 묶음에서 저장한 시연 수 |
| `discarded_demos` | — | 0 이상 정수 | 이 묶음에서 버린 시연 수 |
| `discard_reasons` | — | 문자열 | 버린 사유와 수(예: `guard_hold:2;grasp_miss:3`, 없으면 `none`) |
| `session_s` | s | 0 이상 실수 | 이 묶음의 녹화·정리에 쓴 시간 |
| `cum_demos` | — | 0 이상 정수 | 같은 `task`의 누적 저장 시연 수(이전 같은 `task` 행의 `cum_demos` + `saved_demos`) |
| `cum_time_s` | s | 0 이상 실수 | 같은 `task`의 누적 시연 시간(이전 같은 `task` 행의 `cum_time_s` + `session_s`) |
| `reject_only_demos` | — | 0 이상 정수, 빈 칸 | `saved_demos` 가운데 충돌 방지 사건이 거부뿐이었던 시연 수(`SPEC-300 REQ-DUA-014`). 사건 기록을 확보하지 못했으면 빈 칸 |
| `dataset_name` | — | 문자열 | 데이터셋 이름 |
| `note` | — | 문자열, 빈 칸 | 메모(집중 보완 구간, 수건 3장 번갈아 사용, 3단계 시간당 시연 수 등) |

### 4.5 모델 목록

- REQ-REC-010: 3단계 8번과 4단계 2번에서 학습을 마칠 때마다 라운드당 한 줄을 `eval/models.csv`에 적는다(PLAN.md 4단계 2번, 5절). 라운드마다 학습한 모델은 지우지 않고 남긴다. 모델과 함께 보관할 내용(정규화 통계, 관절·영상 순서, 영상 크기, 사용한 소프트웨어 버전, 카메라 설정) 자체는 `SPEC-300 4.7절`이 정한다.

| 열 이름 | 단위 | 허용 값 | 내용 |
|---|---|---|---|
| `time` | ISO 8601 | 시간대 포함 시각 | 학습 완료 시각 |
| `task_def_ver` | — | 문자열 | 사용한 `docs/task-definition.md` 버전 |
| `stage` | — | `3`, `4` | 계획 단계 |
| `task` | — | `T1`, `T2` | 과제 |
| `round` | — | 1 이상 정수 | 라운드 번호 |
| `model` | — | 파일 내 유일 문자열 | 모델 이름(예: `act_t2_r01`) |
| `policy_type` | — | 문자열 | 정책 종류(기본 `ACT`, 대안 시 `DiffusionPolicy`, `SmolVLA` 등) |
| `cameras` | — | 문자열 | 학습에 쓴 카메라 조합(예: `top+side`, `top`, `top+side+wrist`) |
| `train_demos` | — | 1 이상 정수 | 학습에 쓴 시연 수 |
| `steps` | — | 1 이상 정수 | 학습 step 수(ACT 출발값 `60000`) |
| `train_time_s` | s | 0 이상 실수 | 학습 시간 |
| `dataset_name` | — | 문자열 | 학습에 쓴 데이터셋 이름 |
| `hub_repo` | — | `<owner>/<repo>`, `local_only`, 빈 칸 | Hugging Face Hub 저장소 이름만(URL·토큰·절대 경로 금지) |
| `eval_file` | — | 저장소 상대 경로, 빈 칸 | 연결된 기본 조건 평가 결과 CSV 경로 |
| `note` | — | 문자열, 빈 칸 | 메모(batch·chunk 크기, 검증 분할, 3단계 1,000 step당 시간·GPU/RAM 사용량 등) |

### 4.6 판정 규칙

- REQ-REC-011: 판정은 1단계 11번에서 위 카메라로 찍은 기준 사진(다 갠 수건 자리에 바깥 틀 140 × 147.5 mm와 안쪽 틀 60 × 67.5 mm를 그린 판, 반 접기 맞출 모서리 옆과 3단 접기 목표선 X ±50 mm 옆에 둔 자)의 틀과 눈금을 위 카메라 영상에 겹쳐 보고 한다. 작업을 시작할 때마다 현재 위 카메라 화면을 기준 사진과 겹쳐 카메라가 움직였는지 확인하고, 움직였으면 기준 사진을 다시 찍는다.
- REQ-REC-012: 접기별 판정 프레임과 통과 기준은 아래 표를 따른다(PLAN.md 1절, 4단계 3번). 수치는 300 × 215 mm 수건(2026-12-05 정함)의 출발값이며 수건 실측 뒤 `docs/task-definition.md`에서 다시 정한다.

| 항목 | 재는 프레임 | 통과 기준 |
|---|---|---|
| `half_fold` (반 접기) | 두 그리퍼가 손을 펴고 수건에서 50 mm 이상 떨어진 첫 프레임 | 옮긴 변의 양 끝 모서리가 맞출 변의 대응 모서리에서 각각 평면 거리 15 mm 이내 |
| `trifold_left` (3단 접기 왼쪽) | 왼팔이 놓고 물러난 직후(오른쪽 자락이 덮기 전) 프레임 | 옮긴 왼쪽 옆 변이 목표선(X +50 mm)에서 15 mm 이내 |
| `trifold_right` (3단 접기 오른쪽) | 끝난 프레임 | 옮긴 오른쪽 옆 변이 목표선(X −50 mm)에서 15 mm 이내 |
| `final_shape` (다 갠 모양) | 끝난 프레임 | 위에서 본 수건이 매트 고정 좌표(3.5절 다 갠 수건 자리)의 바깥 틀(140 × 147.5 mm) 안에 들고 안쪽 틀(60 × 67.5 mm)을 덮으며, 겹이 뒤집히거나 말려 올라간 곳이 없음 |

- REQ-REC-013: 다음 중 하나라도 생기면 그 시도는 실패(`success = 0`)로 센다(PLAN.md 1절).
  1. 소요 시간이 90초를 넘는다(`timeout`).
  2. 수건이 매트 밖으로 나간다(`out_of_mat`).
  3. 사람이 손댄다(`human_intervention`).
  4. 충돌 방지가 팔을 세우거나 정지시킨다(`guard_hold_count > 0` 또는 `guard_stop_count > 0`, `guard_stop`).
  5. 모터 과열·오류로 멈춘다(`motor_error`).
  6. 판정이 분명하지 않다(`shape_or_unclear`).
- REQ-REC-014: 전체 성공(`success = 1`)은 `REQ-REC-013`의 실패 조건이 하나도 없고, `guard_hold_count`와 `guard_stop_count`가 빈 칸이 아닌 0이며, `T1`은 `half_fold = pass`(`trifold_left`, `trifold_right`, `final_shape`는 `na`), `T2`는 `half_fold`, `trifold_left`, `trifold_right`, `final_shape`가 모두 `pass`일 때만 인정한다. 충돌 방지 사건 기록을 확보하지 못한 시도는 세움·정지가 없었는지 판정할 수 없으므로 실패(`fail_category = shape_or_unclear`)로 적는다.
- REQ-REC-015: 앞 접기에서 실패하거나 중간에 멈춰 닿지 못한 뒤 접기는 `fail`이 아니라 `not_reached`(미도달)로 적는다(PLAN.md 4단계 3번). 앞 접기가 `fail`이면 정책이 뒤 동작을 이어 가더라도 바른 앞 상태에서 시작하지 못했으므로 뒤 접기는 모두 `not_reached`로 적는다. `T2`에서 순서 `half_fold` → `trifold_left` → `trifold_right` → `final_shape` 중 앞 단계가 `fail` 또는 `not_reached`이면 그 뒤 단계는 모두 `not_reached`여야 한다.

### 4.7 검증과 결과 요약

- REQ-REC-016: `scripts/eval_summary.py`는 다음 두 하위 명령을 제공한다.
  - `python3 scripts/eval_summary.py validate <CSV 파일...> [--kind <종류>] [--trials <경로>] [--models <경로>]`: 헤더 또는 `--kind` 옵션으로 CSV 종류를 판별해 `SPEC-000 REQ-SYS-009`·`REQ-SYS-010`과 4.2\~4.6절의 열 이름, 허용 값, 시각 형식, `not_reached` 순서, `train_excluded = 1`, `success`와 `fail_category`·`duration_s`·`guard_hold_count`·`guard_stop_count`의 일관성, `towel_trials_motors.csv`의 `trial_id` 참조, `eval/*.csv`의 `model` 참조, `demo_log.csv`의 과제별 누적을 검사한다. 교차 참조는 `--trials`, `--models`로 넘긴 파일을 쓰고, 생략하면 함께 넘긴 파일이나 대상 파일과 같은 폴더의 `towel_trials.csv`, `models.csv`를 찾는다. 참조할 파일을 찾지 못하면 오류다. 오류가 있으면 파일, 줄 번호, 열, 사유를 알리고 종료 코드 1로 끝난다.
  - `validate`는 다음 일관성도 검사한다. `T1`은 `trifold_left`, `trifold_right`, `final_shape`와 두 `trifold_*_err_mm`가 모두 `na`다. `T2`는 접기 네 열에 `na`를 쓰지 않는다. `success = 0`이면 `fail_category`가 `none`이 아니다. `fail_category = guard_stop`이면 `guard_hold_count`와 `guard_stop_count`의 합이 1 이상이다. `stage = 5`이고 `condition = default`이면 `end_photo_top`이 비어 있지 않다. `towel_trials_motors.csv`에서 `start_temp_c`와 `start_temp_time`, `end_temp_c`와 `end_temp_time`은 각각 함께 채우거나 함께 비운다. `demo_log.csv`에서 `reject_only_demos`가 비어 있지 않으면 `saved_demos` 이하여야 한다. `eval/*.csv`에서 `half_fold`가 `not_reached`이면 `edge_err_left_mm`·`edge_err_right_mm`가 `na`이고, `trifold_left`·`trifold_right`가 `not_reached`이면 해당 `trifold_*_err_mm`가 `na`다. 헤더만 있고 행이 없는 CSV는 오류다.
  - `validate`는 15 mm, 틀 치수처럼 수건을 잰 뒤 바뀌는 기준값을 코드에 고정해 접기 판정을 다시 하지 않는다. 열의 형식과 열 사이의 논리만 검사한다.
  - `python3 scripts/eval_summary.py summary <eval CSV 파일...> [--models <경로>]`: 먼저 `validate`를 통과한 평가 기록 파일만 집계한다.
- REQ-REC-017: `summary`는 `(stage, task, round, model, condition, task_def_ver)` 묶음마다 따로 집계한다. 서로 다른 `condition`(예: 5단계 1번 `default` 30회와 5단계 2번 `ood_pose`, `new_towel`, `lighting` 각 10회)이나 다른 `task_def_ver`를 합쳐 성공률을 계산하지 않는다(PLAN.md 5단계 2번).
- REQ-REC-018: `summary`는 각 묶음에서 다음 지표를 계산해 표로 출력한다(PLAN.md 5단계 3번).
  1. 전체 시도 수 `n`, 성공 수 `k`, 성공률 `k / n`(`n = 0`이면 `na`)
  2. 95% Wilson 신뢰구간(`z = 1.959963984540054`, `n = 0`이면 `[0.0, 1.0]`). 예: `21/30` → 성공률 `70.0%`, 95% Wilson 구간 `52.1\~83.3%`(`0.5212\~0.8334`); `14/20` → `70.0%`, `48.1\~85.5%`(`0.4810\~0.8545`)
  3. 접기별 통과율(`half_fold`, `trifold_left`, `trifold_right`, `final_shape`): 분자는 `pass` 수, 분모는 그 접기에 닿은 시도 수(`pass` + `fail`). `not_reached`와 `na`는 분모에서 빼고, 닿은 시도 수와 `not_reached` 수를 함께 출력한다. 분모가 0이면 `na`다.
  4. 양 끝의 평균 어긋남(mm): 측정된 `edge_err_left_mm`, `edge_err_right_mm`(빈 칸과 `na` 제외)의 산술 평균
  5. 평균 소요 시간(s): 전체 시도의 `duration_s` 평균과 성공 시도만의 평균 소요 시간. 성공 시도가 없거나 잰 어긋남 값이 없으면 그 평균은 `na`
  6. 실패 유형 수: `success = 0`인 시도의 `fail_category`별 개수
- REQ-REC-019: `summary`는 관문 기준 충족 여부를 함께 출력한다.
  - 4단계 다음 과제 진입 기준: `stage = 4`, `condition = default`에서 `n = 20`이고 `k ≥ 14`(70%)이면 충족(PLAN.md 4단계).
  - 5단계 최종 평가 기준: `stage = 5`, `condition = default`에서 `n = 30`이고 `k ≥ 21`(70%)이면 충족(PLAN.md 1절, 5단계).
  - 5단계 2번 조건(`ood_pose`, `new_towel`, `lighting`)은 조건별 `n = 10` 여부만 표시하고 최종 30회 판정에 섞지 않는다.
  - `stage = 3`의 평가(3단계 9번)는 관문이 없으므로 관문 판정을 `na`로 낸다.

## 5. 시간 제약

| 항목 | 값 | 근거 |
|---|---|---|
| 기본 목표 평가 1회 제한 시간 | 90 s | PLAN.md 1절 |
| 2단계 사람 리더 전체 순서 제한 시간 | 60 s 이내 | PLAN.md 2단계 완료 기준 |
| `scripts/eval_summary.py` 실행 | 오프라인(실시간 제어 루프 밖) | — |
| 기록 시각 기준 | 팔이 연결된 PC의 시계(ISO 8601 + 시간대) | SPEC-000 5절 |

## 6. 실패 모드와 응답

| 상황 | 응답 |
|---|---|
| CSV 열 누락, 열 이름 오기, 허용 값 위반, 시각 형식 오류 | `validate`가 파일, 줄 번호, 열, 사유를 출력하고 종료 코드 1로 끝난다 |
| `not_reached` 순서 위반(앞 접기 `fail`·`not_reached` 뒤에 `pass`·`fail`) | 검증 오류로 보고하고 종료 코드 1로 끝난다 |
| 일관성 위반(`success = 1`인데 `fail_category ≠ none`, `duration_s > 90`, `guard_hold_count`나 `guard_stop_count`가 빈 칸이거나 0보다 큼, 또는 필수 접기가 `pass` 아님) | 검증 오류로 보고하고 종료 코드 1로 끝난다 |
| `train_excluded ≠ 1` | 검증 오류로 보고하고 종료 코드 1로 끝난다 |
| `docs/towel_trials_motors.csv`의 `trial_id`가 `docs/towel_trials.csv`에 없음 | 검증 오류로 보고하고 종료 코드 1로 끝난다 |
| 기록 파일에 절대 경로, 호스트 이름, URL, 토큰이 들어감 | 검증 오류로 보고하고 종료 코드 1로 끝난다(`SPEC-000 REQ-SYS-009`) |
| `summary` 입력에 서로 다른 `condition` 또는 `task_def_ver`가 섞여 있음 | 합산하지 않고 묶음별로 분리해 출력한다 |
| 위 카메라 영상으로 판정이 분명하지 않음 | 실패(`success = 0`, `fail_category = shape_or_unclear`)로 기록한다 |
| 작업 시작 시 위 카메라 화면이 기준 사진과 어긋남 | 시연·평가를 시작하지 않고 카메라 고정 상태를 확인한 뒤 기준 사진을 다시 찍는다 |

## 7. 성공 판정

- 2단계 완료 기준(PLAN.md 2단계): 사람 리더로 한 반 접기 20회 중 16회 이상(양 끝 어긋남 15 mm 이내), 전체 순서 10회 중 8회 이상(1절 기준, 60초 이내), 6번 동안 모든 모터 60 °C 아래·오류 없음, `docs/task-definition.md`와 기준 사진 10장이 저장소에 있다.
- 3단계 기록 완료 기준(PLAN.md 3단계): T1 첫 평가 20회의 접기 구간별 결과와 녹화·정리·학습·평가·전환 시간 기록이 저장소에 있다.
- 4단계 관문(PLAN.md 4단계): 과제별 20회 평가(`condition = default`)에서 14회 이상 성공했다.
- 5단계 완료 기준(PLAN.md 1절, 5단계): 최종 30회 연속 평가(`condition = default`)에서 21회 이상 성공(70%, 95% Wilson 구간 약 52.1\~83.3%)하거나, 미달이면 원인과 도달한 수준을 수치로 기록했다. 5단계 2번 세 조건 각 10회를 따로 기록했다.
- 저장소의 모든 기록 CSV(`docs/templates/` 양식 제외)가 `scripts/eval_summary.py validate`와 `SPEC-000 TC-SYS-010-01`을 통과한다.

## 8. 검증 방법

| TC | 수준 | 내용 | 기대 |
|---|---|---|---|
| TC-REC-001-01 | R | 2단계 8번 완료 뒤 `docs/task-definition.md`와 `docs/reference/` 사진을 점검한다 | `REQ-REC-001`의 12개 항목과 기준 사진·성패 기준 사진 10장의 상대 경로가 모두 있다 |
| TC-REC-002-01 | U | `docs/demo_log.csv`, `eval/models.csv`, `eval/*.csv` 예시에 `task_def_ver`가 모두 채워진 파일과 한 행이 빈 칸인 파일을 `validate`에 넣는다 | 모두 채워진 파일은 종료 코드 0, 빈 칸이 있는 파일은 줄·열·사유를 출력하고 종료 코드 1 |
| TC-REC-003-01 | U | `docs/towel_trials.csv` 예시(내려놓기 30회, 던지기 `C1`·`C2`·`C3`, 잡기, 반 접기, 3단 접기, 전체 순서)와 열 누락·잘못된 `landing_class`·잘못된 시각 예시를 `validate`에 넣는다 | 정상 예시는 종료 코드 0, 오류 예시는 줄·열·사유를 출력하고 종료 코드 1 |
| TC-REC-003-02 | R | 2단계 실물 측정을 마치고 `docs/towel_trials.csv`와 `docs/towel_trials_motors.csv`에 `validate`를 실행한다 | 오류 없이 종료 코드 0 |
| TC-REC-004-01 | U | `SPEC-200 REQ-MON-010` 형식으로 만든 `docs/towel_trials_motors.csv` 정상 행(XL430·XL330·리더)과 열 누락·음수 `max_load_pct`·음수 `error_periods` 행을 `validate`에 넣는다 | 정상 행은 종료 코드 0, 형식·범위 위반 행은 줄·열·사유를 출력하고 종료 코드 1 |
| TC-REC-005-01 | U | `docs/towel_trials_motors.csv` 예시에서 없는 `trial_id`, 중복 `(trial_id, set, arm, joint)`, XL430 행에 `max_current_ma` 숫자 기입을 넣는다 | 모두 검증 실패(종료 코드 1) |
| TC-REC-006-01 | U | `eval/*.csv` 예시에서 `train_excluded = 0`, `success = 1`과 `guard_hold_count = 1`, `success = 1`과 `duration_s = 91`, `video_top`에 절대 경로 기입을 넣는다 | 모두 검증 실패(종료 코드 1) |
| TC-REC-006-02 | R | 4단계 라운드별 `docs/demo_log.csv`, `eval/models.csv`, 20회 평가 `eval/*.csv`를 적고 `validate`·`summary`를 실행한다 | 오류 없이 종료 코드 0, 관문 판정과 실패 유형 표가 나온다 |
| TC-REC-007-01 | U | `eval/*.csv` 예시에서 `train_excluded`가 `1`, `0`, 빈 칸, `na`인 행을 각각 `validate`에 넣는다 | `1`인 행만 종료 코드 0이고, `0`, 빈 칸, `na`는 모두 오류를 출력하고 종료 코드 1 |
| TC-REC-008-01 | R | 4단계 20회 평가와 5단계 1·2번 평가 뒤 `eval/*.csv`의 `video_top`·`end_photo_top` 경로가 `data_dir` 아래 실제 파일과 맞는지, 발표용 카메라가 위·옆 영상 밖에 있는지 확인한다 | 실패 시도를 포함해 위 카메라 영상이 모두 있고, 5단계 1번은 끝 사진 30장이 모두 있으며, 위·옆 영상에 발표용 카메라가 보이지 않는다 |
| TC-REC-009-01 | U | `docs/demo_log.csv`와 `eval/models.csv` 예시에서 `T1`·`T2` 누적 불일치, `hub_repo`에 URL 기입을 넣는다 | 오류 예시는 종료 코드 1, 정상 예시는 종료 코드 0 |
| TC-REC-010-01 | U | `eval/models.csv` 예시에서 정상 행(`owner/repo`, `local_only`, 빈 칸)과 중복 `model`, `steps = 0`, `hub_repo`에 URL·절대 경로를 넣은 행을 `validate`에 넣는다 | 정상 행은 종료 코드 0, 중복·범위 위반·금지 형식 행은 줄·열·사유를 출력하고 종료 코드 1 |
| TC-REC-011-01 | R | 작업 시작 전 지금 위 카메라 화면을 `docs/reference/` 기준 사진과 겹쳐 카메라가 움직였는지 확인하고, 평가 영상에 틀과 눈금을 겹쳐 본다 | 카메라가 움직이지 않았음을 확인했거나 움직였을 때 기준 사진을 다시 찍었다. 영상 위에서 140 × 140 mm·60 × 60 mm 틀과 목표선 눈금이 구분된다 |
| TC-REC-012-01 | R | 실제 평가 영상과 `docs/reference/`의 성공·실패 기준 사진 10장을 놓고 `half_fold`, `trifold_left`, `trifold_right`, `final_shape`를 정해진 프레임에서 기준 사진의 틀·눈금과 겹쳐 판정한다 | 네 항목 모두 정해진 프레임에서 15 mm, 틀 치수, 겹 뒤집힘 기준으로 일관되게 통과·실패가 기록된다 |
| TC-REC-013-01 | U | `eval/*.csv` 예시에서 `duration_s = 90.1`, `guard_hold_count = 1`, `guard_stop_count = 1`에 각각 `success = 1`을 넣은 행과, 즉시 실패 분류 6가지(`timeout`, `out_of_mat`, `human_intervention`, `guard_stop`, `motor_error`, `shape_or_unclear`)로 `success = 0`을 적은 행을 `validate`에 넣는다 | 실패 조건이 있는데 `success = 1`인 행은 모두 종료 코드 1, 6가지 분류로 `success = 0`을 적은 행은 종료 코드 0 |
| TC-REC-014-01 | U | `T1`에서 `half_fold = pass`·뒤 셋 `na`·`success = 1`인 정상 행과 `trifold_left = pass`인 오류 행, `T2`에서 넷 모두 `pass`·`success = 1`인 정상 행과 `final_shape = fail`·`success = 1`인 오류 행, `T2`에서 `trifold_right = na`인 행을 `validate`에 넣는다 | 정상 행만 종료 코드 0이고, 과제별 필수 접기 조건을 어긴 행은 종료 코드 1 |
| TC-REC-015-01 | U | `eval/*.csv`에서 `half_fold = fail` 뒤에 `trifold_left = pass` 또는 `trifold_left = fail`인 행을 넣는다 | 검증 실패(종료 코드 1). 뒤 접기를 `not_reached`로 채운 행은 통과(종료 코드 0) |
| TC-REC-016-01 | U | `validate`를 헤더 자동 판별과 `--kind` 지정으로 실행하고, `--models` 없이 `models.csv`가 없는 폴더의 `eval/*.csv`, 헤더만 있는 CSV, `success = 0`·`fail_category = none`인 행, `stage = 5`·`default`인데 `end_photo_top`이 빈 행을 넣는다. 오류가 있는 `eval/*.csv`를 `summary`에 넘긴다 | 유효 파일은 종료 코드 0. 나머지는 파일·줄 번호·열·사유를 출력하고 종료 코드 1. `summary`는 집계 없이 종료 코드 1 |
| TC-REC-017-01 | U | `default` 30회와 `ood_pose` 10회(또는 서로 다른 `task_def_ver`)를 함께 `summary`에 넣는다 | 합산하지 않고 묶음별로 따로 출력한다 |
| TC-REC-018-01 | U | 95% Wilson 구간 함수에 `21/30`, `14/20`, `0/20`, `30/30`, `0/0`을 넣는다 | 각각 `[0.5212, 0.8334]`, `[0.4810, 0.8545]`, `[0.0000, 0.1611]`, `[0.8865, 1.0000]`, `[0.0000, 1.0000]`(`±1e-4` 이내) |
| TC-REC-018-02 | U | `T2` 10회 예시(`half_fold` pass 8·fail 2, `trifold_left` pass 6·fail 2·not_reached 2, `trifold_right` pass 5·fail 1·not_reached 4, `final_shape` pass 5·not_reached 5)를 `summary`에 넣는다 | 접기별 통과율이 각각 `8/10`, `6/8`, `5/6`, `5/5`로 나오고, 양 끝 평균 어긋남·평균 소요 시간·실패 유형 수가 기대값과 같다 |
| TC-REC-019-01 | U | `summary`에 4단계 `13/20`과 `14/20`, 5단계 `20/30`과 `21/30`을 넣는다 | 각각 미달과 충족이 맞게 판정된다 |
| TC-REC-019-02 | R | 5단계 1번 30회 연속 평가(시도 끝 위 카메라 사진 포함)와 5단계 2번 세 조건 각 10회를 위 카메라 기준 사진 겹쳐 보기로 판정·기록한 뒤 `validate`·`summary`를 실행한다 | 조건별 분리 요약 표, 30회 성공률과 95% Wilson 구간, 실패 유형 표가 나온다 |

## 9. 미결 사항

- 수건 실측 뒤 다시 잡을 판정 틀 치수(140 × 147.5 mm, 60 × 67.5 mm)와 허용 오차(15 mm)·목표선 좌표(X ±50 mm). 미정(2단계 1·8번).
- 시작 배치 허용 범위(중심 위치 X·Y, 긴 변 각도)와 내려놓는 높이. 미정(2단계 2·8번).
- 에피소드 시작 자세·끝 자세의 관절 값과 시도당 온도 상승에 따른 쉬는 주기. 미정(2단계 6·8번).
- 성공·실패 기준 사진 10장의 구체적 사례 구성. 미정(2단계 8번).
- 판정 자동화를 위한 위 카메라 영상의 매트 평면 변환. 미정(1단계 11번).
- 7단계(도전 목표 C0\~C3)의 상태 정규화 기록·판정 규칙은 `SPEC-700`에서 정한다.
