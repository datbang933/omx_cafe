"""Unit tests for scripts/eval_summary.py and docs/templates/*.csv."""

from __future__ import annotations

import csv
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS_DIR = REPO_ROOT / 'scripts'
SCRIPT_PATH = SCRIPTS_DIR / 'eval_summary.py'
TEMPLATES_DIR = REPO_ROOT / 'docs' / 'templates'

sys.path.insert(0, str(SCRIPTS_DIR))

import eval_summary as es  # noqa: E402


def _write_csv(path: Path, header: list[str], rows: list[list[str]]) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)
    return path


def _run_cli(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(SCRIPT_PATH), *args],
        capture_output=True,
        text=True,
        check=False,
    )


def _trial_row(**overrides: str) -> list[str]:
    data = {
        'trial_id': 's2-001',
        'time': '2026-12-04T15:00:00+09:00',
        'towel': 'towel_a',
        'mat': 'fleece',
        'grasp_method': 'top_pinch',
        'action': 'half_fold',
        'success': '1',
        'edge_err_left_mm': '8.5',
        'edge_err_right_mm': '10.2',
        'drag_mm': '1.0',
        'duration_s': '14.5',
        'prep_s': '12.0',
        'center_dx_mm': 'na',
        'center_dy_mm': 'na',
        'angle_err_deg': 'na',
        'fold_or_wrinkle': 'na',
        'landing_class': 'na',
        'max_temp_c': '41.5',
        'max_load_pct': '35.0',
        'max_current_ma': '210.0',
        'error': 'none',
        'video_file': 'videos/s2-001.mp4',
        'note': '',
    }
    data.update(overrides)
    return [data[col] for col in es.schema_headers('towel_trials')]


def _motor_row(**overrides: str) -> list[str]:
    data = {
        'trial_id': 's2-001',
        'set': 'left',
        'arm': 'follower',
        'joint': 'joint1',
        'start_temp_c': '32.0',
        'start_temp_time': '2026-12-04T15:00:00+09:00',
        'end_temp_c': '34.5',
        'end_temp_time': '2026-12-04T15:00:20+09:00',
        'max_temp_c': '35.0',
        'max_load_pct': '42.3',
        'max_current_ma': 'na',
        'min_voltage_v': '11.8',
        'error_periods': '0',
    }
    data.update(overrides)
    return [data[col] for col in es.schema_headers('towel_trials_motors')]


def _demo_row(**overrides: str) -> list[str]:
    data = {
        'time': '2026-12-04T16:00:00+09:00',
        'task_def_ver': 'v1.0',
        'stage': '3',
        'task': 'T1',
        'round': '1',
        'saved_demos': '10',
        'discarded_demos': '0',
        'discard_reasons': 'none',
        'session_s': '600.0',
        'cum_demos': '10',
        'cum_time_s': '600.0',
        'reject_only_demos': '1',
        'dataset_name': 't1_r01',
        'note': '',
    }
    data.update(overrides)
    return [data[col] for col in es.schema_headers('demo_log')]


def _model_row(**overrides: str) -> list[str]:
    data = {
        'time': '2026-12-04T17:00:00+09:00',
        'task_def_ver': 'v1.0',
        'stage': '4',
        'task': 'T2',
        'round': '1',
        'model': 'act_t2_r01',
        'policy_type': 'ACT',
        'cameras': 'top+side',
        'train_demos': '100',
        'steps': '60000',
        'train_time_s': '1800.0',
        'dataset_name': 't2_r01',
        'hub_repo': 'local_only',
        'eval_file': 'eval/4-T2-r1-default-2026-12-04.csv',
        'note': '',
    }
    data.update(overrides)
    return [data[col] for col in es.schema_headers('models')]


def _eval_row(**overrides: str) -> list[str]:
    data = {
        'trial_id': '001',
        'time': '2026-12-04T18:00:00+09:00',
        'task_def_ver': 'v1.0',
        'stage': '4',
        'task': 'T2',
        'round': '1',
        'model': 'act_t2_r01',
        'towel': 'towel_a',
        'condition': 'default',
        'start_dx_mm': '2.0',
        'start_dy_mm': '-1.5',
        'start_dtheta_deg': '1.0',
        'half_fold': 'pass',
        'trifold_left': 'pass',
        'trifold_right': 'pass',
        'final_shape': 'pass',
        'edge_err_left_mm': '5.0',
        'edge_err_right_mm': '6.0',
        'trifold_left_err_mm': '4.0',
        'trifold_right_err_mm': '5.0',
        'success': '1',
        'fail_category': 'none',
        'duration_s': '35.0',
        'guard_reject_count': '0',
        'guard_hold_count': '0',
        'guard_stop_count': '0',
        'max_temp_c': '43.0',
        'max_load_pct': '38.0',
        'max_current_ma': '220.0',
        'video_top': 'eval/r1/001_top.mp4',
        'video_side': 'eval/r1/001_side.mp4',
        'end_photo_top': 'eval/r1/001_end.jpg',
        'train_excluded': '1',
        'note': '',
    }
    data.update(overrides)
    return [data[col] for col in es.schema_headers('eval')]


def test_templates_match_schema_headers(tmp_path: Path) -> None:
    """Template CSV headers in docs/templates/ match SCHEMAS and contain no data rows."""
    if not TEMPLATES_DIR.is_dir():
        pytest.skip('no docs/templates (a copy without docs)')
    expected_files = {
        'towel_trials.csv': 'towel_trials',
        'towel_trials_motors.csv': 'towel_trials_motors',
        'demo_log.csv': 'demo_log',
        'models.csv': 'models',
        'eval.csv': 'eval',
    }
    for filename, kind in expected_files.items():
        tmpl_path = TEMPLATES_DIR / filename
        assert tmpl_path.is_file(), f'Missing template: {tmpl_path}'
        with tmpl_path.open('r', encoding='utf-8', newline='') as f:
            rows = list(csv.reader(f))
        assert len(rows) == 1, f'Template must contain header only: {tmpl_path}'
        assert rows[0] == es.schema_headers(kind)

        copy_path = tmp_path / filename
        copy_path.write_text(tmpl_path.read_text(encoding='utf-8'), encoding='utf-8')
        res = _run_cli('validate', str(copy_path))
        assert res.returncode == 1
        assert ':1: rows:' in res.stdout


def test_tc_rec_002_01_task_def_ver_required(tmp_path: Path) -> None:
    """TC-REC-002-01: task_def_ver must be non-empty in demo_log, models, and eval CSVs."""
    demo_ok = _write_csv(tmp_path / 'demo_ok.csv', es.schema_headers('demo_log'), [_demo_row()])
    models_ok = _write_csv(tmp_path / 'models.csv', es.schema_headers('models'), [_model_row()])
    eval_ok = _write_csv(tmp_path / 'eval_ok.csv', es.schema_headers('eval'), [_eval_row()])

    res_ok = _run_cli('validate', str(demo_ok), str(models_ok), str(eval_ok))
    assert res_ok.returncode == 0, res_ok.stdout

    demo_bad = _write_csv(tmp_path / 'demo_bad.csv', es.schema_headers('demo_log'), [_demo_row(task_def_ver='')])
    models_bad = _write_csv(
        tmp_path / 'models_bad.csv', es.schema_headers('models'), [_model_row(task_def_ver='')]
    )
    eval_bad = _write_csv(tmp_path / 'eval_bad.csv', es.schema_headers('eval'), [_eval_row(task_def_ver='')])

    for bad in (demo_bad, models_bad):
        res = _run_cli('validate', str(bad))
        assert res.returncode == 1
        assert ':2: task_def_ver:' in res.stdout

    res_eval_bad = _run_cli('validate', str(eval_bad), '--models', str(models_ok))
    assert res_eval_bad.returncode == 1
    assert ':2: task_def_ver:' in res_eval_bad.stdout


def test_tc_rec_003_01_towel_trials_validation(tmp_path: Path) -> None:
    """TC-REC-003-01: Validate towel_trials.csv for all stage-2 actions and error cases."""
    rows: list[list[str]] = []
    idx = 1
    for _ in range(30):
        rows.append(
            _trial_row(
                trial_id=f's2-{idx:03d}',
                grasp_method='na',
                action='place_drop',
                success='na',
                edge_err_left_mm='na',
                edge_err_right_mm='na',
                drag_mm='na',
                duration_s='na',
                prep_s='na',
                center_dx_mm='1.5',
                center_dy_mm='-2.0',
                angle_err_deg='3.0',
                fold_or_wrinkle='0',
                landing_class='na',
                max_temp_c='na',
                max_load_pct='na',
                max_current_ma='na',
                video_file='na',
            )
        )
        idx += 1
    for cls in ('C1', 'C2', 'C3'):
        rows.append(
            _trial_row(
                trial_id=f's2-{idx:03d}',
                grasp_method='na',
                action='toss_drop',
                success='na',
                edge_err_left_mm='na',
                edge_err_right_mm='na',
                drag_mm='na',
                center_dx_mm='4.0',
                center_dy_mm='5.0',
                angle_err_deg='12.0',
                fold_or_wrinkle='na',
                landing_class=cls,
                max_temp_c='na',
                max_load_pct='na',
                max_current_ma='na',
                video_file='',
            )
        )
        idx += 1
    for act in ('hand_drag', 'grasp_lift', 'half_fold', 'trifold', 'full_fold'):
        rows.append(
            _trial_row(
                trial_id=f's2-{idx:03d}',
                grasp_method='hand' if act == 'hand_drag' else 'top_pinch_pad',
                action=act,
                success='1',
            )
        )
        idx += 1

    ok_path = _write_csv(tmp_path / 'towel_trials.csv', es.schema_headers('towel_trials'), rows)
    res_ok = _run_cli('validate', str(ok_path))
    assert res_ok.returncode == 0, res_ok.stdout

    missing_hdr = es.schema_headers('towel_trials')[:-1]
    bad_missing = _write_csv(
        tmp_path / 'bad_missing.csv', missing_hdr, [_trial_row()[:-1]]
    )
    res_missing = _run_cli('validate', str(bad_missing))
    assert res_missing.returncode == 1
    assert ':1: note:' in res_missing.stdout

    bad_landing = _write_csv(
        tmp_path / 'bad_landing.csv',
        es.schema_headers('towel_trials'),
        [_trial_row(landing_class='C4')],
    )
    res_landing = _run_cli('validate', str(bad_landing))
    assert res_landing.returncode == 1
    assert ':2: landing_class:' in res_landing.stdout

    bad_time = _write_csv(
        tmp_path / 'bad_time.csv',
        es.schema_headers('towel_trials'),
        [_trial_row(time='2026-12-04 15:00:00')],
    )
    res_time = _run_cli('validate', str(bad_time))
    assert res_time.returncode == 1
    assert ':2: time:' in res_time.stdout

    bad_public = _write_csv(
        tmp_path / 'bad_public.csv',
        es.schema_headers('towel_trials'),
        [
            _trial_row(trial_id='s2-001', video_file='/' + 'ho' + 'me/user/a.mp4'),
            _trial_row(trial_id='s2-002', note='192.' + '168.1.50'),
        ],
    )
    res_pub = _run_cli('validate', str(bad_public))
    assert res_pub.returncode == 1
    assert ':2: video_file:' in res_pub.stdout
    assert ':3: note:' in res_pub.stdout


def test_tc_rec_004_01_towel_trials_motors_format_and_range(tmp_path: Path) -> None:
    """TC-REC-004-01: Validate towel_trials_motors.csv format and range rules."""
    trials_path = _write_csv(tmp_path / 'towel_trials.csv', es.schema_headers('towel_trials'), [_trial_row()])
    ok_rows = [
        _motor_row(joint='joint1', max_load_pct='45.0', max_current_ma='na'),
        _motor_row(joint='joint4', max_load_pct='na', max_current_ma='310.5'),
        _motor_row(arm='leader', joint='joint2', max_load_pct='na', max_current_ma='na', error_periods='0'),
        _motor_row(
            joint='joint2',
            start_temp_c='',
            start_temp_time='',
            end_temp_c='',
            end_temp_time='',
            max_temp_c='',
            max_load_pct='',
            min_voltage_v='',
        ),
    ]
    motors_ok = _write_csv(tmp_path / 'towel_trials_motors.csv', es.schema_headers('towel_trials_motors'), ok_rows)
    res_ok = _run_cli('validate', str(motors_ok), '--trials', str(trials_path))
    assert res_ok.returncode == 0, res_ok.stdout

    bad_missing = _write_csv(
        tmp_path / 'motors_missing.csv',
        es.schema_headers('towel_trials_motors')[:-1],
        [_motor_row()[:-1]],
    )
    res_missing = _run_cli('validate', str(bad_missing), '--trials', str(trials_path))
    assert res_missing.returncode == 1
    assert ':1: error_periods:' in res_missing.stdout

    bad_neg = _write_csv(
        tmp_path / 'motors_neg.csv',
        es.schema_headers('towel_trials_motors'),
        [
            _motor_row(joint='joint1', max_load_pct='-1.0'),
            _motor_row(joint='joint2', error_periods='-2'),
            _motor_row(joint='joint3', start_temp_c='31.0', start_temp_time=''),
        ],
    )
    res_neg = _run_cli('validate', str(bad_neg), '--trials', str(trials_path))
    assert res_neg.returncode == 1
    assert ':2: max_load_pct:' in res_neg.stdout
    assert ':3: error_periods:' in res_neg.stdout
    assert ':4: start_temp_time:' in res_neg.stdout


def test_tc_rec_005_01_towel_trials_motors_refs_and_motor_type(tmp_path: Path) -> None:
    """TC-REC-005-01: Reject unknown trial_id, duplicate keys, and wrong XL430/XL330/leader fields."""
    trials_path = _write_csv(tmp_path / 'towel_trials.csv', es.schema_headers('towel_trials'), [_trial_row()])
    motors_bad = _write_csv(
        tmp_path / 'towel_trials_motors.csv',
        es.schema_headers('towel_trials_motors'),
        [
            _motor_row(trial_id='s2-999', joint='joint1'),
            _motor_row(trial_id='s2-001', joint='joint1'),
            _motor_row(trial_id='s2-001', joint='joint1'),
            _motor_row(trial_id='s2-001', joint='joint2', max_load_pct='20.0', max_current_ma='150.0'),
            _motor_row(trial_id='s2-001', joint='joint4', max_load_pct='10.0', max_current_ma='200.0'),
            _motor_row(trial_id='s2-001', arm='leader', joint='joint1', max_load_pct='5.0', max_current_ma='na'),
        ],
    )
    res = _run_cli('validate', str(motors_bad), '--trials', str(trials_path))
    assert res.returncode == 1
    assert ':2: trial_id:' in res.stdout
    assert ':4: joint:' in res.stdout
    assert ':5: max_current_ma:' in res.stdout
    assert ':6: max_load_pct:' in res.stdout
    assert ':7: max_load_pct:' in res.stdout


def test_tc_rec_006_01_eval_basic_invariants(tmp_path: Path) -> None:
    """TC-REC-006-01: Reject train_excluded=0, guard_hold_count=1 with success=1, duration>90 with success=1, and absolute video_top."""
    models_path = _write_csv(tmp_path / 'models.csv', es.schema_headers('models'), [_model_row()])
    eval_bad = _write_csv(
        tmp_path / 'eval_bad.csv',
        es.schema_headers('eval'),
        [
            _eval_row(trial_id='001', train_excluded='0'),
            _eval_row(trial_id='002', success='1', guard_hold_count='1'),
            _eval_row(trial_id='003', success='1', duration_s='91'),
            _eval_row(trial_id='004', video_top='/' + 'ho' + 'me/omx/v.mp4'),
        ],
    )
    res = _run_cli('validate', str(eval_bad), '--models', str(models_path))
    assert res.returncode == 1
    assert ':2: train_excluded:' in res.stdout
    assert ':3: guard_hold_count:' in res.stdout
    assert ':4: duration_s:' in res.stdout
    assert ':5: video_top:' in res.stdout


def test_tc_rec_007_01_eval_train_excluded(tmp_path: Path) -> None:
    """TC-REC-007-01: Only train_excluded=1 passes; 0, empty, and na fail."""
    models_path = _write_csv(tmp_path / 'models.csv', es.schema_headers('models'), [_model_row()])
    ok_file = _write_csv(tmp_path / 'ok.csv', es.schema_headers('eval'), [_eval_row(train_excluded='1')])
    assert _run_cli('validate', str(ok_file), '--models', str(models_path)).returncode == 0

    for bad_val in ('0', '', 'na'):
        bad_file = _write_csv(
            tmp_path / f'bad_{bad_val or "empty"}.csv',
            es.schema_headers('eval'),
            [_eval_row(train_excluded=bad_val)],
        )
        res = _run_cli('validate', str(bad_file), '--models', str(models_path))
        assert res.returncode == 1
        assert ':2: train_excluded:' in res.stdout


def test_tc_rec_009_01_demo_log_cumulative_and_models_url(tmp_path: Path) -> None:
    """TC-REC-009-01: Separate T1/T2 cumulative checks in demo_log.csv and URL rejection in models.csv."""
    demo_ok = _write_csv(
        tmp_path / 'demo_ok.csv',
        es.schema_headers('demo_log'),
        [
            _demo_row(task='T1', saved_demos='20', session_s='100.0', cum_demos='20', cum_time_s='100.0'),
            _demo_row(
                task='T2',
                stage='4',
                saved_demos='15',
                discarded_demos='3',
                discard_reasons='guard_hold:1;grasp_miss:2',
                session_s='200.5',
                cum_demos='15',
                cum_time_s='200.5',
                reject_only_demos='2',
            ),
            _demo_row(
                task='T1',
                task_def_ver='v1.1',
                saved_demos='30',
                session_s='150.0005',
                cum_demos='50',
                cum_time_s='250.0',
            ),
        ],
    )
    assert _run_cli('validate', str(demo_ok)).returncode == 0

    demo_bad = _write_csv(
        tmp_path / 'demo_bad.csv',
        es.schema_headers('demo_log'),
        [
            _demo_row(task='T1', saved_demos='20', session_s='100.0', cum_demos='20', cum_time_s='100.0'),
            _demo_row(task='T2', saved_demos='10', session_s='50.0', cum_demos='30', cum_time_s='150.0'),
            _demo_row(
                task='T1',
                saved_demos='5',
                discarded_demos='2',
                discard_reasons='grasp_miss:1',
                session_s='20.0',
                cum_demos='25',
                cum_time_s='120.5',
                reject_only_demos='6',
            ),
        ],
    )
    res_demo = _run_cli('validate', str(demo_bad))
    assert res_demo.returncode == 1
    assert ':3: cum_demos:' in res_demo.stdout
    assert ':3: cum_time_s:' in res_demo.stdout
    assert ':4: discard_reasons:' in res_demo.stdout
    assert ':4: reject_only_demos:' in res_demo.stdout
    assert ':4: cum_time_s:' in res_demo.stdout

    models_url = _write_csv(
        tmp_path / 'models_url.csv',
        es.schema_headers('models'),
        [_model_row(hub_repo='https://' + 'huggingface.co/org/repo')],
    )
    res_url = _run_cli('validate', str(models_url))
    assert res_url.returncode == 1
    assert ':2: hub_repo:' in res_url.stdout


def test_tc_rec_010_01_models_validation(tmp_path: Path) -> None:
    """TC-REC-010-01: Validate models.csv hub_repo forms, unique model, positive steps, and forbidden paths."""
    models_ok = _write_csv(
        tmp_path / 'models_ok.csv',
        es.schema_headers('models'),
        [
            _model_row(model='act_r01', hub_repo='org/omx-t2'),
            _model_row(model='act_r02', round='2', hub_repo='local_only'),
            _model_row(model='act_r03', round='3', hub_repo=''),
        ],
    )
    res_ok = _run_cli('validate', str(models_ok))
    assert res_ok.returncode == 0, res_ok.stdout

    models_bad = _write_csv(
        tmp_path / 'models_bad.csv',
        es.schema_headers('models'),
        [
            _model_row(model='act_r01'),
            _model_row(model='act_r01', round='2', steps='0'),
            _model_row(model='act_r03', round='3', hub_repo='/' + 'ho' + 'me/user/model'),
            _model_row(model='act_r04', round='4', eval_file='C:' + '\\' + 'Data\\eval.csv'),
        ],
    )
    res_bad = _run_cli('validate', str(models_bad))
    assert res_bad.returncode == 1
    assert ':3: model:' in res_bad.stdout
    assert ':3: steps:' in res_bad.stdout
    assert ':4: hub_repo:' in res_bad.stdout
    assert ':5: eval_file:' in res_bad.stdout


def test_tc_rec_013_01_eval_immediate_failure_conditions(tmp_path: Path) -> None:
    """TC-REC-013-01: Reject success=1 on failure conditions; accept all 6 immediate fail categories with success=0."""
    models_path = _write_csv(tmp_path / 'models.csv', es.schema_headers('models'), [_model_row()])

    bad_rows = [
        _eval_row(trial_id='001', success='1', duration_s='90.1'),
        _eval_row(trial_id='002', success='1', guard_hold_count='1'),
        _eval_row(trial_id='003', success='1', guard_stop_count='1'),
        _eval_row(trial_id='004', success='1', guard_hold_count='', guard_stop_count=''),
    ]
    bad_file = _write_csv(tmp_path / 'eval_bad.csv', es.schema_headers('eval'), bad_rows)
    res_bad = _run_cli('validate', str(bad_file), '--models', str(models_path))
    assert res_bad.returncode == 1
    assert ':2: duration_s:' in res_bad.stdout
    assert ':3: guard_hold_count:' in res_bad.stdout
    assert ':4: guard_stop_count:' in res_bad.stdout
    assert ':5: guard_hold_count:' in res_bad.stdout

    immediate_cats = (
        'timeout',
        'out_of_mat',
        'human_intervention',
        'guard_stop',
        'motor_error',
        'shape_or_unclear',
    )
    ok_rows = []
    for i, cat in enumerate(immediate_cats, start=1):
        ok_rows.append(
            _eval_row(
                trial_id=f'{i:03d}',
                success='0',
                fail_category=cat,
                duration_s='95.0' if cat == 'timeout' else '40.0',
                guard_stop_count='1' if cat == 'guard_stop' else '0',
                half_fold='fail',
                trifold_left='not_reached',
                trifold_right='not_reached',
                final_shape='not_reached',
                trifold_left_err_mm='na',
                trifold_right_err_mm='na',
            )
        )
    ok_file = _write_csv(tmp_path / 'eval_ok.csv', es.schema_headers('eval'), ok_rows)
    res_ok = _run_cli('validate', str(ok_file), '--models', str(models_path))
    assert res_ok.returncode == 0, res_ok.stdout


def test_tc_rec_014_01_eval_required_folds_by_task(tmp_path: Path) -> None:
    """TC-REC-014-01: Enforce task-specific fold columns and success=1 fold pass rules."""
    models_path = _write_csv(tmp_path / 'models.csv', es.schema_headers('models'), [_model_row()])

    t1_ok = _eval_row(
        trial_id='001',
        task='T1',
        half_fold='pass',
        trifold_left='na',
        trifold_right='na',
        final_shape='na',
        trifold_left_err_mm='na',
        trifold_right_err_mm='na',
        success='1',
    )
    t2_ok = _eval_row(trial_id='002', task='T2', success='1')
    ok_file = _write_csv(tmp_path / 'ok.csv', es.schema_headers('eval'), [t1_ok, t2_ok])
    assert _run_cli('validate', str(ok_file), '--models', str(models_path)).returncode == 0

    bad_rows = [
        _eval_row(
            trial_id='001',
            task='T1',
            half_fold='pass',
            trifold_left='pass',
            trifold_right='na',
            final_shape='na',
            trifold_left_err_mm='na',
            trifold_right_err_mm='na',
            success='1',
        ),
        _eval_row(trial_id='002', task='T2', final_shape='fail', success='1'),
        _eval_row(
            trial_id='003',
            task='T2',
            trifold_right='na',
            final_shape='not_reached',
            trifold_right_err_mm='na',
            success='0',
            fail_category='trifold_unfold',
        ),
    ]
    bad_file = _write_csv(tmp_path / 'bad.csv', es.schema_headers('eval'), bad_rows)
    res_bad = _run_cli('validate', str(bad_file), '--models', str(models_path))
    assert res_bad.returncode == 1
    assert ':2: trifold_left:' in res_bad.stdout
    assert ':3: final_shape:' in res_bad.stdout
    assert ':4: trifold_right:' in res_bad.stdout


def test_tc_rec_015_01_eval_not_reached_ordering(tmp_path: Path) -> None:
    """TC-REC-015-01: Reject pass/fail after fail/not_reached; accept trailing not_reached with na errors."""
    models_path = _write_csv(tmp_path / 'models.csv', es.schema_headers('models'), [_model_row()])

    ok_file = _write_csv(
        tmp_path / 'ok.csv',
        es.schema_headers('eval'),
        [
            _eval_row(
                trial_id='001',
                half_fold='fail',
                trifold_left='not_reached',
                trifold_right='not_reached',
                final_shape='not_reached',
                trifold_left_err_mm='na',
                trifold_right_err_mm='na',
                success='0',
                fail_category='misaligned',
            ),
            _eval_row(
                trial_id='002',
                half_fold='not_reached',
                trifold_left='not_reached',
                trifold_right='not_reached',
                final_shape='not_reached',
                edge_err_left_mm='na',
                edge_err_right_mm='na',
                trifold_left_err_mm='na',
                trifold_right_err_mm='na',
                success='0',
                fail_category='grasp_miss',
            ),
        ],
    )
    assert _run_cli('validate', str(ok_file), '--models', str(models_path)).returncode == 0

    bad_file = _write_csv(
        tmp_path / 'bad.csv',
        es.schema_headers('eval'),
        [
            _eval_row(
                trial_id='001',
                half_fold='fail',
                trifold_left='pass',
                trifold_right='not_reached',
                final_shape='not_reached',
                trifold_right_err_mm='na',
                success='0',
                fail_category='misaligned',
            ),
            _eval_row(
                trial_id='002',
                half_fold='fail',
                trifold_left='fail',
                trifold_right='not_reached',
                final_shape='not_reached',
                trifold_right_err_mm='na',
                success='0',
                fail_category='misaligned',
            ),
            _eval_row(
                trial_id='003',
                half_fold='not_reached',
                trifold_left='not_reached',
                trifold_right='not_reached',
                final_shape='not_reached',
                edge_err_left_mm='12.0',
                edge_err_right_mm='na',
                trifold_left_err_mm='na',
                trifold_right_err_mm='na',
                success='0',
                fail_category='grasp_miss',
            ),
        ],
    )
    res_bad = _run_cli('validate', str(bad_file), '--models', str(models_path))
    assert res_bad.returncode == 1
    assert ':2: trifold_left:' in res_bad.stdout
    assert ':3: trifold_left:' in res_bad.stdout
    assert ':4: edge_err_left_mm:' in res_bad.stdout


def test_tc_rec_016_01_validate_cli_and_summary_gate(tmp_path: Path) -> None:
    """TC-REC-016-01: Auto/kind validation, missing models.csv, header-only CSV, consistency errors, and summary gate."""
    sub_dir = tmp_path / 'isolated'
    sub_dir.mkdir()
    models_path = _write_csv(tmp_path / 'models.csv', es.schema_headers('models'), [_model_row()])
    eval_valid = _write_csv(sub_dir / 'eval_data.csv', es.schema_headers('eval'), [_eval_row()])

    # Auto-detect and explicit --kind succeed when --models is given.
    assert _run_cli('validate', str(eval_valid), '--models', str(models_path)).returncode == 0
    assert _run_cli('validate', str(eval_valid), '--kind', 'eval', '--models', str(models_path)).returncode == 0

    # Missing models.csv without --models fails.
    res_no_models = _run_cli('validate', str(eval_valid))
    assert res_no_models.returncode == 1
    assert ':1: model:' in res_no_models.stdout

    # Header-only CSV fails.
    header_only = _write_csv(tmp_path / 'header_only.csv', es.schema_headers('demo_log'), [])
    res_empty = _run_cli('validate', str(header_only))
    assert res_empty.returncode == 1
    assert ':1: rows:' in res_empty.stdout

    # success=0 with fail_category=none, guard_stop with 0 counts, stage=5 default with empty end_photo_top.
    eval_bad = _write_csv(
        tmp_path / 'eval_bad.csv',
        es.schema_headers('eval'),
        [
            _eval_row(
                trial_id='001',
                half_fold='fail',
                trifold_left='not_reached',
                trifold_right='not_reached',
                final_shape='not_reached',
                trifold_left_err_mm='na',
                trifold_right_err_mm='na',
                success='0',
                fail_category='none',
            ),
            _eval_row(
                trial_id='002',
                half_fold='fail',
                trifold_left='not_reached',
                trifold_right='not_reached',
                final_shape='not_reached',
                trifold_left_err_mm='na',
                trifold_right_err_mm='na',
                success='0',
                fail_category='guard_stop',
                guard_hold_count='0',
                guard_stop_count='0',
            ),
            _eval_row(
                trial_id='003',
                stage='5',
                condition='default',
                end_photo_top='',
            ),
        ],
    )
    res_sum_bad = _run_cli('summary', str(eval_bad), '--models', str(models_path))
    assert res_sum_bad.returncode == 1
    assert ':2: fail_category:' in res_sum_bad.stdout
    assert ':3: guard_stop_count:' in res_sum_bad.stdout
    assert ':4: end_photo_top:' in res_sum_bad.stdout
    assert '관문 판정' not in res_sum_bad.stdout


def test_tc_rec_017_01_summary_separates_condition_and_version(tmp_path: Path) -> None:
    """TC-REC-017-01: summary never merges different conditions or task_def_ver."""
    models_path = _write_csv(tmp_path / 'models.csv', es.schema_headers('models'), [_model_row()])
    default_rows = [
        _eval_row(trial_id=f'd{i:02d}', stage='5', condition='default', task_def_ver='v1.0')
        for i in range(1, 31)
    ]
    ood_rows = [
        _eval_row(trial_id=f'o{i:02d}', stage='5', condition='ood_pose', task_def_ver='v1.0')
        for i in range(1, 11)
    ]
    v2_rows = [
        _eval_row(trial_id=f'v{i:02d}', stage='5', condition='default', task_def_ver='v2.0')
        for i in range(1, 6)
    ]
    f_def = _write_csv(tmp_path / 'default.csv', es.schema_headers('eval'), default_rows)
    f_ood = _write_csv(tmp_path / 'ood.csv', es.schema_headers('eval'), ood_rows)
    f_v2 = _write_csv(tmp_path / 'v2.csv', es.schema_headers('eval'), v2_rows)

    res = _run_cli('summary', str(f_def), str(f_ood), str(f_v2), '--models', str(models_path))
    assert res.returncode == 0, res.stdout
    assert 'condition=default task_def_ver=v1.0]' in res.stdout
    assert '30/30 (100.0%)' in res.stdout
    assert 'condition=ood_pose task_def_ver=v1.0]' in res.stdout
    assert '10/10 (100.0%)' in res.stdout
    assert 'condition=default task_def_ver=v2.0]' in res.stdout
    assert '5/5 (100.0%)' in res.stdout


def test_tc_rec_018_01_wilson_interval() -> None:
    """TC-REC-018-01: Verify 95% Wilson score interval accuracy for boundary and target counts."""
    cases = [
        (21, 30, 0.5212, 0.8334),
        (14, 20, 0.4810, 0.8545),
        (0, 20, 0.0000, 0.1611),
        (30, 30, 0.8865, 1.0000),
        (0, 0, 0.0000, 1.0000),
    ]
    for k, n, exp_lo, exp_hi in cases:
        lo, hi = es.wilson_interval(k, n)
        assert abs(lo - exp_lo) <= 1e-4, (k, n, lo, exp_lo)
        assert abs(hi - exp_hi) <= 1e-4, (k, n, hi, exp_hi)


def test_tc_rec_018_02_summary_metrics(tmp_path: Path) -> None:
    """TC-REC-018-02: Verify per-fold pass rates, mean edge errors, mean durations, and failure counts."""
    models_path = _write_csv(tmp_path / 'models.csv', es.schema_headers('models'), [_model_row()])
    rows: list[list[str]] = []
    # 5 full successes (duration 20s, edge err left 4.0, right 6.0)
    for i in range(1, 6):
        rows.append(
            _eval_row(
                trial_id=f'{i:03d}',
                duration_s='20.0',
                edge_err_left_mm='4.0',
                edge_err_right_mm='6.0',
            )
        )
    # 1 trifold_right fail (half pass, left pass, right fail, final not_reached)
    rows.append(
        _eval_row(
            trial_id='006',
            half_fold='pass',
            trifold_left='pass',
            trifold_right='fail',
            final_shape='not_reached',
            edge_err_left_mm='8.0',
            edge_err_right_mm='10.0',
            trifold_right_err_mm='22.0',
            success='0',
            fail_category='trifold_unfold',
            duration_s='40.0',
        )
    )
    # 2 trifold_left fail (half pass, left fail, right not_reached, final not_reached)
    for i in (7, 8):
        rows.append(
            _eval_row(
                trial_id=f'{i:03d}',
                half_fold='pass',
                trifold_left='fail',
                trifold_right='not_reached',
                final_shape='not_reached',
                edge_err_left_mm='10.0',
                edge_err_right_mm='12.0',
                trifold_right_err_mm='na',
                success='0',
                fail_category='drag_on_place',
                duration_s='50.0',
            )
        )
    # 2 half_fold fail (half fail, left/right/final not_reached)
    for i in (9, 10):
        rows.append(
            _eval_row(
                trial_id=f'{i:03d}',
                half_fold='fail',
                trifold_left='not_reached',
                trifold_right='not_reached',
                final_shape='not_reached',
                edge_err_left_mm='20.0',
                edge_err_right_mm='22.0',
                trifold_left_err_mm='na',
                trifold_right_err_mm='na',
                success='0',
                fail_category='misaligned',
                duration_s='60.0',
            )
        )

    eval_path = _write_csv(tmp_path / 'eval_t2.csv', es.schema_headers('eval'), rows)
    res_val = _run_cli('validate', str(eval_path), '--models', str(models_path))
    assert res_val.returncode == 0, res_val.stdout

    loaded_rows = [dict(zip(es.schema_headers('eval'), r)) for r in rows]
    groups = es.summarize_rows(loaded_rows)
    assert len(groups) == 1
    g = groups[0]
    assert (g.k, g.n) == (5, 10)
    assert (g.folds['half_fold'].passed, g.folds['half_fold'].reached, g.folds['half_fold'].not_reached) == (8, 10, 0)
    assert (g.folds['trifold_left'].passed, g.folds['trifold_left'].reached, g.folds['trifold_left'].not_reached) == (6, 8, 2)
    assert (g.folds['trifold_right'].passed, g.folds['trifold_right'].reached, g.folds['trifold_right'].not_reached) == (5, 6, 4)
    assert (g.folds['final_shape'].passed, g.folds['final_shape'].reached, g.folds['final_shape'].not_reached) == (5, 5, 5)
    assert g.mean_edge_err_left_mm == pytest.approx(8.8)
    assert g.mean_edge_err_right_mm == pytest.approx(10.8)
    assert g.mean_edge_err_mm == pytest.approx(9.8)
    assert g.mean_duration_all_s == pytest.approx(36.0)
    assert g.mean_duration_success_s == pytest.approx(20.0)
    assert g.fail_counts == {'misaligned': 2, 'drag_on_place': 2, 'trifold_unfold': 1}


def test_tc_rec_019_01_summary_gates(tmp_path: Path) -> None:
    """TC-REC-019-01: Verify stage 4 (14/20), stage 5 (21/30), stage 5 OOD (n=10), and stage 3 (na) gates."""
    models_path = _write_csv(
        tmp_path / 'models.csv',
        es.schema_headers('models'),
        [_model_row(stage='3', task='T1', model='m_s3'), _model_row(stage='4', task='T2', model='act_t2_r01')],
    )

    def _make_batch(stage: str, condition: str, total: int, wins: int, model: str = 'act_t2_r01') -> Path:
        rows = []
        for i in range(1, total + 1):
            win = i <= wins
            rows.append(
                _eval_row(
                    trial_id=f'{stage}_{condition}_{total}_{wins}_{i:02d}',
                    stage=stage,
                    condition=condition,
                    model=model,
                    success='1' if win else '0',
                    fail_category='none' if win else 'misaligned',
                    half_fold='pass' if win else 'fail',
                    trifold_left='pass' if win else 'not_reached',
                    trifold_right='pass' if win else 'not_reached',
                    final_shape='pass' if win else 'not_reached',
                    trifold_left_err_mm='4.0' if win else 'na',
                    trifold_right_err_mm='5.0' if win else 'na',
                )
            )
        return _write_csv(tmp_path / f'{stage}_{condition}_{wins}_{total}.csv', es.schema_headers('eval'), rows)

    s4_fail = _run_cli('summary', str(_make_batch('4', 'default', 20, 13)), '--models', str(models_path))
    assert s4_fail.returncode == 0
    assert '관문 판정: 미달' in s4_fail.stdout

    s4_pass = _run_cli('summary', str(_make_batch('4', 'default', 20, 14)), '--models', str(models_path))
    assert s4_pass.returncode == 0
    assert '관문 판정: 충족' in s4_pass.stdout

    s5_fail = _run_cli('summary', str(_make_batch('5', 'default', 30, 20)), '--models', str(models_path))
    assert s5_fail.returncode == 0
    assert '관문 판정: 미달' in s5_fail.stdout

    s5_pass = _run_cli('summary', str(_make_batch('5', 'default', 30, 21)), '--models', str(models_path))
    assert s5_pass.returncode == 0
    assert '관문 판정: 충족' in s5_pass.stdout

    s5_ood = _run_cli('summary', str(_make_batch('5', 'ood_pose', 10, 6)), '--models', str(models_path))
    assert s5_ood.returncode == 0
    assert '조건별 n=10 충족' in s5_ood.stdout

    s3_na = _run_cli('summary', str(_make_batch('3', 'default', 10, 5, model='m_s3')), '--models', str(models_path))
    assert s3_na.returncode == 0
    assert '관문 판정: na' in s3_na.stdout


def test_tc_sys_010_01_repo_record_csvs_and_unit_suffixes() -> None:
    """TC-SYS-010-01: Verify REQ-SYS-002 unit suffixes and validate all record CSVs in docs/ and eval/ (excluding docs/templates/)."""
    for schema in es.SCHEMAS.values():
        for col in schema:
            if col.unit_suffix is not None:
                assert col.unit_suffix in es.UNIT_SUFFIXES
                assert col.name.endswith(col.unit_suffix), col.name

    record_csvs = es.find_repo_record_csvs(REPO_ROOT)
    templates_resolved = (REPO_ROOT / 'docs' / 'templates').resolve()
    assert all(templates_resolved not in p.resolve().parents for p in record_csvs)

    if record_csvs:
        errors, _ = es.validate_files(record_csvs)
        assert not errors, '\n'.join(e.format() for e in errors)
