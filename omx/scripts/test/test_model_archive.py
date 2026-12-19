"""Unit tests for scripts/model_archive.py (SPEC-300 REQ-DUA-015 / TC-DUA-015-01)."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path
from typing import Any

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPTS_DIR = REPO_ROOT / 'scripts'
SCRIPT_PATH = SCRIPTS_DIR / 'model_archive.py'

sys.path.insert(0, str(SCRIPTS_DIR))

from dual_arm import DUAL_JOINTS  # noqa: E402
import model_archive as ma  # noqa: E402


def _run_cli(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(SCRIPT_PATH), *args],
        capture_output=True,
        text=True,
        check=False,
    )


def _make_dataset_meta(
    meta_dir: Path,
    *,
    state_names: list[str] | None = None,
    action_names: list[str] | None = None,
    camera_order: tuple[str, ...] = ('top', 'side'),
    cyclo_image_keys: bool = True,
    image_shape_chw: bool = True,
    total_episodes: int = 10,
    include_stats: bool = True,
    stats_override: dict[str, Any] | None = None,
) -> Path:
    meta_dir.mkdir(parents=True, exist_ok=True)
    joints = list(DUAL_JOINTS)
    features: dict[str, Any] = {
        'observation.state': {
            'dtype': 'float32',
            'shape': [len(state_names if state_names is not None else joints)],
            'names': state_names if state_names is not None else joints,
        },
        'action': {
            'dtype': 'float32',
            'shape': [len(action_names if action_names is not None else joints)],
            'names': action_names if action_names is not None else joints,
        },
    }
    for cam in camera_order:
        key = f'observation.images.rgb.{cam}' if cyclo_image_keys else f'observation.images.{cam}'
        if image_shape_chw:
            shape = [3, 480, 640]
            names = ['channels', 'height', 'width']
        else:
            shape = [480, 640, 3]
            names = ['height', 'width', 'channels']
        features[key] = {
            'dtype': 'video',
            'shape': shape,
            'names': names,
            'info': {
                'video.fps': 30.0,
                'video.height': 480,
                'video.width': 640,
                'video.channels': 3,
                'video.codec': 'h264',
                'video.pix_fmt': 'yuv420p',
                'video.is_depth_map': False,
                'has_audio': False,
            },
        }
    info = {
        'codebase_version': 'v3.0',
        'robot_type': 'omx_dual',
        'total_episodes': total_episodes,
        'fps': 30,
        'features': features,
    }
    (meta_dir / 'info.json').write_text(json.dumps(info, indent=2), encoding='utf-8')

    if include_stats:
        if stats_override is not None:
            stats = stats_override
        else:
            stats = {
                'observation.state': {
                    'mean': [0.0] * 12,
                    'std': [0.1] * 12,
                    'min': [-1.0] * 12,
                    'max': [1.0] * 12,
                },
                'action': {
                    'mean': [0.0] * 12,
                    'std': [0.2] * 12,
                    'min': [-1.5] * 12,
                    'max': [1.5] * 12,
                },
            }
        (meta_dir / 'stats.json').write_text(json.dumps(stats, indent=2), encoding='utf-8')
    return meta_dir


def _make_model_dir(
    model_dir: Path,
    *,
    nested: bool = False,
    config: dict[str, Any] | None = None,
    train_config: dict[str, Any] | None = None,
) -> Path:
    target = model_dir / 'pretrained_model' if nested else model_dir
    target.mkdir(parents=True, exist_ok=True)
    (target / 'model.safetensors').write_bytes(b'dummy-weights')
    if config is not None:
        (target / 'config.json').write_text(json.dumps(config, indent=2), encoding='utf-8')
    if train_config is not None:
        (target / 'train_config.json').write_text(json.dumps(train_config, indent=2), encoding='utf-8')
    return model_dir


def _make_sets_yaml(
    sets_path: Path,
    data_dir: Path | str,
    *,
    top_overrides: dict[str, Any] | None = None,
    side_overrides: dict[str, Any] | None = None,
) -> Path:
    top_cfg: dict[str, Any] = {
        'device': '/dev/v4l/by-id/<top camera>-video-index0',
        'format': 'MJPG',
        'width': 640,
        'height': 480,
        'fps': 30,
        'controls': {
            'auto_exposure': 1,
            'exposure_time_absolute': 150,
            'focus_automatic_continuous': 'unsupported',
            'white_balance_automatic': 0,
            'white_balance_temperature': 4500,
        },
    }
    side_cfg: dict[str, Any] = {
        'device': '/dev/v4l/by-id/<side camera>-video-index0',
        'format': 'MJPG',
        'width': 640,
        'height': 480,
        'fps': 30,
        'controls': {
            'auto_exposure': 1,
            'exposure_time_absolute': 180,
            'focus_automatic_continuous': 0,
            'focus_absolute': 25,
        },
    }
    if top_overrides:
        top_cfg.update(top_overrides)
    if side_overrides:
        side_cfg.update(side_overrides)
    payload = {
        'sets': {
            'left': {
                'leader_port': '/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_<left leader>-if00',
                'follower_port': '/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_<left follower>-if00',
            },
            'right': {
                'leader_port': '/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_<right leader>-if00',
                'follower_port': '/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_<right follower>-if00',
            },
        },
        'cameras': {
            'top': top_cfg,
            'side': side_cfg,
        },
        'data_dir': str(data_dir),
    }
    sets_path.parent.mkdir(parents=True, exist_ok=True)
    sets_path.write_text(yaml.safe_dump(payload, sort_keys=False), encoding='utf-8')
    return sets_path


def _base_create_args(
    meta_dir: Path,
    model_dir: Path,
    sets_path: Path,
    *,
    model: str = 'act_t1_r01',
    round_num: int = 1,
    task: str = 'T1',
    task_def_ver: str = 'v1.0',
    dataset_name: str = 'omx_t1_r01',
    train_episodes: str = '0-7',
    val_episodes: str = '8-9',
    round_dir: str | None = None,
) -> list[str]:
    args = [
        'create',
        '--meta', str(meta_dir),
        '--model-dir', str(model_dir),
        '--sets', str(sets_path),
        '--model', model,
        '--round', str(round_num),
        '--task', task,
        '--task-def-ver', task_def_ver,
        '--dataset-name', dataset_name,
        '--train-episodes', train_episodes,
        '--val-episodes', val_episodes,
        '--repo-commit', 'b444e6d',
        '--cyclo-commit', '9d6fa54849fe527a1583a86ec5d53e75bb401489',
        '--lerobot-commit', '83405ab5059297d34faff105bd95690c75953a1a',
        '--robot-image', 'omx-cyclo:2026-12-04',
    ]
    if round_dir is not None:
        args.extend(['--round-dir', round_dir])
    return args


def test_tc_dua_015_01_two_valid_rounds_create_and_check(tmp_path: Path) -> None:
    """TC-DUA-015-01: create two valid rounds, verify all 4.7 items, and check both via CLI."""
    data_dir = tmp_path / 'data'
    sets_path = _make_sets_yaml(tmp_path / 'sets.yaml', data_dir)

    meta1 = _make_dataset_meta(
        tmp_path / 'meta_r01',
        cyclo_image_keys=True,
        image_shape_chw=True,
        total_episodes=10,
    )
    src_model1 = _make_model_dir(
        tmp_path / 'ckpt_r01',
        nested=True,
        config={'type': 'act', 'chunk_size': 50},
        train_config={'batch_size': 8, 'steps': 60000, 'policy': {'type': 'act', 'chunk_size': 50}},
    )
    res1 = _run_cli(
        *_base_create_args(
            meta1, src_model1, sets_path,
            model='act_t1_r01', round_num=1, task='T1', dataset_name='towel_t1_r01',
            train_episodes='0-7', val_episodes='8,9', round_dir='t1_r01',
        )
    )
    assert res1.returncode == 0, res1.stderr

    meta2 = _make_dataset_meta(
        tmp_path / 'meta_r02',
        cyclo_image_keys=False,
        image_shape_chw=False,
        total_episodes=12,
    )
    src_model2 = _make_model_dir(
        tmp_path / 'ckpt_r02',
        nested=False,
        config={'type': 'act', 'chunk_size': 40},
        train_config={'batch_size': 16, 'steps': 80000},
    )
    res2 = _run_cli(
        *_base_create_args(
            meta2, src_model2, sets_path,
            model='act_t2_r02', round_num=2, task='T2', dataset_name='towel_t2_r02',
            train_episodes='0-8', val_episodes='9-11', round_dir='t2_r02',
        ),
        '--chunk-size', '40', '--batch-size', '16', '--steps', '80000',
    )
    assert res2.returncode == 0, res2.stderr

    # Verify source directories are preserved (copy-only).
    assert (src_model1 / 'pretrained_model' / 'model.safetensors').is_file()
    assert (src_model2 / 'model.safetensors').is_file()

    r1_dir = data_dir / 'models' / 't1_r01'
    r2_dir = data_dir / 'models' / 't2_r02'

    for rdir, expected_model, expected_task, expected_round, expected_chunk in (
        (r1_dir, 'act_t1_r01', 'T1', 1, 50),
        (r2_dir, 'act_t2_r02', 'T2', 2, 40),
    ):
        manifest = yaml.safe_load((rdir / 'manifest.yaml').read_text(encoding='utf-8'))
        assert set(manifest.keys()) == set(ma.REQUIRED_MANIFEST_KEYS)
        assert manifest['model'] == expected_model
        assert manifest['task'] == expected_task
        assert manifest['round'] == expected_round
        assert manifest['task_def_ver'] == 'v1.0'
        assert (rdir / manifest['normalization_stats']).is_file()
        assert (rdir / manifest['dataset_info']).is_file()
        assert (rdir / manifest['model_dir'] / 'model.safetensors').is_file()
        assert manifest['state_joints'] == list(DUAL_JOINTS)
        assert manifest['action_joints'] == list(DUAL_JOINTS)
        assert [img['name'] for img in manifest['images']] == ['top', 'side']
        for img in manifest['images']:
            assert (img['height'], img['width'], img['channels']) == (480, 640, 3)
        assert set(ma.REQUIRED_VERSION_KEYS) <= set(manifest['versions'].keys())
        assert set(manifest['cameras'].keys()) == {'top', 'side'}
        for cam in ('top', 'side'):
            assert 'device' not in manifest['cameras'][cam]
            assert '/dev/' not in yaml.safe_dump(manifest['cameras'][cam])
        assert manifest['episodes']['train']
        assert manifest['episodes']['val']
        assert not (set(manifest['episodes']['train']) & set(manifest['episodes']['val']))
        assert manifest['training']['chunk_size'] == expected_chunk

    chk = _run_cli('check', str(r1_dir), str(r2_dir))
    assert chk.returncode == 0, chk.stdout + chk.stderr

    chk_all = _run_cli('check-all', str(data_dir / 'models'))
    assert chk_all.returncode == 0, chk_all.stdout + chk_all.stderr


def test_tc_dua_015_01_overlapping_and_empty_episodes_rejected(tmp_path: Path) -> None:
    """TC-DUA-015-01: reject overlapping or empty train/val episodes in create and check."""
    data_dir = tmp_path / 'data'
    sets_path = _make_sets_yaml(tmp_path / 'sets.yaml', data_dir)
    meta = _make_dataset_meta(tmp_path / 'meta', total_episodes=10)
    src_model = _make_model_dir(
        tmp_path / 'ckpt',
        config={'type': 'act', 'chunk_size': 50},
        train_config={'batch_size': 8, 'steps': 60000},
    )

    bad_create = _run_cli(
        *_base_create_args(
            meta, src_model, sets_path,
            train_episodes='0-5', val_episodes='5-9', round_dir='bad_overlap',
        )
    )
    assert bad_create.returncode == 1
    assert not (data_dir / 'models' / 'bad_overlap').exists()

    ok_create = _run_cli(
        *_base_create_args(
            meta, src_model, sets_path,
            train_episodes='0-6', val_episodes='7-9', round_dir='r01',
        )
    )
    assert ok_create.returncode == 0, ok_create.stderr

    r01 = data_dir / 'models' / 'r01'
    manifest_path = r01 / 'manifest.yaml'
    manifest = yaml.safe_load(manifest_path.read_text(encoding='utf-8'))

    manifest['episodes']['val'] = [6, 7, 8]
    manifest_path.write_text(yaml.safe_dump(manifest, sort_keys=False), encoding='utf-8')
    res_overlap = _run_cli('check', str(r01))
    assert res_overlap.returncode == 1
    assert 'r01' in res_overlap.stdout
    assert 'episodes' in res_overlap.stdout

    manifest['episodes']['val'] = []
    manifest_path.write_text(yaml.safe_dump(manifest, sort_keys=False), encoding='utf-8')
    res_empty = _run_cli('check', str(r01))
    assert res_empty.returncode == 1
    assert 'episodes.val' in res_empty.stdout


def test_tc_dua_015_01_missing_or_invalid_normalization_stats_rejected(tmp_path: Path) -> None:
    """TC-DUA-015-01: reject missing or invalid normalization stats file in create and check."""
    data_dir = tmp_path / 'data'
    sets_path = _make_sets_yaml(tmp_path / 'sets.yaml', data_dir)
    src_model = _make_model_dir(
        tmp_path / 'ckpt',
        config={'type': 'act', 'chunk_size': 50},
        train_config={'batch_size': 8, 'steps': 60000},
    )

    meta_missing = _make_dataset_meta(tmp_path / 'meta_missing', include_stats=False)
    res_missing_src = _run_cli(
        *_base_create_args(meta_missing, src_model, sets_path, round_dir='missing_stats')
    )
    assert res_missing_src.returncode == 1
    assert not (data_dir / 'models' / 'missing_stats').exists()

    meta_ok = _make_dataset_meta(tmp_path / 'meta_ok')
    assert _run_cli(*_base_create_args(meta_ok, src_model, sets_path, round_dir='r01')).returncode == 0

    r01 = data_dir / 'models' / 'r01'
    stats_path = r01 / 'dataset_meta' / 'stats.json'

    # Wrong dimension (6 instead of 12).
    stats_path.write_text(
        json.dumps({
            'observation.state': {'mean': [0.0] * 6, 'std': [0.1] * 6, 'min': [-1.0] * 6, 'max': [1.0] * 6},
            'action': {'mean': [0.0] * 12, 'std': [0.1] * 12, 'min': [-1.0] * 12, 'max': [1.0] * 12},
        }),
        encoding='utf-8',
    )
    res_dim = _run_cli('check', str(r01))
    assert res_dim.returncode == 1
    assert 'normalization_stats' in res_dim.stdout

    # Missing stats file altogether.
    stats_path.unlink()
    res_unlinked = _run_cli('check', str(r01))
    assert res_unlinked.returncode == 1
    assert 'r01' in res_unlinked.stdout
    assert 'normalization_stats' in res_unlinked.stdout


def test_tc_dua_015_01_shuffled_joints_and_wrong_camera_order_rejected(tmp_path: Path) -> None:
    """TC-DUA-015-01: refuse create on shuffled joints or camera order, and catch manifest tampering."""
    data_dir = tmp_path / 'data'
    sets_path = _make_sets_yaml(tmp_path / 'sets.yaml', data_dir)
    src_model = _make_model_dir(
        tmp_path / 'ckpt',
        config={'type': 'act', 'chunk_size': 50},
        train_config={'batch_size': 8, 'steps': 60000},
    )

    shuffled = list(DUAL_JOINTS[6:]) + list(DUAL_JOINTS[:6])
    meta_shuffled = _make_dataset_meta(tmp_path / 'meta_shuffled', state_names=shuffled)
    res_shuffled = _run_cli(
        *_base_create_args(meta_shuffled, src_model, sets_path, round_dir='bad_joints')
    )
    assert res_shuffled.returncode == 1
    assert not (data_dir / 'models' / 'bad_joints').exists()

    meta_wrong_cam = _make_dataset_meta(tmp_path / 'meta_cam', camera_order=('side', 'top'))
    res_cam = _run_cli(
        *_base_create_args(meta_wrong_cam, src_model, sets_path, round_dir='bad_cam')
    )
    assert res_cam.returncode == 1
    assert not (data_dir / 'models' / 'bad_cam').exists()

    meta_ok = _make_dataset_meta(tmp_path / 'meta_ok')
    assert _run_cli(*_base_create_args(meta_ok, src_model, sets_path, round_dir='r01')).returncode == 0
    r01 = data_dir / 'models' / 'r01'
    manifest_path = r01 / 'manifest.yaml'
    manifest = yaml.safe_load(manifest_path.read_text(encoding='utf-8'))
    manifest['cameras']['top']['device'] = '/dev/video0'
    manifest['images'] = list(reversed(manifest['images']))
    manifest_path.write_text(yaml.safe_dump(manifest, sort_keys=False), encoding='utf-8')
    res_tampered = _run_cli('check', str(r01))
    assert res_tampered.returncode == 1
    assert 'images' in res_tampered.stdout
    assert 'cameras.top' in res_tampered.stdout


def test_tc_dua_015_01_refuses_overwrite_existing_round(tmp_path: Path) -> None:
    """TC-DUA-015-01: refuse overwriting an existing round folder."""
    data_dir = tmp_path / 'data'
    sets_path = _make_sets_yaml(tmp_path / 'sets.yaml', data_dir)
    meta = _make_dataset_meta(tmp_path / 'meta')
    src_model = _make_model_dir(
        tmp_path / 'ckpt',
        config={'type': 'act', 'chunk_size': 50},
        train_config={'batch_size': 8, 'steps': 60000},
    )

    first = _run_cli(*_base_create_args(meta, src_model, sets_path))
    assert first.returncode == 0, first.stderr
    r01 = data_dir / 'models' / 'r01'
    before = (r01 / 'manifest.yaml').read_text(encoding='utf-8')

    second = _run_cli(*_base_create_args(meta, src_model, sets_path, model='act_t1_r01_new'))
    assert second.returncode == 1
    assert (r01 / 'manifest.yaml').read_text(encoding='utf-8') == before


def test_tc_dua_015_01_missing_values_not_fabricated_and_mismatch_rejected(tmp_path: Path) -> None:
    """TC-DUA-015-01: never fabricate undecided values and reject mismatched training args."""
    data_dir = tmp_path / 'data'
    sets_path = _make_sets_yaml(tmp_path / 'sets.yaml', data_dir)
    meta = _make_dataset_meta(tmp_path / 'meta')

    # Model directory without chunk_size / batch_size / steps in JSON and no CLI flags -> fail.
    bare_model = _make_model_dir(tmp_path / 'bare_ckpt')
    res_missing_train = _run_cli(
        *_base_create_args(meta, bare_model, sets_path, round_dir='bare')
    )
    assert res_missing_train.returncode == 1
    assert not (data_dir / 'models' / 'bare').exists()

    # Mismatch between --chunk-size and config.json -> fail.
    ckpt = _make_model_dir(
        tmp_path / 'ckpt_mismatch',
        config={'type': 'act', 'chunk_size': 50},
        train_config={'batch_size': 8, 'steps': 60000},
    )
    res_mismatch = _run_cli(
        *_base_create_args(meta, ckpt, sets_path, round_dir='mismatch'),
        '--chunk-size', '100',
    )
    assert res_mismatch.returncode == 1

    # Undecided camera setting in sets.yaml -> fail.
    bad_sets = _make_sets_yaml(
        tmp_path / 'bad_sets.yaml',
        data_dir,
        top_overrides={'format': '미정'},
    )
    res_bad_sets = _run_cli(
        *_base_create_args(meta, ckpt, bad_sets, round_dir='bad_sets')
    )
    assert res_bad_sets.returncode == 1


def test_tc_dua_015_01_check_all_detects_duplicate_model_across_rounds(tmp_path: Path) -> None:
    """TC-DUA-015-01: check-all rejects duplicate model names across round folders."""
    data_dir = tmp_path / 'data'
    sets_path = _make_sets_yaml(tmp_path / 'sets.yaml', data_dir)
    meta = _make_dataset_meta(tmp_path / 'meta')
    src_model = _make_model_dir(
        tmp_path / 'ckpt',
        config={'type': 'act', 'chunk_size': 50},
        train_config={'batch_size': 8, 'steps': 60000},
    )

    assert _run_cli(
        *_base_create_args(meta, src_model, sets_path, model='dup_model', round_num=1, round_dir='r01')
    ).returncode == 0
    assert _run_cli(
        *_base_create_args(meta, src_model, sets_path, model='dup_model', round_num=2, round_dir='r02')
    ).returncode == 0

    res = _run_cli('check-all', str(data_dir / 'models'))
    assert res.returncode == 1
    assert '중복' in res.stdout


def _set_robot_type(meta: Path, robot_type: str) -> None:
    info = json.loads((meta / 'info.json').read_text(encoding='utf-8'))
    info['robot_type'] = robot_type
    (meta / 'info.json').write_text(json.dumps(info), encoding='utf-8')


def _one_arm_fixture(tmp_path: Path, *, set_name: str = 'arm_a', prefixed: bool = False,
                     cameras: tuple[str, ...] = ('wrist', 'top')) -> tuple[Path, Path, Path]:
    """One-arm (omx_<set>, 6 joints) dataset meta, model and sets.yaml with the same cameras (P1b)."""
    from dual_arm import JOINTS
    names = [f'{set_name}_{j}' for j in JOINTS] if prefixed else list(JOINTS)
    stats = {key: {'mean': [0.0] * 6, 'std': [0.1] * 6, 'min': [-1.0] * 6, 'max': [1.0] * 6}
             for key in ('observation.state', 'action')}
    meta = _make_dataset_meta(tmp_path / 'meta_ice', state_names=names, action_names=names,
                              camera_order=cameras, stats_override=stats)
    _set_robot_type(meta, f'omx_{set_name}')
    model = _make_model_dir(tmp_path / 'ckpt_ice', config={'type': 'act', 'chunk_size': 50},
                            train_config={'batch_size': 8, 'steps': 10})
    sets_path = _make_sets_yaml(tmp_path / 'sets.yaml', tmp_path / 'data')
    sets = yaml.safe_load(sets_path.read_text(encoding='utf-8'))
    side = sets['cameras'].pop('side')
    sets['cameras'] = {c: (sets['cameras']['top'] if c == 'top' else side) for c in cameras}
    sets['sets'] = {set_name: sets['sets']['left']}
    sets_path.write_text(yaml.safe_dump(sets, sort_keys=False), encoding='utf-8')
    return meta, model, sets_path


def test_one_arm_round_create_and_check(tmp_path: Path) -> None:
    """P1b: a 6-joint ICE round with the sets.yaml cameras (here wrist before top) is archived and checks clean."""
    from dual_arm import JOINTS
    for prefixed, sub in ((False, 'plain'), (True, 'prefixed')):
        base = tmp_path / sub
        meta, model, sets_path = _one_arm_fixture(base, prefixed=prefixed)
        res = _run_cli(*_base_create_args(meta, model, sets_path, model=f'act_ice_{sub}', task='ICE',
                                          dataset_name='ice_r01', round_dir='ice_r01'),
                       '--chunk-size', '50')
        assert res.returncode == 0, res.stderr
        rdir = base / 'data' / 'models' / 'ice_r01'
        manifest = yaml.safe_load((rdir / 'manifest.yaml').read_text(encoding='utf-8'))
        expected = [f'arm_a_{j}' for j in JOINTS] if prefixed else list(JOINTS)
        assert manifest['state_joints'] == expected
        assert [img['name'] for img in manifest['images']] == ['wrist', 'top']
        assert set(manifest['cameras']) == {'top', 'wrist'}
        chk = _run_cli('check', str(rdir))
        assert chk.returncode == 0, chk.stdout + chk.stderr

        # A manifest with the dual joints or a dual task does not pass for this round.
        manifest['task'] = 'T1'
        (rdir / 'manifest.yaml').write_text(yaml.safe_dump(manifest, sort_keys=False), encoding='utf-8')
        errors = ma.check_round(rdir)
        assert any(e.field == 'task' for e in errors), errors


def test_one_arm_round_rejects_mismatch(tmp_path: Path) -> None:
    """P1b: dual task on a one-arm dataset, wrong joint order, sets.yaml cameras that differ: refused."""
    from dual_arm import JOINTS
    meta, model, sets_path = _one_arm_fixture(tmp_path)
    res = _run_cli(*_base_create_args(meta, model, sets_path, task='T1', round_dir='x1'), '--chunk-size', '50')
    assert res.returncode != 0
    assert '양팔 과제' in res.stderr

    swapped = [JOINTS[1], JOINTS[0], *JOINTS[2:]]
    bad = _make_dataset_meta(tmp_path / 'meta_bad', state_names=swapped, action_names=swapped,
                             camera_order=('wrist', 'top'),
                             stats_override=json.loads((meta / 'stats.json').read_text(encoding='utf-8')))
    _set_robot_type(bad, 'omx_arm_a')
    res = _run_cli(*_base_create_args(bad, model, sets_path, task='ICE', round_dir='x2'), '--chunk-size', '50')
    assert res.returncode != 0
    assert '한 팔 6개 관절 순서' in res.stderr

    other = _make_dataset_meta(tmp_path / 'meta_cam', state_names=list(JOINTS), action_names=list(JOINTS),
                               camera_order=('top', 'side'),
                               stats_override=json.loads((meta / 'stats.json').read_text(encoding='utf-8')))
    _set_robot_type(other, 'omx_arm_a')
    res = _run_cli(*_base_create_args(other, model, sets_path, task='ICE', round_dir='x3'), '--chunk-size', '50')
    assert res.returncode != 0
    assert 'cameras' in res.stderr
    assert not (tmp_path / 'data' / 'models').exists() or not any((tmp_path / 'data' / 'models').iterdir())
