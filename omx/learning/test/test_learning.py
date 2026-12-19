"""learning/ 의 순수 로직 시험. LeRobot·torch·ROS 없이 돈다(SPEC-000의 U 시험과 같은 방식)."""
import contextlib
import io
import json
import math
import os
import sys
import tempfile
import unittest

LEARNING = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, LEARNING)

import export_cyclo  # noqa: E402
import make_synthetic_dataset as synth  # noqa: E402
from omx_lerobot import (  # noqa: E402
    DOF,
    DUAL_JOINTS,
    DUAL_LAYOUT,
    JOINTS,
    PRESETS,
    SETS_EXAMPLE_FILE,
    SetsInfo,
    check_feature_names,
    dataset_layout,
    layout_for_dataset,
    layout_for_dim,
    load_sets,
    observation_state,
    single_layout,
    split_action,
    train_command,
)

import numpy as np  # noqa: E402
import yaml  # noqa: E402

REPO = os.path.dirname(LEARNING)


class FeatureOrder(unittest.TestCase):

    def test_names_match_dual_joints(self):
        check_feature_names(list(DUAL_JOINTS), 'action')
        check_feature_names(list(JOINTS) * 2, 'action')

    def test_wrong_order_rejected(self):
        names = list(DUAL_JOINTS)
        names[0], names[6] = names[6], names[0]  # 왼팔·오른팔 1번 관절이 뒤바뀜
        with self.assertRaises(ValueError):
            check_feature_names(names, 'action')
        with self.assertRaises(ValueError):
            check_feature_names(list(DUAL_JOINTS)[:6], 'observation.state')

    def test_observation_state_orders_by_name(self):
        lnames = ['gripper_joint_1', 'joint5', 'joint4', 'joint3', 'joint2', 'joint1']
        rnames = [f'right_{j}' for j in JOINTS]
        state = observation_state((lnames, [6, 5, 4, 3, 2, 1]), (rnames, [7, 8, 9, 10, 11, 12]))
        self.assertEqual(state, [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12])

    def test_split_action(self):
        arms = split_action(list(range(12)))
        self.assertEqual(arms['left'], [0, 1, 2, 3, 4, 5])
        self.assertEqual(arms['right'], [6, 7, 8, 9, 10, 11])
        with self.assertRaises(ValueError):
            split_action([0.0] * 11)
        bad = [0.0] * 12
        bad[7] = math.nan
        with self.assertRaises(ValueError):
            split_action(bad)


class TrainCommand(unittest.TestCase):

    def test_act_uses_type_and_chunk(self):
        cmd = train_command('act', '/data/ds', '/out/act_t1')
        self.assertIn('--policy.type=act', cmd)
        self.assertIn('--policy.chunk_size=50', cmd)
        self.assertIn('--job_name=act_t1', cmd)
        self.assertNotIn('--policy.path=lerobot/smolvla_base', cmd)

    def test_smolvla_starts_from_pretrained(self):
        cmd = train_command('smolvla', '/data/ds', '/out/vla', steps=10, batch_size=2, extra=['--x=1'])
        self.assertIn('--policy.path=lerobot/smolvla_base', cmd)
        self.assertIn('--steps=10', cmd)
        self.assertIn('--batch_size=2', cmd)
        self.assertEqual(cmd[-1], '--x=1')

    def test_unknown_policy(self):
        with self.assertRaises(ValueError):
            train_command('nope', 'a', 'b')
        self.assertIn('act', PRESETS)


class CycloCameraKeys(unittest.TestCase):
    """Cyclo 변환기는 observation.images.rgb.<카메라>로 쓴다(2026-12-05 실제 녹화 변환 결과)."""

    def test_cyclo_keys_found_in_top_side_order(self):
        from omx_lerobot import image_keys_for
        feats = {'observation.images.rgb.side': {}, 'observation.images.rgb.top': {}, 'observation.state': {}}
        self.assertEqual(image_keys_for(feats), ['observation.images.rgb.top', 'observation.images.rgb.side'])
        self.assertEqual(image_keys_for({'observation.images.top': {}}), ['observation.images.top'])

    def test_smolvla_rename_by_camera_name(self):
        import train
        self.assertEqual(train.smolvla_rename(['observation.images.rgb.top', 'observation.images.rgb.side']),
                         {'observation.images.rgb.top': 'observation.images.camera1',
                          'observation.images.rgb.side': 'observation.images.camera2'})
        self.assertEqual(train.smolvla_rename(['observation.images.rgb.side']),
                         {'observation.images.rgb.side': 'observation.images.camera2'})

    def test_export_restores_cyclo_keys(self):
        pre = {'steps': [{'registry_name': 'rename_observations_processor', 'config': {'rename_map': {
            'observation.images.rgb.top': 'observation.images.camera1',
            'observation.images.rgb.side': 'observation.images.camera2'}}}]}
        plan = export_cyclo.rename_plan(pre)
        feats = export_cyclo.convert_features(
            {'observation.images.camera1': {}, 'observation.images.camera2': {}, 'observation.images.camera3': {}}, plan)
        self.assertEqual(sorted(feats), ['observation.images.rgb.side', 'observation.images.rgb.top'])
        export_cyclo.check_exported({'input_features': feats, 'output_features': {'action': {'shape': [DOF]}}})


class ExportCyclo(unittest.TestCase):
    PRE = {'steps': [
        {'registry_name': 'rename_observations_processor',
         'config': {'rename_map': {'observation.images.top': 'observation.images.camera1',
                                   'observation.images.side': 'observation.images.camera2'}}},
        {'registry_name': 'normalizer_processor', 'config': {'features': {
            'observation.state': {'type': 'STATE', 'shape': [6]},
            'observation.images.camera1': {}, 'observation.images.camera2': {}, 'observation.images.camera3': {}}}},
    ]}

    def test_plan_inverts_rename_map(self):
        plan = export_cyclo.rename_plan(self.PRE)
        self.assertEqual(plan, {'observation.images.camera1': 'observation.images.top',
                                'observation.images.camera2': 'observation.images.side'})

    def test_unused_cameras_dropped(self):
        plan = export_cyclo.rename_plan(self.PRE)
        feats = export_cyclo.convert_features(self.PRE['steps'][1]['config']['features'], plan)
        self.assertEqual(sorted(feats), ['observation.images.side', 'observation.images.top', 'observation.state'])

    def test_check_rejects_unmatched_or_empty_camera(self):
        ok = {'input_features': {'observation.images.top': {}}, 'output_features': {'action': {'shape': [DOF]}}}
        export_cyclo.check_exported(ok)
        with self.assertRaises(SystemExit):
            export_cyclo.check_exported({'input_features': {'observation.images.camera1': {}}})
        with self.assertRaises(SystemExit):
            export_cyclo.check_exported({**ok, 'empty_cameras': 1})
        with self.assertRaises(SystemExit):
            export_cyclo.check_exported({**ok, 'output_features': {'action': {'shape': [6]}}})


class SyntheticDemos(unittest.TestCase):
    """시험용 시연이 정책 명령 관문의 관절 범위(configs/dual_arm.example.yaml) 안에 있는지 본다."""

    def test_rollouts_reachable_and_within_gate_limits(self):
        with open(os.path.join(REPO, 'configs', 'dual_arm.example.yaml'), encoding='utf-8') as f:
            limits = yaml.safe_load(f)['limits']
        rng = np.random.default_rng(0)
        for task in ('T1', 'T2'):
            for _ in range(5):
                frames, _ = synth.rollout(task, rng)
                for f in frames:
                    for arm in ('left', 'right'):
                        q = synth.ik(arm, *f[arm])
                        for joint, v in zip(JOINTS, q):
                            lo, hi = limits[joint]
                            self.assertTrue(lo <= v <= hi, f'{task} {arm} {joint}={v:.3f} 범위 [{lo}, {hi}] 밖')

    def test_half_fold_moves_far_edge_to_near_edge(self):
        frames, info = synth.rollout('T1', np.random.default_rng(1))
        towel = synth.Towel(info['cx'], info['cy'])
        for f in frames:
            towel.step(f)
        self.assertLess(abs(towel.far - towel.near), 20)

    def test_tasks_text_is_stable(self):
        # 지시문이 바뀌면 학습한 VLA와 녹화한 데이터의 언어 입력이 어긋난다.
        from omx_lerobot import TASKS
        self.assertEqual(json.dumps(TASKS, sort_keys=True), json.dumps({
            'T1': 'fold the towel in half with both arms',
            'T2': 'fold the towel in half with both arms, then fold it in thirds',
            'ICE': 'put the ice in the cup'}, sort_keys=True))


def _single_info(names=None, robot_type='omx_arm_a', cameras=('top', 'wrist'), total_tasks=1):
    names = list(JOINTS) if names is None else names
    feats = {'observation.state': {'shape': [len(names)], 'names': names},
             'action': {'shape': [len(names)], 'names': names}}
    for c in cameras:
        feats[f'observation.images.rgb.{c}'] = {'dtype': 'video', 'shape': [240, 320, 3]}
    return {'codebase_version': 'v3.0', 'robot_type': robot_type, 'total_episodes': 5, 'total_frames': 500,
            'total_tasks': total_tasks, 'fps': 15, 'features': feats}


# 세트 이름을 코드에 박지 않는다는 것을 보이려고 일부러 left가 아닌 이름을 쓴다.
ONE_SET = SetsInfo('<시험>', ('arm_a',), ('top', 'wrist'))
TWO_SETS = SetsInfo('<시험>', ('arm_a', 'arm_b'), ('top', 'wrist'))


class SingleArm(unittest.TestCase):
    """한 팔(omx_<세트>, 6관절) 데이터셋 검사. P1(docs/plan/2026-12-19-ice-to-cup-pi05.md)."""

    def test_single_arm_names_pass_single_layout(self):
        layout = single_layout('arm_a', ('top', 'wrist'))
        self.assertEqual(layout.dof, 6)
        self.assertEqual(layout.robot_type, 'omx_arm_a')
        check_feature_names(list(JOINTS), 'action', layout)                       # Cyclo 한 팔 형식
        check_feature_names([f'arm_a_{j}' for j in JOINTS], 'action', layout)    # 접두어 형식
        # 양팔 검사(기본값)는 여전히 6관절을 거부한다: 한 팔 경로가 양팔 검사를 느슨하게 만들지 않았다.
        with self.assertRaises(ValueError):
            check_feature_names(list(JOINTS), 'action')

    def test_single_arm_wrong_order_rejected(self):
        layout = single_layout('arm_a', ('top', 'wrist'))
        names = list(JOINTS)
        names[1], names[2] = names[2], names[1]  # joint2, joint3 뒤바뀜
        with self.assertRaises(ValueError):
            check_feature_names(names, 'observation.state', layout)
        with self.assertRaises(ValueError):
            check_feature_names(list(JOINTS)[:5], 'action', layout)               # 그리퍼 빠짐
        with self.assertRaises(ValueError):
            check_feature_names([f'arm_b_{j}' for j in JOINTS], 'action', layout)  # 다른 세트 접두어
        with self.assertRaises(ValueError):
            check_feature_names(list(DUAL_JOINTS), 'action', layout)              # 양팔 12관절

    def test_layout_from_dataset(self):
        self.assertEqual(layout_for_dataset(_single_info(), ONE_SET).arms, ('arm_a',))
        # robot_type으로 세트를 고른다(세트가 둘이어도)
        layout = layout_for_dataset(_single_info(robot_type='omx_arm_b'), TWO_SETS)
        self.assertEqual((layout.arms, layout.cameras), (('arm_b',), ('top', 'wrist')))
        # 인자가 robot_type보다 앞선다
        self.assertEqual(layout_for_dataset(_single_info(), TWO_SETS, 'arm_b').arms, ('arm_b',))
        # 세트가 둘이고 robot_type으로 못 고르면 묻는다
        with self.assertRaises(ValueError):
            layout_for_dataset(_single_info(robot_type='omx_unknown'), TWO_SETS)
        with self.assertRaises(ValueError):
            layout_for_dataset(_single_info(), ONE_SET, 'nope')
        # 양팔 데이터셋은 그대로 양팔
        dual = _single_info(names=list(DUAL_JOINTS), robot_type='omx_dual')
        self.assertIs(layout_for_dataset(dual, ONE_SET), DUAL_LAYOUT)
        with self.assertRaises(ValueError):
            layout_for_dataset(_single_info(names=list(JOINTS)[:4]), ONE_SET)

    def test_example_sets_file_has_one_arm_cameras(self):
        sets = load_sets(SETS_EXAMPLE_FILE)
        self.assertIn('top', sets.cameras)
        self.assertIn('wrist', sets.cameras)

    def test_pi05_preset_uses_type_and_pretrained_path(self):
        cmd = train_command('pi05', '/data/ds', '/out/pi05_ice', repo_id='local/omx_arm_a')
        self.assertIn('--policy.type=pi05', cmd)
        self.assertIn('--policy.pretrained_path=lerobot/pi05_base', cmd)
        self.assertIn('--policy.gradient_checkpointing=true', cmd)
        self.assertIn('--policy.dtype=bfloat16', cmd)
        self.assertIn('--dataset.repo_id=local/omx_arm_a', cmd)
        self.assertFalse([c for c in cmd if c.startswith('--policy.path=')])
        self.assertFalse([c for c in cmd if c.startswith('--rename_map')])
        self.assertTrue(PRESETS['pi05'].requires_instruction)
        self.assertFalse(PRESETS['act'].requires_instruction)


class TrainDryRun(unittest.TestCase):
    """train.py --dry-run을 LeRobot 없이 meta 파일만으로 돌린다."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.sets_file = os.path.join(self.tmp.name, 'sets.yaml')
        with open(self.sets_file, 'w', encoding='utf-8') as f:
            yaml.safe_dump({'sets': {'arm_a': {}}, 'cameras': {'top': {}, 'wrist': {}}}, f)

    def _dataset(self, info, quantiles=True):
        root = os.path.join(self.tmp.name, 'ds')
        os.makedirs(os.path.join(root, 'meta'), exist_ok=True)
        with open(os.path.join(root, 'meta', 'info.json'), 'w', encoding='utf-8') as f:
            json.dump(info, f)
        q = {'q01': [0] * 6, 'q99': [1] * 6} if quantiles else {}
        with open(os.path.join(root, 'meta', 'stats.json'), 'w', encoding='utf-8') as f:
            json.dump({'observation.state': {'mean': [0] * 6, **q}, 'action': {'mean': [0] * 6, **q}}, f)
        return root

    def _run(self, *args):
        import train
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            fixed = ['--sets-file', self.sets_file, '--output', '/o/m', '--dry-run']
            code = train.main([args[0]] + fixed + list(args[1:]))
        return code, out.getvalue()

    def test_act_and_pi05_dry_run_on_single_arm(self):
        root = self._dataset(_single_info())
        code, out = self._run('act', '--dataset', root, '--val-episodes', '1')
        self.assertEqual(code, 0)
        self.assertIn('omx_arm_a(6관절)', out)
        self.assertIn('--policy.type=act', out)
        self.assertIn('--dataset.repo_id=local/omx_arm_a', out)
        self.assertIn('--dataset.episodes=[0,1,2,3]', out)
        code, out = self._run('pi05', '--dataset', root)
        self.assertEqual(code, 0)
        self.assertIn('--policy.pretrained_path=lerobot/pi05_base', out)

    def test_single_arm_wrong_order_stops_training(self):
        names = list(JOINTS)
        names[0], names[5] = names[5], names[0]
        root = self._dataset(_single_info(names=names))
        with self.assertRaises(SystemExit):
            self._run('act', '--dataset', root)

    def test_pi05_needs_task_and_quantiles(self):
        with self.assertRaises(SystemExit):
            self._run('pi05', '--dataset', self._dataset(_single_info(total_tasks=0)))
        root = self._dataset(_single_info(), quantiles=False)
        with self.assertRaises(SystemExit):
            self._run('pi05', '--dataset', root)
        code, out = self._run('pi05', '--dataset', root, '--',
                              '--policy.normalization_mapping={"ACTION": "MEAN_STD", "STATE": "MEAN_STD"}')
        self.assertEqual(code, 0)
        self.assertEqual(self._run('act', '--dataset', root)[0], 0)  # ACT는 분위수를 쓰지 않는다


class SyntheticIce(unittest.TestCase):
    """한 팔 시험용 시연(얼음 → 컵)이 관문의 관절 범위 안이고 얼음이 컵에 들어가는지 본다."""

    def test_ice_rollouts_within_gate_limits_and_end_in_cup(self):
        with open(os.path.join(REPO, 'configs', 'dual_arm.example.yaml'), encoding='utf-8') as f:
            limits = yaml.safe_load(f)['limits']
        rng = np.random.default_rng(0)
        for _ in range(20):
            frames, info = synth.ice_rollout(rng)
            ice = synth.Ice(info['ix'], info['iy'])
            for f in frames:
                ice.step(f)
                for joint, v in zip(JOINTS, synth.ik_from(synth.SINGLE_BASE, *f)):
                    lo, hi = limits[joint]
                    self.assertTrue(lo <= v <= hi, f'{joint}={v:.3f} 범위 [{lo}, {hi}] 밖')
            self.assertTrue(ice.in_cup)
            self.assertLessEqual(abs(info['ix'] - synth.ICE_CENTER[0]), synth.ICE_SPREAD)

    def test_resolve_set_follows_sets_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, 'sets.yaml')
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump({'sets': {'arm_a': {}, 'arm_b': {}}, 'cameras': {'top': {}, 'wrist': {}}}, f)
            self.assertEqual(synth.resolve_set('arm_b', path), ('arm_b', ('top', 'wrist')))
            with self.assertRaises(SystemExit):
                synth.resolve_set(None, path)  # 세트가 둘이면 골라야 한다


class SingleArmExportEval(unittest.TestCase):
    """한 팔 모델 내보내기·평가에 쓰는 순수 로직. P1b(docs/plan/2026-12-19-ice-to-cup-pi05.md)."""

    def sets_file(self, tmp, sets=('arm_a',)):
        path = os.path.join(tmp, 'sets.yaml')
        with open(path, 'w', encoding='utf-8') as f:
            yaml.safe_dump({'sets': {s: {} for s in sets}, 'cameras': {'top': {}, 'wrist': {}}}, f)
        return path

    def test_layout_for_dim(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = self.sets_file(tmp, ('arm_a', 'arm_b'))
            self.assertIs(layout_for_dim(12, sets_file=os.path.join(tmp, 'nothing.yaml')), DUAL_LAYOUT)
            layout = layout_for_dim(6, 'omx_arm_b', sets_file=path)
            self.assertEqual((layout.arms, layout.cameras, layout.dof), (('arm_b',), ('top', 'wrist'), 6))
            with self.assertRaises(ValueError):
                layout_for_dim(6, '', sets_file=path)    # 세트가 둘이면 골라야 한다
            with self.assertRaises(ValueError):
                layout_for_dim(7, '', sets_file=path)

    def test_dataset_layout_reads_sets_only_for_one_arm(self):
        dual = _single_info(names=list(DUAL_JOINTS), robot_type='omx_dual')
        self.assertIs(dataset_layout(dual, sets_file='/nonexistent/sets.yaml'), DUAL_LAYOUT)
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(dataset_layout(_single_info(), sets_file=self.sets_file(tmp)).arms, ('arm_a',))

    def test_split_action_one_arm(self):
        layout = single_layout('arm_a', ('top', 'wrist'))
        self.assertEqual(split_action([0.1] * 6, layout), {'arm_a': [0.1] * 6})
        with self.assertRaises(ValueError):
            split_action([0.1] * 12, layout)
        with self.assertRaises(ValueError):
            split_action([0.1] * 5 + [float('nan')], layout)
        self.assertEqual(layout.arm_joint_indices(), [0, 1, 2, 3, 4])
        self.assertEqual(layout.gripper_indices(), [5])
        self.assertEqual(DUAL_LAYOUT.arm_joint_indices(), [0, 1, 2, 3, 4, 6, 7, 8, 9, 10])

    def test_export_check_one_arm(self):
        layout = single_layout('arm_a', ('top', 'wrist'))
        ok = {'input_features': {'observation.images.rgb.top': {}, 'observation.images.rgb.wrist': {}},
              'output_features': {'action': {'shape': [6]}}}
        export_cyclo.check_exported(ok, layout)
        with self.assertRaises(SystemExit):          # 6차원 모델을 양팔로 내보내지 않는다
            export_cyclo.check_exported(ok)
        with self.assertRaises(SystemExit):          # 12차원은 한 팔이 아니다
            export_cyclo.check_exported({**ok, 'output_features': {'action': {'shape': [12]}}}, layout)
        with self.assertRaises(SystemExit):          # 양팔의 side는 한 팔 카메라가 아니다
            export_cyclo.check_exported({**ok, 'input_features': {'observation.images.rgb.side': {}}}, layout)
        # SmolVLA처럼 camera1/2로 학습한 한 팔 모델: top, wrist로 되돌린다.
        plan = export_cyclo.rename_plan({'steps': [{'registry_name': 'rename_observations_processor', 'config': {
            'rename_map': {'observation.images.rgb.top': 'observation.images.camera1',
                           'observation.images.rgb.wrist': 'observation.images.camera2'}}}]})
        feats = export_cyclo.convert_features({'observation.images.camera1': {}, 'observation.images.camera2': {},
                                               'observation.images.camera3': {}}, plan, layout)
        self.assertEqual(sorted(feats), ['observation.images.rgb.top', 'observation.images.rgb.wrist'])

    def test_model_layout_from_action_shape_and_repo_id(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = self.sets_file(tmp, ('arm_a', 'arm_b'))
            with open(os.path.join(tmp, 'train_config.json'), 'w', encoding='utf-8') as f:
                json.dump({'dataset': {'repo_id': 'local/omx_arm_b'}}, f)
            cfg = {'output_features': {'action': {'shape': [6]}}}
            self.assertEqual(export_cyclo.model_layout(tmp, cfg, sets_file=path).arms, ('arm_b',))
            self.assertEqual(export_cyclo.model_layout(tmp, cfg, 'arm_a', path).arms, ('arm_a',))
            self.assertIs(export_cyclo.model_layout(tmp, {'output_features': {'action': {'shape': [12]}}}),
                          DUAL_LAYOUT)
            self.assertIs(export_cyclo.model_layout(tmp, {}), DUAL_LAYOUT)   # 예전 체크포인트


if __name__ == '__main__':
    unittest.main()
