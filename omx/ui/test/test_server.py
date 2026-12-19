"""Unit tests for ui/server.py: the commands it builds, the paths it accepts and the progress it reads.

    python3 -m unittest discover -s ui/test
"""
import importlib
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

UI = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(UI))
sys.path.insert(0, str(UI.parent / 'scripts'))

from dual_arm import DUAL_JOINTS  # noqa: E402


class ServerTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        os.environ['OMX_CYCLO_DIR'] = cls.tmp.name
        import server
        cls.s = importlib.reload(server)
        cls.ws = Path(cls.tmp.name) / 'docker' / 'workspace'
        (cls.ws / 'lerobot').mkdir(parents=True)
        (cls.ws / 'model' / 'lerobot').mkdir(parents=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def dataset(self, name, names=None, version='v3.0'):
        meta = self.ws / 'lerobot' / name / 'meta'
        meta.mkdir(parents=True, exist_ok=True)
        names = list(DUAL_JOINTS) if names is None else names
        info = {'codebase_version': version, 'total_episodes': 4, 'total_frames': 400, 'fps': 30,
                'robot_type': 'omx_dual',
                'features': {'observation.state': {'names': names}, 'action': {'names': names},
                             'observation.images.top': {}, 'observation.images.side': {}}}
        (meta / 'info.json').write_text(json.dumps(info))
        return f'/workspace/lerobot/{name}'

    def checkpoint(self, model, step='last'):
        pm = self.ws / 'model' / 'lerobot' / model / 'checkpoints' / step / 'pretrained_model'
        pm.mkdir(parents=True, exist_ok=True)
        (pm / 'config.json').write_text('{"type": "act"}')
        (pm / 'train_config.json').write_text(json.dumps({'policy': {'type': 'act'}, 'steps': 100,
                                                          'dataset': {'root': '/workspace/lerobot/x'}}))
        return f'/workspace/model/lerobot/{model}/checkpoints/{step}/pretrained_model'

    # ------------------------------------------------------------ ./omx commands

    CFG = {'sets': ['left', 'right'], 'cameras': ['top', 'side'], 'poses': ['start', 'end', 'wait']}
    OFF = {'arms_up': False}

    def test_start_two_sets_guard_on(self):
        label, args = self.s.omx_command({'cmd': 'start', 'sets': ['right', 'left'], 'guard': True}, self.CFG, self.OFF)
        self.assertEqual(args, ['start', 'left', 'right', '-y', '--guard'])

    def test_start_two_sets_guard_off_is_explicit(self):
        _, args = self.s.omx_command({'cmd': 'start', 'sets': ['left', 'right'], 'no_leader': True}, self.CFG, self.OFF)
        self.assertEqual(args, ['start', 'left', 'right', '-y', '--no-leader', '--no-guard'])

    def test_start_one_set_has_no_guard_flag(self):
        _, args = self.s.omx_command({'cmd': 'start', 'sets': ['left'], 'guard': True, 'no_ui': True}, self.CFG, self.OFF)
        self.assertEqual(args, ['start', 'left', '-y', '--no-ui'])

    def test_start_rejects_unknown_set_and_options(self):
        with self.assertRaises(self.s.BadRequest):
            self.s.omx_command({'cmd': 'start', 'sets': ['left; rm -rf /']}, self.CFG, self.OFF)
        with self.assertRaises(self.s.BadRequest):
            self.s.omx_command({'cmd': 'start', 'sets': []}, self.CFG, self.OFF)
        _, args = self.s.omx_command({'cmd': 'start', 'sets': ['left'], 'extra': '--evil'}, self.CFG, self.OFF)
        self.assertNotIn('--evil', args)

    def test_pose_only_known_names(self):
        self.assertEqual(self.s.omx_command({'cmd': 'pose', 'pose': 'start'}, self.CFG, self.OFF)[1],
                         ['pose', 'start', '-y'])
        with self.assertRaises(self.s.BadRequest):
            self.s.omx_command({'cmd': 'pose', 'pose': 'fly'}, self.CFG, self.OFF)

    def test_joints_only_with_arms_off(self):
        self.assertEqual(self.s.omx_command({'cmd': 'joints'}, self.CFG, self.OFF)[1], ['joints', '--once'])
        with self.assertRaises(self.s.BadRequest):
            self.s.omx_command({'cmd': 'joints'}, self.CFG, {'arms_up': True})

    def test_unknown_command(self):
        for cmd in ('setup', 'ports', 'guard', 'stop', None):
            with self.assertRaises(self.s.BadRequest):
                self.s.omx_command({'cmd': cmd}, self.CFG, self.OFF)

    def test_status_script_does_not_match_itself(self):
        # The status script runs as "sh -s" with the script on standard input, and every pgrep
        # pattern uses [.] so that no command line containing the pattern can match it.
        for line in self.s.STATUS_SCRIPT.splitlines():
            if 'has ' in line and "'" in line:
                self.assertIn('[.]', line)

    # ------------------------------------------------------------ learning

    def test_host_path_stays_in_workspace(self):
        self.assertEqual(self.s.host_path('/workspace/lerobot/a'), self.ws / 'lerobot' / 'a')
        for bad in ('/etc/passwd', '/workspace/../etc', '/workspace/lerobot/../../x', 'lerobot/a', None):
            with self.assertRaises(self.s.BadRequest):
                self.s.host_path(bad)

    def test_train_command(self):
        ds = self.dataset('good')
        kind, label, args, meta = self.s.learn_command(
            {'kind': 'train', 'policy': 'act', 'dataset': ds, 'name': 'act_t1', 'steps': '500', 'val_episodes': '1'})
        self.assertEqual(args, ['learning/train.py', 'act', '--dataset', ds, '--output', '/workspace/model/lerobot/act_t1',
                                '--steps', '500', '--batch-size', '16', '--val-episodes', '1'])
        self.assertEqual(meta['total_steps'], 500)

    def test_train_rejects_bad_names_and_existing_output(self):
        ds = self.dataset('good2')
        for name in ('', '../x', 'a b', '-rf', 'x' * 81):
            with self.assertRaises(self.s.BadRequest):
                self.s.learn_command({'kind': 'train', 'policy': 'act', 'dataset': ds, 'name': name})
        self.checkpoint('taken')
        with self.assertRaises(self.s.BadRequest):
            self.s.learn_command({'kind': 'train', 'policy': 'act', 'dataset': ds, 'name': 'taken'})
        with self.assertRaises(self.s.BadRequest):
            self.s.learn_command({'kind': 'train', 'policy': 'pi0', 'dataset': ds, 'name': 'n'})

    def test_eval_export_synth(self):
        ds = self.dataset('evalds')
        ck = self.checkpoint('m1', '000500')
        _, label, args, _ = self.s.learn_command({'kind': 'eval', 'model': ck, 'dataset': ds})
        self.assertEqual(args[:2], ['learning/offline_eval.py', '--model'])
        self.assertIn('m1/000500', label)
        _, _, args, meta = self.s.learn_command({'kind': 'export', 'model': ck, 'name': 'm1_cyclo'})
        self.assertEqual(meta['output'], '/workspace/model/lerobot/m1_cyclo')
        _, _, args, _ = self.s.learn_command({'kind': 'synth', 'name': 'syn', 'episodes': '3', 'task': 'T2'})
        self.assertEqual(args, ['learning/make_synthetic_dataset.py', '--root', '/workspace/lerobot/syn',
                                '--episodes', '3', '--task', 'T2'])

    def test_scan_flags_wrong_joint_order(self):
        self.dataset('ordered')
        self.dataset('swapped', names=list(reversed(DUAL_JOINTS)))
        self.dataset('old', version='v2.1')
        found = {d['name']: d for d in self.s.scan_datasets()}
        self.assertEqual(found['lerobot/ordered']['problem'], '')
        self.assertEqual(found['lerobot/ordered']['cameras'], ['top', 'side'])
        self.assertNotEqual(found['lerobot/swapped']['problem'], '')
        self.assertIn('v3.0', found['lerobot/old']['problem'])

    def test_scan_accepts_one_arm_dataset(self):
        """P1b: a 6-joint omx_<set> dataset (set and cameras from configs/sets.yaml) is not flagged."""
        sets = self.s.omx_lerobot.load_sets()
        robot = f'omx_{sets.sets[0]}'
        joints = list(self.s.omx_lerobot.JOINTS)
        for name, names in (('one_arm', joints), ('one_arm_swapped', [joints[1], joints[0], *joints[2:]])):
            meta = self.ws / 'lerobot' / name / 'meta'
            meta.mkdir(parents=True, exist_ok=True)
            feats = {'observation.state': {'shape': [6], 'names': names}, 'action': {'shape': [6], 'names': names}}
            feats.update({f'observation.images.rgb.{c}': {} for c in sets.cameras})
            (meta / 'info.json').write_text(json.dumps({
                'codebase_version': 'v3.0', 'total_episodes': 2, 'total_frames': 20, 'fps': 15,
                'robot_type': robot, 'features': feats}))
        found = {d['name']: d for d in self.s.scan_datasets()}
        self.assertEqual(found['lerobot/one_arm']['problem'], '')
        self.assertEqual(found['lerobot/one_arm']['cameras'], list(sets.cameras))
        self.assertNotEqual(found['lerobot/one_arm_swapped']['problem'], '')

    def test_scan_models(self):
        self.checkpoint('scanme', '001000')
        self.checkpoint('scanme', 'last')
        m = {x['name']: x for x in self.s.scan_models()}['scanme']
        self.assertEqual([c['name'] for c in m['checkpoints']], ['001000', 'last'])
        self.assertEqual(m['policy'], 'act')

    def test_parse_progress(self):
        lines = [
            '$ python -u learning/train.py act ...',
            'INFO 2026-12-05 ot_train.py:618 step:200 smpl:3K ep:13 epch:0.40 loss:0.712 grdn:12.1 lr:1.0e-05',
            'INFO 2026-12-05 ot_train.py:618 step:400 smpl:6K ep:26 epch:0.80 loss:0.501 grdn:9.8 lr:1.0e-05',
            'INFO 2026-12-05 ot_train.py:618 step:600 smpl:10K ep:40 epch:1.20 loss:0.333 grdn:7.0 lr:1.0e-05',
            '[omx-panel] exit 0',
        ]
        p = self.s.parse_progress(lines)
        self.assertEqual(p['step'], 600)
        self.assertEqual(p['loss'], [[200, 0.712], [400, 0.501], [600, 0.333]])
        self.assertEqual(p['exit'], 0)
        self.assertIsNone(self.s.parse_progress(lines[:2])['exit'])

    def test_long_log_with_progress_bar(self):
        jobs = self.ws / 'omx_ui' / 'jobs'
        jobs.mkdir(parents=True, exist_ok=True)
        jid = '20261205-150000-train'
        (jobs / f'{jid}.json').write_text(json.dumps({'id': jid, 'kind': 'train', 'total_steps': 60000}))
        parts = ['$ python -u learning/train.py act ...\n']
        for step in range(1, 60001):
            parts.append(f'\rTraining:  {step * 100 // 60000}%|#   | {step}/60000 [00:01<00:01, 16.0step/s]')
            if step % 200 == 0:
                parts.append(f'INFO ot_train.py:618 step:{step} smpl:1K ep:1 epch:0.1 loss:{1 / step:.6f} grdn:1\n')
        parts.append('[omx-panel] exit 0\n')
        (jobs / f'{jid}.log').write_text(''.join(parts))
        learn = self.s.Learning()
        d = learn.job(jid, 0)
        self.assertLessEqual(len(d['lines']), self.s.SEND_LINES)
        self.assertLess(d['next'], 400)            # progress bar updates folded into their lines
        self.assertEqual(d['progress']['step'], 60000)
        self.assertEqual(len(d['progress']['loss']), 300)
        self.assertEqual(d['progress']['exit'], 0)
        self.assertEqual(learn.job(jid, d['next'])['lines'], [])
        self.assertIs(learn.read_log(jobs / f'{jid}.log')[0], learn.cache[1])   # unchanged file read once

    # ------------------------------------------------------------ Cyclo recording, conversion, inference

    TASK = {'task_num': '3', 'task_name': 'towel_t1', 'instruction': ' fold the towel  in half '}

    def test_record_calls(self):
        calls = self.s.cyclo_calls({'op': 'record', 'action': 'save', 'task': self.TASK})
        self.assertEqual([c['command'] for c in calls], ['STOP_SEGMENT', 'FINISH_EPISODE'])
        task = calls[0]['task']
        self.assertEqual(task, {'task_num': '3', 'task_name': 'towel_t1', 'task_type': 'record',
                                'task_instruction': ['fold the towel in half'], 'control_hz': 100})
        self.assertEqual([c['command'] for c in self.s.cyclo_calls({'op': 'record', 'action': 'prepare', 'task': self.TASK})],
                         ['SET_TASK_INFO', 'PREPARE_SESSION'])
        no_instr = self.s.cyclo_calls({'op': 'record', 'action': 'start', 'task': {'task_num': '1', 'task_name': 'x'}})
        self.assertEqual(no_instr[0]['task']['task_instruction'], ['x'])

    def test_discard_targets_the_episode(self):
        calls = self.s.cyclo_calls({'op': 'record', 'action': 'discard', 'task': self.TASK, 'episode': 4})
        self.assertEqual((calls[0]['command'], calls[0]['segment_index']), ('DISCARD_EPISODE', 5))
        for bad in (None, -1, '2', True):
            with self.assertRaises(self.s.BadRequest):
                self.s.cyclo_calls({'op': 'record', 'action': 'discard', 'task': self.TASK, 'episode': bad})

    def test_record_rejects_bad_task_and_actions(self):
        for task in ({'task_num': '', 'task_name': 'a'}, {'task_num': '1', 'task_name': '../x'},
                     {'task_num': '1', 'task_name': 'a b'}, None):
            with self.assertRaises(self.s.BadRequest):
                self.s.cyclo_calls({'op': 'record', 'action': 'start', 'task': task})
        for action in ('finish', 'FINISH', 'delete', None):
            with self.assertRaises(self.s.BadRequest):
                self.s.cyclo_calls({'op': 'record', 'action': action, 'task': self.TASK})
        with self.assertRaises(self.s.BadRequest):
            self.s.cyclo_calls({'op': 'command', 'command': 'START_INFERENCE'})

    def test_convert_calls(self):
        recs = [{'name': 'Task_3_towel_t1_MCAP'}]
        calls = self.s.cyclo_calls({'op': 'convert', 'folder': 'Task_3_towel_t1_MCAP', 'fps': 30}, recordings=recs)
        c = calls[0]
        self.assertEqual((c['command'], c['conversion_fps'], c['convert_v30'], c['convert_v21']), ('CONVERT_MP4', 30, True, False))
        self.assertEqual(c['task']['task_instruction'], [])      # no merge of several folders
        for body in ({'op': 'convert', 'folder': 'other'}, {'op': 'convert', 'folder': 'Task_3_towel_t1_MCAP', 'fps': 61},
                     {'op': 'convert', 'folder': '../../etc'}):
            with self.assertRaises(self.s.BadRequest):
                self.s.cyclo_calls(body, recordings=recs)

    def test_infer_calls(self):
        ck = self.checkpoint('infer_model')
        cat = [{'policy_id': 'lerobot:act', 'requires_instruction': False},
               {'policy_id': 'lerobot:smolvla', 'requires_instruction': True}]
        body = {'op': 'infer', 'action': 'start', 'model': ck, 'policy_id': 'lerobot:act', 'mode': 'simulation'}
        t = self.s.cyclo_calls(body, catalog=cat)[0]['task']
        self.assertEqual((t['policy_path'], t['inference_mode'], t['tags'], t['service_type'], t['initial_pose_sync']),
                         (ck, 'simulation', ['inference_mode:simulation'], 'lerobot', False))
        for bad in (dict(body, mode='real'), dict(body, policy_id='groot:n17'), dict(body, policy_id='lerobot:smolvla'),
                    dict(body, model='/workspace/model/lerobot/none'), dict(body, initial_pose_sync=True, robot_type='omx_dual'),
                    dict(body, inference_hz=101)):
            with self.assertRaises(self.s.BadRequest):
                self.s.cyclo_calls(bad, catalog=cat)
        self.assertEqual(self.s.cyclo_calls({'op': 'infer', 'action': 'stop'})[0]['command'], 'STOP_INFERENCE')
        fin = self.s.cyclo_calls({'op': 'infer', 'action': 'finish'})[0]
        self.assertEqual((fin['command'], fin['task']['task_type']), ('FINISH', 'inference'))

    def test_scan_recordings(self):
        raw = self.ws / 'rosbag2' / 'Task_9_scan_MCAP'
        for i, status in ((0, 'done'), (2, 'running')):
            (raw / str(i)).mkdir(parents=True, exist_ok=True)
            (raw / str(i) / 'episode_info.json').write_text(json.dumps({'robot_type': 'omx_dual', 'transcoding_status': status}))
        (raw / '.cyclo_cache').mkdir(exist_ok=True)
        meta = self.ws / 'lerobot' / 'Task_9_scan_MCAP_lerobot_v30' / 'meta'
        meta.mkdir(parents=True, exist_ok=True)
        (meta / 'info.json').write_text(json.dumps({'total_episodes': 1}))
        r = {x['name']: x for x in self.s.scan_recordings()}['Task_9_scan_MCAP']
        self.assertEqual((r['episodes'], r['encoding'], r['converted_episodes'], r['robot']), (2, 1, 1, 'omx_dual'))

    def test_events_state(self):
        on = {'bridge': True, 'guard': True, 'counts': {'guard_event:reject': 2}}
        end = {'bridge': True, 'guard': True, 'counts': {'guard_event:reject': 3, 'guard_event:hold': 1}}
        self.assertEqual(self.s.events_state(on, end), ('ok', {'guard_event:reject': 1, 'guard_event:hold': 1}))
        self.assertEqual(self.s.events_state(on, dict(end, bridge=False))[0], 'unknown')
        self.assertEqual(self.s.events_state(dict(on, counts=None), end)[0], 'unknown')
        self.assertEqual(self.s.events_state(dict(on, guard=False), end)[0], 'guard_off')

    def recorder(self, script):
        """A Recorder whose Cyclo calls run `script(calls)` instead of the agent."""
        rec = self.s.Recorder()
        rec.snapshot = staticmethod(lambda: {'bridge': True, 'guard': True, 'counts': {}})
        self.calls = []

        def fake(calls):
            self.calls.append([c['command'] for c in calls])
            return script(calls) or {'success': True, 'message': '', 'results': []}
        self.orig = self.s.run_calls
        self.s.run_calls = fake
        self.addCleanup(setattr, self.s, 'run_calls', self.orig)
        return rec

    def make_episode(self, folder, index):
        (folder / str(index)).mkdir(parents=True, exist_ok=True)
        (folder / str(index) / 'episode_info.json').write_text('{"transcoding_status": "done"}')

    def test_recorder_finds_the_saved_folder(self):
        task = self.s.record_task({'task_num': '4', 'task_name': 'rec'})
        folder = self.s.task_folder(task)
        self.make_episode(folder, 0)
        self.make_episode(folder, 2)

        def script(calls):
            if calls[0]['command'] == 'STOP_SEGMENT':
                self.make_episode(folder, 3)
        rec = self.recorder(script)
        self.assertTrue(rec.start(task, 0)['success'])
        out = rec.save(task)
        self.assertEqual((out['episode']['index'], out['episode']['events_state']), (3, 'ok'))
        self.assertEqual([e['index'] for e in rec.load(folder.name)['episodes']], [3])
        self.assertEqual(self.calls, [['START_SEGMENT'], ['STOP_SEGMENT', 'FINISH_EPISODE']])

    def test_recorder_without_new_folder_reports_no_index(self):
        task = self.s.record_task({'task_num': '5', 'task_name': 'rec'})
        rec = self.recorder(lambda calls: None)
        rec.start(task, 0)
        orig = self.s.time.monotonic
        t = [0.0]
        self.s.time.monotonic = lambda: t.__setitem__(0, t[0] + 100) or t[0]   # the 15 s wait passes at once
        self.addCleanup(setattr, self.s.time, 'monotonic', orig)
        out = rec.save(task)
        self.assertIsNone(out['episode']['index'])
        self.assertIn('찾지 못했습니다', out['message'])

    def test_recorder_discard_checks_the_folder(self):
        task = self.s.record_task({'task_num': '6', 'task_name': 'rec'})
        folder = self.s.task_folder(task)
        for i in (0, 1):
            self.make_episode(folder, i)

        def script(calls):
            if calls[0]['command'] == 'DISCARD_EPISODE':
                import shutil
                shutil.rmtree(folder / str(calls[0]['segment_index'] - 1))
        rec = self.recorder(script)
        self.s.AGENT.state = lambda: {'recording': {'task_info': {'task_num': '6', 'task_name': 'rec'}}}
        self.addCleanup(delattr, self.s.AGENT, 'state')
        with self.assertRaises(self.s.BadRequest):
            rec.discard(task, 5, 'grasp_miss')          # no such episode
        with self.assertRaises(self.s.BadRequest):
            rec.discard(task, 1, 'because')             # unknown reason
        out = rec.discard(task, 1, 'grasp_miss')
        self.assertTrue(out['success'], out)
        self.assertEqual(sorted(self.s.saved_episodes(folder)), [0])
        self.assertEqual(rec.load(folder.name)['episodes'][-1]['discarded'], 'grasp_miss')

    def test_recorder_discard_prepares_another_task_first(self):
        task = self.s.record_task({'task_num': '8', 'task_name': 'rec'})
        folder = self.s.task_folder(task)
        self.make_episode(folder, 0)
        state = {'task_info': {'task_num': '1', 'task_name': 'other'}}

        def script(calls):
            if calls[0]['command'] == 'SET_TASK_INFO':
                state['task_info'] = {'task_num': '8', 'task_name': 'rec'}
            if calls[0]['command'] == 'DISCARD_EPISODE':
                import shutil
                shutil.rmtree(folder / '0')
        rec = self.recorder(script)
        self.s.AGENT.state = lambda: {'recording': dict(state)}
        self.addCleanup(delattr, self.s.AGENT, 'state')
        self.assertTrue(rec.discard(task, 0, 'other')['success'])
        self.assertEqual(self.calls, [['SET_TASK_INFO', 'PREPARE_SESSION'], ['DISCARD_EPISODE']])

    def test_parse_progress_reads_the_progress_bar(self):
        lines = ['Training:  98%|█████████▊| 391/400 [00:33<00:00, 16.18step/s]',
                 'INFO step:200 smpl:3K ep:1 epch:0.1 loss:1.0 grdn:1',
                 'Training:  12%|█▏        | 247/2000 [00:20<02:10, 13.4step/s]']
        self.assertEqual(self.s.parse_progress(lines)['step'], 247)


if __name__ == '__main__':
    unittest.main()


class CycloAgentTest(unittest.TestCase):
    """scripts/cyclo_agent.py without ROS: message filling and the command list."""

    @classmethod
    def setUpClass(cls):
        import cyclo_agent
        cls.a = cyclo_agent

    class Msg:
        FIELDS = {'task_num': 'string', 'task_instruction': 'sequence<string>', 'control_hz': 'uint16',
                  'initial_pose_sync': 'boolean', 'chunk_align_window_s': 'double'}

        def get_fields_and_field_types(self):
            return self.FIELDS

    def test_fill_coerces_and_refuses_unknown_fields(self):
        m = self.a.fill(self.Msg(), {'task_num': 7, 'task_instruction': ('a', 1), 'control_hz': '100',
                                     'initial_pose_sync': 0, 'chunk_align_window_s': '0.3'})
        self.assertEqual((m.task_num, m.task_instruction, m.control_hz, m.initial_pose_sync, m.chunk_align_window_s),
                         ('7', ['a', '1'], 100, False, 0.3))
        with self.assertRaises(ValueError):
            self.a.fill(self.Msg(), {'policy_path_typo': 'x'})

    def test_plain(self):
        m = self.a.fill(self.Msg(), {'task_num': '1', 'task_instruction': ['x'], 'control_hz': 1,
                                     'initial_pose_sync': True, 'chunk_align_window_s': float('nan')})
        self.assertEqual(self.a.plain(m)['chunk_align_window_s'], None)
        self.assertEqual(self.a.plain(m)['task_instruction'], ['x'])

    def test_panel_commands_are_allowed_by_the_agent(self):
        import server
        names = set()
        for action in server.RECORD_ACTIONS:
            names.update(server.RECORD_ACTIONS[action])
        names.update({'DISCARD_EPISODE', 'CONVERT_MP4', 'START_INFERENCE', 'RESUME_INFERENCE', 'STOP_INFERENCE', 'FINISH'})
        self.assertLessEqual(names, set(self.a.COMMANDS))
