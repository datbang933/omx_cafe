"""What the node must still know after it was switched off: finished tasks, the ice left, the error.

history.jsonl   one line when a task starts and one when it ends, written to the disk before going on.
                A task that started and has no end is given back as INTERRUPTED and is never run again.
state.json      ice {piles: [cubes in each pile], fresh: nothing taken since a person filled them,
                sure: false while a cube is under way and after a failure} and the error, until reset.
"""
from __future__ import annotations

import fcntl
import json
import os
import threading

import cafeos_rules as rules


class Store:

    def __init__(self, folder: str):
        self.folder = os.path.abspath(os.path.expanduser(folder))
        os.makedirs(self.folder, exist_ok=True)
        self._lock_file = open(os.path.join(self.folder, 'lock'), 'w', encoding='utf-8')
        try:
            fcntl.flock(self._lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self._lock_file.close()
            raise RuntimeError(f'이 기록 폴더를 쓰는 노드가 이미 켜져 있습니다: {self.folder}') from None
        self._write_lock = threading.Lock()
        self._history_path = os.path.join(self.folder, 'history.jsonl')
        self._state_path = os.path.join(self.folder, 'state.json')
        self.ice = {'piles': [], 'fresh': False, 'sure': True}
        self.error = None                 # {'task_id', 'code', 'detail'}
        self.finished: dict = {}          # task_id -> (goal, result text)
        self.broken_lines = 0
        self._read()

    def close(self) -> None:
        self._lock_file.close()

    @property
    def cubes(self) -> int:
        return sum(self.ice['piles'])

    # ---------- reading

    def _read(self) -> None:
        try:
            with open(self._state_path, encoding='utf-8') as f:
                state = json.load(f)
            self.ice, self.error = state['ice'], state['error']
        except FileNotFoundError:
            pass
        started: dict = {}
        try:
            with open(self._history_path, 'rb') as f:
                data = f.read()
        except FileNotFoundError:
            return
        for line in data.split(b'\n'):
            if not line.strip():
                continue
            try:
                item = json.loads(line)
                task_id, goal, result = item['task_id'], item['goal'], item['result']
            except (ValueError, KeyError, TypeError):
                self.broken_lines += 1    # power went while it was written
                continue
            if result is None:
                started[task_id] = goal
            else:
                started.pop(task_id, None)
                self.finished[task_id] = (goal, result)
        if data and not data.endswith(b'\n'):
            with open(self._history_path, 'ab') as f:
                f.write(b'\n')
        for task_id, goal in started.items():
            detail = '작업 도중 노드가 꺼졌습니다. 몇 개 넣었는지 모릅니다. 컵과 팔을 사람이 확인하세요'
            self.finish(task_id, goal, json.dumps(
                {'task_id': task_id, 'success': False, 'error': rules.INTERRUPTED, 'detail': detail}, ensure_ascii=False))

    # ---------- writing

    def _append(self, task_id, goal, result) -> None:
        line = json.dumps({'task_id': task_id, 'goal': goal, 'result': result}, ensure_ascii=False)
        with self._write_lock, open(self._history_path, 'a', encoding='utf-8') as f:
            f.write(line + '\n')
            f.flush()
            os.fsync(f.fileno())

    def _save_state(self) -> None:
        temp = self._state_path + '.new'
        with self._write_lock:
            with open(temp, 'w', encoding='utf-8') as f:
                json.dump({'ice': self.ice, 'error': self.error}, f, ensure_ascii=False)
                f.flush()
                os.fsync(f.fileno())
            os.replace(temp, self._state_path)

    def start(self, task_id, goal) -> None:
        """Before anything moves."""
        self._append(task_id, goal, None)

    def finish(self, task_id, goal, result: str) -> None:
        self.finished[task_id] = (goal, result)
        answer = json.loads(result)
        if not answer['success']:
            self.error = {'task_id': task_id, 'code': answer['error'], 'detail': answer.get('detail', '')}
            self._save_state()
        self._append(task_id, goal, result)

    def set_ice(self, piles, fresh: bool, sure: bool) -> None:
        self.ice = {'piles': [int(n) for n in piles if n > 0], 'fresh': fresh, 'sure': sure}
        self._save_state()

    def clear_error(self) -> None:
        self.error = None
        self._save_state()


class History(dict):
    """TaskServerNode._history that is kept on the disk too."""

    def __init__(self, store: Store, warn):
        super().__init__(store.finished)
        self._store, self._warn = store, warn

    def __setitem__(self, task_id, value) -> None:
        super().__setitem__(task_id, value)
        try:
            self._store.finish(task_id, *value)
        except OSError as exc:            # CafeOS must get its answer; after a restart this task counts as INTERRUPTED
            self._warn(f'{task_id}: 결과를 기록하지 못했습니다: {exc}')
