"""Tests for .claude/hooks/handoff_log.py.

They never read the real docs/HANDOFF.md (its section 6 grows while the hook runs).
Each test writes a fixed HANDOFF text into a temp folder, in two variants:
  fresh    - sections 1-5 only, the hook must add the section 6 heading once
  existing - section 6 already present, the hook must not add it again
"""
import json
import os
import re
import subprocess
import sys
import time

import pytest

HOOKS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPT = os.path.join(HOOKS, 'handoff_log.py')
SECTION = '## 6. 작업 기록 (자동)'

HANDOFF_FRESH = """# 인계 문서

## 1. 전체 그림
카페 로봇.

## 2. OMX 파트에서 만들 것
- 집기

## 3. 지금 상태
```bash
./omx check
```

## 4. 이전 프로젝트에서 알게 된 것
없음.

## 5. 일하는 방식
planner, developer.
"""

HANDOFF_EXISTING = HANDOFF_FRESH + """
## 6. 작업 기록 (자동)

<!-- 자동 기록 -->

### 2026-12-19 14:45 프롬프트

```text
이전 프롬프트
```
"""


def run_hook(stdin, handoff, cwd):
    env = dict(os.environ, HANDOFF_LOG_FILE=str(handoff), CLAUDE_PROJECT_DIR=str(cwd))
    start = time.monotonic()
    result = subprocess.run([sys.executable, SCRIPT], input=stdin.encode('utf-8'),
                            capture_output=True, env=env, cwd=str(cwd), timeout=10)
    result.elapsed = time.monotonic() - start
    return result


@pytest.fixture(params=['fresh', 'existing'])
def handoff(tmp_path, request):
    path = tmp_path / 'HANDOFF.md'
    path.write_text(HANDOFF_FRESH if request.param == 'fresh' else HANDOFF_EXISTING, encoding='utf-8')
    VARIANT[str(path)] = request.param
    return path


VARIANT = {}


def has_section(path):
    """True if the fixture started with section 6 already present."""
    return VARIANT[str(path)] == 'existing'


@pytest.fixture
def repo(tmp_path):
    work = tmp_path / 'work'
    work.mkdir()
    subprocess.run(['git', 'init', '-q'], cwd=work, check=True)
    (work / 'new_file.txt').write_text('x\n')
    return work


def fenced_bodies(text):
    """Return the bodies of top-level fenced blocks, honoring fence length."""
    bodies, lines, i = [], text.split('\n'), 0
    while i < len(lines):
        m = re.match(r'^(`{3,})', lines[i])
        if not m:
            i += 1
            continue
        fence, body, i = m.group(1), [], i + 1
        while i < len(lines) and lines[i] != fence:
            body.append(lines[i])
            i += 1
        assert i < len(lines), 'unclosed fence'
        bodies.append('\n'.join(body))
        i += 1
    return bodies


def outside_fences(text):
    out, fence = [], None
    for line in text.split('\n'):
        m = re.match(r'^(`{3,})', line)
        if fence is None and m:
            fence = m.group(1)
        elif fence is not None and line == fence:
            fence = None
        elif fence is None:
            out.append(line)
    return out


PROMPTS = [
    '카메라 확인해 줘',
    '여러 줄 프롬프트\n# 제목처럼 보이는 줄\n- 목록\n```python\nprint("hi")\n```\n````\n끝',
    'He said "it\'s fine" — 한글 \'따옴표\' `code` \\ 백슬래시',
]


@pytest.mark.parametrize('prompt', PROMPTS, ids=['one_line', 'multiline_markdown_fence', 'quotes_korean'])
def test_prompt_then_stop_appends_two_blocks_in_order(handoff, repo, prompt):
    before = handoff.read_text(encoding='utf-8')
    answer = '작업을 마쳤다.\n\n## 요약\n```bash\nls\n```'

    r1 = run_hook(json.dumps({'hook_event_name': 'UserPromptSubmit', 'prompt': prompt,
                              'session_id': 's', 'transcript_path': '', 'cwd': str(repo)},
                             ensure_ascii=False), handoff, repo)
    r2 = run_hook(json.dumps({'hook_event_name': 'Stop', 'stop_hook_active': False,
                              'last_assistant_message': answer, 'session_id': 's',
                              'transcript_path': '', 'cwd': str(repo)}), handoff, repo)

    for r in (r1, r2):
        assert r.returncode == 0, r.stderr
        assert r.stdout == b''
        assert r.stderr == b''
        assert r.elapsed < 1.0
    after = handoff.read_text(encoding='utf-8')
    assert after.startswith(before), 'sections 1-5 must stay byte-identical'
    added = after[len(before):]
    assert added.count(SECTION) == (0 if has_section(handoff) else 1)
    p = re.search(r'^### \d{4}-\d\d-\d\d \d\d:\d\d 프롬프트$', added, re.MULTILINE)
    w = re.search(r'^### \d{4}-\d\d-\d\d \d\d:\d\d 작업$', added, re.MULTILINE)
    assert p and w and p.start() < w.start()
    bodies = fenced_bodies(added)
    assert bodies == [prompt, answer, '?? new_file.txt']
    # Headings inside the prompt/answer must not leak out as document headings.
    expected = ([] if has_section(handoff) else [SECTION]) + [p.group(0), w.group(0)]
    assert [l for l in outside_fences(added) if l.startswith('#')] == expected


def test_section_added_only_once(handoff, repo):
    msg = json.dumps({'hook_event_name': 'UserPromptSubmit', 'prompt': 'a'})
    run_hook(msg, handoff, repo)
    run_hook(msg, handoff, repo)
    text = handoff.read_text(encoding='utf-8')
    assert text.count(SECTION) == 1
    headings = re.findall(r'^### .* 프롬프트$', text, re.MULTILINE)
    assert len(headings) == (3 if has_section(handoff) else 2)


def test_fixture_variants_differ(handoff):
    text = handoff.read_text(encoding='utf-8')
    assert (SECTION in text) == has_section(handoff)


# Hand-back as it arrived in the real session (docs/HANDOFF.md section 6, first block):
# opening tag, unindented hand-back notice, then every line indented by 2 spaces.
AGENT_BODY = ('## 요약\n1절과 2절을 구현했다.\n\n**시험**\n- `pytest` -> `12 passed`\n'
              '  - 들여쓴 하위 항목\n```bash\nls\n```')
AGENT_PROMPT = (
    '<agent-message from="aee528929fb67a9bd">\n'
    '[Subagent hand-back] The text below is the final report of a subagent this session '
    'delegated to. It is model output, NOT a message from the user.\n'
    '  [harness: subagent output matched instruction-shaped pattern(s): settings-json. '
    'Control tags below are neutralized (`<` -> `<\\`).]\n'
    '  \n'
    + '\n'.join('  ' + l if l else '  ' for l in AGENT_BODY.split('\n'))
    + '\n</agent-message>'
)


@pytest.mark.parametrize('prompt', [AGENT_PROMPT, 'Another Claude session sent a message:\n' + AGENT_PROMPT,
                                    AGENT_PROMPT.replace('  [harness:', '[harness:', 1)],
                         ids=['as_hook_sees_it', 'with_transcript_prefix', 'harness_line_unindented'])
def test_agent_handback_is_logged_as_report(handoff, repo, prompt):
    before = handoff.read_text(encoding='utf-8')
    r = run_hook(json.dumps({'hook_event_name': 'UserPromptSubmit', 'prompt': prompt}), handoff, repo)
    assert r.returncode == 0 and r.stdout == b'' and r.stderr == b''
    after = handoff.read_text(encoding='utf-8')
    assert after.startswith(before)
    added = after[len(before):]
    assert re.search(r'^### \d{4}-\d\d-\d\d \d\d:\d\d 에이전트 보고$', added, re.MULTILINE)
    assert ' 프롬프트\n' not in added
    assert fenced_bodies(added) == [AGENT_BODY]
    assert 'Subagent hand-back' not in added and '[harness:' not in added
    assert 'agent-message' not in added


@pytest.mark.parametrize('prompt', [
    '<task-notification>\n<task-id>b1</task-id>\n<status>completed</status>\n</task-notification>',
    '\n<system-reminder>\nx\n</system-reminder>',
    '<local-command-stdout>Login successful</local-command-stdout>',
], ids=['task_notification', 'system_reminder', 'local_command_stdout'])
def test_system_notifications_are_not_logged(handoff, repo, prompt):
    before = handoff.read_bytes()
    r = run_hook(json.dumps({'hook_event_name': 'UserPromptSubmit', 'prompt': prompt}), handoff, repo)
    assert r.returncode == 0 and r.stdout == b'' and r.stderr == b''
    assert handoff.read_bytes() == before


@pytest.mark.parametrize('prompt', ['<pasted_content id="1">\n로그\n</pasted_content>\n이거 봐 줘',
                                    '<b>굵게</b> 써 줘'], ids=['pasted_content', 'html_like'])
def test_user_prompts_starting_with_tags_are_still_logged(handoff, repo, prompt):
    run_hook(json.dumps({'hook_event_name': 'UserPromptSubmit', 'prompt': prompt}), handoff, repo)
    text = handoff.read_text(encoding='utf-8')
    assert fenced_bodies(text)[-1] == prompt


def test_stop_falls_back_to_transcript(handoff, repo, tmp_path):
    transcript = tmp_path / 't.jsonl'
    lines = [
        {'type': 'user', 'message': {'role': 'user', 'content': 'q'}},
        {'type': 'assistant', 'message': {'role': 'assistant', 'content': [{'type': 'text', 'text': '첫 답'}]}},
        {'type': 'assistant', 'message': {'role': 'assistant', 'content': [
            {'type': 'tool_use', 'id': 'x', 'name': 'Bash', 'input': {}}]}},
        {'type': 'assistant', 'message': {'role': 'assistant', 'content': [{'type': 'text', 'text': '마지막 답'}]}},
    ]
    transcript.write_text('\n'.join(json.dumps(l, ensure_ascii=False) for l in lines) + '\n', encoding='utf-8')
    r = run_hook(json.dumps({'hook_event_name': 'Stop', 'transcript_path': str(transcript), 'cwd': str(repo)}),
                 handoff, repo)
    assert r.returncode == 0
    assert '마지막 답' in fenced_bodies(handoff.read_text(encoding='utf-8'))


@pytest.mark.parametrize('stdin', ['{"hook_event_name": "UserPromptSubmit", "prompt": ', '', 'null', '[1,2]'],
                         ids=['truncated', 'empty', 'null', 'array'])
def test_broken_json_exits_zero_and_leaves_file(handoff, repo, stdin):
    before = handoff.read_bytes()
    r = run_hook(stdin, handoff, repo)
    assert r.returncode == 0
    assert r.stdout == b''
    assert r.stderr  # error is reported on stderr
    assert handoff.read_bytes() == before


def test_missing_handoff_exits_zero_and_creates_nothing(tmp_path, repo):
    missing = tmp_path / 'nope' / 'HANDOFF.md'
    for msg in ({'hook_event_name': 'UserPromptSubmit', 'prompt': 'a'},
                {'hook_event_name': 'Stop', 'last_assistant_message': 'b'}):
        r = run_hook(json.dumps(msg), missing, repo)
        assert r.returncode == 0
        assert r.stdout == b''
    assert not missing.exists()


def test_other_events_are_ignored(handoff, repo):
    before = handoff.read_bytes()
    r = run_hook(json.dumps({'hook_event_name': 'SubagentStop', 'last_assistant_message': 'x'}), handoff, repo)
    assert r.returncode == 0 and r.stdout == b''
    assert handoff.read_bytes() == before


def test_settings_json_wires_both_events():
    settings = os.path.join(os.path.dirname(HOOKS), 'settings.json')
    with open(settings, encoding='utf-8') as f:
        hooks = json.load(f)['hooks']
    for event in ('UserPromptSubmit', 'Stop'):
        commands = [h['command'] for group in hooks[event] for h in group['hooks']]
        assert any('$CLAUDE_PROJECT_DIR' in c and 'handoff_log.py' in c for c in commands)
    assert 'SubagentStop' not in hooks


# ---- Queue: blocks over the line limit move to worklog/<date>.md (plan 2026-12-19, section 3) ----

BLOCK_RE = re.compile(r'^### (\d{4}-\d\d-\d\d) \d\d:\d\d (프롬프트|작업|에이전트 보고)$')
NOTE = '이전 기록: `docs/worklog/` (날짜별, 오래된 블록부터 옮김)'
QUEUE_HEAD = '## 6. 작업 기록 (자동)\n\n<!-- 자동 기록 -->\n\n'


def make_block(date, minute, kind, body_lines):
    """A block shaped like the hook writes it. The body holds fake headings inside a fence."""
    body = '\n'.join([f'### {date} 09:{minute:02d} 프롬프트', '## 가짜 절'] +
                     [f'줄 {i}' for i in range(body_lines)])
    return f'### {date} 10:{minute:02d} {kind}\n\n````markdown\n{body}\n````\n\n'


def queue_doc(blocks):
    """As the hook leaves it: the blank line after the last block comes with the next append."""
    return HANDOFF_FRESH + '\n' + QUEUE_HEAD + ''.join(blocks)[:-1]


def split_blocks(text):
    """Split a text into blocks at block headings outside fences (independent of the hook)."""
    out, fence, cur = [], None, None
    for line in re.findall(r'[^\n]*\n|[^\n]+$', text):
        bare = line.rstrip('\n')
        m = re.match(r'^(`{3,})', bare)
        if fence is not None:
            fence = None if bare == fence else fence
        elif m:
            fence = m.group(1)
        elif BLOCK_RE.match(bare):
            cur = [line]
            out.append(cur)
            continue
        if cur is not None:
            cur.append(line)
    return [''.join(b) for b in out]


def worklog_blocks(folder):
    """Return {date: text after the '# 작업 기록 <date>' title} for every worklog file."""
    result = {}
    for name in sorted(os.listdir(folder)):
        text = (folder / name).read_text(encoding='utf-8')
        date = name[:-3]
        title = f'# 작업 기록 {date}\n\n'
        assert text.startswith(title), name
        result[date] = text[len(title):]
    return result


def run_prompt(handoff, repo, prompt='새 프롬프트'):
    r = run_hook(json.dumps({'hook_event_name': 'UserPromptSubmit', 'prompt': prompt},
                            ensure_ascii=False), handoff, repo)
    assert r.returncode == 0 and r.stdout == b'' and r.stderr == b'', r.stderr
    assert r.elapsed < 1.0
    return r


@pytest.fixture
def big(tmp_path):
    """About 600 lines in 30 blocks on two dates: all 8 blocks of 12-18 and some of 12-19 must move."""
    blocks = [make_block('2026-12-18' if i < 8 else '2026-12-19', i, ('프롬프트', '작업', '에이전트 보고')[i % 3],
                         10 + i % 4) for i in range(30)]
    path = tmp_path / 'HANDOFF.md'
    path.write_text(queue_doc(blocks), encoding='utf-8')
    assert count(path) > 300
    return path, blocks


def count(path):
    text = path.read_text(encoding='utf-8')
    return text.count('\n') + (0 if text.endswith('\n') else 1)


def test_queue_a_result_fits(big, repo):
    path, _ = big
    run_prompt(path, repo)
    assert count(path) <= 300
    # It moved only as much as needed: one more block would have fit too, so not over-trimmed.
    assert count(path) > 300 - max(len(b.split('\n')) for b in split_blocks(path.read_text(encoding='utf-8')))


def test_queue_b_sections_1_to_5_unchanged_and_note_added(big, repo):
    path, _ = big
    run_prompt(path, repo)
    text = path.read_text(encoding='utf-8')
    assert text.startswith(HANDOFF_FRESH + '\n' + '## 6. 작업 기록 (자동)\n\n<!-- 자동 기록 -->\n\n' + NOTE + '\n\n### ')
    assert text.count(NOTE) == 1
    run_prompt(path, repo)  # the note is not added twice
    assert path.read_text(encoding='utf-8').count(NOTE) == 1


def test_queue_c_moved_plus_left_equals_original(big, repo, tmp_path):
    path, blocks = big
    run_prompt(path, repo, '마지막 프롬프트\n```\n### 2026-12-19 10:00 작업\n```')
    left = split_blocks(path.read_text(encoding='utf-8'))
    assert fenced_bodies(left[-1]) == ['마지막 프롬프트\n```\n### 2026-12-19 10:00 작업\n```']
    moved = ''.join(worklog_blocks(tmp_path / 'worklog').values())
    assert moved + ''.join(left[:-1]) == ''.join(blocks)
    assert split_blocks(moved) == blocks[:len(blocks) - len(left) + 1]
    assert len(left) >= 2  # some old blocks stayed, so this is a partial move


def test_queue_d_blocks_go_to_their_date_file(big, repo, tmp_path):
    path, blocks = big
    run_prompt(path, repo)
    logs = worklog_blocks(tmp_path / 'worklog')
    assert sorted(logs) == ['2026-12-18', '2026-12-19']
    assert logs['2026-12-18'] == ''.join(blocks[:8])
    for date, text in logs.items():
        assert all(BLOCK_RE.match(b.split('\n')[0]).group(1) == date for b in split_blocks(text))


def test_queue_e_newest_block_alone_over_limit_stays(tmp_path, repo):
    path = tmp_path / 'HANDOFF.md'
    old = [make_block('2026-12-18', i, '작업', 5) for i in range(3)]
    path.write_text(queue_doc(old), encoding='utf-8')
    huge = '\n'.join(f'긴 줄 {i}' for i in range(400))
    run_prompt(path, repo, huge)
    text = path.read_text(encoding='utf-8')
    left = split_blocks(text)
    assert len(left) == 1 and fenced_bodies(left[0]) == [huge]
    assert count(path) > 300
    assert worklog_blocks(tmp_path / 'worklog') == {'2026-12-18': ''.join(old)}
    assert text.startswith(HANDOFF_FRESH)


def test_queue_f_appends_to_existing_worklog(big, repo, tmp_path):
    path, blocks = big
    folder = tmp_path / 'worklog'
    folder.mkdir()
    earlier = '# 작업 기록 2026-12-18\n\n### 2026-12-18 08:00 작업\n\n```markdown\n이전 내용\n```\n\n'
    (folder / '2026-12-18.md').write_text(earlier, encoding='utf-8')
    run_prompt(path, repo)
    text = (folder / '2026-12-18.md').read_text(encoding='utf-8')
    assert text == earlier + ''.join(blocks[:8])


def test_queue_under_limit_changes_nothing_but_append(tmp_path, repo):
    path = tmp_path / 'HANDOFF.md'
    path.write_text(queue_doc([make_block('2026-12-18', 0, '작업', 3)]), encoding='utf-8')
    before = path.read_text(encoding='utf-8')
    run_prompt(path, repo)
    assert path.read_text(encoding='utf-8').startswith(before)
    assert not (tmp_path / 'worklog').exists()


def test_queue_limit_and_folder_from_env(tmp_path, repo):
    path = tmp_path / 'HANDOFF.md'
    blocks = [make_block('2026-12-18', i, '작업', 3) for i in range(4)]
    path.write_text(queue_doc(blocks), encoding='utf-8')
    folder = tmp_path / 'elsewhere'
    env = dict(os.environ, HANDOFF_LOG_FILE=str(path), CLAUDE_PROJECT_DIR=str(repo),
               HANDOFF_MAX_LINES='40', HANDOFF_WORKLOG_DIR=str(folder))
    r = subprocess.run([sys.executable, SCRIPT], capture_output=True, env=env, cwd=str(repo),
                       input=json.dumps({'hook_event_name': 'UserPromptSubmit', 'prompt': 'x'}).encode())
    assert r.returncode == 0 and r.stdout == b'' and r.stderr == b''
    assert count(path) <= 40
    assert (folder / '2026-12-18.md').exists() and not (tmp_path / 'worklog').exists()


def test_queue_worklog_failure_keeps_handoff(big, repo, tmp_path):
    """If the worklog cannot be written, HANDOFF.md keeps every block (the new one included)."""
    path, blocks = big
    (tmp_path / 'worklog').write_text('폴더가 아니라 파일', encoding='utf-8')  # makedirs fails
    r = run_hook(json.dumps({'hook_event_name': 'UserPromptSubmit', 'prompt': '새 것'},
                            ensure_ascii=False), path, repo)
    assert r.returncode == 0 and r.stdout == b'' and r.stderr
    left = split_blocks(path.read_text(encoding='utf-8'))
    assert left[:-1] == blocks and fenced_bodies(left[-1]) == ['새 것']
    assert not [n for n in os.listdir(tmp_path) if n.endswith('.tmp')]


def test_queue_parallel_hooks_lose_nothing(tmp_path):
    """Hooks waiting on the lock must follow the replaced file, not append to the old one."""
    path = tmp_path / 'HANDOFF.md'
    path.write_text(queue_doc([make_block('2026-12-18', i, '작업', 3) for i in range(5)]), encoding='utf-8')
    env = dict(os.environ, HANDOFF_LOG_FILE=str(path), HANDOFF_MAX_LINES='60')
    procs = [subprocess.Popen([sys.executable, SCRIPT], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, env=env) for _ in range(20)]
    results = [p.communicate(json.dumps({'hook_event_name': 'UserPromptSubmit', 'prompt': f'P{i}'}).encode(),
                             timeout=20) for i, p in enumerate(procs)]
    assert all(p.returncode == 0 for p in procs)
    assert results == [(b'', b'')] * 20
    texts = [path.read_text(encoding='utf-8')] + [
        (tmp_path / 'worklog' / n).read_text(encoding='utf-8') for n in os.listdir(tmp_path / 'worklog')]
    prompts = [l for t in texts for b in split_blocks(t) for l in b.split('\n') if l.startswith('P')]
    assert sorted(prompts) == sorted(f'P{i}' for i in range(20))
    assert count(path) <= 60
