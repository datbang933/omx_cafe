#!/usr/bin/env python3
"""Append each prompt and each finished answer to docs/HANDOFF.md.

Claude Code hook for two events (stdin carries the hook input JSON):
  UserPromptSubmit -> "### <time> 프롬프트" block with the prompt text (field `prompt`).
                      A subagent hand-back (prompt starts with `<agent-message`) becomes
                      "### <time> 에이전트 보고" with only the report body (see agent_report()).
                      Other harness notifications (`<task-notification>` etc.) are skipped.
  Stop             -> "### <time> 작업" block with the final answer
                      (field `last_assistant_message`) and `git status --short`.

Rules:
  - Only appends to the end of the file, under "## 6. 작업 기록 (자동)".
    The section heading is added once if it is missing. Earlier sections are never rewritten.
  - Never blocks the session: always exit 0, errors go to stderr, nothing goes to stdout
    (UserPromptSubmit stdout would be added to Claude's context).
  - If HANDOFF.md does not exist, nothing is created.
  - Queue: after appending, if the file is longer than MAX_LINES, whole blocks of section 6
    are moved, oldest first, to <worklog>/<block date>.md until the file fits. The newest
    block always stays. Sections 1-5 never change; the section 6 head only gains the
    WORKLOG_NOTE line. Order: worklog files are written (and fsynced) first, then
    HANDOFF.md is replaced via a temp file + os.replace, all under the same lock.
    A failure in between can duplicate blocks but never loses them.
  - Notion: after the block is in HANDOFF.md (and the lock is released), the same block is
    handed to notion_sync.enqueue_and_spawn(), which queues it outside the repo and starts a
    detached sender. Without a token or parent page ID it does nothing and prints nothing.
  - Block boundaries ("### <date> <time> 프롬프트|작업|에이전트 보고") count only outside
    backtick fences, so headings inside logged prompts or answers do not split blocks.

Environment:
  HANDOFF_LOG_FILE    file to append to (tests use this). Default: <project>/docs/HANDOFF.md
  HANDOFF_MAX_LINES   line limit for the queue. Default: 300
  HANDOFF_WORKLOG_DIR where moved blocks go. Default: worklog/ next to HANDOFF_LOG_FILE
  CLAUDE_PROJECT_DIR  project root, set by Claude Code. Default: two folders above this script.
"""
import datetime
import json
import os
import re
import subprocess
import sys
import tempfile
import time

SECTION = '## 6. 작업 기록 (자동)'
SECTION_NOTE = ('<!-- .claude/hooks/handoff_log.py가 프롬프트마다 자동으로 붙인다. '
                '1~5절은 사람이 쓰고 hook은 건드리지 않는다. -->')
WORKLOG_NOTE = '이전 기록: `docs/worklog/` (날짜별, 오래된 블록부터 옮김)'
MAX_LINES = 300
BLOCK_HEADING = re.compile(r'^### (\d{4}-\d\d-\d\d) \d\d:\d\d (프롬프트|작업|에이전트 보고)\s*$')
FENCE_OPEN = re.compile(r'^(`{3,})')
LOCK_DEADLINE_S = 3.0  # settings.json gives the hook 5 s
GIT_TIMEOUT_S = 0.7
TRANSCRIPT_TAIL_BYTES = 2 * 1024 * 1024


def project_dir():
    env = os.environ.get('CLAUDE_PROJECT_DIR')
    if env:
        return env
    return os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def handoff_path():
    return os.environ.get('HANDOFF_LOG_FILE') or os.path.join(project_dir(), 'docs', 'HANDOFF.md')


def now_text():
    return datetime.datetime.now().strftime('%Y-%m-%d %H:%M')


def fenced(text, info='text'):
    """Wrap text in a backtick fence longer than any backtick run inside it."""
    longest = max((len(m) for m in re.findall(r'`+', text)), default=0)
    fence = '`' * max(3, longest + 1)
    body = text if text.endswith('\n') else text + '\n'
    return f'{fence}{info}\n{body}{fence}\n'


def git_status(cwd):
    try:
        result = subprocess.run(['git', 'status', '--short'], cwd=cwd, capture_output=True,
                                text=True, timeout=GIT_TIMEOUT_S)
    except (OSError, subprocess.SubprocessError) as exc:
        return f'(git status 실패: {exc.__class__.__name__})'
    if result.returncode != 0:
        return '(git status 실패: ' + (result.stderr.strip().splitlines() or ['?'])[0] + ')'
    return result.stdout.rstrip('\n') or '(변경 없음)'


def last_text_from_transcript(path):
    """Fallback for versions without `last_assistant_message`: last assistant text in the JSONL."""
    if not path:
        return ''
    path = os.path.expanduser(path)
    try:
        with open(path, 'rb') as f:
            f.seek(0, os.SEEK_END)
            size = f.tell()
            f.seek(max(0, size - TRANSCRIPT_TAIL_BYTES))
            lines = f.read().decode('utf-8', errors='replace').splitlines()
    except OSError:
        return ''
    for line in reversed(lines):
        try:
            entry = json.loads(line)
        except ValueError:
            continue
        message = entry.get('message') if isinstance(entry, dict) else None
        if entry.get('type') != 'assistant' or not isinstance(message, dict):
            continue
        content = message.get('content')
        if isinstance(content, str):
            texts = [content]
        elif isinstance(content, list):
            texts = [c.get('text', '') for c in content
                     if isinstance(c, dict) and c.get('type') == 'text']
        else:
            texts = []
        text = '\n'.join(t for t in texts if t).strip()
        if text:
            return text
    return ''


# Harness notifications that arrive as a user turn but are not written by the user.
# Seen in ~/.claude/projects/*/*.jsonl as user messages starting with these tags.
# Not listed on purpose: <pasted_content> and <command-name> (those carry what the user typed).
SYSTEM_TAGS = ('task-notification', 'system-reminder', 'local-command-caveat',
               'local-command-stdout', 'local-command-stderr')
AGENT_PREFIX = 'Another Claude session sent a message:'
AGENT_OPEN = '<agent-message'
AGENT_CLOSE = '</agent-message>'
HARNESS_LINE = re.compile(r'^\[(Subagent hand-back\]|harness:)')


def agent_report(prompt):
    """Return the report body of a subagent hand-back, or None if prompt is not one.

    Shape seen in docs/HANDOFF.md section 6 (first block, 2026-12-19 14:45) and in the
    session transcript (where the same turn is prefixed with AGENT_PREFIX):
        <agent-message from="<id>">
        [Subagent hand-back] The text below is the final report ...
          [harness: subagent output matched ...]      (optional, indented)
          <report body, every line indented by 2 spaces>
        </agent-message>
    The leading harness lines are dropped and the 2-space indent is removed.
    """
    text = prompt.lstrip()
    if text.startswith(AGENT_PREFIX):
        text = text[len(AGENT_PREFIX):].lstrip()
    if not text.startswith(AGENT_OPEN):
        return None
    lines = text.split('\n')[1:]  # drop the <agent-message ...> line
    while lines and lines[-1].strip() == '':
        lines.pop()
    if lines and lines[-1].strip() == AGENT_CLOSE:
        lines.pop()
    lines = [l[2:] if l.startswith('  ') else l for l in lines]
    while lines and (lines[0].strip() == '' or HARNESS_LINE.match(lines[0].lstrip())):
        lines.pop(0)
    while lines and lines[-1].strip() == '':
        lines.pop()
    return '\n'.join(lines)


def is_system_notification(prompt):
    m = re.match(r'\s*<([A-Za-z][\w-]*)', prompt)
    return bool(m) and m.group(1) in SYSTEM_TAGS


def build_block(data):
    event = data.get('hook_event_name')
    if event == 'UserPromptSubmit':
        prompt = data.get('prompt')
        prompt = prompt if isinstance(prompt, str) else ''
        report = agent_report(prompt)
        if report is not None:
            return f'### {now_text()} 에이전트 보고\n\n' + fenced(report or '(본문 없음)', 'markdown')
        if is_system_notification(prompt):
            return None
        return f'### {now_text()} 프롬프트\n\n' + fenced(prompt)
    if event == 'Stop':
        if 'last_assistant_message' in data:
            answer = data.get('last_assistant_message') or ''
        else:
            answer = last_text_from_transcript(data.get('transcript_path'))
        answer = answer if isinstance(answer, str) else str(answer)
        answer = answer.strip() or '(응답 본문 없음)'
        status = git_status(data.get('cwd') or project_dir())
        return (f'### {now_text()} 작업\n\n' + fenced(answer, 'markdown')
                + '\n변경 파일 (`git status --short`)\n\n' + fenced(status))
    return None


def max_lines():
    try:
        return int(os.environ.get('HANDOFF_MAX_LINES') or MAX_LINES)
    except ValueError:
        return MAX_LINES


def worklog_dir(path):
    return os.environ.get('HANDOFF_WORKLOG_DIR') or os.path.join(os.path.dirname(os.path.abspath(path)),
                                                                 'worklog')


def count_lines(text):
    return text.count('\n') + (1 if text and not text.endswith('\n') else 0)


def split_section6(text):
    """Return (before, head, blocks) or None if section 6 is not found outside fences.

    before = sections 1-5 (everything before the section 6 heading line),
    head   = section 6 heading up to the first block heading,
    blocks = list of (date, block_text); each block runs to the next block heading.
    before + head + ''.join(b for _, b in blocks) == text.
    """
    lines = re.findall(r'[^\n]*\n|[^\n]+$', text)  # split only on '\n', keep line ends
    fence, section_at, starts, pos = None, None, [], 0
    for line in lines:
        bare = line.rstrip('\r\n')
        if fence is not None:
            if bare == fence:
                fence = None
        else:
            m = FENCE_OPEN.match(bare)
            if m:
                fence = m.group(1)
            elif section_at is None:
                if bare.rstrip() == SECTION:
                    section_at = pos
            else:
                h = BLOCK_HEADING.match(bare)
                if h:
                    starts.append((pos, h.group(1)))
        pos += len(line)
    if section_at is None:
        return None
    first = starts[0][0] if starts else len(text)
    blocks = []
    for i, (start, date) in enumerate(starts):
        end = starts[i + 1][0] if i + 1 < len(starts) else len(text)
        blocks.append((date, text[start:end]))
    return text[:section_at], text[section_at:first], blocks


def with_note(head):
    if any(l.startswith('이전 기록:') for l in head.splitlines()):
        return head
    return head.rstrip('\n') + '\n\n' + WORKLOG_NOTE + '\n\n'


def write_worklog(folder, date, chunks):
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, f'{date}.md')
    with open(path, 'a+', encoding='utf-8', newline='') as f:
        f.seek(0)
        old = f.read()
        out = ''
        if not old:
            out = f'# 작업 기록 {date}\n\n'
        elif not old.endswith('\n\n'):
            out = '\n' if old.endswith('\n') else '\n\n'
        f.seek(0, os.SEEK_END)
        f.write(out + ''.join(chunks))
        f.flush()
        os.fsync(f.fileno())


def replace_file(path, text):
    folder = os.path.dirname(os.path.abspath(path))
    fd, tmp = tempfile.mkstemp(dir=folder, prefix='.' + os.path.basename(path) + '.', suffix='.tmp')
    try:
        with os.fdopen(fd, 'w', encoding='utf-8', newline='') as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.chmod(tmp, os.stat(path).st_mode & 0o7777)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def rotate(path, text):
    """Move the oldest section 6 blocks to the worklog if text is longer than max_lines()."""
    limit = max_lines()
    if count_lines(text) <= limit:
        return
    parts = split_section6(text)
    if parts is None:
        return
    before, head, blocks = parts
    head = with_note(head)
    moved = 0
    while moved < len(blocks) - 1:
        rest = before + head + ''.join(b for _, b in blocks[moved:])
        if count_lines(rest) <= limit:
            break
        moved += 1
    if moved == 0 and head == parts[1]:
        return
    by_date = {}
    for date, block in blocks[:moved]:
        by_date.setdefault(date, []).append(block)
    folder = worklog_dir(path)
    for date in sorted(by_date):
        write_worklog(folder, date, by_date[date])
    replace_file(path, before + head + ''.join(b for _, b in blocks[moved:]))


def open_locked(path):
    """Open path r+ with an exclusive lock, retrying if the file was replaced meanwhile."""
    # Each retry means another hook finished a rotate, so this ends; the deadline is a safety net.
    deadline = time.monotonic() + LOCK_DEADLINE_S
    while time.monotonic() < deadline:
        f = open(path, 'r+', encoding='utf-8', newline='')
        try:
            import fcntl
            fcntl.flock(f, fcntl.LOCK_EX)
        except (ImportError, OSError):
            return f
        try:
            same = os.fstat(f.fileno()).st_ino == os.stat(path).st_ino
        except OSError:
            same = False
        if same:
            return f
        f.close()  # rotate() of another hook replaced the file: lock the new one
    raise OSError(f'{path}: 잠금 중 파일이 계속 바뀜')


def append_block(path, block):
    """Append block; return True if it was written."""
    if not os.path.isfile(path):
        print(f'handoff_log: {path} 없음, 기록하지 않음', file=sys.stderr)
        return False
    with open_locked(path) as f:
        text = f.read()
        out = ''
        if text and not text.endswith('\n'):
            out += '\n'
        if not re.search(r'^' + re.escape(SECTION) + r'\s*$', text, re.MULTILINE):
            out += f'\n{SECTION}\n\n{SECTION_NOTE}\n\n{WORKLOG_NOTE}\n'
        out += '\n' + block
        f.seek(0, os.SEEK_END)
        f.write(out)
        f.flush()
        rotate(path, text + out)  # still under the lock
    return True


def sync_notion(block):
    """Queue the block for Notion in the background (see notion_sync.py). Never raises."""
    try:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import notion_sync
    except Exception as exc:
        print(f'handoff_log: notion_sync 불러오기 실패: {exc.__class__.__name__}', file=sys.stderr)
        return
    notion_sync.enqueue_and_spawn(block)


def main():
    raw = sys.stdin.buffer.read().decode('utf-8', errors='replace')
    data = json.loads(raw)
    if not isinstance(data, dict):
        raise ValueError('hook input is not a JSON object')
    block = build_block(data)
    if block is None:
        return
    if append_block(handoff_path(), block):
        sync_notion(block)


if __name__ == '__main__':
    try:
        main()
    except BaseException as exc:  # never block the session
        print(f'handoff_log: {exc.__class__.__name__}: {exc}', file=sys.stderr)
    sys.exit(0)
