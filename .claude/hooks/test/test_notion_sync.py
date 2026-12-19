"""Tests for .claude/hooks/notion_sync.py and its use in handoff_log.py.

No test talks to Notion. A local http.server plays Notion; conftest.py points
NOTION_CONFIG_DIR at a temp folder and NOTION_API_BASE away from api.notion.com.
"""
import http.server
import json
import os
import re
import subprocess
import sys
import threading
import time

import pytest

HOOKS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(HOOKS))
HOOK = os.path.join(HOOKS, 'handoff_log.py')
SYNC = os.path.join(HOOKS, 'notion_sync.py')
sys.path.insert(0, HOOKS)
import notion_sync  # noqa: E402

TOKEN = 'test-token-not-real'
PARENT = '0123456789abcdef0123456789abcdef'
PAGE_ID = 'aaaabbbbccccddddeeeeffff00001111'


class FakeNotion:
    """Records requests. `fail` is a list of statuses returned (in order) before succeeding."""

    def __init__(self):
        self.requests, self.fail, self.delay, self.retry_after = [], [], 0.0, '0'
        self.lock = threading.Lock()
        fake = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def handle_one(self):
                length = int(self.headers.get('Content-Length') or 0)
                body = json.loads(self.rfile.read(length) or b'{}')
                with fake.lock:
                    fake.requests.append({'method': self.command, 'path': self.path,
                                          'headers': dict(self.headers), 'body': body})
                    status = fake.fail.pop(0) if fake.fail else 200
                if fake.delay:
                    time.sleep(fake.delay)
                if status != 200:
                    out = json.dumps({'object': 'error', 'code': 'fake_error',
                                      'message': 'secret details ' + TOKEN}).encode()
                    self.send_response(status)
                    if status == 429:
                        self.send_header('Retry-After', fake.retry_after)
                else:
                    if self.command == 'POST' and self.path == '/v1/pages':
                        out = json.dumps({'object': 'page', 'id': PAGE_ID}).encode()
                    else:
                        out = json.dumps({'object': 'list', 'results': []}).encode()
                    self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(out)))
                self.end_headers()
                self.wfile.write(out)

            do_POST = do_PATCH = handle_one

        self.server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        self.url = f'http://127.0.0.1:{self.server.server_address[1]}'
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def of(self, method):
        return [r for r in self.requests if r['method'] == method]

    def close(self):
        self.server.shutdown()
        self.server.server_close()


@pytest.fixture
def fake(monkeypatch):
    server = FakeNotion()
    monkeypatch.setenv('NOTION_API_BASE', server.url)
    monkeypatch.setenv('NOTION_MIN_INTERVAL', '0')
    yield server
    server.close()


@pytest.fixture
def configured(monkeypatch, isolated_notion, fake):
    monkeypatch.setenv('NOTION_TOKEN', TOKEN)
    monkeypatch.setenv('NOTION_PARENT_PAGE_ID', PARENT)
    return isolated_notion


def block(minute='10', kind='프롬프트', body='본문', date='2026-12-19', info='text'):
    return f'### {date} 15:{minute} {kind}\n\n```{info}\n{body}\n```\n'


def send():
    """Run the sender in the foreground, like the detached process does."""
    return subprocess.run([sys.executable, SYNC, '--send'], capture_output=True, timeout=30)


def queue_lines(folder):
    path = os.path.join(folder, 'queue.jsonl')
    if not os.path.exists(path):
        return None
    with open(path, encoding='utf-8') as f:
        return [json.loads(l) for l in f.read().splitlines()]


def code_text(children):
    return ''.join(rt['text']['content'] for c in children if c['type'] == 'code'
                   for rt in c['code']['rich_text'])


def all_children(server):
    return [c for r in server.of('PATCH') for c in r['body']['children']]


# ---------------------------------------------------------------- completion criteria 1-4

def test_1_one_block_creates_page_once_and_appends_once(configured, fake):
    notion_sync.enqueue(notion_sync.parse_block(block(body='첫 프롬프트')))
    result = send()
    assert result.returncode == 0 and result.stdout == b'' and result.stderr == b''
    assert len(fake.of('POST')) == 1 and len(fake.of('PATCH')) == 1
    post = fake.of('POST')[0]
    assert post['path'] == '/v1/pages'
    assert post['body']['parent'] == {'type': 'page_id', 'page_id': PARENT}
    title = post['body']['properties']['title']['title'][0]['text']['content']
    assert title == '작업 기록 2026-12-19'
    patch = fake.of('PATCH')[0]
    assert patch['path'] == f'/v1/blocks/{PAGE_ID}/children'
    for r in fake.requests:
        assert r['headers']['Notion-Version'] == '2026-12-01'
        assert r['headers']['Authorization'] == 'Bearer ' + TOKEN
        assert r['headers']['Content-Type'] == 'application/json'
    children = patch['body']['children']
    assert children[0]['type'] == 'heading_3'
    assert children[0]['heading_3']['rich_text'][0]['text']['content'] == '2026-12-19 15:10 프롬프트'
    assert children[1]['code']['language'] == 'plain text'
    assert code_text(children) == '첫 프롬프트'
    assert queue_lines(configured) == []
    with open(os.path.join(configured, 'state.json'), encoding='utf-8') as f:
        assert json.load(f)['pages'] == {'2026-12-19': PAGE_ID}


def test_2_second_block_same_day_reuses_page(configured, fake):
    notion_sync.enqueue(notion_sync.parse_block(block('10')))
    send()
    notion_sync.enqueue(notion_sync.parse_block(block('11', '작업', '답', info='markdown')))
    send()
    assert len(fake.of('POST')) == 1
    assert len(fake.of('PATCH')) == 2
    assert all(r['path'] == f'/v1/blocks/{PAGE_ID}/children' for r in fake.of('PATCH'))
    assert fake.of('PATCH')[1]['body']['children'][1]['code']['language'] == 'markdown'


def test_2b_other_date_gets_its_own_page(configured, fake):
    notion_sync.enqueue(notion_sync.parse_block(block(date='2026-12-19')))
    notion_sync.enqueue(notion_sync.parse_block(block(date='2026-12-20')))
    send()
    titles = [r['body']['properties']['title']['title'][0]['text']['content'] for r in fake.of('POST')]
    assert titles == ['작업 기록 2026-12-19', '작업 기록 2026-12-20']


@pytest.mark.parametrize('length', [2001, 5000, 130000])
def test_3_long_body_is_split_not_cut(configured, fake, length):
    unit = '가나다 abc 😀 `x`\n'
    body = (unit * (length // len(unit) + 1))[:length]
    notion_sync.enqueue(notion_sync.parse_block(block(body=body)))
    send()
    patches = fake.of('PATCH')
    assert patches
    children = all_children(fake)
    assert code_text(children) == body
    for c in children:
        items = c[c['type']]['rich_text']
        assert len(items) <= 100
        for rt in items:
            assert len(rt['text']['content'].encode('utf-16-le')) // 2 <= 2000
    for r in patches:
        assert len(r['body']['children']) <= 100
        assert len(json.dumps(r['body']).encode()) < 500 * 1000
    assert queue_lines(configured) == []


def test_4_http_failure_keeps_queue_and_order(configured, fake):
    for m in ('01', '02', '03'):
        notion_sync.enqueue(notion_sync.parse_block(block(m, body=f'블록 {m}')))
    fake.fail = [200, 200, 500]  # page ok, first append ok, second append fails
    assert send().returncode == 0
    left = queue_lines(configured)
    assert [e['title'] for e in left] == ['2026-12-19 15:02 프롬프트', '2026-12-19 15:03 프롬프트']
    with open(os.path.join(configured, 'state.json'), encoding='utf-8') as f:
        assert 'HTTP 500' in json.load(f)['last_error']['error']
    send()
    assert queue_lines(configured) == []
    sent = [code_text(r['body']['children']) for r in fake.of('PATCH')]
    assert sent == ['블록 01', '블록 02', '블록 02', '블록 03']  # failed one retried, in order


def test_4b_network_down_then_up(configured, fake, monkeypatch):
    monkeypatch.setenv('NOTION_API_BASE', 'http://127.0.0.1:9')
    notion_sync.enqueue(notion_sync.parse_block(block()))
    send()
    assert len(queue_lines(configured)) == 1
    monkeypatch.setenv('NOTION_API_BASE', fake.url)
    send()
    assert queue_lines(configured) == [] and len(fake.of('PATCH')) == 1


def test_4c_partly_sent_long_entry_does_not_repeat_parts(configured, fake):
    body = 'x' * 120000  # 3 append requests (heading + 40000, 40000, 40000)
    notion_sync.enqueue(notion_sync.parse_block(block(body=body)))
    fake.fail = [200, 200, 503]
    send()
    assert queue_lines(configured)[0]['done'] == 1
    send()
    assert queue_lines(configured) == []
    patches = fake.of('PATCH')
    assert len(patches) == 4  # 1 ok, 1 failed, then the remaining 2
    assert code_text([c for r in [patches[0]] + patches[2:] for c in r['body']['children']]) == body


def test_4d_429_respects_retry_after(configured, fake):
    fake.fail, fake.retry_after = [429], '1'
    notion_sync.enqueue(notion_sync.parse_block(block()))
    start = time.monotonic()
    send()
    assert time.monotonic() - start >= 1.0
    assert queue_lines(configured) == [] and len(fake.of('POST')) == 2


def test_4e_deleted_page_is_recreated(configured, fake):
    notion_sync.enqueue(notion_sync.parse_block(block('01')))
    send()
    fake.fail = [404]
    notion_sync.enqueue(notion_sync.parse_block(block('02')))
    send()
    assert len(queue_lines(configured)) == 1
    send()
    assert queue_lines(configured) == [] and len(fake.of('POST')) == 2


# ---------------------------------------------------------------- through the hook (5, 6)

HANDOFF = '# 인계 문서\n\n## 1. 전체 그림\n카페 로봇.\n'


def run_hook(tmp_path, prompt='노션 시험 프롬프트'):
    handoff = tmp_path / 'HANDOFF.md'
    if not handoff.exists():
        handoff.write_text(HANDOFF, encoding='utf-8')
    env = dict(os.environ, HANDOFF_LOG_FILE=str(handoff), CLAUDE_PROJECT_DIR=str(tmp_path))
    stdin = json.dumps({'hook_event_name': 'UserPromptSubmit', 'prompt': prompt})
    start = time.monotonic()
    result = subprocess.run([sys.executable, HOOK], input=stdin.encode(), capture_output=True,
                            env=env, cwd=str(tmp_path), timeout=10)
    result.elapsed = time.monotonic() - start
    return result, handoff


@pytest.mark.parametrize('missing', ['token', 'parent', 'both'])
def test_5_no_config_means_no_calls_and_handoff_ok(tmp_path, fake, monkeypatch, isolated_notion,
                                                   missing):
    if missing != 'token':
        monkeypatch.setenv('NOTION_TOKEN', TOKEN)
    if missing != 'parent':
        monkeypatch.setenv('NOTION_PARENT_PAGE_ID', PARENT)
    if missing == 'both':
        monkeypatch.delenv('NOTION_TOKEN')
    result, handoff = run_hook(tmp_path)
    time.sleep(0.5)
    assert result.returncode == 0 and result.stdout == b'' and result.stderr == b''
    assert '노션 시험 프롬프트' in handoff.read_text(encoding='utf-8')
    assert fake.requests == []
    assert os.listdir(isolated_notion) == []


def test_5b_config_from_files(tmp_path, fake, isolated_notion):
    (isolated_notion / 'token').write_text(TOKEN + '\n')
    (isolated_notion / 'parent_page_id').write_text(
        f'https://www.notion.so/myspace/Work-log-{PARENT}\n')
    assert notion_sync.load_config() == (TOKEN, PARENT)


def test_6_hook_returns_fast_while_notion_is_slow(tmp_path, configured, fake):
    fake.delay = 5.0
    result, handoff = run_hook(tmp_path)
    assert result.returncode == 0 and result.stdout == b'' and result.stderr == b''
    assert result.elapsed < 1.0, result.elapsed
    assert '노션 시험 프롬프트' in handoff.read_text(encoding='utf-8')
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline and queue_lines(configured) != []:
        time.sleep(0.2)
    assert queue_lines(configured) == []  # the detached sender delivered it meanwhile
    assert code_text(all_children(fake)) == '노션 시험 프롬프트'


def test_6b_hook_block_and_notion_text_match(tmp_path, configured, fake):
    prompt = '여러 줄\n```python\nprint("x")\n```\n### 가짜 제목\n"따옴표"'
    run_hook(tmp_path, prompt)
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline and queue_lines(configured) != []:
        time.sleep(0.1)
    assert code_text(all_children(fake)) == prompt


def test_queue_and_state_files_are_private(configured, fake):
    notion_sync.enqueue(notion_sync.parse_block(block()))
    send()
    for name in ('queue.jsonl', 'state.json'):
        assert os.stat(os.path.join(configured, name)).st_mode & 0o777 == 0o600


# ---------------------------------------------------------------- secrets

TOKEN_SHAPE = re.compile(r'(?:sec' r'ret_|nt' r'n_)[A-Za-z0-9]{20,}')


def test_token_never_written_anywhere(tmp_path, configured, fake, monkeypatch):
    monkeypatch.setenv('NOTION_SYNC_DEBUG', '1')
    fake.fail = [401, 401]  # hook's sender and send() both fail; error body echoes the token
    result, handoff = run_hook(tmp_path)
    time.sleep(1.5)
    send()
    assert TOKEN.encode() not in result.stderr + result.stdout
    assert TOKEN not in handoff.read_text(encoding='utf-8')
    for name in os.listdir(configured):
        with open(os.path.join(configured, name), 'rb') as f:
            assert TOKEN.encode() not in f.read(), name
    with open(os.path.join(configured, 'state.json'), encoding='utf-8') as f:
        assert 'HTTP 401' in json.load(f)['last_error']['error']


def test_no_token_shaped_string_in_repo_files():
    files = subprocess.run(['git', 'ls-files', '-z', '--cached', '--others', '--exclude-standard'],
                           cwd=REPO, capture_output=True, check=True).stdout.split(b'\0')
    hits = []
    for name in filter(None, files):
        path = os.path.join(REPO, name.decode())
        if not os.path.isfile(path):
            continue
        with open(path, 'rb') as f:
            text = f.read().decode('utf-8', errors='replace')
        hits += [f'{name.decode()}: {m.group(0)[:8]}...' for m in TOKEN_SHAPE.finditer(text)]
    assert hits == []
    assert TOKEN_SHAPE.search('nt' 'n_' + 'A' * 20) and not TOKEN_SHAPE.search('ntn_short')


def test_settings_json_has_no_notion_secret():
    with open(os.path.join(REPO, '.claude', 'settings.json'), encoding='utf-8') as f:
        text = f.read()
    assert 'NOTION_TOKEN' not in text and 'Bearer' not in text


# ---------------------------------------------------------------- parsing

def test_parse_stop_block_has_answer_status_and_paragraph():
    b = ('### 2026-12-19 15:10 작업\n\n````markdown\n답 ```안```\n````\n'
         '\n변경 파일 (`git status --short`)\n\n```text\n M a.py\n```\n')
    e = notion_sync.parse_block(b)
    assert e['date'] == '2026-12-19' and e['title'] == '2026-12-19 15:10 작업'
    assert e['parts'] == [
        {'type': 'code', 'language': 'markdown', 'text': '답 ```안```'},
        {'type': 'paragraph', 'text': '변경 파일 (`git status --short`)'},
        {'type': 'code', 'language': 'plain text', 'text': ' M a.py'},
    ]


def test_parse_rejects_non_block():
    assert notion_sync.parse_block('그냥 글\n') is None


@pytest.mark.parametrize('value', [PARENT, '01234567-89ab-cdef-0123-456789abcdef',
                                   f'https://www.notion.so/x/Title-{PARENT}?pvs=4'])
def test_normalize_page_id(value):
    assert notion_sync.normalize_page_id(value) == PARENT
