#!/usr/bin/env python3
"""Copy the blocks that handoff_log.py appends to docs/HANDOFF.md into Notion.

Notion is only a copy; HANDOFF.md / docs/worklog are the source. Nothing is read back.

Flow
  1. handoff_log.py (the hook) calls enqueue_and_spawn(block) after the block is in HANDOFF.md.
     If the token or the parent page ID is missing, nothing happens (no file, no output).
  2. The block is parsed into {date, title, parts} and appended to <config>/queue.jsonl
     (file mode 600, under <config>/queue.lock).
  3. A detached sender (`notion_sync.py --send`, new session, stdio to /dev/null) is started and
     the hook returns at once. Only one sender runs (<config>/sender.lock, non-blocking).
  4. The sender sends queue entries oldest first. For each date it creates the child page
     "작업 기록 YYYY-MM-DD" under the parent page once (ID kept in <config>/state.json) and
     appends a heading_3 (title) plus code/paragraph blocks (body). An entry leaves the queue
     only after all its requests succeeded; progress inside a long entry is kept in the entry
     ("done"), so a retry does not repeat requests that already went through.
     On any failure the sender stops; the next hook run retries.

Notion API (checked on developers.notion.com, 2026-12-19)
  POST  /v1/pages                     parent {"type": "page_id", "page_id": ...}, title property
  PATCH /v1/blocks/{block_id}/children children <= 100 per request
  Notion-Version: 2026-12-01 ("The latest version is `2026-12-01`", Create a page reference)
  Limits (reference/request-limits): text.content 2000 characters, arrays 100 elements,
  payload 1000 block elements / 500KB, about 3 requests per second, 429 with Retry-After
  (integer seconds); 429 and 529 should be retried.

Secrets
  The token is read from NOTION_TOKEN or <config>/token and only ever goes into the
  Authorization header. Logs and state hold HTTP status codes and exception class names only.

Environment
  NOTION_TOKEN, NOTION_PARENT_PAGE_ID   take precedence over the files below
  NOTION_CONFIG_DIR     default ~/.config/cafe-notion (token, parent_page_id, queue.jsonl,
                        state.json, locks, debug.log)
  NOTION_API_BASE       default https://api.notion.com (tests point it at a local server)
  NOTION_MIN_INTERVAL   seconds between requests, default 0.34 (about 3 per second)
  NOTION_SYNC_DEBUG     if set (non-empty, not 0): the hook says on stderr why it skipped,
                        the sender writes <config>/debug.log
"""
import datetime
import json
import os
import re
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
import uuid

NOTION_VERSION = '2026-12-01'
DEFAULT_BASE = 'https://api.notion.com'
TEXT_LIMIT = 2000          # UTF-16 units per text.content (counted conservatively)
ITEMS_PER_BLOCK = 20       # rich_text items per code/paragraph block (array limit is 100);
                           # 20 x 2000 leaves room for the heading in the first request
UNITS_PER_REQUEST = 50000  # keeps a request far under 500KB even with \uXXXX escapes
CHILDREN_PER_REQUEST = 100
HTTP_TIMEOUT_S = 30
MAX_RETRY_AFTER_S = 60
RETRIES_429 = 3
PAGE_TITLE = '작업 기록 {date}'
LANGUAGES = {'markdown': 'markdown', 'md': 'markdown'}  # everything else -> plain text
HEADING = re.compile(r'^### ((\d{4}-\d\d-\d\d) \d\d:\d\d .+?)\s*$')
FENCE = re.compile(r'^(`{3,})([^`]*)$')


class SendError(Exception):
    """A request failed. The message never contains headers or the token."""

    def __init__(self, message, status=None):
        super().__init__(message)
        self.status = status


# ---------------------------------------------------------------- configuration

def debug_on():
    return os.environ.get('NOTION_SYNC_DEBUG', '') not in ('', '0')


def config_dir():
    return os.environ.get('NOTION_CONFIG_DIR') or os.path.join(
        os.path.expanduser('~'), '.config', 'cafe-notion')


def _read_secret_file(name):
    try:
        with open(os.path.join(config_dir(), name), encoding='utf-8') as f:
            return f.read().strip()
    except (OSError, UnicodeDecodeError):
        return ''


def normalize_page_id(value):
    """Accept a bare ID, a hyphenated UUID or a page URL; return the 32-hex ID or ''."""
    found = re.findall(r'(?<![0-9a-fA-F])([0-9a-fA-F]{32}|[0-9a-fA-F]{8}-[0-9a-fA-F]{4}-'
                       r'[0-9a-fA-F]{4}-[0-9a-fA-F]{4}-[0-9a-fA-F]{12})(?![0-9a-fA-F])', value or '')
    return found[-1].replace('-', '').lower() if found else ''


def load_config():
    """Return (token, parent_page_id) or None if either is missing."""
    token = os.environ.get('NOTION_TOKEN', '').strip() or _read_secret_file('token')
    parent = normalize_page_id(os.environ.get('NOTION_PARENT_PAGE_ID', '').strip()
                               or _read_secret_file('parent_page_id'))
    if not token or not parent:
        return None
    return token, parent


def api_base():
    return (os.environ.get('NOTION_API_BASE') or DEFAULT_BASE).rstrip('/')


def min_interval():
    try:
        return float(os.environ.get('NOTION_MIN_INTERVAL') or 0.34)
    except ValueError:
        return 0.34


def log(message):
    if not debug_on():
        return
    try:
        ensure_dir()
        fd = os.open(os.path.join(config_dir(), 'debug.log'),
                     os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
        with os.fdopen(fd, 'a', encoding='utf-8') as f:
            f.write(f'{datetime.datetime.now().isoformat(timespec="seconds")} {message}\n')
    except OSError:
        pass


# ---------------------------------------------------------------- files

def ensure_dir():
    os.makedirs(config_dir(), mode=0o700, exist_ok=True)


def path_of(name):
    return os.path.join(config_dir(), name)


class FileLock:
    def __init__(self, name, blocking=True):
        self.name, self.blocking, self.f = name, blocking, None

    def __enter__(self):
        import fcntl
        ensure_dir()
        fd = os.open(path_of(self.name), os.O_RDWR | os.O_CREAT, 0o600)
        self.f = os.fdopen(fd, 'r+')
        try:
            fcntl.flock(self.f, fcntl.LOCK_EX | (0 if self.blocking else fcntl.LOCK_NB))
        except OSError:
            self.f.close()
            self.f = None
            raise
        return self

    def __exit__(self, *exc):
        if self.f:
            self.f.close()  # closing releases the flock
            self.f = None


def write_private(path, text):
    """Replace path atomically with a 600 file."""
    fd, tmp = tempfile.mkstemp(dir=os.path.dirname(path), prefix='.' + os.path.basename(path))
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.chmod(tmp, 0o600)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def read_queue():
    """Return queue entries in order. Lines that are not valid JSON objects are kept aside."""
    try:
        with open(path_of('queue.jsonl'), encoding='utf-8') as f:
            lines = f.read().splitlines()
    except FileNotFoundError:
        return []
    entries = []
    for line in lines:
        try:
            entry = json.loads(line)
        except ValueError:
            continue
        if isinstance(entry, dict) and entry.get('id'):
            entries.append(entry)
    return entries


def write_queue(entries):
    write_private(path_of('queue.jsonl'),
                  ''.join(json.dumps(e, ensure_ascii=False) + '\n' for e in entries))


def enqueue(entry):
    with FileLock('queue.lock'):
        fd = os.open(path_of('queue.jsonl'), os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
        with os.fdopen(fd, 'a', encoding='utf-8') as f:
            f.write(json.dumps(entry, ensure_ascii=False) + '\n')
            f.flush()
            os.fsync(f.fileno())


def queue_head():
    with FileLock('queue.lock'):
        entries = read_queue()
    return entries[0] if entries else None


def update_entry(entry, remove=False):
    with FileLock('queue.lock'):
        entries = read_queue()
        out = []
        for e in entries:
            if e.get('id') == entry['id']:
                if not remove:
                    out.append(entry)
            else:
                out.append(e)
        write_queue(out)


def load_state():
    try:
        with open(path_of('state.json'), encoding='utf-8') as f:
            state = json.load(f)
    except (OSError, ValueError):
        state = {}
    if not isinstance(state, dict):
        state = {}
    if not isinstance(state.get('pages'), dict):
        state['pages'] = {}
    return state


def save_state(state):
    ensure_dir()
    write_private(path_of('state.json'), json.dumps(state, ensure_ascii=False, indent=1) + '\n')


# ---------------------------------------------------------------- block -> Notion blocks

def parse_block(block):
    """Parse a HANDOFF block written by handoff_log.py into a queue entry, or None.

    "### <date> <time> <kind>" -> title; backtick fences -> code parts (body byte for byte,
    without the final newline the fence adds); other non-empty lines -> paragraph parts.
    """
    lines = block.split('\n')
    m = HEADING.match(lines[0]) if lines else None
    if not m:
        return None
    parts, text, fence, info, body = [], [], None, '', []

    def flush_text():
        joined = '\n'.join(text).strip('\n')
        if joined.strip():
            parts.append({'type': 'paragraph', 'text': joined})
        text.clear()

    for line in lines[1:]:
        if fence is None:
            f = FENCE.match(line)
            if f:
                flush_text()
                fence, info, body = f.group(1), f.group(2).strip(), []
            else:
                text.append(line)
        elif line == fence:
            parts.append({'type': 'code', 'language': LANGUAGES.get(info.lower(), 'plain text'),
                          'text': '\n'.join(body)})
            fence = None
        else:
            body.append(line)
    if fence is not None:  # unclosed fence: keep the text anyway
        parts.append({'type': 'code', 'language': 'plain text', 'text': '\n'.join(body)})
    flush_text()
    return {'id': uuid.uuid4().hex, 'date': m.group(2), 'title': m.group(1), 'parts': parts,
            'done': 0}


def units(ch):
    return 2 if ord(ch) > 0xFFFF else 1


def split_text(text, limit=TEXT_LIMIT):
    """Split into pieces of at most `limit` UTF-16 units; ''.join(result) == text."""
    pieces, start, count = [], 0, 0
    for i, ch in enumerate(text):
        u = units(ch)
        if count + u > limit:
            pieces.append(text[start:i])
            start, count = i, 0
        count += u
    if start < len(text) or not pieces:
        pieces.append(text[start:])
    return pieces


def rich_text(pieces):
    return [{'type': 'text', 'text': {'content': p}} for p in pieces]


def entry_blocks(entry):
    """Return the list of (Notion block, size in UTF-16 units) for an entry."""
    title = entry.get('title', '')
    blocks = [({'object': 'block', 'type': 'heading_3',
                'heading_3': {'rich_text': rich_text(split_text(title))}}, len(title))]
    for part in entry.get('parts', []):
        pieces = split_text(part.get('text', ''))
        for i in range(0, len(pieces), ITEMS_PER_BLOCK):
            chunk = pieces[i:i + ITEMS_PER_BLOCK]
            size = sum(units(c) for p in chunk for c in p)
            if part.get('type') == 'code':
                body = {'rich_text': rich_text(chunk), 'language': part.get('language', 'plain text')}
                blocks.append(({'object': 'block', 'type': 'code', 'code': body}, size))
            else:
                blocks.append(({'object': 'block', 'type': 'paragraph',
                                'paragraph': {'rich_text': rich_text(chunk)}}, size))
    return blocks


def entry_requests(entry):
    """Group the entry's blocks into append requests (lists of children). Deterministic."""
    requests, current, size = [], [], 0
    for block, n in entry_blocks(entry):
        if current and (len(current) >= CHILDREN_PER_REQUEST or size + n > UNITS_PER_REQUEST):
            requests.append(current)
            current, size = [], 0
        current.append(block)
        size += n
    if current:
        requests.append(current)
    return requests


# ---------------------------------------------------------------- HTTP

class Client:
    def __init__(self, token):
        self._token = token
        self._last = 0.0

    def request(self, method, path, body):
        data = json.dumps(body).encode('ascii')
        for attempt in range(RETRIES_429 + 1):
            wait = self._last + min_interval() - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            self._last = time.monotonic()
            req = urllib.request.Request(api_base() + path, data=data, method=method)
            req.add_header('Authorization', 'Bearer ' + self._token)
            req.add_header('Notion-Version', NOTION_VERSION)
            req.add_header('Content-Type', 'application/json')
            try:
                with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT_S) as resp:
                    raw = resp.read()
                return json.loads(raw.decode('utf-8')) if raw else {}
            except urllib.error.HTTPError as exc:
                status = exc.code
                retry_after = exc.headers.get('Retry-After') if exc.headers else None
                code = _error_code(exc)
                exc.close()
                if status in (429, 529) and attempt < RETRIES_429:
                    time.sleep(_retry_seconds(retry_after))
                    continue
                raise SendError(f'{method} {path_label(path)} -> HTTP {status} {code}'.rstrip(),
                                status) from None
            except (urllib.error.URLError, OSError, ValueError) as exc:
                raise SendError(f'{method} {path_label(path)} -> {exc.__class__.__name__}') from None
        raise SendError(f'{method} {path_label(path)} -> retries exhausted')


def path_label(path):
    return re.sub(r'[0-9a-fA-F-]{32,36}', '<id>', path)


def _error_code(exc):
    """Notion's error `code` field (e.g. object_not_found), never the message or headers."""
    try:
        body = json.loads(exc.read().decode('utf-8'))
        code = body.get('code', '') if isinstance(body, dict) else ''
        return code if re.fullmatch(r'[a-z_]{1,64}', code or '') else ''
    except Exception:
        return ''


def _retry_seconds(value):
    try:
        return max(0.0, min(float(value), MAX_RETRY_AFTER_S))
    except (TypeError, ValueError):
        return 1.0


# ---------------------------------------------------------------- sending

def page_for(client, state, parent, date):
    page = state['pages'].get(date)
    if page:
        return page
    title = PAGE_TITLE.format(date=date)
    result = client.request('POST', '/v1/pages', {
        'parent': {'type': 'page_id', 'page_id': parent},
        'properties': {'title': {'type': 'title', 'title': rich_text(split_text(title))}},
    })
    page = result.get('id')
    if not page:
        raise SendError('POST /v1/pages -> no id in response')
    state['pages'][date] = page
    save_state(state)
    return page


def send_entry(client, state, parent, entry):
    requests = entry_requests(entry)
    page = page_for(client, state, parent, entry['date'])
    while entry.get('done', 0) < len(requests):
        children = requests[entry.get('done', 0)]
        try:
            client.request('PATCH', f'/v1/blocks/{page}/children', {'children': children})
        except SendError as exc:
            if exc.status == 404 and entry.get('done', 0) == 0:
                # The date page was deleted or unshared: forget it, a new one is made next try.
                state['pages'].pop(entry['date'], None)
                save_state(state)
            raise
        entry['done'] = entry.get('done', 0) + 1
        if entry['done'] < len(requests):
            update_entry(entry)
    update_entry(entry, remove=True)


def drain(config):
    """Send queue entries until the queue is empty or a request fails. Returns sent count."""
    token, parent = config
    client, state, sent = Client(token), load_state(), 0
    while True:
        entry = queue_head()
        if entry is None:
            return sent
        try:
            send_entry(client, state, parent, entry)
        except SendError as exc:
            state = load_state()
            state['last_error'] = {'time': datetime.datetime.now().isoformat(timespec='seconds'),
                                   'error': str(exc)}
            save_state(state)
            log(f'send failed: {exc}')
            return sent
        sent += 1
        state['last_ok'] = datetime.datetime.now().isoformat(timespec='seconds')
        state.pop('last_error', None)
        save_state(state)


def run_sender():
    """Entry point of the detached process. Only one runs at a time."""
    config = load_config()
    if config is None:
        return
    while True:
        try:
            with FileLock('sender.lock', blocking=False):
                drain(config)
        except BlockingIOError:
            return  # another sender is running; it re-checks the queue before it exits
        # Released the lock: a hook may have enqueued after our last look and failed to get
        # the lock. Look once more; loop only if there is work and no failure just happened.
        state = load_state()
        if queue_head() is None or 'last_error' in state:
            return


# ---------------------------------------------------------------- called by the hook

def enqueue_and_spawn(block):
    """Queue `block` (HANDOFF markdown) for Notion and start the sender. Never raises, silent."""
    try:
        if load_config() is None:
            if debug_on():
                print('notion_sync: 토큰 또는 부모 페이지 ID 없음, 건너뜀', file=sys.stderr)
            return False
        entry = parse_block(block)
        if entry is None:
            return False
        enqueue(entry)
        spawn_sender()
        return True
    except Exception as exc:
        log(f'enqueue failed: {exc.__class__.__name__}')
        if debug_on():
            print(f'notion_sync: {exc.__class__.__name__}', file=sys.stderr)
        return False


def spawn_sender():
    subprocess.Popen([sys.executable, os.path.abspath(__file__), '--send'],
                     stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                     stderr=subprocess.DEVNULL, start_new_session=True, close_fds=True)


if __name__ == '__main__':
    if sys.argv[1:] == ['--send']:
        try:
            run_sender()
        except Exception as exc:  # detached: nothing to report to
            log(f'sender crashed: {exc.__class__.__name__}')
    sys.exit(0)
