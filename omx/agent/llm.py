"""Calls to Claude (Anthropic Messages API with tool use) and the images that go with them.

Requests follow the Anthropic docs (checked 2026-12-21):
  models   https://platform.claude.com/docs/en/about-claude/models/overview
  tools    https://platform.claude.com/docs/en/agents-and-tools/tool-use/overview
           https://platform.claude.com/docs/en/agents-and-tools/tool-use/handle-tool-calls
           (a tool_result's content may be a list of text and image blocks)
  images   https://platform.claude.com/docs/en/build-with-claude/vision (base64 image blocks)
  coords   https://platform.claude.com/docs/en/build-with-claude/vision-coordinates
The SDK (package anthropic) is imported only by SdkBackend, so the runner and its tests work
without it; FakeBackend answers from a script instead of the API.
"""
from __future__ import annotations

import base64
import io
import json
import os
import time
from dataclasses import dataclass, field
from typing import Any, Callable

FALLBACK_BETA = 'server-side-fallback-2026-07-01'


class LlmError(Exception):
    """The API call failed (after the SDK's own retries)."""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(f'{code}: {message}')
        self.code = code
        self.message = message


def get(block: Any, key: str, default: Any = None) -> Any:
    """Field of a content block, whether it is an SDK object or a plain dict."""
    if isinstance(block, dict):
        return block.get(key, default)
    return getattr(block, key, default)


# ---------------------------------------------------------------- images

def prepare_image(src: str, out_path: str, max_long_edge: int, quality: int) -> dict[str, Any]:
    """Shrink a camera picture to max_long_edge (aspect kept), save it as JPEG and return the
    base64 data and size. Claude's image coordinates are pixels of this saved picture."""
    from PIL import Image
    with Image.open(src) as img:
        img = img.convert('RGB')
        w, h = img.size
        scale = min(1.0, float(max_long_edge) / max(w, h))
        if scale < 1.0:
            img = img.resize((max(1, round(w * scale)), max(1, round(h * scale))), Image.LANCZOS)
        os.makedirs(os.path.dirname(out_path) or '.', exist_ok=True)
        buf = io.BytesIO()
        img.save(buf, 'JPEG', quality=int(quality))
        data = buf.getvalue()
        size = img.size
    with open(out_path, 'wb') as f:
        f.write(data)
    return {'path': out_path, 'source': src, 'width': size[0], 'height': size[1],
            'data': base64.standard_b64encode(data).decode('ascii')}


def image_block(prepared: dict[str, Any]) -> dict[str, Any]:
    return {'type': 'image', 'source': {'type': 'base64', 'media_type': 'image/jpeg', 'data': prepared['data']}}


# ---------------------------------------------------------------- summaries for the record

def _short(text: str, limit: int = 2000) -> str:
    text = text or ''
    return text if len(text) <= limit else text[:limit] + f'... ({len(text)} chars)'


def summarize_content(content: Any, image_paths: dict[int, str] | None = None) -> list[dict[str, Any]]:
    """Content blocks without base64 data or thinking text (records keep the picture paths)."""
    if isinstance(content, str):
        return [{'type': 'text', 'text': _short(content)}]
    out = []
    for block in content or []:
        kind = get(block, 'type')
        if kind == 'text':
            out.append({'type': 'text', 'text': _short(get(block, 'text', ''))})
        elif kind == 'image':
            path = (image_paths or {}).get(id(block)) or get(block, '_path')
            out.append({'type': 'image', 'path': path})
        elif kind == 'tool_use':
            out.append({'type': 'tool_use', 'id': get(block, 'id'), 'name': get(block, 'name'),
                        'input': get(block, 'input')})
        elif kind == 'tool_result':
            out.append({'type': 'tool_result', 'tool_use_id': get(block, 'tool_use_id'),
                        'is_error': bool(get(block, 'is_error', False)),
                        'content': summarize_content(get(block, 'content'), image_paths)})
        elif kind in ('thinking', 'redacted_thinking'):
            out.append({'type': kind})
        else:
            out.append({'type': kind})
    return out


# ---------------------------------------------------------------- replies

@dataclass
class Reply:
    content: list[Any]                  # as returned; sent back unchanged in the next request
    stop_reason: str | None
    model: str | None
    usage: dict[str, int]
    duration_s: float

    @property
    def text(self) -> str:
        return '\n'.join(get(b, 'text', '') for b in self.content if get(b, 'type') == 'text').strip()

    @property
    def tool_uses(self) -> list[Any]:
        return [b for b in self.content if get(b, 'type') == 'tool_use']


USAGE_KEYS = ('input_tokens', 'output_tokens', 'cache_read_input_tokens', 'cache_creation_input_tokens')


def usage_dict(usage: Any) -> dict[str, int]:
    return {k: int(get(usage, k, 0) or 0) for k in USAGE_KEYS}


# ---------------------------------------------------------------- backends

class SdkBackend:
    """The real API through the anthropic SDK (install it in omx/agent/.venv, requirements.txt)."""

    def __init__(self, api_key: str, api_cfg: dict[str, Any]) -> None:
        import anthropic
        self._anthropic = anthropic
        self.client = anthropic.Anthropic(api_key=api_key, max_retries=int(api_cfg.get('max_retries', 2)),
                                          timeout=float(api_cfg.get('request_timeout_s', 120)))
        self.fallbacks = api_cfg.get('refusal_fallback')

    def create(self, role: str, **request: Any) -> Any:
        a = self._anthropic
        try:
            if self.fallbacks:
                return self.client.beta.messages.create(betas=[FALLBACK_BETA], fallbacks=self.fallbacks, **request)
            return self.client.messages.create(**request)
        except a.AuthenticationError as exc:
            raise LlmError('api_auth', 'API 키가 거부되었습니다(키 파일 내용 확인)') from exc
        except a.PermissionDeniedError as exc:
            raise LlmError('api_permission', str(exc.message)) from exc
        except a.NotFoundError as exc:
            raise LlmError('api_not_found', f'모델 또는 주소가 없습니다: {exc.message}') from exc
        except a.RateLimitError as exc:
            raise LlmError('api_rate_limit', str(exc.message)) from exc
        except a.BadRequestError as exc:
            raise LlmError('api_bad_request', str(exc.message)) from exc
        except a.APIStatusError as exc:
            raise LlmError('api_status', f'{exc.status_code}: {exc.message}') from exc
        except a.APITimeoutError as exc:
            raise LlmError('api_timeout', '응답 시간 초과') from exc
        except a.APIConnectionError as exc:
            raise LlmError('api_connection', '네트워크 연결 실패') from exc


class FakeBackend:
    """Answers from a script instead of the API (tests, and runs without a key).

    script: {role: [reply, ...]} or a callable(role, request) -> reply. A reply is a dict
    {'content': [blocks], 'stop_reason': ..., 'usage': {...}}; when 'stop_reason' is missing it is
    'tool_use' if there is a tool_use block, else 'end_turn'. Every request is kept in .requests.
    """

    def __init__(self, script: dict[str, list[dict]] | Callable[[str, dict], dict]) -> None:
        self.script = script
        self.requests: list[tuple[str, dict]] = []
        self._ids = 0

    def create(self, role: str, **request: Any) -> dict[str, Any]:
        request['messages'] = list(request['messages'])      # as sent now (the runner appends to its list later)
        self.requests.append((role, request))
        if callable(self.script):
            reply = self.script(role, request)
        else:
            queue = self.script.get(role) or []
            if not queue:
                raise LlmError('fake_empty', f'가짜 Claude 대본에 {role} 의 답이 더 없습니다')
            reply = queue.pop(0)
        content = []
        for block in reply.get('content', []):
            block = dict(block)
            if block.get('type') == 'tool_use' and 'id' not in block:
                self._ids += 1
                block['id'] = f'toolu_fake_{self._ids:03d}'
            content.append(block)
        stop = reply.get('stop_reason') or ('tool_use' if any(b['type'] == 'tool_use' for b in content) else 'end_turn')
        usage = {'input_tokens': 100, 'output_tokens': 20, 'cache_read_input_tokens': 0,
                 'cache_creation_input_tokens': 0}
        usage.update(reply.get('usage') or {})
        return {'content': content, 'stop_reason': stop, 'model': request.get('model'), 'usage': usage}


# ---------------------------------------------------------------- the caller

@dataclass
class Claude:
    """Builds requests from role settings and calls the backend."""
    backend: Any
    api_cfg: dict[str, Any] = field(default_factory=dict)

    def request(self, role_cfg: dict, system: str, messages: list, tools: list | None = None,
                one_tool: bool = True, output_schema: dict | None = None) -> dict[str, Any]:
        req: dict[str, Any] = {
            'model': role_cfg['model'],
            'max_tokens': int(role_cfg['max_tokens']),
            'system': system,
            'messages': messages,
        }
        output_config: dict[str, Any] = {}
        if role_cfg.get('effort'):
            output_config['effort'] = role_cfg['effort']
        if output_schema:
            output_config['format'] = {'type': 'json_schema', 'schema': output_schema}
        if output_config:
            req['output_config'] = output_config
        if tools:
            req['tools'] = tools
            # Forced tool_choice (any/tool) is refused by the current models; auto + one call per turn.
            req['tool_choice'] = {'type': 'auto', 'disable_parallel_tool_use': bool(one_tool)}
        if self.api_cfg.get('cache', True):
            req['cache_control'] = {'type': 'ephemeral'}
        return req

    def call(self, role: str, role_cfg: dict, system: str, messages: list, tools: list | None = None,
             one_tool: bool = True, output_schema: dict | None = None) -> tuple[Reply, dict]:
        req = self.request(role_cfg, system, messages, tools, one_tool, output_schema)
        t0 = time.monotonic()
        raw = self.backend.create(role, **req)
        duration = time.monotonic() - t0
        return Reply(content=list(get(raw, 'content', []) or []), stop_reason=get(raw, 'stop_reason'),
                     model=get(raw, 'model'), usage=usage_dict(get(raw, 'usage', {})),
                     duration_s=duration), req


def parse_json_text(text: str) -> dict[str, Any] | None:
    """The first JSON object in a text answer (structured output gives the object alone)."""
    text = (text or '').strip()
    try:
        value = json.loads(text)
        return value if isinstance(value, dict) else None
    except ValueError:
        pass
    start, end = text.find('{'), text.rfind('}')
    if 0 <= start < end:
        try:
            value = json.loads(text[start:end + 1])
            return value if isinstance(value, dict) else None
        except ValueError:
            return None
    return None
