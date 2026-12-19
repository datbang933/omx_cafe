#!/usr/bin/env python3
"""Cyclo Intelligence control for the OMX panel (ui/server.py): recording, conversion, inference.

Runs inside the Cyclo container (host network) while Cyclo's bringup is up. Calls the
same ROS services the Cyclo web screen calls and serves them on 127.0.0.1:

    GET  /state   latest /data/recording/status, /task/inference_status and /data/status,
                  each with its age in seconds
    POST /call    {"service": "command", "command": "START_SEGMENT", "task": {...}, ...}
                  {"service": "robot_types"} | {"service": "set_robot_type", "robot_type": ...}

POST needs the X-Token header with the token from --token-file. A call that does not
answer in time comes back as {"unknown": true}: the request may still have been done.
"""
import argparse
import json
import math
import os
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

COMMAND_SERVICE = '/task/command'
STATUS_TOPICS = {
    'recording': ('/data/recording/status', 'RecordingStatus'),
    'inference': ('/task/inference_status', 'InferenceStatus'),
    'data': ('/data/status', 'DataOperationStatus'),
}
# SendCommand constants this agent may send, by name. Anything else is refused.
COMMANDS = (
    'SET_TASK_INFO', 'PREPARE_SESSION', 'START_SEGMENT', 'STOP_SEGMENT', 'CANCEL_SEGMENT',
    'FINISH_EPISODE', 'DISCARD_EPISODE', 'FINISH', 'CANCEL', 'REFRESH_TOPICS', 'CONVERT_MP4',
    'START_INFERENCE', 'STOP_INFERENCE', 'RESUME_INFERENCE', 'UPDATE_INSTRUCTION', 'GET_INFERENCE_STATUS',
)
REQUEST_FIELDS = ('segment_index', 'conversion_fps', 'convert_v21', 'convert_v30')


def plain(value):
    """A ROS message or field as JSON-ready data."""
    if hasattr(value, 'get_fields_and_field_types'):
        return {name: plain(getattr(value, name)) for name in value.get_fields_and_field_types()}
    if isinstance(value, (list, tuple)) or type(value).__name__ in ('array', 'ndarray'):
        return [plain(v) for v in value]
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, bytes):
        return list(value)
    return value


def fill(msg, data):
    """Sets the fields of a ROS message from a dict; unknown keys are an error."""
    fields = msg.get_fields_and_field_types()
    for key, value in data.items():
        if key not in fields:
            raise ValueError(f'모르는 필드: {key}')
        kind = fields[key]
        if kind.startswith('sequence<string') or kind.startswith('string['):
            value = [str(v) for v in value]
        elif kind.startswith('sequence<') or '[' in kind:
            value = list(value)
        elif kind == 'string':
            value = str(value)
        elif kind == 'boolean':
            value = bool(value)
        elif kind in ('float', 'double'):
            value = float(value)
        elif kind.startswith(('int', 'uint')):
            value = int(value)
        setattr(msg, key, value)
    return msg


class Agent:

    def __init__(self, node, timeout):
        from interfaces.msg import DataOperationStatus, InferenceStatus, RecordingStatus
        from interfaces.srv import GetRobotTypeList, SendCommand, SetRobotType
        self.node, self.timeout = node, timeout
        self.SendCommand, self.GetRobotTypeList, self.SetRobotType = SendCommand, GetRobotTypeList, SetRobotType
        self.lock = threading.Lock()
        self.latest = {}
        types = {'RecordingStatus': RecordingStatus, 'InferenceStatus': InferenceStatus,
                 'DataOperationStatus': DataOperationStatus}
        for key, (topic, kind) in STATUS_TOPICS.items():
            node.create_subscription(types[kind], topic, lambda m, k=key: self.status(k, m), 10)
        self.clients = {
            'command': node.create_client(SendCommand, COMMAND_SERVICE),
            'robot_types': node.create_client(GetRobotTypeList, '/get_robot_types'),
            'set_robot_type': node.create_client(SetRobotType, '/set_robot_type'),
        }

    def status(self, key, msg):
        with self.lock:
            self.latest[key] = (plain(msg), time.monotonic())

    def state(self):
        now = time.monotonic()
        with self.lock:
            out = {k: dict(v[0], age=round(now - v[1], 3)) for k, v in self.latest.items()}
        out['services'] = {k: c.service_is_ready() for k, c in self.clients.items()}
        return out

    def request(self, body):
        service = body.get('service')
        if service == 'command':
            name = body.get('command')
            if name not in COMMANDS:
                raise ValueError(f'보낼 수 없는 명령: {name}')
            req = self.SendCommand.Request()
            req.command = getattr(self.SendCommand.Request, name)
            fill(req.task_info, body.get('task') or {})
            fill(req, {k: body[k] for k in REQUEST_FIELDS if k in body})
            return req
        if service == 'robot_types':
            return self.GetRobotTypeList.Request()
        if service == 'set_robot_type':
            return self.SetRobotType.Request(robot_type=str(body.get('robot_type') or ''))
        raise ValueError(f'모르는 서비스: {service}')

    def call(self, body):
        req = self.request(body)
        client = self.clients[body['service']]
        if not client.service_is_ready():
            return {'success': False, 'message': 'Cyclo 서비스가 아직 없습니다. Cyclo가 켜졌는지 확인하세요.'}
        done = threading.Event()
        future = client.call_async(req)
        future.add_done_callback(lambda _: done.set())
        timeout = float(body.get('timeout') or self.timeout)
        if not done.wait(timeout):
            return {'success': False, 'unknown': True,
                    'message': f'{timeout:.0f}초 안에 답이 없습니다. 처리됐는지 상태를 보세요.'}
        return plain(future.result())


def make_handler(agent, token):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def send_json(self, data, status=200):
            body = json.dumps(data, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path.split('?', 1)[0] == '/state':
                return self.send_json(agent.state())
            self.send_json({'error': 'not found'}, 404)

        def do_POST(self):
            if self.path != '/call':
                return self.send_json({'error': 'not found'}, 404)
            if not token or self.headers.get('X-Token') != token:
                return self.send_json({'error': 'forbidden'}, 403)
            try:
                length = int(self.headers.get('Content-Length') or 0)
                body = json.loads(self.rfile.read(length) or b'{}')
                return self.send_json(agent.call(body))
            except (ValueError, TypeError, AttributeError) as exc:
                return self.send_json({'error': str(exc)}, 400)

    return Handler


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=7072)
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--token-file', required=True)
    ap.add_argument('--timeout', type=float, default=30.0, help='서비스 응답을 기다리는 시간(초)')
    a = ap.parse_args(argv)
    with open(a.token_file, encoding='utf-8') as f:
        token = f.read().strip()
    os.unlink(a.token_file)

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    rclpy.init()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: os._exit(0))
    node = rclpy.create_node('omx_panel_cyclo')
    agent = Agent(node, a.timeout)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    server = ThreadingHTTPServer((a.host, a.port), make_handler(agent, token))
    server.daemon_threads = True
    print(f'cyclo_agent ready on {a.host}:{a.port}', flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
