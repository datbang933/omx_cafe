#!/usr/bin/env python3
"""Read-only ROS view for the OMX panel (ui/server.py).

Runs inside the robot container (host network) while Zenoh is up. Subscribes to
the camera, joint, collision guard, motor monitor and policy gate topics and
serves them over HTTP on 127.0.0.1. Publishes nothing and calls no service.

    GET /state              latest values as JSON, each with its age in seconds
    GET /camera/<name>      MJPEG stream of /<name>/image_raw/compressed
    GET /snapshot/<name>    the latest JPEG
"""
import argparse
import json
import math
import os
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

EVENT_KEEP = 50
STRING_TOPICS = {
    'guard': '/collision_guard/state',
    'monitor': '/dxl_monitor/status',
    'gate': '/policy_gate/state',
    'pose': '/omx_pose/active',
}
EVENT_TOPICS = {
    'guard_event': '/collision_guard/events',
    'monitor_alarm': '/dxl_monitor/alarm',
}


def finite(value):
    return value if isinstance(value, float) and math.isfinite(value) else None


class View:
    """Latest messages, kept apart from ROS so the HTTP side never blocks a callback."""

    def __init__(self, sets, cameras):
        self.lock = threading.Lock()
        self.frame_ready = threading.Condition(self.lock)
        self.sets = list(sets)
        self.cameras = list(cameras)
        self.started = time.monotonic()
        self.joints = {}       # (set, arm) -> {'names', 'position', 'at'}
        self.strings = {}      # key -> {'data', 'at'}
        self.events = []       # {'topic', 'data', 'at', 'wall'}
        self.counts = {}       # 'guard_event:hold' -> events since start, for per-episode counts
        self.frames = {}       # camera -> {'jpeg', 'at', 'count', 'format'}

    def joint_state(self, key, msg):
        with self.lock:
            self.joints[key] = {'names': list(msg.name),
                                'position': [finite(float(p)) for p in msg.position],
                                'at': time.monotonic()}

    def string(self, key, data):
        with self.lock:
            self.strings[key] = {'data': data, 'at': time.monotonic()}

    def event(self, key, data):
        try:
            kind = json.loads(data).get('kind') or 'other'
        except (ValueError, AttributeError):
            kind = 'other'
        with self.lock:
            name = f'{key}:{kind}'
            self.counts[name] = self.counts.get(name, 0) + 1
            self.events.append({'topic': key, 'data': data, 'at': time.monotonic(), 'wall': time.time()})
            del self.events[:-EVENT_KEEP]

    def frame(self, name, msg):
        with self.frame_ready:
            old = self.frames.get(name)
            self.frames[name] = {'jpeg': bytes(msg.data), 'at': time.monotonic(),
                                 'count': (old['count'] + 1) if old else 1, 'format': msg.format}
            self.frame_ready.notify_all()

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            arms = {}
            for (name, arm), value in self.joints.items():
                arms.setdefault(name, {})[arm] = {'names': value['names'], 'position': value['position'],
                                                  'age': round(now - value['at'], 3)}
            strings = {}
            for key, value in self.strings.items():
                try:
                    data = json.loads(value['data'])
                except ValueError:
                    data = value['data']
                strings[key] = {'data': data, 'age': round(now - value['at'], 3)}
            cameras = {name: {'age': round(now - f['at'], 3), 'count': f['count'], 'bytes': len(f['jpeg'])}
                       for name, f in self.frames.items()}
            events = [{'topic': e['topic'], 'data': e['data'], 'wall': e['wall']} for e in self.events]
            counts = dict(self.counts)
        return {'uptime': round(now - self.started, 1), 'sets': self.sets, 'arms': arms,
                'topics': strings, 'cameras': cameras, 'camera_names': self.cameras, 'events': events,
                'event_counts': counts}

    def latest_frame(self, name, after=0, timeout=2.0):
        """The newest frame with a count above `after`, waiting up to `timeout`; None if none came."""
        deadline = time.monotonic() + timeout
        with self.frame_ready:
            while True:
                f = self.frames.get(name)
                if f and f['count'] > after and f['format'].find('jpeg') >= 0:
                    return f['count'], f['jpeg']
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                self.frame_ready.wait(left)


def make_handler(view, max_fps):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def send_json(self, data, status=200):
            body = json.dumps(data, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split('?', 1)[0]
            if path == '/state':
                return self.send_json(view.snapshot())
            parts = path.strip('/').split('/')
            if len(parts) == 2 and parts[0] in ('camera', 'snapshot') and parts[1] in view.cameras:
                return self.stream(parts[1]) if parts[0] == 'camera' else self.one(parts[1])
            self.send_json({'error': 'not found'}, 404)

        def one(self, name):
            got = view.latest_frame(name, timeout=1.0)
            if got is None:
                return self.send_json({'error': 'no frame'}, 503)
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(got[1])))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(got[1])

        def stream(self, name):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.end_headers()
            count, gap = 0, 1.0 / max_fps
            try:
                while True:
                    started = time.monotonic()
                    got = view.latest_frame(name, after=count, timeout=5.0)
                    if got is None:
                        continue   # keep the connection; frames may come back after a restart
                    count, jpeg = got
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                     + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
                    self.wfile.flush()
                    rest = gap - (time.monotonic() - started)
                    if rest > 0:
                        time.sleep(rest)
            except (BrokenPipeError, ConnectionResetError):
                pass
            self.close_connection = True

    return Handler


def subscribe(node, view):
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, JointState
    from std_msgs.msg import String

    for name in view.sets:
        for arm, topic in (('follower', f'/{name}/joint_states'), ('leader', f'/{name}/leader/joint_states')):
            node.create_subscription(JointState, topic,
                                     lambda m, k=(name, arm): view.joint_state(k, m), qos_profile_sensor_data)
    for key, topic in STRING_TOPICS.items():
        node.create_subscription(String, topic, lambda m, k=key: view.string(k, m.data), 10)
    for key, topic in EVENT_TOPICS.items():
        node.create_subscription(String, topic, lambda m, k=key: view.event(k, m.data), 100)
    for name in view.cameras:
        node.create_subscription(CompressedImage, f'/{name}/image_raw/compressed',
                                 lambda m, n=name: view.frame(n, m), qos_profile_sensor_data)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', type=int, default=7091)
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--sets', nargs='*', default=[])
    ap.add_argument('--cameras', nargs='*', default=[])
    ap.add_argument('--max-fps', type=float, default=15.0)
    a = ap.parse_args(argv)

    view = View(a.sets, a.cameras)
    server = ThreadingHTTPServer((a.host, a.port), make_handler(view, max(1.0, a.max_fps)))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()

    import rclpy
    rclpy.init()
    # Nothing here to save or undo: end at once on a signal, even while Zenoh itself is going away.
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: os._exit(0))
    node = rclpy.create_node('omx_panel_view')
    subscribe(node, view)
    print(f'ui_bridge ready on {a.host}:{a.port} sets={a.sets} cameras={a.cameras}', flush=True)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
