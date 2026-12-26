"""Commands of a person on this PC to the running node: status, ice, reset, ready.

Over a socket file next to the records, not over ROS: nobody on the CafeOS network can clear an error.
"""
from __future__ import annotations

import json
import os
import socket
import threading


def path_of(folder: str) -> str:
    return os.path.join(os.path.abspath(os.path.expanduser(folder)), 'control')


def serve(folder: str, answer) -> socket.socket:
    """answer(list of words) -> {'ok': bool, 'text': str}. Runs in a thread until the socket is closed."""
    path = path_of(folder)
    if os.path.exists(path):
        os.unlink(path)              # the lock of the store is ours, so the socket is a left-over
    server = socket.socket(socket.AF_UNIX)
    server.bind(path)
    os.chmod(path, 0o600)
    server.listen(4)

    def loop():
        while True:
            try:
                client, _ = server.accept()
            except OSError:
                return
            with client:
                try:
                    client.settimeout(5.0)
                    words = json.loads(client.makefile('r', encoding='utf-8').readline())
                    reply = answer(words)
                except Exception as exc:  # noqa: BLE001 - one bad command must not end the thread
                    reply = {'ok': False, 'text': repr(exc)}
                try:
                    client.sendall((json.dumps(reply, ensure_ascii=False) + '\n').encode())
                except OSError:
                    pass
    threading.Thread(target=loop, daemon=True).start()
    return server


def ask(folder: str, words, timeout=120.0) -> dict | None:
    """The node's answer, None when no node runs with this folder."""
    client = socket.socket(socket.AF_UNIX)
    client.settimeout(timeout)
    with client:
        try:
            client.connect(path_of(folder))
        except (FileNotFoundError, ConnectionRefusedError):
            return None
        client.sendall((json.dumps(list(words)) + '\n').encode())
        return json.loads(client.makefile('r', encoding='utf-8').readline())
