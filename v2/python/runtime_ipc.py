"""Host-side connection to the Python 3.12 VLA worker."""
import os
from pathlib import Path
import socket
import subprocess
from multiprocessing.connection import Connection


class Worker:
    def __init__(self, role):
        if role not in ('policy', 'sim'):
            raise ValueError('role must be policy or sim')
        parent, child = socket.socketpair()
        root = Path(os.environ.get(
            'VLA_EXPERIMENT_ROOT',
            str(Path.home() / 'Documents/Codex/expert-rl-cpu-walkthrough'),
        ))
        python = os.environ.get('VLA_PYTHON', str(root / '.venv/bin/python'))
        env = os.environ.copy()
        env.pop('PYTHONPATH', None)
        try:
            self.process = subprocess.Popen(
                [python, str(Path(__file__).with_name('runtime_worker.py')), role,
                 '--fd', str(child.fileno())],
                pass_fds=(child.fileno(),), env=env,
            )
        except BaseException:
            parent.close()
            child.close()
            raise
        child.close()
        self.conn = Connection(parent.detach())
        try:
            response = self.conn.recv()
            if response.get('error'):
                raise RuntimeError(response['error'])
            if response != {'ready': True}:
                raise RuntimeError('invalid worker ready response')
        except BaseException:
            self.close()
            raise

    def call(self, request):
        self.conn.send(request)
        response = self.conn.recv()
        if 'error' in response:
            raise RuntimeError(response['error'])
        return response

    def close(self):
        if not self.conn.closed:
            try:
                self.conn.send({'op': 'close'})
            except (BrokenPipeError, EOFError, OSError):
                pass
            self.conn.close()
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
