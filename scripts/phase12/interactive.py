"""Read terminal input while a planner turn is in progress."""
import asyncio
from contextlib import contextmanager
import os
import select
import sys
from threading import Event, Thread


def is_stop(text):
    return text.strip().rstrip('。.!！,，、 \t') in ('停', '停止', '取消当前任务')


@contextmanager
def terminal_input(on_line):
    """Poll stdin with a bounded wait and no default-executor shutdown dependency."""
    loop = asyncio.get_running_loop()
    done = Event()

    def deliver(line):
        if not done.is_set():
            on_line(line)

    def read():
        pending = b''
        try:
            fd = sys.stdin.fileno()
            while not done.is_set():
                if not select.select([fd], [], [], 0.1)[0]:
                    continue
                if done.is_set():
                    break
                chunk = os.read(fd, 4096)
                if not chunk:
                    if pending:
                        loop.call_soon_threadsafe(deliver, pending.decode('utf-8', 'replace'))
                    break
                *lines, pending = (pending + chunk).split(b'\n')
                for line in lines:
                    loop.call_soon_threadsafe(deliver, line.decode('utf-8', 'replace'))
        except (OSError, ValueError):
            pass
        finally:
            loop.call_soon_threadsafe(deliver, None)

    reader = Thread(target=read, name='robot-terminal-input', daemon=True)
    reader.start()
    try:
        yield
    finally:
        done.set()
        reader.join(.25)
