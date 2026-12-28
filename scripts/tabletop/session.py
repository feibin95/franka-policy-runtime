"""Shared streaming RGB recorder for completed simulation steps."""
from contextlib import contextmanager
import subprocess


@contextmanager
def record_video(path, fps, size):
    args = ['ffmpeg', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
            '-s', f'{size[0]}x{size[1]}', '-framerate', str(fps), '-i', '-', '-an',
            '-c:v', 'libx264', '-threads', '4', '-preset', 'veryfast', '-crf', '16',
            '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(path)]
    with subprocess.Popen(args, stdin=subprocess.PIPE) as encoder:
        yield encoder.stdin
    if encoder.returncode:
        raise RuntimeError('Video encoder failed')
