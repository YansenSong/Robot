#!/usr/bin/env python3
"""Read and summarize S21C six-channel ultrasonic frames on Linux."""

import argparse
from contextlib import contextmanager
import os
import select
import statistics
import struct
import termios
import time
import tty


FRAME_SIZE = 19
NO_ECHO_MM = 5200


def decode_frames(buffer):
    """Consume complete frames, preserving a partial frame between reads."""
    while buffer:
        start = buffer.find(b'\x7b')
        if start < 0:
            buffer.clear()
            return
        del buffer[:start]
        if len(buffer) < FRAME_SIZE:
            return
        if buffer[18] != 0x7D or sum(buffer[:17]) % 256 != buffer[17]:
            del buffer[0]
            continue
        yield struct.unpack_from('>6H', buffer, 1)
        del buffer[:FRAME_SIZE]


@contextmanager
def open_serial(port):
    with open(port, 'rb', buffering=0) as serial:
        fd = serial.fileno()
        original = termios.tcgetattr(fd)
        try:
            tty.setraw(fd, termios.TCSANOW)
            settings = termios.tcgetattr(fd)
            settings[4] = settings[5] = termios.B115200
            settings[2] &= ~(termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
            settings[2] |= termios.CLOCAL | termios.CREAD
            termios.tcsetattr(fd, termios.TCSAFLUSH, settings)
            yield fd
        finally:
            try:
                termios.tcsetattr(fd, termios.TCSANOW, original)
            except termios.error:
                if os.isatty(fd):
                    raise


def capture(port, seconds):
    buffer = bytearray()
    frames = []
    received = 0
    with open_serial(port) as fd:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            remaining = max(0, end - time.monotonic())
            if not select.select([fd], [], [], remaining)[0]:
                break
            chunk = os.read(fd, 4096)
            if not chunk:
                raise OSError('串口已断开')
            received += len(chunk)
            buffer.extend(chunk)
            frames.extend(decode_frames(buffer))
    return received, frames


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', nargs='?', default='/dev/ttyACM0')
    parser.add_argument('--seconds', type=float, default=5)
    args = parser.parse_args()
    if not 0 < args.seconds <= 300:
        parser.error('--seconds 必须大于 0 且不超过 300')
    try:
        received, frames = capture(args.port, args.seconds)
    except (OSError, termios.error) as error:
        parser.exit(2, f'{args.port} 读取失败：{error}\n')
    print(f'{args.port} | 115200 8N1 | {received} 字节 | {len(frames)} 个有效帧')
    if not frames:
        print('收到字节但协议不匹配，请核对固件。' if received else '采样期间未收到任何字节。')
        return 1
    for channel, samples in zip('ABCDEF', zip(*frames)):
        measured = [value for value in samples if 0 < value < NO_ECHO_MM]
        detail = '无测距样本'
        if measured:
            detail = (f'{len(measured)} 个测距样本，中位数 {statistics.median(measured):g} mm'
                      f'，范围 {min(measured)}–{max(measured)} mm')
        no_echo = samples.count(NO_ECHO_MM)
        other = len(samples) - no_echo - len(measured)
        print(f'{channel}: {detail}；超时默认值 {no_echo} 个；其他值 {other} 个'
              f'；末帧 {samples[-1]} mm')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
