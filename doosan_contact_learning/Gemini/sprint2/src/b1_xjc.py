"""Linux XJC FC04 only. No sensor writes, motion, gripper or enable commands."""
import fcntl
import os
from pathlib import Path
import select
import struct
import subprocess
import termios
import time
from contextlib import contextmanager

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
LOCAL = ROOT / "outputs/gemini_sprint2/B1"
OUT = ROOT / "Gemini/sprint2/results/B1"
FS = np.array([200., 200., 200., 5., 5., 5.])
AXES = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")


def crc(data):
    c = 0xffff
    for byte in data:
        c ^= byte
        for _ in range(8):
            c = (c >> 1) ^ (0xa001 if c & 1 else 0)
    return struct.pack("<H", c)


HEADER = bytes.fromhex("01 04 00 00 00 0c")
REQUEST = HEADER + crc(HEADER)


def decode(frame):
    if (len(frame) != 29 or frame[:3] != b"\x01\x04\x18" or crc(frame[:-2]) != frame[-2:]):
        raise ValueError("invalid FC04 frame or CRC")
    values = np.array(struct.unpack(">6f", frame[3:-2]))
    if not np.isfinite(values).all():
        raise ValueError("nonfinite FC04 values")
    return values


@contextmanager
def exclusive():
    paths = list(Path("/dev/serial/by-id").glob("usb-FTDI*"))
    if len(paths) != 1 or not paths[0].resolve(strict=True).name.startswith("ttyUSB"):
        raise RuntimeError("single FTDI by-id device required")
    target = paths[0]
    check = subprocess.run(["fuser", str(target)], capture_output=True, timeout=2)
    if check.returncode != 1 or check.stderr or check.stdout:
        raise RuntimeError("serial port busy or ownership unknown")
    fd = os.open(target, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK | os.O_CLOEXEC)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        try:
            old = termios.tcgetattr(fd)
            cfg = termios.tcgetattr(fd)
            cfg[:6] = [0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0,
                       termios.B115200, termios.B115200]
            cfg[6][termios.VMIN] = cfg[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, cfg)
            try:
                yield fd
            finally:
                termios.tcsetattr(fd, termios.TCSANOW, old)
        finally:
            fcntl.ioctl(fd, termios.TIOCNXCL)
    finally:
        os.close(fd)


def read(fd):
    termios.tcflush(fd, termios.TCIFLUSH)
    start = time.monotonic()
    if os.write(fd, REQUEST) != len(REQUEST):
        raise IOError("partial FC04 request")
    buf = bytearray()
    while len(buf) < 29:
        remaining = .15 - (time.monotonic()-start)
        if remaining <= 0 or not select.select([fd], [], [], remaining)[0]:
            raise TimeoutError("FC04 timeout")
        data = os.read(fd, 29-len(buf))
        if not data:
            raise IOError("sensor disconnected")
        buf.extend(data)
        if len(buf) >= 2 and buf[1] != 4:
            raise IOError("unexpected FC04 response")
    return decode(buf)


def stream(fd, seconds, monitor=None):
    rows = []
    begin = time.monotonic()
    while True:
        w = read(fd)
        now = time.monotonic()
        if np.any(np.abs(w) >= FS):
            raise RuntimeError("raw full-scale limit reached")
        pose = () if monitor is None else monitor()
        rows.append((now-begin, *w, *pose))
        if now-begin >= seconds:
            break
        time.sleep(.002)
    data = np.array(rows)
    if len(data) < 2 or np.diff(data[:, 0]).max() > .25:
        raise RuntimeError("incomplete sample stream")
    return data


def stats(data):
    t, x = data[:, 0], data[:, 1:7]
    if not np.isfinite(data).all() or np.any(np.diff(t) <= 0):
        raise ValueError("invalid sample")
    return dict(n=len(t), seconds=t[-1], hz=(len(t)-1)/(t[-1]-t[0]), mean=x.mean(0),
                sd=x.std(0, ddof=1), peak_fraction=np.max(abs(x), axis=0)/FS,
                jitter_ms=np.std(np.diff(t), ddof=1)*1000)


def capture(name, seconds):
    LOCAL.mkdir(parents=True, exist_ok=True)
    with exclusive() as fd:
        data = stream(fd, seconds)
    np.save(LOCAL/(name+".npy"), data, allow_pickle=False)
    print(name, stats(data), flush=True)
    return data


if __name__ == "__main__":
    capture("unverified", 10.)
