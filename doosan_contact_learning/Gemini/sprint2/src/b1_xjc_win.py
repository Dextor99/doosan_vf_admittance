"""Windows serial transport. No XJC operations other than FC04, no jaw drive."""
import argparse
from contextlib import contextmanager
import importlib
import os
import sys
import time
from types import ModuleType

import numpy as np
import serial
from serial.tools import list_ports


def import_posix_baseline(name):
    """Load original arithmetic on Windows. Missing POSIX I/O remains unusable."""
    added = {}
    if os.name == "nt":
        for key in ("termios", "fcntl"):
            if key not in sys.modules:
                added[key] = sys.modules[key] = ModuleType(key)
    try:
        return importlib.import_module(name)
    finally:
        for key in added:
            del sys.modules[key]


baseline = import_posix_baseline("b1_xjc")
LOCAL, OUT, AXES, FS = baseline.LOCAL, baseline.OUT, baseline.AXES, baseline.FS
REQUEST, crc, stats = baseline.REQUEST, baseline.crc, baseline.stats
STATE_QUERY = bytes.fromhex("EB 90 01 01 41 43")


def discover(port=None, *, jaw=False):
    def matches(p):
        text = " ".join(str(getattr(p, k, "") or "") for k in ("description", "manufacturer")).upper()
        if jaw:
            return p.vid == 0x1a86 and p.pid in (0x7523, 0x5523, 0x55d4)
        return ((p.vid == 0x0403 and p.pid in (0x6001, 0x6010, 0x6011, 0x6014, 0x6015))
                or (p.vid is None and "FTDI" in text))
    found = [p.device for p in list_ports.comports() if matches(p)
             and (not port or p.device.upper() == port.upper())]
    if len(found) != 1:
        raise RuntimeError("expected one matching " + ("gripper" if jaw else "FTDI") +
                           " adapter; verify adapter and select its port")
    return found[0]


@contextmanager
def exclusive(port=None, *, jaw=False):
    if os.name != "nt":
        raise RuntimeError("Windows transport required")
    name = discover(port, jaw=jaw)
    # Windows CreateFile uses share mode 0. No reset pulse requested.
    with serial.Serial(port=None, baudrate=115200, bytesize=8, parity="N", stopbits=1,
                       timeout=.08, write_timeout=.04, exclusive=True) as device:
        device.dtr = device.rts = False
        device.port = name
        if not device.is_open:
            device.open()
        yield device


def query(dev, frame, count):
    if (frame, count) not in ((REQUEST, 29), (STATE_QUERY, 13)):
        raise ValueError("not a read-only request")
    if dev.in_waiting or dev.write(frame) != len(frame):
        raise OSError("unexpected serial input or short write")
    data = dev.read(count)
    if len(data) != count or dev.in_waiting:
        raise OSError("short or extra serial response")
    return data


def decode(frame):
    w = baseline.decode(frame)
    if np.any(abs(w) >= FS):
        raise ValueError("full scale")
    return w


def read(dev):
    return decode(query(dev, REQUEST, 29))


def stream(dev, seconds, monitor=None):
    if not np.isfinite(seconds) or seconds <= 0:
        raise ValueError("duration")
    start = last = time.perf_counter()
    rows = []
    while True:
        w = read(dev)
        now = time.perf_counter()
        dt = now-last
        if not 0 < dt <= .25:
            raise OSError(f"sample gap: dt={dt:.9f}s")
        last = now
        rows.append((now-start, *w, *(monitor(w) if monitor else ())))
        if now-start >= seconds:
            return np.asarray(rows)
        time.sleep(.002)


def validate_limits(speed, power):
    if not (type(speed) is int and type(power) is int and 1 <= speed <= 1000 and 50 <= power <= 1000):
        raise ValueError("gripper speed/power")


def gripper_status(dev):
    data = query(dev, STATE_QUERY, 13)
    if data[:5] != bytes.fromhex("ee 16 01 08 41") or sum(data[2:-1]) % 256 != data[-1]:
        raise ValueError("invalid gripper reply")
    return dict(state=data[5], fault=data[6], temperature_C=data[7],
                opening_raw=int.from_bytes(data[8:10], "little"),
                current_raw=int.from_bytes(data[10:12], "little"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port")
    parser.add_argument("--gripper", action="store_true")
    args = parser.parse_args()
    with exclusive(args.port, jaw=args.gripper) as fd:
        print(gripper_status(fd) if args.gripper else stats(stream(fd, 10.)))
