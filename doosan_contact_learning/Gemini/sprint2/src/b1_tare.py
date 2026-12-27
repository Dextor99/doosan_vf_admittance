"""Stationary R106/D80 session at J6=-130 deg. No motion or enable command."""
import argparse
import ctypes
import os
from pathlib import Path
import select
import sys
import termios
import time

import numpy as np

from b1_xjc import LOCAL, FS, crc, exclusive, read

# Fixed payloads from the site's R106/D80 transaction capture. No generic writes.
ID = ("010350010002", "01030440400000")
UNLOCK = ("01100002000204448ae000", "011000020002")
CLEAR = ("0110460400020443610000", "011046040002")
# Match this session's independent ten-second preflight, not an arbitrary load.
BEFORE = np.array([3.359, 34.491, -167.503, -.863, -.165, .294])
DELTA = np.array([.3]*3 + [.03]*3)


def packet(hexstr):
    payload = bytes.fromhex(hexstr)
    return payload + crc(payload)


def exchange(fd, pair):
    tx, expected = map(packet, pair)
    termios.tcflush(fd, termios.TCIFLUSH)
    if os.write(fd, tx) != len(tx):
        raise IOError("incomplete transaction, do not retry")
    end = time.monotonic()+.25
    buf = b""
    while len(buf) < len(expected):
        remaining = end-time.monotonic()
        if remaining <= 0 or not select.select([fd], [], [], remaining)[0]:
            raise TimeoutError("no acknowledgement, do not retry")
        data = os.read(fd, len(expected)-len(buf))
        if not data:
            raise IOError("disconnected, do not retry")
        buf += data
    if buf != expected:
        raise IOError("unexpected station, payload or CRC, do not retry")


def sample(fd, observe, count):
    rows = []
    seq = observe()[-1]
    for _ in range(count):
        start = time.monotonic()
        w = read(fd)
        p = observe()
        if np.any(abs(w) >= FS):
            raise RuntimeError("full scale reached")
        rows.append([time.time(), *p[6:10], *w])
        time.sleep(max(0., .1-(time.monotonic()-start)))
    if observe()[-1] <= seq+1:
        raise RuntimeError("insufficient pose updates")
    return np.array(rows)


def check(rows, before):
    w = rows[:, 5:]
    if (not np.isfinite(rows).all() or np.any(abs(w) >= FS)
            or np.any(w.std(0, ddof=1) > np.array([.5]*3+[.05]*3))):
        raise RuntimeError("unstable reference")
    if before and np.any(abs(w-BEFORE) > DELTA):
        raise RuntimeError("preflight changed, no write allowed")
    if not before and np.any(abs(w) > [5]*3+[.25]*3):
        raise RuntimeError("post-tare out of bounds")


def transaction(fd, observe, token, journal):
    if token != "ZERO":
        raise RuntimeError("cancelled")
    exchange(fd, ID)
    check(sample(fd, observe, 7), True)
    for name, pair in (("unlock", UNLOCK), ("tare", CLEAR)):
        journal(name+"_requested")
        observe()
        exchange(fd, pair)
        journal(name+"_acknowledged")
        observe()


def session(fd, observe, folder, allow):
    exchange(fd, ID)
    before = sample(fd, observe, 30)
    print("ID 3.0, SAFE_OFF/MANUAL, joints and q_BS", observe()[:10])
    print("Raw mean", before[:, 5:].mean(0), flush=True)
    if not allow:
        if (folder/"verify.npy").exists():
            check(before, False)
            with (folder/f"repeat_{time.time_ns()}.npy").open("xb") as f:
                np.save(f, before)
        return
    check(before, True)
    if not sys.stdin.isatty():
        raise RuntimeError("interactive terminal required")
    folder.mkdir(exist_ok=False)
    np.save(folder/"before.npy", before)
    started = time.monotonic()
    token = input("Confirm unloaded and stationary R106/D80, current non-Home reference, "
                  "old zero will change. Type ZERO to tare once: ")
    if time.monotonic()-started > 90:
        raise TimeoutError("confirmation expired")
    with (folder/"transaction.log").open("x") as f:
        def journal(event):
            print(time.time(), event, file=f, flush=True)
            os.fsync(f.fileno())
            print(event, flush=True)

        # Never let the old software tare serve as the baseline of a new load test.
        previous = LOCAL/"empty.npy"
        if token == "ZERO" and previous.exists():
            previous.rename(folder/"pre_tare_empty.npy")
        transaction(fd, observe, token, journal)
    time.sleep(.5)
    for name, n in (("reference", 30), ("verify", 100)):
        rows = sample(fd, observe, n)
        np.save(folder/(name+".npy"), rows)
        print(name, rows[:, 5:].mean(0), rows[:, 5:].std(0, ddof=1), flush=True)
        check(rows, False)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--allow-current-tare", action="store_true")
    args = parser.parse_args()
    device = Path(os.environ["XJC_BY_ID"])
    if list(Path("/dev/serial/by-id").glob("usb-FTDI*")) != [device]:
        raise RuntimeError("FTDI device mismatch")
    lib = ctypes.CDLL(str(LOCAL/"b1_stationary.so"))
    def observe():
        p = (ctypes.c_double*11)()
        rc = lib.observe(p)
        if rc or not np.isfinite(p).all():
            raise RuntimeError(f"stationary guard failed ({rc})")
        return np.array(p)
    try:
        if lib.start_observer(os.environ["ROBOT_HOST"].encode("ascii")):
            raise RuntimeError("observer failed")
        observe()
        with exclusive() as fd:
            if not os.path.samestat(os.fstat(fd), device.stat()):
                raise RuntimeError("serial device changed")
            session(fd, observe, LOCAL/"stationary_r106", args.allow_current_tare)
    finally:
        if lib.stop_observer():
            raise RuntimeError("observer close failed")


if __name__ == "__main__":
    main()
