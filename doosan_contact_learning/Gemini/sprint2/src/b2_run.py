"""S2-B2. Default is offline preview. One explicit stage per process."""
import argparse
import ctypes as ct
import ipaddress
import json
import os
import secrets
import signal
import sys
import time
from time import perf_counter as clock

import numpy as np
from scipy.spatial.transform import Rotation
from b1_xjc_win import LOCAL, OUT, exclusive, read
from b1_analysis import design, PARAMS, rotation
from b2_control import (Touch, Trip, air, check_frame, interval, lift, limits,
                        require, smooth, tare)
import b2_analysis as metrics

ROOT = LOCAL.parent/"B2"
PTR = ct.POINTER(ct.c_double)


class Arm:
    def __init__(self, motion):
        name = "b2_motion_win.dll" if motion else "b2_servol_win.dll"
        with os.add_dll_directory(str(ROOT)):
            self.dll = ct.CDLL(str(ROOT/name))
        self.dll.feedback.argtypes = [PTR]
        self.dll.open_connection.argtypes = [ct.c_char_p]
        if motion:
            self.dll.begin_path.argtypes = [ct.c_int, ct.c_double]
            self.dll.path_origin.argtypes = [PTR]
            self.dll.force_pulse.argtypes = [ct.c_double, ct.c_double]
            self.dll.send_xyz.argtypes = [PTR]
            self.dll.stop_safe.argtypes = [ct.c_int]

    def call(self, op, *args):
        rc = getattr(self.dll, op)(*args)
        if op == "stop_safe" and args == (1,) and rc == 2:
            return  # already inactive, keep original Trip and any native fault latch
        require(rc == 0, f"{op} rc={rc}")

    def packets(self, after):
        buf = np.empty((2048, 3))
        count = ct.c_int()
        self.call("packet_log", int(after), buf.ctypes.data_as(PTR), ct.byref(count))
        return buf[:count.value].copy()

    def frame(self):
        data = np.zeros(28)
        self.call("feedback", data.ctypes.data_as(PTR))
        return data

    def path_origin(self):
        data = np.zeros(6)
        self.call("path_origin", data.ctypes.data_as(PTR))
        return data


def confirm(label):
    require(sys.stdin.isatty() and sys.stdout.isatty(), "live console required")
    print("核实本周期 XJC 清零及持续供电、无报警或保护停机、示教器和底层保护、"
          "人员和路径净空、相机线缆、夹爪空闲、急停在手。异常由现场接管。")
    if label.startswith("AIR"):
        print("确认后程序将自动接管控制权、按需自动上伺服并进入空场 50 Hz 运动（急停/保护停机绝不自动复位）。")
    answer = input(f"{label}  输入 y 并回车开始，q 或其他输入取消：")
    require(answer.strip().lower() == "y", "cancelled")


def packet_stats(data):
    seq, host, sync = data.T
    require(len(host) >= 3 and np.isfinite(data).all() and np.all(np.diff(seq) == 1),
            "missing callbacks")
    span = host[-1]-host[0]
    return dict(packets=len(seq), span_s=span, dt_ms=metrics.timing(host),
                hz=(len(host)-1)/span, sync_strict=bool(np.all(np.diff(sync) > 0)))


def feedback_budget(stats):
    require(stats["sync_strict"] and stats["span_s"] >= 5, "feedback order or duration")
    limit = .150 if 9 <= stats["hz"] <= 11 else .040
    require(stats["dt_ms"]["max"] <= limit*1000, "feedback too slow")
    return limit


def probe(arm):
    first = arm.frame()
    time.sleep(8)
    packets = arm.packets(first[20])
    f = arm.frame()
    folder = ROOT/secrets.token_hex(8)
    folder.mkdir()
    np.save(folder/"packets.npy", packets)
    stats = packet_stats(packets)
    stats.update(mode=arm.dll.current_mode(), state=int(f[23]), safety=int(f[24]), grant=int(f[25]), fault=int(f[26]))
    (folder/"probe.json").write_text(json.dumps(stats, allow_nan=False), encoding="utf8")
    print("TCP, joints", f[:6], f[12:18], "DRFL", stats)
    require(stats["sync_strict"] and stats["span_s"] >= 5, "feedback order or duration")
    return f, stats, int(first[20])


def stationary(f, park, *, air_off=False, check_joints=True):
    require(f[23] == (3 if air_off else 1) and f[21] <= .5 and f[22] <= .1 and
            np.linalg.norm(f[:3]-park[:3]) <= .3 and
            (not check_joints or np.max(abs(f[12:18]-park[12:18])) <= .2), "park drift")


class Sensor:
    def __init__(self, dev, sign):
        self.dev, self.sign = dev, sign
        model = json.loads((OUT/"b1_gravity_model.json").read_bytes())
        self.theta = np.array([model["parameters"][k] for k in PARAMS])
        self.mount = model["q_flange_sensor"]

    def sample(self, arm):
        raw = read(self.dev)
        stamp = clock()
        f = arm.frame()
        r = Rotation.from_euler("ZYZ", f[9:12], degrees=True)
        expected = design(r.as_quat()[None], self.mount)[0] @ self.theta
        w = (r*rotation(self.mount)).apply((raw-expected).reshape(2, 3))
        return stamp, f, raw, self.sign*w.flatten()


def baseline(arm, sensor, park, controlled=True, *, air_off=False):
    rows = []
    start = clock()
    while True:
        t, f, raw, w = sensor.sample(arm)
        interval(t-(rows[-1][0] if rows else start))
        check_frame(f, park, controlled, getattr(arm, "feedback_limit", .040), air_off=air_off)
        stationary(f, park, air_off=air_off)
        force = limits(w, 0, False)[0]
        if force >= 1:
            print(f"空载力 {force:.3f} N，要求 < 1 N")
            raise Trip("unloaded check")
        rows.append((t, *w))
        if t-rows[0][0] >= .5:
            return tare(rows), rows


def verify_park(arm, park, *, check_joints=True):
    start = clock()
    while clock()-start < 2:
        f = arm.frame()
        check_frame(f, park, feedback_limit=getattr(arm, "feedback_limit", .040))
        if f[23] == 1 and f[21] <= .5 and f[22] <= .1:
            stationary(f, park, check_joints=check_joints)
            return
        time.sleep(.005)
    raise Trip("not stationary")


def check_tracking(actual, previous, kind):
    require(np.linalg.norm(actual-previous) < (6 if kind == 1 else 3), "tracking")


def drive(arm, sensor, park, bias, kind, depth, log, goal=None):
    """Kinds 1 air, 2 touch, 3 upward only, 4 return along the approved corridor."""
    touch = Touch(depth-2) if kind == 2 else None
    prev = park[:3].copy()
    force_rows, air_rows = [], []
    hold_start = hold_end = None
    t0, f, raw, w = sensor.sample(arm)
    check_frame(f, park, feedback_limit=getattr(arm, "feedback_limit", .040))
    stationary(f, park)
    if kind == 3:
        require(np.linalg.norm(f[:3]-park[:3]) <= .03, "recovery drift")
    if kind == 4:
        require(np.linalg.norm(goal[:3]-park[:3]) <= 20.00001, "return length")
    if kind != 3:
        require(limits(w, bias, False)[0] < 1, "not unloaded")
    arm.call("force_pulse", *limits(w, bias, False))
    start = last = clock()
    try:
        arm.call("begin_path", kind, depth)
        origin = arm.path_origin()[:3] if kind in (3, 4) and hasattr(arm, "path_origin") else park[:3].copy()
        prev = origin.copy()
        while True:
            ts, f, raw, w = sensor.sample(arm)
            log.append((ts, *raw, *w, *f))
            interval(ts-t0)
            t0 = ts
            check_frame(f, park, feedback_limit=getattr(arm, "feedback_limit", .040))
            check_tracking(f[:3], prev, kind)
            arm.call("force_pulse", *limits(w, bias, kind in (2, 3)))
            local = w-bias
            # Short QPC spin avoids a coarse Windows sleep. Never catch up by bursting.
            while clock() < last+.020:
                pass
            tick = clock()
            dt, t = tick-last, tick-start
            interval(dt)
            target = origin.copy()
            if kind == 1:
                target += air(min(t, 30))
                done = t >= 30
            elif kind == 2:
                target[2] += touch.step(t, dt, local[2])
                if touch.phase == "hold" and hold_start is None:
                    hold_start = ts
                if touch.phase == "lift" and hold_end is None:
                    hold_end = ts
                force_rows.append((ts, *local))
                done = touch.phase == "done"
            elif kind == 3:
                target[2] += lift(t)
                done = t >= 6
            else:
                target += (goal[:3]-target)*smooth(t/10)
                done = t >= 10
            stamp = clock()
            interval(stamp-last)
            arm.call("send_xyz", target.ctypes.data_as(PTR))
            last, prev = stamp, target
            air_rows.append((stamp, *target, f[18], *f[:3]))
            if done:
                break
        arm.call("stop_safe", 0)
    except BaseException:
        arm.call("stop_safe", 1)
        raise
    finally:
        # The caller retains complete timing even for a partial trial.
        if isinstance(log, Record):
            log.commands = air_rows
    final = park.copy()
    final[:3] = target
    verify_park(arm, final if kind <= 3 else goal, check_joints=(kind != 3))
    if touch:
        return force_rows, hold_start, hold_end
    return air_rows


class Record(list):
    commands = ()


def recover(arm, sensor, park, bias, contact, logs):
    # No blind motion. A failed stop, stale sample or controller fault vetoes recovery.
    deadline = clock()+2
    while True:
        f = arm.frame()
        check_frame(f, park, feedback_limit=getattr(arm, "feedback_limit", .040))
        if f[23] == 1 and f[21] <= .5 and f[22] <= .1:
            break
        require(clock() < deadline, "stop not confirmed")
        time.sleep(.005)
    delta = park[:3]-f[:3]
    require(abs(delta[1]) <= (1.0 if contact else .05), "off corridor")
    if contact:
        require(abs(delta[0]) <= 1.0 and 0 <= delta[2] <= 32, "off vertical")
    else:
        require(np.linalg.norm(delta) <= 10, "off air path")
    if np.linalg.norm(delta) <= .1:
        return
    print("Stopped TCP/joints", f[:6], f[12:18], "return TCP", park[:6])
    if contact:
        print("Vertical +20 mm to", f[2]+20, "then park")
    confirm("RECOVER")
    if contact:
        f = arm.frame()
        check_frame(f, park, feedback_limit=getattr(arm, "feedback_limit", .040))
        up = f.copy()
        up[2] += 20
        logs.append(Record())
        drive(arm, sensor, f, bias, 3, 20, logs[-1], up)
        f = arm.frame()
    logs.append(Record())
    require(np.linalg.norm(f[:3]-park[:3]) <= 20.00001, "return bounds")
    drive(arm, sensor, f, bias, 4, 20, logs[-1], park)
    verify_park(arm, park)


def acquire(arm, sensor, park, contact):
    print("正在自动接管控制权并准备伺服...", flush=True)
    if park[23] == 3:
        check_frame(park, park, False, arm.feedback_limit, air_off=True)
        rc = arm.dll.request_air_off()
    else:
        rc = arm.dll.request_control()
    if rc == 7:
        print("已获控制权（SAFE_OFF），复查静止与空载后自动上伺服一次。", flush=True)
        f = arm.frame()
        require(f[23] in (1, 3) and f[24] in (2, 4) and f[25] == 1 and f[26] == 0
                and 0 <= f[27] <= arm.feedback_limit, "handover veto")
        require(np.isfinite(f).all() and f[21] <= .5 and f[22] <= .1 and
                np.linalg.norm(f[:3]-park[:3]) <= .3 and
                np.max(abs(f[12:18]-park[12:18])) <= .2, "handover drift")
        _, _, _, w = sensor.sample(arm)
        require(limits(w, 0, False)[0] < 1, "handover load")
        arm.call("enable_after_grant")
        print("伺服已就绪（STANDBY）。", flush=True)
    else:
        require(rc == 0, f"request_control rc={rc}")
    baseline(arm, sensor, park, False)
    arm.call("enter_autonomous")


def _failure_label(exc):
    import re
    label = type(exc).__name__
    if isinstance(exc, Trip):
        reason = str(exc)
        if reason in {"cancelled", "live console required", "cycle gap", "feedback",
                      "park drift", "unloaded check", "load limit", "tilt",
                      "tare duration", "tare samples", "not unloaded", "control lost",
                      "handover veto", "handover drift", "handover load", "tracking",
                      "contact range", "unexpected contact height", "missing surface",
                      "bounce or load timeout", "penetration", "review touch",
                      "recovery drift", "stop not confirmed", "off corridor",
                      "off vertical", "off air path", "return bounds", "return length"}:
            label = reason
        elif re.fullmatch(r"[a-z_]+ rc=[0-9]+", reason):
            label = reason
    return label


def record_failure(folder, phase, exc, *, initial=None):
    # Only static labels and validated SDK codes. Never persist console input,
    # device paths or raw exception text from the OS or serial driver.
    label = _failure_label(exc)
    stages = {"serial_open":"串口独占打开", "sensor_model":"重力模型加载",
              "operator_confirmation":"现场确认", "pre_grant_baseline":"授权前空载检查",
              "handover":"控制权、使能与自主模式交接", "post_grant_baseline":"使能后空载检查",
              "drive":"轨迹执行及回停检查", "recover":"异常回提与归位", "analysis":"离线统计"}
    reasons = {"cancelled":"操作员取消或未输入 y", "cycle gap":"采样或发令间隔非正或超过 40 ms",
               "feedback":"反馈超时、故障锁存或机器人状态不符", "park drift":"未静止或偏离停放位",
               "unloaded check":"空载力达到 1 N，请核实接触情况和 XJC 供电清零记录",
               "load limit":"力或力矩达到保护阈值", "tilt":"姿态偏差超过 2 度",
               "control lost":"未持权或安全模式未就绪", "handover veto":"交接状态或反馈不合格",
               "handover load":"上电前空载力达到 1 N", "handover drift":"交接时姿态漂移",
               "contact range":"接触力超出 [-1, 10) N 允许区间（请核实 --fz-sign 方向）",
               "unexpected contact height":"接触高度超出设定间隙 ±4 mm",
               "missing surface":"下探到底仍未检测到接触面",
               "bounce or load timeout":"接触跳动或加载超时",
               "penetration":"下探压入量超出保护上限",
               "request_control rc=3":"未获授权或交接后状态不稳定",
               "send_xyz rc=6":"Z 轴行程或单调回提边界触发",
               "send_xyz rc=7":"单步发令速度超过硬限（空场 15 mm/s、接触 8 mm/s）",
               "send_xyz rc=8":"servol 返回失败，须核查控制器记录",
               "send_xyz rc=11":"servol 调用耗时超过 40 ms",
               "KeyboardInterrupt":"现场中断", "EOFError":"控制台输入已关闭"}
    detail = reasons.get(label, label)
    if phase == "serial_open":
        detail = ("FTDI 适配器缺失或匹配不唯一" if isinstance(exc, RuntimeError)
                  else "串口打开失败，检查占用、驱动和权限")
    elif isinstance(exc, OSError):
        detail = "读取失败，检查 XJC 供电及串口响应"
    record = dict(phase=phase, error=label)
    if initial is not None:
        init_phase, init_exc = initial
        record["initial_phase"] = init_phase
        record["initial_error"] = _failure_label(init_exc)
        print("B2 首次停止原因", stages.get(init_phase, init_phase),
              reasons.get(record["initial_error"], record["initial_error"]),
              record["initial_error"], flush=True)
    print("B2 中止", stages.get(phase, phase), detail, label, flush=True)
    try:
        (folder/"failure.json").write_text(
            json.dumps(record), encoding="utf8")
    except OSError:
        print("Could not save failure record")


def run_stage(args, arm, sensor, park, folder, progress):
    contact = args.stage == "touch"
    trials = []
    logs = []
    try:
        for i in range(3 if contact else 1):
            depth = args.gap_mm+2 if contact else 10.
            print("park TCP/joints", park[:6], park[12:18])
            print("XYZ bounds mm", park[:3]-([0, 0, depth] if contact else np.array([8, 0, 8])),
                  park[:3]+([0, 0, 20] if contact else np.array([8, 0, 8])))
            print("50 Hz, tilt <=2 deg, 0.5 Nm",
                  "B2.1 accepted, contact 6 mm/s, 10 N, +20 mm" if contact else "30 s, 10 mm/s, 5 N")
            if park[23] == 3:
                print("启动时伺服关闭。须核实为正常关闭，确认后将申请授权并尝试上电。")
            print("发令硬限", 8 if contact else 15, "mm/s，空载力须低于 1 N，"
                  "力矩保护 0.5 N·m，发令及力心跳上限 40 ms。")
            progress[0] = "operator_confirmation"
            confirm(args.stage.upper()+" "+str(i+1))
            if i == 0:
                progress[0] = "pre_grant_baseline"
                baseline(arm, sensor, park, False, air_off=park[23] == 3)
                try:
                    progress[0] = "handover"
                    acquire(arm, sensor, park, contact)
                except Trip as exc:
                    status = dict(error=str(exc), mode=arm.dll.current_mode())
                    buf = (ct.c_double*28)()
                    if arm.dll.feedback(buf) == 0:
                        status.update(state=buf[23], safety=buf[24], grant=buf[25], fault=buf[26])
                    print(status)
                    (folder/"refused.json").write_text(json.dumps(status), encoding="utf8")
                    raise
            progress[0] = "post_grant_baseline"
            bias, samples = baseline(arm, sensor, park)
            # Persist after the active loop so local tare directly precedes descent.
            logs.append(Record())
            try:
                progress[0] = "drive"
                rows = drive(arm, sensor, park, bias if contact else np.zeros(6),
                             2 if contact else 1, depth, logs[-1])
            except (Trip, KeyboardInterrupt) as exc:
                if isinstance(exc, Trip) and str(exc) not in {
                        "load limit", "contact range", "unexpected contact height",
                        "missing surface", "bounce or load timeout", "penetration"}:
                    raise
                print("触发停止原因：", _failure_label(exc), flush=True)
                try:
                    (folder/"stop_reason.json").write_text(
                        json.dumps(dict(phase="drive", error=_failure_label(exc))), encoding="utf8")
                except OSError:
                    pass
                progress[0] = "recover"
                try:
                    recover(arm, sensor, park, bias if contact else np.zeros(6), contact, logs)
                except BaseException as rec_exc:
                    rec_exc._b2_initial = ("drive", exc)
                    raise
                progress[0] = "drive"
                raise
            finally:
                np.save(folder/f"baseline{i}.npy", samples)
            if contact:
                m = metrics.touch(*rows)
                print(m)
                trials.append(rows)
                require(not m["bounce"] and not m["oscillation"] and m["peak_N"] < 7
                        and abs(m["steady_mean_N"]-3.5) <= .35, "review touch")
        progress[0] = "analysis"
        if contact:
            metrics.export(folder/"metrics.json", trials=trials)
        else:
            metrics.export(folder/"metrics.json", air_rows=rows, base_wrench=np.asarray(logs[0])[:, 7:13])
    finally:
        for j, log in enumerate(logs):
            np.save(folder/f"raw{j}.npy", list(log))
            np.save(folder/f"cmd{j}.npy", log.commands)


def main(argv=None):
    p = argparse.ArgumentParser(allow_abbrev=False)
    flags = p.add_mutually_exclusive_group()
    flags.add_argument("--allow-motion", action="store_true")
    flags.add_argument("--read-only", action="store_true")
    p.add_argument("--stage", choices=("air", "touch"))
    p.add_argument("--gap-mm", type=float)
    p.add_argument("--fz-sign", type=int, choices=(-1, 1))
    p.add_argument("--air-reviewed", action="store_true")
    p.add_argument("--port")
    args = p.parse_args(argv)
    if not args.allow_motion and not args.read_only:
        print("Offline only. X/Z ±8 mm, 30 s. Separate touch x3, 3.5 N, 1 s.")
        return
    if args.allow_motion:
        require(args.stage and sys.stdin.isatty(), "select stage on console")
        if args.stage == "touch":
            require(args.air_reviewed and args.fz_sign and args.gap_mm is not None,
                    "review air, gap and force direction")
            Touch(args.gap_mm)
    host = str(ipaddress.IPv4Address(os.environ["ROBOT_HOST"])).encode()
    arm = Arm(args.allow_motion)
    try:
        print("正在连接并核查 8 秒连续反馈。", flush=True)
        arm.call("open_connection", host)
        park, stats, after = probe(arm)
        if args.read_only:
            return
        arm.feedback_limit = feedback_budget(stats)
        air_off = park[23] == 3
        if park[24] == 3:
            raise Trip("预检安全状态 VD_SOS，禁止接管或使能")
        require(park[26] == 0, "预检发现故障锁存，请检查示教器报警和保护停机")
        check_frame(park, park, False, arm.feedback_limit, air_off=air_off)
        require(park[24] in (2, 4, 11, 12, 13, 14), "预检安全状态不支持自动启动")
        arm.call("configure_feedback", after, stats["packets"], round(arm.feedback_limit*1000))
        stationary(park, park, air_off=air_off)
        folder = ROOT/secrets.token_hex(8)
        folder.mkdir()
        progress = ["serial_open"]
        try:
            with exclusive(args.port) as dev:
                progress[0] = "sensor_model"
                sensor = Sensor(dev, args.fz_sign or 1)
                run_stage(args, arm, sensor, park, folder, progress)
        except BaseException as exc:
            record_failure(folder, progress[0], exc, initial=getattr(exc, "_b2_initial", None))
            raise
    finally:
        arm.call("close_connection")


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        main()
    except BaseException as e:
        print("B2 已停止，现场接管。", str(e) if isinstance(e, Trip) else type(e).__name__)
        raise SystemExit(1)
