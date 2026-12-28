"""One attended Windows Home/tare/calibrate/hover cycle. Default is offline."""
import argparse
from contextlib import contextmanager
import ctypes
import os
import signal
import sys
import time

import numpy as np
import b12_win_cdrflex as arm
from b1_xjc_win import exclusive, import_posix_baseline, read, stats, FS
from b12_run import Hazard, fk, prepare

# Only reuse constants and packet encoding. No POSIX I/O on Windows.
fixed = import_posix_baseline("b1_tare")
HOME = np.array([90.,0.,90.,0.,90.,90.])
LIMIT = np.array([.5]*3+[.05]*3)


def journal(folder,event):
    with (folder/"cycle.log").open("a",encoding="ascii") as f:
        f.write(f"{time.time_ns()} {event}\n")
        f.flush()
        os.fsync(f.fileno())
    print(event,flush=True)


def home_path(start,radius,tcp_offset):
    start = arm.six(start)
    delta = HOME-start
    print("A  current deg",start,"target",HOME,"J1..J6 delta",delta,flush=True)
    if np.max(abs(delta))>25.:
        raise Hazard("Home delta exceeds 25 degrees")
    if not np.isfinite([radius,tcp_offset]).all() or not 0<=tcp_offset<=radius or radius<170:
        raise Hazard("unverified tool envelope")
    # Conservative arc-length bound from joint to flange for each M0609 link.
    # Estimate for synchronized interpolation, not a measured speed or collision test.
    radii = np.array([907.,900.,489.,121.,121.,0.])
    angles = np.deg2rad(abs(delta))
    sweep = (radii+radius) @ angles
    speed = (radii+tcp_offset) @ angles * arm.MOVE_VEL/max(.1,max(abs(delta)))
    print("Home sweep bound mm",round(sweep,3),"nominal unscaled TCP mm/s",
          round(speed,3),"movej 4 deg/s, 6 deg/s^2, override 50%",flush=True)
    if max(abs(delta))>.1 and speed>25.:
        raise Hazard("Home path TCP speed estimate exceeds 25 mm/s")


def move_home(job,radius):
    origin = job.park.copy()
    np.save(job.folder/"start_joints.npy",origin)
    np.save(job.folder/"start_tcp.npy",job.tcp)
    offset = np.linalg.norm(job.tcp[:3]-fk(origin)[0])
    home_path(origin,radius,offset)
    print("核实 Home 全程净空、线缆、限位、50% 倍率和示教器安全保护。"
          "清零前原始大偏置不能用作接触保护。确认本次供电尚未清零。",flush=True)
    arm.confirm("HOME")
    current = job.joint(origin,.05)
    home_path(current,radius,offset)
    if max(abs(current-HOME))>.1:
        journal(job.folder,"home_requested")
        result = job.cd.movej(HOME.tolist(),arm.MOVE_VEL,arm.MOVE_ACC)
        if result is not None and result is not True:
            raise Hazard("Home command rejected")
    stationary = []
    for _ in range(11):
        stationary.append(job.joint(HOME))
        time.sleep(.05)
    if np.max(np.ptp(stationary,axis=0))>.05:
        raise Hazard("Home is not stationary")
    job.park = stationary[-1]
    job.tcp = arm.six(job.cd.get_current_posx())
    np.save(job.folder/"park.npy",job.park)
    np.save(job.folder/"tcp.npy",job.tcp)
    print("Measured Home park deg",job.park,"TCP mm/deg",job.tcp,flush=True)
    journal(job.folder,"home_verified")


class Stationary:
    def __init__(self,job):
        self.job = job
        self.low = self.high = job.park.copy()
        self.rotation = fk(job.park)[1]

    def __call__(self):
        q = self.job.joint(HOME)
        self.low = np.minimum(self.low,q)
        self.high = np.maximum(self.high,q)
        if (np.max(self.high-self.low)>.05 or
                np.rad2deg((self.rotation.inv()*fk(q)[1]).magnitude())>.05):
            raise Hazard("Home changed; no further transactions")
        return q


def _exchange(port,pair):
    if pair not in (fixed.ID,fixed.UNLOCK,fixed.CLEAR):
        raise Hazard("not a fixed R106 transaction")
    request,expected = map(fixed.packet,pair)
    if port.in_waiting or port.write(request)!=len(request):
        raise Hazard("unexpected pending bytes or short write; do not retry")
    reply = port.read(len(expected))
    if reply!=expected or port.in_waiting:
        raise Hazard(f"invalid R106 acknowledgement ({len(reply)}/{len(expected)} bytes); do not retry")


def before_block(port,guard,n):
    rows = []
    start = time.perf_counter()
    for _ in range(n):
        now = time.perf_counter()
        w = read(port)
        rows.append((time.perf_counter()-start,*guard(),*w))
        time.sleep(max(0.,.1-(time.perf_counter()-now)))
    data = np.asarray(rows)
    x = data[:,7:]
    if (not np.isfinite(data).all() or np.any(abs(x)>=FS) or np.any(x.std(0,ddof=1)>LIMIT)
            or np.any(np.diff(data[:,0])>.25)):
        raise Hazard("unstable pre-tare reference")
    return data


def operator_word(word,guard,seconds):
    """Fresh local input only. Ignore keystrokes queued before the prompt."""
    import msvcrt
    if not sys.stdin.isatty() or not ctypes.windll.kernel32.FlushConsoleInputBuffer(
            ctypes.c_void_p(msvcrt.get_osfhandle(sys.stdin.fileno()))):
        raise Hazard("local Windows console required")
    print("现场确认悬空无接触、装配未变、保持静止和供电。输入",word,"并回车，其他输入取消。",flush=True)
    deadline = time.perf_counter()+seconds
    text = ""
    while time.perf_counter()<deadline:
        guard()
        while msvcrt.kbhit():
            key = msvcrt.getwch()
            if key=="\r":
                print(flush=True)
                if text==word and time.perf_counter()<deadline:
                    guard()
                    return
                raise Hazard("tare cancelled")
            if key=="\b" and text:
                text = text[:-1]
                print("\b \b",end="",flush=True)
            elif key.isascii() and key.isalpha() and len(text)<len(word):
                text+=key
                print(key,end="",flush=True)
            else:
                raise Hazard("tare cancelled")
        time.sleep(.08)
    raise Hazard("tare confirmation expired")


def program_once(port,guard,folder):
    # Exclusive attempt marker, including cancellation or ambiguous acknowledgement.
    (folder/"program_attempt").touch(exist_ok=False)
    guard()
    _exchange(port,fixed.ID)
    journal(folder,"protocol_id_3_verified")
    before = before_block(port,guard,30)
    np.save(folder/"before.npy",before)
    w = before[:,7:]
    print("B  protocol ID 3.0. Before N/Nm mean",w.mean(0),"sd",w.std(0,ddof=1),flush=True)
    if np.all(abs(w)<=LIMIT):
        raise Hazard("already near zero; check power cycle, do not repeat tare")
    print("核实实物为 XJC-R106/D80，协议值不代替型号确认。仅解锁一次并清零全部六通道一次。",flush=True)
    operator_word("ZERO",guard,90.)
    _exchange(port,fixed.ID)
    recent = before_block(port,guard,7)
    np.save(folder/"prewrite.npy",recent)
    if np.any(abs(recent[:,7:]-w.mean(0))>fixed.DELTA):
        raise Hazard("load changed since this session's baseline")
    for event,pair in (("unlock",fixed.UNLOCK),("tare",fixed.CLEAR)):
        guard()
        journal(folder,event+"_requested")
        guard()
        _exchange(port,pair)
        journal(folder,event+"_acknowledged")
        guard()
    time.sleep(.5)
    guard()


@contextmanager
def tare_port(job,method,port):
    guard = Stationary(job)
    if method=="manual":
        guard()
        print("B  本程序尚未占用串口。请核对本次上电未清零，使用官方 XJC.InstrumentSet"
              " 在 Home 悬空状态清零全部六通道一次，关闭软件释放串口后确认。",flush=True)
        operator_word("TARED",guard,300.)
        journal(job.folder,"manual_tare_attested")
    elif method!="program":
        raise Hazard("select one tare method")
    with exclusive(port) as dev:
        job.fd = dev
        if method=="program":
            program_once(dev,guard,job.folder)
        guard()
        yield guard


def verify_home(job,guard):
    """Ten seconds of absolute post-tare checks; never subtract a prior bias."""
    rows = []
    start = time.perf_counter()
    last = -float("inf")
    quat = None

    def observe(w):
        nonlocal last,quat
        if np.any(abs(w)>LIMIT) or not np.isfinite(w).all():
            print("Rejected post-tare N/Nm",w,flush=True)
            raise Hazard("post-tare limit; do not tare again")
        if time.perf_counter()-last>=.1:
            q = guard()
            last = time.perf_counter()
            rows.append((last-start,*q))
            quat = fk(q)[1].as_quat()
        return quat

    try:
        data = arm.acquire(job.folder,"static",job.fd,10.,observe)
        rows.append((time.perf_counter()-start,*guard()))
    finally:
        np.save(job.folder/"static_joints.npy",np.asarray(rows).reshape(-1,7))
    prepare(data,10.)
    x = stats(data)
    print("Post-tare static 10 s",x,"peak abs",abs(data[:,1:7]).max(0),flush=True)
    if (np.any(abs(data[:,1:7])>LIMIT) or np.any(x["sd"]>LIMIT)
            or len(rows)<2 or np.max(np.diff(np.asarray(rows)[:,0]))>.5):
        raise Hazard("invalid or unstable new Home reference")
    journal(job.folder,"home_static_verified")
    (job.folder/"health_complete").touch(exist_ok=False)


def work_height(args):
    if getattr(args,"ask_height",False):
        print("D  若装配高度已核实，请输入实测基坐标系 TCP Z (mm)。未核实则直接回车，"
              "保存 A–C 的数据并退出，不执行 D。",flush=True)
        value = input().strip()
        if not value:
            return None
        height = float(value)
        if not np.isfinite(height):
            raise Hazard("invalid work height")
        return height
    return args.height_mm


def prior_tare(path):
    d = arm.load_folder(path,"cycle.log")
    events = [line.split()[-1] for line in (d/"cycle.log").read_text().splitlines()]
    if events==["same_power_recheck_attested","io_OSError_attempt281_tx8_rx29_pending0",
                "aborted_no_retry_OSError"]:
        # Single operator-approved recovery from the documented coarse-clock incident.
        earlier = sorted(x for x in arm.LOCAL.glob("b12_cdr_*") if x.name<d.name)
        if not earlier:
            raise Hazard("missing prior session")
        original = arm.load_folder(earlier[-1],"program_attempt")
        if (not (original/"recheck_started").is_file() or (original/"health_complete").exists()
                or (d/"health_complete").exists() or (d/"recheck_started").exists()
                or not (d/"static_partial_raw.npy").is_file()):
            raise Hazard("invalid interrupted verification")
        events = [line.split()[-1] for line in (original/"cycle.log").read_text().splitlines()]
    if (events != ["home_requested","home_verified","protocol_id_3_verified",
                   "unlock_requested","unlock_acknowledged","tare_requested",
                   "tare_acknowledged","aborted_no_retry_OSError"]
            or (d/"health_complete").exists() or (d/"recheck_started").exists()):
        raise Hazard("not an eligible interrupted tare")
    q = arm.six(np.load(d/"park.npy"))
    if max(abs(q-HOME))>.1:
        raise Hazard("invalid previous Home")
    return d,q


@contextmanager
def baseline(job,args,previous):
    if previous is None:
        move_home(job,args.tool_radius_mm)
        with tare_port(job,args.tare,args.port) as guard:
            yield guard
        return
    d,q = previous
    if max(abs(job.park-HOME))>.1 or max(abs(job.park-q))>.05:
        raise Hazard("Home changed; no motion or tare")
    guard = Stationary(job)
    guard()
    print("复核已清零的同一上电周期。不会发送 Home 或清零。核实无断电、无报警且保持原 Home 悬空。",flush=True)
    arm.confirm("VERIFY")
    guard()
    (d/"recheck_started").touch(exist_ok=False)
    journal(job.folder,"same_power_recheck_attested")
    with exclusive(args.port) as dev:
        job.fd = arm.FC04Counts(dev)
        try:
            yield guard
        except OSError as exc:
            link = job.fd
            journal(job.folder,f"io_{type(exc).__name__}_attempt{link.attempts}_tx{link.sent}_rx{link.received}_pending{link.pending}")
            raise


def run_cycle(args):
    previous = prior_tare(args.recheck) if getattr(args,"recheck",None) else None
    with arm.load_cdr(args.allow_legacy_cdrflex) as cd:
        folder = arm.create_session("b12_cdr")
        job = arm.Session(cd,None,folder)
        try:
            job.connect()
            (folder/"cdr_live").touch(exist_ok=False)
            with baseline(job,args,previous) as guard:
                verify_home(job,guard)
                print("C  保持供电，逐姿复核。断电或重新连接必须立即取消，禁止重试。",flush=True)
                model = job.calibrate(args.tool_radius_mm)
                journal(folder,"poses_and_return_verified")
                current_z = arm.six(cd.get_current_posx())[2]
                np.save(folder/"return_tcp_z.npy",current_z)
                print("D  确认已在装配工作高度。本阶段不发运动或夹爪指令。"
                      "本轮供电中断或发生自动重连时必须取消。当前 TCP Z (mm)",
                      current_z,flush=True)
                height = work_height(args)
                if height is None or abs(current_z-height)>1.:
                    print("目标基坐标 TCP Z (mm)",height,"未确认或与当前位置不符。不移动。",flush=True)
                    journal(folder,"hover_deferred")
                    print("Stopped at verified park. No work-height or noise result.",flush=True)
                    return
                job.hover(height,model)
                journal(folder,"hover_recorded")
                (folder/"cycle_complete").touch(exist_ok=False)
            print("Cycle complete. Stop at B1 for offline review.",flush=True)
        except BaseException as exc:
            journal(folder,"aborted_no_retry_"+type(exc).__name__)
            raise
        finally:
            if job.checks:
                job.save_checks()


def main(argv=None):
    parser = argparse.ArgumentParser(allow_abbrev=False,description=__doc__)
    parser.add_argument("--allow-legacy-cdrflex",action="store_true")
    parser.add_argument("--allow-motion",action="store_true")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--tare",choices=["program","manual"])
    action.add_argument("--recheck",type=arm.Path)
    parser.add_argument("--tool-radius-mm",type=float)
    height = parser.add_mutually_exclusive_group()
    height.add_argument("--height-mm",type=float)
    height.add_argument("--ask-height",action="store_true")
    height.add_argument("--defer-hover",action="store_true")
    parser.add_argument("--port")
    parser.add_argument("--dry-run",action="store_true")
    parser.add_argument("--reference-joints",type=float,nargs=6)
    args = parser.parse_args(argv)
    if not (args.allow_motion or args.allow_legacy_cdrflex or args.tare or args.recheck):
        print("Offline example only; no devices or writes.",flush=True)
        radius = 170. if args.tool_radius_mm is None else args.tool_radius_mm
        if args.reference_joints is not None:
            home_path(args.reference_joints,radius,0.)
        arm.plan(HOME,radius)
        return
    if (not args.allow_motion or not args.allow_legacy_cdrflex or not (args.tare or args.recheck) or args.dry_run
            or args.reference_joints is not None or not sys.stdin.isatty()):
        parser.error("current operator, explicit motion, legacy and tare approvals required")
    if not (args.ask_height or args.defer_hover or args.height_mm is not None):
        parser.error("specify --height-mm, --ask-height or --defer-hover")
    if (args.tool_radius_mm is None or not np.isfinite(args.tool_radius_mm)
            or (args.height_mm is not None and not np.isfinite(args.height_mm))
            or args.tool_radius_mm<170 or (121.+args.tool_radius_mm)*np.deg2rad(arm.NOMINAL_VEL)>25):
        parser.error("measured tool radius and work height required")
    print("B VERIFY ONLY, NO HOME MOVE OR TARE" if args.recheck else f"A Home / B {args.tare} tare once", " / C 10 poses / D",
          "deferred" if args.defer_hover else "only after height confirmation",
          "radius mm",args.tool_radius_mm,"work Z mm",args.height_mm,flush=True)
    print("发生异常立即由现场接管。禁止断电、断线后续跑或重复清零。",flush=True)
    run_cycle(args)


if __name__=="__main__":
    for sig in (signal.SIGINT,signal.SIGTERM,getattr(signal,"SIGBREAK",signal.SIGINT)):
        signal.signal(sig,arm.interrupt)
    try:
        main()
    except (KeyboardInterrupt,Exception) as exc:
        print("已中止，禁止自动重试、回位或再次清零。现场接管。",type(exc).__name__,
              str(exc) if isinstance(exc,(Hazard,OSError,ValueError)) else "",file=sys.stderr)
        raise SystemExit(1)
