"""B1.2 CDR acquisition. No device, driver load or connection by default."""
import argparse
from contextlib import contextmanager
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import signal
import sys
import time

import numpy as np

from b1_xjc_win import LOCAL, OUT, REQUEST, exclusive, gripper_status, read, stats, stream
from b1_analysis import PARAMS, design, prepare
from b12_run import (OFFSETS, PARK, TRAIN, Hazard, console_response, fit_poses,
                     fk, nodes, posture)

RELEASE = Path(__file__).resolve().parents[3]/"Camera_calibrate/robot_out/build/x64-Release"
MODULE = "cdrflex.cp310-win_amd64.pyd"
# This specific build sets DO10 and installs automatic recovery/reconnect callbacks.
LEGACY = "a273ea3a310d842cadcf03c14ff55ef643e7397f5ef31cf06767e35ac2bc1f94"
OVERRIDE_PERCENT = 50
MOVE_VEL, MOVE_ACC = 4, 6
NOMINAL_VEL = MOVE_VEL*OVERRIDE_PERCENT/100
LEGACY_WARNING = (
    "注意：控制箱 DO10 将被置高，请确认接线安全。原生回调会自动接管控制权、上伺服，"
    "可能自动复位安全停机和断线重连。倍率在使能后才设置。"
    "确认 VD_STO 原因已排除、无待处理报警、示教器就绪，物理急停在手并全程监护。"
)
LIMIT = np.array([.5]*3+[.05]*3)


def review_binary(path,allow_legacy=False):
    if not allow_legacy:
        raise Hazard("explicit --allow-legacy-cdrflex required")
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != LEGACY:
        raise Hazard("cdrflex SHA-256 mismatch")
    return digest


@contextmanager
def load_cdr(allow_legacy=False):
    path = (RELEASE/MODULE).resolve(strict=True)
    if path.parent != RELEASE.resolve() or sys.version_info[:2] != (3,10) or os.name != "nt":
        raise Hazard("expected local Windows CPython 3.10 module")
    digest = review_binary(path,allow_legacy)
    if "cdrflex" in sys.modules:
        raise Hazard("unexpected preloaded driver")
    print(LEGACY_WARNING,flush=True)
    confirm("LOAD LEGACY")
    with os.add_dll_directory(str(RELEASE)):
        sys.path.insert(0,str(RELEASE))
        try:
            spec = importlib.util.find_spec("cdrflex")
            if ("cdrflex" in sys.modules or not spec or not spec.origin or Path(spec.origin).resolve()!=path
                    or review_binary(path,allow_legacy)!=digest):
                raise Hazard("unexpected extension")
            import cdrflex as cd
            yield cd
        finally:
            sys.path.remove(str(RELEASE))


def confirm(action):
    if not sys.stdin.isatty():
        raise Hazard("live Windows console required")
    print("现场逐项核对 M0609、报警原因已排除、示教器就绪、底层安全保护和限位、"
          "急停在手、人员及路径净空、末端悬空无接触、夹爪空闲、相机与线缆无干涉。"
          "异常由现场接管，Python 无法中断阻塞中的原生调用。输入",action,flush=True)
    deadline = time.monotonic()+120
    class Console:
        def cancelled(self):
            pass  # SIGINT/SIGTERM raise immediately in this entry point.
    response = console_response(Console(),lambda: None,deadline)
    if response!=action or time.monotonic()>=deadline:
        raise Hazard("confirmation cancelled or expired")


def six(values):
    a = np.asarray(values,dtype=float)
    if a.shape!=(6,) or not np.isfinite(a).all():
        raise Hazard("bad pose feedback")
    return a.copy()


def plan(park, radius):
    park = six(park)
    if not np.isfinite(radius) or radius<170 or (121.+radius)*np.deg2rad(NOMINAL_VEL)>25.:
        raise Hazard("invalid envelope or nominal TCP speed bound")
    targets = [posture(park,d) for d in OFFSETS]
    anchor = fk(park)[0]
    path = []
    print("J1..J6 (deg), relative to this park. No collision check.",flush=True)
    for i,target in enumerate(targets):
        print(f"{i+1:02}","train" if TRAIN[i] else "held out",
              " ".join(f"{v:10.5f}" for v in target),flush=True)
    for a,b in zip(targets,targets[1:]+[park]):
        path.extend(nodes(a,b,park))
    maximum = max(np.linalg.norm(fk(q)[0]-anchor) for q in path)
    chord = 2*np.sin(np.deg2rad(25/2))
    print("Return deg",park.round(5).tolist(),"max nominal flange mm",round(maximum,3),
          "tool displacement bound mm",round((121.+radius)*chord,3),
          "radius mm",radius,"J4/J5 only, +/-25 deg.",
          "movej deg/s, deg/s^2",MOVE_VEL,MOVE_ACC,"override %",OVERRIDE_PERCENT,
          "nominal deg/s",NOMINAL_VEL,"actual speed and acceleration unverified.",
          "Check all joint limits, via-park segments and clearance on site.",flush=True)
    return targets


def prediction(q,model):
    theta = np.array([model["parameters"][k] for k in PARAMS])
    if model["q_flange_sensor"]!=[0,0,0,1] or not np.isfinite(theta).all():
        raise Hazard("check reference and mounting rotation")
    return design(fk(q)[1].as_quat()[None,:],model["q_flange_sensor"])[0] @ theta


def acquire(folder, name, fd, seconds, sample):
    # Mirror partial frames in RAM. File I/O occurs only on completion or abort.
    partial = []
    started = time.perf_counter()
    def record(w):
        partial.append((time.perf_counter()-started,*w))
        return sample(w)
    try:
        data = stream(fd,seconds,record)
        np.save(folder/(name+".npy"),data)
        return data
    except BaseException:
        if partial:
            np.save(folder/(name+"_partial_raw.npy"),np.asarray(partial))
        raise


class FC04Counts:
    """Record byte counts for the last XJC transaction, never device identifiers."""
    def __init__(self,port):
        self.port = port
        self.sent = self.received = self.pending = None
        self.attempts = 0

    @property
    def in_waiting(self):
        self.pending = self.port.in_waiting
        return self.pending

    def write(self,frame):
        if frame!=REQUEST:
            raise Hazard("expected XJC FC04 only")
        self.attempts += 1
        self.sent = self.received = None
        self.sent = self.port.write(frame)
        return self.sent

    def read(self,count):
        data = self.port.read(count)
        self.received = len(data)
        return data


def static_check(folder, fd, park=None, verify=None):
    ref = json.loads((OUT/"stationary_rebase.json").read_bytes())
    expected = None if park is None else prediction(park,ref)
    quat = None if park is None else fk(park)[1].as_quat()
    last = -float("inf")
    def observe(w):
        nonlocal last
        if verify and time.perf_counter()-last>=.5:
            verify()
            last=time.perf_counter()
        if expected is None:
            # Screen for a large raw offset without claiming gravity compensation.
            if np.any(abs(w[:3])>10.):
                print("Rejected raw FC04 N/Nm",w,flush=True)
                raise Hazard("raw force over 10 N during unloaded check; no tare")
            return ()
        if np.any(abs(w-expected)>LIMIT):
            print("Rejected FC04 N/Nm",w,"residual",w-expected,flush=True)
            raise Hazard("static residual out of limits; no tare")
        return quat
    link = FC04Counts(fd)
    try:
        data = acquire(folder,"static",link,10.,observe)
    except (OSError,ValueError) as exc:
        print("FC04",type(exc).__name__,"attempt",link.attempts,"tx/8",link.sent,
              "rx/29",link.received,"last pending",link.pending,flush=True)
        raise
    if verify:
        verify()
    print("FC04 N/Nm",stats(data),flush=True)
    if expected is not None:
        prepare(data,10.)
        err = data[:,1:7]-expected
        print("Fixed pose model residual mean",err.mean(0),"max abs",abs(err).max(0),flush=True)
    return data


def load_folder(folder, marker):
    d = folder.resolve(strict=True)
    if (d.parent!=LOCAL.resolve() or not d.name.startswith("b12_cdr_")
            or not (d/"cdr_live").is_file() or not (d/marker).is_file()):
        raise Hazard("missing completed live session")
    return d


class Session:
    def __init__(self,cd,fd,folder):
        self.cd,self.fd,self.folder = cd,fd,folder
        self.checks = []

    def connect(self):
        print(LEGACY_WARNING, "本次 tmain 将设置 50% 倍率，连接会改变设备状态。",flush=True)
        confirm("CONNECT 50")
        result = self.cd.tmain(OVERRIDE_PERCENT)
        if result is not None and result is not True:
            raise Hazard("connection rejected")
        self.park = six(self.cd.get_current_posj())
        try:
            self.tcp = six(self.cd.get_current_posx())
        finally:
            np.save(self.folder/"park.npy",self.park)
        print("park_pose deg",self.park,"TCP mm/deg",self.tcp,flush=True)
        np.save(self.folder/"tcp.npy",self.tcp)

    def joint(self,target,tol=.1):
        q = six(self.cd.get_current_posj())
        if max(abs(q-target))>tol:
            print("unexpected joint deg",q,"target",target,flush=True)
            raise Hazard("joint error")
        return q

    def health(self):
        static_check(self.folder,self.fd,self.park,lambda:self.joint(self.park,.05))
        (self.folder/"health_complete").touch(exist_ok=False)

    def go(self,source,goal):
        current = self.joint(source,.05)
        for target in nodes(current,goal,self.park):
            self.joint(current,.05)
            w = read(self.fd)
            if np.linalg.norm(w[:3])>7 or np.linalg.norm(w[3:])>.4:
                raise Hazard("unexpected wrench before segment")
            result = self.cd.movej(target.tolist(),MOVE_VEL,MOVE_ACC)
            if result is not None and result is not True:
                raise Hazard("move rejected")
            self.joint(target,.05)
            current = target
        return self.joint(goal,.05)

    def collect(self,idx,target,model=None):
        hover = idx==10
        name = "noise" if hover else f"pose{idx}"
        duration = 60. if hover else 2.
        expected = prediction(target,model) if hover else None
        last, quat = -float("inf"), None
        def observe(w):
            nonlocal last,quat
            now = time.perf_counter()
            if now-last>=.5:
                q = self.joint(target)
                if stage==name:
                    self.checks.append((idx,time.perf_counter()-start,*q))
                quat = fk(q)[1].as_quat()
                last = time.perf_counter()
            if (np.linalg.norm(w[:3])>7 or np.linalg.norm(w[3:])>.4
                    or (hover and np.any(abs(w-expected)>LIMIT))):
                raise Hazard("unexpected suspended load")
            return quat
        for stage,seconds in (("settle_"+name,2.),(name,duration)):
            start = time.perf_counter()
            last = -float("inf")
            data = acquire(self.folder,stage,self.fd,seconds,observe)
            q = self.joint(target)
            if stage==name:
                self.checks.append((idx,time.perf_counter()-start,*q))
        prepare(data,duration)
        return data

    def save_checks(self):
        np.save(self.folder/"checks.npy",np.asarray(self.checks,dtype=float).reshape(-1,8))

    def calibrate(self,radius):
        offset = np.linalg.norm(self.tcp[:3]-fk(self.park)[0])
        if offset>radius:
            raise Hazard("TCP exceeds reviewed radius")
        # tmain returns no acknowledgement of the override. Check unscaled TCP too.
        if (121.+offset)*np.deg2rad(MOVE_VEL)>25.:
            raise Hazard("nominal unscaled TCP speed exceeds 25 mm/s")
        print("现场确认 50% 倍率、运动限位和覆盖全部中间点的净空。",flush=True)
        targets = plan(self.park,radius)
        current = self.park
        blocks = []
        for idx,target in enumerate(targets):
            print("Current / target deg",current,target,"axis change or reversal via park",flush=True)
            confirm(f"POSE {idx+1:02}")
            self.go(current,target)
            blocks.append(self.collect(idx,target))
            self.save_checks()
            current=target
        print("Return to measured park deg",self.park,flush=True)
        confirm("RETURN")
        q = self.go(current,self.park)
        self.checks.append((-1,0.,*q))
        self.save_checks()
        model,*_ = fit_poses(blocks)
        print("Mx range Nm",model["mx_range_Nm"],"correlation",model["mx_prediction_correlation"])
        (self.folder/"poses_complete").touch(exist_ok=False)
        return model

    def hover(self,height,model):
        if not np.isfinite(height) or (self.folder/"noise.npy").exists():
            raise Hazard("invalid height or existing recording")
        print("核实装配工作高度、伺服上电、装配未变、悬空无接触，采样不发运动指令。",flush=True)
        confirm("HOVER 60")
        joints = six(self.cd.get_current_posj())
        xyz = six(self.cd.get_current_posx())
        if abs(xyz[2]-height)>1.:
            raise Hazard("work height not confirmed")
        np.save(self.folder/"height_mm.npy",xyz[2])
        np.save(self.folder/"hover_joints.npy",joints)
        self.collect(10,joints,model)
        self.save_checks()
        (self.folder/"hover_complete").touch(exist_ok=False)


def create_session(prefix):
    folder = LOCAL/f"{prefix}_{time.time_ns()}"
    folder.mkdir(parents=True,exist_ok=False)
    print("Local session",folder.name,flush=True)
    return folder


def check_gripper(port):
    with exclusive(port,jaw=True) as device:
        status = gripper_status(device)
        print("Gripper status only",status,flush=True)
        if status["fault"]:
            raise Hazard("gripper fault")


def process(args):
    if args.xjc_only:
        folder = create_session("xjc_read")
        reference = None
        if args.reference_joints is not None:
            reference = six(args.reference_joints)
            np.save(folder/"reference_joints.npy",reference)
            print("Operator-supplied reference, no live robot feedback. Screening only.")
        with exclusive(args.port) as fd:
            static_check(folder,fd,reference)
        return
    if not (args.health or args.allow_motion or args.hover_session):
        print("OFFLINE only. No hardware. Nominal FK, not live measurements.")
        if args.tool_radius_mm is None:
            print("170 mm is illustrative only. Actual tool and cable envelope unverified.")
        plan(PARK if args.reference_joints is None else args.reference_joints,
             170. if args.tool_radius_mm is None else args.tool_radius_mm)
        return

    previous = None
    hover = None
    if args.allow_motion:
        previous = load_folder(args.health_session,"health_complete")
    if args.hover_session:
        hover = load_folder(args.hover_session,"poses_complete")
        if any((hover/name).exists() for name in ("hover_started","hover_complete","noise.npy")):
            raise Hazard("hover already attempted")
        model,*_ = fit_poses([np.load(hover/f"pose{i}.npy") for i in range(10)])
    with load_cdr(args.allow_legacy_cdrflex) as cd, exclusive(args.port) as fd:
        folder = create_session("b12_cdr")
        job = Session(cd,fd,folder)
        try:
            job.connect()
            (folder/"cdr_live").touch(exist_ok=False)
            if args.check_gripper:
                check_gripper(args.gripper_port)
            if hover is not None:
                job.checks = list(np.load(hover/"checks.npy"))
                job.folder = hover
                (hover/"hover_started").touch(exist_ok=False)
                job.hover(args.height_mm,model)
                return
            if previous is not None:
                if max(abs(job.park-six(np.load(previous/"park.npy"))))>.1:
                    raise Hazard("different from health session, abort")
            job.health()
            if args.health:
                return
            job.calibrate(args.tool_radius_mm)
            print("Park verified. Separate work-height hover confirmation required.")
        finally:
            if job.checks:
                job.save_checks()


def main(argv=None):
    parser = argparse.ArgumentParser(allow_abbrev=False,description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run",action="store_true")
    mode.add_argument("--xjc-only",action="store_true",help="FC04 only, no arm import or gripper")
    mode.add_argument("--health",action="store_true",help="active connection, may enable servo; no moves")
    mode.add_argument("--allow-motion",action="store_true")
    mode.add_argument("--hover-session",type=Path)
    parser.add_argument("--allow-legacy-cdrflex",action="store_true",
                        help="enable only the approved local build after operator confirmation")
    parser.add_argument("--health-session",type=Path)
    parser.add_argument("--reference-joints",type=float,nargs=6)
    parser.add_argument("--height-mm",type=float)
    parser.add_argument("--tool-radius-mm",type=float)
    parser.add_argument("--port")
    parser.add_argument("--check-gripper",action="store_true")
    parser.add_argument("--gripper-port")
    args = parser.parse_args(argv)
    live = args.health or args.allow_motion or args.hover_session is not None
    if live != args.allow_legacy_cdrflex:
        parser.error("--allow-legacy-cdrflex required exclusively for live robot modes")
    if live and args.reference_joints is not None:
        parser.error("live operation requires freshly measured joints")
    if args.allow_motion != (args.health_session is not None):
        parser.error("motion requires a completed --health-session")
    if args.allow_motion and (args.tool_radius_mm is None or not np.isfinite(args.tool_radius_mm)
            or args.tool_radius_mm<170 or (121.+args.tool_radius_mm)*np.deg2rad(NOMINAL_VEL)>25):
        parser.error("verified tool envelope required")
    if (args.hover_session and args.height_mm is None) or (args.height_mm is not None and
            (not args.hover_session or not np.isfinite(args.height_mm))):
        parser.error("supply verified work height for hover")
    if (args.gripper_port and not args.check_gripper) or (args.check_gripper and not live):
        parser.error("gripper query requires explicit opt-in with arm session")
    if live and not sys.stdin.isatty():
        parser.error("interactive operator required")
    process(args)


def interrupt(*_):
    raise KeyboardInterrupt


if __name__=="__main__":
    for sig in (signal.SIGINT,signal.SIGTERM,getattr(signal,"SIGBREAK",signal.SIGINT)):
        signal.signal(sig,interrupt)
    try:
        main()
    except (KeyboardInterrupt,Exception) as exc:
        print("中止后续下发，不重试、不自动回位。现场由示教器或物理急停接管。",
              type(exc).__name__,str(exc) if isinstance(exc,(Hazard,OSError,ValueError)) else "",file=sys.stderr)
        raise SystemExit(1)
