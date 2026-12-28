"""Operator-supervised M0609 wrist-only B1.2. Default mode only previews."""
import argparse
import ctypes as ct
from pathlib import Path
import os
import json
import ipaddress
import threading
import signal
import sys
import time
from b1_xjc_win import LOCAL, OUT, FS, exclusive, read, stream, stats, gripper_status

import numpy as np
from scipy.spatial.transform import Rotation

from b1_analysis import PARAMS, prepare, fit, design, rotation

# Independent opposite wrist arcs. Transfer between axes only through park.
OFFSETS = [(0,0),(13,0),(25,0),(-13,0),(-25,0),
           (0,13),(0,25),(0,-13),(0,-25),(0,-7)]
TRAIN = np.array([True,False,True,True,True,True,True,False,True,False])
PARK = np.array([90.,0.,90.,0.,90.,-130.])
STANDBY, MOVING, OFF = 1, 2, 3
TOKEN = "B12 READY"
Vec = ct.c_double*6


class Hazard(RuntimeError):
    pass


class Cancel(Exception):
    pass


def fk(joints):
    # DoosanRobotics/doosan-robot2 humble dsr_description2/urdf/m0609.urdf
    # Nominal quarter turns. Used for preview and sanity checks only.
    pos, rot = np.zeros(3), Rotation.identity()
    origins = [([0,0,134.5],[0,0,0]), ([0,6.2,0],[0,-90,-90]),
               ([411,0,0],[0,0,90]), ([0,-368,0],[90,0,0]),
               ([0,0,0],[-90,0,0]), ([0,-121,0],[90,0,0])]
    for (xyz,rpy), angle in zip(origins, joints):
        pos += rot.apply(xyz)
        rot = rot*Rotation.from_euler("xyz",rpy,degrees=True)*Rotation.from_euler("z",angle,degrees=True)
    return pos, rot


def posture(park, offset):
    q = park.copy()
    q[3:5] += offset
    return q


def check_arc(q, park):
    d = abs(q-park)
    if (not np.isfinite(d).all() or d.max()>25.2 or max(d[[0,1,2,5]])>.2
            or min(d[3:5])>.2):
        raise Hazard("outside reviewed wrist arcs")


def nodes(current, goal, park):
    """Cosine-spaced waypoint schedule, no blending. Native limited start/stop at each node."""
    current = current.copy()
    check_arc(current, park)
    check_arc(goal, park)
    d = abs(goal-park)
    if max(d)>25.00000001 or max(d[[0,1,2,5]])>1e-8 or min(d[3:5])>1e-8:
        raise Hazard("non-axis or excessive target")
    err = abs(current-park)
    if max(err[[0,1,2,5]])>.05 or min(err[3:5])>.05 or max(err)>25.05:
        raise Hazard("outside tracking tolerance")
    current[err<=.05] = park[err<=.05]
    if np.max(abs(current-park))>.05 and np.dot((current-park)[3:5], (goal-park)[3:5])<=0:
        targets = (park, goal)
    else:
        targets = (goal,)
    for target in targets:
        delta = target-current
        distance = abs(delta).max()
        if distance > .04:
            n = int(np.ceil(np.pi*distance/(2*7.5)))
            for i in range(1, n+1):
                yield current+delta*(.5-.5*np.cos(np.pi*i/n))
        current = target


def preview(p, tool_radius=170., flange=None):
    j = p[:6]
    if not np.isfinite(tool_radius) or tool_radius <= 0 or not np.isfinite(p).all():
        raise Hazard("invalid envelope")
    if np.max(abs(j-PARK))>.2 or p[16] not in (OFF, STANDBY) or p[21]>.1:
        raise Hazard("unexpected start")
    pos, rot = fk(j)
    flange = p[10:13] if flange is None else flange
    if (not np.isfinite(flange).all() or np.linalg.norm(pos-flange)>2 or
            np.degrees((rot.inv()*rotation(p[6:10])).magnitude())>1):
        raise Hazard(f"nominal FK and measured park disagree: {pos}, {rot.as_quat()}")
    if np.linalg.norm(p[10:13]-flange)>tool_radius:
        raise Hazard("configured TCP beyond reviewed envelope")
    if (121.+tool_radius)*np.deg2rad(2.)>25.:
        raise Hazard("nominal speed bound exceeds 25 mm/s")
    planned = [posture(j,d) for d in OFFSETS]
    route = []
    for a,b in zip(planned, planned[1:]+[j]):
        route.extend(nodes(a,b,j))
    xyz = np.array([fk(v)[0] for v in route])
    # Both wrist axes intersect at the origin of the final 121 mm link.
    # Chord bound includes every point of an enclosing sphere about the flange.
    chord = 2*np.sin(np.deg2rad(25/2))
    print("Max nominal flange displacement mm", round(np.linalg.norm(xyz-pos,axis=1).max(),3),
          "tool point upper bound mm", round((121.+tool_radius)*chord,3),
          "assuming flange envelope radius mm", tool_radius,
          "(not a collision check; include adapters, camera and cable sweep)")
    print("Park deg", j.round(4), "TCP mm", p[10:13].round(2), "state / safety",int(p[16]),int(p[17]))
    print("Only J4 or J5, offsets deg", OFFSETS, "then park. FK mm min/max",
          xyz.min(0).round(2), xyz.max(0).round(2))
    print("2 deg/s, 3 deg/s^2. Axis changes via park, no gripper motion.",
          "10 x (2 s settle + 2 s sample), return to park. Separate read-only 60 s session at work height.", flush=True)


def fit_poses(blocks):
    if len(blocks)!=10:
        raise ValueError("need all ten postures")
    q = np.array([prepare(b, 2.).mean().as_quat() for b in blocks])
    vectors = rotation(q).inv().apply([0.,0.,1.])
    if min(np.linalg.norm(a-b) for i,a in enumerate(vectors) for b in vectors[:i])<.05:
        raise ValueError("duplicate gravity directions")
    a = np.stack([design(b[:,7:], [0,0,0,1]).mean(0) for b in blocks])
    y = np.stack([b[:,1:7].mean(0) for b in blocks])
    model, err = fit(a, y, TRAIN)
    pred = y[:,3]-err[:,3]
    model.update(q_flange_sensor=[0,0,0,1], mx_range_Nm=float(np.ptp(y[:,3])),
                 mx_prediction_correlation=float(np.corrcoef(y[:,3],pred)[0,1])
                 if min(np.ptp(pred), np.ptp(y[:,3]))>1e-8 else None)
    if model["mx_range_Nm"]<.01 or (model["mx_prediction_correlation"] or 0)<.8:
        raise ValueError("Mx does not track pose")
    return model,q,y,err


class Experiment:
    def __init__(self, lib, fd, tool_radius=170., allow_servo=False):
        self.tool_radius, self.allow_servo = tool_radius, allow_servo
        self.lib, self.fd = lib, fd
        self.signals = 0
        self.returning = False
        self.active = self.moving = False
        self.trace = []
        self.issued = 0

    def interrupt(self, *_):
        self.signals += 1

    def pose(self):
        p = (ct.c_double*25)()
        code = self.lib.read_pose(p)
        if code or not np.isfinite(p).all():
            raise Hazard(f"lost feedback, warning or speed/position guard ({code})")
        return np.array(p)

    def command(self, func, *args):
        self.cancelled()
        rc = func(*args)
        if rc:
            raise Hazard(f"{func.__name__} rejected ({rc})")

    def cancelled(self):
        if self.signals>1:
            raise Hazard("second stop requested")
        if self.signals and not self.returning:
            raise Cancel("operator interrupt")

    def wait(self, cond, timeout, label):
        deadline = time.monotonic()+timeout
        while time.monotonic()<deadline:
            self.cancelled()
            p = self.pose()
            if p[16]!=STANDBY or (label=="authority not granted" and p[17]!=4):
                raise Hazard(f"setup stopped: state={p[16]} safety={p[17]} grant={p[18]}")
            if cond(p):
                return
            time.sleep(.03)
        raise Hazard(label)

    def confirm(self, token, verify, timeout=300):
        if not sys.stdin.isatty():
            raise Hazard("interactive terminal required")
        verify()
        self.cancelled()
        deadline = time.monotonic()+timeout
        print("现场逐项确认：工作站风险评估、示教器模式和底层安全限速/碰撞保护已核实，"
              "人员及全路径净空，装配与安装旋转未变，工具悬空无接触，夹爪空闲，"
              "相机线缆无干涉，急停在手，全程监护。不得代答。请输入",token,flush=True)
        response = console_response(self, verify, deadline)
        self.cancelled()
        verify()
        if response != token or time.monotonic() >= deadline:
            raise Cancel("cancelled or expired")

    def approve_target(self, token, current, target):
        print("当前 / 目标关节角 °", current.round(3), target.round(3),
              "换轴或反向经过停放位，结束或普通取消时按安全条件回位", flush=True)
        def verify():
            p = self.watch(self.wrench())
            if p[16]!=STANDBY or p[21]>.1 or max(abs(p[:6]-current))>.1:
                raise Hazard("moved during confirmation")
        self.confirm(token, verify)

    def wrench(self):
        try:
            return read(self.fd)
        except (OSError, ValueError, RuntimeError) as exc:
            raise Hazard("invalid force feedback") from exc

    def setup_pose(self):
        self.cancelled()
        p = self.pose()
        if p[21]>.1 or max(abs(p[:6]-self.park))>.05:
            raise Hazard("unexpected motion during setup")
        return p

    def off_setup(self):
        if not self.allow_servo:
            raise Hazard('servo permission absent; inspect pendant')
        def off(grant):
            p = self.setup_pose()
            if tuple(p[16:18])!=(OFF,4) or (grant and not p[18]):
                raise Hazard("off state or authority changed")
            return p

        print("仅申请普通控制权，保持手动关伺服。",flush=True)
        self.confirm("B12 TRANSFER", lambda: off(False))
        self.check_zero()
        self.command(self.lib.request_control)
        deadline = time.monotonic()+60
        while not off(False)[18]:
            if time.monotonic()>=deadline:
                raise Hazard("ordinary GRANT timeout")
            time.sleep(.03)
        print("GRANT / SAFE_OFF / JH_SOS。现场核实仅普通关伺服，排除急停、保护停机和故障。"
              "仅上电一次，保持手动，无运动指令。",flush=True)
        self.confirm("SERVO ONCE", lambda: off(True), 120)
        self.check_zero()
        off(True)
        self.command(self.lib.servo_on)
        deadline = time.monotonic()+15
        while time.monotonic()<deadline:
            p = self.setup_pose()
            if not p[18] or p[16] not in (OFF,STANDBY) or p[17]!=4:
                raise Hazard("unexpected enable transition")
            if (p[16],p[17])==(STANDBY,4):
                self.command(self.lib.confirm_standby)
                print("MANUAL / STANDBY / JH_SOS verified",flush=True)
                return
            time.sleep(.03)
        raise Hazard("enable timeout, no retry")

    def activate(self, p0):
        if not sys.stdin.isatty():
            raise Hazard("interactive input required")
        def ready(grant):
            p = self.setup_pose()
            if (p[16],p[17])!=(STANDBY,4) or (grant and not p[18]):
                raise Hazard("standby or authority changed")
        if tuple(p0[16:18])==(OFF,4):
            self.off_setup()
        elif tuple(p0[16:18])==(STANDBY,4):
            self.confirm(TOKEN, lambda: ready(False))
            self.check_zero()
            self.command(self.lib.request_control)
            self.wait(lambda a:a[18], 60, "authority not granted")
        else:
            raise Hazard("inspect controller before setup")
        print("复核风险评估、底层限速、碰撞保护、全程监护和急停。"
              "切换自主模式，逐姿态另行确认，正常结束或安全条件允许的普通取消将回位。",flush=True)
        # Do not continue on a transient grant followed by a safety transition.
        until = time.monotonic()+2.
        while time.monotonic()<until:
            ready(True)
            time.sleep(.03)
        self.confirm("B12 AUTO", lambda: ready(True))
        self.check_zero()
        ready(True)
        self.command(self.lib.autonomous)
        self.command(self.lib.prepare_run)
        self.wait(lambda a:a[16]==STANDBY and a[18] and a[19], 5, "safety run not confirmed")
        self.check_zero()
        self.active = True

    def check_zero(self):
        for _ in range(8):
            if np.any(abs(self.wrench())>[.5]*3+[.05]*3):
                raise Hazard("unexpected park wrench")

    def watch(self, w=None):
        p = self.pose()
        # Include the rejecting frame. It is essential for diagnosing an aborted run.
        self.trace.append((time.monotonic(),*p))
        if p[16] not in (STANDBY,MOVING) or not p[18] or not p[19]:
            raise Hazard(f"state={int(p[16])} safety={int(p[17])} "
                         f"grant={int(p[18])} run={int(p[19])} seq={int(p[20])}")
        check_arc(p[:6], self.park)
        if w is not None:
            if (not np.isfinite(w).all() or np.any(abs(w)>=FS) or
                    np.linalg.norm(w[:3])>7 or np.linalg.norm(w[3:])>.4):
                raise Hazard("unexpected wrench, do not auto-restart")
        self.cancelled()
        return p

    def step(self, target):
        p = self.watch(self.wrench())
        if p[16]!=STANDBY or p[21]>.15 or max(abs(target-p[:6]))>8:
            raise Hazard("not stopped, or keyframe too far")
        self.cancelled()
        self.moving = True
        self.command(self.lib.movej_safe, Vec(*target))
        self.issued += 1
        deadline = time.monotonic()+12
        while time.monotonic()<deadline:
            r = self.watch(self.wrench())
            if (r[16]==STANDBY and r[20]>=p[20]+2 and r[21]<.1
                    and max(abs(r[:6]-target))<.05):
                self.command(self.lib.arrived)
                self.moving = False
                return
            time.sleep(.002)
        raise Hazard("motion timeout")

    def go(self, goal):
        for target in nodes(self.watch(self.wrench())[:6], goal, self.park):
            self.step(target)

    def collect(self, target, seconds):
        def stationary(w):
            p = self.watch(w)
            if p[16]!=STANDBY or max(abs(p[:6]-target))>.1 or p[21]>.2:
                raise Hazard("not stationary at target")
            return p[6:10]
        try:
            stream(self.fd, 2., stationary)
            b = stream(self.fd, seconds, stationary)
        except (OSError, ValueError, RuntimeError) as exc:
            raise Hazard(f"acquisition guard: {exc}") from exc
        prepare(b, seconds)
        return b

    def finish(self, unsafe):
        if self.moving:
            if self.lib.stop_safe(int(unsafe)):
                raise Hazard("stop not confirmed, inspect pendant")
            if not unsafe:
                self.returning = True
                deadline = time.monotonic()+5
                while True:
                    p = self.watch(self.wrench())
                    if p[16]==STANDBY and p[21]<.1:
                        self.command(self.lib.arrived)
                        break
                    if time.monotonic()>=deadline:
                        raise Hazard("no standstill after stop")
            self.moving = False
        if self.active and not unsafe:
            self.returning = True
            try:
                self.go(self.park)
                p = self.watch(self.wrench())
                if p[16]!=STANDBY or p[21]>.1 or max(abs(p[:6]-self.park))>.10:
                    raise Hazard("return not verified")
                print("Park verified", p[:6].round(4), "peak deg/s, TCP mm/s",p[23:],flush=True)
            except BaseException:
                if self.moving:
                    self.lib.stop_safe(1)
                raise

    def run(self, folder):
        p = self.pose()
        self.park = p[:6].copy()
        preview(p, self.tool_radius, self.lib.flange)
        self.check_zero()
        if folder is None:
            return
        self.command(self.lib.record_park, Vec(*self.park))
        np.save(folder/"park.npy",p)
        unsafe = False
        try:
            self.activate(p)
            current = self.park
            blocks = []
            for i,offset in enumerate(OFFSETS):
                target = posture(self.park, offset)
                print("Pose",i+1,"wrist offsets",offset,flush=True)
                self.approve_target(f"POSE {i+1:02}", current, target)
                self.go(target)
                current = target
                b = self.collect(target,2.)
                try:
                    np.save(folder/f"pose{i}.npy",b)
                except OSError as exc:
                    raise Cancel("local recording failed") from exc
                blocks.append(b)
                print(len(b),"frames mean",b[:,1:7].mean(0).round(5),flush=True)
            self.go(self.park)
            model,*_ = fit_poses(blocks)
            print("Mass",model["parameters"]["signed_mass"],"Mx range",model["mx_range_Nm"],
                  "poses complete. Separate hover session required.",flush=True)
        except Cancel:
            raise
        except BaseException:
            unsafe = True
            raise
        finally:
            try:
                self.finish(unsafe)
            finally:
                np.save(folder/"monitor.npy",np.array(self.trace))
        (folder/"poses_complete").touch(exist_ok=False)


class Hover(Experiment):
    """Observer only. Operator positions the tool before connecting."""
    def record(self, folder, height):
        if not (folder/"poses_complete").is_file() or not np.isfinite(height) or (folder/"noise.npy").exists():
            raise ValueError("invalid height or existing recording")
        trace = np.load(folder/"monitor.npy")
        start = np.load(folder/"park.npy")
        if (trace.ndim!=2 or not len(trace) or trace[-1,17]!=STANDBY or
                max(abs(trace[-1,1:7]-start[:6]))>.1):
            raise Hazard("missing verified calibration return")
        model,*_ = fit_poses([np.load(folder/f"pose{i}.npy") for i in range(10)])
        initial = self.pose()
        self.command(self.lib.guard_hover, int(initial[17]))
        print("只读悬停，核对装配高度、伺服使能、无接触及装配未变。TCP mm",
              initial[10:13].round(3), flush=True)

        def observe(w):
            self.cancelled()
            p = self.pose()
            if (p[16]!=STANDBY or p[17]!=initial[17] or p[17] not in (4,12,14)
                    or p[21]>.1 or abs(p[12]-height)>1.
                    or max(abs(p[:6]-initial[:6]))>.1
                    or max(abs(p[10:13]-initial[10:13]))>1.):
                raise Hazard("hover state, position or height changed")
            expected = design(p[None,6:10],model["q_flange_sensor"])[0] @ np.array(
                [model["parameters"][k] for k in PARAMS])
            if not np.isfinite(w).all() or np.any(abs(w-expected)>[.5]*3+[.05]*3):
                raise Hazard("unexpected compensated hover load")
            self.trace.append((time.monotonic(),*p))
            return p[6:10]

        self.confirm("HOVER 60", lambda: observe(self.wrench()))
        self.trace.clear()
        stream(self.fd,2.,observe)
        block = stream(self.fd,60.,observe)
        prepare(block,60.)
        np.save(folder/"hover_monitor.npy",np.array(self.trace))
        np.save(folder/"height_mm.npy",height)
        np.save(folder/"noise.npy",block)
        print("Servo stream saved",len(block),flush=True)


def console_response(job, verify, deadline):
    """Only console input. A nonce prevents reuse of earlier approvals."""
    import msvcrt
    import secrets
    if not ct.windll.kernel32.FlushConsoleInputBuffer(ct.c_void_p(msvcrt.get_osfhandle(sys.stdin.fileno()))):
        raise Hazard("no live Windows console")
    code = secrets.token_hex(2)
    print("Append this session code after a space:", code, flush=True)
    done = threading.Event()
    answer = []
    def ask():
        try:
            answer.append(input())
        except (EOFError, OSError, KeyboardInterrupt):
            pass
        finally:
            done.set()
    threading.Thread(target=ask, daemon=True).start()
    while not done.wait(.04):
        job.cancelled()
        verify()
        if time.monotonic() >= deadline:
            raise Cancel("confirmation expired")
    if not answer or not answer[0].endswith(" "+code):
        raise Cancel("no current approval")
    return answer[0][:-len(code)-1]


class Driver:
    """Only the motion build contains authority, power, mode and movement APIs."""
    def __init__(self, motion=False):
        name = "b12_motion_win.dll" if motion else "b12_arm_win.dll"
        with os.add_dll_directory(str(LOCAL)):
            self.native = ct.CDLL(str(LOCAL/name))
        self.native.open_connection.argtypes = [ct.c_char_p]
        self.native.get_feedback.argtypes = [ct.POINTER(ct.c_double)]
        if motion:
            for key in ("movej_safe", "record_park", "stop_safe", "request_control",
                        "servo_on", "prepare_run", "confirm_standby", "autonomous", "arrived"):
                f = getattr(self.native, key)
                f.argtypes = ([ct.POINTER(ct.c_double)] if key in ("movej_safe","record_park")
                              else [ct.c_int] if key == "stop_safe" else [])
                setattr(self,key,f)
        self.guard_hover = self.native.guard_hover
        self.guard_hover.argtypes = [ct.c_int]

    def feedback(self):
        buf = (ct.c_double*30)()
        if self.native.get_feedback(buf) or not np.isfinite(buf).all():
            raise Hazard("stale or lost DRFL monitoring")
        return np.array(buf)

    def read_pose(self, out):
        f = self.feedback()
        if f[29]:
            return 1
        q = Rotation.from_euler("ZYZ", f[15:18], degrees=True).as_quat()
        out[:] = [*f[:6], *q, *f[6:12], *f[18:27]]
        self.flange = f[12:15]
        return 0


def check_stationary(job, seconds=10.):
    """Reference is valid for the original unchanged installation only."""
    ref = json.loads((OUT/"stationary_rebase.json").read_bytes())
    if ref["q_flange_sensor"] != [0,0,0,1]:
        raise Hazard("review mounting rotation")
    theta = np.array([ref["parameters"][k] for k in PARAMS])
    start = job.pose()
    if start[16] not in (STANDBY,OFF) or start[21]>.1:
        raise Hazard("stationary observation required")
    def observe(w):
        job.cancelled()
        p = job.pose()
        if (tuple(p[16:18]) != tuple(start[16:18]) or p[21]>.1 or p[22]>1.
                or max(abs(p[:6]-start[:6]))>.05):
            raise Hazard("state or pose changed in preflight")
        return p[6:10]
    data = stream(job.fd, seconds, observe)
    prepare(data, seconds)
    expected = design(data[:,7:],ref["q_flange_sensor"]) @ theta
    err = data[:,1:7]-expected
    limits = np.array([.5]*3+[.05]*3)
    print("FC04 N/Nm",stats(data),flush=True)
    print("Static-model residual mean",err.mean(0),"max abs",abs(err).max(0),
          "candidate drift flag",bool(np.any(abs(err)>limits)),flush=True)
    if np.any(abs(err)>limits):
        raise Hazard("review assembly, zero and unloading; no tare")
    return data


def offline_pose():
    p = np.zeros(25)
    p[:6] = PARK
    xyz, r = fk(PARK)
    p[6:10] = r.as_quat()
    p[10:13] = xyz
    p[16:18] = OFF,2
    return p


def main(argv=None):
    parser = argparse.ArgumentParser(allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--health", action="store_true")
    mode.add_argument("--preview", action="store_true")
    mode.add_argument("--allow-motion", action="store_true")
    mode.add_argument("--hover-session", type=Path)
    parser.add_argument("--height-mm", type=float)
    parser.add_argument("--tool-radius-mm",type=float)
    parser.add_argument("--allow-servo",action="store_true")
    parser.add_argument("--port")
    parser.add_argument("--gripper-port")
    args = parser.parse_args(argv)
    if (args.hover_session is None) != (args.height_mm is None):
        parser.error("supply --hover-session and --height-mm together")
    if args.allow_servo and not args.allow_motion:
        parser.error("--allow-servo requires --allow-motion")
    if args.tool_radius_mm is not None and (not np.isfinite(args.tool_radius_mm) or args.tool_radius_mm<170):
        parser.error("provide a conservative flange-to-outermost-point bound >=170 mm")
    if args.allow_motion and (args.tool_radius_mm is None or not sys.stdin.isatty()):
        parser.error("live console and verified --tool-radius-mm required")
    radius = args.tool_radius_mm or 170.
    if args.tool_radius_mm is None and not (args.health or args.hover_session):
        print("Illustration only: 170 mm is NOT a measured flange envelope or contact arm.")
    if not any((args.health,args.preview,args.allow_motion,args.hover_session)):
        print("OFFLINE nominal example only. Current robot state unknown.")
        preview(offline_pose(),radius)
        return
    if args.hover_session and (args.hover_session.resolve().parent != LOCAL.resolve()
                               or not args.hover_session.name.startswith("b12_")):
        parser.error("invalid B1 session")
    address = str(ipaddress.IPv4Address(os.environ["ROBOT_HOST"])).encode("ascii")
    driver = Driver(args.allow_motion)
    lib = driver.native
    job = (Hover if args.hover_session else Experiment)(driver,None,radius,args.allow_servo)
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGBREAK):
        signal.signal(sig,job.interrupt)
    try:
        job.command(lib.open_connection,address)
        f = driver.feedback()
        print("State, safety, grant, mode, fault latch:",*map(int,f[18:21]),
              lib.get_robot_mode(),int(f[29]),"joint deg",f[:6],"TCP mm/deg",f[6:12],
              "flange mm/deg",f[12:18],flush=True)
        if args.preview:
            preview(job.pose(),radius,driver.flange)
            return
        with exclusive(args.port) as fd:
            job.fd = fd
            if args.hover_session:
                job.record(args.hover_session,args.height_mm)
                return
            with exclusive(args.gripper_port,jaw=True) as jaw:
                status = gripper_status(jaw)
                print("Gripper status only",status,flush=True)
                check_stationary(job)
                if args.health:
                    if status["fault"]:
                        raise Hazard("gripper fault reported")
                    return
                if status["fault"] or lib.get_robot_mode()!=0:
                    raise Hazard("inspect gripper fault or manual mode")
                folder=LOCAL/f"b12_{time.time_ns()}"
                folder.mkdir(exist_ok=False)
                print("Session",folder.name,flush=True)
                job.run(folder)
    finally:
        if lib.close_connection():
            raise Hazard("close failed; inspect pendant")


if __name__ == "__main__":
    main()
