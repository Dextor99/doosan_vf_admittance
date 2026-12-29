"""Offline by default. The onsite operator alone may start the fixed B3.3 sequence."""
import argparse
import ctypes as ct
from datetime import datetime, timezone
import ipaddress
import json
import os
from pathlib import Path
import shutil
import sys
import time

import numpy as np
import b3_capture_win as cap
from b3_capture_win import require, transform, difference
import b33_freeze as freeze
import build_b33_win as build

LOCAL = build.OUT.parent
PTR = ct.POINTER(ct.c_double)
YAW = ((5,-5,-2.5,0,2.5),(0,2.5,5,-5,-2.5),(-5,-2.5,0,2.5,5),
       (2.5,5,-5,-2.5,0),(-2.5,0,2.5,5,-5))
CENTER = (0,0,0)
GRID = [(f"P{5*i+j+1:02}",(3*j-6,6-3*i,y)) for i,row in enumerate(YAW) for j,y in enumerate(row)]
PLAN = [("C0",CENTER), *GRID[:13], ("C1",CENTER), *GRID[13:], ("C2",CENTER)]
SETUP = dict(face="six_holes", fixture="double_sided_tape", lighting="fixed", table="matte_wood",
             yaw="base Z through TCP (zero flange offset)", imu=False, aligned_to="raw_color",
             fps=30, resolution=[1280,720])


def native():
    require(json.loads((build.OUT/"build.json").read_text()) == build.fingerprints(), "Build mismatch")
    with os.add_dll_directory(str(build.OUT)):
        lib = ct.CDLL(str(build.OUT/"b33_grid_win.dll"))
    for name,args in dict(open_connection=[ct.c_char_p], feedback=[PTR], close_connection=[],
                          grid_preview=[ct.c_int,PTR], grid_arm=[PTR,ct.c_int,ct.c_int], grid_step=[ct.c_int],
                          grid_poll=[],grid_abort=[],grid_fault_code=[],grid_fault_info=[PTR]).items():
        getattr(lib,name).argtypes = args
    require(not any(hasattr(lib,k) for k in ("send_xyz","request_control","enable_after_grant")),
            "Wrong DLL")
    for i,(_,delta) in enumerate(PLAN):
        a = np.empty(3)
        require(lib.grid_preview(i,a.ctypes.data_as(PTR)) == 0 and np.array_equal(delta,a),"Plan mismatch")
    return lib


MAX_AGE=.350
STILL_MM,STILL_DEG=.35,.15


def check(a, armed):
    require(np.isfinite(a).all() and 0 <= a[27] <= MAX_AGE and a[26]==0 and a[25]==int(armed),
            "Feedback stale, alarm or grant changed")
    if armed:
        require(a[23]!=3, "Unexpected SAFE_OFF")
        require(a[23]==1, "Expected STANDBY")
    else:
        require((a[23]==3 and a[24] in (2,4)) or (a[23]==1 and a[24] in (4,11,12,13,14)),
                f"Disallowed state/safety {int(a[23])}/{int(a[24])}")
        require(abs(a[16])>=30,"Outside wrist joint guard")
    require(0<=a[21]<=1., f"TCP speed {a[21]:.4f} mm/s exceeds dwell limit")
    require(0<=a[22]<=.5, f"Joint speed {a[22]:.4f} deg/s exceeds dwell limit")
    require((armed or abs(a[2]-380)<=2) and abs(abs(a[4])-180)<=3, "Z or tilt")
    require(max(np.array(difference(np.linalg.inv(transform(a[:6]))@transform(a[6:12]))) /
                [.1,.05]) <= 1, "TCP offset")


def read(lib, armed=True):
    if armed:
        require(lib.grid_poll()==0,"Guard tripped or not at target")
    a = np.empty(28)
    require(lib.feedback(a.ctypes.data_as(PTR))==0,"Feedback unavailable")
    check(a,armed)
    return a


def append(history,a):
    require(0<=a[27]<=MAX_AGE,"Stale feedback")
    if history:
        if a[20]==history[-1][20]:
            return  # repeated read of the same callback, never append a duplicate
        require(a[20]>history[-1][20],"Feedback sequence reversed")
        mm,deg = difference(np.linalg.inv(transform(history[0][:6]))@transform(a[:6]))
        require(mm<=STILL_MM and deg<=STILL_DEG,"Drift during dwell")
    history.append(a)


def settle(lib,armed=True):
    h = [read(lib,armed)]
    deadline = time.perf_counter()+3
    while h[-1][18]-h[0][18]<1:
        require(time.perf_counter()<deadline,"Dwell timeout")
        time.sleep(.005)
        append(h,read(lib,armed))
    return h


def stamp(frame,rs):
    exposure = rs.frame_metadata_value.actual_exposure
    return dict(number=frame.get_frame_number(), timestamp_ms=frame.get_timestamp(),
                domain=str(frame.get_frame_timestamp_domain()),
                exposure_us=frame.get_frame_metadata(exposure) if frame.supports_frame_metadata(exposure) else None)


def continuous(prev,cur):
    skipped={}
    for k in ("color","depth"):
        gap=cur[k]["number"]-prev[k]["number"]
        require(gap>0 and cur[k]["domain"]==prev[k]["domain"]
                and cur[k]["timestamp_ms"]>prev[k]["timestamp_ms"], "Frame discontinuity")
        skipped[k]=gap-1
    return skipped


def paired(h,t):
    require(len(h)>0,"No feedback")
    a=min(h,key=lambda x:abs(x[18]-t))
    require(abs(a[18]-t)<=MAX_AGE+1e-12,"No nearby feedback")
    left=max((x[18] for x in h if x[18]<=t),default=None)
    right=min((x[18] for x in h if x[18]>=t),default=None)
    return dict(posx=a[:6].tolist(),flange=a[6:12].tolist(),posj=a[12:18].tolist(),
                host_s=a[18],controller_sync_s=a[19],seq=int(a[20]),tcp_zero_verified=True,
                nearest_ms=1000*abs(a[18]-t),bracket_s=[left,right])


def burst(lib,pipe,rs,align,h):
    frames=[]
    for n in range(12):  # discard queued frames after dwell
        fs=pipe.wait_for_frames(1000)
        t=time.perf_counter()
        append(h,read(lib))
        if n<2:
            continue
        color,z=fs.get_color_frame(),fs.get_depth_frame()
        require(color and z,"Incomplete frameset")
        m=dict(frame_id=n-2,host_receive_s=t,utc=datetime.now(timezone.utc).isoformat(),
               color=stamp(color,rs),depth=stamp(z,rs))
        m["skipped_frames"]=continuous(frames[-1][2],m) if frames else dict(color=0,depth=0)
        aligned=align.process(fs)
        rgb=np.asanyarray(aligned.get_color_frame().get_data()).copy()
        raw=np.asanyarray(aligned.get_depth_frame().get_data()).copy()
        require(rgb.shape==(720,1280,3) and rgb.dtype==np.uint8 and raw.shape==(720,1280)
                and raw.dtype==np.uint16,"Stream mismatch")
        frames.append((rgb,raw,m))
    while h[-1][18]<t and time.perf_counter()-t<MAX_AGE:
        time.sleep(.005)
        append(h,read(lib))
    for rgb,raw,m in frames:
        m["robot"]=paired(h,m["host_receive_s"])
    return frames


FAULTS=("none","feedback age","TCP speed","joint speed","TCP offset","relative Z",
        "rotation","tilt","XY","joint displacement","connection","grant","safety state",
        "robot state","callback fault","heartbeat","motion end unconfirmed")


def move(lib,i,trace=None):
    print(PLAN[i][0],"checking step",flush=True)
    rc=lib.grid_step(i)
    require(rc==0,f"Step refused ({rc})")
    start=time.perf_counter()
    while True:
        status=lib.grid_poll()
        elapsed=time.perf_counter()-start
        require(status in (0,1),f"Motion guard rc={status}, elapsed={elapsed:.3f}s")
        require(elapsed<12,f"Motion timeout after {elapsed:.3f}s")
        if trace is not None:
            a=np.empty(28)
            require(lib.feedback(a.ctypes.data_as(PTR))==0,"Trace feedback unavailable")
            if not trace or a[20]!=trace[-1][20]:
                trace.append(a)
        if status==0:
            return
        time.sleep(.01)


def save(path,m):
    with path.open("x",encoding="utf8") as f:
        json.dump(m,f,allow_nan=False,indent=2)


def revision():
    root=cap.ROOT.parent/".git"
    head=(root/"HEAD").read_text().strip()
    if head.startswith("ref: "):
        head=(root/head[5:]).read_text().strip()
    require(len(head)==40 and int(head,16)>0,"Missing revision")
    return head


def confirm(a):
    check(a,False)
    x,y,z,az,_,_=a[:6]
    wrap=lambda val: 180-(180-val)%360
    print("B33 startup: measured TCP XYZ mm, ZYZ deg",a[:6].round(4))
    print("Measured joints deg",a[12:18].round(4),"state / safety",int(a[23]),int(a[24]))
    print(f"28 slots. X [{x-6:.3f}, {x+6:.3f}], Y [{y-6:.3f}, {y+6:.3f}], Z {z:.3f} mm")
    print(f"Base Z yaw +/-5 deg. A from {wrap(az-5):.3f} to {wrap(az+5):.3f} (wrapped)")
    print("Soft limits XY +/-10 mm, Z +/-3 mm, rotation 8 deg, tilt 3 deg, joint excursion 20 deg.")
    print("Confirm exclusive handover, no other operator/program controlling robot, no alarms,")
    print("no emergency/protective stop or unresolved stop cause. SAFE_OFF must be verified normal.")
    print("Confirm independent limits <=15 mm/s and <=14.32 deg/s, stop on link loss, E-stop in hand,")
    print("cables clear, empty workspace, no contact, setup:",SETUP)
    require(input("Force takeover, servo ON if normal OFF, autonomous grid motion. Start once [y/N]? "
                  ).strip().lower()=="y","Cancelled")


def recheck(shown,a):
    check(a,False)
    mm,deg=difference(np.linalg.inv(transform(shown[:6]))@transform(a[:6]))
    require(np.array_equal(shown[23:25],a[23:25]) and mm<=STILL_MM and deg<=STILL_DEG and
            max(abs(shown[12:18]-a[12:18]))<=20,"Start changed since display")


def live(lib):
    import cv2
    import pyrealsense2 as rs
    require(sys.stdin.isatty() and Path(sys.prefix).name.upper()=="PY10","Local PY10 console only")
    host=ipaddress.IPv4Address(os.environ["ROBOT_HOST"])
    require(host.is_private and not host.is_loopback and shutil.disk_usage(LOCAL).free>3*1024**3,
            "Check controller address or disk space")
    sid=datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    folder=LOCAL/sid
    manifest=dict(session_id=sid,git=revision(),plan=PLAN,setup=SETUP,build=build.fingerprints(),
                  lock=freeze.d.v1.digest(freeze.LOCK),calibration=cap.calibration())
    print("B33 startup: passive camera and robot preflight",flush=True)
    pipe=rs.pipeline()
    profile=pipe.start(cap.stream_config(rs))
    try:
        dev=profile.get_device()
        require("d435i" in dev.get_info(rs.camera_info.name).lower() and
                {p.stream_type() for p in profile.get_streams()}=={rs.stream.color,rs.stream.depth},
                "Camera mismatch")
        scale=dev.first_depth_sensor().get_depth_scale()
        require(0<scale<.1,"Invalid scale")
        align=rs.align(rs.stream.color)
        for _ in range(30):
            pipe.wait_for_frames(3000)
        try:
            trace=[]
            point="startup"
            require(lib.open_connection(str(host).encode())==0,"Open refused")
            shown=settle(lib,False)[-1]
            confirm(shown)
            a=settle(lib,False)[-1]
            recheck(shown,a)
            folder.mkdir()
            save(folder/"session.json",dict(manifest,depth_scale=scale,preflight=a.tolist()))
            print("Preflight recorded. Entering native startup.",flush=True)
            startup=time.perf_counter()
            rc=lib.grid_arm(a.ctypes.data_as(PTR),int(a[23]),int(a[24]))
            require(rc==0 and time.perf_counter()-startup<40,f"Startup refused or expired ({rc})")
            for i,(point,delta) in enumerate(PLAN):
                trace=[]
                move(lib,i,trace)
                np.save(folder/(point+"_move.npy"),np.asarray(trace),allow_pickle=False)
                print(point,"stationary check",flush=True)
                h=settle(lib)
                print(point,"collecting",flush=True)
                frames=burst(lib,pipe,rs,align,h)
                for img,z,m in frames:
                    path=folder/point/str(m["frame_id"])
                    path.mkdir(parents=True)
                    require(cv2.imwrite(str(path/"color.png"),img),"PNG write")
                    np.save(path/"depth.npy",z,allow_pickle=False)
                    save(path/"metadata.json",dict(m,point_id=point,session_id=sid,depth_scale=scale,
                         calibration=manifest["calibration"],sha256={k:freeze.d.v1.digest(path/k)
                         for k in ("color.png","depth.npy")}))
                read(lib)
                np.save(folder/point/"dwell.npy",np.array(h),allow_pickle=False)
                print(point,"saved",flush=True)
        except BaseException:
            if lib.grid_abort()!=0:
                print("STOP NOT CONFIRMED. CHECK CONTROLLER IMMEDIATELY.",flush=True)
            code=lib.grid_fault_code()
            print("Guard:",FAULTS[code],"point:",point,flush=True)
            info=np.empty(7)
            if code and lib.grid_fault_info(info.ctypes.data_as(PTR))==0:
                print("Trip state/safety, speeds, feedback ms, heartbeat ms:",info[:6].round(4),flush=True)
                if folder.exists():
                    save(folder/"trip.json",dict(code=code,point=point,info=info.tolist()))
            if folder.exists() and trace:
                last=trace[-1]
                print("Last feedback: state/safety",int(last[23]),int(last[24]),
                      "speeds mm/s, deg/s",last[21:23].round(4),"age ms",round(last[27]*1000,1))
                np.save(folder/(point+"_interrupted.npy"),np.asarray(trace),allow_pickle=False)
            raise
        finally:
            print("Closing DRFL connection",flush=True)
            require(lib.close_connection()==0,"Check controller: close failed")
    finally:
        pipe.stop()
    save(folder/"complete.json",dict(session_id=sid,frames=280))
    print("Disconnected. Check controller mode onsite. Offline analysis session:",sid)


if __name__=="__main__":
    parser=argparse.ArgumentParser(allow_abbrev=False)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument("--allow-motion",action="store_true")
    mode.add_argument("--check-build",action="store_true")
    args=parser.parse_args()
    freeze.verify()
    if args.allow_motion:
        live(native())
    else:
        if args.check_build:
            native()
        print("OFFLINE",len(PLAN),"slots",PLAN)
