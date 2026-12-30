"""Read-only replay. No acquisition entry points, no writes to session files."""
from concurrent.futures import ProcessPoolExecutor
import json
import numpy as np
import cv2
import b33_analysis as a
import b33_freeze as f
import s25_vision_generic as g

OUT=f.OUT.parent/"s25_prefab_audit"
REP=("P01","P11","P24")
load=lambda p:json.loads(p.read_text(encoding="utf8"))


def jobs():
    f.verify()
    for k,p,_ in f.d.history():
        yield k,None,p
    for k in f.session.SLOTS:
        yield k,None,f.d.LOCAL/"independent"/k
    complete,=a.grid.LOCAL.glob("*/complete.json")
    root=complete.parent
    s=load(root/"session.json")
    assert load(complete)==dict(session_id=root.name,frames=280)
    assert s["lock"]==f.d.v1.digest(f.LOCK) and s["calibration"]==f.d.INTR
    for k,_ in a.grid.PLAN:
        for i in range(10):
            yield k,i,root/k/str(i)


def replay(job):
    cv2.setNumThreads(1)
    k,i,path=job
    img,z=f.d.read(path)
    if i is not None:
        m=load(path/"metadata.json")
        assert (m["session_id"],m["point_id"],m["frame_id"])==(path.parent.parent.name,k,i)
        assert all(f.d.v1.digest(path/x)==m["sha256"][x] for x in ("color.png","depth.npy"))
        cam=a.transform(m["robot"]["flange"])@np.array(f.d.INTR["cam2end"])
    else:
        cam=np.eye(4)
    rec=[]
    baseline=f.v.register(img,z)
    for v in range(4):
        r=g.register(img,z,variant=v,profiles=k in REP and not v)
        if not v:
            assert np.array_equal(baseline["diagnostic_pose"],r["diagnostic_pose"])
            assert baseline["regions"]==r["regions"] and baseline["gap"]==r["gap"]
            assert f.v.acceptance(baseline)==r["reasons"]
        t=cam@r["diagnostic_pose"]
        data={x:r[x] for x in ("reasons","gap","score","confidence_ok","yaw")}
        data["local"]=g.valleys(r["curves"]["objective"])
        if k in REP and not v:
            data["profiles"]={key:dict(**g.valleys(y),cost=y.tolist())
                              for key,y in r["curves"].items() if key!="objective"}
        if i is None:
            data["support"]={x:y["r075"] for x,y in r["regions"].items()}
        data["pose"]=[*t[:2,3],a.yaw(t)]
        rec.append(data)
    return rec


def run():
    tasks=list(jobs())
    assert len(tasks)==302
    OUT.mkdir(exist_ok=True,parents=True)
    with ProcessPoolExecutor(9) as pool:
        for j,items in enumerate(pool.map(replay,tasks)):
            # Keep only relative coordinates in the temporary numeric cache.
            if not j:
                origin=np.array(items[0]["pose"])
            for item in items:
                item["pose"]=a.residual(item["pose"],origin)[:3].tolist()
            with (OUT/"replay.tmp").open("a" if j else "w",encoding="utf8") as out:
                out.write(json.dumps(items,allow_nan=False)+"\n")
            if j%10==1:
                print(j+1,flush=True)


if __name__=="__main__":
    run()
